// NanoDrive-64: BLE tilt steering + slider throttle
// ESP32-C3: DSM44 servo on GPIO6, DRV8833 motor driver on GPIO4/GPIO5
// Arduino-ESP32 core 3.x
#include <BLEDevice.h>
#include <BLEServer.h>

#define SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define RX_UUID      "6e400002-b5a3-f393-e0a9-e50e24dcca9e"

const int PIN_IN1 = 4, PIN_IN2 = 5, PIN_SERVO = 6;

const int CENTER_US  = 1500;
const float US_PER_DEG = 1000.0 / 90.0;
const int MAX_ANGLE   = 45;    // steering safety limit — update after measuring the rack's real travel

const int MIN_DUTY = 70;       // lowest PWM duty that reliably keeps the motor turning
const int KICK_MS  = 40;       // brief full-power pulse to overcome static friction on direction change
const unsigned long TIMEOUT_MS = 500;  // failsafe: zero both channels if no packet arrives in this time

volatile int throttle = 0;     // -100..100
volatile int steerAngle = 0;   // degrees, -MAX_ANGLE..MAX_ANGLE
volatile unsigned long lastPacket = 0;

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    String msg = String(c->getValue().c_str());   // format: "throttle,steerAngle"
    int t, s;
    if (sscanf(msg.c_str(), "%d,%d", &t, &s) == 2) {
      throttle   = constrain(t, -100, 100);
      steerAngle = constrain(s, -MAX_ANGLE, MAX_ANGLE);
      lastPacket = millis();
    }
  }
};

class ServerCallbacks : public BLEServerCallbacks {
  void onDisconnect(BLEServer *server) override {
    throttle = 0;
    steerAngle = 0;
    server->getAdvertising()->start();
  }
};

void setServo(int deg) {
  int us = CENTER_US + lround(deg * US_PER_DEG);
  ledcWrite(PIN_SERVO, (uint32_t)us * 16383 / 20000);   // 14-bit duty at 50 Hz
}

void setMotor(int t) {
  static int lastDir = 0;
  static unsigned long kickStart = 0;
  int dir = (t > 0) - (t < 0);
  if (dir != lastDir) { kickStart = millis(); lastDir = dir; }

  int duty = 0;
  if (dir != 0) {
    duty = map(abs(t), 1, 100, MIN_DUTY, 255);
    if (millis() - kickStart < KICK_MS) duty = 255;     // kick-start past static friction
  }
  ledcWrite(PIN_IN1, dir > 0 ? duty : 0);
  ledcWrite(PIN_IN2, dir < 0 ? duty : 0);
}

void setup() {
  ledcAttach(PIN_IN1, 20000, 8);
  ledcAttach(PIN_IN2, 20000, 8);
  ledcAttach(PIN_SERVO, 50, 14);
  setMotor(0);
  setServo(0);

  BLEDevice::init("NanoDrive-64");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  BLEService *service = server->createService(SERVICE_UUID);
  BLECharacteristic *rx = service->createCharacteristic(
      RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCallbacks());
  service->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

void loop() {
  if (millis() - lastPacket > TIMEOUT_MS) { throttle = 0; steerAngle = 0; }  // failsafe
  setMotor(throttle);
  setServo(steerAngle);
  delay(10);
}
