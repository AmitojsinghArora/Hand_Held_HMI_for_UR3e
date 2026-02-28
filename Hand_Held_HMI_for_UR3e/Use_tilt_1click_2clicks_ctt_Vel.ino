
#include <Wire.h>
#include <MadgwickAHRS.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include "ITG3200.h"
#include <WiFi.h>
#include <WiFiUdp.h>

#define BUTTON_PIN 12  // Single button for mode switching

const char* ssid = "Redmi Note 5 Pro";
const char* password = "duckbill";
const char* udpAddress = "192.168.43.124";
const unsigned int udpPort = 12345;
WiFiUDP udp;

Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(1);
ITG3200 gyro;
Madgwick filter;

float ax, ay, az;
float wx, wy, wz;
float linVelX = 0, linVelY = 0, linVelZ = 0;
float roll, pitch, yaw;
float accelBias[3] = {0.0, 0.0, 0.0};
float gyroBias[3] = {0.0, 0.0, 0.0};

float savedYaw = 0;
unsigned long startAttemptTime = millis();
unsigned long timeout = 10000;
unsigned long prevLoopTime = 0;
const unsigned long loopInterval = 50;

// Button press logic
int pressCount = 0;
unsigned long lastPressTime = 0;
const unsigned long pressTimeout = 400;
int currentMode = 0;  // 0 = idle, 1 = linear, 2 = rotation

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - startAttemptTime >= timeout) {
      Serial.println("WiFi connection failed, timeout reached.");
      break;
    }
    delay(1000);
    Serial.println("Connecting to WiFi...");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("Connected to WiFi");
  } else {
    Serial.println("Failed to connect to WiFi.");
  }

  udp.begin(udpPort);

  if (!accel.begin()) {
    Serial.println("ADXL345 not detected!");
    while (1);
  }

  accel.writeRegister(ADXL345_REG_BW_RATE, 0x0A);
  gyro.init();
  gyro.zeroCalibrate(100, 10);
  filter.begin(1000 / loopInterval);
  calibrateSensors();
}

void loop() {
  if (millis() - prevLoopTime >= loopInterval) {
    prevLoopTime = millis();

    readSensors();
    filter.updateIMU(wx, wy, wz, ax, ay, az);
    roll = filter.getRoll();
    pitch = filter.getPitch();
    yaw = filter.getYaw();

    float diffYaw = yaw - savedYaw;

    // Button press detection
    static bool lastButtonState = HIGH;
    bool currentButtonState = digitalRead(BUTTON_PIN);

    if (currentButtonState == LOW && lastButtonState == HIGH) {
      pressCount++;
      lastPressTime = millis();
    }
    lastButtonState = currentButtonState;

    if (pressCount > 0 && millis() - lastPressTime > pressTimeout) {
      if (pressCount == 1) {
        currentMode = 1;  // Linear mode
        savedYaw = yaw;
      } else if (pressCount == 2) {
        currentMode = 2;  // Rotation mode
        savedYaw = yaw;
      }
      pressCount = 0;
    }

    linVelX = linVelY = linVelZ = 0.0;
    wx = wy = wz = 0.0;

    if (currentMode == 1) {
      // Linear velocity mode
      if (abs(pitch) > 35) linVelX = (pitch > 0) ? 0.04 : -0.04;
      if (abs(roll) > 35)  linVelY = (roll > 0)  ? -0.04 : 0.04;
      if (abs(diffYaw) > 18) linVelZ = (diffYaw > 0) ? 0.04 : -0.04;
    }

    if (currentMode == 2) {
      // Rotational velocity mode
      if (abs(pitch) > 35) wx = (pitch > 0) ? 1.5 : -1.5;
      if (abs(roll) > 35)  wy = (roll > 0)  ? 1.5 : -1.5;
      if (abs(diffYaw) > 25) wz = (diffYaw > 0) ? 1.5 : -1.5;
    }

    String data = String("{\"ux\":") + linVelX +
                  ",\"uy\":" + linVelY +
                  ",\"uz\":" + linVelZ +
                  ",\"wx\":" + wx +
                  ",\"wy\":" + wy +
                  ",\"wz\":" + wz + "}";

    udp.beginPacket(udpAddress, udpPort);
    udp.print(data);
    udp.endPacket();

    if (currentMode != 0) {
      Serial.println(data);
    }
  }
}

void readSensors() {
  sensors_event_t event;
  accel.getEvent(&event);
  ax = event.acceleration.x - accelBias[0];
  ay = event.acceleration.y - accelBias[1];
  az = event.acceleration.z - accelBias[2];
  gyro.getAngularVelocity(&wx, &wy, &wz);
  wx -= gyroBias[0];
  wy -= gyroBias[1];
  wz -= gyroBias[2];
}

void calibrateSensors() {
  const int sampleCount = 250;
  float accelSum[3] = {0.0, 0.0, 0.0};
  float gyroSum[3] = {0.0, 0.0, 0.0};

  for (int i = 0; i < sampleCount; i++) {
    sensors_event_t event;
    accel.getEvent(&event);
    accelSum[0] += event.acceleration.x;
    accelSum[1] += event.acceleration.y;
    accelSum[2] += event.acceleration.z;

    float gx, gy, gz;
    gyro.getAngularVelocity(&gx, &gy, &gz);
    gyroSum[0] += gx;
    gyroSum[1] += gy;
    gyroSum[2] += gz;

    delay(5);
  }

  accelBias[0] = accelSum[0] / sampleCount;
  accelBias[1] = accelSum[1] / sampleCount;
  accelBias[2] = (accelSum[2] / sampleCount) - 9.81;

  gyroBias[0] = gyroSum[0] / sampleCount;
  gyroBias[1] = gyroSum[1] / sampleCount;
  gyroBias[2] = gyroSum[2] / sampleCount;
}
