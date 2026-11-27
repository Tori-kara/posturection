#include <Arduino.h>
#include <Wire.h>
#include "SparkFunLSM6DS3.h"

#define SDA_PIN 21
#define SCL_PIN 22

// Pointer so we can initialize with the detected I2C address
LSM6DS3* myIMU = nullptr;

uint8_t detectIMUAddress() {
  for (uint8_t addr : {0x6B, 0x6A}) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      return addr;
    }
  }
  return 0;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n--- Posture IMU Initialization ---");

  Wire.begin(SDA_PIN, SCL_PIN);

  uint8_t foundAddr = detectIMUAddress();
  if (foundAddr == 0) {
    Serial.println("ERROR: No LSM6DS3 detected on 0x6A or 0x6B!");
    Serial.println("Check that SDA -> GPIO 21 and SCL -> GPIO 22.");
    while (1) delay(1000);
  }

  Serial.printf("Found IMU at I2C address: 0x%02X\n", foundAddr);
  myIMU = new LSM6DS3(I2C_MODE, foundAddr);

  if (myIMU->begin() != 0) {
    Serial.println("ERROR: Failed to initialize LSM6DS3 registers.");
    while (1) delay(1000);
  }

  Serial.println("LSM6DS3 Ready! Streaming angles...");
}

void loop() {
  float accX = myIMU->readFloatAccelX();
  float accY = myIMU->readFloatAccelY();
  float accZ = myIMU->readFloatAccelZ();

  // Calculate Pitch and Roll in degrees
  float pitch = atan2(accX, sqrt(accY * accY + accZ * accZ)) * 180.0 / PI;
  // float roll  = atan2(accY, sqrt(accX * accX + accZ * accZ)) * 180.0 / PI;
  float yaw   = atan2(accZ, sqrt(accX * accX + accY * accY)) * 180.0 / PI;


  // Serial.printf("Pitch: %6.2f deg | Roll: %6.2f deg | Yaw: %6.2f deg\n", pitch, roll, yaw);
  Serial.printf("Pitch: %6.2f deg | Yaw: %6.2f deg\n", pitch, yaw);
  delay(1000);
}
