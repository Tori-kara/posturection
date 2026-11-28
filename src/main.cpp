#include <Arduino.h>
#include <Wire.h>
#include "SparkFunLSM6DS3.h"

#define SDA_PIN 21
#define SCL_PIN 22

constexpr uint8_t MUX_ADDRESS = 0x70;
constexpr uint8_t IMU_COUNT = 4;
constexpr float FILTER_ALPHA = 0.98f;
constexpr uint32_t SENSOR_INTERVAL_US = 10000;
constexpr uint32_t OUTPUT_INTERVAL_MS = 100;
constexpr uint16_t GYRO_CALIBRATION_SAMPLES = 100;

struct IMUState {
  LSM6DS3* sensor = nullptr;
  uint8_t channel = 0;
  uint8_t address = 0;
  float accelX = 0.0f;
  float accelY = 0.0f;
  float accelZ = 0.0f;
  float gyroX = 0.0f;
  float gyroY = 0.0f;
  float gyroZ = 0.0f;
  float temperatureC = 0.0f;
  float gyroBiasX = 0.0f;
  float gyroBiasY = 0.0f;
  float gyroBiasZ = 0.0f;
  float pitch = 0.0f;
  float roll = 0.0f;
  float yaw = 0.0f;
  uint32_t previousMicros = 0;
  bool orientationInitialized = false;
  bool muxErrorReported = false;
};

IMUState imus[IMU_COUNT];
uint32_t previousSensorMicros = 0;
uint32_t previousOutputMillis = 0;

bool selectMuxChannel(uint8_t channel) {
  if (channel >= 8) {
    return false;
  }

  Wire.beginTransmission(MUX_ADDRESS);
  Wire.write(1 << channel);
  return Wire.endTransmission() == 0;
}

uint8_t detectIMUAddress() {
  for (uint8_t address : {0x6B, 0x6A}) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      return address;
    }
  }
  return 0;
}

float wrapDegrees(float angle) {
  while (angle > 180.0f) {
    angle -= 360.0f;
  }
  while (angle < -180.0f) {
    angle += 360.0f;
  }
  return angle;
}

void initializeIMUs() {
  for (uint8_t i = 0; i < IMU_COUNT; i++) {
    IMUState& imu = imus[i];
    imu.channel = i;

    if (!selectMuxChannel(imu.channel)) {
      Serial.printf("ERROR: Could not select multiplexer channel %u.\n",
                    imu.channel);
      while (1) delay(1000);
    }

    imu.address = detectIMUAddress();
    if (imu.address == 0) {
      Serial.printf("ERROR: No LSM6DS3 detected on multiplexer channel %u.\n",
                    imu.channel);
      while (1) delay(1000);
    }

    imu.sensor = new LSM6DS3(I2C_MODE, imu.address);
    if (imu.sensor->begin() != 0) {
      Serial.printf("ERROR: Failed to initialize IMU %u on channel %u.\n",
                    i + 1, imu.channel);
      while (1) delay(1000);
    }

    imu.previousMicros = micros();
    Serial.printf("IMU%u ready: MUX channel %u, I2C address 0x%02X.\n",
                  i + 1, imu.channel, imu.address);
  }
}

void calibrateGyroscopes() {
  Serial.println("Calibrating gyroscopes. Keep all IMUs stationary...");

  for (uint8_t i = 0; i < IMU_COUNT; i++) {
    IMUState& imu = imus[i];
    float sumX = 0.0f;
    float sumY = 0.0f;
    float sumZ = 0.0f;

    for (uint16_t sample = 0; sample < GYRO_CALIBRATION_SAMPLES; sample++) {
      if (!selectMuxChannel(imu.channel)) {
        Serial.printf("ERROR: Could not select MUX channel %u for calibration.\n",
                      imu.channel);
        while (1) delay(1000);
      }

      sumX += imu.sensor->readFloatGyroX();
      sumY += imu.sensor->readFloatGyroY();
      sumZ += imu.sensor->readFloatGyroZ();
      delay(10);
    }

    imu.gyroBiasX = sumX / GYRO_CALIBRATION_SAMPLES;
    imu.gyroBiasY = sumY / GYRO_CALIBRATION_SAMPLES;
    imu.gyroBiasZ = sumZ / GYRO_CALIBRATION_SAMPLES;
    Serial.printf("IMU%u gyro bias (deg/s): X=%6.3f Y=%6.3f Z=%6.3f\n",
                  i + 1, imu.gyroBiasX, imu.gyroBiasY, imu.gyroBiasZ);
  }
}

void updateIMU(uint8_t index) {
  IMUState& imu = imus[index];
  if (!selectMuxChannel(imu.channel)) {
    if (!imu.muxErrorReported) {
      Serial.printf("ERROR: Could not select MUX channel %u for IMU%u.\n",
                    imu.channel, index + 1);
      imu.muxErrorReported = true;
    }
    return;
  }
  imu.muxErrorReported = false;

  uint32_t now = micros();
  float dt = (now - imu.previousMicros) / 1000000.0f;
  imu.previousMicros = now;
  if (dt <= 0.0f || dt > 0.1f) {
    dt = SENSOR_INTERVAL_US / 1000000.0f;
  }

  imu.accelX = imu.sensor->readFloatAccelX();
  imu.accelY = imu.sensor->readFloatAccelY();
  imu.accelZ = imu.sensor->readFloatAccelZ();
  imu.gyroX = imu.sensor->readFloatGyroX() - imu.gyroBiasX;
  imu.gyroY = imu.sensor->readFloatGyroY() - imu.gyroBiasY;
  imu.gyroZ = imu.sensor->readFloatGyroZ() - imu.gyroBiasZ;
  imu.temperatureC = imu.sensor->readTempC();

  float accelPitch =
      atan2(-imu.accelX, sqrt(imu.accelY * imu.accelY +
                              imu.accelZ * imu.accelZ)) *
      180.0f / PI;
  float accelRoll = atan2(imu.accelY, imu.accelZ) * 180.0f / PI;

  if (!imu.orientationInitialized) {
    imu.pitch = accelPitch;
    imu.roll = accelRoll;
    imu.yaw = 0.0f;
    imu.orientationInitialized = true;
    return;
  }

  imu.pitch = FILTER_ALPHA * (imu.pitch + imu.gyroY * dt) +
              (1.0f - FILTER_ALPHA) * accelPitch;
  imu.roll = FILTER_ALPHA * (imu.roll + imu.gyroX * dt) +
             (1.0f - FILTER_ALPHA) * accelRoll;
  imu.yaw = wrapDegrees(imu.yaw + imu.gyroZ * dt);
}

void printIMU(uint8_t index) {
  const IMUState& imu = imus[index];
  Serial.printf("IMU%u (MUX ch %u, addr 0x%02X)\n",
                index + 1, imu.channel, imu.address);
  Serial.printf("  Accel (g):    X=%7.3f Y=%7.3f Z=%7.3f\n",
                imu.accelX, imu.accelY, imu.accelZ);
  Serial.printf("  Gyro (deg/s): X=%7.3f Y=%7.3f Z=%7.3f\n",
                imu.gyroX, imu.gyroY, imu.gyroZ);
  Serial.printf("  Temperature:  %6.2f C\n", imu.temperatureC);
  Serial.printf("  Orientation (deg): Pitch=%7.2f Roll=%7.2f Yaw=%7.2f (relative)\n",
                imu.pitch, imu.roll, imu.yaw);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n--- Four-IMU Posture Monitor ---");

  Wire.begin(SDA_PIN, SCL_PIN);

  Wire.beginTransmission(MUX_ADDRESS);
  if (Wire.endTransmission() != 0) {
    Serial.printf("ERROR: TCA9548A multiplexer not found at 0x%02X.\n",
                  MUX_ADDRESS);
    while (1) delay(2500);
  }

  initializeIMUs();
  calibrateGyroscopes();
  previousSensorMicros = micros();
  previousOutputMillis = millis();

  Serial.println("Streaming all four IMUs separately.");
  Serial.println("Yaw is gyro-integrated and will drift over time.");
}

void loop() {
  uint32_t nowMicros = micros();
  if (nowMicros - previousSensorMicros >= SENSOR_INTERVAL_US) {
    previousSensorMicros = nowMicros;
    for (uint8_t i = 0; i < IMU_COUNT; i++) {
      updateIMU(i);
    }
  }

  uint32_t nowMillis = millis();
  if (nowMillis - previousOutputMillis >= OUTPUT_INTERVAL_MS) {
    previousOutputMillis = nowMillis;
    Serial.println();
    for (uint8_t i = 0; i < IMU_COUNT; i++) {
      printIMU(i);
    }
  }
}
