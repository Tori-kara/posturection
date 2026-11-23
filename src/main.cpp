#include <Arduino.h>
#include <Wire.h>
#include "SparkFunLSM6DS3.h"

#define SDA_PIN 21
#define SCL_PIN 22
#define MUX_ADDRESS 0x70
#define IMU_COUNT 4

struct Orientation {
  float pitch = 0.0f;
  float roll = 0.0f;
  float yaw = 0.0f;
};

struct IMUState {
  LSM6DS3* imu = nullptr;
  Orientation orientation;
  Orientation neutral;
  uint8_t address = 0;
  float gyroBiasX = 0.0f;
  float gyroBiasY = 0.0f;
  float gyroBiasZ = 0.0f;
  uint32_t previousMicros = 0;
  bool initialized = false;
};

constexpr float FILTER_ALPHA = 0.98f;
constexpr uint32_t SENSOR_INTERVAL_US = 10000;
constexpr uint32_t OUTPUT_INTERVAL_MS = 100;
constexpr uint16_t CALIBRATION_SAMPLES = 100;
constexpr uint16_t NEUTRAL_SAMPLES = 100;

IMUState imuState[IMU_COUNT];
uint32_t previousOutputMillis = 0;
bool streaming = true;

bool setMUXChannel(uint8_t channel) {
  if (channel >= 8) {
    return false;
  }

  Wire.beginTransmission(MUX_ADDRESS);
  Wire.write(1 << channel);
  return Wire.endTransmission() == 0;
}

bool disableMUXChannels() {
  Wire.beginTransmission(MUX_ADDRESS);
  Wire.write(0);
  return Wire.endTransmission() == 0;
}

bool muxResponds() {
  Wire.beginTransmission(MUX_ADDRESS);
  return Wire.endTransmission() == 0;
}

bool imuResponds(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

void initializeIMUs() {
  for (uint8_t channel = 0; channel < IMU_COUNT; channel++) {
    if (!setMUXChannel(channel)) {
      Serial.printf("MUX channel %u could not be selected.\n", channel);
      continue;
    }

    uint8_t detectedAddress = 0;
    if (imuResponds(0x6A)) {
      detectedAddress = 0x6A;
    } else if (imuResponds(0x6B)) {
      detectedAddress = 0x6B;
    }

    if (detectedAddress == 0) {
      Serial.printf("ERROR: No LSM6DS3 detected on MUX channel %u.\n", channel);
      continue;
    }

    imuState[channel].imu = new LSM6DS3(I2C_MODE, detectedAddress);
    imuState[channel].address = detectedAddress;

    if (imuState[channel].imu->begin() != 0) {
      Serial.printf("ERROR: Failed to initialize IMU %u on MUX channel %u.\n",
                    channel, channel);
      delete imuState[channel].imu;
      imuState[channel].imu = nullptr;
      continue;
    }

    imuState[channel].initialized = true;
    imuState[channel].previousMicros = micros();
    Serial.printf("IMU %u ready on MUX channel %u.\n", channel, channel);
  }

  disableMUXChannels();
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

void calibrateGyro(uint8_t channel) {
  IMUState& state = imuState[channel];
  if (!state.initialized) {
    return;
  }

  float sumX = 0.0f;
  float sumY = 0.0f;
  float sumZ = 0.0f;

  for (uint16_t sample = 0; sample < CALIBRATION_SAMPLES; sample++) {
    setMUXChannel(channel);

    sumX += state.imu->readFloatGyroX();
    sumY += state.imu->readFloatGyroY();
    sumZ += state.imu->readFloatGyroZ();

    delay(10);
  }

  disableMUXChannels();

  state.gyroBiasX = sumX / CALIBRATION_SAMPLES;
  state.gyroBiasY = sumY / CALIBRATION_SAMPLES;
  state.gyroBiasZ = sumZ / CALIBRATION_SAMPLES;

  Serial.printf("IMU %u gyro bias: X=%6.3f Y=%6.3f Z=%6.3f deg/s\n",
                channel,
                state.gyroBiasX,
                state.gyroBiasY,
                state.gyroBiasZ);
}

void calibrateAllGyros() {
  Serial.println("Calibrating gyros. Keep the user and all sensors stationary...");

  for (uint8_t channel = 0; channel < IMU_COUNT; channel++) {
    calibrateGyro(channel);
  }

  Serial.println("Gyroscope calibration complete.");
}

void calibrateNeutralPose() {
  Serial.println("Capturing neutral posture. Hold the reference position...");

  for (uint8_t channel = 0; channel < IMU_COUNT; channel++) {
    IMUState& state = imuState[channel];
    if (!state.initialized) {
      continue;
    }

    float pitchSum = 0.0f;
    float rollSum = 0.0f;

    for (uint16_t sample = 0; sample < NEUTRAL_SAMPLES; sample++) {
      setMUXChannel(channel);
      float ax = state.imu->readFloatAccelX();
      float ay = state.imu->readFloatAccelY();
      float az = state.imu->readFloatAccelZ();

      pitchSum += atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / PI;
      rollSum += atan2(ay, az) * 180.0f / PI;
      delay(10);
    }

    disableMUXChannels();
    state.orientation.pitch = pitchSum / NEUTRAL_SAMPLES;
    state.orientation.roll = rollSum / NEUTRAL_SAMPLES;
    state.orientation.yaw = 0.0f;
    state.neutral = state.orientation;
  }

  disableMUXChannels();
  Serial.println("Neutral posture calibration complete.");
}

void resetOrientation() {
  for (uint8_t channel = 0; channel < IMU_COUNT; channel++) {
    imuState[channel].orientation = imuState[channel].neutral;
  }
  Serial.println("Orientation reset to neutral posture.");
}

void updateIMU(uint8_t channel) {
  IMUState& state = imuState[channel];
  if (!state.initialized) {
    return;
  }

  uint32_t now = micros();
  float dt = (now - state.previousMicros) / 1000000.0f;
  state.previousMicros = now;

  if (dt <= 0.0f || dt > 0.1f) {
    dt = SENSOR_INTERVAL_US / 1000000.0f;
  }

  if (!setMUXChannel(channel)) {
    return;
  }

  float ax = state.imu->readFloatAccelX();
  float ay = state.imu->readFloatAccelY();
  float az = state.imu->readFloatAccelZ();
  float gx = state.imu->readFloatGyroX() - state.gyroBiasX;
  float gy = state.imu->readFloatGyroY() - state.gyroBiasY;
  float gz = state.imu->readFloatGyroZ() - state.gyroBiasZ;

  float accelPitch = atan2(-ax,
                           sqrt(ay * ay + az * az)) * 180.0f / PI;
  float accelRoll = atan2(ay, az) * 180.0f / PI;

  state.orientation.pitch =
      FILTER_ALPHA * (state.orientation.pitch + gy * dt) +
      (1.0f - FILTER_ALPHA) * accelPitch;
  state.orientation.roll =
      FILTER_ALPHA * (state.orientation.roll + gx * dt) +
      (1.0f - FILTER_ALPHA) * accelRoll;
  state.orientation.yaw = wrapDegrees(state.orientation.yaw + gz * dt);
}

void printStatus() {
  Serial.println("Posture orientation (degrees)");

  for (uint8_t channel = 0; channel < IMU_COUNT; channel++) {
    IMUState& state = imuState[channel];
    if (!state.initialized) {
      Serial.printf("IMU%u: unavailable\n", channel);
      continue;
    }

    float pitchDeviation = state.orientation.pitch - state.neutral.pitch;
    float rollDeviation = state.orientation.roll - state.neutral.roll;
    float yawDeviation = wrapDegrees(state.orientation.yaw - state.neutral.yaw);

    Serial.printf(
        "IMU%u P=%6.1f R=%6.1f Y=%6.1f | deviation P=%6.1f R=%6.1f Y=%6.1f\n",
        channel,
        state.orientation.pitch,
        state.orientation.roll,
        state.orientation.yaw,
        pitchDeviation,
        rollDeviation,
        yawDeviation);
  }

  if (imuState[0].initialized && imuState[1].initialized) {
    Serial.printf("Lumbar pitch deviation: %6.1f\n",
                  (imuState[1].orientation.pitch - imuState[1].neutral.pitch) -
                  (imuState[0].orientation.pitch - imuState[0].neutral.pitch));
  }
  if (imuState[1].initialized && imuState[2].initialized) {
    Serial.printf("Thoracic pitch deviation: %6.1f\n",
                  (imuState[2].orientation.pitch - imuState[2].neutral.pitch) -
                  (imuState[1].orientation.pitch - imuState[1].neutral.pitch));
  }
  if (imuState[2].initialized && imuState[3].initialized) {
    Serial.printf("Upper pitch deviation: %6.1f\n",
                  (imuState[3].orientation.pitch - imuState[3].neutral.pitch) -
                  (imuState[2].orientation.pitch - imuState[2].neutral.pitch));
  }
  Serial.println();
}

void handleSerialCommands() {
  while (Serial.available() > 0) {
    char command = toupper(Serial.read());
    if (command == '\r' || command == '\n' || command == ' ') {
      continue;
    }

    switch (command) {
      case 'C':
        calibrateAllGyros();
        calibrateNeutralPose();
        break;
      case 'G':
        calibrateAllGyros();
        break;
      case 'N':
        calibrateNeutralPose();
        break;
      case 'R':
        resetOrientation();
        break;
      case 'S':
        streaming = !streaming;
        Serial.printf("Streaming %s.\n", streaming ? "enabled" : "disabled");
        break;
      case 'D':
        printStatus();
        break;
      default:
        Serial.println("Commands: C=calibrate, G=gyro bias, N=neutral pose, R=reset, S=toggle, D=diagnostic");
        break;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n--- Four-Sensor Posture IMU Initialization ---");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  if (!muxResponds()) {
    Serial.printf("ERROR: TCA9548A multiplexer not found at 0x%02X.\n",
                  MUX_ADDRESS);
  } else {
    Serial.printf("TCA9548A multiplexer found at 0x%02X.\n", MUX_ADDRESS);
  }

  disableMUXChannels();
  initializeIMUs();

  calibrateAllGyros();
  calibrateNeutralPose();

  for (uint8_t channel = 0; channel < IMU_COUNT; channel++) {
    imuState[channel].previousMicros = micros();
  }

  Serial.println("Calibration complete.");
  Serial.println("Commands: C=calibrate, G=gyro bias, N=neutral pose, R=reset, S=toggle, D=diagnostic");
}

void loop() {
  uint32_t now = micros();
  static uint32_t previousSensorMicros = 0;

  if (now - previousSensorMicros >= SENSOR_INTERVAL_US) {
    previousSensorMicros = now;

    for (uint8_t channel = 0; channel < IMU_COUNT; channel++) {
      updateIMU(channel);
    }
    disableMUXChannels();
  }

  handleSerialCommands();

  uint32_t nowMillis = millis();
  if (streaming && nowMillis - previousOutputMillis >= OUTPUT_INTERVAL_MS) {
    previousOutputMillis = nowMillis;
    printStatus();
  }
}
