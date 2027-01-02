#include "IMU.h"
#include <Wire.h>

// Public data (declared extern in IMU.h)
ImuData imu;

// Private configuration constants

// MPU6050 address and identity check
static const uint8_t MPU_ADDR = 0x68;
static const uint8_t WHO_AM_I = 0x75;
static const uint8_t WHO_AM_I_EXPECTED = 0x68;

// Register addresses
static const uint8_t PWR_MGMT_1 = 0x6B;
static const uint8_t CONFIG = 0x1A;
static const uint8_t GYRO_CONFIG = 0x1B;
static const uint8_t ACCEL_CONFIG = 0x1C;
static const uint8_t ACCEL_XOUT_H = 0x3B;

// PWR_MGMT_1: SLEEP is bit 6, CLKSEL is bits 2:0
static const uint8_t SLEEP_BIT = 6;
static const uint8_t CLKSEL_PLL_XGYRO = 1; // gyro-referenced clock, steadier than the internal one
static const uint8_t PWR_MGMT_1_VALUE = (0 << SLEEP_BIT) | CLKSEL_PLL_XGYRO;

// CONFIG: DLPF_CFG is bits 2:0 (names show the accel bandwidth, gyro is slightly different)
static const uint8_t DLPF_260HZ = 0; // gyro 256 Hz, gyro rate 8 kHz
static const uint8_t DLPF_184HZ = 1; // gyro 188 Hz
static const uint8_t DLPF_94HZ  = 2; // gyro 98 Hz
static const uint8_t DLPF_44HZ  = 3; // gyro 42 Hz
static const uint8_t DLPF_21HZ  = 4; // gyro 20 Hz
static const uint8_t DLPF_10HZ  = 5; // gyro 10 Hz
static const uint8_t DLPF_5HZ   = 6; // gyro 5 Hz

static const uint8_t DLPF_CFG = DLPF_94HZ;
static const uint8_t CONFIG_VALUE = DLPF_CFG;

// GYRO_CONFIG and ACCEL_CONFIG: range select is bits 4:3
static const uint8_t FS_SHIFT = 3;
static const uint8_t GYRO_FS = 1;   // 0=250, 1=500, 2=1000, 3=2000 dps
static const uint8_t ACCEL_FS = 1;  // 0=2, 1=4, 2=8, 3=16 g
static const uint8_t GYRO_CONFIG_VALUE = (GYRO_FS << FS_SHIFT);
static const uint8_t ACCEL_CONFIG_VALUE = (ACCEL_FS << FS_SHIFT);

// Refuse to compile if a range value is out of bounds
static_assert(GYRO_FS <= 3, "GYRO_FS must be 0 to 3");
static_assert(ACCEL_FS <= 3, "ACCEL_FS must be 0 to 3");

// Sensitivity lookup tables
static const float GYRO_SENSITIVITY[] = {
  131.0f, 65.5f, 32.8f, 16.4f
};

static const float ACCEL_SENSITIVITY[] = {
  16384.0f, 8192.0f, 4096.0f, 2048.0f
};

// Sensitivity follows the range choice automatically
static const float GYRO_LSB_PER_DPS = GYRO_SENSITIVITY[GYRO_FS];
static const float ACCEL_LSB_PER_G = ACCEL_SENSITIVITY[ACCEL_FS];

// Number of samples averaged for the gyro offset
static const int CAL_SAMPLES = 2000;

// Private variables

// Raw sensor counts
static int16_t rawAx, rawAy, rawAz, rawGx, rawGy, rawGz;

// Gyroscope calibration offsets (raw counts)
static float gxOff = 0;
static float gyOff = 0;
static float gzOff = 0;

// Private helper functions

static int16_t readWord() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

static void writeRegister(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

static uint8_t readRegister(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1) != 1) {
    return 0xFF;
  }
  return Wire.read();
}

// returns false if the sensor did not send all 14 bytes
static bool readRawIMU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(ACCEL_XOUT_H);
  Wire.endTransmission(false);

  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) {
    return false;
  }

  rawAx = readWord();
  rawAy = readWord();
  rawAz = readWord();

  readWord(); // temperature, skipped

  rawGx = readWord();
  rawGy = readWord();
  rawGz = readWord();

  return true;
}

// Public IMU functions

// returns false if the sensor does not answer as an MPU6050
bool imuBegin() {
  Wire.begin();
  Wire.setClock(400000);

  if (readRegister(WHO_AM_I) != WHO_AM_I_EXPECTED) {
    return false;
  }
  writeRegister(PWR_MGMT_1, PWR_MGMT_1_VALUE);      // wake up
  writeRegister(GYRO_CONFIG, GYRO_CONFIG_VALUE);    // range set by GYRO_FS
  writeRegister(ACCEL_CONFIG, ACCEL_CONFIG_VALUE);  // range set by ACCEL_FS
  writeRegister(CONFIG, CONFIG_VALUE);              // low pass filter set by DLPF_CFG
  delay(100);

  return true;
}

// board must be still, returns false if too many reads failed
bool imuCalibrate() {
  float sumX = 0;
  float sumY = 0;
  float sumZ = 0;
  int good = 0;

  for (int i = 0; i < CAL_SAMPLES; i++) {
    if (readRawIMU()) {
      sumX += rawGx;
      sumY += rawGy;
      sumZ += rawGz;
      good++;
    }
    delay(1);
  }

  if (good < CAL_SAMPLES * 0.95f) {
    return false;
  }
  gxOff = sumX / good;
  gyOff = sumY / good;
  gzOff = sumZ / good;
  return true;
}

// on failure the previous imu values are left unchanged
bool imuRead() {
  if (!readRawIMU()) {
    return false;
  }
  
  // Gyroscope: raw counts to degrees/second
  imu.gx = (rawGx - gxOff) / GYRO_LSB_PER_DPS;
  imu.gy = (rawGy - gyOff) / GYRO_LSB_PER_DPS;
  imu.gz = (rawGz - gzOff) / GYRO_LSB_PER_DPS;

  // Accelerometer: raw counts to g
  imu.ax = rawAx / ACCEL_LSB_PER_G;
  imu.ay = rawAy / ACCEL_LSB_PER_G;
  imu.az = rawAz / ACCEL_LSB_PER_G;

  return true;
}