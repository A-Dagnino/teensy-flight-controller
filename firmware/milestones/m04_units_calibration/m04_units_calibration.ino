#include <Wire.h>

// MPU6050 address
const int MPU_ADDR = 0x68;

// Register addresses
const uint8_t PWR_MGMT_1 = 0x6B;
const uint8_t CONFIG = 0x1A;
const uint8_t GYRO_CONFIG = 0x1B;
const uint8_t ACCEL_CONFIG = 0x1C;

// PWR_MGMT_1: SLEEP is bit 6, CLKSEL is bits 2:0
const uint8_t SLEEP_BIT = 6;
const uint8_t CLKSEL_PLL_XGYRO = 1;
const uint8_t PWR_MGMT_1_VALUE = (0 << SLEEP_BIT) | CLKSEL_PLL_XGYRO;

// CONFIG: DLPF_CFG is bits 2:0
const uint8_t DLPF_260HZ = 0;
const uint8_t DLPF_184HZ = 1;
const uint8_t DLPF_94HZ  = 2;
const uint8_t DLPF_44HZ  = 3;
const uint8_t DLPF_21HZ  = 4;
const uint8_t DLPF_10HZ  = 5;
const uint8_t DLPF_5HZ   = 6;

const uint8_t DLPF_CFG = DLPF_94HZ;

const uint8_t CONFIG_VALUE = DLPF_CFG;

// GYRO_CONFIG and ACCEL_CONFIG: range select is bits 4:3
const uint8_t FS_SHIFT = 3;
const uint8_t GYRO_FS = 1;   // 0=250, 1=500, 2=1000, 3=2000 dps
const uint8_t ACCEL_FS = 1;  // 0=2, 1=4, 2=8, 3=16 g
const uint8_t GYRO_CONFIG_VALUE = (GYRO_FS << FS_SHIFT);
const uint8_t ACCEL_CONFIG_VALUE = (ACCEL_FS << FS_SHIFT);

// Sensitivity lookup tables
const float GYRO_SENSITIVITY[] = {
  131.0, 65.5, 32.8, 16.4
};

const float ACCEL_SENSITIVITY[] = {
  16384.0, 8192.0, 4096.0, 2048.0
};

// Automatically select sensitivity
const float GYRO_LSB_PER_DPS = GYRO_SENSITIVITY[GYRO_FS];
const float ACCEL_LSB_PER_G = ACCEL_SENSITIVITY[ACCEL_FS];

int16_t ax, ay, az, gx, gy, gz;
// tack offsets
float gxOff = 0;
float gyOff = 0;
float gzOff = 0;

int16_t readWord() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (hi << 8) | lo;
}

void writeRegister(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void readIMU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14);
  ax = readWord();
  ay = readWord();
  az = readWord();
  readWord(); // temperature, skipped
  gx = readWord();
  gy = readWord();
  gz = readWord();
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin();

  // Wire.setClock(400000);
  // delay(250);
  
  writeRegister(PWR_MGMT_1, PWR_MGMT_1_VALUE); // wake up
  writeRegister(GYRO_CONFIG, GYRO_CONFIG_VALUE);// range set bu GYRO_FS
  writeRegister(ACCEL_CONFIG, ACCEL_CONFIG_VALUE); // range set by ACCEL_FS
  writeRegister(CONFIG, CONFIG_VALUE); // low pass filter, set by DLPF
  delay(100);

  Serial.println("Calibrating gyro, keep the board still...");
  float sumX = 0;
  float sumY = 0;
  float sumZ = 0;
  for (int i = 0; i < 2000; i++) {
    readIMU();
    sumX += gx;
    sumY += gy;
    sumZ += gz;
    delay(1);
  }
  gxOff = sumX / 2000.0;
  gyOff = sumY / 2000.0;
  gzOff = sumZ / 2000.0;
  Serial.println("Done");
}

void loop() {
  readIMU();

  float gxDps = (gx - gxOff) / GYRO_LSB_PER_DPS;
  float gyDps = (gy - gyOff) / GYRO_LSB_PER_DPS;
  float gzDps = (gz - gzOff) / GYRO_LSB_PER_DPS;
  float axG = ax / ACCEL_LSB_PER_G;
  float ayG = ay / ACCEL_LSB_PER_G;
  float azG = az / ACCEL_LSB_PER_G;
  float mag = sqrt(axG * axG + ayG * ayG + azG * azG);

  Serial.print("gx:"); Serial.print(gxDps, 2);
  Serial.print(",gy:"); Serial.print(gyDps, 2);
  Serial.print(",gz:"); Serial.print(gzDps, 2);
  Serial.print(",ax:"); Serial.print(axG, 3);
  Serial.print(",ay:"); Serial.print(ayG, 3);
  Serial.print(",az:"); Serial.print(azG, 3);
  Serial.print(",mag:"); Serial.println(mag, 3);

  delay(50);
}