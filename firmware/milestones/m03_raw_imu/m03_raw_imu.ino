#include <Wire.h>

const int MPU_ADDR = 0x68;

// read two bytes and combine them into one signed 16 bit number
int16_t readWord() {
  int hi = Wire.read();
  int lo = Wire.read();
  return (hi << 8) | lo;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin();

  // the sensor starts in sleep mode, writing 0 to PWR_MGMT_1 wakes it
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();
}

void loop() {
  // point at the first data register (ACCEL_XOUT_H)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);

  // read 14 bytes: accel x y z, temperature, gyro x y z
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14);

  int16_t ax = readWord();
  int16_t ay = readWord();
  int16_t az = readWord();
  int16_t temp = readWord();
  int16_t gx = readWord();
  int16_t gy = readWord();
  int16_t gz = readWord();

  Serial.print("ax:"); Serial.print(ax);
  Serial.print(",ay:"); Serial.print(ay);
  Serial.print(",az:"); Serial.print(az);
  Serial.print(",gx:"); Serial.print(gx);
  Serial.print(",gy:"); Serial.print(gy);
  Serial.print(",gz:"); Serial.println(gz);

  delay(100);
}