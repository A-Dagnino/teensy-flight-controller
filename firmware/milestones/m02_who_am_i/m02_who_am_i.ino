#include <Wire.h>

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin();

  // WHO_AM_I register is 0x75, the MPU6050 should answer 0x68
  Wire.beginTransmission(0x68);
  Wire.write(0x75);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)0x68, (uint8_t)1);
  int id = Wire.read();
  Serial.println(id, HEX);
}

void loop() {}