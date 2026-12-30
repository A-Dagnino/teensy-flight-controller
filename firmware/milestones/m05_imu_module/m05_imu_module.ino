#include "IMU.h"

void setup() {
  Serial.begin(115200);
  delay(1000);

  if (!imuBegin()) {
    Serial.println("IMU not found, check wiring");
    while (true) {}
  }

  Serial.println("Calibrating gyro, keep the board still...");
  if (!imuCalibrate()) {
    Serial.println("Calibration failed, check wiring");
    while (true) {}
  }
  Serial.println("Done");
}

void loop() {
  if (!imuRead()) {
    Serial.println("IMU read failed");
    delay(50);
    return;
  }
  
  imuRead();

  float mag = sqrt(imu.ax * imu.ax + imu.ay * imu.ay + imu.az * imu.az);

  Serial.print("gx:"); Serial.print(imu.gx, 2);
  Serial.print(",gy:"); Serial.print(imu.gy, 2);
  Serial.print(",gz:"); Serial.print(imu.gz, 2);

  Serial.print(",ax:"); Serial.print(imu.ax, 3);
  Serial.print(",ay:"); Serial.print(imu.ay, 3);
  Serial.print(",az:"); Serial.print(imu.az, 3);

  Serial.print(",mag:"); Serial.println(mag, 3);

  delay(50);
}