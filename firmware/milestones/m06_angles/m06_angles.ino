#include "IMU.h"

const unsigned long LOOP_US = 1000; // 1 kHz
const float TAU = 0.5;              // seconds the gyro is trusted before the accelerometer takes over

float rollAcc = 0;
float pitchAcc = 0;
float rollGyro = 0;
float pitchGyro = 0;
float roll = 0;
float pitch = 0;

unsigned long lastLoop = 0;
unsigned long lastPrint = 0;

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


  // start every estimate from the accelerometer angle
  imuRead();
  rollAcc = atan2f(imu.ay, imu.az) * RAD_TO_DEG;
  pitchAcc = atan2f(imu.ax, sqrtf(imu.ay * imu.ay + imu.az * imu.az)) * RAD_TO_DEG;
  rollGyro = rollAcc;
  pitchGyro = pitchAcc;
  roll = rollAcc;
  pitch = pitchAcc;

  lastLoop = micros();
}

void loop() {
  // hold a fixed loop rate
  while (micros() - lastLoop < LOOP_US) {}
  unsigned long now = micros();
  float dt = (now - lastLoop) * 1e-6f; // seconds
  lastLoop = now;

  if (!imuRead()) {
    return;
  }
  
  // angles from gravity direction
  rollAcc = atan2f(imu.ay, imu.az) * RAD_TO_DEG;
  pitchAcc = atan2f(imu.ax, sqrtf(imu.ay * imu.ay + imu.az * imu.az)) * RAD_TO_DEG;

  // body rates in our convention (nose up is positive pitch)
  float rollRate = imu.gx;
  float pitchRate = -imu.gy;

  // gyro only, for comparison, this one drifts
  rollGyro += rollRate * dt;
  pitchGyro += pitchRate * dt;

  // theta = alpha * theta_gyro + (1-alpha) * theta_accel
  // theta_gyro = theta_pevious + angle_rate * time
  // complementary filter
  float alpha = TAU / (TAU + dt);
  roll = alpha * (roll + rollRate * dt) + (1.0f - alpha) * rollAcc;
  pitch = alpha * (pitch + pitchRate * dt) + (1.0f - alpha) * pitchAcc;

  // print every 50 ms
  if (millis() - lastPrint >= 50) {
    lastPrint = millis();
    Serial.print("roll_acc:"); Serial.print(rollAcc, 2);
    Serial.print(",roll_gyro:"); Serial.print(rollGyro, 2);
    Serial.print(",roll:"); Serial.print(roll, 2);
    Serial.print(",pitch:"); Serial.print(pitch, 2);
    Serial.print(",dt_us:"); Serial.println(dt * 1e6f, 0);
 
  }
}