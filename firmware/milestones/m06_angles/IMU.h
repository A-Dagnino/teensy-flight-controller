#pragma once
#include <Arduino.h>

// Data type ImuData
struct ImuData {
  float gx, gy, gz; // deg/s
  float ax, ay, az; // g
};

extern ImuData imu;

bool imuBegin();
bool imuCalibrate();
bool imuRead();