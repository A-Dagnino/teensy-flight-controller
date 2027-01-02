#pragma once
#include <Arduino.h>

struct RcData {
  float roll;       // -1 to 1, stick right is +
  float pitch;      // -1 to 1, nose up command is +
  float yaw;        // -1 to 1, clockwise is +
  float throttle;   // 0 to 1
  bool armSwitch;   // true when the arm switch is on
  bool signalOk;    // false when frames stopped arriving
};

extern RcData rc;
extern uint16_t rcRaw[14]; // raw microsecond values, for debugging only

void rcBegin();
void rcUpdate();