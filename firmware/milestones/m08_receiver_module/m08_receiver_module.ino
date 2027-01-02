#include "Receiver.h"

unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  rcBegin();
}

void loop() {
  rcUpdate();

  // print every 50 ms
  if (millis() - lastPrint >= 50) {
    lastPrint = millis();
    Serial.print("roll:"); Serial.print(rc.roll, 2);
    Serial.print(",pitch:"); Serial.print(rc.pitch, 2);
    Serial.print(",yaw:"); Serial.print(rc.yaw, 2);
    Serial.print(",throttle:"); Serial.print(rc.throttle, 2);
    Serial.print(",arm:"); Serial.print(rc.armSwitch);
    Serial.print(",ok:"); Serial.println(rc.signalOk);
  }
}