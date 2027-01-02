#include "Receiver.h"

const int MOTOR_PIN = 2;
const int PWM_HZ = 2000;

// OneShot125 pulse widths in microseconds
const float PULSE_MIN = 125.0f;
const float PULSE_MAX = 250.0f;

const float THROTTLE_CAP = 0.20f;

// lowest command that spins smoothly, tune on the bench
const float IDLE_COMMAND = 0.06f;

// true only while calibrating the ESC
const bool CALIBRATE = false;

bool armed = false;
bool lastSwitch = true;
unsigned long lastPrint = 0;

// command is 0 to 1
void writeMotor(float command) {
  command = constrain(command, 0.0f, 1.0f);
  float us = PULSE_MIN + command * (PULSE_MAX - PULSE_MIN);
  int duty = (int)(us * PWM_HZ * 4095.0f / 1000000.0f);
  analogWrite(MOTOR_PIN, duty);
}

void setup() {
  Serial.begin(115200);
  analogWriteResolution(12);
  analogWriteFrequency(MOTOR_PIN, PWM_HZ);
  writeMotor(0.0f);
  rcBegin();
}

void loop() {
  rcUpdate();
  float command = 0.0f;

  if (CALIBRATE) {
    // full stick range, no cap
    command = rc.throttle;
  } else {
    // arm only when the switch is flipped on with throttle low
    if (rc.armSwitch && !lastSwitch && rc.throttle < 0.05f) {
      armed = true;
    }
    if (!rc.armSwitch || !rc.signalOk) {
      armed = false;
    }
    if (rc.signalOk) {
      lastSwitch = rc.armSwitch;
    }
    if (armed && rc.throttle > 0.03f) {
      command = IDLE_COMMAND + rc.throttle * (THROTTLE_CAP - IDLE_COMMAND);
    }
  }

  writeMotor(command);

  if (millis() - lastPrint >= 100) {
    lastPrint = millis();
    Serial.print("armed ");
    Serial.print(armed);
    Serial.print("  command ");
    Serial.println(command);
  }
}