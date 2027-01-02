#include "Receiver.h"

RcData rc;
uint16_t rcRaw[14];

// Channel map, replace after the stick test
static const int CH_ROLL = 0;
static const int CH_PITCH = 1;
static const int CH_THROTTLE = 2;
static const int CH_YAW = 3;
static const int CH_ARM = 4;

// Measured stick limits in microseconds, replace after the stick test
//static const int RC_MIN = 1000;
//static const int RC_CENTER = 1500;
//static const int RC_MAX = 2000;

// Innermost measured ends, so every stick reaches full scale
static const int RC_MIN = 1008;
static const int RC_CENTER = 1500;
static const int RC_MAX = 1993;

// Signs, set after checking stick directions
// forward stick should give a nose down (negative) pitch command
static const float PITCH_SIGN = -1.0f;
static const float YAW_SIGN = 1.0f;

static const float DEADBAND = 0.04f;
static const unsigned long TIMEOUT_MS = 100;
static const int ARM_THRESHOLD = 1500;

static uint8_t frame[32];
static uint8_t frameIdx = 0;
static unsigned long lastFrame = 0;

// stick to -1..1 with a deadband around center
static float normalizeStick(uint16_t us) {
  float value = 0.0f;
  if (us >= RC_CENTER) {
    value = (float)(us - RC_CENTER) / (float)(RC_MAX - RC_CENTER);
  } else {
    value = -(float)(RC_CENTER - us) / (float)(RC_CENTER - RC_MIN);
  }

  float magnitude = fabsf(value);
  if (magnitude < DEADBAND) {
    return 0.0f;
  }

  // rescale so the output starts from 0 right after the deadband
  magnitude = (magnitude - DEADBAND) / (1.0f - DEADBAND);
  if (magnitude > 1.0f) {
    magnitude = 1.0f;
  }

  if (value > 0.0f) {
    return magnitude;
  }
  return -magnitude;
}

static float normalizeThrottle(uint16_t us) {
  float value = (float)(us - RC_MIN) / (float)(RC_MAX - RC_MIN);
  return constrain(value, 0.0f, 1.0f);
}

// no signal: hand out zero sticks, zero throttle and arm switch off
static void setSafeDefaults() {
  rc.roll = 0.0f;
  rc.pitch = 0.0f;
  rc.yaw = 0.0f;
  rc.throttle = 0.0f;
  rc.armSwitch = false;
  rc.signalOk = false;
}

// checks the checksum and channel ranges, fills rcRaw only if the frame is good
static bool decodeFrame() {
  uint16_t sum = 0xFFFF;
  for (int i = 0; i < 30; i++) {
    sum -= frame[i];
  }
  uint16_t rxSum = frame[30] | (frame[31] << 8);
  if (sum != rxSum) {
    return false;
  }

  uint16_t values[14];
  for (int i = 0; i < 14; i++) {
    values[i] = frame[2 + i * 2] | (frame[3 + i * 2] << 8);
  }

  // only check the channels in use
  for (int i = 0; i < 6; i++) {
    if (values[i] < 900 || values[i] > 2100) {
      return false;
    }
  }

  for (int i = 0; i < 14; i++) {
    rcRaw[i] = values[i];
  }
  return true;
}

void rcBegin() {
  Serial1.begin(115200);
  setSafeDefaults();
}

void rcUpdate() {
  while (Serial1.available()) {
    uint8_t rxByte = Serial1.read();

    // frame starts with 0x20 (length) then 0x40 (channel data command)
    if (frameIdx == 0) {
      if (rxByte != 0x20) {
        continue;
      }
    } else if (frameIdx == 1) {
      if (rxByte != 0x40) {
        // a second 0x20 may be the real start, so keep waiting at index 1
        if (rxByte != 0x20) {
          frameIdx = 0;
        }
        continue;
      }
    }

    frame[frameIdx] = rxByte;
    frameIdx++;

    if (frameIdx == 32) {
      frameIdx = 0;
      if (decodeFrame()) {
        lastFrame = millis();
      }
    }
  }

  bool signalOk = (lastFrame != 0) && ((millis() - lastFrame) < TIMEOUT_MS);
  if (!signalOk) {
    setSafeDefaults();
    return;
  }

  rc.roll = normalizeStick(rcRaw[CH_ROLL]);
  rc.pitch = PITCH_SIGN * normalizeStick(rcRaw[CH_PITCH]);
  rc.yaw = YAW_SIGN * normalizeStick(rcRaw[CH_YAW]);
  rc.throttle = normalizeThrottle(rcRaw[CH_THROTTLE]);
  rc.armSwitch = rcRaw[CH_ARM] > ARM_THRESHOLD;
  rc.signalOk = true;
}