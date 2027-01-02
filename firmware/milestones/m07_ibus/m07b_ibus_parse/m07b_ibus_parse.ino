uint8_t buffer[32];
uint8_t idx = 0;
uint16_t channel[14];
unsigned long lastFrame = 0;
unsigned long lastPrint = 0;
unsigned long goodFrames = 0;
unsigned long badFrames = 0;

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200);
}

void loop() {
  while (Serial1.available()) {
    uint8_t b = Serial1.read();

    // wait for the header 0x20 0x40
    if (idx == 0 && b != 0x20) {
      continue;
    }
    if (idx == 1 && b != 0x40) {
      idx = 0;
      continue;
    }

    buffer[idx] = b;
    idx++;

    if (idx == 32) {
      idx = 0;
      // check sum 
      uint16_t sum = 0xFFFF;
      for (int i = 0; i < 30; i++) {
        sum -= buffer[i];
      }
      uint16_t rxSum = buffer[30] | (buffer[31] << 8);
      if (sum == rxSum) {
        for (int i = 0; i < 14; i++) {
          channel[i] = buffer[2 + i * 2] | (buffer[3 + i * 2] << 8);
        }
        lastFrame = millis();
        goodFrames++;
      } else {
        badFrames++;
      }
    }
  }

  // print every 50 ms
  if (millis() - lastPrint >= 50) {
    lastPrint = millis();
    for (int i = 0; i < 6; i++) {
      Serial.print("ch");
      Serial.print(i + 1);
      Serial.print(":");
      Serial.print(channel[i]);
      Serial.print(",");
    }
    Serial.print("age_ms:"); Serial.print(millis() - lastFrame);
    Serial.print(",good:"); Serial.print(goodFrames);
    Serial.print(",bad:"); Serial.println(badFrames);
  }
}