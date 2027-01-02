unsigned long lastByte = 0;

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200);
}

void loop() {
  while (Serial1.available()) {
    // a gap of more than 1 ms means a new frame started
    uint8_t b = Serial1.read();
    if (b == 0x20) Serial.println();
    lastByte = micros();

    if (b < 16) Serial.print("0");
    Serial.print(b, HEX);
    Serial.print(" ");
  }
}