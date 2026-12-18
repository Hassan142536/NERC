// ===== Read analog pins A0..A7 (Arduino Mega 2560) =====
// Prints the raw 10-bit value (0..1023) of each pin at 115200 baud.

const uint8_t PINS[8] = {A0, A1, A2, A3, A4, A5, A6, A7};

void setup() {
  Serial.begin(115200);
}

void loop() {
  for (uint8_t i = 0; i < 8; i++) {
    Serial.print(analogRead(PINS[i]));
    Serial.print('\t');
  }
  Serial.println();
  delay(50);
}