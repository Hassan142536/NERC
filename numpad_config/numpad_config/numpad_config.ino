/*
  4x4 keypad test v3 - Arduino Mega 2560 (keypad only)

  Wiring as it is actually connected (keypad has 8 pins, no VCC/GND needed).
  The keypad header is plugged in REVERSED relative to D3..D10, i.e. keypad
  pin 1 (R1) is on D10 and pin 8 (C4) is on D3:
    R1 (top row)       -> D10
    R2                 -> D9
    R3                 -> D8
    R4 (bottom row)    -> D7
    C1 (left column)   -> D6
    C2                 -> D5
    C3                 -> D4
    C4 (right column)  -> D3
  (Derived from a test where pressing 1 gave D, 2 gave C, 3 gave B, 4 gave #,
   5 gave 9, 7 gave 0, 9 gave 5, 0 gave 7, # gave 4, D gave 1 - the matrix was
   mirrored along its anti-diagonal.)

  Library (Library Manager): Keypad (by Mark Stanley / Alexander Brevig)
  Serial Monitor: 115200 baud.

  Normal mode (RAW_SCAN 0): prints every key press, hold and release, and
  collects typed characters into a line.  '#' prints the line and clears it,
  '*' just clears it.

  Pin-finder mode (RAW_SCAN 1): no library needed. Press a key and it prints
  which two Mega pins got connected, e.g. "D3 <-> D7". Use it to work out
  which keypad wire is a row and which is a column, then fix the wiring or
  the pin arrays below.  (Expected: key '1' = R1+C1, '2' = R1+C2, '5' = R2+C2 ...)
*/

#define RAW_SCAN 0     // 0 = normal keypad test, 1 = pin-finder mode

#if !RAW_SCAN
#include <Keypad.h>

const byte ROWS = 4, COLS = 4;
char keys[ROWS][COLS] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};
byte rowPins[ROWS] = {10, 9, 8, 7};   // keypad R1, R2, R3, R4
byte colPins[COLS] = {6, 5, 4, 3};    // keypad C1, C2, C3, C4

Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

char    line[21];
uint8_t lineLen = 0;

void keypadEvent(KeypadEvent key) {
  switch (keypad.getState()) {
    case PRESSED:
      Serial.print(F("pressed  "));
      Serial.println(key);
      if (key == '#') {
        line[lineLen] = '\0';
        Serial.print(F("line: "));
        Serial.println(line);
        lineLen = 0;
      } else if (key == '*') {
        lineLen = 0;
        Serial.println(F("line cleared"));
      } else if (lineLen < sizeof(line) - 1) {
        line[lineLen++] = key;
      }
      break;
    case HOLD:
      Serial.print(F("hold     "));
      Serial.println(key);
      break;
    case RELEASED:
      Serial.print(F("released "));
      Serial.println(key);
      break;
    default:
      break;
  }
}

void setup() {
  Serial.begin(115200);
  keypad.setDebounceTime(10);   // ms
  keypad.setHoldTime(800);      // ms before HOLD fires
  keypad.addEventListener(keypadEvent);
  Serial.println(F("Keypad ready. Press keys..."));
}

void loop() {
  keypad.getKey();   // events are handled in keypadEvent()
}

#else  // ---------------- pin-finder mode ----------------

const byte PINS[8] = {3, 4, 5, 6, 7, 8, 9, 10};

void setup() {
  Serial.begin(115200);
  for (byte i = 0; i < 8; i++) pinMode(PINS[i], INPUT_PULLUP);
  Serial.println(F("Pin finder: press one key at a time..."));
}

void loop() {
  bool any = false;
  for (byte i = 0; i < 8; i++) {
    pinMode(PINS[i], OUTPUT);
    digitalWrite(PINS[i], LOW);
    delayMicroseconds(50);
    for (byte j = i + 1; j < 8; j++) {
      if (digitalRead(PINS[j]) == LOW) {
        Serial.print(F("D")); Serial.print(PINS[i]);
        Serial.print(F(" <-> D")); Serial.println(PINS[j]);
        any = true;
      }
    }
    pinMode(PINS[i], INPUT_PULLUP);
  }
  if (any) delay(250);
}
#endif
