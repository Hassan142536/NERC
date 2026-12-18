#include <Arduino.h>
#include <U8g2lib.h>

const uint8_t IR_SENSOR_PIN = 18;
const uint8_t IR_ACTIVE_LEVEL = HIGH;  // Inverted so the black junction triggers detection.
const unsigned long DEBOUNCE_MS = 30;
const unsigned long DISPLAY_INTERVAL_MS = 100;

// 0.96-inch SSD1306 OLED: SDA D37, SCL D36.
U8G2_SSD1306_128X64_NONAME_1_SW_I2C oled(
  U8G2_R0, 36, 37, U8X8_PIN_NONE
);

bool stableActive = false;
bool lastRawActive = false;
unsigned long lastRawChange = 0;
unsigned long eventCount = 0;
unsigned long lastDisplay = 0;

void sampleSensor() {
  unsigned long now = millis();
  bool rawActive = digitalRead(IR_SENSOR_PIN) == IR_ACTIVE_LEVEL;

  if (rawActive != lastRawActive) {
    lastRawActive = rawActive;
    lastRawChange = now;
  }

  if (now - lastRawChange >= DEBOUNCE_MS &&
      stableActive != lastRawActive) {
    stableActive = lastRawActive;
    if (stableActive) {
      eventCount++;
      Serial.print(F("Detection count: "));
      Serial.println(eventCount);
    }
  }
}

void drawScreen() {
  bool activeFrame = stableActive;
  unsigned long countFrame = eventCount;
  char countLine[24];
  snprintf(countLine, sizeof(countLine), "Count: %lu", countFrame);

  oled.firstPage();
  do {
    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(0, 12, "IR JUNCTION COUNTER");
    oled.drawStr(0, 30, activeFrame ? "Sensor: DETECTED" : "Sensor: CLEAR");
    oled.drawStr(0, 48, countLine);
    oled.drawStr(0, 60, "D18 input");

    // Keep sampling between OLED pages so display updates don't miss events.
    sampleSensor();
  } while (oled.nextPage());
}

void setup() {
  Serial.begin(115200);
  pinMode(IR_SENSOR_PIN, INPUT);

  bool initialActive = digitalRead(IR_SENSOR_PIN) == IR_ACTIVE_LEVEL;
  stableActive = initialActive;
  lastRawActive = initialActive;
  lastRawChange = millis();

  oled.begin();
  Serial.println(F("IR junction counter ready."));
}

void loop() {
  sampleSensor();

  unsigned long now = millis();
  if (now - lastDisplay >= DISPLAY_INTERVAL_MS) {
    lastDisplay = now;
    drawScreen();
  }
}