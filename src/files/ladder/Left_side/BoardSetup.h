#ifndef LEFT_SIDE_BOARD_SETUP_H
#define LEFT_SIDE_BOARD_SETUP_H

#include "SerialProtocol.h"

void initializeBoard() {
  Serial.begin(115200);
  loadSettings();
  pinMode(JUNCTION_PIN, INPUT);
  keypad.setDebounceTime(KEYPAD_DEBOUNCE_MS);

  const uint8_t motorPins[] = {
    LEFT_RPWM, LEFT_LPWM, LEFT_REN, LEFT_LEN,
    RIGHT_RPWM, RIGHT_LPWM, RIGHT_REN, RIGHT_LEN
  };
  for (uint8_t i = 0; i < sizeof(motorPins); i++) {
    pinMode(motorPins[i], OUTPUT);
    digitalWrite(motorPins[i], LOW);
  }
  stopMotors();
  oledCount.begin();
  oledTask.begin();

  bool initialJunctionActive = digitalRead(JUNCTION_PIN) == JUNCTION_ACTIVE_LEVEL;
  stableJunctionActive = initialJunctionActive;
  rawJunctionActive = initialJunctionActive;
  rawJunctionChangedAt = millis();
  drawCountDisplay();
  drawTaskDisplay();

  Serial.println(F("Initializing MPU6050 on SDA D39 / SCL D38."));
  imuReady = initializeImu();
  if (imuReady) imuReady = calibrateImu();
  startupCalibrationActive = false;
  Serial.println(imuReady
    ? F("MPU6050 calibrated.")
    : F("MPU6050 unavailable; turns disabled."));
  lastCountDisplay = millis();
  lastTaskDisplay = lastCountDisplay - DISPLAY_REFRESH_MS;
  junctionCountDisplayDirty = false;
  lastTelemetry = millis();
  Serial.println(F("Left_side sequence follower ready at 115200 baud."));
  printTaskSequence();
}

#endif
