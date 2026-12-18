#include "BoardSetup.h"

void setup() {
  initializeBoard();
}

void loop() {
  handleSerialInput();
  handleKeypad();

  unsigned long now = millis();
  currentLineMask = readBlackMask(currentLineError);
  sampleJunctionSensor();
  updateWatchdog();
  updateSequence();

  if (telemetryDirty || now - lastTelemetry >= TELEMETRY_INTERVAL_MS) {
    lastTelemetry = now;
    printTelemetry();
  }
  updateDisplays();
}
