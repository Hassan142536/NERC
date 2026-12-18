#ifndef LEFT_SIDE_SERIAL_PROTOCOL_H
#define LEFT_SIDE_SERIAL_PROTOCOL_H

#include "TaskExecutor.h"

void printTelemetry() {
  Serial.print(F("@T,"));
  Serial.print(junctionCount);
  Serial.print(',');
  Serial.print(runActive ? 1 : 0);
  Serial.print(',');
  Serial.print(currentLeftSpeed);
  Serial.print(',');
  Serial.print(currentRightSpeed);
  Serial.print(',');
  Serial.print(currentLineError);
  Serial.print(',');
  Serial.print(currentLineMask);
  Serial.print(',');
  Serial.print(baseLeftPwm);
  Serial.print(',');
  Serial.print(baseRightPwm);
  Serial.print(',');
  Serial.print(blackThreshold);
  Serial.print(',');
  Serial.print(blackIsHigh ? 1 : 0);
  Serial.print(',');
  Serial.print(runActive ? currentStep + 1 : 0);
  Serial.print(',');
  Serial.print(TASK_COUNT);
  Serial.print(',');
  Serial.print(yawAngle, 1);
  Serial.print(',');
  Serial.print(imuReady ? 1 : 0);
  Serial.print(',');
  Serial.println(stableJunctionActive ? 1 : 0);

  Serial.print(F("@S,"));
  Serial.print(blackThreshold);
  Serial.print(',');
  Serial.print(blackIsHigh ? 1 : 0);
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    Serial.print(',');
    Serial.print(rawSensorValues[i]);
  }
  Serial.println();
  telemetryDirty = false;
}

void printTaskSequence() {
  Serial.print(F("@Q,"));
  Serial.print(TASK_COUNT);
  for (uint8_t i = 0; i < TASK_COUNT; i++) {
    Serial.print(',');
    if (task[i] == TASK_LFR) Serial.print(F("LFR"));
    else if (task[i] == TASK_RT) Serial.print(F("RT"));
    else if (task[i] == TASK_LT) Serial.print(F("LT"));
    Serial.print(',');
    Serial.print(val[i]);
  }
  Serial.println();
}

bool parseNumber(char *token, long minimum, long maximum, long &value) {
  if (!token) return false;
  char *end;
  long parsed = strtol(token, &end, 10);
  if (end == token || *end != '\0' || parsed < minimum || parsed > maximum) return false;
  value = parsed;
  return true;
}

bool hasNoMoreFields() {
  return strtok(NULL, ",") == NULL;
}

void handleCommand(char *line) {
  char *command = strtok(line, ",");
  if (!command) return;

  if (strcmp(command, "CONFIG") == 0) {
    char *leftToken = strtok(NULL, ",");
    char *rightToken = strtok(NULL, ",");
    char *thresholdToken = strtok(NULL, ",");
    char *polarityToken = strtok(NULL, ",");
    long left, right, threshold, polarity;
    if (runActive || !parseNumber(leftToken, 0, 255, left) ||
        !parseNumber(rightToken, 0, 255, right) ||
        !parseNumber(thresholdToken, 0, 1023, threshold) ||
        !parseNumber(polarityToken, 0, 1, polarity) || !hasNoMoreFields()) {
      Serial.println(runActive ? F("@ERR,STOP_BEFORE_CONFIG")
                               : F("@ERR,CONFIG_FORMAT_OR_RANGE"));
      return;
    }
    baseLeftPwm = (uint8_t)left;
    baseRightPwm = (uint8_t)right;
    blackThreshold = (uint16_t)threshold;
    blackIsHigh = polarity == 1;
    saveSettings();
    Serial.println(F("@ACK,CONFIG_SAVED"));
  } else if (strcmp(command, "LADDER") == 0 ||
             strcmp(command, "DEPLOY") == 0) {
    Serial.println(F("@ERR,SEQUENCE_IS_HARDCODED"));
  } else if (strcmp(command, "RUN") == 0 && hasNoMoreFields()) {
    beginSequence(false);
  } else if (strcmp(command, "STOP") == 0 && hasNoMoreFields()) {
    runActive = false;
    turnActive = false;
    localKeypadRun = false;
    stopMotors();
    Serial.println(F("@ACK,STOP"));
  } else if ((strcmp(command, "GET") == 0 ||
              strcmp(command, "TASKS") == 0) && hasNoMoreFields()) {
    printTaskSequence();
  } else if (strcmp(command, "HEARTBEAT") == 0 && hasNoMoreFields()) {
    if (runActive && !localKeypadRun) lastRunHeartbeat = millis();
  } else if (strcmp(command, "BLANK_EEPROM") == 0 && hasNoMoreFields()) {
    if (runActive) {
      Serial.println(F("@ERR,STOP_BEFORE_EEPROM_BLANK"));
      return;
    }
    if (!blankEEPROM()) {
      Serial.println(F("@ERR,EEPROM_ERASE_VERIFY_FAILED"));
      return;
    }
    baseLeftPwm = DEFAULT_LEFT_PWM;
    baseRightPwm = DEFAULT_RIGHT_PWM;
    blackThreshold = DEFAULT_BLACK_THRESHOLD;
    blackIsHigh = DEFAULT_BLACK_IS_HIGH;
    currentStep = 0;
    setJunctionCount(0);
    hasCountedJunction = false;
    localKeypadRun = false;
    Serial.print(F("@ACK,EEPROM_BLANKED,"));
    Serial.println(EEPROM.length());
    printTaskSequence();
    printTelemetry();
  } else {
    Serial.println(F("@ERR,UNKNOWN_COMMAND"));
  }
}

void handleSerialInput() {
  while (Serial.available()) {
    char incoming = (char)Serial.read();
    if (incoming == '\r') continue;
    if (incoming == '\n') {
      if (serialCommandOverflow) Serial.println(F("@ERR,COMMAND_TOO_LONG"));
      else if (serialCommandLength > 0) {
        serialCommandBuffer[serialCommandLength] = '\0';
        handleCommand(serialCommandBuffer);
      }
      serialCommandLength = 0;
      serialCommandOverflow = false;
    } else if (!serialCommandOverflow &&
               serialCommandLength < sizeof(serialCommandBuffer) - 1) {
      serialCommandBuffer[serialCommandLength++] = incoming;
    } else {
      serialCommandOverflow = true;
    }
  }
}

void updateWatchdog() {
  if (runActive && !localKeypadRun &&
      millis() - lastRunHeartbeat > DRIVE_TIMEOUT_MS) {
    failRun(F("HEARTBEAT_TIMEOUT"));
  }
}

#endif
