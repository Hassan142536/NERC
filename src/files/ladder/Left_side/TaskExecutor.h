#ifndef LEFT_SIDE_TASK_EXECUTOR_H
#define LEFT_SIDE_TASK_EXECUTOR_H

#include "EepromStorage.h"
#include "LineFollower.h"
#include "Turning.h"
#include "OledCounterFeedback.h"

void failRun(const __FlashStringHelper *reason) {
  runActive = false;
  turnActive = false;
  localKeypadRun = false;
  stopMotors();
  Serial.print(F("@ERR,"));
  Serial.println(reason);
}

void startCurrentStep() {
  turnActive = false;
  stepStartJunctionCount = junctionCount;
  if (currentStep >= TASK_COUNT) {
    runActive = false;
    localKeypadRun = false;
    stopMotors();
    Serial.println(F("@ACK,SEQUENCE_DONE"));
    return;
  }
  TaskCode currentTask = task[currentStep];
  if (currentTask == TASK_RT || currentTask == TASK_LT) {
    if (!imuReady) {
      failRun(F("IMU_UNAVAILABLE"));
      return;
    }
    turnDirection = currentTask == TASK_LT ? 1 : -1;
    turnActive = true;
    yawAngle = 0.0f;
    lastGyroUpdate = micros();
    turnStartedAt = millis();
    driveSides(turnDirection * TURN_PWM, -turnDirection * TURN_PWM);
  } else if (currentTask == TASK_LFR) {
    lastLineSide = -1;
  } else {
    failRun(F("INVALID_TASK"));
    return;
  }
  telemetryDirty = true;
}

void advanceStep() {
  stopMotors();
  currentStep++;
  startCurrentStep();
}


void updateSequence() {
  if (!runActive) {
    stopMotors();
    return;
  }
  if (turnActive) {
    if (!updateYaw()) {
      failRun(F("IMU_READ_FAILED"));
      return;
    }
    float progress = turnDirection > 0 ? yawAngle : -yawAngle;
    float targetYaw = val[currentStep];
    float stopAtYaw = targetYaw > TURN_STOP_MARGIN_DEG
      ? targetYaw - TURN_STOP_MARGIN_DEG : targetYaw;
    if (progress >= stopAtYaw) {
      stopMotors();
      currentStep++;
      startCurrentStep();
    } else if (millis() - turnStartedAt >= TURN_TIMEOUT_MS) {
      failRun(F("TURN_TIMEOUT"));
    }
    return;
  }
  if (currentStep >= TASK_COUNT) {
    advanceStep();
    return;
  }
  if (task[currentStep] == TASK_LFR) {
    followLine(currentLineMask, currentLineError);
  }
}

bool validateTaskSequence() {
  for (uint8_t i = 0; i < TASK_COUNT; i++) {
    if (task[i] == TASK_LFR) {
      if (val[i] < 1 || val[i] > 255) return false;
    } else if (task[i] == TASK_RT || task[i] == TASK_LT) {
      if (val[i] < 1 || val[i] > 180) return false;
    } else {
      return false;
    }
  }
  return TASK_COUNT > 0;
}

bool beginSequence(bool fromKeypad) {
  if (runActive) {
    Serial.println(F("@ERR,ALREADY_RUNNING"));
    return false;
  }
  if (!validateTaskSequence()) {
    Serial.println(F("@ERR,INVALID_TASK_SEQUENCE"));
    return false;
  }

  setJunctionCount(0);
  currentStep = 0;
  lastLineSide = -1;
  runActive = true;
  localKeypadRun = fromKeypad;
  lastRunHeartbeat = millis();
  startCurrentStep();
  if (runActive) Serial.println(F("@ACK,RUN"));
  return runActive;
}

void handleKeypad() {
  char key = keypad.getKey();
  if (key == 'A') {
    beginSequence(true);
  } else if (key == 'B' && runActive) {
    runActive = false;
    turnActive = false;
    localKeypadRun = false;
    stopMotors();
    Serial.println(F("@ACK,STOP"));
  }
}

#endif
