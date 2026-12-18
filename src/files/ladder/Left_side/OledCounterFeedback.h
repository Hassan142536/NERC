#ifndef LEFT_SIDE_OLED_COUNTER_FEEDBACK_H
#define LEFT_SIDE_OLED_COUNTER_FEEDBACK_H

#include "LeftSideState.h"

void setJunctionCount(uint16_t count) {
  junctionCount = count;
  junctionCountDisplayDirty = true;
  telemetryDirty = true;
}

float currentStepProgress() {
  if (!runActive || currentStep >= TASK_COUNT) return 0.0f;
  if (task[currentStep] == TASK_LFR) {
    return val[currentStep]
      ? (float)junctionCount / val[currentStep]
      : 0.0f;
  }
  if (task[currentStep] == TASK_RT || task[currentStep] == TASK_LT) {
    return val[currentStep] ? fabs(yawAngle) / val[currentStep] : 0.0f;
  }
  return 0.0f;
}

void drawCountDisplay() {
  char countText[7];
  char detailText[24];
  const char spinnerFrames[] = "|/-\\";
  char spinner[2] = {spinnerFrames[(millis() / 120) % 4], '\0'};
  snprintf(countText, sizeof(countText), "%u", (unsigned int)junctionCount);

  if (runActive && currentStep < TASK_COUNT &&
      task[currentStep] == TASK_LFR) {
    snprintf(detailText, sizeof(detailText), "%u/%u TARGET %u",
             (unsigned int)currentStep + 1, (unsigned int)TASK_COUNT,
             (unsigned int)val[currentStep]);
  } else if (stableJunctionActive) {
    snprintf(detailText, sizeof(detailText), "D18 DETECTED");
  } else {
    snprintf(detailText, sizeof(detailText), "D18 CLEAR");
  }

  oledCount.firstPage();
  do {
    oledCount.setFont(u8g2_font_6x10_tf);
    oledCount.drawStr(0, 10, "JUNCTION COUNT");
    oledCount.drawStr(118, 10, spinner);
    if (junctionCount < 100) oledCount.setFont(u8g2_font_logisoso42_tn);
    else oledCount.setFont(u8g2_font_logisoso32_tn);
    int16_t width = oledCount.getStrWidth(countText);
    oledCount.drawStr((128 - width) / 2, 53, countText);
    oledCount.setFont(u8g2_font_6x10_tf);
    oledCount.drawStr(0, 63, detailText);
  } while (oledCount.nextPage());
}

void drawTaskDisplay() {
  char taskText[24];
  char detailText[24];
  char spinner[2];
  const char spinnerFrames[] = "|/-\\";
  spinner[0] = spinnerFrames[(millis() / 120) % 4];
  spinner[1] = '\0';

  if (startupCalibrationActive) {
    snprintf(taskText, sizeof(taskText), "MPU6050 CALIBRATION");
    snprintf(detailText, sizeof(detailText), "Keep robot still");
  } else if (!imuReady && runActive && turnActive) {
    snprintf(taskText, sizeof(taskText), "IMU ERROR");
    snprintf(detailText, sizeof(detailText), "Robot stopped");
  } else if (runActive && currentStep < TASK_COUNT) {
    if (task[currentStep] == TASK_LFR) {
      snprintf(taskText, sizeof(taskText), "FOLLOW LINE");
      snprintf(detailText, sizeof(detailText), "Junction %u/%u",
               (unsigned int)junctionCount, (unsigned int)val[currentStep]);
    } else if (task[currentStep] == TASK_RT || task[currentStep] == TASK_LT) {
      snprintf(taskText, sizeof(taskText), "%s TURN",
               task[currentStep] == TASK_LT ? "LEFT" : "RIGHT");
      snprintf(detailText, sizeof(detailText), "Yaw %u/%u deg",
               (unsigned int)fabs(yawAngle), (unsigned int)val[currentStep]);
    }
  } else if (TASK_COUNT == 0) {
    snprintf(taskText, sizeof(taskText), "NO TASKS CONFIGURED");
    snprintf(detailText, sizeof(detailText), "Edit TaskSequence.h");
  } else {
    snprintf(taskText, sizeof(taskText), "READY");
    snprintf(detailText, sizeof(detailText), "A: RUN TASK ARRAY");
  }

  uint8_t barWidth = (uint8_t)(constrain(currentStepProgress(), 0.0f, 1.0f) * 112.0f);
  uint8_t pulseX = (uint8_t)((millis() / 30) % 108);
  oledTask.firstPage();
  do {
    oledTask.setFont(u8g2_font_6x10_tf);
    oledTask.drawStr(0, 10, "CURRENT TASK");
    oledTask.drawStr(118, 10, spinner);
    oledTask.drawStr(0, 25, taskText);
    oledTask.drawStr(0, 39, detailText);
    oledTask.drawFrame(6, 46, 116, 9);
    if (runActive) {
      if (barWidth > 0) oledTask.drawBox(8, 48, barWidth, 5);
    } else {
      oledTask.drawBox(8 + pulseX, 48, 8, 5);
    }
    oledTask.drawStr(0, 63, runActive ? "B: STOP" : "A: RUN TASK ARRAY");
  } while (oledTask.nextPage());
}

void updateDisplays() {
  unsigned long now = millis();
  if (junctionCountDisplayDirty ||
      now - lastCountDisplay >= DISPLAY_REFRESH_MS) {
    drawCountDisplay();
    lastCountDisplay = now;
    junctionCountDisplayDirty = false;
  }
  if (now - lastTaskDisplay >= DISPLAY_REFRESH_MS) {
    drawTaskDisplay();
    lastTaskDisplay = now;
  }
}

void sampleJunctionSensor() {
  unsigned long now = millis();
  bool rawActive = digitalRead(JUNCTION_PIN) == JUNCTION_ACTIVE_LEVEL;
  if (rawActive != rawJunctionActive) {
    rawJunctionActive = rawActive;
    rawJunctionChangedAt = now;
  }
  if (now - rawJunctionChangedAt < JUNCTION_DEBOUNCE_MS ||
      stableJunctionActive == rawJunctionActive) return;

  stableJunctionActive = rawJunctionActive;
  telemetryDirty = true;
  if (!stableJunctionActive) return;
  if (runActive && (turnActive || currentStep >= TASK_COUNT ||
      task[currentStep] != TASK_LFR)) return;
  if (hasCountedJunction &&
      now - lastJunctionCountAt < JUNCTION_COUNT_INTERVAL_MS) return;

  setJunctionCount(junctionCount + 1);
  lastJunctionCountAt = now;
  hasCountedJunction = true;
  if (!runActive) return;

  if (junctionCount - stepStartJunctionCount >= val[currentStep]) {
    setJunctionCount(0);
    advanceStep();
  }
}

#endif
