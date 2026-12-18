#ifndef LEFT_SIDE_LINE_FOLLOWER_H
#define LEFT_SIDE_LINE_FOLLOWER_H

#include "MotorControl.h"

uint8_t readBlackMask(int &lineError) {
  const int8_t weights[SENSOR_COUNT] = {-7, -5, -3, -1, 1, 3, 5, 7};
  int weightedTotal = 0;
  uint8_t activeCount = 0;
  uint8_t mask = 0;

  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    int reading = analogRead(SENSOR_PINS[i]);
    rawSensorValues[i] = (uint16_t)reading;
    bool onBlack = blackIsHigh
      ? reading >= blackThreshold
      : reading <= blackThreshold;
    if (onBlack) {
      mask |= (uint8_t)(1U << i);
      weightedTotal += weights[i];
      activeCount++;
    }
  }
  lineError = activeCount > 0 ? weightedTotal / activeCount : 0;
  return mask;
}

void followLine(uint8_t sensorMask, int lineError) {
  bool leftOuterSensors = (sensorMask & 0x03U) != 0;
  bool rightOuterSensors = (sensorMask & 0xC0U) != 0;

  if (sensorMask == 0) {
    if (lastLineSide < 0) driveSides(baseLeftPwm, -(int)(baseRightPwm / 3));
    else driveSides(-(int)(baseLeftPwm / 3), baseRightPwm);
    return;
  }
  if (leftOuterSensors && !rightOuterSensors) {
    lastLineSide = -1;
    driveSides(baseLeftPwm, -(int)(baseRightPwm / 3));
    return;
  }
  if (rightOuterSensors && !leftOuterSensors) {
    lastLineSide = 1;
    driveSides(-(int)(baseLeftPwm / 3), baseRightPwm);
    return;
  }
  if (lineError < 0) lastLineSide = -1;
  else if (lineError > 0) lastLineSide = 1;

  if (lineError >= -1 && lineError <= 1) {
    driveSides(baseLeftPwm, baseRightPwm);
  } else if (lineError < 0 && lineError >= -3) {
    driveSides(max(0, (int)baseLeftPwm - GENTLE_TURN_ADJUSTMENT),
               min((int)MAX_MOTOR_PWM, (int)baseRightPwm + GENTLE_TURN_ADJUSTMENT));
  } else if (lineError > 0 && lineError <= 3) {
    driveSides(min((int)MAX_MOTOR_PWM, (int)baseLeftPwm + GENTLE_TURN_ADJUSTMENT),
               max(0, (int)baseRightPwm - GENTLE_TURN_ADJUSTMENT));
  } else if (lineError < 0) {
    driveSides(0, min((int)MAX_MOTOR_PWM, (int)baseRightPwm + SHARP_TURN_ADJUSTMENT));
  } else {
    driveSides(min((int)MAX_MOTOR_PWM, (int)baseLeftPwm + SHARP_TURN_ADJUSTMENT), 0);
  }
}

#endif
