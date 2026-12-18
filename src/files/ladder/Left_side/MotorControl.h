#ifndef LEFT_SIDE_MOTOR_CONTROL_H
#define LEFT_SIDE_MOTOR_CONTROL_H

#include "LeftSideState.h"

void driveDriver(uint8_t rpwm, uint8_t lpwm, uint8_t ren, uint8_t len,
                 int speed, bool invert) {
  speed = constrain(speed, -MAX_MOTOR_PWM, MAX_MOTOR_PWM);
  if (invert) speed = -speed;

  if (speed == 0) {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, 0);
    digitalWrite(ren, LOW);
    digitalWrite(len, LOW);
    return;
  }

  digitalWrite(ren, HIGH);
  digitalWrite(len, HIGH);
  if (speed > 0) {
    analogWrite(rpwm, speed);
    analogWrite(lpwm, 0);
  } else {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, -speed);
  }
}

void driveSides(int leftSpeed, int rightSpeed) {
  currentLeftSpeed = constrain(leftSpeed, -MAX_MOTOR_PWM, MAX_MOTOR_PWM);
  currentRightSpeed = constrain(rightSpeed, -MAX_MOTOR_PWM, MAX_MOTOR_PWM);
  driveDriver(LEFT_RPWM, LEFT_LPWM, LEFT_REN, LEFT_LEN,
              currentLeftSpeed, false);
  driveDriver(RIGHT_RPWM, RIGHT_LPWM, RIGHT_REN, RIGHT_LEN,
              currentRightSpeed, RIGHT_MOTOR_INVERT);
}

void stopMotors() {
  driveSides(0, 0);
}

#endif
