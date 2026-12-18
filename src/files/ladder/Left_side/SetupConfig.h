#ifndef LEFT_SIDE_SETUP_CONFIG_H
#define LEFT_SIDE_SETUP_CONFIG_H

#include <Arduino.h>
#include <EEPROM.h>
#include <Keypad.h>
#include <U8g2lib.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

const uint8_t SENSOR_COUNT = 8;
const uint8_t SENSOR_PINS[SENSOR_COUNT] = {A0, A1, A2, A3, A4, A5, A6, A7};
const uint8_t JUNCTION_PIN = 18;
const uint8_t JUNCTION_ACTIVE_LEVEL = HIGH;

const uint8_t LEFT_RPWM = 2;
const uint8_t LEFT_LPWM = 11;
const uint8_t LEFT_REN = 14;
const uint8_t LEFT_LEN = 15;
const uint8_t RIGHT_RPWM = 12;
const uint8_t RIGHT_LPWM = 13;
const uint8_t RIGHT_REN = 16;
const uint8_t RIGHT_LEN = 17;
const bool RIGHT_MOTOR_INVERT = true;

const byte KEYPAD_ROWS = 4;
const byte KEYPAD_COLS = 4;
char keypadLayout[KEYPAD_ROWS][KEYPAD_COLS] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};
byte keypadRowPins[KEYPAD_ROWS] = {10, 9, 8, 7};
byte keypadColPins[KEYPAD_COLS] = {6, 5, 4, 3};
const uint8_t KEYPAD_DEBOUNCE_MS = 25;

const uint8_t OLED_COUNT_SCL = 36;
const uint8_t OLED_COUNT_SDA = 37;
const uint8_t OLED_TASK_SCL = 34;
const uint8_t OLED_TASK_SDA = 35;
const unsigned long DISPLAY_REFRESH_MS = 200;

const uint8_t DEFAULT_LEFT_PWM = 150;
const uint8_t DEFAULT_RIGHT_PWM = 150;
const uint16_t DEFAULT_BLACK_THRESHOLD = 500;
const bool DEFAULT_BLACK_IS_HIGH = true;
const uint8_t MAX_MOTOR_PWM = 255;
const uint32_t SETTINGS_MAGIC = 0x4C535446UL;
const uint8_t EEPROM_VERSION = 1;

const uint8_t GENTLE_TURN_ADJUSTMENT = 30;
const uint8_t SHARP_TURN_ADJUSTMENT = 10;
const uint8_t TURN_PWM = 80;
const float TURN_STOP_MARGIN_DEG = 3.0f;
const unsigned long TURN_TIMEOUT_MS = 6000;
const unsigned long JUNCTION_DEBOUNCE_MS = 5;
const unsigned long JUNCTION_COUNT_INTERVAL_MS = 100;
const unsigned long DRIVE_TIMEOUT_MS = 2000;
const unsigned long TELEMETRY_INTERVAL_MS = 150;

const uint8_t MPU6050_SDA = 39;
const uint8_t MPU6050_SCL = 38;
const uint8_t MPU6050_ADDRESS = 0x68;
const uint16_t GYRO_CALIBRATION_SAMPLES = 300;
const uint8_t GYRO_CALIBRATION_DELAY_MS = 3;
const float GYRO_SCALE = 131.0f;
const float GYRO_YAW_CORRECTION = 4.0f;
const float GYRO_Z_DEADBAND_DPS = 0.5f;

#endif
