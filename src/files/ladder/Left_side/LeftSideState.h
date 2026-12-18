#ifndef LEFT_SIDE_STATE_H
#define LEFT_SIDE_STATE_H

#include "TaskSequence.h"

U8G2_SSD1306_128X64_NONAME_1_SW_I2C oledCount(
  U8G2_R0, OLED_COUNT_SCL, OLED_COUNT_SDA, U8X8_PIN_NONE
);
U8G2_SH1106_128X64_NONAME_1_SW_I2C oledTask(
  U8G2_R0, OLED_TASK_SCL, OLED_TASK_SDA, U8X8_PIN_NONE
);
Keypad keypad = Keypad(
  makeKeymap(keypadLayout), keypadRowPins, keypadColPins,
  KEYPAD_ROWS, KEYPAD_COLS
);

struct PersistentSettings {
  uint32_t magic;
  uint8_t version;
  uint8_t leftPwm;
  uint8_t rightPwm;
  uint16_t threshold;
  uint8_t blackIsHigh;
};

struct SoftI2C {
  uint8_t sda;
  uint8_t scl;
};

SoftI2C imuBus = {MPU6050_SDA, MPU6050_SCL};
uint8_t baseLeftPwm = DEFAULT_LEFT_PWM;
uint8_t baseRightPwm = DEFAULT_RIGHT_PWM;
uint16_t blackThreshold = DEFAULT_BLACK_THRESHOLD;
bool blackIsHigh = DEFAULT_BLACK_IS_HIGH;
uint8_t currentStep = 0;
uint16_t junctionCount = 0;
uint16_t stepStartJunctionCount = 0;
bool runActive = false;
bool turnActive = false;
bool imuReady = false;
bool stableJunctionActive = false;
bool rawJunctionActive = false;
bool hasCountedJunction = false;
bool localKeypadRun = false;
int currentLeftSpeed = 0;
int currentRightSpeed = 0;
int currentLineError = 0;
uint8_t currentLineMask = 0;
uint16_t rawSensorValues[SENSOR_COUNT] = {0};
int8_t lastLineSide = -1;
int8_t turnDirection = 0;
float gyroBias = 0.0f;
float gyroRate = 0.0f;
float yawAngle = 0.0f;
unsigned long rawJunctionChangedAt = 0;
unsigned long lastJunctionCountAt = 0;
unsigned long lastRunHeartbeat = 0;
unsigned long lastTelemetry = 0;
unsigned long lastCountDisplay = 0;
unsigned long lastTaskDisplay = 0;
unsigned long turnStartedAt = 0;
unsigned long lastGyroUpdate = 0;
bool junctionCountDisplayDirty = true;
bool telemetryDirty = false;
bool startupCalibrationActive = true;
char serialCommandBuffer[192];
uint8_t serialCommandLength = 0;
bool serialCommandOverflow = false;

void advanceStep();

#endif
