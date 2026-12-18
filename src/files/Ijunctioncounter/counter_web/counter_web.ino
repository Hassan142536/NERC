// Standalone junction-counter and WASD motor test for Arduino Mega 2560.
// OLED D36/D37 shows ones; OLED D34/D35 shows tens.
// IR junction sensor: D18, active HIGH.

#include <Arduino.h>
#include <U8g2lib.h>
#include <stdlib.h>
#include <string.h>

const uint8_t IR_SENSOR_PIN = 18;
const uint8_t IR_ACTIVE_LEVEL = HIGH;
const unsigned long DEBOUNCE_MS = 5;
const unsigned long TELEMETRY_INTERVAL_MS = 50;
const unsigned long DRIVE_TIMEOUT_MS = 1200;

const uint8_t DRIVER_COUNT = 2;
const uint8_t MOTOR_RPWM[DRIVER_COUNT] = {2, 12};
const uint8_t MOTOR_LPWM[DRIVER_COUNT] = {11, 13};
const uint8_t MOTOR_REN[DRIVER_COUNT] = {14, 16};
const uint8_t MOTOR_LEN[DRIVER_COUNT] = {15, 17};
const bool MOTOR_INVERT[DRIVER_COUNT] = {false, true};
const uint8_t MAX_MOTOR_PWM = 255;

U8G2_SSD1306_128X64_NONAME_1_SW_I2C oledOnes(
  U8G2_R0, 36, 37, U8X8_PIN_NONE
);
U8G2_SH1106_128X64_NONAME_1_SW_I2C oledTens(
  U8G2_R0, 34, 35, U8X8_PIN_NONE
);

bool stableActive = false;
bool lastRawActive = false;
unsigned long lastRawChange = 0;
uint32_t eventCount = 0;
unsigned long lastTelemetry = 0;
unsigned long lastDriveHeartbeat = 0;
bool onesDisplayDirty = true;
bool tensDisplayDirty = true;
bool telemetryDirty = true;

int currentLeftSpeed = 0;
int currentRightSpeed = 0;
char currentDirection = '-';

char serialCommandBuffer[40];
uint8_t serialCommandLength = 0;
bool serialCommandOverflow = false;

void printTelemetry();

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
    onesDisplayDirty = true;
    tensDisplayDirty = true;
    telemetryDirty = true;
    if (stableActive) {
      eventCount++;
      onesDisplayDirty = true;
      if (eventCount % 10 == 0) tensDisplayDirty = true;
    }
    printTelemetry();
  }
}

void driveDriver(uint8_t driver, int speed) {
  speed = constrain(speed, -MAX_MOTOR_PWM, MAX_MOTOR_PWM);
  if (MOTOR_INVERT[driver]) speed = -speed;

  if (speed == 0) {
    digitalWrite(MOTOR_REN[driver], LOW);
    digitalWrite(MOTOR_LEN[driver], LOW);
    analogWrite(MOTOR_RPWM[driver], 0);
    analogWrite(MOTOR_LPWM[driver], 0);
  } else {
    digitalWrite(MOTOR_REN[driver], HIGH);
    digitalWrite(MOTOR_LEN[driver], HIGH);
    if (speed > 0) {
      analogWrite(MOTOR_RPWM[driver], speed);
      analogWrite(MOTOR_LPWM[driver], 0);
    } else {
      analogWrite(MOTOR_RPWM[driver], 0);
      analogWrite(MOTOR_LPWM[driver], -speed);
    }
  }
}

void driveSides(int leftSpeed, int rightSpeed) {
  currentLeftSpeed = constrain(leftSpeed, -MAX_MOTOR_PWM, MAX_MOTOR_PWM);
  currentRightSpeed = constrain(rightSpeed, -MAX_MOTOR_PWM, MAX_MOTOR_PWM);
  driveDriver(0, currentLeftSpeed);
  driveDriver(1, currentRightSpeed);
}

void stopMotors() {
  driveSides(0, 0);
  currentDirection = '-';
  telemetryDirty = true;
}

bool isMoving() {
  return currentLeftSpeed != 0 || currentRightSpeed != 0;
}

void moveDirection(char direction, uint8_t pwm) {
  int leftSpeed = 0;
  int rightSpeed = 0;

  switch (direction) {
    case 'W':
      leftSpeed = pwm;
      rightSpeed = pwm;
      break;
    case 'S':
      leftSpeed = -((int)pwm);
      rightSpeed = -((int)pwm);
      break;
    case 'A':
      leftSpeed = pwm;
      rightSpeed = -((int)pwm);
      break;
    case 'D':
      leftSpeed = -((int)pwm);
      rightSpeed = pwm;
      break;
    default:
      return;
  }

  driveSides(leftSpeed, rightSpeed);
  currentDirection = direction;
  lastDriveHeartbeat = millis();
  telemetryDirty = true;
}

bool parsePwm(char *token, uint8_t &pwm) {
  if (!token) return false;
  char *end;
  long value = strtol(token, &end, 10);
  if (end == token || *end != '\0' || value < 0 || value > MAX_MOTOR_PWM) {
    return false;
  }
  pwm = (uint8_t)value;
  return true;
}

void handleSerialCommand(char *line) {
  char *command = strtok(line, ",");
  if (!command) return;

  if (strcmp(command, "MOVE") == 0) {
    char *directionToken = strtok(NULL, ",");
    char *pwmToken = strtok(NULL, ",");
    uint8_t pwm;
    if (!directionToken || strlen(directionToken) != 1 ||
        !strchr("WASD", directionToken[0]) ||
        !parsePwm(pwmToken, pwm) || strtok(NULL, ",")) {
      Serial.println(F("@ERR,MOVE_FORMAT"));
      return;
    }
    moveDirection(directionToken[0], pwm);
    Serial.println(F("@ACK,MOVE"));
  } else if (strcmp(command, "STOP") == 0 && !strtok(NULL, ",")) {
    stopMotors();
    Serial.println(F("@ACK,STOP"));
  } else if (strcmp(command, "CLEAR") == 0 && !strtok(NULL, ",")) {
    eventCount = 0;
    onesDisplayDirty = true;
    tensDisplayDirty = true;
    telemetryDirty = true;
    Serial.println(F("@ACK,CLEAR"));
  } else if (strcmp(command, "HEARTBEAT") == 0 && !strtok(NULL, ",")) {
    if (isMoving()) lastDriveHeartbeat = millis();
  } else {
    Serial.println(F("@ERR,UNKNOWN_COMMAND"));
  }
}

void handleSerialInput() {
  while (Serial.available()) {
    char incoming = (char)Serial.read();
    if (incoming == '\r') continue;

    if (incoming == '\n') {
      if (serialCommandOverflow) {
        Serial.println(F("@ERR,COMMAND_TOO_LONG"));
      } else if (serialCommandLength > 0) {
        serialCommandBuffer[serialCommandLength] = '\0';
        handleSerialCommand(serialCommandBuffer);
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

void updateDriveWatchdog() {
  if (isMoving() && millis() - lastDriveHeartbeat > DRIVE_TIMEOUT_MS) {
    stopMotors();
    Serial.println(F("@ERR,DRIVE_TIMEOUT"));
  }
}

void drawDigitScreen(U8G2 &display, const char *label, uint8_t digit) {
  char digitText[2] = {(char)('0' + digit), '\0'};
  bool activeFrame = stableActive;

  display.firstPage();
  do {
    display.setFont(u8g2_font_6x10_tf);
    display.drawStr(0, 10, label);
    display.drawStr(0, 22, activeFrame ? "IR: DETECTED" : "IR: CLEAR");
    display.setFont(u8g2_font_logisoso42_tn);
    uint8_t x = (128 - display.getStrWidth(digitText)) / 2;
    display.drawStr(x, 63, digitText);
  } while (display.nextPage());
}

void printTelemetry() {
  Serial.print(F("@T,"));
  Serial.print(eventCount);
  Serial.print(',');
  Serial.print(stableActive ? 1 : 0);
  Serial.print(',');
  Serial.print(currentLeftSpeed);
  Serial.print(',');
  Serial.print(currentRightSpeed);
  Serial.print(',');
  Serial.println(currentDirection);
  telemetryDirty = false;
}

void setup() {
  Serial.begin(115200);
  pinMode(IR_SENSOR_PIN, INPUT);

  for (uint8_t driver = 0; driver < DRIVER_COUNT; driver++) {
    pinMode(MOTOR_RPWM[driver], OUTPUT);
    pinMode(MOTOR_LPWM[driver], OUTPUT);
    pinMode(MOTOR_REN[driver], OUTPUT);
    pinMode(MOTOR_LEN[driver], OUTPUT);
    digitalWrite(MOTOR_RPWM[driver], LOW);
    digitalWrite(MOTOR_LPWM[driver], LOW);
    digitalWrite(MOTOR_REN[driver], LOW);
    digitalWrite(MOTOR_LEN[driver], LOW);
  }

  bool initialActive = digitalRead(IR_SENSOR_PIN) == IR_ACTIVE_LEVEL;
  stableActive = initialActive;
  lastRawActive = initialActive;
  lastRawChange = millis();

  oledOnes.begin();
  oledTens.begin();
  Serial.println(F("Counter WASD setup ready at 115200 baud."));
  Serial.println(F("@T,count,sensor,left,right,direction"));
}

void loop() {
  handleSerialInput();
  sampleSensor();
  updateDriveWatchdog();

  unsigned long now = millis();
  if (telemetryDirty || now - lastTelemetry >= TELEMETRY_INTERVAL_MS) {
    lastTelemetry = now;
    printTelemetry();
  }

  if (onesDisplayDirty) {
    onesDisplayDirty = false;
    drawDigitScreen(oledOnes, "ONES", eventCount % 10);
  }
  if (tensDisplayDirty) {
    tensDisplayDirty = false;
    drawDigitScreen(oledTens, "TENS", (eventCount / 10) % 10);
  }
}
