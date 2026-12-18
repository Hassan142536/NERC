#include <Arduino.h>
#include <EEPROM.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

struct SoftI2C;

// Arduino Mega 2560: sensor order is left-to-right, A0 to A7.
const uint8_t SENSOR_COUNT = 8;
const uint8_t SENSOR_PINS[SENSOR_COUNT] = {A0, A1, A2, A3, A4, A5, A6, A7};

// The web page can update these after checking readings over black and white.
const uint16_t DEFAULT_BLACK_THRESHOLD = 500;
const bool DEFAULT_BLACK_IS_HIGH = true;

// Junction sensor follows the project's D18 active-HIGH wiring.
const uint8_t JUNCTION_PIN = 18;
const uint8_t JUNCTION_ACTIVE_LEVEL = HIGH;
const unsigned long JUNCTION_DEBOUNCE_MS = 5;
const unsigned long JUNCTION_COUNT_INTERVAL_MS = 100;

// BTS7960 drivers: driver 1 powers the left motors; driver 2 powers the right.
const uint8_t LEFT_RPWM = 2;
const uint8_t LEFT_LPWM = 11;
const uint8_t LEFT_REN = 14;
const uint8_t LEFT_LEN = 15;
const uint8_t RIGHT_RPWM = 12;
const uint8_t RIGHT_LPWM = 13;
const uint8_t RIGHT_REN = 16;
const uint8_t RIGHT_LEN = 17;
const bool RIGHT_MOTOR_INVERT = true;

const uint8_t MPU6050_SDA = 39;
const uint8_t MPU6050_SCL = 38;
const uint8_t MPU6500_SDA = 41;
const uint8_t MPU6500_SCL = 40;
const uint8_t IMU_ADDRESS = 0x68;
const uint8_t MPU6050_ID = 0x68;
const uint8_t MPU6500_ID = 0x70;
const uint16_t GYRO_CAL_SAMPLES = 200;
const uint8_t GYRO_CAL_DELAY_MS = 3;
const float GYRO_SCALE = 131.0f;
const float GYRO_Z_DEADBAND_DPS = 0.5f;
const float GYRO_YAW_CORRECTION = 4.0f;  // Empirical correction from the existing turn test.
const float TURN_TARGET_DEG = 90.0f;
const uint8_t TURN_PWM_MIN = 65;
const uint8_t TURN_PWM_MAX = 80;
const float TURN_PWM_PER_DEG = 2.0f;
const float TURN_STOP_MARGIN = 4.0f;
const unsigned long TURN_TIMEOUT_MS = 2500;
const unsigned long TURN_LOG_INTERVAL_MS = 100;

const uint8_t DEFAULT_LEFT_PWM = 100;
const uint8_t DEFAULT_RIGHT_PWM = 100;
const uint8_t DEFAULT_TARGET_COUNT = 6;
const uint8_t MAX_MOTOR_PWM = 255;
const uint32_t EEPROM_SETTINGS_MAGIC = 0x424C4652UL;
const uint8_t EEPROM_SETTINGS_VERSION = 1;
const uint8_t LINE_CORRECTION_STEP_PWM = 8;
const uint8_t MAX_LINE_CORRECTION_PWM = 24;
const uint8_t LINE_LOST_SPEED_PERCENT = 70;
const unsigned long DRIVE_TIMEOUT_MS = 2000;
const unsigned long TELEMETRY_INTERVAL_MS = 100;

struct PersistentSettings {
  uint32_t magic;
  uint8_t version;
  uint8_t leftPwm;
  uint8_t rightPwm;
  uint16_t threshold;
  uint8_t blackIsHigh;
  uint16_t junctionTarget;
};

uint8_t baseLeftPwm = DEFAULT_LEFT_PWM;
uint8_t baseRightPwm = DEFAULT_RIGHT_PWM;
uint16_t blackThreshold = DEFAULT_BLACK_THRESHOLD;
bool blackIsHigh = DEFAULT_BLACK_IS_HIGH;
uint16_t targetCount = DEFAULT_TARGET_COUNT;
uint16_t junctionCount = 0;
bool runActive = false;
bool turnActive = false;
bool zTestActive = false;

bool stableJunctionActive = false;
bool rawJunctionActive = false;
unsigned long rawJunctionChangedAt = 0;
unsigned long lastJunctionCountAt = 0;
unsigned long lastRunHeartbeat = 0;
unsigned long lastTelemetry = 0;
int currentLeftSpeed = 0;
int currentRightSpeed = 0;
int8_t lastLineSide = -1;
uint8_t currentLineMask = 0;
int currentLineError = 0;
uint16_t rawSensorValues[SENSOR_COUNT] = {0};

struct SoftI2C {
  uint8_t sda;
  uint8_t scl;
};

SoftI2C imu6050 = {MPU6050_SDA, MPU6050_SCL};
SoftI2C imu6500 = {MPU6500_SDA, MPU6500_SCL};
bool imu6050OK = false;
bool imu6500OK = false;
float gyroBias6050 = 0.0f;
float gyroBias6500 = 0.0f;
float gyroRate6050 = 0.0f;
float gyroRate6500 = 0.0f;
float gyroRateAverage = 0.0f;
float yawAngle = 0.0f;
float targetYaw = TURN_TARGET_DEG;
unsigned long lastGyroUpdate = 0;
unsigned long turnStartedAt = 0;
unsigned long lastTurnLog = 0;

char serialCommandBuffer[48];
uint8_t serialCommandLength = 0;
bool serialCommandOverflow = false;

void driveSides(int leftSpeed, int rightSpeed);
void stopMotors();

void i2cRelease(uint8_t pin) {
  digitalWrite(pin, LOW);
  pinMode(pin, INPUT);
}

void i2cLow(uint8_t pin) {
  digitalWrite(pin, LOW);
  pinMode(pin, OUTPUT);
}

void i2cDelay() {
  delayMicroseconds(5);
}

void i2cStart(SoftI2C &bus) {
  i2cRelease(bus.sda);
  i2cRelease(bus.scl);
  i2cDelay();
  i2cLow(bus.sda);
  i2cDelay();
  i2cLow(bus.scl);
  i2cDelay();
}

void i2cStop(SoftI2C &bus) {
  i2cLow(bus.sda);
  i2cDelay();
  i2cRelease(bus.scl);
  i2cDelay();
  i2cRelease(bus.sda);
  i2cDelay();
}

bool i2cWriteByte(SoftI2C &bus, uint8_t data) {
  for (uint8_t i = 0; i < 8; i++) {
    if (data & 0x80) i2cRelease(bus.sda);
    else i2cLow(bus.sda);

    i2cDelay();
    i2cRelease(bus.scl);
    i2cDelay();
    i2cLow(bus.scl);
    data <<= 1;
  }

  i2cRelease(bus.sda);
  i2cDelay();
  i2cRelease(bus.scl);
  i2cDelay();
  bool acknowledged = digitalRead(bus.sda) == LOW;
  i2cLow(bus.scl);
  return acknowledged;
}

uint8_t i2cReadByte(SoftI2C &bus, bool acknowledge) {
  uint8_t data = 0;
  i2cRelease(bus.sda);

  for (uint8_t i = 0; i < 8; i++) {
    data <<= 1;
    i2cRelease(bus.scl);
    i2cDelay();
    if (digitalRead(bus.sda)) data |= 1;
    i2cLow(bus.scl);
    i2cDelay();
  }

  if (acknowledge) i2cLow(bus.sda);
  else i2cRelease(bus.sda);

  i2cRelease(bus.scl);
  i2cDelay();
  i2cLow(bus.scl);
  i2cRelease(bus.sda);
  return data;
}

bool imuRead(SoftI2C &bus, uint8_t reg, uint8_t *data, uint8_t length) {
  i2cStart(bus);
  if (!i2cWriteByte(bus, IMU_ADDRESS << 1)) {
    i2cStop(bus);
    return false;
  }
  if (!i2cWriteByte(bus, reg)) {
    i2cStop(bus);
    return false;
  }

  i2cStart(bus);
  if (!i2cWriteByte(bus, (IMU_ADDRESS << 1) | 1)) {
    i2cStop(bus);
    return false;
  }

  for (uint8_t i = 0; i < length; i++) {
    data[i] = i2cReadByte(bus, i + 1 < length);
  }
  i2cStop(bus);
  return true;
}

bool imuWrite(SoftI2C &bus, uint8_t reg, uint8_t value) {
  i2cStart(bus);
  bool acknowledged = i2cWriteByte(bus, IMU_ADDRESS << 1);
  acknowledged = i2cWriteByte(bus, reg) && acknowledged;
  acknowledged = i2cWriteByte(bus, value) && acknowledged;
  i2cStop(bus);
  return acknowledged;
}

uint8_t imuWhoAmI(SoftI2C &bus) {
  uint8_t id = 0;
  return imuRead(bus, 0x75, &id, 1) ? id : 0;
}

bool initializeIMU(SoftI2C &bus, uint8_t expectedID) {
  if (imuWhoAmI(bus) != expectedID) return false;
  if (!imuWrite(bus, 0x6B, 0x01)) return false;
  delay(10);
  if (!imuWrite(bus, 0x19, 4)) return false;
  if (!imuWrite(bus, 0x1A, 0x03)) return false;
  if (!imuWrite(bus, 0x1B, 0x00)) return false;
  if (!imuWrite(bus, 0x1C, 0x00)) return false;
  if (expectedID == MPU6500_ID && !imuWrite(bus, 0x1D, 0x03)) return false;
  return true;
}

bool readGyroZ(SoftI2C &bus, int16_t &gz) {
  uint8_t data[2];
  if (!imuRead(bus, 0x47, data, sizeof(data))) return false;
  gz = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
  return true;
}

void calibrateIMUs() {
  long sum6050 = 0;
  long sum6500 = 0;
  uint16_t valid6050 = 0;
  uint16_t valid6500 = 0;

  for (uint16_t i = 0; i < GYRO_CAL_SAMPLES; i++) {
    int16_t reading;
    if (imu6050OK && readGyroZ(imu6050, reading)) {
      sum6050 += reading;
      valid6050++;
    }
    if (imu6500OK && readGyroZ(imu6500, reading)) {
      sum6500 += reading;
      valid6500++;
    }
    delay(GYRO_CAL_DELAY_MS);
  }

  if (valid6050 >= GYRO_CAL_SAMPLES / 2) {
    gyroBias6050 = (float)sum6050 / valid6050;
  } else {
    imu6050OK = false;
  }
  if (valid6500 >= GYRO_CAL_SAMPLES / 2) {
    gyroBias6500 = (float)sum6500 / valid6500;
  } else {
    imu6500OK = false;
  }
}

bool updateYaw() {
  int16_t raw6050 = 0;
  int16_t raw6500 = 0;
  bool valid6050 = imu6050OK && readGyroZ(imu6050, raw6050);
  bool valid6500 = imu6500OK && readGyroZ(imu6500, raw6500);
  if (!valid6050 && !valid6500) return false;

  gyroRate6050 = valid6050
    ? (raw6050 - gyroBias6050) / GYRO_SCALE : 0.0f;
  gyroRate6500 = valid6500
    ? (raw6500 - gyroBias6500) / GYRO_SCALE : 0.0f;

  if (fabs(gyroRate6050) < GYRO_Z_DEADBAND_DPS) gyroRate6050 = 0.0f;
  if (fabs(gyroRate6500) < GYRO_Z_DEADBAND_DPS) gyroRate6500 = 0.0f;

  if (valid6050 && valid6500) {
    gyroRateAverage = (gyroRate6050 + gyroRate6500) / 2.0f;
  } else {
    gyroRateAverage = valid6050 ? gyroRate6050 : gyroRate6500;
  }

  unsigned long now = micros();
  if (lastGyroUpdate != 0) {
    float dt = (now - lastGyroUpdate) / 1000000.0f;
    if (dt > 0.0f && dt <= 0.1f) {
      yawAngle += gyroRateAverage * GYRO_YAW_CORRECTION * dt;
    }
  }
  lastGyroUpdate = now;
  return true;
}

void startPivotTurn(bool turnLeft) {
  runActive = false;
  zTestActive = false;
  stopMotors();
  yawAngle = 0.0f;
  targetYaw = turnLeft ? TURN_TARGET_DEG : -TURN_TARGET_DEG;
  lastGyroUpdate = micros();
  turnStartedAt = millis();
  lastRunHeartbeat = turnStartedAt;
  lastTurnLog = 0;
  turnActive = true;
  Serial.print(F("@ACK,TURN_STARTED,"));
  Serial.println(turnLeft ? F("LEFT") : F("RIGHT"));
}

void updatePivotTurn() {
  if (!updateYaw()) {
    turnActive = false;
    stopMotors();
    Serial.println(F("@ERR,IMU_READ_FAILED"));
    return;
  }

  unsigned long now = millis();
  float error = targetYaw - yawAngle;
  if (now - lastTurnLog >= TURN_LOG_INTERVAL_MS) {
    lastTurnLog = now;
    Serial.print(F("Yaw: "));
    Serial.print(yawAngle, 1);
    Serial.print(F(" | Z6050: "));
    Serial.print(gyroRate6050, 1);
    Serial.print(F(" | Z6500: "));
    Serial.print(gyroRate6500, 1);
    Serial.print(F(" | Zavg: "));
    Serial.println(gyroRateAverage, 1);
  }

  if (fabs(error) <= TURN_STOP_MARGIN) {
    turnActive = false;
    stopMotors();
    Serial.println(F("@ACK,TURN_COMPLETE"));
    return;
  }

  if (now - turnStartedAt >= TURN_TIMEOUT_MS) {
    turnActive = false;
    stopMotors();
    Serial.println(F("@ERR,TURN_TIMEOUT"));
    return;
  }

  int pwm = (int)(fabs(error) * TURN_PWM_PER_DEG);
  if (pwm < TURN_PWM_MIN) pwm = TURN_PWM_MIN;
  if (pwm > TURN_PWM_MAX) pwm = TURN_PWM_MAX;

  if (error > 0.0f) driveSides(pwm, -pwm);
  else driveSides(-pwm, pwm);
}

void loadSettings() {
  PersistentSettings settings;
  EEPROM.get(0, settings);

  if (settings.magic != EEPROM_SETTINGS_MAGIC ||
      settings.version != EEPROM_SETTINGS_VERSION ||
      settings.leftPwm > MAX_MOTOR_PWM ||
      settings.rightPwm > MAX_MOTOR_PWM ||
      settings.threshold > 1023 ||
      settings.blackIsHigh > 1 ||
      settings.junctionTarget < 1 ||
      settings.junctionTarget > 255) {
    return;
  }

  baseLeftPwm = settings.leftPwm;
  baseRightPwm = settings.rightPwm;
  blackThreshold = settings.threshold;
  blackIsHigh = settings.blackIsHigh == 1;
  targetCount = settings.junctionTarget;
}

void saveSettings() {
  PersistentSettings settings;
  memset(&settings, 0, sizeof(settings));
  settings.magic = EEPROM_SETTINGS_MAGIC;
  settings.version = EEPROM_SETTINGS_VERSION;
  settings.leftPwm = baseLeftPwm;
  settings.rightPwm = baseRightPwm;
  settings.threshold = blackThreshold;
  settings.blackIsHigh = blackIsHigh ? 1 : 0;
  settings.junctionTarget = targetCount;
  EEPROM.put(0, settings);
}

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

  if (leftOuterSensors && rightOuterSensors) {
    driveSides(baseLeftPwm, baseRightPwm);
    return;
  }

  if (sensorMask == 0) {
    if (lastLineSide < 0) {
      driveSides((int)baseLeftPwm * LINE_LOST_SPEED_PERCENT / 100,
                 baseRightPwm);
    } else {
      driveSides(baseLeftPwm,
                 (int)baseRightPwm * LINE_LOST_SPEED_PERCENT / 100);
    }
    return;
  }

  if (lineError < 0) lastLineSide = -1;
  else if (lineError > 0) lastLineSide = 1;

  int correction = max(0, abs(lineError) - 1) * LINE_CORRECTION_STEP_PWM;
  correction = min((int)MAX_LINE_CORRECTION_PWM, correction);

  int leftSpeed = baseLeftPwm;
  int rightSpeed = baseRightPwm;
  if (lineError < 0) {
    leftSpeed = max(0, leftSpeed - correction);
  } else if (lineError > 0) {
    rightSpeed = max(0, rightSpeed - correction);
  }

  driveSides(leftSpeed, rightSpeed);
}

void printTelemetry() {
  Serial.print(F("@T,"));
  Serial.print(junctionCount);
  Serial.print(',');
  Serial.print(targetCount);
  Serial.print(',');
  Serial.print((runActive || turnActive) ? 1 : 0);
  Serial.print(',');
  Serial.print(stableJunctionActive ? 1 : 0);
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
  Serial.print(turnActive ? 1 : 0);
  Serial.print(',');
  Serial.println(zTestActive ? 1 : 0);
  Serial.print(F("@S,"));
  Serial.print(blackThreshold);
  Serial.print(',');
  Serial.print(blackIsHigh ? 1 : 0);
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    Serial.print(',');
    Serial.print(rawSensorValues[i]);
  }
  Serial.println();
  Serial.print(F("@G,"));
  Serial.print(imu6050OK ? 1 : 0);
  Serial.print(',');
  Serial.print(imu6500OK ? 1 : 0);
  Serial.print(',');
  Serial.print(gyroRate6050, 2);
  Serial.print(',');
  Serial.print(gyroRate6500, 2);
  Serial.print(',');
  Serial.print(gyroRateAverage, 2);
  Serial.print(',');
  Serial.println(yawAngle, 2);
}

void sampleJunctionSensor() {
  unsigned long now = millis();
  bool rawActive = digitalRead(JUNCTION_PIN) == JUNCTION_ACTIVE_LEVEL;

  if (rawActive != rawJunctionActive) {
    rawJunctionActive = rawActive;
    rawJunctionChangedAt = now;
  }

  if (now - rawJunctionChangedAt >= JUNCTION_DEBOUNCE_MS &&
      stableJunctionActive != rawJunctionActive) {
    stableJunctionActive = rawJunctionActive;
    if (stableJunctionActive && runActive &&
        (junctionCount == 0 ||
         now - lastJunctionCountAt >= JUNCTION_COUNT_INTERVAL_MS)) {
      junctionCount++;
      lastJunctionCountAt = now;
      if (junctionCount >= targetCount) {
        runActive = false;
        stopMotors();
        Serial.println(F("@ACK,TARGET_REACHED"));
      }
    }
  }
}

bool parseNumber(char *token, long minimum, long maximum, long &value) {
  if (!token) return false;
  char *end;
  long parsed = strtol(token, &end, 10);
  if (end == token || *end != '\0' || parsed < minimum || parsed > maximum) {
    return false;
  }
  value = parsed;
  return true;
}

bool hasNoMoreFields() {
  return strtok(NULL, ",") == NULL;
}

void handleSerialCommand(char *line) {
  char *command = strtok(line, ",");
  if (!command) return;

  if (strcmp(command, "CONFIG") == 0) {
    char *targetToken = strtok(NULL, ",");
    char *leftToken = strtok(NULL, ",");
    char *rightToken = strtok(NULL, ",");
    char *thresholdToken = strtok(NULL, ",");
    char *blackHighToken = strtok(NULL, ",");
    long newTarget;
    long newLeftPwm;
    long newRightPwm;
    long newThreshold;
    long newBlackHigh;
    if (runActive || turnActive || !parseNumber(targetToken, 1, 255, newTarget) ||
        !parseNumber(leftToken, 0, MAX_MOTOR_PWM, newLeftPwm) ||
        !parseNumber(rightToken, 0, MAX_MOTOR_PWM, newRightPwm) ||
        !parseNumber(thresholdToken, 0, 1023, newThreshold) ||
        !parseNumber(blackHighToken, 0, 1, newBlackHigh) ||
        !hasNoMoreFields()) {
      Serial.println((runActive || turnActive) ? F("@ERR,STOP_BEFORE_CONFIG")
                               : F("@ERR,CONFIG_FORMAT_OR_RANGE"));
      return;
    }

    targetCount = (uint16_t)newTarget;
    baseLeftPwm = (uint8_t)newLeftPwm;
    baseRightPwm = (uint8_t)newRightPwm;
    blackThreshold = (uint16_t)newThreshold;
    blackIsHigh = newBlackHigh == 1;
    saveSettings();
    Serial.println(F("@ACK,CONFIG_SAVED"));
  } else if (strcmp(command, "RUN") == 0 && hasNoMoreFields()) {
    if (turnActive || zTestActive) {
      Serial.println(turnActive ? F("@ERR,STOP_BEFORE_RUN")
                                : F("@ERR,STOP_ZTEST_BEFORE_RUN"));
      return;
    }
    junctionCount = 0;
    lastLineSide = -1;
    runActive = true;
    lastRunHeartbeat = millis();
    Serial.println(F("@ACK,RUN"));
  } else if (strcmp(command, "ZTEST") == 0 && hasNoMoreFields()) {
    if (runActive || turnActive) {
      Serial.println(F("@ERR,STOP_BEFORE_ZTEST"));
      return;
    }
    if (zTestActive) {
      zTestActive = false;
      Serial.println(F("@ACK,ZTEST_OFF"));
      return;
    }
    if (!imu6050OK && !imu6500OK) {
      Serial.println(F("@ERR,IMU_UNAVAILABLE"));
      return;
    }
    yawAngle = 0.0f;
    lastGyroUpdate = micros();
    zTestActive = true;
    Serial.println(F("@ACK,ZTEST_ON"));
  } else if (strcmp(command, "TURN") == 0) {
    char *direction = strtok(NULL, ",");
    bool turnLeft = direction && strcmp(direction, "LEFT") == 0;
    bool turnRight = direction && strcmp(direction, "RIGHT") == 0;
    if ((!turnLeft && !turnRight) || !hasNoMoreFields()) {
      Serial.println(F("@ERR,TURN_FORMAT"));
      return;
    }
    if (runActive || turnActive) {
      Serial.println(F("@ERR,STOP_BEFORE_TURN"));
      return;
    }
    if (!imu6050OK && !imu6500OK) {
      Serial.println(F("@ERR,IMU_UNAVAILABLE"));
      return;
    }
    startPivotTurn(turnLeft);
  } else if (strcmp(command, "STOP") == 0 && hasNoMoreFields()) {
    runActive = false;
    turnActive = false;
    zTestActive = false;
    stopMotors();
    Serial.println(F("@ACK,STOP"));
  } else if (strcmp(command, "RESET") == 0 && hasNoMoreFields()) {
    if (runActive || turnActive) {
      Serial.println(F("@ERR,STOP_BEFORE_RESET"));
      return;
    }
    junctionCount = 0;
    Serial.println(F("@ACK,RESET"));
  } else if (strcmp(command, "HEARTBEAT") == 0 && hasNoMoreFields()) {
    if (runActive || turnActive) lastRunHeartbeat = millis();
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
  if ((runActive || turnActive) &&
      millis() - lastRunHeartbeat > DRIVE_TIMEOUT_MS) {
    runActive = false;
    turnActive = false;
    zTestActive = false;
    stopMotors();
    Serial.println(F("@ERR,HEARTBEAT_TIMEOUT"));
  }
}

void setup() {
  Serial.begin(115200);
  loadSettings();
  pinMode(JUNCTION_PIN, INPUT);

  const uint8_t motorPins[] = {
    LEFT_RPWM, LEFT_LPWM, LEFT_REN, LEFT_LEN,
    RIGHT_RPWM, RIGHT_LPWM, RIGHT_REN, RIGHT_LEN
  };
  for (uint8_t i = 0; i < sizeof(motorPins); i++) {
    pinMode(motorPins[i], OUTPUT);
    digitalWrite(motorPins[i], LOW);
  }

  bool initialJunctionActive = digitalRead(JUNCTION_PIN) == JUNCTION_ACTIVE_LEVEL;
  stableJunctionActive = initialJunctionActive;
  rawJunctionActive = initialJunctionActive;
  rawJunctionChangedAt = millis();
  stopMotors();

  Serial.println(F("Advanced LFR with dual-IMU turn test ready at 115200 baud."));
  Serial.println(F("Keep the robot stationary while the Z gyros are calibrated."));
  imu6050OK = initializeIMU(imu6050, MPU6050_ID);
  imu6500OK = initializeIMU(imu6500, MPU6500_ID);
  calibrateIMUs();
  Serial.print(F("MPU6050: "));
  Serial.println(imu6050OK ? F("READY") : F("NOT FOUND"));
  Serial.print(F("MPU6500: "));
  Serial.println(imu6500OK ? F("READY") : F("NOT FOUND"));
  Serial.println(F("@T,count,target,active,junction,left,right,error,mask,leftPwm,rightPwm,threshold,blackHigh,turning,zTest"));
}

void loop() {
  handleSerialInput();
  sampleJunctionSensor();
  updateDriveWatchdog();

  currentLineMask = readBlackMask(currentLineError);
  if (turnActive) updatePivotTurn();
  else if (zTestActive && !updateYaw()) {
    zTestActive = false;
    Serial.println(F("@ERR,IMU_READ_FAILED"));
  }
  else if (runActive) followLine(currentLineMask, currentLineError);
  else stopMotors();

  unsigned long now = millis();
  if (now - lastTelemetry >= TELEMETRY_INTERVAL_MS) {
    lastTelemetry = now;
    printTelemetry();
  }
}
