#include <Arduino.h>
#include <EEPROM.h>
#include <stdlib.h>
#include <string.h>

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

const uint8_t DEFAULT_LEFT_PWM = 150;
const uint8_t DEFAULT_RIGHT_PWM = 150;
const uint8_t DEFAULT_TARGET_COUNT = 6;
const uint8_t MAX_MOTOR_PWM = 255;
const uint32_t EEPROM_SETTINGS_MAGIC = 0x424C4652UL;
const uint8_t EEPROM_SETTINGS_VERSION = 1;
const uint8_t GENTLE_TURN_ADJUSTMENT = 30;
const uint8_t SHARP_TURN_ADJUSTMENT = 10;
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

char serialCommandBuffer[48];
uint8_t serialCommandLength = 0;
bool serialCommandOverflow = false;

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

  if (sensorMask == 0) {
    if (lastLineSide < 0) {
      driveSides(baseLeftPwm, -(int)(baseRightPwm / 3));
    } else {
      driveSides(-(int)(baseLeftPwm / 3), baseRightPwm);
    }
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
    driveSides(
      max(0, (int)baseLeftPwm - GENTLE_TURN_ADJUSTMENT),
      min((int)MAX_MOTOR_PWM, (int)baseRightPwm + GENTLE_TURN_ADJUSTMENT)
    );
  } else if (lineError > 0 && lineError <= 3) {
    driveSides(
      min((int)MAX_MOTOR_PWM, (int)baseLeftPwm + GENTLE_TURN_ADJUSTMENT),
      max(0, (int)baseRightPwm - GENTLE_TURN_ADJUSTMENT)
    );
  } else if (lineError < 0) {
    driveSides(0, min((int)MAX_MOTOR_PWM,
                      (int)baseRightPwm + SHARP_TURN_ADJUSTMENT));
  } else {
    driveSides(min((int)MAX_MOTOR_PWM,
                   (int)baseLeftPwm + SHARP_TURN_ADJUSTMENT), 0);
  }
}

void printTelemetry() {
  Serial.print(F("@T,"));
  Serial.print(junctionCount);
  Serial.print(',');
  Serial.print(targetCount);
  Serial.print(',');
  Serial.print(runActive ? 1 : 0);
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
  Serial.println(blackIsHigh ? 1 : 0);
  Serial.print(F("@S,"));
  Serial.print(blackThreshold);
  Serial.print(',');
  Serial.print(blackIsHigh ? 1 : 0);
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    Serial.print(',');
    Serial.print(rawSensorValues[i]);
  }
  Serial.println();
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
    if (runActive || !parseNumber(targetToken, 1, 255, newTarget) ||
        !parseNumber(leftToken, 0, MAX_MOTOR_PWM, newLeftPwm) ||
        !parseNumber(rightToken, 0, MAX_MOTOR_PWM, newRightPwm) ||
        !parseNumber(thresholdToken, 0, 1023, newThreshold) ||
        !parseNumber(blackHighToken, 0, 1, newBlackHigh) ||
        !hasNoMoreFields()) {
      Serial.println(runActive ? F("@ERR,STOP_BEFORE_CONFIG")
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
    junctionCount = 0;
    lastLineSide = -1;
    runActive = true;
    lastRunHeartbeat = millis();
    Serial.println(F("@ACK,RUN"));
  } else if (strcmp(command, "STOP") == 0 && hasNoMoreFields()) {
    runActive = false;
    stopMotors();
    Serial.println(F("@ACK,STOP"));
  } else if (strcmp(command, "RESET") == 0 && hasNoMoreFields()) {
    if (runActive) {
      Serial.println(F("@ERR,STOP_BEFORE_RESET"));
      return;
    }
    junctionCount = 0;
    Serial.println(F("@ACK,RESET"));
  } else if (strcmp(command, "HEARTBEAT") == 0 && hasNoMoreFields()) {
    if (runActive) lastRunHeartbeat = millis();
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
  if (runActive && millis() - lastRunHeartbeat > DRIVE_TIMEOUT_MS) {
    runActive = false;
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

  Serial.println(F("Basic non-PID line follower ready at 115200 baud."));
  Serial.println(F("@T,count,target,running,junction,left,right,error,mask,leftPwm,rightPwm,threshold,blackHigh"));
}

void loop() {
  handleSerialInput();
  sampleJunctionSensor();
  updateDriveWatchdog();

  currentLineMask = readBlackMask(currentLineError);
  if (runActive) followLine(currentLineMask, currentLineError);
  else stopMotors();

  unsigned long now = millis();
  if (now - lastTelemetry >= TELEMETRY_INTERVAL_MS) {
    lastTelemetry = now;
    printTelemetry();
  }
}
