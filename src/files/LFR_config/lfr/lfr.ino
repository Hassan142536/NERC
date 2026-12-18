// Integrated line-following firmware for Arduino Mega 2560.
// Uses QTR analog sensors, the existing dual BTS7960 motor/encoder wiring,
// a D18 junction sensor, MPU6050 yaw control, and two OLEDs.
//
// Install: Keypad, QTRSensors, U8g2.
// Keypad: A calibrates QTR, B runs, C edits PID, # stops/backspaces, * accepts.
// USB serial commands are available through the local Web Serial PID tuner.
// Keep the robot lifted during first motor-direction tests.

#include <Arduino.h>
#include <EEPROM.h>
#include <Keypad.h>
#include <QTRSensors.h>
#include <U8g2lib.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

struct SoftI2CBus;
enum TurnDirection : int8_t;
enum OperatingMode : uint8_t;

// ============================================================
// PIN MAP
// ============================================================

const uint8_t NUM_SENSORS = 8;
const uint8_t QTR_PINS[NUM_SENSORS] = {A0, A1, A2, A3, A4, A5, A6, A7};
const uint8_t JUNCTION_PIN = 18;
const uint8_t JUNCTION_ACTIVE_LEVEL = HIGH;

// Existing motor/encoder configuration:
// Driver 1 controls the odd motors (M1/M3); driver 2 controls even motors
// (M2/M4). Positive commands mean forward on both sides.
const uint8_t DRIVER_COUNT = 2;
const uint8_t MOTOR_RPWM[DRIVER_COUNT] = {2, 12};
const uint8_t MOTOR_LPWM[DRIVER_COUNT] = {11, 13};
const uint8_t MOTOR_REN[DRIVER_COUNT] = {14, 16};
const uint8_t MOTOR_LEN[DRIVER_COUNT] = {15, 17};
const bool MOTOR_INVERT[DRIVER_COUNT] = {false, true};

const uint8_t ENCODER_COUNT = 4;
const uint8_t ENCODER_PIN_A[ENCODER_COUNT] = {22, 25, 26, 28};
const uint8_t ENCODER_PIN_B[ENCODER_COUNT] = {23, 24, 27, 29};
const bool ENCODER_INVERT[ENCODER_COUNT] = {false, true, false, true};

const uint8_t OLED_MOTOR_SCL = 36;
const uint8_t OLED_MOTOR_SDA = 37;
const uint8_t OLED_STATUS_SCL = 34;
const uint8_t OLED_STATUS_SDA = 35;
const bool OLED_STATUS_IS_SH1106 = true;

const uint8_t MPU6050_SDA = 39;
const uint8_t MPU6050_SCL = 38;
const uint8_t MPU_ADDRESS = 0x68;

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
Keypad keypad = Keypad(
  makeKeymap(keypadLayout), keypadRowPins, keypadColPins,
  KEYPAD_ROWS, KEYPAD_COLS
);

// ============================================================
// TUNING
// ============================================================

const uint8_t DEFAULT_NORMAL_SPEED = 200;
const uint8_t TURNING_SPEED = 95;
const uint8_t REVERSE_SPEED = 100;
const uint8_t MAX_MOTOR_SPEED = 255;

const float DEFAULT_LINE_KP = 0.071f;
const float DEFAULT_LINE_KI = 0.0f;
const float DEFAULT_LINE_KD = 0.23f;
const float MAX_PID_COEFFICIENT = 5.0f;
const float DEFAULT_HEADING_KP = 1.0f;
const float MAX_HEADING_KP = 5.0f;
const uint32_t PID_EEPROM_MAGIC = 0x4C465250UL;
const uint8_t PID_EEPROM_VERSION = 1;
const int PID_EEPROM_ADDRESS = 0;

struct PidEepromConfig {
  uint32_t magic;
  uint8_t version;
  float kp;
  float ki;
  float kd;
};

float lineKp = DEFAULT_LINE_KP;
float lineKi = DEFAULT_LINE_KI;
float lineKd = DEFAULT_LINE_KD;
float headingKp = DEFAULT_HEADING_KP;
uint8_t normalSpeed = DEFAULT_NORMAL_SPEED;
const float LINE_INTEGRAL_LIMIT = 5000.0f;
const uint16_t LINE_TARGET = 3500;
const uint16_t LINE_BLACK_THRESHOLD = 500;
const uint16_t LINE_CENTER_MIN = 3000;
const uint16_t LINE_CENTER_MAX = 4000;
unsigned int junctionStopCount = 6;

const unsigned long CONTROL_INTERVAL_MS = 10;
const unsigned long JUNCTION_DEBOUNCE_MS = 5;
const unsigned long TURN_REVERSE_MS = 250;
const unsigned long TURN_LEAVE_TIMEOUT_MS = 1200;
const unsigned long TURN_ACQUIRE_TIMEOUT_MS = 2500;
const unsigned long TURN_SETTLE_MS = 20;
const float TURN_MAX_YAW_DEG = 160.0f;
const unsigned long OLED_REFRESH_MS = 180;
const unsigned long SERIAL_REFRESH_MS = 50;
const unsigned long WEB_CONTROL_TIMEOUT_MS = 2000;
const uint16_t QTR_CALIBRATION_SAMPLES = 100;
const unsigned long KEYPAD_DEBOUNCE_MS = 30;

const uint16_t GYRO_CALIBRATION_SAMPLES = 500;
const uint8_t GYRO_CALIBRATION_DELAY_MS = 3;
const float GYRO_SCALE = 131.0f;
const float GYRO_YAW_CORRECTION = 4.0f;
const float GYRO_Z_DEADBAND_DPS = 0.5f;
const float MAX_HEADING_CORRECTION = 50.0f;

// ============================================================
// SENSOR / DISPLAY OBJECTS
// ============================================================

QTRSensors qtr;
uint16_t lineReadings[NUM_SENSORS];

U8G2_SSD1306_128X64_NONAME_1_SW_I2C oledMotor(
  U8G2_R0, OLED_MOTOR_SCL, OLED_MOTOR_SDA, U8X8_PIN_NONE
);
#if OLED_STATUS_IS_SH1106
U8G2_SH1106_128X64_NONAME_1_SW_I2C oledStatus(
  U8G2_R0, OLED_STATUS_SCL, OLED_STATUS_SDA, U8X8_PIN_NONE
);
#else
U8G2_SSD1306_128X64_NONAME_1_SW_I2C oledStatus(
  U8G2_R0, OLED_STATUS_SCL, OLED_STATUS_SDA, U8X8_PIN_NONE
);
#endif

// ============================================================
// QUADRATURE ENCODERS (D22-D29 = MEGA PORTA)
// ============================================================

const int8_t QUADRATURE_DECODE[16] = {
   0, +1, -1,  0,
  -1,  0,  0, +1,
  +1,  0,  0, -1,
   0, -1, +1,  0
};

volatile long encoderCounts[ENCODER_COUNT] = {0, 0, 0, 0};
volatile uint8_t encoderPreviousState[ENCODER_COUNT];
volatile uint8_t encoderPreviousPortA;
uint8_t encoderMaskA[ENCODER_COUNT];
uint8_t encoderMaskB[ENCODER_COUNT];

ISR(TIMER5_COMPA_vect) {
  uint8_t portA = PINA;
  if (portA == encoderPreviousPortA) return;
  encoderPreviousPortA = portA;

  for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
    uint8_t current = ((portA & encoderMaskA[i]) ? 2 : 0) |
                      ((portA & encoderMaskB[i]) ? 1 : 0);
    if (current != encoderPreviousState[i]) {
      int8_t step = QUADRATURE_DECODE[(encoderPreviousState[i] << 2) | current];
      encoderCounts[i] += ENCODER_INVERT[i] ? -step : step;
      encoderPreviousState[i] = current;
    }
  }
}

void startEncoderTimer() {
  noInterrupts();
  TCCR5A = 0;
  TCCR5B = (1 << WGM52) | (1 << CS51);  // CTC, prescaler 8
  OCR5A = 99;                           // 20 kHz at 16 MHz
  TCNT5 = 0;
  TIMSK5 = (1 << OCIE5A);
  interrupts();
}

void readEncoderCounts(long output[ENCODER_COUNT]) {
  noInterrupts();
  for (uint8_t i = 0; i < ENCODER_COUNT; i++) output[i] = encoderCounts[i];
  interrupts();
}

long encoderSnapshot[ENCODER_COUNT] = {0, 0, 0, 0};
long encoderSpeed[ENCODER_COUNT] = {0, 0, 0, 0};
unsigned long lastEncoderSample = 0;

void updateEncoderSpeeds() {
  unsigned long now = millis();
  unsigned long elapsed = now - lastEncoderSample;
  if (elapsed < 100) return;
  lastEncoderSample = now;

  long current[ENCODER_COUNT];
  readEncoderCounts(current);
  for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
    encoderSpeed[i] = ((current[i] - encoderSnapshot[i]) * 1000L) / elapsed;
    encoderSnapshot[i] = current[i];
  }
}

// ============================================================
// MPU6050 SOFTWARE-I2C, BIAS-CORRECTED Z GYRO
// ============================================================

struct SoftI2CBus {
  uint8_t sda;
  uint8_t scl;
};

SoftI2CBus imu6050 = {MPU6050_SDA, MPU6050_SCL};
bool imu6050OK = false;
float gyroBias6050 = 0.0f;
float gyroZ6050 = 0.0f;
float yawEstimate = 0.0f;
float straightHeadingTarget = 0.0f;
unsigned long lastGyroUpdate = 0;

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

void i2cStart(SoftI2CBus &bus) {
  i2cRelease(bus.sda);
  i2cRelease(bus.scl);
  i2cDelay();
  i2cLow(bus.sda);
  i2cDelay();
  i2cLow(bus.scl);
}

void i2cStop(SoftI2CBus &bus) {
  i2cLow(bus.sda);
  i2cDelay();
  i2cRelease(bus.scl);
  i2cDelay();
  i2cRelease(bus.sda);
  i2cDelay();
}

bool i2cWriteByte(SoftI2CBus &bus, uint8_t value) {
  for (uint8_t bit = 0; bit < 8; bit++) {
    if (value & 0x80) i2cRelease(bus.sda);
    else i2cLow(bus.sda);
    i2cDelay();
    i2cRelease(bus.scl);
    i2cDelay();
    i2cLow(bus.scl);
    value <<= 1;
  }
  i2cRelease(bus.sda);
  i2cDelay();
  i2cRelease(bus.scl);
  i2cDelay();
  bool acknowledged = digitalRead(bus.sda) == LOW;
  i2cLow(bus.scl);
  return acknowledged;
}

uint8_t i2cReadByte(SoftI2CBus &bus, bool acknowledge) {
  uint8_t value = 0;
  i2cRelease(bus.sda);
  for (uint8_t bit = 0; bit < 8; bit++) {
    value <<= 1;
    i2cRelease(bus.scl);
    i2cDelay();
    if (digitalRead(bus.sda)) value |= 1;
    i2cLow(bus.scl);
    i2cDelay();
  }
  if (acknowledge) i2cLow(bus.sda);
  else i2cRelease(bus.sda);
  i2cRelease(bus.scl);
  i2cDelay();
  i2cLow(bus.scl);
  i2cRelease(bus.sda);
  return value;
}

bool imuWrite(SoftI2CBus &bus, uint8_t reg, uint8_t value) {
  i2cStart(bus);
  bool acknowledged = i2cWriteByte(bus, MPU_ADDRESS << 1);
  acknowledged = i2cWriteByte(bus, reg) && acknowledged;
  acknowledged = i2cWriteByte(bus, value) && acknowledged;
  i2cStop(bus);
  return acknowledged;
}

bool imuRead(SoftI2CBus &bus, uint8_t reg, uint8_t *data, uint8_t length) {
  i2cStart(bus);
  if (!i2cWriteByte(bus, MPU_ADDRESS << 1)) {
    i2cStop(bus);
    return false;
  }
  if (!i2cWriteByte(bus, reg)) {
    i2cStop(bus);
    return false;
  }
  i2cStart(bus);
  if (!i2cWriteByte(bus, (MPU_ADDRESS << 1) | 1)) {
    i2cStop(bus);
    return false;
  }
  for (uint8_t i = 0; i < length; i++) {
    data[i] = i2cReadByte(bus, i + 1 < length);
  }
  i2cStop(bus);
  return true;
}

uint8_t imuWhoAmI(SoftI2CBus &bus) {
  uint8_t id = 0;
  return imuRead(bus, 0x75, &id, 1) ? id : 0;
}

bool initializeIMU(SoftI2CBus &bus, uint8_t expectedId) {
  uint8_t id = imuWhoAmI(bus);
  Serial.print(F("IMU ID 0x"));
  Serial.println(id, HEX);
  if (id != expectedId) return false;

  if (!imuWrite(bus, 0x6B, 0x01)) return false;
  delay(10);
  if (!imuWrite(bus, 0x19, 4)) return false;  // 200 Hz sample rate
  if (!imuWrite(bus, 0x1A, 0x03)) return false;
  if (!imuWrite(bus, 0x1B, 0x00)) return false;  // +/-250 deg/s
  if (!imuWrite(bus, 0x1C, 0x00)) return false;  // +/-2 g
  if (id == 0x70 && !imuWrite(bus, 0x1D, 0x03)) return false;
  return true;
}

bool readGyroZ(SoftI2CBus &bus, int16_t &reading) {
  uint8_t bytes[2];
  if (!imuRead(bus, 0x47, bytes, 2)) return false;
  reading = (int16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
  return true;
}

void calibrateImu6050() {
  long sum6050 = 0;
  uint16_t valid6050 = 0;
  Serial.println(F("Keep MPU6050 still: calibrating gyro bias."));

  for (uint16_t i = 0; i < GYRO_CALIBRATION_SAMPLES; i++) {
    int16_t value;
    if (imu6050OK && readGyroZ(imu6050, value)) {
      sum6050 += value;
      valid6050++;
    }
    delay(GYRO_CALIBRATION_DELAY_MS);
  }

  if (valid6050 >= GYRO_CALIBRATION_SAMPLES / 2) {
    gyroBias6050 = (float)sum6050 / valid6050;
  } else {
    imu6050OK = false;
  }
  Serial.print(F("Valid MPU6050 calibration samples: "));
  Serial.println(valid6050);
}

void updateImuYaw() {
  int16_t raw6050 = 0;
  bool valid6050 = imu6050OK && readGyroZ(imu6050, raw6050);

  gyroZ6050 = valid6050 ? (raw6050 - gyroBias6050) / GYRO_SCALE : 0.0f;
  if (fabs(gyroZ6050) < GYRO_Z_DEADBAND_DPS) gyroZ6050 = 0.0f;
  if (!valid6050) return;

  unsigned long now = micros();
  if (lastGyroUpdate != 0) {
    float dt = (now - lastGyroUpdate) / 1000000.0f;
    if (dt > 0.0f && dt <= 0.1f) {
      yawEstimate += gyroZ6050 * GYRO_YAW_CORRECTION * dt;
    }
  }
  lastGyroUpdate = now;
}

// ============================================================
// MOTOR OUTPUT
// ============================================================

int currentLeftSpeed = 0;
int currentRightSpeed = 0;

void driveDriver(uint8_t driver, int speed) {
  speed = constrain(speed, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
  if (MOTOR_INVERT[driver]) speed = -speed;

  if (speed == 0) {
    digitalWrite(MOTOR_REN[driver], LOW);
    digitalWrite(MOTOR_LEN[driver], LOW);
    analogWrite(MOTOR_RPWM[driver], 0);
    analogWrite(MOTOR_LPWM[driver], 0);
    return;
  }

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

void driveSides(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
  if (leftSpeed == currentLeftSpeed && rightSpeed == currentRightSpeed) return;
  currentLeftSpeed = leftSpeed;
  currentRightSpeed = rightSpeed;
  driveDriver(0, leftSpeed);
  driveDriver(1, rightSpeed);
}

void stopMotors() {
  driveSides(0, 0);
}

// ============================================================
// LINE FOLLOWING AND JUNCTION ROUTE
// ============================================================

enum RobotState : uint8_t {
  FOLLOW_LINE,
  TURN_REVERSE,
  TURN_LEAVE_LINE,
  TURN_FIND_LINE,
  TURN_SETTLE,
  ROBOT_STOPPED
};

enum TurnDirection : int8_t {
  TURN_RIGHT = -1,
  TURN_LEFT = 1
};

enum OperatingMode : uint8_t {
  MODE_WAITING,
  MODE_CALIBRATING,
  MODE_RUNNING,
  MODE_PID_CONFIG,
  MODE_MANUAL
};

OperatingMode operatingMode = MODE_WAITING;
RobotState robotState = ROBOT_STOPPED;
TurnDirection activeTurn = TURN_LEFT;
unsigned int junctionCount = 0;
uint16_t calibrationProgress = 0;
bool qtrCalibrated = false;
bool junctionCandidate = false;
bool junctionStable = false;
unsigned long junctionCandidateSince = 0;
unsigned long robotStateSince = 0;
unsigned long lastControlUpdate = 0;
unsigned long lastOledUpdate = 0;
unsigned long lastSerialUpdate = 0;
unsigned long lastOledPageControl = 0;
uint16_t linePosition = LINE_TARGET;
bool lineVisible = false;
float previousError = 0.0f;
float integralError = 0.0f;
float turnStartYaw = 0.0f;
const char *statusMessage = "Select A or B";
float pidEditValues[3];
char pidEntry[12];
uint8_t pidEntryLength = 0;
uint8_t pidEditIndex = 0;
char serialCommandBuffer[64];
uint8_t serialCommandLength = 0;
bool serialCommandOverflow = false;
bool webRunActive = false;
unsigned long lastWebHeartbeat = 0;
void printTelemetry();

bool isLineVisible() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (lineReadings[i] >= LINE_BLACK_THRESHOLD) return true;
  }
  return false;
}

void beginTurn(TurnDirection direction) {
  activeTurn = direction;
  yawEstimate = 0.0f;
  turnStartYaw = yawEstimate;
  robotState = TURN_REVERSE;
  robotStateSince = millis();
  statusMessage = direction == TURN_LEFT ? "Turning left" : "Turning right";
  integralError = 0.0f;
  previousError = 0.0f;
  Serial.print(F("Junction "));
  Serial.print(junctionCount);
  Serial.println(direction == TURN_LEFT ? F(": left turn") : F(": right turn"));
  driveSides(-REVERSE_SPEED, -REVERSE_SPEED);
}

bool isRouteRight(unsigned int count) {
  return count == 12 || count == 13 || count == 22 || count == 23;
}

bool isRouteLeft(unsigned int count) {
  return count == 5 || count == 8 || count == 17 || count == 18;
}

void handleJunction() {
  Serial.print(F("Junction count: "));
  Serial.println(junctionCount);

  if (junctionCount >= junctionStopCount) {
    stopMotors();
    operatingMode = MODE_WAITING;
    robotState = ROBOT_STOPPED;
    webRunActive = false;
    statusMessage = "STOP: route complete";
    Serial.println(F("Junction limit reached; robot stopped."));
  } else if (operatingMode == MODE_MANUAL) {
    statusMessage = "Manual drive";
  } else if (isRouteRight(junctionCount)) {
    beginTurn(TURN_RIGHT);
  } else if (isRouteLeft(junctionCount)) {
    beginTurn(TURN_LEFT);
  }
}

void updateJunctionSensor() {
  unsigned long now = millis();
  bool rawActive = digitalRead(JUNCTION_PIN) == JUNCTION_ACTIVE_LEVEL;

  if (rawActive != junctionCandidate) {
    junctionCandidate = rawActive;
    junctionCandidateSince = now;
  }

  if (now - junctionCandidateSince >= JUNCTION_DEBOUNCE_MS &&
      junctionStable != junctionCandidate) {
    junctionStable = junctionCandidate;
    if (junctionStable &&
        (robotState == FOLLOW_LINE || operatingMode == MODE_MANUAL)) {
      junctionCount++;
      handleJunction();
      printTelemetry();
    }
  }
}

void updateLineFollower() {
  float error = (float)LINE_TARGET - linePosition;
  integralError += error;
  integralError = constrain(integralError, -LINE_INTEGRAL_LIMIT, LINE_INTEGRAL_LIMIT);
  float derivative = error - previousError;
  float lineCorrection = lineKp * error +
                         lineKi * integralError +
                         lineKd * derivative;
  float headingError = straightHeadingTarget - yawEstimate;
  float headingCorrection = constrain(
    headingKp * headingError, -MAX_HEADING_CORRECTION, MAX_HEADING_CORRECTION
  );
  float correction = lineCorrection + headingCorrection;
  previousError = error;

  int leftSpeed = (int)(normalSpeed + correction);
  int rightSpeed = (int)(normalSpeed - correction);
  leftSpeed = constrain(leftSpeed, 0, MAX_MOTOR_SPEED);
  rightSpeed = constrain(rightSpeed, 0, MAX_MOTOR_SPEED);
  driveSides(leftSpeed, rightSpeed);
}

void updateTurnState() {
  unsigned long now = millis();
  unsigned long elapsed = now - robotStateSince;
  int left = activeTurn == TURN_LEFT ? TURNING_SPEED : -TURNING_SPEED;
  int right = -left;

  if (robotState == TURN_REVERSE) {
    driveSides(-REVERSE_SPEED, -REVERSE_SPEED);
    if (elapsed >= TURN_REVERSE_MS) {
      robotState = TURN_LEAVE_LINE;
      robotStateSince = now;
      turnStartYaw = yawEstimate;
      driveSides(left, right);
    }
    return;
  }

  if (robotState == TURN_LEAVE_LINE) {
    driveSides(left, right);
    if (!lineVisible || elapsed >= TURN_LEAVE_TIMEOUT_MS) {
      robotState = TURN_FIND_LINE;
      robotStateSince = now;
    }
    return;
  }

  if (robotState == TURN_FIND_LINE) {
    driveSides(left, right);

    if (lineVisible && linePosition >= LINE_CENTER_MIN &&
        linePosition <= LINE_CENTER_MAX) {
      stopMotors();
      robotState = TURN_SETTLE;
      robotStateSince = now;
      return;
    }

    if (imu6050OK &&
        fabs(yawEstimate - turnStartYaw) >= TURN_MAX_YAW_DEG) {
      stopMotors();
      operatingMode = MODE_WAITING;
      robotState = ROBOT_STOPPED;
      webRunActive = false;
      statusMessage = "STOP: turn yaw limit";
      Serial.println(F("Turn yaw safety limit reached; robot stopped."));
      return;
    }

    if (elapsed >= TURN_ACQUIRE_TIMEOUT_MS) {
      stopMotors();
      operatingMode = MODE_WAITING;
      robotState = ROBOT_STOPPED;
      webRunActive = false;
      statusMessage = "STOP: line not found";
      Serial.println(F("Turn timed out without reacquiring line."));
    }
    return;
  }

  if (robotState == TURN_SETTLE && elapsed >= TURN_SETTLE_MS) {
    robotState = FOLLOW_LINE;
    robotStateSince = now;
    straightHeadingTarget = yawEstimate;
    previousError = 0.0f;
    integralError = 0.0f;
    statusMessage = "Following line";
  }
}

void updateControl() {
  unsigned long now = millis();
  if (now - lastControlUpdate < CONTROL_INTERVAL_MS) return;
  lastControlUpdate = now;

  updateEncoderSpeeds();
  updateImuYaw();

  if (operatingMode == MODE_CALIBRATING) {
    stopMotors();
    if (calibrationProgress < QTR_CALIBRATION_SAMPLES) {
      qtr.calibrate();
      calibrationProgress++;
    }
    if (calibrationProgress >= QTR_CALIBRATION_SAMPLES) {
      operatingMode = MODE_WAITING;
      qtrCalibrated = true;
      robotState = ROBOT_STOPPED;
      digitalWrite(LED_BUILTIN, LOW);
      statusMessage = "Cal done: B to run";
      Serial.println(F("QTR calibration complete. Press B to run."));
    }
    return;
  }

  if (operatingMode == MODE_MANUAL) {
    updateJunctionSensor();
    return;
  }

  if (operatingMode != MODE_RUNNING) {
    stopMotors();
    return;
  }

  linePosition = qtr.readLineBlack(lineReadings);
  lineVisible = isLineVisible();
  updateJunctionSensor();

  if (robotState == FOLLOW_LINE) {
    updateLineFollower();
  } else if (robotState == TURN_REVERSE ||
             robotState == TURN_LEAVE_LINE ||
             robotState == TURN_FIND_LINE ||
             robotState == TURN_SETTLE) {
    updateTurnState();
  } else {
    stopMotors();
  }
}

void startQtrCalibration() {
  stopMotors();
  webRunActive = false;
  operatingMode = MODE_CALIBRATING;
  robotState = ROBOT_STOPPED;
  qtrCalibrated = false;
  calibrationProgress = 0;
  qtr.resetCalibration();
  digitalWrite(LED_BUILTIN, HIGH);
  statusMessage = "Move over black/white";
  Serial.println(F("QTR calibration started. Sweep sensors over black and white."));
}

void startLineFollowing() {
  if (!qtrCalibrated) {
    statusMessage = "Press A to calibrate";
    Serial.println(F("Run refused: calibrate QTR first with A."));
    return;
  }

  stopMotors();
  webRunActive = false;
  operatingMode = MODE_RUNNING;
  robotState = FOLLOW_LINE;
  junctionCount = 0;
  previousError = 0.0f;
  integralError = 0.0f;
  junctionCandidate = digitalRead(JUNCTION_PIN) == JUNCTION_ACTIVE_LEVEL;
  junctionStable = junctionCandidate;
  junctionCandidateSince = millis();
  yawEstimate = 0.0f;
  straightHeadingTarget = yawEstimate;
  lastGyroUpdate = micros();
  statusMessage = "START: forward";
  Serial.println(F("Line-following run started."));
}

void startManualControl() {
  if (operatingMode != MODE_WAITING) {
    statusMessage = "Stop bot before manual";
    return;
  }

  stopMotors();
  operatingMode = MODE_MANUAL;
  robotState = ROBOT_STOPPED;
  junctionCount = 0;
  junctionCandidate = digitalRead(JUNCTION_PIN) == JUNCTION_ACTIVE_LEVEL;
  junctionStable = junctionCandidate;
  junctionCandidateSince = millis();
  webRunActive = true;
  lastWebHeartbeat = millis();
  statusMessage = "Manual WASD mode";
  Serial.println(F("Manual WASD control started."));
}

void applyManualDirection(char direction, uint8_t pwm) {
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
  lastWebHeartbeat = millis();
  statusMessage = "Manual drive";
}

bool isValidPidValue(float value) {
  return value >= 0.0f && value <= MAX_PID_COEFFICIENT;
}

void loadPidConfig() {
  PidEepromConfig stored;
  EEPROM.get(PID_EEPROM_ADDRESS, stored);

  if (stored.magic == PID_EEPROM_MAGIC &&
      stored.version == PID_EEPROM_VERSION &&
      isValidPidValue(stored.kp) &&
      isValidPidValue(stored.ki) &&
      isValidPidValue(stored.kd)) {
    lineKp = stored.kp;
    lineKi = stored.ki;
    lineKd = stored.kd;
    Serial.println(F("Loaded PID settings from EEPROM."));
  } else {
    lineKp = DEFAULT_LINE_KP;
    lineKi = DEFAULT_LINE_KI;
    lineKd = DEFAULT_LINE_KD;
    Serial.println(F("Using default PID settings."));
  }

  Serial.print(F("Kp="));
  Serial.print(lineKp, 3);
  Serial.print(F(" Ki="));
  Serial.print(lineKi, 3);
  Serial.print(F(" Kd="));
  Serial.println(lineKd, 3);
}

void persistPidValues(float kp, float ki, float kd) {
  PidEepromConfig stored = {
    PID_EEPROM_MAGIC,
    PID_EEPROM_VERSION,
    kp,
    ki,
    kd
  };
  EEPROM.put(PID_EEPROM_ADDRESS, stored);
}

void savePidConfig() {
  lineKp = pidEditValues[0];
  lineKi = pidEditValues[1];
  lineKd = pidEditValues[2];
  persistPidValues(lineKp, lineKi, lineKd);
  operatingMode = MODE_WAITING;
  robotState = ROBOT_STOPPED;
  statusMessage = "PID saved to EEPROM";
  Serial.println(F("PID settings saved to EEPROM."));
  Serial.print(F("Kp="));
  Serial.print(lineKp, 3);
  Serial.print(F(" Ki="));
  Serial.print(lineKi, 3);
  Serial.print(F(" Kd="));
  Serial.println(lineKd, 3);
}

void startPidConfiguration() {
  if (operatingMode != MODE_WAITING) {
    statusMessage = "Stop bot before PID";
    return;
  }

  stopMotors();
  pidEditValues[0] = lineKp;
  pidEditValues[1] = lineKi;
  pidEditValues[2] = lineKd;
  pidEditIndex = 0;
  pidEntryLength = 0;
  pidEntry[0] = '\0';
  operatingMode = MODE_PID_CONFIG;
  statusMessage = "Enter Kp, then *";
}

void handlePidConfigurationKey(char key) {
  if (key == '#') {
    if (pidEntryLength > 0) {
      pidEntry[--pidEntryLength] = '\0';
      statusMessage = "Entry deleted";
    } else {
      operatingMode = MODE_WAITING;
      statusMessage = "PID edit cancelled";
    }
    return;
  }

  if (key == '*') {
    if (pidEntryLength == 0) {
      statusMessage = "Enter a PID value";
      return;
    }

    float value = atof(pidEntry);
    if (!isValidPidValue(value)) {
      statusMessage = "Use value 0 to 5";
      return;
    }

    pidEditValues[pidEditIndex] = value;
    pidEntryLength = 0;
    pidEntry[0] = '\0';

    if (pidEditIndex < 2) {
      pidEditIndex++;
      statusMessage = pidEditIndex == 1 ? "Enter Ki, then *" : "Enter Kd, then *";
    } else {
      savePidConfig();
    }
    return;
  }

  if (key >= '0' && key <= '9') {
    if (pidEntryLength < sizeof(pidEntry) - 1) {
      pidEntry[pidEntryLength++] = key;
      pidEntry[pidEntryLength] = '\0';
      statusMessage = "Type value, * accepts";
    }
    return;
  }

  if (key == 'D' && pidEntryLength < sizeof(pidEntry) - 2 &&
      strchr(pidEntry, '.') == NULL) {
    if (pidEntryLength == 0) {
      pidEntry[pidEntryLength++] = '0';
    }
    pidEntry[pidEntryLength++] = '.';
    pidEntry[pidEntryLength] = '\0';
    statusMessage = "Type value, * accepts";
  }
}

void handleKeypad() {
  char key = keypad.getKey();
  if (!key) return;

  if (operatingMode == MODE_PID_CONFIG) {
    handlePidConfigurationKey(key);
  } else if (key == 'A') {
    startQtrCalibration();
  } else if (key == 'B') {
    if (operatingMode == MODE_RUNNING) {
      return;
    } else if (operatingMode == MODE_CALIBRATING) {
      statusMessage = "Calibration running";
    } else {
      startLineFollowing();
    }
  } else if (key == 'C') {
    startPidConfiguration();
  } else if (key == '#') {
    stopMotors();
    operatingMode = MODE_WAITING;
    robotState = ROBOT_STOPPED;
    webRunActive = false;
    digitalWrite(LED_BUILTIN, LOW);
    statusMessage = qtrCalibrated ? "STOPPED: B to run" : "STOPPED: A calibrate";
    Serial.println(F("Stop key pressed; motors disabled."));
  }
}

bool parseFloatToken(char *token, float minimum, float maximum, float &value) {
  if (!token) return false;
  char *cursor = token;
  if (*cursor == '-' || *cursor == '+') cursor++;
  bool hasDigit = false;
  bool hasDecimal = false;
  for (; *cursor; cursor++) {
    if (*cursor >= '0' && *cursor <= '9') {
      hasDigit = true;
    } else if (*cursor == '.' && !hasDecimal) {
      hasDecimal = true;
    } else {
      return false;
    }
  }
  if (!hasDigit) return false;

  value = atof(token);
  return isfinite(value) && value >= minimum && value <= maximum;
}

bool parseIntegerToken(char *token, long minimum, long maximum, long &value) {
  if (!token) return false;
  char *end;
  value = strtol(token, &end, 10);
  return end != token && *end == '\0' &&
         value >= minimum && value <= maximum;
}

void handleSerialCommand(char *commandLine) {
  char *command = strtok(commandLine, ",");
  if (!command) return;

  if (strcmp(command, "PID") == 0) {
    char *kpToken = strtok(NULL, ",");
    char *kiToken = strtok(NULL, ",");
    char *kdToken = strtok(NULL, ",");
    float kp;
    float ki;
    float kd;
    if (strtok(NULL, ",") ||
        !parseFloatToken(kpToken, 0.0f, MAX_PID_COEFFICIENT, kp) ||
        !parseFloatToken(kiToken, 0.0f, MAX_PID_COEFFICIENT, ki) ||
        !parseFloatToken(kdToken, 0.0f, MAX_PID_COEFFICIENT, kd)) {
      Serial.println(F("@ERR,PID_RANGE_OR_FORMAT"));
      return;
    }

    lineKp = kp;
    lineKi = ki;
    lineKd = kd;
    statusMessage = "PID updated by web";
    Serial.println(F("@ACK,PID"));
  } else if (strcmp(command, "HEADING") == 0) {
    float value;
    if (!parseFloatToken(strtok(NULL, ","), -MAX_HEADING_KP,
                         MAX_HEADING_KP, value) || strtok(NULL, ",")) {
      Serial.println(F("@ERR,HEADING_RANGE_OR_FORMAT"));
      return;
    }
    headingKp = value;
    statusMessage = "Heading gain updated";
    Serial.println(F("@ACK,HEADING"));
  } else if (strcmp(command, "PWM") == 0) {
    long value;
    if (!parseIntegerToken(strtok(NULL, ","), 0, MAX_MOTOR_SPEED, value) ||
        strtok(NULL, ",")) {
      Serial.println(F("@ERR,PWM_RANGE_OR_FORMAT"));
      return;
    }
    normalSpeed = (uint8_t)value;
    statusMessage = "Motor PWM updated";
    Serial.println(F("@ACK,PWM"));
  } else if (strcmp(command, "TARGET") == 0) {
    long value;
    if (!parseIntegerToken(strtok(NULL, ","), 1, 255, value) ||
        strtok(NULL, ",")) {
      Serial.println(F("@ERR,TARGET_RANGE_OR_FORMAT"));
      return;
    }
    junctionStopCount = (unsigned int)value;
    if ((operatingMode == MODE_RUNNING || operatingMode == MODE_MANUAL) &&
        junctionCount >= junctionStopCount) {
      stopMotors();
      operatingMode = MODE_WAITING;
      robotState = ROBOT_STOPPED;
      webRunActive = false;
      statusMessage = "STOP: route complete";
    }
    Serial.println(F("@ACK,TARGET"));
  } else if (strcmp(command, "MANUAL") == 0 && !strtok(NULL, ",")) {
    if (operatingMode == MODE_MANUAL) {
      webRunActive = true;
      lastWebHeartbeat = millis();
      Serial.println(F("@ACK,MANUAL"));
    } else {
      startManualControl();
      Serial.println(operatingMode == MODE_MANUAL
                       ? F("@ACK,MANUAL") : F("@ERR,MODE_BUSY"));
    }
  } else if (strcmp(command, "MOVE") == 0) {
    char *directionToken = strtok(NULL, ",");
    char *pwmToken = strtok(NULL, ",");
    long pwm;
    if (operatingMode != MODE_MANUAL || !directionToken ||
        strlen(directionToken) != 1 || !strchr("WASD", directionToken[0]) ||
        !parseIntegerToken(pwmToken, 0, MAX_MOTOR_SPEED, pwm) ||
        strtok(NULL, ",")) {
      Serial.println(F("@ERR,MOVE_FORMAT_OR_MODE"));
      return;
    }
    applyManualDirection(directionToken[0], (uint8_t)pwm);
    Serial.println(F("@ACK,MOVE"));
  } else if (strcmp(command, "RELEASE") == 0 && !strtok(NULL, ",")) {
    if (operatingMode == MODE_MANUAL) {
      stopMotors();
      statusMessage = "Manual drive";
    }
    Serial.println(F("@ACK,RELEASE"));
  } else if (strcmp(command, "CLEAR") == 0 && !strtok(NULL, ",")) {
    stopMotors();
    operatingMode = MODE_WAITING;
    robotState = ROBOT_STOPPED;
    webRunActive = false;
    junctionCount = 0;
    junctionCandidate = digitalRead(JUNCTION_PIN) == JUNCTION_ACTIVE_LEVEL;
    junctionStable = junctionCandidate;
    junctionCandidateSince = millis();
    statusMessage = "Counter reset";
    Serial.println(F("@ACK,CLEAR"));
  } else if (strcmp(command, "RUN") == 0 && !strtok(NULL, ",")) {
    if (operatingMode == MODE_RUNNING) {
      webRunActive = true;
      lastWebHeartbeat = millis();
      Serial.println(F("@ACK,RUN"));
    } else if (operatingMode != MODE_WAITING) {
      Serial.println(F("@ERR,MODE_BUSY"));
    } else {
      startLineFollowing();
      if (operatingMode == MODE_RUNNING) {
        webRunActive = true;
        lastWebHeartbeat = millis();
      }
      Serial.println(operatingMode == MODE_RUNNING
                       ? F("@ACK,RUN") : F("@ERR,QTR_NOT_CALIBRATED"));
    }
  } else if (strcmp(command, "STOP") == 0 && !strtok(NULL, ",")) {
    stopMotors();
    operatingMode = MODE_WAITING;
    robotState = ROBOT_STOPPED;
    webRunActive = false;
    statusMessage = "Stopped by web";
    Serial.println(F("@ACK,STOP"));
  } else if (strcmp(command, "CAL") == 0 && !strtok(NULL, ",")) {
    startQtrCalibration();
    Serial.println(F("@ACK,CAL"));
  } else if (strcmp(command, "HEARTBEAT") == 0 && !strtok(NULL, ",")) {
    if (webRunActive) lastWebHeartbeat = millis();
  } else if (strcmp(command, "SAVE_PID") == 0 && !strtok(NULL, ",")) {
    persistPidValues(lineKp, lineKi, lineKd);
    statusMessage = "PID saved to EEPROM";
    Serial.println(F("@ACK,SAVED"));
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
      continue;
    }

    if (!serialCommandOverflow &&
        serialCommandLength < sizeof(serialCommandBuffer) - 1) {
      serialCommandBuffer[serialCommandLength++] = incoming;
    } else {
      serialCommandOverflow = true;
    }
  }
}

void updateWebControlWatchdog() {
  if (webRunActive &&
      millis() - lastWebHeartbeat > WEB_CONTROL_TIMEOUT_MS) {
    stopMotors();
    operatingMode = MODE_WAITING;
    robotState = ROBOT_STOPPED;
    webRunActive = false;
    statusMessage = "STOP: web link lost";
    Serial.println(F("@ERR,WEB_LINK_TIMEOUT"));
  }
}

// ============================================================
// OLED TELEMETRY
// ============================================================

char displayLine[24];

const char* modeName() {
  if (operatingMode == MODE_CALIBRATING) return "CALIBRATION";
  if (operatingMode == MODE_RUNNING) return "RUN";
  if (operatingMode == MODE_PID_CONFIG) return "PID EDIT";
  if (operatingMode == MODE_MANUAL) return "MANUAL";
  return "READY";
}

const char* motorDirectionName(int speed) {
  if (speed > 0) return "FWD";
  if (speed < 0) return "REV";
  return "STOP";
}

void drawMotorOled() {
  oledMotor.firstPage();
  do {
    oledMotor.setFont(u8g2_font_6x10_tf);
    if (operatingMode == MODE_CALIBRATING) {
      oledMotor.drawStr(0, 10, "QTR CALIBRATION");
      oledMotor.drawStr(0, 22, "Sweep over black/white");
      snprintf(displayLine, sizeof(displayLine), "Samples: %u/%u",
               calibrationProgress, QTR_CALIBRATION_SAMPLES);
      oledMotor.drawStr(0, 34, displayLine);
      oledMotor.drawStr(0, 46, "Motors: STOP");
      oledMotor.drawStr(0, 58, "# cancels");
    } else if (operatingMode == MODE_PID_CONFIG) {
      static const char *pidNames[3] = {"Kp", "Ki", "Kd"};
      oledMotor.drawStr(0, 10, "PID SETUP");
      snprintf(displayLine, sizeof(displayLine), "Enter %s (%u/3)",
               pidNames[pidEditIndex], (unsigned int)(pidEditIndex + 1));
      oledMotor.drawStr(0, 22, displayLine);
      oledMotor.setCursor(0, 34);
      oledMotor.print(F("Value: "));
      oledMotor.print(pidEntryLength ? pidEntry : "(empty)");
      oledMotor.setCursor(0, 46);
      oledMotor.print(F("P:"));
      oledMotor.print(pidEditValues[0], 3);
      oledMotor.print(F(" I:"));
      oledMotor.print(pidEditValues[1], 3);
      oledMotor.setCursor(0, 58);
      oledMotor.print(F("D:"));
      oledMotor.print(pidEditValues[2], 3);
      oledMotor.print(F(" #del D.dot *=OK"));
    } else if (operatingMode == MODE_RUNNING) {
      oledMotor.drawStr(0, 10, "LINE FOLLOW: RUN");
      snprintf(displayLine, sizeof(displayLine), "Junctions: %u", junctionCount);
      oledMotor.drawStr(0, 22, displayLine);
      snprintf(displayLine, sizeof(displayLine), "Line position: %u", linePosition);
      oledMotor.drawStr(0, 34, displayLine);
      oledMotor.setCursor(0, 46);
      oledMotor.print(F("Yaw: "));
      oledMotor.print(yawEstimate, 1);
      oledMotor.print(F(" deg"));
      oledMotor.drawStr(0, 58, statusMessage);
    } else if (operatingMode == MODE_MANUAL) {
      oledMotor.drawStr(0, 10, "MANUAL WASD");
      snprintf(displayLine, sizeof(displayLine), "Junctions: %u/%u",
               junctionCount, junctionStopCount);
      oledMotor.drawStr(0, 22, displayLine);
      oledMotor.drawStr(0, 34, "Hold W/A/S/D in browser");
      oledMotor.drawStr(0, 46, "Release key to stop");
      oledMotor.drawStr(0, 58, statusMessage);
    } else {
      oledMotor.drawStr(0, 10, "LFR READY");
      oledMotor.drawStr(0, 22, "A: QTR calibration");
      oledMotor.drawStr(0, 34, "B: run bot");
      oledMotor.drawStr(0, 46, qtrCalibrated ? "C: PID | QTR OK" : "C: PID | CAL QTR");
      oledMotor.drawStr(0, 58, statusMessage);
    }

    if (millis() - lastOledPageControl >= CONTROL_INTERVAL_MS) {
      lastOledPageControl = millis();
      updateControl();
    }
  } while (oledMotor.nextPage());
}

void drawStatusOled() {
  oledStatus.firstPage();
  do {
    oledStatus.setFont(u8g2_font_6x10_tf);
    snprintf(displayLine, sizeof(displayLine), "MODE: %s", modeName());
    oledStatus.drawStr(0, 10, displayLine);
    snprintf(displayLine, sizeof(displayLine), "ODD M1/3 %s %d",
             motorDirectionName(currentLeftSpeed), abs(currentLeftSpeed));
    oledStatus.drawStr(0, 22, displayLine);
    snprintf(displayLine, sizeof(displayLine), "EVEN M2/4 %s %d",
             motorDirectionName(currentRightSpeed), abs(currentRightSpeed));
    oledStatus.drawStr(0, 34, displayLine);
    snprintf(displayLine, sizeof(displayLine), "M1:%ld M2:%ld",
             encoderSpeed[0], encoderSpeed[1]);
    oledStatus.drawStr(0, 46, displayLine);
    snprintf(displayLine, sizeof(displayLine), "M3:%ld M4:%ld",
             encoderSpeed[2], encoderSpeed[3]);
    oledStatus.drawStr(0, 58, displayLine);

    if (millis() - lastOledPageControl >= CONTROL_INTERVAL_MS) {
      lastOledPageControl = millis();
      updateControl();
    }
  } while (oledStatus.nextPage());
}

void printTelemetry() {
  Serial.print(F("@T,"));
  Serial.print(modeName());
  Serial.print(',');
  Serial.print(junctionCount);
  Serial.print(',');
  Serial.print(junctionStopCount);
  Serial.print(',');
  Serial.print(linePosition);
  Serial.print(',');
  Serial.print(yawEstimate, 2);
  Serial.print(',');
  Serial.print(currentLeftSpeed);
  Serial.print(',');
  Serial.print(currentRightSpeed);
  Serial.print(',');
  Serial.print(qtrCalibrated ? 1 : 0);
  Serial.print(',');
  Serial.print(lineKp, 3);
  Serial.print(',');
  Serial.print(lineKi, 3);
  Serial.print(',');
  Serial.print(lineKd, 3);
  Serial.print(',');
  Serial.print(headingKp, 2);
  Serial.print(',');
  Serial.print(normalSpeed);
  Serial.print(',');
  Serial.print(gyroZ6050, 2);
  Serial.print(',');
  Serial.println(statusMessage);
}

// ============================================================
// SETUP AND MAIN LOOP
// ============================================================

void setup() {
  Serial.begin(115200);
  loadPidConfig();
  keypad.setDebounceTime(KEYPAD_DEBOUNCE_MS);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(JUNCTION_PIN, INPUT);

  for (uint8_t i = 0; i < DRIVER_COUNT; i++) {
    pinMode(MOTOR_RPWM[i], OUTPUT);
    pinMode(MOTOR_LPWM[i], OUTPUT);
    pinMode(MOTOR_REN[i], OUTPUT);
    pinMode(MOTOR_LEN[i], OUTPUT);
    digitalWrite(MOTOR_RPWM[i], LOW);
    digitalWrite(MOTOR_LPWM[i], LOW);
    digitalWrite(MOTOR_REN[i], LOW);
    digitalWrite(MOTOR_LEN[i], LOW);
  }

  for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
    pinMode(ENCODER_PIN_A[i], INPUT_PULLUP);
    pinMode(ENCODER_PIN_B[i], INPUT_PULLUP);
    encoderMaskA[i] = 1 << (ENCODER_PIN_A[i] - 22);
    encoderMaskB[i] = 1 << (ENCODER_PIN_B[i] - 22);
  }
  encoderPreviousPortA = PINA;
  for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
    encoderPreviousState[i] =
      ((encoderPreviousPortA & encoderMaskA[i]) ? 2 : 0) |
      ((encoderPreviousPortA & encoderMaskB[i]) ? 1 : 0);
  }
  startEncoderTimer();

  Serial.println(F("Initializing MPU6050..."));
  imu6050OK = initializeIMU(imu6050, 0x68);
  Serial.println(imu6050OK ? F("MPU6050 ready") : F("MPU6050 unavailable"));
  if (imu6050OK) calibrateImu6050();
  else Serial.println(F("MPU6050 unavailable; heading hold and yaw safety disabled."));

  qtr.setTypeAnalog();
  qtr.setSensorPins(QTR_PINS, NUM_SENSORS);
  // No QTR emitter pin is assigned: D2 is already the BTS7960 PWM output.

  oledMotor.begin();
  oledStatus.begin();
  drawMotorOled();
  drawStatusOled();

  junctionCandidate = digitalRead(JUNCTION_PIN) == JUNCTION_ACTIVE_LEVEL;
  junctionStable = junctionCandidate;
  junctionCandidateSince = millis();
  lastControlUpdate = lastEncoderSample = millis();
  lastOledUpdate = lastSerialUpdate = millis();

  Serial.println(F("LFR ready. A calibrates, B runs, C edits PID."));
  Serial.println(F("Web Serial: PID,kp,ki,kd | HEADING,kp | PWM,n | TARGET,n | RUN | MANUAL | MOVE,d,pwm | RELEASE | CLEAR | STOP | CAL | SAVE_PID"));
}

void loop() {
  handleSerialInput();
  handleKeypad();
  updateWebControlWatchdog();
  updateControl();

  unsigned long now = millis();
  if (now - lastOledUpdate >= OLED_REFRESH_MS) {
    lastOledUpdate = now;
    drawMotorOled();
    drawStatusOled();
  }

  if (now - lastSerialUpdate >= SERIAL_REFRESH_MS) {
    lastSerialUpdate = now;
    printTelemetry();
  }
}