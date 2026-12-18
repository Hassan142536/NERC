// Dual-IMU 90-degree pivot-turn test for Arduino Mega 2560.
// Lift the wheels before the first run. IMU buses require external pull-ups
// to 3.3 V; this sketch does not enable the Mega's 5 V internal pull-ups.

#include <Arduino.h>
#include <Keypad.h>
#include <U8g2lib.h>
#include <math.h>
#include "motor_encoder_config.h"

struct SoftI2C;

U8G2_SSD1306_128X64_NONAME_1_SW_I2C oledMotors(
  U8G2_R0, OLED_MOTORS_SCL, OLED_MOTORS_SDA, U8X8_PIN_NONE
);
#if OLED_DIR_IS_SH1106
U8G2_SH1106_128X64_NONAME_1_SW_I2C oledDir(
  U8G2_R0, OLED_DIR_SCL, OLED_DIR_SDA, U8X8_PIN_NONE
);
#else
U8G2_SSD1306_128X64_NONAME_1_SW_I2C oledDir(
  U8G2_R0, OLED_DIR_SCL, OLED_DIR_SDA, U8X8_PIN_NONE
);
#endif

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
// DUAL IMU SOFTWARE I2C AND YAW ESTIMATE
// ============================================================

struct SoftI2C {
  uint8_t sda;
  uint8_t scl;
};

SoftI2C imu6050 = {MPU6050_SDA, MPU6050_SCL};
SoftI2C imu6500 = {MPU6500_SDA, MPU6500_SCL};

float gyroBias6050 = 0.0f;
float gyroBias6500 = 0.0f;
float yawAngle = 0.0f;
float gyroRate6050 = 0.0f;
float gyroRate6500 = 0.0f;
float gyroRateAverage = 0.0f;
unsigned long lastGyroUpdate = 0;
bool imu6050OK = false;
bool imu6500OK = false;
bool imuFault = false;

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

bool imuWrite(SoftI2C &bus, uint8_t reg, uint8_t value) {
  i2cStart(bus);
  bool acknowledged = i2cWriteByte(bus, 0x68 << 1);
  acknowledged = i2cWriteByte(bus, reg) && acknowledged;
  acknowledged = i2cWriteByte(bus, value) && acknowledged;
  i2cStop(bus);
  return acknowledged;
}

bool imuRead(SoftI2C &bus, uint8_t reg, uint8_t *data, uint8_t length) {
  i2cStart(bus);
  if (!i2cWriteByte(bus, 0x68 << 1)) {
    i2cStop(bus);
    return false;
  }
  if (!i2cWriteByte(bus, reg)) {
    i2cStop(bus);
    return false;
  }

  i2cStart(bus);
  if (!i2cWriteByte(bus, (0x68 << 1) | 1)) {
    i2cStop(bus);
    return false;
  }

  for (uint8_t i = 0; i < length; i++) {
    data[i] = i2cReadByte(bus, i + 1 < length);
  }
  i2cStop(bus);
  return true;
}

uint8_t imuWhoAmI(SoftI2C &bus) {
  uint8_t id = 0;
  return imuRead(bus, 0x75, &id, 1) ? id : 0;
}

bool initializeIMU(SoftI2C &bus, uint8_t expectedID) {
  uint8_t id = imuWhoAmI(bus);
  Serial.print(F("IMU WHO_AM_I: 0x"));
  Serial.println(id, HEX);
  if (id != expectedID) return false;

  if (!imuWrite(bus, 0x6B, 0x01)) return false;
  delay(10);
  if (!imuWrite(bus, 0x19, 4)) return false;  // 200 Hz
  if (!imuWrite(bus, 0x1A, 0x03)) return false;
  if (!imuWrite(bus, 0x1B, 0x00)) return false;  // +/-250 deg/s
  if (!imuWrite(bus, 0x1C, 0x00)) return false;  // +/-2 g
  if (id == 0x70 && !imuWrite(bus, 0x1D, 0x03)) return false;
  return true;
}

bool readGyroZ(SoftI2C &bus, int16_t &gz) {
  uint8_t data[2];
  if (!imuRead(bus, 0x47, data, sizeof(data))) return false;
  gz = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
  return true;
}

void calibrateIMUs() {
  Serial.println(F("Keep robot stationary; calibrating gyroscopes..."));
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

  Serial.print(F("MPU6050 valid calibration samples: "));
  Serial.println(valid6050);
  Serial.print(F("MPU6500 valid calibration samples: "));
  Serial.println(valid6500);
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

  // Both IMUs must be mounted with their Z axes aligned.
  if (valid6050 && valid6500)
    gyroRateAverage = (gyroRate6050 + gyroRate6500) / 2.0f;
  else
    gyroRateAverage = valid6050 ? gyroRate6050 : gyroRate6500;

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

// ============================================================
// ENCODER DECODING (D22-D29 = PORTA)
// ============================================================

const int8_t QDEC[16] = {
   0, +1, -1,  0,
  -1,  0,  0, +1,
  +1,  0,  0, -1,
   0, -1, +1,  0
};

volatile long counts[ENC_COUNT] = {0, 0, 0, 0};
volatile uint8_t isrPrevState[ENC_COUNT];
volatile uint8_t isrPrevPina;
uint8_t encMaskA[ENC_COUNT];
uint8_t encMaskB[ENC_COUNT];

ISR(TIMER5_COMPA_vect) {
  uint8_t pina = PINA;
  if (pina == isrPrevPina) return;
  isrPrevPina = pina;

  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    uint8_t current = ((pina & encMaskA[i]) ? 2 : 0) |
                      ((pina & encMaskB[i]) ? 1 : 0);
    if (current != isrPrevState[i]) {
      int8_t step = QDEC[(isrPrevState[i] << 2) | current];
      counts[i] += ENC_INVERT[i] ? -step : step;
      isrPrevState[i] = current;
    }
  }
}

void startEncoderTimer() {
  noInterrupts();
  TCCR5A = 0;
  TCCR5B = (1 << WGM52) | (1 << CS51);
  OCR5A = 99;
  TCNT5 = 0;
  TIMSK5 = (1 << OCIE5A);
  interrupts();
}

void readCounts(long out[ENC_COUNT]) {
  noInterrupts();
  for (uint8_t i = 0; i < ENC_COUNT; i++) out[i] = counts[i];
  interrupts();
}

// ============================================================
// MOTOR CONTROL AND TURN SEQUENCE
// ============================================================

void driveMotor(uint8_t motor, int pwm) {
  if (MOT_INVERT[motor]) pwm = -pwm;

  if (pwm == 0) {
    digitalWrite(MOT_REN[motor], LOW);
    digitalWrite(MOT_LEN[motor], LOW);
    analogWrite(MOT_RPWM[motor], 0);
    analogWrite(MOT_LPWM[motor], 0);
    return;
  }

  digitalWrite(MOT_REN[motor], HIGH);
  digitalWrite(MOT_LEN[motor], HIGH);
  if (pwm > 0) {
    analogWrite(MOT_RPWM[motor], pwm);
    analogWrite(MOT_LPWM[motor], 0);
  } else {
    analogWrite(MOT_RPWM[motor], 0);
    analogWrite(MOT_LPWM[motor], -pwm);
  }
}

const uint8_t P_READY = 0;
const uint8_t P_TURN = 1;
uint8_t phase = P_READY;
unsigned long phaseStart = 0;
unsigned long lastTurnLog = 0;
int leftPwm = 0;
int rightPwm = 0;
int currentPwm = 0;
float targetYaw = TURN_TARGET_DEG;
char targetBuffer[4] = "90";
uint8_t targetLength = 2;
const char *targetStatus = "Press * to run";

void driveSides(int left, int right) {
  if (left == leftPwm && right == rightPwm) return;
  leftPwm = left;
  rightPwm = right;
  currentPwm = (abs(left) + abs(right)) / 2;
  driveMotor(0, left);
  driveMotor(1, right);
}

void stopRobot() {
  driveSides(0, 0);
}

const char* phaseName() {
  if (phase == P_READY) return "READY";
  if (phase == P_TURN) return "TURN";
  return "READY";
}

void setPhase(uint8_t nextPhase) {
  phase = nextPhase;
  phaseStart = millis();
}

void startPivotTurn() {
  stopRobot();
  yawAngle = 0.0f;
  lastGyroUpdate = micros();
  lastTurnLog = 0;
  targetStatus = "Turning left";
  setPhase(P_TURN);
  Serial.print(F("Starting pivot turn to "));
  Serial.print(targetYaw, 1);
  Serial.println(F(" degrees."));
}

void updateSequence() {
  unsigned long now = millis();
  unsigned long elapsed = now - phaseStart;

  if (phase == P_READY) {
    stopRobot();
    return;
  }

  if (phase == P_TURN) {
    if (!updateYaw()) {
      imuFault = true;
      stopRobot();
      targetStatus = "IMU read failed";
      Serial.println(F("IMU read failed; motors stopped."));
      setPhase(P_READY);
      return;
    }

    float error = targetYaw - yawAngle;
    if (now - lastTurnLog >= TURN_LOG_INTERVAL_MS) {
      lastTurnLog = now;
      Serial.print(F("Yaw: "));
      Serial.print(yawAngle, 2);
      Serial.print(F(" | Error: "));
      Serial.print(error, 2);
      Serial.print(F(" | Z6050: "));
      Serial.print(gyroRate6050, 1);
      Serial.print(F(" | Z6500: "));
      Serial.print(gyroRate6500, 1);
      Serial.print(F(" | Zavg: "));
      Serial.println(gyroRateAverage, 1);
    }

    if (fabs(error) <= TURN_STOP_MARGIN) {
      stopRobot();
      targetStatus = "Turn complete";
      Serial.println(F("Turn target reached."));
      setPhase(P_READY);
      return;
    }

    if (elapsed >= TURN_TIMEOUT_MS) {
      stopRobot();
      targetStatus = "Turn timed out";
      Serial.println(F("Turn timed out; motors stopped."));
      setPhase(P_READY);
      return;
    }

    int pwm = (int)(fabs(error) * TURN_PWM_PER_DEG);
    if (pwm < TURN_PWM_MIN) pwm = TURN_PWM_MIN;
    if (pwm > TURN_PWM_MAX) pwm = TURN_PWM_MAX;

    // Positive yaw/left: M1+M3 forward, M2+M4 reverse.
    if (error > 0.0f) driveSides(pwm, -pwm);
    // Negative yaw/right: M1+M3 reverse, M2+M4 forward.
    else driveSides(-pwm, pwm);
    return;
  }

  stopRobot();
}

void handleKeypad() {
  char key = keypad.getKey();
  if (!key || phase != P_READY) return;

  if (key >= '0' && key <= '9') {
    if (targetLength < sizeof(targetBuffer) - 1) {
      targetBuffer[targetLength++] = key;
      targetBuffer[targetLength] = '\0';
      targetStatus = "Press * to run";
    } else {
      targetStatus = "Max 3 digits";
    }
    return;
  }

  if (key == '#') {
    targetLength = 0;
    targetBuffer[0] = '\0';
    targetStatus = "Entry erased";
    return;
  }

  if (key == '*') {
    if (targetLength == 0) {
      targetStatus = "Enter 1-360";
      return;
    }
    if (imuFault) {
      targetStatus = "IMU fault";
      return;
    }

    uint16_t requestedAngle = 0;
    for (uint8_t i = 0; i < targetLength; i++) {
      requestedAngle = requestedAngle * 10 + (targetBuffer[i] - '0');
    }
    if (requestedAngle == 0 || requestedAngle > 360) {
      targetStatus = "Use 1-360 deg";
      return;
    }

    targetYaw = requestedAngle;
    startPivotTurn();
  }
}

// ============================================================
// ENCODER SPEED, FILTERING, AND DISPLAY DATA
// ============================================================

float encGain[ENC_COUNT];
float normCount[ENC_COUNT] = {0, 0, 0, 0};
long snapCounts[ENC_COUNT] = {0, 0, 0, 0};
float rateFilt[ENC_COUNT] = {0, 0, 0, 0};
long snapRate[ENC_COUNT] = {0, 0, 0, 0};
unsigned long lastSample = 0;

int gapPermille() {
  long minimum = 2147483647L;
  long maximum = 0;
  long sum = 0;
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    long magnitude = snapRate[i] < 0 ? -snapRate[i] : snapRate[i];
    if (magnitude < minimum) minimum = magnitude;
    if (magnitude > maximum) maximum = magnitude;
    sum += magnitude;
  }
  long mean = sum / ENC_COUNT;
  if (mean < STEADY_MIN_CPS) return -1;
  return (int)((maximum - minimum) * 1000L / mean);
}

long roundL(float value) {
  return (long)(value + (value >= 0.0f ? 0.5f : -0.5f));
}

void adaptGains(float raw[ENC_COUNT]) {
  if (!GAIN_ADAPT || phase != P_TURN) return;
  if (millis() - phaseStart < STEADY_AFTER_MS) return;
  if (currentPwm != TURN_PWM_MAX) return;

  float sum = 0.0f;
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    float speed = fabs(raw[i]);
    if (speed < STEADY_MIN_CPS) return;
    sum += speed;
  }

  float mean = sum / ENC_COUNT;
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    float target = mean / fabs(raw[i]);
    encGain[i] += GAIN_ALPHA * (target - encGain[i]);
    if (encGain[i] < GAIN_MIN) encGain[i] = GAIN_MIN;
    if (encGain[i] > GAIN_MAX) encGain[i] = GAIN_MAX;
  }
}

void syncCounts(float raw[ENC_COUNT]) {
  if (!SYNC_COUNTS_AT_STOP || phase == P_TURN) return;

  float sum = 0.0f;
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    if (fabs(raw[i]) > ENC_MOVING_CPS) return;
    sum += normCount[i];
  }
  float mean = sum / ENC_COUNT;
  for (uint8_t i = 0; i < ENC_COUNT; i++) normCount[i] = mean;
}

void sampleSpeed() {
  unsigned long now = millis();
  unsigned long dt = now - lastSample;
  lastSample = now;

  long currentCounts[ENC_COUNT];
  float raw[ENC_COUNT];
  readCounts(currentCounts);
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    long delta = currentCounts[i] - snapCounts[i];
    raw[i] = dt ? (float)delta * 1000.0f / dt : 0.0f;
    normCount[i] += (float)delta * encGain[i];
    rateFilt[i] += FILTER_ALPHA * (raw[i] - rateFilt[i]);
    snapCounts[i] = currentCounts[i];
  }

  adaptGains(raw);
  syncCounts(raw);
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    snapRate[i] = (long)(rateFilt[i] * encGain[i]);
  }
}

void serviceControl() {
  updateSequence();
  if (millis() - lastSample >= SAMPLE_INTERVAL_MS) sampleSpeed();
}

// ============================================================
// OLED SCREENS
// ============================================================

const char* dirName(int pwm) {
  if (pwm > 0) return "FWD";
  if (pwm < 0) return "REV";
  return "STOP";
}

int measuredDir(long rate) {
  if (rate > ENC_MOVING_CPS) return 1;
  if (rate < -ENC_MOVING_CPS) return -1;
  return 0;
}

char frameHead[24];
char line[24];
long frameCounts[ENC_COUNT];
long frameRate[ENC_COUNT];
int frameLeftPwm = 0;
int frameRightPwm = 0;
float frameYaw = 0.0f;

void takeSnapshot() {
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    frameCounts[i] = roundL(normCount[i]);
    frameRate[i] = snapRate[i];
  }
  frameLeftPwm = leftPwm;
  frameRightPwm = rightPwm;
  frameYaw = yawAngle;

  if (phase == P_READY) {
    snprintf(frameHead, sizeof(frameHead), "READY");
  } else {
    snprintf(frameHead, sizeof(frameHead), "%s %d", phaseName(), currentPwm);
  }
}

void drawMotorsScreen() {
  takeSnapshot();
  oledMotors.firstPage();
  do {
    oledMotors.setFont(u8g2_font_6x10_tf);
    oledMotors.drawStr(0, 10, frameHead);
    for (uint8_t i = 0; i < ENC_COUNT; i++) {
      snprintf(line, sizeof(line), "M%d %7ld %5ld/s",
               i + 1, frameCounts[i], frameRate[i]);
      oledMotors.drawStr(0, 20 + i * 9, line);
    }
    oledMotors.setCursor(0, 60);
    oledMotors.print(F("Yaw:"));
    oledMotors.print(frameYaw, 1);
    oledMotors.print(F(" T:"));
    oledMotors.print(targetYaw, 0);
    serviceControl();
  } while (oledMotors.nextPage());
}

void drawDirScreen() {
  takeSnapshot();
  oledDir.firstPage();
  do {
    oledDir.setFont(u8g2_font_6x10_tf);
    oledDir.drawStr(0, 10, frameHead);
    oledDir.drawStr(0, 22, "     cmd      enc");
    for (uint8_t i = 0; i < ENC_COUNT; i++) {
      int command = (i == 0 || i == 2) ? frameLeftPwm : frameRightPwm;
      snprintf(line, sizeof(line), "M%d  %-4s    %-4s", i + 1,
               dirName(command), dirName(measuredDir(frameRate[i])));
      oledDir.drawStr(0, 32 + i * 9, line);
    }
    serviceControl();
  } while (oledDir.nextPage());
}

void drawTargetScreen() {
  char targetLine[24];
  if (targetLength > 0) {
    snprintf(targetLine, sizeof(targetLine), "Angle: %s deg", targetBuffer);
  } else {
    snprintf(targetLine, sizeof(targetLine), "Angle: -- deg");
  }

  oledMotors.firstPage();
  do {
    oledMotors.setFont(u8g2_font_6x10_tf);
    oledMotors.drawStr(0, 12, "SET TURN ANGLE");
    oledMotors.drawStr(0, 29, targetLine);
    oledMotors.drawStr(0, 45, "# ERASE   * RUN");
    oledMotors.drawStr(0, 60, targetStatus);
  } while (oledMotors.nextPage());
}

void drawMessage(U8G2 &display, const char *line1, const char *line2) {
  display.firstPage();
  do {
    display.setFont(u8g2_font_6x10_tf);
    display.drawFrame(0, 0, 128, 64);
    display.drawStr(8, 27, line1);
    display.drawStr(8, 44, line2);
  } while (display.nextPage());
}

// ============================================================
// SETUP AND LOOP
// ============================================================

unsigned long lastDisplay = 0;
bool showMotorsNext = true;

void setup() {
  Serial.begin(115200);
  keypad.setDebounceTime(20);

  for (uint8_t motor = 0; motor < DRV_COUNT; motor++) {
    pinMode(MOT_RPWM[motor], OUTPUT);
    digitalWrite(MOT_RPWM[motor], LOW);
    pinMode(MOT_LPWM[motor], OUTPUT);
    digitalWrite(MOT_LPWM[motor], LOW);
    pinMode(MOT_REN[motor], OUTPUT);
    digitalWrite(MOT_REN[motor], LOW);
    pinMode(MOT_LEN[motor], OUTPUT);
    digitalWrite(MOT_LEN[motor], LOW);
  }

  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    pinMode(ENC_PIN_A[i], INPUT_PULLUP);
    pinMode(ENC_PIN_B[i], INPUT_PULLUP);
    encMaskA[i] = 1 << (ENC_PIN_A[i] - 22);
    encMaskB[i] = 1 << (ENC_PIN_B[i] - 22);
    encGain[i] = ENC_GAIN_DEFAULT[i];
  }

  isrPrevPina = PINA;
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    isrPrevState[i] = ((isrPrevPina & encMaskA[i]) ? 2 : 0) |
                      ((isrPrevPina & encMaskB[i]) ? 1 : 0);
  }
  startEncoderTimer();

  Serial.println(F("Initializing MPU6050..."));
  imu6050OK = initializeIMU(imu6050, 0x68);
  Serial.println(imu6050OK ? F("MPU6050 OK") : F("MPU6050 FAILED"));

  Serial.println(F("Initializing MPU6500..."));
  imu6500OK = initializeIMU(imu6500, 0x70);
  Serial.println(imu6500OK ? F("MPU6500 OK") : F("MPU6500 FAILED"));

  if (!imu6050OK && !imu6500OK) {
    imuFault = true;
    targetStatus = "IMU fault - no run";
    Serial.println(F("No IMU available; motors will remain stopped."));
  } else {
    calibrateIMUs();
    if (!imu6050OK && !imu6500OK) {
      imuFault = true;
      targetStatus = "IMU fault - no run";
      Serial.println(F("IMU calibration failed; motors will remain stopped."));
    }
  }

  oledMotors.begin();
  oledDir.begin();
  drawMessage(oledMotors, "Dual IMU", "Pivot turn");
  drawMessage(oledDir, "Keep wheels", "lifted");

  setPhase(P_READY);
  lastSample = lastDisplay = millis();
}

void loop() {
  handleKeypad();
  serviceControl();

  if (millis() - lastDisplay >= DISPLAY_INTERVAL_MS) {
    if (showMotorsNext) {
      if (phase == P_READY) drawTargetScreen();
      else drawMotorsScreen();
    }
    else drawDirScreen();
    showMotorsNext = !showMotorsNext;
    lastDisplay = millis();
  }
}
