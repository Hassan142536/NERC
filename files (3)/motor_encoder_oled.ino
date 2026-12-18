// ===== Auto motor spin + filtered/normalized encoder display (Arduino Mega 2560) =====
// Motors run by themselves: FWD -> STOP -> REV -> STOP -> repeat.
//   OLED (0.96") : normalized encoder counts and filtered speed (counts/s)
//   OLED (1.3")  : commanded direction vs direction measured by the encoders
// - Encoders are read by a 20 kHz Timer5 interrupt (no counts lost).
// - Speed is low-pass filtered (exponential moving average).
// - Each motor gets a gain so all four read the same at the same speed;
//   gains re-tune themselves on every move (steady part only).
// - Counts are accumulated with the gain at the time, and synced at standstill.
// - OLEDs use U8g2 page mode; motor timing is serviced between every page.
// Lift the wheels off the ground for the first run.

#include <U8g2lib.h>
#include "motor_encoder_config.h"

// OLED constructors: (rotation, clock, data, reset) - "_1_" = page mode
U8G2_SSD1306_128X64_NONAME_1_SW_I2C oledMotors(U8G2_R0, OLED_MOTORS_SCL, OLED_MOTORS_SDA, U8X8_PIN_NONE);
#if OLED_DIR_IS_SH1106
U8G2_SH1106_128X64_NONAME_1_SW_I2C  oledDir(U8G2_R0, OLED_DIR_SCL, OLED_DIR_SDA, U8X8_PIN_NONE);
#else
U8G2_SSD1306_128X64_NONAME_1_SW_I2C oledDir(U8G2_R0, OLED_DIR_SCL, OLED_DIR_SDA, U8X8_PIN_NONE);
#endif

// ---- Encoder decoding (D22..D29 = PORTA) ----
const int8_t QDEC[16] = {
   0, +1, -1,  0,
  -1,  0,  0, +1,
  +1,  0,  0, -1,
   0, -1, +1,  0
};
volatile long counts[ENC_COUNT] = {0, 0, 0, 0};
volatile uint8_t isrPrevState[ENC_COUNT];
volatile uint8_t isrPrevPina;
uint8_t encMaskA[ENC_COUNT];     // PORTA bit mask of each A / B pin
uint8_t encMaskB[ENC_COUNT];

ISR(TIMER5_COMPA_vect) {
  uint8_t pina = PINA;
  if (pina == isrPrevPina) return;
  isrPrevPina = pina;
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    uint8_t cur = ((pina & encMaskA[i]) ? 2 : 0) | ((pina & encMaskB[i]) ? 1 : 0);
    if (cur != isrPrevState[i]) {
      int8_t step = QDEC[(isrPrevState[i] << 2) | cur];
      counts[i] += ENC_INVERT[i] ? -step : step;
      isrPrevState[i] = cur;
    }
  }
}

void startEncoderTimer() {
  noInterrupts();
  TCCR5A = 0;
  TCCR5B = (1 << WGM52) | (1 << CS51);   // CTC, prescaler 8
  OCR5A  = 99;                            // 16 MHz / 8 / 100 = 20 kHz
  TCNT5  = 0;
  TIMSK5 = (1 << OCIE5A);
  interrupts();
}

void readCounts(long out[ENC_COUNT]) {
  noInterrupts();
  for (uint8_t i = 0; i < ENC_COUNT; i++) out[i] = counts[i];
  interrupts();
}

// ---- Motors ----
void driveMotor(uint8_t m, int pwm) {          // pwm -255..255, + = forward
  if (MOT_INVERT[m]) pwm = -pwm;
  if (pwm == 0) {
    digitalWrite(MOT_REN[m], LOW);
    digitalWrite(MOT_LEN[m], LOW);
    analogWrite(MOT_RPWM[m], 0);
    analogWrite(MOT_LPWM[m], 0);
    return;
  }
  digitalWrite(MOT_REN[m], HIGH);
  digitalWrite(MOT_LEN[m], HIGH);
  if (pwm > 0) { analogWrite(MOT_RPWM[m], pwm);  analogWrite(MOT_LPWM[m], 0); }
  else         { analogWrite(MOT_RPWM[m], 0);    analogWrite(MOT_LPWM[m], -pwm); }
}

int lastDrivenPwm = 32767;
void driveAll(int pwm) {
  if (pwm == lastDrivenPwm) return;            // only touch pins when it changes
  lastDrivenPwm = pwm;
  for (uint8_t m = 0; m < DRV_COUNT; m++) driveMotor(m, pwm);
}

// ---- Sequence state ----
const uint8_t P_WAIT = 0, P_FWD = 1, P_STOP1 = 2, P_REV = 3, P_STOP2 = 4;
uint8_t phase = P_WAIT;
unsigned long phaseStart = 0;
int currentPwm = 0;

const char* phaseName() {
  switch (phase) {
    case P_WAIT:  return "WAIT";
    case P_FWD:   return "FWD";
    case P_REV:   return "REV";
    default:      return "STOP";
  }
}

void setPhase(uint8_t p) { phase = p; phaseStart = millis(); }

void updateSequence() {
  // 1) phase transitions
  unsigned long t = millis() - phaseStart;
  if (phase == P_WAIT && t >= START_DELAY_MS) setPhase(P_FWD);
  else if ((phase == P_FWD || phase == P_REV) && t >= RUN_MS)
    setPhase(phase == P_FWD ? P_STOP1 : P_STOP2);
  else if ((phase == P_STOP1 || phase == P_STOP2) && t >= PAUSE_MS)
    setPhase(phase == P_STOP1 ? P_REV : P_FWD);

  // 2) PWM for the (possibly new) phase
  t = millis() - phaseStart;
  if (phase == P_FWD || phase == P_REV) {
    int target = (phase == P_FWD) ? TEST_PWM : -TEST_PWM;
    currentPwm = (t >= RAMP_MS) ? target : (int)((long)target * (long)t / RAMP_MS);
  } else {
    currentPwm = 0;
  }
  driveAll(currentPwm);
}

// ---- Normalization (per-motor gain) ----
float encGain[ENC_COUNT];
float normCount[ENC_COUNT] = {0, 0, 0, 0};      // normalized (gain-scaled) counts

// Re-tunes gains from the steady part of each move so all motors read alike.
void adaptGains(float raw[ENC_COUNT]) {
  if (!GAIN_ADAPT) return;
  if (phase != P_FWD && phase != P_REV) return;
  if (millis() - phaseStart < STEADY_AFTER_MS) return;
  if (abs(currentPwm) != TEST_PWM) return;
  float sum = 0;
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    float a = fabs(raw[i]);
    if (a < STEADY_MIN_CPS) return;            // someone not moving: skip
    sum += a;
  }
  float mean = sum / ENC_COUNT;
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    float target = mean / fabs(raw[i]);
    encGain[i] += GAIN_ALPHA * (target - encGain[i]);
    if (encGain[i] < GAIN_MIN) encGain[i] = GAIN_MIN;
    if (encGain[i] > GAIN_MAX) encGain[i] = GAIN_MAX;
  }
}

// At standstill, make the four normalized counts identical (their average).
void syncCounts(float raw[ENC_COUNT]) {
  if (!SYNC_COUNTS_AT_STOP) return;
  if (phase == P_FWD || phase == P_REV) return;
  float sum = 0;
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    if (fabs(raw[i]) > ENC_MOVING_CPS) return; // still moving
    sum += normCount[i];
  }
  float mean = sum / ENC_COUNT;
  for (uint8_t i = 0; i < ENC_COUNT; i++) normCount[i] = mean;
}

// ---- Speed sampling + filter ----
long  snapCounts[ENC_COUNT] = {0, 0, 0, 0};     // raw counts at last sample
float rateFilt[ENC_COUNT]   = {0, 0, 0, 0};     // filtered raw speed (counts/s)
long  snapRate[ENC_COUNT]   = {0, 0, 0, 0};     // filtered + normalized speed
unsigned long lastSample = 0;

// Spread of the four normalized speeds in permille of their mean (-1 = idle)
int gapPermille() {
  long mn = 2147483647L, mx = 0, sum = 0;
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    long a = snapRate[i] < 0 ? -snapRate[i] : snapRate[i];
    if (a < mn) mn = a;
    if (a > mx) mx = a;
    sum += a;
  }
  long mean = sum / ENC_COUNT;
  if (mean < STEADY_MIN_CPS) return -1;
  return (int)((mx - mn) * 1000L / mean);
}

long roundL(float x) { return (long)(x + (x >= 0 ? 0.5f : -0.5f)); }

void sampleSpeed() {
  unsigned long now = millis();
  unsigned long dt = now - lastSample;
  lastSample = now;
  long c[ENC_COUNT];
  float raw[ENC_COUNT];
  readCounts(c);
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    long delta = c[i] - snapCounts[i];
    raw[i] = (dt > 0) ? (float)delta * 1000.0f / (float)dt : 0;
    normCount[i] += (float)delta * encGain[i];        // gain at the time
    rateFilt[i]  += FILTER_ALPHA * (raw[i] - rateFilt[i]);
    snapCounts[i] = c[i];
  }
  adaptGains(raw);
  syncCounts(raw);
  for (uint8_t i = 0; i < ENC_COUNT; i++) snapRate[i] = (long)(rateFilt[i] * encGain[i]);

  Serial.print(phaseName());
  Serial.print(F(" pwm=")); Serial.print(currentPwm);
  Serial.print(F(" dt="));  Serial.print(dt);
  Serial.print(F(" gap=")); Serial.print(gapPermille());
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    Serial.print(F("  M")); Serial.print(i + 1);
    Serial.print('='); Serial.print(roundL(normCount[i]));
    Serial.print('('); Serial.print(snapRate[i]); Serial.print(F("/s g"));
    Serial.print(encGain[i], 3); Serial.print(')');
  }
  Serial.println();
}

// Called between every OLED page so motor timing never stalls
void serviceControl() {
  updateSequence();
  if (millis() - lastSample >= SAMPLE_INTERVAL_MS) sampleSpeed();
}

// ---- Screens ----
const char* dirName(int v) {
  if (v > 0) return "FWD";
  if (v < 0) return "REV";
  return "STOP";
}

int measuredDir(long rate) {
  if (rate > ENC_MOVING_CPS)  return 1;
  if (rate < -ENC_MOVING_CPS) return -1;
  return 0;
}

// Frame snapshot: values stay constant while one screen is being drawn
char frameHead[24];
long frameCounts[ENC_COUNT];
long frameRate[ENC_COUNT];
int  frameCmd = 0;

void takeSnapshot() {
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    frameCounts[i] = roundL(normCount[i]);
    frameRate[i]   = snapRate[i];
  }
  frameCmd = (currentPwm > 0) - (currentPwm < 0);
  if (phase == P_WAIT) {
    long left = (START_DELAY_MS - (long)(millis() - phaseStart) + 999) / 1000;
    snprintf(frameHead, sizeof(frameHead), "STARTING IN %ld s", left);
  } else {
    int gp = gapPermille();
    if (gp < 0) snprintf(frameHead, sizeof(frameHead), "%s %d gap --", phaseName(), currentPwm);
    else        snprintf(frameHead, sizeof(frameHead), "%s %d gap %d.%d%%", phaseName(), currentPwm, gp / 10, gp % 10);
  }
}

void drawMotorsScreen() {
  char line[24];
  takeSnapshot();
  oledMotors.firstPage();
  do {
    oledMotors.setFont(u8g2_font_6x10_tf);
    oledMotors.drawStr(0, 10, frameHead);
    for (uint8_t i = 0; i < ENC_COUNT; i++) {
      snprintf(line, sizeof(line), "M%d %7ld %5ld/s", i + 1, frameCounts[i], frameRate[i]);
      oledMotors.drawStr(0, 24 + i * 11, line);
    }
    serviceControl();
  } while (oledMotors.nextPage());
}

void drawDirScreen() {
  char line[24];
  takeSnapshot();
  oledDir.firstPage();
  do {
    oledDir.setFont(u8g2_font_6x10_tf);
    oledDir.drawStr(0, 10, frameHead);
    oledDir.drawStr(0, 22, "     cmd      enc");
    for (uint8_t i = 0; i < ENC_COUNT; i++) {
      // M3 shares M1's driver, M4 shares M2's driver
      snprintf(line, sizeof(line), "M%d  %-4s    %-4s", i + 1,
               dirName(frameCmd), dirName(measuredDir(frameRate[i])));
      oledDir.drawStr(0, 34 + i * 10, line);
    }
    serviceControl();
  } while (oledDir.nextPage());
}

unsigned long lastDisplay = 0;
bool showMotorsNext = true;

void setup() {
  Serial.begin(115200);

  // Motor driver pins - start safely off
  for (uint8_t m = 0; m < DRV_COUNT; m++) {
    pinMode(MOT_RPWM[m], OUTPUT); digitalWrite(MOT_RPWM[m], LOW);
    pinMode(MOT_LPWM[m], OUTPUT); digitalWrite(MOT_LPWM[m], LOW);
    pinMode(MOT_REN[m],  OUTPUT); digitalWrite(MOT_REN[m],  LOW);
    pinMode(MOT_LEN[m],  OUTPUT); digitalWrite(MOT_LEN[m],  LOW);
  }

  // Encoders: map each pin to its PORTA bit (D22 = bit 0 ... D29 = bit 7)
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    pinMode(ENC_PIN_A[i], INPUT_PULLUP);
    pinMode(ENC_PIN_B[i], INPUT_PULLUP);
    encMaskA[i] = 1 << (ENC_PIN_A[i] - 22);
    encMaskB[i] = 1 << (ENC_PIN_B[i] - 22);
    encGain[i]  = ENC_GAIN_DEFAULT[i];
  }
  isrPrevPina = PINA;
  for (uint8_t i = 0; i < ENC_COUNT; i++) {
    isrPrevState[i] = ((isrPrevPina & encMaskA[i]) ? 2 : 0) | ((isrPrevPina & encMaskB[i]) ? 1 : 0);
  }
  startEncoderTimer();

  oledMotors.begin();
  oledDir.begin();
  setPhase(P_WAIT);
  lastSample = lastDisplay = millis();
}

void loop() {
  serviceControl();

  if (millis() - lastDisplay >= DISPLAY_INTERVAL_MS) {
    if (showMotorsNext) drawMotorsScreen(); else drawDirScreen();
    showMotorsNext = !showMotorsNext;
    lastDisplay = millis();
  }
}
