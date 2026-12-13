/*
  MPU6050 + MPU6500 on two OLEDs - Arduino Mega 2560
  Every device on its own software (bit-banged) I2C bus. No ToF in this version.

    Device              SDA   SCL
    OLED 0  (1.3")      D35   D34     shows MPU6050
    OLED 1  (0.96")     D37   D36     shows MPU6500
    MPU6050             D39   D38
    MPU6500             D41   D40

  (Pins confirmed with the pair scanner: SDA is the HIGHER pin of each pair.)

  Each device also needs VCC and GND (common ground with the Mega).

  Libraries (Library Manager): U8g2, SoftwareWire (by Testato)

  At startup the sketch PROBES each OLED bus for address 0x3C and 0x3D and
  uses whichever answers, then prints the result on the Serial Monitor
  (115200 baud). A blank screen with "no ACK" there means a wiring/power
  problem, not a code problem.

  Keep the robot still for ~1 s at power-up: gyro bias is calibrated.
*/

#include <U8g2lib.h>
#include <SoftwareWire.h>

// Forward declaration: the Arduino IDE auto-generates function prototypes near
// the top of the file, so types used in function signatures must be declared first.
struct Imu;

// ---------------- Pins ----------------
const uint8_t OLED0_SDA = 35, OLED0_SCL = 34;
const uint8_t OLED1_SDA = 37, OLED1_SCL = 36;
const uint8_t IMUA_SDA  = 39, IMUA_SCL  = 38;   // MPU6050
const uint8_t IMUB_SDA  = 41, IMUB_SCL  = 40;   // MPU6500

// IMU addresses (each on its own bus, so both can be 0x68)
const uint8_t IMUA_ADDR = 0x68;
const uint8_t IMUB_ADDR = 0x68;

// ---------------- Buses / displays ----------------
// U8G2_SH1106_128X64_NONAME_F_SW_I2C  oled0(U8G2_R0, OLED0_SCL, OLED0_SDA, U8X8_PIN_NONE);
U8G2_SSD1306_128X64_NONAME_F_SW_I2C oled0(U8G2_R0, OLED0_SCL, OLED0_SDA, U8X8_PIN_NONE);
// U8G2_SSD1306_128X64_NONAME_F_SW_I2C oled0(U8G2_R0, OLED0_SCL, OLED0_SDA, U8X8_PIN_NONE); // use this line if the 1.3" is SSD1306
U8G2_SSD1306_128X64_NONAME_F_SW_I2C oled1(U8G2_R0, OLED1_SCL, OLED1_SDA, U8X8_PIN_NONE);

SoftwareWire busA(IMUA_SDA, IMUA_SCL);
SoftwareWire busB(IMUB_SDA, IMUB_SCL);

// ---------------- IMU ----------------
struct Imu {
  SoftwareWire *bus;
  uint8_t addr;
  bool    ok;
  uint8_t whoami;
  float   ax, ay, az;      // g
  float   gx, gy, gz;      // deg/s (bias removed)
  float   temp;            // deg C
  float   gbx, gby, gbz;   // gyro bias, deg/s
};

Imu imuA = {&busA, IMUA_ADDR};   // MPU6050
Imu imuB = {&busB, IMUB_ADDR};   // MPU6500

uint8_t readReg(Imu &m, uint8_t reg) {
  m.bus->beginTransmission(m.addr);
  m.bus->write(reg);
  m.bus->endTransmission(false);
  m.bus->requestFrom(m.addr, (uint8_t)1);
  return m.bus->available() ? m.bus->read() : 0xFF;
}

void writeReg(Imu &m, uint8_t reg, uint8_t val) {
  m.bus->beginTransmission(m.addr);
  m.bus->write(reg);
  m.bus->write(val);
  m.bus->endTransmission();
}

int16_t rd16(SoftwareWire &b) {
  int16_t hi = b.read();
  return (hi << 8) | b.read();
}

bool imuInit(Imu &m) {
  m.bus->beginTransmission(m.addr);
  if (m.bus->endTransmission() != 0) { m.ok = false; return false; }

  m.whoami = readReg(m, 0x75);       // 0x68 = MPU6050, 0x70 = MPU6500
  writeReg(m, 0x6B, 0x01);           // wake, clock = PLL (gyro X)
  delay(10);
  writeReg(m, 0x19, 9);              // sample rate = 1 kHz / 10 = 100 Hz
  writeReg(m, 0x1A, 0x03);           // gyro DLPF ~42 Hz
  writeReg(m, 0x1B, 0x00);           // gyro  +-250 deg/s
  writeReg(m, 0x1C, 0x00);           // accel +-2 g
  if (m.whoami == 0x70) writeReg(m, 0x1D, 0x03);  // MPU6500 accel DLPF ~41 Hz

  m.ok = true;
  return true;
}

bool imuRead(Imu &m, bool raw = false) {
  m.bus->beginTransmission(m.addr);
  m.bus->write(0x3B);
  if (m.bus->endTransmission(false) != 0) return false;
  if (m.bus->requestFrom(m.addr, (uint8_t)14) != 14) return false;

  SoftwareWire &b = *m.bus;
  int16_t ax = rd16(b), ay = rd16(b), az = rd16(b);
  int16_t t  = rd16(b);
  int16_t gx = rd16(b), gy = rd16(b), gz = rd16(b);

  m.ax = ax / 16384.0;
  m.ay = ay / 16384.0;
  m.az = az / 16384.0;

  m.gx = gx / 131.0;
  m.gy = gy / 131.0;
  m.gz = gz / 131.0;
  if (!raw) { m.gx -= m.gbx; m.gy -= m.gby; m.gz -= m.gbz; }

  if (m.whoami == 0x70) m.temp = t / 333.87 + 21.0;   // MPU6500
  else                  m.temp = t / 340.0 + 36.53;   // MPU6050
  return true;
}

void imuCalibrate(Imu &m, uint16_t samples = 200) {
  if (!m.ok) return;
  float sx = 0, sy = 0, sz = 0;
  uint16_t n = 0;
  m.gbx = m.gby = m.gbz = 0;
  for (uint16_t i = 0; i < samples; i++) {
    if (imuRead(m, true)) { sx += m.gx; sy += m.gy; sz += m.gz; n++; }
    delay(5);
  }
  if (n) { m.gbx = sx / n; m.gby = sy / n; m.gbz = sz / n; }
}

// ---------------- OLED helpers ----------------
// Does anything ACK this address on the given pins? (checked BEFORE U8g2 starts)
bool probeAddr(uint8_t sda, uint8_t scl, uint8_t addr) {
  SoftwareWire w(sda, scl);
  w.begin();
  w.setClock(100000);
  w.beginTransmission(addr);
  return w.endTransmission() == 0;
}

// Returns the 7-bit address that answered (0 = nothing answered)
uint8_t findOled(uint8_t sda, uint8_t scl) {
  if (probeAddr(sda, scl, 0x3C)) return 0x3C;
  if (probeAddr(sda, scl, 0x3D)) return 0x3D;
  return 0;
}

// Font 6x10: 21 chars per line. Baselines: 10, 22, 34, 46, 58
void drawImu(U8G2 &d, const Imu &m, const char *name) {
  d.clearBuffer();
  d.setFont(u8g2_font_6x10_tf);

  d.setCursor(0, 10);
  d.print(name);

  if (!m.ok) {
    d.setCursor(0, 34);
    d.print(F("IMU NOT FOUND"));
    d.sendBuffer();
    return;
  }

  d.print(F(" ID:"));
  d.print(m.whoami, HEX);

  d.setCursor(0, 22);  d.print(F("Ax")); d.setCursor(14, 22); d.print(m.ax, 2);
  d.setCursor(64, 22); d.print(F("Gx")); d.setCursor(78, 22); d.print(m.gx, 1);

  d.setCursor(0, 34);  d.print(F("Ay")); d.setCursor(14, 34); d.print(m.ay, 2);
  d.setCursor(64, 34); d.print(F("Gy")); d.setCursor(78, 34); d.print(m.gy, 1);

  d.setCursor(0, 46);  d.print(F("Az")); d.setCursor(14, 46); d.print(m.az, 2);
  d.setCursor(64, 46); d.print(F("Gz")); d.setCursor(78, 46); d.print(m.gz, 1);

  d.setCursor(0, 58);
  d.print(F("T "));
  d.print(m.temp, 1);
  d.print(F(" C"));

  d.sendBuffer();
}

void drawMessage(U8G2 &d, const char *line1, const char *line2) {
  d.clearBuffer();
  d.drawFrame(0, 0, 128, 64);
  d.setFont(u8g2_font_6x10_tf);
  d.setCursor(8, 28);
  d.print(line1);
  d.setCursor(8, 44);
  d.print(line2);
  d.sendBuffer();
}

// ---------------- Setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(200);

  // --- OLEDs: find the address that answers, then start them ---
  uint8_t a0 = findOled(OLED0_SDA, OLED0_SCL);
  uint8_t a1 = findOled(OLED1_SDA, OLED1_SCL);

  Serial.print(F("OLED0 (SDA D35 / SCL D34): "));
  if (a0) { Serial.print(F("ACK at 0x")); Serial.println(a0, HEX); }
  else    Serial.println(F("NO ACK - check wiring/power"));
  Serial.print(F("OLED1 (SDA D37 / SCL D36): "));
  if (a1) { Serial.print(F("ACK at 0x")); Serial.println(a1, HEX); }
  else    Serial.println(F("NO ACK - check wiring/power"));

  // U8g2 wants the 8-bit address (7-bit address << 1). Default to 0x3C if unknown.
  oled0.setI2CAddress((a0 ? a0 : 0x3C) << 1);
  oled1.setI2CAddress((a1 ? a1 : 0x3C) << 1);
  oled0.begin();
  oled1.begin();
  oled0.setContrast(255);
  oled1.setContrast(255);

  drawMessage(oled0, "OLED 0", "starting...");
  drawMessage(oled1, "OLED 1", "starting...");

  // --- IMUs ---
  busA.begin();
  busB.begin();
  busA.setClock(100000);
  busB.setClock(100000);

  imuInit(imuA);
  imuInit(imuB);

  Serial.print(F("IMU A (SDA D39 / SCL D38): ")); Serial.print(imuA.ok ? F("ok") : F("NOT FOUND"));
  Serial.print(F("  WHO_AM_I=0x")); Serial.println(imuA.whoami, HEX);
  Serial.print(F("IMU B (SDA D41 / SCL D40): ")); Serial.print(imuB.ok ? F("ok") : F("NOT FOUND"));
  Serial.print(F("  WHO_AM_I=0x")); Serial.println(imuB.whoami, HEX);

  drawMessage(oled0, "Calibrating...", "keep still");
  drawMessage(oled1, "Calibrating...", "keep still");
  imuCalibrate(imuA);
  imuCalibrate(imuB);
}

unsigned long lastDraw = 0;
bool drawFirst = true;

void loop() {
  if (imuA.ok) imuRead(imuA);
  if (imuB.ok) imuRead(imuB);

  // Software-I2C frames are slow (tens of ms), so the screens alternate:
  // each one refreshes at about 2 Hz.
  if (millis() - lastDraw >= 250) {
    lastDraw = millis();
    if (drawFirst) drawImu(oled0, imuA, "MPU6050");
    else           drawImu(oled1, imuB, "MPU6500");
    drawFirst = !drawFirst;
  }
}
