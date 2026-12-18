#ifndef MOTOR_ENCODER_CONFIG_H
#define MOTOR_ENCODER_CONFIG_H

#include <Arduino.h>

// ============================================================
//  Motor + encoder + dual OLED configuration (Arduino Mega 2560)
// ============================================================

// ---------- Encoders ----------
// Pins MUST be within D22..D29 (the sketch reads PORTA directly).
// Motor 2 has A and B swapped (A=D25, B=D24).
//    Motor 1: A=D22 B=D23    Motor 2: A=D25 B=D24  (swapped)
//    Motor 3: A=D26 B=D27    Motor 4: A=D28 B=D29
#define ENC_COUNT 4
static const uint8_t ENC_PIN_A[ENC_COUNT] = {22, 25, 26, 28};
static const uint8_t ENC_PIN_B[ENC_COUNT] = {23, 24, 27, 29};
// Count-sign flip per motor. Your log showed M2 and M4 counting negative on
// FWD, so they are flipped here. Change if a count goes the wrong way.
static const bool    ENC_INVERT[ENC_COUNT] = {false, true, false, true};

// ---------- BTS7960 drivers ----------
// Each driver powers two motors: Driver 1 -> M1 + M3, Driver 2 -> M2 + M4
//                     Driver 1  Driver 2
//   RPWM                D2        D12
//   LPWM                D11       D13
//   R_EN                D14       D16
//   L_EN                D15       D17
#define DRV_COUNT 2
static const uint8_t MOT_RPWM[DRV_COUNT] = {2,  12};
static const uint8_t MOT_LPWM[DRV_COUNT] = {11, 13};
static const uint8_t MOT_REN[DRV_COUNT]  = {14, 16};
static const uint8_t MOT_LEN[DRV_COUNT]  = {15, 17};

// Driver 2 direction is reversed
static const bool MOT_INVERT[DRV_COUNT] = {false, true};

// ---------- OLEDs (software I2C, from your report) ----------
// MOTOR DATA screen: 0.96" SSD1306
#define OLED_MOTORS_SCL  36
#define OLED_MOTORS_SDA  37
// DIRECTION screen: 1.3" (usually SH1106). Set to 0 if it is an SSD1306.
#define OLED_DIR_SCL     34
#define OLED_DIR_SDA     35
#define OLED_DIR_IS_SH1106  1

// ---------- Automatic test sequence ----------
#define START_DELAY_MS   3000   // countdown before anything moves
#define TEST_PWM         120    // 0..255 (kept low for safety)
#define RAMP_MS          500    // ramp-up time at the start of each move
#define RUN_MS           3000   // forward / reverse duration
#define PAUSE_MS         1000   // stop between moves

// ---------- Measurement / display ----------
#define SAMPLE_INTERVAL_MS   200   // speed measurement window
#define DISPLAY_INTERVAL_MS  150   // screens alternate
#define ENC_MOVING_CPS       30    // |counts/s| above this = "moving"

// ---------- Speed filter + motor normalization ----------
// Low-pass (exponential) filter on speed: 0..1, lower = smoother/slower.
#define FILTER_ALPHA     0.35f

// Per-motor gains make all four motors read the same at the same speed.
// With GAIN_ADAPT = 1 they are re-tuned on every FWD/REV move, using only the
// steady part of the move, so they follow motor warm-up and battery changes.
#define GAIN_ADAPT       1
#define GAIN_ALPHA       0.30f   // adaptation per sample (higher = faster)
#define GAIN_MIN         0.70f
#define GAIN_MAX         1.30f
#define STEADY_AFTER_MS  1500    // into each move before speed counts as steady
#define STEADY_MIN_CPS   300     // every motor must be above this to adapt
static const float ENC_GAIN_DEFAULT[ENC_COUNT] = {1.0f, 1.0f, 1.0f, 1.0f};

// When all motors are standing still, set the four normalized counts equal
// (their average) so accumulated drift never shows. 0 = off.
#define SYNC_COUNTS_AT_STOP 1

#endif
