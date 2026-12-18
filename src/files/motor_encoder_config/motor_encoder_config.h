#ifndef MOTOR_ENCODER_CONFIG_H
#define MOTOR_ENCODER_CONFIG_H

#include <Arduino.h>

// Encoders use Mega PORTA pins D22-D29.
#define ENC_COUNT 4
static const uint8_t ENC_PIN_A[ENC_COUNT] = {22, 25, 26, 28};
static const uint8_t ENC_PIN_B[ENC_COUNT] = {23, 24, 27, 29};
static const bool ENC_INVERT[ENC_COUNT] = {false, true, false, true};

// Each BTS7960 driver powers two motors: driver 1 -> M1/M3, driver 2 -> M2/M4.
#define DRV_COUNT 2
static const uint8_t MOT_RPWM[DRV_COUNT] = {2, 12};
static const uint8_t MOT_LPWM[DRV_COUNT] = {11, 13};
static const uint8_t MOT_REN[DRV_COUNT] = {14, 16};
static const uint8_t MOT_LEN[DRV_COUNT] = {15, 17};
static const bool MOT_INVERT[DRV_COUNT] = {false, true};

// OLEDs use separate software-I2C pin pairs.
#define OLED_MOTORS_SCL 36
#define OLED_MOTORS_SDA 37
#define OLED_DIR_SCL 34
#define OLED_DIR_SDA 35
#define OLED_DIR_IS_SH1106 1

// Two IMUs on independent software-I2C buses.
#define MPU6050_SDA 39
#define MPU6050_SCL 38
#define MPU6500_SDA 41
#define MPU6500_SCL 40

// Positive yaw target turns left: odd motors forward, even motors reverse.
// Use a negative target to pivot right.
#define TURN_TARGET_DEG 90.0f
#define TURN_PWM_MIN 65
#define TURN_PWM_MAX 80
#define TURN_PWM_PER_DEG 2.0f
#define TURN_TIMEOUT_MS 2500
#define TURN_STOP_MARGIN 4.0f
#define TURN_LOG_INTERVAL_MS 100

// Gyroscope configured for +/-250 degrees/second.
#define GYRO_CAL_SAMPLES 500
#define GYRO_CAL_DELAY_MS 3
#define GYRO_SCALE 131.0f
#define GYRO_YAW_CORRECTION 4.0f  // First run: physical turn was about 4x estimated yaw.
#define GYRO_Z_DEADBAND_DPS 0.5f

// Encoder sampling and display.
#define SAMPLE_INTERVAL_MS 200
#define DISPLAY_INTERVAL_MS 150
#define ENC_MOVING_CPS 30

// Speed filtering and encoder count normalization.
#define FILTER_ALPHA 0.35f
#define GAIN_ADAPT 1
#define GAIN_ALPHA 0.30f
#define GAIN_MIN 0.70f
#define GAIN_MAX 1.30f
#define STEADY_AFTER_MS 1500
#define STEADY_MIN_CPS 300
#define SYNC_COUNTS_AT_STOP 1
static const float ENC_GAIN_DEFAULT[ENC_COUNT] = {1.0f, 1.0f, 1.0f, 1.0f};

#endif
