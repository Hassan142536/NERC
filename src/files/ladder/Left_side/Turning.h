#ifndef LEFT_SIDE_TURNING_H
#define LEFT_SIDE_TURNING_H

#include "LeftSideState.h"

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

bool imuWrite(uint8_t reg, uint8_t value) {
  i2cStart(imuBus);
  bool acknowledged = i2cWriteByte(imuBus, MPU6050_ADDRESS << 1);
  acknowledged = i2cWriteByte(imuBus, reg) && acknowledged;
  acknowledged = i2cWriteByte(imuBus, value) && acknowledged;
  i2cStop(imuBus);
  return acknowledged;
}

bool imuRead(uint8_t reg, uint8_t *data, uint8_t length) {
  i2cStart(imuBus);
  if (!i2cWriteByte(imuBus, MPU6050_ADDRESS << 1) ||
      !i2cWriteByte(imuBus, reg)) {
    i2cStop(imuBus);
    return false;
  }
  i2cStart(imuBus);
  if (!i2cWriteByte(imuBus, (MPU6050_ADDRESS << 1) | 1)) {
    i2cStop(imuBus);
    return false;
  }
  for (uint8_t i = 0; i < length; i++) {
    data[i] = i2cReadByte(imuBus, i + 1 < length);
  }
  i2cStop(imuBus);
  return true;
}

bool initializeImu() {
  uint8_t id = 0;
  if (!imuRead(0x75, &id, 1) || id != 0x68) return false;
  if (!imuWrite(0x6B, 0x01)) return false;
  delay(10);
  return imuWrite(0x19, 4) &&
         imuWrite(0x1A, 0x03) &&
         imuWrite(0x1B, 0x00) &&
         imuWrite(0x1C, 0x00);
}

bool readGyroZ(int16_t &gz) {
  uint8_t data[2];
  if (!imuRead(0x47, data, sizeof(data))) return false;
  gz = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
  return true;
}

bool calibrateImu() {
  long sum = 0;
  uint16_t validSamples = 0;
  for (uint16_t i = 0; i < GYRO_CALIBRATION_SAMPLES; i++) {
    int16_t reading;
    if (readGyroZ(reading)) {
      sum += reading;
      validSamples++;
    }
    delay(GYRO_CALIBRATION_DELAY_MS);
  }
  if (validSamples < GYRO_CALIBRATION_SAMPLES / 2) return false;
  gyroBias = (float)sum / validSamples;
  return true;
}

bool updateYaw() {
  int16_t rawZ;
  if (!readGyroZ(rawZ)) return false;
  gyroRate = (rawZ - gyroBias) / GYRO_SCALE;
  if (fabs(gyroRate) < GYRO_Z_DEADBAND_DPS) gyroRate = 0.0f;
  unsigned long now = micros();
  if (lastGyroUpdate != 0) {
    float dt = (now - lastGyroUpdate) / 1000000.0f;
    if (dt > 0.0f && dt <= 0.1f) {
      yawAngle += gyroRate * GYRO_YAW_CORRECTION * dt;
    }
  }
  lastGyroUpdate = now;
  return true;
}

#endif
