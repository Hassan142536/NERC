#ifndef LEFT_SIDE_EEPROM_STORAGE_H
#define LEFT_SIDE_EEPROM_STORAGE_H

#include "LeftSideState.h"

void loadSettings() {
  PersistentSettings settings;
  EEPROM.get(0, settings);
  if (settings.magic != SETTINGS_MAGIC ||
      settings.version != EEPROM_VERSION ||
      settings.leftPwm > MAX_MOTOR_PWM ||
      settings.rightPwm > MAX_MOTOR_PWM ||
      settings.threshold > 1023 ||
      settings.blackIsHigh > 1) return;

  baseLeftPwm = settings.leftPwm;
  baseRightPwm = settings.rightPwm;
  blackThreshold = settings.threshold;
  blackIsHigh = settings.blackIsHigh == 1;
}

void saveSettings() {
  PersistentSettings settings;
  memset(&settings, 0, sizeof(settings));
  settings.magic = SETTINGS_MAGIC;
  settings.version = EEPROM_VERSION;
  settings.leftPwm = baseLeftPwm;
  settings.rightPwm = baseRightPwm;
  settings.threshold = blackThreshold;
  settings.blackIsHigh = blackIsHigh ? 1 : 0;
  EEPROM.put(0, settings);
}

bool blankEEPROM() {
  int eepromSize = EEPROM.length();
  for (int address = 0; address < eepromSize; address++) {
    EEPROM.update(address, 0xFF);
  }
  for (int address = 0; address < eepromSize; address++) {
    if (EEPROM.read(address) != 0xFF) return false;
  }
  return true;
}

#endif
