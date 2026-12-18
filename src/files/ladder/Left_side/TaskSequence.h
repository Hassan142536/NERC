#ifndef LEFT_SIDE_TASK_SEQUENCE_H
#define LEFT_SIDE_TASK_SEQUENCE_H

#include "SetupConfig.h"

enum TaskCode : uint8_t {
  TASK_LFR,
  TASK_RT,
  TASK_LT
};

// LFR values are junction counts; RT/LT values are turn angles in degrees.
const TaskCode task[] = {TASK_LFR, TASK_RT, TASK_LT};
const uint16_t val[] = {3, 90, 90};
const uint8_t TASK_COUNT = sizeof(task) / sizeof(task[0]);

static_assert(sizeof(task) / sizeof(task[0]) == sizeof(val) / sizeof(val[0]),
              "task and val arrays must have matching lengths");

#endif
