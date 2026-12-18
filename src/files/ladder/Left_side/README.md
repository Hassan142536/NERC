# Left Side firmware modules

Open `Left_side.ino` in Arduino IDE with all headers in this folder. The `.ino`
contains only the Arduino `setup()` and `loop()` entry points.

## Set the route

Edit the two parallel arrays in `TaskSequence.h`:

```cpp
const TaskCode task[] = {TASK_LFR, TASK_RT, TASK_LT};
const uint16_t val[] = {3, 90, 90};
```

Each position in `task` matches the same position in `val`:

- `TASK_LFR`: follow the line until the given number of junctions is counted.
- `TASK_RT`: turn right by the given number of degrees using the MPU6050.
- `TASK_LT`: turn left by the given number of degrees using the MPU6050.

The example follows through 3 junctions, turns right 90 degrees, then left 90
degrees. The motors stop after the final task. Keep both arrays the same length;
the compile-time check reports a mismatch.

The route is compiled into the firmware and is **not stored in EEPROM**. Press
keypad **A** or send serial command `RUN` to execute it from the beginning.
Press keypad **B** or send `STOP` to stop early. Serial command `GET` (or
`TASKS`) reports the currently compiled route as `@Q,count,task,value,...`.

Motor PWM, threshold, and sensor polarity settings are still saved in EEPROM.
`BLANK_EEPROM` erases the entire EEPROM, including those settings; it does not
change the hardcoded route.

The companion Web Serial page is in `../web/index.html`. It displays the
firmware-reported task array, can run/stop it, and still allows base settings to
be saved.

## Module map

| File | Responsibility |
| --- | --- |
| `SetupConfig.h` | Pins, sensor mapping, defaults, and timing/turn constants. |
| `TaskSequence.h` | Hardcoded task and value arrays. Edit this file to change the route. |
| `LeftSideState.h` | Shared types, devices, and runtime state. |
| `BoardSetup.h` | Startup initialization for Serial, motors, keypad, OLEDs, and MPU6050. |
| `EepromStorage.h` | Settings load/save and full EEPROM erase. |
| `MotorControl.h` | BTS7960 direction, PWM, and stop functions. |
| `LineFollower.h` | A0–A7 sampling, weighted line error, and non-PID steering. |
| `Turning.h` | Software-I2C MPU6050 access, calibration, and yaw integration. |
| `TaskExecutor.h` | Task validation, transitions, turns, and keypad run/stop. |
| `OledCounterFeedback.h` | Both OLEDs, D18 junction sampling/debounce/counting, and count updates. |
| `SerialProtocol.h` | USB commands, telemetry, and browser-run watchdog. |

Keep all headers beside `Left_side.ino`; they are included as one Arduino
sketch and are not separate upload targets.
