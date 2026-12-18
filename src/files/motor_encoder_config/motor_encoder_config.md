# Motor Encoder and Adjustable IMU Turn

This Arduino Mega 2560 sketch reads four wheel encoders, monitors motor direction on an OLED, and uses the averaged Z-axis gyro readings from an MPU6050 and MPU6500 to control a pivot turn. The target angle is entered with a 4x4 keypad.

## Files and libraries

- `motor_encoder_config.ino` — firmware.
- `motor_encoder_config.h` — hardware pin assignments and tuning settings.
- Arduino libraries: **U8g2** and **Keypad**.
- Serial Monitor: **115200 baud**.

## Controls

The motor-data OLED is the target-entry screen. The default target is 90 degrees.

1. Press `#` to clear the entire target entry.
2. Enter an integer angle from **1 to 360** using the number keys.
3. Press `*` to run the turn.

The `A`, `B`, `C`, and `D` keys are unused. After a turn, the sketch returns to the ready screen; press `*` to repeat the displayed target or `#` to enter another one.

Positive angles command a left pivot: **M1 and M3 forward; M2 and M4 reverse**. The second OLED continues to show commanded and encoder-measured directions. During a turn, the motor-data OLED shows encoder counts, yaw, and target.

## Wiring

### Keypad

| Keypad line | Mega pin |
| --- | --- |
| R1 | D10 |
| R2 | D9 |
| R3 | D8 |
| R4 | D7 |
| C1 | D6 |
| C2 | D5 |
| C3 | D4 |
| C4 | D3 |

The key layout is the standard 4x4 matrix:

```text
1 2 3 A
4 5 6 B
7 8 9 C
* 0 # D
```

### Encoders

| Motor | Channel A | Channel B |
| --- | --- | --- |
| M1 | D22 | D23 |
| M2 | D25 | D24 |
| M3 | D26 | D27 |
| M4 | D28 | D29 |

The sketch reads Mega PORTA directly, so encoder signals must remain on D22-D29. M2 has its A/B wiring reversed in the pin map, and M2/M4 counts are inverted in software.

### BTS7960 motor drivers

Each driver powers two motors: driver 1 drives M1/M3 and driver 2 drives M2/M4.

| Signal | Driver 1 | Driver 2 |
| --- | --- | --- |
| RPWM | D2 | D12 |
| LPWM | D11 | D13 |
| R_EN | D14 | D16 |
| L_EN | D15 | D17 |

Driver 2 direction is inverted in software to account for the hardware orientation.

### OLEDs

| Display | Controller | SDA | SCL | Use |
| --- | --- | --- | --- | --- |
| 0.96-inch | SSD1306 | D37 | D36 | Target entry and motor data |
| 1.3-inch | SH1106 | D35 | D34 | Commanded/measured direction |

Change `OLED_DIR_IS_SH1106` in the header if the 1.3-inch module uses an SSD1306 controller.

### IMUs

| Sensor | SDA | SCL | Expected WHO_AM_I |
| --- | --- | --- | --- |
| MPU6050 | D39 | D38 | `0x68` |
| MPU6500 | D41 | D40 | `0x70` |

Each IMU uses its own software-I2C bus, so both can use address `0x68`. Keep both sensors still during startup gyro calibration and mount their Z axes in the same orientation. The software-I2C pins are released without enabling the Mega's internal pull-ups; provide suitable external pull-ups to **3.3 V** on both buses, and use common ground.

## Turn control and diagnostics

- Both calibrated gyro Z rates are averaged when both sensors are available; a single valid sensor can be used if the other fails.
- Yaw is integrated from the averaged rate. The Serial Monitor reports yaw, error, each IMU's Z rate, and the average.
- The turn stops within `TURN_STOP_MARGIN` or when `TURN_TIMEOUT_MS` expires. If the IMUs fail, the motors remain stopped.
- Verify turn direction and angle in a clear area, stay ready to remove power, and do not leave the robot unattended.

The current settings in `motor_encoder_config.h` include:

| Setting | Current value | Purpose |
| --- | ---: | --- |
| `TURN_TARGET_DEG` | 90 | Initial displayed target |
| `TURN_PWM_MIN` / `TURN_PWM_MAX` | 65 / 80 | Pivot motor PWM limits |
| `TURN_TIMEOUT_MS` | 2500 ms | Maximum turn duration |
| `TURN_STOP_MARGIN` | 4 degrees | Stop tolerance |
| `GYRO_SCALE` | 131 | MPU gyro conversion for +/-250 deg/s |
| `GYRO_YAW_CORRECTION` | 4.0 | Empirical correction from the first physical turn; recheck if mounting or sensor behavior changes |
| `GYRO_Z_DEADBAND_DPS` | 0.5 | Suppresses very small stationary gyro rates |

The yaw correction is empirical, not a sensor specification. Recheck it against a measured turn if the IMUs are remounted or their orientation changes.
