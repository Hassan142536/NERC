# Mega 2560 Motor + Encoder + Dual OLED Test Report

*Arduino Mega 2560 bench test: two BTS7960 drivers spin four geared motors on their own, four quadrature encoders are read by interrupt, and two OLEDs show the data. Speeds are filtered and normalized so all four motors read alike.*

## 1. What this setup is

- Motors run an automatic cycle with no serial commands: **3 s countdown, then FWD, STOP, REV, STOP, repeat.**
- Each BTS7960 driver powers **two** motors (Driver 1: M1 + M3, Driver 2: M2 + M4). This was inferred from the logs: M3 followed M1 and M4 followed M2 even though the sketch has no driver pins for them.
- Encoder counts are read by a **20 kHz Timer5 interrupt**, so no counts are lost while the slow software-I2C OLEDs redraw.
- Two OLEDs show the live data:
  - **0.96" (SSD1306):** normalized counts and speed for M1 to M4, plus the `gap` between motors.
  - **1.3" (SH1106):** commanded direction against the direction measured by each encoder.
- Sketch folder `motor_encoder_oled/` contains two files: `motor_encoder_oled.ino` (logic) and `motor_encoder_config.h` (pins and settings). Both must stay in the same folder.

## 2. Wiring

### Encoders

All encoders must stay on **D22 to D29**. The sketch reads PORTA directly, so moving a pin in the config alone does not move it in hardware.

| Motor | Channel A | Channel B | Notes |
| --- | --- | --- | --- |
| M1 | D22 | D23 | |
| M2 | D25 | D24 | A/B swapped |
| M3 | D26 | D27 | |
| M4 | D28 | D29 | |

### BTS7960 drivers

| Pin | Driver 1 (M1 + M3) | Driver 2 (M2 + M4) |
| --- | --- | --- |
| RPWM | D2 | D12 |
| LPWM | D11 | D13 |
| R\_EN | D14 | D16 |
| L\_EN | D15 | D17 |

Driver 2's direction is reversed in software (`MOT_INVERT = {false, true}`).

### OLEDs (software I2C, from the OLED + IMU report)

| Screen | Controller | SDA | SCL |
| --- | --- | --- | --- |
| Motor data (0.96") | SSD1306 | D37 | D36 |
| Direction (1.3") | SH1106 | D35 | D34 |

If the 1.3" picture is shifted or clipped, set `OLED_DIR_IS_SH1106` to `0`.

### Pin conflicts to resolve before merging with the full robot

- **D26** is shared by Motor 3's encoder A and the QTR LEDON pin.
- **D22 to D25** overlap the ToF XSHUT and BTS7960 EN pins from the earlier pin map. The new driver pins (D14 to D17) no longer clash.
- **D27 to D29** overlap the keypad range (D27 to D34).
- **D34** is also used by the 1.3" OLED SCL.

## 3. Software

- **Board:** Arduino Mega 2560.
- **Library:** U8g2 (page-mode software I2C classes, `_1_` variants).
- **Serial:** 115200 baud.
- **Status:** the final version was written and tested step by step against your logs. Compile it on your board before relying on it.

### How it works

| Part | Behavior |
| --- | --- |
| Sequence | 3 s countdown, then FWD 3 s, STOP 1 s, REV 3 s, STOP 1 s, repeat. PWM ramps up over 0.5 s at the start of each move. Test PWM is 120 of 255. |
| Encoder decoding | Timer5 at 20 kHz reads PORTA once and decodes all four encoders with a quadrature lookup table. |
| Speed sampling | Counts per second, measured every 200 ms or more (real `dt` is about 200 to 300 ms). |
| Filter | Exponential low-pass on speed, `FILTER_ALPHA` = 0.35. |
| Gains | One gain per motor so all four read alike at the same speed. They re-tune on every FWD and REV move, using only the steady part (after 1.5 s). |
| Counts | Each new step is scaled by the gain at the time, then all four counts are set equal (their average) when every motor is standing still. |
| Display | U8g2 page mode. The motor sequence and sampling run between every page so OLED drawing cannot stall the motors. |

### The `gap` value

`gap` is the spread between the fastest and slowest motor as a share of their average, in tenths of a percent. On the OLED it appears as `gap 0.1%`. In Serial it appears as a number, where `gap=1` is 0.1% and `gap=15` is 1.5%. A value of `-1` (or `--` on the OLED) means the motors are idle.

### Serial output format

```
REV pwm=-120 dt=200 gap=1  M1=1124(-2193/s g1.017)  M2=1116(-2193/s g1.063)  M3=1060(-2196/s g0.983)  M4=1055(-2195/s g0.945)
```

Each motor shows its normalized count, its filtered and normalized speed in counts per second, and its current gain (`g`).

## 4. Settings (`motor_encoder_config.h`)

| Setting | Default | Meaning |
| --- | --- | --- |
| `TEST_PWM` | 120 | Motor power for each move (0 to 255). Keep low for first runs. |
| `START_DELAY_MS` | 3000 | Countdown before anything moves. |
| `RAMP_MS` | 500 | Ramp-up time at the start of each move. |
| `RUN_MS` / `PAUSE_MS` | 3000 / 1000 | Move time and stop time. |
| `ENC_INVERT` | `{false, true, false, true}` | Flip a count's sign. M2 and M4 were counting negative on FWD. |
| `MOT_INVERT` | `{false, true}` | Reverse a driver's direction. |
| `FILTER_ALPHA` | 0.35 | Speed filter. Lower is smoother but slower to react. |
| `GAIN_ADAPT` | 1 | `1` keeps re-tuning gains, `0` uses fixed gains. |
| `GAIN_ALPHA` | 0.30 | Gain adaptation speed per sample. |
| `GAIN_MIN` / `GAIN_MAX` | 0.70 / 1.30 | Gain limits. |
| `STEADY_AFTER_MS` | 1500 | How far into a move before gains start tuning. |
| `STEADY_MIN_CPS` | 300 | Every motor must be above this speed to tune. |
| `ENC_GAIN_DEFAULT` | `{1, 1, 1, 1}` | Starting gains. |
| `SYNC_COUNTS_AT_STOP` | 1 | Make the four counts equal at standstill. `0` shows raw drift. |
| `ENC_MOVING_CPS` | 30 | Speed above which an encoder counts as moving. |
| `OLED_DIR_IS_SH1106` | 1 | Driver choice for the 1.3" screen. |

## 5. Problems found and how they were fixed

| Problem | Cause | Fix |
| --- | --- | --- |
| Compile error: `Phase` not declared | The Arduino IDE generates function prototypes near the top of the file, before the `enum` | Replaced the `enum` with plain `uint8_t` constants |
| The STOP phase did not stop the motors, and loop time was about 1.1 s | Full-buffer OLED redraws on software I2C blocked the main loop, and motor timing runs in that loop | Switched to U8g2 page mode and run the sequence between every page. Real `dt` is now about 200 to 300 ms |
| M2 and M4 counted negative on FWD | Mirrored motors and encoder wiring | M2 A/B swapped in the pin table, plus `ENC_INVERT` for M2 and M4 |
| About 2.7% speed gap and 3.5% count gap after the first calibration | Gains were measured once, in one window, and applied to the whole running total | Gains re-tune on every move, counts are scaled step by step, and counts sync at standstill |
| M3 and M4 expected to stay at 0 | Assumed no driver pins for them | Logs showed M3 and M4 spin with M1 and M2, so each driver powers two motors |

## 6. What the logs showed

- **Steady speed:** all four motors read within 3 counts/s of each other at PWM 120 (about -2193 to -2196/s), a spread of about 0.14%, down from 2.7%.
- **Converged gains:** about 1.017, 1.063, 0.983 and 0.945. Raw, M4 runs about 12% faster than M2, and M3 about 3.5% faster than M1. This repeats in both directions, so it is hardware, not noise.
- **Count sync:** counts that read 803, 806, 733 and 735 after a stop all read 749 a moment later.
- **Symmetry:** a FWD move and the REV move after it cover almost the same distance, so the wheels return to their start position.
- **Coast-down:** after PWM goes to 0 the motors coast about 200 to 250 counts (about 0.2 s).

## 7. Quick start

1. Install the **U8g2** library from the Arduino Library Manager.
2. Put `motor_encoder_oled.ino` and `motor_encoder_config.h` in one folder named `motor_encoder_oled`.
3. Check the pins in the config against your wiring, especially the OLED pins and the driver pins.
4. **Lift the wheels off the ground**, then upload.
5. Open the Serial Monitor at 115200 baud. After the 3 s countdown the motors start.
6. Check that `cmd` and `enc` match on the 1.3" screen and that `gap` stays low during steady speed.

## 8. Open items

- **Direction column lags after a stop.** The 1.3" screen's `enc` column uses the filtered speed, so it can still read REV for 1 to 2 s after the motors stop. Driving it from the unfiltered speed would fix this.
- **Speed display lags after a stop.** Raising `FILTER_ALPHA` to about 0.5 makes the speed follow faster, with a bit more noise.
- **Seed the gains.** Typing the converged gains into `ENC_GAIN_DEFAULT` would let the first move start already matched.
- **Counts drift 1% inside a move.** The four counts reach about 40 to 70 counts apart by the end of a move, from different ramp dynamics. The sync clears this at every stop.
- **Physical speeds are not equalized.** M1 and M3 share a driver, and M2 and M4 share one, so the same PWM goes to both motors in a pair. A PID speed loop on encoder feedback would be needed to equalize them physically.
- **Pin conflicts** listed in section 2 must be resolved before merging with the rest of the robot wiring.
- Software I2C is slow. Moving one OLED to the hardware I2C pins (D20/D21) would make screen updates much faster.
