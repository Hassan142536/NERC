# Left Side Sequence Follower

This folder is a standalone Arduino Mega 2560 robot controller. It follows an
analog black line using the same non-PID threshold and discrete-steering
structure as `basic_lfr`, and adds an EEPROM-backed action ladder, MPU6050 pivot
turns, two OLEDs, a 4x4 keypad, and a Web Serial editor.

## Files and libraries

- `Left_side.ino` - Mega firmware, line following, ladder execution, sensor,
  motor, IMU, keypad, OLED, EEPROM, and serial protocol.
- `index.html` - browser status, settings, and ladder editor.
- `app.js` - Web Serial and flowchart behavior.

Install **Keypad** (Mark Stanley/Alexander Brevig) and **U8g2** from Arduino
Library Manager. The other included headers are part of the Arduino toolchain.

## Hardware and wiring

Turn motor power off before wiring. Join grounds for the Mega, sensors, IMU,
OLEDs, motor-driver logic, and motor supply. Power motors through the BTS7960s,
not the Mega 5 V pin. Observe each module's voltage/current limits.

### Mega 2560 pin map

| Component | Signal | Mega pin |
| --- | --- | ---: |
| 8-channel analog line array | Sensor 0-7, left to right | A0-A7 |
| Digital junction sensor | OUT, active HIGH | D18 |
| Left BTS7960 (M1/M3) | RPWM / LPWM | D2 / D11 |
| Left BTS7960 (M1/M3) | R_EN / L_EN | D14 / D15 |
| Right BTS7960 (M2/M4) | RPWM / LPWM | D12 / D13 |
| Right BTS7960 (M2/M4) | R_EN / L_EN | D16 / D17 |
| Keypad | Rows 1-4 | D10, D9, D8, D7 |
| Keypad | Columns 1-4 | D6, D5, D4, D3 |
| MPU6050 | SDA / SCL | D39 / D38 |
| Counter OLED | SDA / SCL | D37 / D36 |
| Task OLED | SDA / SCL | D35 / D34 |

The four motors are paired by side: BTS7960 driver 1 drives M1/M3 on the left,
and driver 2 drives M2/M4 on the right. Right motor commands are inverted in
software to match the project's motor orientation. The Mega's hardware I2C
pins D20/D21 are not used by this sketch.

### MPU6050 pinout and electrical notes

| MPU6050 breakout signal | Connect to | Notes |
| --- | --- | --- |
| SDA | Mega D39 | Software-I2C data |
| SCL | Mega D38 | Software-I2C clock |
| GND | Mega GND | Common ground |
| VCC/VIN | Breakout-supported supply | Check the specific board before applying 5 V |
| AD0 | GND / LOW | Selects I2C address `0x68`, expected by firmware |
| INT, XDA, XCL | Not connected | Not used |

The IMU chip is 3.3 V. Check the breakout's regulator and logic-level
translation. The software-I2C pins are open-drain style (released for HIGH,
driven LOW); fit suitable external pull-ups, typically to 3.3 V, if the
breakout does not provide them. Do not add a pull-up to 5 V unless the module
is explicitly 5 V tolerant. Mount the IMU rigidly with its Z axis perpendicular
to the floor and keep the robot stationary during gyro calibration.

### OLEDs and keypad

The counter display is a 128x64 SSD1306 on SDA D37/SCL D36. It displays the
current junction count, D18 state, and follow-rung target. The task display is
a 128x64 SH1106 on SDA D35/SCL D34. It shows the current action and progress,
with a small animation. Both displays need common ground and the supply
specified by their modules.

The 4x4 keypad layout is:

```text
1  2  3  A
4  5  6  B
7  8  9  C
*  0  #  D
```

Press **A** to reload and run the ladder saved in EEPROM. Press **B** to stop
the current run. Keypad-started runs do not need a browser or USB heartbeat.

## Firmware setup

1. Install the Arduino IDE and the Keypad/U8g2 libraries.
2. Open `Left_side.ino`, select **Arduino Mega or Mega 2560**, and select the
   board's serial port.
3. Keep the robot still and upload the firmware. Startup calibration takes
   approximately one second; wait for the MPU6050 ready message.
4. Open Serial Monitor only for diagnostics, at **115200 baud**. Close it before
   using the webpage because the serial port can be held by only one program.

The firmware uses the MPU6050 gyro Z register for pivot turns, checks its
`WHO_AM_I` register, configures a 200 Hz sample rate and +/-250 degree/second
gyro range, and averages 300 stationary samples for gyro bias.

## Start the webpage

Use desktop Chrome or Edge with Web Serial enabled. Serve this folder from
localhost rather than opening the HTML directly:

```powershell
Set-Location "C:\path\to\src\files\left_side"
py -m http.server 8000
```

Open `http://localhost:8000`, click **Connect USB**, and select the Mega. The
page loads saved settings and the EEPROM ladder. The status panel continuously
shows junction count, debounced D18 state, line sensor readings, motor commands,
IMU status, and active ladder rung. A detected D18 sensor state is displayed
independently of whether a sequence is running.

## Line follower behavior

The sketch uses A0-A7 as left-to-right analog sensors, a configurable threshold
and polarity, and weighted discrete steering. It is not PID. A0/A1 cause a
left pivot (left motors forward and right motors reverse at one-third PWM);
A6/A7 apply the opposite pivot. The four center sensors are expected to straddle
the black line. Check the live raw readings and set threshold/polarity while
stopped. Use conservative PWM and test with wheels raised first.

**Apply settings · save** writes left/right base PWM, threshold, and polarity
to EEPROM. Settings are restored after reset. The browser sends the settings
command only while the robot is stopped.

## Ladder authoring and execution

The flowchart accepts up to 16 rungs:

| Action | Value | Behavior |
| --- | --- | --- |
| Follow line for N junctions | 1-255 | Follow until this rung receives N new junction events. |
| Left turn | 1-180 degrees | Pivot left using MPU6050 gyro yaw. |
| Right turn | 1-180 degrees | Pivot right using MPU6050 gyro yaw. |
| Reset junction counter | None | Set the displayed count to zero and continue. |
| Start execution here | None | Begin the runnable region after this marker. |
| End execution here | None | End the runnable region at this marker. |

Every ladder must have exactly one Start marker, exactly one End marker, and at
least one action between them. Start must precede End. Rungs before Start and
after End remain in the ladder but are skipped. The markers themselves are not
executed. The webpage shows validation and disables Deploy/Run for invalid
markers; firmware validates again before saving or running.

Example:

1. Start execution here.
2. Follow line for 1 junction.
3. Left turn 90 degrees.
4. Reset junction counter.
5. Follow line for 2 junctions.
6. End execution here.

**Add rung** appends an action. **Edit** loads a rung in the editor; **Save
edit** applies it and **Cancel edit** discards it. **Delete** removes that rung.
Changes remain in the browser until deployed or run.

- **Deploy to EEPROM** transfers and writes the working ladder without moving.
- **Run · save and execute** saves current settings and ladder, clears the run
  counter, then executes actions between Start and End.
- **Stop** halts motors and aborts execution.
- Keypad **A** reloads and executes the deployed EEPROM ladder, discarding
  unsaved browser edits. Keypad **B** stops it.

Turns are fixed-PWM gyro pivots. Positive yaw means left; negative yaw means
right. The firmware stops approximately 3 degrees before targets over 3 degrees
and fails safely on IMU errors or a 6-second turn timeout. A turn is not a
sensor-guided line reacquisition; use a follow rung after a turn when needed.

## Junction counter and OLED updates

D18 is sampled continuously and a state transition must remain stable for 5 ms.
An active-HIGH transition increments the live counter while idle, making the
OLED and webpage useful for checking the sensor before a run. At least 100 ms
is enforced between increments without blocking motor/IMU updates.

At run start the count resets to zero. During a ladder run, only follow-line
rungs count junction events; turn and marker/reset rungs do not. When a follow
rung reaches its requested count, the count resets to zero before the next rung.
The explicit reset-counter rung can also reset it. The counter OLED is marked
dirty on every increment/reset and refreshes immediately; it also displays D18
DETECTED/CLEAR and the current follow target. The task OLED refreshes separately
with current action, progress, and animation.

The browser sends a heartbeat every 300 ms during browser-started runs. If USB
communication is lost for 2 seconds, firmware stops the motors. Keypad-started
runs bypass this watchdog so they can be used without the webpage.

## EEPROM

- Settings record: address 0.
- Ladder record: address 32, fixed-size record for up to 16 rungs.
- Ladder deployment invalidates the old record and rewrites its complete fixed
  slot with unused steps cleared, then writes the valid magic header. A shorter
  ladder therefore replaces the previous ladder.
- **Blank entire EEPROM** requires browser confirmation, writes `0xFF` to every
  EEPROM byte, and verifies the entire device. It is disabled while running.
  This also destroys EEPROM data owned by other sketches. On success, runtime
  settings return to defaults and the ladder is empty.

EEPROM layout:

| Address | Contents |
| --- | --- |
| 0 | Settings magic/version, left/right PWM, threshold, black polarity |
| 32 | Ladder magic/version/count and 16 typed rung records |

Do not use another sketch that writes incompatible structures at these
addresses unless the addresses or record versions are changed.

## Serial protocol

All commands are newline-terminated ASCII at 115200 baud.

| Command | Purpose |
| --- | --- |
| `GET` | Return the EEPROM ladder as `@L,count,type,value,...`. |
| `CONFIG,leftPWM,rightPWM,threshold,blackHigh` | Validate and persist settings. |
| `LADDER,SET,count,type,value,...` | Replace working RAM ladder; types 0-5 are follow, left, right, reset, start, end. Marker/reset values are 0. |
| `DEPLOY` | Validate and save the working ladder. |
| `RUN` | Validate, save, and execute the working ladder's bounded action region. |
| `STOP` | Stop motors and abort the run. |
| `HEARTBEAT` | Refresh browser-run watchdog. |
| `BLANK_EEPROM` | Erase and verify every EEPROM byte; rejected during a run. |

Firmware telemetry:

- `@T,count,runActive,left,right,lineError,lineMask,leftPWM,rightPWM,threshold,blackHigh,currentStep,ladderCount,yawDegrees,imuReady,junctionActive`
- `@S,threshold,blackHigh,A0,A1,A2,A3,A4,A5,A6,A7`
- `@L,count,type,value,...`
- `@ACK,...` confirms settings/ladder writes and run status; `@ERR,...` reports
  validation and safety failures.

Important firmware errors include `START_MARKER_COUNT`, `END_MARKER_COUNT`,
`START_END_ORDER`, `EMPTY_EXECUTION_RANGE`, `IMU_UNAVAILABLE`,
`IMU_READ_FAILED`, `TURN_TIMEOUT`, `HEARTBEAT_TIMEOUT`,
`EEPROM_ERASE_VERIFY_FAILED`, and `COMMAND_TOO_LONG`.

## Commissioning

1. With motor power off, verify common ground and the pin map.
2. Upload firmware and leave the robot stationary during IMU calibration.
3. Connect the webpage and verify D18 changes between CLEAR and DETECTED by
   actuating the junction sensor. Confirm the OLED count increments while idle.
4. Calibrate threshold/polarity from A0-A7 readings and select conservative PWM.
5. Raise the wheels and test both motor directions.
6. Test one follow rung and one small gyro turn before deploying a full route.
7. Keep a hand near the motor-power switch and never leave the running robot
   unattended.
