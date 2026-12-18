# Advanced Line Follower

Arduino Mega 2560 line follower for the analog IR array on A0–A7. It uses discrete
left/center/right steering (no PID), the project's two BTS7960 drivers, and the
active-HIGH junction sensor on D18. The web page also provides a standalone dual-IMU
Z-axis monitor and fixed 90° left/right pivot-turn tests.

## Configure and run

1. Open and upload `basic_lfr\basic_lfr.ino` to the Mega. Keep the wheels raised for the first test.
   Keep both IMUs stationary during the startup gyro-bias calibration.
2. Close Arduino Serial Monitor. From PowerShell, serve this folder:

   ```powershell
   Set-Location "C:\Users\aliah\OneDrive\Desktop\5th Sem\NERC\src\files\advanced_LFR"
   py -m http.server 8000
   ```

3. Open `http://localhost:8000` in desktop Chrome or Edge and select **Connect USB**.
4. With the robot stopped, check A0–A7 readings over the black line and white
   background. Select whether black reads higher or lower, and choose a threshold
   between the two readings. Green sensor cells indicate channels classified as
   black. Apply settings and verify the four center sensors detect the line.
5. Set the junction target and separate left/right base PWM values, then select
   **Start run**. Each run resets the count and stops after the target number of
   D18 junction detections. **Stop** halts the robot immediately.
   **Apply settings** saves the target, PWM values, threshold, and polarity to
   the Mega's EEPROM; saved values are restored after reset or power-up. The page
   loads the saved configuration from the Mega when USB connects.

## Z-axis test and turns

The Advanced LFR sketch uses the same dual-IMU wiring as the project's turn test:

| IMU | SDA | SCL | Expected ID |
| --- | --- | --- | --- |
| MPU6050 | D39 | D38 | `0x68` |
| MPU6500 | D41 | D40 | `0x70` |

Use **Start Z-axis test** to show each calibrated gyro Z rate, the average rate, and
integrated yaw while you rotate the robot by hand. Select **Turn left 90°** or
**Turn right 90°** for a pivot-turn test. These buttons are independent of line-follow
mode. A turn stops at a 4° error margin or after 2.5 seconds; an IMU read failure or
lost USB heartbeat stops the motors.

Each IMU uses its own software-I2C bus. Keep the Z axes aligned, use common ground, and
provide suitable external pull-ups to **3.3 V**; the sketch does not enable the Mega's
5 V internal pull-ups. The 4.0 yaw correction is an empirical starting value from the
project's existing turn test, not a sensor specification. Check actual turn direction
and angle with the wheels raised, and tune the correction and turn PWM limits if needed.

## Four-wheel steering behavior

Each motor output controls a side pair through one BTS7960 driver; corrections affect
both wheels on that side together. The initial base PWM is 100 per side. Line-follow
correction changes the side commands gradually in 8-PWM steps, capped at 24 PWM, and
does not reverse a side during normal tracking. If the line is lost, the robot makes a
slow search curve toward the last side where the line was detected.

If both outer sensor groups (A0/A1 and A6/A7) detect black, the sketch treats it as a
wide line or intersection and continues straight. Existing EEPROM settings are retained,
so check the saved base PWM values in the page and lower them for the first test if the
robot moves too quickly. The junction counter requires a stable sensor edge and enforces
at least 100 ms between counted events.

The browser sends a heartbeat while the robot runs. If USB communication is lost,
the firmware stops the motors after 2 seconds. PWM values are limited to 0–255;
start with low values and increase them gradually. Sensor threshold and polarity
can be changed from the page while the robot is stopped; no re-upload is needed.
