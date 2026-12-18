# Basic Line Follower

Arduino Mega 2560 line follower for the analog IR array on A0–A7. It uses discrete
left/center/right steering (no PID), the project's two BTS7960 drivers, and the
active-HIGH junction sensor on D18.

## Configure and run

1. Upload `basic_lfr.ino` to the Mega. Keep the wheels raised for the first test.
2. Close Arduino Serial Monitor. From PowerShell, serve this folder:

   ```powershell
   Set-Location "C:\Users\aliah\OneDrive\Desktop\5th Sem\NERC\src\files\basic_lfr"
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

Outer sensors A0/A1 pivot left (left motors forward, right motors reverse at
one-third of their base PWM); A6/A7 pivot right using the opposite motor commands.
The junction counter requires a stable sensor edge and enforces at least 100 ms
between counted events.

The browser sends a heartbeat while the robot runs. If USB communication is lost,
the firmware stops the motors after 2 seconds. PWM values are limited to 0–255;
start with low values and increase them gradually. Sensor threshold and polarity
can be changed from the page while the robot is stopped; no re-upload is needed.
