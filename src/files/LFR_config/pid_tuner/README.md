# LFR Web PID Tuner

The page communicates with the Arduino Mega 2560 over USB using Web Serial. It does not need a Wi-Fi module. Use a current desktop version of Chrome or Edge.

## Start the page

From PowerShell:

```powershell
Set-Location "C:\Users\aliah\OneDrive\Desktop\5th Sem\NERC\src\files\LFR_config\pid_tuner"
py -m http.server 8000
```

Open `http://localhost:8000` in Chrome or Edge. Upload `lfr.ino` to the Mega first, then close Arduino IDE's Serial Monitor so the browser can open the COM port. Select **Connect USB** and choose the Mega's port.

## Operate

1. Keep the bot raised during initial tests.
2. Select **Calibrate QTR** and move the sensors across both black and white surfaces until calibration completes.
3. Tune the line PID, MPU6050 heading correction, and base line-following PWM with the sliders. Changes apply live.
4. Enter the desired junction count (1–255), then select **Run**. The bot stops at that count. Existing route turns remain configured at junctions 5, 8, 12, 13, 17, 18, 22, and 23.
5. Select **Save line PID to EEPROM** to persist Kp, Ki, and Kd. Heading gain, PWM, and junction target are runtime settings and reset on power-up.
6. Select **Stop** to stop immediately.

The line-following QTR PID continues to track the line; MPU6050 yaw adds a limited heading correction between turns. If heading correction steers the wrong way, reduce its slider to zero or reverse its sign. The firmware stops a web-started run if its USB heartbeat is lost for two seconds.
