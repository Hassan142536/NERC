# Junction Counter and WASD Test

This is a separate Arduino Mega 2560 sketch and USB Web Serial page. It does not modify the existing counter or LFR sketches.

## Wiring

- IR junction sensor output: D18; active HIGH, as in the tested counter.
- Ones-digit OLED: SSD1306, SDA D37 / SCL D36.
- Tens-digit OLED: SH1106, SDA D35 / SCL D34.
- BTS7960 drivers and motor groups use the existing motor configuration: driver 1 controls M1/M3 and driver 2 controls M2/M4.

The OLEDs show the ones and tens digits; the webpage shows the full count. The visible OLED count wraps after 99, while the serial/web counter continues counting.

## Start the webpage

Upload `counter_web.ino` to the Mega, then close Arduino Serial Monitor. In PowerShell, run:

```powershell
Set-Location "C:\Users\aliah\OneDrive\Desktop\5th Sem\NERC\src\files\Ijunctioncounter\counter_web"
py -m http.server 8000
```

Open `http://localhost:8000` in desktop Chrome or Edge, select **Connect USB**, then choose the Mega's COM port. Hold W/A/S/D to drive; releasing the key or pressing Space/Stop disables the motors. The PWM slider sets the WASD motor command from 0 to 255. **Reset counter** clears the count.

The firmware uses a 5 ms debounce, sends counter telemetry on changes (or every 50 ms), and redraws only the OLED digits that changed. It stops the motors if the USB heartbeat is lost for 1.2 seconds. Raise the wheels for initial direction and speed tests.
