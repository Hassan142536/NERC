# IR Junction Counter

This Arduino Mega 2560 sketch counts junction detections from an IR sensor connected to digital pin D18. The sensor is configured as active-HIGH, so a HIGH signal is treated as detection (the black junction for the sensor setup used here).

The OLED shows the live sensor state (`DETECTED` or `CLEAR`) and the total detection count. Each stable transition into the detected state increments the count once; the sensor must return to clear before another event can be counted.

## Wiring

| Device signal | Arduino Mega 2560 |
| --- | --- |
| IR sensor output | D18 |
| OLED SDA | D37 |
| OLED SCL | D36 |
| Sensor and OLED ground | GND |
| Sensor and OLED power | Connect to the voltage specified by their modules |

Use a common ground. Confirm the sensor output is safe for the Mega's 5 V input.

## Requirements and setup

- Install the **U8g2** library through the Arduino IDE Library Manager.
- Open `counter.ino`, select **Arduino Mega or Mega 2560**, select its port, and upload.
- Open Serial Monitor at **115200 baud** to see each counted detection.

## How counting works

The sketch samples D18 continuously and uses a 30 ms debounce period. A detection is counted only after the active-HIGH reading remains stable for that period. The OLED refreshes every 100 ms; sensor sampling continues between OLED pages to reduce missed transitions.

The counter starts at zero after reset and is held in RAM, so it resets when the board is restarted or loses power.

## Adjustments

- If another sensor module uses the opposite output polarity, change `IR_ACTIVE_LEVEL` from `HIGH` to `LOW`.
- If short or noisy detections are missed or counted more than once, adjust `DEBOUNCE_MS`.
- The OLED constructor currently assumes a 128×64 SSD1306 display. Use the appropriate U8g2 constructor if the display controller differs.

## Source

[`counter.ino`](./counter.ino)
