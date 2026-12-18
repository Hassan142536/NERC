# QTR Analog Sensor Test

This sketch checks the eight analog outputs of a QTR sensor array connected to an Arduino Mega 2560. It reads pins A0 through A7 and prints their raw readings over Serial.

## Wiring

Connect the sensor outputs in order:

| Sensor channel | Arduino pin |
| --- | --- |
| 0 | A0 |
| 1 | A1 |
| 2 | A2 |
| 3 | A3 |
| 4 | A4 |
| 5 | A5 |
| 6 | A6 |
| 7 | A7 |

Also connect the sensor board's power and ground according to its specifications, and connect its ground to the Arduino ground.

## Running the test

1. Open `qtr_test.ino` in the Arduino IDE.
2. Select **Arduino Mega or Mega 2560** and the correct port.
3. Upload the sketch.
4. Open the Serial Monitor or Serial Plotter at **115200 baud**.
5. Move the sensor array over different surfaces and observe the eight readings.

## Output

The sketch samples each channel with `analogRead()`, then prints eight tab-separated values in A0-to-A7 order. Each line is one sample, and a new line is printed every 50 ms.

The Mega's default analog conversion is 10-bit, so each reading is in the range **0–1023**. Readings are raw sensor values: this sketch does not calibrate the sensors, apply thresholds, detect a line, or calculate line position. Whether a dark or light surface produces the higher reading depends on the sensor board and its output circuitry.

## Source file

The test sketch is in [`qtr_test.ino`](./qtr_test.ino).
