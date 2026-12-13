# Mega 2560 OLED + IMU Setup Report

*Arduino Mega 2560 bench setup: two OLEDs and two IMUs, each on its own software I2C bus. Written as a starting point for the next module.*

## 1. What this setup is

Four I2C devices on one Arduino Mega 2560, each on its **own bit-banged (software) I2C bus** instead of sharing D20/D21. This removes address clashes (both OLEDs are 0x3C, both IMUs are 0x68) and keeps the hardware I2C pins free.

- OLED 0 (1.3") shows the MPU6050.
- OLED 1 (0.96") shows the MPU6500.
- Sketch: `imu_oled_swi2c.ino` (single file, no extra driver files).

## 2. Confirmed wiring (from the pair scanner)

**SDA is the higher pin of each pair, SCL the lower.** Every device also needs VCC and a GND shared with the Mega.

| Device | Address | SDA | SCL | Notes |
| --- | --- | --- | --- | --- |
| OLED 0 (1.3") | 0x3C | D35 | D34 | Usually SH1106, but some are SSD1306 |
| OLED 1 (0.96") | 0x3C | D37 | D36 | SSD1306 |
| MPU6050 | 0x68 | D39 | D38 | WHO\_AM\_I reads 0x68 |
| MPU6500 | 0x68 | D41 | D40 | WHO\_AM\_I reads 0x70 (a genuine 6500) |

The scanner could not tell the two OLEDs apart, since both answer at 0x3C. The assignment of the 1.3" to the lower pair (D35/D34) is a best guess. If the screens look wrong, swap the two OLED pin pairs in the sketch.

**Pin conflict to watch:** D34 was also allocated to the keypad (D27 to D34) in the earlier Mega pin map. Move one of them before combining this with the robot wiring. Pins D35 to D41 were previously unallocated.

## 3. Software

- **Board:** Arduino Mega 2560, Arduino AVR core 1.8.8.
- **Libraries:** U8g2 (tested 2.37.1) and SoftwareWire by Testato (tested 1.6.0).
- **OLED drivers:** `U8G2_SH1106_128X64_NONAME_F_SW_I2C` for OLED 0 and `U8G2_SSD1306_128X64_NONAME_F_SW_I2C` for OLED 1, constructor order `(rotation, clock, data, reset)`. The SSD1306 line for OLED 0 is left commented out in the sketch.
- **Startup behaviour:** the sketch probes 0x3C then 0x3D on each OLED bus and uses whichever answers. It prints the result and each IMU's WHO\_AM\_I on Serial at 115200 baud.
- **IMU settings:** 100 Hz sample rate, gyro DLPF about 42 Hz, gyro 250 deg/s, accel 2 g. The MPU6500 also gets its extra accel filter. Gyro bias is calibrated at startup (200 samples), so keep the robot still for about a second.
- **Temperature:** MPU6050 uses raw/340 + 36.53, MPU6500 uses raw/333.87 + 21.
- **Refresh:** screens alternate, each updating about 2 Hz, because software I2C frames take tens of milliseconds. Keep display drawing out of any control loop.
- **Resource use:** about 9% flash and about 33% RAM (data + bss) on the Mega.

## 4. Problems found and how they were fixed

| Problem | Cause | Fix |
| --- | --- | --- |
| Both OLEDs showed the same content | Both modules are at 0x3C on one bus | Moved each device to its own software I2C bus |
| All four devices showed NO ACK | Wires were three header holes away from the planned pins, and SDA/SCL were reversed relative to the plan | Ran the pull-up finder, then the pair scanner, and updated the pin constants to match |
| Compile error: `Imu` not declared | The Arduino IDE generates function prototypes near the top of the file, before the struct | Added a forward declaration `struct Imu;` after the includes |
| Link error: multiple definitions | Single-file sketch left in a folder with the separate driver files (from an earlier ToF version) | Delete extra `.cpp` and `.h` files from the sketch folder |
| 1.3" screen picture shifted left and clipped | SH1106 vs SSD1306 controller mismatch | Swap the OLED 0 constructor line to the other driver and check |
| Mega vanished from the COM port | Not diagnosed. Suspect cable, a miswired power line, or a driver | Unplug all modules, try another cable and port, check Device Manager |

## 5. Quick start for the next module

1. Wire each new device on its own pair of free pins, with VCC and common GND.
2. Run `pullup_finder.ino`. Pins with a powered I2C module attached are listed. With this setup you should see 34 to 41.
3. Run `swi2c_pair_scanner.ino` to confirm the SDA/SCL pair and address of each device. Ignore swapped duplicate lines.
4. Update the pin constants at the top of `imu_oled_swi2c.ino` and upload.
5. Open the Serial Monitor at 115200 baud. Expect ACK lines for both OLEDs and `ok` for both IMUs, with WHO\_AM\_I 0x68 and 0x70.

## 6. Open items

- Record which OLED 0 driver (SH1106 or SSD1306) finally removed the offset, and which physical OLED is on which pin pair.
- Resolve the D34 clash with the keypad before merging with the robot wiring.
- Software I2C runs at about 100 kHz and uses CPU. For anything feeding a control loop, move that sensor to the hardware bus on D20/D21 instead.

## 7. Reusable sketches

- `imu_oled_swi2c.ino`: the dashboard (both IMUs, both OLEDs).
- `pullup_finder.ino`: lists pins that have a powered I2C module.
- `swi2c_pair_scanner.ino`: finds SDA/SCL pairs and addresses.
