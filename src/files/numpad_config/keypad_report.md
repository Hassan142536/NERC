# 4x4 Keypad on Arduino Mega 2560: Wiring and Findings

A short record of how the 4x4 matrix keypad is wired in this setup, what the tests showed, and the code that makes every key report correctly. Use it as the starting point for the next module.

## 1. Summary

- The keypad has 8 pins (4 rows, 4 columns). It is passive, so it needs no VCC or GND.
- It is wired to **D3 to D10** on the Mega.
- The keypad header ended up connected **in reverse order** relative to D3 to D10, so the original pin arrays gave a mirrored result. The fix is two lines of code, with no rewiring.
- Sketch: `keypad_test_v3.ino` (library: **Keypad** by Mark Stanley / Alexander Brevig).

## 2. Wiring as connected

| Keypad pin | Meaning | Mega pin |
|---|---|---|
| Pin 1 | R1 (top row) | D10 |
| Pin 2 | R2 | D9 |
| Pin 3 | R3 | D8 |
| Pin 4 | R4 (bottom row) | D7 |
| Pin 5 | C1 (left column) | D6 |
| Pin 6 | C2 | D5 |
| Pin 7 | C3 | D4 |
| Pin 8 | C4 (right column) | D3 |

This assumes keypad pins 1 to 4 are the rows and 5 to 8 the columns, which holds for this keypad but varies between models. Confirm yours with the pin-finder mode (section 5).

Key layout:

```
 1  2  3  A
 4  5  6  B
 7  8  9  C
 *  0  #  D
```

## 3. Code

```cpp
#include <Keypad.h>

const byte ROWS = 4, COLS = 4;
char keys[ROWS][COLS] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};

byte rowPins[ROWS] = {10, 9, 8, 7};   // keypad R1, R2, R3, R4
byte colPins[COLS] = {6, 5, 4, 3};    // keypad C1, C2, C3, C4

Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);
```

The library enables the internal pull-ups itself, so no resistors are needed. The test sketch prints press, hold (after 0.8 s) and release events at 115200 baud and collects typed characters into a line (`#` prints it, `*` clears it).

## 4. Test log

| Test | What happened | Cause |
|---|---|---|
| 1 | Pressing 5 gave 6, 6 gave 9, B gave 3, 0 gave 4, # gave 7, D gave 1, 4 gave #. Keys in rows 1 and 3 (`1 2 3 A`, `7 8 9 C`) did nothing | Rows and columns were swapped, and the wires for two lines were not making contact |
| 2 | After re-seating the wires, all 16 keys responded, but pressing 1 gave D, 2 gave C, 3 gave B, 4 gave #, 5 gave 9, 7 gave 0, 9 gave 5, 0 gave 7, # gave 4, D gave 1. Only A, 6, 8 and `*` were correct | The whole matrix was mirrored along its anti-diagonal: the header was connected in reverse order (pin 1 on D10, pin 8 on D3) |
| 3 | Arrays changed to the ones in section 3 | Every key reports itself |

The mirror signature to remember: if the four keys on the top-right to bottom-left diagonal (`A`, `6`, `8`, `*`) are correct and every other key lands at its mirror position, the keypad header is reversed.

## 5. Diagnosing a keypad you don't know

1. In `keypad_test_v3.ino`, set `#define RAW_SCAN 1` and upload.
2. Open the Serial Monitor at 115200 baud and press one key at a time. It prints which two Mega pins got connected, such as `D10 <-> D6`.
3. Expected pairs: key `1` joins R1 and C1, key `2` joins R1 and C2, key `5` joins R2 and C2, and so on.
4. The sketch also lists which of D3 to D10 have been seen so far. A pin still shown as "never seen" after pressing every key has a loose or broken wire.
5. Edit `rowPins` and `colPins` to match the pairs found, then switch `RAW_SCAN` back to `0`.

| Symptom | Likely cause |
|---|---|
| Whole rows of keys do nothing | Loose jumper on that row or column wire |
| Every key reports a different key | Rows and columns swapped, or order reversed |
| `A`, `6`, `8`, `*` right, the rest mirrored | Header connected in reverse order |
| `1 2 3 A` and `7 8 9 C` swapped with each other | Two row wires exchanged |
| Several keys per press | Two wires touching or one on the wrong pin |

## 6. Pin conflicts with the robot wiring

D3 to D10 is fine on the bench, but the robot pin map already uses them:

- **D3:** rear-left encoder channel A (an interrupt pin)
- **D4 and D9:** encoder channel B lines
- **D5 to D8:** the two BTS7960 drivers' PWM pins

Before merging, move the keypad to **D42 to D49** (a block this setup does not use), or move the robot's drivers and encoders. The Mega is short of interrupt and PWM pins, and D3 to D10 are the ones this block would use up.

## 7. Notes

- Software-I2C OLED redraws block the Mega for tens of milliseconds, so a very quick key tap during a redraw can be missed. Normal presses are fine.
- Keep the keypad ribbon away from motor wires on the robot.
