# CLAUDE.md

A small ESP32 robot with two driven wheels that is being adapted to climb a vertical
steel surface (a fridge) using magnets. It drives well on the floor.

## Layout

| Path | What it is |
|---|---|
| `simplerpmcorrection.ino` | The whole firmware: motor control, encoders, Wi-Fi AP and web page |
| `DEBUGGING.md` | Hardware details and the 2 December 2026 tuning session (floor driving) |
| `hardware/chassis.py` | Source of the acrylic chassis plate |
| `hardware/hand_template.py` | A4 template for hand cutting, built from `chassis.py` |
| `hardware/chassis-*`, `hardware/hand-template*` | Generated. Don't edit them by hand |

`DEBUGGING.md` predates the wall design: its "Repository status" section is out of
date, and it describes a swivel caster that the new chassis replaces.

## Hardware

ESP32 DevKit (30-pin, counted in a photo) on an expansion shield, L298N driver, XL4015 step-down converter, 2 x TT gear motors (1:48),
65 mm wheels, 2 x LM393 slot sensors with 20-slot disks.

| Function | GPIO |
|---|---|
| Left motor ENA / IN1 / IN2 | 14 / 27 / 26 |
| Right motor ENB / IN3 / IN4 | 25 / 33 / 32 |
| Left / right encoder | 19 / 18 |

- Encoder pins must be below GPIO 32: the interrupt handler reads `GPIO_IN_REG`.
- Don't use GPIO 13 without checking its wiring: no signal ever arrived there.

## Firmware

- Keep PWM at 1 kHz. At 20 kHz the motors did not start below about PWM 170.
- Sync is a PID on the difference in pulse counts (distance), not on RPM. RPM is
  for display only.
- Encoders can't sense direction. Pulses are signed by the direction the wheel is
  known to be turning, so keep the brake-before-reversing logic.
- The code supports Arduino-ESP32 core 2 and 3+ (`ESP_ARDUINO_VERSION_MAJOR`).
- Web page: connect to Wi-Fi `SpeedSync`, open `http://192.168.4.1`.

### Build and flash

There are no automated tests. `arduino-cli` is installed but had no ESP32 core on
23 December 2026. It also needs the sketch folder to be named like the `.ino`
file, which `esp-project-board` is not.

Serial log is 115200 baud. Tools that toggle DTR/RTS (`cat`, `stty`,
`arduino-cli monitor`) can hold the board in reset; use pyserial with both off.

## Chassis

```sh
cd hardware
python3 chassis.py   # checks cut spacing, writes the two SVGs
rsvg-convert -d 150 -p 150 -b white chassis-layout.svg -o chassis-layout.png
rsvg-convert -f pdf chassis-cut.svg -o chassis-cut-1to1.pdf
```

The plate is being cut **by hand**. `python3 hand_template.py` writes `hand-template.svg`
from the same hole positions; convert it with
`rsvg-convert -f pdf hand-template.svg -o hand-template-A4.pdf`. `chassis-cut.*` is
the laser-cut alternative.

- Origin is the axle centre; +y is up the wall. Units are mm.
- Six bar magnets (about 30 x 10 x 3 mm, estimated from a photo) sit in acrylic
  holders (hand-cut version: a cover and two end blocks) on 10 mm spacers under the plate, with about a 2 mm gap.
  Screw heads under the holders must be countersunk flush.
- Only the wheels and the tail caster may touch the surface: magnets on the old
  legs caused too much drag.
- Module, shield and battery sizes are assumed, not measured. The shield has no
  mounting holes in the plate yet. The plate has not been cut or test-fitted.
- The script checks cuts against each other and the edge, not component
  footprints against each other. Look at the PNG after any change.
- Weight is the main limit. TT motors give at most about 500 g of push together
  (from typical ratings), and the estimate for
  the robot is about 500 g with three magnets, 550 g with six.

## Git

`origin` is `FaizAkab/simplerpmcorrection`; `aldidas` has had no write access to it.
Push to the `fork` remote and open a pull request.
