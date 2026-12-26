# FlapCtl

A position controller for a VW exhaust flap (5Q0 253 691 H, used here as a sound valve).

The flap has a DC motor, a position sensor and a return spring. An ATtiny814 drives the motor through an LMD18200T H-bridge. You set a target position over I2C, or from a PC through the Atmel-ICE, and it reports position and motor current.

## Layout

| Folder | What's in it |
|---|---|
| `hardware/` | KiCad project: schematic (`flapctl.kicad_sch`, PDF in `flapctl-schematic.pdf`) |
| `software/firmware/` | ATtiny814 firmware (`flapctl.c`), pin-test firmware (`pintest.c`), `build.sh`, Microchip Studio project |
| `software/pc/` | PC tools over the Atmel-ICE: `flap.py` (the app), `flaplink.py` (library), `pins.py` (pin test) |

## Hardware

Power is 12 V on J1. The LMD18200 needs at least 12 V. The 5 V for the ATtiny and the flap sensor comes from a 78L05.

Flap connector (J2):

| Pin | Wire | Function |
|---|---|---|
| 1 | yellow/grey | sensor +5 V |
| 2 | yellow/black | position signal → ATtiny PA3 (pin 13) |
| 3 | brown | sensor GND |
| 4 | grey | motor − (LMD18200 OUT2) |
| 5 | brown/green | motor + (LMD18200 OUT1) |

ATtiny814:

| Pin | Use |
|---|---|
| PB1 | PWM → LMD18200 pin 5 (20 kHz) |
| PB2 | DIR → LMD18200 pin 3 |
| PB3 | BRAKE → LMD18200 pin 4 |
| PA1 / PA2 | I2C SDA / SCL (J3) |
| PA3 | flap position (ADC) |
| PA5 | motor current: LMD18200 pin 8 with 2.7 k to GND, about 1 V/A |
| PA0 | UPDI (J4, Atmel-ICE) |

Known board issues:
- **High PWM resets the board.** Above about 50 % duty, the motor's start-up current resets the ATtiny. The likely cause is the ground or supply layout. That's why the firmware caps the duty (`MAX_PWM`).
- **The bridge inputs float during reset and flashing.** The LMD18200's PWM and BRAKE inputs have no pull resistors, so the motor can twitch then. Fix: 10 k from LMD pin 5 to GND and 10 k from pin 4 to +5 V.
- **The I2C bus runs at 5 V,** using the ATtiny's weak internal pull-ups. Add 4.7 k pull-ups, and use a level shifter for a 3.3 V host.

## Use it from the PC

Power the board and plug in the Atmel-ICE. Then:

```powershell
cd software\pc
py -3 flap.py          # or: py -3 flap.py 40   to cap the PWM at 40 %
```

Type a command and press Enter:

| Type | Does |
|---|---|
| `0`–`100` | go to that % open (0 = closed, 100 = open) |
| `m 40` | max PWM 40 % |
| `c` | recalibrate |
| `q` | quit; the flap stays where it is |

It prints the target, position (raw and %), current (raw and mA) and PWM 10 times a second. `ok` means it's on target.

Needs Python 3 with `pymcuprog`: `py -3 -m pip install --user pymcuprog`.

## Use it over I2C

The address is `0x28` (7-bit). Write the register address, then the data. 16-bit values are little-endian. To read, write the register address, then read with a repeated start.

| Reg | Name | Access | Meaning |
|---|---|---|---|
| `0x00` | status | read | bit0 calibrated, bit1 calibration failed, bit2 at target, bit3 current limiting, bit4 holding, bit5 calibrating, bit6 sensor fault |
| `0x01` | cmd | write | `1` = recalibrate |
| `0x02` | target | read/write | ‰ **closed**: 0 = open, 1000 = closed |
| `0x04` | position | read | ‰ closed |
| `0x06` | current | read | motor current, mA |
| `0x08` | duty | read | PWM, −1000…1000 (+ = closing) |
| `0x0A` | raw | read | sensor ADC counts |
| `0x0C` / `0x0E` | raw_open / raw_closed | read | sensor counts at the end stops, from calibration |
| `0x10` / `0x12` / `0x14` | kp / ki / kd | read/write | gains, defaults 160 / 16 / 800 |
| `0x16` | ilim | read/write | current limit, mA (default 2500) |

For example, half open from a Linux host: `i2cset -y 1 0x28 0x02 500 w`.

The PWM cap can only be changed through the Atmel-ICE (`m` in flap.py), not over I2C.

## How it behaves

- **At power-up** it calibrates in about 1.5 s: it runs into both end stops, records them, then goes to `START_POS` (closed). If the flap doesn't move, it sets "calibration failed", turns the motor off, and tries again every 3 s.
- **Moving:** a 1 kHz PID loop. A full move takes about 0.1–0.3 s, with about 2 % overshoot. It always stops 1 % short of either end stop, so it never pushes against one.
- **Holding:** once it's on target and still, a slow integrator gives the spring only as much duty as it needs, or none where friction holds the flap. Hold current is typically 0–100 mA.
- **Interrupt driven:** the control loop runs in a 1 kHz timer interrupt, the ADC and I2C in their own interrupts, and the main loop only sleeps. The ADC has priority, so it never loses samples while the control step runs.
- **Watchdog:** 128 ms, locked so runaway code can't turn it off. Only a finished control step resets it. If the control loop stops for any reason, the chip resets, recalibrates and closes.
- **Fails closed:**
  - any reset (watchdog, brown-out, power) ends in a recalibration and then closed
  - a sensor fault (reading outside 40–980 for 20 ms, for example the position wire coming off) drives the flap closed open-loop at 25 % until the sensor reads normally again for 100 ms
- **Limits:** current limit (`ilim`) and the PWM cap.

## Settings

These are at the top of `software/firmware/flapctl.c`:

```c
#define I2C_ADDR     0x28   /* 7-bit I2C address */
#define MAX_PWM      50     /* % duty cap */
#define START_POS    100    /* % closed after power-up: 100 = closed, 0 = open */
```

## Build and flash

Needs Microchip Studio 7, which provides avr-gcc and atprogram, and an Atmel-ICE. Run this in Git Bash:

```sh
cd software/firmware
sh build.sh            # compile
sh build.sh flash      # compile and program over UPDI
```

Or open `software/firmware/flapctl.atsln` in Microchip Studio.

If flashing times out, the motor is probably working hard: close the flap with `0` in flap.py, then try again. The fuse step at the end, which turns on brown-out detection, sometimes fails with a "PDI timeout". It only needs to succeed once per chip.

Pin test: `SRC=pintest sh build.sh flash`, then `py -3 software/pc/pins.py brake=0 pwm=20 dir=1` sets the bridge pins directly. `brake=1 pwm=0` turns the bridge off.
