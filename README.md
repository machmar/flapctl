# flapctl: ATtiny814 exhaust-flap position controller

This firmware drives a VW 5Q0 253 691 exhaust flap through an LMD18200T H-bridge. An I2C host sets the target position and reads back position and motor current.

## Flap harness (J2)

| Pin | Wire | Function |
|---|---|---|
| 1 | yellow/grey | sensor +5 V |
| 2 | yellow/black | position signal → PA3 (pin 13) |
| 3 | brown | sensor GND |
| 4 | grey | motor − (LMD OUT2) |
| 5 | brown/green | motor + (LMD OUT1) |

Schematic: `hw/flapctl.kicad_sch`, PDF in `hw/flapctl-schematic.pdf`.

## ATtiny814 pins

| Pin | Use |
|---|---|
| PB1 | PWM → LMD18200 pin 5 (TCA0 WO1, 20 kHz) |
| PB2 | DIR → LMD18200 pin 3 |
| PB3 | BRAKE → LMD18200 pin 4 |
| PA1 / PA2 | I2C SDA / SCL (alternate TWI pins) |
| PA3 | flap position (AIN3, pin 13) |
| PA5 | current sense from LMD18200 pin 8, 2.7 k to GND (AIN5) |
| PA0 | UPDI |

## I2C

- **Address:** `0x28` (7-bit).
- **Writing:** write the register address, then the data bytes. The address auto-increments.
- **Reading:** set the address with a write, then do a repeated-start read.
- **16-bit values:** little-endian. A read returns a snapshot taken at the address phase, so its bytes always belong together. Writes take effect together at STOP.

| Addr | Name | R/W | Unit / meaning |
|---|---|---|---|
| 0x00 | status | R | bit0 calibrated, bit1 calibration failed, bit2 at target (±2 ‰), bit3 current limiting, bit4 holding, bit5 calibrating |
| 0x01 | cmd | W | `1` = recalibrate |
| 0x02 | target | RW | ‰ closed. `0` = open, motor off (the spring holds it). `1000` = closed, held 1 % short of the end stop. |
| 0x04 | position | R | ‰ closed, signed |
| 0x06 | current | R | mA, motor current sampled mid on-time |
| 0x08 | duty | R | −1000…1000, + = closing |
| 0x0A | raw | R | sensor ADC counts (0–1023) |
| 0x0C | raw_open | R | ADC counts at open, from calibration |
| 0x0E | raw_closed | R | ADC counts at closed, from calibration |
| 0x10 | kp | RW | default 160 |
| 0x12 | ki | RW | default 16 |
| 0x14 | kd | RW | default 800 |
| 0x16 | ilim | RW | mA, default 2500 |
| 0x21 | dmax | debugger | max PWM duty 0–1000, default 500 (50 %). Not I2C-writable. |

Example: `i2cset 0x28 0x02 500 w` sets the target to half closed.

From the PC over the Atmel-ICE: `py -3 flap.py [max_pwm_%]`, then type a target in % open, `m <max %>`, `c` to recalibrate, `q` to quit.

## Behaviour

**At power-up** (and on cmd 1) it calibrates in about 1 s:
1. Coast 300 ms and record the open position.
2. Drive at 60 % for 400 ms and record the closed position. If the flap didn't move, it retries with the direction reversed.
3. Coast.

Motor polarity therefore doesn't matter. If neither direction moves the flap, it sets "calibration failed" and keeps the motor off.

**In normal running:**
- **Control loop:** a 1 kHz PID on position. Derivative is taken on the measured velocity. The integral only accumulates within 10 % of the target, which stops windup during large moves.
- **Holding:** within 0.3 % and still, P and D switch off and a slow, leaking integrator holds it: the duty sinks to what the spring needs, or to 0 (motor shorted) where friction holds. It reacts only to drift beyond 0.4 %, and leaves hold after 1 % error for 20 ms (single sensor spikes are ignored). Typical hold current 0–100 mA.
- **Target 0:** drives toward open, then coasts once below 3 %. Fully open uses zero power.
- **Current limit:** the duty ceiling is pulled down while the current is over `ilim`.
- **Watchdog:** 128 ms. If the firmware stops, the chip resets and the bridge comes up coasting, so the flap springs open.

## Build, flash, debug

```sh
sh build.sh          # compile with Microchip Studio's avr-gcc
sh build.sh flash    # + program via Atmel-ICE (UPDI)
```
