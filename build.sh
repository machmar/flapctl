#!/bin/sh
# Build flapctl.elf/.hex with Microchip Studio's avr-gcc. ./build.sh flash  also programs via Atmel-ICE.
# EXTRA=-DNO_MOTOR ./build.sh flash  -> bench build that never enables the H-bridge.
set -e
cd "$(dirname "$0")"
STUDIO="/c/Program Files (x86)/Atmel/Studio/7.0"
BIN="$STUDIO/toolchain/avr8/avr8-gnu-toolchain/bin"
DFP="$STUDIO/packs/atmel/ATtiny_DFP/2.0.368"

"$BIN/avr-gcc" -mmcu=attiny814 -B "$DFP/gcc/dev/attiny814" -I "$DFP/include" \
    $EXTRA -DF_CPU=20000000UL -Os -g3 -std=gnu99 -Wall -Wextra -ffunction-sections -Wl,--gc-sections \
    -o flapctl.elf flapctl.c
"$BIN/avr-objcopy" -O ihex -R .eeprom flapctl.elf flapctl.hex
"$BIN/avr-size" flapctl.elf

if [ "$1" = flash ]; then
    "$STUDIO/atbackend/atprogram.exe" -t atmelice -i updi -d attiny814 program -c -fl -f flapctl.elf --verify
    # BODCFG = 0xE4: brown-out detector on at 4.3 V (atprogram's fuse write fails on this part)
    "$(cygpath "$APPDATA")/Python/Python313/Scripts/pymcuprog.exe" write -t atmelice -i updi -d attiny814 -m fuses -o 1 -l 0xE4 --verify
fi
