#!/bin/bash
# The Thumb-1 decoder (sbc_dec_m0.S, SBC_ASM) against the C path, byte for byte: every
# configuration and fuzz frames, decoded on the host and under QEMU (mps2-an385).
#
#   tools/sbc_test/m0_check.sh [workdir]

set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RADIO="$HERE/../../firmware/DSPi/radio"
WORK="${1:-$HERE/build/m0}"
mkdir -p "$WORK"
cd "$WORK"

for t in arm-none-eabi-gcc qemu-system-arm; do
    if ! command -v "$t" >/dev/null; then echo "== m0_check skipped: $t not installed"; exit 0; fi
done

cc -std=c11 -O2 -Wall -Wextra -Werror -I"$RADIO" -I"$HERE" -o gen "$HERE/m0/gen.c" "$HERE/m0/stream.c" \
   "$HERE/sbc_ref.c" "$RADIO/sbc_dec.c" -lm
./gen "${FUZZ:-6000}"
arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb -O2 -ffunction-sections -Wall -Werror -I"$RADIO" -nostartfiles \
    -T "$HERE/m0/m0.ld" -o m0.elf "$HERE/m0/main.c" "$HERE/m0/stream.c" "$RADIO/sbc_dec.c" "$RADIO/sbc_dec_m0.S" \
    -specs=nano.specs -lc -lgcc
rm -f out.bin
qemu-system-arm -M mps2-an385 -nographic -semihosting -kernel m0.elf -monitor none -serial none || true
if cmp exp.bin out.bin; then
    echo "m0_check: Thumb-1 path identical to the C path ($(wc -c < out.bin | tr -d ' ') bytes)"
else
    echo "FAIL m0_check: Thumb-1 output differs from the C path"
    exit 1
fi
