#!/bin/bash
# The Cortex-M33 kernels (sbc_dec_m33.S, SBC_ASM33: unpack and synthesis) against the host C path
# (SBC_WIDE), byte for byte: every configuration and fuzz frames, decoded on the host and under QEMU (mps2-an505).
#
#   tools/sbc_test/m33_check.sh [workdir]

set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RADIO="$HERE/../../firmware/DSPi/radio"
WORK="${1:-$HERE/build/m33}"
mkdir -p "$WORK"
cd "$WORK"

for t in arm-none-eabi-gcc qemu-system-arm; do
    if ! command -v "$t" >/dev/null; then echo "== m33_check skipped: $t not installed"; exit 0; fi
done

cc -std=c11 -O2 -Wall -Wextra -Werror -DSBC_WIDE=1 -I"$RADIO" -I"$HERE" -o gen "$HERE/m0/gen.c" "$HERE/m0/stream.c" \
   "$HERE/sbc_ref.c" "$RADIO/sbc_dec.c" -lm
./gen "${FUZZ:-6000}" | tee gen.log
# Each case the unpack kernel treats apart must occur: no count may be 0.
if ! grep -q '^coverage:' gen.log || grep '^coverage:' gen.log | grep -qE ' 0(,|$)'; then
    echo "FAIL m33_check: the records miss a case: $(grep '^coverage:' gen.log)"
    exit 1
fi
arm-none-eabi-gcc -mcpu=cortex-m33 -mthumb -mfloat-abi=soft -O2 -ffunction-sections -Wall -Werror -DSBC_WIDE=1 \
    -I"$RADIO" -nostartfiles -T "$HERE/m33/m33.ld" -o m33.elf "$HERE/m0/main.c" "$HERE/m0/stream.c" \
    "$RADIO/sbc_dec.c" "$RADIO/sbc_dec_m33.S" -specs=nano.specs -lc -lgcc
for k in sbc_synth8_m33 sbc_unpack8_m33; do
    if ! arm-none-eabi-nm m33.elf | grep -q " $k\$"; then
        echo "FAIL m33_check: the M33 build did not link $k"
        exit 1
    fi
done
rm -f out.bin
qemu-system-arm -M mps2-an505 -nographic -semihosting -kernel m33.elf -monitor none -serial none || true
if cmp exp.bin out.bin; then
    echo "m33_check: M33 kernels identical to the C path ($(wc -c < out.bin | tr -d ' ') bytes)"
else
    echo "FAIL m33_check: M33 output differs from the C path"
    exit 1
fi
