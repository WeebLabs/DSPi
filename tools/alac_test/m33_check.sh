#!/bin/bash
# The Cortex-M33 order-4 predictor (alac_dec_m33.S) against the C pred4() in alac_dec.c, under QEMU (mps2-an505):
# both whole decoders on every packet of the run.sh vectors (run run.sh first) and mutations of them, then the
# kernel alone on seeded arrays at random call boundaries. MUSIC="F.bin ..." adds [u16 length][packet] blobs.
#
#   tools/alac_test/m33_check.sh [workdir]

set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RADIO="$HERE/../../firmware/DSPi/radio"
WORK="${1:-$HERE/build/m33}"
V="$HERE/build/v"
mkdir -p "$WORK"
cd "$WORK"

for t in arm-none-eabi-gcc qemu-system-arm python3; do
    if ! command -v "$t" >/dev/null; then echo "== m33_check skipped: $t not installed"; exit 0; fi
done
ls "$V"/*.caf >/dev/null 2>&1 || { echo "FAIL m33_check: no vectors in $V (run tools/alac_test/run.sh first)"; exit 1; }

python3 -I "$HERE/m33/pack.py" in.bin "$V"/*.caf ${MUSIC:-}
# The firmware's flags for alac_dec.c; 4,096 frames so FFmpeg's packets decode too (the kernel does not see it).
CF=(-mcpu=cortex-m33 -mthumb -march=armv8-m.main+fp+dsp -mfloat-abi=softfp -O2 -std=gnu11 -ffunction-sections
    -Wall -Werror -DALAC_MAX_FRAMES=4096u -I"$RADIO")
REN=(-Dalac_dec_init=c_alac_dec_init -Dalac_dec_begin=c_alac_dec_begin -Dalac_dec_step=c_alac_dec_step
     -Dalac_dec_output=c_alac_dec_output -Dalac_config_ok=c_alac_config_ok)
arm-none-eabi-gcc "${CF[@]}" "${REN[@]}" -c "$HERE/m33/cref.c" -o cref.o
arm-none-eabi-gcc "${CF[@]}" -c "$RADIO/alac_dec.c" -o alac_dec.o
if arm-none-eabi-nm alac_dec.o | grep -q " pred4$"; then echo "FAIL m33_check: the M33 build compiles the C pred4"; exit 1; fi
arm-none-eabi-gcc "${CF[@]}" -DMUT_PER_PACKET="${MUT:-6}" -DKERNEL_ITERS="${ITERS:-200000}" -nostartfiles \
    -T "$HERE/../sbc_test/m33/m33.ld" -o m33.elf "$HERE/m33/main.c" "$HERE/m33/probe.S" alac_dec.o \
    "$RADIO/alac_dec_m33.S" cref.o -specs=nano.specs -lc -lgcc
arm-none-eabi-nm m33.elf | grep -q " alac_pred4_m33$" || { echo "FAIL m33_check: alac_pred4_m33 not linked"; exit 1; }
qemu-system-arm -M mps2-an505 -nographic -semihosting -icount shift=4 -kernel m33.elf -monitor none -serial none \
    2>&1 | tee out.txt || true
grep -q "^M33CHECK PASS" out.txt || { echo "FAIL m33_check"; exit 1; }
