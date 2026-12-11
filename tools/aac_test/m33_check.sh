#!/bin/bash
# The Cortex-M33 kernels (aac_dec_m33.S, AAC_ASM33) against the host C path, byte for byte: every frame's
# result and PCM, for host vectors that cover every window sequence, shape and tool, and fuzz frames.
#
#   tools/aac_test/m33_check.sh [vector dir, default build/v from run.sh] [workdir]

set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RADIO="$HERE/../../firmware/DSPi/radio"
V="${1:-$HERE/build/v}"
WORK="${2:-$HERE/build/m33}"
mkdir -p "$WORK"
cd "$WORK"

for t in arm-none-eabi-gcc qemu-system-arm; do
    if ! command -v "$t" >/dev/null; then echo "== m33_check skipped: $t not installed"; exit 0; fi
done
VECS=("$V/s44_st.aac" "$HERE/vectors/bench_a44_st_256cvbr.aac" "$HERE/vectors/bench_a44_st_256cbr.aac" "$V/s48_st.aac"
      "$V/s44_mono.aac" "$V/s48_mono.aac" "$V/a48_mono_vbr.aac" "$V/f44_st_is.aac" "$V/f44_st_tns.aac")
for v in "${VECS[@]}"; do
    [ -f "$v" ] || { echo "FAIL m33_check: $v missing (run tools/aac_test/run.sh first)"; exit 1; }
done

cc -std=c11 -O2 -Wall -Wextra -Werror -ffp-contract=off -I"$RADIO" -o gen "$HERE/m33/gen.c" "$HERE/m33/stream.c" \
   "$RADIO/aac_dec.c" -lm
./gen in.bin "${FUZZ:-300}" "${VECS[@]}"
./gen -d in.bin exp.bin
arm-none-eabi-gcc -mcpu=cortex-m33 -mthumb -mfloat-abi=softfp -mfpu=fpv5-sp-d16 -O2 -ffp-contract=off -fno-math-errno \
    -ffunction-sections -Wall -Werror -I"$RADIO" -nostartfiles -T "$HERE/m33/m33.ld" -o m33.elf "$HERE/m33/main.c" \
    "$HERE/m33/stream.c" "$RADIO/aac_dec.c" "$RADIO/aac_dec_m33.S" -specs=nano.specs -lm -lc -lgcc
for k in aac_fft_first_m33 aac_fft_pass_m33 aac_fft_last_m33 aac_win2_m33 aac_band_m33 aac_tns_m33; do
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
