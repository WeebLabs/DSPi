#!/bin/bash
# Target builds under QEMU against the host decoder, byte for byte. The Cortex-M33 assembly path
# (aptx_dec_m33.S) runs every vector whole, the drop-and-relock cases of run.sh, a drop in every vector
# and 3,000 fuzz streams; the C path on the M33 (mps2-an505) and M0+ (mps2-an385) runs a 3,000-block cut.
#
#   tools/aptx_test/m33_check.sh [vector dir, default build/v from run.sh] [workdir]

set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RADIO="$HERE/../../firmware/DSPi/radio"
V="${1:-$HERE/build/v}"
WORK="${2:-$HERE/build/qemu}"
mkdir -p "$WORK"
cd "$WORK"

for t in arm-none-eabi-gcc qemu-system-arm; do
    if ! command -v "$t" >/dev/null; then echo "== m33_check skipped: $t not installed"; exit 0; fi
done
CUT=()
for n in music_48000 sweep_44100 full_48000 clicks_44100; do
    for c in aptx aptx_hd; do
        [ -f "$V/$n.$c" ] || { echo "FAIL m33_check: $V/$n.$c missing (run tools/aptx_test/run.sh first)"; exit 1; }
        CUT+=("$V/$n.$c")
    done
done
ALL=("$V"/*_44100.aptx "$V"/*_44100.aptx_hd "$V"/*_48000.aptx "$V"/*_48000.aptx_hd)

cc -std=c11 -O2 -Wall -Wextra -Werror -I"$RADIO" -o gen "$HERE/qemu/gen.c" "$HERE/qemu/stream.c" "$RADIO/aptx_dec.c"
./gen in.bin "${CUT[@]}"
./gen -d in.bin exp.bin
./gen -full in_full.bin "${ALL[@]}"
./gen -d in_full.bin exp_full.bin

status=0
for target in "m33asm cortex-m33 mps2-an505 in_full.bin" "m33 cortex-m33 mps2-an505 in.bin -DAPTX_C_ONLY=1" \
              "m0 cortex-m0plus mps2-an385 in.bin"; do
    read -r tag cpu machine input defs <<<"$target"
    ld="$HERE/qemu/${tag#m33asm}.ld"; [ "$tag" = m33asm ] && ld="$HERE/qemu/m33.ld"
    asm=(); [ "$tag" = m33asm ] && asm=("$RADIO/aptx_dec_m33.S")
    arm-none-eabi-gcc -mcpu="$cpu" -mthumb -O2 -ffunction-sections -Wall -Werror -I"$RADIO" ${defs:-} \
        "-DIN_FILE=\"$input\"" -nostartfiles -T "$ld" -o "$tag.elf" "$HERE/qemu/main.c" "$HERE/qemu/stream.c" \
        "$RADIO/aptx_dec.c" ${asm[@]+"${asm[@]}"} -specs=nano.specs -lc -lgcc
    rm -f out.bin
    qemu-system-arm -M "$machine" -nographic -semihosting -kernel "$tag.elf" -monitor none -serial none || true
    exp="exp.bin"; [ "$input" = in_full.bin ] && exp="exp_full.bin"
    what="C"; [ "$tag" = m33asm ] && what="assembly"
    if cmp -s "$exp" out.bin; then
        echo "m33_check: $cpu $what output identical to the host on $input ($(wc -c < out.bin | tr -d ' ') bytes)"
    else
        echo "FAIL m33_check: $cpu $what output differs from the host on $input"
        status=1
    fi
done
exit $status
