#!/bin/bash
# The aptX HD and aptX playouts' RAM pull and step (bt_aptx_m33.S) under QEMU against the C they stand in for: two playouts
# fed the same packets, losses and slips, compared after every step and pull.
#
#   tools/aptx_test/m33_play_check.sh [workdir]

set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RADIO="$HERE/../../firmware/DSPi/radio"
WORK="${1:-$HERE/build/qemu_play}"
mkdir -p "$WORK"
cd "$WORK"

for t in arm-none-eabi-gcc qemu-system-arm; do
    if ! command -v "$t" >/dev/null; then echo "== m33_play_check skipped: $t not installed"; exit 0; fi
done
cp "$HERE/vectors/bench_music48.aptx_hd" in.aptx_hd
cp "$HERE/vectors/bench_music48.aptx" in.aptx
ok=0
for hd in 1 0; do
    v=$([ $hd = 1 ] && echo in.aptx_hd || echo in.aptx)
    arm-none-eabi-gcc -mcpu=cortex-m33 -mthumb -mfloat-abi=softfp -mfpu=fpv5-sp-d16 -O2 -ffp-contract=off -ffunction-sections \
        -Wall -Werror -DDSPI_BT_AAC -DDSPI_BT_APTX -DAAC_NO_ASM -DAPTX_HD=$hd -I"$RADIO" "-DIN_FILE=\"$v\"" -nostartfiles \
        -T "$HERE/qemu/m33.ld" -o play$hd.elf "$HERE/qemu/play_main.c" "$RADIO/bt_play.c" "$RADIO/sbc_dec.c" "$RADIO/aac_dec.c" \
        "$RADIO/aac_latm.c" "$RADIO/aptx_dec.c" "$RADIO/aptx_dec_m33.S" "$RADIO/bt_aptx_m33.S" "$RADIO/sbc_dec_m33.S" \
        -specs=nano.specs -lc -lm -lgcc
    out="$(qemu-system-arm -M mps2-an505 -cpu cortex-m33 -nographic -semihosting -kernel play$hd.elf -monitor none -serial none 2>&1 || true)"
    echo "$out"
    grep -q '^m33_play_check: C and RAM copies identical' <<<"$out" && ok=$((ok + 1))
done
[ $ok = 2 ]
