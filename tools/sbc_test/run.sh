#!/bin/bash
# Host tests of the SBC decoder (firmware/DSPi/radio/sbc_dec.c): the reference matrix under
# ASan and UBSan, then a cross-check against ffmpeg's own SBC encoder and decoder if installed.
#
#   tools/sbc_test/run.sh [workdir]

set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RADIO="$HERE/../../firmware/DSPi/radio"
WORK="${1:-$HERE/build}"
mkdir -p "$WORK"

echo "== compile check: sbc_dec.c, -std=c11 -pedantic-errors"
cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 -c "$RADIO/sbc_dec.c" -o "$WORK/sbc_dec.o"
echo "ok"

cc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all \
   -DSBC_DEC_TEST_HOOK -I"$RADIO" -o "$WORK/sbc_test" "$HERE/sbc_test.c" "$HERE/sbc_ref.c" "$RADIO/sbc_dec.c" -lm
status=0
echo "== sbc_test (every configuration against the reference; fuzz: 20000 frames)"
"$WORK/sbc_test" 20000 | tee "$WORK/narrow.log" || status=1

# The RP2350 build (SBC_WIDE: 64-bit products) must give the same output, bit for bit.
cc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -DSBC_WIDE=1 \
   -DSBC_DEC_TEST_HOOK -I"$RADIO" -o "$WORK/sbc_test_wide" "$HERE/sbc_test.c" "$HERE/sbc_ref.c" "$RADIO/sbc_dec.c" -lm
echo "== sbc_test, SBC_WIDE build: same matrix digest"
"$WORK/sbc_test_wide" --digest | tee "$WORK/wide.log" || status=1
n="$(grep -o 'digest 0x[0-9A-F]*' "$WORK/narrow.log")"
w="$(grep -o 'digest 0x[0-9A-F]*' "$WORK/wide.log")"
if [ -n "$n" ] && [ "$n" = "$w" ]; then echo "SBC_WIDE: identical ($n)"; else echo "FAIL SBC_WIDE: $w against $n"; status=1; fi

echo "== Thumb-1 decoder under QEMU"
"$HERE/m0_check.sh" "$WORK/m0" || status=1
echo "== Cortex-M33 kernels under QEMU"
"$HERE/m33_check.sh" "$WORK/m33" || status=1

FF="$(command -v ffmpeg || true)"
if [ -z "$FF" ]; then
    echo "== ffmpeg cross-check skipped: ffmpeg not installed"
    exit $status
fi
echo "== ffmpeg cross-check ($FF)"
# Two seconds of a stereo chirp plus quiet noise; ffmpeg picks bitpool from the bit rate and
# 4 subbands when the latency limit is under 5 ms.
SIG="0.6*sin(2*PI*(40*t+(20000-40)/4*t*t))+0.02*(random(0)-0.5)"
for spec in "44100 2 328k 0.013" "48000 2 345k 0.013" "44100 2 229k 0.013" "44100 1 120k 0.013" \
            "44100 2 200k 0.004" "48000 1 90k 0.004" "32000 2 160k 0.013" "16000 1 48k 0.013"; do
    read -r rate chs br delay <<<"$spec"
    tag="ff_${rate}_${chs}_${br}_${delay}"
    if [ "$chs" = 2 ]; then src="aevalsrc=$SIG|0.5*sin(2*PI*997*t):s=$rate:d=2"; else src="aevalsrc=$SIG:s=$rate:d=2"; fi
    "$FF" -v error -y -f lavfi -i "$src" -f s16le -ac "$chs" "$WORK/$tag.in.s16"
    "$FF" -v error -y -f s16le -ar "$rate" -ac "$chs" -i "$WORK/$tag.in.s16" -c:a sbc -b:a "$br" \
          -sbc_delay "$delay" -f sbc "$WORK/$tag.sbc"
    "$FF" -v error -y -f sbc -i "$WORK/$tag.sbc" -f s16le "$WORK/$tag.dec.s16"
    "$WORK/sbc_test" --ffmpeg "$WORK/$tag.sbc" "$WORK/$tag.dec.s16" "$WORK/$tag.in.s16" "$chs" || status=1
done
exit $status
