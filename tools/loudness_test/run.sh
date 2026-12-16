#!/bin/sh
# Builds the live loudness.c for both platforms and checks it against the double-precision shelf model.
set -e
here=$(cd "$(dirname "$0")" && pwd)
fw="$here/../../firmware/DSPi"
out="${TMPDIR:-/tmp}/loudness_test.$$"
mkdir -p "$out"
CC=${CC:-cc}
rc=0
for plat in 1 0; do
    f="-std=gnu11 -O2 -ffp-contract=off -DPICO_RP2350=$plat -DDSP_TIME_CRITICAL= -I$here/stub -I$fw"
    $CC $f -w -c "$fw/loudness.c" -o "$out/new.o"
    $CC $f -Wall -c "$here/harness.c" -o "$out/harness.o"
    $CC "$out/harness.o" "$out/new.o" -lm -o "$out/harness"
    echo "== PICO_RP2350=$plat"
    "$out/harness" || rc=1
done
rm -rf "$out"
exit $rc
