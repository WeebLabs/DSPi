#!/bin/sh
# Builds the S/PDIF ring tests with the host compiler and runs them.
set -e
here="$(cd "$(dirname "$0")" && pwd)"
lib="$here/../../firmware/pico-extras/src/rp2_common/pico_audio_spdif_multi"
out="${TMPDIR:-/tmp}/spdif_ring_stamp_test"
cc -std=c11 -O2 -Wall -Wextra -Werror -I"$lib/include" "$here/spdif_ring_stamp_test.c" -o "$out"
"$out"
# The library itself, on a stand-in for the SDK.
for rp2350 in 1 0; do
    cc -std=gnu11 -O2 -Wall -Wextra -Werror -Wno-unused-function -Wno-pointer-to-int-cast -DPICO_RP2350=$rp2350 \
       -I"$here/stubs" -I"$lib/include" -I"$lib" "$here/spdif_no_pin_test.c" -o "$out.pin"
    "$out.pin"
done
