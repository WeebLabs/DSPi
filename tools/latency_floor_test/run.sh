#!/bin/bash
# Host test of the AC-3 / DTS output latency floor (floor_test.c).
#   tools/latency_floor_test/run.sh [workdir]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/../../firmware/DSPi"
WORK="${1:-$HERE/build}"
# output_latency.c includes its headers by quote, so it is built from a copy
# next to the stubs rather than from the firmware directory.
mkdir -p "$WORK/ol"
cp "$FW/output_latency.c" "$FW/output_latency.h" "$WORK/ol/"
cp -R "$HERE/stubs/." "$WORK/ol/"
cc -O2 -ffp-contract=off -Wall -Wextra -Wno-unused-parameter -Wno-unused-function \
   -I"$WORK/ol" -I"$FW" -I"$FW/ac3" \
   -o "$WORK/floor_test" "$HERE/floor_test.c" "$WORK/ol/output_latency.c" "$FW/codec_stream.c" \
   "$FW"/ac3/parse.c "$FW"/ac3/bitstream.c "$FW"/ac3/bit_allocate.c "$FW"/ac3/downmix.c \
   "$FW"/ac3/imdct.c "$FW"/ac3/crc.c "$FW"/ac3/ac3_decoder.c \
   "$FW"/dts/parse.c "$FW"/dts/bitstream.c "$FW"/dts/qmf.c "$FW"/dts/dts_decoder.c -lm
"$WORK/floor_test"
