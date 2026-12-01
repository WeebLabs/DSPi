#!/bin/bash
# The stream layer's fast paths against frozen copies of the code they replaced.
# Needs the vectors tools/ac3_test/run.sh and tools/dts_test/run.sh leave.
#   tools/spdif_rx_test/run.sh <ac3 workdir> <dts workdir> [workdir]

set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/../../firmware/DSPi"
AC3W="$1"; DTSW="$2"
WORK="${3:-$HERE/build}"
mkdir -p "$WORK"

SRC=("$FW"/codec_stream.c "$FW"/ac3/parse.c "$FW"/ac3/bitstream.c "$FW"/ac3/bit_allocate.c
     "$FW"/ac3/downmix.c "$FW"/ac3/imdct.c "$FW"/ac3/crc.c "$FW"/ac3/ac3_decoder.c
     "$FW"/dts/parse.c "$FW"/dts/bitstream.c "$FW"/dts/qmf.c "$FW"/dts/dts_decoder.c)
build() { cc -O2 -ffp-contract=off -Wall -Wno-unused-function -I"$FW" -I"$FW/ac3" \
             -o "$WORK/$1" "$HERE/$1.c" "${SRC[@]}" -lm; }

status=0
echo "== drain"
build drain_test
"$WORK/drain_test" 2000000 1 || status=1
echo "== service early exit"
build due_test
"$WORK/due_test" "$AC3W" "$DTSW" 6 7 || status=1
echo "== receive loop"
build rx_test
"$WORK/rx_test" "$AC3W" "$DTSW" 9 11 || status=1
exit $status
