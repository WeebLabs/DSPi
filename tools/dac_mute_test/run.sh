#!/bin/bash
# Host test of the DAC hardware mute's ownership: the real dac_hw_mute.c against a model of the
# main loop.  Usage: run.sh [workdir]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/../../firmware/DSPi"
WORK="${1:-$HERE/build}"
mkdir -p "$WORK"
DEAD=(-ffunction-sections -Wl,--gc-sections)   # what the test never calls needs no stand-in
[ "$(uname)" = Darwin ] && DEAD=(-Wl,-dead_strip)
cc -std=gnu11 -Wall -Wextra -Werror -Wno-unused-function -Wno-unused-parameter -g -O1 "${DEAD[@]}" -DPICO_RP2350=1 \
   -I"$HERE/../output_block_test/stubs" -I"$HERE/../settings_log_test/stubs" -I"$HERE/../radio_test/disp_stubs" \
   -I"$FW" -I"$FW/vendor" -o "$WORK/dac_mute_test" "$HERE/dac_mute_test.c"
"$WORK/dac_mute_test"
