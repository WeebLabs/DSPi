#!/bin/bash
# Host test of the main output switch and slot count: the real command handlers and pin rules
# against a model of the main loop, once per platform.  Usage: run.sh [workdir]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/../../firmware/DSPi"
WORK="${1:-$HERE/build}"
mkdir -p "$WORK"
DEAD=(-ffunction-sections -Wl,--gc-sections)   # what the test never calls needs no stand-in
[ "$(uname)" = Darwin ] && DEAD=(-Wl,-dead_strip)
status=0
for plat in 1 0; do
    cc -std=gnu11 -Wall -Wextra -Werror -Wno-unused-function -Wno-unused-parameter -g -O1 "${DEAD[@]}" -DPICO_RP2350=$plat \
       -I"$HERE/stubs" -I"$HERE/../settings_log_test/stubs" -I"$HERE/../radio_test/disp_stubs" -I"$FW" -I"$FW/vendor" \
       -o "$WORK/output_block_$plat" "$HERE/output_block_test.c" "$FW/vendor/vc_pins.c" "$FW/pwm_slot_check.c"
    "$WORK/output_block_$plat" || status=1
done
exit $status
