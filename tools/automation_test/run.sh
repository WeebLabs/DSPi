#!/bin/bash
# Host checks for automations: cs_automation.c against the real macro sequencer and noun table, with a
# stand-in for the live state.  Built once per platform.  Usage: run.sh [workdir]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/../../firmware/DSPi"
WORK="${1:-$HERE/build}"
mkdir -p "$WORK/pico"

# The real code, cut out of the firmware sources so the test runs exactly what ships.
cut_range() { awk -v a="$1" -v b="$2" 'index($0, a) == 1 {on = 1} on && index($0, b) == 1 {done = 1; exit} on {print}
                                       END {if (!done) {print "missing: " a > "/dev/stderr"; exit 1}}' "$3"; }
C="$FW/control_surfaces.c"
N="$FW/control_surfaces_nouns.c"
cut_range "bool cs_unit_is_log(" "// Step size in natural" "$C" > "$WORK/units.inc"
{
    cut_range "static uint8_t cs_validate_values(" "// True if another active binding" "$C"
    cut_range "static CsBinding cs_macro_step_view(" "// Worst validity across" "$C"
    cut_range "uint8_t cs_macro_running_index(" "uint8_t control_surfaces_apply_macro_header(" "$C"
} > "$WORK/macro.inc"
{
    cut_range "#define CS_PEQ_TYPE_COUNT" "// Filter recipe access" "$N"
    cut_range "// One channel (+ band" "//eof" <(cat "$N"; echo "//eof")
} > "$WORK/nouns.inc"
printf '#pragma once\n#include <stdint.h>\nuint64_t time_us_64(void);\n' > "$WORK/pico/time.h"
printf '#pragma once\n#include "pico/types.h"\ntypedef unsigned int uint;\n' > "$WORK/pico.h"

status=0
for plat in 1 0; do
    cc -std=gnu11 -Wall -Wextra -Werror -Wno-unused-function -g -O1 -fsanitize=address,undefined \
        -fno-sanitize-recover=all -DPICO_RP2350="$plat" -DDSPI_RADIO=1 \
        -I"$WORK" -I"$HERE/../radio_test/disp_stubs" -I"$FW" -I"$FW/vendor" \
        -o "$WORK/automation_test_$plat" "$HERE/automation_test.c"
    "$WORK/automation_test_$plat" || status=1
done
exit $status
