#!/bin/bash
# Host checks for channel links: table rules, gain/mute/delay follow, match, and the Control Surfaces
# fan-out moving a link once.  Built once per platform channel count.  Usage: run.sh [workdir]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/../../firmware/DSPi"
WORK="${1:-$HERE/build}"
mkdir -p "$WORK"

# The real code, cut out of the firmware sources so the test runs exactly what ships.
cut_range() { awk -v a="$1" -v b="$2" 'index($0, a) == 1 {on = 1} on && index($0, b) == 1 {done = 1; exit} on {print}
                                       END {if (!done) {print "missing: " a > "/dev/stderr"; exit 1}}' "$3"; }
cut_range "uint16_t links_follow" "//eof" <(cat "$FW/channel_links_apply.c"; echo "//eof") > "$WORK/apply_body.inc"
{ grep '^#define LINK_' "$FW/channel_links_apply.c"; cat "$WORK/apply_body.inc"; } > "$WORK/apply.inc"
C="$FW/control_surfaces.c"
{
    cut_range "// One in-flight multi-channel operation" "_Static_assert(NUM_CHANNELS" "$C"
    cut_range "bool cs_unit_is_log(" "// Step size in natural" "$C"
    cut_range "static float cs_step_size(" "// The binding's effective span" "$C"
    echo "static int cs_enum_step(const CsBinding *b, const CsOpState *op, int dir);"
    cut_range "static bool cs_binding_multi(" "// The lowest listed" "$C"
    cut_range "// The lowest listed member of each link" "// Combined indicator condition" "$C"
    cut_range "// Pot ADJUST on several channels" "// IND_LEVEL over several" "$C"
    cut_range "// dir/steps for STEP/INC/DEC" "// Retry/pump view" "$C"
} > "$WORK/cs.inc"
cut_range "uint16_t cs_noun_link_mates(" "// One channel (+ band" "$FW/control_surfaces_nouns.c" > "$WORK/mates.inc"

status=0
for plat in 1 0; do
    cc -std=gnu11 -Wall -Wextra -Werror -Wno-unused-function -g -O1 -fsanitize=address,undefined \
        -fno-sanitize-recover=all -DPICO_RP2350="$plat" -DDSPI_RADIO=1 \
        -I"$WORK" -I"$HERE/../radio_test/disp_stubs" -I"$FW" \
        -o "$WORK/links_test_$plat" "$HERE/links_test.c" "$FW/channel_links.c"
    "$WORK/links_test_$plat" || status=1
done
exit $status
