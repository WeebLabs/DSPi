#!/bin/bash
# Host checks for untyped Control Surfaces groups: the V30 group migration and the member resolver,
# built once with the RP2350 channel counts and once with the RP2040 ones.  Usage: run.sh [workdir]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/../../firmware/DSPi"
WORK="${1:-$HERE/build}"
mkdir -p "$WORK"

# The real functions, cut out of the firmware sources so the test runs exactly what ships.
fn() { awk -v start="$1" 'index($0, start) == 1 {on = 1} on {print} on && /^}/ {exit}' "$2"; }
{
    awk '/^\/\/ --- Control Surfaces group table format v1/{on=1} on{print} /_Static_assert\(sizeof\(CsGroupConfig_v1\)/{exit}' "$FW/flash_storage.c"
    fn "static void cs_groups_from_v1(" "$FW/flash_storage.c"
    fn "static void dir_copy_v29_layout(" "$FW/flash_storage.c"
    fn "uint8_t cs_noun_validate_target_ch(" "$FW/control_surfaces_nouns.c"
    fn "uint32_t cs_group_resolve(" "$FW/control_surfaces.c"
} > "$WORK/extract.inc"

status=0
for plat in 1 0; do
    cc -std=gnu11 -Wall -Wextra -Werror -g -O1 -fsanitize=address,undefined -fno-sanitize-recover=all \
        -DPICO_RP2350="$plat" -I"$WORK" -I"$HERE/../radio_test/disp_stubs" -I"$FW" \
        -o "$WORK/cs_group_test_$plat" "$HERE/cs_group_test.c"
    "$WORK/cs_group_test_$plat" || status=1
done
exit $status
