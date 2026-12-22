#!/bin/bash
# Host checks for Control Surfaces channel selection: the directory migration to V31 and its write path,
# target and flag validation, and page titles, once per platform channel count.  Usage: run.sh [workdir]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/../../firmware/DSPi"
WORK="${1:-$HERE/build}"
mkdir -p "$WORK"

# The real code, cut out of the firmware sources so the test runs exactly what ships.
fn() {
    awk -v start="$1" 'index($0, start) == 1 && !/;[^{]*$/ {on = 1; seen = 1} on {print} on && /^}/ {exit}
                       END {if (!seen) {print "missing: " start > "/dev/stderr"; exit 1}}' "$2"
}
F="$FW/flash_storage.c"
{
    # Every directory type with its size and offset asserts.
    awk '/^\/\/ Device-global physical IO\/output configuration/{on=1} /^#define DIR_VERSION_CURRENT/{print; exit} on{print}' "$F"
    echo "static PresetDirectory dir_cache;"
    echo "static bool dir_cache_valid, dir_fresh, dir_flush_deferred;"
    grep '^#define DIR_VERSION_CURRENT' "$F"
    echo '#include "stubs.inc"'
    fn "static uint32_t crc32(" "$F"
    for f in input_blocks_encode input_blocks_count input_blocks_from_legacy; do fn "static uint8_t $f(" "$F"; done
    fn "static void dir_upgrade_input_blocks(" "$F"
    for f in config ir macros display; do fn "static void dir_sanitize_cs_$f(" "$F"; done
    fn "static void dir_drop_removed_output(" "$F"
    fn "const CsAutoConfig *preset_stored_cs_auto(" "$F"
    fn "static int dir_flush_with(" "$F"
    fn "static int dir_flush(" "$F"
    fn "static void dir_set_active(" "$F"
    fn "static int dir_flush_migrated(" "$F"
    fn "static uint16_t cs_targets_from_v1(" "$F"
    fn "static uint8_t cs_flags_from_v1(" "$F"
    for f in binding_from_v2 config_from_v2 config_from_v1 ir_from_v1 macros_from_v1 display_from_v1; do
        fn "static void cs_$f(" "$F"
    done
    fn "static void dir_copy_v29_layout(" "$F"
    fn "static bool dir_load_cache(" "$F"
} > "$WORK/flash.inc"
{
    fn "uint8_t cs_noun_validate_target_ch(" "$FW/control_surfaces_nouns.c"
    fn "uint8_t cs_noun_validate_targets(" "$FW/control_surfaces_nouns.c"
    fn "static uint8_t cs_validate_multi_flags(" "$FW/control_surfaces.c"
} > "$WORK/validate.inc"
D="$FW/control_surfaces_display.c"
{
    awk '/^static const char \*const s_noun_label\[/{on=1} on{print} on && /^};/{exit}' "$D"
    fn "const char *cs_display_noun_label(" "$D"
    fn "static bool disp_own_title(" "$D"
    fn "static bool disp_channel_text(" "$D"
    fn "static void disp_format_label(" "$D"
} > "$WORK/label.inc"
# Kind, target kind and channel count of every noun, as the firmware's descriptor table states them.
awk '/^const CsNounDesc cs_noun_table\[/{on=1; next} on && /^};/{exit} on{sub(/\/\/.*/, ""); printf "%s ", $0}' \
    "$FW/control_surfaces_nouns.c" | tr -s ' ' '\n' | awk '
    /^\[CS_NOUN_/ {noun = $0} /^CS_KIND_/ {kind = $0} want {print noun " = { .kind = " kind " .target_kind = " tk " .target_count = " $0 " },"; want = 0}
    /^CS_TARGET_/ {tk = $0; want = 1}' > "$WORK/nouns.inc"

status=0
for plat in 1 0; do
    cc -std=gnu11 -Wall -Wextra -Werror -Wno-unused-function -g -O1 -fsanitize=address,undefined \
        -fno-sanitize-recover=all -DPICO_RP2350="$plat" -DDSPI_RADIO=1 \
        -I"$WORK" -I"$HERE" -I"$HERE/../radio_test/disp_stubs" -I"$FW" \
        -o "$WORK/cs_targets_test_$plat" "$HERE/cs_targets_test.c"
    "$WORK/cs_targets_test_$plat" || status=1
done
exit $status
