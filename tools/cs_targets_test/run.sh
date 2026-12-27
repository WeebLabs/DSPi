#!/bin/bash
# Host checks for Control Surfaces: channel selection (the upgrade of old tables, target and flag
# validation, page titles) and what aux outputs come back with.  Usage: run.sh [workdir]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/../../firmware/DSPi"
STORE="$HERE/../settings_log_test"   # simulated flash and device
WORK="${1:-$HERE/build}"
mkdir -p "$WORK"

# The real code, cut out of the firmware sources so the test runs exactly what ships.
fn() {
    awk -v start="$1" 'index($0, start) == 1 && !/;[^{]*$/ {on = 1; seen = 1} on {print} on && /^}/ {exit}
                       END {if (!seen) {print "missing: " start > "/dev/stderr"; exit 1}}' "$2"
}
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

C="$FW/control_surfaces.c"
{
    fn "static bool cs_aux_restores(" "$C"
    fn "void control_surfaces_aux_remember(" "$C"
    fn "static void cs_aux_initial_from(" "$C"
    fn "static void cs_aux_initial(" "$C"
    fn "static void cs_seed_runtime(" "$C"
    fn "static uint8_t cs_apply_binding_slot(" "$C"
    fn "static void cs_load_stored_slot(" "$C"
    awk '/^    CS_RL_STASH,/{on=1; print "enum {"} on{print} on && /^};/{exit}' "$C"
    awk '/^static struct \{$/{buf=$0; next} buf!=""{buf=buf "\n" $0} /^} s_rl;/{print buf; exit} /^}/{buf=""}' "$C"
    fn "static bool cs_reload_unit(" "$C"
} > "$WORK/aux_reload.inc"

source "$STORE/cut_limiter.sh"
cut_limiter "$FW" "$WORK/limiter.inc"

status=0
for plat in 1 0; do
    cc -std=gnu11 -Wall -Wextra -Werror -Wno-unused-function -g -O1 -fsanitize=address,undefined \
        -fno-sanitize-recover=all -DPICO_RP2350="$plat" -DDSPI_RADIO=1 \
        -I"$WORK" -I"$STORE" -I"$STORE/stubs" -I"$HERE/../radio_test/disp_stubs" -I"$FW" -I"$FW/vendor" \
        -o "$WORK/cs_targets_test_$plat" "$HERE/cs_targets_test.c" \
        "$FW/settings_log.c" "$FW/flash_records.c" "$FW/crc32.c" "$FW/wiring_record.c" "$FW/ac3_config.c" "$FW/save_policy.c"
    "$WORK/cs_targets_test_$plat" || status=1
    cc -std=gnu11 -Wall -Wextra -Werror -Wno-unused-function -g -O1 -fsanitize=address,undefined \
        -fno-sanitize-recover=all -DPICO_RP2350="$plat" -DDSPI_RADIO=1 \
        -I"$WORK" -I"$STORE" -I"$STORE/stubs" -I"$HERE/../radio_test/disp_stubs" -I"$FW" -I"$FW/vendor" \
        -o "$WORK/aux_reload_test_$plat" "$HERE/aux_reload_test.c"
    "$WORK/aux_reload_test_$plat" || status=1
done
exit $status
