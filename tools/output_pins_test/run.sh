#!/bin/bash
# Host test of output pin moves: the real process_pin_changes() over fake pads, once per platform.
# Usage: run.sh [workdir]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/../../firmware/DSPi"
WORK="${1:-$HERE/build}"
mkdir -p "$WORK"
fn() { awk -v s="$1" 'index($0, s) == 1 && !/;$/ {on = 1} on {print} on && /^}/ {exit}' "$FW/main.c"; }
{
    grep "^#define SLOT_NOT_SET_UP" "$FW/main.c"
    fn "static int live_slot_data_pin("
    fn "static bool slot_data_pin_moves("
    fn "static void release_slot_gpio("
    fn "static void release_pwm_slot_gpio("
    fn "static bool pwm_slot_pins_moved("
    fn "static bool pwm_target_valid("
    fn "static void process_pin_changes("
} > "$WORK/pin_moves.inc"
status=0
for plat in 1 0; do
    cc -std=gnu11 -Wall -Wextra -Werror -Wno-unused-function -g -O1 -fsanitize=address,undefined \
       -fno-sanitize-recover=all -DPICO_RP2350=$plat -I"$WORK" -o "$WORK/output_pins_$plat" "$HERE/output_pins_test.c"
    "$WORK/output_pins_$plat" || status=1
done
exit $status
