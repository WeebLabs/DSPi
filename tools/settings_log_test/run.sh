#!/bin/bash
# Host tests of the settings storage against a simulated flash with power cuts: the log, the record
# table with the upgrade from older firmware, the rules for when to save, and the presets.  Usage: run.sh [workdir]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/../../firmware/DSPi"
WORK="${1:-$HERE/build}"
mkdir -p "$WORK"
source "$HERE/cut_limiter.sh"
cut_limiter "$FW" "$WORK/limiter.inc"
cut_upmix_v1 "$FW" "$WORK/upmix_v1.inc"
CFLAGS=(-std=gnu11 -Wall -Wextra -Werror -g -O2 -fsanitize=address,undefined -fno-sanitize-recover=all
        -I"$WORK" -I"$HERE" -I"$HERE/stubs" -I"$HERE/../radio_test/disp_stubs" -I"$FW" -I"$FW/vendor")
LOG=("$FW/settings_log.c" "$FW/flash_records.c" "$FW/crc32.c")
one() {   # name, platform, sources
    local out="$WORK/$1_$2" ok=0   # logged first: parallel output would mix
    cc "${CFLAGS[@]}" -DPICO_RP2350="$2" -DDSPI_RADIO=1 -o "$out" "$HERE/$1.c" "${@:3}" > "$out.log" 2>&1 && "$out" >> "$out.log" 2>&1 || ok=1
    cat "$out.log"
    return $ok
}
pids=()
for plat in 1 0; do
    one settings_log_test "$plat" "${LOG[@]}" & pids+=($!)
    one settings_records_test "$plat" "${LOG[@]}" "$FW/wiring_record.c" "$FW/ac3_config.c" "$FW/save_policy.c" & pids+=($!)
    one save_policy_test "$plat" "${LOG[@]}" "$FW/wiring_record.c" "$FW/ac3_config.c" \
        "$FW/settings_records.c" "$FW/settings_import.c" & pids+=($!)
    one preset_store_test "$plat" "${LOG[@]}" "$FW/wiring_record.c" "$FW/ac3_config.c" "$FW/settings_records.c" \
        "$FW/settings_import.c" "$FW/sound_records.c" "$FW/bulk_params.c" "$FW/channel_links.c" & pids+=($!)
done
status=0
python3 "$HERE/check_controls.py" "$FW" || status=1
for p in "${pids[@]}"; do wait "$p" || status=1; done
exit $status
