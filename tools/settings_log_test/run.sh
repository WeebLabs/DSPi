#!/bin/bash
# Host tests of the settings storage against a simulated flash with power cuts: the log, then the
# record table and the upgrade from older firmware.  Usage: run.sh [workdir]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/../../firmware/DSPi"
WORK="${1:-$HERE/build}"
mkdir -p "$WORK"
CFLAGS=(-std=gnu11 -Wall -Wextra -Werror -g -O2 -fsanitize=address,undefined -fno-sanitize-recover=all
        -I"$HERE" -I"$HERE/stubs" -I"$HERE/../radio_test/disp_stubs" -I"$FW" -I"$FW/vendor")
one() {   # name, platform, sources
    local out="$WORK/$1_$2"
    cc "${CFLAGS[@]}" -DPICO_RP2350="$2" -DDSPI_RADIO=1 -o "$out" "$HERE/$1.c" "${@:3}" && "$out"
}
pids=()
for plat in 1 0; do
    one settings_log_test "$plat" "$FW/settings_log.c" "$FW/crc32.c" & pids+=($!)
    one settings_records_test "$plat" "$FW/settings_log.c" "$FW/crc32.c" "$FW/wiring_record.c" "$FW/ac3_config.c" & pids+=($!)
done
status=0
for p in "${pids[@]}"; do wait "$p" || status=1; done
exit $status
