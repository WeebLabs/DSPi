#!/bin/bash
# Host checks for the transport gate of vc_check(): which SETs each control source may send.
# The gate and the flag values are cut out of the firmware sources; the commands come from the registry.
# Usage: run.sh [workdir]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$HERE/../.."
V="$ROOT/firmware/DSPi/vendor"
WORK="${1:-$HERE/build}"
mkdir -p "$WORK"

cut_range() { awk -v a="$1" -v b="$2" 'index($0, a) == 1 {on = 1} on && index($0, b) == 1 {done = 1; exit} on {print}
                                       END {if (!done) {print "missing: " a > "/dev/stderr"; exit 1}}' "$3"; }
{
    echo '#include "vc_ctrl.h"'
    cut_range "#define VC_F_USB_ONLY" "typedef struct {" "$V/vc_core.h"
    cut_range "static bool vc_source_allowed(" "VcResult vc_check(" "$V/vc_core.c"
} > "$WORK/gate.inc"

# name, flags and direction of every command, so the test runs on what ships
python3 - "$ROOT/Documentation/protocol/dspi_commands.json" > "$WORK/commands.inc" <<'PY'
import json, sys
for p in json.load(open(sys.argv[1]))["pages"]:
    for c in p["commands"]:
        flags = "|".join("VC_F_" + f for f in c["flags"]) or "0"
        print('{"%s.%s", %s, %d},' % (p["mnemonic"], c["name"], flags, c["set"]))
PY

for d in -DDSPI_RADIO ""; do
    cc -std=c11 -Wall -Wextra -Werror -g -O1 -fsanitize=address,undefined $d -I"$WORK" -I"$V" -o "$WORK/gate_test" "$HERE/gate_test.c"
    "$WORK/gate_test"
done
