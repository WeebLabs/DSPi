#!/bin/sh
# Builds the live tone.c (with the live PEQ kernels on RP2350) for both platforms and runs harness.c on each.
set -e
here=$(cd "$(dirname "$0")" && pwd)
fw="$here/../../firmware/DSPi"
out=$(mktemp -d "${TMPDIR:-/tmp}/tone_test.XXXXXX")
CC=${CC:-cc}
for plat in 1 0; do
    f="-std=gnu11 -O2 -ffp-contract=off -DPICO_RP2350=$plat -DDSP_TIME_CRITICAL= -D__noinline= -I$here/stub -I$fw"
    src="$fw/tone.c"
    [ $plat = 1 ] && src="$src $fw/dsp_pipeline.c $fw/dsp_pair_runs.c"
    # fwrapv: the M0+ code relies on two's complement wrap, as the PEQ's assembly does.
    (cd "$out" && $CC $f -fwrapv -w $src "$here/harness.c" -lm -o "harness$plat")
done
rc=0
"$out/harness1" > "$out/1.txt" 2>&1 & p1=$!
"$out/harness0" > "$out/0.txt" 2>&1 & p0=$!
wait $p1 || rc=1
wait $p0 || rc=1
cat "$out/1.txt" "$out/0.txt"
rm -rf "$out"
exit $rc
