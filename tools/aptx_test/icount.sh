#!/bin/bash
# Instructions per stereo block under QEMU -icount: aptx_dec_block() on the Cortex-M33 assembly path
# (aptx_dec_m33.S), the C path on the M33 and M0+, the C path per stage from a lap-instrumented build, and
# aptx_dec_stream() in 660-byte calls on the assembly path. The assembly's stage split is static.
#
#   tools/aptx_test/icount.sh [workdir with in.bin from m33_check.sh, default build/qemu]

set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RADIO="$HERE/../../firmware/DSPi/radio"
WORK="${1:-$HERE/build/qemu}"
OPT="${OPT:--O2}"
cd "$WORK"
[ -f in.bin ] || { echo "in.bin missing: run tools/aptx_test/run.sh first"; exit 1; }

NOW='-DAPTX_PROF_NOW()=(~*(volatile uint32_t *)0x40000004u)'
for target in "m33 cortex-m33 mps2-an505" "m0 cortex-m0plus mps2-an385"; do
    read -r tag cpu machine <<<"$target"
    vars=("asm" "stream -DICOUNT_STREAM=660" "c -DAPTX_C_ONLY=1" "stages -DAPTX_PROF=1")
    [ "$tag" = m0 ] && vars=("c" "stages -DAPTX_PROF=1")
    for var in "${vars[@]}"; do
        read -r name defs <<<"$var"
        asm=""; [ "$name" = asm ] || [ "$name" = stream ] && asm="$RADIO/aptx_dec_m33.S"
        arm-none-eabi-gcc -mcpu="$cpu" -mthumb $OPT -ffunction-sections -Wall -Werror -I"$RADIO" ${defs:-} "$NOW" \
            -nostartfiles -T "$HERE/qemu/$tag.ld" -o "ic_${tag}_$name.elf" "$HERE/qemu/icount.c" "$RADIO/aptx_dec.c" \
            $asm -specs=nano.specs -lc -lgcc
        qemu-system-arm -M "$machine" -nographic -semihosting -icount shift=6 -kernel "ic_${tag}_$name.elf" \
            -monitor none -serial none > "ic_${tag}_$name.txt" 2>&1 || true
        dis=""
        if [ "$name" = asm ]; then
            { arm-none-eabi-nm "ic_${tag}_$name.elf"; arm-none-eabi-objdump -d --no-show-raw-insn "ic_${tag}_$name.elf"; } \
                > "ic_${tag}_$name.dis"
            dis="ic_${tag}_$name.dis"
        fi
        python3 -I - "$cpu" "$name" "ic_${tag}_$name.txt" "$dis" <<'PY'
import re, sys
cpu, name, path, dis = sys.argv[1:5]
rows = [l.split() for l in open(path) if l.strip()]
cal = next(r for r in rows if r[0] == "cal")
ipt = int(cal[2]) / int(cal[1])                    # instructions per timer tick
stages = ("unpack+dither", "inverse quant", "sign weights", "prediction", "QMF")
static = None
if dis:
    # Executed instructions per region of the straight-line kernel, from the stage labels.
    addr, sym, order = {}, {}, []
    for l in open(dis):
        m = re.match(r"^([0-9a-f]{8}) [tT] (aptx_m33_\w+)$", l)
        if m: sym[m.group(2)] = int(m.group(1), 16) & ~1; continue
        m = re.match(r"^\s*([0-9a-f]+):\s+(\S+)", l)
        if m: order.append((int(m.group(1), 16), m.group(2)))
    def count(a, b):
        return sum(1 for ad, _ in order if a <= ad < b)
    st = [0, 0, 0, 0, 0]
    for b in range(4):
        st[1] += 2 * count(sym[f"aptx_m33_band{b}"], sym[f"aptx_m33_sign{b}"])
        st[2] += 2 * count(sym[f"aptx_m33_sign{b}"], sym[f"aptx_m33_pred{b}"])
        st[3] += 2 * count(sym[f"aptx_m33_pred{b}"], sym[f"aptx_m33_end{b}"])
    st[4] = 2 * count(sym["aptx_m33_qmf"], sym["aptx_m33_qmf_end"])
    static = st
for hd in ("1", "0"):
    recs = [r for r in rows if r[0] == "rec" and r[1] == hd]
    blocks = sum(int(r[2]) for r in recs)
    mean = sum(int(r[3]) for r in recs) / blocks * ipt
    worst = max(int(r[5]) for r in recs) * ipt
    best = min(int(r[4]) for r in recs) * ipt
    line = f"{cpu:<15} {name:<6} {'aptX HD' if hd == '1' else 'aptX   '}  mean {mean:6.0f}  min {best:6.0f}  max {worst:6.0f} insn/block"
    if len(recs[0]) > 6:
        parts = [sum(int(r[6 + s]) for r in recs) / blocks * ipt for s in range(5)]
        line += "  (" + ", ".join(f"{n} {p:.0f}" for n, p in zip(stages, parts)) + ")"
    if static:
        parts = [round(mean) - sum(static[1:])] + static[1:]
        line += "  (" + ", ".join(f"{n} {p}" for n, p in zip(stages, parts)) + "; unpack and call by difference)"
    print(line)
PY
    done
done
