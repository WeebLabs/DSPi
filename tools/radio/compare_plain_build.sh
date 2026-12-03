#!/usr/bin/env bash
# Proves the working tree builds byte-identical plain firmware to git HEAD (base vs tree), per platform.
# Usage: compare_plain_build.sh [--platform rp2040|rp2350|both] [--keep] [--jobs N] [--self-test]
set -u -o pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PLATFORM=both
KEEP=0
SELF_TEST=0
JOBS="$(sysctl -n hw.ncpu 2>/dev/null || nproc 2>/dev/null || echo 4)"

while [ $# -gt 0 ]; do
    case "$1" in
        --platform) PLATFORM="$2"; shift 2 ;;
        --keep) KEEP=1; shift ;;
        --jobs) JOBS="$2"; shift 2 ;;
        --self-test) SELF_TEST=1; shift ;;
        -h|--help) sed -n 2,3p "$0"; exit 0 ;;
        *) echo "unknown option: $1" >&2; exit 2 ;;
    esac
done
case "$PLATFORM" in rp2040|rp2350) PLATS=("$PLATFORM") ;; both) PLATS=(rp2040 rp2350) ;;
    *) echo "bad --platform: $PLATFORM" >&2; exit 2 ;; esac

SCRATCH="$(mktemp -d "${TMPDIR:-/tmp}/dspi-compare.XXXXXX")" || exit 2
SCRATCH="$(cd "$SCRATCH" && pwd -P)"
cleanup() { [ "$KEEP" = 1 ] && echo "kept scratch dir: $SCRATCH" || rm -rf "$SCRATCH"; }
trap cleanup EXIT

# Stops git from finding any enclosing repo, so the build describe string is "unknown" in every build.
export GIT_CEILING_DIRECTORIES="$SCRATCH"
export PICO_SDK_PATH="$REPO/firmware/pico-sdk"

SRC="$SCRATCH/src"      # same source and build path for every variant, so __FILE__ strings match
BLD="$SCRATCH/build"

cache_val() { sed -n "s/^$2:[A-Z]*=//p" "$REPO/build-$1/CMakeCache.txt" | head -1; }

populate() {  # $1 = base | tree
    rm -rf "$SRC"; mkdir -p "$SRC"
    if [ "$1" = base ]; then
        git -C "$REPO" archive HEAD firmware scripts | tar -x -C "$SRC" || return 1
        rm -rf "$SRC/firmware/pico-sdk"
    else
        rsync -a --exclude 'build*/' --exclude '.git' --exclude '/firmware/pico-sdk' --exclude '__pycache__' \
            "$REPO/firmware" "$REPO/scripts" "$SRC/" || return 1
    fi
    mkdir -p "$SRC/firmware/pico-sdk"
}

build_variant() {  # $1 = base | tree, $2 = platform, $3 = output name
    local board plat btype out="$SCRATCH/out/$3"
    board="$(cache_val "$2" PICO_BOARD)"; plat="$(cache_val "$2" PICO_PLATFORM)"
    btype="$(cache_val "$2" CMAKE_BUILD_TYPE)"
    [ -n "$board" ] && [ -n "$plat" ] && [ -n "$btype" ] || { echo "cannot read build-$2/CMakeCache.txt" >&2; return 1; }
    populate "$1" || return 1
    rm -rf "$BLD"
    echo "== building $3 ($board, $plat, $btype)"
    cmake -S "$SRC/firmware" -B "$BLD" -DPICO_BOARD="$board" -DPICO_PLATFORM="$plat" \
        -DCMAKE_BUILD_TYPE="$btype" -DPICO_SDK_PATH="$PICO_SDK_PATH" > "$SCRATCH/$3.configure.log" 2>&1 \
        || { tail -20 "$SCRATCH/$3.configure.log"; return 1; }
    cmake --build "$BLD" -j "$JOBS" --clean-first > "$SCRATCH/$3.build.log" 2>&1 \
        || { tail -30 "$SCRATCH/$3.build.log"; return 1; }
    mkdir -p "$out"
    cp "$BLD/DSPi/DSPi.elf" "$BLD/DSPi/DSPi.bin" "$out/" || return 1
    cp "$(find "$BLD" -name build_info.h | head -1)" "$out/build_info.h"
}

# Replaces each build's BUILD_DATE string with X so a midnight rollover cannot read as a difference.
masked_bin_equal() {  # $1 = dir a, $2 = dir b
    python3 -I - "$1" "$2" <<'PY'
import re, sys
def load(d):
    b = open(d + "/DSPi.bin", "rb").read()
    m = re.search(r'BUILD_DATE "([^"]+)"', open(d + "/build_info.h").read())
    return b.replace(m.group(1).encode(), b"X" * len(m.group(1))) if m else b
a, b = load(sys.argv[1]), load(sys.argv[2])
if a == b:
    print("  .bin identical after masking BUILD_DATE"); sys.exit(0)
if len(a) != len(b):
    print(f"  .bin sizes differ: {len(a)} vs {len(b)}"); sys.exit(1)
d = [i for i in range(len(a)) if a[i] != b[i]]
print(f"  .bin differs at {len(d)} bytes after masking, first offset 0x{d[0]:X}"); sys.exit(1)
PY
}

compare() {  # $1 = out dir a, $2 = out dir b
    local a="$SCRATCH/out/$1" b="$SCRATCH/out/$2" rc=0 s
    # Debug sections and the total are skipped: guarded edits shift line numbers only.
    alloc_sizes() { (cd "$1" && arm-none-eabi-size -A DSPi.elf) | grep -vE '^(\.debug_|Total)'; }
    if ! diff <(alloc_sizes "$a") <(alloc_sizes "$b") > "$SCRATCH/size.diff"; then
        echo "  section sizes DIFFER:"; sed 's/^/    /' "$SCRATCH/size.diff"; rc=1
    else echo "  loaded section sizes identical (debug sections not compared)"; fi
    if ! diff <(cd "$a" && arm-none-eabi-objdump -d DSPi.elf) <(cd "$b" && arm-none-eabi-objdump -d DSPi.elf) > "$SCRATCH/dis.diff"; then
        echo "  disassembly DIFFERS ($(grep -c '^[<>]' "$SCRATCH/dis.diff") lines):"; head -10 "$SCRATCH/dis.diff" | sed 's/^/    /'; rc=1
    else echo "  disassembly identical"; fi
    if cmp -s "$a/DSPi.bin" "$b/DSPi.bin"; then
        echo "  .bin byte-identical"
    else
        echo "  .bin bytes differ; differing sections:"
        for s in $(arm-none-eabi-size -A "$a/DSPi.elf" | awk '$1 ~ /^\./ && $2 > 0 {print $1}'); do
            arm-none-eabi-objcopy --dump-section "$s=$SCRATCH/sa.bin" "$a/DSPi.elf" /dev/null 2>/dev/null || continue
            arm-none-eabi-objcopy --dump-section "$s=$SCRATCH/sb.bin" "$b/DSPi.elf" /dev/null 2>/dev/null || continue
            cmp -s "$SCRATCH/sa.bin" "$SCRATCH/sb.bin" || echo "    $s"
        done
        masked_bin_equal "$a" "$b" || rc=1
    fi
    return $rc
}

FAILED=0
for p in "${PLATS[@]}"; do
    if [ "$SELF_TEST" = 1 ]; then A=base1; B=base2; else A=base; B=tree; fi
    echo "=== $p: $A vs $B"
    build_variant base "$p" "$A-$p" || { echo "$p: build of $A failed"; FAILED=1; continue; }
    build_variant "$([ "$SELF_TEST" = 1 ] && echo base || echo tree)" "$p" "$B-$p" || { echo "$p: build of $B failed"; FAILED=1; continue; }
    if compare "$A-$p" "$B-$p"; then echo "$p: IDENTICAL"; else echo "$p: DIFFERENT"; FAILED=1; fi
done
[ "$FAILED" = 0 ] && echo "RESULT: all identical" || echo "RESULT: differences or failures"
exit "$FAILED"
