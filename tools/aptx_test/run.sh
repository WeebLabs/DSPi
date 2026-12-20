#!/bin/bash
# Host tests of the aptX and aptX HD decoder (firmware/DSPi/radio/aptx_dec.c): bit exact against
# ffmpeg's decoder on ffmpeg-encoded vectors, sync recovery after dropped bytes, table coverage, fuzz
# under ASan and UBSan, and the same output from Cortex-M33 and M0+ builds under QEMU.
#
#   tools/aptx_test/run.sh [workdir]

set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RADIO="$HERE/../../firmware/DSPi/radio"
WORK="${1:-$HERE/build}"
FF="${FFMPEG:-/opt/homebrew/bin/ffmpeg}"
mkdir -p "$WORK/v"
status=0
fails=()
fail() { status=1; fails+=("$1"); }

echo "== compile check: aptx_dec.c, -std=c11 -pedantic-errors"
cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 -c "$RADIO/aptx_dec.c" -o "$WORK/aptx_dec.o"
echo "ok"

SAN=(-std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -DAPTX_DEC_TEST_HOOK)
cc "${SAN[@]}" -I"$RADIO" -o "$WORK/aptx_test" "$HERE/aptx_test.c" "$RADIO/aptx_dec.c"

if [ ! -x "$FF" ]; then
    echo "FAIL: $FF not found (set FFMPEG)"
    exit 1
fi

# Two seconds each. music: chord with vibrato and tremolo, decaying hits and pink noise; sweep: 20 Hz to
# 20 kHz; full: full-scale square and clipped noise; silence; clicks: isolated full-scale impulses.
MUSIC="0.22*sin(2*PI*220*t)*(1+0.5*sin(2*PI*3*t))+0.18*sin(2*PI*277.18*t+2*sin(2*PI*5*t))+0.14*sin(2*PI*329.63*t)+0.3*sin(2*PI*1760*t)*exp(-9*mod(t,0.25))+0.25*(random(0)-0.5)*exp(-30*mod(t,0.5))"
MUSICR="0.2*sin(2*PI*110*t)+0.16*sin(2*PI*440.5*t)*(1+0.4*sin(2*PI*2*t))+0.12*sin(2*PI*659.3*t+sin(2*PI*7*t))+0.3*sin(2*PI*3520*t)*exp(-12*mod(t+0.125,0.25))"
SWEEP="0.9*sin(2*PI*(20*t+(20000-20)/4*t*t))"
SWEEPR="0.9*cos(2*PI*(20*t+(20000-20)/4*t*t))"
FULL="if(lt(mod(t*997,1),0.5),1,-1)"
FULLR="max(-1,min(1,6*(random(1)-0.5)))"
CLICK="if(lt(mod(t,0.1),0.00005),1,0)-if(lt(mod(t+0.05,0.1),0.00005),1,0)"

gen() {   # gen <name> <rate> <filtergraph>
    local name="$1" rate="$2" src="$3"
    "$FF" -v error -y -filter_complex "$src" -ar "$rate" -ac 2 -c:a pcm_s32le -f s32le "$WORK/v/$name.in"
    for c in aptx aptx_hd; do
        "$FF" -v error -y -f s32le -ar "$rate" -ac 2 -i "$WORK/v/$name.in" -c:a "$c" -f "$c" "$WORK/v/$name.$c"
        "$FF" -v error -y -f "$c" -sample_rate "$rate" -i "$WORK/v/$name.$c" -c:a pcm_s32le -f s32le "$WORK/v/$name.$c.ref"
    done
}

echo "== vectors (ffmpeg $("$FF" -version | head -1 | cut -d' ' -f3))"
NAMES=()
for rate in 44100 48000; do
    gen "music_$rate" $rate "aevalsrc=exprs='$MUSIC|$MUSICR':s=$rate:d=2[a];anoisesrc=color=pink:amplitude=0.12:seed=1:sample_rate=$rate:duration=2,aformat=channel_layouts=stereo[n];[a][n]amix=inputs=2:normalize=0"
    gen "sweep_$rate" $rate "aevalsrc=exprs='$SWEEP|$SWEEPR':s=$rate:d=2"
    gen "full_$rate" $rate "aevalsrc=exprs='$FULL|$FULLR':s=$rate:d=2"
    gen "silence_$rate" $rate "anullsrc=channel_layout=stereo:sample_rate=$rate:duration=2"
    gen "clicks_$rate" $rate "aevalsrc=exprs='$CLICK|-($CLICK)':s=$rate:d=2"
    NAMES+=("music_$rate" "sweep_$rate" "full_$rate" "silence_$rate" "clicks_$rate")
done

echo "== bit exact against ffmpeg's decoder (block API, then the stream API in 1 to 997 B chunks)"
for n in "${NAMES[@]}"; do
    "$WORK/aptx_test" cmp 0 "$WORK/v/$n.aptx" "$WORK/v/$n.aptx.ref" || fail "cmp aptX $n"
    "$WORK/aptx_test" cmp 1 "$WORK/v/$n.aptx_hd" "$WORK/v/$n.aptx_hd.ref" || fail "cmp aptX HD $n"
done
echo "== table coverage over every vector"
cover_args=()
for n in "${NAMES[@]}"; do cover_args+=("$WORK/v/$n.aptx_hd"); done
plain_args=()
for n in "${NAMES[@]}"; do plain_args+=("$WORK/v/$n.aptx"); done
"$WORK/aptx_test" cover 0 "${plain_args[@]}"
"$WORK/aptx_test" cover 1 "${cover_args[@]}"

echo "== sync recovery: 1 to 5 bytes dropped mid-stream, decoded a byte per call"
for c in aptx aptx_hd; do
    hd=0; [ "$c" = aptx_hd ] && hd=1
    for n in music_48000 sweep_44100; do
        for k in 1 2 3 4 5; do
            at=$(( 40000 + 1237 * k ))
            t="$WORK/v/drop_${c}_${n}_$k"
            if ! "$WORK/aptx_test" drop $hd "$WORK/v/$n.$c" "$WORK/v/$n.$c.ref" $at $k "$t.tail" "$t.ours"; then
                fail "drop $c $n $k"
                continue
            fi
            # From the relock on, the decoder must equal ffmpeg decoding the stream from that byte.
            "$FF" -v error -y -f "$c" -i "$t.tail" -c:a pcm_s32le -f s32le "$t.ref"
            python3 -I -c 'import sys,struct
a=open(sys.argv[1],"rb").read(); b=open(sys.argv[2],"rb").read()
ours=[v<<8 & 0xFFFFFFFF for v in struct.unpack("<%di"%(len(a)//4),a)]
ref=[v & 0xFFFFFFFF for v in struct.unpack("<%di"%(len(b)//4),b)]
sys.exit(0 if ours==ref and ours else 1)' "$t.ours" "$t.ref" || fail "relock audio $c $n $k"
        done
    done
done
echo "ok   relock audio equals ffmpeg's decode of the stream from the relock byte"

echo "== committed bench vectors (DSPI_APTX_BENCH): ffmpeg match and .sum digests"
for f in "$HERE/vectors/bench_music48.aptx_hd" "$HERE/vectors/bench_music48.aptx"; do
    c=aptx; hd=0
    case "$f" in *.aptx_hd) c=aptx_hd; hd=1 ;; esac
    "$FF" -v error -y -f "$c" -i "$f" -c:a pcm_s32le -f s32le "$WORK/bench.$c.ref"
    "$WORK/aptx_test" cmp $hd "$f" "$WORK/bench.$c.ref" || fail "bench vector $c"
    if [ "$("$WORK/aptx_test" sum $hd "$f")" != "$(cat "$f.sum")" ]; then fail "bench .sum $c"; echo "FAIL $f.sum is stale"; fi
done

echo "== fuzz (garbage, planted sync patterns, random chunks and output room)"
"$WORK/aptx_test" fuzz 1 3000 || fail "fuzz"

echo "== Cortex-M33 and M0+ builds under QEMU"
"$HERE/m33_check.sh" "$WORK/v" "$WORK/qemu" || fail "qemu check"
"$HERE/m33_play_check.sh" "$WORK/qemu_play" || fail "qemu playout check"

if [ $status -eq 0 ]; then echo "ALL PASS"; else echo "FAILED: ${fails[*]}"; fi
exit $status
