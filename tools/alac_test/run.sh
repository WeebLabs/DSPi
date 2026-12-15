#!/bin/bash
# Host tests of the ALAC decoder (firmware/DSPi/radio/alac_dec.c): FFmpeg's encoder at RAOP's 352-frame
# packets and at 4,096, a seeded encoder covering every feature, all against the source PCM (ALAC is
# lossless) and FFmpeg's decoder; then truncation and fuzzing under ASan and UBSan.
#
#   tools/alac_test/run.sh [workdir]

set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RADIO="$HERE/../../firmware/DSPi/radio"
WORK="${1:-$HERE/build}"
V="$WORK/v"
mkdir -p "$V"
LOG="$WORK/run.log"
: > "$LOG"
FF="${FFMPEG:-$(command -v ffmpeg || echo /opt/homebrew/bin/ffmpeg)}"
status=0
say() { echo "$@" | tee -a "$LOG"; }
run() { "$@" 2>&1 | tee -a "$LOG"; [ "${PIPESTATUS[0]}" -eq 0 ] || { echo "FAIL: $*" | tee -a "$LOG"; status=1; }; }

say "== compile check: alac_dec.c, -std=c11 -pedantic-errors, host and Cortex-M33 and M0+"
run cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 -c "$RADIO/alac_dec.c" -o "$WORK/alac_dec.o"
if command -v arm-none-eabi-gcc >/dev/null; then
    run arm-none-eabi-gcc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 -mcpu=cortex-m33 -mthumb \
        -c "$RADIO/alac_dec.c" -o "$WORK/alac_dec.m33.o"
    run arm-none-eabi-gcc -std=c11 -Wall -Wextra -Werror -pedantic-errors -O2 -mcpu=cortex-m0plus -mthumb \
        -c "$RADIO/alac_dec.c" -o "$WORK/alac_dec.m0.o"
    arm-none-eabi-size -A "$WORK/alac_dec.m33.o" "$WORK/alac_dec.m0.o" | grep -E '^\.(text|rodata|data|bss) |o  :' | tee -a "$LOG"
fi

say "== build (ASan, UBSan): 352-frame build as the firmware, and a 4,096-frame build for FFmpeg's own packets"
for f in 352 4096; do
    run cc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all \
        -DALAC_MAX_FRAMES=${f}u -I"$RADIO" -o "$WORK/alac_test_$f" "$HERE/alac_test.c" "$RADIO/alac_dec.c"
done
T="$WORK/alac_test_352"
T4="$WORK/alac_test_4096"
[ -x "$T" ] && [ -x "$T4" ] || { say "FAIL: no test binary"; exit 1; }
[ -x "$FF" ] || { say "FAIL: ffmpeg ($FF) is needed for the vectors"; exit 1; }

say "== self tests: configuration refusals, a one-sample escape frame"
run "$T" --self

say "== source: sweep, chords, noise bursts, clicks, silence, full-scale tone, mix (8 s stereo, 44.1 kHz)"
L="if(lt(t,1),0.5*sin(2*PI*(40*t+7980*t*t)),if(lt(t,2),0.18*(sin(2*PI*220*t)+sin(2*PI*277.2*t)+sin(2*PI*329.6*t)+sin(2*PI*440*t)+0.3*sin(2*PI*3520*t)),if(lt(t,3),1.4*(random(0)-0.5)*lt(mod(t,0.25),0.08),if(lt(t,4),0.9*exp(-mod(t,0.125)*300)*(sin(2*PI*2500*t)+random(1)-0.5),if(lt(t,5),0.0005*(random(1)-0.5)*gt(t,4.5),if(lt(t,6),0.999*sin(2*PI*1000*t),0.3*(random(2)-0.5)+0.2*sin(2*PI*110*t)*sin(2*PI*0.5*t)+0.15*sin(2*PI*5000*t+3*sin(2*PI*7*t))))))))"
R="if(lt(t,1),0.45*sin(2*PI*(40*t+7980*t*t)+0.3),if(lt(t,2),0.2*(sin(2*PI*246.9*t)+sin(2*PI*311.1*t)+sin(2*PI*370*t)),if(lt(t,3),1.4*(random(3)-0.5)*lt(mod(t+0.1,0.25),0.08),if(lt(t,4),0.7*exp(-mod(t,0.125)*300)*(sin(2*PI*2500*t)+random(4)-0.5),if(lt(t,5),0,if(lt(t,6),-0.999*sin(2*PI*1000*t),0.3*(random(5)-0.5)+0.25*sin(2*PI*165*t)))))))"
"$FF" -v error -y -f lavfi -i "aevalsrc='$L|$R':s=44100:d=8" -c:a pcm_s16le -f s16le "$V/st.s16"
"$FF" -v error -y -f s16le -ar 44100 -ac 2 -i "$V/st.s16" -ac 1 -f s16le "$V/mono.s16"

say "== FFmpeg encoder, 4,096-frame packets (its fixed size), stereo and mono, every prediction order setting"
for o in "4 6" "1 1" "8 30"; do
    set -- $o
    for ch in 2 1; do
        src="$V/st.s16"; [ $ch = 1 ] && src="$V/mono.s16"
        n="ff4096_c${ch}_o$1_$2"
        "$FF" -v error -y -f s16le -ar 44100 -ac $ch -i "$src" -c:a alac -min_prediction_order $1 -max_prediction_order $2 "$V/$n.caf"
        run "$T4" --caf "$V/$n.caf" "$src"
    done
done

say "== FFmpeg encoder at RAOP's 352 frames: 24 slices of the source, one packet each (explicit sample count)"
for i in $(seq 0 23); do
    off=$(( (i * 14629) % (8 * 44100 - 352) ))
    dd if="$V/st.s16" of="$V/sl$i.s16" bs=4 skip=$off count=352 2>/dev/null
    "$FF" -v error -y -f s16le -ar 44100 -ac 2 -i "$V/sl$i.s16" -c:a alac "$V/sl$i.caf"
    run "$T" --caf "$V/sl$i.caf" "$V/sl$i.s16" 352
done

say "== seeded encoder at 352 frames: orders 0 to 30, mode 15, mixing 0 to 4, escapes, zero runs, partial frames"
for s in 1 2 3 4; do
    ch=2; [ $s = 4 ] && ch=1
    run "$T" --synth "$V/syn$s.caf" "$V/syn$s.s16" $s 600 $ch
    run "$T" --caf "$V/syn$s.caf" "$V/syn$s.s16"
    "$FF" -v error -y -i "$V/syn$s.caf" -f s16le "$V/syn$s.ff.s16" || { say "FAIL: ffmpeg cannot decode syn$s"; status=1; }
    run "$T" --caf "$V/syn$s.caf" "$V/syn$s.ff.s16"
done

say "== robustness: truncation at every length, mutation fuzz (ASan, UBSan)"
run "$T" --trunc "$V/syn1.caf"
run "$T" --trunc "$V/sl3.caf"
run "$T" --fuzz "$V/syn1.caf" 200000 11
run "$T" --fuzz "$V/syn4.caf" 100000 12
run "$T" --fuzz "$V/sl5.caf" 100000 13
run "$T4" --fuzz "$V/ff4096_c2_o8_30.caf" 20000 14

echo
fails="$(grep '^FAIL' "$LOG" | sort -u)"
if [ $status -eq 0 ] && [ -z "$fails" ]; then
    say "ALL PASS"
else
    say "FAILED:"
    say "${fails:-  (a step exited non-zero; see $LOG)}"
    exit 1
fi
