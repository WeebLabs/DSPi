#!/bin/bash
# Host tests of the AAC-LC decoder and LATM parser (firmware/DSPi/radio/aac_dec.c, aac_latm.c):
# vectors from afconvert, FFmpeg's encoder and a synthetic writer against FFmpeg's decoder.
#
#   tools/aac_test/run.sh [workdir]

set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RADIO="$HERE/../../firmware/DSPi/radio"
WORK="${1:-$HERE/build}"
V="$WORK/v"
mkdir -p "$V"
LOG="$WORK/run.log"
: > "$LOG"
FF="${FFMPEG:-$(command -v ffmpeg || echo /opt/homebrew/bin/ffmpeg)}"
AF=/usr/bin/afconvert
status=0
say() { echo "$@" | tee -a "$LOG"; }
run() { "$@" 2>&1 | tee -a "$LOG"; [ "${PIPESTATUS[0]}" -eq 0 ] || { echo "FAIL: $*" | tee -a "$LOG"; status=1; }; }

say "== compile check: aac_dec.c, aac_latm.c, -std=c11 -pedantic-errors -Wdouble-promotion"
for f in aac_dec.c aac_latm.c; do
    for d in "" "-DAAC_DEC_TEST_HOOK -DAAC_DEC_STATS"; do
        run cc -std=c11 -Wall -Wextra -Werror -pedantic-errors -Wdouble-promotion -O2 -ffp-contract=off $d \
            -c "$RADIO/$f" -o "$WORK/${f%.c}.o"
    done
done
if command -v arm-none-eabi-gcc >/dev/null; then
    say "== compile check: Cortex-M33 (single-precision FPU; a double in the signal path fails -Wdouble-promotion)"
    for f in aac_dec.c aac_latm.c; do
        for d in "-DAAC_NO_ASM" ""; do   # the C path, then the asm one the device builds
            run arm-none-eabi-gcc -std=c11 -Wall -Wextra -Werror -pedantic-errors -Wdouble-promotion -O2 -mcpu=cortex-m33 \
                -mthumb -mfloat-abi=hard -mfpu=fpv5-sp-d16 -ffp-contract=off -fno-math-errno $d -c "$RADIO/$f" \
                -o "$WORK/${f%.c}.m33.o"
        done
    done
    if arm-none-eabi-objdump -d "$WORK/aac_dec.m33.o" | grep -q -E '\.f64|__aeabi_d'; then
        say "FAIL: double-precision code in aac_dec.m33.o"; status=1
    fi
    arm-none-eabi-size -A "$WORK/aac_dec.m33.o" "$WORK/aac_latm.m33.o" | grep -E '^\.(text|rodata)|o  :' | tee -a "$LOG"
fi

if [ -n "${AACTAB_C:-}" ] || [ -f "$WORK/aactab.c" ]; then
    say "== tables: regenerate from ${AACTAB_C:-$WORK/aactab.c} and compare with the committed headers"
    run python3 -I "$HERE/gen_tables.py" "${AACTAB_C:-$WORK/aactab.c}" "$WORK/aac_tables.h" "$WORK/aac_enc_tables.h"
    cmp -s "$WORK/aac_tables.h" "$RADIO/aac_tables.h" && cmp -s "$WORK/aac_enc_tables.h" "$HERE/aac_enc_tables.h" \
        && say "tables: identical" || { say "FAIL: generated tables differ from the committed headers"; status=1; }
else
    say "== tables: regeneration skipped (no aactab.c; README.md says where to get it)"
fi

say "== build aac_test (ASan, UBSan, -ffp-contract=off as the firmware builds)"
run cc -std=c11 -O1 -g -Wall -Wextra -Werror -ffp-contract=off -fsanitize=address,undefined -fno-sanitize-recover=all \
    -DAAC_DEC_TEST_HOOK -DAAC_DEC_STATS -I"$RADIO" -I"$RADIO/.." -I"$HERE" -o "$WORK/aac_test" \
    "$HERE/aac_test.c" "$RADIO/aac_dec.c" "$RADIO/aac_latm.c" -lm
T="$WORK/aac_test"
[ -x "$T" ] || { say "FAIL: no test binary"; exit 1; }

say "== self tests: bit reader wrap, Huffman tables, LATM forms and refusals, out-of-scope frames, sizes"
run "$T" --self

if [ ! -x "$FF" ] || [ ! -x "$AF" ]; then
    say "FAIL: ffmpeg ($FF) and afconvert ($AF) are needed for the vectors"
    exit 1
fi

say "== source signals: sweep, chords, noise bursts, castanet clicks, silence, full-scale tone, mix (8 s)"
L="if(lt(t,1),0.5*sin(2*PI*(40*t+7980*t*t)),if(lt(t,2),0.18*(sin(2*PI*220*t)+sin(2*PI*277.2*t)+sin(2*PI*329.6*t)+sin(2*PI*440*t)+0.3*sin(2*PI*3520*t)),if(lt(t,3),1.4*(random(0)-0.5)*lt(mod(t,0.25),0.08),if(lt(t,4),0.9*exp(-mod(t,0.125)*300)*(sin(2*PI*2500*t)+random(1)-0.5),if(lt(t,5),0.0005*(random(1)-0.5)*gt(t,4.5),if(lt(t,6),0.999*sin(2*PI*1000*t),0.3*(random(2)-0.5)+0.2*sin(2*PI*110*t)*sin(2*PI*0.5*t)+0.15*sin(2*PI*5000*t+3*sin(2*PI*7*t))))))))"
R="if(lt(t,1),0.45*sin(2*PI*(40*t+7980*t*t)+0.3),if(lt(t,2),0.2*(sin(2*PI*246.9*t)+sin(2*PI*311.1*t)+sin(2*PI*370*t)),if(lt(t,3),1.4*(random(3)-0.5)*lt(mod(t+0.1,0.25),0.08),if(lt(t,4),0.7*exp(-mod(t,0.125)*300)*(sin(2*PI*2500*t)+random(4)-0.5),if(lt(t,5),0,if(lt(t,6),-0.999*sin(2*PI*1000*t),0.3*(random(5)-0.5)+0.25*sin(2*PI*165*t)))))))"
for rate in 44100 48000; do
    "$FF" -v error -y -f lavfi -i "aevalsrc='$L|$R':s=$rate:d=8" -c:a pcm_s16le "$V/st_$rate.wav"
    "$FF" -v error -y -i "$V/st_$rate.wav" -ac 1 "$V/mono_$rate.wav"
done

STATS="$V/stats.txt"
: > "$STATS"
vec() { # name: decode with FFmpeg as the reference, then compare
    "$FF" -v error -y -i "$V/$1.aac" -f f32le "$V/$1.f32" || { say "FAIL: ffmpeg cannot decode $1"; status=1; return; }
    run "$T" --vec "$1" "$V/$1.aac" "$V/$1.f32" "$STATS"
}
apple() { local n=$1 s=$2; shift 2; "$AF" -f adts -d aac "$@" "$V/$s" "$V/$n.aac" && vec "$n" || { say "FAIL: afconvert $n"; status=1; }; }
ffenc() { local n=$1 s=$2; shift 2; "$FF" -v error -y -i "$V/$s" "$@" -c:a aac -aac_coder twoloop -f adts "$V/$n.aac" && vec "$n"; }
synth() { local n=$1; shift; "$T" --synth "$V/$n.aac" "$@" && vec "$n"; }

say "== Apple encoder (afconvert, as iPhones encode): 256 and 128 kbps, CBR and VBR, 44.1 and 48 kHz, mono and stereo"
apple a44_st_256cbr   st_44100.wav   -b 256000 -s 0
apple a44_st_256cvbr  st_44100.wav   -b 256000 -s 2
apple a44_st_vbr127   st_44100.wav   -s 3 -u vbrq 127
apple a48_st_256cbr   st_48000.wav   -b 256000 -s 0
apple a48_st_256cvbr  st_48000.wav   -b 256000 -s 2
apple a44_st_128cbr   st_44100.wav   -b 128000 -s 0
apple a44_st_128cvbr  st_44100.wav   -b 128000 -s 2
apple a48_st_128cvbr  st_48000.wav   -b 128000 -s 2
apple a44_mono_128cbr mono_44100.wav -b 128000 -s 0
apple a48_mono_vbr    mono_48000.wav -s 3 -u vbrq 100
say "== FFmpeg encoder, settings that make it use TNS, intensity stereo, PNS and M/S"
ffenc f44_st_tns   st_44100.wav   -b:a 192k -aac_tns 1 -aac_is 0 -aac_pns 0
ffenc f44_st_is    st_44100.wav   -b:a 96k -aac_is 1 -aac_pns 0
ffenc f44_st_pns   st_44100.wav   -b:a 64k -aac_pns 1
ffenc f48_st_ms    st_48000.wav   -b:a 160k -aac_ms 1 -aac_is 0
ffenc f48_mono_pns mono_48000.wav -b:a 40k -aac_pns 1
say "== synthetic streams: every tool at random, pulse data, KBD, DSE and FIL, split-window CPE (seeded)"
synth s44_st   1 300 2 4 1
synth s48_st   2 300 2 3 0
synth s44_mono 3 300 1 4 1
synth s48_mono 4 300 1 3 0
say "== correlated PNS (14496-3 4.6.13.3; FFmpeg does not implement it, so checked against the left channel)"
run "$T" --corr "$V/s44_st.aac" "$STATS"
say "== tool coverage and side information"
run "$T" --coverage "$STATS"

say "== robustness: ring wrap at every offset, truncation at every length, corruption fuzz (ASan, UBSan)"
run "$T" --wrap "$V/a44_st_256cvbr.aac" 150 30
run "$T" --wrap "$V/a44_st_256cvbr.aac" 0 10
run "$T" --wrap "$V/s44_st.aac" 0 20
run "$T" --trunc "$V/a44_st_256cbr.aac" 8
run "$T" --trunc "$V/s48_mono.aac" 8
run "$T" --fuzz "$V/a44_st_256cvbr.aac" 300000 11
run "$T" --fuzz "$V/s44_st.aac" 200000 12
run "$T" --fuzz "$V/s48_mono.aac" 100000 13

say "== firmware bench vectors (DSPI_AAC_BENCH): host checksums equal the committed .sum files, header builds"
BV=()
for v in "$HERE"/vectors/*.aac; do
    run "$T" --bench-sum "$v" "$WORK/$(basename "$v").sum"
    cmp -s "$WORK/$(basename "$v").sum" "$v.sum" && say "$(basename "$v").sum: matches" \
        || { say "FAIL: $(basename "$v").sum differs from the host decode"; status=1; }
    BV+=("$v")
done
run python3 -I "$HERE/gen_bench_frames.py" "$WORK/aac_bench_frames.h" "${BV[@]}"

say "== codec_dec hand-over: AAC tables and the S/PDIF AC-3 and DTS decoders through one union, both directions"
DSPI="$RADIO/.."
# ASan only: liba52's bit reader shifts signed values, which UBSan stops on.
run cc -std=c11 -O1 -g -Wall -Wextra -Wno-unused-function -Wno-unused-parameter -Wno-literal-range -ffp-contract=off \
    -fsanitize=address -DDSPI_CODEC_OWNER -I"$DSPI" -I"$DSPI/ac3" -I"$RADIO" \
    -o "$WORK/handover_test" "$HERE/handover_test.c" "$DSPI/codec_stream.c" "$RADIO/aac_dec.c" "$RADIO/aac_latm.c" \
    "$DSPI"/ac3/{parse,bitstream,bit_allocate,downmix,imdct,crc,ac3_decoder}.c "$DSPI"/dts/{parse,bitstream,qmf,dts_decoder}.c -lm
run "$WORK/handover_test" "$HERE/../ac3_test/vectors/bench_51_640k.ac3" "$HERE/../ac3_test/vectors/bench_51_640k.ac3.sum" \
    "$HERE/../dts_test/vectors/bench_51_1509k.dts" "$HERE/../dts_test/vectors/bench_51_1509k.dts.sum" \
    "$HERE/vectors/bench_a44_st_256cvbr.aac"

say "== Cortex-M33 kernels (aac_dec_m33.S) against the C path under QEMU"
if command -v arm-none-eabi-gcc >/dev/null && command -v qemu-system-arm >/dev/null; then
    run "$HERE/m33_check.sh" "$V" "$WORK/m33"
else
    say "m33_check skipped: arm-none-eabi-gcc or qemu-system-arm not installed"
fi

echo
fails="$(grep '^FAIL' "$LOG" | sort -u)"
if [ $status -eq 0 ] && [ -z "$fails" ]; then
    say "ALL PASS"
else
    say "FAILED:"
    say "${fails:-  (a step exited non-zero; see $LOG)}"
    exit 1
fi
