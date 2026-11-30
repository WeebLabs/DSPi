#!/bin/bash
# Host verification of the ported DTS core decoder (firmware/DSPi/dts); the
# checks are listed in README.md.  Without a libdca checkout the stock
# comparison and fuzz print SKIP.
#   tools/dts_test/run.sh [libdca checkout] [workdir]

set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
DTS="$HERE/../../firmware/DSPi/dts"
AC3T="$HERE/../ac3_test"
STOCK="${1:-}"
WORK="${2:-$HERE/build}"
FF="${FFMPEG:-ffmpeg}"
mkdir -p "$WORK"

SRC=("$DTS"/parse.c "$DTS"/bitstream.c "$DTS"/qmf.c "$DTS"/dts_decoder.c)
CFLAGS=(-O2 -ffp-contract=off -Wall -Wextra -Wno-unused-parameter)
cc "${CFLAGS[@]}" -o "$WORK/dts_test" "$HERE/dts_test.c" "${SRC[@]}" -lm
cc "${CFLAGS[@]}" -DDTS_REAL_DOUBLE -o "$WORK/dts_test_d" "$HERE/dts_test.c" "${SRC[@]}" -lm
# dts_test_ds: stock-compatible double build, only for the stock proof (README.md).
cc "${CFLAGS[@]}" -DDTS_REAL_DOUBLE -DDTS_STOCK_COMPAT -o "$WORK/dts_test_ds" \
   "$HERE/dts_test.c" "${SRC[@]}" -lm

status=0
fail() { echo "FAIL $*"; status=1; }

echo "== tables, fast DCT and bit reader"
"$WORK/dts_test" tables || status=1
"$WORK/dts_test_d" tables || status=1
"$WORK/dts_test_ds" tables || status=1
# The committed generated headers must match their generators' output.
for g in gen_cosmod_tables.py:cosmod_tables.h gen_qmf_tables.py:qmf_tables.h gen_huff_lut.py:huff_lut.h; do
    python3 "$HERE/${g%%:*}" "$WORK/regen.h" > /dev/null
    cmp -s "$WORK/regen.h" "$DTS/${g##*:}" && echo "PASS ${g##*:} regenerates identically" \
        || fail "${g##*:} differs from ${g%%:*} output"
done

TONES51='aevalsrc=0.5*sin(2*PI*440*t)|0.5*sin(2*PI*554*t)|0.45*sin(2*PI*659*t)|0.6*sin(2*PI*55*t)|0.3*sin(2*PI*880*t)|0.3*sin(2*PI*1109*t):c=5.1(side):s=48000'
TONES20='aevalsrc=0.5*sin(2*PI*440*t)|0.4*sin(2*PI*660*t):c=stereo:s=44100'
NOISY51='aevalsrc=0.5*sin(2*PI*440*t)*(0.6+0.4*sin(2*PI*0.7*t))+0.15*(random(0)-0.5)*(0.5+0.5*sin(2*PI*1.3*t))|0.5*sin(2*PI*554*t)*(0.6+0.4*sin(2*PI*0.9*t))+0.15*(random(1)-0.5)|0.45*sin(2*PI*659*t)+0.1*sin(2*PI*3300*t)*sin(2*PI*2*t)|0.6*sin(2*PI*55*t)*(0.5+0.5*sin(2*PI*0.3*t))|0.3*sin(2*PI*880*t)+0.2*(random(2)-0.5)*sin(2*PI*5*t)|0.3*sin(2*PI*1109*t)+0.2*(random(3)-0.5)*sin(2*PI*4*t):c=5.1(side):s=48000'
NOISY20='aevalsrc=0.5*sin(2*PI*440*t)+0.2*(random(0)-0.5)|0.4*sin(2*PI*660*t)+0.2*(random(1)-0.5):c=stereo:s=44100'
NOISY50='aevalsrc=0.5*sin(2*PI*440*t)+0.1*(random(0)-0.5)|0.5*sin(2*PI*554*t)|0.45*sin(2*PI*659*t)+0.1*(random(1)-0.5)|0.3*sin(2*PI*880*t)|0.3*sin(2*PI*1109*t)+0.2*(random(2)-0.5):c=5.0(side):s=48000'
NOISY40='aevalsrc=0.5*sin(2*PI*440*t)+0.1*(random(0)-0.5)|0.5*sin(2*PI*554*t)|0.3*sin(2*PI*880*t)+0.2*(random(1)-0.5)|0.3*sin(2*PI*1109*t):c=quad(side):s=48000'
MONO='aevalsrc=0.5*sin(2*PI*440*t)+0.2*(random(0)-0.5):c=mono:s=48000'

gen() {  # name src bitrate [extra encoder args]
    local name=$1 src=$2 br=$3; shift 3
    "$FF" -v error -y -f lavfi -i "$src" -t 1.0 -strict -2 -c:a dca -b:a "$br" "$@" "$WORK/$name.dts"
    "$FF" -v error -y -i "$WORK/$name.dts" -f f32le "$WORK/${name}_ref.f32"
}
gen t51_1509 "$TONES51" 1509k
gen v51_1509 "$NOISY51" 1509k
gen v51_1509a "$NOISY51" 1509k -dca_adpcm 1
gen v51_754 "$NOISY51" 754k
gen v51_754a "$NOISY51" 754k -dca_adpcm 1
gen t20_cd "$TONES20" 1234.8k
gen v20_cd "$NOISY20" 1234.8k
gen v50_1509 "$NOISY50" 1509k
gen v40_1024 "$NOISY40" 1024k
gen v10_384 "$MONO" 384k

# Other packings of the same frames; each must decode to identical output.
PACKED=(v51_1509 v51_754a t20_cd v20_cd)
for v in "${PACKED[@]}"; do
    python3 "$HERE/repack.py" "$WORK/$v.dts" "$WORK/${v}_16le.dts" --le
    python3 "$HERE/repack.py" "$WORK/$v.dts" "$WORK/${v}_14be.dts" --word14
    python3 "$HERE/repack.py" "$WORK/$v.dts" "$WORK/${v}_14le.dts" --word14 --le
done

# name : ffmpeg's channels as DSPi columns (L R C LFE Ls Rs) : float-vs-double
# min SNR : vs-ffmpeg min SNR, both measured 2026-11-29 (README.md)
VECTORS="t51_1509:0,1,2,3,4,5:121:117
v51_1509:0,1,2,3,4,5:120:116
v51_1509a:0,1,2,3,4,5:114:106
v51_754:0,1,2,3,4,5:121:117
v51_754a:0,1,2,3,4,5:114:106
t20_cd:0,1:120:117
v20_cd:0,1:121:117
v50_1509:0,1,2,4,5:121:116
v40_1024:0,1,4,5:120:116
v10_384:2:121:118"

if [ -n "$STOCK" ]; then
    # Minimal config.h the autotools build would have generated.
    mkdir -p "$WORK/stock"
    echo '#define HAVE_BUILTIN_EXPECT 1' > "$WORK/stock/config.h"
    cc -O2 -ffp-contract=off -w -I"$WORK/stock" -I"$STOCK/include" -I"$STOCK/libdca" \
       -o "$WORK/stock_test" "$HERE/stock_test.c" \
       "$STOCK"/libdca/parse.c "$STOCK"/libdca/bitstream.c "$STOCK"/libdca/downmix.c -lm
fi

decode() {  # binary in out [args]; prints the result line, fails on errors
    local bin=$1 in=$2 out=$3; shift 3
    "$bin" decode "$in" "$out" "$@"
}
sum_of() { sed -E 's/.*checksum=(0x[0-9a-f]+).*/\1/' <<< "$1"; }

for line in $VECTORS; do
    IFS=: read -r v cols fdmin ffmin <<< "$line"
    echo "== $v"
    r=$(decode "$WORK/dts_test" "$WORK/$v.dts" "$WORK/${v}_f.f32") || fail "$v float decode errors"
    echo "$r"; sf=$(sum_of "$r")
    r=$(decode "$WORK/dts_test_d" "$WORK/$v.dts" "$WORK/${v}_d.f32" --raw) || fail "$v double decode errors"
    sd=$(sum_of "$r")
    decode "$WORK/dts_test_ds" "$WORK/$v.dts" "$WORK/${v}_ds.f32" --raw > /dev/null || true
    if [ -n "$STOCK" ]; then
        "$WORK/stock_test" "$WORK/$v.dts" "$WORK/${v}_s.f32" > /dev/null 2>&1 || true
        if cmp -s "$WORK/${v}_ds.f32" "$WORK/${v}_s.f32"; then echo "PASS double build bit-exact with stock libdca"
        else fail "$v double build differs from stock libdca"; fi
    fi
    for p in 16le 14be 14le; do
        [ -f "$WORK/${v}_$p.dts" ] || continue
        pf=$(sum_of "$(decode "$WORK/dts_test" "$WORK/${v}_$p.dts" "$WORK/${v}_${p}_f.f32" || true)")
        pd=$(sum_of "$(decode "$WORK/dts_test_d" "$WORK/${v}_$p.dts" "$WORK/${v}_${p}_d.f32" --raw || true)")
        if [ "$pf" = "$sf" ] && [ "$pd" = "$sd" ]; then echo "PASS $p packing decodes identically"
        else fail "$v $p packing: float $pf vs $sf, double $pd vs $sd"; fi
        if [ -n "$STOCK" ]; then
            "$WORK/stock_test" "$WORK/${v}_$p.dts" "$WORK/${v}_${p}_s.f32" > /dev/null 2>&1 || true
            cmp -s "$WORK/${v}_${p}_s.f32" "$WORK/${v}_ds.f32" && echo "PASS $p packing bit-exact with stock" \
                || fail "$v $p packing differs from stock libdca"
        fi
    done
    echo "-- float vs double (min $fdmin dB)"
    python3 "$AC3T/compare.py" "$WORK/${v}_f.f32" "$WORK/${v}_d.f32" --channels 6 --min-snr "$fdmin" | tail -7 || status=1
    for b in f d; do
        echo "-- $([ $b = f ] && echo float || echo double) vs ffmpeg (min $ffmin dB)"
        python3 "$HERE/pick_channels.py" "$WORK/${v}_$b.f32" "$WORK/${v}_${b}_pick.f32" "$cols"
        nc=$(awk -F, '{print NF}' <<< "$cols")
        python3 "$AC3T/compare.py" "$WORK/${v}_${b}_pick.f32" "$WORK/${v}_ref.f32" --channels "$nc" --min-snr "$ffmin" || status=1
    done
done
if [ -n "$STOCK" ]; then
    echo "== differential fuzz against stock libdca"
    python3 "$HERE/fuzz.py" "$WORK/dts_test_ds" "$WORK/stock_test" "$WORK" 3000 1 \
        "$WORK/v51_1509a.dts" "$WORK/v51_754.dts" "$WORK/v20_cd.dts" "$WORK/v10_384.dts" \
        "$WORK/v40_1024.dts" "$WORK/v50_1509.dts" || status=1
else
    echo "SKIP stock libdca comparison and fuzz (no checkout given)"
fi

# Dialogue normalisation (ETSI TS 102 114 table 5-20): VERNUM 7 gives
# -DIALNORM dB, VERNUM 6 gives -(16 + DIALNORM) dB, any other VERNUM none.
echo "== dialnorm"
for case in "7 10 -10" "6 5 -21" "5 9 0"; do
    read -r vn dn db <<< "$case"
    python3 "$HERE/patch_header.py" "$WORK/v51_754.dts" "$WORK/dn.dts" "$vn" "$dn"
    "$WORK/dts_test" decode "$WORK/dn.dts" "$WORK/dn_plain.f32" > /dev/null
    "$WORK/dts_test" decode "$WORK/dn.dts" "$WORK/dn_applied.f32" --dialnorm | sed -E 's/.*(dng_db=[0-9]+).*/VERNUM '"$vn"' DIALNORM '"$dn"': \1/'
    cmp -s "$WORK/dn_plain.f32" "$WORK/v51_754_f.f32" || fail "dialnorm fields changed the plain decode"
    python3 "$AC3T/scale_check.py" "$WORK/dn_plain.f32" "$WORK/dn_applied.f32" "$db" || status=1
done

# Scale factor adjustment (ADJ) applies to the code book in use; ffmpeg's
# decoder is the oracle (README.md).
echo "== scale factor adjustment against ffmpeg"
python3 "$HERE/patch_adj.py" "$WORK/v51_754.dts" "$WORK/adj3.dts" 3
"$FF" -v error -y -i "$WORK/adj3.dts" -f f32le "$WORK/adj3_ref.f32"
"$WORK/dts_test" decode "$WORK/adj3.dts" "$WORK/adj3_f.f32" > /dev/null || fail "ADJ vector decode errors"
python3 "$AC3T/compare.py" "$WORK/adj3_f.f32" "$WORK/adj3_ref.f32" --channels 6 --min-snr 112 || status=1
if [ -n "$STOCK" ]; then
    "$WORK/dts_test_ds" decode "$WORK/adj3.dts" "$WORK/adj3_ds.f32" --raw > /dev/null || true
    "$WORK/stock_test" "$WORK/adj3.dts" "$WORK/adj3_s.f32" > /dev/null 2>&1 || true
    cmp -s "$WORK/adj3_ds.f32" "$WORK/adj3_s.f32" && echo "PASS ADJ vector bit-exact with stock (compat build)" \
        || fail "ADJ vector differs from stock libdca"
fi

# Joint intensity: make_joint.py recodes a channel's upper subbands as joint
# copies of another channel; ffmpeg's decoder is the oracle (README.md).
echo "== joint intensity against ffmpeg"
for spec in "4 3 12 64" "1 2 8 75" "3 4 20 100"; do
    set -- $spec
    python3 "$HERE/make_joint.py" "$WORK/v51_754.dts" "$WORK/jt.dts" "$@"
    "$FF" -v error -y -i "$WORK/jt.dts" -f f32le "$WORK/jt_ref.f32"
    "$WORK/dts_test" decode "$WORK/jt.dts" "$WORK/jt_f.f32" > /dev/null || fail "joint $spec decode errors"
    echo "-- channel $1 from $2, subbands $3 up, scale index $4 (min 111 dB)"
    python3 "$AC3T/compare.py" "$WORK/jt_f.f32" "$WORK/jt_ref.f32" --channels 6 --min-snr 111 | tail -1 || status=1
    if [ -n "$STOCK" ]; then
        "$WORK/dts_test_ds" decode "$WORK/jt.dts" "$WORK/jt_ds.f32" --raw > /dev/null || true
        "$WORK/stock_test" "$WORK/jt.dts" "$WORK/jt_s.f32" > /dev/null 2>&1 || true
        cmp -s "$WORK/jt_ds.f32" "$WORK/jt_s.f32" && echo "PASS bit-exact with stock (compat build)" \
            || fail "joint $spec differs from stock libdca"
    fi
done

# Sum/difference decoding (C.3.5): SUMF, SUMS and AMODE 3 patched into
# vectors; ffmpeg's decoder is the oracle (README.md).
echo "== sum/difference against ffmpeg"
while read -r v cols flags; do
    python3 "$HERE/patch_flags.py" "$WORK/$v.dts" "$WORK/sd.dts" $flags
    "$FF" -nostdin -v error -y -i "$WORK/sd.dts" -f f32le "$WORK/sd_ref.f32"
    "$WORK/dts_test" decode "$WORK/sd.dts" "$WORK/sd_f.f32" > /dev/null || fail "$v $flags decode errors"
    python3 "$HERE/pick_channels.py" "$WORK/sd_f.f32" "$WORK/sd_p.f32" "$cols"
    echo "-- $v $flags (min 116 dB)"
    python3 "$AC3T/compare.py" "$WORK/sd_p.f32" "$WORK/sd_ref.f32" --channels "$(awk -F, '{print NF}' <<< "$cols")" \
        --min-snr 116 | tail -1 || status=1
    if [ -n "$STOCK" ]; then
        "$WORK/dts_test_ds" decode "$WORK/sd.dts" "$WORK/sd_ds.f32" --raw > /dev/null || true
        "$WORK/stock_test" "$WORK/sd.dts" "$WORK/sd_s.f32" > /dev/null 2>&1 || true
        cmp -s "$WORK/sd_ds.f32" "$WORK/sd_s.f32" && echo "PASS bit-exact with stock (compat build)" \
            || fail "$v $flags differs from stock libdca"
    fi
done <<'CASES'
v20_cd 0,1 --sumf
v20_cd 0,1 --amode 3
v20_cd 0,1 --amode 3 --sumf
v20_cd 0,1 --amode 1 --sumf
v20_cd 0,1 --amode 4 --sumf
v10_384 2 --sumf --sums
v51_754 0,1,2,3,4,5 --sumf
v51_754 0,1,2,3,4,5 --sums
v40_1024 0,1,4,5 --sumf --sums
v40_1024 0,1,2,4 --amode 7 --sumf --sums
v50_1509 0,1,2,4,5 --sumf --sums
CASES

# Damage fuzz of the shipped float decoder under AddressSanitizer and UBSan:
# each frame in an allocation of exactly its length plus the 4-byte slack.
echo "== sanitizer damage fuzz"
cc -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all -ffp-contract=off -Wall -Wextra \
   -o "$WORK/asan_fuzz" "$HERE/asan_fuzz.c" "${SRC[@]}" -lm
"$WORK/asan_fuzz" 1 8000 "$WORK/v51_1509a.dts" "$WORK/v51_754a.dts" "$WORK/v20_cd_14le.dts" \
    "$WORK/t20_cd_14be.dts" "$WORK/v51_1509_16le.dts" "$WORK/jt.dts" "$WORK/v10_384.dts" \
    "$WORK/v40_1024.dts" || fail "sanitizer damage fuzz"

# The committed bench vector must still decode to the checksum the device
# bench compares against (vectors/*.sum).
echo "== bench vector checksum"
BV="$HERE/vectors/bench_51_1509k.dts"
got=$("$WORK/dts_test" decode "$BV" | sed -E 's/.*checksum=(0x[0-9a-f]+).*/\1/')
want=$(cut -d' ' -f1 "$BV.sum")
if [ "$got" = "$want" ]; then echo "PASS bench vector: $got matches sidecar"; else fail "bench vector: $got != sidecar $want"; fi

# Stream layer (firmware/DSPi/codec_stream.c, shared with AC-3): IEC 61937
# type I and raw DTS CD carriers against a model built from direct decodes,
# at poll sizes 1 to 192 (README.md "Stream test model").
AC3="$HERE/../../firmware/DSPi/ac3"
cc "${CFLAGS[@]}" -Wno-unused-function -I"$AC3/.." -I"$AC3" -o "$WORK/stream_test" "$HERE/stream_test.c" \
   "$AC3"/../codec_stream.c "${SRC[@]}" "$AC3"/parse.c "$AC3"/bitstream.c "$AC3"/bit_allocate.c \
   "$AC3"/downmix.c "$AC3"/imdct.c "$AC3"/crc.c "$AC3"/ac3_decoder.c -lm
"$FF" -v error -y -f lavfi -i "$NOISY51" -t 0.3 -c:a ac3 -b:a 448k "$WORK/sw_51.ac3"
"$FF" -v error -y -f lavfi -i "${NOISY20/s=44100/s=48000}" -t 0.3 -c:a ac3 -b:a 192k "$WORK/sw_20.ac3"
st() { echo "-- $*"; "$WORK/stream_test" "$@" | tail -1 | grep -q PASS && echo PASS || fail "stream $*"; }
echo "== stream type I bursts"
for c in 1 7 48 192; do st --chunk "$c" "dts:$WORK/v51_1509a.dts"; done
st --chunk 192 "dts:$WORK/v40_1024.dts"
st --chunk 48 "dts:$WORK/v10_384.dts"
echo "== stream raw DTS CD, both parities (sync word 0 left, then right)"
for c in 1 7 48 192; do
    st --chunk "$c" pcm:3000 "cd:$WORK/v20_cd_14le.dts" pcm:5000
    st --chunk "$c" pcm:3001 "cd:$WORK/t20_cd_14le.dts" pcm:5001
done
echo "== stream switches: AC-3 to DTS to AC-3, PCM to DTS CD to PCM to DTS CD"
for c in 1 48 192; do
    st --chunk "$c" "ac3:$WORK/sw_51.ac3" "dts:$WORK/v51_1509a.dts:30" "ac3:$WORK/sw_20.ac3"
done
st --chunk 192 "ac3:$WORK/sw_20.ac3" "dts:$WORK/v40_1024.dts:12" "ac3:$WORK/sw_51.ac3"
st --chunk 48 pcm:2000 "cd:$WORK/v20_cd_14le.dts:20" pcm:15001 "cd:$WORK/t20_cd_14le.dts:20" pcm:3000
echo "== stream bursts then raw DTS CD, gaps of unaligned length (never played as PCM)"
for c in 1 48 192; do
    for g in 0 519 865 5001; do
        st --chunk "$c" "ac3:$WORK/sw_51.ac3" pcm:$g "cd:$WORK/v20_cd_14le.dts:12" pcm:3000
        st --chunk "$c" "dts:$WORK/v51_1509a.dts:12" pcm:$g "cd:$WORK/t20_cd_14le.dts:12" pcm:3001
    done
done
echo "== stream type I bursts carrying 14-bit frames"
for c in 1 192; do st --chunk "$c" pcm:301 "dts:$WORK/v51_754a_14be.dts" pcm:3000; done
echo "== stream faults: bad sync, Pd shorter than the header, DSYNC failure, missed DTS CD sync"
st --corrupt 10 "dts:$WORK/v51_1509a.dts"
st --badpd 10 --chunk 192 "dts:$WORK/v51_1509.dts"
st --dsync 10 "dts:$WORK/v51_1509a.dts"
st --dsync 10 --chunk 1 "dts:$WORK/v51_754.dts"
st --nosync 10 pcm:3000 "cd:$WORK/v20_cd_14le.dts"
st --nosync 10 --chunk 192 pcm:3001 "cd:$WORK/v20_cd_14le.dts"
echo "== stream reset mid-stream (type I, DTS CD confirmed and still pending, across a switch)"
st --reset 100 "dts:$WORK/v51_1509a.dts"
st --reset 4000 --chunk 1 "dts:$WORK/v51_1509a.dts"
st --reset 700 --chunk 7 pcm:3001 "cd:$WORK/v20_cd_14le.dts"
st --reset 38 pcm:3000 "cd:$WORK/v20_cd_14le.dts"
st --reset 30 --chunk 192 "ac3:$WORK/sw_51.ac3" "dts:$WORK/v51_1509a.dts:30" "ac3:$WORK/sw_20.ac3"
echo "== stream false DTS CD sync in PCM (one period of mute, no decode)"
for c in 1 48 192; do st --chunk "$c" fsync:20000; st --chunk "$c" fsync:20001; done

echo "== host timing (for curiosity only; the device bench is authoritative)"
"$WORK/dts_test" bench "$WORK/v51_1509a.dts" 20
[ $status = 0 ] && echo "ALL PASS" || echo "SOME CHECKS FAILED"
exit $status
