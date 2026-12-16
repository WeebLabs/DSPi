#!/bin/bash
# slice.sh SRC.s16 N OFFSET_FRAMES outdir: one ffmpeg and one afconvert ALAC packet per 352-frame slice
src=$1; n=$2; off=$3; out=$4; mkdir -p $out/ff $out/ap $out/s
for i in $(seq 0 $((n-1))); do
  dd if=$src of=$out/s/$i.s16 bs=1408 skip=$((off/352 + i)) count=1 2>/dev/null
  ffmpeg -v error -y -f s16le -ar 44100 -ac 2 -i $out/s/$i.s16 -c:a alac $out/ff/$i.caf
  ffmpeg -v error -y -f s16le -ar 44100 -ac 2 -i $out/s/$i.s16 $out/s/$i.wav
  afconvert -f caff -d alac $out/s/$i.wav $out/ap/$i.caf 2>/dev/null
done
