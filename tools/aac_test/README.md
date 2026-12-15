# aac_test

Host verification of the AAC-LC decoder and LATM parser in `firmware/DSPi/radio/`
(`aac_dec.c`, `aac_dec.h`, `aac_latm.c`, `aac_tables.h`). This is Phase 1 of
`Documentation/Features/wifi_bluetooth/bluetooth_aac_plan.md`. Only the RP2350 bench image built
with `-DDSPI_AAC_BENCH=ON` compiles them (Phase 2, see "Firmware bench" below).

```
tools/aac_test/run.sh [workdir]
```

It ends in `ALL PASS` or a `FAILED:` list. It takes about 35 s and needs `cc`, `python3`,
`/usr/bin/afconvert` (macOS) and `ffmpeg`. `arm-none-eabi-gcc` is optional. When present, the
decoder is also compiled for the Cortex-M33 and checked for double-precision code.

## What it proves

- **Tables.** Every codeword of the 11 spectral books and the scalefactor book decodes through the
  compact multi-level tables to the right values and length.
- **Reference match.** Each vector is decoded raw and compared with FFmpeg's native decoder
  (`ffmpeg -f f32le`, rounded to PCM16). The gate is 1 LSB on every sample. Vectors come from three
  sources.
  - Apple's encoder (`afconvert`, the one iPhones use): 256 and 128 kbit/s, CBR and VBR,
    44.1 and 48 kHz, mono and stereo.
  - FFmpeg's encoder with TNS, intensity stereo, PNS and M/S turned on.
  - A seeded synthetic writer in `aac_test.c`. It writes random valid frames with every tool,
    including pulse data (no encoder at hand emits it), KBD windows, all window sequences and
    groupings, split-window CPEs, DSE and FIL elements.
- **LATM.** Every frame is also wrapped in LATM and decoded through `aac_latm_parse()`. The output
  must equal the raw decode bit for bit. Three header forms rotate: the iPhone's captured header
  (`47 FC 00 00 B0 90 80 03 00`, which the writer reproduces byte for byte), `useSameStreamMux`
  (1-bit header, so the payload is not byte aligned), and audioMuxVersion 0 with other data and a
  CRC byte.
  Every LATM parse is repeated with the StreamMuxConfig compare off (`smc_n` 0), and the result,
  bit position and parser state must match; truncation runs each cut again with a parser that has
  already accepted that frame's config.
- **PNS.** The test build seeds the decoder's noise generator as FFmpeg seeds its own and keeps both
  channels' noise independent, as FFmpeg does. PNS frames then match within 1 LSB too, so no band is
  excluded. Correlated noise under `ms_used` (14496-3 4.6.13.3) is not in FFmpeg. It is checked
  separately: the right channel's band must be the left channel's vector times one gain.
- **Coverage.** The decoder counts each tool it uses (`AAC_DEC_STATS`). The run fails if any tool
  was never exercised. The counters name the vectors that hit each tool.
- **Robustness.** Records split across a ring end at every byte offset decode identically to the
  linear decode. Records cut at every length are all rejected. 600,000 corrupted records (bit
  flips, random bytes, cuts, garbage, in plain and wrapped buffers) run under ASan and UBSan.
  Truncation and fuzz use exact-size heap buffers, so any overread trips ASan.
- **Refusals.** CCE, LFE, PCE, SBR fill payloads, prediction, gain control, SCE in a stereo
  stream, HE-AAC and PS object types, explicit and backward-compatible SBR signalling, 960-sample
  frames, more than one subframe, program or layer: each returns an error, never audio.
- **`codec_dec` hand-over.** `handover_test.c` runs the committed AC-3, DTS and Apple VBR bench
  vectors through one `CodecDecoder` union in the order S/PDIF, AAC, S/PDIF and back, applying the
  `codec_owner.h` rule at each claim. Every decode after a hand-over must equal the clean-union
  decode bit for bit; the AC-3 and DTS ones are also the device bench `.sum` checksums. DTS is
  restarted over AAC tables with its cached-filter flags forced to every value. Built with ASan
  only, because liba52's bit reader shifts signed values and UBSan stops on it.

## Firmware bench

`vectors/` holds the two Apple 256 kbit/s vectors (constrained VBR and CBR, 44.1 kHz stereo, 347
frames each) that the `DSPI_AAC_BENCH` image embeds, each with a `.sum` sidecar. The firmware build
runs `gen_bench_frames.py`, which rewraps every frame in the iPhone's LATM form and refuses to
proceed unless its records hash to the value in the sidecar. `aac_test --bench-sum <vector> <out>`
writes the sidecar: the record hash and the FNV-1a checksum of the PCM16 the device must produce,
decoded stepwise from a RAM copy of the tables with output in runs of 64 pairs. `run.sh` checks the
committed sidecars against a fresh host decode. Expected checksums: VBR `0xe6925cb3`, CBR
`0xc99f9148`.

## Cortex-M33 kernels

The device build replaces the spectral Huffman read, the TNS filter, the transform and the two-term
windowing with `firmware/DSPi/radio/aac_dec_m33.S`. `m33_check.sh` (run by `run.sh` when
`arm-none-eabi-gcc` and `qemu-system-arm` are installed) builds the decoder with those kernels, runs
it under `qemu-system-arm -M mps2-an505`, and compares every frame's result and PCM byte for byte
with the host C path: nine vectors plus 300 corrupted frames, records placed in a 4 KB ring so the
bit reader wraps, and output runs of random length. `-DAAC_NO_ASM` forces the C path on the device.

To time the decoder on a Pico 2 (no radio needed), build and flash the bench image, then run
`tools/aac_test/bench_poll.py --passes 3` with a Python that has pyusb.

```
cmake -S firmware -B build-rp2350-aacbench -G "Unix Makefiles" -DPICO_PLATFORM=rp2350-arm-s \
  -DPICO_BOARD=pico2_w -DCMAKE_BUILD_TYPE=Release -DDSPI_AAC_BENCH=ON
cmake --build build-rp2350-aacbench
```

## TNS constants

FFmpeg's TNS coefficient tables are printed to 8 decimals. Ours are computed from the standard's
formula. With realistic parcors this never shows. With random order-12 filters at parcors of
+-0.78, a synthetic stream differed by up to 4 LSB at 28,000 amplitude. The same stream built
against FFmpeg's rounded constants matched within 1 LSB, so the excess is the reference's rounding.
The synthetic writer therefore keeps parcors within +-0.43, as encoders do.

## Tables and provenance

`gen_tables.py` writes `firmware/DSPi/radio/aac_tables.h` and `tools/aac_test/aac_enc_tables.h`.

- **Taken from the standard's tables:** the spectral Huffman codes and lengths (books 1 to 11), the
  scalefactor Huffman codes and lengths, the 44.1 and 48 kHz scalefactor band offsets (long and
  short), and the TNS maximum band counts. The source is FFmpeg n7.1.1
  `libavcodec/aactab.c`, which reproduces ISO/IEC 14496-3. It was fetched from
  `https://raw.githubusercontent.com/FFmpeg/FFmpeg/n7.1.1/libavcodec/aactab.c`, sha256
  `358c2fcc7df9144364a99825cdb8f555b4633719d64105119bc88bd0f1129042`. The generator reads only these
  arrays. It checks that each book is a complete prefix code and that every codeword decodes back
  through the emitted table. No FFmpeg code is used.
- **Computed by the generator:** sine and KBD windows (alpha 4 long, 6 short), the quarter-wave
  sine table, x^(4/3) for 0 to 127, and the TNS coefficient maps (14496-3 4.6.9.3). The TNS maps
  are cross-checked against FFmpeg's, which hold the same values negated.

To regenerate, or to have `run.sh` confirm the committed headers match the source:

```
curl -sfL -o tools/aac_test/build/aactab.c \
  https://raw.githubusercontent.com/FFmpeg/FFmpeg/n7.1.1/libavcodec/aactab.c
shasum -a 256 tools/aac_test/build/aactab.c
python3 -I tools/aac_test/gen_tables.py tools/aac_test/build/aactab.c \
  firmware/DSPi/radio/aac_tables.h tools/aac_test/aac_enc_tables.h
```

`run.sh` regenerates into its workdir and compares whenever `build/aactab.c` exists or `AACTAB_C`
names a copy.
