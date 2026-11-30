# dts_test

Host verification of the ported libdca DTS core decoder in
`firmware/DSPi/dts/` (Phase 4 of `Documentation/Features/ac3_dts_decoding_plan.md`).

## Running it

```
tools/dts_test/run.sh [libdca checkout] [workdir]
```

`run.sh` builds `dts_test` from the firmware sources with
`-O2 -ffp-contract=off`, the device's flags: in float as on the device, with
`-DDTS_REAL_DOUBLE`, which makes every `dts_real_t` a double as in stock
libdca, and in double with `-DDTS_STOCK_COMPAT`, which restores stock's
behaviour where the port deviates from it, for the stock proof only (see
"Deviations from stock"). It then generates vectors with ffmpeg's `dca` encoder and
runs every check below. Each check prints a PASS or FAIL line, and the script
exits non-zero on any failure. Without a libdca checkout the stock comparison
and fuzz print SKIP. With one (an unmodified tree holding `libdca/parse.c` and
`include/dca.h`), `stock_test.c` is built from the stock sources with a
minimal `config.h`.

Requirements: ffmpeg with the `dca` encoder, a C compiler, python3 (no numpy).

## Checks

1. **Tables, fast DCT and bit reader.** `dts_test tables` (all three builds)
   recomputes in C libdca's `pre_calc_cosmod()` (`cosmod_tables.h`) and the
   fast QMF's constants (`qmf_tables.h`), as doubles and as their float
   rounding. It also requires the FIR table in `qmf_tables.h`, which holds the
   coefficients in the order the FIR reads them, to equal stock's
   `tables_fir.h` entries or their exact negations. It decodes every bit string one bit longer than each Huffman
   code book's longest code with stock's `InverseQ()` search over
   `tables_huffman.h` and with the lookup tables in `huff_lut.h`, and requires
   the same value and length from both. It runs the bit reader's get and peek
   in all four packings against a reference bit list, 400 random streams, past
   the end of the readable words, with the overrun flag. In the shipped builds
   it compares the fast modulation with a long double matrix product on 32
   impulses and 2,000 random inputs: worst 3.8 epsilon x the inputs' L1 norm in
   float (stock's float matrix 1.2), 9.0 in double (stock's double matrix
   20.3, its cosine table being computed from unreduced arguments); limit 16.
   On the same inputs the straight-line `dca_dct3_16()` must equal a recursive
   copy of Lee's DCT-III bit for bit.
   Each generated header must also match its generator's fresh output.
2. **Bit-exact with stock libdca.** The compat double build with `--raw` must match
   stock libdca bit for bit on every output sample of every vector (float bit
   patterns, since stock's output is float), and on every block `fuzz.py`
   decodes from 3,000 mutated frames, and on the ADJ and joint vectors.
3. **Packings.** Each 16-bit big-endian vector is repacked by `repack.py` to
   16-bit little-endian and to 14-bit in both byte orders (14 bits per word,
   sign-extended into bits 15:14, as a DTS CD carries them). Every packing
   must decode to the same checksum in both shipped builds and match stock.
4. **Float against double.** The measured minimum per vector is 123.5 to
   127.3 dB. The ADPCM vectors (`*a`) measure about 115 dB, because the
   predictor feeds float rounding back into later samples. The thresholds
   date from before the fast QMF, which raised every non-ADPCM figure by 1.3
   to 4.7 dB, and were left as they were. Both builds are the shipped
   (non-compat) code.
5. **Against ffmpeg's decoder.** These checks use ffmpeg's channels in DSPi
   columns. 5.1 is L R C LFE Ls Rs in both, and the other layouts are picked
   by `pick_channels.py`. The measured minimum is 119.4 to 125.6 dB, and 108
   to 109 dB with ADPCM. Each threshold sits 2 to 5 dB under it.

The thresholds live in `VECTORS` in `run.sh`, one line per vector. Every
vector is one second from ffmpeg's `dca` encoder (`t` tones, `v` noisy
material, `a` with `-dca_adpcm 1`, `cd` 44.1 kHz stereo).

| Vector | Layout, rate | Float vs double (dB) | vs ffmpeg (dB) |
|---|---|---|---|
| `t51_1509` | 5.1, 1509 kbps | 121 | 117 |
| `v51_1509` | 5.1, 1509 kbps | 120 | 116 |
| `v51_1509a` | 5.1, 1509 kbps, ADPCM | 114 | 106 |
| `v51_754` | 5.1, 754 kbps | 121 | 117 |
| `v51_754a` | 5.1, 754 kbps, ADPCM | 114 | 106 |
| `t20_cd` | 2.0, 44.1 kHz, 1234.8 kbps | 120 | 117 |
| `v20_cd` | 2.0, 44.1 kHz, 1234.8 kbps | 121 | 117 |
| `v50_1509` | 5.0, 1509 kbps | 121 | 116 |
| `v40_1024` | 4.0, 1024 kbps | 120 | 116 |
| `v10_384` | 1.0, 384 kbps | 121 | 118 |

6. **Dialogue normalisation.** `patch_header.py` rewrites VERNUM and
   DIALNORM. The plain decode must not change. With `--dialnorm` the output
   must equal the plain decode at -10 dB (VERNUM 7, DIALNORM 10), at -21 dB
   (VERNUM 6, DIALNORM 5), and unchanged for VERNUM 5 (ETSI TS 102 114 V1.6.1,
   table 5-20).
7. **Bench vector.** `vectors/bench_51_1509k.dts` must still decode to the
   checksum in its `.sum` sidecar.
8. **Scale factor adjustment.** `patch_adj.py` sets every transmitted ADJ
   of `v51_754` to 3 (x1.4375). The decode must match ffmpeg to 112 dB
   (measured 114.4).
9. **Joint intensity.** `make_joint.py` recodes one channel's upper subbands
   as joint copies of another channel, for three channel pairs, start
   subbands and scale indices. Each decode must match ffmpeg to 111 dB on
   every channel (measured 113.2 to 126).
10. **Sum/difference.** `patch_flags.py` sets SUMF, SUMS or AMODE 3 on the
    stereo, mono, 4.0 (also recast as AMODE 7), 5.0 and 5.1 vectors, 11
    cases. Each decode must match ffmpeg to 116 dB (measured 118.8 to 126).
11. **Sanitizer damage fuzz.** `asan_fuzz.c`, built with AddressSanitizer and
    UBSan, damages random frames after the sync word (bit flips, byte
    overwrites, 8-byte bursts) on eight vectors including 14-bit, 16-bit
    little-endian, ADPCM and joint intensity ones. Each frame goes into an
    allocation of exactly its header's length plus the 4-byte slack and is
    decoded as `codec_stream.c`'s `dts_begin` and `dts_block` do, with the
    decoder kept across frames. It must finish with no sanitizer report and
    no non-finite output (64,000 frames, about 3 s).

The decode harness alternates two block buffers and fills each with NaN
before every block. Any sample `dts_decoder_block()` leaves unwritten breaks
the checksum. That includes rows past the frame's channels, which it must
zero, and a NaN anywhere also counts as an error.

## Deviations from stock (`DTS_STOCK_COMPAT`)

The shipped decoder departs from stock libdca in six places. `-DDTS_STOCK_COMPAT`
restores stock in all of them, and only the bit-exact proof build uses it.

- **Step sizes.** Stock scales subband samples by two-digit decimals
  (`lossy_quant_d`). ETSI TS 102 114 annex D.2 defines them as 20-bit
  fractional codes (step x 2^22), which the port uses, exact in float. For
  abits 22 to 26 stock is up to 0.13 % low, which limited agreement with
  ffmpeg to 57 dB on tones.
- **Scale factor adjustment.** Stock indexes the adjustment by the selected
  Huffman table (`scalefactor_adj[ch][sel]`), as does the spec's own
  pseudo-code (clause 5.6). The spec text (clause 5.4.3, ADJ, table 5-27)
  ties ADJ to the code book of each ABITS, and ffmpeg indexes it that way.
  With every ADJ set to 1 to 3, the port matches ffmpeg to 113.6 dB or
  better and stock's indexing to 12.9 to 42 dB.
- **Transient code books b and c.** Stock's search assumes each table is
  sorted by code length, which those two are not, so it never matches their
  1- and 2-bit codes and loses sync. The port decodes them correctly.
- **Joint intensity.** Stock reads the joint scale factors and discards
  them, so a joint-coded channel loses its upper subbands. The port copies
  the source channel's subband samples scaled by annex D.3 (clause C.3.4)
  before synthesis.
- **Synthesis.** Stock's cosine modulation is two 16 x 16 matrix products
  per 32-sample step. The port computes the same 16-point DCT-IV through an
  8-point complex FFT between two rotations, and the 16-point DCT-III by
  Lee's recursion (unrolled, bit-identical to the recursive form), with the output divisor folded into the history weights.
  The FIR sums each output's eight taps in history slot order, which is a
  rotation of stock's tap order that changes with every step. Both change
  rounding only (see check 1). Against the decoder before the slot order, the
  float build differs by at most 2.4e-7 (142 dB or better on every channel of
  every vector).
- **Sum/difference.** Stock ignores SUMF, SUMS and AMODE 3. The port undoes
  them on the decoded rows (L = L + R, R = L - R, and likewise Ls and Rs,
  clause C.3.5). Synthesis is linear, so this equals the clause's butterfly
  on subband samples. ffmpeg does the same with unit scale, also for AMODE 1
  and 4 with SUMF, and leaves mono and a single surround alone. AMODE 5 and 6
  keep the coded pair, because no three-channel vector can be made to verify
  them.

## Output scale

libdca's output is already at DSPi full scale (1.0). Against the encoder's
source signal, ffmpeg's decode has a gain of 1.0000 to 1.0002, and so has
ours with the spec step sizes (stock's decimal steps gave 0.9987 on 1509 kbps
tones). The LFE agrees with ffmpeg to 122 dB. `DTS_OUTPUT_NORM` in
`dts_decoder.c` is therefore 1.0, and the block multiply runs only when
dialnorm is applied. `--raw` skips that multiply.

## Coverage

ffmpeg's encoder exercises only part of the syntax. The vectors cover all four
packings, amodes 0, 2, 8 and 9, LFE at 64x interpolation, bit allocation
codebooks 0 to 4 and 6, transient codebook 0, quantisation codebook selects 0
to 6 on Huffman codes (abits 1 to 10), block codes (abits 1 to 7), direct
codes (abits 8 to 26), and ADPCM with history.

`fuzz.py` reaches more. It flips random bits in single frames and decodes each
with the port and with stock from a fresh state. Every block the port accepts
must match stock bit for bit, and a block the port rejects (failed DSYNC,
out-of-range field) ends that frame's comparison. Measured with an
instrumented scratch copy over 11,818 accepted frames, the verified blocks
added LFE at 128x interpolation, the perfect-reconstruction QMF,
`predictor_history` 0, downmix and dynamic range fields, timestamp and
auxiliary data, frames of 2 to 9 subframes, transient codebooks 1 and 2 with
transients and second scale factors, joint intensity, VQ high-frequency
subbands, scale factor codebooks 2 and 7, nonzero scale factor adjustment and
amode 3.

Still **not covered** by either: header CRC words, `aspf`, lossless step
sizes, one subsubframe per subframe, bit allocation codebook 5, scale factor
Huffman codebooks 0, 1, 3 and 4, transient codebook 3, joint scale factors
other than the 6-bit form, and amodes 1 and 4 to 7. Those paths keep stock's code and are checked
by review only.

The fuzz runs the `DTS_STOCK_COMPAT` build, so it proves the port's
restructuring against stock. The deviations above are checked against ffmpeg
instead (checks 8 to 10), apart from the transient tables, which no ffmpeg
vector uses.

## Device bench vector

`vectors/bench_51_1509k.dts` holds frames 16 to 23 of the noisy 5.1 source
at 1509 kbps with `-dca_adpcm 1`, 16-bit big-endian, cut with
`gen_bench_frames.py --extract`. `gen_bench_frames.py <vector> <out.h>` embeds
it with its checksum for a bench build. To change it, write the new file, run
`dts_test decode <file>` and store the printed checksum in `<file>.sum`.

The `DSPI_AC3_BENCH` firmware build embeds it at build time (a CMake custom
command runs `gen_bench_frames.py` into `dts_bench_frames.h`) beside the
AC-3 vector. Configure and flash the bench build as in
`tools/ac3_test/README.md` ("Device bench"), then run:

```
tools/ac3_test/bench_poll.py --codec dts --passes 50
```

The device decodes the eight frames with the firmware's decoder union and
its own ADPCM history, plain (no dialnorm, as `dts_test decode` without
flags), and checksums the first pass's interleaved DSPi-order output exactly
as `decode_stream()` here does, so `checksum OK` means the device decode is
bit-identical to the host float build. The real-time share is per 512-sample
frame at 48 kHz (10.7 ms). Compile-verified only so far (2026-11-29).

## Stream test model

`stream_test` runs `firmware/DSPi/codec_stream.c` the way `spdif_input.c`
does: the detector and capture per word, then the drain (or a skip while not
decoding), then the service's decode gating, resets and one DTS block per
call. The carrier is built from segments: random PCM, a PCM run with one
false DTS CD sync, AC-3 bursts (period 1536), DTS type I bursts (period 512)
and raw DTS CD frames (1024 words each, the sync word on either subframe
parity depending on the words before it).

```
stream_test [options] SEG...
  SEG: pcm:W (W random words), fsync:W (W random words with one DTS CD sync
       in the middle), ac3:FILE, dts:FILE (type I bursts from a big-endian
       16- or 14-bit file), cd:FILE (raw DTS CD from a 14-bit little-endian
       file); a trailing :N on a file segment keeps its first N frames
  --chunk N    frames per simulated poll (default 48, at most 192)
  --reset P    reset the stream in the service after poll P
  --corrupt F  break frame F's sync (header check must reject it)
  --badpd F    shorten burst F's Pd below the header's frame size
  --dsync F    flip one bit so block 1 of frame F fails its DSYNC check
  --nosync F   remove frame F's DTS CD sync (missed frame)
  --dump FILE  write the output (float32, six channels interleaved)
```

Every frame that begins plays its direct decode (fresh decoder per segment)
from its anchor plus its delay, 1536 frames for AC-3 and 768 for DTS, until
the next frame that begins starts. A frame of the other codec cuts the
current one even before it is queued (or confirmed), because both decoders
share one state. At such a switch the old frame's last block, cut short, may
lose its buffer to the new frame's first block, so its samples may be +0.0
(reported as `stub_zero`). Type I and raw DTS CD frames never share decoder
history.
`--corrupt` and `--badpd` frames are rejected and play nothing. `--dsync`
flips the first bit, searching back from the end of the frame, that leaves
block 0 identical and fails block 1's DSYNC check, so block 1 plays silence.
`--nosync` removes a DTS CD sync, so that frame is never captured. After any
of these, values are compared only up to the faulted frame's window end,
because the decoder history no longer matches the direct decode. A reset
silences everything from that poll. The first frame whose capture starts
later plays from a fresh decoder. Gaps, absent channels and silence must be
exact +0.0, and drained output starts as NaN so an unwritten sample fails.
The test also requires that a DTS CD is muted from its first sync through its
last window, that a false sync holds the detector's mute for exactly 512
frames and never decodes (the firmware's poll also zeroes the frame before
the hold engages, so the output mute is 513 frames; the test does not model
that),
that no frame inside a bitstream segment is ever neither muted nor decoded
(`leaked`, which would play as PCM noise), and that no block is late and no
frame is dropped at any poll size up to 192.

## Host timing

`dts_test bench <file> [passes]` times the decode twice: with the checksum
and interleave, as `ac3_test bench` does, and decode only. Host numbers are
for comparison only. The device bench is authoritative. The host compiler
vectorises stock's matrix products with NEON, which the M33 does not have,
so for kernel comparisons build with `-fno-vectorize -fno-slp-vectorize`.

## Using the decoder in another host test

```
cc -O2 -ffp-contract=off -I firmware/DSPi test.c \
   firmware/DSPi/dts/parse.c firmware/DSPi/dts/bitstream.c \
   firmware/DSPi/dts/qmf.c firmware/DSPi/dts/dts_decoder.c -lm
```

Include `dts/dts_decoder.h`. The AC-3 sources can be linked into the same
binary, because both decoders define `decode_scratch` weak.

## Files

- `dts_test.c`: decode, table check and host timing.
- `stock_test.c`: the same decode on unmodified libdca.
- `repack.py`: 16-bit big-endian to the other three packings.
- `pick_channels.py`: DSPi columns for an ffmpeg layout.
- `patch_header.py`: VERNUM and DIALNORM rewrite for the dialnorm check.
- `patch_adj.py`: ADJ rewrite for the scale factor adjustment check.
- `make_joint.py`: joint intensity recoding for the joint check.
- `patch_flags.py`: SUMF, SUMS and AMODE rewrite for the sum/difference check.
- `gen_cosmod_tables.py`: regenerates `firmware/DSPi/dts/cosmod_tables.h`.
- `gen_qmf_tables.py`: regenerates `firmware/DSPi/dts/qmf_tables.h`.
- `gen_huff_lut.py`: regenerates `firmware/DSPi/dts/huff_lut.h` from
  `tables_huffman.h`.
- `asan_fuzz.c`: the sanitizer damage fuzz.
- `gen_bench_frames.py`: cuts and embeds the bench vector.
- `vectors/`: the bench vector and its checksum sidecar.
- `stream_test.c`: the stream layer test over type I, raw DTS CD and codec switches (see "Stream test model").
