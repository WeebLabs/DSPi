# ac3_test

Host verification and device bench for the ported liba52 AC-3 decoder in
`firmware/DSPi/ac3/` (Phase 1 of `Documentation/Features/ac3_dts_decoding_plan.md`).

## Host verification

```
tools/ac3_test/run.sh [workdir]
```

Builds `ac3_test` from the firmware sources with `-ffp-contract=off` (the
device build uses the same flag, so both round identically), checks the
generated IMDCT tables against a recomputation, generates AC-3 vectors with
ffmpeg's encoder, decodes them with both decoders and compares them with
`compare.py`. Tones agree with ffmpeg to 75 dB and better. Noisy sources only
agree to 25 to 45 dB because each decoder substitutes its own random dither
for zero-bit mantissas, so those vectors use a loose threshold and are checked
bit-exact against upstream instead:

```
git clone https://code.videolan.org/videolan/liba52.git /tmp/liba52
tools/ac3_test/run_stock.sh /tmp/liba52 [workdir]
```

`run_stock.sh` compiles the unmodified liba52 and compares every output float
bit for bit. Needs the vectors from a previous `run.sh` in the same workdir.

Requirements: ffmpeg, a C compiler, python3 (no numpy).

## Device bench

Configure a bench build (RP2350 only):

```
cmake -S firmware -B build-rp2350-ac3bench -DPICO_BOARD=pico2 -DPICO_PLATFORM=rp2350-arm-s -DCMAKE_BUILD_TYPE=Release -DDSPI_AC3_BENCH=ON -DDSPI_AC3_RAM_HOT=1
cmake --build build-rp2350-ac3bench
```

`DSPI_AC3_RAM_HOT` is 0 (XIP only), 1 (kernels in RAM, the default and the Phase 2 choice) or 2 (kernels and block parser in RAM). `DSPI_AC3_OPT` sets the
decoder's optimisation level (default `-O2`). The build embeds
`vectors/bench_51_640k.ac3` (eight 5.1 frames at 640 kbps, the worst-case
bitrate) and the checksum from its `.sum` sidecar.

Flash the UF2, then:

```
tools/ac3_test/bench_poll.py --passes 50
```

The run blocks the main loop for its duration (about 0.5 s at 50 passes) and
reports microseconds per frame, the header/block split, the share of one core
that real-time decode would take at 48 kHz, and whether the device decode
matched the host checksum. Needs pyusb, as `tools/dspi_poke` does. Measured 2026-10-22: 10.9 % of one core at 307.2 MHz with the kernels in RAM; see the architecture doc for the full table.

The same build also embeds the DTS core bench vector
(`tools/dts_test/vectors/bench_51_1509k.dts`) and times it with
`bench_poll.py --codec dts`, which sends the codec in wIndex (0 AC-3, 1 DTS).
The result grew from 44 to 48 bytes by appending the codec, blocks per frame
and frame samples, so the script still reads firmware from before the DTS
bench. `ram_hot` reports `DSPI_DTS_RAM_HOT` for a DTS run. The DTS run is
compile-verified only (2026-11-29).

## Stream test model

`stream_test` builds the expected output from direct decodes and requires it
bit for bit. Burst f anchored at carrier frame A plays its 1536 decoded
frames from A + 1536, and the next decoded frame's window cuts it where that
window starts. A rejected frame (`--corrupt`, `--pcerr`) plays nothing, so
its window is silent, and comparison stops after it because the direct
decode's dither and overlap history no longer match. A stall longer than the
lead stops comparison at the stall for the same reason. A reset (`--reset P`)
silences everything from that position; frames whose `Pd` arrives after it
play from a fresh decoder, modelled by a direct decode starting at that
frame. Gaps, absent channels (a 2/0 frame has no C, LFE, Ls or Rs) and
rejected windows must be exact +0.0.

`--shift F:-D` makes burst F arrive D frames early, so its window overlaps
frame F-1. With two block buffers, block 0 of frame F is decoded on time,
and the output must match exactly, when D <= 257 - chunk (it takes the
buffer frame F-1's block 4 frees) or 256 <= D <= 513 - 2 x chunk (frame
F-1's block 5 is cut away entirely and its buffer is reused). Otherwise the
block can be late: each affected sample may then also be silence or frame
F-1's continuation, at least one block must count late, and every other
sample is still exact. Shifts past about 512 - 2 x chunk overflow the two
frame slots and drop a frame at capture, which the model does not cover.
`--shift F:+D` leaves a D-frame silent gap before frame F.

`run.sh` also builds a 5.1, 2/0, 5.1 concatenation (`layout.ac3`) to check
the per-block channel mapping across layout changes. The decode harness
alternates two block buffers and fills each with NaN before decoding into
it, so any sample `a52_block()` leaves unwritten breaks the checksum.

## Files

- `ac3_test.c`: decode, table check and host timing.
- `stream_test.c`: wraps an .ac3 file into an IEC 61937 carrier and runs the firmware stream layer (`firmware/DSPi/codec_stream.c`, shared with DTS) against a model built from direct decodes; options `--swap`, `--chunk N`, `--stall N`, `--corrupt N`, `--pcerr N`, `--shift F:D`, `--reset P`, `--dump FILE` (see the file header and "Stream test model" below).
- `compare.py`, `strip_channels.py`: float32 comparison helpers.
- `gen_imdct_tables.py`: regenerates `firmware/DSPi/ac3/imdct_tables.h`.
- `gen_bench_frames.py`: embeds the bench vector at build time.
- `stock_test.c`, `run_stock.sh`: bit-exact check against upstream.
- `vectors/`: the committed bench vector and its checksum sidecar. To change
  it, write the new file, run `ac3_test decode <file>` and store the printed
  checksum in `<file>.sum`.
