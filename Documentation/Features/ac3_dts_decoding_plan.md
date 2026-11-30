# DSPi AC-3 / DTS Bitstream Decoding Plan

*Version 0.7, 2026-11-29 (last updated 2026-11-30: landing note on 1.1.7 and the low output latency open item). Phases 0 to 3 implemented on branch `ac3-dts-decode`; host-verified and smoke-tested on hardware without an AC-3 source. RP2350 only. Protocol in `ac3_decoding_spec.md`. Version 0.6 narrowed DTS to 512-sample frames (IEC 61937 type I and raw DTS CD streams) and corrected the DTS delay. Version 0.7 records the measured AC-3 cost after the in-place decode and the DTS port design (sections 7 to 9, Phase 4).*

This document records the practicality assessment, the cost estimates and the phased plan for decoding AC-3 and DTS core bitstreams received on the S/PDIF input. It is a plan, not a protocol specification. Command byte layouts, notify packet formats and preset fields are decided in Phase 3 and will be written into a separate spec at that point.

**Landed on 1.1.7 (2026-11-30).** The branch was merged onto the 1.1.7 release line, which had replaced the 1.1.6 opcodes with the paged vendor protocol and taken the branch's persistence numbers. The commands were renumbered: `REQ_AC3_CONFIG` (0x02) is `INPUT.DECODE_CONFIG` (0x0360), `REQ_GET_SPDIF_BITSTREAM_STATUS` (0xCF) is `INPUT.SPDIF_RX_BITSTREAM_STATUS` (0x0328), and `REQ_AC3_BENCH` (0x9F) is `DIAG.AC3_BENCH_RUN` / `DIAG.AC3_BENCH_RESULT` (0xF060 / 0xF061). Wire V33 became V37, slot V40 became V44 and directory V23 became V27. Notify event 0x0E and every byte layout are unchanged. The text below keeps the branch-era numbers; `ac3_decoding_spec.md` has the current ones.

**Open item (2026-11-30): low output latency options.** 1.1.7 added output latency options of 0.67, 1, 2 and 3 ms, whose rings hold 333, 667, 1,000 and 2,000 us beyond one input batch at 48 kHz. A decode slice cannot be split and runs about 1.1 to 1.8 ms for two AC-3 blocks or 0.9 to 1.3 ms for one DTS block, so every option below 4 ms should be expected to underrun while a bitstream decodes. This is unmeasured on hardware. Possible remedies: resolve the low options upward to 4 ms while a bitstream decodes, with a ring re-anchor at decode start and stop, or decode one AC-3 block per call, which halves the AC-3 slice but leaves the 0.67 ms and 1 ms options short.

---

## 1. Summary

AC-3 decoding is practical on RP2350. The estimated cost is 7 to 12 % of core 0 at 307.2 MHz and about 20 KB of new RAM. DTS core decoding is feasible but costs roughly twice the CPU, so it follows AC-3. Its state overlays the AC-3 state, so it adds little RAM (section 7). DTS support is limited to 512-sample frames, which covers DVD, DTS CD and the core a Blu-ray player sends over optical. RP2040 is excluded. It has no FPU and about 45 KB of free RAM, and core 0 already runs the Q28 pipeline sample by sample.

The decoder runs as sliced background work on core 0's main loop, the same way the spectrum analyser FFT does. Decoded 5.1 audio enters the pipeline as six ordinary input channels with a fixed delay anchored to the IEC 61937 burst start. The receiver, the soft VCXO and the output path are untouched.

The CPU figures are estimates from operation counts. Phase 1 measures them on hardware before any integration work is spent.

## 2. What S/PDIF can carry

A bitstream on S/PDIF is an IEC 61937 data burst. The carrier is an ordinary two-channel 16-bit PCM frame stream at the audio rate. The payload sits in the top 16 bits of each 24-bit subframe word. A burst starts with a four-word preamble.

| Word | Name | Value |
|---|---|---|
| 0 (left) | Pa | 0xF872 |
| 1 (right) | Pb | 0x4E1F |
| 2 (left) | Pc | burst info; bits 4:0 = data type, bit 7 = error flag |
| 3 (right) | Pd | payload length in bits, for AC-3 and DTS core alike |

Relevant data types are 1 (AC-3), 11 (DTS type I, 512-sample burst), 0 (null) and 3 (pause). DTS types II and III (data types 12 and 13, 1024 and 2048-sample bursts) are not supported and stay muted. They are long-frame, low-bitrate modes that DVD, DTS CD and Blu-ray core streams do not use. Bursts repeat at exactly the frame length in carrier samples, so an AC-3 burst repeats every 1536 frames and the payload occupies the first part of each period, with zero stuffing after it. At 640 kbps the AC-3 payload is 2560 bytes, which is about 42 % of the period.

Only AC-3 (up to 640 kbps) and DTS core (up to 1509 kbps) travel this way. E-AC-3, TrueHD, DTS-HD and DTS:X are HDMI-only. DTS 96/24 and DTS-ES decode as their 48 kHz 5.1 core. AC-3 at 32 kHz would need receiver support for that rate and is out of scope.

The channel-status non-audio bit (byte 0, bit 1) is set by most but not all sources. Detection must use the preamble, with the status bit as a confirming hint only.

### DTS CD streams have no preamble

A DTS music CD is an ordinary 44.1 kHz audio CD whose PCM samples are the DTS frames, packed 14 bits to each 16-bit word. A CD transport sends it unchanged, so there is no Pa/Pb, no Pc/Pd and no non-audio bit. Each frame is 512 stereo samples, 2048 bytes, which is exactly one frame period with no stuffing. It starts with the 14-bit little-endian sync word, which appears on the carrier as three consecutive 16-bit words.

| Word | Value | Mask |
|---|---|---|
| 0 | 0x1FFF | 0xFFFF |
| 1 | 0xE800 | 0xFFFF |
| 2 | 0x07F0 | 0xFFF0 |

That is a 44-bit match, so a false hit on real PCM is negligible, and a second sync exactly 512 carrier frames later confirms the stream. Some DVD players wrap a DTS CD in type I bursts instead, which the preamble path already covers.

## 3. Current hazard

When a bitstream arrives today the firmware plays it as PCM. That is full-scale noise on every output. Phase 0 fixes this on its own and should ship before any decoder exists.

## 4. Receiver and pipeline fit

- The S/PDIF receiver already delivers bit-exact 24-bit words (`(word & 0x0FFFFFF0) << 4` in `spdif_input_poll()`), so the 16-bit payload is `(word >> 12) & 0xFFFF`. Channel status is readable through `spdif_rx_get_c_bits()`.
- The soft VCXO trims the sys PLL to the carrier. Decoded samples map one-to-one onto carrier samples, so the rate logic needs no change and `process_input_block()` keeps receiving the carrier's sample count.
- `active_input_channel_count()` gains a case for decoded S/PDIF returning 6. The channel order is L, R, C, LFE, Ls, Rs in inputs 0 to 5. A 2/0 AC-3 stream delivers L and R only, with inputs 2 to 5 zeroed, so a matrix configured for stereo keeps working.
- Transitions between PCM and bitstream, and between 2 and 6 active inputs, change the input delay. They must go through the existing input resync path, the same one an input source switch uses, so output slot alignment is never at risk. All decoded channels pass through one ring with one delay, so they are aligned with each other by construction.

## 5. Where the decoder runs

Core 1 is owned outright by the sigma-delta modulator whenever the PDM sub output is enabled (`derive_core1_mode()`), and 5.1 users plausibly run a sub. Core 1 is therefore not the home for the decoder.

Core 0's main loop already runs the RTA FFT as sliced work, and the S/PDIF poll batches input in about 1 ms granules against a multi-hundred-frame output cushion. The decoder decodes one 256-sample AC-3 block per main-loop pass, about 0.5 ms at 307.2 MHz, which fits inside that cushion. Decode time is metered separately from `cpu0_load`, with a busy-microseconds-per-second counter like the RTA's.

Core 1 gap-filling in EQ-worker and idle modes remains a later optimisation, not part of this plan.

## 6. Scheduling and latency

The whole frame is buffered before decoding starts, so decoding is just-in-time against a fixed anchor.

- The deframer records the carrier sample position of each Pa as the frame's anchor.
- Decoded sample `i` of frame N is played at `anchor_N + delay + i`. For AC-3 `delay` is one burst period, 1536 frames.
- DTS cannot use one period. At 1509 kbps the payload fills 98 % of the 512-frame period, and a DTS CD frame fills all of it, so a frame is only complete as the next one starts. The DTS delay is the period plus the decode lead, 768 frames, which keeps two frame slots sufficient. The slot arithmetic is re-checked at port time.
- Block k of frame N is decoded one main-loop pass before it is due. At 640 kbps the payload lands by about 13 ms into a 32 ms period and the whole frame decodes in about 3 ms of CPU spread over the period, so the margin is wide.
- Pause bursts, null bursts, sync loss and CRC failures zero-fill the affected period.

Added input latency is the delay above. AC-3 adds 32 ms. DTS adds 16 ms at 48 kHz and 17.4 ms at 44.1 kHz. Both are fixed and deterministic per format.

A flash write stalls XIP code for about 44 ms, which exceeds the decode margin, so a preset save produces a zero-filled gap of one frame on the decoded input. The silent-state-change machinery already fades those operations, so this is accepted.

## 7. Memory

RP2350 has about 76 KB free after boot (`.data` 96 KB, `.bss` 286 KB, slot rings 64 KB, of 512 KB).

The S/PDIF FIFO (12 KB), the I2S rings (32 KB) and the ADAT RX ring (8 KB) already overlay one 32 KB union, the input capture arena. During S/PDIF input only 12 KB of it is in use. The spare 20 KB holds the AC-3 double frame buffer (2 x 3844 B) and two decoded block buffers of six 256-sample float rows (2 x 6 KB, 12 KB) that the decoder writes in place, 19.7 KB in all, as part of the S/PDIF member of the union. That adds nothing to BSS. (Until 2026-11-29 this space held a 512-frame, 6-channel interleaved ring, and the decoder kept its own 6 KB output block in BSS.)

The decoder working state must coexist with the live FIFO, so it is genuinely new RAM. AC-3 and DTS never decode at the same time, so their states overlay in one union.

| Build | New RAM (RP2350) | Basis |
|---|---|---|
| AC-3 only | 11.7 KB BSS and 4.8 KB RAM text, 16.5 KB in all | Measured 2026-11-29 against the branch base |
| AC-3 + DTS core | about 14 KB BSS (union) and 8 to 10 KB RAM text | Estimate from libdca's state layout |

On `release/v1.1.7` (134.8 KB free at bc87a2b, measured 2026-11-29) that leaves about 118 KB with AC-3 and about 111 to 113 KB with both.

### DTS state

Stock libdca needs about 62 KB: a 39.7 KB state struct, a 12.3 KB heap output buffer and 10 KB of stack. The port brings that to about 14 KB, close to the AC-3 state it overlays.

| Item | Stock | Port |
|---|---|---|
| Output buffer | 12,288 B of heap | 0. Blocks decode into the arena block buffers, as AC-3 does |
| QMF history (5 x 512 and 5 x 64) | 23,040 B, double | 11,520 B, float |
| ADPCM history (5 x 32 x 4) | 5,120 B, double | 2,560 B, float, in the arena space the slot trim frees |
| Cosine modulation table | 4,352 B | 0. Const, generated, in flash |
| Subband work array (5 x 32 x 8) | 10,240 B of stack | 0. Subband samples decode into the block rows and are synthesized in place through a 1 KB scratch shared with the AC-3 FFT |
| Side info and header fields | 6,816 B of `int` | about 1.9 KB, packed to bytes |
| LFE history | 384 B, double | 192 B, float |

The in-place synthesis works because each 32-sample step copies its 32 inputs to a local before it writes its 32 outputs. Core 0's stack is the 4 KB scratch bank, so the stock 10 KB stack array could not stay on the stack in any case.

The ADAT output ring (30 KB) is not counted as reclaimable, because ADAT output can run alongside S/PDIF input. Making it part of the overlay is a product decision that would return about 30 KB to the DTS case.

The two frame slots are 3,844 B each, sized for AC-3 at 32 kHz, which the receiver never locks to. The largest frames that can arrive are 2,788 B (AC-3 at 44.1 kHz, 640 kbps), 2,040 B (DTS type I) and 2,048 B (raw DTS CD). Shrinking the slots to 2,792 B at the DTS port frees 2.1 KB of arena, which with the 504 B already spare holds the 2,560 B ADPCM history.

The AC-3 hot loops cost 3.3 KB of RAM text at placement level 1 (measured). The DTS kernels (bit reader, sample unpack, QMF synthesis) are estimated at 3 to 5 KB and are sized by the bench. The `DATA_BUDGET` in `scripts/check_ram_placement.py` rises accordingly, and the checker runs after every hot-path change.

## 8. CPU estimates

One core at 307.2 MHz, derived from operation counts with the measured M33 FP occupancy of 2 to 2.5 cycles per fused multiply-add. Unmeasured.

| Item | AC-3 5.1 (640 kbps) | DTS core 5.1 (1509 kbps) |
|---|---|---|
| Transform / synthesis | ~14 M cycles/s (6 IMDCT-512 per block) | ~15-29 M cycles/s (32-band QMF, 512-tap prototype) |
| Mantissa / Huffman / bit allocation | ~12 M cycles/s | ~10 M cycles/s |
| Remainder (header, coupling, gain, copy) | ~3 M cycles/s | ~3 M cycles/s |
| Total | ~29 M cycles/s, 7-12 % (measured 33 M cycles/s, 10.9 %, kernels in RAM) | ~40-50 M cycles/s, 12-20 % |
| Budget to plan against | 15 % | 25 % |

At the 150 MHz fallback clock every figure doubles.

The stock libdca synthesis is not a fast algorithm. Each 32-sample step costs about 1,600 multiply-accumulates per channel (a 32 x 32 cosine modulation and the 512-tap FIR) and shifts 480 history values, which puts five channels near 20 % of a core by operation count. The port keeps the stock arithmetic first, so it can be proven against upstream. If the device bench exceeds the 25 % budget, the remedy is a DCT-based synthesis with a circular history. That changes rounding, so it comes with its own verification.

## 9. Decoder sources and licensing

- **liba52** (GPLv2 or later) for AC-3. Small, C, float build, self-contained IMDCT. Port needs static state instead of `malloc`, const tables instead of init-time generation, and `-ffp-contract=off` evaluated per the existing kernel measurements.
- **libdca** (GPLv2 or later) for DTS core. Larger code and Huffman tables, flash-resident under XIP, hot synthesis loop RAM-pinned. It reads 14-bit and 16-bit streams of either byte order natively, so raw DTS CD frames need no repacking. The port needs static state, float throughout with a host build switch back to double (so the restructured code can be proven bit-exact against stock before the float build is compared with it), a const generated cosine table, no stdio, and an error return where stock only prints (a failed subframe DSYNC check).
- The repo is GPLv3, so both are licence-compatible. FFmpeg's decoders are LGPL and also compatible but drag in libavcodec infrastructure, so they are not used.
- The AC-3 essential patents expired in 2017. The original DTS core patents appear to be past term but must be confirmed before DTS ships. Neither "Dolby Digital" nor "DTS" may be used as a product name without a trademark licence, so the feature is called AC-3 and DTS core decoding. This is not legal advice.

## 10. Phases

### Phase 0. Bitstream detection and mute

- Parse the Pa/Pb preamble and the non-audio status bit in `spdif_input_poll()`.
- Report the input format (PCM, AC-3, DTS, unknown bitstream) in the input status and through a notify event. New events need both the push and the `notify_peek_next_for` case.
- Mute the pipeline input while a bitstream is present.
- Standalone value. Ships independently of everything below.

### Phase 1. Decoder spike and bench (gate)

**Status 2026-10-22.** Done except the hardware run. liba52 is ported under `firmware/DSPi/ac3/` (static state, const tables, generated IMDCT tables, static FFT scratch, `A52_HOT` placement macro) with the `ac3_decoder.c/.h` wrapper. `tools/ac3_test/run.sh` verifies against ffmpeg and `run_stock.sh` against the unmodified library: bit-exact on every vector. The `DSPI_AC3_BENCH` build (`build-rp2350-ac3bench`, and `-xip` for the flash-only variant) embeds eight 640 kbps frames and answers `REQ_AC3_BENCH` (0x9F); `tools/ac3_test/bench_poll.py` reads it. Decoder BSS measured 17.7 KB; the full hot set is 10.3 KB of RAM text, of which `a52_block` alone is 4.5 KB, so Phase 2 will likely pin only the mantissa and IMDCT kernels. The gate is passed. Measured on hardware at 307.2 MHz with 640 kbps 5.1 frames, bit-exact with the host: 12.0 % of one core from flash, 10.9 % with the kernels in RAM (4.1 KB of RAM text), 10.0 % with the block parser pinned too (10.3 KB), 9.5 % at `-O3` with everything pinned (18.4 KB); `-O3` with kernels only is slower (12.5 %). Phase 2 uses kernels only at `-O2`. The worst single frame was 5.8 ms against the 19 ms the just-in-time schedule leaves. Full table in the architecture doc's "AC-3 Decoder Module".

- Port liba52 into a static-state, const-table float module under `firmware/DSPi/`.
- Host harness under `tools/` decodes reference AC-3 vectors (generated with FFmpeg's encoder from known multichannel test signals) and compares against FFmpeg's decoder.
- Device bench build decodes frames from a flash-resident array in a loop and meters cycles per frame with `time_us_32()`.
- Exit criterion: measured cost inside the 15 % budget and state inside the RAM estimate. Otherwise the plan is revised here. **Met 2026-10-22:** 10.9 % and 17.7 KB.

### Phase 2. Integration

**Status 2026-10-22.** Implemented. `ac3_stream.c/.h` holds the deframer capture, the two frame slots and the 512-frame ring in the arena, and the just-in-time scheduler; the S/PDIF poll feeds and drains, the main-loop service decodes two-block slices and keeps the busy meter; `active_input_channel_count()` returns 6 while decoding. `tools/ac3_test/stream_test.c` proves the drained output bit-exact against the direct decode delayed by 1536 frames at every poll size, with swapped payload, and across a stall. Deliberately not done: no pipeline reset on PCM/AC-3 transitions (slot alignment is intrinsic, the Phase 0 mask already silences the carrier) and no DRC or dialnorm controls (Phase 3; DRC stays applied, dialnorm reported). Release build: BSS +17.8 KB, RAM text +4.7 KB, `DATA_BUDGET` raised to 104,448 B. Not yet heard on hardware: no AC-3 source on the bench. See the architecture doc's "AC-3 Decoding".

- IEC 61937 deframer in the S/PDIF poll, writing complete frames into the double buffer in the arena.
- Just-in-time block scheduling against the anchored delay, into the decoded ring.
- Ring drain into inputs 0 to 5 at carrier pace, zero fill on pause, null and loss.
- Dialnorm applied. Dynamic range compression exposed as a setting.
- PCM/bitstream and 2/6-channel transitions routed through the input resync path.
- Decoder busy meter.
- Verification by `DSPI_LOOPBACK` capture for the fixed delay and inter-channel alignment, plus the host harness for sample accuracy.

### Phase 3. Control surface

**Status 2026-10-22.** Implemented except the Console: `REQ_AC3_CONFIG` (0x02) sets and reads enable, DRC mode (off, full, half) and dialnorm mode (ignore, apply); wire V33 appends an 8-byte plus-one section; preset slot V40 and directory V23 persist it per `output_config_mode` like the limiter; `NOTIFY_EVT_SPDIF_FORMAT` and the 16-byte 0xCF status cover reporting. The ESP32 front panel is unaffected (new command, no changed scalar GET). Host-checked: dialnorm -27 applied equals the plain decode at -4 dB. The protocol spec is `ac3_decoding_spec.md`. Console support is the remaining item and lives in its own repository.

- Vendor commands for decoder enable, DRC mode and dialnorm handling.
- Status GET with format, channel mode, sample rate, bitrate and error counters.
- Notify event for format changes, both halves implemented.
- Preset persistence with `SLOT_DATA_VERSION` and `WIRE_FORMAT_VERSION` bumps, and the ESP32 front-panel client's exact-length readback checks re-verified.
- Console support and the protocol spec written at this point.

### Phase 4. DTS core

**Status 2026-11-29.** Implemented and host-verified, then revised after an audit round the same day. Nothing has run on hardware (no DTS source), and the bench extension is compile-verified only. libdca is ported under `firmware/DSPi/dts/` (wrapper `dts_decoder.c/.h`, generated QMF constants and Huffman lookup tables, no downmix), and `codec_stream.c/.h` replaces `ac3_stream.c/.h` with per-codec descriptors (delay 1536 or 768, blocks per frame 6 or 2, blocks per call 2 or 1). A double build with `DTS_STOCK_COMPAT` is bit-exact with stock libdca on all 10 vectors in four packings and on a differential fuzz, which proves the port's mechanics. The shipped decoder departs from stock where stock is wrong, and is checked against ffmpeg instead. Its float build agrees with ffmpeg to 119.4 to 123.4 dB on the non-ADPCM vectors and about 108 dB on the ADPCM ones (ffmpeg's ADPCM is fixed point), and with the double build to 115 to 127.3 dB. The `run.sh` thresholds are 116 to 118 dB against ffmpeg (106 dB for ADPCM) and 114 to 121 dB float against double. The bench vector's checksum is now 0xceb2915e. The stream test passes type I and raw DTS CD on both parities at poll sizes 1 to 192 with no late blocks or drops, plus AC-3/DTS switches, bursts followed by a raw CD at several gaps, 14-bit type I payloads, faults and resets, and it checks that no bitstream frame leaks through as PCM. The decoder state measures 12,644 B (union `codec_dec` 12,656 B, +2,080 B over AC-3) against the estimated 14 KB, and level 1 RAM text 3,808 B against 3 to 5 KB. The RP2350 release build has `.data` 106,176 B with `DATA_BUDGET` raised to 107,520 B, and 53,028 B free. CPU is unmeasured. Section 8's stated remedy, a DCT-based synthesis, is now in place ahead of the bench. The 16 x 16 cosine products became a 16-point DCT-IV through an 8-point complex FFT and a 16-point DCT-III by Lee's recursion. The QMF went from 1,056 to 644 multiplies, from 1,599 to 772 adds, and from 32 divides to none per 32-sample step and channel. Huffman codes decode by multi-bit table lookup. On the host with vectorisation off, a noisy 5.1 decode costs 28 to 32 % less and a tone vector 23 % less. Stock's matrix stays only in the `DTS_STOCK_COMPAT` proof build. Before these changes, host timing scaled by AC-3's measured 10.9 % gave 17 to 24 % of a core. The gate below still needs `bench_poll.py --codec dts` on the device. Where the design above proved wrong, the code differs as follows. Detection costs more RAM text than "under 100 B". The cold event grows about 230 to 250 B and the capture path about 420 B, while the hot poll is flat, and the detector struct grows 12 B. An unconfirmed match mutes 513 frames, not exactly one period, because confirmation can only arrive at word 1,026 and the poll also zeroes the frame of sync word 0. A CD sync can only be ignored at the head of a burst payload (hold 8,187 words), because ignoring it for the whole burst hold delayed a switch to a raw CD by 85 to 105 ms. A codec switch needs extra rules. Any frame of the other codec, queued, arriving or held, cuts the frame in progress, and a new-codec block may take the buffer of the old frame's cut-short last block, so up to 255 frames of it can play as silence. The decoder is also re-initialised when the raw CD flag changes. A host sees format OTHER for one period and then DTS at a CD start from PCM, which is two notifies. A DSYNC failure silences the rest of its frame, not only its block, and libdca checks DSYNC only after a subframe's last subsubframe, which protects only block 1 on ffmpeg's frames. Keeping stock's arithmetic for the shipped build, as section 8 intended, was wrong in five places, and the synthesis keeps stock's arithmetic only in the proof build. Transient codebooks b and c never matched their short codes. The two-digit decimal step table was up to 0.13 % low, so the shipped build uses the annex D.2 codes divided by 4,194,304. The specification contradicts itself on ADJ: clause 5.4.3 stores it per ABITS code book while the clause 5.6 pseudo-code, which stock follows, indexes it by SEL. An ffmpeg oracle with patched ADJ fields agreed to 113.6 to 119.5 dB by abits against 12.9 to 42.3 dB by SEL, so the shipped code indexes by abits. Stock ignored joint intensity, which is now decoded per annex C.3.4 and agrees with ffmpeg to 113.2 to 126 dB (16.5 to 29.8 dB before), verified for 6-bit joint scales only. Sum/difference decoding (clause C.3.5), which stock also ignores, is now undone on the decoded rows (L = L + R, R = L - R, and likewise Ls and Rs) for SUMF or AMODE 3 and for SUMS. ffmpeg's decoder on vectors with the flags patched in is the oracle, and it agrees to 118.8 dB or better in 11 cases. AMODE 5 (3/0) and 6 (2/1) keep the coded pair, because ffmpeg's encoder cannot make a three-channel stream to verify them. Several out-of-range fields also read out of bounds in stock and are now rejected. See the architecture doc's "DTS Core Decoding".

**Design, decided 2026-11-29.**

- **Scope.** Port libdca behind the same deframer for burst type 11 only (type I, 512-sample frames). Types 12 and 13 stay muted.
- **DTS CD.** Detect raw DTS CD streams by the sync word in section 2 and feed them to the same capture. The frame starts at the sync word itself, is 2048 bytes long and repeats every 512 carrier frames. Mute from the first match, confirm on the second sync one period later, and release an unconfirmed match after one period.
- **Detection cost.** One extra compare per carrier word in the poll, estimated under 0.1 % of a core and under 100 B of RAM text, with no BSS. Keep it out of the loop's control flow the way the Phase 0 mute is, and re-run the placement checker. RP2040 gains the detection too, so a DTS CD is muted there instead of playing as noise.
- **Scheduling.** A frame is two 256-sample blocks and plays 768 frames after its anchor (section 6). The service decodes at most one DTS block per call, because a DTS block is estimated at over 1 ms against 0.55 ms for AC-3. Unmeasured.
- **Validation.** DTS core has no mandatory CRC. A frame is accepted when its sync word, frame size and header agree with the burst, and a block that fails the subframe DSYNC check is dropped and plays as silence.
- **State.** One union with the AC-3 state, with the port choices and the slot trim in section 7.
- **Settings.** No new command and no wire, preset slot or directory change. `enabled` gates both decoders. `dialnorm_mode` applies the DTS dialogue normalisation gain. `drc_mode` has no effect on DTS, because core streams rarely carry dynamic range coefficients and libdca does not apply them. The status packet reports format 2, flags bit 2 means decode active for either codec, and `acmod_flags` carries the DTS layout in the AC-3 encoding.
- **Automatic format handling.** The input needs no mode switch. PCM passes as two inputs. An AC-3 or DTS stream switches the input to six channels (L R C LFE Ls Rs) while it decodes and back to two when it ends, through `active_input_channel_count()`.
- **Verification.** The host harness mirrors the AC-3 one: vectors from ffmpeg's encoder compared with ffmpeg's decoder, the double build bit-exact against stock libdca, the float build against the double build, and the stream test over type I and raw DTS CD carriers, including a switch between AC-3 and DTS.
- **Gate.** Extend the bench build with a DTS vector and re-run it on hardware against the 25 % budget.

## 11. Out of scope

- AC-3 at 32 kHz.
- Raw bitstream pass-through to an output slot for an external receiver. It needs the non-audio bit on TX and an untouched 16-bit path, and is a separate feature.
- Core 1 gap-filling for the decoder.
- RP2040.
