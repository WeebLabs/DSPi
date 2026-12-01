# DSPi AC-3 and DTS Core Decoding Specification

*Version 1.2, 2026-11-30 (last updated 2026-11-30: the core 0 load includes the decode share; output latency options below 4 ms run as 4 ms while a bitstream decodes). Firmware 1.1.7 and later: wire format V37, preset slot V44, directory V27, paged commands `INPUT.DECODE_CONFIG` (0x0360) and `INPUT.SPDIF_RX_BITSTREAM_STATUS` (0x0328), notify event 0x0E. Version 1.2 moves the feature onto the paged vendor protocol of 1.1.7 and the 1.1.7 persistence versions; byte layouts are unchanged, and a SET with an out-of-range field is now refused rather than defaulted. Version 1.1 adds DTS core decoding (section 1.1) with no change to any byte layout, command or persisted field: the existing settings and status fields cover it. Decoding is RP2350 only; RP2040 detects and mutes bitstreams (raw DTS CD included since 1.1) and round-trips the settings. Hardware-untested with a real AC-3 or DTS source at the time of writing (host-verified bit-exact against upstream liba52 and libdca, and compared with ffmpeg).*

This document contains what an application developer needs to integrate AC-3 and DTS core decoding: the concept, the signal path, every command byte layout, the status packet, the notify event, persistence behaviour and recommended UX. The firmware design is in `Documentation/current_architecture.md` under "IEC 61937 Bitstream Detection", "AC-3 Decoding" and "DTS Core Decoding"; the engineering history is in `ac3_dts_decoding_plan.md`.

---

## 1. What it does

An AC-3 (Dolby Digital compatible) or DTS core bitstream arriving on the S/PDIF input is detected, decoded and delivered to the DSP pipeline as six input channels in this fixed order:

| Input | Channel |
|---|---|
| 0 | L |
| 1 | R |
| 2 | C |
| 3 | LFE |
| 4 | Ls |
| 5 | Rs |

A stream that carries fewer channels (2/0 stereo, 3/0, 2/1, and so on) fills the inputs it has and leaves the others silent, so a matrix configured for a stereo source keeps working when a 5.1 stream arrives, and a 5.1 matrix plays a stereo stream on L and R only. A single surround channel (2/1, 3/1) is delivered to both Ls and Rs. Dual mono and mono streams land on C. The same rules apply to both codecs.

While decoding, the S/PDIF input reports six active inputs; otherwise two. Every input keeps its own preamp, PEQ and metering, and the leveller, matrix and everything downstream see the channels exactly as they see an eight-channel USB or ADAT source.

The decode adds a fixed delay relative to the carrier: one AC-3 frame for AC-3, 1536 samples (32 ms at 48 kHz, 34.8 ms at 44.1 kHz), and 768 samples for DTS (16 ms at 48 kHz, 17.4 ms at 44.1 kHz), which is one DTS frame plus half a frame of decode lead. The delay is the same on every channel and every output, so inter-channel and inter-output alignment are unaffected.

Any other bitstream (DTS types II and III, pause bursts with no data, unknown types) and any AC-3 or DTS stream while decoding is disabled are muted: the input is zero-filled so an encoded stream never plays as noise. A plain PCM signal on the same input passes through unchanged.

### 1.1 DTS formats

DTS core is decoded in the two forms that carry 512-sample frames.

| Carrier | How it arrives | Rates |
|---|---|---|
| IEC 61937 type I (data type 11) | Bursts with a preamble, as DVD and Blu-ray players and most streamers send DTS | 48 kHz, 44.1 kHz |
| Raw DTS CD | No preamble and no non-audio bit: a DTS music CD's 14-bit frames are the PCM samples, as a CD transport sends them | 44.1 kHz |

IEC 61937 types 12 and 13 (DTS type II and III, 1024- and 2048-sample frames) are muted and reported as `format` 2 with `muted` 1. A DTS frame must carry 5.1 or fewer channels in a layout the decoder maps (amodes 0 to 9) and must match the locked input rate; anything else is rejected and plays as silence. DTS 96/24 and DTS-ES streams play as their 48 kHz core.

A raw DTS CD has nothing but its sync word to identify it, so detection takes one frame period. The device mutes from the first sync word and starts decoding only when a second sync arrives exactly one period (512 samples) later. When the CD starts from PCM, the status reads `format` 3 (other) with `muted` 1 during that period, and `format` 2 with decode active on confirmation, so a host sees two `NOTIFY_EVT_SPDIF_FORMAT` events. When a raw DTS CD directly follows an AC-3 or DTS type I stream, the input stays muted throughout and the format keeps the previous stream's value until the CD confirms. A sync-like pattern inside ordinary PCM mutes 513 samples and is otherwise ignored.

At any change between AC-3 and DTS, or from a DTS type I stream to a raw DTS CD, the decoder starts afresh with the new stream. Up to 255 samples of the outgoing stream's last block can play as silence where the two streams meet.

DTS joint intensity coding is decoded, and so is sum/difference coding (the SUMF and SUMS flags, and the AMODE 3 sum/difference layout): the decoder restores the left and right pair from the coded sum and difference. The exception is the 3/0 and 2/1 layouts (AMODE 5 and 6) with SUMF set, which play the coded pair unchanged because no reference decoder output was available to verify them.

### What it does not do

- DTS-HD, DTS:X, E-AC-3 and the other HDMI-only formats are not decoded; neither are DTS type II and III bursts.
- DTS front sum/difference coding is not undone for the 3/0 and 2/1 layouts (section 1.1).
- AC-3 at 32 kHz is not decoded (the receiver does not lock at that rate).
- There is no pass-through of the raw bitstream to an output.
- Decoding does not run at an output latency below 4 ms. While a bitstream decodes, options 1 to 4 (0.67, 1, 2 and 3 ms) run as 4 ms, and the selected option returns when the stream ends (section 8).
- Full scale is the AC-3 coded level; the LFE channel is delivered as coded, without the +10 dB playback offset, which the matrix gain provides if wanted.

## 2. Settings

Three settings, one command. All are per-device settings that follow `output_config_mode` (section 5).

| Setting | Values | Default | Meaning |
|---|---|---|---|
| `enabled` | 0, 1 | 1 | 0 mutes AC-3 and DTS like any other bitstream |
| `drc_mode` | 0 off, 1 full, 2 half | 1 | How the AC-3 stream's dynamic range words (`dynrng`) are applied: ignored, as sent, or half the gain change in dB. No effect on DTS |
| `dialnorm_mode` | 0 ignore, 1 apply | 1 | Whether the stream's dialogue normalisation is applied. AC-3: its dialnorm field normalises dialogue to -31 dBFS, so a stream coded at dialnorm -27 is attenuated 4 dB. DTS: the attenuation below |

Dialnorm applied is what consumer decoders do, so levels match an AV receiver and stay consistent across programmes. Ignoring it plays the coded level, which is what a measurement setup usually wants. The `dialnorm` byte of the status packet (section 3) reports the stream's field either way.

DRC "full" is the AC-3 default (Dolby "line mode"). "Half" is the common custom setting. The `compr` (RF mode, heavy) word is never applied.

For DTS, `dialnorm_mode` apply attenuates by the dialogue normalisation gain of ETSI TS 102 114 V1.6.1 table 5-20, which depends on the stream's encoder version field (VERNUM) and its DIALNORM field.

| VERNUM | Attenuation |
|---|---|
| 6 | 16 + DIALNORM dB (16 to 31 dB) |
| 7 | DIALNORM dB (0 to 15 dB) |
| any other | 0 dB (DIALNORM carries no gain) |

A VERNUM 7 stream with DIALNORM 0 plays the same either way. `drc_mode` has no effect on DTS, because DTS core streams rarely carry dynamic range coefficients and the decoder does not apply them. The settings take effect at the next frame of either codec.

## 3. Commands

Both commands are on the INPUT page (0x03) of the paged vendor protocol and follow its rules (`Documentation/commands.md` section 1): `bmRequestType` 0x41 for SET and 0xC1 for GET, `wIndex` = (page << 8) | vendor interface, `wValue` 0. They work on every control transport (USB, UART, I2C). A host gates on the INPUT page revision (2 or later) or on the commands' bits in `SYS.PAGE_COMMANDS`, not on the firmware version.

### 3.1 INPUT.DECODE_CONFIG (0x0360)

**SET**: exactly 4 bytes (`VC_ERR_LENGTH` otherwise). Applies immediately. A field out of range is `VC_ERR_VALUE` and nothing changes; the reserved byte is ignored. Each field is announced through `NOTIFY_EVT_PARAM_CHANGED` against the wire offsets in section 4.

```
byte 0  enabled         0 or 1
byte 1  drc_mode        0 off, 1 full, 2 half
byte 2  dialnorm_mode   0 ignore, 1 apply
byte 3  reserved        0
```

**GET**: returns the same 4 bytes (reserved reads 0). Available on RP2040 too, where the settings round-trip without effect.

### 3.2 INPUT.SPDIF_RX_BITSTREAM_STATUS (0x0328)

GET, 16 bytes, little-endian. Reflects the S/PDIF input whatever the active source is (all zero while the receiver is inactive).

```
byte 0      format          0 PCM, 1 AC-3, 2 DTS, 3 other bitstream
byte 1      data_type       IEC 61937 Pc bits 4:0 of the last burst; 0xFF before any burst
byte 2      muted           1 while the input is zero-filled (a bitstream that is not decoded)
byte 3      flags           bit 0 channel-status non-audio bit set
                            bit 1 last burst's Pc error flag set
                            bit 2 decode active, AC-3 or DTS (inputs 0-5 carry decoded audio)
bytes 4-5   burst_length    Pd of the last burst in bits (16384 for a raw DTS CD frame)
bytes 6-7   burst_period    carrier frames between the last two preambles or DTS CD syncs
                            (1536 for AC-3, 512 for DTS; 0 unknown)
bytes 8-11  burst_count     preambles and confirmed DTS CD syncs seen since the receiver last locked
byte 12     decode_cpu_pct  decode time as a percent of one core, 1 s window; 0 while nothing
                            decodes. Also added into the core 0 load (SYS.SYSTEM_STATUS byte 12)
byte 13     dialnorm        AC-3: the stream's dialnorm field, 0-31 (0 means -31 dB; n means -n dB)
                            DTS: the dialogue normalisation attenuation in dB, 0-31 (section 2),
                            reported whether or not it is applied
byte 14     acmod_flags     channel layout in liba52's encoding (bits 3:0: 0 dual mono, 1 mono,
                            2 stereo, 3 3/0, 4 2/1, 5 3/1, 6 2/2, 7 3/2, 10 Dolby Surround)
                            | 0x10 when LFE present; DTS layouts map to the same codes
byte 15     late_blocks     blocks decoded after their playback slot, saturating at 255
```

`format` is PCM whenever no bitstream is present. While AC-3 decodes, `format` is 1, `muted` is 0 and flags bit 2 is set. While DTS decodes, `format` is 2, `muted` is 0 and flags bit 2 is set; `data_type` is 11 for type I bursts and 0xFF for a raw DTS CD, which has no burst header. A DTS type II or III stream, or any DTS stream while `enabled` is 0, reads `format` 2, `muted` 1.

Bytes 13 to 15 describe the codec that decoded last and read 0 after the decoder resets (lock loss, source switch, the stream ending). Byte 12 reads 0 whenever nothing decodes, including while decoding is disabled. A DTS mono stream reads `acmod_flags` 1, a 5.1 stream 0x17, and a two-channel stream 2 whether it is coded as L/R, sum/difference or Lt/Rt.

### 3.3 Other relevant commands

- `INPUT.SPDIF_RX_STATUS` (0x0320) is unchanged: lock state, rate, FIFO.
- `INPUT.SOURCE` (0x0310) selects an S/PDIF input as before; decoding needs no mode switch. `INPUT.STATUS` (0x0311) byte 1 reads 6 while a stream decodes.
- `MEAS.LEVELS` (0x0910) reports the six decoded inputs' peaks in their input slots like any multichannel source.
- On `DSPI_AC3_BENCH` builds only, `DIAG.AC3_BENCH_RUN` (0xF060, SET: u8 codec 0 AC-3 or 1 DTS, u32 passes) starts a decode bench and `DIAG.AC3_BENCH_RESULT` (0xF061, 48 bytes) reads it back (`tools/ac3_test/bench_poll.py`). The same builds carry the DTS stage profiler: `DIAG.DTS_PROF` (0xF062, wValue stage, +0x100 for the last bench run's copy, 40 bytes), `DIAG.DTS_PROF_INFO` (0xF063, 64 bytes), `DIAG.DTS_PROF_RESET` (0xF064) and `DIAG.DTS_PROF_IRQ` (0xF065, 8 bytes per exception number), read by `tools/dts_test/dts_prof.py`, which also covers the AC-3 stages, and `DIAG.AC3_BENCH_RUN` codec 2 benches the next live AC-3 frame; layouts in `firmware/DSPi/dts_prof.h` and the architecture doc's "DTS Stage Profiler". Release firmware has none of them.

Before 1.1.7 these commands were the unreleased opcodes 0x02 (config), 0xCF (status) and 0x9F (bench) of the `ac3-dts-decode` branch. They were never in a release and have no legacy mapping.

## 4. Wire format (bulk parameters)

Wire format V37 appends an 8-byte section at offset 6284, total 6292 bytes:

```
offset  size  field               encoding
6284    1     enabled_p1          enabled + 1 (1 off, 2 on)
6285    1     drc_mode_p1         drc_mode + 1 (1 off, 2 full, 3 half)
6286    1     dialnorm_mode_p1    dialnorm_mode + 1 (1 ignore, 2 apply)
6287    5     reserved            0
```

Every field is stored plus one so that an all-zero section leaves the live settings alone (0 = absent). On apply the section follows `output_config_mode`: it is applied only when the push applies pins (with-preset mode), exactly like the output limiter section. Out-of-range values take the defaults.

`NOTIFY_EVT_PARAM_CHANGED` events for these settings carry the offsets above with size 1.

## 5. Persistence

The settings are stored in two places and sourced by `output_config_mode`, the same rule the output limiter follows:

| Mode | Loads from | Saves to |
|---|---|---|
| With preset (1) | the preset slot (V44+; older slots give the defaults) on every load; defaults on an empty slot or factory reset | `STORE.PRESET_SAVE` writes the live settings into the slot |
| Independent (0) | the directory block at boot only; preset load, active-slot delete and factory reset leave the live settings alone | `STORE.OUTPUT_CONFIG_SAVE` (0x0221) snapshots the live settings into the directory |

A preset save always stores the live settings in the slot whatever the mode, so a later switch to with-preset mode sees them.

Directory V27 appends a 4-byte block (`version`, `enabled`, `drc_mode`, `dialnorm_mode`) after the board name; a V25 or V26 directory migrates by a prefix copy and the new block reads as "never saved", which seeds the defaults, and every older directory version migrates to the defaults too. Preset slot V44 appends 3 bytes after the spatializer section; V21 to V39 and V41 to V43 slots still load with the defaults. V40 slots, written only by pre-release builds of this feature, are rejected like any unknown version.

## 6. Notify events

- `NOTIFY_EVT_SPDIF_FORMAT` (0x0E, 8 bytes, see `notification_protocol_v2_spec.md` section 3.10): pushed when the input's format, mute or decode state changes. A host that shows a source badge ("PCM", "AC-3 5.1", "DTS 5.1", "DTS (muted)") needs nothing else; `data_type`, `muted` and `bs_flags` bit 2 are in the packet, and `acmod_flags` is one `INPUT.SPDIF_RX_BITSTREAM_STATUS` read away. The packet is unchanged by DTS decoding, and a raw DTS CD starting from PCM produces two events (section 1.1).
- `NOTIFY_EVT_PARAM_CHANGED` (0x02) for each config field, as in section 4.
- `NOTIFY_EVT_INPUT_FORMAT` (0x05) is **not** pushed when the input count changes between 2 and 6 for decode; it remains the USB alt event. Hosts should derive the S/PDIF channel count from the status flags bit 2, or read `INPUT.STATUS` byte 1.

## 7. Recommended UX

- Show the detected format next to the S/PDIF input selector, from `NOTIFY_EVT_SPDIF_FORMAT`, with `acmod_flags` turned into a layout string ("5.1", "2.0", "3/1 + LFE").
- Offer the three settings in the S/PDIF input section. Dialnorm and DRC deserve a one-line explanation each; most users should leave both at the defaults.
- While decode is active, lay the mixer out with six inputs, as for a six-channel USB alt, and name them L, R, C, LFE, Ls, Rs unless the preset carries channel names.
- When `muted` is 1 and `format` is 2 or 3, say that the stream is a format the device does not decode rather than showing a silent meter. Check `enabled` first: a disabled decoder mutes AC-3 and DTS too. A `format` 3 lasting about 12 ms before a DTS CD decodes (when it starts from PCM) is detection, not an error, so a host may wish to debounce the badge.
- Label the setting as applying to both codecs ("Decode AC-3 and DTS"), and say that DRC applies to AC-3 only.
- `late_blocks` and `decode_cpu_pct` are diagnostics, and the core 0 load a host shows already includes `decode_cpu_pct`, so do not add it again; a non-zero late count after a preset save is expected (flash writes stall the decoder for about one frame).

## 8. Limits and gotchas

- Output latency. A decode slice cannot be split: up to two AC-3 blocks per call (about 1.1 ms on average and up to about 1.8 ms, from the bench's 551 us mean block and 5.3 ms slowest frame, plus about 0.25 ms of frame header and CRC on a frame's first call) or one DTS block (about 0.9 to 1.3 ms, host-scaled). These timings are estimates, unmeasured on hardware. The options below 4 ms leave only 333 to 2,000 us beyond one input batch, so while a bitstream decodes the device runs them as the 4 ms option, which adds at most 3.3 ms to a path decoding already delays by 16 to 32 ms. The floor is raised as soon as a decodable stream arrives (within one main-loop pass of the first burst, or at the confirming sync of a raw DTS CD), inside the pre-decode mute, and released when the burst hold lapses (4,096 frames after the last preamble or sync), so null and pause bursts and short gaps between tracks keep it. Each change re-anchors every output ring together under the usual fade, and the release falls as PCM resumes, so the first few milliseconds of that PCM are faded. Plain PCM keeps every option. `OUTPUT.LATENCY` still stores and reads back the requested option; `OUTPUT.LATENCY_STATUS` shows the 4 ms option as effective while the floor holds, and `OUTPUT.LATENCY_OPTIONS` clears the available flag of options 1 to 4 then, as for a stream-only option on USB. A host may show the floor from that flag or from flags bit 2 of `INPUT.SPDIF_RX_BITSTREAM_STATUS`. The mechanism is host-tested only.
- Decode latency is fixed per codec; for lip-sync, the device's input delay is 32 ms longer on AC-3 than on PCM and 16 ms longer on DTS (17.4 ms at 44.1 kHz). Hosts that expose a lip-sync offset should mention this.
- The first decoded audio starts 1536 carrier frames after the first preamble for AC-3 and 768 for DTS type I. A raw DTS CD first plays 768 frames after its first frame's sync, once the second sync has confirmed it. The mute releases 4096 frames (85 ms at 48 kHz) after the last preamble or DTS CD sync when a stream ends.
- DTS core has no mandatory checksum. A frame is checked for a valid header, a size that fits what was received, 512 samples and a matching rate; a block that fails the decoder's sync check plays as silence with the rest of its frame.
- A source that sends byte-swapped AC-3 words (sync word 0x770B) is accepted.
- The decoder's dither for zero-bit mantissas differs from other decoders', so a bit-exact comparison against an AV receiver's output is not meaningful; levels and content are.
