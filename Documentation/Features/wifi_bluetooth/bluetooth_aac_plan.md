# Bluetooth AAC (A2DP Sink, RP2350): Implementation Plan

*Status: plan only, nothing implemented. Written 2026-12-11 on `release/v1.1.7` (HEAD cd4d643, working tree dirty). Builds on `bluetooth_audio_subplan.md` and the protocol facts in `research_bluetooth.md` sections 5 and 6 and `research_codecs_airplay.md` section 6.*

Tags: **[M]** measured from `build-rp2350/DSPi/DSPi.elf` (built 2026-12-10) or a bench log, **[S]** fixed by a specification, the source or this design, **[E]** estimate that a phase gate must replace with a measurement.

**Default ON on RP2350 (owner decision, 2026-12-15).** `DSPI_BT_AAC` now defaults ON for RP2350 radio builds and OFF elsewhere, so the shipping RP2350 image (`build-rp2350`) is the AAC image; `-DDSPI_BT_AAC=OFF` still builds SBC only, and RP2040 is unchanged. Still unverified: Mac and Android phones as sources, lip sync, the AAC patent-licence question, the Console and Link follow-ups, and only 44 B of the 7,600 B RAM limit is left. The host suites and a Bluetooth hardware run on this default (after the 2026-12-15 shared-code changes for AirPlay) are also owed.

## 1. Summary

AAC-LC joins SBC as a second Bluetooth codec on RP2350. iPhones and Macs pick it automatically, and so do most Android phones. The RP2040 keeps SBC only.

New permanent RAM is capped at 7,600 B, and that is a hard limit (7,000 B until 2026-12-11, section 4.5). It is spent only on the decoder's hot code. Every audio buffer lives in the input capture arena that the Bluetooth playout already owns. Every lookup table lives in the AC-3 and DTS decoder's state, which is idle whenever Bluetooth is the input. The decoder is our own, written from the standard, with Cortex-M33 assembly kernels for the three hot stages. The expected cost is 4.2 to 5.3% of core 0 at 307.2 MHz, against 3.4% measured for SBC.

Three decisions shape the plan.

- **256 kbps maximum.** The capability tells the phone not to exceed it. iPhones already sit near that figure.
- **No code swapping.** SBC and AAC kernels are both resident. Nothing is overlaid at one address.
- **7,600 B of new RAM at most, with no speed given up for it.** Tables are read from RAM, but from RAM that already exists (section 4.2). The 16-bit overlap and quantised-spectrum storage proposed in `research_codecs_airplay.md` are rejected because they cost precision and cycles.

## 2. Scope

**In scope.**

- A second AVDTP sink endpoint for MPEG-2 and MPEG-4 AAC LC, 44.1 and 48 kHz, mono and stereo, VBR allowed, 256,000 bit/s maximum.
- LATM parsing and RTP fragment reassembly.
- An AAC-LC decoder with these tools: long, start, stop and eight-short windows, sine and KBD shapes, mid/side and intensity stereo, TNS, PNS and pulse data.
- PCM16 output into the existing playout stage, so the pull, delivery, servo and output paths are untouched.
- A setting to turn AAC off, for phones that misbehave.

**Out of scope, with reasons.**

- **RP2040.** AAC on the M0+ needs an estimated 60 to 130 MHz [E, `research_codecs_airplay.md`].
- **HE-AAC, HE-AACv2, LTP, scalable, 960-sample frames.** Not advertised, so no phone may send them.
- **Output wider than 16 bits.** The playout stage is PCM16 [S: `bt_play.h`]. Widening it doubles the stage and changes the delivery kernels for no audible gain at 256 kbps.
- **Apple's AAC-ELD vendor codec.** Separate codec, separate licence question.

## 3. What exists and what is missing

**Already in place.** Our own host stack (`radio/bt_host.c`, `bt_l2cap.c`, `bt_avdtp.c`, `bt_avrcp.c`), delay reporting, the frame ring and stepped decode in `radio/bt_play.c`, the fill-based clock estimate driving the soft VCXO, the bench injector, the stage profiler pattern (`radio/sbc_prof.h`), and the QEMU kernel check (`tools/sbc_test/m33_check.sh`).

**Missing.**

| Gap | Where |
|---|---|
| One endpoint, SBC hard-coded in the capability and in `set_config()` | `bt_avdtp.c` |
| Media path parses an SBC header and counts time in SBC frames | `bt_avdtp.c` `media()` |
| Ring records assume frames of at most 224 B, copied out before decode | `bt_play.h` `BT_PLAY_FRAME_MAX`, `cur[]` |
| Stage of 128 samples, shorter than one AAC frame's decode time allows | `bt_play.h` `BT_PLAY_STG` |
| Trim room and fill statistics counted in frames | `bt_play.c` |
| Status reports an SBC configuration and SBC frame counts | `vendor/pages/radio.def` |
| The decoder itself | new `radio/aac_dec.c`, `radio/aac_dec_m33.S` |

## 4. Memory

### 4.1 Measured starting point (RP2350 radio image)

| Item | Bytes |
|---|---|
| Input capture arena | 32,768 [M] |
| Bluetooth playout span (`BT_SEL_END`) | 27,808 [M] |
| Arena tail the playout leaves unused | 4,960 [M] |
| Playout bookkeeping before the ring (`BT_SEL_RING_OFF`) | 1,600 [M] |
| Free RAM, `__bss_end__` to `__StackLimit` | 126,024 [M] |
| RAM-code budget headroom (`.data` 128,928 of 130,336) | 1,408 [M] |
| SBC decoder code and tables resident in RAM | 4,352 [M] |
| `codec_dec`, the AC-3 and DTS decoder state in `spdif_input.c` | 18,976 [M] |

### 4.2 Savings that cost no speed

**Half-length overlap, saves 4,096 B.** The second half of an inverse MDCT output is mirror-symmetric, so its 1,024 samples hold only 512 distinct values. The decoder stores those 512 values unwindowed and applies the window when the next frame is output. The multiply count is unchanged because the window is applied once either way. After an eight-short frame the carry is 448 finished samples plus the 64 distinct values of the last short window, which is again exactly 512.

**The sine window is the MDCT twiddle table, saves 4,608 B.** The long sine window holds sin(pi m / 4096) for every odd m below 2,048. The pre- and post-rotation of the 2,048-point transform needs sines and cosines of pi (8k + 1) / 4096, which are entries of the same table at a stride of four. The short window serves the 256-point transform the same way. One table does both jobs with no extra arithmetic.

**All tables borrow the AC-3 and DTS decoder state, saves up to 16,896 B of permanent RAM.** `codec_dec` is 18,976 B of `.bss` that only decodes when S/PDIF is the input and carries AC-3 or DTS. Bluetooth and S/PDIF are never the input together. That is the invariant the capture arena already enforces. `codec_dec` is already a union that overlays the AC-3 and DTS decoders, and DTS already copies its filter tables from flash into it at start (`qmf_fir_ram`, `lfe_fir_ram`). AAC becomes a third member of that union holding its tables, which are copied from flash when an AAC stream starts. The decoder then reads them from RAM at full speed. This overlays data only. No code is copied or swapped.

Two smaller choices follow the same rule.

- **Decode straight from the ring.** The frame being decoded is not copied out, which avoids a 1,536 B buffer for the largest legal frame. The bit reader wraps at the ring end during its 32-bit refill, which costs about 3 cycles per refill, under 0.01% of core 0 at 256 kbps. A drop that reaches the frame being read abandons that frame, which was about to be cut anyway.
- **Scalefactors are applied while the spectrum is read.** The bitstream sends them before the spectral data, so no quantised copy of the spectrum is kept.

### 4.3 Arena budget while an AAC stream plays

| Item | Bytes |
|---|---|
| Playout bookkeeping as today, SBC state included | 1,600 [M] |
| Stage grown from 128 to 512 stereo samples of PCM16 (section 6.3) | 1,536 [S] |
| AAC side information, capped at 1,024 B by a static assert, less the 920 B of SBC state and frame copy it overlays in a union | 104 [S] |
| Spectrum, 2 channels x 1,024 floats, transformed in place | 8,192 [S] |
| Overlap, 2 channels x 512 floats | 4,096 [S] |
| Reserve for new bookkeeping fields | 280 [S] |
| **Fixed part, static-asserted** | **15,808** |
| **Ring, the rest of the 27,808 B span** | **12,000** |

The ring must hold 9,710 B [S].

| Ring content at 256 kbps | Bytes |
|---|---|
| 200 ms playout depth (`BT_PLAY_DEPTH_MS`) | 6,400 |
| One packet above the depth | 743 |
| Trim room, two frames | 1,486 |
| One frame at the legal maximum of 6,144 bits per channel instead of the mean | 793 |
| LATM header, record header and padding, 12 records at 24 B | 288 |

That leaves 2,290 B of ring spare, kept as margin for VBR bursts. The 4,960 B arena tail stays unused. **New RAM for buffers: 0 B.** SBC streams keep their current layout and depth because the AAC members sit in a union that only an AAC stream uses.

### 4.4 Tables, in `codec_dec`

| Table | Bytes |
|---|---|
| Sine long window, also the 2,048-point twiddles | 4,096 [S] |
| KBD long window | 4,096 [S] |
| Sine short window, also the 256-point twiddles | 512 [S] |
| KBD short window | 512 [S] |
| FFT twiddles, 512-point complex, quarter wave (the 64-point transform reads it at stride 8) | 1,024 [S] |
| x^(4/3) table, 128 entries (larger values are computed and are rare) | 512 [S] |
| Spectral Huffman tables | 6,144 target [E], 8,224 at most |
| **Total** | **16,896 target, 18,976 available [M]** |

The Huffman figure is the only estimate, and the union's size bounds it. A static assert keeps the AAC member within `sizeof(CodecDecoder)`, so the tables can never grow the union.

**Ownership.** A tag in `codec_dec` names its user (none, AC-3, DTS, AAC tables). AAC takes it when Bluetooth claims the capture arena for an AAC stream and releases it with the arena. The S/PDIF codec service already stops before the arena changes hands. Its status read of `codec_dec` (`spdif_input.c`, dialnorm and channel flags) must check the tag. A cross-claim panics, as it does for the arena.

**Load.** About 17 KB is copied from flash at stream start, in steps under the 60 µs slice rule, while the playout is still filling. The fill takes 200 ms, so the copy adds no start-up delay.

### 4.5 Permanent RAM, hard limit 7,600 B

| Item | Bytes |
|---|---|
| Kernel code resident in RAM | 4,000 to 6,000 [E] |
| Stream configuration and the `codec_dec` tag (`.bss`) | 64 or less [E] |
| **Limit, enforced by the build** | **7,600** |

For scale, SBC's two kernels are 3,236 B [M] and AAC has three. `RADIO_DATA_EXTRA` for RP2350 in `scripts/check_ram_placement.py` rises by exactly 6,936 B, so a build that exceeds the limit fails. If the kernels come out larger, only their inner loops stay in RAM and the per-frame setup around them moves to flash. The scalefactor Huffman table, the LATM parser and all side-information code are in flash from the start because they run about a hundred times per frame, not thousands.

**Raised to 7,600 B (2026-12-11).** The user's decision, to steady decode CPU. With the output path, `render()` and element parsing in flash, decode measured 4.62 to 5.25 % of core 0 depending only on where unrelated code landed, and 7,000 B left no room to pin them. The extra 600 B pays for the output path and step dispatcher in RAM ("Layout-steady decode" in section 7). `RADIO_DATA_EXTRA` rises by the `.data` actually used (1,120 B), not to the limit; measured permanent RAM is now 7,552 B.

## 5. CPU

One frame is 1,024 samples, 23.2 ms at 44.1 kHz, which is 7.13 million cycles at 307.2 MHz.

| Stage, per stereo frame | Cycles [E] | Kernel |
|---|---|---|
| Two 2,048-point inverse MDCTs, window, overlap and PCM16 output | 170,000 to 200,000 | `aac_imdct_m33`, `aac_window_m33` |
| Huffman decode, inverse quantisation and scaling at 256 kbps | 100,000 to 150,000 | `aac_spectrum_m33` |
| Stereo, TNS, PNS, side information, LATM | 30,000 to 50,000 | C |
| **Total** | **300,000 to 380,000** | **4.2 to 5.3% of core 0** |

A plain C decoder is expected at 6 to 8% [E], in line with Helix's published 21 to 30 MHz on ARM9. Worst-case frames (eight-short blocks, VBR peaks) may run 30 to 40% above the mean [E].

**Arithmetic.** Single-precision float throughout, on the FPU. The C sources build with `-ffp-contract=off` and the assembly uses separate multiply and add, because a fused multiply-add holds the M33 FPU for longer than the pair does (measured on the EQ kernels, see "EQ kernel" notes in `current_architecture.md`). Each assembly kernel performs its operations in the same order as the C version, so the two are bit-identical and QEMU can prove it.

## 6. Design

### 6.1 Negotiation

- A second endpoint, SEID 2, on RP2350 radio builds. SEID 1 stays SBC. Once either is configured, both report in use.
- Capability element `07 08 00 02 C0 01 8C 83 E8 00`. That is MPEG-2 and MPEG-4 AAC LC, 44.1 and 48 kHz, one and two channels, VBR, 256,000 bit/s.
- `set_config()` accepts exactly one object type, one rate and one channel count, and a bitrate of zero (unknown) or at most 256,000.
- On a reconnect where DSPi is the initiator, the source endpoint search prefers an AAC source and falls back to SBC.
- A new radio setting, stored with the other Bluetooth settings, turns the AAC endpoint off. Default on.

### 6.2 Media path

- RTP header as today. AAC has no A2DP payload header. The marker bit ends a frame, so a frame split across packets is appended to one open ring record and committed on the marker.
- The record holds the LATM AudioMuxElement as received. The parser checks the in-band StreamMuxConfig against the negotiated configuration (one program, one layer, AAC LC, 1,024-sample frames), reads the payload length, and hands the decoder a bit offset, because the AAC frame is not byte aligned inside LATM.
- Media time is counted in samples, 1,024 per frame, replacing the SBC-specific count.
- Element handling. SCE and CPE are decoded, DSE and FIL are skipped, and a frame containing PCE, CCE or LFE is rejected. A rejected or damaged frame counts as bad and plays as a faded gap through the existing cut path, with the overlap cleared.

### 6.3 Playout

- **Stage of 512 samples.** The spectrum buffer is reused for the next frame, so decoding of frame n+1 can start only after frame n has been fully moved to the stage. The stage must therefore cover a whole frame's decode. At 512 samples it holds at least 10.9 ms when that decode starts, against a worst-case 1.6 ms of decode work [E]. A 128-sample stage holds 2.9 ms, which is not enough once the DSP load on core 0 is counted. `BT_PLAY_STG` becomes 512 on RP2350 radio builds only.
- **Steps of at most 60 µs.** The existing rule (`DECODE_SLICE_US`) stands. An AAC frame becomes about 40 steps. Each is a run of spectral sections, one stereo or TNS pass, one FFT stage, or one run of windowed output into the stage.
- **Depth and trim in samples.** Trim room, fill statistics and the "one packet" term are converted from frames to samples. A trim uses the existing decode-and-discard path (`skip`), so it stays sample-exact and does not remove 23 ms at a time.
- **Clock estimate.** Unchanged in principle. Fill is measured in samples including the stage and the part of the current frame not yet output, so its resolution does not degrade to one frame.
- **Delay report.** Recomputed at configuration. The codec term becomes one AAC frame.

### 6.4 Decoder files

| File | Content |
|---|---|
| `radio/aac_dec.c`, `aac_dec.h` | Side information, sections, scalefactors, stereo, PNS, TNS, step driver. SDK-free, builds on the host |
| `radio/aac_tables.h` | Generated tables (flash images copied into `codec_dec`), with the generator in `tools/aac_test` |
| `spdif_input.c`, `codec_stream.h` | `CodecDecoder` gains the AAC table member and the owner tag |
| `radio/aac_latm.c` | LATM and StreamMuxConfig parsing |
| `radio/aac_dec_m33.S` | The three kernels |
| `radio/aac_prof.h` | Bench stage profiler, sibling of `sbc_prof.h` |

### 6.5 Output slot alignment

Nothing here touches output timing. AAC changes only what fills the playout stage. A codec change happens at a stream start, which already runs the existing lock handshake. No new reset or resync path is added.

### 6.6 Host interface

- `RADIO.BT_AUDIO_STATUS` gains appended fields: codec (0 SBC, 1 AAC), the six AAC configuration bytes, and the mean bitrate of the last second. Existing fields keep their offsets and meaning, so strict clients such as the ESP32 front panel are unaffected. Fill fields documented as "SBC frames" become "frames of the active codec".
- One new setting for AAC on or off, with its command and notify event.
- Console and DSPi Link follow-ups are owed for both.

## 7. Phases and gates

**Hardware on hand (2026-12-11).** A Pico W (RP2040 with the radio) and a plain Pico 2 (RP2350, no radio). There is no Pico 2 W. Phase 0 only records packets, so it runs on the Pico W. Phases 1 to 3 need no radio: the decoder is benched on the Pico 2 through the injector, as the SBC kernels were. Phase 5, and any on-air test of Phase 4, needs a Pico 2 W.

**Phase 0: capture.** A bench build (`-DDSPI_AAC_PROBE=ON` on a radio bench build, either platform) advertises the AAC endpoint and measures the media without playing it. `DIAG.BT_AAC_PROBE` and `tools/radio/aac_probe.py` report what an iPhone, a Mac and an Android phone negotiate and send. The phone must open the stream itself, because a reconnect that DSPi initiates always configures SBC.
- Gate: object type, VBR flag, negotiated bitrate, the LATM header forms, and the largest frame over 30 minutes of music are on record. The largest frame is at most 1,536 B, or the VBR bit is cleared from the capability.
- Gate: the bytes of any 12 consecutive frames at 44.1 kHz (13 at 48 kHz) fit the ring content budgeted in section 4.3.
- Met from the source: the media channel takes a whole packet. DSPi advertises an L2CAP media MTU of 1,000 B and reassembles 1,024 B (`BT_L2_MTU_MEDIA`, `BT_L2_REASM`) [S], above Apple's recommended 885 B.

**Phase 0 first capture (2026-12-11, one phone, 5.3 s, Pico W).** A short first look, not the 30-minute run the gates ask for.

| Item | Measured [M] |
|---|---|
| Configuration set by the phone | MPEG-2 AAC LC, 44.1 kHz, stereo, VBR, 256,000 bit/s (`80 01 04 83 E8 00`) |
| Packets per frame | One. 0 fragments in 227 frames |
| RTP marker bit | Never set |
| RTP timestamp step per frame | 24, not 1,024 |
| LATM header | `47 FC 00 00 B0 90 80 03 00`, StreamMuxConfig in every frame, audioMuxVersion 1, then PayloadLengthInfo. 10 to 12 B |
| Frame sizes | Two clusters, 256 to 383 B and 640 to 767 B. Largest 755 B, which is a 743 B payload, the mean frame at 256 kbit/s |
| Largest 12 consecutive frames | 8,830 B against a 9,566 B limit |
| Packets lost | 0 |

What this changes in the design.
- **The marker bit cannot delimit frames.** Section 6.2 assumed it could. The media path takes one AudioMuxElement per packet and reads its length from PayloadLengthInfo. A packet shorter than that length is the start of a fragmented frame, which is finished by the following packets.
- **RTP timestamps are not sample counts on this phone.** Media time is counted at 1,024 samples per frame, as section 6.2 already says. Nothing may depend on the RTP step.
- **The bitrate moves in steps.** The two clusters match 128 and 256 kbit/s. The decoder and the byte-counted ring handle that without change.

**Wi-Fi coexistence halves the phone's bitrate (2026-12-11, same phone, Pico W) [M].** With DSPi joined to Wi-Fi (2.4 GHz channel 9, RSSI -41 dBm) the phone sent 256 kbit/s for two seconds, then fell to 125 kbit/s and held it within 1 kbit/s for minutes. No packet was lost. With `RADIO.WIFI_ENABLE` set to 0 and nothing else changed, the rate climbed about 25 kbit/s every five seconds and settled at 236 kbit/s within 25 seconds, without a reconnect. The same link had carried SBC at 328 kbit/s with Wi-Fi on, so the phone lowers its AAC rate on its own judgement of the link, not for lack of capacity. The Pico W shares one radio and antenna between Wi-Fi and Bluetooth. Consequences.
- Size and test for the full 256 kbit/s, but expect users with Wi-Fi control enabled to hear about half that.
- The plateau was 236, not 256 kbit/s. Whether that is the phone's ceiling at this cap is a question for the long capture.
- The radio's coexistence mode fixes it. See the next table.

**Coexistence mode against bitrate and Wi-Fi response (2026-12-11, same phone and network, Wi-Fi joined, power save PM0) [M].** `btc_mode` was written live with `radio_status.py --btc-mode N` while the phone streamed. Bitrate is the settled 5-second figure. Ping is 40 echoes at 0.5 s from a Mac on the same network, taken while the stream ran.

| `btc_mode` | AAC bitrate, kbit/s | Ping avg / max, ms | Note |
|---|---|---|---|
| 0 | 157 | 4.6 / 15 | Coexistence off |
| 1 | 125 | 15 / 99 | Today's setting, from the radio's NVRAM. Three runs, 52 to 122 ms max |
| 2 | 125 | not measured | |
| 3 | 236 | 69 / 797 | Full bitrate, Wi-Fi response badly hurt |
| 4 | 236 | 7.9 / 53 | Full bitrate, Wi-Fi response no worse than mode 1 |
| 5, 6, 7 | 125 | not measured | |
| 8 | n/a | n/a | Refused, reads back 1 |

No Bluetooth packet was lost in any mode, and Wi-Fi stayed joined throughout. Mode 4 is the candidate. Limits of this result: one phone, one access point at -42 dBm, one short run per mode, an idle Wi-Fi link, and no SBC lateness figures under mode 4.

**The same modes with Wi-Fi traffic (2026-12-11) [M].** Load is 400 B pings from a Mac, answered by DSPi, for 20 to 30 s per run while the phone streamed. `btc_mode` values are thought to be Broadcom's (0 off, 1 full time-sharing, 3 lite, 4 parallel for separate antennas, 8 default). That reading is from memory and unconfirmed.

| Load | `btc_mode` | AAC, kbit/s | Bluetooth packets lost | Later than 20 / 40 / 60 ms | Pings answered | Ping avg / max, ms |
|---|---|---|---|---|---|---|
| 10 a second | 1 | 124 | 0 | n/a | 190 of 193 | 16 / 261 |
| 10 a second | 4 | 236 | 0 | n/a | 191 of 193 | 7.3 / 61 |
| 50 a second | 1 | 125 | 0 | n/a | 854 of 859 | 12 / 135 |
| 50 a second | 4 | 236, 209 | 0 | n/a | 859 of 860, 863 of 864 | 11 / 239, 8.9 / 111 |
| Flood, about 450 a second | 1 | 125 | 0 | 262 / 41 / 7 | 2,239 of 12,894 | max 1,474 |
| Flood | 4 | 228, 228 | 0 | 21 / 0 / 0, 20 / 0 / 0 | 222 of 14,415, 301 of 14,487 | max 28,823 |
| Flood | 3 | 237 | 0 | 29 / 1 / 0 | 0 of 14,398 | none |
| Flood | 0 | 126 | 285 | 400 / 363 / 336 | 975 of 14,846 | max 2,784 |

Reading.
- Mode 4 never cost a Bluetooth packet and cut late arrivals by about ten times, at every load.
- Up to 50 pings a second (about 180 kbit/s each way, well above Wi-Fi control traffic) mode 4 answered as well as mode 1.
- Under a flood, mode 4 gives the air to Bluetooth and Wi-Fi nearly stops: about 13 frames a second reached DSPi against 236 in mode 1. The flood is more than the unit handles in any mode, since mode 1 answered only 17 %.
- Mode 0 is the only mode that lost Bluetooth packets. Mode 3 stopped Wi-Fi outright under flood.
- The Wi-Fi link dropped and rejoined twice during the flood runs, once in a mode 1 run and once in the mode 0 run.
- Untested: AirPlay (a sustained Wi-Fi stream) with the Bluetooth sink connected, weak Wi-Fi signal, a second phone, SBC.

**Phase 0 long capture, iPhone (2026-12-11, Pico W, Wi-Fi joined, coexistence switch active) [M].** 1,863 s of music, 80,251 frames.

| Gate or item | Measured | Limit |
|---|---|---|
| Largest frame | 720 B | 1,536 B |
| Largest 12 consecutive frames | 8,547 B | 9,566 B |
| First and largest frame length against the LATM header | Equal | Equal |
| Packets lost | 0 | |
| Fragments | 0 | |
| Mean bitrate, and per-minute range | 230 kbit/s, 216 to 237 | |
| Peak one-second bitrate | 243 kbit/s | 256 |

Every gate passes for this phone. The iPhone's ceiling under a 256 kbit/s cap is about 237 kbit/s. The probe's histogram counters are 16-bit and one wrapped in this run, so the histogram is not quoted. A Mac and an Android phone are still owed.

**Phase 1: host decoder.** `aac_dec.c` and `aac_latm.c` in C, with `tools/aac_test`. Test vectors are encoded on macOS with `afconvert` (the encoder iPhones use) at 256 kbps CBR and VBR, 44.1 and 48 kHz, mono and stereo, plus encodes chosen to exercise short blocks, TNS, intensity stereo and PNS.
- Gate: PCM16 output within one LSB of a reference decode on every vector, and every tool exercised by at least one vector.
- Gate: Huffman table size measured. Side information under its 1,024 B cap.

**Phase 1 result (2026-12-11, host only).** `radio/aac_dec.c`, `aac_dec.h`, `aac_latm.c` and the generated `aac_tables.h` exist and pass `tools/aac_test/run.sh`. No firmware image builds them yet. The step driver is in `aac_dec.c` as section 6.3 asks. A step is element parsing, a run of 256 spectral coefficients, one TNS filter, one FFT stage or one short window, and output then goes out in runs of any length.

| Gate | Result |
|---|---|
| PCM16 within 1 LSB of a reference decode on every vector | Pass. 19 vectors against FFmpeg 7.1.1's decoder, worst 1 LSB on each, mean 0.0005 to 0.0012 LSB on the encoder vectors [M] |
| Every tool exercised | Pass. The decoder's own counters show all four sequences, both shapes, books 1 to 11, escapes, M/S, intensity in and out of phase, PNS, correlated PNS, TNS long and short, pulse data, grouping, split-window CPE, DSE, FIL [M] |
| Huffman table size | 5,068 B of spectral tables plus 33 B of bases and widths, against 6,144 B [M]. The scalefactor book is 600 B in flash |
| Side information under 1,024 B | Pass. `AacSide` is 804 B on the M33 (824 B on the 64-bit host), static-asserted. Largest occupied in one frame 628 B [M] |

The vectors come from Apple's encoder (`afconvert`) at 256 and 128 kbit/s, CBR and VBR, 44.1 and 48 kHz, mono and stereo. Others come from FFmpeg's encoder set to use TNS, intensity, PNS and M/S. A synthetic writer adds pulse data, which neither encoder emits. Every frame is also decoded through LATM in three header forms, the captured iPhone header among them, and must match the raw decode bit for bit. PNS needed no exclusion: the test seeds the noise generator as FFmpeg does, so noise bands match too. Correlated PNS is not in FFmpeg, so it is checked against the left channel's vector.

Sizes against section 4 [M, Cortex-M33].

| Item | Planned | Built |
|---|---|---|
| Spectrum | 8,192 | 8,192 |
| Overlap | 4,096 | 4,096 |
| Side information cap | 1,024 | 804 used of 1,024 |
| Sine long, KBD long, sine short, KBD short | 4,096, 4,096, 512, 512 | the same |
| FFT twiddles | 1,024 | 2,052, a quarter-wave table that also serves both post-rotations |
| x^(4/3) | 512 | 512 |
| Spectral Huffman | 6,144 | 5,101 with bases and widths |
| **Tables total** | **16,896** | **16,884** |

**One deviation from section 4.2.** The sine window can be the pre-rotation table but not the post-rotation table as well. The two rotations' phases must add up to pi / (4M). The sine window holds only odd multiples of pi / (4M), and two odd multiples cannot add up to one. So one rotation needs even multiples, which the window does not hold. The pre-rotation, exp(-j pi (4k + 1) / 4M), reads the window as planned. The post-rotation, exp(-j pi n / M), reads a quarter-wave table of sin(pi i / 1024) for i = 0 to 512. That table also gives the 512-point and 64-point FFT twiddles at strides 4 and 32. It costs 2,052 B, 1,028 B more than the planned twiddle line. The smaller Huffman tables pay for it, so the total stays under the target. The alternative, a constant extra rotation per output, would have cost about 4,000 multiplies per stereo frame for no RAM saved within `codec_dec`. The formula in section 4.2, pi (8k + 1) / 4096, is the twiddle of a 1,024-point transform, not a 2,048-point one.

Other Phase 1 findings.
- **Apple's constrained VBR can exceed the ring budget on harsh material.** At 256 kbit/s, one second of white-noise bursts gave single frames up to 1,386 B (44.1 kHz) and 1,402 B (48 kHz). Twelve consecutive frames reached 16,057 B, against the 9,566 B of section 4.3 [M]. Material that harsh is unlike music, and CBR stayed at 9,336 B. The Phase 0 long capture settles what phones send.
- **TNS constants.** FFmpeg prints its TNS coefficient tables to 8 decimals. Ours are computed from the standard's formula. Random order-12 filters with parcors of ±0.78 put the two up to 4 LSB apart at 28,000 amplitude. The same stream built with FFmpeg's constants matched within 1 LSB [M]. Real encoder vectors never showed it.
- **Invalid window transitions.** A stream that goes straight from eight-short to long, which no valid encoder sends, decodes without fault but not as FFmpeg decodes it. Each decoder windows such a frame its own way.
- **C code size.** `aac_dec.c` is 12,536 B of code and `aac_latm.c` 3,324 B at `-O2` for the M33 [M]. Speed is a Phase 2 measurement.

**Phase 2: firmware C path on the bench.** Decoder in the RP2350 bench image, fed by the injector, with the stage profiler.
- Gate: cycles per stage measured with every table in `codec_dec`.
- Gate: the static asserts of sections 4.3 and 4.4 hold, and an S/PDIF AC-3 and DTS regression pass shows the shared state is handed over cleanly in both directions.

**Phase 2 result (2026-12-11, Pico 2, `build-rp2350-aacbench`, 307.2 MHz) [M].** Plain C at `-O2 -ffp-contract=off`, code in flash through the XIP cache, all 16,884 B of tables in `codec_dec`. 347 frames each of Apple 256 kbit/s constrained VBR and CBR, 44.1 kHz stereo, three passes. The PCM checksum matched the host on both vectors in every pass, so the device is bit-exact with the host build.

| Vector | Mean cycles a frame | Core 0 | Worst frame |
|---|---|---|---|
| Apple VBR | 610,982 | 8.57 % | 898,404 (12.6 %) |
| Apple CBR | 627,340 | 8.79 % | 853,305 (12.0 %) |

| Stage | Mean cycles a frame | Core 0 |
|---|---|---|
| FFT and bit reversal | 170,495 | 2.39 % |
| Window, overlap, PCM16 | 158,673 | 2.22 % |
| Huffman and dequantise | 140,208 | 1.97 % |
| Element side information | 30,698 | 0.43 % |
| Stereo, PNS, zero bands | 29,969 | 0.42 % |
| TNS | 26,836 | 0.38 % |
| IMDCT post-rotation | 20,476 | 0.29 % |
| IMDCT pre-rotation | 19,020 | 0.27 % |
| LATM and frame begin | 8,970 | 0.13 % |
| Overlap save | 6,711 | 0.09 % |

- The section 5 estimate for plain C was 6 to 8 %. The measurement is 8.6 to 8.8 %.
- Three stages hold 77 % of the cost: the FFT, the window and overlap, and the Huffman read. They are the Phase 3 kernels.
- Steps are far over the 60 us target: the longest spectrum step is 324 us, TNS 287 us, an output run of 128 pairs 256 us, an element step 176 us. Phase 3 must make the steps smaller as well as faster.
- XIP: about 82 cache misses a frame with the code in flash.
- The table copy into `codec_dec` takes 725 us, once per stream.
- Still owed: the S/PDIF AC-3 and DTS regression on a real stream, for the `codec_dec` hand-over.

**Phase 3: kernels.** `aac_imdct_m33`, `aac_window_m33`, `aac_spectrum_m33`, each checked bit-identical against C under QEMU (`tools/aac_test/m33_check.sh`).
- Gate: mean decode at or under 5.5% of core 0 at 307.2 MHz on the Apple 256 kbps VBR vectors. No step over 60 µs, no slice over 100 µs.
- Gate: permanent RAM at or under 7,000 B (7,600 B since 2026-12-11, section 4.5), measured as the growth of `.data` plus `.bss` against the pre-AAC build, and `check_ram_placement.py` passes with the 6,936 B budget rise.

**Phase 3 result (2026-12-11, Pico 2, `build-rp2350-aacbench`, 307.2 MHz) [M].** Six kernels in `radio/aac_dec_m33.S` (Huffman read, TNS, three transform passes, two-term windowing) plus five RAM-pinned C steps, the rest of the C at `-Os` from flash. Both checksums matched the host in every pass. Design, sizes and the full stage table: `current_architecture.md` "AAC M33 kernels (RP2350)".

| Gate | Result |
|---|---|
| Mean decode, VBR, at or under 5.5 % | 4.10 % (292,273 cycles); CBR 4.17 % |
| No call over 60 µs | longest 51.0 µs (IMDCT pass); spectrum 50.5, output run of 64 pairs 50.5, element 43.7, LATM 42.7, TNS 35.7 |
| No slice over 100 µs | 95 µs |
| Permanent RAM at or under 7,000 B | 5,508 B of `.data` (kernels 3,684, C steps 1,782, veneers 40, alignment 2), `.bss` +0 in the product; `check_ram_placement.py` passes with a 5,508 B rise |
| Kernels bit-identical to C under QEMU | `tools/aac_test/m33_check.sh`, 12,321,536 B identical |

- The longest calls come from cold XIP code more than from work, so the steps that passed 60 µs run from RAM. Element parsing and output stay in flash.
- `AacSide` grew from 824 to 920 B (still under its 1,024 B cap). `AacTables` is unchanged at 16,884 B.
- The step and output-run sizes are now 128 coefficients, 128 TNS samples, 64 scalefactors and 64 pairs, and the overlap is saved a block at a time during output.

**Phase 4: stream layer.** Second endpoint, LATM media path, variable ring records, 512-sample stage, sample-based trim.
- Gate: all `tools/radio_test` suites pass, with new cases for fragmented frames, a drop during decode, codec change between streams, and SBC behaviour unchanged byte for byte.

**Phase 4 result (2026-12-11, built and host-tested; not run on hardware).** Build option `DSPI_BT_AAC` (RP2350 radio only, default OFF), image in `build-rp2350-btaac`. Design and layout: `current_architecture.md` "Bluetooth AAC stream".

| Gate | Result |
|---|---|
| All `tools/radio_test` suites pass | ALL PASS, with three new builds: `bt_host_test` and `bt_notify_test` with `-DDSPI_BT_AAC`, and `bt_play_aac_test` |
| Fragmented frames | host: marker on the last packet, on none, on every packet, a split header, two elements in a packet, 2,000 random elements; playout: pieces of 97 and 300 B, sample-exact against the reference decode |
| A drop during decode | stops at 20 points of a frame's steps, a frame in its steps dropped for room, aborts of an open record: ring consistent at every step, exact after |
| Codec change between streams | SBC to AAC to SBC and back, at the host and on one playout |
| SBC unchanged byte for byte | shipping images byte-identical (sha256 below); `bt_play_test` prints the same 50 lines with and without `DSPI_BT_AAC`; the whole `bt_host_test` suite passes in the AAC build |
| Permanent RAM at or under 7,000 B | +5,616 B against `build-rp2350`: `.data` +5,512 (decoder 5,200, stream 312), `.bss` +104 (`BtHost`); `check_ram_placement.py` passes all three images with no budget change |
| Vectors | both Apple 256 kbit/s vectors rewrapped in the iPhone's LATM form hash to their `.sum` (records and PCM) before the playout runs |

Shipping images: `build-rp2040` `d35cc8d7...efbb8` and `build-rp2350` `a7352a75...2fa6f`, unchanged by the work. (The later SBC loss fix of 2026-12-11 changes both shipping images by design. With no loss, `bt_play_test` still prints the same 50 lines.)

- **Ring.** The layout leaves 12,312 B of ring. Apple's CBR vector peaks at 9,511 B over 12 frames and plays without a drop. The white-noise VBR vector peaks at 16,261 B over 12 frames and can overflow it; the excess goes as whole frames through the cut. The phones' long captures decide whether that matters.
- **Element boundaries.** The marker is never used; sizes come from the LATM header. After a lost first packet the rest of that element can look like a `useSameStreamMux` element, so while every element carried a StreamMuxConfig such a start is refused after a loss. This rule was found by the random-loss test.
- **A failed frame** plays as 1,024 samples of silence instead of going through the cut, so media time holds. The frame after it starts from a reset decoder.
- **Inline decode.** A pull that finds the stage empty still decodes inline, as with SBC. For AAC that can be a whole frame's steps in one pull. Phase 5's no-inline-decode gate covers it.
- **Not done here.** No hardware run: the bench injector only feeds SBC, and an AAC mode would need the frames embedded and a new injector path. CPU, slice length, underruns and ring fill on the device are Phase 5 numbers. (Since done on a Pico 2: "Phase 4 device result" below.)

**Phase 4 device result (2026-12-11, Pico 2 with no radio, 307.2 MHz) [M].** Image `build-rp2350-btaac-bench` (`-DDSPI_BT_AAC=ON -DDSPI_RADIO_BENCH=ON`). `DIAG.BT_AAC_INJECT` sends both Apple vectors, looped, as RTP media packets into `bt_av_rx()` in the iPhone's framing, one element per 1,024 samples at 44.1 kHz from a timer; everything after AVDTP is the product path. Design: `current_architecture.md` "Bluetooth AAC injector (bench)". Driver: `tools/radio/bt_aac_inject.py`. Decode % is decode-ahead time plus inline-decode time over wall time, after the first 10 s, from runs without the PCM hash (which adds about 0.6 %).

The first runs failed two gates, and two stream-layer changes followed (see `current_architecture.md` "Bluetooth AAC stream").
- `aac_decode_step()` ran from flash, so each slice opened on cold XIP lines. Decode was 5.5 to 5.75 % of core 0, the first frame's begin took 73 to 80 µs, and output runs reached 60 to 72 µs, 16 of 18 of them the first step of their slice. In RAM: decode 4.5 %, mean output run 18.8 to 9.2 µs, frame begin 59 µs worst. `.data` +816 B.
- Slices reached 101 to 111 µs with no step over 60: the next step was predicted from the last, and a 9 µs output run can precede a 59 µs frame begin. No AAC step now starts after 40 µs. `.data` +32 B.
- Also measured and not kept: output runs started only with room for a whole run (−0.35 % with the step dispatcher in flash, −0.05 % in RAM); 32-pair runs (+0.45 %, no shorter worst step).

Final image (both changes):

| Run | s | Decode % | Worst step µs (kind) | Worst slice µs | Inline pulls | Underruns | Ring bytes min/mean/max | Queued samples min/mean/max | Lost pkts / cuts / gaps | Trim ppm |
|---|---|---|---|---|---|---|---|---|---|---|
| VBR clean | 301 | 4.47 | 61 (decoder) | 99 | 0 | 0 | 126 / 4,962 / 11,503 | 7,706 / 8,215 / 9,167 | 0 / 0 / 1 | +0.02 |
| CBR clean | 300 | 4.55 | 73 (decoder) | 108 | 0 | 0 | 4,871 / 5,467 / 7,473 | 7,664 / 8,175 / 9,167 | 0 / 0 / 1 | +0.07 |
| Heavy DSP (4-way, `cpu0_load` 28 %) | 300 | 4.48 | 60 (begin) | 88 | 0 | 0 | 126 / 4,980 / 11,503 | 7,754 / 8,256 / 9,167 | 0 / 0 / 1 | 0.00 |
| Sender +40 ppm | 300 | 4.48 | 61 (decoder) | 93 | 0 | 0 | 126 / 4,999 / 11,503 | 7,704 / 8,278 / 9,167 | 0 / 0 / 1 | +46.7 (peak +48.5) |
| Sender −40 ppm | 180 | 4.51 | 61 (begin) | 93 | 0 | 0 | 108 / 4,928 / 11,503 | 7,615 / 8,165 / 9,167 | 0 / 0 / 1 | −47.2 |
| Jitter 20 ms, 150 ms stall every 10 s | 180 | 4.50 | 60 (output) | 92 | 0 | 0 | 0 / 4,948 / 11,834 | 747 / 8,172 / 9,209 | 0 / 0 / 1 | −1.6 (peak 6.1) |
| iPhone arrival pattern | 180 | 4.46 | 66 (output) | 100 | 0 | 0 | 0 / 3,721 / 11,503 | 1,328 / 6,414 / 10,191 | 0 / 1 / 1 | +2.8 (peak 17.0) |
| Every element in two packets | 180 | 4.49 | 58 (decoder) | 93 | 0 | 0 | 126 / 4,957 / 11,503 | 7,705 / 8,215 / 9,167 | 0 / 0 / 1 | +0.02 |
| CBR, steps timed with IRQs masked | 300 | 4.49 | 71 (decoder) | 96 | 0 | 0 | 4,871 / 5,528 / 7,473 | 7,748 / 8,260 / 9,167 | 0 / 0 / 1 | +0.04 |
| One packet in 1,000 lost | 180 | 4.46 | 78 (output) | 114 | 0 | 760 (9.2 s) | 0 / 2,242 / 11,503 | 64 / 4,245 / 9,167 | 10 / 0 / 11 | −300 (pinned) |
| CBR with PCM check | 121 | 5.12 | 67 (decoder) | 99 | 0 | 0 | 4,871 / 5,525 / 7,473 | 7,750 / 8,261 / 9,167 | 0 / 0 / 1 | 0.00 |

Runs on the image with only the dispatcher change (slices not yet capped) add: VBR and CBR PCM checks, one packet in 50 lost (2.55 %, 654 underruns totalling 84 s, 356 inline pulls up to 1,182 µs, trim pinned at −300 ppm), and jitter 20 ms with a 250 ms stall (18 underruns, one per stall: the stall is longer than the 200 ms depth). The single gap every run shows is the stream's first element, which always carries the flag.

| Gate (device) | Result |
|---|---|
| No underrun | Pass on every run without losses, the iPhone pattern and 150 ms stalls included. Fails with any packet loss (below) |
| No inline decode | Pass on every run without losses: 0 pulls decoded and 0 deliveries forced. The suspected inline path runs only once the queue has collapsed (one packet in 50 lost) |
| No call over 60 µs | Fail. VBR 61 µs (2 steps in 5 min), CBR 73 µs (26 steps in 5 min), heavy DSP 60 µs. Below |
| No slice over 100 µs | Pass on VBR (99), heavy DSP (88), ±40 ppm (93), jitter (92), iPhone pattern (100), fragmented (93). Fail on CBR (108, 4 slices), from the long CBR step plus interrupts |
| Trim inside ±300 ppm | Pass without losses: ±48.5 ppm at most |
| Mean decode at or under 5.5 % | Pass: 4.46 to 4.55 % on every run, unchanged by heavy DSP |
| PCM bit-exact with the host | Pass: first loop equals the `.sum` on VBR (`0xe6925cb3`) and CBR (`0xc99f9148`); every later loop (12 of 12 each) equals the second |

- **The long CBR step is decoder work, not the stream layer.** (Fixed since: "Phase 4 loss and step fixes" below.) It is one `aac_dec_step()` of frame 136 of the CBR vector (0-based), 71 to 75 µs on every loop, with interrupts masked too. Phase 3 timed the longest call at 51 µs; this step needs splitting in the decoder. The rare 61 µs VBR steps do not open their slice and vanish with interrupts masked, so they are interrupt time inside the step.
- **Losses are not concealed.** (Fixed since: "Phase 4 loss and step fixes" below.) A lost element removes 1,024 samples from the queue and nothing puts them back but the trim: at 300 ppm one frame takes 77 s to recover. One packet in 1,000 (6 elements in 180 s) drained the queue to 30 ms; with a frame's decode spread over about 11 ms of slices it then underran 760 times. One in 50 collapsed it. The fix is a playout design change (silence for each lost element, counted from the sequence gap or the RTP step, or a refill to depth after an underrun), not a small one. Real A2DP links lose packets rarely, but Phase 5 must look at it.
- **Clock.** A +40 ppm sender drives the trim through +40 ppm at about 100 s, to a +48.5 ppm peak at 200 s, and +46.4 ppm at 300 s, still falling. −40 ppm is symmetric. The trim reads about 7 ppm past the sender after 3 to 5 minutes; whether that is the servo still settling or the PLL's ppm scale was not settled here.
- **Ring.** VBR used at most 11,503 of 12,312 B, CBR 7,473 B. The iPhone pattern's bursts filled it once (one overflow drop through one cut in 180 s).
- **Not verified.** No radio and no phone: Phase 5's on-air gates remain. Delays from the radio poll are not in these numbers.

**Phase 4 loss and step fixes (2026-12-11, same bench) [M].** Two changes, described in `current_architecture.md` "Bluetooth loss concealment" and "Bluetooth AAC stream" (Scalefactor steps and the table copy).
- Loss. Each lost element is now played as 1,024 samples of silence with the overlap cleared, counted at the next element from the RTP delta over a step learned from the stream (never read as samples) and kept within what the lost packets could have held. More than 16 lost elements, or a count that cannot be trusted, re-takes the clock reference or refills instead. SBC had the same defect (a sequence gap only fed the lateness statistics). It was fixed the same day through the same loss-record path, in the shipping image on both platforms (`current_architecture.md` "Bluetooth loss concealment").
- Long step. The 71 to 75 µs step was the scalefactor parse of 64 bands of an EIGHT_SHORT frame, flash code at about 1 µs a band when the stream path has evicted it. `SF_STEP` is now 32. The table copy reads through the uncached alias so it no longer flushes the cache before the first frame.
- Injector additions for these runs: RTP time in the iPhone's milliseconds (default) or in samples, burst loss, and a second GET page with the loss count, concealed elements and underrun recovery.

Image `build-rp2350-btaac-bench` with both changes. Rows marked rerun or IRQs masked were run after the matrix on the same image.

| Run | s | Decode % | Worst step µs (kind) | Worst slice µs | Inline pulls | Underruns | Queued samples min / mean / max | Reference ms | Packets lost / elements concealed | Trim ppm final (peak) |
|---|---|---|---|---|---|---|---|---|---|---|
| VBR clean | 300 | 5.08 | 55 (output) | 85 | 0 | 0 | 7,748 / 8,257 / 9,167 | 199.8 | 0 / 0 | +0.00 (0.2) |
| CBR clean | 300 | 5.14 | 54 (output) | 88 | 0 | 0 | 7,750 / 8,260 / 9,167 | 199.9 | 0 / 0 | +0.00 (0.0) |
| Heavy DSP (4-way) | 301 | 5.08 | 57 (output) | 86 | 0 | 0 | 7,756 / 8,256 / 9,167 | 199.8 | 0 / 0 | −0.01 (0.1) |
| Sender +40 ppm | 300 | 5.08 | 55 (output) | 87 | 0 | 0 | 7,750 / 8,325 / 9,167 | 200.0 | 0 / 0 | +46.58 (48.5) |
| Sender −40 ppm | 180 | 5.11 | 52 (decoder) | 86 | 0 | 0 | 6,371 / 6,929 / 9,167 | 170.4 | 0 / 0 | −47.17 (47.8) |
| Jitter 20 ms, 150 ms stall every 10 s | 180 | 5.06 | 53 (decoder) | 84 | 0 | 0 | 694 / 8,134 / 9,172 | 207.1 | 0 / 0 | −1.22 (7.4) |
| iPhone arrival pattern | 180 | 5.02 | 72 (output) | 85 | 0 | 0 | 1,499 / 6,541 / 10,191 | 195.2 | 0 / 0 | +3.73 (14.1) |
| Every element in two packets | 181 | 5.12 | 52 (decoder) | 84 | 0 | 0 | 6,459 / 7,003 / 9,167 | 170.6 | 0 / 0 | +0.02 (0.1) |
| CBR, steps timed with IRQs masked | 300 | 5.09 | 53 (decoder) | 89 | 0 | 0 | 7,663 / 8,173 / 9,167 | 197.9 | 0 / 0 | +0.04 (0.4) |
| One packet in 1,000 lost | 181 | 5.11 | 52 (decoder) | 85 | 0 | 0 | 5,437 / 6,999 / 9,167 | 170.5 | 10 / 10 | +0.00 (0.1) |
| One packet in 50 lost | 180 | 4.96 | 64 (output) | 87 | 0 | 0 | 6,685 / 8,189 / 9,167 | 198.9 | 213 / 213 | −0.01 (0.1) |
| CBR, one packet in 50 lost | 180 | 5.06 | 65 (output) | 86 | 0 | 0 | 6,729 / 8,241 / 9,167 | 199.9 | 158 / 158 | +0.00 (0.1) |
| Five packets in a row lost every 10 s | 180 | 5.05 | 55 (decoder) | 85 | 0 | 0 | 1,346 / 6,973 / 9,167 | 170.5 | 90 / 73 | +0.00 (0.1) |
| 250 ms stall every 10 s | 180 | 5.06 | 66 (output) | 106 | 1 | 17 | 64 / 7,706 / 10,876 | 187.6 | 0 / 0 | +0.01 (0.1) |
| One in 50 lost, RTP time in samples | 120 | 4.95 | 62 (output) | 86 | 0 | 0 | 6,679 / 8,184 / 9,167 | 198.8 | 142 / 142 | +0.00 (0.1) |
| One in 50 lost, every element in two packets | 120 | 4.90 | 77 (output) | 82 | 0 | 0 | 6,724 / 8,218 / 9,167 | 199.8 | 207 / 207 | +0.05 (0.2) |
| CBR with PCM check | 120 | 5.72 | 61 (output) | 86 | 0 | 0 | 7,754 / 8,265 / 9,167 | 200.0 | 0 / 0 | +0.06 (0.3) |
| VBR with PCM check | 120 | 5.68 | 59 (output) | 83 | 0 | 0 | 6,458 / 7,002 / 9,167 | 170.6 | 0 / 0 | +0.00 (0.0) |
| VBR with PCM check (rerun) | 120 | 5.65 | 60 (output) | 85 | 0 | 0 | 7,662 / 8,173 / 9,167 | 197.9 | 0 / 0 | +0.02 (0.1) |
| One packet in 1,000 lost (rerun) | 181 | 5.07 | 59 (output) | 84 | 0 | 0 | 6,726 / 8,256 / 9,167 | 199.8 | 10 / 10 | +0.07 (0.2) |
| iPhone pattern, IRQs masked | 180 | 4.93 | 64 (output) | 84 | 0 | 0 | 1,232 / 6,333 / 10,191 | 189.3 | 0 / 0 | +3.19 (14.3) |
| One in 50 lost, two packets, IRQs masked | 120 | 4.83 | 59 (begin) | 85 | 0 | 0 | 6,636 / 8,130 / 9,167 | 197.8 | 207 / 207 | −0.01 (0.1) |
| 250 ms stall, IRQs masked | 120 | 5.00 | 67 (output) | 105 | 1 | 12 | 74 / 7,727 / 10,827 | 187.8 | 0 / 0 | +0.00 (0.1) |

Every concealed count equals the elements a host replay of the injector's packetization says were hit (`r_elems` elements, MTU split at 988 B, drop and burst rules), except the burst run: its last burst (the final 3 elements of the run) had no later element to report it before the stop, so 73 of 76. No count was flagged unsure.

| Gate (device) | Result |
|---|---|
| Loss 1 in 1,000 and 1 in 50, 180 s: no underrun, no inline decode | Pass (both vectors at 1 in 50; also RTP time in samples and two packets an element) |
| Loss: trim inside ±50 ppm | Pass: 0.25 ppm at most |
| Loss: queue mean within a few ms of a clean run | Pass against the run's own reference (the mean sits 11.8 to 13.5 ms under the reference on every loss run, 12.6 on the clean runs). Pass outright on the rerun of 1 in 1,000 (8,256 against 8,257) and on 1 in 50 (8,189 VBR, 8,241 CBR). Three loss-free runs and two loss runs took a reference of 170.5 ms instead of 199.8, below |
| Burst (5 every 10 s) | Pass: no underrun, trim 0.1 ppm, 73 elements concealed |
| 250 ms stall: recover within about 1 s and stay | Pass: 17 underruns (one a stall), longest recovery 89 ms, lowest queue 1 to 6 s after a recovery 7,210 samples (163.5 ms, the reference 187.6). One inline pull of 927 µs and one overflow cut per run as the backlog lands |
| No call over 60 µs, both clean vectors | Pass: VBR 55, CBR 54, CBR with IRQs masked 53 (was 61, 73 and 71) |
| No slice over 100 µs, both clean vectors | Pass: 85, 88, 89 (was 99, 108, 96) |
| Steps over 60 µs elsewhere | Output runs only. With IRQs masked: 64 µs in the iPhone pattern (5 in 180 s, each first in its slice) and 67 µs in the 250 ms stall (2 in 120 s), both right after a burst of arrivals. The loss runs' 62 to 77 µs vanish with IRQs masked (59 µs), so they are interrupt time |
| Mean decode at or under 5.5 % | Pass on every run without the PCM hash (4.83 to 5.14 %) |
| Mean decode not raised noticeably | Not met as measured: clean VBR 5.08 % and CBR 5.14 % against 4.47 and 4.55. Below |
| PCM bit-exact | Pass: CBR first loop `0xc99f9148` and 12 of 12 later; VBR first loop `0xe6925cb3` and 12 of 12 later on the rerun. The matrix's VBR run was not judged (it took the 170.5 ms reference, whose settle discards samples, which stops judging) |

- **Decode CPU moves with the link layout.** (Fixed since: "Layout-steady decode" below.) On the image before the loss work, with `SF_STEP` 32, decode was 4.51 % (VBR) and 4.58 % (CBR). The loss code, the injector page and the table alias add no per-frame work on a clean stream, yet this image measures 5.1 %: the mean output run is 13.5 to 14.1 µs against 9.2 before, and the mean frame begin 13 to 15 µs against 20 to 28. Padding only the space between `render()` and `aac_dec_step()` on one tree by 1, 2 and 4 KB gave 4.90, 4.83 and 4.60 %. `aac_dec_output()`, `render()` and element parsing run from flash, so their XIP cache conflicts change whenever code linked before them changes. The 4.47 % baseline was one such layout. Pinning the output path in RAM would remove most of the spread but needs about 1,150 B against 560 B left in the AAC RAM budget.
- **The 170.5 ms reference.** Five of 23 runs settled about 29 ms lower, losses or not. It was seen once on the pre-loss image too and never in the earlier matrix. Every matrix run started seconds after the previous one stopped; the five reruns, each started 15 s after the last, all took the usual reference. The cause was not investigated. It does not affect the gates read against each run's own reference.
- **Not verified.** No radio and no phone. Several elements in one packet with a loss is not tested: no sender here does it. By design the packet bound then undercounts, so the count should be flagged unsure and the reference re-taken.

**Layout-steady decode (2026-12-11, same bench) [M].** The AAC RAM limit was raised to 7,600 B for this (section 4.5). Design and byte counts: `current_architecture.md` "AAC output path in RAM". Every figure is a clean 120 s run of `bt_aac_inject.py` without the PCM hash, steady decode % after 10 s, with mean step times by kind. A layout is the tree with 0, 1, 2 or 4 KB of retained padding placed in front of `aac_dec.c`'s code (a temporary change, removed), which moves every flash function of the decoder and everything linked after it.

Before, at a4cc5b1:

| Layout | VBR decode % | output run µs | frame begin µs | decoder step µs | CBR decode % | output run µs | frame begin µs | decoder step µs |
|---|---|---|---|---|---|---|---|---|
| +0 | 4.783 | 11.07 | 13.19 | 17.91 | 4.842 | 11.00 | 12.63 | 19.20 |
| +1 KB | 4.619 | 9.81 | 24.66 | 17.48 | 4.680 | 9.82 | 24.23 | 18.72 |
| +2 KB | 5.248 | 16.40 | 11.36 | 17.55 | 5.308 | 16.38 | 10.60 | 18.81 |
| +4 KB | 4.710 | 10.12 | 21.90 | 17.75 | 4.736 | 10.12 | 17.27 | 19.02 |
| Spread | 0.629 | | | | 0.628 | | | |

After, the final image:

| Layout | VBR decode % | output run µs | frame begin µs | decoder step µs | CBR decode % | output run µs | frame begin µs | decoder step µs |
|---|---|---|---|---|---|---|---|---|
| +0 | 4.449 | 8.22 | 8.17 | 17.73 | 4.505 | 8.28 | 7.92 | 18.99 |
| +1 KB | 4.391 | 8.34 | 6.32 | 17.49 | 4.453 | 8.35 | 6.21 | 18.72 |
| +2 KB | 4.412 | 8.47 | 5.73 | 17.54 | 4.463 | 8.42 | 5.65 | 18.76 |
| +4 KB | 4.393 | 8.22 | 9.36 | 17.50 | 4.480 | 8.17 | 10.13 | 18.79 |
| Spread | 0.058 | | | | 0.052 | | | |

What each step bought, measured the same way (bench image bytes; the product image figures are in the architecture section):

| Step | Layouts | VBR % range | CBR % range | Notes |
|---|---|---|---|---|
| Output path in RAM: `aac_dec_output()`, `render()`, `win2_shape()`; short and transition blocks split out to flash | 4 | 4.408 to 4.568 | 4.474 to 4.632 | output run 8.2 to 8.6 µs on every layout; frame begin still 11 to 27 µs |
| Plus the step dispatcher `aac_dec_step()` in RAM, element, ICS and transform glue behind it in flash | 4 | 4.433 to 4.556 | 4.460 to 4.587 | |
| Plus `tns_coefs()` to flash, 136 B back | 4 | 4.390 to 4.488 | 4.436 to 4.559 | spread 0.098 / 0.123; frame begin 12 to 27 µs tracks decode % |
| Experiment, over the limit: the StreamMuxConfig parse in RAM (+696 B) | 2 | 4.413, 4.444 | 4.465, 4.495 | frame begin 14.3 and 10.7 µs: the begin swing is the per-frame LATM parse |
| Instead, compare a repeated StreamMuxConfig with the last accepted one (+104 B code, +12 B `.bss`) | 3 | 4.382 to 4.421 | 4.434 to 4.488 | frame begin 6.5 to 10.9 µs |
| Final: plus the gap, skip and fade-in branches of the stream step to flash and one veneer for the flash steps | 4 | 4.391 to 4.449 | 4.453 to 4.505 | tables above |

| Gate (device, final image) | Result |
|---|---|
| Decode at or under 4.7 %, VBR and CBR | Pass: 4.391 to 4.449 % VBR, 4.453 to 4.505 % CBR over four layouts |
| Spread across layouts 0.1 points or less | Pass: 0.058 VBR, 0.052 CBR (was 0.629 and 0.628) |
| No call over 60 µs, no slice over 100 µs, clean runs | Pass: worst call 55 µs, worst slice 89 µs over all eight clean runs |
| No underrun, no inline decode, clean runs | Pass: 0 and 0 on all eight |
| PCM bit-exact with `--pcm` | Pass: VBR 0xe6925cb3, CBR 0xc99f9148, 12 later loops matching on each, 0 underruns. Decode reads 5.0 to 5.1 % in these runs because the hash runs on core 0 |
| Loss at `--drop 50` | Pass: 142 (VBR) and 105 (CBR) elements lost, all played as silence, 0 underruns, worst call 54 µs, worst slice 89 µs, trim 0.1 ppm |
| Permanent RAM at or under 7,600 B | 7,552 B against `build-rp2350`: `.data` +7,424, `.bss` +128 |
| Host | `tools/aac_test/run.sh` ALL PASS with `m33_check` identical (12,321,536 B), `tools/radio_test/run.sh` ALL PASS |

- **What is left is per-frame flash code.** The decoder step mean still moves by about 0.25 µs across layouts (0.05 points): element and ICS parsing (about 1.9 KB) and the transform glue are flash and run a few times a frame. Pinning them would cost about 2 KB.
- **The ring is 16 B shorter.** The StreamMuxConfig compare keeps 13 B of state in `AacLatm`, so `BtAac` grows from 64 to 80 B and the AAC record ring from 12,312 to 12,296 B.
- **Not verified.** No phone. A sender whose StreamMuxConfig changes every element, or is longer than 96 bits, takes the full parse each time, as before this change.

**Phase 5: phones.** iPhone, Mac, Android.
- Gate: one hour per phone with no underrun, no inline decode, and clock trim inside ±300 ppm. Pause, resume, track skip, a flash write during play, input switching and reconnect all behave as they do with SBC. Video lip sync checked against the delay report.
- Gate: an SBC regression pass on the same phones with AAC switched off.

**Phase 5 result (2026-12-14, Pico 2 W and one iPhone) [M].** Logs, scripts and images: `bench_results/bt_aac_onair_2026-12-14/` (its README lists every run). Bench image `build-rp2350-btaac-bench`, Wi-Fi off with no network stored in every run, AirPlay not used, signal −51 to −63 dBm. The iPhone took AAC unprompted on every connection: MPEG-2 LC, 44.1 kHz stereo, VBR 256,000 bit/s (`80 01 04 83 e8 00`), delay report 239.3 ms (SBC 217 ms).

| Run | s playing | Decode % | Worst step µs | Worst slice µs | Underruns | Inline decodes (in a pull) | Packets / missing / seq drops | Bitrate kbit/s mean (min to max) | Queued ms min / mean / max (ref) | Trim ppm |
|---|---|---|---|---|---|---|---|---|---|---|
| AAC soak 1 (ended when the phone paused) | 459 | 4.41 | 54 | 89 | 0 | 0 | 20,356 / 0 / 0 | 232 (14 to 248) | 145 / 186 / 199 (199.5) | −1.8 at 30 s, +7.9 at 300 s; +43 in the last 6 s (below) |
| AAC soak 2 (ended at the monitor's limit) | 3,504 | 4.44 | 56 | 89 | 0 | 0 | 172,303 / 0 / 0 | 234 (15 to 251) | 136 / 190 / 204 (204.2) | 300 to 3,500 s: mean +8.98, sd 1.64; after 15 s −2.8 to +21.5 |
| AAC, six flash writes, final fix | 243 | 4.48 | 60 | 88 | 0 | 0 | | | 133 / 186 / 200 (200.8) | at most 18.7 |
| SBC regression, AAC off (reconnect, pause, skips, two flash writes, input switch) | 889 | 1.33 | 47 | 61 | 0 while playing | 0 | 36,506 / 0 / 0 | 236 | 141 / 188 / 205 (200.4) | −6.9 at 120 s, +8.9 at 300 s, +8.5 final |

Mean step times in soak 2: decoder step 20.8 µs, output run 8.5 µs, frame begin 5.4 µs (the injector bench read about 18, 8.2 and 6 to 10 µs). The cpu meter (decode, delivery and servo) peaked at 5.6 %.

| Gate | Result |
|---|---|
| Phone selects AAC; `radio_status.py --bt-audio` shows codec, config and bitrate | Pass |
| One hour per phone, no underrun, no inline decode | Partly met: one unbroken AAC run of 58.4 min (3,504 s) plus 7.7 min before it, 0 underruns and 0 decodes inside a pull. The run stopped at the monitor's limit, 1.6 min short of the hour |
| Worst step 60 µs, worst slice 100 µs | Pass: 56 and 89 in the soak, 60 and 88 in the flash-write run |
| Trim inside ±300 ppm | Pass: at most 43 ppm in AAC, 74 ppm before the flash-write fix below |
| Pause and resume (`--bt-remote`) | Pass, as SBC: the phone suspends about 8 s after a pause in both codecs, and audio is back 0.3 to 0.4 s after play |
| Track skip | Pass, as SBC: no stream restart, no underrun |
| Flash write during play | Pass after a fix (below): six writes, filtered queue within 0.9 ms of its reference, trim at most 18.7 ppm. SBC: two writes, within 0.8 ms |
| Input switch away (USB) and back | Pass, as SBC: playing again within 1 s, the servo starts over |
| Reconnect from the device (`RADIO.RESTART`) | Pass: link up and AAC configured 9 s after the restart, AAC chosen again. The phone stays paused after a reconnect in both codecs; play resumes in AAC at once |
| SBC regression with AAC off | Pass: same phone, same behaviour, worst slice 61 µs |
| Bond across a reflash | Pass, four reflashes: the phone came back without pairing, in AAC when the setting was on |

- **Open question 3 (trim settling).** Answered for this phone: from a fresh reference the trim is within about ±2 ppm of its long-run value (+8 to +9 ppm) after 1 to 5 minutes, the same as SBC on the same phone (−6.9 ppm at 120 s, +8.9 at 300 s). The 23 ms packets do not slow it.
- **Defect found and fixed: a flash write shortened the AAC latency.** Before the fix each write moved the queue about 2 ms short of the latency it had before (two writes: −4 ms) and the servo ran to −63 and −74 ppm to win it back over minutes. SBC was unaffected. Two errors in `bt_audio_prefill_end()`: it counted the samples an AAC settle still owes to its decode-and-discard skip as queued, and it bounded the move by the 128-sample SBC stage instead of the playout's own (512 in AAC), which forced a move of up to 384 samples whenever the AAC stage was full. Fixed with `bt_play_queued_samples()` and `BT_STG_N()`; see `current_architecture.md` "Bluetooth playout (stage 5)".
- **The `inline` count after a flash write.** `RADIO.BT_AUDIO_STATUS` counts one inline decode per flash write in both codecs. These are the settle's silence pulls (the handshake's held prefill), not decodes: the bench counter of pulls that ran decode steps stayed 0. Read the gate from the bench counter.
- **The +43 ppm at the end of soak 1.** In the 6 s before the phone suspended, its payload fell to 14 kbit/s and the queue grew about 2 ms, so the servo sped up. Not investigated. The next stream started from it and was back near +7 ppm within 10 s.
- **Not verified.** A Mac and an Android phone. Video lip sync against the 239.3 ms delay report. A full unbroken hour. Phone-initiated reconnect and walking out of range. A real S/PDIF AC-3 or DTS stream taking `codec_dec` from AAC on the device (host test only). Wi-Fi joined, and AirPlay running beside an AAC stream. The non-bench image beyond a short play check (0 underruns, worst slice 84 µs).

Then update `current_architecture.md` (memory layout, RP2040 and RP2350 comparison, vendor command table) and the Console.

## 8. Open questions

1. **Licence.** The decoder is original work from ISO/IEC 13818-7 and 14496-3, so no third-party code licence applies. The AAC patent pool is a separate matter for anyone selling a product. It needs a decision before release, not before development.
2. **VBR peaks.** The standard bounds a frame at 6,144 bits per channel, and the plan sizes for that. Whether Apple's VBR mode keeps its short-term rate near the negotiated figure is settled only by the Phase 0 capture.
3. **Clock estimate noise.** One packet now carries 23 ms instead of about 15 ms. The estimator should cope, but the trim settling time must be re-measured on the bench.
