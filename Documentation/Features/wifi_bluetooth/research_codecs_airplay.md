# Codec and AirPlay 1 Research for the Wi-Fi and Bluetooth Plan

*Written 2026-12-03. Companion to `Documentation/Features/wifi_bluetooth_plan.md`.*

## 0. How to read this

Every figure carries a tag.

- **[M]** means measured or computed by me in this session. The only measurements were arithmetic checks in a Python script (frame lengths, bitrates, ring depths). No decoder was built or run, so there are no cycle measurements.
- **[S]** means taken from a named source. The URL or file is given.
- **[E]** means an estimate. The reasoning is shown.

Two limits on the evidence. The Pico SDK checkout in this repo has empty `lib/btstack`, `lib/mbedtls`, `lib/lwip` and `lib/cyw43-driver` directories (submodules are not populated), so the BTstack SBC decoder could not be read locally. The FFmpeg SBC decoder was read instead. Some struct sizes below were computed by a web-fetch summariser from the header text and not from a compiler, so they are good to a few percent, not to the byte.

## 1. Summary table: plan against evidence

| Plan figure | Evidence | Verdict |
|---|---|---|
| SBC state 1.5 KB | FFmpeg SBC decoder state is 1,488 B [S, section 3] | Holds. A purpose-built decoder needs about 0.7 KB [E] |
| aptX and aptX HD state 4 KB | FFmpeg layout is 4,396 B for two channels [S, section 4]. Floor about 3 KB [E] | Holds, slightly low for the reference layout. HD shares the structure |
| LDAC state 6 KB | libldacdec arrays total about 9.5 KB at 256 samples [S]. At the 128 samples used at 44.1 and 48 kHz it is about 6.2 KB [E] | Holds for the reference layout. Floor about 3 KB [E] |
| AAC state 13 KB | Helix AAC LC stereo heap is 20,656 B [S]. Floor is 12 to 14 KB with 16-bit overlap [E] | Holds only with a 16-bit overlap buffer and block-floating spectrum storage. Otherwise about 17.5 KB |
| AAC "common decoders about 25 KB" | Helix is 20.6 KB [S]. FAAD2 and fdk-aac figures were not found | Overstated for Helix. Unverified for the others |
| AAC flash 35 KB | Helix constant tables alone are 27,128 B [S]. Code is extra | Probably low. Expect 45 to 60 KB [E] |
| LDAC flash 20 KB | libldacdec Huffman data is 540 B [S]. Its per-size trig and shuffle tables would be about 33 KB if copied [E]. A 128-only decoder needs far less | Holds for a purpose-built decoder, not for a straight port |
| SBC flash 5 KB, aptX flash 3 KB | No measured source found | Plausible [E] |
| AirPlay 1 flash 13 KB | RSA, AES, ALAC, RTSP and SDP parsing all fit in this order of size [E] | Plausible. AES table choice moves it by 4 KB |
| AirPlay state 4 KB | Apple ALAC allocates three 32-bit buffers of one frame (352 frames gives 4,224 B) [S, section 7] | Holds. Floor about 2.8 KB [E] |
| LDAC 990 kbps ring depth 101 ms | Arithmetic reproduces [M] | Holds |
| 100 ms jitter target | No published receiver figure found. Architecture argument in section 9 | Reasonable for Bluetooth. Unproven for AirPlay |
| AirPlay plays early with a short buffer | Not confirmed. Sender behaviour with Apple devices is unverified | Largest open risk |
| Apple still streams to AirPlay 1 | Mixed. Breakage reports in iOS 18 beta 1 (fixed in beta 4) and iOS 18.4 (unresolved in the source seen) | At risk, not removed |
| Receiver may omit encryption | One developer report says iOS did not list a receiver advertising no RSA type | Do not rely on it. Plan for RSA |
| RP2040 CPU for LDAC and AAC | AAC on M0+ is likely 60 to 130 MHz [E]. LDAC fixed-point is plausibly 20 to 35 MHz [E] | AAC not viable. LDAC not ruled out on CPU grounds |

## 2. Common arithmetic [M]

- SBC 44.1 kHz, joint stereo, 8 subbands, 16 blocks, bitpool 53 gives a 119 B frame and 328.0 kbps. At 48 kHz and bitpool 51 it is 115 B and 345 kbps. Bitpool 250 gives 513 B and 1,414 kbps, which is the A2DP ceiling and far above what phones send.
- aptX is 352.8 kbps at 44.1 kHz. aptX HD is 576 kbps at 48 kHz.
- LDAC frame bytes follow from 128 samples per frame. At 48 kHz they are 110, 220 and 330 B for 330, 660 and 990 kbps. At 44.1 kHz they are 120, 240 and 360 B. All fit the 9-bit length field.
- AAC frames carry 1,024 samples (23.2 ms at 44.1 kHz). At 256 kbps the mean frame is 743 B. At 320 kbps it is 929 B.
- ALAC over RAOP carries 352 frames per packet (7.98 ms). At 850 kbps that is 106 KB/s.
- The plan's ring depths reproduce from its own byte counts: SBC 415 ms, AAC 320 kbps 138 ms, LDAC 990 kbps 101 ms, ALAC 141 ms.

## 3. SBC

**Algorithm.** Each frame has a 4-byte header (sync 0x9C, sample rate, blocks, mode, allocation, subbands, bitpool, CRC), then scale factors (4 bits per subband per channel), then audio. Joint stereo adds one flag bit per subband. The decoder computes a bit allocation per subband from the scale factors and bitpool, using either loudness or SNR rules. Each block then reads one quantised sample per subband per channel. Dequantisation is a scale by the scale factor and a division by (2^bits minus 1), which can be a 15-entry reciprocal table. Joint stereo subbands are turned back into left and right with a sum and a difference. Each block then goes through the synthesis filterbank, a matrixing step and an 80-tap windowed sum, which yields 8 PCM samples per channel [S: FFmpeg `libavcodec/sbcdec.c`, `sbc.h`].

**Frame sizes.** 119 B at 328 kbps for the usual 44.1 kHz mode. 115 B at 345 kbps for 48 kHz. SBC XQ modes use bitpool 38 dual channel (about 452 kbps). A2DP packs several frames per packet, so a packet is a few hundred bytes. [M, S]

**Persistent state, reference.** FFmpeg keeps a 32-bit history of 170 entries per channel (160 plus 9 wrap padding plus one) and a table of 16 offsets per channel. That is 2 x 170 x 4 = 1,360 B plus 2 x 16 x 4 = 128 B, total 1,488 B [S, derived from the struct as summarised]. The frame struct adds 1,088 B (scale factors 64 B, 16 x 2 x 8 x 4 = 1,024 B of subband samples), but that is per-frame scratch, not state. FFmpeg's analysis (encoder) side keeps 328 int16 per channel, which is irrelevant to a sink [S, `sbcdsp.h`].

**Persistent state, minimum.** The history is 10 blocks of 16 values per channel, so 160 values. As int16 that is 2 x 160 x 2 = 640 B, plus two circular offsets. Scale factors for one frame are 16 values, bit allocation another 16, and one block of subband samples is 16 values per channel, so the per-block scratch is about 100 B. Decoding straight from the ring needs no frame copy. Total is about 0.75 KB [E]. The plan's 1.5 KB is therefore conservative by 2x.

**Constant tables.** The 8-subband prototype is 80 coefficients and the 4-subband one is 40. As int16 that is 240 B. The matrixing cosine table is 16 x 8 for 8 subbands (256 B as int16) if done directly. A fast DCT removes the table. Total 0.5 to 1 KB [E]. Code is about 3 to 5 KB, so the plan's 5 KB is plausible [E].

**Cheapest synthesis on an M0+.** Direct matrixing costs 16 multiply-accumulates per output sample. Windowing costs 10. A fast 16-point DCT-style factorisation brings matrixing to about 4 to 5 per sample. The RP2040 has a single-cycle 32x32 multiplier, so a MAC with two loads is about 4 to 5 cycles. That gives about 60 to 80 cycles per output sample per channel with a fast DCT, or 100 to 130 with direct matrixing. Stereo 48 kHz is then about 6 to 8 MHz (fast) or 10 to 12 MHz (direct), including a few MHz for bit unpacking [E]. That is under 10% of a 125 to 150 MHz core. Use 16-bit coefficients with 32-bit accumulation. Do not use 64-bit products, the M0+ has none.

**CPU, published.** No published Cortex-M0 or M0+ SBC figure was found. An open fixed-point SBC synthesis exists (Dmitry.GR, 2012, https://engineered.at/articles/efficient-sbc-decoding), described as written for FPU-less cores with selectable precision. Its licence and numbers were not readable from the page. Treat it as a starting reference only.

**M33.** About 3 to 4 MHz [E] with SMLAD-style dual 16-bit MACs. A fixed-point decoder exists (FFmpeg SBC is fixed-point). Nothing needs writing from scratch for either core.

**Licence and patents.** SBC is in the A2DP specification and its patents are expired or negligible [E, not a legal opinion]. FFmpeg's decoder is LGPL. The BlueZ and Bluedroid decoders are Apache or GPL variants. The algorithm is fully specified in the public A2DP document, so a clean-room decoder is straightforward.

**Output.** 16-bit, 44.1 and 48 kHz (16 and 32 kHz exist but need not be offered). The decoder's 32-bit intermediate values can feed a 24-bit pipeline directly.

## 4. aptX and aptX HD

**Algorithm.** Four-band QMF, built from a tree of two-stage polyphase filters. Each subband has an adaptive predictor and a quantiser with adaptive step. Four stereo-channel samples become one codeword per channel, 16 bits for aptX and 24 bits for aptX HD. There is no framing. The stream is raw codewords, so a stereo block is 4 B (aptX) or 6 B (HD) per 4 samples. A parity-based sync value is hidden in the last subband's least significant bit. The decoder has to align itself using that parity, which libfreeaptx does automatically [S: https://github.com/iamthehorker/libfreeaptx, FFmpeg `aptxdec.c`].

**Persistent state, reference.** From the FFmpeg `aptx.h` layout, summarised [S]:

- One filter signal is 4 + 32 x 4 = 132 B. The QMF has 6 of them (2 outer, 4 inner), so 792 B.
- One predictor is 320 B. It holds 24 filter weights, 48 stored reconstructed differences, and 2 sign weights. There are 4 per channel, so 1,280 B.
- Quantiser and inverse quantiser state is 12 B each, 4 each per channel, so 96 B.
- Dither and codeword history are 24 B.
- One channel is 2,192 B. Two channels plus 12 B of header is 4,396 B.

aptX HD uses the same structures. The HD flag changes the codeword width, the quantiser tables and the bit split, not the state layout [S: FFmpeg `aptx.h`, `aptx.c`]. So the plan's 4 KB is correct for both.

**Persistent state, minimum.** The filter buffers and the reconstructed-difference buffers are stored doubled so a window never wraps. A single circular buffer with an index halves each. Saving is 6 x 64 B per channel on the QMF and 4 x 96 B on the predictors, which is about 770 B per channel, 1.5 KB for stereo. The floor is about 2.9 KB with 32-bit entries [E]. Going to 16-bit entries is not safe, because the 24-bit paths overflow.

**Tables.** Quantiser interval and factor tables are a few hundred bytes to about 1 KB per variant [E, not measured]. Code is 2 to 3 KB. The plan's 3 KB is plausible.

**CPU.** No published Cortex-M figure was found. Per 4-sample channel group the decoder does about 400 to 600 MACs [E], from 26 predictor taps and 26 weight updates per subband across 4 subbands, plus 96 QMF taps. That is 100 to 150 operations per output sample per channel. At 3 to 4 cycles per operation on the M0+, stereo 48 kHz comes to about 30 to 60 MHz [E]. It is the heaviest of the Bluetooth integer decoders on an M0+, but the weight updates are sign-based and cheap. The M33 would take roughly 10 to 15 MHz [E]. A fixed-point decoder exists (FFmpeg and libfreeaptx are integer code). It needs a port, not a rewrite, but the 32x32 to 64-bit products in the filters need checking against the M0+.

**Licence and patents.** libfreeaptx is LGPL-2.1-or-later, forked from libopenaptx 0.2.0 after upstream's licence change. It derives from FFmpeg 4.0 code [S: libfreeaptx README]. Original apt-X patents are old and the codec was reverse-engineered in FFmpeg, so a decoder can be written from public information [E]. The plan's point about Qualcomm's naming and trademark stands.

**Output.** aptX is 16-bit. aptX HD is 24-bit. Both are 44.1 or 48 kHz. aptX LL, aptX Adaptive and aptX Lossless are different codecs with different identifiers and are not covered.

## 5. LDAC

**Algorithm.** Per channel, per frame of 128 samples at 44.1 and 48 kHz (256 at 88.2 and 96 kHz): a 128-point MDCT-based transform codec. The structure, as seen in libldacdec [S: https://github.com/anonymix007/libldacdec, files `libldacdec.c`, `spectrum.c`, `huffCodes.c`, `imdct.c`]:

1. A 24-bit frame header with sync byte 0xAA, a 3-bit sample-rate index, a 2-bit channel config, a 9-bit length and a 2-bit status.
2. Channel config 0 is mono, 1 is two independent channels, 2 is stereo with channel 1's scale factors predicted from channel 0.
3. Per block, a band count selects up to 34 quantisation units, then a gradient curve is read.
4. Scale factors use one of three schemes, with small Huffman codebooks (13 populated, 540 B of constants).
5. Bit precision per unit comes from scale factor, gradient and a jump mask. Spectra are fixed-width fields, or 2-bit vectors when precision is 1. A second "fine" spectrum refines high-precision units.
6. Dequantise, scale, then an IMDCT built on a DCT-IV, with sine windows and overlap-add.

The spectral coding has no Huffman step, which keeps the bit-parsing cost low even at 990 kbps.

**Completeness.** The open decoder is described by its own README as early stage, and the repository was archived in April 2025. The review of its source found these gaps and risks [S, derived from the fetched source summary, not tested by me].

- No mid/side stereo code. Whether real LDAC streams use mid/side is not established here.
- The 2-bit frame status and a band flag bit are read and ignored.
- In two-block (dual mono) frames the PCM pointer is not advanced, so the second block overwrites the first.
- Bounds are not checked on a band count that can reach 17 against a 17-entry table, and sample-rate and channel-config values 4 to 7 and 3 are not rejected.
- The fine-step lookup uses the coarse precision index, which may be a bug.
- It does read the frame length from the header, so it handles all three bitrates without any setting. Bitrate changes only the frame length and the precisions.

Conclusion. It is a good map of the format and clearly decodes real streams at 44.1 and 48 kHz (BlueALSA uses it, per the PipeWire issue https://gitlab.freedesktop.org/pipewire/pipewire/-/issues/1852). It is not a verified-complete reference. The DSPi implementation must be tested against real 330, 660 and 990 kbps captures from Android phones, and checked bit for bit against the library where they agree. The stereo-mode question needs a capture-based answer.

**Frame sizes.** 110, 220, 330 B at 48 kHz and 120, 240, 360 B at 44.1 kHz [M]. Transport frames are capped at 1,024 B and the length field is 9 bits [S: Sony header `ldacBT.h` via Debian].

**State, reference.** libldacdec sizes arrays for 256 samples. Per channel there are 4 int arrays of 34 (544 B), two int spectra of 256 (2,048 B), and two float arrays of 256 (2,048 B). That is about 4.66 KB, or 9.5 KB for stereo plus the frame header, plus the IMDCT overlap [S, as summarised]. At 128 samples the 256-sized arrays halve to about 2.3 KB per channel. Two channels are 4.7 KB, plus 196 B header, plus the persistent overlap of 128 floats per channel (1 KB), total about 6 KB [E]. The plan's 6 KB matches the unmodified reference at 128 samples.

**State, minimum.** The only data that must persist is the 128-float overlap per channel, 1 KB for stereo. Everything else is per-frame scratch. Decoding quantised values to int16, dequantising into one float spectrum per channel and running the IMDCT in place gives per channel 256 B (int16 coarse and fine) + 512 B (spectrum, reused as PCM) + 34 B (scale factors) + 34 B (precisions) ≈ 0.85 KB, so about 1.7 KB plus 1 KB overlap, about 3 KB total [E]. Keeping both channels allows the stereo scale-factor prediction.

**Tables.** libldacdec's IMDCT keeps sine and cosine tables of 9 sizes x 256 floats (18 KB), shuffle tables of 9 x 256 ints (9 KB) and 3 windows of 256 floats each for MDCT and IMDCT (6 KB). That is about 33 KB and is a waste. A 128-point-only decoder needs a 64-entry half window and about 128 twiddle floats, around 1 KB. Spectrum tables (step sizes, scale powers, subband tables) are under 1 KB. Huffman data is 540 B [S]. Flash for tables is 2 to 4 KB, code 8 to 12 KB, total about 15 KB [E]. The plan's 20 KB holds.

**CPU.** Per channel frame: a 128-point DCT-IV (about 1,500 flops), window and overlap-add (about 500), dequantisation (about 500), parsing (about 1,000 cycles). With the 128-sample frame at 48 kHz that is 375 frames per second per channel. M33 total is about 3,500 cycles x 750 = 2.6 M cycles per second for transform and dequantisation, so roughly 4 to 8 MHz including parsing, about 2% of 300 MHz [E]. On an M0+ a 32-bit fixed-point IMDCT with Q31 twiddles needs 64-bit products that cost about 10 to 15 cycles each, so about 15 to 30 MHz for the transform and 20 to 35 MHz overall [E]. No published figure exists. A fixed-point decoder does not exist and would have to be written. The reason the plan excludes LDAC on the RP2040 is RAM, and that is still the binding limit (see section 10).

**Licence and patents.** Sony published only the encoder, as the AOSP libldac (Apache-2.0). libldacdec is a reverse-engineered decoder (the README says Apache-2.0 for the original, the fork listing showed no licence text). Sony's patents and certification programme are a product-maker exposure. A decoder can be written from public information because the format has been fully mapped by libldacdec, but the source has bugs, so independent verification against live streams is required.

**Output.** The reference converts to S16, S32 or F32 from float. The source can send 16, 24 or 32-bit audio. 44.1 and 48 kHz use 128 samples per frame. Offering 88.2 or 96 kHz doubles the state and the table set.

## 6. AAC-LC

**Algorithm.** A2DP carries AAC as LATM (the audio mux element, config known from the AVDTP negotiation, so there is no in-band config to parse) [E, not verified from the specification text]. Each frame (raw_data_block) has these stages.

1. Parse element id, then for each channel: global gain, section data (Huffman codebook per band run), scale factors (differential Huffman), optional pulse data, TNS data.
2. Spectral Huffman decode with 11 codebooks (pairs and quads, escape codebook 11).
3. Dequantise as sign(q) x |q|^(4/3) x 2^(sf/4).
4. Stereo tools. Mid/side per band, intensity per band. Perceptual noise substitution (PNS) fills noisy bands.
5. TNS filter, an all-pole filter across frequency, up to order 12 on long windows.
6. IMDCT of 1,024 coefficients (or 8 x 128 for short blocks) with a sine or KBD window shape, overlap-add with the previous frame. Window sequences are long, start, 8 short, stop.

LC needs no long-term prediction or SBR. A2DP AAC is plain LC [S: Bluetooth A2DP PICS, via search result, MPEG-2 AAC LC mandatory in sinks].

**What phones send.** Apple devices negotiate MPEG-2 AAC LC, 44.1 kHz, VBR on, with a bitrate cap seen at 244 to 264 kbps (a negotiated 262 kbps appears in an Apple developer list log) [S: https://lists.apple.com/archives/bluetooth-dev/2017/May/msg00000.html and Android Authority, found by search]. Android phones commonly use 128 to 320 kbps and vary by encoder [S: Android Authority]. In A2DP the sink states a maximum bitrate in its capabilities, and the source should respect it. So the sink can cap AAC (to about 256 kbps) and bound the ring requirement. This does not exist for LDAC. Apple devices do not send HE-AAC over A2DP [E].

**State, reference.** Helix fixed-point AAC LC, 2 channels, 44.1 kHz: 20,656 B heap and 27,128 B of constant tables, with about 4,104 B per additional channel [S: https://emaknyus.blogspot.com/2011/03/helix-fixed-point-he-aac-aacplus.html, reproducing RealNetworks figures]. The figures exclude input and output buffers. So the plan's "about 25 KB for common decoders" is high for Helix (20.6 KB). I found no verified figure for FAAD2 or fdk-aac.

**State, floor.** Stereo, long blocks, per the structure below [E]. Persistent data first.

- Overlap tail: 2 channels x 1,024 samples. As int32 that is 8 KB. As int16 it is 4 KB. As packed 24-bit it is 6 KB.

Per-frame data next. The bitstream codes all of channel 0 before channel 1, and mid/side needs both channels, so both spectra exist together.

- Quantised or block-floating spectra, both channels: 2 x 1,024 x 2 B = 4 KB. Keep raw quantised values as int16 (they fit) and dequantise per scale-factor band on demand. Mid/side bands are dequantised, mixed and written back as 16-bit mantissa with a per-band exponent. The 16-bit mantissa is far finer than AAC's own quantisation noise.
- One 32-bit work buffer of 1,024 entries (4 KB), shared by both channels in turn, for TNS and an in-place IMDCT. The DCT-IV output has symmetry, so the 2,048-sample windowed output needs only 1,024 stored values.
- Scale factors, section tables, TNS coefficients, window state, scratch: about 1.5 KB.
- The compressed frame is read directly from the jitter ring (up to 1,536 B per channel at the format maximum, 743 to 929 B typical), so no extra frame buffer is needed.

Totals. With a 16-bit overlap: 4 + 4 + 4 + 1.5 = **13.5 KB**. With 24-bit packed overlap: 15.5 KB. With a 32-bit float overlap: 17.5 KB. A naive 32-bit design (two coefficient buffers plus overlap) is also 17.5 KB. The plan's 13 KB is achievable only with a 16-bit overlap and the staged storage above. The 16-bit overlap adds noise at about the 16-bit LSB, which is probably inaudible next to AAC's own quantisation noise at 256 kbps but has not been tested. If the decoder cannot be brought to about 15 KB, the plan's fallback (larger arena share) applies.

**Further tricks.** Short windows reuse the same 1,024 buffers. A single combined Huffman decode-and-dequantise pass avoids a second spectrum copy. PNS and intensity operate band by band so need no extra buffers. An x^(4/3) lookup of about 512 B plus a fixed-point 2^(n/4) table keeps tables small.

**Tables (flash).** Helix constant data is 27,128 B [S]. A purpose-built decoder could save by computing windows and twiddles and sharing codebook layouts, but the 11 spectral codebooks, the scale-factor codebook, band tables for each sample rate and the KBD window dominate. I estimate 15 to 20 KB of tables and 20 to 30 KB of code, 40 to 50 KB total [E]. The plan's 35 KB is optimistic.

**CPU.** Helix fixed-point AAC LC at 44.1 kHz stereo needs 17 to 23 MHz at 128 kbps and 21 to 30 MHz at 320 kbps on ARM9 cores (the second number includes TNS) [S: same Helix page, ARMulator, zero wait states]. The M33 has single-cycle SMMUL and a DSP extension, similar to or better than ARM9E, so I estimate 20 to 35 MHz, about 7 to 12% of a 300 MHz core [E]. A float IMDCT on the FPU would be comparable. The RP2040 case is different. Helix leans on 32x32 to high-32 products, which the M0+ lacks (it has only a 32-bit result). Each costs about 10 to 15 cycles instead of 1 to 3, so I estimate a 3 to 5 times cost, 60 to 130 MHz, which does not fit beside the Q28 pipeline [E]. A fixed-point decoder exists (Helix, FFmpeg fixed) but is unsuitable for the M0+ at this cost, and no M0+ AAC benchmark was found.

**Licence and patents.** Helix is under RealNetworks RPSL and a community licence with commercial restrictions [E, check before use]. FAAD2 is GPL. fdk-aac has its own licence with a patent disclaimer. A patent pool for AAC still operates [per the plan]. The format is public (ISO/IEC 14496-3 and 13818-7), so a decoder can be written from the standard, but the standard is a paid document.

**Output.** 16-bit is the phone-side source resolution. IMDCT output is 32-bit or float and can feed a 24-bit pipeline. 44.1 and 48 kHz. A2DP also lists other rates up to 96 kHz, which need not be offered.

## 7. ALAC

**Algorithm.** Apple's open decoder (Apache-2.0) [S: https://github.com/macosforge/alac, `ALACDecoder.cpp`, `dp_dec.c`]. A frame has element headers (3-bit tag, 4-bit instance tag). A channel pair element carries per-frame mix parameters, a per-channel predictor mode, a denominator shift, a Rice parameter scale, and up to 32 16-bit predictor coefficients. Residuals are decoded with an adaptive Golomb-Rice coder with run-length mode. The predictor is a sign-sign adaptive filter. Coefficients are sent in every frame but also adapt sample by sample inside it. After prediction, the pair is un-mixed (mid/side style) into left and right, and any shifted low bytes are merged back.

**Over RAOP.** The SDP line `a=fmtp:96 352 0 16 40 10 14 2 255 0 0 44100` matches the field order of Apple's config record: frame length 352, compatible version 0, bit depth 16, rice parameters 40, 10, 14, channels 2, maximum run 255, then maximum frame bytes, average bitrate and sample rate [S: openairplay spec, cross-checked with `ALACDecoder.cpp`]. So RAOP ALAC is 16-bit, 44.1 kHz, stereo, 352 frames (7.98 ms) per packet. Typical size is 850 kbps, about 50 to 60% of PCM [E].

**State.** No data persists between frames except the config. Apple allocates three 32-bit buffers of one frame each (two mix buffers and a predictor buffer, with the shift buffer aliased), so 3 x 352 x 4 = 4,224 B at the RAOP frame length [S, M]. The minimum is two 32-bit buffers of 352 (2.8 KB) with the predictor working in place and the un-mix writing straight into the pipeline input block [E]. The plan's "about 4 KB" holds.

**Tables.** Essentially none beyond a few constants. Code is 3 to 5 KB [E].

**CPU.** About 2N multiplies per sample for an N-tap filter, with 16-bit coefficients and 32-bit sums [S: `dp_dec.c`]. All arithmetic is 32-bit, so the RP2040's single-cycle multiplier is enough. I estimate 10 to 20 MHz on an M0+ for stereo 44.1 kHz and 3 to 5 MHz on an M33 [E]. No published figure was found (the Rockbox performance page was blocked).

**Licence.** Apache-2.0. The ALAC format was open-sourced by Apple in 2011 and is not encumbered [S].

**Output.** 16-bit, 44.1 kHz only. The input servo must track a 44.1 kHz source. Apple's decoder also supports 20, 24 and 32-bit, which RAOP does not use.

## 8. AirPlay 1 (RAOP) receiver flow

Sources. The Unofficial AirPlay Protocol Specification (https://openairplay.github.io/airplay-spec/print.html and https://nto.github.io/AirPlay.html), the AirTunes2 notes (https://git.zx2c4.com/Airtunes2/tree/airtunes2.rst), and shairport-sync `rtsp.c` and `rtp.c` (https://github.com/mikebrady/shairport-sync). Unless noted, items below are [S].

**mDNS.** Service type `_raop._tcp`, port 5000 by convention. The instance name is the 12-hex-digit hardware address, an at sign, then the display name [E, standard convention, not re-verified]. TXT keys seen in the spec: `txtvers=1`, `ch=2`, `cn` (0 PCM, 1 ALAC, 2 AAC, 3 AAC-ELD), `et` (0 none, 1 RSA, 3 FairPlay, 4 MFiSAP, 5 FairPlay SAPv2.5), `md` (0 text, 1 artwork, 2 progress), `pw=false`, `sr=44100`, `ss=16`, `tp=UDP`, `vs`, `am`, `sf`, `vn=65537`, `da`. For a minimal receiver the useful set is `cn=0,1`, `et=0,1`, `md=0,1,2`, `tp=UDP`. shairport-sync changed its strings in version 2.8.3 to more closely match a first-generation AirPort Express.

**RTSP over TCP.**

1. `OPTIONS *` carrying `Apple-Challenge` (16 random bytes, base64 without padding). The reply lists the supported methods and must include `Apple-Response` if encryption type 1 is advertised.
2. `ANNOUNCE` with an SDP body. It holds the rtpmap for AppleLossless, the `fmtp` line, `rsaaeskey` and `aesiv` (both base64 without padding), and optionally `min-latency`.
3. `SETUP` with a `Transport` header giving the sender's `control_port` and `timing_port`. The reply gives the server, control and timing ports, plus a session id.
4. `RECORD` with `RTP-Info` (initial sequence and timestamp). The reply carries `Audio-Latency`. shairport-sync answers 11025 frames, 250 ms.
5. `SET_PARAMETER` for volume (dB from -30.0 to 0.0, -144 mutes), metadata and progress. `FLUSH` pauses (the next audio packet has the marker bit). `TEARDOWN` ends.

**Apple-Response.** Concatenate the decoded challenge (16 B), the receiver's own IP address as seen by the sender (4 B for IPv4, 16 B for IPv6) and the 6-byte hardware address. If shorter than 32 B, pad with zeros to 32 B. Sign with the RSA private key (PKCS#1 type 1 padding), base64 encode, strip the trailing `=` [S: shairport-sync `rtsp.c`].

**RSA operations.** There are two private-key operations per session: one for the Apple-Response and one to unwrap `rsaaeskey` (OAEP, per the openairplay spec) into the 16-byte AES key. Both use the well-known AirPort Express 1024-bit key, which is how every open receiver works [S, and the plan]. Cost, RP2040 at 125 MHz: CycloneCRYPTO 2.5.0 measured RSA-1024 at 416 ms in its "Generation" column and 42 ms in "Verification" [S: https://www.oryx-embedded.com/benchmark/raspberrypi/crypto-rp2040.html]. I read the 416 ms column as the private operation, which is consistent with BearSSL's RSA-2048 private result of 0.128 operations per second on a 48 MHz M0+ (about 7.8 s) [S: https://bearssl.org/speed.html], scaled by 1/8 for key size and 48/125 for clock, about 0.38 s [M]. So expect 0.4 s per operation, 0.8 s for the two, at 125 MHz (0.33 s each at 150 MHz) [S, M]. On the M33 at 300 MHz I estimate 40 to 80 ms each [E]. The first operation delays the OPTIONS reply by 0.4 s on the RP2040, which senders are likely to tolerate, but this was not tested. CRT key parameters need about 320 B in flash. Working memory for 1024-bit bignums is about 1 KB [E].

**AES.** AES-128-CBC, one key per session. Only whole 16-byte blocks of each ALAC packet are encrypted. The trailing partial block is sent in the clear [S: AirTunes2 notes]. The CBC mode and the practice of restarting from the same IV at the start of every packet come from shairport-sync and common knowledge [E, not confirmed from the pages read]. CycloneCRYPTO measures AES-128-CBC decryption at 0.79 MB/s on the RP2040 at 125 MHz [S: Oryx page above]. ALAC at 106 KB/s is then 13% of one core, about 17 MHz [M]. BearSSL's fastest M0+ AES (big tables, 4 KB or more) gives 193 KB/s at 48 MHz, equal to about 500 KB/s at 125 MHz, which is 21% of a core [S, M]. The RP2350 has no AES block, so software AES on the M33 is a few percent [E]. This AES cost makes AirPlay on the RP2040 heavier than the plan assumes.

**RTP.** All big-endian.

- Audio, payload type 96 (byte 1 is 0x60, or 0xE0 with marker on the first packet after RECORD or FLUSH). 12-byte RTP header (sequence, timestamp that advances 352 per packet, SSRC), then the ALAC payload [S].
- Sync, payload type 84 (0xD4), 20 bytes on the control port, about once per second. It holds the RTP header with a timestamp equal to the playout position minus latency, the sender's NTP time, and the RTP timestamp of the next audio packet.
- Resend request, type 85 (0x55), 12 bytes on the control port: header, then 2 bytes of first lost sequence and 2 bytes of count. The reply is type 86 (0x56) wrapping a full audio packet [S].
- Timing, type 82 request and 83 reply, 32 bytes, three NTP stamps (origin, receive, transmit). shairport-sync sends timing requests from the receiver at 0.3 s for the first three and every 3 s after, takes the lowest round-trip sample, and later fits a drift line after 60 s [S: `rtp.c`].

**Sync model.** The sync packet and timing exchange let the receiver map RTP timestamps to its local clock and so play every packet at timestamp plus latency. DSPi does not need this. Its input servo holds a fixed ring fill, so only the audio port and the control port (for resends) are required, and the timing exchange can be skipped [E]. Multi-room sync would need it.

**Does audio arrive early.** The plan assumes the sender gets about 2 seconds ahead. The evidence I found is indirect.

- shairport-sync's README says AirPlay 1 sources negotiate a latency of about 2.0 to 2.25 seconds [S: https://github.com/mikebrady/shairport-sync]. Its default `-L` is 88,200 frames (2 s) [S, man page via search].
- A third-party Elixir sender paces against the wall clock, pre-buffers about 2 s, and keeps a lead of about 0.7 s [S: found by search, not Apple software].
- I found no packet capture of an iOS or macOS sender showing whether packets are paced in real time or sent in an initial burst that fills the receiver's buffer. shairport-sync's `rtp.c` does no pacing and measures arrival gaps only for debugging [S].

This matters for the design. If a sender bursts 2 s of audio on start, a 141 ms ring overflows at once and the resends it provokes would not help. If it is paced in real time with timestamps 2 s ahead, early play works as the plan says. A packet capture from a real iPhone and Mac against a test receiver is the fastest way to settle it, and it should precede Phase 6. A receiver can also declare a short `Audio-Latency` in the RECORD reply, but I found no evidence that Apple senders honour a value below what they pick themselves.

**Current Apple support.** None of these is an announcement of removal.

- iOS 18 beta 1 broke playback to AirPlay 1 receivers (shairport-sync issue 1866, June 2024). It worked on iOS 17.5, was reported fixed in beta 4, and the issue was closed by a stale bot, not by a decision [S: https://github.com/mikebrady/shairport-sync/issues/1866].
- Apple developer forum thread 779579 (April 2025) reports that after iOS 18.4 the route picker spins forever against AirPlay v1 devices (HomePod, AirPort Express, Apple TV and a WiiM Pro), while AirPlay 2 works. No Apple response or fix was visible in the snapshot read [S: https://developer.apple.com/forums/thread/779579].
- A forum user reports that on current iOS and iPadOS the AirPort Express still receives audio while a Mac on macOS Tahoe fails [S: https://discussions.apple.com/thread/256137673, via search, anecdotal].
- Apple's AirPlay requirements page reportedly names the second-generation AirPort Express, which has AirPlay 2 [S, via search, a forum reading].
- I found nothing definitive for iOS 26.

Verdict. Support persists in practice but is fragile, and two regressions in 18 months show it is not tested by Apple. The plan's "could stop in any OS update" is accurate.

**Receiver with no encryption.** shairport-sync accepts an ANNOUNCE with neither `rsaaeskey` nor `aesiv` and treats the stream as clear [S: `rtsp.c`]. Whether Apple senders will use that is not established. A developer of a Go receiver reported that iOS devices did not list a receiver advertising `et=0` or no `et` at all, while iTunes did, and that with `et=0,1` both appeared. iTunes sent no Apple-Challenge when none was advertised [S: https://github.com/joelgibson/go-airplay, via search, old iOS versions, single report]. So the safe plan is `et=0,1` with full RSA support. Dropping RSA to save flash and 0.8 s of startup is not safe without a test on current iOS.

## 9. Jitter buffer depth in practice

I found no published measurement of sink-side buffer depth for Bluetooth receivers or AirPlay 1 receivers. Evidence is architectural, and one data point per protocol.

**Bluetooth.** The source emits one AVDTP packet every few frame durations. SBC carries about 5 frames, 14.5 ms at 44.1 kHz. AAC carries one 23.2 ms frame. The baseband retries a lost packet until the L2CAP flush timeout, so a packet can arrive late by one to several retry slots, and later packets queue behind it. The sink's job is to absorb one such burst plus its own decode granularity and any flash blackout. For DSPi that is the 45 ms flash blackout, the 23.2 ms AAC frame, and a burst of 20 to 40 ms, about 90 to 110 ms in total [E]. The plan's 100 ms target is sound for Bluetooth. The ESP32 A2DP library notes that a 70% prefetch of its I2S ring is the default and that tuning it fixes dropouts [S: https://github.com/pschatzmann/ESP32-A2DP/wiki/A2DP-Sink-Optimizations], which shows sinks do tune this empirically. I could not retrieve the ESP-IDF example's water-level constants.

**AirPlay 1.** Two open receivers use a 32-packet reorder buffer (UxPlay `raop_buffer.c`, shairplay) [S: found by search, `RAOP_BUFFER_LENGTH` 32]. At 352 frames per packet that is 255 ms. shairport-sync's default output-device buffer target is 0.15 s [S: man page, via search]. A resend request has to cross the Wi-Fi link and the sender has to answer, which I estimate at 10 to 50 ms [E], and shairport-sync waits 0.3 s before trying again after a send error [S: `rtp.c`]. The plan's 141 ms (RP2350) is well under the 255 ms those receivers hold, and 75 ms (RP2040) is under half of it. With the ring only 75 ms deep, a single lost packet whose resend arrives 30 ms later leaves 45 ms of margin, and a flash blackout of 45 ms consumes all of it. So 75 ms is too thin for the 45 ms blackout case, while 141 ms is adequate [E].

| Source | Plan depth | Evidence-based need | Status |
|---|---|---|---|
| SBC, aptX, aptX HD | 201 to 415 ms | about 100 ms | Ample |
| LDAC 990 kbps | 101 ms (+24 ms in radio) | about 100 ms | At the limit, as the plan says |
| AAC | 138 to 172 ms | about 110 ms (frame is 23 ms) | Adequate |
| AirPlay 1, RP2350 | 141 ms | 100 to 250 ms | Marginal to adequate |
| AirPlay 1, RP2040 | 75 ms | 100 to 250 ms | Too shallow |

## 10. RP2040 notes

- SBC at 6 to 12 MHz [E] fits easily. aptX at 30 to 60 MHz [E] is the heavy one and needs a measured test next to the Q28 pipeline. aptX HD needs about 20% more state and tables [E].
- LDAC fixed-point at 20 to 35 MHz [E] is plausible on CPU, but the state is 3 to 6 KB and the 990 kbps ring at 12 KB is only 44 ms, as the plan found. RAM, not CPU, is the limit unless the arena is enlarged.
- AAC at 60 to 130 MHz [E] does not fit, regardless of RAM.
- AirPlay 1 adds AES at about 17 MHz [S, M], ALAC at 10 to 20 MHz [E], and two 0.4 s RSA operations at session start. With a 75 ms ring it is not recommended. The plan's "decided after measurement" is the right call.
- The RP2040 SIO has a hardware divider and interpolators, which help SBC dequantisation and some table lookups, even though the Cortex-M0+ core has no divide instruction [E, general knowledge of the part].

## 11. Risks, ordered

1. **AirPlay pacing is unverified.** Whether Apple senders send in real time or in bursts decides if a 141 ms ring works. Capture a real session first.
2. **AirPlay 1 availability.** Two Apple regressions in 18 months, one still open in the forum thread read. Not a protocol removal, but no guarantee.
3. **AAC state and flash.** 13 KB needs 16-bit overlap and staged storage. Flash is probably 45 to 60 KB, not 35 KB.
4. **LDAC reference quality.** The only open decoder is early stage, archived, and has known bugs. Mid/side handling is unresolved. Budget for capture-based verification.
5. **RP2040 CPU.** aptX, AAC and AES-for-AirPlay are heavy on the M0+. None is measured.
6. **RSA startup delay on the RP2040.** About 0.8 s for the two operations.
7. **Licences.** Helix, libldacdec and the AirPort Express key all need a legal check before use. The plan already lists the product-maker exposure.

## 12. What the next phase should measure

- Build each decoder on a host with instruction counting, then on the RP2040 and RP2350 with the cycle counter, at 44.1 and 48 kHz.
- Capture one iPhone, one Mac and one Android phone against a test receiver. Record AAC and LDAC bitrate and object types, and for AirPlay the packet send times against RTP timestamps.
- Test an `et=0,1` receiver on the current iOS and macOS releases, with and without RSA.
