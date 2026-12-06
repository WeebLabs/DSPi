# Bluetooth Codecs and AirPlay: Outlook

*Written 2026-12-05 on branch `bluetooth-audio` (HEAD 9d7f176).*

This file records where the wireless audio work stands and what each possible next step would cost. Figures marked [M] were measured on the Pico W bench unit. Figures marked [E] are estimates and have not been measured.

## 1. Where SBC stands

- iPhone SBC playback on the Pico W ran clean for over 40 minutes with a 200 ms buffer [M]. 104,742 packets, none missing, no underruns. Longest arrival gap 159.8 ms, lowest ring level 21 of 80 frames.
- SBC decode is 208 to 210 µs per frame, 7.2 % of one RP2040 core at 307.2 MHz [M]. It was 689 µs before the fast DCT and the M0+ rewrite.
- Decode and delivery together report about 18 % of core 0 during playback [M]. About 11 % of that is outside the decoder and is not yet split.
- The Pico 2 W has only been compiled. No radio code has run on one.

## 2. Decoder optimisation outlook

The decoder itself has perhaps 1 to 2 % left in it [E]. The larger target is the 11 % around it. Candidates, in rough order of likely payoff, none measured:

1. **Radio bus reads.** Bluetooth data comes off the chip in 64 B transactions with the CPU waiting on each. Estimated at 2 to 3 %. Larger transfers or DMA would cut it.
2. **Slicing overhead.** Decode runs in 60 µs slices, about two per frame, each with entry, timing and prediction cost. RP2040 only.
3. **Delivery copy.** Decoded audio is staged, then copied into the input path. Decoding straight into the destination removes one copy.
4. **Main loop rate.** The loop runs at about half its idle rate while playing. Part of the 18 % may be the meter counting extra radio polls.

A profiling pass that splits the 11 % comes before any change. See section 8.

## 3. Codec comparison

| | SBC (now) | AAC | aptX | aptX HD | LDAC |
|---|---|---|---|---|---|
| Sources | everything | iPhone, Android, Mac | Android, Mac | Android | Android |
| Bitrate | 328 kbps | about 256 kbps | 352 kbps | 576 kbps | 330, 660 or 990 kbps |
| Decode CPU, Pico W | 7.2 % [M] | 20 to 35 % [E] | about 7 % [E] | about 10 % [E] | between SBC and AAC [E] |
| Decode CPU, Pico 2 W | about 1 % [E] | 3 to 5 % [E] | about 1 % [E] | about 1 to 2 % [E] | a few percent [E] |
| Decoder working RAM | under 1 KB | 16 to 20 KB | a few KB | a few KB | several KB [E] |
| Frame length | 2.9 ms | 23 ms | 4 samples | 4 samples | 2.9 ms (128 samples) |
| 200 ms of data | 8.2 KB | 6.4 KB | 8.8 KB | 14.4 KB | 8 to 25 KB |
| Fits Pico W ring (9.8 KB) | yes | yes | yes | about 135 ms | about 80 ms at 990 kbps |
| Specification | public | public | none, FFmpeg source is complete | same | none, encoder source only |
| Size of decoder work | done | about 10 times SBC | about the same as SBC | shared with aptX | large, reverse engineered |

### AAC

- The only codec besides SBC that iPhones offer. iPhones choose it automatically when the sink advertises it.
- Protocol side is small: a second stream endpoint with the AAC capability, plus LATM unwrapping.
- The decoder is the job: Huffman decoding, scalefactors, stereo tools, TNS, noise substitution, a 2048-point transform with window switching. Same class of work as the AC-3 decoder.
- On the Pico W it cannot run the way SBC does. One frame takes several milliseconds, the code is too big to keep in RAM, and 60 µs slices from flash would be slow. It would have to run on Core 1, which rules it out whenever the EQ worker holds that core.
- The Pico W also lacks a 64-bit multiply, which AAC's 32-bit precision leans on. That is why the estimate there is so much higher.
- The 16 to 20 KB of working RAM does not fit in the 16 KB arena beside the ring on the Pico W. It would come out of free RAM (about 80 KB) or need a larger arena.
- Open decision: write from scratch, or port an existing fixed-point decoder as was done with liba52. Helix is the usual choice and its licence needs checking.

### aptX and aptX HD

- Does nothing for iPhones.
- A four-band ADPCM codec with no transform and no bit allocation. It decodes four samples at a time, so it fits the existing slicing scheme.
- Its predictors need some 64-bit maths, so it is not expected to be cheaper than SBC on the Pico W.
- Quality gain of plain aptX over SBC at its highest setting is small. aptX HD (24-bit, 576 kbps) is the variant worth having.
- FFmpeg has a complete open implementation of both, so a from-scratch decoder can be checked bit for bit.
- The core patents have expired. The aptX name is a Qualcomm trademark and official use needs their licence.
- aptX Adaptive, Lossless and Low Latency have no open decoder.

### LDAC

- Does nothing for iPhones.
- Decode cost is moderate. The data rate is the hard part: up to three times the radio bus load of SBC.
- At 990 kbps the Pico W ring holds about 80 ms, which is known to be too little. The Pico 2 W ring just fits.
- Android phones default to adaptive rate and often settle at 330 kbps, where it is not clearly better than AAC.
- No published decoder specification. Sony released the encoder in Android. A decoder means working backwards from that or from the community reverse-engineered decoder, whose completeness is unverified.
- Official use needs a Sony licence and certification.

### Recommended order

1. AAC. It is the only one that helps iPhones, and Android supports it too.
2. aptX with aptX HD. A cheap addition for Android users.
3. LDAC, only if asked for, and only on the Pico 2 W.

## 4. AirPlay over Wi-Fi: state

Stages 0 to 5 of `airplay_plan.md` are done on `wifi-bluetooth` and proven against an iPhone [M]. The phone finds DSPi, connects, completes the encrypted handshake and streams. Packets are received, decrypted, reordered and re-requested when missing, and the sender clock is tracked. The audio is counted and discarded. Nothing plays yet.

Remaining:

| Stage | Work | Size |
|---|---|---|
| 6 | ALAC decoder | The one substantial new piece. Closer to SBC than to AAC. |
| 7 | Playback as an input source | Largely what `bt_play.c` already does for Bluetooth. |
| 8 | Volume | Small. |
| 9 | Console status | Small. |

The Bluetooth playback work sits on `bluetooth-audio`, which is built on `wifi-bluetooth`, so AirPlay should continue from the Bluetooth branch to reuse it. The remaining AirPlay work is estimated to be smaller than adding AAC.

AirPlay 1 only. Audio from an iPhone or Mac works. No multi-room and no AirPlay 2 features.

## 5. AirPlay on the Pico W: open problems

- **Buffer.** AirPlay data is about three times the size of SBC and needs about 150 ms [M]. The current arena gives it 63 ms. This needs the parked 30 KB RAM proposal, or AirPlay becomes a Pico 2 W feature.
- **Decryption cost.** AES is 1.07 ms per packet [M], around 13 % of a core before ALAC decode. Moving it into RAM was deferred.
- **Connect time.** The RSA operation takes 1.53 s [M]. The iPhone tolerates it, but the main loop must keep running through it, which is not yet handled.

## 6. AirPlay on the Pico 2 W

- **Buffer.** The 32 KB arena gives a ring of about 26 KB, roughly 200 ms of AirPlay audio [E]. About 144 KB of RAM is free beyond that. The 30 KB question goes away.
- **Decryption and handshake.** The M33 has the 64-bit multiply that made RSA slow on the Pico W. A fraction of 1.5 s is expected, and AES well under 13 % [E].
- **ALAC decode.** A few percent of a core at most [E].
- **Step time.** The 250 µs limit is far easier to meet.
- **Not yet done.** Wi-Fi join, Bluetooth, the existing AirPlay stages and SBC playback all need a first run on a real Pico 2 W.

## 7. Decisions waiting on the owner

- AAC decoder: from scratch, or a port.
- Whether a Pico 2 W is available for bring-up. It is the most useful next step for both AirPlay and AAC.
- Pico W AirPlay: accept the 30 KB RAM cost, or make AirPlay Pico 2 W only.
- Licensing position on aptX and LDAC names.

## 8. Profiling pass

*Added 2026-12-05. Uncommitted profiling build `build-rp2040-radio-loopback-btprof` (`DSPI_BT_PROF`), read with `radio_status.py --bt-prof`. Bucket definitions: "Bluetooth core 0 time profiler (bench)" in `current_architecture.md`.*

Measured on the Pico W with the phone-pattern injector (mode 3, 44.1 kHz), 15 s, no underruns [M]. The injector feeds frames past the radio, so the radio receive cost of real data is not in these figures. A run with a real phone is still owed.

All figures are wall time on core 0, so interrupts that land inside a bucket are counted there. The instrument itself costs about 2 %.

| Where | % of core 0 | Notes |
|---|---|---|
| SBC decode, synthesis | 6.7 | |
| SBC decode, unpack | 2.8 | |
| SBC decode, frame begin | 0.5 | |
| Slice overhead | 2.2 | 7 slices per frame, not 2 |
| Pull and copy to the input path | 2.9 | 30 µs for about 46 samples |
| **CPU meter total (the five above)** | **15.1** | matches the 15 % the status reports |
| Delivery checks that find nothing to do | 18.3 | 70,000 calls/s at about 2.6 µs, not in the meter |
| Wireless polls with no bus work | 5.5 | 710/s at 77 µs each (41 µs with Bluetooth idle) |
| Other wireless poll work | 2.7 | service, link step, clock estimate |
| Clock servo | 0.4 | |
| Bench injector | 2.3 | bench only |
| DSP pipeline | 6.1 | not Bluetooth |

The main loop ran 17,400 passes/s against 33,800 with Bluetooth selected and idle.

**What this shows.**

1. **The decoder runs slower live than on the bench.** 290 µs per frame against 210 µs, 10.0 % against 7.2 %. A frame is cut into about seven slices and the code that calls the decoder runs from flash, so each slice starts cold.
2. **The largest cost is not in the meter at all.** The delivery hook runs four times per main-loop pass. When there is nothing to deliver it still costs about 2.6 µs, and that adds up to 18 % of the core. With Bluetooth selected and idle the same call costs 0.47 µs.
3. **Idle wireless polls are expensive.** 77 µs for a poll that moves no data. Earlier idle measurements were 7 to 9 µs. Some of this may be bench-only bookkeeping and needs separating.
4. **The copy is slow.** About 0.65 µs per sample pair for a scale and a peak check.

**Real phone (iPhone, 44.1 kHz, 20 s, no underruns) [M].** The playback side matches the injector. The radio side is far larger with real data.

| Where | % of core 0 | Notes |
|---|---|---|
| SBC decode | 9.4 | 273 µs per frame |
| Slice overhead | 2.7 | |
| Pull and copy | 2.8 | |
| **CPU meter total** | **14.9** | |
| Delivery checks that find nothing to do | 14.5 | not in the meter |
| Wireless poll, own time | 9.7 | 1,316 polls/s, about 74 µs each outside every child bucket |
| Bluetooth bus waits | 5.1 | 2,036 transactions/s at 25 µs, about 47 per 965 B packet |
| Bluetooth link step, own time | 3.6 | |
| HCI, L2CAP, AVDTP and ring store | 0.6 | |
| Service, interrupt check, clock estimate, servo | 2.3 | |
| **Bluetooth total** | **50.7** | wall time, instrument about 1.3 % |
| DSP pipeline | 6.2 | not Bluetooth |

13,460 passes/s. The wireless poll averaged 159 µs and its worst was 304 µs, over the 250 µs limit.

Two things the phone run adds:

- **The wireless poll spends about 74 µs per call outside the service, the link step and the estimator.** That is 9.7 % of the core and the same unexplained cost as the 77 µs idle poll above. The poll bucket includes bench snapshot and peak bookkeeping, so part may be bench-only.
- **A 965 B packet takes about 47 bus transactions.** Data moves in 64 B transfers, 128 B per pass, with four more transactions per interrupt before any data moves.

**The wireless poll, split by region (iPhone, 20 s, no underruns) [M].** 1,309 polls/s averaging 154 µs, worst 323 µs.

| Part of each poll | µs per poll | % of core 0 |
|---|---|---|
| Bluetooth link step (88 µs on the 88 % of polls that run one) | 77.6 | 10.2 |
| Wi-Fi join, scan, IP and DHCP, outside the service | 15.6 | 2.1 |
| Bluetooth audio poll | 12.3 | 1.6 |
| Radio service | 9.3 | 1.2 |
| Bluetooth link gate | 8.7 | 1.1 |
| LED heartbeat | 6.7 | 0.9 |
| mDNS | 6.5 | 0.9 |
| TCP timers, idle check | 6.3 | 0.8 |
| UDP control | 5.2 | 0.7 |
| Bench bookkeeping (not in release builds) | 3.7 | 0.5 |
| Stage checks, AirPlay | 2.0 | 0.3 |

- **The unexplained time has no single cause.** It is about 60 µs of housekeeping per poll, spread over eight regions that each do almost nothing on a typical poll. A few dozen instructions costing 5 to 15 µs is the signature of code fetched cold from flash. Nearly all of the poll is flash-resident.
- **The decoder is not what makes it cold.** Polls that follow a decode slice average 152 µs and the others 158 µs. One millisecond of main loop between polls is enough on its own.
- **Only 3.7 µs per poll is bench bookkeeping.**
- **The link step is the largest part.** A 965 B packet takes about 27 steps and 48 bus transactions. Bus waits are 5.3 % and the step's own code 4.1 %, about 46 µs of own time for each 128 B moved.
- **The packet dispatch pass is the long one.** It runs once per packet with no bus transfer and averages 189 µs, worst 233 µs. The 56 µs ring store of the packet is inside it. This is what pushes the worst poll over 250 µs.

**Why the delivery check costs 2.6 µs.** From code reading, not measured in parts. The hook and `bt_audio_deliver()` are in flash and are reached four times per pass. While playing, each call goes on to `slot_fill_at_target()` and, below target, `bt_play_pullable()` and a second ring fill read, crossing between flash and RAM through veneers each time.

**Candidates, by measured size.** None is implemented. The list below this paragraph was written from the injector run; the phone run gives this order:

1. Bluetooth link step, 10.2 %. Fewer, larger transfers per packet and the step's hot path in RAM. Needs RAM budget approval and care with the 250 µs limit.
2. Delivery hook's nothing-to-do path, 9.8 to 14.5 %. Spin time, so it buys loop rate more than audio headroom.
3. Housekeeping on a slow timer behind one RAM-resident check, about 7 %.
4. Slicing, about 5 %.
5. The copy, about 2.5 %.
6. Split the packet dispatch pass, for step time, not load.

Earlier list: Items 1 to 4 were written from the injector run. From the phone run, item 2 is worth up to 10 %, and item 5 is 5.1 % of bus waits plus 3.6 % of link step: larger transfers and more data per pass would cut both.

1. Make the nothing-to-do path of the delivery hook cheap: an early exit before `decode_ahead()` and the lock and fill checks. Up to 18 %, though this is spin time in a busy loop, so the gain shows as loop rate, not as headroom for audio.
2. Find what the idle wireless poll spends 77 µs on. Up to 5 %.
3. Fewer, longer slices and the slice path in RAM. About 3 to 5 % (the 2.2 % overhead plus the 2.8 % the decoder loses to cold starts). Needs RAM budget approval.
4. Faster copy, or decode straight into the destination. About 2 %.
5. Radio bus reads: not measurable with the injector. Awaiting the phone run.


### 8.1 First changes from the list (2026-12-05)

*Added 2026-12-05. Built and host-tested only; hardware results are owed. Detail: "Wireless poll gate" and "Radio hot path in RAM" in `current_architecture.md`.*

Three of the candidates above are in the tree, uncommitted.

- **Housekeeping behind one RAM-resident check (item 3).** `wireless_poll()` now runs from RAM. Every pass serves the radio and the Bluetooth link step. The Wi-Fi share (scan, join, IP and DHCP) and the tail (LED, UDP control, AirPlay, Bluetooth audio poll, mDNS, TCP timers) run only when a per-module check says they could act, or when a frame arrived, a TCP connection is open or the ioctl engine is busy. The checks follow each module's own timers, so nothing waits for a fixed cadence: DHCP, join and IP timers fire in the same pass as before, and UDP control peer expiry, mDNS sends and the 1 s Bluetooth estimator window can come at most one pass later.
- **Delivery hook early exit (item 2).** `bt_audio_deliver()` is RAM-resident and called directly from the RAM producer path, with `decode_ahead()`, the lock check and `slot_fill_at_target()` in RAM. A call with nothing to decode or deliver never enters flash. The pull itself stays in flash.
- **Link step and slice path in RAM (items 1 and 3, placement only).** The link step's receive side, the gSPI bus primitives and PIO ops, the ring receive functions and `bt_play_decode_step()` run from RAM; transmit, dispatch, restart and the rare decode paths stay in flash. Transfer sizes, data per pass and the slice length are unchanged.

RAM: RP2040 `build-rp2040-radio` `.data` +5,952 B (changes 2 and 3 together 4,096 B, the gate 1,832 B), RP2350 +5,664 B. The profiler gains `POLL_LIGHT` and `DLV_RAM`, which show how many polls and deliveries took the short path.

**Results (Pico W, iPhone, 44.1 kHz, 20 s, no underruns) [M].** Share of core 0, before and after.

| | Before | After |
|---|---|---|
| Wireless poll, total | 20.2 % | 7.6 % |
| Wireless poll, average / worst | 154 / 323 µs | 53 / 193 µs |
| Link step, own code | 4.1 % | 0.2 % |
| Bluetooth bus waits | 5.3 % (26 µs each) | 3.9 % (17 µs each) |
| Packet dispatch pass | 189 µs | 73 µs |
| Decode-ahead slices, total | 11.7 % | 8.7 % |
| Slice overhead | 3.1 % | 0.5 % |
| Decoder per frame | 252 µs | 237 µs |
| Pull and copy | 2.5 % (26 µs) | 4.3 % (45 µs) |
| CPU meter | 14.2 % | 12.9 % |
| Bluetooth work (poll, servo, slices, pull) | 34.7 % | 20.9 % |
| Delivery checks with nothing to do | 9.8 % at 2.6 µs | 18.6 % at 1.6 µs |
| Main loop | 20,465 passes/s | 28,825 passes/s |

- The worst wireless poll is now under the 250 µs limit.
- 85 % of polls take the light path, and 99 % of delivery calls return from RAM.
- The delivery check is cheaper per call but runs more often because the loop spins faster. It is spin time, not load.
- **Regression: pull and copy.** The pull was split into flash to keep the early exit small and now starts cold. Open.
- The decoder itself is still in flash and still loses about 27 µs per frame to cold starts.

**Pull and decoder block in RAM (2026-12-05, later; measured on the Pico W, results below).** Both open points above are now placement changes in the tree. The pull and copy run from RAM: `deliver_pull()`, the plain running case of `bt_play_pull()` and `bt_play_pullable()`. Underrun, fade, cut, resume and silence branches moved into flash helpers. For 8 subbands and two channels, `sbc_dec_block16()` is a RAM copy of the block decode with both values fixed, and the window table `k_win8` moved with it. Mono, 4 subbands, the Q31 path and header parse stay in flash. Output is unchanged: the host decoder digest matches the tree before the change and every playout test passes. RAM: `build-rp2040-radio` `.data` +2,368 B (pull 1,054 B, decoder 1,320 B), RP2350 +1,608 B. The profiler buckets keep their intervals.

Measured on the Pico W at 307.2 MHz, 20 s windows, same iPhone stream (44.1 kHz joint stereo, bitpool 53). "Before" is the build with the three first changes and the meter shares.

| | Before, phone | After, injector | After, phone |
|---|---|---|---|
| Pull and copy, per call | 54 us | 18.2 us | 18.2 us |
| Pull and copy, share of core 0 | 5.14 % | 1.74 % | 1.74 % |
| Decoder, per frame | about 250 us | 192.1 us | 189.4 us |
| Decode-ahead slices, share of core 0 | 8.32 % | 7.12 % | 7.02 % |
| Wireless poll, share of core 0 | 7.15 % | 1.87 % | 7.31 % |
| Bluetooth share in the meter | 13.4 % | 8.9 % | 8.8 % |
| CPU meter (`cpu0_load`) | 27 % | 17 % | 22 % |

The phone run had 0 underruns, 0 missing packets, worst decode slice 127 us and worst wireless poll 199 us. The per-frame decoder time splits as begin 12.7 us, unpack 46.4 us, synthesis 130.3 us. The wireless poll did not move, as expected: 3.93 % of its 7.31 % is waiting on the Bluetooth gSPI ring, which this change does not touch. That wait is now the largest single Bluetooth cost left after block synthesis (4.49 %).

Checked on the board: boot, join, DHCP, 20 of 20 pings, `tcp_echo_check.py` PASS. Not checked: UDP control and mDNS (off in the stored settings), AirPlay, DHCP renewal, Bluetooth reconnect, loopback residual, slot alignment on the pins.

**Bluetooth ring read on the interrupt (2026-12-05, later; measured on the Pico W, results below).** The 3.93 % of core 0 waiting on the Bluetooth ring is not mostly empty reads. From the code, each 965 B packet costs about 35 bus transactions: the interrupt ack, the header peek, 16 payload reads of at most 64 B, the release with its doorbell and a second index read. 12 of the 35 are backplane window writes, because the ring and the register block share no window byte. On top of that, while connected the link step read the ring write index every 500 µs, about 780 times a second, and almost always found nothing. That model gives 45,700 transactions for the 20 s run against 45,866 measured. By estimated wire time the empty reads were about a quarter of the wait and the payload reads most of the rest. The link step now reads the ring when the controller raises its ring interrupt (SDIO status bit 5, already latched and already acknowledged by the driver), with a 5 ms safety read while connected and the old 500 µs read while an HCI command or credit is owed. Sends and interrupt acknowledgements are not gated. The extra index read after each packet is gone too, because the index read at the packet's peek already shows whether more are queued. A missed interrupt costs at most 5 ms plus a pass. Expected on the same phone run: about 13,000 fewer waits in 20 s, about 12,000 fewer link steps and about 0.75 % of core 0 less in `BUS_BT`. The new profiler entries `RX_IRQ`, `RX_SAFE` and `RX_SAFE_HIT` show whether the interrupt carries the traffic. RAM: `.data` +48 B on both radio builds, +240 B in the profiler build. Detail: "Bluetooth ring interrupt gate" in `current_architecture.md`.

Measured on the Pico W at 307.2 MHz, 20 s windows, same iPhone stream as above.

| | Before | After |
|---|---|---|
| Wireless poll, share of core 0 | 7.31 % | 5.85 % |
| Wireless poll, average | 50.9 us | 41.5 us |
| Bluetooth link steps | 26,816 | 13,572 |
| gSPI waits, Bluetooth ring, count | 45,866 | 32,154 |
| gSPI waits, Bluetooth ring, share of core 0 | 3.93 % | 3.12 % |
| Main loop passes per second | 25,184 | 31,862 |
| CPU meter (`cpu0_load`) | 22 % | 21 % |

The ring interrupt carried the traffic on the real controller: 862 interrupts with the ring bit for 862 records, and 1 of 3,228 safety checks (161 per second) found a record first. Playback had 0 underruns and 0 missing packets, and the worst poll stayed at 197 us. The remaining 3.12 % is the payload transfer itself, 35 synchronous transactions per 965 B packet. Full housekeeping polls fell from 4,806 to 357 in the window. That is not this change: a poll runs in full when a Wi-Fi frame arrives, and the network was quieter during the second run. About 0.3 to 0.6 points of the wireless poll drop come from that, so the change itself is worth about 0.8 to 1.1 % of core 0.

**Bluetooth payload reads without waiting (2026-12-05, later; first hardware run below).** Counted again from the code, a 965 B packet costs about 37.75 bus transactions with the safety reads (37.3 measured), and the 16 payload reads of at most 64 B are about 584 of the 724 µs core 0 spun per packet. Reads cannot get larger, because the chip's F1 path takes at most 64 B per transaction, and fewer window switches would save only about 0.3 %. So each payload read is now started in one main-loop pass and collected in a later one, and the main loop runs while the bus moves it. While a read is in flight the bus is leased to Bluetooth. Every other transaction, window write, finish and bus quiesce is refused until the read is collected, and the radio service sits those passes out. A flash write runs the read to its end, and a radio restart or the end of Bluetooth mode aborts it. A failed or hung read (2 ms) is read again, because the ring read index moves only after the whole record. Ack, peek, release and sends are unchanged, and a send asked for during a read still goes out within 4 passes. Expected on the same phone run: `BUS_BT` from 3.12 % to about 0.6 % of core 0, about 2 % of core 0 back to the main loop after the cost of the extra passes. The new profiler entries `XFER_START` (reads started, about 16 per packet) and `XFER_CHECK` (completion checks) show it. RAM: `.data` +96 B on RP2040 and +88 B on RP2350, +128 B in the profiler build, which is now exactly at its budget. Detail: "Bluetooth payload reads without waiting" in `current_architecture.md`.

First hardware run (Pico W, 307.2 MHz, 20 s, same iPhone stream). The bus wait is gone, but the build is not a net gain yet.

| | Before | After |
|---|---|---|
| gSPI waits, Bluetooth ring | 3.12 % | 0.64 % |
| Wireless poll | 5.85 % | 4.52 % |
| Decoder, per frame | 189.7 us | 236.0 us |
| Decode-ahead slices | 7.04 % | 9.78 % |
| Bluetooth share in the meter | 8.8 % | 11.5 % |
| CPU meter (`cpu0_load`) | 21 % | 22 % |
| Main loop passes per second | 31,862 | 23,820 |

All 13,832 payload reads started without waiting (16.0 per record) and each was collected on its first check. Two things regressed. The decoder slowed by 46 us per frame (unpack 46.9 to 82.2 us, synthesis 130.1 to 142.1 us), which costs more than the bus wait saved; the cause is not established. The playout ring is one frame smaller (79) and the run had 2 overflow drops with the fill peaking at 81 frames. Both are open.

Follow-up to that run (2026-12-05, measured below). The decoder slowdown is not the ring functions that went back to flash: the decoder's per-block path and the frame begin are RAM with no flash calls, so the XIP cache cannot touch them. A cut can, though. After a cut the stage's write count was left off a block boundary, and from then on every block took the slow path through the flash `dec_block()` until the next stream start or underrun. A sample skip after an underrun did the same. Each of the run's 2 overflow drops sets a cut, which fits unpack growing most, synthesis a little and the slice overhead tripling. The extra slices follow from the slower steps, because a slice ends on time alone. Both paths now keep the stage aligned (`bt_play.c`, no RAM cost), and `bt_play_test` fails if a block goes slow for that reason alone; on the old code the phone-pattern runs spent millions of blocks there. The leased reads can only delay frames, so they did not cause the overflow. The read buffer moved out of the Bluetooth lease into `BtCtl` (`.bss` +88 B), and the RP2040 ring is 80 frames again. Expected on the next run: about 190 us per frame (unpack about 47, synthesis about 130), about 3.7 slices per frame, decode-ahead near 7 %, and a decoder that stays at that cost after any overflow or underrun.

Second hardware run, with the stage alignment fix and the ring back at 80 frames (Pico W, 307.2 MHz, 20 s, same iPhone stream). "Before" is the commit ahead of the payload read change.

| | Before | After |
|---|---|---|
| gSPI waits, Bluetooth ring | 3.12 % | 0.64 % |
| Wireless poll | 5.85 % | 4.09 % |
| Wireless poll, average | 41.5 us | 23.2 us |
| Decoder, per frame | 189.7 us | 189.2 us |
| Decode-ahead slices | 7.04 % | 7.02 % |
| Bluetooth share in the meter | 8.8 % | 8.8 % |
| CPU meter (`cpu0_load`) | 21 % | 19 % |
| Main loop passes per second | 31,862 | 30,660 |

13,833 payload reads started without waiting (16.0 per record) and every one was collected on its first check. Playback had 0 underruns, 0 overflow drops and 0 missing packets, through a 135 ms late arrival that took the fill down to 16 frames. Worst poll 196 us. The decoder cost matches the earlier runs, so the slowdown in the first run was the misaligned stage after its 2 overflow drops, not the payload read change. The main loop pass rate is slightly lower because each record now takes more passes to arrive.

**Poll deadline and fused pull (2026-12-06, built and host-tested only).** Of the 1,762 polls per second in the second run, about 650 came from the 1 ms idle deadline alone and moved nothing on the bus. The rest were ring records, the 5 ms safety reads and the 10 ms interrupt backstop. An idle radio is now polled at its first timer (the backstop, the Bluetooth ring check, or 5 ms out for housekeeping, 1 ms while TCP is open), and the flash-resident radio service is skipped on passes where nothing in it can act. The 5 ms safety bound and the 500 us reply cadence are unchanged, and the cadence is now kept exactly instead of rounding to the 1 ms tick. The pull (18.2 us per call) copied each sample from the stage into a chunk buffer, then scaled it with two out-of-line multiplies into the input buffers. A pull the stage covers now goes from the stage to the input buffers in one pass with the multiply inlined and the preamp read once, producing the same samples, checked sample for sample on the host. Expected: about 1,110 polls per second while streaming, roughly 1 % of core 0 saved from the polls and 0.25 % from the skipped service, and a pull of about 9 to 10 us. Hardware numbers are owed. The profiler's new `POLL_TIMER` and `SVC_SKIP` buckets and the `deadline` line of `radio_status.py --bt-prof` will show them.

**Decoder kernels for the 8-subband stereo block (2026-12-06, built and host-tested only).** The two decoder stages that dominate the profile are now one Thumb-1 kernel each on RP2040 radio builds. `sbc_unpack8_m0()` reads, dequantises and joint-resolves all 16 samples of a block in one call, and `sbc_synth8_m0()` does the matrixing of both channels and the window to PCM16 in one call. The synthesis history is now stored by row, then slot, then channel, so both channels of a slot load together and each output reads one row per slot. Output is unchanged: the host digest is still 0xB06DE8DA, and a new QEMU check runs the Thumb-1 code against the C path byte for byte. The profiler buckets keep their meaning. Expected from a cycle model, per frame at 307.2 MHz: begin 12.6 to about 9.2 us, unpack 46.5 to about 35 us, synthesis 130.1 to about 111 us, total 189 to about 155 us. A 16-bit history design would have saved about 40 us per frame more, but its output is not bit-exact with the C path, so it was rejected and not built. RAM: the decoder's RAM-resident set shrinks from 4,106 to 4,099 B on RP2040 and from 2,028 to 1,944 B on RP2350. Hardware numbers are owed. Detail: "SBC decoder speed and RAM placement" in `current_architecture.md`.

**Poll deadline, fused pull and decoder kernels together: hardware run (2026-12-06).** Pico W at 307.2 MHz, 20 s, same iPhone stream, profiler build. "Before" is the second run of the non-waiting payload reads above.

| | Before | After |
|---|---|---|
| Decoder, per frame | 189.2 us | 155.2 us |
| Frame begin / unpack / synthesis | 12.6 / 46.5 / 130.1 us | 9.1 / 36.7 / 109.3 us |
| Decode-ahead slices | 7.02 % | 5.85 % |
| Pull and copy, per call | 18.2 us | 8.3 us |
| Pull and copy, share of core 0 | 1.74 % | 0.80 % |
| Wireless polls per second | 1,762 | 1,146 |
| Polls with no bus transaction, per second | 694 | 62 |
| Wireless poll, share of core 0 | 4.09 % | 3.43 % |
| Bluetooth share in the meter | 8.8 % | 6.6 % |
| CPU meter (`cpu0_load`) | 19 % | 16 % |

The decoder matches the cycle model (155 us predicted). Playback had 0 underruns, 0 overflow drops and 0 missing packets; worst poll 184 us, worst decode slice 100 us. The radio service was skipped in 19,851 of 22,923 passes. The Wi-Fi network was busier in this run (3,549 full housekeeping polls against 411), which holds the wireless poll share up; the per-second poll count is the fairer comparison.

Without the profiler (`build-rp2040-radio-loopback`, same stream, 20 one-second readings of `SYS.SYSTEM_STATUS`): `cpu0_load` 15 % (18 readings of 15, 2 of 16), 1 % idle, Bluetooth share 6.6 %, 0 underruns, 0 overflow drops, 0 missing packets. That build still carries the radio bench bookkeeping, about 6 us per poll or 0.7 % of core 0, which a plain radio build does not pay. The split is about 6 % DSP pipeline, 6.6 % decoder, pull and servo, and 2.4 % wireless poll.
