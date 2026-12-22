# AirPlay 1 (RAOP) Receiver: Sub-plan

*Written 2026-12-04 on branch `wifi-bluetooth` (HEAD 851cf66). Updated 2026-12-04 with the stage 2 and 3 measurements from the Pico W (tagged [M]), and again with the stage 5 result. Brings AirPlay forward ahead of the Bluetooth audio phases. Replaces Phase 11 of `implementation_plan.md` and pulls in the parts of Phase 6 (wireless source, jitter ring, arena share) and Phase 10 (TCP) that AirPlay needs. Where this file and `implementation_plan.md` disagree, this file wins for AirPlay.*

Tags: **[M]** measured, **[S]** from a named source or the code, **[E]** estimate.

## 1. Conclusions in plain terms

- **Receive path.** Frames larger than the 640 B packet buffer go into a second buffer of at least 1,516 B (1,536 B used; the first estimate of 1,504 B is 12 B short for a full 1,514 B Ethernet frame [M, stage 2]) that exists only while AirPlay is the selected input, carved from the input capture arena. Everything else keeps using the 640 B buffer exactly as today. No permanent RAM is added.
- **Buffer depth.** The audio is stored as decrypted ALAC (about 900 B per 8 ms packet on average, 1,412 B at worst) and decoded just before it plays. From the arena alone the RP2040 holds about **42 to 61 ms** (worst case to typical music) and the RP2350 about **158 to 243 ms**. Neither holds 200 ms in the worst case. The RP2040 cannot hold 200 ms without new RAM: it falls three to five times short, so with the arrival stalls measured at the Mac (155 and 181 ms, about one a minute) it would drop out for 100 to 140 ms about once a minute. A 30 KB buffer on RP2040 (proposal P1) and a 9 KB one on RP2350 (P2) would make 200 ms hold in the worst case.
- **Dropouts.** When a stall outlasts the buffer, the input plays silence for the missing time and then carries on with the packets that are still due. The pipeline is never reset for this, so output slots stay aligned and recovery is immediate.
- **RSA-2048 connection delay.** Two private-key operations run at every connect and at every resume after a pause, because iOS opens a new connection with a new challenge and a new key each time [M, transcripts]. Measured **1.53 s each on the RP2040** idle and 1.40 s while USB audio plays [M, stage 3], at the top of the 0.6 to 1.4 s estimate. The RP2350 stays an estimate of **0.1 to 0.25 s** [E]. The user waits about 2.8 to 3.1 s on the RP2040 and 0.25 to 0.65 s on the RP2350 after pressing play or resume. Whether iOS tolerates that wait is unknown and is the first thing to test (stage 0).
- **Totals.** Permanent RAM about 150 B (TCP plus the AirPlay switch and mDNS record), the rest in the arena while AirPlay is selected. Flash about 20 to 25 KB. Steady CPU while playing about 17 to 22 % of core 0 on the RP2040 (AES from flash measured at 12 to 13 % on its own [M]; about 7 % with proposal P3) and 3 to 5 % on the RP2350 [E].
- **Decisions for the user** are collected in section 9.

## 2. Build order

Each stage ends in host tests (ASan and UBSan, `tools/radio_test/run.sh`) and, where it can, a Pico W check. RP2350 builds compile at every stage.

| # | Stage | Host test | Pico W check | Needs the user |
|---|---|---|---|---|
| 0 | iPhone tolerance experiments with `raop_stub.py` (no firmware) | none | none | yes, iPhone |
| 1 | TCP (`net_tcp.c`) | handshake to close, retransmit, windows, RST, fuzz | bench echo, 100 connections, idle hold, refusal | no |
| 2 | Large-frame receive path | frames 640 to 1,500 B through the fake radio | Mac sends 1,472 B UDP datagrams to a bench sink port | no |
| 3 | RSA-2048 and AES-128-CBC, key header | vectors from the Mac's `openssl` | bench command times one RSA operation and AES throughput | no |
| 4 | RTSP and `_raop._tcp` record | replays of the stub transcripts | iPhone lists DSPi, connects, audio counted and discarded | yes, iPhone |
| 5 | RTP receive, resend requests, jitter ring, arrival statistics | loss, reorder, stall, resend, flush | iPhone session: loss, reorder and stall lengths measured at the board | yes, iPhone |
| 6 | ALAC decoder | vectors decoded from captured iPhone packets | bench command times one packet decode | no |
| 7 | Wireless input source, rate change, clock tracking | estimator against simulated clocks and stalls | iPhone to loopback capture, alignment check after switches | yes, iPhone |
| 8 | Volume | dB mapping | iPhone volume moves DSPi volume | yes |
| 9 | `RADIO.AIRPLAY_STATUS` and Console hand-off | layout | `radio_status.py --airplay` | no |

**Why this order.** Stage 0 costs no firmware and can kill or reshape the RSA work, which is the largest UX risk. RSA moves ahead of RTSP (the expected order had it after) because RTSP cannot be tested against an iPhone without it, and because its measured time on the Pico W decides whether RP2040 AirPlay is worth finishing. The large receive path comes before RTSP because it is testable from the Mac alone. Stage 5 measures how audio really arrives at the board's radio before any decoder exists, which settles the buffer depth question (section 4) with board numbers instead of Mac numbers. The source glue (stage 7) touches shared code and the alignment rule, so it comes once everything feeding it is proven. It can be built in parallel against a synthetic tone in the ring.

**Stage 0 detail.** Four stub options, each one iPhone run: `--options-delay 1.5` (Apple-Response sent 1.5 s late), `--announce-delay 1.5`, `--bad-response` (a wrong signature), and `--txt md=0` (no artwork). If iOS ignores a wrong Apple-Response, the signing operation can be skipped and the RP2040 connect delay halves. If it refuses a 1.5 s delay, the RP2040 needs core 1 for RSA (proposal P4) or loses AirPlay. Artwork matters because with `md=0,1,2` the iPhone sent 75 KB and 180 KB JPEG bodies over RTSP during playback [M].

**Stage 0 result (2026-12-04, iPhone, AirPlay/980.77.1) [M].**

- `--options-delay 1.5`: connected and played. Resume was not exercised in this run.
- `--announce-delay 1.5`: connected, played, and resumed after a pause (second session opened and played).
- `--bad-response`: the iPhone never went past OPTIONS. It repeated the challenge 11 times and sent no ANNOUNCE. The signature is checked, so both RSA operations are required at every connect and resume.
- `--txt md=0`: no JPEG bodies were sent. The firmware advertises `md=0`.
- Not tested: both delays in one connection (the real 2.8 to 3.1 s on the RP2040).

**Stage 4 result (2026-12-04) [M].** Built without the iPhone check: the RTSP receiver, `_raop._tcp`, the enable and the status (part of stage 9 brought forward), all in a lease on the input capture arena. Against the Mac client `tools/airplay_probe/raop_client.py` on the Pico W the connect (first OPTIONS to RECORD) took 3.4 to 3.6 s, so the untested "both delays in one connection" case above is now the real one. The iPhone run is still owed. Details: "AirPlay receiver (stage 4)" in `Documentation/current_architecture.md`.

**Stage 5 result (2026-12-04) [M].** Built and tested with the Mac client in iPhone mode (bursts of three, syncs, RTSP and mDNS traffic during audio) and fault injection; the iPhone run is still owed. The ring lives in the stage 4 lease: 4,080 B on RP2040 (default latency 27 ms) and 20,464 B on RP2350 (171 ms). The plan's 5,984 B RP2040 ring assumed AirPlay owns the whole 12,288 B arena as the selected input, which only happens in stage 7. Today the selected input (USB or I2S) keeps the first 4,096 B, so the lease has 8,192 B, of which `ApLease` takes 4,112 B. Board arrival times say how deep the ring must be. Real iPhone arrivals replayed on the host (67 s) missed 7 packets at 100 ms, 1 at 150 ms and none from 200 ms; a 60 s board stream with 1 % loss and stalls of 50, 100 and 200 ms missed 22 at 100 ms and 6 at 200 ms, most of them the injected stall. At 27 ms the RP2040 missed 3.5 % of that stream (148 packets overflowed the 4-packet ring during stall bursts) and 1.5 % of a clean one. This supports P1 for usable RP2040 playback and suggests P2 is optional (171 ms already clears the replayed iPhone session). Steady streaming costs about 27 % of RP2040 core 0 from flash, derived from the main-loop pass rate (the job, mostly AES, measures 9.4 %; the rest is the radio receive path and polling). The Mac client paced 2,268 ppm slow before this stage, which inflated the stage 4 lateness figure. Details: "AirPlay jitter ring (stage 5)" in `Documentation/current_architecture.md`.

**Stage 6 result (2026-12-15) [M, host only].** Own ALAC decoder in `radio/alac_dec.c`, written from the format with Apple's Apache-2.0 ALAC as format knowledge only and ffmpeg as the reference. It takes 16-bit mono or stereo, up to 352 frames, compressed and escape frames, partial frames, mid/side and any predictor order, and refuses the rest (a refused packet plays as silence). It is stepped: one unit is 64 residuals, 1,024 predictor taps or 128 escape frames, about 12 units for a typical 352-frame packet and 28 to 33 at worst on the host vectors. Flash 2,144 B (M33) and 2,492 B (M0+), no RAM outside the playout's 184 B decoder state. `tools/alac_test/run.sh` (ASan and UBSan): 38 runs bit-exact against ffmpeg and against the source, including 600-packet synthetic streams with every feature, plus truncation of every packet and a byte fuzz. Not measured: the time of a unit on the RP2350.

**Stage 7 result (2026-12-15) [M, host only].** AirPlay is `INPUT_SOURCE_AIRPLAY` (8) on RP2350 and owns the arena as the input: `ApLease` 4,184 B, `ApPlay` 8,736 B (decoder, channel buffers, packet copy, a 1,024-frame stage), ring 19,848 B, default latency 166 ms. The ring's base and size are set at the lease. RP2040 is not offered: its arena would leave a 3,464 B ring (about 4 packets), and decision A2 is not taken. The playout (`radio/ap_play.c`) has explicit states IDLE, SYNC, RUN, FADE and HOLD and runs in the AirPlay job ahead of decryption; the main loop only copies staged frames. A packet missing 192 frames before the outputs reach it plays as faded silence of its own length and media time holds. The clock is trimmed through `input_servo_apply()` by the same PI law as Bluetooth (now shared in `radio/play_pi.h`), with no resampler. Source start, rate change and flash write all go through Bluetooth's lock handshake, which `main.c` now dispatches for both wireless sources. A flash write holds the playout and resyncs after; the audio of the blackout is not carried. Host test (`ap_recv_test.c`, real ALAC encrypted with AES, a simulated output clock trimmed by the playout's ppm, every sample checked against the signal at its RTP time): 0 wrong samples and 0 dry pulls across every stream test and 300 fuzzed streams; a sender 100 ppm fast for 72 s gave a trim of 76 ppm and climbing with the worst 1 s mean error 3.9 ms and no resync; a 45 ms flash write cost one resync and at most 10 packets; pause and resume, FLUSH, TEARDOWN and four refused formats pass. Permanent RAM: `.bss` +12 B on RP2350, 0 on RP2040, `.data` -32 B.

**Stage 8 result (2026-12-15) [M, host only].** `SET_PARAMETER volume` goes to `update_user_volume()` while AirPlay is the input: -30 to 0 dB as sent, -144 (mute) to -60 dB, which is silence. The mute flag and master ceiling are untouched. Host-tested through the hook; not heard.

**Stage 9 result (2026-12-15) [M, host only].** `RADIO.AIRPLAY_STATUS` grows to 144 B, appended (input flags, playout state and fill, trim, timing error, resyncs, dry pulls, skips, decoder refusals, late packets, unit counts and worst unit and pull times, lowest fill, stage size and offset); `radio_status.py --airplay` decodes it. ANNOUNCE with a format the decoder refuses gets 400 and last error 9. Arbitration is the simplest rule: AirPlay leases and advertises only while it is the selected input (`wl_share_ap_lease(enabled, selected)`), and each stream refuses the other's start as before. That removes the trap where an idle AirPlay advertised, accepted a sender, played silence and refused the phone's AVDTP Start. Nothing auto-switches to AirPlay. `AIRPLAY_CONFIG` off is refused while AirPlay is the input. Details for stages 6 to 9: "AirPlay as an input (stage 7)" in `Documentation/current_architecture.md`.

**Hardware, Mac sender (2026-12-15, RP2350, logs in `bench_results/airplay_audio_2026-12-15/`).** Run at 120 ms latency, set by hand. Worst unit 55 to 59 µs and worst pull 29 to 32 µs (the 60 µs gate passes). Steps reach 133 to 160 µs, 0.3 to 0.6 % past 100 µs: the 100 µs gate still fails, by single long units (give-up, take) and AES blocks run from flash. CPU: the AirPlay job 9.7 % of core 0 on a 125 packets/s ALAC tone. Trim within about ±10 ppm of the sender, mean error under 1 ms, 0 dry pulls in streaming. Pause and resume, volume (-30 to 0, -144 to silence), a flash write (about 80 ms missed, no resync) and an input switch (the session ends, AirPlay advertises again on return) behave as designed. Three defects were found and fixed on the way: frames skipped before a stream were counted against it, the arrival floor's settling falls wound up the servo, and a step's intake and checks ran outside the slice.

**Stage 9 rule superseded with auto switch on (2026-12-16).** The stage 9 rule (AirPlay advertised and reachable only while it is the selected input) still holds with AirPlay's auto switch off, the default. With it on, `_raop._tcp` is advertised whatever the input, and a sender that starts a session moves the input to AirPlay, as Bluetooth's auto switch does. The 2026-12-15 trap (an advertised AirPlay that accepted a sender with nowhere to put its audio, then refused the phone) is avoided three ways. The receiver still runs only with the arena, as the selected input. A small doorman outside the arena holds the sender's first request (an 8-byte TCP window, then a shut window) until the normal input switch has given AirPlay the arena; the receiver then adopts the connection. When the switch cannot happen (a phone streaming, another switch pending), the sender gets RTSP 453 at once, never silence. Design and bench: `wireless_sources_spec.md` and current_architecture.md "Wireless audio sources and AirPlay auto switch".

**`AIRPLAY_CONFIG` retired (2026-12-16).** `RADIO.AIRPLAY_CONFIG` (0x43), named in the stage 4 and stage 9 results above, is retired. The AirPlay enable and its auto switch are the AirPlay row of `RADIO.WL_SOURCES` (0x49), whose SET is refused the same way (`VC_ERR_STATE`) while AirPlay is the input. See `wireless_sources_spec.md` section 4.

**Latency default (decided 2026-12-15, then shelved).** The 166 ms default overflowed the ring with packets of about 1,060 B and with escape frames. Option A of A3 fixed it; AirPlay was then shelved on boards without PSRAM. See section 9.

**Not verified (stages 6 to 9).** The iPhone against the board, the volume and flash write heard, slot alignment checked on the wire, the arbitration with a phone, Bluetooth SBC after AirPlay, and the 100 µs step gate.

## 3. Receive path for packets up to about 1,450 B

An audio frame on the radio bus is at most 18 (SDPCM, pad, BDC) + 14 + 20 + 8 + 12 + 1,412 = 1,484 B [M payload sizes, S headers]. It fits one Ethernet MTU, so IP fragmentation is not involved. Today `radio_svc` reads at most 640 B of any frame into `radio_pkt` and drains the rest to the sink, so the bus already reads every large frame in full. Only the destination changes.

| Option | RAM | Effect on existing users of the 640 B buffer | Verdict |
|---|---|---|---|
| A. Grow `radio_pkt` to 1,504 B permanently | +864 B permanent `.bss`. Exceeds the 372 B left in the 2,048 B wireless budget, so it needs a budget raise to about 2.6 KB | None break. DHCP replies are no longer cut, ICMP answers full-size pings, TCP could offer MSS 1,460. Credit and flood rules unchanged. Every user's buffer is bigger for no gain outside AirPlay | Not recommended unless P1 is taken anyway |
| B. Borrowed 1,504 B buffer in the arena while AirPlay is selected | 0 permanent. 1,504 B of the arena (about 8 ms of RP2040 depth) | None. Frames of 640 B or less use `radio_pkt` as today. A larger frame is read into the borrowed buffer, held one pass like `rx_held`, and offered only to the RTP consumer, which copies the payload into the ring. Replies never go out of the borrowed buffer, so ioctls, DHCP, control, mDNS and TCP are untouched. With no buffer lent, large frames are cut and dropped exactly as today | **Recommended** |
| C. Read straight into the ring in stages | 0. About 40 B more of `radio_pkt` held during the read | Small frames unchanged. A large frame needs a second held header read (IP, UDP, RTP, about 12 µs of wire time with the CPU waiting [E]) before the payload segment can be pointed at the ring. `radio_svc` then has to understand UDP ports, and the UDP checksum is verified after the payload lands | Fallback if RP2040 needs the last 8 ms |

How B works in `radio_svc.c`. `radio_svc_lend_big(s, buf, cap)` and `radio_svc_take_big(s)` set and clear a pointer and capacity (6 B in `RadioSvc`, the only permanent cost). In `rx_data()` a frame longer than `RADIO_PKT_BYTES` becomes `KIND_BIG` when a buffer is lent and the Ethernet filter accepts it. `rx_go()` reads the body into the lent buffer. Completion sets a held flag, and the next pass calls `on_big(ctx, eth, len)`. The one-frame-per-pass rule, the credit reserve, the 20 ms TX drop and the quiesce path are unchanged: a held big frame counts as "packet held" in `radio_boot_idle()` and blocks the next read exactly as `rx_held` does. The lend is withdrawn on deselect, radio restart and link loss.

Flood safety. The RTP consumer drops anything not from the RTSP peer's address and the two negotiated ports before touching the payload, and counts it.

## 4. Buffering budget

**What has to be covered.** The Mac saw two stalls of 155 and 181 ms in about 2 minutes, with arrivals up to 128 to 200 ms behind real time [M]. Replayed iPhone arrivals (stage 5) missed 1 packet at 150 ms and none from 200 ms [M]. The depth covers network stalls only: a flash write is not carried, the playout holds and resyncs after it (stage 7). Target: 200 ms of audio held. One ALAC packet is 352 frames, 7.98 ms. 200 ms is 25.06 packets.

**Bytes for 200 ms.**

| Stored as | Per packet | 200 ms |
|---|---|---|
| Decoded 16-bit stereo PCM | 1,408 B | 35,280 B |
| ALAC, typical music | about 900 B (mean 837 to 958 B [M]) | about 22,550 B |
| ALAC, worst case (incompressible, escape frames) | 1,412 B [M, 1,424 B payloads less the 12 B RTP header] | 35,385 B |

ALAC storage is recommended: same worst case as PCM, about 36 % deeper on typical music, and decryption and decoding happen off the receive path. Packets go into a byte ring in arrival order with a 64-entry index by sequence number (256 B), so a late resend is still played in order.

**Where the memory comes from.** While AirPlay is the selected input it owns the input capture arena: 12,288 B on RP2040 and 32,768 B on RP2350 [S, `input_capture_arena.h`]. The whole union is free then. Plan 2.2's 19 KB was the share sized for the slowest codec, not a limit. Fixed AirPlay use of the arena:

| Item | Bytes |
|---|---|
| RTSP parser state and line buffer | 512 |
| RTSP reply buffer (TCP send buffer; the Apple-Response reply is about 600 B) | 768 |
| AES round keys and IV | 192 |
| RAOP, RTP, estimator state and counters | 256 |
| Packet index | 256 |
| Borrowed receive buffer (option B; 1,516 B minimum for full-MTU frames [M]) | 1,536 |
| ALAC decode: two int32 x 352 channel buffers; the 16-bit output overwrites the first in place, so it doubles as the staged packet | 2,816 |
| **Fixed total** | **6,336** |

RSA scratch (2,102 B on RP2040: `ApRsaWork` 1,666 B, `ApRsa` 180 B, the 256 B block [M, stage 3 build]) overlays the empty ring, because the ANNOUNCE reply waits for the key unwrap and no audio arrives before RECORD.

**Depth each platform holds** (ring plus the one staged decoded packet, 8 ms):

| Platform | Ring | Worst case (1,412 B/packet) | Typical (900 B/packet) |
|---|---|---|---|
| RP2040, arena only | 5,984 B | 4.2 packets + 1 = **42 ms** | 6.6 + 1 = **61 ms** |
| RP2040, option C instead of B | 7,488 B | 50 ms | 75 ms |
| RP2040 + P1 (30,720 B more) | 36,704 B | 26 + 1 = **216 ms** | 330 ms |
| RP2350, arena only | 26,464 B | 18.7 + 1 = **158 ms** | 243 ms |
| RP2350 + P2 (9,216 B more) | 35,680 B | 25.3 + 1 = **210 ms** | 325 ms |

As built (stage 7) the fixed use is larger (`ApLease` 4,184 B and `ApPlay` 8,736 B with its 1,024-frame stage), so the RP2350 ring is 19,848 B, about 166 ms on typical music, and the RP2040's would be 3,464 B. **RP2040 plainly cannot hold 200 ms from the arena.** It holds about 42 to 61 ms. **RP2350 holds 200 ms on typical music but not on incompressible passages** (158 ms).

**What is really free (from the current ELFs, `check_ram_placement.py`, 2026-12-04).** RP2040 radio: 87,488 B of main RAM unallocated (`.data` 80,576, `.bss` 85,696 with the arena). RP2350 radio: 145,644 B. Nothing allocates heap at run time. So P1 and P2 fit physically. They are budget decisions, not hardware limits.

**What the user hears.** The ring targets a fill of most of its depth (a fixed target, say 75 %, trimmed by the estimator). A stall shorter than the fill is inaudible. A longer stall empties the ring: the input plays silence from that moment, with a 2 ms fade at each edge. When packets arrive again, each is played at its own due time: those whose time has passed are discarded, and play resumes with the first packet still due. Latency stays fixed and no pipeline reset happens, so slot alignment is untouched. Expected effect on the RP2040 with the Mac's stall pattern: a gap of about 100 to 140 ms roughly once a minute [E]. RP2350 arena-only: inaudible for those two stalls on typical music, a short gap only if a long stall meets an incompressible passage. A FLUSH (pause or skip) empties the ring on purpose.

**Resend requests.** A gap in sequence numbers sends one type-85 request on the control port at once and one more after 30 ms if still missing [S, research_codecs_airplay.md 8]. Resends only help with loss, not with stalls, and none were requested in the Mac sessions [M].

## 5. CPU

Both platforms run at 307.2 MHz in this firmware [S, `main.c` `core0_init()`: VCO 1,536 MHz / 5 / 1; the RP2040's earlier 192 MHz setting is only a step before the voltage is raised]. "Step" below means one slice of main-loop work. Slices are kept at or under about 100 µs, the radio step target, through `BgJob` (`bg_job.h`) checking `bg_out_of_time()` before each unit.

| Work | Rate | RP2040 | RP2350 | Unit and slicing |
|---|---|---|---|---|
| Receive and RTP checks | 125 frames/s | 1.3 to 1.9 % (100 to 150 µs a frame [E], the Phase 4 UDP deliver pass is 85 to 94 µs [M]) | under 1 % | One frame per pass, as today. The UDP checksum over 1.4 KB is about 16 µs [E] |
| AES-128-CBC decrypt | about 113 KB/s | 12 to 13 % sliced from flash: 1.32 to 1.52 MB/s, 924 to 1,067 µs per 1,408 B [M]. 7 % with the code and tables in RAM: 2.51 MB/s, 561 µs [M, experiment, P3] | 1 to 2 % [E] | Units of two blocks (about 20 µs warm); the first unit of each step pays XIP misses [M] |
| ALAC decode | 125 packets/s | 3 to 7 % (10 to 20 MHz [E, research]) | 1 to 2 % (3 to 5 MHz [E]) | 260 to 520 µs a packet on RP2040 [E], so a step decodes 64 samples of one channel, or unmixes, then yields |
| Estimator, playout copy | 44.1 kHz | under 0.5 % | under 0.5 % | Producer poll, as the other sources |
| RTSP OPTIONS keepalive | every 2 s [M] | negligible | negligible | Inside the radio pass |
| **Steady total** | | **about 17 to 22 %** (12 to 16 % with P3) | **about 3 to 5 %** | |

**RSA-2048 per private operation [E].** Scaled benchmarks give 1.22 s (BearSSL i15, 7.8 s at 48 MHz on an M0+ [S, research]) and 1.35 s (CycloneCRYPTO RSA-1024 416 ms at 125 MHz, times 8 for the doubled key [S, E]) at 307.2 MHz. A count for a sliding-window CRT exponentiation without constant-time protection (the key is public, so side channels do not matter): 2 x 1,280 Montgomery products of 1,024 bits, each 32 rows of about 7 µs, gives about 0.6 s. So **0.6 to 1.4 s on the RP2040**. The M33 has a single-cycle 32 x 32 to 64-bit multiply, about 6 times fewer cycles per word product: **0.1 to 0.25 s on the RP2350**.

**RSA-2048 measured (stage 3) [M].** RP2040, 16-bit limbs, flash: 163,028 units per sign and 163,046 per unwrap, 935 ms of CPU (about 5.7 µs a product row), 1,530 ms wall idle and 1,400 to 1,406 ms with USB audio playing (the step budget is larger then). Worst step 79 to 131 µs, worst gap between step starts 320 to 390 µs, worst wireless pass 139 to 163 µs, a 997 Hz loopback with zero residual throughout. The Montgomery row in RAM was slower (980 ms CPU), so RAM does not help RSA. RP2350 (32-bit limbs) is 84,000 units [M, host] and is not timed on hardware.

**Slicing.** One unit is one row of a Montgomery product (about 7 µs RP2040 [E]). A step runs rows until `bg_out_of_time()`, about 12 rows in 100 µs. While RSA runs, each main-loop pass grows from about 26 µs (38,450 passes/s idle [M]) to about 126 µs, so RSA gets about 79 % of core 0 and the wall time is about 1.27 times the CPU time. Measured: rows cost 5.7 µs, a step runs at most 100 µs, a pass averages 115 µs idle and 143 µs with audio, and the wall time is 1.48 to 1.64 times the CPU time [M]. Audio deliveries still run at every delivery point in every pass.

**Connection delay the user sees (RP2040 [M] from stage 3, RP2350 [E]).**

| Event | RSA operations | RP2040 | RP2350 |
|---|---|---|---|
| First connect | Apple-Response sign, key unwrap | 2.8 to 3.1 s | 0.25 to 0.65 s |
| Resume after pause (new connection, new challenge, new ANNOUNCE [M]) | both again | 2.8 to 3.1 s | 0.25 to 0.65 s |
| Track skip without pause (FLUSH only [M]) | none | prefill only, under 0.1 s | under 0.1 s |
| If stage 0 shows iOS ignores the Apple-Response | unwrap only | 1.4 to 1.5 s | 0.13 to 0.32 s |

Plus the prefill to the ring target. The ANNOUNCE reply is sent only once the key is unwrapped. The OPTIONS reply carrying Apple-Response waits for the signature. TCP acknowledges both requests at once, so the sender sees a slow server, not a dead one.

## 6. RAM plan

| Region | Use | Bytes | Against |
|---|---|---|---|
| Permanent `.bss` | TCP: one connection, listener table, counters | about 120 (measured in stage 1) | 372 B left of 2,048 |
| Permanent `.bss` | Borrowed-buffer pointer, capacity and held flag in `RadioSvc`, large-frame hook in `NetIf` | 20 [M] | same |
| Permanent `.bss` | AirPlay switch, `_raop` record state in `NetMdns` | about 24 | same |
| Arena (AirPlay selected only) | Section 4 table plus the ring | 12,288 / 32,768 | arena size, unchanged |
| Flash | TCP 3 KB, RTSP 5, RSA and bignum 3, AES 1 plus 4 KB tables, ALAC 4, RTP, ring and source 4, mDNS record 1, key about 1.2 [E] | about 20 to 25 KB | 2 MB / 4 MB, radio images at 601 KB and 774 KB [M] |
| `.data` | nothing new | 0 | 1,552 B (RP2040) and 1,520 B (RP2350) of headroom [M] |

**Proposals (each needs the user's decision).**

- **P1. RP2040 AirPlay ring extension, 30,720 B of `.bss` on radio builds with AirPlay.** Gain: 42 ms becomes 216 ms worst case, so the Mac's stall pattern becomes inaudible. Cost: free RAM 87,488 to 56,768 B. No-RAM alternative: accept 42 to 61 ms and the gaps described in section 4.
- **P2. RP2350 extension, 9,216 B.** Gain: 158 ms becomes 210 ms worst case. Free RAM 145,644 to 136,428 B. No-RAM alternative: 158 ms worst, 243 ms typical, which likely covers most real listening.
- **P3. RAM-resident AES** (`ap_aes128_cbc_dec()` and its two tables, 2,180 B of `.data` [M]; Rice decode to be judged in stage 6). Measured gain on the RP2040: 1,059 to 1,067 µs per 1,408 B packet becomes 561 µs, about 13 % of core 0 down to about 7 % at 125 packets/s [M, experiment build, not shipped]. The Montgomery row is not worth moving: it ran slower from RAM. Cost: the RP2040 radio image has 1,536 B of `.data` headroom, so this needs `DATA_BUDGET` raised by about 700 B. No-RAM alternative: AES from flash at 12 to 13 %.
- **P4. RSA on core 1 when it is idle (no EQ worker).** Gain: RSA at full core speed, no main-loop slowdown: about 0.95 to 1.0 s per operation instead of 1.40 to 1.53 s on the RP2040, from the measured CPU time and the RAM row being 5 % slower [M, derived]. Cost: about 1.5 KB of RAM-resident code (core 1 code must not run from flash, `check_ram_placement.py` B2) plus a handshake. No-RAM alternative: sliced `BgJob` on core 0 as above. Only worth it if stage 0 shows iOS gives up during the delay.

**PSRAM later.** No PSRAM code exists, but two things keep the door open. (1) The ring's base, capacity and depth are run-time values set when the lease is taken (`ApRecv.u`, `u_cap`, the default latency from `u_cap`), so a ring in PSRAM is a different base and size at that point; the arena static asserts stay. (2) Everything touched per sample or per unit (the `ApPlay` stage, decoder state, packet copy, index and counters) is in ordinary RAM, separate from the bulk ring storage, so only the ring would move. Neither costs CPU or RAM today.

## 7. Integration notes

- **Source glue (stage 7).** Plan Phase 6 items 1, 2 and 4: enum rework with `INPUT_SOURCE_AIRPLAY` 8, arena owner `INPUT_ARENA_WIRELESS`, switch branches, `perform_rate_change(44100, ...)`, completion through the source's own prefill handshake and never a shortcut past `complete_pipeline_reset()` (hard constraint), the 0.67 and 1 ms latency options barred, producer poll in `pipeline_service_producer()`, flash bracket branch (leave the radio running, poll not run during the blackout, complete through the prefill handshake). Name table per decision D3.
- **As built (2026-12-15).** Source glue, latency bar and prefill handshake as planned; the producer copies from the playout's stage in `airplay_deliver()`. Clock tracking is the Bluetooth PI law on the 1 s mean timing error against the stage 5 arrival floor, not the envelope fit below. `_raop._tcp` is advertised only while AirPlay is the input, as planned here. Volume as below.
- **Clock tracking.** The estimator fits the lower envelope of (arrival time minus RTP time) over an 8 to 16 s window. Stalls only make arrivals late, never early, so the envelope ignores them. Its slope feeds `input_servo_apply(actual_freq, -1)`, seeded with `input_servo_seed()` at the first lock.
- **mDNS.** A second service, `_raop._tcp`, instance `<12 hex MAC>@<device name>`, port 5000, advertised only while AirPlay is the selected input and Wi-Fi is joined, with a goodbye on deselect. The host A record is served while either service is on. TXT: `txtvers=1 ch=2 cn=0,1 et=0,1 md=0 pw=false sr=44100 ss=16 sv=false tp=UDP vn=65537 vs=105.1 da=true sf=0x4 am=DSPi1,1`, about 125 B against the 128 B `MDNS_TXT_MAX`.
- **Volume.** `volume: -30.0 .. 0.0` dB, -144 is mute, to `update_user_volume()` (stage 8).
- **TCP use by RTSP.** One connection on port 5000, MSS 536, window up to 1,072 B. Bodies above the parser's need (artwork, DMAP metadata) are discarded as they stream, by `Content-Length`. OPTIONS arrives every 2 s [M], so a 60 s idle timeout is ample.

## 8. Risks and open questions

1. **iOS tolerance of slow RSA** (stage 0). If iOS gives up before 2 to 4 s, RP2040 AirPlay needs P4 or is dropped.
2. **Arrival at the board.** The stall figures are from the Mac's Wi-Fi. The Pico W's radio, power save off, may be better or worse (stage 5 measures it).
3. **Radio buffering across the 45 ms blackout.** About 6 frames (8 KB) must wait in the radio. Unmeasured. Audio is not carried across a flash write (stage 7), so this is only about packets lost to the radio, which the resync after the write absorbs.
4. **ALAC test vectors.** macOS `afconvert` writes ALAC with 4,096-frame packets, not RAOP's 352. Vectors come from captured iPhone packets, decrypted on the Mac with the bench key and decoded by a host build of the same decoder checked against `afconvert` on re-wrapped CAF files [E, to confirm].
5. **Artwork and metadata.** Advertising `md=0` should stop the 75 to 180 KB JPEG bodies (stage 0 confirms).
6. **AirPlay 1 lifetime.** Apple broke it twice in 18 months [S, research].
7. **RP2040 core 0 headroom.** 10 to 19 % for AirPlay on top of the heaviest DSP preset is unmeasured (decision D11's 15 % headroom rule).

## 9. Decisions for the user

**Decision, 2026-12-22: AirPlay and VBAN in the default builds.** The owner: "all bt/wifi should be included in builds by default." `DSPI_AIRPLAY` defaults ON for RP2350 radio builds, which brings VBAN with it. RP2040 stays OFF, because neither input fits its memory. This replaces the shelving of 2026-12-15 below.

**Decision, 2026-12-15: AirPlay shelved on boards without PSRAM.** The owner, after the iPhone run: "AirPlay isn't going to work. Get the RAM that we just spent back and keep AirPlay build flags off by default. We are going to restrict that to configurations with PSRAM." `DSPI_AIRPLAY` now defaults OFF. No shipping image carries AirPlay code or RAM; the code stays in the tree and builds with `-DDSPI_AIRPLAY=ON` for PSRAM work.

Why. An iPhone's arrival gaps reach past any depth the SRAM can afford, the job's steps run long on real music, and the receiver costs 9.7 % of core 0 on a tone (Bluetooth SBC 3.1 %, AAC 4.44 %).

The option A experiment (A3 below, same day). The owner first said "Take 10KB." and then "do A": the playout moved to its own `.bss` block (8,768 B), the ring became the arena less the lease (28,584 B), and the default latency came from the worst record (143 ms, 19 records of 1,432 B). That RAM is spent only in an AirPlay-on build, never in a default image. Option C (the lease moved too, 166 ms, +12,952 B) was the next step.

iPhone on the option A image (83 s of music). Locked, trim -10 ppm, 0 dry pulls, 0 overflows, largest packet 1,294 B. 45 of 10,373 packets missed in 8 underruns (longest 96 ms), longest arrival gap 220 ms, 9 resyncs. Worst decode unit 146 µs and 22,481 of 260,025 steps past 100 µs (8.6 %), against 56 µs and 0.6 % on the Mac tone. Hypothetical misses: 100 ms 46 packets in 4 events, 150 ms 20 in 3, 200 ms 4 in 1, 250 ms 1 in 1.

Open when AirPlay returns. The 100 µs step gate; AES and the other job units run from flash; the Wi-Fi scan that once missed channel 12 and the radio refusing country IE (XX in use); how the selected input should meet a live Bluetooth stream (a playing phone refuses AirPlay's ANNOUNCE with 453).

**Decisions, 2026-12-16: scans paused during Wi-Fi streams, and the 150 ms ring.** After the iPhone runs of `bench_results/airplay_ampdu_2026-12-16/` (with classic scans on, 14.8 arrival gaps of 50 to 100 ms a minute on a 2.56 s rhythm; with the sink off, 0.21 a minute), the owner decided: "Scans should absolutely be paused during WiFi streams (AirPlay and VBAN)." and "You can keep the extra RAM required for the 150 milliseconds of buffer." The second reverses the 2026-12-15 instruction to get that RAM back for AirPlay-on builds. It does not change the default: `DSPI_AIRPLAY` stays OFF.

What was built (current_architecture.md "AirPlay and Bluetooth side by side" and "AirPlay as an input (stage 7)"). Classic page and inquiry scans are written 0 while an AirPlay stream plays and for 5 s after it stops, unless AirPlay is deselected first. The rule is in `radio/wl_share.h`, built only when a Wi-Fi stream source is (`WL_SHARE_WIFI_STREAMS`, today `DSPI_RADIO_AIRPLAY`), so default images are byte-identical. A connected phone stays connected, BLE control is untouched and no reconnect round starts when the scans come back. VBAN is not an input yet; it joins with one term. The 150 ms ring needed no RAM: the worst record is 1,428 B (a 1,416 B escape packet, which the decoder's single CPE bounds, plus the 12 B header), not 1,432 B, so the 28,584 B ring holds 20 worst records, 151 ms. The default latency is now 150 ms, and a set latency is still clamped to what the ring holds. On the bench (Mac sender in iPhone mode, `bt_cfg` 0x0F, `bench_results/bt_scan_pause_2026-12-16/`) the 50 to 100 ms arrival gaps fell from 15.89 to 0.42 a minute against the same image without the pause, and their 2.56 s rhythm went (147.7x to 1.6x the band median). An iPhone and a phone Bluetooth link still owe a check by hand.

**Decision, 2026-12-17: no classic link during a Wi-Fi stream.** On the bench unit an iPhone playing AirPlay while holding an idle Bluetooth link (ACL up, AVDTP OPEN, AVRCP open, no media) gave 121 arrival gaps of 50 to 100 ms, 9 over 100 ms (402 ms worst) and 6 underruns in about 7 minutes with scans already held; with Bluetooth off on the phone, none over 50 ms in the next 5 minutes. So under the same hold the board now disconnects an idle classic link (HCI Disconnect, reason 0x13, the bond kept), level-triggered on each full poll, and a reconnect round stops and cannot start. A playing A2DP stream is never dropped (AirPlay is refused with 453 while it plays). When the hold ends nothing pages: the phone comes back by itself or when the user picks the DSPi. BLE is untouched. Built only with `WL_SHARE_WIFI_STREAMS`; default images byte-identical. Details: current_architecture.md "Classic link dropped during a Wi-Fi stream". Owes a run on the bench unit with the phone's Bluetooth on.

**Decision, 2026-12-17: no BLE control during a Wi-Fi stream.** The owner: AirPlay users control the unit over Wi-Fi and Bluetooth audio users over BLE, so the rule is now no Bluetooth radio activity of any kind while a Wi-Fi stream plays. Under the same hold, BLE advertising is written off (the configured state untouched, so it returns as it was), a connected central gets HCI Disconnect 0x13 with the classic drop's retry rule, and a central connecting in a race is refused. The BLE control holder goes with the link, so a Wi-Fi client can take control at once. Exception: with Wi-Fi control off in `RADIO.CTRL_CONFIG`, BLE is left alone, since the premise that the user has Wi-Fi control does not hold and BLE would be the only wireless control. USB, UART and I2C are untouched. Built only with `WL_SHARE_WIFI_STREAMS`; default images byte-identical; AirPlay RP2350 image `.text` +408 B, no RAM. Details: current_architecture.md "BLE control stopped during a Wi-Fi stream". Owes a run on hardware with a BLE client connected.

**Decision, 2026-12-17: `codec_dec` lent to the ring (owner approved).** While AirPlay is the input, nothing else can use the 18,976 B AC-3, DTS and AAC decoder block, so the jitter ring runs on into it: 28,608 B of arena plus 18,976 B is 47,584 B, which holds 33 worst records (32 packets, 255 ms). The default latency is 250 ms (it was 150), at zero static RAM. On the bench unit's iPhone session before the change the hypothetical depths missed 5 packets at 150 ms and none at 200 ms. The ring is two spans with the same end rules at the seam (a header never crosses, a payload may), so every byte of the block is ring. Moving `ApPlay` and `ApLease` into the block instead would free the 8,768 B `s_play` `.bss` but leave about 38.8 KB of ring (about 200 ms), and a refused loan would then leave AirPlay with no playout at all. The loan is claimed at select and released at deselect; if the AAC bench holds the block, AirPlay falls back to the arena-only ring (151 ms). Details and the ownership argument: current_architecture.md "AirPlay ring loan". Owes an iPhone run on hardware.

**Decision, 2026-12-16: AES in RAM for the job speed-up.** The owner: "allow the 2 KB for AES in RAM". The CBC loop and its two tables (1,896 B of `.data`) are RAM-resident in AirPlay-on images only, and `check_ram_placement.py` budgets them as `AIRPLAY_DATA_EXTRA`. With the bit-exact predictor, AES and Rice rewrites and longer steps (150 µs slice, 250 µs cap), the job fell from 18.6 % to 10.2 % of core 0 on 5 minutes of synthetic music from the Mac sender, and from 13.4 % to 7.4 % on the tone, with no missed packet, dry pull or resync (measured; `bench_results/airplay_opt_2026-12-16/`, current_architecture.md "AirPlay job speed-up"). An iPhone rerun is owed. The other shelving reasons stand.

**Decision, 2026-12-16: the order-4 predictor in assembly, in RAM.** The owner: "Approved, build the assembly predictor in RAM and test the core utilization", about 0.6 KB of `.data` for order 4 only (order 8 and the Rice decoder stay in flash). `radio/alac_dec_m33.S` is a 406 B Cortex-M33 kernel, bit-exact with the C `pred4()` under QEMU (`tools/alac_test/m33_check.sh`) and RAM-resident in RP2350 AirPlay images only. It adds `.data` +408 B, budgeted in `AIRPLAY_DATA_EXTRA`. Measured on 5 minutes of the same synthetic music from the Mac sender in one session (`bench_results/airplay_asm_pred_2026-12-16/`): the job took 10.19 % of core 0 with the C in flash, 10.12 % with the C in RAM and 9.78 % with the assembly in RAM. The predictor took 3.05 %, 3.02 % and 2.65 %. The assembly in flash, measured for attribution only, took 10.18 %. The tone fell from 7.40 % to 7.25 %. No missed packet, underrun, dry pull or resync occurred in the measured windows. Default images are byte-identical. An iPhone rerun is still owed.

| # | Decision | Recommendation |
|---|---|---|
| A1 | **Whether the AirPort Express key may be committed to the repo or shipped in firmware.** It is not in the repo. | Keep it out of the repo. Builds take it from a path given at configure time (below). Shipping it in release firmware is a legal question for the product owner |
| A2 | P1, RP2040 30 KB ring extension | Take it if RP2040 AirPlay is to be usable on music. Otherwise RP2040 AirPlay is a demo |
| A3 | P2, RP2350 9 KB extension | Taken 2026-12-15 as option A (playout in its own 8,768 B block, 143 ms), then shelved with AirPlay the same day: see the decision above |
| A4 | P3, RAM-resident loops | AES (1,896 B) and the order-4 ALAC predictor in assembly (408 B) taken 2026-12-16, see above |
| A5 | P4, RSA on core 1 | Only if stage 0 says so |
| A6 | Receive path option B (borrowed arena buffer) | Yes |
| A7 | Stage 0 iPhone runs | Needed before stage 3 starts |

**How the build takes the key.** `-DDSPI_AIRPLAY_KEY=/path/to/key.pem` at configure time. A stdlib-only script (`tools/airplay_key/gen_key_header.py`) parses the PEM (PKCS#1 or PKCS#8), checks p x q = n and the CRT parameters, and writes `airplay_key.h` into the build directory with n, p, q, dp, dq, qinv and the precomputed Montgomery constants (about 1.2 KB of flash). With no path given, `DSPI_RADIO_AIRPLAY` is off, no AirPlay code is compiled and `_raop._tcp` is never advertised. The build directories are untracked but not ignored, so `.gitignore` should gain `build-*/` (or the header pattern) before any commit. The key file and the header must never be committed.
