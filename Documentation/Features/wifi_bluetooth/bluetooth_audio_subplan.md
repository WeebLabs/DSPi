# Bluetooth Audio (A2DP Sink): Sub-plan

*Written 2026-12-04 on branch `bluetooth-audio` (HEAD 4c9d46c). Brings the Bluetooth phases of `implementation_plan.md` (6, 7, 8, 9, 12, 13) forward, ahead of the remaining AirPlay stages. Where this file and `implementation_plan.md` disagree, this file wins for Bluetooth. Protocol facts come from `research_bluetooth.md`, codec facts from `research_codecs_airplay.md`.*

Tags: **[M]** measured, **[S]** from a named source or the code, **[E]** estimate.

## 1. Conclusions in plain terms

- **Order.** SBC first and playing end to end, then AVRCP absolute volume, then BLE control, then the other codecs (aptX and aptX HD on both platforms if the RP2040 measures fast enough, AAC and LDAC on RP2350 only). Wi-Fi code stays in the tree. AirPlay is switched off while Bluetooth is tested, and the two never hold working memory at the same time.
- **No new permanent RAM worth the name.** Everything Bluetooth needs beyond the controller bring-up lives in a lease on the tail of the input capture arena, the same region and the same take-and-give-back rules as AirPlay (`airplay.c`). Permanent additions are a ring cursor, a pointer and a few flags, about 40 B of the 160 B (RP2040) and 200 B (RP2350) left in the wireless budget [E]. No RAM-resident code, no `.data` growth, no budget moves.
- **The 640 B packet buffer is not in the Bluetooth data path.** The controller hands ACL fragments of up to 1,021 B (8 buffers of 1,021 B [M, Phase 1]), so a ring record is up to 1,032 B. Once the lease exists, every ring record is read in chunks of at most 128 B per main-loop pass into a lease buffer, so no pass spends more than about 80 µs on the bus for Bluetooth and `radio_pkt` stays Wi-Fi's. Sends go the same way: queued in the lease, written in chunks, published by the ring's index write. Wi-Fi's large-frame path (F2) is unrelated and unchanged.
- **Pairing costs the host almost nothing.** BR/EDR Secure Simple Pairing runs all its cryptography (P-192 or P-256 ECDH, the confirm values, the link key) in the controller. The host answers four questions as NoInputNoOutput ("just works") and stores 26 B per phone. No legacy PIN pairing (decision B3).
- **Eight phones fit** in the bond table the radio record already reserves (8 x 26 B at offset 132, layout v1, frozen). Writing a new key is one radio sector write through the existing bracket (`prepare_flash_write_operation()`, `flash_program_staged()`, `complete_flash_write_operation_full()`), the same as a Wi-Fi settings commit: one fade and one synchronized restart of every output slot, so slot alignment is untouched. It happens once per pairing, never per connection (decision B2), and waits while a stream is playing.
- **Depth.** Stored as SBC (bitpool 53 is 41 KB/s [M, research]), the RP2040 holds about 200 ms once Bluetooth is the selected input and owns the whole 12,288 B arena, and the RP2350 about 700 ms [E, section 4]. Bluetooth senders retransmit at the baseband, so arrival gaps come from radio contention, not loss: 150 to 200 ms is the common sink target [E].
- **Clock.** No timestamp ties the phone to wall time. RTP timestamps count the phone's samples, so the sender's rate is the slope of the lower envelope of (arrival time minus RTP time), exactly AirPlay's floor estimator, backed by the ring fill. It feeds `input_servo_apply()` and trims the system PLL like every other input.
- **CPU.** SBC decode costs 23.7 % of one RP2040 core at 44.1 kHz (689 µs a frame, bitpool 53) [M, stage 1 bench], far above the 4 to 7 % estimate. Playout on RP2040 therefore needs either the decode moved to Core 1 time or a faster synthesis filter before stage 5. RP2350 about 1 % [E]. Receive and bus about 2 to 3 % [E].
- **Decisions for the user** are in section 9.

## 2. Build stages

Each stage ends in host tests (ASan and UBSan) and both platforms building warning-free, plain builds byte-identical.

| # | Stage | Host test | Pico W check | Phone |
|---|---|---|---|---|
| 1 | SBC decoder, fixed point, all modes | Reference encoder and float decoder written for the test, ffmpeg's encoder and decoder as an independent cross-check | `DIAG.SBC_BENCH`: µs per frame at 44.1 kHz joint stereo, 8 subbands, 16 blocks, bitpool 53 | no |
| 2 | HCI host: lease, chunked ring I/O, name, class, EIR, scan, accept, SSP, link keys, key size check | Scripted HCI traces: init, first pairing, bonded reconnect, wrong key, disconnect, lease loss | Discoverable (Mac sees the name), poll peaks, loopback zero residual with scanning on | pairing |
| 3 | L2CAP (signalling, basic mode, reassembly) and SDP server | Android-style and iOS-style searches, continuation, configuration in both orders | none alone | SDP answered |
| 4 | AVDTP and A2DP sink, counting only | Discover to start, suspend, reconfigure, abort at each state, link loss, media fragments | Media packets, sizes, gaps, hypothetical depths, one decode a second | streaming |
| 5 | Playout ring, wireless input source, rate change, clock tracking | Estimator against simulated clocks (+-200 ppm) and stalls | Phone to loopback capture, alignment after switches, 44.1 and 48 kHz | yes |
| 6 | Delay report, reconnect initiator (page the last phone), second-phone policy | Collisions, link loss | Reboot with Bluetooth selected reconnects without a tap | yes |
| 7 | AVRCP absolute volume (AVCTP, TG and CT records, ServiceDatabaseState bump) | Every exchange byte for byte | Phone volume moves DSPi user volume and back | yes |
| 8 | BLE control transport | GATT discovery, MTU, writes | Console round trips during SBC | yes |
| 9 | aptX, aptX HD; then AAC and LDAC on RP2350 | Per codec | Per codec, RP2040 go or no-go by measured cycles | Android |

Stages 1 to 4 are this run's scope. Stage 5 touches shared code and the alignment rule, so it waits until everything feeding it is proven on a phone.

## 3. Transport, HCI and pairing

**Ring I/O.** `bt_ring.c` gains a resumable receive (header read, then body chunks, then the out-index write and doorbell) and a resumable send (chunks, then the in-index write and doorbell). The receive cursor (next record index, length, bytes done) is permanent, so a lease that ends mid-record lets `bt_ctl.c` skip the rest. The send needs no permanent state: an unpublished partial write is invisible to the controller. Without a lease the Phase 1 path is unchanged (events of at most 640 B read whole into `radio_pkt`).

**Flow control.** Host to controller: command credits from Command Complete and Status, ACL credits from Read_Buffer_Size capped at 3 (Pico SDK practice [S]), returned by Number Of Completed Packets. Controller to host: no host flow control at first. The 4 KB ring is natural backpressure: a full ring stops the controller, which holds data over the air (decision B5).

**Configuration** (run by the host when it takes the lease): Set_Event_Mask, Write_Simple_Pairing_Mode 1, Write_Default_Link_Policy_Settings 0x0005 (role switch, sniff), Write_Class_Of_Device 0x240428 (audio and rendering service, hi-fi audio device), Write_Local_Name (the DSPi device name), Write_Extended_Inquiry_Response (name and the Audio Sink UUID), Write_Page_Scan_Type interlaced, Write_Scan_Enable (0x02 connectable, 0x03 discoverable, from `RADIO.BT_CONFIG`). When the lease ends the controller is reset through the Phase 1 init script (HCI_Reset drops every link and ends with scan off), so nothing permanent has to remember connections.

**Pairing as responder.** Connection Request: accept, stay peripheral. Link Key Request: reply from the bond table (read straight from flash) or negative. IO Capability Request: NoInputNoOutput, no OOB, authentication requirement 0x04 (general bonding, no MITM). User Confirmation Request: accept. Link Key Notification: key into a 26 B pending bond in the lease, flash write queued. Encryption Change: Read_Encryption_Key_Size, disconnect below 7 B. PIN Code Request: negative reply. One phone at a time; a second Connection Request is rejected with 0x0D (limited resources) (decision B10).

**Secrets.** Link keys are never readable over any transport, never in the bench HCI capture (`bt_snoop` blanks the key in Link Key Notification and Link_Key_Request_Reply), never printed by tools.

## 4. L2CAP, SDP, AVDTP, media and buffering

**L2CAP.** Signalling on CID 1: connection (PSM 1 SDP, 0x19 AVDTP; everything else refused with 0x0002), configuration in either order (MTU stored, flush timeout and QoS accepted, any mode but basic countered with basic, unknown non-hint options answered 0x0003), disconnection, echo, information (extended features 0, fixed channels: signalling only), command reject. Five channel slots. One reassembly buffer of 1,024 B is enough because L2CAP PDUs on one link never interleave. MTUs we declare: 256 (SDP and AVDTP signalling), 1,005 (media, fills one 3-DH5 packet).

**SDP.** Constant records in flash: SDP server with ServiceDatabaseState, A2DP sink (AVDTP 1.3, A2DP 1.3, speaker), Device ID 1.3. AVRCP's two records wait for stage 7 (an advertised profile that refuses connections would sit in iOS's SDP cache), with a ServiceDatabaseState bump then. Answers are computed per request: UUID match, attribute filter, continuation as a 2-byte offset. No state between requests.

**AVDTP.** One SBC endpoint (SEID 1, sink), capability `07 06 00 00 FF FF 02 35` as built (all four rates, since the decoder handles them) [S]: 44.1 and 48 kHz (16 and 32 kHz offered too since the decoder handles them), every channel mode, block count, subband count and allocation, bitpool 2 to 53 (decision B7). Signals: DISCOVER, GET_CAPABILITIES, GET_ALL_CAPABILITIES, SET_CONFIGURATION, GET_CONFIGURATION, RECONFIGURE, OPEN, START, SUSPEND, CLOSE, ABORT; SECURITY_CONTROL and DELAYREPORT rejected 0x19; unknown signals general reject. Delay reporting is not offered until stage 6, because offering it obliges the sink to report.

**Media.** RTP (CSRC, extension and padding honoured), then the SBC header byte (fragmented flag, frame count), then whole frames. Stage 4 counts packets, bytes, frames, sequence gaps, the largest packet and an arrival-gap histogram, and judges each packet against hypothetical depths of 40 to 300 ms from (arrival minus RTP time) against its running floor, AirPlay stage 5's method. Once a second it decodes one frame and checks it.

**Depth plan** (stage 5). Lease-resident fixed use once media streams straight into the ring: state 0.8 KB, record buffer for non-media 0.3 KB, send queue 0.5 KB, SBC history 1.3 KB, one decoded frame 1 KB, about 3.9 KB [E]. Ring: RP2040 12,288 - 3,900 = 8.4 KB = 205 ms at 41 KB/s; RP2350 28.9 KB = 700 ms. Target fill 150 ms on both, the RP2350 keeping the rest as headroom. While another input is selected (lease only, 8 KB on RP2040) nothing is played, so no ring is needed.

**Clock and rate.** 44.1 or 48 kHz from SET_CONFIGURATION goes to `perform_rate_change()` at stream start. The floor estimator's slope seeds and feeds `input_servo_apply(actual_freq, -1)`; the ring fill is the slow correction. A stall only makes arrivals late, never early, so it does not bend the floor.

**The source and alignment** (stage 5, shared code, same rules as AirPlay stage 7). `INPUT_SOURCE_BLUETOOTH` 7 and arena owner `INPUT_ARENA_WIRELESS`; the switch completes through the source's own prefill handshake, never a shortcut past `complete_pipeline_reset()`. Underruns play silence with 2 ms fades at their own due time and never reset the pipeline, so slots stay aligned. The 0.67 and 1 ms latency options are barred.

## 5. CPU

| Work | RP2040 | RP2350 |
|---|---|---|
| SBC decode, 44.1 kHz joint stereo 8 x 16, bitpool 53 | 687 to 689 µs a frame on average (636 to 1,076), worst block 214 µs, 344.5 frames/s: 23.7 % of one core at 307.2 MHz [M] | 25 to 40 µs, about 1 % [E] |
| Ring reads: 41 KB/s over 64 B F1 transactions, CPU waits on each | about 2 to 3 % [E] (35 µs per 64 B) | about 1 % [E] |
| HCI, L2CAP, AVDTP, statistics per media packet (45 to 70 packets/s) | under 0.5 % [E] | under 0.2 % [E] |
| Pairing | none (controller) [S] | none |

Slicing: a ring chunk is at most two F1 transactions (about 75 µs). Decode runs one SBC block (8 samples per channel, about 10 to 15 µs on RP2040 [E]) per unit, inside the radio pass while it stays under the 100 µs pass target.

## 6. RAM plan

| Region | Use | Bytes |
|---|---|---|
| Permanent `.bss` | Link pointer and `rehci` in `BtCtl`, `bt_audio.c` statics, the queued Bluetooth setting, 16-bit `s_ops` | 20 [M] of 160 (RP2040) and 200 (RP2350); 140 and 180 left |
| Lease (stages 2 to 4) | Ring link with receive and send record buffers 2,128; `BtHost` 3,228 (HCI engine, command queue 192, ACL queue 1,200, reassembly 1,024, SDP 512, AVDTP, statistics); SBC decoder 1,336; proof frame 524; pending bond | 7,252 [M] of 8,192 (RP2040) and 24,576 (RP2350) |
| Flash | Stages 1 to 4 | 19,320 B on RP2040, 17,544 B on RP2350 [M] |
| `.data` | nothing | 0 |

No RAM proposal is needed for stages 1 to 5.

## 7. What is reused from the AirPlay work

The arena lease and its synchronous end in `input_arena_claim()` (`airplay_arena_claim()`), the lease offsets and their static assertions; the arrival-gap histogram, the lateness floor (falls to any earlier arrival, rises at most 200 ppm) and the hypothetical-depth table of `ap_recv.c`; the jitter-ring record and due-time consumer design for stage 5; the radio record's append-only fields and deferred writes in `wireless.c`; the status and stream command shapes and `radio_status.py`. Not reused: the large-frame buffer (Bluetooth does not use F2), TCP, crypto.

## 8. Risks

1. **Shared-bus corruption under load** reported by the Pico SDK (research_bus.md 6.3). Chunked I/O keeps each burst short; the ring fault counter shows it.
2. **Wi-Fi coexistence.** One antenna; the chip's own arbitration decides airtime. A busy Wi-Fi link may make A2DP arrivals burstier. Stage 4 measures gaps with Wi-Fi idle and busy.
3. **Interop.** iOS SDP caching, Android's L2CAP information requests and AVDTP 1.3 checks, the Raspberry Pi OUI in Android's interop table (research_bluetooth.md 8).
4. **Bond loss strands iPhones.** A lease lost between Link Key Notification and the flash write loses the key. The write is queued at once to keep that window short.
5. **Qualification.** A from-scratch host needs SIG test evidence for every layer (research_bluetooth.md 10.3).
6. **Flash write during a stream** fades the output once. Deferred while streaming, so a pairing in mid-stream is written at the next pause.

## 9. Decisions for the user

| # | Decision | Recommendation |
|---|---|---|
| B1 | Bluetooth and AirPlay share one lease: only one holds it; the one switched on first wins, the other reports "no arena" | Yes, until Bluetooth becomes a selectable input (stage 5). **Superseded 2026-12-13:** the host left the arena on 2026-12-08, so nothing overlaps while both are idle. Both now run side by side; only a stream excludes the other (AirPlay answers RTSP 453 while A2DP streams, AVDTP Start is refused with BAD_STATE while AirPlay plays). See "AirPlay and Bluetooth side by side" in `current_architecture.md` |
| B2 | When the bond's "last used" stamp is written | Only when a key changes (pairing). A stamp per connection would cost a flash write and a fade per connection |
| B3 | Legacy PIN pairing for pre-2009 devices | No. Negative reply |
| B4 | Secure Connections host support (P-256, AES-CCM) | Off at first; switch on after an iPhone and an Android pair with it |
| B5 | Controller-to-host flow control | Off; the ring is the backpressure. Fallback: 3 x 1,021 B declared with Host_Buffer_Size |
| B6 | Device ID vendor: the firmware's USB VID 0x2E8B with source USB-IF | Confirm that the product owner may use it, or supply a SIG company ID |
| B7 | SBC maximum bitpool | 53 (Apple's figure). 250 lets some Android builds send higher-rate SBC at no decoder cost |
| B8 | Discoverable whenever Bluetooth is on, or only in a pairing window | Whenever on, for bring-up; a 120 s window (`RADIO.BT_PAIR`) before release |
| B9 | Class of Device | 0x240428 hi-fi audio device (not headset, which offers calls) |
| B10 | A second phone while one is connected | Reject (0x0D) until stage 6 |

## 10. Results of stages 1 to 4

*Added 2026-12-04.*

- **Landed:** SBC decoder (stage 1), HCI host (2), L2CAP and SDP (3), AVDTP counting sink (4), `RADIO.BT_CONFIG` 0x55, `RADIO.BT_AUDIO_STATUS` 0x54, bench `DIAG.RADIO_SBC_BENCH` 0x7C.
- **MTUs** 672 B on SDP and 1,000 B on media [S]. ACL credits capped at 3 [S].
- **Factory reset** keeps `bt_cfg` and bonds since 2026-12-10 (until then it set `bt_cfg` 0) [S].
- **SBC accuracy:** within 97.4 dB of a float decoder over 736 configs, at most 1 LSB16; about 80 dB against ffmpeg's s16 decoder [M, host].
- **On the board:** host READY with scan 3 written, 9 commands, none failed; steady poll peak 158 µs (93 µs before); 45 s USB loopback with zero residual [M].
- **Open:** during `radio_status.py --restart 3 --bt` the board stopped answering vendor requests on EP0. Not yet explained; it must be found before stage 5. Pairing and streaming from a phone are not yet measured.

## 11. Fixes before stage 5

*Added 2026-12-04.*

- **Lateness statistics:** media time now counts SBC samples, not RTP time, and the arrival line follows the earliest arrival of the last two 1 s windows with slew limits (+200, -1,000 ppm). A start burst no longer drags the line down; the iPhone figure of 4,999 ms came from that. Host test `burst_then_steady` in `bt_host_test.c`: worst 102 ms against a 90 ms stall, the 150 and 300 ms rows never miss [M, host].
- **Step time:** the HCI link does one bus step per pass, and the decode proof runs only in a pass without bus traffic. Idle poll peak with the host READY: 156 µs [M]. The streaming peak (435 µs before) is not yet measured: it needs the phone.
- **SBC speed:** fast DCT matrixing, half-size history and a two-product Q17 window: 372 µs per frame against 762 µs on the same board (12.8 % of one RP2040 core), 101.3 dB against float [M]. The decoder shrank from 1,336 to 696 B, so the RP2040 lease is 6,632 B with 1,560 B spare [S].
- **EP0 wedge:** still open. The bench build counts SETUPs at the IRQ and EP0 STALLs (`DIAG.USB_EP0_STATE` 0xF07D, readable over UDP); one reproduction without a phone did not wedge [M].

## 12. Playback design: Bluetooth as an input source

*Added 2026-12-04, before the stage 5 code.*

**The source it mirrors: S/PDIF input.** Bluetooth is a non-USB source with its own sample clock that the board tracks by trimming the system PLL. S/PDIF input is the one existing source of that kind on both platforms (ADAT slave mode is RP2350 only, I2S slave mode adds a receiver restart Bluetooth does not need). So Bluetooth takes S/PDIF's place in every handshake: "locked" is "a stream is playing from a prefilled ring", "signal loss" is "the phone suspended, closed or dropped the link and the ring has drained". Lock runs S/PDIF's drain, prefill and synchronized start; loss runs S/PDIF's `prepare_pipeline_reset()`. Where S/PDIF suspends its receiver (flash, type switch, preset load) Bluetooth has no receiver to stop and relies on the same lock handshake to restart the outputs.

**Two things S/PDIF does not have.** Bluetooth audio arrives in bursts, so it cannot be pushed into the pipeline as it arrives. It is pulled, like the signal generator's pump: a delivery tops slot 0's ring up to its target from decoded PCM. The clock servo therefore steers on the Bluetooth ring's fill, not on the output ring's. And a short gap in arrivals (an underrun) plays faded silence through the normal delivery, so every slot keeps receiving the same blocks and nothing is reset.

| Site (`main.c` unless named) | S/PDIF does | Bluetooth does |
|---|---|---|
| `stop_foreign_input_receivers()` | stops RX when not kept | ends playout and releases the arena when not kept |
| Switch handler, leaving the source | `spdif_input_stop()`, `perform_rate_change()` to the next source's rate (defer for I2S, ADAT, S/PDIF) | same, with `bt_audio_deselect()` in place of the stop (trim back to nominal) |
| Switch handler, entering | `spdif_input_start()`, outputs stay muted until lock | `bt_audio_select()` (claims the arena), muted until a stream plays |
| Boot branch (`core0_init`) | start RX after `prepare_pipeline_reset()` | none: only the switch handler writes the source, and the radio starts later |
| Lock branch (`input_service_handshakes`) | locked, mute held, hold elapsed, seed ready: rate check, drain, seed VCXO, prefill | playing, same gates: rate check, drain, seed VCXO from the estimator, prefill |
| Prefill completion | slot 0 at target: `enable_outputs_in_sync()`, release DAC mute | same |
| Loss branch | RELOCKING: `prepare_pipeline_reset()` | not playing (suspend drained, close, link loss): `prepare_pipeline_reset()` |
| Delivery (`pipeline_service_producer`) | `spdif_input_poll()` pushes what arrived | `bt_audio_deliver()` pulls up to the slot 0 target |
| Servo (`input_service_servos`) | `input_servo_apply(rate, slot 0)` while unmuted | `input_servo_apply(rate from ring fill, no output slot)` while unmuted |
| `perform_rate_change()` skip of `complete_pipeline_reset()` | while `spdif_prefilling` | while `bt_prefilling` too |
| Deferred rate change handler | `defer` false | `defer` false (S/PDIF's value) |
| `complete_pipeline_reset()` Phase 4 | mute release deferred to the lock handshake | same (added to the guard) |
| `pipeline_producer_is_streaming()` | locked | playing |
| `prepare_flash_write_operation()` | RX suspended for the blackout | nothing to suspend (radio is quiesced by the flash primitives) |
| `complete_flash_write_operation_full()` | no reset, lock handshake restarts | same |
| Preset load, bulk apply, no output change | no reset, lock handshake restarts | same |
| Factory reset, type switch, pin change | `complete_pipeline_reset()`, RX restarted, relock | `complete_pipeline_reset()`, then the lock handshake (still playing) |
| Pin hot-swap, I2S and ADAT restarts, clock-mode flips | S/PDIF or source-specific | not applicable |
| `decode_floor_service()` | S/PDIF only | not applicable |
| `apply_mck_policy()`, LG Sound Sync, IEC 61937 service | I2S / S/PDIF only | not applicable |
| `siggen_pump()` (`audio_pipeline.c`) | refuses while locked | refuses while playing |
| `active_input_channel_count()` | 2 (or 6 decoded) | 2 |
| Default channel names (`usb_audio.c`) | "SPDIF L/R" | "BT L/R" |
| `output_latency.c` stream-only options | allowed | barred (pulled, like USB) |
| `usb_audio.c` host volume, mute, feedback, ring gates | "not USB" | "not USB" (unchanged) |
| `vc_page_input.c` `INPUT.SOURCE` SET | valid, selectable | valid and selectable in radio builds while `RADIO.BT_CONFIG` is on |
| `INPUT.STATUS` | measured S/PDIF rate, trim | rate 0 (field means S/PDIF), trim |
| `vc_core.c` source address check, source names | 0..6 | 0..7 in radio builds (name slot 7 already exists) |
| Pin layer (`vc_pins.c`), Control Surfaces source noun | pins per block | no pins; the CS noun keeps 0..6 (Bluetooth not selectable from a control) |
| `RADIO.BT_CONFIG` off | n/a | refused while Bluetooth is the source or queued (as an input block switch) |

**Memory.** The Bluetooth host's lease moves to the tail of the arena. While Bluetooth is the selected input it owns the arena (`INPUT_ARENA_WIRELESS`), so the span below the lease holds the playout state, decoder, PCM staging and the frame ring. The 8,192 B limit existed only so the lease could live beside the RP2040 I2S ring and the USB slots of a running input; once Bluetooth is selected no other receiver runs and `input_arena_claim()` panics on any other owner, so the whole arena is usable. Another source's switch first deselects Bluetooth (`stop_foreign_input_receivers()`) and only then claims.

**Arrivals.** iPhones send about 400 ms of audio at stream start. The ring does not drop it: when the ring cannot take a whole record, the link stops reading the controller's ring (the controller holds data over the air, decision B5), for at most 200 ms at a time. The servo then slowly drains the phone's backlog toward its setpoint.

## 13. Results of stage 5

*Added 2026-12-04.*

**What landed.** Bluetooth is input source 7 in radio builds, wired at every site in the table of section 12. The playout (`radio/bt_play.c`) keeps whole SBC frames in the arena, decodes a block at a time into a 128-frame PCM16 stage and hands the pipeline exactly what it pulls. The clock follows the phone through the input servo and the system PLL. Detail and the per-event alignment table: "Bluetooth playout (stage 5)" in `current_architecture.md`.

**Where the build differs from section 12.**

- Start bursts and backlogs are not held back in the controller. The link keeps reading, and fill beyond the depth is cut at the next pull: fade out over 64 samples, drop the oldest frames down to the depth, fade back in. Holding data in the controller would have left the latency at whatever the phone's burst made it, and the slow drain would have needed the servo to run hundreds of ppm off for seconds.
- A boot branch exists after all. A stored source of 7 at boot runs `prepare_pipeline_reset()` and `bt_audio_select()`, so the lock handshake starts the outputs once a stream plays.
- The sink offers 44.1 and 48 kHz only. 16 and 32 kHz configurations are refused, since the output path has no such rates.
- Every gap (underrun, cut, stream start) resets the decoder's synthesis history. Without it the first frame after a gap spliced onto stale filter state, which the host tests caught as a step of up to 3,349 against a tone slope of 2,343.

**Depth.** 92 ms at 44.1 kHz and 82 ms at 48 kHz on RP2040 (46 frames of bitpool 53), 150 ms on RP2350 (215 frames).

**Measured** with the bench injector on the Pico W: clean 60 s captures at both rates, faded underruns at 250 ms stalls, decode and delivery 25 to 27 % of core 0, worst delivery about 0.7 ms. Not measured: a real phone, RP2350, the wire-capture rig.

## 14. Playout with a real iPhone

*Added 2026-12-04.*

**What the phone showed.** On the Pico W the iPhone stream dropped out about 57 times per 10 s. The main loop fell from about 28,600 passes/s (USB) to 3,600 to 4,200, decode and delivery took 27 % of core 0, the worst decode step was 159 µs and the worst delivery 687 µs. The clock estimator used no windows at all, so the trim stayed at 0. Over 1,276 packets the arrival gaps were 565 under 10 ms, 192 under 20, 328 under 50, 175 under 100 and 16 under 200, longest 123.5 ms. The phone sends 8-frame packets and opens the link every 10 to 80 ms, or 115 to 140 ms one time in ten, then sends every queued packet about 3 ms apart. Replaying that history against ideal playouts gives about 20 underruns per 10 s at 100 ms and 0.23 at 150 ms.

**Causes.**

- Decode ran inside the wireless poll, which forced a radio poll every pass while playing, and delivery decoded inline whenever the 128-sample stage ran dry. One delivery could hold several cold-flash blocks, hence 687 µs.
- The depth (ring less 40 ms, 92 ms) plus a trim to it on every start burst left an effective lateness tolerance of about 69 ms against a phone whose gaps reach 140 ms.
- The underrun fade discarded the queued samples without accounting for them, so the line moved with every underrun, and every underrun spoiled the estimator window it fell in. With 5 underruns a second no window ever survived.

**Fixes.**

- Decode runs ahead of delivery in `decode_ahead()`, in slices of up to 80 µs (one SBC block or one frame begin per step, each predicted from the last). Delivery is a copy. When the stage is short, delivery waits while slot 0 still holds a block and decodes inline only when the output would starve. The radio is polled at its normal cadence again.
- Whole skipped blocks after an underrun go through `sbc_dec_skip_block()` (bit allocation only, no synthesis).
- Depth comes from the ring and the packet size: top is the ring less 2 frames, capped at 150 ms plus a packet; depth is top less one packet; a trim only above top plus 2 frames. RP2040 plays at 104 ms with the phone's packets.
- `debt` is signed. The discarded queue becomes a credit, so an underrun never moves the line, and play resumes as soon as the debt is paid. Underruns no longer spoil estimator windows; only cuts, refills and overflows do.
- The bench injector gained the phone's pattern (`DIAG.BT_INJECT` modes 3 and 4) and the host test gained the same model.

**Results, phone-pattern injector, 30 s.** 14,300 to 14,600 passes/s (idle with Bluetooth selected 27,250), decode and delivery 25 %, 1.9 steps per slice, 4.6 % of slices over 100 µs, worst slice 207 µs (a single cold step), worst delivery 514 µs from 8 to 13 inline decodes per 30 s, about 13 underruns per 10 s, estimator 34 of 37 windows used. The SBC decode itself costs 389 µs per frame on this part with blocks up to 133 µs cold, so 100 µs slices cannot be guaranteed from flash.

**Host model, phone pattern, 600 s.** Old playout at 92 ms: 19 underruns per 10 s, 6.7 % silence, trim stuck at 0. New playout on the RP2040 ring (104 ms): 18 to 21 per 10 s, 2 to 3 % silence, trim within 1 ppm. New playout with a 150 ms ring: 0.

**Depth on RP2040.** 104 ms is not enough for an iPhone; about 150 ms is. Options, with the 5,712 B ring:

| Option | Frame | Depth at 44.1 kHz | Bit rate |
|---|---|---|---|
| Bitpool 53 (now) | 119 B | 104 ms | 328 kbps |
| Max bitpool 45 | 103 B | about 122 ms | 285 kbps |
| Max bitpool 41 | 95 B | about 133 ms | 262 kbps |
| Max bitpool 37 | 87 B | about 145 ms | 242 kbps |
| Max bitpool 35 | 83 B | about 154 ms | 229 kbps (A2DP middle quality) |

A fixed-stride ring without length headers and wrap waste gains about 2 frames; dropping the 224 B current-frame copy about 1.9 more; together about 116 ms at bitpool 53. 150 ms at bitpool 53 needs about 1.9 KB more arena (1.4 KB with both format changes), about 25 ms per extra KB. None of these is implemented.

**Coexistence.** The CYW43439 reads back `btc_mode` 1 (from its NVRAM) and Wi-Fi power save PM0. `DIAG.RADIO_PATH_PROF` can now read and write `btc_mode` (`radio_status.py --btc-mode N`). The effect on a phone's AAC stream was measured on 2026-12-11 (`bluetooth_aac_plan.md`, coexistence table): mode 4 restores the full bitrate with Wi-Fi joined. Since 2026-12-11 the firmware sets mode 4 while an A2DP stream plays and 1 otherwise (current_architecture.md "Bluetooth coexistence switch"). A bench `--btc-mode` write holds until the radio restarts.

**RAM-pinned callers.** The producer and deselect branches go through one flash helper, `bt_input_hook()`, so they share one veneer: `.data` -48 B on RP2040, -16 B on RP2350. `siggen_pump()` keeps its inline flag load because it runs every pass.

## 15. Faster SBC decode and its RAM set

*Added 2026-12-05.*

**What landed.** The decoder was rewritten for the M0+ (3 fractional bits, an 8-bit history split so each window tap stays in 32 bits, single-product dequantisation, a rounding `mul16()`), with Thumb-1 kernels for the two-channel window, the 8-point DCT and the unpack in `radio/sbc_dec_m0.S`, and a PCM16 output path the playout stores straight into its stage. A measured 2,784 B RAM set (`RADIO_SBC_RAM()`) holds the kernels, the frame begin and bit allocation and four small tables; radio builds get that much more `.data` budget. Decode slices are 60 µs. Detail, tables and the placement trade-off: "SBC decoder speed and RAM placement" in `current_architecture.md`.

**Results (Pico W).** Bench 208 to 210 µs per frame (369 before), 7.2 % of one core. Phone-pattern injector: decode and delivery 17 to 19 % of core 0 (25 % before), worst decode slice 97 to 108 µs with at most one slice over 100 µs per run, worst delivery 93 µs in steady running, no inline decode after stream start, worst radio poll 245 to 272 µs. Accuracy 97.4 dB against float, at most 1.0 LSB16.

**Still open.** The phone-pattern injector underruns about 16 times per 10 s on RP2040 before and after this work: the depth (section 14) is the limit, not the decoder. Not measured: a real phone with the new decoder, RP2350.

## 16. A bigger arena for 200 ms on RP2040

*Added 2026-12-05.*

**What landed.** RP2040 radio builds grow the input capture arena by one 4,096 B alignment step, 12,288 to 16,384 B, and `BT_PLAY_DEPTH_MS` rises from 150 to 200. The RP2040 ring becomes 9,808 B (80 frames), so the depth is 200 ms at 44.1 kHz and 186 ms at 48 kHz, where the ring is the limit. RP2350 keeps its arena and plays at 200 ms. The AirPlay jitter ring grows with it (8,176 B, default latency 63 ms). Plain builds are byte-identical. None of the buffer trims or ring-format changes in the RAM survey were made. Detail: "Input Capture Arena" and "Bluetooth playout" in `current_architecture.md`.

**Results (Pico W) [M].** `.bss` +4,096 B in every RP2040 radio build, `.data` unchanged, free RAM 80,268 B in `build-rp2040-radio`. Phone-pattern injector, 60 s per mode: 0 underruns in modes 3 and 4, against 94 and 115 (15.7 and 19.2 per 10 s) at 104 and 96 ms on the previous build. Not measured: a real phone at 200 ms.
