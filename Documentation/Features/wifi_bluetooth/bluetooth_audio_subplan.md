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
| B1 | Bluetooth and AirPlay share one lease: only one holds it; the one switched on first wins, the other reports "no arena" | Yes, until Bluetooth becomes a selectable input (stage 5) |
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
- **Factory reset** switches Bluetooth audio off (`bt_cfg` 0) and keeps bonds [S].
- **SBC accuracy:** within 97.4 dB of a float decoder over 736 configs, at most 1 LSB16; about 80 dB against ffmpeg's s16 decoder [M, host].
- **On the board:** host READY with scan 3 written, 9 commands, none failed; steady poll peak 158 µs (93 µs before); 45 s USB loopback with zero residual [M].
- **Open:** during `radio_status.py --restart 3 --bt` the board stopped answering vendor requests on EP0. Not yet explained; it must be found before stage 5. Pairing and streaming from a phone are not yet measured.
