# Wireless Audio Sources: one list, one arbiter, AirPlay auto switch

*Written 2026-12-16 on `release/v1.1.7` (HEAD 6be5edb). Tags: **[M]** measured, **[D]** derived, **[E]** estimate, **[S]** from the code.*

*Amended 2026-12-16: `RADIO.BT_CONFIG` and `RADIO.AIRPLAY_CONFIG` are retired and `RADIO.WL_SOURCES` is the only command for these settings (section 4, "The old commands").*

*Amended 2026-12-17: the Wi-Fi stream hold also drops an idle classic Bluetooth link (section 8, "Scan pause").*

*Amended 2026-12-17: the Wi-Fi stream hold also stops BLE control while Wi-Fi control is on (section 8, "BLE control").*

*Amended 2026-12-17: VBAN is built in RP2350 AirPlay images (sections 3, 4 and 10; current_architecture.md "VBAN as an input").*

## 1. What the user gets

Every wireless audio source (Bluetooth, AirPlay and VBAN) has the same two switches. **Enabled**: the source exists and can be picked as the input. **Auto switch**: the source is reachable while another input is selected, and a sender that starts a stream takes the input; when that stream ends the input goes back to where it was. Bluetooth keeps its own two extra switches (discoverable, connectable). The list is of sources, not codecs: SBC against AAC stays the phone's negotiation (`RADIO.BT_AAC_CONFIG`).

With AirPlay's auto switch on, an iPhone or Mac sees the DSPi in its AirPlay list whatever the input is. Picking it switches the DSPi to AirPlay (the outputs fade, the switch runs, the AirPlay session then connects and plays), and when the sender stops, the input goes back. With it off (the default, and what every unit has after the update) nothing changes: AirPlay is advertised only while it is the selected input.

## 2. What Bluetooth does today (the behaviour AirPlay now matches)

[S] `bt_audio.c` `auto_switch()`, `auto_return()`, `radio/bt_auto.h`, `audio_input.c`.

- **Reachable.** With auto switch set, Bluetooth is discoverable and connectable from any input, wired ones included. Without it, only while Bluetooth is the input.
- **Taking the input.** A new AVDTP stream start (the phone presses play) while another input is selected requests the switch through `input_source_request()`, the deferred switch every requester shares, whatever that input is doing: USB, S/PDIF, I2S or ADAT playing or idle. The wired input is simply switched away from (the main loop fades the outputs and runs the normal switch). A switch already pending (host, preset, bulk) wins and the start is ignored.
- **What it remembers.** The input it left, in RAM only (`s_ret`). A pause and resume keeps it. A hand choice of any input (host, control, IR, preset load with another input, factory reset, bulk apply naming another input) forgets it, as does turning auto switch or Bluetooth off.
- **Return.** When the phone's link is gone for good (not a pause, suspend or media channel close, and not while the DSPi itself is restarting or paging), the input goes back to the remembered one through the same deferred switch. If that input is no longer selectable, the input stays on Bluetooth.
- **Across a boot.** The remembered input is lost (RAM only). The unit boots to its boot preset's stored input. `wireless_boot_config()` applies `bt_cfg` before `preset_boot_load()`, so a stored Bluetooth input is selectable and taken; nothing is armed, so the input stays on Bluetooth until a hand choice (memory note "Boot input selectable order").
- **USB audio during the switch.** The host keeps sending USB audio; the DSPi stops listening to it. When the input returns to USB, the USB stream is heard again from where the host is now (nothing is buffered across).

AirPlay follows the same rules with one AirPlay-specific difference in the return (section 6).

## 3. Model and stored record

| Source | Index | Enabled (stored in) | Auto switch (stored in) | Extra | Built |
|---|---|---|---|---|---|
| Bluetooth | 0 | `bt_cfg` bit 1 | `bt_cfg` bit 8 | discoverable `bt_cfg` 2, connectable 4 | every radio image |
| AirPlay | 1 | `airplay` byte (0 or 1) | `wl_auto` bit 1 (new) | none | `DSPI_AIRPLAY` images, RP2350 input |
| VBAN | 2 | `vban` byte (0 or 1, offset 346) | `wl_auto` bit 2 | stream name `vban_name[16]` (offset 347) | `DSPI_AIRPLAY` images, RP2350 only |

**One stored truth.** The command reads and writes the same bytes the retired commands did. `bt_cfg` keeps its exact bits and is the Bluetooth row. `airplay` keeps 0 or 1 and is the AirPlay row's enable bit. AirPlay's auto switch lives in a new byte, `wl_auto`, taken from `reserved[]` of radio record layout v1 (the record stays 384 B, version 1, append only).

**Why a new byte and not bit 2 of `airplay`.** Older firmware reads `airplay` as nonzero = on, so auto switch stored without the enable would turn AirPlay on after a downgrade.

**Migration.** Records written by today's firmware have `wl_auto` = 0 (it was reserved and zero), so AirPlay auto switch is off after the update and Bluetooth's bits are untouched. `radio_store_defaults()` (fresh record, `WIFI_FORGET` scope 1) leaves it 0.

**Correction to the plan: factory reset.** The plan asked for "off on factory reset". Since 2026-12-10 a factory reset leaves the radio record alone (owner decision, "Wi-Fi join (Phase 2)" in current_architecture.md): `bt_cfg`, the AirPlay enable and the Wi-Fi network all survive it. `wl_auto` is in that record, so it is kept by a factory reset exactly like `bt_cfg`; only `WIFI_FORGET` scope 1 (every radio setting) sets it back to off. Clearing it alone on factory reset would make the one AirPlay bit behave unlike every other radio setting. Nothing changes for anyone until they turn it on, which was the point.

## 4. The command: `RADIO.WL_SOURCES` (0x49)

Radio builds (`DSPI_RADIO`), default images included. `VC_F_SET_USB_ONLY | VC_F_DEFERRED | VC_F_FLASH`, as the retired `BT_CONFIG` was.

**GET, 16 B.** Header: u8 row count (3), row size (4), flags (1 a radio settings write is queued), rows with a write of their own queued (bit n for row n; the AirPlay bit covers the enable and the auto switch). Then one 4-byte row per source, index 0 Bluetooth, 1 AirPlay, 2 VBAN:
- u8 settings in effect: the queued value while a write waits, else the stored one. Bits: 1 enabled, 2 discoverable, 4 connectable, 8 auto switch. For Bluetooth these are exactly the `bt_cfg` bits; AirPlay and VBAN use 1 and 8 only.
- u8 settings stored (as above, the record's value).
- u8 capabilities: 1 built in this image, 2 has auto switch, 4 has discoverable and connectable, 8 selectable as an input on this platform.
- u8 live: 1 the input now, 2 reachable or advertised now (VBAN: listening on UDP 6980), 4 a stream plays, 8 a return is armed (the auto switch moved the input here), 16 an AirPlay session or a VBAN auto switch waits for the input switch.

*Amended 2026-12-16:* the source picker takes which sources exist (valid mask: with no radio fitted, Bluetooth and AirPlay are absent) and which are selectable from `INPUT.SOURCES` (0x0313), bit 7 Bluetooth, bit 8 AirPlay and bit 9 VBAN (2026-12-17), not from these rows. An enable change from any client lands there as `NOTIFY_EVT_INPUT_SOURCES` (0x16), carrying both masks.

**SET, 2 B.** u8 source index, u8 settings bits. Bluetooth: any of 0x0F. AirPlay and VBAN: 1 and 8 only, else `VC_ERR_VALUE`. A source not built (AirPlay without `DSPI_AIRPLAY`, VBAN without it or on RP2040): `VC_ERR_UNSUPPORTED`. Index past 2: `VC_ERR_VALUE`. Turning a source's enable off while it is the input or the pending input: `VC_ERR_STATE`. The value is stored by the deferred settings write, then applied.

**The old commands (retired 2026-12-16).** This command was first added beside `RADIO.BT_CONFIG` (0x55) and `RADIO.AIRPLAY_CONFIG` (0x43), which were kept as two more views of the same bytes so the third-party ESP32 front panel, which checks their replies strictly, would keep working. The owner chose to replace them rather than carry two ways to write one setting, and not to keep the front panel's compatibility. Both are deleted from `radio.def` and answer `VC_ERR_UNKNOWN`, and the `RADIO` page went to revision 2. Nothing a host could do is lost:

| Retired | Use |
|---|---|
| `BT_CONFIG` GET stored byte, queued flag, queued value | Bluetooth row: stored (byte 1), header byte 3 bit 1, in effect (byte 0) |
| `BT_CONFIG` GET flag 2, a bond write queued | `RADIO.BT_AUDIO_STATUS` byte 0 flag 128 |
| `BT_CONFIG` SET u8 | SET `{0, bits}`, the same handler, refusals and flags |
| `AIRPLAY_CONFIG` GET stored enable ("receiver on" was the same stored byte), queued flag, queued value | AirPlay row: stored bit 1, header byte 3 bit 2, in effect bit 1; the live receiver is `RADIO.AIRPLAY_STATUS` flag 1 |
| `AIRPLAY_CONFIG` SET 0 or 1 (enable only) | SET `{1, bits}` with the auto switch bit as read from "in effect" |

The per-row queued byte (header byte 3, 0 before) was added so a host can still tell a write of one source's settings from any other radio settings write, which `BT_CONFIG` and `AIRPLAY_CONFIG` each reported for their own byte. The front panel nouns `BT_ENABLE` and `AIRPLAY_ENABLE` send the row SETs. DSPi Console must move to this command in the matching release; the follow-ups are in current_architecture.md, "Wireless audio sources and AirPlay auto switch".

**Versions.** The radio record is not part of a preset, the bulk parameters or the directory, so `SLOT_DATA_VERSION`, `WIRE_FORMAT_VERSION` and the directory version do not move. No notify event is added: an auto switch or a return changes the input, which already sends `NOTIFY_EVT_PARAM_CHANGED` for `input_config.input_source`, and the live byte above says why.

## 5. The arbiter

SDK-free in `radio/wl_share.h`, host-tested in `tools/radio_test/wl_share_test.c`.

**Started.** Bluetooth: AVDTP streaming (`bt_audio_streaming()`). AirPlay: a stream plays (`ap_recv_playing()`), or its auto switch has been requested for a session that has not ended or played yet (the claim). A manually selected AirPlay session that is still connecting is not started, as today.

| Event | Rule | Result |
|---|---|---|
| AVDTP Start | refused while AirPlay is started | Start Reject BAD_STATE (today's rule; the claim is new and only exists with AirPlay auto switch) |
| AirPlay ANNOUNCE, SETUP, RECORD | refused while A2DP streams | RTSP 453 (today) |
| AirPlay first request on a connection while not the input, auto switch on | `wl_share_ap_auto()` | TAKE, WAIT or REFUSE below |
| Bluetooth stream start, auto switch on | a switch pending wins (today) | switch or ignore |

`wl_share_ap_auto()` decides in this order.

| Condition | Result |
|---|---|
| AirPlay off, or its auto switch off | REFUSE |
| Bluetooth streams (a playing wireless stream is never pre-empted) | REFUSE |
| AirPlay already is the pending input (a host chose it) | WAIT |
| Another switch is pending (the pending choice wins, as for Bluetooth) | REFUSE |
| AirPlay not selectable | REFUSE |
| Otherwise | TAKE: request the switch, arm the return, set the claim |

**Arm and return.** `wl_share_auto_arm()` and `wl_share_auto_return()` are the Bluetooth rules made generic, and `bt_auto_arm()` and `bt_auto_return()` now call them unchanged. One more rule, `wl_share_auto_from()`: a source auto-switching away from another wireless source whose own auto switch is armed takes over that source's remembered input, so the return goes to the wired input the first move left, not to an idle wireless source. Each source keeps its own arm byte. The other's arm is dropped by its own existing rule (the target moved away).

## 6. AirPlay without the arena: the session flow

The trap of 2026-12-15 was an AirPlay that advertised and accepted a sender with nowhere to put audio. The design keeps the rule that the receiver only runs with the arena (as the selected input) and adds a small doorman that holds the very start of a connection while the normal input switch hands the arena over.

**Where the switch is requested: the first bytes of the first request.** The RSA signature in the OPTIONS reply (Apple-Challenge) and the key unwrap need the RSA scratch, which lives where the ring goes, in the arena ([S] `ap_recv.c` `scratch()`; 2,102 B on RP2040, `ApRsaWork` plus the 256 B block). No request can be answered before the lease, so the earliest useful point and the latest possible point are the same: the first request. ANNOUNCE and RECORD come only after a signed OPTIONS reply. A bare TCP connect does not switch: a port scan or a stray connection must not cut the user's music.

**Steps.**
1. Auto switch on, AirPlay enabled, not selected: `_raop._tcp` is advertised and the doorman listens on TCP 5000 (`ApDoor`, `.bss`).
2. SYN: accepted. The SYN-ACK offers an 8-byte window.
3. The sender sends its first 8 bytes. If they are `OPTIONS ` or `ANNOUNCE` the doorman asks the arbiter. Anything else is reset.
4. TAKE: `input_source_request(INPUT_SOURCE_AIRPLAY, INPUT_REQ_AP_AUTO)`, the return is armed, the claim set; the window shuts (0). The sender holds the rest of its request (zero-window persist).
5. The main loop runs the normal switch: the outputs fade (`prepare_pipeline_reset()`), the old source stops, `airplay_select()` claims the arena, `output_latency_apply()` bars 0.67 and 1 ms as for a manual switch.
6. The next wireless pass takes the lease. `ap_recv_start()` re-listens on port 5000 with the lease's send buffer; `net_tcp_listen()` keeps the open connection when the old buffer holds nothing (new rule), and `ap_recv_adopt()` opens the session on it and feeds it the 8 bytes. The window opens (a window update goes out at once) and the rest of the session runs exactly as for a manual AirPlay input: signature, ANNOUNCE and unwrap, SETUP, RECORD, the lock handshake.
7. When the session ends (TEARDOWN, link loss, idle) and no session follows within 5 s, the input returns (section 7).

**Refusals, never silence.** REFUSE (Bluetooth streaming, another switch pending, AirPlay not selectable), a WAIT whose target moves away (a hand choice, a Bluetooth move) and a WAIT not adopted within 3 s all go to the doorman's refusal: it opens the window, reads the request to its blank line, keeps the CSeq, answers `RTSP/1.0 453 Not Enough Bandwidth` with `Connection: close`, and closes. A PEEK that sends nothing within 5 s is reset, so a stray connection cannot hold the single TCP slot from a real sender. A doorman connection that is still peeking or waiting when AirPlay is picked by hand is adopted the same way.

**What iPhones tolerate.** The plan's stage 0 runs [M]: a 1.5 s delay before the signed OPTIONS reply and a 1.5 s delay before the ANNOUNCE reply were both accepted by iOS. The doorman adds the switch time before the OPTIONS reply (expected under 100 ms [E]: one main-loop switch with a 256-sample fade, then one wireless pass), well inside that. Measured on the bench: a plain OPTIONS answered 4.6 to 8.5 ms after it was sent with the switch, 2.3 to 2.9 ms with AirPlay already the input [M]. The window games are standard TCP (RFC 9293 zero-window probing). A lost window update costs the sender's persist timer (5 s minimum on Apple's stack [E]). The Mac sender uses the same XNU TCP as iOS, so the bench run covers the TCP side; how iOS presents a 453 on its first request is not verified.

**State outside the arena.** `ApDoor` (state, 8-byte peek, CSeq, deadline, a 104-byte buffer that holds the peeked bytes and then the 453 reply; the reply is at most 98 B) plus the advertised instance name, which moves out of `ApLease` into `.bss` so the advertisement can live without a lease. No copy of the ring or any receiver state exists outside the arena. Measured sizes in section 9.

**The race left open.** A phone whose AVDTP Start arrives in the instant between the doorman's TAKE and the claim being seen is impossible (both run on the main loop). A phone that started before the first AirPlay request makes the arbiter REFUSE. A manually selected AirPlay session that is still connecting is not claimed (today's rule), so a phone's Start in its RSA time still wins and resets the session.

## 7. The return for AirPlay

Bluetooth returns when the phone's link is gone, and a pause never returns because the link stays up. AirPlay has no link outside the RTSP connection, and an iPhone pause is FLUSH then TEARDOWN with a new connection on resume ([M], `airplay_plan.md`). Returning at the TEARDOWN would bounce the input at every pause. So AirPlay's "gone" is: no session (no connection in a state past IDLE, no stream playing) for `WL_SHARE_HOLD_US`, 5 s, the receiver's own end-of-stream rule that the scan pause already uses. A pause shorter than 5 s keeps AirPlay; longer returns, and the resume switches again (another auto switch). This is the one place AirPlay departs from Bluetooth's rule, and it keeps Bluetooth's intent ("a pause never returns") for ordinary pauses. The check runs on full wireless passes (at least every 0.5 s), so the return lands 5 to 5.5 s after the session ends.

Everything else is Bluetooth's. The remembered input is RAM only. A hand choice (`airplay_input_chosen()` beside `bt_audio_input_chosen()`), turning AirPlay or its auto switch off, and a reboot forget it. The return goes through `input_source_request()`, and an input no longer selectable keeps AirPlay.

## 8. Rules kept

- **Output slot alignment.** The auto switch and the return are `input_source_request()` calls. The main loop's switch handler (fade, `stop_foreign_input_receivers()`, `perform_rate_change()`, `airplay_select()`, the lock handshake and `enable_outputs_in_sync()`) is untouched; nothing in this change calls `complete_pipeline_reset()` or touches the output path.
- **Latency options.** A switch to AirPlay by auto switch runs `output_latency_apply(..., INPUT_SOURCE_AIRPLAY)` like a manual one: 0.67 and 1 ms resolve to 2 ms while AirPlay is the input; the requested option is kept and comes back with the return.
- **Step budget.** The AirPlay job still runs only with the lease, so only while AirPlay is the input and the 300 µs budget holds. The doorman's work is a few byte compares inside the TCP receive callback.
- **Scan pause.** Unchanged: `WlHold` arms on an AirPlay stream with AirPlay selected. The claim does not arm it. Amended 2026-12-17: under the hold an idle classic link is disconnected (reason 0x13) and no reconnect round runs. Neither return is touched: Bluetooth's arm is already spent or dropped because the target is AirPlay, and AirPlay's remembered input was taken at the doorman (current_architecture.md "Classic link dropped during a Wi-Fi stream").
- **BLE control.** Amended 2026-12-17 (owner decision: no Bluetooth radio activity of any kind while a Wi-Fi stream plays). Under the same hold, and only while Wi-Fi control is on, BLE advertising is off, a connected central is disconnected (reason 0x13, a refused Disconnect retried after 1 to 2 s) and a new one is refused. A BLE control holder is freed with its link, so a Wi-Fi client can claim control at once. With Wi-Fi control off BLE is untouched, so wireless control is never lost. Advertising returns as configured when the hold ends. Neither auto switch nor return depends on BLE (current_architecture.md "BLE control stopped during a Wi-Fi stream").
- **AirPlay off while AirPlay is the input.** Still `VC_ERR_STATE`, now through this command only.
- **Flash writes.** The settings write goes through the existing deferred radio settings write with its fade. Nothing is sized to carry audio across it.

## 9. RAM

Measured against 6be5edb built from the same configuration (`arm-none-eabi-size`, `nm`, `check_ram_placement.py`):

| Image | `.bss` | `.data` | `.text` |
|---|---|---|---|
| `build-rp2040` (default) | 0 | 0 | +296 B |
| `build-rp2350` (default) | 0 | 0 | +320 B |
| AirPlay-on RP2350 (`DSPI_AIRPLAY=ON`, A-MPDU receive off, then a bench option) | +156 B | 0 | +3,248 B |

The 156 B are `s_door` (`ApDoor`, 116 B: state, counts, CSeq, deadline and the 104 B buffer), `s_name` (32 B, the advertised name, out of `ApLease`), `s_live_us` (4 B, the return's clock) and four bytes: `s_auto`, `s_claim`, `s_ret` and `s_op_ap_auto` (the queued setting). The stop condition (more than about 1 KB) was not reached. Pre-lease RAM, everything AirPlay holds while advertising without the arena: these 156 B, nothing else. `ApLease` is 32 B smaller (4,152 B), so the ring is 28,616 B and still holds 20 worst records. The radio record stays 384 B.

## 10. VBAN

*Rewritten 2026-12-17: built.* VBAN is built in RP2350 AirPlay images (`DSPI_RADIO_VBAN`, set with `DSPI_AIRPLAY`), as input source 9. Design, memory and measurements: current_architecture.md "VBAN as an input".

VBAN has no session and no advertisement: any host on the network can send a stream at any time, and there is nothing to refuse it with. So:
- **Enabled** (`vban` byte, row bit 1). VBAN can be picked as the input and listens on UDP 6980. As the input it plays any valid stream (16-bit stereo PCM, 44.1 or 48 kHz), locked to the first sender (IP, port, stream name) until that stream is silent for 2 s.
- **Auto switch** (`wl_auto` bit 2, row bit 8), off by default. Not the input, VBAN reads only packet headers. A packet whose stream name equals the stored name (`RADIO.VBAN_NAME`, 16 bytes; an empty name matches nothing) takes the input by the doorman's rule (`wl_share_ap_auto()`), with a playing Bluetooth or AirPlay stream as the other one, and arms the return (`wl_share_auto_arm()`, `INPUT_REQ_VB_AUTO`). The stream name, not the sender's address, is the key, so a sender keeps its claim across a DHCP change.
- **Stream ended** is the 2 s silence timeout. The return fires `WL_SHARE_HOLD_US` (5 s) after the last live stream, through `wl_share_auto_return()`. A request with no stream after it lapses after 2 s.
- **The other sources.** A playing VBAN stream refuses AVDTP Start and AirPlay's doorman, arms the Wi-Fi stream hold (scans paused, idle classic link dropped, BLE control stopped while Wi-Fi control is on) and is one term of `WL_SHARE_WIFI_STREAMS`. Each source's return chain skips the others (`wl_share_auto_from()`).
- **Turning it off** while it is the input or the pending input is `VC_ERR_STATE`, as for the others.

## 11. Tests

Host (`tools/radio_test`, only the touched tests):
- `wl_share_test`: unmodified, and passes.
- `wl_auto_test` (new): the `wl_share_ap_auto()` table over every setting and pending state, Bluetooth's arm and return against the pre-change code, chains with the takeover rule, a fuzz of both sources' auto switches, hand choices and returns against a reference, and the doorman's bytes.
- `bt_host_test` (all three builds): unmodified, proves Bluetooth's arm and return are unchanged through the shared functions.
- `net_tcp_test`: an 8-byte then zero window from `space()`, and a listener refreshed with a new buffer keeps the connection when the old one holds nothing and aborts it when it holds bytes.
- `ap_recv_test`: a connection opened by a doorman stand-in with 8 bytes taken, adopted by `ap_recv_adopt()`, runs OPTIONS (signed), ANNOUNCE, SETUP, RECORD and audio.
- `ap_door` logic (`radio/ap_door.c`, SDK-free): peek verdicts, the CSeq parse across segment splits, the 453 reply bytes.

Builds: `build-rp2040`, `build-rp2350` (clean), an AirPlay test image (configured as `build-rp2350-apopt`, built in the session scratchpad so no key-bearing image sits in the tree), `check_ram_placement.py` on each, `gen_vendor_protocol.py` and `--check`.

Bench (RP2350 Pico 2 W, Mac sender over en12). Results are in current_architecture.md and `bench_results/wireless_sources_2026-12-16/README.md`.
- (a) Auto off, USB selected: not advertised.
- (b) Auto on, USB selected: advertised, a stream switches to AirPlay, plays cleanly and returns to USB.
- (c) Five start and stop cycles, then cycles a short gap apart: no stuck state or leaked lease.
- (d) USB audio playing from the Mac when AirPlay starts, and after it ends.
- (e) AirPlay selected by hand works as before.
- (f) Migration: today's record boots with AirPlay auto off and `bt_cfg` unchanged.
- (g) Idle core 0 share of the wireless poll, auto on against off, 60 s each.
- (h) `BT_CONFIG` and `AIRPLAY_CONFIG` against the new command (before they were retired).

Owner hand checks (iPhone and a phone), none done on the bench:
1. AirPlay auto switch on, USB selected, iPhone on the same network: the DSPi shows in Control Center's AirPlay list. Pick it and play: the input moves to AirPlay and music plays; stop or pick another speaker: about 5 s later the input is back on USB.
2. Pause on the iPhone for 3 s and resume: AirPlay keeps the input and resumes. Pause for 10 s: the input returns to USB, and resuming switches again.
3. Phone playing over Bluetooth, then pick the DSPi on the iPhone: the iPhone reports the speaker busy (453) and the phone keeps playing. Note what iOS shows.
4. iPhone playing over AirPlay (auto switch moved it), then press play on the Bluetooth phone: its Start is refused and AirPlay keeps playing. Note what the phone shows.
5. Bluetooth auto switch moved the input from S/PDIF to Bluetooth, the phone pauses, then the iPhone picks the DSPi: when AirPlay ends, the input goes back to S/PDIF, not to Bluetooth.
6. With AirPlay as the input after an auto switch, pick USB by hand in the Console: the input stays on USB after AirPlay ends (the return is forgotten).
7. Turn AirPlay's auto switch off while advertised with USB selected: the DSPi leaves the iPhone's list within a few seconds.
