# Wi-Fi and Bluetooth: Integration Research

*Status: read-only research, nothing implemented. Written 2026-12-03 against branch `wifi-bluetooth` (027648b). Companion to `Documentation/Features/wifi_bluetooth_plan.md`.*

Every claim below was checked against the source, not only against `current_architecture.md`. Where the two disagree the code wins, and the stale doc text is named in section 9.

## TL;DR

The plan plugs in cleanly in most places. A new control transport is a thin framing adapter over `ctrl_dispatch_get/set`, exactly like UART and I2C. A new input source is a new branch in the deferred switch handler plus a poll function that fills `buf_l`/`buf_r` and calls `process_input_block()`. Flash is plentiful on both platforms. RAM is plentiful on RP2040 for the permanent 2 KB.

Six things in the plan need correcting before Phase 0.

1. **GPIO 23 and 25 are driven by existing code on every boot.** `core0_init()` drives GPIO 23 high (SMPS mode pin on a Pico, `WL_REG_ON` on a Pico W) and the main loop toggles GPIO 25 as a heartbeat (`WL_CS` on a Pico W). Both must be compiled out on W builds. The Pico W moves the SMPS mode pin to radio GPIO 1.
2. **The selectable system clock (307.2, 384, 480 MHz) is not on this branch.** Both platforms run a fixed 307.2 MHz here. It exists only on the `overclock` branch.
3. **RP2040 has no PIO2.** The plan's "one state machine on PIO2" is RP2350 only. On RP2040 the driver must share PIO1 with the S/PDIF and I2S receivers.
4. **`input_source_is_spdif()` treats every source above `INPUT_SOURCE_SPDIF2` as S/PDIF**, and the input name table has one spare entry, not two. Adding Bluetooth and AirPlay means reworking both.
5. **The existing bulk chunk command is USB only.** The plan's "chunk bulk params through the existing transient region" needs new non-USB bulk plumbing.
6. **The input servo has no way to regulate a compressed jitter ring.** It trims the clock from the output ring fill and a measured rate. A wireless source needs a new estimator that feeds `input_servo_apply()`.

## 1. Control transports

### 1.1 Shape of a transport

All transports reduce to the USB request tuple (`bRequest`, `wValue`, `wIndex`, `wLength`, payload) and call two functions in `firmware/DSPi/vendor/vc_core.c`.

- `ctrl_dispatch_get(CtrlSource, bRequest, wValue, wIndex, wLength, &resp, &resp_len)`
- `ctrl_dispatch_set(CtrlSource, bRequest, wValue, wIndex, payload, wLength)`

Both return the wire status byte and are declared in `vendor/vc_ctrl.h`. They refuse `CTRL_SOURCE_USB`, answer `CTRL_STATUS_BUSY` while a USB control transfer holds the shared buffers (`vendor_usb_busy()`), take the page from the high byte of `wIndex` (`vc_page_of()`), and call `vc_dispatch()`. Main loop only.

`uart_control.c` and `i2c_control.c` each expose `*_init`, `*_apply`, `*_validate`, `*_poll` and `*_is_live`. `uart_ctrl_poll()` and `i2c_ctrl_poll()` run once per main-loop pass, under the `LP_TRANSPORTS` profiler section in `main.c`. The ISR only moves bytes. Parsing, dispatch and TX happen in the poll.

### 1.2 What a UDP or BLE transport must implement

1. **A `CtrlSource` value.** Today `CTRL_SOURCE_USB` 0, `UART` 1, `I2C` 2, `GPIO` 3. Add new values after GPIO. Three places depend on the value.
   - `VC_NUM_SOURCES` in `vendor/vc_core.h` is `CTRL_SOURCE_GPIO + 1`. It sizes the per-transport `SYS.LAST_RESULT` table (`vc_last[]` in `vc_core.c`). It must follow the new last value or the new transports get no last-result record.
   - The bulk lock owner is `src + 1` in a `uint8_t` (`vendor/vc_bulk.c`), with `BULK_OWNER_FLASH` at 0x80. Values up to 126 are safe.
   - `ctrl_reboot_mask` is a `uint8_t` bit set indexed by source (`vc_core.c`). Eight sources fit.
2. **A `ParamSource` tag** in `notify.h` (`PARAM_SRC_UART` 8, `PARAM_SRC_I2C` 9 today), and a case in `vc_param_src()`. Without it the new transport's writes are tagged `PARAM_SRC_HOST_SET` and Console cannot tell its own edits from a phone's.
3. **A poll function called from the main loop**, near `uart_ctrl_poll()`. It parses one datagram or GATT write, calls the dispatcher, builds the reply, sends it. It must never block.
4. **Retry on transient status.** `ctrl_status_transient()` (0x01, 0x04, 0x17) is what UART and I2C retry internally for 50 ms before answering.
5. **Bulk handling if it carries `STORE.ALL_PARAMS`** (1.4).
6. **Reply capacity.** A non-bulk GET reply is at most `VC_REPLY_MAX` (256 B) in the dispatcher's own buffer, valid only until the next dispatch from any transport. A non-bulk SET payload is at most `VC_SET_MAX` (64 B). The plan's 512-byte control buffer is therefore ample for non-bulk traffic.

Page 0 is refused with `VC_ERR_UNKNOWN`. New commands on any page are reachable on every transport automatically, so nothing per-transport is added when commands grow.

### 1.3 Notifications per transport

The ring is `notify_ring[32]` in `notify.c`, single producer, multiple consumers, each with its own tail.

| Transport | Delivery |
|---|---|
| USB | `NOTIFY_CONSUMER_USB`, bulk EP 0x83, drained by `usb_notify_tick()` |
| UART | `NOTIFY_CONSUMER_UART`, active only while the link is live and `notify_enable` is set. Frame type 0x40, pushed only when the link is idle |
| I2C | None. Poll only |

`NotifyConsumer` has two real entries plus `NOTIFY_CONSUMER_COUNT`. A UDP or BLE consumer is an enum addition. It uses `notify_consumer_set_active()`, `notify_peek_next_for()` and `notify_commit_pop_for()`. A lagging consumer is force-dropped by the producer and detects it as a gap in the packet sequence byte, then re-reads `STORE.ALL_PARAMS`. Packets are at most 40 bytes (the input-name event), so one datagram or one BLE notification (with a negotiated MTU) carries one packet.

Gotcha from the project notes: a new `NOTIFY_EVT` needs a push and a `notify_peek_next_for` case. That is not new to the transport, but a Wi-Fi status event (joined, address, link lost) is a natural first new event and hits it.

### 1.4 Bulk transfers and the transient region

`transient_region` (`transient_region.h`, defined in `vendor/vc_bulk.c`) is one 256-byte-aligned block shared by three users.

- `bulk_param_buf` (a macro for `transient_region.bytes`), holding a `STORE.ALL_PARAMS` payload or reply.
- The flash staging buffer, the first `TRANSIENT_STAGE_BYTES` (3,584 B on RP2040, 6,400 B on RP2350).
- The spectrum analyser capture buffer, in the tail, which gives way to the others (`rta_evict()`).

The region is 6,144 B on RP2040 and 6,400 B on RP2350. `WireBulkParams` is 5,920 B at wire V38. One lock (`bulk_buf_owner`, with `vendor_bulk_try_acquire/release/touch/store`) arbitrates. External owners go stale after 500 ms without a touch, USB after 3 s. Flash writes are a fourth owner that never goes stale.

UART and I2C stream SET payload bytes straight into the region one byte at a time through `vendor_bulk_store(src, idx, byte)`. A refused byte drops the frame as `CTRL_STATUS_BULK_LOCKED`. `vendor_is_bulk_set()` and `ctrl_is_bulk_get()` are the table-free tests.

**What the plan gets wrong.** The plan says larger transfers are "chunked by offset through the existing transient region". The existing chunk command, `STORE.ALL_PARAMS_CHUNK`, is `VC_F_USB_ONLY`. Its session state (`usb_chunk_get_open`, `usb_chunk_set_open`, `usb_chunk_set_received`) is keyed to the USB owner (`vendor_bulk_usb_holds()`). Off USB, `vc_bulk_ext_check()` admits `VC_F_BULK` only for `STORE.ALL_PARAMS` and only for `CTRL_SOURCE_UART` and `CTRL_SOURCE_I2C`. A new transport has two options.

- Stream `STORE.ALL_PARAMS` whole, like UART. A 5.9 KB blob is twelve 512-byte datagrams, and the lock must stay held across them with `vendor_bulk_touch()` per datagram. UDP loss and reordering mean the transport needs its own reassembly, and a lost datagram means abandon and release.
- Generalise the chunk session off USB. This touches `vc_bulk.c` and `vc_bulk_ext_check()`. Chunk sessions are the better fit for UDP because each chunk is idempotent by offset.

Either way `vc_bulk_ext_check()` and `vendor_is_bulk_set()` change, and the I2C ISR calls the latter, so it must stay tiny and table-free.

`MEAS.RTA_BANDS_ALL` is also `VC_F_BULK | VC_F_USB_ONLY`. A Wi-Fi Console would have no spectrum unless that is revisited.

### 1.5 The USB-only self-config rule

`vc_check()` in `vendor/vc_core.c` (lines 133 to 135) refuses, for any source other than `CTRL_SOURCE_USB`, every command carrying `VC_F_USB_ONLY` in both directions and every command carrying `VC_F_SET_USB_ONLY` for SETs. The flags live in the page `.def` files under `vendor/pages/`, so no separate list exists. Today `VC_F_SET_USB_ONLY` is on `XPORT.UART_CONFIG` and `XPORT.I2C_CONFIG` (`xport.def`). `VC_F_USB_ONLY` is on `STORE.ALL_PARAMS_CHUNK` and `MEAS.RTA_BANDS_ALL`.

For the plan this means three things.

- A "Wi-Fi control enable" switch must carry `VC_F_SET_USB_ONLY` in `xport.def`. Nothing else is needed. A Wi-Fi client cannot turn Wi-Fi control on or off, and neither can UART or I2C.
- Wi-Fi credentials need a stricter flag. SSID and passphrase SETs should be `VC_F_USB_ONLY` (both directions) so the passphrase can never be read back over the radio. A `VC_F_SET_USB_ONLY` SET with a readable GET would leak it to any UART client.
- The Bluetooth and BLE enable switches follow the same rule. Pairing control is the awkward one. A "start pairing" command is a state change a phone cannot be allowed to trigger over an unauthenticated BLE link, so it also needs `VC_F_USB_ONLY` or a physical gesture (a Control Surfaces binding).

## 2. Input source model

### 2.1 Enum and the deferred switch

`audio_input.h`: `INPUT_SOURCE_USB` 0, `SPDIF` 1, `I2S` 2, `ADAT` 3, `SPDIF2..4` 4 to 6. `INPUT_SOURCE_MAX` is `INPUT_SOURCE_SPDIF4` and a `_Static_assert` pins it to `SPDIF2 + SPDIF_RX_NUM_INPUTS - 2`.

A SET lands in `vc_page_input.c` (`INPUT.SOURCE`), which stores `pending_input_source` and sets `input_source_change_pending` (also done from `bulk_params.c`, `flash_storage.c` preset restore, and `apply_factory_defaults()`, which always queues USB). The only writer of `active_input_source` is the handler in `main.c` (about lines 3800 to 4000). Its sequence is as follows.

1. `stop_foreign_input_receivers(active_input_source)` runs every pass (line 3802).
2. If a switch is pending and `input_source_selectable(new)`, and `pipeline_reset_ready()`:
3. `usb_audio_drain_ring()`, then `prepare_pipeline_reset(PRESET_MUTE_SAMPLES)` (soft mute plus Core 1 fence).
4. `stop_foreign_input_receivers(new_source)` stops every running receiver except the incoming one, by actual state.
5. Old-source teardown branches (S/PDIF, I2S, ADAT), each with its rate and divider restore, `leveller_reset_pending`, CPU meter reset.
6. Channel default names regenerated for the new source.
7. `usb_audio_arena_claim()` if entering USB, flip `active_input_source`, `usb_audio_arena_release()` if leaving USB, `rta_restart()`.
8. `output_latency_apply()`, `rate_change_pending = false`, `lg_sound_sync_on_input_source_change()`, I2S clocking rebuild if crossing slave mode.
9. New-source start branch (`spdif_input_start()`, I2S bring-up with prefill, ADAT start). The new source's own lock and prefill handshake completes the reset in `input_service_handshakes()`.

### 2.2 `stop_foreign_input_receivers()`

`main.c` line 370. It stops any S/PDIF, I2S or ADAT receiver whose state is not INACTIVE and which does not belong to `keep`. A wireless source adds a branch here: if the active source is not Bluetooth and the Bluetooth sink holds the arena, stop it and release. This is the checked invariant that stops two receivers writing one arena.

### 2.3 The arena API

`input_capture_arena.h` and `audio_input.c`. One union, `input_capture_arena`, in `.bss_aligned`. RP2040 is 12,288 B at 4,096 alignment. RP2350 is 32,768 B at 8,192 alignment.

| Member | RP2040 | RP2350 |
|---|---|---|
| `spdif` (FIFO, plus codec buffers on RP2350) | 12,288 B | 32,720 B |
| `i2s_ring` | 4,096 B (1 pair) | 32,768 B (4 pairs) |
| `adat_ring` | n/a | 8,192 B |
| `usb_slots` | 2,352 B | 3,168 B |

Rules.

- `input_arena_claim(owner)` panics unless the arena is free or already held by the same owner. `input_arena_release(owner)` by a non-owner is a no-op.
- Owner enum `InputArenaOwner`: FREE, SPDIF, I2S, ADAT, USB. A wireless owner is a new enum value.
- USB owns the arena from boot, exactly while it is the active source. Only the switch handler moves it, using `usb_audio_arena_claim/release()`.
- A receiver claims in its `*_start()` and releases in its `*_stop()`.

A wireless member must be added to the union and to the `_Static_assert`s in `input_capture_arena.h`. On RP2040 the member has the 12,288 B ceiling set by the S/PDIF FIFO, which matches section 13 of the plan. No DMA alignment constraint applies to a wireless ring (the S/PDIF FIFO needs only 4-byte alignment), so it can sit anywhere in the union.

### 2.4 What a new source must implement

Concretely, for Bluetooth and AirPlay.

1. **Enum and predicates.** A new value above `SPDIF4`, plus a new `INPUT_SOURCE_MAX`. This breaks two things as written.
   - `input_source_is_spdif()` is `src == SPDIF || (src >= SPDIF2 && src <= INPUT_SOURCE_MAX)`. Raising `MAX` makes the new sources count as S/PDIF everywhere that predicate is used (29 sites in `main.c`, 40 in the tree).
   - The `_Static_assert` tying `MAX` to the S/PDIF count fails.

   The fix is to bound the S/PDIF test by an explicit `INPUT_SOURCE_SPDIF4` and make `INPUT_SOURCE_MAX` a separate constant. `VC_A_SOURCE` (`vc_addr_ok`), `control_surfaces_nouns.c` (`CS_NOUN_INPUT_SOURCE` enum size `INPUT_SOURCE_MAX + 1`) and `input_source_valid()` all follow `MAX`.
2. **Name table.** `INPUT_SOURCE_NAME_SLOTS` is 8 (`input_source_names.h`) and `PresetDirectory.input_source_names` is a fixed 256 B. Seven sources exist, so one spare entry remains, and there are two new sources. Growing the table is a directory version bump with a frozen predecessor struct and migration (V28 to V29), which costs 32 B per entry and moves everything after it.
3. **`input_source_selectable()`.** Add the source: selectable only on a W build, radio up, and (for Bluetooth) the block enabled.
4. **Block switches.** The plan makes both ordinary selectable sources. The input block model (`spdif_rx_enabled`, `i2s_input_enabled`, `PinConfig`) exists to make a switch never fail on pins. A wireless source holds no GPIO, so it needs only a switch, no pin claim.
5. **Switch handler branches.** Old-source stop (release the arena, drop the link, stop advertising), new-source start, rate handling (see 2.6), default channel names.
6. **A poll function** called from `pipeline_service_producer()` (`main.c` line 1268). That function is the one place that dispatches by source. Every call site in the main loop reaches it through `deliver_stream_input()`.
7. **State hooks** in `pipeline_producer_is_streaming()` (line 1214), `active_input_channel_count()` (`audio_pipeline.c` line 269, falls through to stereo, which is correct), the lock and prefill block in `input_service_handshakes()` (line 2240), and `input_service_servos()` (line 2420).
8. **Flash-write bracket.** This is not mentioned in the plan and it is the easiest to miss. `prepare_flash_write_operation()`, `resume_*_after_flash()`, `complete_flash_write_operation_full()` and `pipeline_service_producer(false)` all have per-source branches. S/PDIF and I2S are stopped for the blackout and restarted. ADAT is deliberately left running. A wireless source must pick one. Leaving the radio bus running is natural because the bus is PIO and DMA with no IRQ, but the poll must not run during the window and the completion must route through the source's own prefill handshake rather than `complete_pipeline_reset()` (which assumes USB, I2S or ADAT).
9. **Latency options.** `output_latency.c` line 90 bars low-latency options only for USB (`source == INPUT_SOURCE_USB`). A wireless source falls into the "stream input" class and would be offered 0.67 and 1 ms. That is wrong for a jittery radio feed and needs its own bar.
10. **Volume.** `audio_pipeline.c` lines 398 and 819 apply the UAC mute only when USB is active (`host_active`). The user volume path (`update_user_volume()`, `usb_audio.c` line 403) is source-independent, which suits the plan's AVRCP absolute volume.

### 2.5 The poll contract

Look at `i2s_input_poll()` and `spdif_input_poll()` for the pattern. The poll runs on Core 0 and does the following.

- Reads up to `producer_block_bounds()` frames, bounded by the latency option's batch size.
- Writes them to `buf_l` and `buf_r` (192 frames max). On RP2350 these are `float`, scaled by `global_preamp_linear[ch]` and `/ 2147483648`. On RP2040 they are Q28 `int32_t` via `fast_mul_q28(raw >> 2, global_preamp_mul[ch])`.
- Calls `process_input_block(frames)`.

A decoder that produces PCM writes straight into those rows. That matches the plan's "ALAC writes straight into the pipeline's input block".

### 2.6 Rate and clocking

A wireless source is asynchronous like S/PDIF. The rate is known from codec negotiation (44.1 or 48 kHz), so the switch handler can set the rate through `perform_rate_change(target_rate, defer_output_to_input_prefill)` exactly as the S/PDIF and ADAT branches do.

Clock tracking is where the plan is optimistic. `input_servo_apply(actual_freq, fill_slot)` in `input_servo.c` has two terms.

- Loop A, a ppm feed-forward from a measured input rate, gated to within plus or minus 2,000 ppm.
- Loop B, a PI on the **output slot ring fill** (`get_slot_consumer_fill_frac()`).

With a jitter ring in front of the pipeline, the poll pulls decoded blocks on demand, so the output ring fill is set by consumption and says nothing about the phone's clock. The phone's rate shows up as drift in the **jitter ring fill**. The existing servo has no input for that. A wireless source passes `fill_slot = -1` (rate term only) and must compute `actual_freq` itself from the jitter ring's long-term fill slope, or the servo gets a second fill input. This is new control code, though the actuator (`soft_vcxo_set_ppm()`) is reused. Related facts.

- The servo ticks every `INPUT_SERVO_TICK_US` (75 ms) and slews at 0.5 ppm per tick (about 6.7 ppm/s).
- `input_servo_seed()` steps the VCXO to the feed-forward with outputs stopped. Use it at lock.
- `input_servo_reset()` only when tracking starts or stops, never on the pipeline-reset path.
- A phone's crystal is typically within 100 ppm, far inside the 2,000 ppm gate.

### 2.7 `codec_stream.c` and reuse

`codec_stream.c` (451 lines) is **S/PDIF-specific** in its scheduling and RP2350-only in its build (`AC3_SOURCES` is excluded on RP2040 in `CMakeLists.txt`). What it does.

- Receives IEC 61937 payload words from the S/PDIF FIFO through a detector, captures each burst into one of two 2,792-byte frame slots (`codec_frames`, in the arena's `spdif` member).
- Anchors each frame to a carrier frame index, so the playback position is exact.
- `codec_stream_decode_due()` decodes up to `blocks_per_call` blocks of `DECODE_BLOCK_SAMPLES` (256) when due within `CODEC_STREAM_LEAD` of the drain position `pos`, into two planar block buffers (`codec_blocks`).
- `codec_stream_drain()` copies decoded samples at the read position into six channel buffers, zero where no valid block covers them.

What a wireless source can reuse.

- **The pattern.** Compressed frames in, decode just in time ahead of a drain pointer, planar float block buffers, drain into the pipeline. This is the right shape.
- **`DecodeBlock` and `decode_floor.h`.** The decoder-facing block type and the decode floor logic (`spdif_input_decode_floor()`, `output_latency_decode_floor()`) that raises the latency to 4 ms while a long decode slice runs. A wireless decoder with long slices needs the same floor.
- **`bg_job.h`.** Decoder slices that cannot be split should be sized against `bg_step_budget_us()` (50 to 300 us).

What it cannot reuse as is.

- The deframer, detector, `anchor` arithmetic and `codec_stream_feed*()`. These key everything to IEC 61937 carrier positions. A wireless frame has a media timestamp, not a carrier frame.
- The two-slot frame store. It is sized for one AC-3 frame (2,788 B max). A jitter ring of 12 KB or more is a byte ring, not two slots.
- The decoder union (`Ac3Decoder`/`DtsDecoder`), which is liba52 and libdca specific.

So the wireless source is a new module following `codec_stream`'s decode-ahead pattern with a byte ring front end. Nothing in `codec_stream.c` needs to change. RP2040 has no AC-3 or DTS decode at all, so there is no existing RP2040 decode-ahead code to lean on.

## 3. Hardware resources

### 3.1 PIO

Both platforms: PIO0 belongs to the output slots. The S/PDIF encoder is 14 instructions at fixed offset 0. The I2S programs sit from offset 14 (clkout 8 plus dataout 8, or 17 for the external-clock program). That is 30 of 32 slots (31 in external-clock mode). Nothing else may load into PIO0.

| | RP2040 (PIO0, PIO1) | RP2350 (PIO0, PIO1, PIO2) |
|---|---|---|
| PIO0 SMs | SM0, SM1 = output slots. SM2, SM3 free but no instruction memory | SM0 to SM3 = output slots |
| PIO1 SM0 | Free (PDM's until 2026-12-02) | Free (PDM's until 2026-12-02) |
| PIO1 SM1 | Free (MCK uses CLK_GPOUT) | ADAT TX (1-instruction program) |
| PIO1 SM2 | S/PDIF RX or I2S RX pair 0 | ADAT RX (15 instructions) |
| PIO1 SM3 | Free (wirecap bench rig only) | Free (wirecap bench rig only) |
| PIO2 | Does not exist | SM0 to SM3 = S/PDIF RX (SM0) or I2S RX pairs 0 to 3, while that input runs. Free otherwise |

Sources: `adat_input.c` lines 59 to 61, `adat_output.c` lines 47 to 50, `i2s_input.c` lines 83 to 85 (`I2S_RX_SM_BASE` 2 on RP2040, 0 on RP2350), `spdif_input.c` line 328, `CMakeLists.txt` (`PICO_SPDIF_RX_PIO` is 1 on RP2040, 2 on RP2350).

PIO instruction memory use, from the generated headers in `build-rp2040/`.

| Program | Instructions | Where |
|---|---|---|
| S/PDIF TX encoder | 14 | PIO0 offset 0 |
| I2S TX clkout / dataout / extclk | 8 / 8 / 17 | PIO0 offset 14 |
| S/PDIF RX capture / decoder (one rate at a time) | 7 / 21 | PIO1 (RP2040), PIO2 (RP2350) |
| I2S RX data / clkmaster / slave checked | 12 / 7 / 24 | same block as S/PDIF RX |
| ADAT RX / TX | 15 / 1 | PIO1 (RP2350) |
| CYW43 gSPI (`spi_gap0_sample1`, in the SDK) | 6 | to be placed |

**RP2350.** Use PIO1 SM0 or SM3. PIO1 holds 16 instructions today, so 16 are free. The plan's PIO2 is a poor choice because an 8-channel I2S input takes all four PIO2 state machines. A permanently resident driver on PIO2 would have to forbid the 8-channel I2S input, or share the block.

**RP2040.** PIO1 SM0, SM1 or SM3 are free, but instruction memory is shared with the receivers. Worst case is the 24-instruction checked I2S slave program, so 6 more makes 30 of 32. It fits with 2 to spare. Two risks.

- The S/PDIF RX and I2S RX libraries use first-fit `pio_add_program()` and `pio_remove_program()`. A resident 6-instruction driver program should be loaded first, at a fixed offset, so the receivers cannot fragment around it.
- The vendored S/PDIF RX library has `pio_clear_instruction_memory()` deliberately removed (`spdif_rx.c` line 477) because it wipes every program in the block. Any future code path that clears PIO1 would kill the radio bus.

Phase 0 must confirm the exact worst-case resident set on PIO1 (I2S slave in checked mode with the driver loaded).

### 3.2 DMA

RP2040 has 12 channels. RP2350 has 16. Occupancy from `config.h`, `soft_vcxo.c`, `adat_*.c`, `i2s_input.c` and the architecture doc's DMA table, checked against the code.

| Channel | RP2040 | RP2350 |
|---|---|---|
| 0 to 1 / 0 to 3 | Output slots (channel equals slot index) | Output slots |
| 2, 3 | **Free** | Output slots 2, 3 (RP2350) |
| 4 | S/PDIF RX ch0, I2S RX data pair 0 | **Free** |
| 5 | S/PDIF RX ch1, I2S RX reload | S/PDIF RX ch0, I2S RX pair 0 |
| 6, 7 | Output slot reload channels (6 + slot) | S/PDIF RX ch1 (6), I2S RX pairs 1, 2 (6, 7) |
| 8 | **Free** | I2S RX pair 3 |
| 9 | **Free** | **Free** |
| 10 | Soft VCXO PULSE | **Free** |
| 11 | Soft VCXO PACE | Soft VCXO PULSE |
| 12 | n/a | Soft VCXO PACE |
| 13, 14 | n/a | ADAT TX data and control |
| 15 | n/a | ADAT RX |

Free permanently: **RP2040 channels 2, 3, 8, 9** (four). **RP2350 channels 4, 9, 10** (three), plus 7 and 8 whenever the I2S input has two or fewer channels. The wirecap bench rig takes channels from the same pools (RP2040: 9, 8, 3, RP2350: 9, 10, 14, 13), so a W build and the rig conflict. The plan's "two DMA channels" fits on both. Claim them with `dma_channel_claim()` at fixed numbers early in `core0_init()`, as the soft VCXO does, because `usb_sound_card_init()` claims output channels by index and the comments require that to come first.

`bus_ctrl_hw->priority` is set to give DMA both read and write priority (`core0_init()`). A radio DMA inherits that.

DMA IRQ lines: `DMA_IRQ_1` is the S/PDIF RX handler, the only DMA IRQ user. `DMA_IRQ_0` is free. A polled driver needs neither.

### 3.3 Other IRQs and alarms

| Resource | User |
|---|---|
| `DMA_IRQ_1` | S/PDIF RX, highest priority |
| `IO_IRQ_BANK0` | Control Surfaces IR remote edge handler, exclusive handler, priority 0xC0 (`control_surfaces_ir.c`). The firmware's only GPIO interrupt |
| UART0/1 and I2C0/1 IRQs | Control transports, priority 0xC0 |
| A hardware timer alarm | Output ring stall alarm, claimed at boot (`audio_pipeline.c` line 1502) |
| A second alarm | PWM pump (`audio_pwm_multi.c`), only with a PWM slot |
| Default alarm pool | One alarm, shared by SDK timeouts and the S/PDIF RX decode timeouts |
| USB | `USBCTRL_IRQ` |

Four hardware alarms exist per timer, so one remains free on RP2040 with a PWM slot active. The plan's polled design uses none. Two cautions for any later interrupt-driven design. `IO_IRQ_BANK0` is already owned exclusively, so a host-wake interrupt on GPIO 24 cannot be added without sharing that handler. And IRQ handlers placed in flash are unsafe because the flash window masks every IRQ except the stall alarm (see section 4.3).

### 3.4 The radio pins: GPIO 23, 24, 25, 29

| GPIO | Pico / Pico 2 role | Pico W / Pico 2 W role | Current DSPi use |
|---|---|---|---|
| 23 | SMPS mode (PS) | `WL_REG_ON` | **`core0_init()` drives it high at boot** (`main.c` line 2012, `gpio_init(23); gpio_put(23, 1)`). It forces the buck converter into PWM mode for a quiet rail |
| 24 | VBUS sense | `WL_DATA` (shared with `HOST_WAKE`, `DATA_IN`) | None. Rejected by `is_valid_gpio_pin()` |
| 25 | User LED | `WL_CS` | **`main()` and `core0_init()` call `gpio_init(25)` and drive it (lines 2463, 1981). The main loop toggles it every 1,000 passes with `gpio_xor_mask(1u << 25)` (line 4139)** |
| 29 | VSYS/3 (ADC3) | `WL_CLK` | Valid on RP2350 (see below). Excluded from Control Surfaces ADC (`CS_ADC_PIN_FIRST` 26 to 28) |

Findings.

1. **GPIO 23.** On a W board this line powers the radio. Driving it high at boot is harmless as a power-on, but the PWM-mode intent is lost. On a Pico W the SMPS mode pin is radio GPIO 1 (`CYW43_WL_GPIO_SMPS_PIN`), which only the radio's GPIO control can set, so it cannot be set until the radio is up. Until then the board runs in power-save mode at light load, which raises ripple on the 3.3 V rail and the ADC reference. Control Surfaces pots (`CS_ADC_PIN_FIRST` to `LAST`) are the visible risk. The plan lists GPIO 23 as "fixed" but does not mention this existing write.
2. **GPIO 25.** On a W board the heartbeat is a chip-select. `gpio_init(25)` leaves it as an output at 0, which asserts CS. The toggle then corrupts any transaction in flight. The plan says the LED is "compiled out on W builds". Three code sites need that: `main()` line 2463 to 2464, `core0_init()` line 1981, and the heartbeat at line 4136 to 4140. A W build can blink the LED through the radio's GPIO 0 later.
3. **Pin validation.** `is_valid_gpio_pin()` (`vendor/vc_pins.c` line 41) rejects 23 to 25 for every function on both platforms ("Power/LED"). Those three are already protected. GPIO 29 is **not** rejected on RP2350 (`pin <= 29`), only on RP2040 (`pin <= 28`). On a Pico 2 W a user could assign GPIO 29 as an output or input pin and break the radio clock. A W build must exclude 29 on RP2350. The plan's "`is_pin_in_use()` must reject all four pins" is the right intent, but see section 9 for the name.
4. **Bench rig.** `DSPI_WIRECAP` deliberately allows GPIO 24 and 25 for the I2S clock pair (`single_valid()`, `vc_pins.c` line 348). It is a bench build and cannot coexist with the radio.
5. **ADC.** `usb_audio.c` line 1832 calls `adc_init()` and enables the temperature sensor only. Nothing reads ADC3 or VBUS. No conflict.

### 3.5 The pin-claim system

There is no `is_pin_in_use()` in the tree. Pin decisions live in `vendor/vc_pins.c` and `vc_pins.h`.

- A function is a `PIN_FN_*` value (append only, hosts see them in `SYS.PIN_CLAIMS`). 2 is retired (PDM). 13 is `PIN_FN_PWM_OUT`.
- Each function holds its pins only while in use. `PinClaim` is 4 bytes (gpio, fn, idx, meta). A claim is `PIN_CLAIM_ACTIVE` (blocks others) or `PIN_CLAIM_STORED` (a preference, blocks nothing).
- `build_live_state()` assembles the live list from the config claims (`add_config_claims`), hardware still driving a released pin (`add_hw_claims`), the DAC mute, the control transports (`add_ctrl_claims`) and Control Surfaces (`control_surfaces_add_pin_claims`).
- `PIN_STATE_MAX_CLAIMS` sizes the list. `SYS.PIN_CLAIMS` reports 51 claims (212 B) worst case on RP2040 and 60 (248 B) on RP2350.
- Checks go through `PinRequest` and `request_valid()`, with `single_valid()` and `is_valid_gpio_pin()` underneath. `DSPI_PLATFORM_PINS` is an existing hook (`platform_pins.h`) that lets another platform replace the validity rules.

For W builds the minimum is to make `is_valid_gpio_pin()` reject 29 on RP2350 (a compile-time condition). A new `PIN_FN_RADIO` claim for 23, 24, 25 and 29 is optional. It would only make the four pins visible in `SYS.PIN_CLAIMS`, and would raise `PIN_CLAIMS_STEADY_MAX` by four.

## 4. Main loop and timing

### 4.1 Structure

`main()` in `main.c` line 2461. After `core0_init()` and `watchdog_enable(8000, 1)` the loop runs, in order:

1. `watchdog_update()`, `clock_diag_sample()`
2. `tud_task()` (USB), `usb_notify_tick()`
3. **`uart_ctrl_poll()`, `i2c_ctrl_poll()`** (section `LP_TRANSPORTS`)
4. `lg_sound_sync_tick()`, `dac_hw_mute_tick()`, pin generation sync (every 50 ms)
5. `deliver_stream_input()` (delivery point 1)
6. `control_surfaces_tick()`, `siggen_service()`, `rta_service()`
7. `input_service_handshakes()`, `deliver_stream_input()` (point 2), `input_service_servos()`
8. S/PDIF only: `spdif_input_bitstream_service()`, `deliver_stream_input()`
9. `bg_run_one()`, `deliver_stream_input()` (point 3)
10. Deferred flash SETs and pending applies (the long block, lines about 2540 to 4100)
11. `deliver_stream_input()` (point 4), `clock_diag_poll()`, heartbeat

### 4.2 Where the radio goes

- **Bus service and control.** A `wireless_poll()` beside `uart_ctrl_poll()` in step 3. It must be bounded to a few tens of microseconds per call, like the UART poll, and move at most one packet per pass.
- **Audio.** The wireless input's poll goes in `pipeline_service_producer()` so it runs at every delivery point and inside the flash bracket's spin loops.
- **Long work.** Anything that cannot be split (an RSA operation at AirPlay session start, a decoder slice) should be a `BgJob` (`bg_job.h`) with a step function that checks `bg_out_of_time()`, or run in the decode-floor pattern. A job registers with `bg_job_register()` and needs a `BgJobId` in `loop_prof.h`.

There is no generic scheduler beyond `bg_run_one()`, which runs one step of one active job per pass, round robin, with a budget of 50 to 300 us.

### 4.3 Timing

All figures are RP2350 with S/PDIF input (`current_architecture.md` "Main-loop budget"). No RP2040 figure is recorded. RP2040 runs the same loop at the same 307.2 MHz without an FPU, so expect the quiet pass to be slower, and measure it.

| Quantity | Value |
|---|---|
| Quiet pass | 70 to 80 us |
| Interrupt floor in every section | about 53 to 60 us (S/PDIF RX block check every 4 ms) |
| One host action over a quiet pass | +20 to +170 us (Control Surfaces bind or revert up to about 350 us) |
| Budget per delivery gap at 0.67 ms / 1 ms | 333 / 667 us |
| Default latency option | 4 ms |
| `bg_run_one()` step budget | 76 us (0.67 ms), 243 us (1 ms), 300 us (2 ms and above) |
| AC-3 / DTS decode slice | 0.9 to 1.8 ms (hence the 4 ms decode floor) |
| Watchdog | 8,000 ms |

A wireless poll that stays within the quiet-pass cost is invisible. A decoder slice above about 300 us needs the decode-floor mechanism, which only the S/PDIF input drives today (`decode_floor_service()` calls `spdif_input_decode_floor()`).

**Flash-write blackout.** `flash_program_staged()` (`flash_storage.c` line 2050) runs `output_rings_stall_begin()`, `audio_pwm_flash_silence()`, Core 1 lockout via `multicore_lockout_start_blocking()`, then `flash_irq_blackout_begin()`. The blackout is about 45 ms (sector erase and program) and is **selective**, not PRIMASK.

- It masks every NVIC line except the output-ring stall alarm. On RP2350 it masks NVIC words 0 and 1 (UART, I2C, ADC and SPI1 live in word 1). On RP2040 word 0 covers everything.
- It stops Core 1 for the duration.
- Core 0 is inside the RAM-resident erase and program routines, so the main loop does not run.
- Flash is not readable. **Any DMA that reads from flash stalls, and any code or constant in flash cannot be fetched.** A radio DMA that streams the firmware blob from flash must not run during a flash write. Blob upload must finish before any flash write, or flash writes must be refused until the radio is up. At boot `preset_boot_load()` writes nothing in the normal case, but a migration flush can, so order the radio start after it.
- A PIO and DMA bus driver with RAM buffers and no IRQ keeps running through the window, but nobody services it. The radio holds its packets. The gSPI link has no timeout that depends on the host polling inside 45 ms, but this must be verified on the bench, as should the Bluetooth controller's ACL buffer depth.

The whole operation is longer than the blackout. A flash write totals about 100 to 250 ms with the fades, and the poll keeps running during the fades through `pipeline_service_producer(false)`. The plan's jitter ring depth of at least 100 ms must cover the blackout plus the poll gap on either side.

## 5. Persistent storage

### 5.1 Layout

The last sectors of flash hold the preset region (`flash_storage.c` lines 87 to 91).

- One directory sector (`DIR_SECTOR_OFFSET`, magic "DSP2"), then ten slots.
- RP2040: 1 sector per slot, 11 sectors total (44 KB).
- RP2350: 2 sectors per slot, 21 sectors total (84 KB).
- `PRESET_BASE_OFFSET = PICO_FLASH_SIZE_BYTES - sectors * 4096`.

`PICO_FLASH_SIZE_BYTES` comes from the board header: 2 MB for `pico` and `pico_w`, 4 MB for `pico2` and `pico2_w`. The preset region therefore ends at the same place on a W board, and the Pico 2 W's extra flash does not move it.

### 5.2 Device-global settings

Device-global (not per-preset) settings live in the directory sector, `PresetDirectory` version `DIR_VERSION_CURRENT` 28 (`flash_storage.c` line 1339). Examples: `uart_ctrl`, `i2c_ctrl` (survive factory reset), Control Surfaces blobs, `input_source_names`, `device_name`, `FlashOutputConfig`, `ac3`, `pwm_output`. A RAM copy, `dir_cache`, is read through `dir_ensure()`. Writers go through setters such as `preset_set_ctrl_iface()` and `dir_flush()`.

Versioning rule: every layout change bumps `DIR_VERSION_CURRENT`, freezes the previous struct as `PresetDirectory_vN`, adds a migration step in `dir_load_cache()` that validates the old CRC and copies the prefix, and pins sizes with `_Static_assert`s. New blocks append at the end. A `dir_sanitize_*()` function bounds-checks each block on load.

Size: `sizeof(PresetDirectory)` is 3,455 B (3,035 + 112 + 4 + 256 + 32 + 4 + 12). The sector is 4,096 B. That leaves **641 B**. `TRANSIENT_STAGE_BYTES` is 3,584 B on RP2040, the directory size rounded up to 256 B, so 129 B of the 641 B can be added before the stage constant must grow to 3,840 B. Growing it costs no RAM because the region is already 6,144 B (the bulk blob dominates), but the constant and its `_Static_assert` have to follow.

### 5.3 Write cost

Every directory write is a sector erase and program, about 45 ms of blackout, plus the full completion: `prepare_flash_write_operation()` fades the output and `complete_flash_write_operation_full()` restarts every output in sync. Every flash write, including a metadata-only one, interrupts the audio on all inputs. This is the intended behaviour (it keeps inter-slot alignment, see the hard constraint in `CLAUDE.md`) and cannot be skipped.

### 5.4 Where credentials and keys go

- **Wi-Fi SSID and passphrase.** Fit in the directory (32 B SSID, 63 B passphrase, a flag byte, about 100 B). A directory block follows the existing pattern: version-byte block, `dir_sanitize_*()`, a `preset_set_*()` setter, deferred through a main-loop flag like `ctrl_set_uart_pending`, survives factory reset like `uart_ctrl`. It uses 100 of the 129 B of headroom before the stage grows.
- **Bluetooth link keys.** Each bond is a 6 B address, a 16 B key and a type byte, so eight bonds are about 190 B. That exceeds the stage headroom and, more importantly, a pairing completes while Bluetooth is the active source. A directory write at that moment fades and restarts the output mid-session. A pairing happens before streaming, so a short mute is tolerable, but link keys also update (key refresh) and bonds get deleted.
- **Recommendation.** Put credentials and keys in their **own dedicated sector below `PRESET_BASE_OFFSET`**, with their own magic and CRC, written through `flash_program_staged()`. That function takes any flash offset and any length up to the stage size. This keeps radio secrets out of the preset directory's versioning and out of presets, and out of Console's bulk blob. The write is still a full completion. It needs a small allocator change in `flash_storage.c` (a new `RADIO_SECTOR_OFFSET`) and a `_Static_assert` that it sits clear of the preset region. A Pico W has 1.7 MB of free flash and a Pico 2 W has 3.6 MB, so space is no constraint.
- Wi-Fi passphrases and keys must never appear in `WireBulkParams`, in presets, in notifications, or in any GET reply.

## 6. Build system

### 6.1 Configuration

The top-level `firmware/CMakeLists.txt` takes the SDK from the `firmware/pico-sdk` submodule path and local `pico-extras`. Board and platform come from the build directory.

| Build dir | `PICO_BOARD` | `PICO_PLATFORM` |
|---|---|---|
| `build-rp2040` | `pico` | `rp2040` |
| `build-rp2350` | `pico2` | `rp2350-arm-s` |

Nothing in `firmware/DSPi` sets a board. The firmware tests `PICO_RP2350` and the `PICO_PLATFORM STREQUAL "rp2040"` condition in `DSPi/CMakeLists.txt` for platform differences.

### 6.2 What a W variant needs

- `-DPICO_BOARD=pico_w` and `-DPICO_BOARD=pico2_w` in separate build directories. Both board headers exist in `firmware/pico-sdk/src/boards/include/boards/`. `pico_w.h` and `pico2_w.h` define `PICO_FLASH_SIZE_BYTES` (2 MB, 4 MB), `CYW43_DEFAULT_PIN_WL_REG_ON` 23, `WL_DATA_OUT/IN/HOST_WAKE` 24, `WL_CLOCK` 29, `WL_CS` 25, `CYW43_WL_GPIO_LED_PIN` 0, `CYW43_WL_GPIO_SMPS_PIN` 1, `CYW43_WL_GPIO_VBUS_PIN` 2 and `PICO_VSYS_PIN` 29.
- No `PICO_DEFAULT_LED_PIN` exists on W boards. DSPi does not use that macro (it hard-codes 25), so the missing macro does nothing, which is exactly why the hard-coded 25 is a trap.
- **`PICO_FLASH_SPI_CLKDIV`.** The top-level CMake sets `add_compile_definitions(PICO_FLASH_SPI_CLKDIV=6)` before the SDK so it reaches boot2. The W board headers wrap their value in `#ifndef`, so the override still wins. Same flash chip class (W25Q), same constraint.
- A **compile define** such as `DSPI_RADIO` or `DSPI_WIFI_BT`, set through a CMake option, to gate the radio sources, the GPIO 23 and 25 code, and the pin rules. Do not key it off `PICO_BOARD` alone, so a W board can still build the plain firmware.
- A capability bit so Console knows the device has a radio. `REQ_GET_PLATFORM` carries a platform id (`WIRE_PLATFORM_RP2040` 0, `WIRE_PLATFORM_RP2350` 1). A W board is the same chip, so the platform id is not enough.

### 6.3 Avoiding the SDK's cyw43 libraries

Nothing links them today. `target_link_libraries(DSPi ...)` in `DSPi/CMakeLists.txt` lists `pico_stdlib`, `pico_multicore`, `pico_unique_id`, `hardware_*`, the three `pico_audio_*_multi` libraries, `pico_spdif_rx` and `tinyusb_device`. `pico_cyw43_arch`, `pico_cyw43_driver`, `cyw43_driver`, `lwip` and `btstack` are absent. Selecting a W board does not add them. They enter only if a target links them. The project also sets `PICO_HEAP_SIZE=0` and links no allocator, so a stack that calls `malloc` would fail to link. A from-scratch stack with static allocation fits that rule.

### 6.4 The firmware blob

- **The blob is not in the checkout.** `firmware/pico-sdk/lib/cyw43-driver/` is an empty directory (the submodule is not initialised). The files exist elsewhere on this Mac (a copy of the SDK under `~/Documents/Codex/...`). Phase 0 must either initialise that submodule or vendor the blob under a new path, and must settle the licence terms for redistribution. The plan's section 10 already flags the licence.
- **Sizes in the SDK copy.** `w43439A0_7_95_49_00_combined.h` (Wi-Fi plus CLM) is 1,389,294 B as C text. `wb43439A0_7_95_49_00_combined.h` (Wi-Fi, CLM and Bluetooth combined) is 1,433,511 B as text. `cyw43_btfw_43439.h` (Bluetooth patch) is 43,299 B as text. As binary these are roughly a third of the text size, which is consistent with the plan's 231 KB.
- **How to embed.** Do not include the `.h` arrays directly. Convert to a binary, compress offline, and embed with an assembler `.incbin` or `objcopy` into `.rodata` (flash, XIP). The default linker scripts leave unlisted `.rodata` in flash, so the blob never touches RAM. Do not add the object to the RAM pull list.

### 6.5 Linker scripts and the RAM pull list

`memmap_dspi_rp2040_xip.ld` and `memmap_dspi_rp2350_xip.ld` start from the SDK default script with hot-object excludes and a RAM pull list. The pull list copies **whole objects** to RAM (TinyUSB device core and port, `tusb.c`, `pico_time`, `hardware_timer`, `hardware_clocks`, `spdif_rx` and others), with a cold carve-out placed before it. Anything not listed runs from flash through the XIP cache. All new radio, stack and decoder code is therefore flash by default, which is what the plan assumes ("none of it counts against `.data`").

The old RP2040 "XIP linker list gotcha for control interfaces" is **obsolete**. It described the pre-XIP copy-to-RAM image where `uart_control.c` and friends had to be kept in flash by a custom list. Since the 2026-07-05 XIP migration all cold code runs from flash automatically. What survives is a rule: nothing reachable from an ISR, Core 1, or the flash window may be in flash.

Constraints for new code.

- A radio interrupt handler (if one is ever added) must be RAM-resident, because the flash window and the XIP cache make a flash handler unsafe.
- A decoder inner loop that profiling shows is slow from XIP is pulled into RAM by attribute (`__not_in_flash_func`, `.time_critical`) or a pull-list entry, and then counts against the `.data` budget.
- `scripts/check_ram_placement.py` runs four checks (A: hot symbols in RAM, B: no hot function calls into flash, B2: no flash literals in Core 1 code, C: size accounting against `scripts/ram_baseline.json` and the `.data` budgets). New hot symbols are one-line additions to its tables. It runs against built ELFs, so it needs both platforms built.

### 6.6 `.data` budgets

`DATA_BUDGET` in `scripts/check_ram_placement.py`: RP2040 77,312 B, RP2350 111,616 B.

| | RP2040 | RP2350 |
|---|---|---|
| `.data` (RAM code, rodata, data) | 73,104 B | 109,392 B |
| Budget left | **4,208 B** | **2,224 B** |

The budgets are raised deliberately and each raise is logged in `current_architecture.md`. Cold radio code does not count. A radio inner loop pinned to RAM would, and RP2350 has the thinner margin.

### 6.7 Feature-flag examples

`DSPi/CMakeLists.txt` uses `option()` plus `target_sources()` plus `target_compile_definitions()`. Examples.

- `DSPI_LOOPBACK`: `option(...)`, adds `loopback.c`, defines `DSPI_LOOPBACK`.
- `DSPI_WIRECAP`: adds `wirecap.c`, defines `DSPI_WIRECAP=1`, and adds `--wrap=gpio_set_function` and `--wrap=gpio_init` link options.
- `DSPI_CLOCK_DIAG`, `DSPI_LOOP_PROF`, `DSPI_EQ_PROF`: define-only or source-plus-define bench options. Release builds leave them OFF.
- `DSPI_AC3_BENCH`: adds sources and a generated header.
- The AC-3 and DTS decoders are gated on `NOT PICO_PLATFORM STREQUAL "rp2040"`.

The firmware tests the symbol as `#ifdef DSPI_LOOPBACK` or `#if DSPI_CLOCK_DIAG` in C. A `DSPI_RADIO` option follows the same shape and also decides whether `wifi_*.c` and `bt_*.c` join the source list. A per-codec option (`DSPI_BT_LDAC` and so on), as the plan's section 10 wants, is the same pattern.

## 7. Budgets today

### 7.1 Flash

From the build products of 2026-12-03 01:16 in `build-rp2040/` and `build-rp2350/`.

| | RP2040 | RP2350 |
|---|---|---|
| Image (`DSPi.bin`) | 316,968 B | 489,476 B |
| `arm-none-eabi-size` text / bss | 318,992 / 94,452 B | 491,512 / 262,128 B |
| Board flash | 2 MB (Pico W) = 2,097,152 B | 4 MB (Pico 2 W) = 4,194,304 B |
| Preset region at the top | 44 KB (11 sectors) | 84 KB (21 sectors) |
| Flash free for code | about 1,735,000 B | about 3,617,000 B |

The plan's 250 KB total (about 185 KB for the RP2040 scope) fits easily on both. The RP2040 scope would bring the image to roughly 500 KB of 2 MB.

### 7.2 RAM

From the architecture doc's Hardware table, last updated 2026-12-03.

| | RP2040 | RP2350 |
|---|---|---|
| SRAM | 264 KB | 520 KB |
| Free heap (`__HeapLimit - end`, nothing allocates) | 96,204 B | 154,144 B |
| `.bss` | 94,452 B | 262,128 B |
| Input capture arena | 12,288 B | 32,768 B |
| Transient region | 6,144 B | 6,400 B |

The permanent 2 KB is about 2 percent of RP2040's free RAM. The plan's note that the RP2040 build "has about 96 KB free" is correct. New static buffers go into the free gap between `.bss` and `.slot_rings`.

### 7.3 System clocks

Both platforms: **307.2 MHz**, fixed (VCO 1,536 MHz divided by 5, `core0_init()`). RP2040 uses `set_sys_clock_pll(1536000000, 5, 1)` after a brief 192 MHz start in `main()`. RP2350 uses `set_sys_clock_hz(307200000, false)` with a fall-back to 150 MHz. Vreg is 1.15 V on both. The flash clock divider is 6 (about 51.2 MHz) on both, applied by boot2 on RP2040 and by `dspi_flash_apply_clkdiv()` on RP2350. USB runs from its own PLL.

The soft VCXO trims the system PLL by up to about 2,000 ppm to follow external inputs, so the system clock is not exactly 307.2 MHz while tracking.

**The plan's section 3 says the PIO divider must follow the selectable system clock (307.2, 384, 480 MHz). That feature is not on this branch.** `grep` finds no 384 or 480 MHz in the firmware sources. It lives on the `overclock` branch. If it merges later the plan is right, and until then the SPI divider is a constant.

SPI clock at 307.2 MHz: the gSPI program spends two PIO cycles per bit, so SPI clock is PIO clock divided by 2. The radio limit is 50 MHz, so the PIO divider must be at least 3.07. An integer divider of 4 gives 76.8 MHz PIO and 38.4 MHz SPI. A fractional divider is possible but the integer value avoids jitter.

## 8. Other integration points worth recording

- **Boot order.** Control-interface init is deliberately last in `core0_init()`, after `preset_boot_load()`, pin claims and `notify_init()`, because activating a notify consumer before `notify_init()` is wiped by its consumer-table reset. A radio transport that registers a notify consumer follows the same order.
- **Boot time.** The watchdog is enabled after `core0_init()` and fires after 8 s. Radio bring-up (power, 231 KB upload, decompress, firmware boot) is hundreds of milliseconds and must be a state machine driven from the main loop, not a blocking call in `core0_init()`. USB enumeration needs `tud_task()` serviced.
- **Core 1.** Radio work stays on Core 0. Core 1 runs the EQ worker or the PWM pump and is parked by the flash lockout.
- **Presets.** The selected input source is part of each preset slot, so a preset saved while Bluetooth is selected will request Bluetooth on load. If the radio is absent or down, `input_source_selectable()` must return false so the switch is consumed as a no-op (the handler already handles that case).
- **Third-party clients.** The ESP32 front panel does strict exact-length readback on scalar replies. Adding input source values changes `INPUT.SOURCE` range and the source list reply. Check it before release, as the plan's section 12 already says.

## 9. Conflicts and oversights

Ordered by how much they change the plan.

1. **Existing GPIO 23 and 25 writes** (3.4). Not in the plan. They would power-cycle and corrupt the radio bus. Also the SMPS mode pin moves to radio GPIO 1, so the quiet-rail setting is lost until the radio is up.
2. **Selectable system clock** (7.3). Not on this branch. The plan describes it as present.
3. **PIO2 on RP2040** (3.1). It does not exist. On RP2350, PIO2 is not free when the 8-channel I2S input runs. Use PIO1.
4. **`input_source_is_spdif()` and the name table** (2.4). Two latent breakages when sources are added.
5. **Bulk chunking** (1.4). The plan assumes an existing path. It is USB only.
6. **Servo has no jitter-ring input** (2.6). "Rate matching uses the existing input servo" is true for the actuator only.
7. **Flash-write bracket is per-source** (2.4 item 8, 4.3). Not mentioned. Also: a DMA or code fetch from flash during the blackout stalls, so blob upload must not overlap a flash write.
8. **Latency option bar** (2.4 item 9). Wireless input would be offered the 0.67 and 1 ms options.
9. **Wi-Fi credentials need `VC_F_USB_ONLY`, not only `VC_F_SET_USB_ONLY`** (1.5), and pairing control needs a physical or USB gate.
10. **GPIO 29 on RP2350** (3.4). Valid for users today, so a W build must reject it.
11. **Stale names.** `is_pin_in_use()` (plan) does not exist, and `pin_used_by_fixed_peripheral()` (in `current_architecture.md`, control interfaces section) does not exist either. Both predate the claim-list design in `vendor/vc_pins.c`. The plan's text should say "the pin claim layer in `vendor/vc_pins.c`". The architecture doc text should be corrected when next touched.
12. **RP2350 RAM budget is thin.** `.data` has 2,224 B of budget left. The plan says nothing is pinned. Keep it that way, and measure any decoder loop before pinning it.
13. **RP2040 PIO1 headroom** (3.1). 2 slots to spare in the worst case with a 6-instruction driver. Load the driver first at a fixed offset.
14. **Timing data is RP2350 only.** The plan's CPU questions (open question 2) need an RP2040 loop-pass measurement first.
15. **Blob is not in the tree** (6.4).
16. **`active_input_channel_count()`** (2.4). Needs no change for stereo, but any 5.1 or 7.1 ambition does.

## 10. Suggested order for Phase 0

1. Add a `DSPI_RADIO` option and `pico_w` build directory. Gate GPIO 23 and 25 and exclude 29. Confirm the plain firmware is bit-identical when the option is off.
2. Settle the free resources on RP2040: PIO1 SM0 and the first 6 instruction slots, DMA channels 2 and 3. On RP2350: PIO1 SM0 and DMA 4 and 9.
3. Bring up the gSPI PIO program and the radio at a divider of 4, polled from `wireless_poll()`, with the blob loaded from flash.
4. Measure the RP2040 quiet loop pass with the poll in place, and a radio-held packet backlog across a forced flash write.
5. Resolve the input source enum and name table rework (2.4) on paper before any source code exists, since it changes the directory version.
