# Bluetooth Audio Input: Implementation Plan

*Status: plan only, nothing implemented. Written 2026-11-06.*

## 1. Summary

DSPi can receive Bluetooth audio from phones and computers on the Pico 2 W for no new RAM. Every buffer and every byte of the Bluetooth stack's working memory lives in the existing input capture arena, which is free whenever USB or Bluetooth is the active input. The arena is 32 KB on RP2350 and the whole Bluetooth receiver needs an estimated 24 KB. The RP2040 (Pico W) arena is only 12 KB, so Bluetooth there costs about 12 KB of new RAM.

The feature does what a user expects of a Bluetooth speaker. Phones pair with no PIN and reconnect automatically. The phone's volume buttons drive DSPi's user volume, and DSPi's own volume changes move the phone's slider. Play, pause and track skip can be sent from control surfaces and the IR remote. Video stays in lip sync because DSPi reports its latency to the phone. When the active input is USB, the radio stays on in standby and DSPi switches to Bluetooth by itself when the phone starts playing.

The plan reuses existing machinery wherever it exists. The soft VCXO and input servo do rate matching, so no resampler is needed and the audio stays bit-transparent. The compressed-frame ring and just-in-time decode follow the AC-3 stream layer (`ac3-dts-decode` branch). Volume goes through `update_user_volume()`. Bond storage goes in the preset directory. Pairing and transport buttons are control-surface nouns.

## 2. Scope

**In scope.**

- A2DP sink with SBC, at 44.1 and 48 kHz. SBC is the only codec every source must support.
- Pairing with Secure Simple Pairing in "Just Works" mode (no PIN, no screen needed).
- Up to four remembered devices, with automatic reconnection to the most recent one.
- AVRCP absolute volume in both directions, mapped onto user volume.
- AVRCP play, pause, next and previous, driven from control surfaces, the IR remote and the vendor interface.
- AVDTP delay reporting, so phones delay video to match DSPi's latency.
- Standby while USB is the input, with automatic switching to Bluetooth on play.

**Out of scope, with reasons.**

- **AAC, aptX and LDAC.** AAC needs an estimated 12 KB or more of extra RAM and its own patent licence. aptX and LDAC are licensed codecs with no free decoder. iPhones fall back to SBC when the sink offers only SBC.
- **LE Audio (LC3).** No source confirms that the CYW43439 supports it.
- **Hands-free calling (HFP).** It needs a microphone path and the mSBC packet-loss concealment state, and SCO on the Pico W has a history of problems.
- **Track metadata display.** It is cheap to add later but needs a text buffer and display work, and no user expects it from a speaker.
- **Two phones connected at once (multipoint).** A second connection doubles the largest buffers. A second phone can connect once the first disconnects.

## 3. Hardware and licensing

Bluetooth needs a board with the Infineon CYW43439 radio. In practice that means a Pico W (RP2040), a Pico 2 W (RP2350) or a custom board built on Raspberry Pi's RM2 module. The plain Pico and Pico 2 builds are unchanged.

**Licence limit.** The free BTstack licence for Raspberry Pi parts covers only products that use or are derived from the Pico W, Pico 2 W or RM2 (`pico-sdk/src/rp2_common/pico_btstack/LICENSE.RP`). A custom board with a bare CYW43439 chip is arguably not covered. Third-party DSPi products must use one of those modules or buy a BTstack licence from BlueKitchen.

**Qualification.** A product sold with Bluetooth may need its own Bluetooth SIG listing. The 2026 fees run from $6,000 to $12,000 per listing depending on membership tier. BTstack is already qualified as a host stack (DN Q331293), which simplifies the listing. This is a product-maker's cost, not a firmware task, but it should appear in the release notes for the W builds.

**Fixed pins.** The radio uses GPIO 23 (power), 24 (data), 25 (chip select) and 29 (clock) on both W boards. Two consequences follow.

- DSPi's heartbeat LED toggles GPIO 25 (`main.c` in `core0_init()` and the main loop). On W builds that pin is the radio's chip select, so the heartbeat must be compiled out. The W boards' LED sits on the radio's own GPIO 0.
- `is_pin_in_use()` must reject GPIO 23, 24, 25 and 29 on W builds, so no output, input or control surface can claim them.

## 4. RAM budget

The figures below come from compiling SDK 2.2.0's BTstack and cyw43-driver sources for Cortex-M0+ at `-Os`. They are object-file sizes, not a linked image, so Phase 0 must confirm them with a real link.

| Item | Size | Notes |
|---|---|---|
| BTstack core, A2DP sink, AVDTP, AVRCP, SDP | 6.8 KB | Minimised config (see 4.1). The example config is 11.1 KB. |
| SBC decoder state | 4.8 KB | Includes 2.1 KB of HFP concealment state that A2DP never uses. Removing it needs a library patch, so the plan keeps it. |
| CYW43 driver state | about 3 KB | `spid_buf` is 2 KB. The rest of `cyw43_t` is unmeasured. |
| HCI receive buffer | 1.1 KB | Sized by the ACL payload limit. |
| Compressed jitter buffer | 8 KB | About 190 ms of SBC at the highest quality phones send (see 6.2). |
| Glue: TLV, poll context, counters | under 0.5 KB | Estimate. |
| **Total** | **about 24 KB** | |

| Platform | Arena | Fits? | New RAM |
|---|---|---|---|
| RP2350 (Pico 2 W) | 32,768 B | Yes, about 8 KB spare | None in the arena. Under 0.5 KB permanent (6.7). |
| RP2040 (Pico W) | 12,288 B | No | About 12 KB, by growing the arena. Free heap is 59 KB, so this fits. |

### 4.1 Minimised BTstack configuration

Most of the stack's memory is copies of one packet buffer, so the two settings that matter are the packet size and the number of connections.

- `HCI_ACL_PAYLOAD_SIZE` 1021. This is the largest classic Bluetooth packet (3-DH5), and phones use it for audio. The SDK example's 1691 is sized for Bluetooth Low Energy throughput and is not needed.
- `MAX_NR_HCI_CONNECTIONS` 1, `MAX_NR_AVRCP_CONNECTIONS` 1, `MAX_NR_AVDTP_CONNECTIONS` 1, `MAX_NR_AVDTP_STREAM_ENDPOINTS` 1.
- `MAX_NR_L2CAP_CHANNELS` 4 (SDP, AVDTP signalling, AVDTP media, AVRCP).
- `NVM_NUM_LINK_KEYS` 4. The keys live in the preset directory (6.6), not in a BTstack flash bank.
- No `HAVE_MALLOC`. DSPi links no `malloc`, and BTstack then uses static pools.
- Keep the SDK example's controller-to-host flow control with three 1 KB buffers in the radio. Those buffers are in the radio's memory, not the Pico's, and they prevent overruns on the shared SPI bus.
- Classic only. Disable BLE (`ENABLE_BLE`), so none of the LE pools are compiled.

### 4.2 Putting the stack's memory in the arena

The arena is a C union, but BTstack's memory is hundreds of `static` variables spread across its source files. They cannot be moved into the union by hand. The linker can place them there instead.

1. Give the arena its own output section (`.input_arena`, `NOLOAD`) in both XIP linker scripts.
2. Wrap that section and a new `.bt_ram` section in a GNU `ld` `OVERLAY ... NOCROSSREFS` block. Overlay members share one address range. `.bt_ram` collects `.bss` and `COMMON` from the BTstack, cyw43-driver, SBC and DSPi Bluetooth objects by path pattern.
3. `NOCROSSREFS` makes the link fail if any code outside the Bluetooth objects references a Bluetooth variable directly, or the reverse. That turns the ownership rule into a build-time check.
4. A size assertion in the linker script fails the build if `.bt_ram` plus the jitter buffer exceeds the arena.
5. `input_arena_claim(INPUT_ARENA_BLUETOOTH)` zeroes the whole arena before the stack initialises, because the previous owner left its data there and the stack expects zeroed statics.

The BT objects' `.data` (initialised statics) stays outside the overlay. Phase 0 must list it and confirm that a restart does not depend on its boot-time values. A new `scripts/check_bt_overlay.py` reports both sections and runs beside `scripts/check_ram_placement.py`.

**The risk in this design.** It requires BTstack and the CYW43 driver to start cleanly from zeroed memory after a full shutdown, many times per boot. BTstack has no full deinit, so "shutdown" means powering the radio off and abandoning the stack's state. Phase 0 tests this with 100 start and stop cycles. If it fails, the fallback is to give `.bt_ram` dedicated RAM (about 16 KB) and keep only the jitter buffer in the arena. RP2350 has 122 KB of free heap, so the fallback still fits.

## 5. Lifetime and input-source model

Bluetooth becomes input source 7 (`INPUT_SOURCE_BLUETOOTH`), present only on W builds. The radio and stack run whenever the arena is free for them.

| Active input | Arena owner | Bluetooth state |
|---|---|---|
| USB | Bluetooth | Standby: radio on, connectable, bonded phone may connect. Audio is ignored until the source switches. |
| Bluetooth | Bluetooth | Active: audio plays. |
| S/PDIF, I2S, ADAT | That receiver | Off: radio powered down, phone disconnected. |

*Superseded 2026-12-08:* the shipped host has its own 4,960 B of `.bss` and stays on behind every input, S/PDIF, I2S and ADAT included (reachable only as `BT_CFG_AUTO_SWITCH` allows). Only the playout uses the arena, while Bluetooth is the input. See "Bluetooth host memory" in `Documentation/current_architecture.md`.

USB claims nothing from the arena today, which is what makes standby free. The existing deferred switch handler and `stop_foreign_input_receivers()` already stop every receiver that is not the target before a new one starts. Bluetooth joins that list, so a switch to S/PDIF shuts the radio down before the S/PDIF receiver claims the arena.

**Auto-select.** While USB is the input and Bluetooth is in standby, the phone starting playback (AVDTP start) queues a switch to Bluetooth through `pending_input_source`, the same path the vendor command uses. When the phone disconnects, DSPi queues a switch back to USB if USB was the input before. Pausing does not switch back, since users pause and resume constantly. Auto-select is a device-global setting, on by default. It never fires while S/PDIF, I2S or ADAT is selected, because the radio is off then.

**Start-up time.** Starting the radio downloads the 231 KB radio firmware over SPI, which takes about 50 ms at 38 MHz, then boots the radio. A bonded phone then reconnects in one to three seconds. Switching from S/PDIF to Bluetooth therefore takes a few seconds before sound. Standby makes the common USB case instant.

**Resources.** The CYW43 driver claims one PIO state machine and two DMA channels at start-up and releases them at shutdown. When Bluetooth runs, the input receivers do not, so their resources are the natural home.

- RP2350: PIO2 is entirely free, and DMA 5 and 6 are free.
- RP2040: PIO1 SM1 and SM2 are free, and DMA 4 and 5 are free. Phase 0 must check that PIO1's instruction memory holds the PDM program and the CYW43 SPI program together.

The driver picks resources with `pio_claim_free_sm_and_add_program_for_gpio_range()` and `dma_claim_unused_channel()`. DSPi must claim its fixed channels first, which it already does at boot, and must check after start-up that the driver landed on the expected PIO block. PIO0 is full and must never be chosen. If the claim order cannot guarantee it, set `CYW43_SPI_PIO_PREFERRED_PIO`.

**SPI clock.** The driver defaults to a PIO divider of 2, which gives an SPI clock of sys_clk/4. At 307.2 MHz that is 77 MHz, well above the radio's 50 MHz limit. Build with `CYW43_PIO_CLOCK_DIV_DYNAMIC` and set the divider from the actual system clock before radio start-up: 4 at 307.2 MHz (38.4 MHz SPI) and at 384 MHz (48 MHz), and 5 at 480 MHz (48 MHz). The selectable-system-clock feature must reapply the divider when it changes the clock while Bluetooth runs. The soft VCXO's trim of under 1000 ppm does not matter at these margins.

**Servicing.** Use the SDK's polled mode (`pico_cyw43_arch_poll`) and call the poll from the main loop through the background job runner. That matches DSPi's no-RTOS, no-heap design and keeps all stack code on core 0, outside interrupt context. The main loop's quiet pass is about 75 µs, far faster than Bluetooth needs. During a flash-write blackout nothing is polled for about 45 ms. The radio buffers packets meanwhile, and the jitter buffer covers the gap.

## 6. Audio path

### 6.1 Codec negotiation

Advertise SBC at 44.1 and 48 kHz, all channel modes, 4 to 16 blocks, 4 or 8 subbands and bitpool 2 to 53. Capping the bitpool at 53 bounds the size of a frame and therefore the jitter buffer. Android itself caps SBC at bitpool 53, so the cap costs no quality in practice. Most phones send 44.1 kHz.

### 6.2 Compressed jitter buffer and just-in-time decode

Phones deliver audio in bursts, several SBC frames per packet, with tens of milliseconds of irregularity. A buffer must absorb that. Storing the audio compressed rather than decoded is the largest single RAM saving in this plan. An SBC frame at bitpool 53 is 119 bytes for 128 stereo samples, about a fifth the size of the same audio as 16-bit PCM.

- The ring holds raw SBC frames in the arena, 8 KB, which is about 190 ms at the highest bitrate.
- The target fill is about 100 ms. The BTstack demo uses 174 to 232 ms. DSPi can run lower because the servo (6.3) holds the fill steady rather than letting it wander.
- Decode happens just in time on core 0 from the main loop, one SBC frame (128 samples) at a time, into the decoder's own PCM buffer. The decoded samples go to `process_input_block()` in the same way the S/PDIF live-tail delivery does. This follows the AC-3 stream layer's design: compressed frames in the arena, decoded only when due.
- RTP sequence numbers detect lost packets. A gap is filled with silence for the missing duration so the timeline stays intact. SBC has no concealment for A2DP.

### 6.3 Rate matching with the soft VCXO

The phone's clock sets the audio rate, so DSPi's outputs must follow it. The soft VCXO already does this for S/PDIF, ADAT slave and I2S slave by trimming the system PLL. Bluetooth reuses it through `input_servo`, with no resampler. That saves the resampler's RAM and CPU and keeps the audio bit-exact.

- **Rate term.** Count decoded frames against `time_us_64()` over a long window (8 to 16 s), the same estimator style the S/PDIF path uses. Packet arrival is much noisier than S/PDIF blocks, but over a long window the noise averages out. Phone clocks are within about 100 ppm of nominal, far inside the VCXO's ±1000 ppm range.
- **Fill term.** Use the jitter buffer's depth, not an output ring's fill. `input_servo_apply()` takes an output slot index for its fill term, so it needs a sibling entry point that takes a fill error in frames directly.
- **Rate changes.** A switch between 44.1 and 48 kHz goes through the existing rate-change path and `complete_pipeline_reset()`, exactly like an S/PDIF source changing rate.

### 6.4 Start, stop and dropouts

- **Start.** On AVDTP start, fill the ring to the target, seed the servo with `input_servo_seed()`, then unmute through the same fade-up S/PDIF uses after lock.
- **Pause or stop.** On AVDTP suspend, play out what is buffered, then fade. `pipeline_producer_is_streaming()` reports false, so the signal-generator idle pump and the other idle paths behave as they do for an unlocked S/PDIF input.
- **Underrun mid-stream.** Fade to silence, keep the outputs running and refill the ring to the target before fading back up. The output rings never stop and only the sample data changes, so slot alignment cannot be affected.

**Slot alignment.** Bluetooth never starts or stops outputs on its own. Rate changes and source switches use `complete_pipeline_reset()` like every other input. The VCXO trim scales every output clock identically. No part of this plan touches inter-slot phase.

### 6.5 CPU

No published SBC decode cost exists for Cortex-M0+ or M33. SBC is a light codec with a fixed-point synthesis path. Phase 0 must measure it on both cores at 307.2 MHz with the same bench method the AC-3 work used. The pass gate is under 10% of core 0 on RP2040 with a typical DSP load. BTstack's own processing per packet is small by comparison.

### 6.6 Pairing and bond storage

- **Mode.** Secure Simple Pairing, IO capability "NoInputNoOutput" (Just Works), general bonding. This is BTstack's default. The phone shows no PIN, and nothing is needed on the device.
- **Identity.** The local name is the existing device name (`device_name_spec.md`), updated live when the user renames the board. Class of Device is 0x240414 (Rendering and Audio services, Audio/Video major class, Loudspeaker minor class), so phones show a speaker icon.
- **Visibility.** *As implemented (2026-12-08):* the stored discoverable and connectable bits apply only while Bluetooth is the selected input. Otherwise the device writes scan 0 and drops any link, so a phone cannot play into an input nobody hears. With the auto switch bit (`RADIO.BT_CONFIG` 8) the stored bits apply whenever the host runs, and a phone starting a stream switches the input to Bluetooth (current_architecture.md "Bluetooth reachability and auto switch"). *Original plan:* the device is always connectable while the radio is on, so bonded phones can reconnect. It is discoverable (visible to new phones) only during a pairing window of 120 s. The window opens automatically when the radio starts with no bonds stored. Otherwise it opens on a pairing request from a control surface, the IR remote or the vendor interface. Limiting discoverability matters because Just Works lets anyone in range pair while the device is visible.
- **Reconnection.** Implemented 2026-12-08 (current_architecture.md "Bluetooth reconnect"). When the host reaches READY reachable and connectable, and whenever page scan turns back on, it pages each bonded phone once, most recently paired first, with a 3.2 s page timeout, and stops after the last. It never pages again after a link that was up goes down. A phone that still holds the link from before a quick restart either refuses with 0x0B or ignores the page. After the other bonds have had their page, it is paged again within a 40 s window: every 3 s after a refusal, and every 10 s (3 pages at most) after a timeout of the newest bond. The phone that answers is authenticated with its stored key (never paired afresh), and the DSPi opens AVDTP signalling and runs Discover, Get Capabilities, Set Configuration and Open, then the media channel. The phone sends Start when it plays. A phone calling in, or starting its own AVDTP first, wins.
- **Storage.** Implement BTstack's TLV interface (`btstack_tlv_t`) on top of the preset directory instead of linking `pico_btstack_flash_bank`. The SDK's flash bank defaults to the last two sectors of flash, which collides with DSPi's preset sectors. Four bonds at 24 bytes each (address, link key, key type, recency) plus a few settings bytes take about 100 bytes of the directory. This bumps the directory version.
- **Flash writes.** A new link key arrives only when a phone pairs, not on every connection. The write goes through the existing metadata-write path from the main loop. Pairing happens before audio plays, so the write's pipeline restart is not heard.
- **Forget.** One command forgets a single device or all of them. Factory reset forgets all of them. *As implemented (2026-12-10):* `RADIO.WIFI_FORGET` scope 2 forgets every pairing; factory reset keeps bonds and every other radio setting.

### 6.7 Permanent RAM

Under 0.5 KB is permanent: the bond records in `dir_cache`, the settings, and the Bluetooth objects' `.data`. Phase 0 measures the `.data` part.

## 7. Volume and controls

### 7.1 Absolute volume

DSPi registers both AVRCP roles, as the BTstack demo does. The target role (category 2, amplifier) receives volume, and the controller role (category 1) sends play and pause. Once category 2 is declared, absolute volume is mandatory, so phones with it enabled use it.

- **Phone to DSPi.** The phone's `SetAbsoluteVolume` (0 to 127) maps onto the user volume index (0 to 60, 1 dB steps) and is applied with `update_user_volume()`. That is the vendor-channel path, so it always applies, drives the loudness tables and the notify, and is saved with presets like any user volume change.
- **DSPi to phone.** Any other change of user volume while a phone is connected (control surface, Console, IR remote, preset load) is sent to the phone with `avrcp_target_volume_changed()`, so the phone's slider follows.
- **Mapping.** 127 is 0 dB, 0 is mute, and the values in between map linearly in dB across the 60 dB range. A phone with 15 to 25 volume steps then moves 2.5 to 4 dB per step, which is how most commercial sinks behave. The reverse mapping rounds to the nearest phone step, and DSPi suppresses the echo of its own change.
- **On connect.** DSPi reports its current volume. The phone may then set its own remembered level. Either outcome is correct, and the most recent writer wins as it does today.
- **Phones without absolute volume.** The phone scales the audio itself. DSPi's user volume stays where it was. Nothing extra is needed.
- **Mute.** AVRCP has no mute. Volume 0 maps to index 0, which is already silent.

### 7.2 Transport controls

AVRCP pass-through commands (play, pause, play/pause toggle, next, previous) are exposed as control-surface nouns, so any button, encoder press or IR code can be bound to them. They do nothing when no phone is connected. The same nouns cover "enter pairing mode" and "disconnect". Each new noun raises the capability version, so the Console and the ESP32 front panel must accept the new range before release.

### 7.3 Delay reporting

AVDTP delay reporting tells the phone how long audio takes from arrival to the speaker, so video players delay the picture to match. DSPi reports the jitter buffer target, one SBC frame of decode, the output latency option (`output_latency.c`) and any engaged lookahead (the limiter's 32 samples). The report is resent whenever one of those changes. Without it, video on the phone runs about 100 to 150 ms ahead of the sound.

## 8. Control protocol and Console

- **Vendor commands.** Allocate them from free opcode space at implementation time. They are get status, set Bluetooth enable, set auto-select, open the pairing window, disconnect, list bonded devices, forget a device or all devices, and send a transport command.
- **Status.** Report state (off, standby, discoverable, connected, streaming), the peer's name and address, the codec parameters (rate, bitpool, channel mode), jitter-buffer fill, and counters for underruns, lost packets and decode errors.
- **Notify.** Add one event for state changes and one for pairing-window open and close. Each needs both the push and a `notify_peek_next_for()` case.
- **Persistence.** All Bluetooth settings and bonds are device-global and live in the directory. None are per-preset.
- **Console.** It needs a Bluetooth input in the source list, a pairing button, the bonded-device list with forget, and the status fields. It reads the board type to decide whether to show any of this.
- **External clients.** A new input-source value can break clients that validate the source list strictly. Check the ESP32 front panel client before release.

## 9. Build and release

- **New build directories.** Add `build-rp2040w` (`PICO_BOARD=pico_w`) and `build-rp2350w` (`PICO_BOARD=pico2_w`), each with `DSPI_BLUETOOTH=1`. Plain builds keep `DSPI_BLUETOOTH=0` and compile none of this.
- **Flash.** The radio firmware is 231 KB, the Bluetooth patch 7 KB, BTstack about 93 KB and SBC about 9 KB, so roughly 340 KB in total. The RP2040 image is 288 KB today, so a W image is about 630 KB, well inside 2 MB.
- **XIP.** All Bluetooth code runs from flash. If the SBC synthesis loop proves hot enough to matter, pin only that function in RAM and record it in the RAM placement check.
- **Release process.** Releases grow from two UF2s to four. `CLAUDE.md`, the Console's bundled-firmware list and the Console's own release steps all need updating.

## 10. Phases

**Phase 0: feasibility bench.** This phase decides whether the zero-RAM design holds. It is done in a bench build on a Pico 2 W and a Pico W.
- Bring the radio up at 307.2 MHz with the dynamic SPI divider and pair a phone.
- Link a minimal sink and record the real `.bss` and `.data` of every Bluetooth object.
- Run 100 radio start and stop cycles from zeroed memory, with a phone reconnecting each time.
- Measure SBC decode cycles per frame on both cores.
- Check PIO1 instruction memory on RP2040.
- Gate: RP2350 total under 30 KB, restart cycles clean, decode under 10% of core 0 on RP2040.

**Phase 1: build plumbing.**
- Add the W board variants, `DSPI_BLUETOOTH`, the GPIO reservations and the heartbeat removal.
- Add the linker overlay with `NOCROSSREFS` and the size assertion, plus `INPUT_ARENA_BLUETOOTH` and `check_bt_overlay.py`.

**Phase 2: audio.**
- Add `INPUT_SOURCE_BLUETOOTH`, the compressed ring and just-in-time decode.
- Add the start, stop and underrun handling and the servo entry point with its fill term.
- Route rate changes through the existing path.
- At the end of this phase, music plays from a phone paired from the bench build.

**Phase 3: pairing and persistence.**
- Add the TLV store in the directory, the pairing window, reconnect to the last device, and forget.
- Bump the directory version.

**Phase 4: AVRCP and delay reporting.**
- Add absolute volume in both directions and the transport controls with their control-surface nouns.
- Add delay reporting.

**Phase 5: standby and auto-select.**
- Run Bluetooth while USB is the input.
- Add auto-select on play and the return to USB on disconnect.

**Phase 6: protocol, Console, docs.**
- Add the vendor commands, notify events and Console UI.
- Add the architecture doc section, the RP2040 vs RP2350 table and the release process changes.

## 11. Verification

- **Interoperability.** Test pairing, reconnection, volume both ways, transport and delay reporting with an iPhone, a Pixel, a Samsung phone, a Mac and a Windows PC.
- **Soak.** Run one hour of continuous playback at 44.1 and at 48 kHz with no underruns, and with the phone's Wi-Fi active.
- **Servo.** Log the jitter-buffer fill and the VCXO trim through a long session. The fill must stay near target with no slow drift.
- **Slot alignment.** Check inter-slot phase across Bluetooth start, stop, underrun, 44.1/48 kHz changes, auto-select switches and switches to and from every other input.
- **Arena ownership.** Switch rapidly between USB, Bluetooth and S/PDIF. There must be no arena panic, and the radio must be off whenever another receiver holds the arena.
- **Flash.** Pair while audio plays and confirm the bond write's restart is clean. Confirm that presets and bonds survive each other's writes.
- **Clock.** Change the system clock option while Bluetooth runs and confirm that the SPI divider follows.

## 12. Open decisions

1. **RP2040 support.** On the Pico W, Bluetooth costs about 12 KB of permanent RAM and its CPU headroom is unproven. One option is to ship RP2350 only.
2. **Auto-select default.** This plan turns it on. It could ship off instead.
3. **Return on disconnect.** This plan returns to USB when the phone disconnects. The alternative is to stay on Bluetooth until the user switches input.
