# No-Teardown Flash Completion

*Last updated: 2026-10-31*
*Status: design, not implemented*
*Platforms: RP2040 + RP2350*
*Supersedes: `silent_state_changes_spec.md` section 5 (Pillar B), which was written for the pre-ring output pools and never landed.*

## 1. Purpose

Every runtime flash write today ends by stopping every output slot and restarting it in sync. The flash window itself is already clean: the selective NVIC blackout keeps the output-ring stall alarm alive, so every slot keeps clocking correctly framed silence while the erase and program run. The clock stop comes afterwards, in the completion. `complete_flash_write_operation_full()` either calls `complete_pipeline_reset()` (USB input), whose Phase 1 disables every slot's PIO state machine, or hands off to the input's prefill handshake (SPDIF, I2S, ADAT input), whose `drain_and_disable_outputs()` does the same.

The stop happens on digital silence, so the firmware side is clean. What it exposes is the downstream device's own clock-loss behaviour. A PCM5102 with SCK grounded loses its BCK PLL and relocks. S/PDIF receivers drop lock and reacquire. Some DACs step their analog output when the clocks cease. The DAC hardware-mute pin exists to cover exactly this stop, but it is off by default and only helps DACs that have a mute input.

This spec removes the stop for the flash writes that do not change output topology. The outputs clock continuously through the whole operation. The audible result is a fade out, roughly 100 ms of silence, and a fade in, with no receiver unlock and no DAC relock.

## 2. What the rings already guarantee

The output rings make this safe without any new alignment machinery. These are the properties the design relies on, each verified in the current tree.

**The silence stamp never moves the writer.** `output_rings_stamp_silence_ahead()` and the stall alarm's 1 ms re-stamp call the ring libraries' `*_ring_silence_pump()`, which advance only `erased_frames`. `wr_frames` is untouched. After the window every enabled slot therefore shows a reader-ahead deficit of exactly the frames the reader consumed during the window, not an inflated fill. The group admission gate and the idle pump both read fill signed, so a deficit engages recovery instead of blocking writes.

**Recovery is sample-exact and identical on every slot.** On the first admitted block after the window, `output_rings_pre_give()` measures the worst deficit across enabled slots and applies one identical `*_ring_skip()` of `deficit + recovery_prewrite_fill_frames` to every enabled slot. `recovery_prewrite_fill_frames` is the fill before the last real block written, which the pre-blackout settle loop kept at the servo-regulated value. Fill therefore lands where the servo had it, in one step, with no slew. Alignment is preserved by construction because nothing stopped and every slot skipped by the same count.

**PDM and ADAT follow the same skip.** `pdm_flash_silence()` sets `pdm_force_reanchor`, so Core 1 re-seats its write lead to `TARGET_LEAD` against the free-running PDM DMA on resume. `adat_output_keepalive()` runs from the stall alarm and keeps the ADAT ring topped up through the window, and `adat_output_on_slot_skip()` mirrors the slot skip so the ADAT-to-slot offset stays exact. Both already exist for the stall bracket and need no change.

**A flash window is a producer pause.** From the rings' point of view, a 45 ms flash write is the same event as a host pausing its stream for 45 ms, which the idle pump and recovery skip handle every day without a restart. The synchronized restart in the current completion adds nothing to ring state that recovery does not already provide.

## 3. What the full completion provides, and what replaces it

| Full completion step | Why it exists | In-place replacement |
|---|---|---|
| Per-slot teardown and synchronized SM start | Historically refilled drained pools from frame 0 | Not needed. Rings never drained; recovery skip restores fill. |
| `reset_usb_feedback_loop()` | Host rate re-seed after 45 ms without feedback updates | Already done inside `flash_program_staged()` and `preset_delete()`. |
| Mute dwell floor (`output_ring_target_frames` + release ms) | Hold the envelope at zero until the restarted rings reach target and the DAC pin deasserts | A short soft-mute request covering the first block's recovery skip. |
| `dac_hw_mute_release()` | Deassert the pin after clocks restart | Not needed. The pin is never asserted (section 4.3). |
| `i2s_input_resync()` | Re-phase a slave-role I2S input after the TX master restarted | Not needed. The TX master never restarted. |
| `adat_output_resync()` | Re-anchor ADAT after the slot restart | Not needed. Keepalive and skip mirror kept it anchored. |
| SPDIF / I2S input restart | The prepare step tore RX down for the blackout | Phase 1 is USB-only, so nothing was torn down. |

## 4. Design

### 4.1 Operation classes

**Class A, in-place eligible.** The write changes no output type, pin, rate, ring target, DSP coefficient, delay length or Core 1 mode. Live state after the write is identical to live state before it.

- preset rename, startup policy, output-config mode, output-config save
- master-volume mode, master-volume save
- UART and I2C control-interface config (live apply runs before the write and does no audio work)
- Control Surfaces save
- DAC hardware-mute config (see 4.3 for the one interaction)
- preset save, and the legacy save-params path, which is `preset_save()` on the active slot
- preset delete when no deleted slot is the active slot (`preset_get_active()`)

**Class B, full completion retained.** The write or the operation around it changes live output or DSP state.

- output latency: changes `output_ring_target_frames`, and recovery would land fill on the old pre-write value, not the new target. A synchronized restart puts every slot on the new target together. (Section 7 notes how this could join Class A later.)
- preset load, factory reset, and preset delete of the active slot: these apply a whole DSP context, may change output types through `apply_restored_outputs()`, and may transition Core 1 between PDM and EQ worker. Phase 2 (section 7).
- anything that reaches `process_type_switches()`, `process_pin_changes()` or `perform_rate_change()`.

### 4.2 Eligibility gate

The in-place path is taken only when all of these hold at prepare time. Otherwise the operation runs the existing full path unchanged.

- The operation is Class A.
- `active_input_source == INPUT_SOURCE_USB`. SPDIF, I2S and ADAT inputs keep the full path until Phase 3.
- `preset_loading` is false. A true value means some other handshake owns the mute (an alt change queued a stream resync, a prefill is pending). Falling back keeps that handshake's ordering intact.
- `input_source_change_pending`, `output_type_switch_in_progress` and `rate_change_pending` are all false.

The gate is one function, `flash_write_in_place_ok(void)`, evaluated once per operation. The result is held in a file-scope `flash_completion_in_place` flag that `prepare` sets and `complete` clears, so prepare and complete can never disagree.

### 4.3 prepare_flash_write_in_place()

The existing `prepare_flash_write_operation()` is split. The fade and fence it gets from `prepare_pipeline_reset()` are shared; the mute arming and DAC assert are not.

1. `pipeline_service_producer(false)` once, as today, so the envelope starts from the freshest state.
2. `pipeline_settle_to_silence()`. This is the observed-silence settle: envelope to zero, then every reader past the latched write mark plus the longest delay line and limiter lookahead. Unchanged.
3. Core 1 EQ worker fence (the `work_ready && !work_done` spin), factored out of `prepare_pipeline_reset()` into a shared `core1_eq_fence()` so both prepares call the same thing.
4. `pipeline_hold_soft_mute(samples_for_duration_ms(freq, FLASH_WRITE_PREMUTE_MS))`. The soft-mute request keeps the envelope at zero through the write. It does not set `preset_loading`, which is what keeps every prefill block and the siggen refusal out of this path.
5. The pre-blackout fill loop, as today but without the DAC hold term: service the producer for `FLASH_WRITE_FADE_SETTLE_US` so the rings carry muted real blocks right up to the window. Skipped when no producer streams.
6. `usb_audio_drain_ring()`.
7. `output_rings_stamp_silence_ahead()`, as today.

**No DAC hardware mute.** The pin exists to cover a clock stop. There is none here. Asserting it would add the configured hold to every save, and on release the DAC would run its own analog ramp over what the digital fade already covers. `dac_hw_mute_assert()` is simply not called, so `s_lifecycle_asserted` stays false and nothing is owed at completion. The one interaction is the DAC-mute config write itself: `dac_hw_mute_init()` carries an asserted lifecycle mute across a re-apply. On the in-place path nothing is asserted, so `carry_assert` is false and the pin comes up at its idle level, which is correct because the outputs are clocking silence.

**No input teardown.** USB is the only Phase 1 source, and the USB ring was drained. SPDIF and I2S RX are not running, so nothing is stopped and nothing is owed a restart.

### 4.4 The write primitives

`flash_program_staged()` and `preset_delete()` are unchanged. The stall bracket, Core 1 lockout, `pdm_flash_silence()`, selective blackout and feedback re-seed all stay exactly as they are. Their trailing re-arm (`preset_mute_counter = flash_mute_hold_samples(); preset_loading = true;`) also stays, because `preset_load()` depends on it. The in-place completion converts it, see 4.5. `preset_save()` sets `preset_loading` itself before its first write for the same reason, and the same conversion covers it.

### 4.5 complete_flash_write_in_place()

Runs synchronously after the write, before the main loop runs any producer service.

1. Convert the primitives' re-arm into a soft-mute request. `preset_loading = false; preset_mute_counter = 0;` then `pipeline_hold_soft_mute(dwell)` with `dwell = samples_for_duration_ms(freq, FLASH_IN_PLACE_DWELL_MS)`, `FLASH_IN_PLACE_DWELL_MS = 10`. The dwell only has to outlast the first processed block, which is the block whose pre-give runs the recovery skip. The envelope advances only when a block is processed, so the fade-up cannot begin before recovery has run. The conversion is race-free: the envelope and `preset_loading` consumers on the audio path run from `process_input_block()` on this thread, which has not run since the write. The USB ISR reads `preset_loading` only to suppress gap statistics (4.6).
2. Clear `flash_completion_in_place`.
3. Nothing else. No feedback reset (already done in the primitive), no pipeline reset, no DAC release, no input restart, no resync.

The envelope then fades back up over the normal 8 ms ramp once the dwell expires, against rings whose fill the recovery skip has already restored.

### 4.6 Statistics that must excuse the window

Two counters would otherwise log every save as a fault.

- `output_rings_pre_give()` judges a dry episode as owed unless `preset_loading` is set or the stream is closed. The in-place path leaves `preset_loading` false, so the post-window recovery would count as an overrun. Add the soft-mute request to the excuse: a new `pipeline_mute_window_active()` returns `preset_loading || preset_mute_request_counter > 0`, and the `owed` test uses it. The comment there already describes the intent ("any part in a mute window excuses it").
- `uac1_driver_xfer_cb()` counts a packet gap between 2 ms and 50 ms as an underrun unless `preset_loading` is set. The 45 ms window plus settle sits inside that range. Gate it on the same `pipeline_mute_window_active()`.

### 4.7 Call-site changes in main.c

Each Class A handler replaces its bracket pair with a mode-selecting pair:

```c
flash_write_begin(FLASH_OP_METADATA);   // picks in-place or full, sets the flag
preset_set_name(slot, name);
flash_write_end();                       // dispatches on the flag
```

`flash_write_begin()` evaluates `flash_write_in_place_ok()` only for `FLASH_OP_METADATA` and `FLASH_OP_SAVE`; `FLASH_OP_FULL` (latency, and anything Phase 2 has not migrated) always takes the full path. The preset-delete handler passes `FLASH_OP_FULL` when the mask includes `preset_get_active()`, otherwise `FLASH_OP_METADATA`. The existing `apply_restored_outputs()` branch in that handler is unchanged because it only triggers on an active-slot delete, which is already full.

The warning comment above `complete_flash_write_operation_full()` stays, reworded: the light path it forbids resumed halted clocks mid-frame; this design never halts them and runs the same ring recovery as a host pause.

## 5. Timeline of one in-place preset save (USB input, 48 kHz)

| Phase | Duration | Wire |
|---|---|---|
| Envelope fade to zero | 8 ms | audio ramping down |
| Settle until readers pass the mark plus delay lines | delay-dependent | silence |
| Pre-blackout fill loop | 30 ms | muted real blocks |
| Slot write: stall bracket, lockout, blackout | ~45 ms | stall-alarm silence |
| Directory write, same bracket | ~45 ms | stall-alarm silence |
| First block: recovery skip, dwell | 10 ms | silence |
| Envelope fade to unity | 8 ms | audio ramping up |

Clocks run throughout. The current full path adds the teardown, the synchronized restart and the `output_ring_target_frames` dwell on top of this, and stops every clock once.

## 6. Hazards a future edit must not reintroduce

- **Do not set `preset_loading` on the in-place path.** It is the prefill handshake signal for SPDIF, I2S and ADAT, and the non-USB siggen refusal. Setting it would make Phase 3 silently drain the outputs.
- **Do not reset any ring in the completion.** `*_ring_reset()` restarts the frame counter and the SPDIF phase, which only a synchronized start may follow.
- **Do not add a partial write or per-slot skip.** All-or-nothing writes and one identical group skip are what keep `wr_frames` equal across slots. See the ring migration gotchas in `current_architecture.md`.
- **The stall bracket must still enclose every flash primitive.** The in-place path depends on the stamp running through the window; the completion assumes a reader-ahead deficit, never stale content.
- **The settle must run before the fence.** The settle dispatches EQ work to Core 1; fencing first would wait on work that keeps arriving.

## 7. Phased scope

**Phase 1 (this spec).** Class A operations on USB input. Expected to cover the common case: saving, renaming, Control Surfaces and configuration edits while listening over USB.

**Phase 2: preset load, factory reset, active-slot delete without topology change.** Same completion, plus:
- `apply_restored_outputs()` must report no transition. With a transition the existing full path stays.
- Core 1 mode transitions (PDM to EQ worker and back) must be shown not to move the PDM anchor relative to the slots. `pdm_set_enabled()` and the PDM start anchor need a bench measurement.
- Whole-context coefficient replacement must zero recursive filter state. The July 2026 bench round traced a residual pop at fade-in to old PEQ and crossover state running through new low-frequency coefficients. That fix (`biquad_reset_state()` inside `dsp_recalculate_all_filters()`) was reverted on 2026-07-19 and is not in the tree. It is a prerequisite, not an option.
- Output latency can join Class A by forgetting the anchor: set every enabled slot's `recovery_prewrite_fill_frames` to `UINT32_MAX` before the write, so the recovery lands fill on the new target through the `fresh` branch of `output_rings_pre_give()`. PDM's forced re-anchor already targets `TARGET_LEAD`; ADAT would need `adat_need_local_resync`. Design separately.

**Phase 3: SPDIF, I2S and ADAT inputs.** The prepare step currently tears SPDIF and I2S RX down because the decode-timeout alarm used to fire on the blackout edge. That alarm is now masked through the window, but it is latched, so it fires right after `flash_irq_blackout_end()` and would be treated as lock loss. Prerequisites:
- Suspend or re-arm the decode-timeout deadline around the window from the blackout end hook, on both RX paths.
- Measure the capture-arena ring depth against two back-to-back 45 ms windows (preset save). A ring shorter than the window loses framing and forces a relock, which is the clock stop this spec removes.
- Discard the backlog on resume (`spdif_input_discard_queued()` exists) and re-anchor delivery to the live tail, then re-seed the long-window rate estimator so the 90 ms hole does not read as a rate step.
- ADAT RX already free-runs through the window and its lock block drains only on `preset_loading`, which the in-place path never sets. ADAT is therefore the cheapest Phase 3 source and the one to bench first.

**Out of scope.** The USB stream restart on alt changes (`stream_restart_resync_pending`) still runs `complete_pipeline_reset()`. It is not a flash write and has its own fill semantics; the same ring argument applies and it is a candidate for the same treatment later.

## 8. Hardware verification

The new observable is the receiver and DAC side. Firmware counters alone cannot prove this.

1. Preset save x50 during a 1 kHz sine over USB. S/PDIF receiver unlock counter must stay at 0 (today it increments once per save). No click on S/PDIF, I2S or PDM outputs.
2. Same with a PCM5102 in BCK-PLL mode (SCK grounded). No distortion after any save, since the PLL never loses BCK.
3. Metadata writes (rename, Control Surfaces save, DAC-mute config) during playback: silence through the window, fade back up, no stuck mute.
4. Inter-slot skew after 100 mixed Class A operations: capture two slots, 0 samples of drift. Compare the per-slot `underrun_frames` deltas from `tools/dspi_test`; they must be equal across slots after every operation.
5. PDM versus slot 0 offset before and after 50 saves, measured on the wire.
6. RP2350 with ADAT output enabled: lightpipe stays framed, ADAT-to-slot-0 offset unchanged across saves (`slip_count` stays 0).
7. Console underrun and overrun counters do not increment per save (section 4.6).
8. DAC hardware mute configured and enabled with a long hold (WM8741 85 ms): in-place saves complete faster than today and the pin is never driven; a Class B operation still asserts and releases it.
9. Alt toggle (2ch/8ch flap) during a save: the queued stream resync still runs its own full reset afterwards, no stuck mute.
10. RP2040 and RP2350, 44.1/48/96 kHz, and a non-streaming host (alt 0) where the settle is immediate.

## 9. Cost

- No new buffers. One file-scope flag, one shared fence helper, one eligibility predicate, one small completion. The split prepare removes more lines from `prepare_flash_write_operation()` than it adds.
- Flash writes on USB input finish sooner: no teardown, no restart, no `output_ring_target_frames` dwell, no DAC hold.
- `check_ram_placement.py` is unaffected: nothing new runs during the window.

## 10. File inventory

| File | Change |
|---|---|
| `firmware/DSPi/main.c` | `core1_eq_fence()`, `flash_write_in_place_ok()`, `flash_write_begin()/end()`, `prepare_flash_write_in_place()`, `complete_flash_write_in_place()`, Class A call sites, delete-handler slot check |
| `firmware/DSPi/audio_pipeline.c/.h` | `pipeline_mute_window_active()`, owed-episode test |
| `firmware/DSPi/usb_audio.c` | packet-gap statistic gated on `pipeline_mute_window_active()` |
| `firmware/DSPi/flash_storage.c` | unchanged |
| `Documentation/current_architecture.md` | "Flash Operation Safety" completion policy, "DAC Hardware Mute" flash paragraph, comparison table unchanged |
