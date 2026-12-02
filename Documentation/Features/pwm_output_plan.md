# PWM Output Type: Plan and Simulation Results

*Drafted 2026-12-02, reworked the same day around the pulse FIFO design. Model and prototype kernel live in `tools/pwm_model/`.*

## Status
*Last updated: 2026-12-02*

Phases 1, 2 and the firmware half of 4 are implemented and build on both platforms. The Core 1 PDM output is gone, `pico_audio_pwm_multi` exists, and `OUTPUT_TYPE_PWM` (2) works on every slot with its pins, quality level, latency refusals, persistence and bulk parameters. The firmware side is described in `Documentation/current_architecture.md`, "PWM Output".

A review fix phase followed on the same day. It rescaled the High correction so no kernel product can overflow, reworked the pump around a time budget with a 21-word guard, made every start use one counter preload, removed the level-change resync, and raised the PWM latency floor to 3 ms. New host tests cover it in `tools/pwm_model/`: `test_overflow.py`, `test_host_harness.py` (the real `audio_pwm_multi.c` against stubbed registers) and `test_fifo_model.py`.

Nothing has run on hardware. Every timing and cost figure below is from the model, a static instruction count or a qemu trace. Phase 3 (the alignment proof on the wirecap rig) and the Console and ESP32 front-panel updates are not done.

## Summary

Delete the Core 1 PDM sub output and add PWM as a third output type that any output slot can use. Each PWM slot drives two pins from one hardware PWM slice in phase-correct mode at about 384 kHz. It needs no PIO state machine and no PIO program space.

The slot's output ring is unchanged. It keeps holding plain samples, so latency, skip and alignment accounting work exactly as they do for S/PDIF and I2S. A timer interrupt on Core 1 reads samples from the ring shortly before they are due, runs the modulator, and writes the pulses into a small 2 KB FIFO that DMA plays into the PWM slice.

Every slot can be PWM at once and total RAM still goes down, because the pulse FIFOs (8 KB on RP2350, 4 KB on RP2040) are smaller than what deleting the PDM frees (at least 10 KB).

Each PWM slot has a quality setting, Low, Medium or High, which trades CPU for audio performance. In simulation High reaches a -108 dBFS noise floor and THD+N of -105 dB or better up to 6 kHz. In a real unit the limit will be clock jitter and the supply feeding the output pin.

Two costs to know about. The 0.67 ms, 1 ms and 2 ms latency options are not available while any slot is on PWM. And High is expensive. Nothing limits how many slots run High. A load Core 1 cannot carry plays silence gaps on the slots that fall behind (see "Core 1 load"). *Updated 2026-12-02.*

## Quality levels

Per channel at 48 kHz, THD+N for a full-scale tone, measured on the fixed-point prototype. Cost is a share of one core at 307.2 MHz in untuned C.

| Level | Modulator | Noise | 1 kHz | 10 kHz | 19 kHz | Treble at 19 kHz | RP2350 | RP2040 |
|---|---|---|---|---|---|---|---|---|
| Low | Hold, 2nd-order shaper | -93 dBFS | -91 dB | -60 dB | -67 dB | -2.4 dB | 2.0 % | 3.9 % |
| Medium | Cubic interpolation, 3rd-order shaper | -108 dBFS | -96 dB | -58 dB | -79 dB | -1.4 dB | 5.0 % | 8.1 % |
| High | Medium plus pulse-shape correction | -108 dBFS | -107 dB | -96 dB | -87 dB | -1.4 dB | 7.5 % | 12.5 % |

Worst-case totals with every slot on PWM at one level.

| Level | RP2350, 8 channels | RP2040, 4 channels |
|---|---|---|
| Low | 16 % | 16 % |
| Medium | 40 % | 32 % |
| High | 60 % | 50 % |

The level is per slot. All three use the same ring and FIFO formats, so changing level resets only that slot's modulator. At 100 Hz every level is limited by its noise floor alone, so Low suits bass outputs.

### Phase 2a cost estimates
*Last updated: 2026-12-02*

The Phase 2a library kernels, timed by qemu traces at 307.2 MHz (estimates, not hardware measurements), per channel at 48 kHz:

| Level | RP2350 | RP2040 |
|---|---|---|
| Low | 3.0 % | 5.0 % |
| Medium | 5.9 % | 9.8 % |
| High | 8.4 % | 13.6 % |

That raises the worst-case totals, every slot on PWM at one level:

| Level | RP2350, 8 channels | RP2040, 4 channels |
|---|---|---|
| Low | 24 % (was 16 %) | 20 % (was 16 %) |
| Medium | 47 % (was 40 %) | 39 % (was 32 %) |
| High | 67 % (was 60 %) | 54 % (was 50 %) |

The pump shares Core 1 with the EQ worker for outputs 2 and up, so these figures add to that load. A separate static count of the M33 kernel puts RP2350 higher still (see "Open issues").

## Architecture

### Data path for a PWM slot

1. The pipeline writes samples into the slot's ring exactly as it does today (S24 left and right, 2 words per frame, 512 frames, 4 KB).
2. A repeating timer interrupt on Core 1 fires every 250 µs. For each PWM slot it reads how far the slice has played, then modulates samples from the ring until the pulse FIFO is filled a fixed lead ahead of the play position (224 words, 28 frames at 48 kHz; see "Pump timing").
3. The slot's existing DMA channel plays the pulse FIFO into the slice's CC register, one 32-bit word per pulse, paced by the slice's wrap DREQ. CC is double-buffered, so both channels update together.

The ring has no DMA of its own while the slot is PWM. No extra DMA channel is needed.

### Pulse FIFO

- 512 words, 2 KB per slot, DMA ring mode. It holds about 1.3 ms at every sample rate because the pulse rate is constant.
- One word is one pulse for both channels (left compare value in the low half, right in the high half).
- Frame `f`, pulse `j` always lives at word `(f * K + j) mod 512`, counted from the synchronized start. The play time of every sample is therefore fixed by arithmetic. Nothing is consumed eagerly and nothing can ratchet, which was the PDM path's alignment defect.
- Silence is a 50 % duty word.

### Hardware

- One PWM slice per slot, phase-correct, clocked from clk_sys with no divider. Channel A is left, channel B is right.
- Frame length is `K * 2 * TOP` sys cycles, which equals the shared base divider value at every supported rate. A PWM slot therefore plays at exactly the rate of the PIO slots by construction.

| Rate | Pulses per sample (K) | TOP | Carrier | FIFO depth |
|---|---|---|---|---|
| 44.1 kHz | 9 | 387 | 396.9 kHz | 56.9 frames |
| 48 kHz | 8 | 400 | 384 kHz | 64 frames |
| 96 kHz | 4 | 400 | 384 kHz | 128 frames |

### Modulator (per channel)

1. Clamp. High and Medium then run a 9-tap symmetric prefilter at the sample rate (cardinal cubic B-spline coefficients).
2. High and Medium evaluate the cubic B-spline at each pulse with four comb stages at the sample rate and three integrators at the pulse rate, additions only. Low holds the sample.
3. High only: pulse-shape correction per pulse. For a centred pulse of width `u` (a fraction of the period) the low-frequency output is `u + (u^3)''/24`, derivative per pulse period. The kernel subtracts `u * (u'^2/4 + u*u''/8)` using central differences from the integrator states. Phase-correct mode centres the low part of the period, so `u` is the low fraction.
4. Error-feedback noise shaper, 3rd order for High and Medium (taps 3 - 1/16, shifts only) and 2nd order for Low.
5. Pack left and right compare values into one FIFO word.

### Fixed-point bound
*Last updated: 2026-12-02*

The kernel is int32 throughout, and every product is bounded by interval analysis. The clamp gives `|x| <= 2^18 - 1`. The prefilter accumulator stays below `0.18 * 2^31`. The spline output is a non-negative weighted sum of prefilter outputs whose weights total `K^3`, so it stays below about `0.723 * 2^31` at every K. The integrator states are bounded by the L1 norm of their impulse responses times the largest prefilter output.

The High correction is rescaled so every term fits. With `a` the average slope shifted down 14 bits, `sum = (a*a >> 14) - (dq*(i2 >> 14) >> 14)` in Q20, `x = (d >> 10) - ((dq >> 3)*sum >> 12)` and `v = centre - x*top`. The firmware `pwm_mod.c` and the reference `tools/pwm_model/pwm_kernel.c` are identical and bit-exact. The old kernel overflowed only at 96 kHz High, where the correction product reached 1.574 times `2^31`.

Worst case, K = 4 and TOP = 400, as a fraction of `2^31`.

| Term | d | i3 | i2 | i1 | a^2 | dq*b | (dq>>3)*sum | x*top | v, shaper, quantiser |
|---|---|---|---|---|---|---|---|---|---|
| Peak | 0.974 | 0.271 | 0.181 | 0.090 | 0.588 | 0.704 | 0.629 | 0.414 | 0.444 |

`sum` stays within 169,348 and `|x|` within 2,220,316 (both Q20).

`pwm_mod_config()` enforces the limits that keep High inside this bound. K must be at least 4 (`PWM_MOD_HIGH_K_MIN`), because the final product overflows at K = 3. TOP must be at least 16 (`PWM_MOD_HIGH_TOP_MIN`), because below TOP 11 the error pushes `d` past int32. TOP must be at most 900 (`PWM_MOD_HIGH_TOP_MAX`), where `v` and the quantiser reach 0.995. Medium and Low are safe for K 1 to 16 and TOP up to 1024, with a largest term of 0.976.

Idle output is `floor(TOP/2)` at every level and rate, the same as the hold word `pwm_mod_silence_word(TOP)`. For odd TOP (44.1 kHz) High starts `d` at `2^29 + (round(2^19 / TOP) << 10)` so its centre lands there too.

`tools/pwm_model/test_overflow.py` runs a wide-integer shadow of the kernel at full scale up to Nyquist at every rate and level, and checks the interval bound for every K and TOP the config accepts. `test_bitexact.py` checks the silence centre.

### Alignment
*Last updated: 2026-12-02*

- **Rate lock.** Structural, from the frame length above.
- **Synchronized start.** `start_output_slots_in_sync()` enables the PWM slices and the PIO state machines back to back with interrupts off. The offset is a fixed handful of sys cycles. `audio_pwm_enable_sync_prepare()` runs before interrupts are disabled. It fills the FIFO with the hold word and writes the hold duty to CC while the slice keeps running, so a slice never driven sits at 0 % (pins driven low) and a slice already holding keeps its duty, with no step on a restart. It does not trigger DMA or set `enabled`. `audio_pwm_enable_sync_start()` runs in the interrupts-off section right after `pio_enable_sm_mask_in_sync()`: one store clears EN for the mask, the counter preload `TOP - 1` and the DMA DREQ-counter clear are written per slot from a fixed-length table (so the time is the same for any slot count), one store sets EN, DMA is triggered before the first wrap, the pump's time anchors are re-stamped and `enabled` is set. A gap of any length between prepare and start is therefore safe. The PIO-to-PWM offset is a fixed handful of register writes and is a Phase 3 calibration item.
- **Pins before the start ramp.** From setup until the start ramp the pins are driven low by the running slice at 0 % duty, never high-Z. A restart from hold keeps the hold duty, so the pin never steps.
- **Modulator delay.** Each level has a fixed delay (prefilter, spline and CC latch for High and Medium, close to zero for Low). The interrupt reads the ring that many frames ahead of the FIFO position it is writing, so the delay cancels exactly. Preloading the slice counter at start absorbs the fractional part. The implemented figures are in "Per-level delay" below.
- **Ring accounting.** The slot's consumed position is the slice's play position (FIFO words played divided by K). For underrun detection the reader is treated as sitting one lead ahead of that, since those frames are already modulated.
- **Underrun and group skip.** If the interrupt reads past what has been written it gets the ring's erase-ahead silence and plays 50 % duty, the same behaviour as S/PDIF. The group skip then realigns every slot identically.
- **Flash writes.** Core 1 is parked and the interrupt cannot run. The FIFO is filled with silence words first. On resume the pump re-anchors its play position from Core 0's consumed position, which the stall alarm's 1 ms silence pump keeps tracked through the window, not from a nominal-rate time estimate. The frame-to-word mapping does not change. The modulator state is reset on resume.
- **Teardown and pin moves.** Teardown, `attach_pins` and `change_pins` on a driven slice always ramp it to 0 % first (`audio_pwm_quiesce`, a 20 ms direct compare ramp in 50 µs steps). The ramp-down wait also ramps slots that are disabled but still driven. Disabled slots park at the hold duty.

### Per-level delay
*Last updated: 2026-12-02*

From the kernel structure (`pwm_mod_delay_frames()`, `pwm_mod_delay_residual_halfpulses()`), bit-exact against the model. Frame `f` plays from pulse `f * K`.

| Level | Delay | At 48 kHz | Compensation |
|---|---|---|---|
| Low | K/2 pulses (the hold centres half a frame late) | 4 pulses, 10.4 µs | 0 frames read ahead, K half pulses as offset |
| Medium, High | 6K - 1/2 pulses (4 frames of prefilter, a 4-box spline with the integrators one pulse ahead) | 47.5 pulses, 123.7 µs | 5 frames read ahead, 2K - 1 half pulses as offset |

The half pulses split into whole words placed early, `n = residual / 2 + PWM_PIPELINE_PULSES`. `n` is 6 / 6 / 4 for Low and 10 / 9 / 5 for Medium and High at 44.1 / 48 / 96 kHz.

Every start, at every level, preloads the counter with `TOP - 1` (`PWM_START_PRELOAD_CTR`), the turning point at the top of the count. Either count direction reaches the first wrap TOP cycles later, so the result is direction-independent to within one sys cycle (3.3 ns). That preload is the half pulse an odd residual needs. Low at 48 and 96 kHz has an even residual and so plays half a pulse (1.30 µs) early relative to the other slots. This is accepted, since one preload for every level is what lets a level change skip the resync. 44.1 kHz at every level, and Medium and High at every rate, are exact. These figures are derived, not measured. `PWM_PIPELINE_PULSES` (2) needs the Phase 3 calibration. *Updated 2026-12-02.*

### Pump timing
*Last updated: 2026-12-02*

- **Lead.** The pump writes up to `PWM_PUMP_LEAD_WORDS` (224) words past play: 28 frames (0.58 ms) at 48 kHz, 24.9 frames at 44.1 kHz and 56 frames at 96 kHz. The ring frames the pump may already have read (the reader lead, `ceil((224 + n) / K) + d + 1`) are 27 to 64 frames and must stay within the ring's 64-frame erase-ahead. Medium and High at 96 kHz sit exactly on it.
- **Pass structure.** The timer fires every 250 µs. Each pass first stamps hold words one FIFO ahead for every live slot, then serves the slots round-robin in segments of at most 32 words (`PWM_PUMP_CHUNK_WORDS`). No new segment starts once the pass has run 200 µs (`PWM_PUMP_BUDGET_US`). A pass cut by the budget resumes with the cut slot next time.
- **Thread-mode gap.** The next pass starts at least 50 µs (`PWM_PUMP_MIN_GAP_US`) after one ends. The alarm re-arm re-reads the timer after writing the target. If the target has already passed it disarms, clears the pending interrupt, retargets now plus the gap and tries again, as the SDK's `hardware_alarm_set_target` does.
- **Guard.** A written frontier closer to play than `PWM_PUMP_GUARD_WORDS` counts as behind, and the pump re-places it rather than write onto a word DMA may already have fetched. Each segment re-reads the play position before it writes, so the guard only has to cover one segment. The longest segment is bounded by `PWM_PUMP_SEG_MAX_US` (50 µs), which gives `ceil(396,900 Hz * 50 µs) + 1` = 21 words (109 before this phase). The behind path keeps frame `f` at word `f * K - n` and never writes a fetched word.
- **Priority.** The pump interrupt runs at 0xC0 (`AUDIO_PWM_PUMP_IRQ_PRIORITY`), below the multicore lockout's SIO FIFO interrupt (default 0x80), enforced by a static assert. The lockout can therefore park Core 1 in the middle of a pass. That is safe because both lockout sites call `audio_pwm_flash_silence()` first.
- **Static checks.** The guard plus one period and one segment of start jitter at the fastest pulse rate (21 + 120 words) stays below the 224-word lead. A segment holds at least one whole frame. `pwm_fifo_derive_rate()` applies the pulse-rate limit (`PWM_PULSE_HZ_MAX`, 396,900 Hz) inside its K search and tries a smaller K, so a faster sys clock cannot outrun the guard.
- **Model run.** `tools/pwm_model/test_fifo_model.py` runs the header's exact FIFO code and fails any write onto a fetched word. Longest segment 34.4 µs (RP2040, 96 kHz), longest pass 234.9 µs, minimum gap 50 µs, minimum live-write slack 7 words. On loads that fit, a clean run keeps at least 68 words of margin to the guard. Loads that do not fit (RP2040 with two High slots at 96 kHz, RP2350 with four) play silence gaps but never write a fetched word.
- **Clamp.** Every pulse goes through `clamp_cc()` (0 to TOP) before it is packed, so no shaped error can wrap a compare value.

### Level changes
*Last updated: 2026-12-02*

Every start uses the same `TOP - 1` preload, so no level change needs a new one. `audio_pwm_level_change_needs_resync()` and the level-change resync path are removed. Every level change waits for the soft fade to silence and swaps the modulator in place, with no slot stopped and the FIFO never re-anchored. The pending levels are taken in one atomic snapshot. A SET that leaves the eventual level unchanged returns OK and queues nothing.

### Core 1 load
*Last updated: 2026-12-02*

Capacity is not enforced. Any slot may be PWM at any level. `OUTPUT.TYPE` = PWM is refused only for a missing rate split or a `NOT_PWM` latency selection (`VC_ERR_STATE`) or bad pins (`VC_ERR_PIN_IN_USE`). `OUTPUT.PWM_LEVEL` never refuses a raise, and a SET that leaves the level unchanged queues nothing. Restores (preset load, factory reset, boot, bulk SET) install the stored levels unchanged.

When the PWM slots cost more Core 1 time than there is, the pump stays time-boxed. Each pass runs at most 200 µs, at least 50 µs of thread-mode time follows it, and its interrupt priority sits below the multicore lockout. The EQ worker and the flash lockout therefore still run. An overloaded slot falls behind and plays silence gaps (hold words). It never writes a word DMA has already fetched and never moves where any frame plays, so alignment holds. `tools/pwm_model/test_fifo_model.py` and the host harness (`pump_timebox_round_robin_all_high_<rate>`) cover over-budget configurations.

Enforcement is deferred to the planned general CPU and RAM resource budgeting. The estimates below are kept as data for it. Nothing in the firmware uses them.

The cost model, in cycles per second. Each PWM slot costs `fs * (frame + K * (pulse + 8)) + 800 * 4000`, where 8 is the hold word, 800 the per-instance cost and 4000 the passes per second. Any PWM slot adds `150 * 4000` once for the interrupt. The total gets 10 % for bus contention.

| Level | RP2350 frame / pulse | RP2040 frame / pulse |
|---|---|---|
| High | 339 / 108 (static M33 count) | 491 / 166 (static count) |
| Medium | 239 / 76 | 354 / 120 |
| Low | 122 / 39 | 181 / 62 |

Medium and Low are High scaled by the qemu ratios. RP2350 reuses RP2040's hold-word, per-instance, per-interrupt and contention figures. Every constant here needs a hardware measurement.

Estimated best fits at 307.2 MHz, taking 60 % of Core 1 with a 15 % margin as the limit. All-Low always fits. These are not enforced.

| Platform, rate | 1 slot | 2 slots | 3 slots | 4 slots |
|---|---|---|---|---|
| RP2040, 44.1 or 48 kHz | High | 2 Medium, or High + Low | | |
| RP2040, 96 kHz | High | Medium + Low | | |
| RP2350, 44.1 or 48 kHz | High | 2 High | 3 Medium, or High + Medium + Low | Medium + 3 Low |
| RP2350, 96 kHz | High | High + Medium | Medium + 2 Low | 4 Low |

44.1 kHz costs slightly more than 48 kHz (K = 9 against 8). One High slot is estimated at 338 permille of Core 1 on RP2040 and 232 on RP2350 at 48 kHz.

`firmware/DSPi/pwm_slot_check.c` (`pwm_slot_pins_valid()`) serves both the vendor check and the `main.c` backstop, and adds the control-surface PWM slice check.

### Latency limit
*Last updated: 2026-12-02*

The interrupt needs each sample in the ring about 0.8 ms before it plays (the 0.58 ms lead plus one 250 µs timer period), plus the modulator delay. The PWM floor is 3 ms. The 0.67 ms, 1 ms and 2 ms options carry `OUTPUT_LATENCY_FLAG_NOT_PWM` and are refused with `VC_ERR_STATE` while any slot is PWM or queued to be, and switching a slot to PWM is refused while one of them is selected.

When a restore (preset load, factory reset, boot, bulk SET) brings both together, PWM wins at run time only. The stored option is never rewritten (`output_latency_resolve_pwm()` is removed). For a barred request the run-time resolver picks the first option in the table with none of the barring flags, so a request of 0.67, 1 or 2 ms runs at 3 ms while a slot is PWM. With PWM on an S/PDIF source and the decode floor, the effective latency is 4 ms. The margin at 3 ms needs confirming on hardware.

`SYS.PIPELINE_STATS` bytes 20 to 23 count PWM late writes, cumulative over all slots. Each one is an event where Core 0 wrote frames the pump had already read. `SYS.STATS_RESET` does not clear it.

### RAM

| | Pulse FIFOs, every slot | Freed by deleting PDM | Net |
|---|---|---|---|
| RP2350 | 8 KB | at least 10 KB | at least 2 KB less |
| RP2040 | 4 KB | at least 10 KB | at least 6 KB less |

The 10 KB is the PDM DMA buffer (8 KB) and sample queue (2 KB). The sub's delay line would add 6 KB on RP2350 and 3 KB on RP2040 if it has one of its own, which is not yet confirmed.

**As built (2026-12-02).** The sub did have its own delay line, so Phase 1 freed it too. Measured from the ELFs, Phase 2b costs the 4 / 8 KB of FIFOs, 376 B of instance state per slot and 4.8 KB (RP2040) or 4.3 KB (RP2350) of RAM-resident code. Free heap went from 116,908 to 106,532 B on RP2040 and from 179,832 to 162,496 B on RP2350, still well above the 97,260 and 156,000 B before Phase 1.

### Analog side

The pin's supply sets the output amplitude directly, so supply noise passes straight through. For best results the board should buffer each pin with a logic gate powered from a clean, dedicated regulator and follow it with a 2nd or 3rd-order low-pass. Direct-from-GPIO works but inherits the 3.3 V rail's noise.

## Integration plan

### Phase 1: remove PDM (done 2026-12-02)

- Split the Core 1 dispatcher and EQ worker out of `pdm_generator.c` into their own file, then delete the PDM code, `CORE1_MODE_PDM`, the push queue, the PDM DMA buffer, the sub delay offset, the hold and flash-silence hooks, PDM stats (`SYS.PDM_STATS`), clock-diag fields and the PDM pin function.
- `NUM_OUTPUT_CHANNELS` drops to 8 (RP2350) and 4 (RP2040), and `NUM_PIN_OUTPUTS` to 4 and 2. This changes the wire format, the preset slot format, the directory version, capabilities, bulk params and channel names. Presets need a migration that drops the ninth channel.
- The EQ worker's enable conflict with PDM (`route_enable_conflicts`) goes away.

### Phase 2: PWM output library (done 2026-12-02; firmware integration as Phase 2b)

- New `pico_audio_pwm_multi` beside the S/PDIF and I2S libraries, implementing the same instance contract (setup, teardown, ring reset, skip, silence pump, write, consumed/fill getters, sync prepare, rate apply, pin change). Its ring write is a plain sample copy.
- The modulator kernel, ported from `tools/pwm_model/pwm_kernel.c`, with the three levels. RP2040 will want it in assembly.
- The pulse FIFOs (`512` words per slot, aligned for DMA ring mode) and the Core 1 timer interrupt, RAM-resident.
- `OUTPUT_TYPE_PWM = 2`, with every dispatch site extended (16 in `audio_pipeline.c`, 8 in `main.c`, plus `vc_pins.c`, `vc_page_output.c`, `clock_diag.c`, `usb_audio.c`).
- Start and stop ramp the duty between 0 and 50 % over about 20 ms so the coupling capacitor does not pop.

### Phase 3: alignment proof (not started)

- Fix the start offset, the per-level modulator delay and the counter preload, and record them.
- Add a PWM decoder to the wirecap rig and prove sample alignment against S/PDIF and I2S slots across boot, rate change, type switch, level change, preset load, flash write, underrun skip and input source switch.
- Confirm the lead and timer period hold at the 3 ms latency option under load.

### Phase 4: pins, control, Console (firmware done 2026-12-02; Console and ESP32 client not started)

- Two pins per PWM slot. They must be the A and B outputs of the same slice (GPIO 2n and 2n+1, or their aliases 16 pins up). Validation rejects pairs on the soft VCXO's slice or on a slice a control-surface PWM already owns.
- Per-slot quality level (new vendor command, stored in presets), the latency refusals, wire format, bulk params, capabilities and the architecture doc.
- Console and the ESP32 front-panel client both need matching updates before release.

## Open decisions

1. **Where the modulator runs.** One interrupt on Core 1 is the simple choice. With many High slots it competes with the EQ worker, so the load may need capping or splitting across both cores. Neither is done. An overload plays silence gaps (see "Core 1 load"), and capping waits for the general resource budgeting.
2. **Overclock branch.** At 384 MHz and 44.1 kHz the frame is 8707 sys cycles, which is odd and prime, so phase-correct PWM cannot divide it. That combination would need a different sys clock or a trailing-edge fallback.

## What the simulation found

All figures are from `tools/pwm_model/`. The model places every pin edge exactly on the 307.2 MHz grid, integrates the waveform and measures 20 Hz to 20 kHz. Levels are relative to a full-scale sine at the PWM output.

### Legacy PDM

| Case | THD+N, 1 kHz -1 dBFS | Noise, 20 Hz to 20 kHz |
|---|---|---|
| As shipped | -47.7 dB | -48 dBFS |
| With 32-bit word order fixed | -94.6 dB | -96 dBFS |
| Fixed, plus 300 ps rise/fall mismatch | -58.7 dB | -81 dBFS |

Two defects show up. The modulator packs its first bit into bit 31 of each word but the PIO shifts LSB first, so every 32-bit word plays backwards. That folds shaped noise into the audio band. Most of it sits above the sub band, which is likely why it went unnoticed. This is a model result and has not been measured on hardware. Separately, PDM's edge density varies with the signal, so any rise/fall mismatch at the pin becomes distortion. PWM has a fixed two edges per period and is immune (the model shows no change at 300 ps).

### Pulse scheme

Three schemes were compared at 8 pulses per sample with a 3rd-order noise shaper.

| Scheme | Result |
|---|---|
| Trailing edge (one moving edge) | -34 dB at 6 kHz uncorrected. Reaches -103 dB or better only with an exact per-pulse solve for the edge time (a Newton step, about 7 multiplies per pulse). |
| Alternating leading and trailing edge | Noise rises to -76 dBFS at high level. The shaper's error lands at alternating positions and demodulates into the band. Rejected. |
| Symmetric, both edges move, even widths only | -58 dB at 10 kHz uncorrected. An explicit closed-form correction (3 multiplies per pulse, no solve) brings it to -97 dB or better. Odd widths with an alternating half-cycle offset were worse than even widths by 7 dB of noise. |

Symmetric even-width pulses are exactly what a hardware PWM slice produces in phase-correct mode, so the best-performing scheme is also the one that needs no PIO.

### Interpolation between samples

Any interpolant with a kink at the sample instants leaves images near the pulse rate, and the PWM process mixes those back into the audio band. Linear and Lagrange cubic interpolation limited a 19 kHz tone to -59 dB with trailing-edge pulses. A cubic B-spline (smooth to the second derivative) removed the problem at 3 additions per pulse, with no half-band filter needed.

### Noise shaper order and pulse count

Noise in dBFS at 800 levels per pulse (symmetric phase-correct has 400 levels, about 6 dB worse than these).

| Pulses per sample at 48 kHz | 1st | 2nd | 3rd | 4th |
|---|---|---|---|---|
| 4 (192 kHz) | -81 | -91 | -100 | -110 |
| 8 (384 kHz) | -84 | -99 | -114 | -115 |
| 16 (768 kHz) | -87 | -108 | -119 | -112 |

### Clock jitter

White edge jitter sets the practical floor (symmetric, 8 pulses, High level).

| RMS edge jitter | Noise floor |
|---|---|
| 0 | -109 dBFS |
| 10 ps | -104 dBFS |
| 30 ps | -96 dBFS |
| 100 ps | -86 dBFS |

Slow clock changes, including the soft VCXO's trim, do not matter because the period and the pulse width scale together. Only jitter within a pulse counts. The real figure for this PLL is unknown and needs a bench measurement. With realistic jitter, Low's -93 dBFS floor is close to what Medium and High will actually deliver.

### High level at each rate
*Last updated: 2026-12-02*

Fixed-point kernel through the edge model (`run_fixed.py`), THD+N in dB at -1 dBFS, with the rescaled High correction (see "Fixed-point bound").

| Rate | 1 kHz | 6 kHz | 10 kHz | 19 kHz | 18+19 kHz | Noise |
|---|---|---|---|---|---|---|
| 48 kHz | -107.4 | -106.8 | -96.3 | -86.6 | -85.5 | -109 dBFS |
| 44.1 kHz | -107.2 | -105.9 | -97.3 | -86.2 | -85.9 | -109 dBFS |
| 96 kHz | -107.5 | -106.5 | -100.5 | -107.5 | -87.9 | -109 dBFS |

Against the previous version of this table, 6 kHz at 48 and 96 kHz improves by 1.0 to 1.2 dB and every other figure moves by 0.5 dB or less. Noise is unchanged, and Medium and Low are bit-identical in quality.

Refreshing the correction less often than every pulse was tested and rejected (6 kHz drops to -85 dB at every second pulse).

### All variants measured

`run_fixed.py tiers` for quality, cross-compiled instruction counts for cost. 48 kHz, per channel. Low, Medium and High are F, B and A.

| Tier | Interpolation, shaper | Noise | 1 kHz | 10 kHz | 19 kHz | Treble at 19 kHz | RP2350 | RP2040 |
|---|---|---|---|---|---|---|---|---|
| A (High) | Cubic, corrected, 3rd | -108 dBFS | -107 | -96 | -87 | -1.4 dB | 480 cycles, 7.5 % | 800, 12.5 % |
| B (Medium) | Cubic, 3rd | -108 dBFS | -96 | -58 | -79 | -1.4 dB | 320, 5.0 % | 520, 8.1 % |
| C | Cubic, 2nd | -93 dBFS | -91 | -58 | -78 | -1.4 dB | 290, 4.5 % | 480, 7.5 % |
| D | Linear, 3rd | -108 dBFS | -96 | -59 | -75 | -4.7 dB | 200, 3.1 % | 350, 5.5 % |
| E | Linear, 2nd | -93 dBFS | -91 | -59 | -74 | -4.7 dB | 170, 2.6 % | 320, 5.0 % |
| F (Low) | Hold, 2nd | -93 dBFS | -91 | -60 | -67 | -2.4 dB | 125, 2.0 % | 250, 3.9 % |
| G | Hold, 1st | -77 dBFS | -77 | -60 | -66 | -2.4 dB | 100, 1.5 % | 135, 2.1 % |
| H | Hold, pattern table, no per-pulse shaper | -70 dBFS | -69 | -59 | -64 | -2.4 dB | 80, 1.3 % | 150, 2.4 % |
| K | 4 pulses (192 kHz, TOP 800), hold, 2nd | -82 dBFS | -79 | -48 | -55 | -2.4 dB | 80, 1.3 % | 150, 2.4 % |

- Everything without the correction shares the same mid-band distortion (about -65 dB at 6 kHz, -58 dB at 10 kHz, full scale). That is the pulse shape itself, and only High removes it.
- The treble roll-off is fixed and linear. The 1.4 dB on Medium and High can be removed by retuning the prefilter taps at no cost. Low's 2.4 dB would need a small pre-emphasis filter (about 10 cycles) or an EQ band.
- Hand-written assembly should recover roughly a third of the RP2040 cost. For comparison the PDM loop runs 256 modulator steps per sample for one channel, about 2,600 to 3,500 cycles by inspection.

## Decided

- **Pins are A/B pairs (2026-12-02).** Each PWM slot's two pins are the A and B outputs of one slice. Free pin choice was considered and dropped. Doing it with a second slice per slot costs a second DMA channel per slot, which leaves RP2350 one channel short with four such slots and takes every spare channel on RP2040. Doing it with PIO roughly doubles the CPU at High and does not fit in PIO0 beside both the S/PDIF and I2S programs.
- **Quality levels (2026-12-02).** Low, Medium and High per slot, as tiers F, B and A.
- **No extra RAM, any slot (2026-12-02).** Sample rings unchanged, with a 2 KB pulse FIFO per slot.

## Open issues
*Last updated: 2026-12-02*

1. **Overload is not prevented.** Any mix of levels can be configured. RP2350 with four High slots and RP2040 with two High slots at 96 kHz are estimated over Core 1's time and will play silence gaps. Other heavy mixes may too. The cost estimates come from static counts and qemu ratios, not hardware. Enforcement waits for the general CPU and RAM resource budgeting.
2. **Margins.** On loads that fit, the model keeps at least 68 words to the guard after a clean run and 7 words of live-write slack in the worst case. An interrupt that holds off the pump longer than the model assumes, or an EQ worker load that delays its timer, eats into that directly. The pump's 50 µs thread-mode gap protects Core 1's other work but not the pump itself.
3. **Uncalibrated offsets.** `PWM_PIPELINE_PULSES` and the PIO-to-PWM start offset are assumptions until the wirecap rig measures them. The preload direction is resolved by design, since `TOP - 1` is direction-independent to one sys cycle. Low at 48 and 96 kHz is half a pulse early by design. Until the rig runs, a PWM slot's alignment to the PIO slots is exact by arithmetic but not proven.
4. **3 ms latency margin.** A 3 ms target is 144 frames at 48 kHz against a reader lead of 30 to 36 frames plus one pump period. It has not run under load. *Updated 2026-12-02.*
5. **Default pins collide.** Each slot's default right pin (the default data pin XOR 1) is another slot's default data pin, so no slot can switch to PWM on factory pins while its neighbour drives that GPIO. Console should offer a pin choice when it offers PWM.
6. **Host clients.** Console and the ESP32 front-panel client need the new type, the three commands, the latency refusal and the 5,920-byte bulk layout before release.

## Not yet verified

- Real edge jitter of the PLL, with and without the soft VCXO trimming.
- Any hardware measurement. Every figure here is from the model, instruction counts or qemu traces.
- The start offset between the PWM enable and the PIO enable and `PWM_PIPELINE_PULSES`. The preload direction no longer matters (see "Per-level delay"). The per-level delay is derived from the kernel but not measured at the pin.
- That the lead and timer period hold at the 3 ms latency option under full load.
- The Core 1 cost estimates in "Core 1 load".
- Whether the PWM DREQ is a pulse or a level. Arming DMA at the synchronized start, with the slice stopped, clears the DMA DREQ counter (`dbg_ctdreq`) on the strength of the datasheet text alone.
- Whether the sub has its own delay line to free. *Answered 2026-12-02: it did, and Phase 1 freed it.*
