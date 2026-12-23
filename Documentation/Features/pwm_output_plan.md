# PWM Output Type: Plan and Simulation Results

*Drafted 2026-12-02, reworked the same day around the pulse FIFO design. Model and prototype kernel live in `tools/pwm_model/`.*

## Status
*Last updated: 2026-12-02*

Phases 1, 2 and the firmware half of 4 are implemented and build on both platforms. The Core 1 PDM output is gone, `pico_audio_pwm_multi` exists, and `OUTPUT_TYPE_PWM` (2) works on every slot with its pins, quality level, latency refusals, persistence and bulk parameters. The firmware side is described in `Documentation/current_architecture.md`, "PWM Output".

A review fix phase followed on the same day. It rescaled the High correction so no kernel product can overflow, reworked the pump around a time budget with a 21-word guard, made every start use one counter preload, removed the level-change resync, and raised the PWM latency floor to 3 ms. New host tests cover it in `tools/pwm_model/`: `test_overflow.py`, `test_host_harness.py` (the real `audio_pwm_multi.c` against stubbed registers) and `test_fifo_model.py`.

Nothing has run on hardware. Every timing and cost figure below is from the model, a static instruction count or a qemu trace. Phase 3 (the alignment proof on the wirecap rig) and the Console and ESP32 front-panel updates are not done.

A speed pass on 2026-12-03 rewrote the kernel and trimmed the pump without changing a single output word (see "Kernel and pump speed pass"). Its cost figures are estimates until the unit is measured again. The same day High's correction became a second difference of cubes, a deliberate change of High's output that is much cleaner at high frequencies (see "Fixed-point bound" and "High level at each rate"). Low and Medium are unchanged. *Updated 2026-12-03.*

## Summary

Delete the Core 1 PDM sub output and add PWM as a third output type that any output slot can use. Each PWM slot drives two pins from one hardware PWM slice in phase-correct mode at about 384 kHz. It needs no PIO state machine and no PIO program space.

The slot's output ring is unchanged. It keeps holding plain samples, so latency, skip and alignment accounting work exactly as they do for S/PDIF and I2S. A timer interrupt on Core 1 reads samples from the ring shortly before they are due, runs the modulator, and writes the pulses into a small 2 KB FIFO that DMA plays into the PWM slice.

Every slot can be PWM at once and total RAM still goes down, because the pulse FIFOs (8 KB on RP2350, 4 KB on RP2040) are smaller than what deleting the PDM frees (at least 10 KB).

Each PWM slot has a quality setting, Low, Medium or High, which trades CPU for audio performance. In simulation High reaches a -108 dBFS noise floor and THD+N of -104 dB or better from 1 to 19 kHz (-102 dB for 18 + 19 kHz). *Updated 2026-12-23.* In a real unit the limit will be clock jitter, the soft VCXO's trim and the supply feeding the output pin (see "Clock jitter").

Two costs to know about. The 0.67 ms, 1 ms and 2 ms latency options are not available while any slot is on PWM. And High is expensive. Nothing limits how many slots run High. A load Core 1 cannot carry plays silence gaps on the slots that fall behind (see "Core 1 load"). *Updated 2026-12-02.*

## Quality levels

Per channel at 48 kHz, THD+N for a full-scale tone, measured on the fixed-point prototype. Cost is a share of one core at 307.2 MHz in untuned C.

| Level | Modulator | Noise | 1 kHz | 10 kHz | 19 kHz | Treble at 19 kHz | RP2350 | RP2040 |
|---|---|---|---|---|---|---|---|---|
| Low | Hold, 2nd-order shaper | -93 dBFS | -91 dB | -60 dB | -67 dB | -2.4 dB | 2.0 % | 3.9 % |
| Medium | Cubic interpolation, 3rd-order shaper | -108 dBFS | -96 dB | -58 dB | -79 dB | -1.4 dB | 5.0 % | 8.1 % |
| High | Medium plus pulse-shape correction | -108 dBFS | -107 dB | -105 dB | -106 dB | -1.4 dB | 7.5 % (see "High on 32x32 multiplies") | 12.5 % |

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
3. High only: pulse-shape correction per pulse. For a centred pulse of width `u` (a fraction of the period) the low-frequency output is `u + (u^3)''/24`, derivative per pulse period. Since 2026-12-03 the kernel subtracts that term directly, as the second difference of cubes `(u[j+1]^3 - 2u[j]^3 + u[j-1]^3) / 24`. The integrators already run one pulse ahead, so `u[j+1]` costs no extra delay. Phase-correct mode centres the low part of the period, so `u` is the low fraction. Before, the kernel subtracted the expanded form `u * (u'^2/4 + u*u''/8)` from central differences, which left -87 dB at 19 kHz. *Updated 2026-12-03.*
4. Error-feedback noise shaper, 3rd order for High and Medium (taps 3 - 1/16, shifts only) and 2nd order for Low.
5. Pack left and right compare values into one FIFO word.

### Correction constant
*Added 2026-12-23*

The correction is `(u^3)''/24`, but that is only the first term of the pulse shape's error, and the kernel approximates the second derivative with a second difference. With an exact 1/24 the correction came out slightly weak in the treble, which left about -95 dB at 10 kHz. The constant is now 1.0125/24 (691 / 2^14, was 683 / 2^14), found by sweeping it in the edge model at 10 kHz. That gains 8 to 11 dB at 10 kHz at every rate and costs nothing. It gives back up to 1 dB at 3 kHz and 1 to 3 dB at 6 kHz, where every figure stays at -104 dB or better. Tables are in "High level at each rate".

### High on 32x32 multiplies (RP2350)
*Added 2026-12-23*

The M33 has 32x32 multiplies that keep the high word in one instruction (`SMMUL`, `SMMLA`, `SMMLS`), so the RP2350's High works on the full Q30 fraction instead of 15-bit pieces. The M0+ has none and keeps the 16-bit form described in "Fixed-point bound". `PWM_MOD_HIGH_MUL32` picks the form from `__ARM_FEATURE_DSP`. The two differ in the last bits. `pwm_kernel.c` holds a reference for both (`PWM_MUL32`), and every host test runs both.

1. Cube: `c = smmul(smmul(d, d), d)`, Q30 in, Q26 out, no clamp.
2. Compare value: `t = feedback - hi(d * kt) + hi(t2 * kc) + centre` in Q20, with `kt = TOP << 22` and `kc = TOP * 2831155` (1.0125/24 in Q26). The two products accumulate straight onto the shaper feedback.
3. Output: `USAT #16, t, ASR #20`, one instruction for the shift and the floor at 0. It does not clamp to TOP. A compare value past TOP is fully high, exactly like TOP, so the pin is the same.

`kt` fits int32 only up to TOP 511. A larger TOP (only at faster sys clocks) halves `kt` and `kc`, doubles the sum, rounds `d0` to 2^11 so silence stays exact, clamps the cube's input to [0, 1) so the compare value cannot wrap, and always takes the rolled loop. The interval bound holds for K 1 to 16 and TOP 16 to 1000 (largest term 0.998 of 2^31, `kt` at TOP 511).

| M33 instructions per stereo frame | K = 8 | K = 9 | K = 4 | Per call |
|---|---|---|---|---|
| Before | 602 | 659 | 369 | 206 to 222 |
| 32x32 form | 463 | 497 | 302 | 221 to 234 |

Measured on an RP2350 (wirecap build, four High slots, Core 1 running only the pump, `bench_results/pwm_high_2026-12-23`), as a share of Core 1 per stereo slot:

| Level, rate | Before | After |
|---|---|---|
| High, 44.1 kHz | 14.1 % | 11.0 % |
| High, 48 kHz | 13.8 % | 10.8 % |
| High, 96 kHz | 16.8 % | 14.3 % |
| Medium, 48 kHz | 8.8 % | 8.8 % (unchanged code) |
| Low, 48 kHz | 3.8 % | 3.8 % (unchanged code) |

The RAM-resident kernel shrinks by about 720 B on RP2350 and is unchanged on RP2040. `test_fifo_model.py` still uses the 2026-12-03 costs, which are now conservative for RP2350 High.

### Fixed-point bound
*Last updated: 2026-12-23 (691 constant; this section's cube steps are the RP2040 form, the RP2350 form is above). Previously 2026-12-03*

The kernel is int32 throughout, and every product is bounded by interval analysis. The clamp gives `|x| <= 2^18 - 1`. The prefilter accumulator stays below `0.18 * 2^31`. The spline output is a non-negative weighted sum of prefilter outputs whose weights total `K^3`, so it stays below about `0.723 * 2^31` at every K. The integrator states are bounded by the L1 norm of their impulse responses times the largest prefilter output.

**High's cube correction (2026-12-03).** `d` is the Q30 low fraction of a pulse. Each pulse:

1. Advance the integrators. They run one pulse ahead, so `d0 - i4` is the next pulse's low fraction.
2. Clamp that fraction to [0, 1) on 15 bits, `w = clamp(d_next >> 15, 0, 32767)` (one USAT on the M33).
3. Cube it in Q30, `c = ((w * w) >> 15) * w`. Every product is unsigned and below 2^30.
4. Take the second difference `t2 = c_next - 2 c + c_last`.
5. Form `x = (d >> 10) - ((t2 >> 10) * 691 >> 14)` in Q20 (691 / 2^14 is 1.0125/24, see "Correction constant"), and `v = centre - x * top` as before.

Every cube lies in [0, 2^30), so `t2` lies in (-2^31, 2^31) whatever the signal or history. The firmware computes it modulo 2^32, and the result is exact. `(t2 >> 10) * 691` stays below 0.68 of 2^31, and the correction is at most 88,448 in Q20 (0.08 of a full fraction). The clamp holds only for pulses already at a rail, and it keeps a wrapped fraction out of the cube. The firmware `pwm_mod.c` is bit-exact with the reference `tools/pwm_model/pwm_kernel.c`, though not the same code since 2026-12-03 (see "Kernel and pump speed pass").

Worst case at K = 4 and TOP = 400, as a fraction of `2^31`. `d` and `i4` are unchanged from the old kernel. `i1` to `i3` now feed only the integrators, which are exact modulo 2^32 as in Medium.

| Term | i4 | d | cube | t2 | (t2>>10)*691 | x*top | v, shaper, quantiser |
|---|---|---|---|---|---|---|---|
| Peak | 0.723 | 0.973 | 0.500 | 0.99991 | 0.675 | 0.397 | 0.399 |

`pwm_mod_config()` enforces High's limits. With the cube form K may be 1 to 16 (`PWM_MOD_HIGH_K_MIN` 1, was 4). The old K limit came from the slope and curvature product, which no longer exists. TOP must be 16 to 1000 (`PWM_MOD_HIGH_TOP_MIN` and `_MAX`, was 900). The interval bound holds up to TOP 1007, and at 1000 `v` and the quantiser reach 0.994. Below TOP 10 an odd TOP's `d0` pushes `d` past int32. So High now also runs at 480 MHz and 44.1 kHz (K = 6, TOP = 907). Medium and Low are safe for K 1 to 16 and TOP up to 1024, with a largest term of 0.976.

Idle output is `floor(TOP/2)` at every level and rate, the same as the hold word `pwm_mod_silence_word(TOP)`. For odd TOP (44.1 kHz) High starts `d` at `2^29 + (round(2^19 / TOP) << 10)` so its centre lands there too. High stores its two cubes as offsets from the idle cube, `cube(d0)`, so a zeroed state (reset, level change, flash resume) is already an idle history and plays the hold word from the first pulse. `test_kernel_oracle.py` checks that at every TOP from 16 to 1000, from a zeroed state and from a reset straight after a tone.

`tools/pwm_model/test_overflow.py` runs a wide-integer shadow of the kernel at full scale up to Nyquist at every rate and level, and checks the interval bound for every K and TOP the config accepts. `test_bitexact.py` checks the silence centre.

### Alignment
*Last updated: 2026-12-02*

- **Rate lock.** Structural, from the frame length above.
- **Synchronized start.** `start_output_slots_in_sync()` starts the PIO state machines and the PWM slices a fixed, measured time apart with interrupts off. `audio_pwm_enable_sync_prepare()` runs before interrupts are disabled. It fills the FIFO with the hold word and writes the hold duty to CC while the slice keeps running, so a slice never driven sits at 0 % (pins driven low) and a slice already holding keeps its duty, with no step on a restart. It does not trigger DMA or set `enabled`. `audio_pwm_enable_sync_start()` runs in the interrupts-off section and makes both starts itself. It stores the PIO start bits first, then enables the slices `PWM_START_DELAY_CYCLES` later. In between it clears EN for the mask and writes each slot's counter preload `TOP - 1` and DMA DREQ-counter clear. After the enable it triggers DMA before the first wrap, re-stamps the pump's time anchors and sets `enabled`. A gap of any length between prepare and start is therefore safe. See "Start timing". *Updated 2026-12-23.*
- **Pins before the start ramp.** From setup until the start ramp the pins are driven low by the running slice at 0 % duty, never high-Z. A restart from hold keeps the hold duty, so the pin never steps.
- **Modulator delay.** Each level has a fixed delay (prefilter, spline and CC latch for High and Medium, close to zero for Low). The interrupt reads the ring that many frames ahead of the FIFO position it is writing, so the delay cancels exactly. Preloading the slice counter at start absorbs the fractional part. The implemented figures are in "Per-level delay" below.
- **Ring accounting.** The slot's consumed position is the slice's play position (FIFO words played divided by K). For underrun detection the reader is treated as sitting one lead ahead of that, since those frames are already modulated.
- **Underrun and group skip.** If the interrupt reads past what has been written it gets the ring's erase-ahead silence and plays 50 % duty, the same behaviour as S/PDIF. The group skip then realigns every slot identically.
- **Flash writes.** Core 1 is parked and the interrupt cannot run. The FIFO is filled with silence words first. On resume the pump re-anchors its play position from Core 0's consumed position, which the stall alarm's 1 ms silence pump keeps tracked through the window, not from a nominal-rate time estimate. The frame-to-word mapping does not change. The modulator state is reset on resume.
- **Teardown and pin moves.** Teardown, `attach_pins` and `change_pins` on a driven slice always ramp it to 0 % first (`audio_pwm_quiesce`, a 20 ms direct compare ramp in 50 µs steps). The ramp-down wait also ramps slots that are disabled but still driven. Disabled slots park at the hold duty.

### Start timing
*Added 2026-12-23. Measured on RP2350 with the wirecap rig (`bench_results/pwm_start_2026-12-23`)*

A PWM slot's pulse centre must land on the S/PDIF frame start, which is also where an I2S slot's MSB starts. The first version stored the PIO start, returned through flash, then set up and enabled the slices. A flash cache miss on that return moved the PWM start by a few hundred nanoseconds, so each restart landed on one of three offsets (0.84, 1.15 or 1.58 µs late at 48 kHz).

The start now runs entirely from RAM in this order.

1. In I2S slave mode, wait for the external LRCLK edge (`start_slots_now()` in `main.c`). Then store the PIO start bits at once, because S/PDIF is placed against the external I2S slots by how closely it follows that edge.
2. Wait while the slices keep running, then freeze and preload them. A frozen pin holds one level, so the freeze is left to the last `PWM_START_SETUP_CYCLES` (160, about 0.5 µs).
3. Enable the slices `PWM_START_DELAY_CYCLES` after step 1, timed with Core 0's SysTick.

The delay is one slice period, plus the 1/128 frame S/PDIF takes from its start to its first edge, less 17 cycles of code overhead (`PWM_START_OVERHEAD_CYCLES`). `PWM_PIPELINE_PULSES` is 3 instead of 2 to account for the extra period. The last few cycles are a short loop in one asm block with the enable store. A longer loop fetching from RAM can be stretched when DMA uses the same bank.

| Measured on RP2350 | Before | After |
|---|---|---|
| PWM against S/PDIF, 44.1, 48 and 96 kHz | 0.83 to 1.67 µs late, varying per start | within 10 ns |
| Spread between starts at one rate | about 740 ns | under 10 ns (2 to 3 sys cycles) |
| Skew between two PWM slots | not measured | 0 |
| I2S slave mode, PWM against S/PDIF | 0.89 to 1.63 µs, varying | within 10 ns |
| I2S slave mode, 96 kHz, I2S against S/PDIF | 137 to 872 ns, varying | 156 to 182 ns |

The overhead was measured on RP2350 only. The RP2040 runs the same source, and its instruction sequence is a few cycles different, so it should land within some tens of nanoseconds. That is not measured.

### Per-level delay
*Last updated: 2026-12-23 (`n` includes one more pipeline pulse). Previously 2026-12-02*

From the kernel structure (`pwm_mod_delay_frames()`, `pwm_mod_delay_residual_halfpulses()`), bit-exact against the model. Frame `f` plays from pulse `f * K`.

| Level | Delay | At 48 kHz | Compensation |
|---|---|---|---|
| Low | K/2 pulses (the hold centres half a frame late) | 4 pulses, 10.4 µs | 0 frames read ahead, K half pulses as offset |
| Medium, High | 6K - 1/2 pulses (4 frames of prefilter, a 4-box spline with the integrators one pulse ahead) | 47.5 pulses, 123.7 µs | 5 frames read ahead, 2K - 1 half pulses as offset |

The half pulses split into whole words placed early, `n = residual / 2 + PWM_PIPELINE_PULSES`. `n` is 7 / 7 / 5 for Low and 11 / 10 / 6 for Medium and High at 44.1 / 48 / 96 kHz.

Every start, at every level, preloads the counter with `TOP - 1` (`PWM_START_PRELOAD_CTR`), the turning point at the top of the count. Either count direction reaches the first wrap TOP cycles later, so the result is direction-independent to within one sys cycle (3.3 ns). That preload is the half pulse an odd residual needs. Low at 48 and 96 kHz has an even residual and so plays half a pulse (1.30 µs) early relative to the other slots. This is accepted, since one preload for every level is what lets a level change skip the resync. 44.1 kHz at every level, and Medium and High at every rate, are exact. Measured on RP2350 at the pin on 2026-12-23: Medium and High are exact at all three rates, and Low at 48 kHz is half a pulse early as derived (see "Start timing").

### Pump timing
*Last updated: 2026-12-03*

- **Lead.** The pump writes up to `PWM_PUMP_LEAD_WORDS` (224) words past play: 28 frames (0.58 ms) at 48 kHz, 24.9 frames at 44.1 kHz and 56 frames at 96 kHz. The ring frames the pump may already have read (the reader lead, `ceil((224 + n) / K) + d + 1`) are 27 to 64 frames and must stay within the ring's 64-frame erase-ahead. Medium and High at 96 kHz sit exactly on it.
- **Pass structure.** The timer fires every 250 µs. Each pass first stamps hold words one FIFO ahead for every live slot, then serves the slots round-robin in segments of at most 108 words (`PWM_PUMP_CHUNK_WORDS`, 32 before 2026-12-03). A normal pass needs 96 to 100 words per slot, so it is one full segment, usually a one-frame follow-up for the words played meanwhile, and the empty segment that ends the slot. No new segment starts once the pass has run 200 µs (`PWM_PUMP_BUDGET_US`). A pass cut by the budget resumes with the cut slot next time.
- **Thread-mode gap.** The next pass starts at least 50 µs (`PWM_PUMP_MIN_GAP_US`) after one ends. The alarm re-arm re-reads the timer after writing the target. If the target has already passed it disarms, clears the pending interrupt, retargets now plus the gap and tries again, as the SDK's `hardware_alarm_set_target` does.
- **Guard.** A written frontier closer to play than `PWM_PUMP_GUARD_WORDS` counts as behind, and the pump re-places it rather than write onto a word DMA may already have fetched. Each segment re-reads the play position before it writes, so the guard only has to cover one segment. The longest segment is bounded by `PWM_PUMP_SEG_MAX_US`, per platform since 2026-12-03: 75 µs on RP2350 and 120 µs on RP2040 (50 µs on both before). The guard is `ceil(396,900 Hz * SEG_MAX) + 1`, 31 words on RP2350 and 49 on RP2040 (21 before). The kernel now writes each channel's half of a word in its own pass over the segment, so a word is complete only near the segment's end. The guard covers that, because it spans the whole segment. The behind path keeps frame `f` at word `f * K - n` and never writes a fetched word.
- **Priority.** The pump interrupt runs at 0xC0 (`AUDIO_PWM_PUMP_IRQ_PRIORITY`), below the multicore lockout's SIO FIFO interrupt (default 0x80), enforced by a static assert. The lockout can therefore park Core 1 in the middle of a pass. That is safe because both lockout sites call `audio_pwm_flash_silence()` first.
- **Static checks.** The guard plus one period and one segment of start jitter at the fastest pulse rate stays below the 224-word lead: 31 + 129 = 160 words on RP2350 (64 to spare) and 49 + 147 = 196 on RP2040 (28 to spare, 83 before). A segment holds at least one whole frame. `pwm_fifo_derive_rate()` applies the pulse-rate limit (`PWM_PULSE_HZ_MAX`, 396,900 Hz) inside its K search and tries a smaller K, so a faster sys clock cannot outrun the guard.
- **Model run.** `tools/pwm_model/test_fifo_model.py` runs the header's exact FIFO code and fails any write onto a fetched word, with the 2026-12-03 kernel costs. Every level now fits on both platforms with every slot at High (cube correction): RP2040 two slots 60 to 69 % of Core 1 (longest segment 92 µs at 96 kHz), RP2350 four slots 60 to 73 % (47 µs). On those loads a clean run keeps at least 33 words above the guard on RP2040 and 76 on RP2350 (68 before), with a 50 µs minimum gap. Overload is still exercised by rows that scale the kernel cost until a full chunk takes 95 % of the segment bound (RP2040 85 %, RP2350 106 to 109 % of Core 1). Those fall behind and play silence gaps, but no segment leaves the bound and no write lands on a fetched word.
- **Clamp.** Medium and High clamp every pulse to 0 to TOP (`clamp_cc()`), except that High on RP2350 clamps only at 0, since a value past TOP plays the same fully high pulse (*2026-12-23*). Low clamps only near the rails, where the shaped error could reach past them. Elsewhere a proven bound makes the clamp a no-op (see "Kernel and pump speed pass"). No shaped error can wrap a compare value.

### Level changes
*Last updated: 2026-12-02*

Every start uses the same `TOP - 1` preload, so no level change needs a new one. `audio_pwm_level_change_needs_resync()` and the level-change resync path are removed. Every level change waits for the soft fade to silence and swaps the modulator in place, with no slot stopped and the FIFO never re-anchored. The pending levels are taken in one atomic snapshot. A SET that leaves the eventual level unchanged returns OK and queues nothing.

### Core 1 load
*Last updated: 2026-12-03*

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

These figures predate both the RP2350 hardware measurement and the 2026-12-03 speed pass. Current estimates per stereo slot are in "Kernel and pump speed pass". `test_fifo_model.py` now models High (cube correction) at 190 / 67 cycles per frame / pulse plus 250 per kernel call on RP2350 and 280 / 157 plus 460 on RP2040, from qemu instruction counts times 1.2 and 1.4 cycles per instruction. The fits table below has not been redone. *Updated 2026-12-03.*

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

### Kernel and pump speed pass
*Added 2026-12-03. Every cost figure in this section is an estimate until the unit is measured again.*

The modulator does the same arithmetic as before with far less overhead around it, and the pump calls it fewer times per pass. Every FIFO word is bit-identical to the previous kernel for every input, level and rate. The frame-to-word mapping, the lead, the per-level offsets, the timer, the start sequence and every alignment rule are unchanged. Only the chunk, the segment bound and the guard derived from it moved.

**Kernel (`pwm_mod.c`).**

- Each level has paths specialised for K = 8, 9 and 4 (44.1, 48 and 96 kHz at 307.2 MHz), all from one template. The pulse loop unrolls, loop control goes away and the shaper's e1, e2, e3 rotation becomes register renaming. Any other K runs the same template as a rolled loop.
- Each channel writes its own halfword of every FIFO word, so the compare arrays and High's packing loop are gone. The L/R swap is now just which halfword a channel writes, picked once per call, so no shift is left. Little-endian is static-asserted.
- Low on the M33 runs both channels in one loop, the low-half channel first, with one 32-bit store per pulse pair (a constant 16-bit shift). That is 136 instructions per frame against 158 one channel at a time. On the M0+ the two shaper states do not fit its eight low registers, and pairing counts 261 against 216, so the M0+ runs Low one channel at a time (`PWM_MOD_LOW_PAIRED`).
- High holds its last integrator as `d0 - i4` and Medium as `i4 + half`, which drops a per-pulse subtract and frees the register High used to reload `d0` and `centre` from the stack.
- A frame that fits before the FIFO end takes the unrolled path. The one frame per lap that straddles the end, and a Low frame near a rail, go to a small out-of-line routine with masked indices and the clamp.
- The input clamp is one SSAT on the M33. Clamping to -2^23 instead of -(2^23 - 1) gives the same result after the shift by 5.
- High divides by TOP only for an odd TOP. On the M0+ that divide is a library call.
- Compile flags were tried per platform: -O3, -funroll-loops and, on the RP2350, -mtune=cortex-m4. None executed fewer instructions in the hot loops than the project's -O2, and -O3 adds 3.5 KB of RAM code, so `pwm_mod.c` keeps the default flags.

**Biased shaper errors.** After quantising v, the error is e = v - (q << 20) with q = (v + 2^19) >> 20, so e lies in [-2^19, 2^19) for any v, wrapped or not. The kernel holds E = e + 2^19, which lies in [0, 2^20).

- Third order. v + 3(e1 - e2) - ((e1 - e2) >> 4) + e3 + 2^19 equals v + 3df - (df >> 4) + E3 with df = E1 - E2. The quantiser's rounding constant disappears, q = t >> 20, and the new E is the low 20 bits of t.
- Second order. v0 + 2e1 - (e1 >> 5) - e2 + 2^19 equals (v0 + 2^14) + 2E1 - (E1 >> 5) - E2. This holds because 2^19 is a multiple of 32, so (E - 2^19) >> 5 = (E >> 5) - 2^14 exactly. The 2^14 is folded into the held value once per frame.

Everything else is modular arithmetic, so q matches bit for bit. The state is converted back on store, so the stored state matches too.

**Low clamp bound.** Take v as the held value plus 2^14, and E1, E2 in [0, 2^20 - 1]. Each pulse computes t = v + 2E1 - (E1 >> 5) - E2. The term 2E1 - (E1 >> 5) rises with E1 from 0 to 2,064,383, and -E2 lies in [-1,048,575, 0]. So t lies in [v - 1,048,575, v + 2,064,383] for any shaper state. q = t >> 20 is in 0..TOP exactly when 0 <= t <= (TOP + 1) * 2^20 - 1. The errors stay in range at every pulse by construction, so for v in [1,048,575, (TOP + 1) * 2^20 - 2,064,384] the clamp can never act anywhere in the frame. The kernel tests this once per frame as `(uint32_t)(v - 2^20) <= (TOP + 1) * 2^20 - 3,112,960`. Its lower edge sits one count inside the exact limit so that it encodes as an immediate. Both edges are tight: one count further out, the extreme errors leave 0..TOP. `test_kernel_oracle.py` checks soundness and tightness for every TOP from 2 to 1024. At DEPTH 0.97 a held sample never comes within 5 counts of a rail at TOP 387 or 400, so at the supported splits every Low frame takes the unclamped path.

**Pump.**

- **Chunk.** `PWM_PUMP_CHUNK_WORDS` is 108 (12, 13 and 27 frames at K = 9, 8 and 4), so a normal pass is one full segment, usually a one-frame follow-up and an empty segment, instead of three or four segments.
- **Segment bound and guard.** High at 96 kHz is the longest segment: 27 frames plus a behind gap fill, estimated at 47 µs on RP2350 and 92 µs on RP2040 with a 10 % margin (46 and 86 µs before the cube correction). `PWM_PUMP_SEG_MAX_US` is 75 µs on RP2350 and 120 µs on RP2040, so the guards are 31 and 49 words. The RP2040 bound also sits above half the 200 µs budget. A full chunk is about one pass of one slot, so with two slots that is what lets an overload stay inside the segment bound, which the time box and round robin rely on. The static assert leaves 64 words on RP2350 and 28 on RP2040.
- **Lap estimate skipped.** The play sample now skips the whole-lap estimate when no lap is possible. The estimate is round(elapsed * q32 / 2^32), with q32 = floor(pulse_hz * 2^32 / 10^6). `pwm_configure()` holds pulse_hz to at most `PWM_PULSE_HZ_MAX`, so q32 is at most its value at 396,900 Hz. Then 643 µs * q32 + 2^31 < 256 * 2^32, so for elapsed up to 643 µs the estimate is under half a FIFO, and the old code returned delta unchanged. At 644 µs that no longer holds. Passes are 250 µs apart. A static assert and `test_fifo_model.py` both check the bound (`PWM_LAP_FREE_US`). The test comes before the `PWM_EN` register read, so a normal sample does no 64-bit multiply (a library call on the M0+) and no register read.
- **Frames without a divide.** floor(t / K) = (t * ceil(2^16 / K)) >> 16 for t < 4096 and K <= 16. Write ceil(2^16 / K) = (2^16 + e) / K with 0 <= e < K. Then t * m / 2^16 = t / K + t * e / (K * 2^16), and the extra term stays under 1/K whenever t * e < 2^16, which t < 4096 and e <= 15 guarantee. A pass moves t by about 100. A larger t, after a long stall, still divides. `test_fifo_model.py` checks every K against plain division for t up to 70,000.
- **Hold stamping.** `fifo_fill()` writes at most two contiguous runs, the same words in the same order, at 3 instructions per word (5 on the M33 and 6 on the M0+ before). This goes beyond the original list of changes, and it is exactly equivalent.

**Instruction counts.** Executed instructions per stereo frame from qemu exec traces of the compiled kernel (mps2-an505 for the M33, microbit for the M0+), steady state, both channels. Per pulse is per channel, from the K = 8 to K = 4 difference.

| Level | Core | Per pulse | K = 8 frame | K = 9 frame | K = 4 frame | Per call |
|---|---|---|---|---|---|---|
| Low | M33 | 16.5 to 6.3 | 328 to 136 | 361 to 148 | 196 to 86 | 61 to 111 |
| Low | M0+ | 26.5 to 9.8 | 525 to 216 | 578 to 234 | 313 to 138 | 96 to 212 |
| Medium | M33 | 26.5 to 15.3 | 624 to 376 | 677 to 386 | 412 to 254 | 66 to 168 |
| Medium | M0+ | 39.0 to 17.3 | 916 to 550 | 994 to 590 | 604 to 412 | 104 to 254 |
| High | M33 | 43.0 to 27.8 | 894 to 606 | 980 to 664 | 550 to 384 | 78 to 173 |
| High | M0+ | 63.5 to 50.5 | 1,316 to 1,006 | 1,443 to 1,106 | 808 to 602 | 204 to 287 |
| High, cube form | M33 | 27.8 to 29.0 | 606 to 606 | 664 to 662 | 384 to 374 | 173 to 209 |
| High, cube form | M0+ | 50.5 to 57.0 | 1,006 to 1,096 | 1,106 to 1,208 | 602 to 640 | 287 to 330 |

The last two rows are the 2026-12-03 cube correction against the speed-pass kernel. It costs the same per frame on the M33. On the M0+ it costs 9 % more per frame, from the clamp and two more live values in an already register-starved loop. The per-call cost rises by converting the cube history to and from its idle offset. High's RAM-resident code grows by 136 B on RP2350 and 1,140 B on RP2040, and both images by about 0.3 KB and 1.2 KB in all. In the RP2350 estimate below, High's per-call cost adds about 6 cycles per frame, to about 865.

The per-call cost rose because each channel now loads, converts and stores its state once per call. With the larger chunk there are about two calls per pass instead of three or four. On the M33 that adds back 3 (Low) to 9 (High) instructions per frame. On the M0+ it ranges from 3 saved (High) to 11 added (Low). The pump bookkeeping per slot and pass (96 hold words, the play samples and plans) falls by about 26 instructions per frame on the M33 and 60 on the M0+.

**RP2350 estimate per stereo slot at 48 kHz.** The hardware figures for the old code (High 1,184, Medium 896 and Low 576 cycles per frame) fit the old instruction counts as about 1.07 cycles per kernel instruction plus 211 cycles per frame of fixed pump cost. The fit reproduces Medium within 3 cycles. Applied to the new counts and the bookkeeping saving, it gives High about 860 cycles per frame (13.4 % of Core 1, was 18.5 %), Medium about 610 (9.6 %, was 14 %) and Low about 350 (5.4 %, was 9 %). RP2040 has no hardware figure. Its kernel instruction counts per frame fall 24 % (High) to 59 % (Low).

**RAM.** RAM-resident kernel code grows from 2,256 to 10,426 B on RP2350 and from 2,514 to 10,354 B on RP2040, and the pump grows by about 150 B. `.data` goes from 100,736 to 109,112 B on RP2350, which leaves 2,504 B of the `check_ram_placement.py` budget, and from 63,792 to 71,872 B on RP2040. The instance gains one word (`k_inv`).

**Verification.** `test_bitexact.py` is unchanged and passes. `test_kernel_oracle.py` compares the kernel with `pwm_mod_prev_oracle.c`, a verbatim copy of the kernel before this pass, word for word and state for state. It covers 78 level, K and TOP configurations (specialised and rolled K, odd, tiny and maximal TOP), both swaps, calls of 1 frame to past a whole FIFO, every FIFO start and counters near 2^32, plus the Low bound edges with extreme shaper states. That is 35 million words in each of four builds: Low paired and unpaired, plain and under UBSan. `test_overflow.py`, `test_fifo_model.py`, `test_host_harness.py` (both platforms, plain and sanitized) and `run_firmware.py` pass.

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

Slow clock changes do not matter because the period and the pulse width scale together. Only timing changes within a pulse count. The real figure for this PLL is unknown and needs a bench measurement. If it is near 30 ps, Low's -93 dBFS floor is close to what Medium and High will actually deliver.

**The soft VCXO's trim is not a slow change (corrected 2026-12-23).** Each trim pulse moves the clock by about 1.17 cycles (3.8 ns) within one or two PWM periods, which changes the width of the pulse it lands in. Simulated floor at High with a quiet signal: -91 dBFS at 3 ppm, -86 at 10 ppm and -77 at 100 ppm, up to about 3 dB better if the PLL smooths each step. It applies to inputs that steer the clock (S/PDIF, ADAT, I2S slave, AirPlay, VBAN, Bluetooth), not to USB. Not measured yet. The scripts are in `bench_results/pwm_audit_2026-12-22`.

### High level at each rate
*Last updated: 2026-12-23 (new correction constant and RP2350 form)*

Shipping kernel through the edge model, THD+N in dB at -1 dBFS.

| Form, rate | 1 kHz | 3 kHz | 6 kHz | 8 kHz | 10 kHz | 15 kHz | 19 kHz | 18+19 kHz | Noise, dBFS |
|---|---|---|---|---|---|---|---|---|---|
| RP2350, 48 kHz | -107.3 | -106.7 | -104.2 | -105.9 | -105.7 | -106.9 | -105.7 | -102.1 | -108.4 |
| RP2350, 44.1 kHz | -107.1 | -106.9 | -105.2 | -105.8 | -106.8 | -106.6 | -104.9 | -102.0 | -108.2 |
| RP2350, 96 kHz | -107.4 | -107.5 | -104.7 | -106.0 | -106.9 | -107.4 | -107.6 | -103.7 | -108.6 |
| RP2040, 48 kHz | -107.4 | -106.4 | -104.5 | -106.0 | -105.1 | -106.8 | -105.7 | -101.9 | -108.5 |
| RP2040, 44.1 kHz | -107.2 | -107.1 | -105.3 | -106.0 | -106.3 | -106.8 | -104.7 | -102.1 | -108.3 |
| RP2040, 96 kHz | -107.6 | -107.3 | -104.7 | -106.3 | -106.5 | -106.9 | -107.8 | -103.8 | -108.7 |

The 2026-12-03 kernel, with the constant at 1/24, for comparison. Firmware kernel through the edge model, THD+N in dB at -1 dBFS, with the cube correction (see "Fixed-point bound"). The second figure in each cell is the expanded-form correction it replaces.

| Rate | 1 kHz | 6 kHz | 10 kHz | 15 kHz | 19 kHz | 18+19 kHz | Noise, dBFS |
|---|---|---|---|---|---|---|---|
| 48 kHz | -107.3 / -107.4 | -106.8 / -106.8 | -94.6 / -96.3 | -105.9 / -99.8 | -105.1 / -86.6 | -101.5 / -85.5 | -108.3 / -108.5 |
| 44.1 kHz | -107.3 / -107.2 | -105.4 / -105.9 | -95.7 / -97.3 | -106.2 / -99.1 | -104.4 / -86.2 | -101.8 / -85.9 | -108.4 / -108.4 |
| 96 kHz | -107.9 / -107.5 | -106.5 / -106.5 | -99.1 / -100.5 | -106.9 / -107.4 | -107.6 / -107.5 | -102.9 / -87.9 | -109.0 / -108.6 |

Every figure is within 0.4 dB of the validated cube-form experiment. The fixed point is chosen for that and for cost. Two alternatives were measured. A count-domain High (Medium's integrators plus the cube term as one added constant multiply, no multiply by TOP) saved under one instruction per pulse on the M33 and none on the M0+, but came out up to 0.8 dB worse at 6 and 10 kHz. That is the same as an exact double-precision cube correction, so the experiment's fixed point is slightly favourable there. Finer cube input or higher prefilter tap precision made no difference. *Updated 2026-12-03.*

Refreshing the correction less often than every pulse was tested and rejected (6 kHz drops to -85 dB at every second pulse).

### All variants measured

`run_fixed.py tiers` for quality, cross-compiled instruction counts for cost. 48 kHz, per channel. Low, Medium and High are F, B and A.

| Tier | Interpolation, shaper | Noise | 1 kHz | 10 kHz | 19 kHz | Treble at 19 kHz | RP2350 | RP2040 |
|---|---|---|---|---|---|---|---|---|
| A (High) | Cubic, corrected, 3rd | -108 dBFS | -107 | -96 (-95 with the 2026-12-03 cube form) | -87 (-105) | -1.4 dB | 480 cycles, 7.5 % | 800, 12.5 % |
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
*Last updated: 2026-12-23 (start offset calibrated on RP2350). Previously 2026-12-02*

1. **Overload is not prevented.** Any mix of levels can be configured. RP2350 with four High slots and RP2040 with two High slots at 96 kHz are estimated over Core 1's time and will play silence gaps. Other heavy mixes may too. The cost estimates come from static counts and qemu ratios, not hardware. Enforcement waits for the general CPU and RAM resource budgeting.
2. **Margins.** On loads that fit, the model keeps at least 33 words (RP2040) and 76 words (RP2350) to the guard after a clean run and 13 words of live-write slack in the worst case. The RP2040 static margin for a late pass is 28 words (70 µs), down from 83, because its segment bound rose to 120 µs. *Updated 2026-12-03.* An interrupt that holds off the pump longer than the model assumes, or an EQ worker load that delays its timer, eats into that directly. The pump's 50 µs thread-mode gap protects Core 1's other work but not the pump itself.
3. **Start offset on RP2040.** Calibrated on RP2350 on 2026-12-23 (see "Start timing"). The RP2040 uses the same constant and has not been measured. Low at 48 and 96 kHz is half a pulse early by design.
4. **3 ms latency margin.** A 3 ms target is 144 frames at 48 kHz against a reader lead of 30 to 36 frames plus one pump period. It has not run under load. *Updated 2026-12-02.*
5. **Default pins collide.** Each slot's default right pin (the default data pin XOR 1) is another slot's default data pin, so no slot can switch to PWM on factory pins while its neighbour drives that GPIO. Console should offer a pin choice when it offers PWM.
6. **Host clients.** Console and the ESP32 front-panel client need the new type, the three commands, the latency refusal and the 5,920-byte bulk layout before release.

## Not yet verified

- Real edge jitter of the PLL, with and without the soft VCXO trimming.
- Any RP2040 hardware measurement, and any analog one. RP2350 Core 1 cost and pin timing are measured (*2026-12-23*). Other figures are from the model, instruction counts or qemu traces.
- The start offset on RP2040. *RP2350 measured 2026-12-23, see "Start timing".*
- That the lead and timer period hold at the 3 ms latency option under full load.
- The Core 1 cost estimates in "Core 1 load".
- Whether the PWM DREQ is a pulse or a level. Arming DMA at the synchronized start, with the slice stopped, clears the DMA DREQ counter (`dbg_ctdreq`) on the strength of the datasheet text alone.
- Whether the sub has its own delay line to free. *Answered 2026-12-02: it did, and Phase 1 freed it.*
