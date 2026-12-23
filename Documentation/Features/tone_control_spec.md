# Tone Controls

*Last updated: 2026-12-23*
*Status: built in the firmware and tested on RP2350 hardware (section 7). RP2040 is tested on a host only. Figures come from `tools/tone_test/run.sh`, which runs the firmware's own code, unless marked as hardware. Console has no controls for it yet.*
*Platforms: RP2040 + RP2350*

## 1. Summary

Three knobs, **Bass**, **Treble** and **Tilt**, plus an on/off switch. They are a listener's control and are separate from the PEQ, which stays reserved for correcting speakers and rooms.

Tilt is bass down and treble up by the same amount, so all three knobs share two filters per output. The filters are shaped so that Tilt is a nearly straight line from 20 Hz to 20 kHz.

The block is **subtractive**. The loudest end of the range always sits at 0 dB and everything else is cut below it (section 4.1). Turning Tilt up leaves 20 kHz where it was and lowers the rest, down to 20 Hz. Turning a knob therefore cannot push the signal into clipping, and the output volume is not touched.

## 2. Controls

| Control | Range | Default | Meaning |
|---|---|---|---|
| Enable | on, off | on | Off glides the sound back to flat |
| Bass | -12 to +12 dB | 0 | Level at 20 Hz compared with the mids. Up cuts everything else, down cuts the bass |
| Treble | -12 to +12 dB | 0 | Level at 20 kHz compared with the mids, in the same way |
| Tilt | -12 to +12 dB | 0 | A straight slope through the whole range. +3 leaves 20 kHz at 0 dB, puts 630 Hz at -3 dB and 20 Hz at -6 dB. -3 is the mirror image |
| Outputs | mask | all | Outputs the block runs on |

Enable defaults to on so that a knob works as soon as it is turned. With all knobs at 0 the block does nothing and costs nothing.

Bass and Treble are broad. This is the shape of each at +6 dB, 48 kHz, compared with the mids. The whole curve then sits 6 dB lower, so its top is at 0 dB:

| | 20 Hz | 50 Hz | 100 Hz | 200 Hz | 500 Hz | 1 kHz | 2 kHz | 5 kHz | 10 kHz | 20 kHz |
|---|---|---|---|---|---|---|---|---|---|---|
| Bass | 6.0 | 4.4 | 3.2 | 2.1 | 0.7 | 0.2 | 0.1 | 0 | 0 | 0 |
| Treble | 0 | 0 | 0 | 0.1 | 0.3 | 0.9 | 2.1 | 3.6 | 4.8 | 5.9 |

## 3. Filter design

### 3.1 Gains

```
g_bass   = min(bass - tilt,   +14 dB)
g_treble = min(treble + tilt, +14 dB)
level    = -max(g_bass, g_treble, 0)
```

`level` is the subtractive part. It lowers the whole block so that the louder end lands on 0 dB (section 4.1).

The +14 dB limit protects the RP2040 fixed-point filter (section 5.3). It applies on both platforms so they sound the same. It is reached only when Tilt and Bass or Treble together ask for more than 14 dB at one end. The stored knob values are not changed by it.

### 3.2 Shape

Each filter is one second-order section made of two gentle first-order shelf steps. A step has a corner `f` and a weight `w`. For a filter gain `g` in dB:

```
r    = 10^(g * w / 40)
t    = tan(pi * f / fs)
bass step:    H(s) = (s + t*r) / (s + t/r)              unity at high frequencies
treble step:  H(s) = (1 + s*r/t) / (1 + s/(r*t))        unity at DC
```

`s` is the bilinear variable `(1 - z^-1) / (1 + z^-1)`, so no further warping is needed.

| Filter | Rate | f1 (Hz) | f2 (Hz) | w1 | w2 |
|---|---|---|---|---|---|
| Bass | all | 36.5 | 246.5 | 0.594 | 0.544 |
| Treble | 44.1 kHz | 1654 | 8969 | 0.560 | 0.434 |
| Treble | 48 kHz | 1627 | 8913 | 0.549 | 0.456 |
| Treble | 96 kHz | 1611 | 10038 | 0.540 | 0.549 |

The treble constants depend on the sample rate because the digital filter bends near half the sample rate. One set for all rates gives up much of the accuracy.

`tools/tone_fit/fit.py` reproduces the constants. They are fitted over the whole ±12 dB range.

### 3.3 Accuracy

Largest error, then RMS error, against a perfectly straight line from 20 Hz to 20 kHz at Tilt 6 (12 dB end to end). Tilt 3 has half of it.

| Design | 44.1 kHz | 48 kHz | 96 kHz |
|---|---|---|---|
| Earlier recipe, shelves at 96 Hz and 3.5 kHz | 0.156 / 0.072 | 0.156 / 0.066 | 0.398 / 0.109 |
| Earlier recipe, shelves at 228 Hz and 1373 Hz | 0.139 / 0.049 | 0.130 / 0.040 | 0.431 / 0.096 |
| Standard shelves, refitted per rate | 0.103 / 0.057 | 0.089 / 0.046 | 0.078 / 0.040 |
| **This design** | **0.074 / 0.041** | **0.064 / 0.038** | **0.057 / 0.035** |
| Best found for any two such filters | 0.062 / 0.040 | 0.056 / 0.037 | 0.049 / 0.033 |

At Tilt 12 (24 dB end to end) this design is within 0.139 / 0.071 dB at 44.1 kHz, 0.122 / 0.065 dB at 48 kHz and 0.111 / 0.057 dB at 96 kHz.

- The last row lets every pole and zero move freely and refits for each rate and setting. It is the practical limit for two filters with real poles and zeros. Going further needs a third filter.
- Both platforms give the same figures to 0.001 dB. RP2040 gets there by deriving two of its fixed-point coefficients from the exact gain at DC, because rounding them alone bends the bass.
- Putting Bass and Tilt in one filter differs from two separate filters by under 0.05 dB when they add up to 14 dB of boost, and by up to 0.4 dB when both cut by 12 dB.

## 4. Signal flow

```
Output EQ and crossover -> TONE -> output gain x volume -> loudness -> limiter -> delay
```

- **Before the output gain**, so a mute or fade also fades what is still ringing in the filters. After the gain, that ringing was cut off when the fade reached zero, which clicked.
- **Before the limiter**, so an enabled limiter catches the rare peaks described in section 4.1.
- **Separate from loudness.** The two do not share filters. Sharing would save one filter and tie together two features with their own switches and masks.
- **Test signals.** An output carrying a RAW test signal skips the block, as it skips loudness.
- **EQ bypass** does not affect tone.
- Outputs that share a crossover must have the same mask setting, or their sum changes. Console should tick or untick such outputs together.

### 4.1 Subtractive operation

The knobs set the shape of the curve. The curve is then placed so that its louder end is at 0 dB, and the rest is a cut.

| Setting | 20 Hz | 630 Hz | 20 kHz |
|---|---|---|---|
| Tilt +6 | -12 dB | -6 dB | 0 dB |
| Tilt -12 | 0 dB | -12 dB | -24 dB |
| Bass +6 | 0 dB | -5.5 dB | -6 dB |
| Bass -6 | -6 dB | -0.5 dB | 0 dB |

- **No frequency from 20 Hz to 20 kHz ends up louder than with tone off.** This was checked on both platforms, at all three rates, for 1,323 combinations of the knobs.
- **Below 20 Hz the curve keeps rising a little.** The most it reaches is +1.9 dB near DC, with the bass filter at its +14 dB limit.
- **The placement depends on the three knobs and nothing else.** Volume, output gains and loudness neither affect it nor are affected by it.
- **The sound gets quieter as a knob goes up.** The user turns the volume up to compensate. Only a system already at full volume loses level.
- **A limit of the method.** A signal built for the purpose, close to a square wave, can still rise above its original peak by about 3 dB at Tilt 12, and by 5.5 dB with Bass and Treble both at +10 dB (48 kHz). Music does not come close: limited pink noise stayed 3 dB below its original peak at Tilt 12. An enabled limiter catches such peaks.
- **There is no setting for it**, and enable off removes it along with the filters.

A rule that lowered the level only when the volume left too little room was considered and rejected by the owner on 2026-12-23. It tied tone to the output volume, and made the top of the volume range do nothing.

## 5. Implementation

### 5.1 Code and kernels

`tone.c` and `tone.h` hold the settings, filter design, glide and per-output state. The filters use `Filter`, the PEQ's own section type.

| | RP2350 | RP2040 |
|---|---|---|
| Settled | `dsp_cascade_block()`, the kernel the PEQ and crossover run in | `tone_biquad()`, the PEQ's biquad with a rounded multiply |
| Gliding | `tone_ramp()`, the same SVF step from `dsp_svf.h` with a moving output mix | `tone_biquad()` with moving coefficients |

- **RP2350 needed no refactor.** The PEQ kernel takes any array of `Filter` sections. Tone hands it a two-entry array per output, marked as SVF shelves, and the kernel runs the pair together in its unrolled shelf loop. Both filters are always SVF, at every rate. That is the choice the PEQ's hybrid rule makes for corners this low.
- **RP2040 cannot use the PEQ's assembly.** Its multiply truncates. With poles as low as tone's, that leaves a DC offset of up to -72 dBFS, against below -110 dBFS with rounding. Loudness has the same problem, so tone shares its rounded multiply, `loudness_mul_q28()`. There is no SVF on RP2040.
- The subtractive level is multiplied into the bass filter's output weights (`svm0-2` on RP2350, `b0-2` on RP2040), so it costs no extra work per sample. The bass filter therefore runs whenever that level is not 0 dB, even with `g_bass` at 0.
- On RP2350 the analog form maps to the SVF with `g = sqrt(p1*p2)` and `k = (p1 + p2)/g`, where `p` are the poles, `z` the zeros and `K` the gain at high frequencies. The mix is `m0 = K`, `m1 = K*(z1 + z2)/g - K*k`, `m2 = K*z1*z2/g^2 - K`.
- The published set carries the coefficients and the mask. Core 0 reads its pointer once per packet and passes it to core 1 in `core1_eq_work`, as loudness does.
- An output that is masked off, disabled, muted to zero or RAW is skipped, and starts again from clear state. A filter with nothing to do is bypassed.

### 5.2 Changing a setting without clicks

- The two filter gains glide to their targets at 0.1 dB per millisecond, with the start and end rounded off by an 8 ms time constant. A 6 dB change takes about 100 ms. Without the rounding, each start and stop ticked at about -70 dBFS on hardware.
- `tone_service()` runs in the main loop and publishes a step for about every millisecond of audio played (`tone_frames`). It must not step by the clock: that drifts against the packets, so some get no step and the next a double one. With no audio it steps by the clock every 10 ms. A step is at most 0.5 dB, so a stalled main loop slows the glide instead of making it jump.
- Each output ramps from the coefficients it holds to the published ones over 1 ms, or over the packet when that is longer. Short packets share one ramp. RP2350 ramps the three mix values and steps the poles. RP2040 ramps all five coefficients.
- An output that starts running always ramps in from flat.
- On RP2040 a filter that has reached 0 dB keeps running for 50 ms, because its bass poles still hold energy. Stopping at once left a -57 dBFS click. On RP2350 the mix ignores the state at 0 dB, so the filter stops at once.
- The subtractive level has its own rounded glide. Taken directly from the filter gains it has a corner where the louder end changes from bass to treble, which ticked. It is never less than the gliding filters need, so the 0 dB ceiling holds during a glide.
- Enable and disable glide to and from 0 dB, so they need no separate fade.
- A mask change glides to 0 dB, waits 60 ms for every output to settle, takes the new mask, then glides back.
- Preset loads, bulk writes and rate changes are already muted, so they set the final values at once.

Largest residual above 480 Hz, 60 Hz sine at -12 dBFS. The host figure is the worst of 16, 48 and 192-frame packets at 48 kHz, over eight starting points in the sine. The 192-frame packets set most of them, and shorter ones stay below -92 dBFS. The hardware figure is one RP2350 at 44.1 and 48 kHz.

| | RP2350, host | RP2040, host | RP2350, hardware |
|---|---|---|---|
| Tilt from 0 to +12 or -12, and across | -81 dBFS | -83 dBFS | -85 dBFS |
| Enable on, off, on | -81 dBFS | -87 dBFS | -86 dBFS |
| Mask off and on | -86 dBFS | -84 dBFS | -85 dBFS |
| Bass and Treble moved together, changing direction | -81 dBFS | -85 dBFS | -91 dBFS |

A plain step per packet left -50 to -59 dBFS on RP2040.

### 5.3 RP2040 number range

Q28 holds values up to 8.0, and full scale is 2.0. The treble filter's coefficients pass 8.0 at +15.3 dB at 96 kHz, and reach 6.9 at the +14 dB limit.

The bass filter carries the subtractive level and runs first, so the treble filter gets a lowered signal. Full-scale signals built to be the worst case, for each of nine extreme settings, matched double precision within -107 dBFS. Full-scale sines from 20 to 60 Hz matched within -104 dBFS. The DC left by rounding is -119 dBFS.

Tone runs before the volume, so PEQ boosts reach it at full size. With the most extreme knob settings, low sines first fail at +9 dBFS at 44.1 and 48 kHz and at +5 dBFS at 88.2 kHz.

`loudness_mul_q28()` had to be corrected for this. Its two cross products can pass 2^31 together when a coefficient is near 8.0, so they are now added at half scale. Before, Bass +12, Treble +12 and Tilt +2 at 96 kHz broke up on full-scale low sines.

### 5.4 Cost

| | RP2350 | RP2040 |
|---|---|---|
| CPU at 48 kHz, all outputs, both filters active | 3 % of each core, measured | Not measured. Estimated at 10 % of each core |
| CPU at 96 kHz | 6 % of each core, measured | Not measured. Estimated at 19 % of each core |
| CPU with the knobs at 0 | None measurable | Not measured |
| Data RAM (`.bss`) | 1,472 B, of which 1,152 B is per-output state | 484 B, of which 304 B is per-output state |
| Code RAM (`.data`) | 1,256 B more. 8,868 B of the budget is left | 1,568 B more. **432 B of the 94,768 B budget is left** |
| Flash | About 4 KB | About 5 KB |

RAM is the release build before and after, everything included. The CPU readings are whole percents at 307.2 MHz with signal on all eight outputs.

## 6. Host interface and storage

### 6.1 Commands

Page DYN, revision 2 to 3. All take `wValue` 0. Each is a GET and SET pair.

| Cmd | Name | Size | Notes |
|---|---|---|---|
| 0x40 | `TONE_ENABLE` | 1 | Non-zero enables |
| 0x41 | `TONE_BASS` | 4 | f32 dB, clamped to -12..+12 |
| 0x42 | `TONE_TREBLE` | 4 | f32 dB, clamped to -12..+12 |
| 0x43 | `TONE_TILT` | 4 | f32 dB, clamped to -12..+12 |
| 0x44 | `TONE_MASK` | 2 | u16, bit k is output k |

A non-finite float is refused with `VC_ERR_VALUE`. GET returns the setting, not the gliding value.

### 6.2 Bulk and presets

Wire V40 appends 16 bytes (6208 to 6224). Slot V47 appends the same fields.

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | enabled |
| 1 | u8 | reserved |
| 2 | u16 | output mask |
| 4 | f32 | bass |
| 8 | f32 | treble |
| 12 | f32 | tilt |

- Tone belongs to the preset, like the other sound settings. It stays there under the persistence redesign.
- Older presets load the defaults, which are flat.
- A load replaces a non-finite value with 0 and clamps the rest.
- Every change notifies hosts at its bulk offset.
- The longer bulk payload affects third-party clients, including the ESP32 front panel.

### 6.3 Control surfaces

Capability version 29 adds four nouns, usable from knobs, buttons, IR, macros, automations and display pages.

| Noun | Kind |
|---|---|
| 111 `TONE` | on, off |
| 112 `TONE_BASS` | dB |
| 113 `TONE_TREBLE` | dB |
| 114 `TONE_TILT` | dB |

### 6.4 Console

Not built. The plan is a Tone card with three knobs, a switch and the output picker. Double-clicking a knob returns it to 0. The response graph should draw tone from the formula in section 3.2, not from standard shelf formulas, and include `level` so that the curve hangs from 0 dB.

## 7. Testing

**Host, both platforms.** `tools/tone_test/run.sh` builds the firmware's `tone.c` and checks all of these. All pass.
- Response at 44.1, 48 and 96 kHz against the straight line, peak error under 0.08 dB at Tilt 6 and 0.16 dB at Tilt 12 with Bass and Treble at 0.
- Exact passthrough with all knobs at 0.
- Output independent of packet size once the glide has ended.
- Glide residual as in section 5.2.
- The gain from 20 Hz to 20 kHz never exceeds 0 dB, for 1,323 combinations of the knobs at all three rates.
- RP2040 number range, error against double precision, and DC.
- During a glide, a full-scale sine at any frequency stays within 0.1 dB of full scale.

**Hardware, RP2350.** Done on 2026-12-23 with the loopback image at 44.1 and 48 kHz (`tone_shape`, `tone_glide_click_free`, `paged_dyn`, `paged_cs_nouns`). All pass.
- Response, and glide residual as in section 5.2.
- Muting with a bass boost or a tilt is no louder than muting with tone flat, within 3 dB.
- 2,300 random changes of knobs, switch and mask at 48 and 96 kHz, with no reset, underrun or dropped sample.
- Tone saved in a preset returns on load, and four presets from the previous firmware load flat.
- Control-surface nouns 111 to 114 each change only their own setting.

**Not done.** RP2040 hardware. No listening test.

## 8. Not included

- Adjustable corner frequencies. The PEQ covers that need.
- Different tone settings per output.
- Sharing filters with loudness.
- Matching the average loudness as the knobs move.
