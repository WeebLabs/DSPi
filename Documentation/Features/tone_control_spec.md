# Tone Controls

*Last updated: 2026-12-23*
*Status: built in the firmware. Tested on RP2350 hardware (section 7), and on a host only for RP2040. Figures come from `tools/tone_test/run.sh`, which runs the firmware's own code, unless marked as hardware.*
*Platforms: RP2040 + RP2350*

## 1. Summary

Three knobs, **Bass**, **Treble** and **Tilt**, plus an on/off switch. They are a listener's control and are separate from the PEQ, which stays reserved for correcting speakers and rooms.

Tilt is bass down and treble up by the same amount, so all three knobs share two filters per output. Tilt is a nearly straight line from 20 Hz to 20 kHz. Bass and Treble are ordinary, steeper shelves (since 2026-12-23, see section 3).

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

Bass is a standard second-order shelf at 105 Hz and Treble one at 3.5 kHz, both with Q 0.707. This is the output at 48 kHz:

| | 20 Hz | 50 Hz | 100 Hz | 200 Hz | 500 Hz | 1 kHz | 2 kHz | 5 kHz | 10 kHz | 20 kHz |
|---|---|---|---|---|---|---|---|---|---|---|
| Bass +6 | 0 | -0.3 | -2.7 | -5.5 | -6.0 | -6.0 | -6.0 | -6.0 | -6.0 | -6.0 |
| Bass -6 | -6.0 | -5.7 | -3.3 | -0.5 | 0 | 0 | 0 | 0 | 0 | 0 |
| Treble +6 | -6.0 | -6.0 | -6.0 | -6.0 | -6.0 | -6.0 | -5.4 | -1.1 | -0.1 | 0 |

The first version gave Bass and Treble the gentle shape Tilt needs. Bass +6 then lifted 50 Hz by 4.4 dB and 200 Hz by 2.1 dB, against 5.7 and 0.5 dB now. The owner chose the steeper shelves on 2026-12-23.

## 3. Filter design

### 3.1 What each filter does

There is one filter for the bass end and one for the treble end. Each does its own knob's steep shelf and its half of Tilt's gentle one, in a single second-order section.

| Filter | Steep shelf | Gentle shelf |
|---|---|---|
| Bass | Bass knob | Tilt, sign reversed |
| Treble | Treble knob | Tilt |

The two curves would need two sections per end. `tone_curve()` finds the one section that comes closest. It is exact when either knob is at 0.

### 3.2 Shape

Tilt's shelf is made of two first-order steps. A step has a corner `f` and a weight `w`:

| Filter | Rate | f1 (Hz) | f2 (Hz) | w1 | w2 |
|---|---|---|---|---|---|
| Bass | all | 36.5 | 246.5 | 0.594 | 0.544 |
| Treble | 44.1 kHz | 1654 | 8969 | 0.560 | 0.434 |
| Treble | 48 kHz | 1627 | 8913 | 0.549 | 0.456 |
| Treble | 96 kHz | 1611 | 10038 | 0.540 | 0.549 |

The treble constants depend on the sample rate because the digital filter bends near half the sample rate. `tools/tone_fit/fit.py` reproduces them.

Each filter has the form `(S^2 + n1 S + n0) / (S^2 + d1 S + d0)`. `s` is the bilinear variable `(1 - z^-1) / (1 + z^-1)` and `w0 = tan(pi f0 / fs)`, with `f0` 105 Hz or 3.5 kHz. `S` is `s / w0` for bass and `w0 / s` for treble, which turns the low shelf into a high one.

For a knob `b` and a tilt `t`, both in dB at that end:

```
c1, c2 = tan(pi f / fs) / w0 of the two corners, inverted for treble
r1, r2 = 10^(t w1 / 40), 10^(t w2 / 40)
A      = 10^(b / 40)
u      = b^2 / (b^2 + t^2)        how much of the setting is the steep shelf, 0 when both are 0
w      = b t / (b^2 + t^2)        0 when either knob is 0
P(b,t) = w (m0 + u m1 + w m2 + ((m3 + u m5) b + (m4 + u m6) t) / 12)      with one set m for n0, d0
Q(b,t) = the same with the other set                                     and one for n1, d1

n0 = (c1 c2)^(1-u) * A * r1 r2                          * exp P(b,t)
d0 = (c1 c2)^(1-u) / (A * r1 r2)                        * exp P(-b,-t)
n1 = (sqrt(2) / (c1 + c2))^u * sqrt(A) * (c1 r1 + c2 r2)  * exp Q(b,t)
d1 = (sqrt(2) / (c1 + c2))^u / sqrt(A) * (c1/r1 + c2/r2)  * exp Q(-b,-t)
```

- With `t = 0` this is the standard shelf, and with `b = 0` it is the two steps. `P` and `Q` only act between them.
- Turning a setting around swaps `n` and `d`, so a cut is the exact mirror of a boost.
- `tools/tone_fit/blend.py` fits `m` (7 numbers for each of `P` and `Q`, per end) and prints the table in `tone.c`. The treble set serves all rates.

### 3.3 Accuracy

**Bass and Treble without Tilt** match the standard shelves within 0.002 dB, together or alone.

**With Tilt**, shape error against the shelves plus Tilt, peak to peak halved, 343 settings per row. The three rates differ by up to 0.4 dB in the last row and 0.1 dB in the others.

| Knobs within | Median | Worst |
|---|---|---|
| 3 dB | 0.2 dB | 0.6 dB |
| 6 dB | 0.4 dB | 1.2 dB |
| 12 dB | 0.7 dB | 2.4 dB |

The error stays within 0.6 dB as long as Tilt pulls each end the same way as its knob. The worst cases are knobs working against each other, such as Bass +12, Treble -12 and Tilt +12. The result is then a gentler curve than the ideal one. One section per end cannot do much better. Its best possible fit has a peak error of 1.8 dB per end, against 2.6 dB for this formula. Doing better takes a third filter.

**Tilt alone.** Largest error, then RMS error, against a perfectly straight line from 20 Hz to 20 kHz at Tilt 6 (12 dB end to end). Tilt 3 has half of it.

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

The knobs set the shape of the curve. The curve is then placed so that its loudest point is at 0 dB, and the rest is a cut. That point is not always at an end: with Bass and Treble both down it is in the middle. `tone_cut_db()` therefore evaluates the finished curve at 20 frequencies and fits a parabola over the highest three.

| Setting | 20 Hz | 630 Hz | 20 kHz |
|---|---|---|---|
| Tilt +6 | -12 dB | -6 dB | 0 dB |
| Tilt -12 | 0 dB | -12 dB | -24 dB |
| Bass +6 | 0 dB | -6 dB | -6 dB |
| Bass -6 | -6 dB | 0 dB | 0 dB |

- **No frequency from 20 Hz to 20 kHz ends up more than 0.04 dB louder than with tone off.** This was checked on both platforms, at all three rates, for 1,323 combinations of the knobs.
- **Below 20 Hz the curve keeps rising a little.** The most it reaches is +1.7 dB near DC.
- **The placement depends on the three knobs and nothing else.** Volume, output gains and loudness neither affect it nor are affected by it.
- **The sound gets quieter as a knob goes up.** The user turns the volume up to compensate. Only a system already at full volume loses level.
- **A limit of the method.** A signal built for the purpose, close to a square wave, can still rise above its original peak by about 3 dB at Tilt 12, and by 7 dB with Bass and Treble both at +12 dB (48 kHz). Music does not come close: limited pink noise stayed 3 dB below its original peak at Tilt 12 (measured with the first version, whose Tilt was the same). An enabled limiter catches such peaks.
- **There is no setting for it**, and enable off removes it along with the filters.

A rule that lowered the level only when the volume left too little room was considered and rejected by the owner on 2026-12-23. It tied tone to the output volume, and made the top of the volume range do nothing.

## 5. Implementation

### 5.1 Code and kernels

`tone.c` and `tone.h` hold the settings, filter design, glide and per-output state. The filters use `Filter`, the PEQ's own section type.

| | RP2350 | RP2040 |
|---|---|---|
| Settled | `dsp_cascade_block()`, the kernel the PEQ and crossover run in | `tone_biquad()`, the PEQ's biquad with a rounded multiply |
| Gliding | `tone_ramp()`, the same SVF step from `dsp_svf.h` with moving poles and output mix | `tone_biquad()` with moving coefficients |

- **RP2350 needed no refactor.** The PEQ kernel takes any array of `Filter` sections. Tone hands it a two-entry array per output, marked as SVF shelves, and the kernel runs the pair together in its unrolled shelf loop. Both filters are always SVF, at every rate. That is the choice the PEQ's hybrid rule makes for corners this low.
- **RP2040 cannot use the PEQ's assembly.** Its multiply truncates. With poles as low as tone's, that leaves a DC offset of up to -72 dBFS, against below -110 dBFS with rounding. Loudness has the same problem, so tone shares its rounded multiply, `loudness_mul_q28()`. There is no SVF on RP2040.
- The treble filter runs first. It takes off its own boost, and the bass filter takes the rest of the cut. No coefficient then passes 2.3 and no level between the two passes full scale. The cut is multiplied into the output weights (`svm0-2` on RP2350, `b0-2` on RP2040), so it costs nothing per sample. A filter with a share of the cut runs even when its knobs are at 0.
- On RP2350 the analog form maps to the SVF with `g = sqrt(p1*p2)` and `k = (p1 + p2)/g`, where `p` are the poles, `z` the zeros and `K` the gain at high frequencies. The mix is `m0 = K`, `m1 = K*(z1 + z2)/g - K*k`, `m2 = K*z1*z2/g^2 - K`. The code keeps the sums and products (`ToneCurve`), because the steep shelves have complex roots.
- What depends on the sample rate alone is kept between steps (`tone_rate()`, 132 B).
- The published set carries the coefficients and the mask. Core 0 reads its pointer once per packet and passes it to core 1 in `core1_eq_work`, as loudness does.
- An output that is masked off, disabled, muted to zero or RAW is skipped, and starts again from clear state. A filter with nothing to do is bypassed.

### 5.2 Changing a setting without clicks

- The three knobs glide to their targets at 0.07 dB per millisecond, with the start and end rounded off by a 12 ms time constant. A 6 dB change takes about 150 ms. Without the rounding, each start and stop ticked at about -70 dBFS on hardware. The first version used 0.1 dB and 8 ms. The steeper filters need the slower glide to stay as quiet, because their poles move too.
- `tone_service()` runs in the main loop and publishes a step for about every millisecond of audio played (`tone_frames`). It must not step by the clock: that drifts against the packets, so some get no step and the next a double one. With no audio it steps by the clock every 10 ms. A step is at most 0.5 dB, so a stalled main loop slows the glide instead of making it jump.
- Each output ramps from the coefficients it holds to the published ones over 1 ms, or over the packet when that is longer. Short packets share one ramp. Both platforms ramp every coefficient. Stepping the poles on RP2350 cost 6 dB of residual.
- An output that starts running always ramps in from flat.
- On RP2040 a filter that has reached 0 dB keeps running for 50 ms, because its bass poles still hold energy. Stopping at once left a -57 dBFS click. On RP2350 the mix ignores the state at 0 dB, so the filter stops at once.
- The subtractive level has its own rounded glide. Taken directly from the curve it has a corner where the loudest point changes ends, which ticked. It follows the straight lines rather than the rounded knobs, which keeps a gliding full-scale sine within 0.05 dB of full scale.
- Enable and disable glide to and from 0 dB, so they need no separate fade.
- A mask change glides to 0 dB, waits 60 ms for every output to settle, takes the new mask, then glides back.
- Preset loads, bulk writes and rate changes are already muted, so they set the final values at once.

Largest residual above 480 Hz, 60 Hz sine at -12 dBFS. Host figures, the worst of 16, 48 and 192-frame packets at 48 kHz, over eight starting points in the sine. The 192-frame packets set them, and shorter ones stay below -90 dBFS. The first version measured -81 dBFS for the random jumps on RP2350, and -85 to -91 dBFS for the others on hardware.

| | RP2350 | RP2040 |
|---|---|---|
| Tilt from 0 to +12 or -12, and across | -88 dBFS | -90 dBFS |
| Enable on, off, on | -93 dBFS | -94 dBFS |
| Mask off and on | -88 dBFS | -87 dBFS |
| Bass and Treble moved together, changing direction | -87 dBFS | -92 dBFS |
| 48 sets of random jumps of all three knobs | -82 dBFS | -85 dBFS |

A plain step per packet left -50 to -59 dBFS on RP2040.

### 5.3 RP2040 number range

Q28 holds values up to 8.0, and full scale is 2.0. The largest coefficient at any setting and rate is 2.26. The first version put the whole cut in the bass filter and ran it first, so its treble coefficients reached 6.9 and each end had to stop at +14 dB. That limit is gone.

Signals built to be the worst case, for each of ten extreme settings, matched double precision within -78 dBFS. This is a slow offset from rounding under a constant input, and the first version measures the same (-81 dBFS). Its earlier figure of -107 dBFS came from a test signal of exactly full scale, which has nothing to round. Full-scale sines from 20 to 60 Hz match within -100 dBFS. The DC left by rounding is -123 dBFS.

Tone runs before the volume, so PEQ boosts reach it at full size. Sines from 20 to 100 Hz pass unharmed up to +11 dBFS, the most that was tried, at the extreme knob settings and every rate.

`loudness_mul_q28()` had to be corrected for this. Its two cross products can pass 2^31 together when a coefficient is near 8.0, so they are now added at half scale. Before, the first version broke up on full-scale low sines with Bass +12, Treble +12 and Tilt +2 at 96 kHz. Loudness still relies on the correction.

### 5.4 Cost

| | RP2350 | RP2040 |
|---|---|---|
| CPU at 48 kHz, all outputs, both filters active | 3 % of each core, measured | Not measured. Estimated at 10 % of each core |
| CPU at 96 kHz | 6 % of each core, measured | Not measured. Estimated at 19 % of each core |
| CPU with the knobs at 0 | None measurable | Not measured |
| While a knob moves | Not measured | Not measured. Estimated at 0.2 ms per millisecond of glide on core 0 |
| Data RAM (`.bss`) | 1,604 B, of which 1,152 B is per-output state | 616 B, of which 304 B is per-output state |
| Code RAM (`.data`) | 1,352 B more. 8,676 B of the budget is left | 1,576 B more. **352 B of the 94,768 B budget is left** |
| Flash | About 4 KB | About 5 KB |

The first version's RAM was measured as the release build before and after. The steeper shelves added 132 B of `.bss` on both platforms, and 8 B of `.data` on RP2040 and 96 B on RP2350. The CPU readings are whole percents at 307.2 MHz with signal on all eight outputs, from the first version. The settled filters are the same kernels, so the figures carry over.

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

16 bytes at offset 5456 of wire V41, which is also the preset record.

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | enabled |
| 1 | u8 | mode: 0 Standard, and the Quad modes of `tone_quad_modes_spec.md` |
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

Built on 2026-12-23. Its response graph (`ToneResponse.swift`) repeats `tone_curves()` and `tone_cut_db()`, constants included. Change both together. The Quad tables are copied by a script, see `tone_quad_modes_spec.md` section 6.4.

## 7. Testing

**Host, both platforms.** `tools/tone_test/run.sh` builds the firmware's `tone.c` and checks all of these. All pass.
- Response at 44.1, 48 and 96 kHz against the straight line, peak error under 0.08 dB at Tilt 6 and 0.16 dB at Tilt 12 with Bass and Treble at 0.
- Bass and Treble against standard shelves, alone and with Tilt, as in section 3.3.
- Exact passthrough with all knobs at 0.
- Output independent of packet size once the glide has ended.
- Glide residual as in section 5.2.
- The gain from 20 Hz to 20 kHz never exceeds 0.05 dB, for 1,323 combinations of the knobs at all three rates.
- RP2040 number range, error against double precision, and DC.
- During a glide, a full-scale sine at any frequency stays within 0.1 dB of full scale.

**Hardware, RP2350, first version only.** Done on 2026-12-23 with the loopback image at 44.1 and 48 kHz (`tone_shape`, `tone_glide_click_free`, `paged_dyn`, `paged_cs_nouns`). All pass.
- Response, and glide residual as in section 5.2.
- Muting with a bass boost or a tilt is no louder than muting with tone flat, within 3 dB.
- 2,300 random changes of knobs, switch and mask at 48 and 96 kHz, with no reset, underrun or dropped sample.
- Tone saved in a preset returns on load, and four presets from the previous firmware load flat.
- Control-surface nouns 111 to 114 each change only their own setting.

**Hardware, RP2350, steeper shelves.** `tone_shape`, `tone_glide_click_free`, `paged_dyn` and `paged_cs_nouns` pass again on 2026-12-23, at 44.1 and 48 kHz.

**Not done.** RP2040 hardware. No listening test.

## 8. Not included

- Adjustable corner frequencies. The PEQ covers that need.
- Different tone settings per output.
- Sharing filters with loudness.
- Matching the average loudness as the knobs move.
- Quad 33 and Quad 34 curves, which are a mode of their own: `tone_quad_modes_spec.md`.
