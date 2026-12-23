# Tone Modes: Quad 33 and Quad 34

*Last updated: 2026-12-23*
*Status: built in the firmware and in DSPi Console. Tested on a host for both platforms (`tools/tone_test/run.sh`), and on RP2350 hardware together with Console. Not run on RP2040 hardware, and no listening test.*
*Platforms: RP2040 + RP2350. Extends `tone_control_spec.md`.*

## 1. Summary

A mode switch gives the tone block three sets of curves. **Standard** is what exists today. **Quad 33** and **Quad 34** follow the tone controls of two vintage preamplifiers.

Each mode uses the same two filters per output, so audio processing costs the same as now. The curves come from one small table per Quad mode. The mode is stored in a byte that is already spare, so no wire or preset format changes.

## 2. Controls

| Mode | Value | Bass | Treble | Tilt |
|---|---|---|---|---|
| Standard | 0 | -12 to +12 dB | -12 to +12 dB | -12 to +12 dB |
| Quad 33 | 1 | -12 to +12 dB, at 40 Hz | -12 to +12 dB, at 10 kHz | Not used |
| Quad 34 | 2 | Lift and Step, -9 to +9 | Not used | -3 to +3 dB |

- **All three settings are kept in every mode.** A mode ignores the one it does not use, and it comes back when the mode does.
- **A value beyond a mode's range acts as the end of the range.** The stored value is not changed.
- **The curves are subtractive in every mode**, as in `tone_control_spec.md` section 4.1. The originals boost.

### 2.1 Quad 33

The knob value is the level at the frequency where the maker specified the control. The real knobs reach about 16 dB of bass and 13 to 14 dB of treble. The last part of that travel is left out so that the settings keep one range.

Level in dB against the middle of the range, before the cut:

| | 20 Hz | 50 Hz | 100 Hz | 200 Hz | 500 Hz | 1 kHz | 2 kHz | 5 kHz | 10 kHz | 20 kHz |
|---|---|---|---|---|---|---|---|---|---|---|
| Bass +3 | 3.4 | 2.7 | 1.5 | 0.4 | -0.1 | -0.1 | -0.1 | 0 | 0 | 0 |
| Bass +6 | 6.7 | 5.5 | 3.3 | 1.1 | -0.2 | -0.3 | -0.2 | 0 | 0 | 0 |
| Bass +12 | 12.9 | 11.3 | 7.9 | 3.9 | 0.5 | -0.4 | -0.5 | -0.1 | 0 | 0 |
| Treble +3 | 0 | 0 | -0.1 | -0.1 | 0.1 | 0.6 | 1.6 | 2.7 | 3.0 | 3.1 |
| Treble +6 | 0 | -0.1 | -0.1 | -0.2 | 0.1 | 1.0 | 2.6 | 5.1 | 6.0 | 6.3 |
| Treble +12 | 0 | -0.1 | -0.2 | -0.3 | 0.1 | 1.1 | 3.4 | 8.4 | 12.0 | 14.0 |

A large setting reaches further into the midrange than a small one. That is the character of this control.

### 2.2 Quad 34

The original has a seven-position Bass switch. Its Lift positions are marked +3, +6 and +9 dB, and its Step positions are marked with frequencies.

| Bass setting | Original position | 20 Hz | 50 Hz | 100 Hz | 200 Hz | 500 Hz | 1 kHz |
|---|---|---|---|---|---|---|---|
| +9 | Lift +9 | 11.9 | 13.8 | 8.2 | 3.8 | 0.9 | 0.3 |
| +6 | Lift +6 | 12.8 | 9.5 | 4.4 | 1.6 | 0.3 | 0.1 |
| +3 | Lift +3 | 12.0 | 5.3 | 2.0 | 0.6 | 0.1 | 0 |
| -3 | Step 100 Hz | -5.3 | -4.5 | -2.9 | -1.3 | -0.3 | -0.1 |
| -6 | Step 170 Hz | -5.6 | -5.2 | -4.2 | -2.5 | -0.7 | -0.2 |
| -9 | Step 300 Hz | -5.7 | -5.6 | -5.2 | -4.0 | -1.7 | -0.6 |

- **The number is a position, not a level.** Lift +3 gives 12 dB at 20 Hz, as the original does.
- **Values in between are allowed** and blend from one position to the next. The original had none, so they are approximate, most of all halfway between Off and Lift +3.
- **Tilt** pivots at 850 Hz and levels off at both ends. Up is brighter, as in Standard. The original has 1 dB steps, and values between them are allowed.

| | 20 Hz | 50 Hz | 100 Hz | 200 Hz | 500 Hz | 1 kHz | 2 kHz | 5 kHz | 10 kHz | 20 kHz |
|---|---|---|---|---|---|---|---|---|---|---|
| Tilt +3 | -2.4 | -2.9 | -2.8 | -2.4 | -1.0 | 0.3 | 1.4 | 2.6 | 2.9 | 3.0 |

## 3. Where the curves come from

Both originals were modelled from their circuits.

| | Source of the circuit | Checked against | Agreement |
|---|---|---|---|
| Quad 34 tilt | Published schematic (Keith Snook) | Ken Rockwell's measured plot | Within 0.1 dB, at all three steps |
| Quad 34 Bass Step | Same | Same source | Within 0.4 dB, read off the plot |
| Quad 34 Bass Lift | Same | His published figures | Within 0.3 dB at 82.5 Hz, 0.2 to 0.7 dB high at the peak |
| Quad 34 Lift +9 with full bass tilt | Same | His figure of +16.97 dB at 42 Hz | +16.93 dB. This figure was not used to set the model |
| Quad 33 (1967) | A third party's trace of the circuit (`gwhthompson/quad33`) | The maker's range, as quoted online | Within 1 dB: +16.7/-16.7 at 40 Hz against +16/-16, and +13.6/-12.1 at 10 kHz against +14/-13 |

- The schematic does not give the values of the 34's Tilt and Bass controls. They were set so that the model matches the measurements. One value for the tilt control fits all three steps.
- **The Quad 33 is the less certain of the two.** No measured curves were found for it.
- The originals also roll off below about 10 Hz. The modes leave that out.

## 4. Filter design

### 4.1 Tables

Each Quad mode has a 7 by 7 table. One axis is Bass and the other is Treble (33) or Tilt (34).

| Mode | Bass points | Second axis points |
|---|---|---|
| Quad 33 | -12 to +12 in steps of 4 | -12 to +12 in steps of 4 |
| Quad 34 | -9 to +9 in steps of 3 | -3 to +3 in steps of 1 |

A table entry holds eight numbers, the natural logarithms of `n0, n1, d0, d1` for the bass filter and the same for the treble filter. The filter form, `S` and the two reference frequencies (105 Hz and 3.5 kHz) are those of `tone_control_spec.md` section 3.2.

```
interpolate the eight logs linearly in both directions
n0 = exp(...), n1 = exp(...), d0 = exp(...), d1 = exp(...)     for each filter
continue as the last part of tone_curve() does now
```

- `int16_t` with 11 fractional bits is precise enough. The two tables take 1,568 bytes of flash.
- **One table serves all three sample rates.** The reference frequencies carry the rate.
- In the middle entry `n` equals `d` in both filters, so the filters are exactly flat and are bypassed.
- Separate filters for each knob were tried first. The knobs affect each other in the real circuits, by up to 0.8 dB (33) and 1.0 dB (34) at the extremes, and the table includes that.

### 4.2 Accuracy

Largest shape error against the circuit models from 20 Hz to 20 kHz, in dB.

| | 44.1 kHz | 48 kHz | 96 kHz |
|---|---|---|---|
| Quad 33, 169 settings, median / worst | 0.11 / 0.37 | 0.10 / 0.35 | 0.12 / 0.45 |
| Quad 33, one knob in use, worst | 0.15 | 0.14 | 0.35 |
| Quad 34, its 49 real positions, median / worst | 0.20 / 0.44 | 0.20 / 0.44 | 0.20 / 0.44 |
| Quad 34, one knob in use, worst | 0.22 | 0.22 | 0.23 |

- The Quad 33's maker allowed 1 dB either way against the published curves.
- Between the 34's real positions the error against a circuit with in-between parts is up to 1.2 dB, halfway between Off and Lift +3.
- **The limit is the table, not the filters.** Fitted one setting at a time, two filters come within 0.05 dB (33) and 0.16 dB (34).

### 4.3 Fitting the table

`tools/tone_fit/quad.py` holds the circuit models, prints the table for `tone.c` in about 30 seconds, and with `refs` prints the test's reference curves.

- **Every pole stays in a limited range**: above 12 Hz in the bass filter, 60 Hz to 10 kHz in the treble one. Without the limits the fit is as close, but neighbouring entries differ so much that a glide clicks or becomes unstable, RP2040 rounds badly, and the gain below 20 Hz can rise 14 dB above the peak.
- **Below 20 Hz the curve only has to stay under its peak.** Following the circuit there costs accuracy where it can be heard.

### 4.4 Level

`tone_cut_db()` differs from the first version in two ways.

- **The Quad modes search from 10 Hz with 22 points.** Lift +3 peaks at 20 Hz. Standard still starts at 20 Hz.
- **Every mode refines once.** After the highest point is found, it looks halfway to each neighbour and then fits the parabola.

From 20 Hz to 20 kHz no frequency ends up more than 0.05 dB louder than with tone off. Below 20 Hz it can be 0.7 dB louder.

The cut is large at the extremes: about 14 dB in Quad 33 mode and 16 dB in Quad 34 mode. Lift +3 alone takes about 12 dB. **This is the main cost to the listener**, because it needs that much more volume.

### 4.5 RP2040 number range

The test's worst-case signals reach 4.7 of the 8.0 that Q28 holds. Rounding adds no DC above -100 dBFS. Its error lies below hearing, at the poles near 12 Hz, and stays under -86 dBFS with full-scale tones from 20 to 60 Hz.

## 5. Changing settings

- **Knobs** glide as they do now, and the table is read with the gliding values.
- **The glide is slower**, because a Quad knob moves its curve by up to several dB per dB: 0.04 dB per ms in Quad 33 mode and 0.01 in Quad 34 mode, against 0.07 in Standard. One Bass position in Quad 34 mode takes about 0.3 s. A 60 Hz tone at -12 dBFS leaves less than -90 dBFS above 480 Hz through random moves, and less than -85 dBFS through mode changes.
- **A mode change** works like a mask change: glide to flat, wait 60 ms, switch, glide to the new curve.
- **Preset loads, bulk writes and rate changes** are muted and set the final values at once.

## 6. Host interface and storage

### 6.1 Command

| Page, Cmd | Name | Size | Notes |
|---|---|---|---|
| DYN 0x45 | `TONE_MODE` | 1 | GET and SET. 0 Standard, 1 Quad 33, 2 Quad 34. Another value is refused with `VC_ERR_VALUE` |

The DYN page is revision 4, which is how a host knows that the modes exist.

### 6.2 Bulk and presets

The mode takes the reserved byte at offset 1 of the 16-byte tone section.

- Firmware so far writes 0 there, so existing presets load as Standard.
- The size and layout stay the same, so third-party clients are not affected.
- An unknown value loads as Standard.
- A change notifies hosts at that byte.
- Older firmware ignores the byte. A preset that uses a Quad mode plays there with the Standard curves.

### 6.3 Control surfaces

One new noun, 115 `TONE_MODE`, a list of three. The capability version is 30. The existing nouns keep their ranges. A knob turned past the end of a mode's range has no further effect.

### 6.4 Console

Built on 2026-12-23, and checked on screen against an RP2350 the same day.

- A mode picker sits at the top of the parameters. It is hidden when the device does not implement `TONE_MODE`.
- Only the controls the mode uses are shown.
- In Quad 34 mode, Bass is a row of seven buttons: Step 300, 170 and 100 Hz, Off, Lift +3, +6 and +9. A value between two of them, set by a knob on the device, is named as such and selects no button.
- The graph uses the firmware's tables. `Tools/ToneTables/gen-tone-tables.swift` in the Console repository copies them from `tone.c`. **Run it again after any change to `tone_quad`.**

## 7. Cost

| | |
|---|---|
| Audio processing with settled knobs | Unchanged: the same two filters |
| Flash | 1,568 bytes of tables, and under 1 KB of code |
| RAM | 8 bytes of `.bss` |
| CPU while a knob moves | RP2350, core 0 / core 1: about 9 / 4.5 % at 48 kHz and 13.5 / 7 % at 96 kHz, the same in every mode (off: 7 / 3 and 11 / 4) |

## 8. Testing

**Host, both platforms**, in `tools/tone_test`. All pass:
- Response of each mode against stored values from the circuit models, at 44.1, 48 and 96 kHz.
- Exact passthrough at 0 in every mode.
- Highest gain at any frequency, over a grid of settings.
- Glide residual below -80 dBFS, with moves that cross table points and with mode changes.
- During a glide, a full-scale sine goes at most 0.2 dB over full scale. Only 20 Hz in Quad 34 mode comes near that.
- Direction of every knob in every mode, checked apart from the circuit curves.
- RP2040 rounding noise, DC and number range.
- A mode change keeps all three settings, and an unknown mode in a preset loads as Standard.

**Hardware, RP2350**, on 2026-12-23 with the loopback image. All pass:
- `tone_shape` at 44.1 and 48 kHz: six Quad settings within 0.02 dB of the design.
- `tone_glide_click_free` at both rates: at worst -85 dBFS left above the tone, about -93 dBFS through mode changes.
- `paged_dyn` and `paged_cs_nouns`, which cover the mode.
- A preset keeps the mode, and older presets load as Standard.
- Console: all three modes, and changes in both directions between it and the device.

## 9. Still to do

1. RP2040 hardware, above all CPU while a knob moves.
2. Listening.

## 10. Open decisions

- **Names.** Quad is a current brand. Naming the modes after it in the app may need care, and a neutral name such as "Classic 33" avoids the question.
- **Level.** The cut of about 12 dB for Lift +3 follows the subtractive rule. The alternative is to let the bass rise and risk clipping, which the owner rejected for Standard.

## 11. Not included

- The Quads' high filters and volume controls.
- Their noise, distortion and channel differences.
- The current Quad 33, a different design with Bass and Tilt.

## Sources

- Quad 34 schematic: https://keith-snook.info/schematic/QUAD-34-Schematic.pdf
- Quad 34 measurements: https://kenrockwell.com/audio/quad/34-preamplifier.htm
- Quad 33 circuit trace: https://github.com/gwhthompson/quad33 (`simulation/original/TONE.cir`)
