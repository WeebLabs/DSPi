# Main Output Switch and Count: Specification

*Last updated: 2026-12-24*

Status: the firmware side is implemented (work order steps 1 to 6). Both platforms build and the host tests pass. The hardware pass in section 8 was run on RP2350 on 2026-12-24, with the results at the end of that section. RP2040 has not been run. DSPi Console supports the feature, and its page, backup and restore were tested against the same RP2350 board.

## 1. Summary

Every output slot used to run all the time and hold its GPIOs. This gives the main outputs the same shape as the S/PDIF and I2S input blocks, with a switch and a count.

- **Count, both platforms.** Slots 1 to N run. The rest are stopped and hold no pins.
- **Switch, RP2350 only.** Off frees every main output pin. Slots 2 to 4 stop. Slot 1 keeps running inside the chip with no pin.

Slot 1 never stops, because the firmware uses it as its timing reference. USB feedback, input prefill, Bluetooth, AirPlay, VBAN and the ADAT output all follow it. The reference therefore never moves.

This document numbers slots from 1, as the user sees them. Slot 1 is index 0 in the source.

## 2. What the user sees

| | RP2040 | RP2350 |
|---|---|---|
| Switch | None, always on | On or off, default on |
| Count | 1 to 2, default 2 | 1 to 4, default 4 |

The defaults run every slot, so nothing changes for existing users.

**Slots that are not in use**

- They drive nothing, and their pins are free for other uses.
- They remember their type, pins and PWM level, and come back as they were.
- Those settings can be edited meanwhile. Nothing restarts.

**Changing the switch or count**

- All outputs fade, restart together and fade back, as they do for a change of type.
- Turning off and lowering the count are never refused.
- Turning on and raising the count are all or nothing. If any slot that would start cannot run, the change is refused. Section 5 lists the reasons.
- The count can be changed while the switch is off. Pins are then judged when the switch turns on.

**ADAT output (RP2350)**

- It has its own switch, and neither switch restricts the other. Both can be off, which leaves the device with no output.
- It carries all eight channels whatever the main outputs do.
- It can take a main output's pin. The user turns the main outputs off, sets the ADAT pin and enables ADAT.
- It pauses above 48 kHz, so with the main outputs off the device is silent at 88.2 and 96 kHz.

**PWM on factory pins** works once the slot that owns the neighbouring pin is stopped. A count of 1 allows it for slot 1. On RP2350, two PWM slots need slot 2 moved to GPIO 8 and 9, which a count of 2 leaves free.

**Limits**

- A slot in the middle cannot be stopped on its own. Using slots 1 and 3 needs a count of 3.
- RP2040 always has at least one GPIO in use as an output. It has no other output, so a switch there would only silence the device.

The switch and count are about the connectors, not the signal. The matrix, output processing and meters keep serving every output channel. The output enable in the matrix is still how a user stops processing a channel.

## 3. Alternatives considered

| Option | Verdict |
|---|---|
| Switch and count, slot 1 never stops | **Chosen.** It matches the inputs, stops unused slots and keeps each slot's settings. |
| An Off type for each slot | Rejected. The slot forgets which type it had. |
| Stopping slot 1 as well | Rejected. The timing reference would have to move, and would vanish with everything off. |
| Refusing to turn off the last output | Rejected. Moving ADAT onto a main output's pin would need a detour through a spare pin. |

## 4. Firmware design

### 4.1 Chosen type and running type

A slot's type had one meaning. It now needs two, because a slot stored as I2S may be stopped, or may be slot 1 running with no pin.

| State | Meaning | Used by |
|---|---|---|
| `output_setup` (new) | What the user set: a type per slot, the count and the switch | Protocol, storage, pin claims, default channel names |
| `output_types[]` (existing) | What the slot runs now | Audio path, clocks, feedback, latency, servo |

The running type follows from the chosen type, the count and the switch.

| Slot | Running type |
|---|---|
| Slot 1, switch on | Its chosen type |
| Slot 1, switch off | S/PDIF with no pin |
| Slots 2 to 4, in the count, switch on | Their chosen type |
| Slots 2 to 4 otherwise | `OUTPUT_TYPE_NONE` |

`OUTPUT_TYPE_NONE` is internal. It is never stored and never appears in `OUTPUT.TYPE`.

This keeps the running code correct without editing each place. A stopped I2S slot no longer matches a test for I2S, so MCK, the clock master choice and the I2S input role ignore it. The clock servo finds slot 1 running as S/PDIF while the switch is off, and keeps correcting.

### 4.2 S/PDIF with no pin

The S/PDIF library accepts `AUDIO_SPDIF_PIN_NONE` as its pin.

- The state machine's output moves to PIO pin 31. It must not stay on the old GPIO. Another PIO0 output may take that GPIO, and two state machines would then drive one output.
- Pin 31 has no pad on the RP2040 or RP2350A, the only parts that ship. A build for a part with a real GPIO 31 must refuse it as an output pin.
- No GPIO function is called for a slot with no pin. `spdif_release_pin()` would otherwise read a register that does not exist.
- Ring writes, skips and the silence pump advance every counter as they do with a pin, but skip the encoding. On RP2350 the ring write was last measured at about 1,065 cycles per slot per 1 ms packet, or roughly 0.35 % of a core.
- A ring reset restamps the whole ring, so no stale data plays when the pin returns.

### 4.3 Switching

The switch, count and type changes are queued together and applied by the main loop in one transition. `process_type_switches()` compares the running types and pins it wants with the ones it has.

- A slot that stops is torn down and not set up again. A PWM slot ramps its duty down first, as it does today when it changes type.
- A slot that starts is set up from its stored settings, then joins the synchronized restart.
- Slot 1 going from S/PDIF to no pin keeps its type, so the pin alone must count as a change, in both directions.

Every running slot restarts together at frame 0, by the existing path. The alignment rule is unchanged.

A stopped slot releases its state machine and DMA channel. Both are reserved for that slot by number, so they are not offered to anything else.

### 4.4 Places that changed

| Place | Change |
|---|---|
| `vc_page_output.c` type and pin SETs | Read and write the chosen type. A slot not in use stores the value and restarts nothing |
| `vc_pins.c` capture, install and queued view | Carry the chosen types, count and switch |
| `vc_pins.c` `cfg_in_use()`, `cfg_clocks_run()`, `outputs_clock_pair()`, `i2s_units()` | Count only slots in use, or stopped slots keep their pins and the I2S clock pins |
| `pwm_slot_check.c` | Ignore the pins of slots not in use |
| `main.c` `live_slot_data_pin()`, `process_pin_changes()` | Slot 1 with no pin must not look moved, or be connected again by a pin SET |
| `main.c` `process_pin_changes()` PWM retry | It retries a failed PWM slot, and must not start a stopped one |
| `main.c` `apply_restored_outputs()`, `StateSwap` | Restore the chosen settings, then derive the running types |
| `main.c` PWM fallback to S/PDIF | Changes both types, and still notifies the host |
| `wiring_record.c` `output_pwm_levels_restore()` | Compares the old and the new running types |
| `wiring_record.c` `wiring_changes_queued()` | Includes the queued switch and count |
| `wiring_record.c` `wiring_chosen()` | Tracks the two settings in the new byte separately, as it does for `input_blocks` |
| `usb_audio.c` default channel names | Use the chosen type |

The ring writers, fill readers, restart lists and clock diagnostics already skipped a slot that is not set up, because a slot could be missing during a switch or after a failed PWM start.

`SYS.BUFFER_STATS` and the clock diagnostics keep one row per physical slot. A stopped slot reads as not playing, with a fill of 0. Slot 1 reads as playing while the switch is off, which is true inside the chip.

### 4.5 Boot

Boot used to start every slot as S/PDIF on its factory pin, then apply the stored wiring. A freed or moved pin was driven for a moment at every power-up, against whatever the user had since connected to it.

On both platforms, boot now starts slot 1 with no pin and leaves the rest stopped. The stored wiring then connects only the pins it uses.

A startup preset with its own wiring is an exception. The device's wiring always comes up first and the preset's follows from the main loop, so a pin only the device's wiring uses is still driven briefly.

## 5. Protocol

Two commands join page `OUTPUT` (0x04), whose revision goes from 1 to 2. Each takes and returns one byte.

| ID | Name | Platforms | Value |
|---|---|---|---|
| 0x16 | `SLOT_COUNT` | Both | 1 to the platform's slots |
| 0x17 | `ENABLE` | RP2350 | 0 or 1 |

RP2040 does not list `ENABLE`, as it does not list the ADAT output commands. A host shows the switch only if the command exists.

| SET refusal | Result |
|---|---|
| Value out of range | `VC_ERR_VALUE` |
| A slot it would start needs a GPIO, clock pair or PWM slice another function holds | `VC_ERR_PIN_IN_USE` |
| A PWM slot it would start has pins that are not one PWM pair | `VC_ERR_PIN_INVALID` |
| A PWM slot it would start cannot run at the selected latency option or sample rate | `VC_ERR_STATE` |

- A refused SET changes nothing.
- The GETs report the live state, as `OUTPUT.TYPE` does for a running slot. Freed pins are available once the GET shows the change, not when the SET returns. A host moving ADAT onto a freed pin must wait for that.
- An accepted SET sends `PARAM_CHANGED` at the bulk offset of the shared byte.
- `OUTPUT.TYPE` always reports the chosen type, never what slot 1 runs internally.
- `OUTPUT.TYPE`, `OUTPUT.PIN`, `OUTPUT.PIN_R` and `OUTPUT.PWM_LEVEL` accept a slot not in use. Pins are checked for validity only, as for a switched-off input.
- `OUTPUT.PIN_AVAIL` and `OUTPUT.PWM_PIN_AVAIL` already report whether a stored pin could be claimed now. A host can use them to explain a refusal.

## 6. Storage

- `WiringRecord` gains `output_block` as its last byte, and grows from 43 to 44 bytes. Bits 2:0 hold the count and bit 7 means switched off. The other bits are 0.
- In the bulk layout it takes the reserved byte that follows the record, so no offset or size changes. `WIRE_FORMAT_VERSION` still goes from 41 to 42. A host built for 41 would send 0 there without meaning to.
- `wiring_check()` turns a count of 0, or one above the platform's slots, into all slots. On RP2040 it clears bit 7.
- A device record saved by older firmware lacks the byte, and the defaults supply all slots, switched on.
- A preset that carries its own wiring carries the switch and count. One saved before this change takes the device's values.
- A restore applies what was saved. It never turns the outputs on because nothing else is enabled.
- A restore that finds a running slot's pin taken still moves that slot to its fallback pin, as today. Stopping the slot instead would silently mute an output.
- Older firmware ignores the byte and runs every slot. After a downgrade the freed pins are driven again, so the release notes must say so.

## 7. Hosts

- **DSPi Console:** a switch and count in the style of the S/PDIF input block, wire format 42, and both settings in exported files that carry wiring. Hide the switch when the command is missing. Say clearly when the main outputs are off, when no output is enabled, and when ADAT is the only output and the rate is above 48 kHz. When turning on is refused, name the pin and what holds it.
- **DSPi Link:** add both commands to its policy source and regenerate the table. Until then they are admin-only there, which is the class they should have anyway.
- **ESP32 front panel:** third party, with strict checks. Tell its author about the wire format and the new commands before release.

## 8. Verification

Host tests:

- An S/PDIF ring with no pin and one with a pin, given the same random writes, skips, pumps and resets, keep identical counters.
- Pin claims for the switch and count, turning on and off, with the pins free and with one taken.
- ADAT on a main output's pin while the switch is off, and the refusal to turn back on.
- PWM beside a stopped neighbour.
- Records of 43 bytes, a count of 0 and a count above the platform's slots all load as all slots, switched on.
- The switch and count survive a save and load, in the device record and in a preset's own wiring.

Device tests:

- Every refusal in section 5, and that a refused SET changes nothing.
- Settings of a slot not in use can be edited and take effect when it starts.
- RP2040 answers `ENABLE` as an unknown command.

Hardware, on both platforms unless noted, with the wirecap rig on the real pins:

1. Step the count through its range with audio playing. Running slots stay sample-aligned after every step, with no pop.
2. Turn the switch off and on with audio playing (RP2350). The slots return to exactly their earlier offsets.
3. Repeat both with S/PDIF, I2S and PWM slots mixed, including slot 1 as each type.
4. Freed GPIOs are high-impedance and work for another function.
5. Power-up drives no GPIO that the device's stored wiring does not use.
6. I2S input runs with every I2S output stopped, in master and slave clock modes. In slave mode, run an hour with the switch off and no dropped blocks.
7. S/PDIF, Bluetooth and USB inputs play into ADAT with the switch off (RP2350).
8. ADAT keeps its usual offset to slot 1 at every count, and after the switch turns back on (RP2350).
9. ADAT runs on GPIO 6 with the switch off (RP2350).
10. PWM on factory pins at a count of 1.
11. CPU load at each count and with the switch off.
12. With the DAC hardware mute on and a long hold, the mute pin releases after a count lowered and raised again at once, and after a pin change followed at once by a count that stops that slot. The same for an input and a clock mode switched and switched back.

Results on RP2350, 2026-12-24:

- Items 1 to 5 and 8 to 12 pass. Offsets return the same at 44.1, 48 and 96 kHz. The audio reaching slot 1 is at zero at every stop and restart.
- Item 4 found that `release_slot_gpio()` never released a PIO pin. Fixed the same day, and items 1 to 5 were run with the fix.
- Item 6 passes, with a shorter slave run than planned. The clock held lock for 21 minutes, and the drop counters did not move over the last 9.
- Item 7 passes for USB. S/PDIF and Bluetooth had no source and are not tested.
- Item 8: the ADAT offset to slot 1 varies by about one frame between restarts, because ADAT starts within a frame of slot 1. Plain ADAT restarts show the same spread.
- Item 11, core 0 with stereo USB audio: S/PDIF 5 % at counts 4 and 3, 4 % at 2 and 1, 3 % switched off. I2S 4 % throughout.
- Item 12 was extended the same day to ADAT clock mode, I2S receive pin and decode latency changes, with a control. See `dac_hardware_mute_spec.md` section 9.
- DSPi Console, driven through the controls of its Outputs page: every count, the switch, Undo, setting up a stopped slot, and both refusals (ADAT on the pin of a slot that would start). The page also follows a change reported as coming from another client, with a bench image that labels it so.
- The count and switch come back from a full Console backup, in the device's wiring and in two presets with wiring of their own.
- Open: one output restart cut the audio at full level, 0.75 s after an ordinary type change. It did not repeat in 100 one-second windows, and the cause is unknown.

## 9. Work order

1. Split the chosen and running types, with every slot on. Behaviour must not change.
2. S/PDIF with no pin, and its counter test.
3. Switching, pin claims, storage and wire format.
4. Both commands and their device tests.
5. Boot with slot 1 on no pin.
6. `commands.md`, `dspi_commands.json` and `current_architecture.md`.
7. Hardware pass.
8. Console and Link, then notice to the ESP32 author.
