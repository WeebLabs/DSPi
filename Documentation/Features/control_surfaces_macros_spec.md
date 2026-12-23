# Control Surfaces: Channel Selection and Macros

*Spec version 3; caps v27, directory V30. Companion to `control_surfaces_spec.md`,
which remains authoritative for everything a single-channel binding does. A macro
can also fire by itself, see `automations_spec.md` (caps v28).*

*Last updated: 2026-12-23 (every edit saves itself). Previously 2026-12-22 (pointer to automations). Previously 2026-12-21 (target groups removed: every record holds its own
channels; new command numbers for the reshaped records)*

One physical control, IR command or macro step can act on several channels at
once: mute a pair of speakers, trim gain or delay on a stereo pair, or light an
LED when any (or every) channel satisfies a condition. The channels are part of
the record itself. Macros let a button-shaped event fire a short, optionally
delayed sequence of parameter changes, such as selecting an input and loading a
preset, or running a timed mute sequence.

Both features ride the existing engine unchanged in kind: every resulting
parameter change still dispatches the same vendor command a host would send,
through `vc_set()` with `CTRL_SOURCE_GPIO`. Nothing here adds a new path to the
audio pipeline, so preset loads, input switches and output-config changes
triggered from a macro inherit the existing deferred, pipeline-safe apply
machinery. Output slot alignment is untouched by construction.

## 1. Concepts

### 1.1 Channel selection (`targets`)

Bindings, IR commands, macro steps and display pages each carry a `uint16_t
targets`, a bit mask in the noun's own target space. `CS.NOUN_DESC` gives the
space: `target_kind` says what a bit means and `target_count` how many bits are
valid.

| Noun `target_kind` | Bit 0 is | Bits accepted |
|---|---|---|
| `CS_TARGET_NONE` | nothing | none, `targets` must be 0 |
| `CS_TARGET_INPUT_CH` | In 1 | one or more |
| `CS_TARGET_OUTPUT_CH` | Out 1 | one or more |
| `CS_TARGET_DSP_CH` | In 1, outputs follow the inputs | one or more |
| `CS_TARGET_DSP_BAND` | In 1, outputs follow the inputs | one or more, all on band `index` |
| `CS_TARGET_AUX` | control slot 0 | exactly one, a live aux output, never the binding's own slot |

Every selected channel must be valid for the noun and band. One bad bit refuses
the whole record with `CS_STATUS_INVALID_TARGET` (`CS_STATUS_INVALID_AUX` for a
slot that holds no suitable aux output), and nothing is skipped. An
input channel has no crossover bands, so a crossover band accepts outputs only.
One function, `cs_noun_validate_targets()`, applies these rules to all four
record types.

A targeted record with no channels is refused by a SET. One can exist only
after the V30 settings conversion (section 5). It stays stored and idle, and
reports `CS_STATUS_INVALID_TARGET` in its slot, IR command or macro status. A
display page has no status of its own, so its zero `targets` marks it, and it
draws `--` for the value.

One bit set is a single channel and behaves as single-channel bindings always
have. Two or more bits use the multi-channel engine described below. RP2350
uses all 16 bits for DSP channel nouns (8 inputs and 8 outputs), so a 17th
channel would need another record format.

### 1.2 Several channels under a continuous control

Two laws govern how the channels relate:

- **Offset-preserving (default).** Relative ops (encoder `STEP`, button
  `INC`/`DEC`) step every channel from its own value, so a balance trim
  between channels survives. Absolute ops from a pot (`ADJUST`) move the
  *mean* to the pot position while maintaining each channel's offset
  from the mean, captured at the start of the gesture.
- **Matched (`CS_FLAG_MATCH_ABS`, 0x40).** `ADJUST` drives every channel to
  the same value. It is valid only on `ADJUST` of a continuous noun with two
  or more channels, because that is the only action where the two laws differ.
  `SET` and `MOMENTARY` always match, and `STEP`/`INC`/`DEC` are always
  relative.

Clamping is per channel against the noun's range: spinning far enough
compresses the channels against the rail and the offset is progressively
lost, exactly like ganged faders on a console. Within one gesture session
(see 4.2) winding back restores the offsets; a new session captures whatever
the values then are.

Bool and enum nouns use the **anchor rule**: the lowest selected channel is
read as the anchor, the action is computed against it (`TOGGLE` inverts the
anchor, `INC`/`DEC`/`STEP` step it), and every channel is driven to the
anchor's new value. A half-muted selection therefore becomes coherent on the
first press.

### 1.3 Indicators on several channels

`IND_EQUALS` / `IND_ABOVE` evaluate the condition per channel and combine with
OR by default (lit when *any* channel matches). `CS_FLAG_REQUIRE_ALL` (0x80)
selects AND (*all* channels) and needs two or more channels. TON/TOF
`on_delay`/`off_delay` filtering applies to the combined condition.
`IND_LEVEL` (PWM brightness) follows the **maximum** channel value, and
REQUIRE_ALL is invalid there.

### 1.4 Macros

A macro is `{name, step_count, steps[8]}` in one of 8 device-global slots. A
step is a stripped binding: `{noun, action, flags, index, targets, value,
step, pre_delay}` with the action subset `SET` / `TOGGLE` / `INC` / `DEC` /
`TRIGGER`, the flag `WRAP`, and a `pre_delay` in 10 ms
units (0..65535 = up to ~10.9 min) that elapses *before* the step executes.
Steps may select several channels; steps may not fire macros (noun
`CS_NOUN_MACRO` is rejected in a step; no nesting).

Macros are fired through the noun `CS_NOUN_MACRO` (52): an enum of
`max_macros` positions accepting `SET` (fire macro `value`) and `IND_EQUALS`
(LED lit while macro `value` is running). Any button gesture or IR command can
therefore fire a macro. `CS.MACRO_FIRE` gives hosts and external MCUs the same
trigger. The live read of the noun is the running macro's index, or 255
when idle (matches no `IND_EQUALS` comparand).

**Sequencer semantics.** One macro runs at a time. Firing a macro while one
is running cancels the running one at its current step boundary (remaining
steps are dropped, the in-flight step is not rolled back) and starts the new
one; firing the *same* macro restarts it. An empty macro (`step_count` 0) is
a no-op. Steps execute in order on the 1 kHz CS tick; each step's dispatch
honours the BUSY-retry machinery, so a step landing during a flash write
waits rather than being lost. Steps are re-validated at fire time. A step that
does not validate, for example one left without channels by the settings
conversion, is skipped, not fatal.

## 2. Wire reference

All multi-byte fields little-endian, as everywhere in the vendor protocol.
`CsBinding` is in `control_surfaces_spec.md` and `CsDisplayPage` in
`control_surfaces_display_spec.md`.

### 2.1 `IrCommand` (16 bytes)

| Offset | Size | Field | Notes |
|--------|------|-------|-------|
| 0 | 1 | `noun` | as `CsBinding.noun` |
| 1 | 1 | `action` | button subset |
| 2 | 1 | `flags` | `CS_FLAG_WRAP` \| `CS_FLAG_REPEAT` |
| 3 | 1 | `index` | band for `DSP_BAND` nouns, else 0 |
| 4 | 2 | `targets` | channel mask, section 1.1 |
| 6 | 2 | `value` | as `CsBinding.value` |
| 8 | 2 | `step` | as `CsBinding.step` |
| 10 | 1 | `protocol` | `CS_IR_PROTO_*`, 0 = empty |
| 11 | 1 | `reserved` | write 0 |
| 12 | 4 | `code` | learned code |

### 2.2 `CsMacroStep` (12 bytes)

| Offset | Size | Field | Notes |
|--------|------|-------|-------|
| 0 | 1 | `noun` | any noun accepting the step's action; not `CS_NOUN_MACRO` |
| 1 | 1 | `action` | `SET`/`TOGGLE`/`INC`/`DEC`/`TRIGGER` only |
| 2 | 1 | `flags` | `CS_FLAG_WRAP` |
| 3 | 1 | `index` | band for `DSP_BAND` nouns, else 0 |
| 4 | 2 | `targets` | channel mask, section 1.1 |
| 6 | 2 | `value` | as `CsBinding.value` |
| 8 | 2 | `step` | as `CsBinding.step` (INC/DEC size; 0 = default) |
| 10 | 2 | `pre_delay` | 10 ms units before this step runs |

An all-zero record is an empty step (skipped).

### 2.3 `CsMacro` (132 bytes) and `CsMacroConfig` (1060 bytes, flash)

`CsMacro` = `{char name[32]; uint8 step_count; uint8 reserved[3];
CsMacroStep steps[8]}`. Execution uses `steps[0..step_count-1]`.
`CsMacroConfig` = `{uint8 version (=2); uint8 reserved[3]; CsMacro
macros[8]}`. All-zero = no macros.

### 2.4 `CsMacroHeaderWire` (36 bytes)

`{char name[32]; uint8 step_count; uint8 reserved[3]}`; the SET payload for
a macro's name and length (steps are SET individually; the 64-byte vendor
control buffer cannot carry a whole 132-byte macro).

### 2.5 `CsExtStatusPacket` (12 bytes)

| Offset | Size | Field |
|--------|------|-------|
| 0 | 1 | `max_macros` (8) |
| 1 | 1 | `max_macro_steps` (8) |
| 2 | 1 | `macro_running` (index, 0xFF = idle) |
| 3 | 1 | `macro_step` (current step index while running) |
| 4 | 8 | `macro_status[8]` (worst step validity, `CS_STATUS_*`/0) |

### 2.6 Caps

The three bytes after the `CS.CAPS` type table are `max_ir_commands`,
`max_macros` and `max_macro_steps`. The reply is 51 bytes with 11 types.

## 3. Commands (`CS` page 0x0A)

All follow the existing CS conventions: SETs are deferred single-deep
handoffs applied on the main loop with results in `cs_last_status` /
`cs_last_slot`. Every change takes effect at once and saves itself
(see "Saving device settings" in `../commands.md`). The dirty
flag of `CS.STATUS` is 1 while a change waits to be saved. `cs_last_slot` is `0x60 | macro`
for macro header and step SETs and `0x80 | sub` for IR commands.

| Command | Page | Cmd | Dir | Address (`wValue`) | Size | Notes |
|---|---|---|---|---|---|---|
| `CS.IR_CMD` | 0x0A | 0x34 | GET, SET | sub-slot 0-15 | GET 16, SET 16 | `IrCommand`. All-zero clears |
| `CS.MACRO` | 0x0A | 0x53 | GET | macro 0-7 | GET 132 | Live `CsMacro`, header and every step |
| `CS.MACRO_HEADER` | 0x0A | 0x51 | GET, SET | macro 0-7 | GET 36, SET 36 | `CsMacroHeaderWire`. The GET returns exactly what the SET accepts |
| `CS.MACRO_STEP` | 0x0A | 0x54 | GET, SET | `(step << 8) \| macro` | GET 12, SET 12 | `CsMacroStep`. All-zero clears |
| `CS.MACRO_FIRE` | 0x0A | 0x58 | SET (zero-length) | macro 0-7 | SET 0 | Runs the macro. An empty macro is a successful no-op |
| `CS.MACRO_CANCEL` | 0x0A | 0x59 | SET (zero-length) | none (0) | SET 0 | Stops the running macro |
| `CS.EXT_STATUS` | 0x0A | 0x13 | GET | none (0) | GET 12 | `CsExtStatusPacket` |

`CS.BINDING` (0x23), `CS.IR_CMD`, `CS.MACRO`, `CS.MACRO_STEP` and
`CS.DISPLAY_PAGE` (0x74) carry the channel mask, so each has a command number
that no layout without it ever used. A host written for the earlier records
gets the ordinary unknown-command answer instead of having its payload misread.

A bad index or a wrong length STALLs with `VC_ERR_ADDRESS` or
`VC_ERR_LENGTH` and does not touch the status packet. A SET while one of the
same kind is still pending STALLs with `VC_ERR_BUSY` and posts BUSY. During
a revert, `CS.MACRO_FIRE` STALLs with `VC_ERR_BUSY` and leaves the status
packet alone. A SET that passes these checks is ACKed and its main-loop
result arrives in the status packet. The reason for any STALL is
readable from `SYS.LAST_RESULT` (see `../commands.md`).

Recommended edit order for hosts: write steps first, header (with the final
`step_count`) last, so a concurrently-fired macro never sees a length that
exceeds its written steps. Fire-time revalidation makes a torn edit
skip-safe, not crash-prone, regardless.

Status codes: `CS_STATUS_INVALID_TARGET` 0x17 (bad channel, bad band or no
channels), `CS_STATUS_INVALID_MACRO` 0x20 (bad macro index or `step_count`),
`CS_STATUS_INVALID_STEP` 0x21 (step record invalid).

## 4. Engine semantics

### 4.1 Fan-out and BUSY retry

A multi-channel op computes every channel's absolute target up front, then
dispatches channel by channel in the same tick. Channels whose dispatch
reports BUSY stay in a per-slot pending mask and retry each tick. New
detents arriving while channels are pending fold into the same op (the
accumulated delta updates every channel's target and re-queues all of them),
so no input is lost and no channel double-steps. Filter-noun ops
share the single EQ pending packet, so channels trickle out one per EQ apply
cycle; this is milliseconds and invisible at human speed.

### 4.2 Gesture sessions

Relative ops and offset-preserving `ADJUST` on several channels run in a
*session*: at the first event after idle (or after `CS_MULTI_SESSION_TICKS` =
500 ms without events) the engine captures each channel's live value as its
base (and, for `ADJUST`, the mean at capture), then accumulates one delta
for the whole session; targets are always `clamp(base_m + delta)` (log
units: `base_m * 2^delta`). This keeps rapid detents from coalescing
against stale live values of deferred-apply nouns (the job the
single-channel shadow does), without a shadow per channel.

### 4.3 Momentary on several channels

`MOMENTARY` on a bool captures every channel's value at the press,
drives all channels to `value`, and restores each on release. The
restore also runs when the binding is torn down mid-hold (rebind, revert), so
changing a held control's channels restores the old set first.

### 4.4 Macro execution

The sequencer owns one op-state and one multi-channel context. Per step: wait
out `pre_delay`, revalidate, resolve the action exactly as a button press on an
equivalent binding would (anchor rule and fan-out included), then wait
for the step's dispatches to leave the BUSY-pending state before starting
the next step's delay. A queued preset load, sound reset or bulk apply
also counts as unfinished work until it lands after the pipeline fade, and
no step fires while one is queued, so later steps are never overwritten by
it. Cancellation (new fire, `CS.MACRO_CANCEL`,
or revert) drops remaining steps; anything already dispatched stands.

## 5. Persistence (directory V30)

The macro table (`cs_macros`, 1060 B) has been in `PresetDirectory` since V18.
Up to V29 the records held a one-byte `target`, a GROUP flag that turned it into
an index, and a table of 8 typed groups (`cs_groups`, 324 B) sat between
`cs_ir` and `cs_macros`. V30 has no group table, and its display blob grows to
400 bytes for the page labels.

The old record types are frozen in `flash_storage.c` (`CsBinding_v2`,
`IrCommand_v1`, `CsMacroStep_v1`, `CsDisplayPage_v1`, `CsGroup_v1` and their
tables) and every historical directory snapshot uses them. One function,
`cs_targets_from_v1()`, turns an old target into a mask, while the old group
table and the old channel counts are still known.

| Stored entry | Becomes |
|---|---|
| Single target n that the noun can address | Bit n |
| Single target that is out of range | No channels, entry kept and idle |
| Untargeted noun | `targets` 0 |
| Aux slot n | Bit n |
| Group whose kind matches the noun (band nouns match the DSP channel kind) | The group's mask |
| Group that is empty, invalid or of another kind | No channels, entry kept and idle |
| Entry on the output removed in V28 | Cleared |
| Group holding the removed output | That bit is dropped, and the entry is cleared if nothing is left |

The two multi-channel modifier flags are dropped from an entry left with fewer
than two channels. A macro whose steps are all cleared by the removed output is
emptied whole. A display page that showed a named group takes the label
"`<group name> <function>`", cut to 18 characters.

The sanitizer bound-checks each blob's version and reserved bytes and
NUL-terminates names and labels on load. Channels and step records depend on
the platform and validate at apply or fire time instead.

The sound reset and preset load/save do not touch any of this. Like all CS
config it is device-global.

## 6. Validation summary

Multi-channel rules shared by the four records:
- `targets` valid for the noun and `index` per section 1.1; `index` 0 for
  nouns without bands.
- `CS_FLAG_MATCH_ABS`: two or more channels, `ADJUST`, continuous noun.
- `CS_FLAG_REQUIRE_ALL`: two or more channels, `IND_EQUALS`/`IND_ABOVE`.
- Flag bit 0x20 is unassigned and refused with `CS_STATUS_INVALID_VALUE`
  (`CS_STATUS_INVALID_STEP` in a macro step).

Macro header SET: `step_count` <= 8; reserved 0. Step SET: action in the
step subset; noun accepts it (per the caps noun mask, button column);
noun != `CS_NOUN_MACRO`; flags subset `WRAP`; targets and index valid;
value/step bounds per `cs_validate_values`. Steps also revalidate at fire
time and skip on failure.

## 7. RAM and platform notes

The macro table (1060 B), the per-slot multi-channel contexts (pending mask,
session base per DSP channel) and the macro sequencer are BSS. Both
platforms get the full feature; the only platform difference is channel
counts, which flow from the existing noun descriptors.
