# Automations

*Spec version 1 (draft, not implemented). Proposed for caps v27, directory V30.
Companion to `control_surfaces_groups_macros_spec.md`, which stays
authoritative for macro steps, the sequencer and groups.*

*Last updated: 2026-12-16*

An automation is "when something happens, and only if certain things are true,
do these steps". The steps are an existing macro. This spec adds the "when"
and the "only if", so a macro can run by itself as well as from a button.

Example: when AC-3 or DTS is detected on the input, and only if the input is
S/PDIF 1, load preset 3.

Nothing here adds a path to the audio pipeline. An automation ends in a macro
fire, and every macro step still dispatches through `vc_set()` with
`CTRL_SOURCE_GPIO`, so preset loads and input switches keep the existing
deferred, faded, pipeline-safe apply. Output slot alignment is untouched by
construction.

## 1. Concepts

### 1.1 One object, three parts

| Part | Meaning | Stored in |
|---|---|---|
| When | Up to 3 events. Any one of them starts the automation | New trigger block |
| Only if | Up to 3 conditions. All must hold, each may be inverted | New trigger block |
| Do | Up to 8 steps | Existing `CsMacro` |

There are 8 automations, one per macro slot. Automation *n* is macro *n* plus
trigger block *n*. A macro with an empty trigger block behaves exactly as it
does today, so every stored macro is already a valid automation with no
"when".

The user-facing name is **Automations** in Console and the docs. The wire
names `CS.MACRO*` and `CS_NOUN_MACRO` do not change.

### 1.2 Events and conditions are both noun comparisons

A term is `{noun, op, target, index, value}`. It reads a Control Surfaces noun
through `cs_noun_get()`, the same read an indicator LED uses, and compares it
with `value`.

- A **condition** is a term that is true or false right now.
- An **event** is the moment a term goes from false to true and stays true for
  the hold-off time.

So "DTS detected" is the event `SPDIF_FORMAT == DTS`, and "input is not
Bluetooth" is the condition `INPUT_SOURCE != 7`. No second event vocabulary is
needed, and every readable noun added later becomes usable in automations with
no further work.

The three forms the user asked for map as follows.

| User intent | Encoding |
|---|---|
| X or Y | two events |
| X and Y | event X, condition Y |
| X but not Y | event X, condition Y with `!=` |

Nested expressions such as "(X and Y) or (Z and not W)" are out of scope. Two
automations with the same steps cover them.

### 1.3 Manual triggers are unchanged

A button gesture, an IR command and `CS.MACRO_FIRE` still fire the macro
directly. By default they ignore the conditions. Setting
`CS_AUTO_FLAG_GATE_MANUAL` makes a manual fire obey the conditions too. A fire
refused this way reports `CS_STATUS_CONDITION_FALSE`.

## 2. Wire reference

All structures are packed, little-endian, and identical on the wire and in
flash.

### 2.1 `CsAutoTerm` (6 bytes)

| Offset | Field | Notes |
|---|---|---|
| 0 | `noun` | `CsNoun`. Must be readable and of kind bool, enum or continuous |
| 1 | `op` | `CsAutoOp`. 0 = empty term |
| 2 | `target` | channel index for targeted nouns, else 0 |
| 3 | `index` | filter band for `CS_TARGET_DSP_BAND` nouns, else 0 |
| 4 | `value` | int16, same units as `CsBinding.value` |

`CsAutoOp` values are below.

| Value | Name | True when |
|---|---|---|
| 0 | `CS_AUTO_OP_NONE` | never (empty slot) |
| 1 | `CS_AUTO_OP_EQ` | noun == value |
| 2 | `CS_AUTO_OP_NE` | noun != value |
| 3 | `CS_AUTO_OP_GE` | noun >= value (continuous and enum nouns) |
| 4 | `CS_AUTO_OP_LT` | noun < value (continuous and enum nouns) |

Groups are not allowed in terms. Text nouns and trigger nouns are rejected.

### 2.2 `CsAutoTrigger` (40 bytes)

| Offset | Field | Notes |
|---|---|---|
| 0 | `flags` | `CS_AUTO_FLAG_*` |
| 1 | `reserved` | write 0 |
| 2 | `hold_off` | uint16, 10 ms units. Time an event must stay true before it fires |
| 4 | `events[3]` | `CsAutoTerm`. Any one fires |
| 22 | `conditions[3]` | `CsAutoTerm`. All non-empty ones must be true |

Flags are below.

| Bit | Name | Meaning |
|---|---|---|
| 0x01 | `CS_AUTO_FLAG_ENABLED` | Events are watched. Clear = manual only |
| 0x02 | `CS_AUTO_FLAG_GATE_MANUAL` | Manual fires obey the conditions |
| 0x04 | `CS_AUTO_FLAG_FIRE_AT_BOOT` | An event already true at boot fires once |

All-zero means "no trigger". Console should default `hold_off` to 50 (500 ms)
for a new automation.

### 2.3 `CsAutoConfig` (324 bytes, flash)

`{version = 1, flags, reserved[2], triggers[8]}`. Bit 0 of `flags` is the
global arm switch (section 4.6). All-zero means no automations, so a migrated
directory needs no seeding.

### 2.4 `CsAutoStatusPacket` (24 bytes)

| Offset | Field | Notes |
|---|---|---|
| 0 | `max_events` | 3 |
| 1 | `max_conditions` | 3 |
| 2 | `armed` | global arm switch |
| 3 | `pending_mask` | automations queued to run |
| 4 | `tripped_mask` | automations stopped by the breaker (section 4.5) |
| 5 | `last_fired` | index of the last automatic fire, 0xFF = none since boot |
| 6 | `last_event` | event term (0-2) that caused it |
| 7 | `reserved` | 0 |
| 8 | `status[8]` | stored-record validity per automation, `CS_STATUS_*` |
| 16 | `fire_count[8]` | automatic fires since boot, saturating |

### 2.5 New nouns (caps v27)

| Noun | Kind | Notes |
|---|---|---|
| `CS_NOUN_SPDIF_FORMAT` | enum, read-only | 0 PCM, 1 AC-3, 2 DTS, 3 other (`IEC61937_FORMAT_*`) of the active S/PDIF input. 0 when another input is selected |
| `CS_NOUN_BT_CONNECTED` | bool, read-only | a phone is connected (radio builds) |
| `CS_NOUN_PRESET_PREVIOUS` | trigger | load the preset that was active before the most recent load |
| `CS_NOUN_AUTOMATION_ARM` | bool | the global arm switch, so a button or LED can use it |

`CS_NOUN_PRESET_PREVIOUS` is what makes "go back when DTS ends" a one-step
automation. It keeps one preset index in RAM and has nothing to restore until
a load has happened.

Existing nouns already usable as terms include `PRESET`, `INPUT_SOURCE`,
`SPDIF_LOCK`, `SAMPLE_RATE`, `USB_STREAMING`, `BT_PLAYING`, `WIFI_CONNECTED`,
`LG_PRESENT`, `LG_MUTED`, `CLIP`, `USER_MUTE` and the level meters.

`caps_version` = 27 and `noun_count` grows by four. `CsCapsHeader` and
`CsExtStatusPacket` do not change size.

## 3. Commands (`CS` page 0x0A)

These follow the existing CS conventions. SETs are deferred single-deep
handoffs applied on the main loop, applies are live previews, `CS.SAVE`
persists and `CS.REVERT` restores. The `cs_last_slot` tag for a trigger SET is
`0x70 | automation`.

| Command | Cmd | Dir | Address | Size | Notes |
|---|---|---|---|---|---|
| `CS.AUTO_TRIGGER` | 0x53 | GET, SET | automation 0-7 | 40 | `CsAutoTrigger`. All-zero clears |
| `CS.AUTO_STATUS` | 0x54 | GET | none (0) | 24 | `CsAutoStatusPacket` |
| `CS.AUTO_ARM` | 0x5A | GET, SET | none (0) | 1 | Global arm switch. A SET of 1 also clears `tripped_mask` |

New status codes are `CS_STATUS_INVALID_TRIGGER` 0x22 (bad term, flag or
reserved byte) and `CS_STATUS_CONDITION_FALSE` 0x23 (gated manual fire
refused).

New notification `NOTIFY_EVT_CS_AUTOMATION` 0x16, 8 bytes:
`[ver=2, evt=0x16, flags=0, seq, automation, reason, event_term, 0]`. Reason is
1 fired, 2 tripped, 3 dropped (conditions false or event no longer true). It
needs both the push and its `notify_peek_next_for` case.

No existing GET changes length or meaning, so the ESP32 front panel client is
unaffected.

## 4. Engine semantics

### 4.1 Sampling

The engine runs on the main loop from the 1 kHz CS tick and evaluates one
automation per tick, so every term is sampled every 8 ms. There are no hooks
at the places that change state. A change that lasts under 8 ms is not seen,
which is intended.

Sampling pauses while `preset_load_pending`, `factory_reset_pending` or
`bulk_params_pending` is set, so half-applied state is never compared. It
resumes after the replace lands, and any term that changed as a result is then
seen as a normal edge.

### 4.2 Events, hold-off and arming

Each event term keeps one bit of last state and one hold-off timer. When the
term goes false to true the timer starts. If the term is still true when
`hold_off` has elapsed, the event fires. If it goes false first, the timer is
dropped and nothing fires. The event cannot fire again until the term has been
false.

At boot, after a trigger edit, and after `CS.REVERT`, every event term is
sampled once without firing. With `CS_AUTO_FLAG_FIRE_AT_BOOT`, the boot sample
is treated as false instead, so a term already true fires once after its
hold-off. That gives a "run at power-on" automation with no special event.

### 4.3 Firing and the queue

A fired event sets the automation's bit in `pending_mask`. When the sequencer
is idle, the lowest pending automation is taken and checked.

1. The event term that fired it must still be true.
2. Every non-empty condition must be true.

If either fails the run is dropped and reported. Otherwise the macro starts
exactly as `control_surfaces_macro_fire()` starts it today.

Automatic fires never cancel a running macro. They wait their turn. A manual
fire keeps today's behaviour and cancels whatever is running, whether a person
or an automation started it. Pending automatic fires survive that and run
afterwards.

### 4.4 Direct effects do not retrigger

When a run started by an automation finishes, every event term on a
**settable** noun is resampled without firing. So an automation that loads
preset 3 does not set off "when preset is 3".

Terms on **read-only** nouns are not resampled. If an automation switches to
S/PDIF and the input then locks, "when S/PDIF locks" fires as normal. That is
a real consequence in the outside world and the user should be able to chain
on it.

Runs started by hand never suppress anything. A button that loads preset 3
does fire "when preset is 3".

### 4.5 Breaker

Indirect chains can still loop, for example one automation switching to
S/PDIF on some condition and another switching away when DTS appears. An
automation that fires automatically more than 4 times in 10 seconds is
tripped. Its bit is set in `tripped_mask`, it stops watching events, and
`NOTIFY_EVT_CS_AUTOMATION` reports it. Manual fires still work. It re-arms on
the next edit of its trigger, on `CS.AUTO_ARM` = 1, or at boot.

### 4.6 Global arm switch

When disarmed, no event fires and `pending_mask` is cleared. A running macro
finishes. Manual fires and manual gating still work. Re-arming resamples every
event term without firing. The switch is stored with `CS.SAVE`.

### 4.7 Flash writes

A macro step that saves waits for the write as it does today. Sampling simply
misses the 45 ms blackout, which is shorter than any sensible hold-off.

## 5. Persistence (directory V30)

`PresetDirectory` gains `cs_auto` (324 B) appended after the status LED block.
The directory grows from 3459 to 3783 bytes of the 4096-byte sector, leaving
313 bytes. `DIR_VERSION_CURRENT` = 30. The V29 layout is the V30 prefix, so
the migration is a prefix copy with the new block zeroed, with a frozen V29
snapshot and static asserts as in earlier bumps.

`dir_sanitize_cs_auto()` checks the blob version, flags and reserved bytes on
load and zeroes an implausible trigger. Term nouns and targets depend on the
platform and build, so they validate at apply time.

Boot order is groups, macros, automations, then bindings. Automations are
device-global, like all CS config. Factory reset and preset load or save do
not touch them.

`dir_drop_removed_output()` and any later noun removal must clear terms that
reference a removed noun or channel, as they already do for macro steps.

## 6. Validation summary

Trigger SET:
- flags within the defined bits, reserved bytes 0
- each non-empty term has a valid `op`
- the noun exists in this build, is readable, and is bool, enum or continuous
- `GE` and `LT` only on continuous or enum nouns
- `target` and `index` valid for the noun, same rules as a binding
- `value` in range per `cs_validate_values`

A trigger whose terms later stop validating is not deleted. Its status shows
the failure, it stops watching events, and it revives when an edit makes it
valid again. This matches how bindings on an edited group behave.

Security: off USB, a `CS.AUTO_TRIGGER` SET with `CS_AUTO_FLAG_ENABLED` is
refused when the macro holds a step on a `cs_noun_usb_only()` noun. A macro
step SET that would add such a step to an automation with an enabled trigger
is refused the same way. Without this a front panel could make the device
switch Bluetooth or AirPlay on by itself.

## 7. RAM, CPU and platform notes

| Item | Bytes |
|---|---|
| Live `CsAutoConfig` | 324 |
| Event state and hold-off timers (24 terms) | about 60 |
| Breaker counters, queue, previous preset | about 30 |

About 420 B of BSS on both platforms. Flash staging is unaffected because the
directory still fits one sector.

CPU cost is at most 6 noun reads per millisecond. Automations with no enabled
trigger are skipped, so a device with none configured pays one branch per
tick. The level-meter nouns are the only expensive reads and are no worse than
an indicator LED on the same noun.

Both platforms get the full feature. Radio nouns validate only in radio
builds.

## 8. Implementation notes

- Move the macro sequencer out of `control_surfaces.c` into a new
  `cs_automation.c` together with the trigger engine. Macros and triggers are
  one subsystem that bindings and IR happen to call. Wire commands and flash
  layout are not affected by the move.
- `control_surfaces_macro_fire()` gains an internal variant that records
  whether the run was automatic, for section 4.4.
- The previous-preset index is recorded where a preset load lands, not where
  it is requested.
- Host tests should cover hold-off, the queue order, direct-effect
  suppression, the breaker, boot arming and the manual gate. All of it runs
  without hardware against a stubbed `cs_noun_get()`.

## 9. Follow-ups outside this repo

- DSPi Console: rename Macros to Automations and add the When and Only if
  editors. Gate on the firmware version.
- ESP32 front panel client: no change required. It may add `CS.AUTO_ARM`.

## 10. Open questions

1. Is one hold-off per automation enough, or does each event need its own?
2. Should `CS_NOUN_INPUT_PREVIOUS` exist alongside `CS_NOUN_PRESET_PREVIOUS`?
3. Are 3 events and 3 conditions the right limits? Going to 4 and 4 costs
   96 B of the 313 B left in the directory sector.
4. Signal-present triggers work today through the level nouns with `GE`. A
   dedicated "audio present" noun with its own silence timer would be easier
   to use and may be worth adding later.
