# Automations

*Spec version 3; caps v28, directory V31, `CS` page revision 3. Implemented in
`cs_automation.c`, host-tested, and run on an RP2350 board (section 8). Companion to
`control_surfaces_macros_spec.md`, which stays authoritative for macro steps,
channel masks and the sequencer.*

*Last updated: 2026-12-23 (future work added, section 11).
Previously 2026-12-22 (bench results; level terms pause for a restart of any
input, not only S/PDIF). Earlier the same day: brought in line with the
implementation (paused terms, own-change marks without channels, shared refill
clock, measured memory).
Previously 2026-12-21 (revised against caps v27: channel masks in terms,
free wire numbers, release delay, dropout handling, own-change rule, boot
window, new breaker, triggers kept out of the directory cache)*

An automation is "when something happens, and only if certain things are true,
do these steps". The steps are an existing macro. This spec adds the "when"
and the "only if", so a macro can run by itself as well as from a button.

Example: when DTS is detected on the input, and only if the input is S/PDIF 1,
load preset 3.

Nothing here adds a path to the audio pipeline. An automation ends in a macro
fire, and every macro step still dispatches through `vc_set()` with
`CTRL_SOURCE_GPIO`, so preset loads and input switches keep the existing
deferred, faded, pipeline-safe apply. Output slot alignment is untouched by
construction.

## 1. Concepts

### 1.1 One object, three parts

| Part | Meaning | Stored in |
|---|---|---|
| When | Up to 3 events. Any one of them starts the automation, or all together with a flag | New trigger block |
| Only if | Up to 3 conditions. All must hold when the run starts | New trigger block |
| Do | Up to 8 steps | Existing `CsMacro` |

There are 8 automations, one per macro slot. Automation *n* is macro *n* plus
trigger block *n*. A macro with an empty trigger block behaves exactly as it
does today, so every stored macro is already a valid automation with no
"when".

The user-facing name is **Automations** in Console and the docs. The wire
names `CS.MACRO*` and `CS_NOUN_MACRO` do not change.

### 1.2 Events and conditions are both noun comparisons

A term compares a Control Surfaces noun with a value. It reads the noun
through `cs_noun_get()`, the same read an indicator LED uses.

- A **condition** is a term that is true or false right now.
- An **event** is the moment a term becomes true, after filtering.

An event term has two delays, the same idea as an LED's `on_delay` and
`off_delay`. It counts as true once it has been true for `hold_off`, and as
false again only once it has been false for `release`. The release delay is what
stops a short dropout or a quiet passage from firing the automation again.

So "DTS detected" is the event `SPDIF_FORMAT == DTS`, and "input is not
Bluetooth" is the condition `INPUT_SOURCE != 7`. No second event vocabulary is
needed, and every readable noun added later becomes usable in automations with
no further work.

| User intent | Encoding |
|---|---|
| X or Y | Two events |
| When X happens, if Y is already true | Event X, condition Y |
| When X happens, unless Y | Event X, condition Y with `!=` |
| Once X and Y are both true, in either order | Two events with `CS_AUTO_FLAG_ALL_EVENTS` |

The second and fourth rows differ. A condition is only checked when an event
fires, so a condition that becomes true later starts nothing. Console should
word the two choices so that the difference is visible.

Nested expressions such as "(X and Y) or (Z and not W)" are out of scope. Two
automations with the same steps cover them.

### 1.3 Manual triggers

A button gesture, an IR command and `CS.MACRO_FIRE` still fire the macro
directly. By default they ignore the conditions. Setting
`CS_AUTO_FLAG_GATE_MANUAL` makes a manual fire obey the conditions too.

A refused `CS.MACRO_FIRE` STALLs with `VC_ERR_STATE` and posts
`CS_STATUS_CONDITION_FALSE`. A refused button or IR command does nothing and is
reported by the notification in section 3. A gated automation whose trigger no
longer validates refuses manual fires too, since its conditions cannot be read.
So does one with a condition on a paused term (section 4.2), until the term can
be read again.

### 1.4 Worked example: a preset for DTS, and back again

| | Automation 1 | Automation 2 |
|---|---|---|
| When | `SPDIF_FORMAT == DTS` | `SPDIF_FORMAT != DTS` |
| Only if | `INPUT_SOURCE == 1` | `PRESET == 2` (shown to the user as preset 3) |
| Do | SET `PRESET` 2 | TRIGGER `PRESET_PREVIOUS` |

The condition on automation 2 matters. Without it, a user who picks another
preset while DTS plays would be moved off it when DTS ends.

Loading the preset stops and restarts the S/PDIF receiver, which clears the
detected format until DTS is found again. Neither automation may react to that.
Section 4.2 is the rule that prevents it.

## 2. Wire reference

All structures are packed, little-endian, and identical on the wire and in
flash.

### 2.1 `CsAutoTerm` (8 bytes)

The field order matches the first 8 bytes of `CsMacroStep`.

| Offset | Size | Field | Notes |
|---|---|---|---|
| 0 | 1 | `noun` | `CsNoun`, see section 6 for the ones allowed |
| 1 | 1 | `op` | `CsAutoOp`. 0 = empty term |
| 2 | 1 | `flags` | `CS_FLAG_REQUIRE_ALL` (0x80) or 0 |
| 3 | 1 | `index` | band for `DSP_BAND` nouns, else 0 |
| 4 | 2 | `targets` | channel mask, as `CsBinding.targets` |
| 6 | 2 | `value` | int16, as `CsBinding.value` |

| `CsAutoOp` | Name | True when |
|---|---|---|
| 0 | `CS_AUTO_OP_NONE` | never (empty term) |
| 1 | `CS_AUTO_OP_EQ` | noun == value |
| 2 | `CS_AUTO_OP_NE` | noun != value |
| 3 | `CS_AUTO_OP_GE` | noun >= value |
| 4 | `CS_AUTO_OP_LT` | noun < value |

`EQ` and `NE` are for bool and enum nouns. `GE` and `LT` are for continuous
nouns. A term with several channels is compared per channel and is true when
any channel matches, or when all of them do with `CS_FLAG_REQUIRE_ALL`, as for
indicators.

### 2.2 `CsAutoTrigger` (54 bytes)

| Offset | Size | Field | Notes |
|---|---|---|---|
| 0 | 1 | `flags` | `CS_AUTO_FLAG_*` |
| 1 | 1 | `reserved` | write 0 |
| 2 | 2 | `hold_off` | 10 ms units. 0 = no delay |
| 4 | 2 | `release` | 10 ms units. 0 = the default of 2 s |
| 6 | 24 | `events[3]` | `CsAutoTerm` |
| 30 | 24 | `conditions[3]` | `CsAutoTerm`. All non-empty ones must be true |

Both delays reach 655 s. `release` treats 0 as the default because a missing
release delay is the usual cause of an automation that repeats.

| Flag | Name | Meaning |
|---|---|---|
| 0x01 | `CS_AUTO_FLAG_ENABLED` | Events are watched. Clear = manual only |
| 0x02 | `CS_AUTO_FLAG_GATE_MANUAL` | Manual fires obey the conditions |
| 0x04 | `CS_AUTO_FLAG_FIRE_AT_BOOT` | Events already true at power-on count (section 4.4) |
| 0x08 | `CS_AUTO_FLAG_ALL_EVENTS` | Fires when all non-empty events become true together, instead of on any one |

All-zero means "no trigger". The record fits the 64-byte vendor SET buffer.

For a new automation Console should set `ENABLED`, `FIRE_AT_BOOT` and a
`hold_off` of 50 (500 ms).

### 2.3 `CsAutoConfig` (436 bytes, flash)

`{version = 1, flags, reserved[2], triggers[8]}`. Bit 0 of `flags` is
`CS_AUTO_CFG_DISARMED`. It is stored inverted so that an all-zero block is
armed and empty, and a migrated directory needs no seeding.

### 2.4 `CsAutoStatusPacket` (24 bytes)

| Offset | Field | Notes |
|---|---|---|
| 0 | `max_events` | 3 |
| 1 | `max_conditions` | 3 |
| 2 | `state` | bit 0 armed, bit 1 boot window still open |
| 3 | `running` | automation whose automatic run is active, 0xFF = none |
| 4 | `pending_mask` | automations waiting to run |
| 5 | `tripped_mask` | automations stopped by the breaker (section 4.6) |
| 6 | `last_fired` | last automatic run started, 0xFF = none since boot |
| 7 | `last_event` | event term (0-2) that caused it |
| 8 | `status[8]` | stored-record validity per automation, `CS_STATUS_*` |
| 16 | `fire_count[8]` | automatic runs since boot, saturating |

### 2.5 New nouns (caps v28)

| Value | Noun | Kind | Notes |
|---|---|---|---|
| 107 | `CS_NOUN_SPDIF_FORMAT` | enum, read-only | 0 PCM, 1 AC-3, 2 DTS, 3 other (`IEC61937_FORMAT_*`) of the active S/PDIF input. 0 when another input is selected |
| 108 | `CS_NOUN_BT_CONNECTED` | bool, read-only | A phone is connected (radio builds) |
| 109 | `CS_NOUN_PRESET_PREVIOUS` | trigger | Loads the last preset that differs from the active one |
| 110 | `CS_NOUN_AUTOMATION_ARM` | bool | The global arm switch, so a button or LED can use it |

`CS_NOUN_PRESET_PREVIOUS` loads through the same deferred path as
`CS_NOUN_PRESET`. Loading the active preset again does not change what
"previous" means. It does nothing until a preset change has happened.

`caps_version` = 28 and `noun_count` grows by four. `CsCapsHeader` and
`CsExtStatusPacket` do not change size.

## 3. Commands (`CS` page 0x0A)

These follow the existing CS conventions. SETs are deferred single-deep
handoffs applied on the main loop, applies are live previews, `CS.SAVE`
persists and `CS.REVERT` restores. The `cs_last_slot` tag for a trigger SET is
`0x70 | automation`.

| Command | Cmd | Dir | Address | Size | Notes |
|---|---|---|---|---|---|
| `CS.AUTO_TRIGGER` | 0x5A | GET, SET | automation 0-7 | 54 | `CsAutoTrigger`. All-zero clears |
| `CS.AUTO_STATUS` | 0x5B | GET | none (0) | 24 | `CsAutoStatusPacket` |
| `CS.AUTO_ARM` | 0x5C | GET, SET | none (0) | 1 | 0 disarm, 1 arm, 2 arm and clear `tripped_mask`. GET returns 0 or 1 |

New status codes are `CS_STATUS_INVALID_TRIGGER` 0x27 (bad term, flag or
reserved byte) and `CS_STATUS_CONDITION_FALSE` 0x28 (gated manual fire
refused).

New notification `NOTIFY_EVT_CS_AUTOMATION` 0x17, 8 bytes:
`[ver=2, evt=0x17, flags=0, seq, automation, reason, event_term, 0]`. It needs
both the push and its `notify_peek_next_for` case.

| Reason | Meaning |
|---|---|
| 1 | Run started |
| 2 | Tripped by the breaker |
| 3 | Dropped, a condition is false |
| 4 | Dropped, the event is no longer true |
| 5 | Gated manual fire refused (`event_term` 0xFF) |

No existing GET changes length or meaning, so the ESP32 front panel client is
unaffected.

## 4. Engine semantics

### 4.1 Sampling

The engine runs on the main loop from the 1 kHz CS tick and evaluates one
automation per tick, so every term is sampled every 8 ms. There are no hooks
at the places that change state. A change that lasts under 8 ms is not seen,
which is intended.

`control_surfaces_tick()` returns early today when no binding is active and no
macro is running. An enabled trigger or a pending run must also keep it alive,
or automations would never run on a device with no controls fitted.

Some nouns report a placeholder when they have nothing to read. A term on one
of those is false for every `op`, `NE` and `LT` included.

| Noun | No reading when |
|---|---|
| any enum | the value is 255 |
| `WIFI_RSSI`, `BT_SIGNAL` | the value is at its -100 floor |
| `BT_BUFFER` and other log-unit nouns | the value is 0 |

The meters behind `LEVEL` freeze at their last value when audio stops. A term on
`LEVEL` therefore reads -60 dB while `pipeline_producer_is_streaming()` is
false, as `INPUT_LEVEL_MAX` already does.

### 4.2 Dropouts the device causes itself

State the device is in the middle of replacing must never look like an event.
Three rules cover this. In each, a paused term keeps its state and its timers do
not advance.

1. **All terms pause** while `preset_load_pending`, `factory_reset_pending`,
   `bulk_params_pending` or `input_source_change_pending` is set.
2. **S/PDIF terms pause** (`SPDIF_LOCK`, `SPDIF_FORMAT`, `LG_PRESENT`,
   `LG_MUTED`, `LEVEL`, `INPUT_LEVEL_MAX`) from `spdif_input_suspend()` until the receiver has been locked
   for 200 ms. The pause ends early if the input source changes, and after 3 s
   if the receiver does not lock.
3. **Input activity terms pause** (`LEVEL`, `INPUT_LEVEL_MAX`, `USB_STREAMING`,
   `BT_BUFFER`) from any pipeline reset the device makes while the input plays,
   until the input has streamed again for 200 ms. The same early end and 3 s
   limit apply. An input that had already stopped is not covered, so its terms
   keep working.

The two level nouns are in both lists because a restart silences the input. A
pending run whose event or condition reads a paused term is not dropped. It
stays pending until the term can be read.

Rule 2 is needed because preset loads and most flash writes suspend the
receiver, and suspending it resets the format detector to PCM. Without the
rule, the example in section 1.4 would reload its preset until the breaker
stopped it, and a `CS.SAVE` from Console would fire DTS automations. The 200 ms
covers two of the longest legal gaps between DTS bursts, 4096 frames, which is
93 ms at 44.1 kHz.

Rule 3 is needed because every flash write restarts the playing input, whatever
it is. On the bench a save during Bluetooth playback read as silence for 50 to
100 ms, which started an `INPUT_LEVEL_MAX` "below" automation with a `hold_off`
of 50 ms or less.

The time before a change is first seen never counts towards `hold_off` or
`release`, so a stalled main loop cannot use up a delay.

A dropout caused by the source, such as a TV changing channel, is not paused.
The `release` and `hold_off` delays filter it.

### 4.3 Firing and the queue

An event fires when its filtered state goes from false to true. With
`CS_AUTO_FLAG_ALL_EVENTS` the automation fires when the last of its events
becomes true. It cannot fire again until a filtered state has gone false.

A fired event sets the automation's bit in `pending_mask`. When the sequencer
is idle and no revert is running, the lowest pending automation is taken and
checked.

1. The events that fired it must still be true.
2. Every non-empty condition must be true.

If either fails the run is dropped and reported. Otherwise the macro starts
exactly as `control_surfaces_macro_fire()` starts it today.

Automatic runs never cancel a running macro. They wait their turn. A manual
fire keeps today's behaviour and cancels whatever is running, whether a person
or an automation started it. Pending automatic runs survive that and run
afterwards.

Manual and automatic runs share one sequencer by design, so a macro with a long
`pre_delay` holds back every automation. One step can wait almost 11 minutes.
Console should warn when a macro's delays add up to more than 10 s, and
`pending_mask` shows what is waiting.

### 4.4 Boot, edits and re-arming

After a trigger edit, a `CS.REVERT` or re-arming, every event term takes its
current value as its state without firing. Pending runs of an edited automation
are cleared, and `CS.REVERT` clears all of them.

At boot, sources take time to appear. An S/PDIF input may lock 300 ms after
power-on and Wi-Fi may join several seconds later. A 10 s **boot window**
therefore opens when Control Surfaces start.

- With `CS_AUTO_FLAG_FIRE_AT_BOOT`, every event starts false and is watched
  from the first sample. Anything already true, or becoming true in the window,
  fires once after its hold-off.
- Without the flag, event terms follow their live value during the window and
  never fire. Watching starts when the window closes.

The flag's effect then does not depend on how fast a source locks. It also
gives a "run at power-on" automation with no special event.

### 4.5 An automation's own changes do not trigger events

A step dispatched by an automatic run marks the event terms it can affect, on
every automation. A marked term follows its live value without firing.

| Step | Terms marked |
|---|---|
| `PRESET`, `PRESET_RELOAD`, `PRESET_PREVIOUS` | every term on a settable noun |
| Any other | terms on the same noun and `index`, on any channel |

A noun is settable if it accepts any action other than the indicator ones.
Channels are not compared, because channel links and limiter groups carry a
write to channels the step does not name.

The marks clear 500 ms after the change has landed. It has landed when the step
has no BUSY work left and none of the flags in rule 1 of section 4.2 is set.
Another dispatch restarts the 500 ms. The marks belong to the change and not to
the run, so they behave the same when a button cancels the run halfway.

So an automation that loads preset 3 does not set off "when preset is 3", and
an automation that switches the input does not set off "when input is S/PDIF 1",
although the switch lands after the macro has finished. A change the user makes
to an unmarked noun during a run still counts.

Terms on **read-only** nouns are never marked. If an automation switches to
S/PDIF and the input then locks, "when S/PDIF locks" fires as normal. That is
a real consequence in the outside world and the user should be able to chain
on it.

Runs started by hand never mark anything. A button that loads preset 3 does
fire "when preset is 3".

### 4.6 Breaker

Chains through read-only nouns can still loop. Each automation has a budget of
8 automatic runs, and gets one back every 3 minutes up to that maximum. One
clock refills every automation. An
automation that fires with no budget left is tripped. Its bit is set in
`tripped_mask`, it stops watching events, and the notification reports it.
Manual fires still work.

One budget catches both kinds of loop. A fast loop trips after 8 runs. A slow
one trips once it has averaged more than 20 runs an hour for long enough, which
a rate limit over a few seconds would never notice. That matters because a load
of a different preset writes the directory sector each time. A loop slower than
one run every 3 minutes is not caught, which caps the wear from one automation
at 480 directory writes a day with one preset load per run.

A tripped automation re-arms with a full budget at boot, on an edit of its
trigger, on `CS.REVERT`, and on `CS.AUTO_ARM` = 2. Setting `CS_NOUN_AUTOMATION_ARM` sends 0 or 1
only, so a macro cannot clear its own trip.

### 4.7 Global arm switch

When disarmed, no event fires and `pending_mask` is cleared. A running macro
finishes. Manual fires and manual gating still work.

The switch is part of the live CS config. Changing it marks the config dirty,
`CS.SAVE` stores it, and an unsaved change is lost at reboot or `CS.REVERT`.

### 4.8 Flash writes

A macro step that saves waits for the write as it does today. Sampling misses
the 45 ms blackout. The receiver restart that follows the write is covered by
rules 2 and 3 of section 4.2.

## 5. Persistence (directory V31)

The triggers are stored in the directory sector but kept out of the RAM
directory cache. The engine holds the only RAM copy, its live one.

| Addition | Bytes | Where | In the RAM cache |
|---|---|---|---|
| `previous_slot`, `reserved[3]` | 4 | end of `PresetDirectory`. Slot number + 1, 0 = none | yes |
| `cs_auto` | 436 | `CsAutoConfig`, right after `PresetDirectory` in the sector | no |
| `cs_auto_crc` | 4 | after `cs_auto` | no |

The sector use grows from 3455 to 3899 of 4096 bytes, leaving 197 bytes.
`DIR_VERSION_CURRENT` = 31. The V30 layout is the V31 prefix, so the migration
is a prefix copy with the additions zeroed. `PRESET_DIRECTORY_V30_SIZE` and
static asserts pin that prefix, so no frozen V30 struct is needed.

The block has its own CRC, and the directory CRC covers only
`PresetDirectory`. A damaged block then loses the automations and nothing else.
`preset_stored_cs_auto()` returns the block in flash, or an all-zero one when
the stored directory is older than V31 or either CRC does not match, so a
directory that had to be rebuilt starts with no automations. Boot and
`CS.REVERT` load the live copy through it.

**Every directory write must carry the block.** The write erases the whole
sector, and most directory writes have nothing to do with automations.
`dir_flush()` therefore builds the sector in the flash stage from the RAM cache
and one of two sources.

- `CS.SAVE` writes the live triggers.
- Every other write copies the stored block from flash before the erase. An
  unsaved trigger edit must not be saved by a preset load.

A failed write can leave the sector without a valid block while the live copy
is still good. The write then reports the error as today, and the next
`CS.SAVE` restores the block.

`previous_slot` is updated wherever `last_active_slot` changes to a different
slot through a preset load or save. That code already writes the directory, so
it costs no extra flash write and "previous" survives a reboot. The boot load
does not touch it. Deleting the preset it names clears it, and so does a boot
load that makes it equal to the active slot.

Loading the live copy checks the blob version, flags and reserved bytes and
zeroes an implausible trigger. Nouns and channels depend on the
platform and build, so they validate at apply time.

Boot order is macros, bindings, then automations. Terms may name an aux output,
which lives in a binding slot. Automations are device-global, like all CS
config. Factory reset and preset load or save do not touch them.

Any later removal of a noun or channel must clear the terms that name it, as
the V30 conversion does for macro steps.

## 6. Validation summary

Trigger SET:
- `flags` within the defined bits, `reserved` 0
- `CS_AUTO_FLAG_ENABLED` needs at least one non-empty event
- each empty term is all zero, and each other term has a valid `op`
- the noun exists in this build, is bool, enum or continuous, and accepts an
  indicator action. Text nouns, triggers with no live value and `PAGE_VALUE`
  fail this
- the noun is not `CS_NOUN_MACRO`, whose only changes are the sequencer's own
- `EQ` and `NE` only on bool and enum nouns, `GE` and `LT` only on continuous
- `targets` and `index` pass `cs_noun_validate_targets()`
- `CS_FLAG_REQUIRE_ALL` needs two or more channels
- `value` in range for the noun

A trigger whose terms later stop validating is not deleted. Its status shows
the failure, it stops watching events, and it revives when an edit makes it
valid again.

Security: off USB, a `CS.AUTO_TRIGGER` SET with `CS_AUTO_FLAG_ENABLED` is
refused with `VC_ERR_BLOCKED` when any of the macro's 8 stored steps is on a
`cs_noun_usb_only()` noun. All 8 are checked, not only the first `step_count`,
because a later header SET could extend the macro over a hidden step. Macro step
SETs on those nouns are already refused off USB. Without this a front panel
could make the device switch Bluetooth or AirPlay on by itself. The check is
repeated when the deferred SET is applied, because a revert or a step SET in
between can put such a step back. A refusal there reports
`CS_STATUS_INVALID_TRIGGER`.

## 7. RAM, CPU and platform notes

| Item | Bytes |
|---|---|
| Live `CsAutoConfig` | 436 |
| Directory cache growth (`previous_slot`) | 4 |
| SET handoff, event timers, thresholds, breaker, queue, counters | 244 on RP2040, 248 on RP2350 |

Measured on clean builds, the feature costs 684 bytes of BSS on RP2040 and 688
on RP2350, and about 6.6 KB of flash on RP2040 and 6.4 KB on RP2350. The code runs from flash. Nothing here
is in the audio path, so none of it needs to be RAM-resident.

On RP2040 the flash stage grows from 3584 to 4096 bytes, because the directory
is the largest record it holds. The shared transient region is already 6400
bytes there, so this adds no RAM. The spectrum analyser's capture buffer begins
at 4352 (`TRANSIENT_RTA_OFFSET`), so flash writes still leave the analyser
running, with 256 bytes of margin.
RP2350 stages a larger preset slot and does not change.

Automations with no enabled trigger are skipped, so a device with none
configured pays one branch per tick. One tick evaluates at most 6 terms. A
term over many channels reads each of them, and most reads are a single load.

The exception is `LEVEL`, whose read is a `log10f` per channel. It would be
costly on RP2040 with several terms over many channels. `LEVEL` and
`INPUT_LEVEL_MAX` events therefore compare the raw peak with a threshold
converted from dB once, when the trigger is applied. Conditions are only read
when a run is about to start, so they convert each time.

Both platforms get the full feature. Radio nouns validate only in radio
builds.

## 8. Implementation notes

- The trigger engine is `cs_automation.c`. The macro sequencer stays in
  `control_surfaces.c`, because its steps share the dispatch and BUSY retry
  state with bindings and IR commands.
- `cs_macro_start_auto()` starts an automatic run, and `cs_macro_run_is_auto()`
  tells the sequencer to report each dispatch for section 4.5.
- Rule 2 of section 4.2 reads `spdif_input_restarting()`. `spdif_trim_held`
  cannot serve because `spdif_input_start()` clears it before the lock.
- Rule 3 reads `pipeline_input_restarting()` in `main.c`. The reset notes itself
  in `prepare_pipeline_reset()`, which every device-made restart goes through.
- The level and `USB_STREAMING` nouns read `pipeline_input_is_live()` or
  `usb_audio_stream_active()`. `sync_started` stays set after a USB host stops,
  because it clears only when the next packet arrives.
- `CS_NOUN_SPDIF_FORMAT` reads the format last reported by
  `NOTIFY_EVT_SPDIF_FORMAT`, so host and automations agree.

Host tests are `tools/automation_test/run.sh`, which runs the real engine,
sequencer and noun table against a small device model, and
`tools/cs_targets_test/run.sh` for the directory. They cover:
- hold-off, release and the all-events flag
- queue order and both drop reasons
- a format dropout during a receiver restart, and a level dropout during any
  input restart
- own-change marks, including an input switch that lands after the run ends
  and a run cancelled by a button
- the breaker with a fast loop and a slow loop
- the boot window with and without the flag
- the manual gate
- a preset load with unsaved trigger edits, which must keep the stored triggers
  in flash and the edited ones live
- `PRESET_PREVIOUS` after a repeated load of the same preset

Bench checks on an RP2350 Pico 2 W, 2026-12-22. The scripts and logs are in
`bench_results/automation_bench_2026-12-22/`. The S/PDIF source was generated on
the board itself, so it shares the board's clock and has no cable.
- The section 1.4 pair ran three times in each direction with real DTS frames.
  Each change started exactly one run and none started a second.
- `CS.SAVE`, a preset save and a preset picked by hand during DTS started no run.
- `spdif_input_suspend()` to lock took 95 to 267 ms across all six rates, against
  the 3 s limit. The slowest was 44.1 kHz.
- Ten saves during Bluetooth playback and ten during USB playback started no
  "below" run at any `hold_off` from 0. Stopping playback started each one once.

Still outstanding:
- All of the above on RP2040.
- The section 1.4 pair with an external DTS source, such as a TV or disc player.

## 9. Follow-ups outside this repo

- DSPi Console: rename Macros to Automations and add the When and Only if
  editors. Gate on the firmware version.
- ESP32 front panel client: no change required. It may add `CS.AUTO_ARM`.

## 10. Open questions

1. Is one pair of delays per automation enough, or does each event need its
   own?
2. Are 8 runs and one back every 3 minutes the right breaker numbers? A lower
   rate protects the flash better, and a higher one tolerates busier sources.
3. Are 3 events and 3 conditions the right limits? One more of either makes the
   trigger 62 bytes, which still fits a SET, and leaves 133 bytes in the
   directory sector. Four of each would need a split SET.
4. Would a dedicated "audio present" noun with its own silence timer be easier
   to use? `INPUT_LEVEL_MAX` with a long `release` covers it for now.

## 11. Future work

### 11.1 Put it back when the condition ends

*Added 2026-12-23. Not started. Needs phase 2 of `persistence_redesign_spec.md`,
which makes the device keep the user's own value apart from the live one.*

Reversing an automation takes a second automation today, as in section 1.4. A
per-automation option, "Put it back when the condition ends", would do it with
one. "Limiter on while DTS plays" would then turn the limiter off again by
itself.

Intended behaviour:

- The automation has ended once none of its events is true, after the `release`
  delay. With `CS_AUTO_FLAG_ALL_EVENTS` it has ended once any of them is false.
  A paused term (section 4.2) does not count as ended.
- Limiters, output latency and LG Sound Sync return to the configured value.
  Volume, input and preset return to what a person last chose.
- A value that something else has changed since the run is left alone. This
  replaces the condition on automation 2 in section 1.4.
- Putting a value back counts as an automatic change. It triggers no events
  (section 4.5) and is not saved.

To settle before building:

1. What a sound setting returns to. The stored preset is simple but would drop
   the user's unsaved edits. The value before the run keeps them but needs RAM
   for every step.
2. What happens when two automations change the same setting and end in a
   different order.
3. How Console shows steps that cannot be put back, such as play, pause and
   save preset.
