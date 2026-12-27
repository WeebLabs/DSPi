# Persistence Redesign

*Last updated: 2026-12-27 (preset area 11 on RP2350, section 6.4, and its hardware results, section 12)*
*Target: v1.1.7-beta4, all phases*
*Status: all three phases are built and tested, on the host for both boards and on RP2350 hardware (results in section 12). RP2040 hardware tests are owed. Decisions are in section 14.*
*Platforms: RP2040 + RP2350*
*Replaced in phase 2: the two storage modes for wiring and master volume, whose documents are deleted, and the save and revert commands of Control Surfaces. Phase 3 replaced the storage and startup parts of `user_presets_spec.md`.*

## 1. Summary

Every setting belongs to one of two groups. **Device settings** describe the box: wiring, limiters, controls, names, volume. They save themselves. **Presets** describe the sound. They change only when the user saves them. A preset can carry its own wiring if the user asks for it (section 5.5).

Only **configuring** the device changes what is stored. **Operating** it, with a knob, a remote or an automation, changes what it is doing now (section 3.5).

The user gets one choice about timing, which is when automatic saves may interrupt the audio. The options are a number of seconds after the last change (default 3) or the next time the audio is silent.

Device settings move from one flash sector that is erased on every change to a small append-only log. A power cut during a save then loses that save and nothing else. The code that performs a flash write (fade, blackout, restart) stays as it is.

## 2. Problems this fixes

| Today | After |
|---|---|
| Wiring is saved in each preset by default. Loading an empty preset or deleting the active one resets pins and output types | Presets touch wiring only if the user turned that on for the preset. An empty preset never does |
| Preset, output configuration, master volume and control surfaces each have their own save command | Device settings save themselves, presets have one Save |
| Switching a persistence mode to Independent does not store the live values, so the next boot applies an old copy or factory defaults | The modes are gone |
| Only Console knows about unsaved preset changes, and it treats whatever is live at connection as saved | The device holds the flag and every host reads it |
| One sector holds the preset list, wiring, names and all control surfaces. It is erased and rewritten on each change, with no second copy. If it is lost, all presets show as empty | Old data stays valid until new data is complete, and the preset list can be rebuilt from the presets |
| A preset save erases the old version before writing the new one | The new version goes to a spare area first |
| That sector uses 3,899 of 4,096 bytes | 64 KB per bank |
| Every added field needs a new layout version and a frozen copy of the old one | Tagged records that older and newer firmware can both read |
| A device setting changed by a knob or automation is stored by the next output configuration save | Only configured device settings are stored |
| "Factory Reset" resets the live sound only and a reboot undoes it | Two actions with accurate names |

## 3. What belongs where

### 3.1 Device settings

- Wiring, which a preset can override (section 5.5):
  - Output pins, output types, PWM right pins and levels, I2S clock pins and modes, MCK.
  - Input switches, counts, pins, rates and clock modes, and ADAT in and out.
- DAC hardware mute, output latency, LED mode, UART and I2C control.
- Output limiters. They protect the speakers, so they must not change with the sound. Their saves always wait for silence (section 4.2).
- AC-3 and DTS decode settings, and LG Sound Sync.
- Control surfaces in full: bindings, names, IR commands, macros, display pages and automations.
- Board name, input source names, preset names.
- Startup preset, startup volume and save timing.

### 3.2 Remembered values

The device remembers what a person last chose for these, so it can start the same way. They change while listening, so their saves always wait for silence (section 4.3).

- Master volume and listening volume.
- Live state of aux outputs set to "restore last state".

The current input and the active preset are also remembered. Changing either already mutes the audio, so they are written inside that mute.

A value set by an automation is never remembered (section 3.5).

### 3.3 Presets

EQ, crossover, preamp, delays, matrix, output gain, mute and enable, all effects, channel links and channel names. Channel names stay here because they describe what the matrix sends to each output.

Four optional extras are stored with each preset. When one of the first three is off, loading the preset leaves that value alone. Wiring works differently and is covered in section 5.5.

| Extra | New presets | Existing presets after the update |
|---|---|---|
| Select the input | Off | On, as today |
| Set the listening volume | Off | On, as today |
| Set the master volume | Off | On only if the device was in With Preset mode |
| Use its own wiring | Off | On only if the device was in With Preset mode and the preset's wiring differs from the startup preset's |

### 3.4 Wireless settings

Network, pairing and wireless source settings keep their own sector and their current behaviour. They hold secrets, and an append-only log would leave a forgotten Wi-Fi password in flash until the next cleanup.

### 3.5 Configuring and operating

Every change has one of three origins.

- **Configured**: a host wrote it. Console, DSPi Link and the ESP32 front panel are all hosts.
- **By hand**: a knob, button, remote or the computer's volume slider.
- **Automatic**: an automation, or a wireless source that switched the input by itself.

| | Configured | By hand | Automatic |
|---|---|---|---|
| Device settings | Saved | Temporary | Temporary |
| Remembered values | Remembered | Remembered | Temporary |
| Preset sound | Unsaved until Save Preset, marks the preset as changed | Same as configured | Same, but does not mark the preset as changed |

Automatic state belongs to the condition that caused it. If an automation enables a limiter while DTS plays, storing that would start the device with the limiter on and no DTS.

**Macros** take the origin of whatever started them. A button or a host makes the run by hand, and a trigger makes it automatic. The engine already tracks this in `s_macro_auto`.

**Knock-on writes** keep the origin of the change that caused them. This covers channel links, limiter groups, and the input or volume set by a preset load.

**Temporary changes** last until restart, until they are undone, or until something else writes the value. Loading a preset does not clear temporary device settings.

**What a save stores.** The live value of a device setting can now differ from the one to store. Controls can reach only a few device settings: the limiter fields, output latency, LG Sound Sync and the automation arm switch. For these the device keeps a second, configured copy, and saves always read from it. If an automation has changed limiter 3 and the user then edits limiter 2 in Console, only the limiter 2 edit is stored. A configured write updates both copies. If another device setting ever becomes reachable by a control, it needs a configured copy too. Wiring needs none, because controls cannot change it.

**Remembered values** likewise keep the last value a person chose, apart from the live one. If an automation loads preset 5, "last used" still means the preset the person picked. Saving preset 5 counts as picking it.

**Keep and undo.** `STORE.TEMPORARY` reports which device settings differ from their configured copy. A host can keep them, which makes them configured, or undo them.

**Exception.** The Bluetooth, AirPlay and Wi-Fi on/off controls still store their setting, because the wireless code runs from the stored record (section 3.4).

## 4. When device settings are saved

Only configured device settings and remembered values start a save. Temporary changes never do.

### 4.1 The setting

`Save changes`, stored on the device:

- **After a delay** (default): 1 to 60 seconds after the last change, default 3.
- **When silent**: the next time the audio stops.

### 4.2 Rules

The first rule that matches applies.

1. **Inside an existing mute.** If applying the change already muted the audio, the save happens in that same mute. This covers output pins and types, latency, active clock and input changes, input switching and preset loads made by a person. It is decided by whether a mute bracket was opened, not by a list of settings. The save follows a successful apply, so a refused change is never stored. Wiring edits are not saved here while a preset with its own wiring is active (section 5.5).
2. **Remembered values and limiter settings** wait for silence, whatever the setting says. People adjust both while listening, and a dip after every adjustment would get in the way.
3. **Everything else** follows the setting.

In delay mode each new change restarts the timer. If the audio goes silent first, the save happens then. There is no upper limit on the wait, on purpose: a client that writes a setting every second would otherwise cause a mute every few seconds.

Waiting affects only the save. Every change takes effect at once.

All pending changes are written together, so a run of edits costs one interruption. A save started by one change also stores anything that was waiting for silence.

### 4.3 What "silent" means

No enabled output has played a sample above -70 dBFS for 2 seconds. The level is measured at the outputs after volume and mute, so a muted device meets this by itself.

The same test covers "no audio is arriving". A stopped USB stream, a lost S/PDIF signal and a paused phone deliver no audio blocks, so no block is above the threshold. There is no separate test for it.

Further rules:

- The save also waits for 1 second without a new change, so editing during silence does not write on every step.
- The level test counts samples in the audio path, once per block, as `lm_silent_run` does in `limiter.c`. Polling the meters from the main loop would miss blocks.
- When the computer sleeps or suspends USB while USB is the active input, pending changes are written at once. Power may be about to go.
- The write still uses the normal fade, because audio can resume at any moment. A track that starts during the write loses its first moments.

-70 dBFS and 2 seconds are starting values. They need listening tests with a turntable or other noisy analogue source.

If a noisy source never drops below the threshold, the change stays pending and hosts keep showing it. The device does not force a save.

### 4.4 Save now, and forced saves

`STORE.SAVE_NOW` writes everything pending immediately, including changes that are waiting for silence. If audio is playing, this costs one brief dip. The device does the same before it enters the bootloader from any transport, and before the USB health reboot. A firmware update must not lose a change made two seconds earlier.

### 4.5 Grouped changes

Restoring a backup clears pins and bindings before it applies the new ones. An automatic save in the middle would store a half-configured device.

`STORE.SAVE_HOLD` solves this:

- `1` starts a hold. Nothing is saved, including under rule 1. The host repeats it to keep the hold alive.
- `0` ends the hold and saves everything in one write.
- `2` ends the hold and puts back the stored settings, which also undoes temporary changes. If the active preset has its own wiring, that comes from the stored preset.

If the host disappears for 10 seconds, the device acts as if it sent `2`. This replaces `CS.REVERT`, and it covers wiring as well as control surfaces.

### 4.6 If a saved change breaks the device

Today a reboot undoes a bad unsaved change. Automatic saving removes that safety net, so the firmware needs its own.

If the 8 second watchdog resets the device within 60 seconds of a device-settings save, the next boot uses the values from before that save, stores them as a new save, and reports it in `SAVE_STATE`. The earlier values are still in the log. The sequence number of the save and its age are kept in RAM that a watchdog reset does not clear. A deliberate reboot does not trigger this.

Saving a preset that has its own wiring is covered too. The previous version of the preset comes back from its undo copy.

This has limits. The watchdog starts after `core0_init()`, so a hang during startup is not covered, and pulling the power clears the RAM copy. Phase 2 looked at starting the watchdog earlier and left it where it is. The longest legitimate startup steps are not bounded well enough to put a reset behind them.

## 5. Presets

### 5.1 Saving

Saving a preset stays an explicit action and is written immediately. The device sets `preset dirty` when a preset-scoped value is configured or changed by hand, and clears it on save and load. An automatic change sets a separate `automatic sound change` flag, so automations never cause a prompt to save. It is a flag and not a comparison, so moving a slider away and back still counts as a change. Console keeps its own comparison for listing what changed.

If Console connects and the flag is already set, it says there are unsaved changes from earlier. It cannot list them.

**Save Preset stores what is playing**, automatic changes included (decided 2026-12-22). Before it does, Console warns and lists the automatic changes, for example "An automation turned on Loudness. This will be saved too." It knows them from the origin in each change notification, so it can name only the ones made while it was connected. For earlier ones it can say only that there are some. A preset saved from a button or macro shows no list.

### 5.2 Undo

There are 11 storage areas for 10 presets. A save writes to a spare area, then a log record points the preset at it. The previous version stays in its old area, so `STORE.PRESET_UNDO` can bring back the last saved-over or deleted preset. The undo lasts until the next save needs that area. Deleting a preset no longer erases flash.

Undo changes the stored preset. If that preset is active, the device reloads it.

### 5.3 Startup

"Last used" means last chosen by a person.

- **Startup preset**: last used, or a fixed one. New devices default to last used. Today's default is fixed, slot 1.
- **Startup volume**: last used, or a fixed level, for the master volume. Today's saved independent value is a fixed level under another name, and it migrates as one.

A fixed level protects against one hazard of "last used". If music plays for days without silence, a power cut restores an older and possibly louder volume.

### 5.4 Resets

- **Reset sound** returns the live sound to defaults and marks the preset as changed. Nothing is stored until the user saves. Wiring and limiters are untouched.
- **Erase** clears any combination of presets, device settings and wireless settings from flash, then reboots. It works over USB only and needs a confirmation value in the payload.

### 5.5 Presets with their own wiring

`Use its own wiring` is off by default. When it is on, the preset stores the whole wiring group and applies it on load. The group is every item under "Wiring" in section 3.1: output pins and types, PWM, I2S clocks and MCK, all input settings, and ADAT in and out. It is one group and not separate input and output halves, because both draw on the same pins and the I2S clock is shared.

Everything else in section 3.1 stays with the device. That includes the DAC mute pin, UART and I2C control, control surfaces, latency, limiters and decode settings.

- **Loading a preset without its own wiring returns to the device's wiring.** The result never depends on which preset was loaded before. An empty or deleted preset counts as one without.
- **While a preset with its own wiring is active, wiring edits belong to that preset.** They mark it as changed and are stored by Save Preset. They do not save themselves and they do not alter the device's wiring.
- **Turning the option on** starts from the wiring in use. **Turning it off** returns to the device's wiring at once. Both are stored by Save Preset.
- **Save Preset to another slot** copies the option and the wiring with it.
- **Order on load.** Wiring is applied first and the input is selected second, inside one mute.
- **Current input.** If the new wiring has the current input switched off and the preset does not select one, the device switches to USB. If the preset selects an input that is switched off, the input is switched on while in use, as today. That is not stored as a wiring edit.
- **Pin clashes** go through the pin validator that preset loads use today (`pin_restore_apply()`). Pins held by a device-owned function, such as a knob or UART control, must win over a preset's wiring. The device reports what it could not apply.
- **Clash fallback.** The validator may replace a clashing pin with a default or with the pin in use before the load. For preset wiring the fallback must be the device's wiring, or the result would depend on the previous preset. A replaced pin is never stored unless the user edits it.
- **If the wiring is the same** as what is running, loading the preset does not restart any output.

The device's own wiring stays in the log while a preset overrides it. No second copy in RAM is needed.

## 6. Storage

### 6.1 Flash map

Working down from the existing preset region, which does not move:

| Region | RP2040 | RP2350 | Notes |
|---|---|---|---|
| Old directory sector | 4 KB | 4 KB | Read once at migration, then left alone (section 8) |
| Preset areas 0 to 9 | 40 KB | 80 KB | Existing positions |
| Wireless sector | 4 KB | 4 KB | Existing position |
| Preset area 10 | 4 KB | 8 KB | New |
| Settings log, banks A and B | 128 KB | 128 KB | New, 16 sectors per bank |
| Preset area 11 | none | 8 KB | Added 2026-12-27, in place of area 9 |

The log starts 1.91 MB into the Pico W's 2.10 MB of flash and 3.96 MB into the Pico 2 W's 4.19 MB. Today's images are about 0.70 MB and 0.99 MB. A link-time check keeps the image below the log.

### 6.2 The log

A save appends one **commit** to the active bank, padded to a 256-byte page.

```
commit header (16 bytes): u32 magic, u32 sequence, u16 payload length, u16 flags, u32 CRC
records:                  u8 tag, u8 version, u16 length, payload
```

- A commit counts only if its CRC is good, so everything in one save lands or none of it does.
- At boot the firmware reads the bank from the start. The last valid record of each tag wins.
- The next write goes to the first page after which the rest of the bank is blank. A torn commit is skipped.
- Each write is read back and its CRC checked. Today only the first word is checked. A failure is retried once on the next page, then reported.
- Only records that changed are written.

**Tags** follow the groups in section 3.1. Records that must agree with each other, such as output pins and types, share a tag.

**Compatibility.** New fields go at the end of a record. A longer record is read as far as the firmware understands it, and missing fields take their defaults. `version` changes only when a layout cannot be extended, and an unknown version is treated as absent. Unknown tags are carried over by cleanup, so a downgrade and upgrade keeps them.

### 6.3 Cleanup

When the active bank is three quarters full, the firmware copies the current records into the blank bank. The new bank's header page is written last, so an interrupted copy is ignored. Cleanup waits for silence and never includes pending changes, which keeps the previous values available for section 4.6. If the bank fills completely first, cleanup runs at the next save.

The old bank is then erased one 4 KB sector at a time, each erase in silence, so no single interruption is longer than today's. At boot, a bank that is neither valid nor blank is erased the same way. If a cleanup is due before the other bank is blank, the remaining sectors are erased first.

**Lifespan.** Flash wears by erasing. A full set of settings is about 4.4 KB, or 18 pages, so a bank takes about 174 single-page saves between cleanups. The two banks take turns, which gives one erase per sector for about 348 saves. At the usual rating of 100,000 erases that is about 35 million saves, against about 100,000 directory writes today. These are estimates based on single-page saves.

128 KB was chosen on 2026-12-22. A larger log only adds to a lifespan that is already far beyond need, and it takes space from future firmware on the Pico W that is hard to reclaim.

### 6.4 Preset areas

A preset uses the same tagged records (section 6.7) behind a header with its preset number, a save sequence number, its name and a CRC. The new area is written and verified before the log record that points to it. A power cut at any point leaves the old version in place.

If the log is lost, the preset list is rebuilt from the headers, taking the newest valid area for each preset number. A deleted preset can reappear in that case, which is better than losing all of them.

Input-side and output-side sound data use separate tags. The shared speaker setup (section 10.1) can then move the output side to the device later without a new preset format.

On RP2350 every UF2 install erases the last flash sector, which is half of area 9 (chip erratum RP2350-E10). Since 2026-12-27 area 9 is never written, a preset found there moves at boot, and area 11 below the settings log keeps the count at eleven.

### 6.5 Write time

Most of today's 45 ms flash write is the sector erase. Appending needs no erase, so most device saves should take a few milliseconds of flash time. This has not been measured.

It shortens the silence but does not remove it. Every write keeps the full mute bracket, no buffer may be sized to play through it, and slot alignment rules are unchanged. `no_teardown_flash_completion_spec.md` covers the restart after the write and works with this design.

### 6.6 RAM

`dir_cache` (3,459 bytes on both platforms) goes away. Most of it duplicates live copies held elsewhere. Preset, input and board names have no other copy and need about 610 bytes while a rename waits to be saved. The index and save state need roughly 150 bytes, and the configured copies and remembered values about 120. Phase 1 saves 2,680 bytes on both platforms, measured on clean builds. Phase 2 adds the configured copies and remembered values.

### 6.7 One definition per setting

Today a sound setting is written out by hand in up to five places: the preset structure, the code that fills it, the code that applies it, and the same pair again for bulk transfers. Device settings add their own defaults, checks and conversions. Each copy can drift from the others.

The redesign has **one record table**. Each row describes one group of settings:

| Column | Purpose |
|---|---|
| Tag and scope | Where the record is stored: device, wiring, remembered or preset |
| Defaults | Used for a new device, a missing record, Reset Sound and Erase |
| Pack | Live settings to stored bytes |
| Check | Corrects or refuses bad values, for every source |
| Apply | Stored bytes to live settings, through the existing deferred-apply flags |

The log, presets, bulk transfers, resets, hold and discard, and the upgrade from old layouts all go through this table. None of them has its own list of fields.

**Records use the bulk layouts.** A stored record has the same bytes as the matching bulk section (`Wire...` in `bulk_params.h`), so one pack and one apply serve both. Per-channel sections store only the channels the board has, and the record length gives the count. By estimate a preset then takes about 2.4 KB of the RP2040's 4 KB area and under 6 KB of the RP2350's 8 KB. The bulk transfer still sends every section at its full size. Some bulk sections mix scopes, such as `WireInputConfig`, which holds the selected input as well as the input pins. Those are split in the wire version this redesign already introduces (section 7.4), so that each section maps to one record. Groups with no bulk section, such as control surfaces, use the same table with a layout of their own.

## 7. Protocol

### 7.1 Scope of each command

Every SET row in `vendor/pages/*.def` names the record it changes, or none. The scope (preset, device, wiring or remembered) comes from the record table (section 6.7), so it is stated once. The dispatcher combines it with the origin of the change (section 3.5) to set the dirty flag, start a save or do neither, and a host test fails if a row says neither. The limiter record is device scope with a "wait for silence" mark. The wiring scope counts as preset while the active preset has its own wiring and as device otherwise. This replaces per-handler bookkeeping, so a new command cannot forget to be saved. Values that do not pass through the dispatcher, such as the USB volume slider and deferred applies, call the same function directly. For deferred commands the mark is made when the change is applied, not when it is queued, so the origin has to be queued with the value.

The origin follows from the transport. `CTRL_SOURCE_GPIO` alone cannot separate a button from an automation, so an automatic run needs its own mark. Notifications get a new `ParamSource` value, `PARAM_SRC_AUTOMATION` = 12.

### 7.2 New commands

| Command | ID | Direction | Payload |
|---|---|---|---|
| `STORE.PRESET_UNDO` | 0x17 | GET, SET | GET: u8 kind (0 none, 1 save, 2 delete), u8 slot. SET: empty |
| `STORE.PRESET_RECALL` | 0x18 | GET, SET | u8 bits: 1 input, 2 listening volume, 4 master volume, 8 own wiring |
| `STORE.SAVE_POLICY` | 0x20 | GET, SET | u8 mode (0 delay, 1 silent), u8 seconds (1 to 60) |
| `STORE.SAVE_STATE` | 0x21 | GET | 16 bytes, below |
| `STORE.SAVE_NOW` | 0x22 | SET | Empty |
| `STORE.SAVE_HOLD` | 0x23 | SET | u8 0 save, 1 hold, 2 discard |
| `STORE.TEMPORARY` | 0x24 | GET, SET | GET: u16 limiter outputs, u8 bits (1 latency, 2 LG Sound Sync, 4 automation arm switch), u8 1 when an automation made any of them. SET: u8 1 keep all, 2 undo all |
| `STORE.RESET_SOUND` | 0x30 | SET | Empty. Takes over the ID of `FACTORY_RESET` |
| `STORE.ERASE` | 0x31 | SET, USB only | u8 bits (1 presets, 2 device, 4 wireless), u32 confirmation |
| `ROUTE.STARTUP_VOLUME` | 0x51 | GET, SET | u8 mode (0 last used, 1 fixed), f32 dB |

All of them are built.

`SAVE_STATE` holds u16 flags, u8 last result (0 or a preset error code), u8 seconds until the save (0xFF when it waits for silence, and at most 1 when the device is already silent), u32 saves since boot, u32 pending records (one bit per record number) and 4 reserved bytes. The layout is `SaveState` in `save_policy.h`.

| Flag | Meaning |
|---|---|
| 0x0001 | The preset has unsaved changes |
| 0x0002 | A device setting waits to be saved |
| 0x0004 | A remembered value waits to be saved |
| 0x0008 | What is left waits for silence |
| 0x0010 | A hold is active, or its discard is not finished |
| 0x0020 | The last write failed |
| 0x0040 | Settings were rolled back at boot |
| 0x0080 | The preset list was rebuilt at boot |
| 0x0100 | `STORE.TEMPORARY` has something to show |
| 0x0200 | An automation changed the sound |
| 0x0400 | The active preset has its own wiring |

A new notify event 0x18 carries the flags, the seconds and the last result whenever the flags change. It needs both a push function and a `notify_peek_next_for()` case, or it is dropped silently.

### 7.3 Removed commands

`STORE.OUTPUT_CONFIG_MODE`, `STORE.OUTPUT_CONFIG_SAVE`, `STORE.FACTORY_RESET`, `ROUTE.MASTER_VOLUME_MODE`, `ROUTE.MASTER_VOLUME_SAVE`, `ROUTE.MASTER_VOLUME_SAVED`, `CS.SAVE` and `CS.REVERT` are deleted with their handlers, flags and tests. `STORE.DIRECTORY` loses its last two bytes and becomes 5 bytes long. Four freed IDs are reused above (`STORE` 0x20, 0x21 and 0x30, `ROUTE` 0x51), so the `STORE`, `ROUTE` and `CS` page revisions must go up.

### 7.4 Bulk parameters

A bulk SET carries sound only by default. Bit 0 of the header's unused flags word makes it apply the device sections as well. Importing someone else's preset then cannot rewire the board, and a backup restore can still set everything. This holds for a preset with its own wiring too: importing it leaves the option off unless the user asks for the wiring. The preset options in the same block tell on a GET that the wiring belongs to the active preset, so a host does not mistake it for the device's. The wire version goes up to add the preset extras.

## 8. Upgrading and downgrading

On first boot with no valid log, the firmware reads the old directory and writes the first commit.

- **Wiring, limiters and decode settings** come from wherever the device would have booted from: the startup preset in With Preset mode, or the stored copy in Independent mode. The device comes up wired as it was.
- **Presets** stay where they are and are converted when next saved. In With Preset mode, the update compares each preset's wiring with the startup preset's and turns on `Use its own wiring` where they differ. In Independent mode the presets' wiring was never used, so the option stays off. Presets have no place for the extras until they are converted, so the log holds them until then.
- **LG Sound Sync** comes from the startup preset.
- **Startup preset** keeps its current setting. **Startup volume** becomes fixed at the stored value, or last used if the device was in With Preset mode.

**What is lost.** Limiter, decode and LG Sound Sync settings that differed between presets. Only the startup preset's survive. Console should back up the device before the update and list any presets where they differ. Different wiring is kept.

**Old layouts.** Devices update from several older versions, so the existing directory conversion code is still needed. It moves to its own file, builds its result in the flash stage and never grows again.

**Downgrading.** The old directory is never modified, so older firmware finds its settings as they were at the update. Presets saved since then may not load there. After upgrading again, the log is used and changes made under the old firmware's directory are ignored.

## 9. Console and other clients

- One status line for the device, such as "Saved", "Saving in 2 s" or "Waiting for silence", with **Save now**.
- The Settings save bar and the File menu's Save Master Volume and Save Output Configuration go away. **Undo** in the Settings window replaces Revert, using the values Console held before the edit.
- "Commit Parameters" becomes **Save Preset**, and "Factory Reset" becomes **Reset Sound**. **Erase Device** is separate and asks for confirmation.
- Quitting with device changes pending shows no prompt when a delayed save is due. When a limiter or other device setting is waiting for silence, Console offers Save now. A waiting volume never causes a prompt.
- Temporary device changes are shown beside the setting, for example "Limiter 3 changed by an automation", with **Keep** and **Undo**.
- Save Preset warns about automatic changes first (section 5.1).
- A backup is refused while temporary changes are present, because it would read live values that are not the stored ones.
- Backup and restore use `SAVE_HOLD` and the bulk device flag.
- Each preset gets the four extras as checkboxes.
- While a preset with its own wiring is active, the pin and input settings say "This preset uses its own wiring" and that changes are stored with Save Preset.
- A backup holds the device's wiring and the wiring of each preset that has its own. Backup already loads each preset in turn, so it reads the device's wiring while a preset without its own is loaded. If there is none, it turns the option off, reads the wiring and reloads the preset.

DSPi Link and the ESP32 front panel need checking against the removed commands and the shorter `STORE.DIRECTORY`. The front panel rejects any reply whose length it does not expect. It is a third-party project, so its author needs to hear about these changes before the release.

## 10. Further ideas

Undo, rollback after a crash, startup volume, saving on USB suspend and grouped changes came out of this review and are already in the design. The ideas below are not.

### 10.1 A shared speaker setup

For active speakers, the crossover, driver EQ, delays, output gains and routing describe the speaker and not the listening preference. Today every preset carries its own copy. Changing a crossover means editing up to 10 presets, and loading an empty preset sends full-range audio to outputs 1 and 2, which may be a tweeter.

A switch, "Use one speaker setup for all presets", would make the output side a device setting. Presets would then hold only input EQ, preamp and effects. An empty preset would be safe, because the crossover stays in place. Tagged records make this a change of where a record is stored. The hard part is deciding which side the matrix and each effect's output mask belong to, so it needs its own spec.

### 10.2 Resume unsaved sound edits

The device could store the unsaved sound during silence and restore it at the next start, still marked as unsaved. This would suit amplifiers switched off at the wall. It needs one more preset area and more flash writes. Worth doing if users ask for it.

### 10.3 Lock settings

A switch for installed systems under which changes work but are never saved, so a restart restores the installer's setup. It is a small addition, because it treats every change as temporary.

### 10.4 Automations that undo themselves

Today, reversing an automation takes a second one, such as "DTS stops, limiter off". The device now knows the configured value of each device setting, so an automation could offer "put it back when the condition ends". It is listed as future work in `automations_spec.md` section 11.1.

## 11. Implementation

### 11.1 Rules

- **One implementation of each job.** One record table (section 6.7), one function that decides when to save, one path that writes flash inside the mute bracket, and one checksum function. The wireless store keeps its own sector but uses the same write path and checksum.
- **Clear layers.** The log stores tagged bytes and knows nothing about settings. The record table knows settings and nothing about flash. The save rules decide when and nothing else. Each is its own source file, replacing the 6,153-line `flash_storage.c`:

| File | Job |
|---|---|
| `settings_log.c` | Append, read, clean up |
| `settings_records.c` | The record table |
| `save_policy.c` | Pending changes, silence, hold, Save now |
| `preset_store.c` | Preset areas, undo, the preset list |
| `settings_import.c` | Reading old layouts, and nothing else |
| `wiring_record.c` | The wiring as one record: defaults, check, pack, apply |
| `flash_write.c` | The one path that erases or programs flash |
| `flash_layout.h` | The flash map |
| `crc32.c` | The one checksum |

- **Replace, do not wrap.** Old code is deleted in the phase that replaces it, with its flags, structures, commands, tests and documentation. No phase ends with two systems doing the same job, and no compatibility layer is left for a later cleanup. The importer is the one place that knows old layouts. It converts them to records and never grows.
- **Refactor before adding.** If a feature needs something an existing function nearly does, that function is extended or split. It is not copied.
- **Platform differences stay in the table.** RP2040 and RP2350 differ in channel counts and in which records exist, not in separate code paths.
- **Extending must stay simple.** A new field in an existing group means adding it to the end of that group's structure, with its default, check, pack and apply in that group's row, and tagging its SET command. A new group means one new row. A field that hosts should also see in bulk transfers still raises the wire version, as today. Neither needs a new storage version, a migration or a change to the log, the save rules or the preset code. If a change does need one of those, the design is wrong and gets fixed first.
- **Tests enforce this.** The host tests walk the record table: every record must survive a pack, store, read and apply without change, its defaults must pass its own check, and every SET command must name a record or say none.

### 11.2 Phases

1. **Log and migration.** Add the log and the record table for device settings, replace `dir_cache` and keep today's commands and behaviour. This fixes the single-copy risk by itself. **Built 2026-12-23**, described in `current_architecture.md` "Settings Storage". The preset code moved out of the old storage file in phase 3. The wiring record has its own 43-byte layout, because the bulk transfer spreads the same fields over several sections.
2. **Device settings.** Scopes, origins, configured copies, save rules, silence detection, `SAVE_*` commands, rollback, and removal of the modes and old save commands. Console changes land with this phase. **Built 2026-12-23** in the firmware, described in `current_architecture.md` "Save Policy".
3. **Presets.** Preset and bulk code move to the record table. Tagged format, spare area, undo, extras including own wiring, device-held dirty flag, new resets. **Built 2026-12-23** in the firmware, described in `current_architecture.md` "Presets" and "Bulk Parameter Transfer". The build differs from the plan in four points.
   - While a preset has its own wiring, the device's wiring is kept in RAM as a second copy (44 bytes). Section 5.5 planned none.
   - The options of a preset are a stored record like the others, not bits in the area header.
   - A delete does not write flash itself. The changed list is stored by the ordinary save policy.
   - The notification shadow is the work image for loads, resets, conversions of old presets and saves, so none of them needs a buffer of its own.

All three phases ship together in v1.1.7-beta4, with the matching Console release. Each phase is built and tested on both boards before the next one starts, because every later phase depends on the log being right.

## 12. Tests

**On the host**, with the log code built against a simulated flash:

- Cut power at every page and erase step of a save, a cleanup, a preset save and a migration. The result must always be the complete old state or the complete new state.
- Read records that are longer, shorter, unknown and corrupt.
- Migrate captured directory images from each released version.
- Check that every SET row names a record or says none.
- Check that every device setting a control can reach has a configured copy.

**On both boards:**

- Boot after changing each device setting and pulling the power before, during and after the save.
- Volume and limiter changes during playback cause no dip and no save until silence, in both timing modes. Save now stores them at once.
- Each save rule, and each cell of the table in section 3.5, checked again after a restart.
- A temporary change to one limiter followed by a configured change to another. Only the second survives a restart.
- Keep and undo, and the same macro started by a button and by a trigger.
- Silence detection with digital silence, a paused stream, a noisy analogue source and quiet music.
- A hold that is completed, discarded and abandoned.
- Rollback after a forced watchdog reset, and no rollback after a deliberate reboot.
- Own wiring: every switch between presets with and without it, in both directions, ending on the expected pins and inputs, also after a restart. Include an empty preset, a deleted active preset, and a clash with a control's pin.
- An update from With Preset mode where some presets differ in outputs only, in inputs only, and not at all.
- Slot alignment and absence of clicks across every new write path, and across loads that change wiring.
- Flash time of a one-page save compared with today.
- Time to read a nearly full 64 KB bank at boot.
- Power cut partway through erasing the old bank.

**Results of the audit fixes, RP2350, 2026-12-24.** All pass. "Control" means the same test fails on firmware 7743a0b, from before the fixes.

- Tone, spatializer, upmixer and links survive a discarded save hold, an abandoned one, a restart into a preset with its own wiring, and switching own wiring off. Control: yes.
- A preset name saved with its preset survives a discarded hold and a restart. Control: yes.
- A commit that ends in blank-looking pages survives the next save and a restart. The commit was written into the log from outside. Control: yes.
- A 1.1.6 device left on I2S input keeps that input through the upgrade, and can select it again after USB and a restart.

**DSPi Console against the same board, 2026-12-24.** All pass:

- Saving, undo, clearing, own wiring, and import of a preset file. A file without tone or links leaves the tone and output links alone, and a restore resets them.
- A backup and a copy put the input and both volumes back, and Undo Save returns what the copy replaced.
- A full restore after erasing presets and device settings. A second backup equals the first.
- A restore cut short by a restart leaves each preset with the name that belongs to its sound.
- Erase Device stops when the board restarted while the dialog was open, and clears the undo history.
- Accented preset and channel names survive a reconnect.
- Number fields: visiting them sends nothing and leaves the preset saved, and typing sends the value.

Not run: RP2040.

**Results of preset area 11, RP2350, 2026-12-27.** All pass. Every install was a UF2 copied to the bootloader drive.

- Ten presets survive three installs, and area 9 is never written. Control: on 1.1.7 beta 4 (309cfdc) one install loses the preset held in area 9.
- A whole preset placed in area 9 moves to another area at the first boot. All ten load then, and again after another install.

The other fixes tested that day are in `current_architecture.md`, "Hardware Test of the Beta 4 Audit Fixes".

## 13. Hazards

- Never save a value that was queued but not applied.
- Records share the bulk layouts, so a bulk section may only grow at its end. Reordering or resizing its fields would break stored presets as well as hosts.
- Never save a device setting from its live value when it has a configured copy.
- Never write live wiring to the device's record while the active preset has its own. An input setting changed just before such a preset loads must be saved before the preset's wiring is applied.
- Compare wiring after filling in defaults. Old records use 0 for "unset" in several pin fields, so a byte comparison would find differences that are not there.
- A queued change must carry its origin. Preset loads, input switches and latency changes are applied later, when the automatic run may have ended.
- Reading a stored record reads flash, which is not possible during a write. Interrupt handlers that stay enabled during the write must not do it.
- Never erase the old bank before the new bank's header has been verified.
- Never write into the area holding the undo copy while another spare area is free.
- A bulk SET or preset load changes many values at once and must cause one save at most.

## 14. Decisions

**Made on 2026-12-22.** Wiring belongs to the device, with a per-preset option that covers outputs and inputs (section 5.5). Limiters, AC-3 and DTS decode settings and LG Sound Sync belong to the device, with no per-preset option. New devices start with the preset and volume a person last used, and a fixed preset or volume stays available (section 5.3). Save Preset includes automatic changes, with a warning (section 5.1). Volume and limiter saves always wait for silence, with Save now available (section 4.2). The whole redesign ships in v1.1.7-beta4, without the shared speaker setup (section 10.1), which is left for a later release.

Presets, bulk transfers and device settings share one record table, under the implementation rules in section 11.1.

No decisions are open. The silence level, the 2 second hold, flash write times and the RAM saving still need to be measured on hardware.
