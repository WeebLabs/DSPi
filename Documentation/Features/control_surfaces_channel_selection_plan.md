# Control Surfaces: channels on the control, groups removed

*Last updated: 2026-12-21 (built in both repos, host-tested, not yet run on hardware). The rules in force are in `control_surfaces_spec.md` and `control_surfaces_macros_spec.md`.*

## Summary

A control stores the set of channels it acts on. Target groups are removed from the firmware, the Console and the protocol. Several channels on one control behave exactly as a group does today, so the fan-out engine stays and only the way it finds its members changes.

This replaces the untyped groups of `c7d0209` (firmware) and `c6e7b96` (Console). Neither is pushed or released, so caps v27 and directory V30 are redefined here and users see one settings conversion.

Device-side channel linking is out of scope and would need its own spec.

## Rules

- `target` and `CS_FLAG_GROUP` are replaced by `uint16_t targets`, a bit mask in the noun's own target space. For an output noun bit 0 is Out 1. For a DSP channel or band noun bit 0 is In 1.
- One bit set is a single target. Two or more use the fan-out engine.
- Channel and band nouns accept any number of bits. Aux nouns accept exactly one. Untargeted nouns require 0.
- Every selected channel must be valid for the noun and band. Nothing is skipped silently. The Console offers only channels that fit, so a crossover band offers outputs only.
- `LINK_ABS` and `GROUP_ALL` need two or more bits. They are renamed `CS_FLAG_MATCH_ABS` and `CS_FLAG_REQUIRE_ALL`.
- A targeted record with no channels is refused by a SET. One can exist only after migration, and it stays stored and idle until the user picks channels.
- All 16 bits are used on RP2350 for DSP channel nouns. A 17th channel would need another format change.

## Records

Field order changes so that every 16-bit field stays aligned.

| Record | Size | New layout |
|---|---|---|
| `CsBinding` | 24, unchanged | type, noun, action, flags, gpio[2], **targets**, event, index, base_bright, extras, value, step, range_min, range_max, on_delay, off_delay |
| `IrCommand` | 16, unchanged | noun, action, flags, index, **targets**, value, step, protocol, reserved, code |
| `CsMacroStep` | 12, unchanged | noun, action, flags, index, **targets**, value, step, pre_delay |
| `CsDisplayPage` | 4 to 24 | noun, index, **targets**, flags, **label[19]** |

## Custom page labels

- Every display page has an optional label of up to 18 characters, NUL terminated. All zero means the automatic label.
- The label replaces the whole title, channels and function together. It never replaces the value or the unit.
- Pop-ups use the label of the page they match. A pop-up with no matching page uses the automatic label.
- A label too long for its row is cut to fit, as slot names are now.
- The pages that write the title line themselves (Bluetooth Now Playing, Bluetooth Track and Wi-Fi Status) ignore the label, and the Console hides the field for them.

## Protocol

- `CS.GROUP` 0x40 is deleted with its handlers, pending slot, status tag, `CS_GROUP` address kind and `CS_STATUS_INVALID_GROUP`.
- `CS.CAPS` loses `max_groups` (52 to 51 bytes). `CS.EXT_STATUS` loses `max_groups`, `group_status` and its padding (24 to 12 bytes).
- **Five commands get new numbers and the old ones are deleted.** `BINDING` 0x20 to 0x23, `IR_CMD` 0x30 to 0x34, `MACRO` 0x50 to 0x53, `MACRO_STEP` 0x52 to 0x54, `DISPLAY_PAGE` 0x72 to 0x74. The first four keep their length, so an older host using the old number would be accepted and misread. With new numbers it gets the ordinary unknown-command answer.
- Caps stays at 27, redefined.

## Firmware work

1. **Engine** (`control_surfaces.c`). `cs_group_members()` returns `b->targets`. `cs_binding_grouped()` becomes a test for more than one bit. Delete the group table, status, resolver, SET path and re-validation after a group edit. Rename the remaining group functions to "multi" (the button gesture groups are unrelated and keep their names).
2. **Validation.** One function checks every set bit with `cs_noun_validate_target_ch()`. Bindings, IR commands, macro steps and display pages all use it.
3. **Aux dependencies.** The re-validation of controls that point at an aux slot compares the slot's bit.
4. **Display.** A page reads its lowest channel, as a grouped page does today. The page-value session key packs noun, targets and index into 32 bits (8 + 16 + 8). A pop-up matches a page on noun, targets and index.
5. **Automatic labels.** Used when a page has no custom label. A contiguous run is "Out1-4 Gain", a short list is "In1,2 Mute", every channel is "All Out Gain", and anything too long for the row is "5 ch Gain".
6. **Memory.** Removing the live table, its directory mirror and the pending SET saves about 620 bytes of RAM. The larger display pages cost about 640 back. No audio path code changes, so slot alignment is not involved.

## Migration (flash)

Existing layouts all embed the live record types, so those types are frozen first and every V8 to V29 snapshot is pointed at the frozen copies. The redefined V30 then converts bindings, IR commands, macros and display pages together. The config versions of all four go up by one.

| Stored entry | Becomes |
|---|---|
| Single target n | Bit n |
| Group whose kind matches the noun | The group's mask, already in the noun's space |
| Group that is empty, invalid or of the wrong kind | No channels, entry kept and idle |
| Entry on the output removed in V28 | Cleared, as today |
| Group containing the removed output | That bit dropped, and the entry cleared if nothing is left |

The removed-output step must run while the old channel count is still known, because DSP channel 16 on RP2350 does not fit the new mask.

A display page that showed a named group takes the label the user saw before, group name then function ("Subs Gain"), cut to 18 characters. Other group names are not carried over.

A bench board already flashed with a build of `c7d0209` holds the discarded V30 layout. Its directory must be erased or restored from a backup, because that layout never shipped.

## Console work

1. Replace the "Channel or Group" picker with a multi-select channel menu on bindings, IR commands, macro steps and display pages. Use the user's channel names, with All, None and stereo pair shortcuts.
2. Delete the Channel Groups page, drafts, resolver and commands.
3. Changing a control's function keeps the selected channels that still fit and drops the rest visibly.
4. Show "Match Channels Exactly" and "Require Every Channel" only when two or more channels are selected.
5. Flag a migrated control that has no channels.
6. Add a Label field to each display page, with the automatic label as its placeholder and an 18-character limit.
7. **Backups.** Records keep their length, so the backup's `capsVersion` decides how to read them. Below 27, records are converted with the same table as the flash migration, using the backup's own group list.

## Tests

- Host: migration of every table for each case above, on both channel counts. Validation of one, several, zero and invalid channels per target kind. Label formatting at each display width.
- Replace `tools/cs_group_test` with these.
- Console: record encoding, backup conversion, picker options per function and band.
- Update `dspi_test`, the golden scripts, the protocol registry and its generated docs, the groups and macros spec (which becomes a macros spec) and `current_architecture.md`.
- Hardware, when a board is available: a button, encoder, pot, LED, IR key, macro and display page, each on several channels, and an upgrade from 1.1.7-beta3 with groups configured.

## Order

1. Firmware records, engine and validation.
2. Flash migration and its host tests.
3. Protocol registry, tools and docs, then both platform builds.
4. Console, against the regenerated registry.

Firmware and Console must ship together. DSPi-Link still holds the old command numbers in its vendored registry and permission table, so it needs its own update before it can pass these commands.
