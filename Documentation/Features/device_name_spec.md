# Device Name

*Last updated: 2026-12-24 (a discarded hold announces the restored name). Previously 2026-12-23 (the name goes live at once and saves itself). Previously 2026-11-16 (host interface on the paged protocol of firmware 1.1.7)*
*Status: implemented, HW-untested*
*Platforms: RP2040 + RP2350*

Users can give a board a name of its own, such as "Living room" or "Rack left". The board stores the name, so it keeps it wherever it is plugged in: any DSPi Link hub, or straight into any DSPi Console. Before this feature the name lived only in the hub's preferences, keyed by serial, and was lost when the board moved.

This is the board-level sibling of input source names (`input_source_names_spec.md`). It shares that feature's rules for length, storage and notification.

---

## 1. Model

- **One name per board.** It is device-global. Preset save, preset load and the sound reset leave it alone, as they do source names. Bulk params (`STORE.ALL_PARAMS`) do not carry it.
- **Empty means default.** An all-zero name means the user has not named the board. Each host supplies its own fallback (the Console shows "DSPi (serial)"; a hub uses its stored name or "DSPi" plus the serial tail, section 5).
- **Length.** Up to 31 bytes plus a NUL terminator, in a 32-byte field (`DEVICE_NAME_LEN`). Hosts should send printable ASCII, because the front panel font only covers characters 32-126.

## 2. Vendor commands

| Command | Page | Cmd | Dir | Address (`wValue`) | Size |
|---|---|---|---|---|---|
| `SYS.DEVICE_NAME` | 0x01 | 0x24 | GET, SET | none (0) | GET 32, SET 1-32 |

- **GET** returns 32 bytes, NUL-terminated. All zeros when the board is unnamed.
- **SET** takes 1-32 bytes of name. A payload whose first byte is NUL clears the name. Bytes past 31 are dropped.
- An empty or over-long SET payload STALLs with `VC_ERR_LENGTH`. A non-zero `wValue` STALLs either direction with `VC_ERR_ADDRESS`. The reason is readable from `SYS.LAST_RESULT` (see `../commands.md`).
- The command works over USB, UART and I2C through the paged dispatcher (`vc_dispatch()`).
- A GET issued after a SET returns the new name at once, even before the flash write.

### Detecting support

Every firmware that speaks the paged protocol (1.1.7 and later) has `SYS.DEVICE_NAME`. A host that gates features on the command table checks the command's GET bit in `SYS.PAGE_COMMANDS` for page 0x01. Firmware 1.1.6 and older does not answer the paged protocol at all (`vendor_command_overhaul_plan.md` section 5.14), so a host never sends this command to it.

## 3. Persistence

The name is a device setting with its own settings record, and saves itself after a change (see "Saving device settings" in `../commands.md`). A load forces a NUL into the last byte. Older firmware kept it in the preset directory (V25), and the first boot of newer firmware converts it.

## 4. Apply timing and notification

A SET takes effect at once. It is saved together with every other change that waits, so several renames in a row cost one interruption.

The firmware then pushes `NOTIFY_EVT_DEVICE_NAME` (0x10), in the same 40-byte layout as 0x0F with byte 4 zero:

```
[ver=2, evt=0x10, flags=0, seq, 0, param_src, 0, 0, name[32]]   // 40 bytes
```

The event does not wait for the save. It is also sent, with source `INTERNAL`, when a discarded save hold (`STORE.SAVE_HOLD`) puts back a stored name that differs. I2C clients have no notification consumer and must re-read.

## 5. DSPi Link hubs

The board is the single authority for its name on firmware that passes the probe. Hubs treat it like this:

- **Inventory.** The hub reads `SYS.DEVICE_NAME` while reading identity. The `name` in `device.list` is the board's name when set, else the hub-stored name, else the serial default. The hub applies that order every time a board comes online, not only on first sight.
- **Notify is the only writer.** On capable firmware the hub sets the registry name from `NOTIFY_EVT_DEVICE_NAME` and nothing else, so a rename from any source is seen: `device.rename`, a raw `SYS.DEVICE_NAME` SET through `cmd`, the hub's own local UI, a UART client or the front panel.
- **`device.rename`.** On capable firmware the hub writes `SYS.DEVICE_NAME` as the requesting session and replies `ok` once the board accepts the write. `device.changed` follows from the notify. A capable board that is not attached (offline within its grace window) answers `no_device`, because a stored name would be overridden by the board's own name when it returns. An unknown handle also answers `no_device`. The hub stores what the board can hold: it drops characters outside printable ASCII, closes the gaps they leave, trims the ends and caps the name at 31 characters, so "Café – Rack" becomes "Caf Rack". On old firmware the hub updates its stored name and emits `device.changed` itself, as before.
- **Probe at attach.** The hub reads `SYS.DEVICE_NAME` with the identity and retries once, so a transient miss does not treat a capable board as old firmware for the whole attachment.
- **One-time adoption.** A hub that already stored a name for a capable board that reports an empty name writes the stored name to the board once. The hub deletes its stored entry as soon as the board accepts that write, whenever it reads a non-empty name from the board, and on any 0x10 for that serial. Deleting on acceptance keeps adoption to one attempt even if the confirming notify is lost, so a later deliberate clear is never undone. The cost is that a directory write failing on the board loses the adopted name at the next reboot. The adoption write is an unrequested flash write with a brief output restart at attach time. It happens at most once per board per hub, and only for boards already named on that hub.

## 6. Front panel display

When no display page is current, the label line shows the board name instead of "DSPi", truncated to the panel width.

## 7. DSPi Console

- Probe support once per connection and read the name.
- The Global Parameters settings page has a "Device Name" field. Like the source-name fields, it drops unsupported characters and stops at 31 as you type, so the field never shows more than will be stored. Typing edits a draft that joins the Settings unsaved-changes bar, the same as source names. Save writes it, after any source names, in one burst of SETs.
- A `NOTIFY_EVT_DEVICE_NAME` for the connected board updates the cached name. A draft that now matches it no longer counts as unsaved.
- The device picker shows the board name for a locally connected board once it has been read. A board reached through a hub keeps the hub's inventory name, which on capable firmware is the board's own name.
- The field appears only on firmware that passes the probe. Remote boards rename through the same field, because the `SYS.DEVICE_NAME` SET travels through the hub's `cmd` passthrough and the hub learns the result from the notify.

## 8. Test coverage

`tools/dspi_test` checks a round trip, truncation of a 32-byte payload to 31 bytes, clearing with a leading NUL, a STALL on a non-zero wValue, and that the name survives a preset load. The flash write itself needs a power cycle on the bench.
