# User Presets Specification

*Last updated: 2026-12-23 (preset options, own wiring, undo and erase; safe saves; wire V41; storage sections rewritten). Previously 2026-12-23 (presets no longer carry wiring, limiter, AC-3, LG Sound Sync or master volume; `STORE.RESET_SOUND`; 5-byte directory; startup and names save themselves). Previously 2026-11-16 (vendor commands on the paged protocol of firmware 1.1.7; delete behavior, IO config mode and result codes corrected)*

## Overview

The DSPi firmware has 10 preset slots (0 to 9). A preset holds the complete sound, so a user can switch between audio configurations. Presets are stored in flash and survive a power cycle.

One slot is always active. A slot is either occupied (it holds a preset) or empty (it loads the factory defaults). Slot 0 has the default name "Default".

A startup setting decides which preset loads at power on. It is a fixed slot or the last used one.

Everything that is not the sound belongs to the device and saves itself. A preset can bring back four of those things when its options say so (see "What a Preset Holds").

## Concepts

### Preset Slot

A numbered place (0 to 9) for one preset. An empty slot can be loaded and gives the factory defaults.

### Active Slot

The slot that was last loaded or saved. It is always 0 to 9. A preset loaded by an automation becomes active, but it is not remembered for the next power on.

### Preset List

Kept with the device settings and not inside a preset:
- Which slots are occupied
- The name of each slot
- The startup setting
- Which slot was last active
- What the last save or delete replaced, for undo

### Channel Names

Per-channel user-configurable names stored in the live `channel_names[NUM_CHANNELS][PRESET_NAME_LEN]` global array. Each name is a 32-byte NUL-terminated ASCII string (max 31 visible characters).

**Storage lifecycle:**
- **Live state.** `ROUTE.CHANNEL_NAME` reads and writes one name. A change is immediate and is part of the sound, so it is lost at power off until the preset is saved.
- **Presets.** Every save stores the channel names and every load brings them back.
- **Bulk transfer.** The names are the `channel_names` section of `WireBulkParams`, in both directions.
- **Defaults.** An empty slot, a sound reset and a new device give the default names.

**Default names:**

| Channels | RP2040 | RP2350 |
|---|---|---|
| Inputs | `USB 1`, `USB 2` (channels 0 and 1) | `USB 1` to `USB 8` (channels 0 to 7) |
| Outputs | `SPDIF 1 L` to `SPDIF 2 R` (channels 2 to 5) | `SPDIF 1 L` to `SPDIF 4 R` (channels 8 to 15) |

A name that is still the default changes when the input or the output type is switched, for example to `I2S 1 L`.

### Startup Policy

Controls which preset loads on boot:

| Mode | Value | Behavior |
|------|-------|----------|
| Specified Default | 0 | Always loads the slot identified by `default_slot` |
| Last Active | 1 | Loads whichever slot was most recently loaded or saved |

The default mode on a new device is **Last Active** (Specified Default before 1.1.7-beta4). An upgraded device keeps its stored mode.

If the target slot is empty or damaged at boot, the device applies the factory defaults and keeps the slot selected.

At power on the device takes only the sound from the startup preset. The input and the volumes start as last used, even when the preset stores its own. If the preset has its own wiring, the device starts with its own and changes to the preset's a moment later.

### Slot Names vs Channel Names

These are two distinct naming systems:

| | Slot Names (Preset Names) | Channel Names |
|---|---|---|
| **What they name** | Preset slots (0-9) | Audio channels (0 to NUM_CHANNELS-1) |
| **Where stored** | With the device settings | In the preset |
| **Command** | `STORE.PRESET_NAME`, wValue=slot | `ROUTE.CHANNEL_NAME`, wValue=channel |
| **Persistence** | Saves itself after each SET | Live in RAM only; persisted via `STORE.PRESET_SAVE` |
| **Per-preset?** | No — slot names are global | Yes — each preset stores its own channel names |
| **Affected by delete** | Yes, the name is cleared | Only when the active slot is deleted |
| **Affected by load** | No | Yes — names change when a preset is loaded |
| **Affected by save** | No | Yes — current names are captured in the saved slot |
| **In bulk transfer** | No | Yes, section `channel_names` of `WireBulkParams` |
| **Max length** | 31 chars + NUL (32 bytes) | 31 chars + NUL (32 bytes) |

### Platform Constants

| Constant | RP2040 | RP2350 | Notes |
|----------|--------|--------|-------|
| `NUM_CHANNELS` | 6 | 16 | Inputs first, then outputs |
| `NUM_OUTPUT_CHANNELS` | 4 | 8 | Output channels only |
| `NUM_INPUT_CHANNELS` | 2 | 8 | Input channels only |
| `NUM_SPDIF_INSTANCES` | 2 | 4 | Stereo output slots |
| `NUM_PIN_OUTPUTS` | 2 | 4 | Output slots with a configurable pin |
| `MAX_BANDS` | 12 | 12 | EQ bands per channel |
| `PRESET_NAME_LEN` | 32 | 32 | Bytes per name (slot or channel) |
| `PRESET_SLOTS` | 10 | 10 | Number of preset slots |
| `PLATFORM_ID` | 0 | 1 | Used in `SYS.PLATFORM` and bulk params header |

**Determining platform at runtime:** Use `SYS.PLATFORM`, whose byte 0 is the platform (0=RP2040, 1=RP2350), or read `header.platform_id` / `header.num_channels` from a `STORE.ALL_PARAMS` response. The valid channel index range for `ROUTE.CHANNEL_NAME` is 0 to `header.num_channels - 1`.

## What a Preset Holds

Every preset holds the sound.

| Category | Settings |
|----------|-----------|
| EQ | Every band of every input and output, and the master bypass |
| Crossovers | Every crossover band of every output |
| Inputs | Preamp and delay of each input |
| Routing | Every matrix crosspoint (enabled, phase, gain) |
| Outputs | Enabled, mute, gain and delay of each output |
| Names and links | Channel names, channel links |
| Dynamics and tone | Loudness, volume leveller, Bass, Treble and Tilt |
| Effects | Crossfeed, psychoacoustic bass, subharmonic synthesizer, tube preamp, spatializer, and on RP2350 the upmixer |

**Options.** A preset can also store up to four things that belong to the device. `STORE.PRESET_RECALL` sets them, and all four are off by default.

| Bit | A load of this preset also brings back |
|---|---|
| `0x01` | The selected input |
| `0x02` | The listening volume (`ROUTE.USER_VOLUME`) |
| `0x04` | The master volume |
| `0x08` | The wiring: pins, output types, clocks and input switches |

A load never changes anything else. That covers the output limiter, the AC-3 decode settings, LG Sound Sync, the output latency, the DAC hardware mute, the control transports and Control Surfaces. These save themselves (see "Saving device settings" in `../commands.md`). The subharmonic solo and the user mute are never stored.

**Own wiring.** While the active preset has bit `0x08`, wiring commands change that preset's wiring. They need `STORE.PRESET_SAVE` to be kept, and the device's own wiring stays stored untouched. Flag `0x0400` of `STORE.SAVE_STATE` says so. Loading a preset without the bit, or clearing the bit, puts the device's wiring back. A pin that another function of the device uses falls back to the device's wiring.

## Vendor Commands

*Updated 2026-11-16 for the paged protocol of firmware 1.1.7. Firmware 1.1.6 used opcodes 0x90-0x9C and 0xA0-0xA1 for the same functions. The old to new mapping is in the host migration guide, `vendor_protocol_migration_guide.md`.*

All preset commands are on the `STORE` page (0x02) of the paged protocol (see `../commands.md`), except the channel names, which live on the `ROUTE` page (0x05) with the other per-channel settings. The page travels in the high byte of `wIndex` and the vendor interface (2) in the low byte, so a `STORE` request carries `wIndex` 0x0202 and a `ROUTE` request 0x0502. `bRequest` is the command number. `wValue` is the address (slot or channel) and is 0 for a command with no address. Bulk parameter transfer (`STORE.ALL_PARAMS`) is also documented here because it is closely related to the preset workflow.

### Command Summary

| Command | Page | Cmd | Dir | Address (`wValue`) | Size | Description |
|---|---|---|---|---|---|---|
| `STORE.PRESET_SAVE` | 0x02 | 0x10 | SET (zero-length) | slot 0-9 | SET 0 | Save the live state to a slot and make it active |
| `STORE.PRESET_LOAD` | 0x02 | 0x11 | SET (zero-length) | slot 0-9 | SET 0 | Load a slot. An empty slot loads the defaults |
| `STORE.PRESET_DELETE` | 0x02 | 0x12 | SET (zero-length) | slot 0-9 | SET 0 | Empty a slot |
| `STORE.PRESET_NAME` | 0x02 | 0x13 | GET, SET | slot 0-9 | GET 32, SET 1-32 | Slot name |
| `STORE.PRESET_ACTIVE` | 0x02 | 0x14 | GET | none (0) | GET 1 | Active slot index |
| `STORE.DIRECTORY` | 0x02 | 0x15 | GET | none (0) | GET 5 | Directory summary |
| `STORE.STARTUP` | 0x02 | 0x16 | GET, SET | none (0) | GET 2, SET 2 | Startup configuration |
| `STORE.PRESET_UNDO` | 0x02 | 0x17 | GET, SET (zero-length) | none (0) | GET 2, SET 0 | Undo the last save or delete |
| `STORE.PRESET_RECALL` | 0x02 | 0x18 | GET, SET | none (0) | GET 1, SET 1 | What the live preset stores besides the sound |
| `STORE.RESET_SOUND` | 0x02 | 0x30 | SET (zero-length) | none (0) | SET 0 | Reset the live sound to its defaults |
| `STORE.ERASE` | 0x02 | 0x31 | SET | none (0) | SET 5 | Erase what is stored and restart. USB only |
| `ROUTE.CHANNEL_NAME` | 0x05 | 0x31 | GET, SET | channel 0 to NUM_CHANNELS-1 | GET 32, SET 1-32 | Channel name |
| `STORE.ALL_PARAMS` | 0x02 | 0x40 | GET, SET | none (0) | GET 5692, SET 5692 | Complete live state (multi-packet). 5692 bytes at wire V41 |
| `STORE.ALL_PARAMS_CHUNK` | 0x02 | 0x41 | GET, SET | byte offset | GET var, SET var | The same state in pieces, USB only (see `bulk_params_chunking.md`) |

### Result Codes

Save, load, delete, undo and the sound reset are deferred. The SET is validated at once and queued. Requests run in the order they arrive, and up to 14 can wait. Several loads in a row collapse to the last one. ACK means the request passed validation and was queued (`VC_OK`). It does not mean the flash write or the load has finished. A rejected SET STALLs, and the reason is readable from `SYS.LAST_RESULT` (UART and I2C return the code in the response status byte).

| Code | Name | When |
|------|------|------|
| `0x00` | `VC_OK` | Accepted and queued |
| `0x12` | `VC_ERR_LENGTH` | A payload on a zero-length SET, an empty or over-long name, or a `STORE.STARTUP` payload other than 2 bytes |
| `0x13` | `VC_ERR_ADDRESS` | Slot index >= 10, channel index out of range, or a non-zero `wValue` on a command with no address |
| `0x14` | `VC_ERR_VALUE` | `STORE.STARTUP` mode above 1 or slot above 9, an unknown `STORE.PRESET_RECALL` bit, a bad `STORE.ERASE` payload |
| `0x17` | `VC_ERR_BUSY` | The queue is full, or `STORE.PRESET_RECALL` turns the wiring on while an earlier wiring change is still being made |
| `0x18` | `VC_ERR_STATE` | `STORE.PRESET_UNDO` with nothing to undo, or `STORE.PRESET_LOAD` of a damaged preset |

Firmware 1.1.6 returned the old `PRESET_*` status byte in an IN data stage instead. `PRESET_ERR_INVALID_SLOT` (0x01) is now `VC_ERR_ADDRESS`. A flash write that fails arises only later in the main loop, and byte 2 of `STORE.SAVE_STATE` then reads `PRESET_ERR_FLASH_WRITE` (0x04). A host that needs to confirm completion reads back (`STORE.DIRECTORY`, `STORE.PRESET_ACTIVE`, the parameters) or watches the notifications (`NOTIFY_EVT_PRESET_LOADED` followed by `NOTIFY_EVT_BULK_INVALIDATED` after a load).

---

### `STORE.PRESET_SAVE`

Save the current live DSP state into a preset slot.

**Transfer type:** Control OUT (Host to Device), zero-length
**bmRequestType:** `0x41` (Host-to-Device, Vendor, Interface)
**bRequest:** `0x10`
**wValue:** Slot index (0-9)
**wIndex:** `0x0202`
**wLength:** 0

**Response:** None. Success is the ACK of the status stage.

**Behavior:**
1. Validates the slot index (must be 0-9). A bad slot STALLs with `VC_ERR_ADDRESS`
2. Queues the save and ACKs
3. The main loop fades the outputs down and writes the live sound, the options and what the options name to a free area in flash
4. Reads the new version back and checks it
5. Points the slot at the new version, marks it occupied and active, and stores the list together with every device setting that waits to be saved
6. Restarts the outputs together and fades them up

**Notes:**
- Saving to an occupied slot replaces it without confirmation. `STORE.PRESET_UNDO` brings the old version back
- The old version is not touched until the new one is verified, so a power cut during a save loses nothing
- The slot name is NOT affected by save (names are managed separately)
- If the slot previously had a name, the name is preserved
- The audio is muted for the write, which takes about 45 ms on RP2040 and about twice that on RP2350

**Example (C/libusb):**
```c
int ret = libusb_control_transfer(handle,
    0x41,       // bmRequestType: OUT, Vendor, Interface
    0x10,       // bRequest: STORE.PRESET_SAVE
    slot,       // wValue: slot index (0-9)
    0x0202,     // wIndex: page STORE, vendor interface 2
    NULL,       // no data
    0,          // wLength: zero-length SET
    1000);      // timeout ms
if (ret == 0) {
    // Save accepted and queued
}
```

---

### `STORE.PRESET_LOAD`

Load a preset slot into the live DSP state.

**Transfer type:** Control OUT, zero-length
**bmRequestType:** `0x41`
**bRequest:** `0x11`
**wValue:** Slot index (0-9)
**wIndex:** `0x0202`
**wLength:** 0

**Response:** None. Success is the ACK of the status stage.

**Behavior:**
1. Validates the slot index. A bad slot STALLs with `VC_ERR_ADDRESS`
2. Queues the load and ACKs. The main loop then does the rest
3. Fades the outputs down
4. An occupied slot is read and checked. A setting the stored preset does not know, because older firmware saved it, gets its default
5. An empty slot gives the factory defaults
6. Applies the sound, then whatever the preset's options name
7. Recalculates all filters and delays and clears the delay lines
8. Makes the slot active, which is remembered without a save
9. Restarts all outputs together and fades them up. The device pushes `NOTIFY_EVT_PRESET_LOADED` then `NOTIFY_EVT_BULK_INVALIDATED`

**Notes:**
- Without option `0x01` the input stays as it is. It changes to USB only if a change of wiring switched the current input off
- A damaged preset changes nothing
- The host should read the parameters again after a load

**Example (C/libusb):**
```c
int ret = libusb_control_transfer(handle, 0x41, 0x11, slot, 0x0202, NULL, 0, 1000);
if (ret == 0) {
    // Load queued - refresh UI by reading back parameters once it completes
}
```

---

### `STORE.PRESET_DELETE`

Empty a preset slot.

**Transfer type:** Control OUT, zero-length
**bmRequestType:** `0x41`
**bRequest:** `0x12`
**wValue:** Slot index (0-9)
**wIndex:** `0x0202`
**wLength:** 0

**Response:** None. Success is the ACK of the status stage. A bad slot STALLs with `VC_ERR_ADDRESS`.

**Behavior:**
1. Marks the slot empty and clears its name. The list saves itself like a device setting
2. If the slot is the active one, it stays selected and the live sound returns to the factory defaults. Device settings stay as they are
3. Deleting any other slot leaves the live state alone

**Notes:**
- The stored data stays in flash until the space is needed, so `STORE.PRESET_UNDO` can bring the preset back with its name
- Deleting an empty slot succeeds and clears its name

---

### `STORE.PRESET_UNDO`

Undo the last save or delete.

**GET** (`bRequest` `0x17`, `wIndex` `0x0202`, `wLength` 2) says what can be undone.

| Offset | Field | Description |
|--------|-------|-------------|
| 0 | kind | 0 nothing, 1 a save, 2 a delete |
| 1 | slot | The slot it would change |

**SET** (`bRequest` `0x17`, `wLength` 0) undoes it.

- After a delete, the preset and its name return.
- After a save over an occupied slot, the version before it returns. The name is not changed, because a save does not change it.
- After a save into an empty slot, the slot is empty again. If it is the active one, the sound plays on and counts as unsaved.
- If the slot is active and has an older version, that version is loaded at once, like a preset load.

There is one step. It survives a power cycle, and the next save or delete replaces it.

---

### `STORE.PRESET_RECALL`

Read or set the options of the live preset. `bRequest` is `0x18`, `wIndex` is `0x0202`, and the payload is one byte with the bits in "What a Preset Holds".

- A SET marks the preset as changed. `STORE.PRESET_SAVE` stores the options with the values that are live then.
- Setting bit `0x08` makes the current wiring the preset's own. Clearing it puts the device's wiring back at once, under a mute.

---

### `STORE.ERASE`

Erase what is stored and restart the device. USB only. It cannot be undone. `bRequest` is `0x31`, `wIndex` is `0x0202`, `wLength` is 5.

| Offset | Size | Field | Description |
|--------|------|-------|-------------|
| 0 | 1 | what | Bit 0 presets, bit 1 device settings, bit 2 wireless settings and pairings |
| 1 | 4 | confirm | `0x45524153`, little-endian |

Erasing the device settings keeps the presets, and erasing the presets keeps the device settings. The device answers, then erases and restarts about 100 ms later.

---

### `STORE.PRESET_NAME` GET

Get the 32-byte name of a preset slot.

**Transfer type:** Control IN
**bmRequestType:** `0xC1`
**bRequest:** `0x13`
**wValue:** Slot index (0-9)
**wIndex:** `0x0202`
**wLength:** 32

**Response:** 32 bytes, NUL-terminated ASCII string.

**Notes:**
- Empty/unnamed slots return 32 zero bytes
- Names can be set before the slot is occupied (i.e., you can name a slot before saving to it)
- Maximum name length is 31 characters (the 32nd byte is always NUL)
- STALLs with `VC_ERR_ADDRESS` if the slot index is invalid

**Example (C/libusb):**
```c
char name[32];
int ret = libusb_control_transfer(handle, 0xC1, 0x13, slot, 0x0202,
                                   (uint8_t*)name, 32, 1000);
if (ret == 32) {
    printf("Slot %d: %s\n", slot, name);
}
```

---

### `STORE.PRESET_NAME` SET

Set the name of a preset slot.

**Transfer type:** Control OUT (Host to Device)
**bmRequestType:** `0x41` (Host-to-Device, Vendor, Interface)
**bRequest:** `0x13`
**wValue:** Slot index (0-9)
**wIndex:** `0x0202`
**wLength:** 1-32 (32 recommended)

**Payload:** 1 to 32 bytes of NUL-terminated ASCII. The firmware copies up to 31 characters and ensures NUL termination. An empty or longer payload STALLs with `VC_ERR_LENGTH`, and a bad slot with `VC_ERR_ADDRESS`.

> **Important:** Send exactly 32 bytes with `wLength = 32`, zero-padded after the NUL terminator. Short transfers have caused USB disconnect and device reset on some host controllers.

**Behavior:**
1. Stages the name and ACKs
2. The name takes effect at once and saves itself
3. The slot does not need to be occupied

**Notes:**
- To clear a name, send a 32-byte buffer containing a single NUL byte followed by 31 zero bytes
- Names are device settings, not part of the preset slot itself

**Example (C/libusb):**
```c
char buf[32] = {0};
strncpy(buf, "Living Room EQ", 31);
libusb_control_transfer(handle,
    0x41,                      // bmRequestType: OUT, Vendor, Interface
    0x13,                      // bRequest: STORE.PRESET_NAME
    slot,                      // wValue: slot index
    0x0202,                    // wIndex: page STORE, vendor interface 2
    (uint8_t*)buf,             // data: 32-byte zero-padded name
    32,                        // wLength: 32 (PRESET_NAME_LEN)
    1000);
```

---

### `STORE.DIRECTORY`

Get a summary of the entire preset directory.

**Transfer type:** Control IN
**bmRequestType:** `0xC1`
**bRequest:** `0x15`
**wValue:** 0
**wIndex:** `0x0202`
**wLength:** 5 (a shorter request gets the leading bytes)

**Response:** 5 bytes:

| Offset | Size | Field | Description |
|--------|------|-------|-------------|
| 0 | 2 | `slot_occupied` | Little-endian uint16 bitmask (bit 0 = slot 0, ..., bit 9 = slot 9) |
| 2 | 1 | `startup_mode` | 0 = specified default, 1 = last active |
| 3 | 1 | `default_slot` | Slot loaded in "specified default" mode (0-9) |
| 4 | 1 | `last_active` | Last loaded/saved slot (always 0-9) |

**Notes:**
- This is the most efficient way to query the overall state of the preset system
- Use this on application startup to populate the preset list UI
- Follow up with `STORE.PRESET_NAME` for each occupied slot to get names

**Example (C/libusb):**
```c
uint8_t dir[5];
libusb_control_transfer(handle, 0xC1, 0x15, 0, 0x0202, dir, 5, 1000);

uint16_t occupied = dir[0] | (dir[1] << 8);
for (int i = 0; i < 10; i++) {
    if (occupied & (1 << i)) {
        printf("Slot %d: occupied\n", i);
    }
}
printf("Startup mode: %s\n", dir[2] ? "last active" : "specified default");
printf("Default slot: %d\n", dir[3]);
printf("Last active: %d\n", dir[4]);
```

---

### `STORE.STARTUP` SET

Configure the startup behavior.

**Transfer type:** Control OUT
**bmRequestType:** `0x41`
**bRequest:** `0x16`
**wValue:** 0
**wIndex:** `0x0202`
**wLength:** 2

**Payload:** 2 bytes:

| Offset | Size | Field | Description |
|--------|------|-------|-------------|
| 0 | 1 | `startup_mode` | 0 = specified default, 1 = last active |
| 1 | 1 | `default_slot` | Slot to load in "specified default" mode (0-9) |

**Behavior:**
1. Validates both values. A mode above 1 or a slot above 9 STALLs with `VC_ERR_VALUE`, and a payload other than 2 bytes with `VC_ERR_LENGTH`
2. Stores the values, which save themselves

**Notes:**
- The `default_slot` value is always stored, even when `startup_mode` is "last active"
- Setting `startup_mode = 0` and `default_slot = 3` means: "always boot with slot 3"
- Setting `startup_mode = 1` means: "boot with whatever was last used"
- **Default behavior** on a fresh device: `startup_mode = 1` (last active), which starts with slot 0

---

### `STORE.STARTUP` GET

Get the current startup configuration.

**Transfer type:** Control IN
**bmRequestType:** `0xC1`
**bRequest:** `0x16`
**wValue:** 0
**wIndex:** `0x0202`
**wLength:** 2

**Response:** 2 bytes, the same layout as the SET payload:

| Offset | Size | Field |
|--------|------|-------|
| 0 | 1 | `startup_mode` |
| 1 | 1 | `default_slot` |

The last active slot, which firmware 1.1.6 appended as a third byte, is byte 4 of `STORE.DIRECTORY`.

---

### `STORE.PRESET_ACTIVE`

Get the index of the currently active preset slot.

**Transfer type:** Control IN
**bmRequestType:** `0xC1`
**bRequest:** `0x14`
**wValue:** 0
**wIndex:** `0x0202`
**wLength:** 1

**Response:** 1 byte: slot index (always 0-9).

**Notes:**
- A preset is always active. This never returns `0xFF`
- The active slot is updated whenever a preset is saved or loaded
- If the active slot is deleted, it remains selected (the slot is now unconfigured and will load factory defaults)

---

### `ROUTE.CHANNEL_NAME` SET

Set the user-configurable name of a channel.

**Transfer type:** Control OUT (Host to Device)
**bmRequestType:** `0x41` (Host-to-Device, Vendor, Interface)
**bRequest:** `0x31`
**wValue:** Channel index (0 to NUM_CHANNELS-1)
**wIndex:** `0x0502` (page ROUTE)
**wLength:** 1-32 (32 recommended)

**Payload:** 1 to 32 bytes of NUL-terminated ASCII. The firmware copies up to 31 characters and ensures NUL termination. An empty or longer payload STALLs with `VC_ERR_LENGTH`, and a bad channel with `VC_ERR_ADDRESS`. Firmware 1.1.6 accepted up to 64 bytes and ignored a bad channel.

> **Important:** Send exactly 32 bytes with `wLength = 32`, zero-padded after the NUL terminator. Short transfers (e.g., sending only `strlen(name) + 1` bytes) have caused USB disconnect and device reset on some host controllers (particularly certain xHCI implementations). This matches the fixed-size convention used by `STORE.PRESET_NAME`.

**Behavior:**
1. The dispatcher validates the channel index and the payload length
2. Clears the existing name and copies the new name into `channel_names[ch]`
3. The name is stored in the live global array (not directly in flash)
4. To persist, save the current state to a preset slot with `STORE.PRESET_SAVE`

The default names are listed under "Channel Names".

**Example (C/libusb):**
```c
// Always send a fixed 32-byte zero-padded buffer
char buf[32] = {0};
strncpy(buf, "Front Left", 31);
libusb_control_transfer(handle,
    0x41,                      // bmRequestType: OUT, Vendor, Interface
    0x31,                      // bRequest: ROUTE.CHANNEL_NAME
    channel,                   // wValue: channel index
    0x0502,                    // wIndex: page ROUTE, vendor interface 2
    (uint8_t*)buf,             // data: 32-byte zero-padded name
    32,                        // wLength: 32 (PRESET_NAME_LEN)
    1000);
```

---

### `ROUTE.CHANNEL_NAME` GET

Get the 32-byte name of a channel.

**Transfer type:** Control IN
**bmRequestType:** `0xC1`
**bRequest:** `0x31`
**wValue:** Channel index (0 to NUM_CHANNELS-1)
**wIndex:** `0x0502`
**wLength:** 32

**Response:** 32 bytes, NUL-terminated ASCII string. A bad channel STALLs with `VC_ERR_ADDRESS`.

**Example (C/libusb):**
```c
char name[32];
int ret = libusb_control_transfer(handle, 0xC1, 0x31, channel, 0x0502,
                                   (uint8_t*)name, 32, 1000);
if (ret == 32) {
    printf("Channel %d: %s\n", channel, name);
}
```

---

### `STORE.ALL_PARAMS` GET

Read the complete live DSP state in a single transfer. This is a multi-packet USB control transfer on EP0 (NOT a bulk endpoint transfer).

**Transfer type:** Control IN (multi-packet, 64 bytes per packet)
**bmRequestType:** `0xC1` (Device-to-Host, Vendor, Interface)
**bRequest:** `0x40`
**wValue:** 0
**wIndex:** `0x0202`
**wLength:** `sizeof(WireBulkParams)` (5692 at wire V41)

**Response:** the `WireBulkParams` structure. `../commands.md` section 19 has the whole layout, and `firmware/DSPi/bulk_params.h` defines it. The sound comes first, and the device part starts at offset 5472. Channel names are at offset 4336, 16 entries of 32 bytes.

**Notes:**
- All multi-byte fields are little-endian. All float fields are IEEE 754 single-precision at 4-byte-aligned offsets.
- Arrays have the RP2350 sizes (16 channels, 8 inputs, 8 outputs) on both platforms. Entries beyond the platform's actual count are zero-padded. Use `header.num_channels` and `header.num_output_channels` to determine valid entries.
- The device part is always included in a GET.
- This is the preferred method for reading back parameters after a preset load or on app startup.
- Windows hosts cannot move more than 4096 bytes in one control transfer and use `STORE.ALL_PARAMS_CHUNK` (see `bulk_params_chunking.md`).

**Example (C/libusb):**
```c
uint8_t buf[sizeof(WireBulkParams)];
int ret = libusb_control_transfer(handle,
    0xC1,       // bmRequestType: IN, Vendor, Interface
    0x40,       // bRequest: STORE.ALL_PARAMS
    0,          // wValue
    0x0202,     // wIndex: page STORE, vendor interface 2
    buf,        // data
    sizeof(buf),// wLength
    5000);      // timeout ms (longer for multi-packet)
if (ret == (int)sizeof(buf)) {
    WireBulkParams *params = (WireBulkParams *)buf;
    // Parse params->header, params->loudness, params->eq, params->channel_names, etc.
}
```

---

### `STORE.ALL_PARAMS` SET

Apply a complete DSP state in a single transfer. This is a multi-packet USB control transfer on EP0 (NOT a bulk endpoint transfer).

**Transfer type:** Control OUT (multi-packet, 64 bytes per packet)
**bmRequestType:** `0x41` (Host-to-Device, Vendor, Interface)
**bRequest:** `0x40`
**wValue:** 0
**wIndex:** `0x0202`
**wLength:** `sizeof(WireBulkParams)` (5692 at wire V41, must match exactly)

**Payload:** `WireBulkParams` structure (same layout as the GET response above).

**Behavior:**
1. A `wLength` other than `sizeof(WireBulkParams)` STALLs at SETUP with `VC_ERR_LENGTH`
2. Firmware receives all packets into the bulk buffer under the shared bulk lock. A lock held by another transport STALLs with `VC_ERR_BUSY`
3. The header is checked before the status stage: `format_version`, `platform_id`, `num_channels`, `num_input_channels`, `num_output_channels`, `payload_length`. A mismatch STALLs the status stage with `VC_ERR_VALUE` and nothing is applied
4. On success `bulk_params_pending` is set and the status stage is ACKed
5. The main loop fades the outputs down and applies the sound
6. With `WIRE_FLAG_DEVICE` (bit 0) set in the header flags, it also applies the device part: preset options, wiring, input, both volumes, LG Sound Sync, DAC mute, limiter and AC-3 settings
7. It recalculates all filters and delays, restarts the outputs together and fades them up

**Notes:**
- The `platform_id` field must match the device's platform (RP2040=0, RP2350=1)
- The `num_channels` and `num_output_channels` fields must match the device's configuration
- Without the device flag only the sound changes. A backup restore sets it, an imported preset does not
- Most floats are stored as sent, without the finite-value checks of the single-parameter commands. A non-finite gain in the matrix, an output or a preamp keeps the live value
- This command does NOT save the sound to flash. Device settings it changes save themselves. To store the sound, read `STORE.PRESET_ACTIVE` and follow with `STORE.PRESET_SAVE` to that slot. The 1.1.6 save-params opcode (0x51) is retired
- This command does NOT change the active preset slot

**Example (C/libusb):**
```c
// Assume 'params' is a previously captured WireBulkParams
int ret = libusb_control_transfer(handle,
    0x41,                       // bmRequestType: OUT, Vendor, Interface
    0x40,                       // bRequest: STORE.ALL_PARAMS
    0,                          // wValue
    0x0202,                     // wIndex: page STORE, vendor interface 2
    (uint8_t*)&params,          // data
    sizeof(WireBulkParams),     // wLength: must be exact
    5000);                      // timeout ms
if (ret == sizeof(WireBulkParams)) {
    // Transfer accepted. NOTIFY_EVT_BULK_INVALIDATED says when it is applied
}
```

---

## Retired and Replaced Commands

Earlier firmware had flash storage commands outside the preset set. Firmware 1.1.7 maps them as follows.

| 1.1.6 opcode | 1.1.7 | Behavior |
|---------------|------|--------------|
| `0x51` (save params) | Retired | Read `STORE.PRESET_ACTIVE`, then `STORE.PRESET_SAVE` to that slot |
| `0x52` (save IO config) | Retired | Wiring saves itself |
| `0x53` | `STORE.RESET_SOUND` | Resets the live sound to its defaults. Device settings and the active slot stay as they are. Does NOT erase any preset slots |

## Firmware Upgrade

Presets saved by firmware 1.1.x load without any action by the user. A preset keeps its old form in flash until it is saved again, and `STORE.PRESET_SAVE` then stores it in the new one.

- Presets from firmware before 1.1.7-beta4 have the input and listening volume options on, because those presets always recalled them.
- If that device let presets carry the master volume, that option is on too. The same goes for the wiring, but only for a preset whose wiring differs from the device's.
- Settings that did not exist when the preset was saved get their defaults.
- Presets from before the unified channel model (slot version 21) are not read. Their slots count as empty.

A host must send the wire version the device reports. There is no conversion of an older `WireBulkParams`. A backup file of an older version has to be converted by the host.

## Application Integration Patterns

### Initialization Flow

When a host application connects to the device:

```
1. STORE.DIRECTORY             -> Get occupied bitmask + startup config
2. For each occupied slot:
   STORE.PRESET_NAME           -> Get the slot's name
3. STORE.PRESET_ACTIVE         -> Determine which slot is currently loaded
4. STORE.ALL_PARAMS (GET)      -> Read all DSP parameters + channel names
                                  in one transfer (5692 bytes at wire V41)
5. Parse params->channel_names.names[] to populate channel label UI
6. Display the preset list with the active slot highlighted
```

**Note:** Channel names are included in the bulk parameter response. There is no need to issue separate `ROUTE.CHANNEL_NAME` calls during initialization, because the bulk transfer provides all names in one shot.

### Saving the Current Configuration

```
1. (Optional) STORE.PRESET_NAME    -> Set a descriptive name for the target slot
2. STORE.PRESET_SAVE               -> Save live state to the slot
3. Update UI to show the slot as occupied
```

### Loading a Preset

```
1. STORE.PRESET_LOAD               -> Load the slot (firmware handles mute)
2. Wait for NOTIFY_EVT_BULK_INVALIDATED, or poll STORE.PRESET_ACTIVE
3. Read back all parameter values + channel names to update UI:
   - STORE.ALL_PARAMS (GET)        -> Single transfer (preferred)
     Includes channel names in params->channel_names.names[]
   OR read individually:
   - ROUTE.PREAMP (for each input channel)
   - FILTER.EQ_BYPASS
   - FILTER.BAND (for each channel/band)
   - DYN.LOUDNESS_ENABLE, DYN.LOUDNESS_REF, DYN.LOUDNESS_INTENSITY
   - FX.CROSSFEED_ENABLE, FX.CROSSFEED_PRESET, etc.
   - ROUTE.MATRIX_ROUTE (for each crosspoint)
   - ROUTE.OUTPUT_ENABLE/_GAIN/_MUTE/_DELAY (for each output)
   - ROUTE.CHANNEL_NAME (for each channel)
```

### Managing Startup Behavior

```
// Set a specific default preset
STORE.STARTUP SET with [mode=0, default_slot=3]
// The device will always load slot 3 on boot

// Use "last active" mode
STORE.STARTUP SET with [mode=1, default_slot=0]
// The device will load whatever was last used
// A deleted slot stays the last used one and starts with the defaults
```

### Copying a Preset

There is no dedicated copy command. To copy preset A to preset B:

```
1. STORE.PRESET_LOAD slot=A      -> Load slot A into live state
2. STORE.PRESET_SAVE slot=B      -> Save live state to slot B
3. STORE.PRESET_NAME slot=B      -> Optionally set a new name for the copy
4. STORE.PRESET_LOAD slot=A      -> Load slot A again to restore it as active
```

### Renaming a Preset

```
STORE.PRESET_NAME SET with slot index and new name
// No need to load or save the preset; the name saves itself
```

### Renaming a Channel

```
1. ROUTE.CHANNEL_NAME SET with channel index and 32-byte zero-padded name
2. Update channel label in UI
3. (Optional) STORE.PRESET_SAVE to persist the name change in the active slot
```

**Notes:**
- Channel names live in RAM and are NOT automatically written to flash
- To persist, the host must explicitly save the active preset after renaming
- To reset a channel to its default name, send the default string (e.g., "SPDIF 1 L") or load a preset that has default names
- Channel names are per-preset: loading a different preset may change the names
- All names can be read/written in one shot via `STORE.ALL_PARAMS` GET / SET

### Complete Channel Name Workflow Example

```c
// wIndex carries the page: STORE = 0x0202, ROUTE = 0x0502.
// === 1. Read all channel names (via bulk params) ===
uint8_t buf[sizeof(WireBulkParams)];
int ret = libusb_control_transfer(handle, 0xC1, 0x40, 0, 0x0202, buf, sizeof(buf), 5000);
if (ret == (int)sizeof(buf)) {
    WireBulkParams *params = (WireBulkParams *)buf;
    int num_ch = params->header.num_channels;
    for (int ch = 0; ch < num_ch; ch++) {
        update_channel_label(ch, params->channel_names.names[ch]);
    }
}

// === 2. Read a single channel name ===
char name[32];
ret = libusb_control_transfer(handle, 0xC1, 0x31, /*channel=*/2, 0x0502,
                               (uint8_t*)name, 32, 1000);   // ROUTE.CHANNEL_NAME
// On RP2040 channel 2 is the first output: "SPDIF 1 L" or a user-set name

// === 3. Rename a channel (always send fixed 32-byte buffer) ===
char new_name[32] = {0};
strncpy(new_name, "Front Left", 31);
libusb_control_transfer(handle, 0x41, 0x31, /*channel=*/2, 0x0502,
                         (uint8_t*)new_name, 32, 1000);     // ROUTE.CHANNEL_NAME
// Name is now live but NOT persisted to flash

// === 4. Persist by saving to the active preset ===
uint8_t active_slot = 0;
libusb_control_transfer(handle, 0xC1, 0x14, 0, 0x0202, &active_slot, 1, 1000);  // STORE.PRESET_ACTIVE
libusb_control_transfer(handle, 0x41, 0x10, active_slot, 0x0202, NULL, 0, 1000); // STORE.PRESET_SAVE
// Channel names are saved in the preset slot once the main loop runs the save

// === 5. After loading a different preset, re-read names ===
libusb_control_transfer(handle, 0x41, 0x11, /*slot=*/3, 0x0202, NULL, 0, 1000); // STORE.PRESET_LOAD
// Wait for NOTIFY_EVT_BULK_INVALIDATED
// Read back. Channel names may have changed
ret = libusb_control_transfer(handle, 0xC1, 0x40, 0, 0x0202, buf, sizeof(buf), 5000);
// Update all channel labels from params->channel_names.names[]

// === 6. Rename via bulk SET (all names at once) ===
WireBulkParams *out = (WireBulkParams *)buf;
// ... populate all other fields ...
strncpy(out->channel_names.names[0], "Main L", 31);
strncpy(out->channel_names.names[1], "Main R", 31);
// etc.
ret = libusb_control_transfer(handle, 0x41, 0x40, 0, 0x0202,
                               (uint8_t*)out, sizeof(WireBulkParams), 5000);  // STORE.ALL_PARAMS
```

### Deleting a Preset

```
1. Confirm with user (application responsibility)
2. STORE.PRESET_DELETE slot=N (this also clears the slot name)
3. Update UI to show the slot as empty
4. If slot N was active, re-read the live parameters: the device has reset them to factory defaults
5. Offer "Undo", which sends STORE.PRESET_UNDO
```

## Data Structures

The layout of `WireBulkParams` is in `../commands.md` section 19. `firmware/DSPi/bulk_params.h` is a plain C header that a host can use to parse it. It is 5692 bytes on both platforms, little-endian and without padding.

**Parsing channel names from a bulk response:**

```c
WireBulkParams *params = (WireBulkParams *)buf;
int num_ch = params->header.num_channels;  // 6 or 16
for (int ch = 0; ch < num_ch; ch++) {
    // Each name is 32 bytes, NUL-terminated
    printf("Channel %d: %s\n", ch, params->channel_names.names[ch]);
}
// Entries beyond num_channels are zero-padded (ignore them)
```

## Edge Cases and Behavior

| Scenario | Behavior |
|----------|----------|
| Save to occupied slot | Replaces it without confirmation. `STORE.PRESET_UNDO` brings the old version back |
| Power cut during a save | The slot keeps the version it had |
| Load empty (unconfigured) slot | Applies factory defaults, sets slot as active |
| Load a damaged preset | STALL with `VC_ERR_STATE`. Live state unchanged |
| Delete active slot | Slot empty and name cleared, active slot unchanged, live sound reset to factory defaults |
| Delete empty slot | Succeeds and clears the name. What can be undone stays as it was |
| Undo with nothing to undo | STALL with `VC_ERR_STATE` |
| Load a preset whose stored pin is in use by another function | That pin falls back to the device's wiring. The preset keeps the pin it asked for |
| Startup preset stores an input or a volume | Not used at power on. The device starts with the last used ones |
| Boot with specified default slot empty | Applies factory defaults, slot remains selected |
| Boot with last active slot empty | Applies factory defaults, slot remains selected |
| Boot with a damaged settings log | The newest intact commit is used |
| Boot without a preset list | The list is rebuilt from the stored presets, and flag `0x0080` of `STORE.SAVE_STATE` is set. A deleted preset can reappear |
| Set name on empty slot | Succeeds (name is a device setting, independent of slot data) |
| Sound reset | Live sound reset to defaults, device settings and all presets remain intact, active slot unchanged |
| Flash write fails | The old version and the live state stay. Byte 2 of `STORE.SAVE_STATE` reads 4, and its unsaved flag stays set |
| A crash within a minute after saving a preset with its own wiring | The slot has its earlier version again, and flag `0x0040` of `STORE.SAVE_STATE` is set |
| Audio playing during preset load | Soft mute, then the new preset takes effect |
| Set channel name without saving | Name is live in RAM but lost on reboot; persist with `STORE.PRESET_SAVE` |
| Channel name > 31 chars via SET | Truncated to 31 chars, byte 32 always NUL |
| Channel name via bulk SET | NUL enforced at position 31 after copy |
| GET channel name with invalid index | STALL with `VC_ERR_ADDRESS` |
| SET channel name with invalid index | STALL with `VC_ERR_ADDRESS`, nothing stored |
| Sound reset | Channel names reset to defaults |

## Flash Details

A host needs none of this. The full description is in `../current_architecture.md`, sections "Preset Areas and Records", "Flash Layout" and "Settings Storage".

- **Areas.** Ten presets share eleven areas of 4 KB (RP2040) or 8 KB (RP2350, where area 9 is retired and area 11 replaces it). A save writes to a free one, and the slot moves there once the data is verified.
- **Content.** An area has a 48-byte header with a CRC-32, the slot, a sequence number and the preset's name. Then comes one record per group of settings.
- **Compatibility.** Firmware skips a record it does not know and uses the default for one that is missing. A preset saved by newer firmware therefore loads on older firmware of the same storage format.
- **The list.** The occupied slots, names and startup setting are records in the settings log. If the list is lost, it is rebuilt from the areas.
- **Audio.** The outputs fade down before a write and up after it. All outputs restart together, so they stay aligned.
