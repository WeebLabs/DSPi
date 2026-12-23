# Master Volume Specification

*Last updated: 2026-12-23 (one level for the whole device that saves itself in silence; `ROUTE.STARTUP_VOLUME`; the storage modes and their commands are gone). Previously 2026-11-16 (vendor commands on the paged protocol of firmware 1.1.7)*

## 1. Overview

The Master Volume is a device-side output ceiling that sets the maximum output level of the DSPi hardware. It acts as an attenuator (0 dB to -127 dB) with a dedicated mute sentinel, applied at the very end of the signal chain as a multiplier on the final output gain. It is completely independent of the USB host volume and does not affect any DSP processing stages.

### Key characteristics

- **Attenuation only:** Range is 0 dB (unity, full output) to -127 dB. No amplification is possible.
- **Mute sentinel:** The value -128.0 dB represents true silence (negative infinity). Any value at or below -128 is treated as mute.
- **DSP isolation:** Loudness compensation, Volume Leveller, Master EQ, Crossfeed, and Per-Output EQ are all completely unaffected by master volume. They continue to use the raw USB host volume for their computations.
- **Core 1 transparent:** Master volume is folded into the `vol_mul` multiplier before dispatching work to Core 1, so no Core 1 code changes were needed.

### Signal chain position

The Master Volume is applied at **PASS 5** (the output gain stage), after per-output EQ and delay:

```
USB Audio In
    |
PASS 1: Preamp + Volume (USB host volume applied here)
    |
PASS 2: Master EQ (per-channel biquad/SVF filters)
    |
PASS 2.5: Volume Leveller
    |
PASS 3: Crossfeed + Master Peak Metering
    |
PASS 4: Matrix Mixing (fan-out to output channels)
    |
PASS 5: Per-Output EQ + Delay + Output Gain  <-- MASTER VOLUME APPLIED HERE
    |                                              final = sample * output_gain * (host_volume * master_volume)
Output Encoding (S/PDIF, I2S, PDM)
```

The master volume multiplier is combined with the host volume and output gain into a single linear multiplier before sample processing. The effective formula is:

```
final_output = sample * output_gain * (host_volume * master_volume)
```

Where `master_volume` is the linear equivalent of the dB setting: `master_volume = 10^(master_volume_db / 20)`, or 0.0 if master_volume_db is -128 (mute).

### Independence from USB host volume

The USB host volume (controlled by the operating system's volume slider) and the master volume are two independent gain stages that multiply together:

| Master Volume | Host Volume | Effective Output |
|---------------|-------------|------------------|
| 0 dB (unity) | 0 dB (max) | 0 dB (full output) |
| 0 dB (unity) | -10 dB | -10 dB |
| -6 dB | 0 dB (max) | -6 dB |
| -6 dB | -10 dB | -16 dB |
| -128 dB (mute) | any | silence |

The master volume sets the ceiling. The host volume operates within whatever range the master volume allows.

Critically, the master volume does not change the value that loudness compensation sees. Loudness compensation is driven by the raw USB host volume position, so it continues to apply the correct equal-loudness contour regardless of the master volume setting.

---

## 2. Parameters

### 2.1 master_volume_db

| Property | Value |
|----------|-------|
| **Type** | `float` (IEEE 754 single-precision) |
| **Range** | -128.0 (mute) to 0.0 (unity) |
| **Default** | -20.0 (power-on / fresh-device default; see `MASTER_VOL_DEFAULT_DB`) |
| **Command** | `ROUTE.MASTER_VOLUME` (GET and SET) |
| **Payload** | 4 bytes: little-endian IEEE 754 float |

The master volume level in decibels. This is an attenuation-only control:

- **0.0 dB:** Unity gain. The device outputs at full potential, limited only by the host volume and per-output gain settings.
- **-6.0 dB:** Half voltage (approximately -6 dB power reduction).
- **-20.0 dB:** One-tenth voltage. Significant attenuation.
- **-127.0 dB:** Minimum non-mute attenuation. Effectively inaudible but not digital silence.
- **-128.0 dB:** Mute sentinel. True digital silence (output is zero).

Values below -128.0 are clamped to -128.0 (mute). Values above 0.0 are clamped to 0.0 (unity). A NaN or infinite value is refused with `VC_ERR_VALUE` (the SET STALLs and the master volume is left unchanged).

### 2.2 Startup volume

| Property | Value |
|----------|-------|
| **Command** | `ROUTE.STARTUP_VOLUME` (GET and SET) |
| **Payload** | 5 bytes: `uint8_t` mode, then a little-endian float in dB |
| **Default** | Mode 0, -20.0 dB |

Selects the level the device starts with.

- **Mode 0, last used (default).** The device starts with the level a person or a host last set.
- **Mode 1, fixed.** The device starts with the level in this command, whatever was last used.

A mode above 1 or a level outside -128.0 to 0.0 is refused with `VC_ERR_VALUE`.

### 2.3 How the level is kept

Master volume is one value for the whole device. It is not part of a preset, so switching presets never moves it.

A change takes effect at once and saves itself. The device writes it only in silence, so turning the volume never interrupts the audio. A change made by a person on a control or by a host is remembered. A change made by an automation is not, and lasts until the next change or a restart. `STORE.SAVE_NOW` stores a waiting change at once. The save rules are in `../commands.md`, "Saving device settings".

### Constants

The firmware defines the following constants for master volume:

```c
#define MASTER_VOL_MUTE_DB   (-128.0f)  // Sentinel: true silence (negative infinity)
#define MASTER_VOL_MIN_DB    (-127.0f)  // Minimum non-mute attenuation
#define MASTER_VOL_MAX_DB    (0.0f)     // Unity gain (no attenuation)
```

---

## 3. Vendor Command Reference

Both commands are on the `ROUTE` page of the paged protocol (see `../commands.md`). The page travels in the high byte of `wIndex` and the vendor interface (2) in the low byte, so every request carries `wIndex` 0x0502. Neither takes an address, so `wValue` must be 0. A non-zero `wValue` STALLs with `VC_ERR_ADDRESS`. A SET payload of the wrong length STALLs with `VC_ERR_LENGTH`. The reason for any STALL is readable from `SYS.LAST_RESULT`.

| Command | Page | Cmd | Dir | Address (`wValue`) | Size | Notes |
|---|---|---|---|---|---|---|
| `ROUTE.MASTER_VOLUME` | 0x05 | 0x50 | GET, SET | none (0) | GET 4, SET 4 | f32 dB, clamped to -128..0 |
| `ROUTE.STARTUP_VOLUME` | 0x05 | 0x51 | GET, SET | none (0) | GET 5, SET 5 | u8 mode, f32 dB |

### 3.1 `ROUTE.MASTER_VOLUME` SET

| Field | Value |
|-------|-------|
| **Direction** | Host -> Device (OUT, `bmRequestType` 0x41) |
| **bRequest** | `0x50` |
| **wValue** | 0 |
| **wIndex** | `0x0502` |
| **wLength** | 4 |
| **Payload** | 4 bytes: IEEE 754 float, little-endian |

**Firmware behavior:**
1. Reads 4 bytes from the payload as a float.
2. Refuses a NaN or infinite value with `VC_ERR_VALUE` and stores nothing.
3. Clamps the value to [-128.0, 0.0].
4. Converts to a linear multiplier: `10^(db / 20)`, or 0.0 if the value is -128.0 (mute).
5. Stores the dB value and the linear multiplier in the live state.
6. The new master volume takes effect on the next audio callback iteration (typically within 1ms).

**Validation:** The payload must be exactly 4 bytes, otherwise the SET STALLs with `VC_ERR_LENGTH`. Out-of-range finite values are clamped (not rejected).

**Example:** Set master volume to -6.0 dB:
```
bRequest = 0x50, wValue = 0x0000, wIndex = 0x0502, wLength = 4
Payload: [0x00, 0x00, 0xC0, 0xC0]   (-6.0f in little-endian IEEE 754)
```

**Example:** Mute the output:
```
bRequest = 0x50, wValue = 0x0000, wIndex = 0x0502, wLength = 4
Payload: [0x00, 0x00, 0x00, 0xC3]   (-128.0f in little-endian IEEE 754)
```

### 3.2 `ROUTE.MASTER_VOLUME` GET

| Field | Value |
|-------|-------|
| **Direction** | Device -> Host (IN, `bmRequestType` 0xC1) |
| **bRequest** | `0x50` |
| **wValue** | 0 |
| **wIndex** | `0x0502` |
| **wLength** | 4 |
| **Response** | 4 bytes: IEEE 754 float, little-endian |

Returns the current master volume in dB. Returns -128.0 if muted, or a value in [-127.0, 0.0] otherwise.

**Example response** (master volume at -6.0 dB):
```
[0x00, 0x00, 0xC0, 0xC0]   (-6.0f)
```

**Example response** (master volume at unity):
```
[0x00, 0x00, 0x00, 0x00]   (0.0f)
```

**Example response** (muted):
```
[0x00, 0x00, 0x00, 0xC3]   (-128.0f)
```

### 3.3 `ROUTE.STARTUP_VOLUME`

| Field | Value |
|-------|-------|
| **Direction** | SET `bmRequestType` 0x41, GET `bmRequestType` 0xC1 |
| **bRequest** | `0x51` |
| **wValue** | 0 |
| **wIndex** | `0x0502` |
| **wLength** | 5 |
| **Payload / response** | Byte 0: mode (0 last used, 1 fixed). Bytes 1 to 4: IEEE 754 float, little-endian |

**Example:** Always start at -30.0 dB:
```
bRequest = 0x51, wValue = 0x0000, wIndex = 0x0502, wLength = 5
Payload: [0x01, 0x00, 0x00, 0xF0, 0xC1]   (mode 1, -30.0f)
```

---

## 4. Wire Format (Bulk Parameters)

The Master Volume configuration is included in the bulk parameter transfer as `WireMasterVolume`, a 16-byte packed struct. This allows the master volume to be read or written as part of a single USB control transfer alongside all other DSP parameters.

### WireMasterVolume struct (16 bytes)

| Byte offset | Size | Type | Field | Description |
|-------------|------|------|-------|-------------|
| 0 | 4 | float | `master_volume_db` | -128.0 (mute) to 0.0 dB |
| 4 | 12 | uint8_t[12] | `reserved` | Must be 0. Pad to 16 bytes. |

All multi-byte fields are little-endian. The float field is IEEE 754 single-precision.

### Position in WireBulkParams

The `WireMasterVolume` section is appended after the `WirePreampConfig` section:

| Section | Size (bytes) | Cumulative offset |
|---------|-------------|-------------------|
| WireHeader | 16 | 0 |
| WireGlobalParams | 16 | 16 |
| WireCrossfeedParams | 16 | 32 |
| WireLegacyChannels | 16 | 48 |
| WireChannelDelays | 44 | 64 |
| WireCrosspoint[2][9] | 144 | 108 |
| WireOutputChannel[9] | 108 | 252 |
| WirePinConfig | 8 | 360 |
| WireBandParams[11][12] | 2112 | 368 |
| WireChannelNames | 352 | 2480 |
| WireI2SConfig | 16 | 2832 |
| WireLevellerConfig | 16 | 2848 |
| WirePreampConfig | 16 | 2864 |
| **WireMasterVolume** | **16** | **2880** |
| **Total** | **2896** | |

### Version compatibility

The `WireMasterVolume` section was introduced in `WIRE_FORMAT_VERSION` 6.

Current firmware accepts only its own `format_version`, which always contains the section.

When the firmware answers a `STORE.ALL_PARAMS` GET, the `WireMasterVolume` section is always populated with the current value and `format_version` is set to the current version.

**Bulk SET behavior:** Master volume belongs to the device. A bulk SET applies it only when the header sets the device flag (`WIRE_FLAG_DEVICE`, bit 0 of `flags`), and the new level then saves itself. Without the flag the section is ignored.

### Bulk transfer commands

| Command | Page | Cmd | Dir | Address (`wValue`) | Size | Description |
|---|---|---|---|---|---|---|
| `STORE.ALL_PARAMS` | 0x02 | 0x40 | GET, SET | none (0) | GET 6292, SET 6292 | GET returns the full `WireBulkParams` (2896 bytes at V6, 6292 at V37). SET applies it to live state |

---

## 5. Storage

The level is one record of the settings log, and the startup volume is part of the startup record. A preset load, a preset delete and `STORE.RESET_SOUND` leave both alone.

On startup the device applies the fixed level in mode 1 and the remembered level in mode 0. A device that never stored one starts at -20.0 dB (`MASTER_VOL_DEFAULT_DB`).

### Older firmware

Before 1.1.7-beta4 the level could follow each preset or be stored on its own, and a mode chose between the two. The first boot of newer firmware takes over the level the device would have started with. `PresetSlot.master_volume_db` (slot V12) still exists, and only that upgrade reads it.

---

## 6. App Integration Guide

This section walks through how to add Master Volume support to a host application that communicates with the DSPi firmware over USB.

### Step 1: Read the current master volume

On app startup or when connecting to a device, read the master volume. You have two options:

**Option A: Individual GET command (1 transfer)**

```
GET ROUTE.MASTER_VOLUME -> master_volume_db  (4 bytes, float)
```

**Option B: Bulk parameter GET (1 transfer, recommended)**

Issue a `STORE.ALL_PARAMS` GET. The response is a `WireBulkParams` struct (2896 bytes at V6). Parse the `WireMasterVolume` at byte offset 2880 (the last 16 bytes). Check `header.format_version >= 6`; if the format version is older, master volume is not present and should be displayed as 0.0 dB.

Also read the startup volume:

```
GET ROUTE.STARTUP_VOLUME -> mode (1 byte), level (4 bytes, float)
```

### Step 2: Build the UI

Recommended UI layout:

**Volume slider:**
- Range: -127 dB to 0 dB (or a perceptual mapping, see below)
- A separate mute toggle button that sends -128.0
- Display "MUTE" when the value is -128, otherwise display the dB value (e.g., "-6.0 dB")
- Consider a logarithmic slider scale for better UX: most users operate in the -30 to 0 dB range

**Logarithmic slider mapping (recommended):**
```
// Slider position 0.0 to 1.0 -> dB value
// Uses a power curve for better perceptual distribution
float slider_to_db(float pos) {
    // pos = 0.0 -> -127 dB, pos = 1.0 -> 0 dB
    return -127.0f * powf(1.0f - pos, 3.0f);
}

float db_to_slider(float db) {
    // db = -127 -> 0.0, db = 0 -> 1.0
    return 1.0f - powf(-db / 127.0f, 1.0f / 3.0f);
}
```

**Startup volume:**
- A two-state control in a settings area: "Last used" or "Fixed level"
- A level field for the fixed choice
- No save button. The level saves itself

### Step 3: Send SET commands on user interaction

When the user changes the volume slider, send the corresponding SET command immediately:

```c
// usb_vendor_out/in(bRequest, wIndex, buf, len) send wValue 0.
// ROUTE is page 0x05, so wIndex = (0x05 << 8) | 2.
#define ROUTE_WINDEX 0x0502

// User drags slider to -12.0 dB
float vol = -12.0f;
uint8_t payload[4];
memcpy(payload, &vol, 4);  // little-endian on ARM/x86
usb_vendor_out(0x50, ROUTE_WINDEX, payload, 4);   // ROUTE.MASTER_VOLUME

// User presses mute toggle
float mute = -128.0f;
memcpy(payload, &mute, 4);
usb_vendor_out(0x50, ROUTE_WINDEX, payload, 4);

// User unmutes (restore previous volume)
float restore = -12.0f;  // app remembers the pre-mute value
memcpy(payload, &restore, 4);
usb_vendor_out(0x50, ROUTE_WINDEX, payload, 4);

// User chooses "Always start at -30 dB"
uint8_t startup[5] = { 1 };                       // 1 = fixed
float level = -30.0f;
memcpy(startup + 1, &level, 4);
usb_vendor_out(0x51, ROUTE_WINDEX, startup, 5);   // ROUTE.STARTUP_VOLUME
```

**Important:** The firmware applies the new master volume value immediately (within the next audio callback, typically < 1ms). There is no pending/deferred mechanism for master volume itself -- unlike EQ coefficient updates, master volume is a single float that can be applied atomically. There is no reply payload. If the USB transfer completes without a STALL, the value was accepted.

### Step 4: Preset loads

A preset load does not change master volume. Hosts still re-read all parameters after one, because everything else can change.

### Step 5: Handle bulk transfers

If your app uses bulk parameter transfers for configuration backup/restore:

**Reading (`STORE.ALL_PARAMS` GET):**
1. Parse the full `WireBulkParams` response.
2. Check `header.format_version`. If < 6, the `WireMasterVolume` section is not present; display 0.0 dB.
3. If >= 6, read `WireMasterVolume` at offset 2880.

**Writing (`STORE.ALL_PARAMS` SET):**
1. Populate `WireMasterVolume` in the `WireBulkParams` struct.
2. Set `header.format_version` to the current version (6 or later).
3. Send the complete struct.
4. Set the device flag in the header to restore a backup of the whole device. Leave it clear to change only the sound, which leaves master volume alone.

### Step 6: Mute implementation pattern

The recommended pattern for implementing a mute toggle in the app:

```c
static float saved_master_vol = 0.0f;
static bool is_muted = false;

void on_mute_toggle() {
    if (is_muted) {
        // Unmute: restore saved volume
        set_master_volume(saved_master_vol);
        is_muted = false;
    } else {
        // Mute: save current volume, send mute sentinel
        GET master_volume -> saved_master_vol
        set_master_volume(-128.0f);
        is_muted = true;
    }
}

void on_connect() {
    float vol;
    GET ROUTE.MASTER_VOLUME -> vol;
    if (vol <= -128.0f) {
        is_muted = true;
        saved_master_vol = 0.0f;  // no way to know pre-mute value
    } else {
        is_muted = false;
        saved_master_vol = vol;
    }
}
```

Note: The firmware does not store a separate "pre-mute" value. If the app disconnects while muted and reconnects, it will read -128.0 and cannot recover the previous volume. The app should persist the pre-mute value locally if needed.

### Step 7: Endianness

All numeric values in the wire protocol are **little-endian**, which is the native byte order on both ARM (the device) and x86/x64 (most host platforms). On little-endian hosts, you can use `memcpy` directly between float variables and byte buffers without conversion. On big-endian hosts (rare), byte-swap is required for float fields.

---

## 7. Backward Compatibility

### Hosts and firmware 1.1.7

Firmware 1.1.7 speaks only the paged protocol, so a host built for 1.1.6 cannot drive master volume on it (every page 0 request is refused). A host reads the `ROUTE` page revision to tell the storage model apart: `ROUTE.STARTUP_VOLUME` exists from page revision 2. The 1.1.6 opcodes and what replaces them are in `vendor_protocol_migration_guide.md`.

### Old bulk transfer payloads

The firmware accepts only the current `format_version`. A bulk SET in an older format is refused.

---

## 8. Platform Notes

### Both platforms supported

Master volume is available on both RP2040 and RP2350. The vendor commands, wire format, and preset storage are identical across platforms. The internal representation is a single float dB value and a precomputed linear multiplier.

### Implementation detail

The master volume is folded into the existing `vol_mul` computation at PASS 5:

```
vol_mul = output_gain[ch] * host_volume * master_volume_linear
```

This multiplication happens once per block per output channel (not per sample), so the CPU cost is negligible. On RP2040 (Q28 pipeline), the master volume linear multiplier is converted to Q28 before multiplication. On RP2350 (float pipeline), it remains as a float.

Because the master volume is folded into `vol_mul` before the Core 1 EQ worker dispatch, Core 1 receives the already-adjusted multiplier. No Core 1 code changes were necessary.

### CPU impact

Effectively zero. The master volume adds a single float multiply to the per-block `vol_mul` computation. This is negligible compared to the EQ, crossfeed, and other DSP operations.

### BSS (RAM) impact

Negligible. The master volume adds:
- 4 bytes for `master_volume_db` (float) — live global
- 4 bytes for `master_volume_linear` (precomputed float multiplier) — live global
- 4 bytes for `master_volume_q15` (precomputed Q15 multiplier, RP2040 path) — live global
- 4 bytes for the remembered level and 7 bytes for the startup record in `device_settings`

### Sample rate handling

Master volume is a simple linear multiplier and is not affected by sample rate changes. No coefficient recomputation is needed when the sample rate changes.
