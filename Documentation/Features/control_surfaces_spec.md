# Control Surfaces (User-Wired Physical Controls and Indicators)

*Firmware capability format version: 22*
*Config (flash) version: 2; IR config version: 2*
*Directory version: 22*
*Last updated: 2026-12-23 (caps v29: tone nouns 111-114). Previously 2026-12-22 (caps v28: automations, nouns 107-110, status 0x27 and 0x28, section 11.0). Previously 2026-12-21 (caps v27: records hold a channel mask, `targets`, and target groups are gone; new layouts in 2.2 and 2.7, new numbers for `CS.BINDING` and `CS.IR_CMD`, section 11.0.1). Previously 2026-12-14 (`WIFI_RSSI` and `BT_SIGNAL` pages show a five-block signal meter grouped with the number; rendering only, no caps change). Previously 2026-12-14 (`BT_SIGNAL` (103) is dBm on the `WIFI_RSSI` scale, -100..-20; real Wi-Fi and Bluetooth readings are held above the -100 floor). Previously 2026-12-14 (caps v26: the stream pages, nouns 101-106, and unit `CS_UNIT_KBPS`). Previously 2026-12-11 (caps v25: the radio page, nouns 94-100: Wi-Fi status, address, signal and link, and the Wi-Fi, Bluetooth and AirPlay enables). Previously 2026-12-08 (caps v24 also refuses trigger-only nouns as display pages, and honours `CsDisplayCfg` byte 10, `scroll_step`, before v24 shipped). Previously 2026-12-08 (caps v24 gains nouns 92 and 93, the two-line now playing pages `BT_NOW_PLAYING` and `BT_TRACK`, before v24 shipped). Previously 2026-12-08 (caps v24 gains noun 91, `BT_PROGRESS`, before v24 shipped). Previously 2026-12-08 (caps v24: Bluetooth now playing, nouns 87-90, `CS_KIND_TEXT`, `CS_NDF_DISPLAY`). Previously 2026-12-08 (caps v23: Bluetooth transport triggers, nouns 81-86). Previously 2026-11-16 (host commands on the paged protocol of firmware 1.1.7)*

This document is the complete, self-contained specification for the DSPi
Control Surfaces feature: user-wired push buttons, toggle switches,
potentiometers, quadrature rotary encoders, indicator LEDs, PWM-dimmed
LEDs, and an IR remote receiver on spare GPIOs, configured over the vendor
commands of the `CS` page (0x0A): bindings, capabilities and status,
per-slot names, IR remote commands and learn, and save / revert (section 3).
Controls that act on several channels, and the macro commands, are specified in
the companion document `control_surfaces_macros_spec.md`. This document is
written for a host-app developer (e.g. DSPi Console) or an LLM adding Control
Surfaces support to an app, or extending the firmware feature itself. No DSPi
source is required to implement a host client.

Format v2 supersedes the v1 (16-byte binding, 8 slots, 9 nouns) format
described by earlier revisions of this document; see section 11 for the
compatibility story.

Caps v3 adds two things on top of v2 (section 11.6):

- **The IR remote component** (`CS_TYPE_IR`): one binding slot holds a
  demodulating IR receiver on one GPIO, and up to 8 learned remote-button
  **commands** live in a separate sub-slot table, each dispatching through
  the same noun/action machinery as a physical button. Codes are learned
  from any remote by pressing its button at the device. Sections 2.7, 3.6,
  6.8, 7.5.
- **The Apply / Save / Revert preview model**: binding and IR command SETs
  now apply live only; `CS.SAVE` persists the whole live config in one
  flash write and `CS.REVERT` reloads the stored one. Section 3.5.

Caps v4 adds 14 nouns and one unit on top of v3, with no structure or
stored-config changes (section 11.5): the stereo upmixer (35-40, RP2350
only), psychoacoustic bass (41-46), per-output delay (47, using the new
`CS_UNIT_MS`), and a preset-reload trigger (48).

Caps v6 doubles the IR command table from 8 to 16 sub-slots (`CsIrConfig`
format v2, `CsStatusPacket` 41 bytes); hosts must size the list from
`max_ir_commands`, not assume 8.

Caps v7 appends the two remaining loudness parameters as nouns 49-50
(reference SPL and intensity), with no structure or stored-config changes.

Caps v8 adds indicator condition timing: `CsBinding` gains `on_delay` and
`off_delay` (uint16, 0.1 s units, carved from the former `reserved2[6]`;
struct still 24 bytes), legal only on LED types with `IND_EQUALS`/`IND_ABOVE`
(sections 2.2 and 6.5). It also appends noun 51, `INPUT_LEVEL_MAX` (read-only
dB, the loudest channel of the active input), for signal-presence sensing
such as amplifier trigger outputs. Pre-v8 configs carry zeros in the new
fields, which means no delay; nothing else changes.

Caps v9 adds macros (8 sequences of up to 8 steps, fired through the appended
noun 52, `CS_NOUN_MACRO`) and directory V18. Caps v27 lets one binding, IR
command, macro step or display page select several channels through its own
`targets` mask. The authority for both, including the macro structs and status
codes, is `control_surfaces_macros_spec.md`.

Caps v10 and v11 are the I2C display bundle and its line alignment; both are
specified in `control_surfaces_display_spec.md`. Neither changes `CsBinding`.

Caps v12 adds `CsBinding.base_bright`, a per-LED brightness ceiling for
`CS_TYPE_LED_PWM` carved from the former `reserved` byte at offset 9 (struct
still 24 bytes; sections 2.2 and 6.6). Pre-v12 configs carry 0 there, which
means full brightness, so nothing migrates and no directory version changes.

Caps v14 appends nouns 57-60 for the subharmonic synthesizer (`SUBHARM`,
`SUBHARM_LOW`, `SUBHARM_HIGH`, `SUBHARM_BOOST`; sections 4.3 and 5) with no
structure or stored-config change; `noun_count` reads 61. The authority for the
effect itself is `subharmonic_synth_spec.md`.

Caps v19 appends nouns 70-73 for the tube preamp (`TUBE`, `TUBE_DRIVE`,
`TUBE_TYPE`, `TUBE_MIX`; sections 4.3 and 5) with no structure or
stored-config change; `noun_count` reads 74. Each dispatches through its own
`FX.TUBE_*` command (`FX.TUBE_ENABLE`, `FX.TUBE_DRIVE`, `FX.TUBE_TYPE`,
`FX.TUBE_MIX`), whose payload is a float32 for every parameter kind, the bool
and the enum included. The authority for the effect
itself is `tube_preamp_spec.md`.

Caps v20 appends nouns 74-78 for the output limiter (`LIMITER`,
`LIMITER_THRESHOLD`, `LIMITER_RELEASE`, `LIMITER_LINK`, `LIMITER_GR`; sections
4.3 and 5), each targeting an output, and one unit, `CS_UNIT_MS_LOG` (6,
section 2.1). No structure or stored-config changes; `noun_count` reads 79. The
four writable nouns dispatch through `DYN.LIMITER_ENABLE`,
`DYN.LIMITER_THRESHOLD`, `DYN.LIMITER_RELEASE` and `DYN.LIMITER_LINK_GROUP`,
with the output in `wValue` and a float32 payload. A host must learn unit 6 before
it can label or encode `LIMITER_RELEASE`. The authority for the effect itself
is `output_limiter_spec.md`.

Caps v21 appends noun 79, `PRESET_SAVE` (sections 4.3 and 5), a `TRIGGER` that
saves the live state to the active preset slot. No structure or stored-config
changes; `noun_count` reads 80.

Caps v22 appends noun 80, `OUTPUT_LATENCY` (sections 4.3 and 5), a deferred
enum over the seven output latency options. No structure or stored-config
changes; `noun_count` reads 81.

Caps v23 appends nouns 81-86, `BT_PLAY`, `BT_PAUSE`, `BT_STOP`, `BT_NEXT`,
`BT_PREV` and `BT_PLAY_PAUSE` (sections 4.3 and 5): `TRIGGER`s that send an
AVRCP transport command to the connected phone through `RADIO.BT_REMOTE`. They
work only in radio builds (`DSPI_RADIO`); elsewhere their action masks read 0.
No structure or stored-config changes; `noun_count` reads 87.

Caps v24 appends nouns 87-90, `BT_TITLE`, `BT_ARTIST`, `BT_ALBUM` and
`BT_PLAYING` (sections 2.5 and 4.3): what the connected phone is playing. The
first three are the first text nouns, a new kind `CS_KIND_TEXT` (3) with no
value and no action, shown only on a display page. They carry the new noun
flag `CS_NDF_DISPLAY` (`0x02`) in `dflags`, which marks a noun a display page
may show although its `actions` mask is 0. `BT_PLAYING` is a read-only bool.
Noun 91, `BT_PROGRESS`, joined caps v24 before v24 shipped (no caps bump):
how far through the track the phone is, a read-only CONT percent 0-100 for
the level bar and the meter indicators, which a display page shows as times
(`1:23 / 3:45`). Nouns 92 and 93, `BT_NOW_PLAYING` and `BT_TRACK`, also
joined caps v24 before it shipped (no caps bump): two more `CS_KIND_TEXT`
nouns with `CS_NDF_DISPLAY`, display pages that show the track on two lines
(`Title - Artist` over the track times, and the title over `Artist - Album`;
`control_surfaces_display_spec.md`, "Text pages"). A host that already knows
`CS_KIND_TEXT` and `CS_NDF_DISPLAY` needs nothing new for them beyond reading
`noun_count`. All seven work only in radio builds; elsewhere every field that
could make them usable reads 0. No structure or stored-config changes;
`noun_count` reads 94.
Caps v25 appends nouns 94-100, the radio page (sections 4.3 and 5), radio
builds only. `WIFI_STATUS` (94) and `WIFI_IP` (95) are text display pages: the
network name over the join state, and the DHCP address. `WIFI_RSSI` (96) is a
read-only CONT signal meter in dBm (-100..-20, `CS_UNIT_DB`) for the level bar
and the meter indicators, and `WIFI_CONNECTED` (97) a read-only bool.
`WIFI_ENABLE` (98), `BT_ENABLE` (99) and `AIRPLAY_ENABLE` (100) are bools over
the stored radio settings. Their mask is TOGGLE, SET, FOLLOW and IND_EQUALS,
without MOMENTARY, because every change is a flash write. `AIRPLAY_ENABLE` also
needs an image built with AirPlay. `BT_ENABLE` and `AIRPLAY_ENABLE` send
USB-only SETs, so only a USB host may set them up. Off USB, a `CS.BINDING`,
`CS.IR_CMD` or `CS.MACRO_STEP` naming either is refused with `VC_ERR_BLOCKED`,
and so is `CS.MACRO_FIRE` of a macro holding either. No structure or
stored-config changes. `noun_count` reads 101.
Caps v26 appends nouns 101-106, the stream pages (sections 4.3 and 5), radio
builds only, and one unit, `CS_UNIT_KBPS` (7, plain integer kbit/s, linear;
section 2.1). `BT_STREAM` (101) and `AIRPLAY_STREAM` (105) are text display
pages: the receiver's state, or a summary such as `SBC 328k 44.1k` while it
streams. `BT_BITRATE` (102) and `AIRPLAY_BITRATE` (106) are read-only kbit/s
meters, `BT_SIGNAL` (103) a read-only dBm meter of the phone's link on the
same -100..-20 scale as `WIFI_RSSI` and `BT_BUFFER`
(104) the playout fill in ms (`CS_UNIT_MS_LOG`). The AirPlay two need an image
built with AirPlay. All six are read-only, so nothing is set up or sent. A host
must learn unit 7 before it encodes an indicator threshold on 102 or 106. No
structure or stored-config changes. `noun_count` reads 107.
Caps v28 adds automations, which let a macro fire by itself when an event
happens (`automations_spec.md`), and nouns 107-110. `SPDIF_FORMAT` (107) and
`BT_CONNECTED` (108) are read-only, `PRESET_PREVIOUS` (109) is a trigger and
`AUTOMATION_ARM` (110) is a settable switch. No existing structure changes.
`noun_count` reads 111.
Caps v29 adds the tone controls as nouns 111-114: `TONE` (111) is a switch, and
`TONE_BASS` (112), `TONE_TREBLE` (113) and `TONE_TILT` (114) are dB values. No
existing structure changes. `noun_count` reads 115.

Also in caps v24, before it shipped: `CsDisplayCfg` byte 10 (formerly
reserved) is `scroll_step`, the text page scroll time per column in 10 ms
units, 0 the default 350 ms, else 10-250 (`control_surfaces_display_spec.md`
s2.2 and "Text pages"). Every build stores and returns it; only radio builds
have text pages to scroll. Firmware before v24 rejects a non-zero byte there,
so a host should write it only when caps reads 24 or more. From v24 a noun
whose `actions` is exactly the TRIGGER bit (DAC_MUTE_TEST, PRESET_RELOAD,
PRESET_SAVE, and the Bluetooth triggers 81-86 on radio builds) is refused as
a display page and skipped by CYCLE_ALL; hosts should leave such nouns out of
their page pickers (`control_surfaces_display_spec.md` s1.3).

Writing style note: this doc avoids em-dashes per project convention.

---

## 1. Overview and design rationale

### 1.1 The Verb-Type-Noun-Parameter-GPIO user model

A **binding** attaches one physical component to one firmware parameter through
one operation, on one or two GPIOs. The user thinks in five parts:

| Concept | Meaning | Example |
|---------|---------|---------|
| **Verb** | What the user does (turn, press, flip, slide) | "turn" |
| **Type** | The component wired up (`CsType`) | rotary encoder |
| **Noun** | The firmware parameter driven or shown (`CsNoun`) | master volume |
| **Parameter** | The operation applied (`CsAction`) plus its event/value/step/range/targets | +1 dB per detent |
| **GPIO** | The pin(s) the component occupies | GPIO 27/28 |

The **Verb is not carried on the wire**; it is derived from the **Type**. A
potentiometer can only "adjust", an encoder can only "step", a switch can only
"follow", and so on. Encoding the verb separately would let a host send an
impossible combination (a pot that "toggles"); deriving it from the type makes
those states unrepresentable. The wire therefore carries Type, Noun, Action,
flags, event, targets/index, pins, and numeric operands; the host builds its
verb-oriented UI from the capability tables (section 4).

v2 adds four orthogonal concepts to this model:

- **Events** (buttons only): one physical button can carry several bindings,
  distinguished by gesture: short press, long press (>= 500 ms), double press
  (two taps within 350 ms). Section 6.1.
- **Targets**: nouns that address a channel (per-input preamp, per-output
  gain/mute/enable, per-channel clip/level) or a channel plus a filter band
  (per-filter frequency/gain/Q/type/bypass) carry the address in the binding's
  `targets` mask and `index` byte. Section 4.4.
- **Units**: continuous nouns declare a unit (dB, Hz, Q, percent, ms, log ms).
  Frequency, Q and log ms step and map logarithmically. dB, percent and ms step
  linearly. Section 2.1.
- **Acceleration and repeat**: encoders can accelerate on fast rotation;
  INC/DEC buttons can auto-repeat while held. Sections 6.3, 6.1.

### 1.2 Why apply goes through the shared vendor dispatcher

Every control action is applied by dispatching **the same vendor command a host
would send**, through `vc_set()` with source
`CTRL_SOURCE_GPIO`. Turning the master-volume encoder one detent calls exactly
the `ROUTE.MASTER_VOLUME` SET handler that a USB or UART host would reach. This
buys three things for free:

- **Zero duplication.** No parameter-apply logic is re-implemented in the
  Control Surfaces engine. Validation, clamping, deferred pipeline-safe apply
  (e.g. preset load stops SPDIF RX and fences Core 1), and output-slot alignment
  all come from the existing handler. The engine only resolves the target value.
- **Free host notifications.** The dispatch is tagged `PARAM_SRC_GPIO` (value 5
  in the notify `ParamSource` enum), so any change a knob makes emits the normal
  `PARAM_CHANGED` notification to connected hosts through the existing notify
  protocol (USB EP `0x83`, UART type-`0x40` frames), letting a UI track a
  physical control in real time with no extra path.
- **Transport-neutral safety.** The engine runs from main-loop context and gets
  the same `VC_ERR_BUSY` back-pressure a USB control SET in flight would
  cause, so it never races the USB stack.

Per-filter nouns use a read-modify-write: the engine copies the live filter
recipe, replaces the one field the binding drives, and dispatches the full
16-byte band through `FILTER.BAND`. The band handlers share a single deferred
apply slot. `FILTER.BAND` and `FILTER.BAND_BYPASS` answer `VC_ERR_BUSY` while
an earlier band write is still owed, and the engine retries next tick rather
than overwriting a pending write.

### 1.3 Why the config is device-global (not per-preset)

The binding table is persisted **device-global** in the preset directory (V9),
not inside any preset. Wiring is a **board-level** fact: which physical control
sits on which GPIO does not change when the listener switches EQ profiles.
Consequently the config:

- **Survives preset changes.** Loading preset 3 does not rewire the knobs.
- **Survives factory reset** (the audio state resets; the wiring does not),
  exactly like `dac_hw_mute` and the UART/I2C control-interface config.
- Is **not** part of `WireBulkParams`; the bulk wire-format version is unchanged
  by this feature.

An all-zero blob (every slot `CS_TYPE_NONE`) is the idle state; a fresh or
factory-reset device needs no special seeding.

The per-slot **names** (section 3.4) follow the same reasoning and live in the
same directory (V10), as slot metadata alongside the binding table rather than
inside it: a name describes the physical control ("Sub Level"), so it survives
binding edits and slot clears, and may be set before a binding exists.

The **IR command table** (section 2.8) lives in the same directory (V11),
beside the binding table. It is board-level for the same reason: which remote
buttons the device answers to does not change with the listening profile.

### 1.4 Why IR is one component slot with sub-slots

Binding slots are sized and validated around **GPIO occupancy**: one slot, one
physical component, one or two pins. All of a remote's buttons arrive on one
receiver pin, so modelling each button as a binding would burn a slot's worth
of bookkeeping per button for no extra hardware. Instead `CS_TYPE_IR` occupies
**one** binding slot (the receiver: pin plus idle sense) and its buttons are
**commands** in a separate table of `CS_MAX_IR_COMMANDS` (16) sub-slots. A
command is semantically a button-shaped binding (same nouns, same actions
`INC`/`DEC`/`TOGGLE`/`SET`/`TRIGGER`/`MOMENTARY`, same value/step rules) fired
by a learned code instead of a GPIO edge, and it dispatches through exactly
the same shared vendor-command path (section 1.2). The slot's name (section
3.4) then naturally names the component ("Living Room Remote").

One IR component may be live at a time (a second `CS_TYPE_IR` binding is
rejected with `CS_STATUS_IR_IN_USE`): one receiver, one capture engine, one
un-partitioned command table.

---

## 2. Wire reference (byte-by-byte)

All structures are `__attribute__((packed))`, little-endian, no padding. The
same `CsBinding` bytes appear on the wire (the `CS.BINDING`
payload) and in flash.

### 2.1 Units and fixed-point conventions

Every continuous noun declares a **unit** in its descriptor (`CsNounDesc.unit`).
The unit fixes both the wire encoding of `value`/`range_min`/`range_max` and
the stepping law:

| Unit | Value | Encoding of value/range | Stepping law | `step` field encoding | Default step | Pot/LED mapping |
|------|-------|-------------------------|--------------|------------------------|--------------|-----------------|
| `CS_UNIT_NONE` | 0 | plain integer (bool 0/1, enum 0..N-1) | one position | (unused) | 1 position | n/a |
| `CS_UNIT_DB` | 1 | signed 8.8 dB (1 dB = 256) | linear | 8.8 dB | 1 dB | linear |
| `CS_UNIT_HZ` | 2 | plain integer Hz | logarithmic | 8.8 octaves | 1/12 octave | logarithmic |
| `CS_UNIT_Q` | 3 | 8.8 Q (Q 0.707 = 181) | logarithmic | 8.8 octaves | 1/12 octave | logarithmic |
| `CS_UNIT_PERCENT` | 4 | 8.8 percent (1 % = 256) | linear | 8.8 percent | 1 % | linear |
| `CS_UNIT_MS` | 5 | 8.8 ms (1 ms = 256) | linear | 8.8 ms | 0.1 ms | linear |
| `CS_UNIT_MS_LOG` | 6 | plain integer ms | logarithmic | 8.8 octaves | 1/12 octave | logarithmic |
| `CS_UNIT_KBPS` | 7 | plain integer kbit/s | linear | 8.8 kbit/s | 1 kbit/s | linear |

`CS_UNIT_MS` is a caps-v4 addition (currently only `OUTPUT_DELAY`); its
default step is 0.1 ms rather than the one-unit default of the other linear
units, because whole-ms detents are too coarse for delay alignment.

`CS_UNIT_MS_LOG` is a caps-v20 addition (currently only `LIMITER_RELEASE`). It
exists because 8.8 ms tops out at 127.99 ms and a limiter release runs to
1000 ms. It encodes and steps exactly like `CS_UNIT_HZ`: whole milliseconds in
`value`/`range_min`/`range_max`, octaves in `step`.

`CS_UNIT_KBPS` is a caps-v26 addition (currently only the read-only
`BT_BITRATE` and `AIRPLAY_BITRATE`). Bitrates run past 8.8's 127.99, so
`value`/`range_min`/`range_max` hold whole kbit/s, as `CS_UNIT_HZ` holds whole
Hz, but the scale is linear.

Logarithmic stepping multiplies: one detent scales the value by
`2^(step_octaves)`, so a frequency knob moves in musically even ratios and a
Q knob sweeps 0.1 to 10 in even multiplicative steps. `step = 256` is one
octave per detent; `step = 0` selects the default 1/12 octave.

Pots and dispatch quantization: linear units quantize to **half a unit**
(half-dB, half-percent, half-ms); log units quantize to **1/24 octave** above
the noun's minimum. A pot only re-dispatches when the quantized value changes,
giving smooth, jitter-free knob behavior without flooding the dispatcher.

### 2.2 `CsBinding` (24 bytes)

| Off | Size | Field | Meaning |
|----|------|-------|---------|
| 0 | 1 | `type` | `CsType` (0-10); `0` = slot cleared |
| 1 | 1 | `noun` | `CsNoun` (0-69 at caps v18, 0-73 at caps v19, 0-78 at caps v20, 0-79 at caps v21, 0-80 at caps v22, 0-86 at caps v23, 0-93 at caps v24, 0-100 at caps v25, 0-106 at caps v26, 0-110 at caps v28, 0-114 at caps v29; read `noun_count`) |
| 2 | 1 | `action` | `CsAction` (0-11) |
| 3 | 1 | `flags` | `CS_FLAG_*` bitfield (see 2.2.1); unknown bits are rejected with `CS_STATUS_INVALID_VALUE` |
| 4 | 1 | `gpio[0]` | primary GPIO |
| 5 | 1 | `gpio[1]` | second GPIO (encoders); `0xFF` (`CS_GPIO_UNUSED`) otherwise |
| 6 | 2 | `targets` (uint16) | channel mask for targeted nouns, one bit per channel (section 4.4); 0 otherwise |
| 8 | 1 | `event` | `CsEvent` (buttons: 0 = press, 1 = long, 2 = double); MUST be 0 for other types |
| 9 | 1 | `index` | filter band for `CS_TARGET_DSP_BAND` nouns; 0 otherwise |
| 10 | 1 | `base_bright` | caps v12: brightness ceiling, percent 1-100; `0` = unset = full. PWM types (`CS_TYPE_LED_PWM`, `CS_TYPE_AUX_PWM`) only, rejected non-zero elsewhere |
| 11 | 1 | `extras` | caps v18: type-extras flags. `CS_AUX_X_*` on `CS_TYPE_AUX_OUT`/`CS_TYPE_AUX_PWM` slots (boot state, boot-saved, linear duty; `control_surfaces_aux_spec.md`); write 0 on every other type, rejected non-zero |
| 12 | 2 | `value` (int16) | `SET`/`MOMENTARY` target, `IND_EQUALS`/`IND_ABOVE` comparand; unit-encoded (2.1) |
| 14 | 2 | `step` (int16) | `STEP`/`INC`/`DEC` size; `0` = the unit default (2.1) |
| 16 | 2 | `range_min` (int16) | pot / `IND_LEVEL` span low end; both range fields `0` = the noun's full range |
| 18 | 2 | `range_max` (int16) | pot / `IND_LEVEL` span high end |
| 20 | 2 | `on_delay` (uint16) | caps v8: raw condition must hold true this long before the LED turns on; 0.1 s units, 0 = immediate. LED types with `IND_EQUALS`/`IND_ABOVE` and the aux output types only; rejected non-zero elsewhere |
| 22 | 2 | `off_delay` (uint16) | caps v8: raw condition must hold false this long before the LED turns off; same rules |

#### 2.2.1 Flags

| Bit | Name | Applies to | Meaning |
|-----|------|-----------|---------|
| `0x01` | `CS_FLAG_INVERT` | inputs | active-high with pull-down (default is active-low with pull-up) |
| | | LEDs | drive low = lit (PWM LED: inverted duty) |
| `0x02` | `CS_FLAG_REVERSE` | pot/encoder | invert direction |
| `0x04` | `CS_FLAG_WRAP` | enum STEP/INC/DEC | wrap around the ends (INC + WRAP = a "cycle" button) |
| `0x08` | `CS_FLAG_ACCEL` | encoder only | fast rotation multiplies the step (section 6.3) |
| `0x10` | `CS_FLAG_REPEAT` | button INC/DEC, press event only | auto-repeat while held (section 6.1) |
| `0x40` | `CS_FLAG_MATCH_ABS` | pot `ADJUST`, two or more channels | drive every channel to one value instead of keeping their offsets |
| `0x80` | `CS_FLAG_REQUIRE_ALL` | `IND_EQUALS` / `IND_ABOVE`, two or more channels | light only when every channel matches, not any one |

`CS_FLAG_ACCEL` on a non-encoder and `CS_FLAG_REPEAT` on anything but a
button INC/DEC are rejected with `CS_STATUS_INVALID_VALUE`. So are the two
multi-channel flags with fewer than two channels, and the unassigned bit `0x20`.

**Channel links.** Channels linked for the setting a noun changes move as one,
and once, however many of them the binding lists. On a link that keeps
differences `SET` moves the members' average, and `CS_FLAG_MATCH_ABS` writes each
listed channel by itself. See `channel_links_plan.md`.

### 2.3 `CsFlashConfig` (388 bytes)

The device-global persisted blob. Not sent by any single command; it is what
the firmware stores and what `STORE.ALL_PARAMS` does **not** contain.

| Off | Size | Field | Meaning |
|----|------|-------|---------|
| 0 | 1 | `version` | `CS_CONFIG_VERSION` (3) |
| 1 | 3 | `reserved[3]` | 0 |
| 4 | 384 | `bindings[16]` | sixteen 24-byte `CsBinding` records |

### 2.4 `CsTypeDesc` (4 bytes) and `CsCapsHeader` (51 bytes)

`CsTypeDesc`:

| Off | Size | Field | Meaning |
|----|------|-------|---------|
| 0 | 2 | `actions` (uint16) | `CS_ACT_BIT` mask this component can drive |
| 2 | 1 | `pin_count` | GPIOs consumed (1 or 2) |
| 3 | 1 | `pin_class` | `CS_PINCLASS_ANY` (0) or `CS_PINCLASS_ADC` (1) |

`CsCapsHeader` (returned by `CS.CAPS`):

| Off | Size | Field | Meaning |
|----|------|-------|---------|
| 0 | 1 | `caps_version` | capability format version (29) |
| 1 | 1 | `max_bindings` | `CS_MAX_BINDINGS` (16) |
| 2 | 1 | `type_count` | `CS_TYPE_COUNT` (11); the type table has this many entries, indexed by `CsType` |
| 3 | 1 | `noun_count` | `CS_NOUN_COUNT` (115) |
| 4 | 44 | `types[11]` | eleven `CsTypeDesc`, one per `CsType` including index 0 (`NONE`, all-zero) |
| 48 | 1 | `max_ir_commands` | `CS_MAX_IR_COMMANDS` (16) |
| 49 | 1 | `max_macros` | `CS_MAX_MACROS` (8) |
| 50 | 1 | `max_macro_steps` | `CS_MAX_MACRO_STEPS` (8) |

Total `4 + 4*11 + 3 = 51` bytes. The v3 tail fields sit **after** the
variable-length type table; a host locates them at offset
`4 + 4*type_count`, so a type-table growth does not move them relative to the
table end. Caps v18 is exactly such a growth, from 9 entries to 11.

The `CS_TYPE_IR` type descriptor's action mask describes what its
**commands** may do (the button action set); the container binding itself
carries `noun = action = 0` (section 2.7).

Caps v18 adds no header field beyond the two type-table entries. It adds the
auxiliary output component types `CS_TYPE_AUX_OUT` (9) and `CS_TYPE_AUX_PWM`
(10), both containers with an all-zero action mask, one pin and pin class ANY.
Nouns 68 and 69 target the binding slot holding one, so their `target_count`
reads `max_bindings`. See `control_surfaces_aux_spec.md`.

### 2.5 `CsNounDesc` (12 bytes)

Returned by `CS.NOUN_DESC` with `wValue = noun index` (0..`noun_count`-1, 0-69 at caps v18, 0-73 at caps v19, 0-78 at caps v20, 0-79 at caps v21, 0-80 at caps v22, 0-86 at caps v23, 0-93 at caps v24, 0-100 at caps v25, 0-106 at caps v26, 0-110 at caps v28 and 0-114 at caps v29).

| Off | Size | Field | Meaning |
|----|------|-------|---------|
| 0 | 1 | `kind` | `CS_KIND_CONTINUOUS` (0), `CS_KIND_BOOL` (1), `CS_KIND_ENUM` (2), `CS_KIND_TEXT` (3, caps v24: a line of text with no value, display pages only) |
| 1 | 1 | `enum_count` | valid enum values `0..enum_count-1` (`CS_KIND_ENUM` only) |
| 2 | 2 | `actions` (uint16) | `CS_ACT_BIT` mask this noun accepts; **0 = noun unavailable on this platform** (e.g. `ADAT_ACTIVE` on RP2040), unless `dflags` has `CS_NDF_DISPLAY` |
| 4 | 2 | `min_q` (int16) | continuous range low end, unit-encoded (2.1) |
| 6 | 2 | `max_q` (int16) | continuous range high end |
| 8 | 1 | `unit` | `CS_UNIT_*` (2.1) |
| 9 | 1 | `target_kind` | `CS_TARGET_*` (4.4) |
| 10 | 1 | `target_count` | valid `target` values `0..target_count-1`; 0 when untargeted |
| 11 | 1 | `dflags` | `CS_NDF_DEFERRED` (`0x01`): apply is deferred; the engine steps from a target shadow (7.2). `CS_NDF_DISPLAY` (`0x02`, caps v24): a display page may show the noun though `actions` is 0; nothing else may bind it |

### 2.6 `CsStatusPacket` (41 bytes)

Returned by `CS.STATUS`.

| Off | Size | Field | Meaning |
|----|------|-------|---------|
| 0 | 1 | `last_status` | result of the most recent deferred CS SET of any kind: binding, name, IR command, save, revert (`PIN_CONFIG_*` / `CS_STATUS_*`) |
| 1 | 1 | `last_slot` | slot the last SET targeted; `0x80 \| n` = IR sub-slot n, `0xFF` = save/revert |
| 2 | 1 | `max_bindings` | `CS_MAX_BINDINGS` (16) |
| 3 | 1 | `dirty` | 1 = the live config differs from flash (an unsaved preview; section 3.5) |
| 4 | 2 | `active_mask` (uint16) | bit N = binding N is live |
| 6 | 16 | `slot_status[16]` | per-slot apply status; `PIN_CONFIG_SUCCESS` (0) when live, else the failure code |
| 22 | 2 | `ir_active_mask` (uint16) | bit N = IR command N is live (valid, learned, and the IR component is up) |
| 24 | 1 | `ir_learn_state` | `CS_IR_LEARN_*`: 0 idle, 1 armed (listening), 2 done (result available), 3 timeout |
| 25 | 16 | `ir_cmd_status[16]` | per-sub-slot apply status, same codes as `slot_status` |

### 2.7 `IrCommand` (16 bytes)

One learned remote-button command; identical on the wire (the
`CS.IR_CMD` payload) and in flash. Semantically a button-shaped
binding: the noun / action / targets / value / step fields follow exactly the
`CsBinding` rules of the same names (sections 2.1, 2.2, 4), fired by the
learned `code` instead of a GPIO edge.

| Off | Size | Field | Meaning |
|----|------|-------|---------|
| 0 | 1 | `noun` | `CsNoun` (0-48) |
| 1 | 1 | `action` | `CsAction`; button subset only: `INC`, `DEC`, `TOGGLE`, `SET`, `TRIGGER`, `MOMENTARY` |
| 2 | 1 | `flags` | `CS_FLAG_WRAP` and `CS_FLAG_REPEAT` only (REPEAT: INC/DEC only); any other bit is `CS_STATUS_INVALID_VALUE` |
| 3 | 1 | `index` | filter band for `CS_TARGET_DSP_BAND` nouns; 0 otherwise |
| 4 | 2 | `targets` (uint16) | channel mask for targeted nouns, one bit per channel (section 4.4); 0 otherwise |
| 6 | 2 | `value` (int16) | `SET`/`MOMENTARY` target; unit-encoded (2.1) |
| 8 | 2 | `step` (int16) | `INC`/`DEC` size; `0` = the unit default (2.1) |
| 10 | 1 | `protocol` | `CS_IR_PROTO_*` (see below); `0` (`NONE`) = empty sub-slot |
| 11 | 1 | `reserved` | write 0 (rejected non-zero) |
| 12 | 4 | `code` (uint32) | the learned code, little-endian; `0` = never learned (rejected for an occupied sub-slot; no decoder can produce 0) |

An **empty** sub-slot is protocol `CS_IR_PROTO_NONE` with every other byte 0
(a non-zero remainder is rejected, like the binding reserved fields). Clear a
sub-slot by sending 16 zero bytes.

Protocols and code encodings (a host treats `protocol`+`code` as an opaque
pair; the encodings are documented for display and diagnostics):

| Protocol | Value | Code encoding |
|----------|-------|---------------|
| `CS_IR_PROTO_NONE` | 0 | (empty sub-slot) |
| `CS_IR_PROTO_NEC` | 1 | The 32 data bits in transmission order, bit 0 first: byte 0 = address, byte 1 = ~address (or address high for extended NEC), byte 2 = command, byte 3 = ~command. NEC repeat frames drive hold-to-repeat (7.5). |
| `CS_IR_PROTO_RC5` | 2 | The 14-bit frame in bits 13..0 (S1 at bit 13, always 1; S2/RC5X field bit at 12; address bits 10..6; command bits 5..0), with the toggle bit (bit 11) forced to 0 so a learned button matches every press. |
| `CS_IR_PROTO_RC6` | 3 | `(mode + 1) << 16 \| control << 8 \| information` for RC6 mode 0 (mode+1 keeps address 0 / command 0 away from the 0 sentinel); the toggle bit is checked for shape and excluded. |
| `CS_IR_PROTO_HASH` | 4 | An opaque FNV-1a hash of the frame's timing signature. Stable per button per remote; matches any remote whose protocol is not decoded above (repeat works by re-transmission). |

Two occupied sub-slots may carry the **same** protocol+code: one remote
button then fires several commands at once (e.g. set a preset and switch the
input). This is deliberate.

### 2.8 `CsIrConfig` (260 bytes)

The device-global persisted IR command table (directory V11+; this format
v2 layout since directory V17), beside
`CsFlashConfig`. Not sent by any single command.

| Off | Size | Field | Meaning |
|----|------|-------|---------|
| 0 | 1 | `version` | `CS_IR_CONFIG_VERSION` (2) |
| 1 | 3 | `reserved[3]` | 0 |
| 4 | 256 | `cmds[16]` | sixteen 16-byte `IrCommand` records |

All-zero = every sub-slot empty = feature idle; a fresh directory needs no
seeding. Like the binding table it survives preset changes and factory reset
and is not part of `WireBulkParams`.

---

## 3. Command reference (`CS` page 0x0A)

The macro commands follow the same conventions
but are documented in `control_surfaces_macros_spec.md`; `CS.SAVE`
and `CS.REVERT` below cover their config too. The caps v18 auxiliary
output runtime commands (`CS.AUX_STATE`, `CS.AUX_LEVEL`, `CS.AUX_ALL`) are
specified in `control_surfaces_aux_spec.md`. An auxiliary output's
configuration is an ordinary binding, so `CS.BINDING`, `CS.SLOT_NAME`,
`CS.SAVE` and `CS.REVERT` cover it with no special case. Its live on/off flag
and level are runtime values, never dirty, and are carried across a revert.

| Command | Page | Cmd | Dir | Address (`wValue`) | Size | Notes |
|---|---|---|---|---|---|---|
| `CS.BINDING` | 0x0A | 0x23 | GET, SET | slot 0-15 | GET 24, SET 24 | `CsBinding`. GET reads the live binding. SET is deferred (poll `CS.STATUS`) |
| `CS.CAPS` | 0x0A | 0x10 | GET | none (0) | GET 51 | `CsCapsHeader` with the type table |
| `CS.NOUN_DESC` | 0x0A | 0x11 | GET | noun 0 to `noun_count`-1 | GET 12 | `CsNounDesc` |
| `CS.STATUS` | 0x0A | 0x12 | GET | none (0) | GET 41 | `CsStatusPacket` |
| `CS.SLOT_NAME` | 0x0A | 0x21 | GET, SET | slot 0-15 | GET 32, SET 1-32 | NUL-terminated name. GET reads the live name. SET is deferred (poll `CS.STATUS`) |
| `CS.IR_CMD` | 0x0A | 0x34 | GET, SET | sub-slot 0-15 | GET 16, SET 16 | `IrCommand`. GET reads the live record. SET is deferred (poll `CS.STATUS`) |
| `CS.IR_LEARN_STATUS` | 0x0A | 0x31 | GET | none (0) | GET 8 | Learn result (3.6.1) |
| `CS.IR_LEARN_ARM` | 0x0A | 0x32 | SET (zero-length) | none (0) | SET 0 | Arm learn (3.6.1) |
| `CS.IR_LEARN_CANCEL` | 0x0A | 0x33 | SET (zero-length) | none (0) | SET 0 | Cancel learn |
| `CS.SAVE` | 0x0A | 0x18 | SET (zero-length) | none (0) | SET 0 | Deferred (poll `CS.STATUS`) |
| `CS.REVERT` | 0x0A | 0x19 | SET (zero-length) | none (0) | SET 0 | Deferred (poll `CS.STATUS`) |

### 3.1 Transport note (UART / I2C)

Every one of these commands works identically over USB, UART, and I2C (the
transport-neutral paged dispatcher, `vc_dispatch()`). The request direction
selects GET or SET for a command that has both. The four actions
(`CS.IR_LEARN_ARM`, `CS.IR_LEARN_CANCEL`, `CS.SAVE`, `CS.REVERT`) are
zero-length SETs. A request the dispatcher or handler refuses STALLs on USB,
and UART and I2C return the `VC_*` result in the response status byte. Every
transport can read the reason from `SYS.LAST_RESULT` (see `../commands.md`).

### 3.2 Deferred-apply model (`CS.BINDING`, `CS.IR_CMD`)

A `CS.BINDING` SET does **not** apply synchronously. The dispatcher checks the
slot index and payload length, the handler latches the 24-byte binding into a
pending buffer, and the SET is ACKed at once (no reply payload). The main
loop then:

1. Runs `control_surfaces_apply_binding` (releases the slot's old pins, validates
   the new binding, claims the new pins, seeds runtime state).
2. Records the result in `last_status` / `last_slot`.
3. **Marks the live config dirty on `PIN_CONFIG_SUCCESS`.** Nothing is written
   to flash; the apply is a live preview until `CS.SAVE` (section 3.5).

A `CS.IR_CMD` SET follows the identical model for a 16-byte `IrCommand`
into a sub-slot, reported in `last_slot` as `0x80 | sub-slot`. A rejected SET
of either kind leaves the previous binding/command intact and the dirty flag
untouched.

On accept, the handler immediately records `CS_STATUS_PENDING` (`0x16`) in
`last_status` / `last_slot`; the main-loop apply then overwrites it with the
real result. The host learns the outcome by polling `CS.STATUS` until
`last_status != CS_STATUS_PENDING` for the slot named in `last_slot`. A short
poll (a few ms) is ample; the apply is GPIO/engine work only.

If the slot index in `wValue` is out of range (binding slot `>= 16`, IR
sub-slot `>= 16`), the SET STALLs with `VC_ERR_ADDRESS`. A payload other than
the record size (24 or 16 bytes) STALLs with `VC_ERR_LENGTH`. Neither queues
an apply or touches the status packet. A SET arriving while a previous SET of
the same kind is still queued for the main-loop apply is dropped: it STALLs
with `VC_ERR_BUSY` and records `CS_STATUS_BUSY` (`0x1B`). A host that polls
for the PENDING result before sending the next SET (as this section
prescribes) never sees it.

Because binding SETs, IR command SETs, name SETs, save, and revert all report
through the single `last_status` / `last_slot` channel, a host should let each
deferred operation resolve (PENDING clears) before issuing the next one of
**any** kind; otherwise the later operation's result overwrites the earlier
one's in the shared channel (the per-slot `slot_status[]` / `ir_cmd_status[]`
arrays still hold each slot's verdict).

### 3.3 Status codes

`0x00`-`0x05` reuse the shared `PIN_CONFIG_*` namespace (config.h); Control
Surfaces extends it from `0x10`.

| Code | Name | Meaning |
|------|------|---------|
| `0x00` | `PIN_CONFIG_SUCCESS` | applied (or slot cleared) |
| `0x01` | `PIN_CONFIG_INVALID_PIN` | pin out of range, or an encoder's two pins are equal |
| `0x02` | `PIN_CONFIG_PIN_IN_USE` | pin already claimed by another peripheral or a non-shareable binding |
| `0x03` | `PIN_CONFIG_INVALID_OUTPUT` | (shared namespace; not produced by CS) |
| `0x04` | `PIN_CONFIG_OUTPUT_ACTIVE` | (shared namespace; not produced by CS) |
| `0x05` | `PIN_CONFIG_INVALID_PARAM` | (shared namespace; not produced by CS) |
| `0x10` | `CS_STATUS_INVALID_SLOT` | slot index >= 16. Internal only: a host SET with a bad index is refused with `VC_ERR_ADDRESS` before any status is posted |
| `0x11` | `CS_STATUS_INVALID_TYPE` | `type` >= `CS_TYPE_COUNT` |
| `0x12` | `CS_STATUS_INVALID_NOUN` | `noun` >= `CS_NOUN_COUNT` |
| `0x13` | `CS_STATUS_INVALID_ACTION` | `action` invalid, or not allowed for this type+noun (including a platform-disabled noun, whose action mask is 0) |
| `0x14` | `CS_STATUS_INVALID_VALUE` | `value` / `step` / `range` out of bounds, unknown `flags` bits, misused ACCEL/REPEAT flag, non-zero reserved bytes, or INVERT mismatch on a shared button pin |
| `0x15` | `CS_STATUS_PIN_NOT_ADC` | a pot was assigned a non-ADC GPIO (not 26-28) |
| `0x16` | `CS_STATUS_PENDING` | SET accepted; the main-loop apply has not run yet (poll again) |
| `0x17` | `CS_STATUS_INVALID_TARGET` | a `targets` bit or `index` not valid for the noun, a targeted noun with no channels, or a non-zero field on an untargeted noun |
| `0x18` | `CS_STATUS_INVALID_EVENT` | bad `event` value, an event on a non-button, or MOMENTARY/REPEAT bound to a non-press event |
| `0x19` | `CS_STATUS_PWM_CONFLICT` | PWM LED collides with another PWM LED on the same PWM slice+channel |
| `0x1A` | `CS_STATUS_EVENT_IN_USE` | another button binding already has this GPIO+event pair |
| `0x1B` | `CS_STATUS_BUSY` | SET dropped (and refused with `VC_ERR_BUSY`); a previous SET of the same kind is still queued for apply (retry after polling); also a save/revert while one is already queued |
| `0x1C` | `CS_STATUS_FLASH_ERROR` | the directory persist failed (`CS.SAVE`) |
| `0x1D` | `CS_STATUS_IR_IN_USE` | another slot already holds the IR component (one receiver per device) |
| `0x1E` | `CS_STATUS_NO_IR` | learn was armed with no live `CS_TYPE_IR` binding |
| `0x26` | `CS_STATUS_INVALID_AUX` | the target slot is not an auxiliary output, or `CS_NOUN_AUX_LEVEL` targets a non-PWM aux slot (`control_surfaces_aux_spec.md`) |
| `0x27` | `CS_STATUS_INVALID_TRIGGER` | an automation trigger has a bad term, flag or reserved byte (`automations_spec.md` section 6) |
| `0x28` | `CS_STATUS_CONDITION_FALSE` | a macro whose automation gates manual fires was refused because a condition is false |

### 3.4 Per-slot names (`CS.SLOT_NAME`)

Each of the 16 slots carries a device-persistent user label (`CS_NAME_LEN` =
32 bytes, NUL-terminated; same convention as preset and channel names), so an
app on any host, or an external MCU on UART/I2C, can show what a given control
is for ("Sub Level", "Mute All") without out-of-band knowledge.

Semantics:

- **Names are slot metadata, independent of the binding.** Setting or clearing
  a binding leaves the slot's name untouched, and a name may be set for a slot
  that has no binding yet. Clear a name explicitly by sending a payload of one
  NUL byte.
- **Persistence** is device-global in the preset directory (V10), next to the
  binding table; saved names survive preset changes and factory reset (an
  unsaved live name is preview state and is lost on reboot, section 3.5).
  All-zero = unnamed, so a fresh directory needs no seeding.
- A `CS.SLOT_NAME` SET uses the **same deferred model** as the binding SET
  (section 3.2): the handler validates the slot, latches the name, records
  `CS_STATUS_PENDING` in `last_status`/`last_slot`, and the main loop applies
  it to the live name table and overwrites the status with
  `PIN_CONFIG_SUCCESS`. Binding and name SETs share the single status
  channel; poll `CS.STATUS` until the PENDING result resolves before
  sending the next SET of either kind. A name SET arriving while a previous
  name SET is still queued STALLs with `VC_ERR_BUSY` and records
  `CS_STATUS_BUSY`. An empty payload, or one longer than 32 bytes, STALLs with
  `VC_ERR_LENGTH` and records nothing. Payloads longer than 31 characters are
  truncated.
- A `CS.SLOT_NAME` GET is synchronous and reads the live name table; it always
  returns 32 bytes with guaranteed NUL termination. While `dirty` is set the
  returned name may be an unsaved preview.
- Names are **not** part of `WireBulkParams` and emit **no notification**;
  a host that cares about cross-host renames re-reads the 16 names on
  connect (16 GETs, one round trip each).
- Names are **inside the Apply/Save/Revert preview** (section 3.5), exactly
  like bindings and IR commands: a name SET is live-only and sets `dirty`,
  `CS.SAVE` persists the names with the rest of the config, and
  `CS.REVERT` restores the stored names.

### 3.5 Apply / Save / Revert (`CS.SAVE` / `CS.REVERT`)

Binding, IR command, and slot-name SETs are **live-only previews**: they
claim pins and start behaving immediately, but nothing is written to flash.
This lets a host wire up a panel or a remote, try it, and only then commit:

- **Apply** = a `CS.BINDING` / `CS.IR_CMD` / `CS.SLOT_NAME` SET.
  Each successful apply sets the `dirty` flag in the status packet.
- **Save** = `CS.SAVE`: persists the **whole live config** (the 16
  bindings, the 8 IR commands, and the 16 slot names together) in one
  directory-sector flash write, then clears `dirty`. Deferred like a SET: the
  zero-length SET is ACKed, records `CS_STATUS_PENDING` with `last_slot = 0xFF`,
  and the main loop overwrites it with `PIN_CONFIG_SUCCESS` or
  `CS_STATUS_FLASH_ERROR`.
- **Revert** = `CS.REVERT`: discards the preview by re-applying the
  stored config from the directory cache (releases and reclaims GPIOs, PWM
  slices, and the IR receiver exactly as at boot), then clears `dirty`. Same
  deferred acknowledgement shape (`last_slot = 0xFF`); no flash write.
- A save or revert issued while either is still queued STALLs with
  `VC_ERR_BUSY`, records `CS_STATUS_BUSY` and does nothing.
- **A reboot is an implicit revert**: unsaved changes do not survive power
  loss. That is the preview semantics, not a defect.

Hosts should surface `dirty` ("unsaved changes") and offer Save / Revert
whenever it is set. Serialize SETs against save/revert per section 3.2.

### 3.6 IR commands and learning (`CS.IR_CMD`, `CS.IR_LEARN_*`)

Prerequisite: a live `CS_TYPE_IR` binding (the receiver; sections 2.7, 6.8).
Commands may be SET before the component exists; they validate and store, and
activate the moment the component comes up (`ir_active_mask` tracks this).

`CS.IR_CMD` writes and reads one 16-byte
`IrCommand` sub-slot (deferred model, section 3.2). A command whose
`protocol` is `NONE` (all-zero record) clears the sub-slot.

#### 3.6.1 Learn flow (`CS.IR_LEARN_ARM`, `CS.IR_LEARN_STATUS`, `CS.IR_LEARN_CANCEL`)

1. Host sends the zero-length SET `CS.IR_LEARN_ARM`. With no live IR
   component the request is refused with `VC_ERR_STATE` (a STALL on USB, the
   code in the status byte on UART/I2C) and records `CS_STATUS_NO_IR`. During
   a revert it is refused with `VC_ERR_BUSY`. Otherwise it is ACKed and the
   firmware listens on the receiver for up to **10 seconds**.
2. The user presses the desired button on the remote. The first cleanly
   decoded press is captured (NEC repeat frames and undecodable noise are
   ignored); normal command dispatch is suppressed while armed, and a button
   held into the arm is released first, so teaching a code never actuates
   anything.
3. Completion is pushed on the notification stream as event `0x0A`
   (section 7.5.1) with the state (`2` = done, `3` = timeout), the protocol,
   and the code. Hosts without the notify stream (e.g. I2C) poll
   `CS.IR_LEARN_STATUS`, which returns 8 bytes:
   `{state, protocol, 0, 0, code_le32}`; `ir_learn_state` in the status
   packet carries the same state.
4. The host writes the captured protocol+code into an `IrCommand` along with
   the chosen noun/action and sends it via `CS.IR_CMD`, then
   `CS.SAVE` when the user commits.

`CS.IR_LEARN_CANCEL` cancels an armed learn (state returns to idle, no
notification). Re-arming replaces a previous result. Removing the IR
component while armed aborts the learn as a timeout (with the notification),
since it can never complete without a receiver.

---

## 4. Capability / validity model

A binding is valid iff its `action` bit is set in **both** the type's action mask
and the noun's action mask, its `event` obeys the button rules, its
`targets`/`index` address existing channels/bands, its numeric operands are in
range for the noun's kind and unit, and its pins pass the conflict checks.
Validation order: type -> noun -> action-in-range -> flags/reserved ->
action-allowed-by-type-AND-noun -> event -> targets/index -> value/step/range ->
pins -> PWM slice.

> **Hosts MUST build their UI from `CS.CAPS` and `CS.NOUN_DESC` at runtime, not from
> hardcoded tables.** The firmware serves these exact tables, so a host that
> reads them can never disagree with the device about which combinations are
> legal, and new types/nouns/actions in a future firmware appear in the UI with
> no host change. The tables below are the current (version 2) values, shown so
> an integrator can reason about them; treat them as illustrative, not as a
> substitute for reading the caps at connect time.

### 4.1 Reading the caps responses

- `CS.CAPS` -> 51-byte `CsCapsHeader`: version, limits,
  the type table (indexed by `CsType`, `type_count` entries), and the v3 tail
  (`max_ir_commands`, `max_macros`, `max_macro_steps`).
- `CS.NOUN_DESC`, `wValue = 0..noun_count-1` (a noun index) -> 12-byte
  `CsNounDesc` for that noun. An out-of-range noun is refused with
  `VC_ERR_ADDRESS` (a STALL on USB, the code in the status byte on UART/I2C).
- A noun whose `actions == 0` is unavailable on this platform or build
  (`ADAT_ACTIVE` and the upmixer nouns on RP2040, the `BT_*` nouns without a
  radio build); grey it out. Exception (caps v24): with `CS_NDF_DISPLAY` in
  `dflags` the noun is available as a display page line only. A host that
  predates v24 sees `actions == 0` and greys it out, which is safe.

### 4.2 Type table (`CsType` -> allowed actions, pins, class)

| `CsType` | Value | Allowed actions | `actions` mask | Pins | Pin class |
|----------|-------|-----------------|----------------|------|-----------|
| `CS_TYPE_NONE` | 0 | (none; clears the slot) | `0x0000` | 0 | ANY |
| `CS_TYPE_BUTTON` | 1 | `INC`, `DEC`, `TOGGLE`, `SET`, `TRIGGER`, `MOMENTARY` | `0x02BC` | 1 | ANY |
| `CS_TYPE_SWITCH` | 2 | `FOLLOW` | `0x0040` | 1 | ANY |
| `CS_TYPE_POT` | 3 | `ADJUST` | `0x0001` | 1 | **ADC** |
| `CS_TYPE_ENCODER` | 4 | `STEP` | `0x0002` | 2 | ANY |
| `CS_TYPE_LED` | 5 | `IND_EQUALS`, `IND_ABOVE` | `0x0500` | 1 | ANY |
| `CS_TYPE_LED_PWM` | 6 | `IND_EQUALS`, `IND_ABOVE`, `IND_LEVEL` | `0x0D00` | 1 | ANY |
| `CS_TYPE_IR` | 7 | `INC`, `DEC`, `TOGGLE`, `SET`, `TRIGGER`, `MOMENTARY` (its **commands**; the container binding carries `noun = action = 0`) | `0x02BC` | 1 | ANY |
| `CS_TYPE_DISPLAY` | 8 | (none; **container**, content set with `0x27`-`0x2B`) | `0x0000` | 2 | ANY |
| `CS_TYPE_AUX_OUT` | 9 | (none; **container**, driven through `CS_NOUN_AUX`) | `0x0000` | 1 | ANY |
| `CS_TYPE_AUX_PWM` | 10 | (none; **container**, driven through `CS_NOUN_AUX` and `CS_NOUN_AUX_LEVEL`) | `0x0000` | 1 | ANY |

A container type owns its pins and carries no noun or action of its own.
Controls address it by noun instead, which is why its action mask is
`0x0000`. `CS_TYPE_DISPLAY` is specified in
`control_surfaces_display_spec.md`, the two auxiliary output types in
`control_surfaces_aux_spec.md`.

Action bit positions (`CS_ACT_BIT(a) = 1 << a`): `ADJUST`=0, `STEP`=1, `INC`=2,
`DEC`=3, `TOGGLE`=4, `SET`=5, `FOLLOW`=6, `TRIGGER`=7, `IND_EQUALS`=8,
`MOMENTARY`=9, `IND_ABOVE`=10, `IND_LEVEL`=11.

The `CS_TYPE_IR` container binding itself is validated differently from every
other type: `noun`, `action`, `event`, `targets`, `index`, `value`, `step`,
and both range fields must all be 0 (`CS_STATUS_INVALID_VALUE` otherwise),
`CS_FLAG_INVERT` is the only legal flag, and a second live IR binding is
`CS_STATUS_IR_IN_USE`. Its action mask exists for the host UI and for
validating its **commands**: an `IrCommand` is valid iff its action bit is in
both this mask and the noun's mask, exactly like a button binding (the noun
table, targets, units, and value/step bounds of sections 4.3, 4.4, and 2.1
apply unchanged).

### 4.3 Noun table (`CsNoun` -> kind, unit, range, target, allowed actions)

Action-mask groups used below:

- **CONT-RW** `0x0C2F` = `ADJUST | STEP | INC | DEC | SET | IND_ABOVE | IND_LEVEL`
- **BOOL-RW** `0x0370` = `TOGGLE | SET | FOLLOW | MOMENTARY | IND_EQUALS`
- **ENUM-RW** `0x012E` = `STEP | INC | DEC | SET | IND_EQUALS`
- **BOOL-RO / ENUM-RO** `0x0100` = `IND_EQUALS`
- **CONT-RO** `0x0C00` = `IND_ABOVE | IND_LEVEL`

| `CsNoun` | Value | Kind | Unit | Range / enum_count | Target | Actions |
|----------|-------|------|------|--------------------|--------|---------|
| `USER_VOLUME` | 0 | CONT | DB | -60..0 dB | - | CONT-RW |
| `MASTER_VOLUME` | 1 | CONT | DB | -127..0 dB | - | CONT-RW |
| `USER_MUTE` | 2 | BOOL | - | - | - | BOOL-RW |
| `LOUDNESS` | 3 | BOOL | - | - | - | BOOL-RW |
| `CROSSFEED` | 4 | BOOL | - | - | - | BOOL-RW |
| `LEVELLER` | 5 | BOOL | - | - | - | BOOL-RW |
| `PRESET` | 6 | ENUM | - | 10 | - | ENUM-RW, deferred |
| `INPUT_SOURCE` | 7 | ENUM | - | 3 (USB/SPDIF/I2S) | - | ENUM-RW, deferred |
| `CLIP` | 8 | BOOL | - | - | - | `TRIGGER \| IND_EQUALS` (`0x0180`) |
| `EQ_BYPASS` | 9 | BOOL | - | 1 = bypassed | - | BOOL-RW |
| `LG_SYNC` | 10 | BOOL | - | - | - | BOOL-RW |
| `CROSSFEED_PRESET` | 11 | ENUM | - | 4 (default/chu-moy/meier/custom) | - | ENUM-RW |
| `CROSSFEED_ITD` | 12 | BOOL | - | - | - | BOOL-RW |
| `LEVELLER_AMOUNT` | 13 | CONT | PERCENT | 0..100 % | - | CONT-RW |
| `LEVELLER_SPEED` | 14 | ENUM | - | 3 (slow/medium/fast) | - | ENUM-RW |
| `LEVELLER_LOOKAHEAD` | 15 | BOOL | - | - | - | BOOL-RW |
| `PREAMP` | 16 | CONT | DB | -24..+24 dB | INPUT_CH | CONT-RW |
| `OUTPUT_GAIN` | 17 | CONT | DB | -60..+12 dB | OUTPUT_CH | CONT-RW |
| `OUTPUT_MUTE` | 18 | BOOL | - | - | OUTPUT_CH | BOOL-RW |
| `OUTPUT_ENABLE` | 19 | BOOL | - | - | OUTPUT_CH | BOOL-RW |
| `FILTER_FREQ` | 20 | CONT | HZ | 20..20000 Hz | DSP_BAND | CONT-RW, deferred |
| `FILTER_GAIN` | 21 | CONT | DB | -24..+24 dB | DSP_BAND (PEQ only) | CONT-RW, deferred |
| `FILTER_Q` | 22 | CONT | Q | 0.1..10 | DSP_BAND (PEQ only) | CONT-RW, deferred |
| `FILTER_TYPE` | 23 | ENUM | - | 11 (PEQ `FilterType` 0-10) | DSP_BAND (PEQ only) | ENUM-RW, deferred |
| `FILTER_BYPASS` | 24 | BOOL | - | 1 = bypassed | DSP_BAND | BOOL-RW, deferred |
| `SIGGEN` | 25 | BOOL | - | 1 = running | - | BOOL-RW |
| `DAC_MUTE_TEST` | 26 | BOOL | - | - | - | `TRIGGER` (`0x0080`) |
| `CLIP_CH` | 27 | BOOL | - | read-only | DSP_CH | BOOL-RO |
| `LEVEL` | 28 | CONT | DB | -60..0 dB, read-only | DSP_CH | CONT-RO |
| `SPDIF_LOCK` | 29 | BOOL | - | read-only | - | BOOL-RO |
| `SAMPLE_RATE` | 30 | ENUM | - | 3 (0=44.1k, 1=48k, 2=96k), read-only | - | ENUM-RO |
| `USB_STREAMING` | 31 | BOOL | - | read-only | - | BOOL-RO |
| `ADAT_ACTIVE` | 32 | BOOL | - | read-only; **RP2350 only** (mask 0 on RP2040) | - | BOOL-RO |
| `LG_PRESENT` | 33 | BOOL | - | read-only | - | BOOL-RO |
| `LG_MUTED` | 34 | BOOL | - | read-only | - | BOOL-RO |
| `UPMIX` | 35 | BOOL | - | **RP2350 only** (mask 0 on RP2040) | - | BOOL-RW |
| `UPMIX_CENTER_MODE` | 36 | ENUM | - | 3 (Sinner/Logician/Off); **RP2350 only** | - | ENUM-RW |
| `UPMIX_SURROUND_MODE` | 37 | ENUM | - | 3 (Off/Sinner/Logician); **RP2350 only** | - | ENUM-RW |
| `UPMIX_STRENGTH` | 38 | CONT | PERCENT | 0..100 %; **RP2350 only** | - | CONT-RW |
| `UPMIX_WIDTH` | 39 | CONT | PERCENT | 0..100 %; **RP2350 only** | - | CONT-RW |
| `UPMIX_PRESENCE` | 40 | CONT | DB | -12..+12 dB; **RP2350 only** | - | CONT-RW |
| `PSYBASS` | 41 | BOOL | - | - | - | BOOL-RW |
| `PSYBASS_CUTOFF` | 42 | CONT | HZ | 30..300 Hz | - | CONT-RW |
| `PSYBASS_HARMONICS` | 43 | CONT | DB | -24..+12 dB | - | CONT-RW |
| `PSYBASS_DRIVE` | 44 | CONT | DB | 0..+18 dB | - | CONT-RW |
| `PSYBASS_CHARACTER` | 45 | CONT | PERCENT | 0..100 % | - | CONT-RW |
| `PSYBASS_ORIGINAL` | 46 | CONT | DB | -60..0 dB | - | CONT-RW |
| `OUTPUT_DELAY` | 47 | CONT | MS | 0..21 ms (RP2040) / 0..42 ms (RP2350) | OUTPUT_CH | CONT-RW |
| `PRESET_RELOAD` | 48 | BOOL | - | - | - | `TRIGGER` (`0x0080`) |
| `LOUDNESS_SPL` | 49 | CONT | DB | 40..100 dB SPL | - | CONT-RW |
| `LOUDNESS_INTENSITY` | 50 | CONT | PERCENT | 0..127 % | - | CONT-RW |
| `INPUT_LEVEL_MAX` | 51 | CONT | DB | -60..0 dB | - | CONT-RO |
| `SUBHARM` | 57 | BOOL | - | - | - | BOOL-RW |
| `SUBHARM_LOW` | 58 | CONT | DB | -30..+6 dB (-30 = band off) | - | CONT-RW |
| `SUBHARM_HIGH` | 59 | CONT | DB | -30..+6 dB (-30 = band off) | - | CONT-RW |
| `SUBHARM_BOOST` | 60 | CONT | DB | 0..+6 dB | - | CONT-RW |
| `AUX` | 68 | BOOL | - | auxiliary output on/off, no audio meaning | AUX | BOOL-RW |
| `AUX_LEVEL` | 69 | CONT | PERCENT | 0..100 % (`CS_TYPE_AUX_PWM` slots only) | AUX | CONT-RW |
| `TUBE` | 70 | BOOL | - | - | - | BOOL-RW |
| `TUBE_DRIVE` | 71 | CONT | DB | -30..+24 dB | - | CONT-RW |
| `TUBE_TYPE` | 72 | ENUM | - | 17 (0 = Custom, 1..16 = tube styles) | - | ENUM-RW |
| `TUBE_MIX` | 73 | CONT | PERCENT | 0..100 % (dry/wet) | - | CONT-RW |
| `LIMITER` | 74 | BOOL | - | - | OUTPUT_CH | BOOL-RW |
| `LIMITER_THRESHOLD` | 75 | CONT | DB | -30..0 dB | OUTPUT_CH | CONT-RW |
| `LIMITER_RELEASE` | 76 | CONT | MS_LOG | 10..1000 ms | OUTPUT_CH | CONT-RW |
| `LIMITER_LINK` | 77 | ENUM | - | 5 (0 = unlinked, 1..4 = link group) | OUTPUT_CH | ENUM-RW |
| `LIMITER_GR` | 78 | CONT | DB | 0..30 dB, read-only | OUTPUT_CH | CONT-RO |
| `PRESET_SAVE` | 79 | BOOL | - | - | - | `TRIGGER` (`0x0080`) |
| `OUTPUT_LATENCY` | 80 | ENUM | - | 7 (value = option ID - 1: 0.67, 1, 2, 3, 4, 6, 8 ms) | - | ENUM-RW |
| `BT_PLAY` | 81 | BOOL | - | radio builds only (mask 0 elsewhere) | - | `TRIGGER` (`0x0080`) |
| `BT_PAUSE` | 82 | BOOL | - | radio builds only | - | `TRIGGER` |
| `BT_STOP` | 83 | BOOL | - | radio builds only | - | `TRIGGER` |
| `BT_NEXT` | 84 | BOOL | - | radio builds only | - | `TRIGGER` |
| `BT_PREV` | 85 | BOOL | - | radio builds only | - | `TRIGGER` |
| `BT_PLAY_PAUSE` | 86 | BOOL | - | radio builds only | - | `TRIGGER` |
| `BT_TITLE` | 87 | TEXT | - | up to 63 bytes of UTF-8; `dflags` `CS_NDF_DISPLAY` in radio builds only | - | none (0) |
| `BT_ARTIST` | 88 | TEXT | - | up to 47 bytes; as `BT_TITLE` | - | none (0) |
| `BT_ALBUM` | 89 | TEXT | - | up to 47 bytes; as `BT_TITLE` | - | none (0) |
| `BT_PLAYING` | 90 | BOOL | - | radio builds only (mask 0 elsewhere) | - | BOOL-RO |
| `BT_PROGRESS` | 91 | CONT | PERCENT | 0..100 %, read-only; radio builds only (mask 0 elsewhere) | - | CONT-RO |
| `BT_NOW_PLAYING` | 92 | TEXT | - | two lines: `Title - Artist` over the track times; takes a level bar (track progress); as `BT_TITLE` | - | none (0) |
| `BT_TRACK` | 93 | TEXT | - | two lines: the title over `Artist - Album`; as `BT_TITLE` | - | none (0) |
| `WIFI_STATUS` | 94 | TEXT | - | two lines: the network name over the join state; as `BT_TITLE` | - | none (0) |
| `WIFI_IP` | 95 | TEXT | - | the DHCP address; as `BT_TITLE` | - | none (0) |
| `WIFI_RSSI` | 96 | CONT | DB | -100..-20 dBm, read-only; -100 while not joined; radio builds only (mask 0 elsewhere) | - | CONT-RO |
| `WIFI_CONNECTED` | 97 | BOOL | - | read-only; radio builds only (mask 0 elsewhere) | - | BOOL-RO |
| `WIFI_ENABLE` | 98 | BOOL | - | radio builds only (mask 0 elsewhere) | - | `TOGGLE`, `SET`, `FOLLOW`, `IND_EQUALS` |
| `BT_ENABLE` | 99 | BOOL | - | radio builds only (mask 0 elsewhere); set up from USB only | - | as `WIFI_ENABLE` |
| `AIRPLAY_ENABLE` | 100 | BOOL | - | radio builds with AirPlay only (mask 0 elsewhere); set up from USB only | - | as `WIFI_ENABLE` |
| `BT_STREAM` | 101 | TEXT | - | the Bluetooth receiver's state or stream summary; as `BT_TITLE` | - | none (0) |
| `BT_BITRATE` | 102 | CONT | KBPS | 0..1000 kbit/s, read-only; 0 while not streaming; radio builds only (mask 0 elsewhere) | - | CONT-RO |
| `BT_SIGNAL` | 103 | CONT | DB | -100..-20 dBm, read-only; -100 with no reading; radio builds only (mask 0 elsewhere) | - | CONT-RO |
| `BT_BUFFER` | 104 | CONT | MS_LOG | 1..500 ms, read-only; 0 while Bluetooth is not playing; radio builds only (mask 0 elsewhere) | - | CONT-RO |
| `AIRPLAY_STREAM` | 105 | TEXT | - | the AirPlay receiver's state or stream summary; radio builds with AirPlay only (dflags 0 elsewhere) | - | none (0) |
| `AIRPLAY_BITRATE` | 106 | CONT | KBPS | 0..2000 kbit/s, read-only; 0 while not streaming; radio builds with AirPlay only (mask 0 elsewhere) | - | CONT-RO |
| `SPDIF_FORMAT` | 107 | ENUM 4 | - | 0 PCM, 1 AC-3, 2 DTS, 3 other, read-only; 0 while the input is not S/PDIF | - | `IND_EQUALS` |
| `BT_CONNECTED` | 108 | BOOL | - | a phone is connected, read-only; radio builds only (mask 0 elsewhere) | - | BOOL-RO |
| `PRESET_PREVIOUS` | 109 | BOOL | - | loads the last preset that differs from the active one | - | `TRIGGER` |
| `AUTOMATION_ARM` | 110 | BOOL | - | the automation arm switch | - | BOOL-RW |
| `TONE` | 111 | BOOL | - | tone controls on or off | - | BOOL-RW |
| `TONE_BASS` | 112 | CONT | DB | -12..12 dB | - | CONT-RW |
| `TONE_TREBLE` | 113 | CONT | DB | -12..12 dB | - | CONT-RW |
| `TONE_TILT` | 114 | CONT | DB | -12..12 dB | - | CONT-RW |

The *effective* legal action set for a (type, noun) pair is the bitwise AND of
its two masks. Example: an encoder (`STEP` only) on `USER_MUTE` (bool, no
`STEP`) has an empty intersection and is rejected with
`CS_STATUS_INVALID_ACTION`.

### 4.4 Targets

`targets` is a bit mask. `CsNounDesc.target_kind` says what a bit addresses and
`target_count` gives the number of valid bits (it reflects the platform: RP2350
has 8 input channels and 8 outputs, RP2040 has 2 and 4). A channel or band noun
takes one or more bits, and an aux noun exactly one. Several bits make one
control act on all of those channels (`control_surfaces_macros_spec.md`).

| `target_kind` | Value | Bit N of `targets` means | `index` means |
|---------------|-------|----------------|----------------|
| `CS_TARGET_NONE` | 0 | (`targets` must be 0) | (must be 0) |
| `CS_TARGET_INPUT_CH` | 1 | input channel 0..N-1 | (must be 0) |
| `CS_TARGET_OUTPUT_CH` | 2 | output channel 0..N-1 | (must be 0) |
| `CS_TARGET_DSP_CH` | 3 | DSP channel (inputs first, then outputs) | (must be 0) |
| `CS_TARGET_DSP_BAND` | 4 | DSP channel | filter band |
| `CS_TARGET_AUX` | 5 | binding slot 0..15 holding a `CS_TYPE_AUX_OUT` / `CS_TYPE_AUX_PWM` component | (must be 0) |

Valid bands for `CS_TARGET_DSP_BAND`: PEQ bands `0..channel_band_counts-1`
(currently 10 per channel), plus, for `FILTER_FREQ` and `FILTER_BYPASS` only,
the crossover bands `20..23` **on output channels only** (matching the EQ
handler's addressing; see crossover_filters_spec.md). `FILTER_GAIN`, `FILTER_Q`
and `FILTER_TYPE` are PEQ-only. The band must exist on every selected channel.
Anything else is `CS_STATUS_INVALID_TARGET`.

---

## 5. Nouns reference

Each noun maps to an existing vendor command; the engine resolves an absolute
target and dispatches it.

| Noun | Underlying command | Value semantics |
|------|--------------------|-----------------|
| `USER_VOLUME` | `ROUTE.USER_VOLUME` (float dB) | The user/OS-slider volume, shared with UAC1; range -60..0 dB. |
| `MASTER_VOLUME` | `ROUTE.MASTER_VOLUME` (float dB) | Device output ceiling; range -127..0 dB. The `-128 dB` mute sentinel is **not reachable** from a pot or encoder; use a mute noun. |
| `USER_MUTE` | `ROUTE.USER_MUTE` (uint8 0/1) | User mute, shared with UAC1. |
| `LOUDNESS` | `DYN.LOUDNESS_ENABLE` (uint8) | Loudness compensation enable. |
| `CROSSFEED` | `FX.CROSSFEED_ENABLE` (uint8) | Crossfeed enable. |
| `LEVELLER` | `DYN.LEVELLER_ENABLE` (uint8) | Volume leveller enable. |
| `PRESET` | `STORE.PRESET_LOAD` (zero-length SET, `wValue` = slot) | Active preset 0-9, deferred pipeline-safe load. **Stepping moves across OCCUPIED slots only.** |
| `INPUT_SOURCE` | `INPUT.SOURCE` (uint8) | 0 = USB, 1 = SPDIF, 2 = I2S. |
| `CLIP` | `MEAS.CLIP_CLEAR` (zero-length SET) | Any-channel clip latch. LED (`IND_EQUALS`, value 1): lit while any clip bit is set. Button (`TRIGGER`): clears all clip flags. |
| `EQ_BYPASS` | `FILTER.EQ_BYPASS` (uint8) | Master EQ bypass; value 1 = EQ bypassed. |
| `LG_SYNC` | `INPUT.LG_SOUND_SYNC_ENABLE` (uint8) | LG Sound Sync enable. |
| `CROSSFEED_PRESET` | `FX.CROSSFEED_PRESET` (uint8) | Crossfeed voicing 0-3; INC+WRAP makes a preset-cycle button. |
| `CROSSFEED_ITD` | `FX.CROSSFEED_ITD` (uint8) | Crossfeed inter-aural time delay enable. |
| `LEVELLER_AMOUNT` | `DYN.LEVELLER_AMOUNT` (float) | Leveller strength 0..100 %. |
| `LEVELLER_SPEED` | `DYN.LEVELLER_SPEED` (uint8) | 0 slow, 1 medium, 2 fast. |
| `LEVELLER_LOOKAHEAD` | `DYN.LEVELLER_LOOKAHEAD` (uint8) | Lookahead enable (toggling resets the leveller delay line; that is the handler's documented behavior, not a CS side effect). |
| `PREAMP` | `ROUTE.PREAMP` (`wValue` = `target`, float dB) | Per-input-channel preamp, -24..+24 dB bindable span. |
| `OUTPUT_GAIN` | `ROUTE.OUTPUT_GAIN` (`wValue` = `target`, float dB) | Per-output gain, -60..+12 dB bindable span. |
| `OUTPUT_MUTE` | `ROUTE.OUTPUT_MUTE` (`wValue` = `target`, uint8) | Per-output soft mute. |
| `OUTPUT_ENABLE` | `ROUTE.OUTPUT_ENABLE` (`wValue` = `target`, uint8) | Per-output enable. Subject to the PDM/EQ-worker Core 1 interlock. A blocked enable is refused by the handler (`VC_ERR_STATE`) and not retried, so the switch/LED shows the true state. |
| `FILTER_FREQ` | `FILTER.BAND` (RMW of the 16-byte band, `wValue` = `(target << 8) \| index`) | Per-filter frequency, 20..20000 Hz, log stepping. Valid on PEQ bands and (outputs only) crossover bands 20-23; a sub-crossover frequency knob is `target = <sub output>`, `index = 20`. |
| `FILTER_GAIN` | `FILTER.BAND` (RMW) | Per-filter gain, -24..+24 dB. PEQ bands only. |
| `FILTER_Q` | `FILTER.BAND` (RMW) | Per-filter Q, 0.1..10, log stepping. PEQ bands only. |
| `FILTER_TYPE` | `FILTER.BAND` (RMW) | PEQ `FilterType` 0-10 (flat, peaking, low-shelf, high-shelf, low-pass, high-pass, notch, all-pass, all-pass-1, low-shelf-1, high-shelf-1). PEQ bands only. |
| `FILTER_BYPASS` | `FILTER.BAND_BYPASS` (`wValue` = `(target << 8) \| index`, uint8) | Per-band user bypass; value 1 = bypassed. PEQ and (outputs only) crossover bands. |
| `SIGGEN` | `MEAS.SIGGEN_START` / `MEAS.SIGGEN_STOP` (zero-length SETs) | Test signal generator run state (uses the applied `SiggenConfig`). 1 = running (any non-idle state). `MOMENTARY` gives hold-to-test. |
| `DAC_MUTE_TEST` | `OUTPUT.DAC_MUTE_TEST` (zero-length SET) | `TRIGGER` pulses the DAC hardware mute for ~1 s so an installer can verify pin and polarity by ear. |
| `CLIP_CH` | (read-only) | Per-channel clip latch bit (`target` = DSP channel). Clearing is global via the `CLIP` noun. |
| `LEVEL` | (read-only) | Per-channel peak meter in dB (-60..0), `target` = DSP channel. Drives `IND_ABOVE` (signal-present LED) and `IND_LEVEL` (PWM meter LED). |
| `INPUT_LEVEL_MAX` | (read-only) | Loudest channel of the active input in dB (-60..0), untargeted; the max over `peaks[0..active_input_channel_count())`, gated on `pipeline_producer_is_streaming()` so a stopped stream reads -60 (the silence floor) instead of the last frozen peak. Signal presence for the whole source; with `IND_ABOVE` and `off_delay` it drives an amplifier trigger output (8.2g). |
| `SPDIF_LOCK` | (read-only) | 1 while the SPDIF receiver is locked. |
| `SAMPLE_RATE` | (read-only) | Enum for `IND_EQUALS`: LED lit while the pipeline rate equals 44.1/48/96 kHz. An unrecognised rate matches nothing. |
| `USB_STREAMING` | (read-only) | 1 while USB is the active input and the host stream is running. |
| `ADAT_ACTIVE` | (read-only, RP2350) | 1 while the ADAT output is streaming at a supported rate. |
| `LG_PRESENT` | (read-only) | 1 while an LG Sound Sync source is detected. |
| `LG_MUTED` | (read-only) | 1 while an LG source is present and reports muted. |
| `UPMIX` | `FX.UPMIX_ENABLE` (float) | Stereo upmixer enable (RP2350 only, mask 0 on RP2040; likewise the five nouns below). |
| `UPMIX_CENTER_MODE` | `FX.UPMIX_CENTER_MODE` (float) | Centre engine: 0 = Passive (fixed 0.7071 sum; displayed "Sinner"), 1 = Adaptive (correlation-steered extraction; displayed "Logician"), 2 = Off (no centre output, L/R untouched; surrounds keep working). INC+WRAP cycles. |
| `UPMIX_SURROUND_MODE` | `FX.UPMIX_SURROUND_MODE` (float) | Surround engine: 0 = Off, 1 = Passive (difference feed; displayed "Sinner"), 2 = Adaptive (Dolby low-complexity steering; displayed "Logician"). INC+WRAP cycles. |
| `UPMIX_STRENGTH` | `FX.UPMIX_STRENGTH` (float) | Centre extraction strength 0..100 %. |
| `UPMIX_WIDTH` | `FX.UPMIX_CENTER_WIDTH` (float) | Centre width 0..100 % (0 = full removal from L/R, 100 = phantom kept). |
| `UPMIX_PRESENCE` | `FX.UPMIX_PRESENCE` (float) | Centre presence bell -12..+12 dB (both centre modes). |
| `PSYBASS` | `FX.PSYBASS_ENABLE` (uint8 0/1) | Psychoacoustic bass enable. |
| `PSYBASS_CUTOFF` | `FX.PSYBASS_CUTOFF` (float Hz) | Speaker LF limit 30..300 Hz, log stepping. |
| `PSYBASS_HARMONICS` | `FX.PSYBASS_HARMONICS` (float dB) | Generated-harmonics mix level -24..+12 dB. |
| `PSYBASS_DRIVE` | `FX.PSYBASS_DRIVE` (float dB) | Odd-path clipper drive 0..18 dB. |
| `PSYBASS_CHARACTER` | `FX.PSYBASS_CHARACTER` (float %) | Even<->odd harmonic blend 0..100 % (warm to aggressive). |
| `PSYBASS_ORIGINAL` | `FX.PSYBASS_ORIGINAL` (float dB) | Original low-band level -60..0 dB. |
| `SUBHARM` | `FX.SUBHARM_ENABLE` (uint8 0/1) | Subharmonic synthesizer enable. |
| `SUBHARM_LOW` | `FX.SUBHARM_LOW` (float dB) | 24-36 Hz sub level -30..+6 dB; the floor turns the band off. |
| `SUBHARM_HIGH` | `FX.SUBHARM_HIGH` (float dB) | 36-56 Hz sub level -30..+6 dB; the floor turns the band off. |
| `SUBHARM_BOOST` | `FX.SUBHARM_BOOST` (float dB) | LF boost bell 0..+6 dB, applied after the subs are summed. |
| `OUTPUT_DELAY` | `ROUTE.OUTPUT_DELAY` (`wValue` = `target`, float ms) | Per-output delay; bindable span is the full delay ring at 48 kHz (21 ms RP2040 / 42 ms RP2350). At 96 kHz the pipeline clamps in samples, exactly as for a host-set delay; the ms value round-trips unclamped. |
| `PRESET_RELOAD` | `STORE.PRESET_LOAD` (zero-length SET, `wValue` = active slot) | `TRIGGER` reloads the currently active preset from flash via the deferred pipeline-safe path, discarding unsaved live edits. Device-global state (master volume in independent mode, output config, CS bindings) is untouched. |
| `LOUDNESS_SPL` | `DYN.LOUDNESS_REF` (float dB SPL) | Reference listening level 40..100 dB SPL: the level at which the ISO 226 compensation reads flat. Lower it and the curve engages sooner as volume drops. |
| `LOUDNESS_INTENSITY` | `DYN.LOUDNESS_INTENSITY` (float %) | Compensation depth, 100 % = the full ISO 226 contour difference. The vendor command accepts 0..200 %, but 8.8 percent caps the bindable span at 0..127 %. |
| `AUX` | `CS.AUX_STATE` (`wValue` = `target` = the aux slot, uint8 0/1) | Auxiliary output on/off; a pin with no audio meaning. See `control_surfaces_aux_spec.md`. |
| `AUX_LEVEL` | `CS.AUX_LEVEL` (`wValue` = `target` = the aux slot, uint16 LE 8.8 percent) | Auxiliary PWM output level, clamped at 100 % (25600). No rounding to whole percent, so any `step` is valid. |
| `TUBE` | `FX.TUBE_ENABLE` (float32 LE) | Tube preamp enable. The payload is a float32, not a byte, like every other `FX.TUBE_*` command. |
| `TUBE_DRIVE` | `FX.TUBE_DRIVE` (float32 LE) | Knee position with automatic makeup gain, -30..24 dB. Small-signal level does not change with the setting. |
| `TUBE_TYPE` | `FX.TUBE_TYPE` (float32 LE) | Tube style 0..16; 0 is Custom, 1..16 each load a bias / asymmetry / hardness / sag row. INC+WRAP cycles. Sent as an integer-valued float, which the handler rounds and clamps. |
| `TUBE_MIX` | `FX.TUBE_MIX` (float32 LE) | Dry/wet blend 0..100 %. |
| `LIMITER` | `DYN.LIMITER_ENABLE` (`wValue` = `target`, float32 LE) | Output limiter enable. On a linked output it switches every member of the link group, exactly as a host SET does. Enabling the first limiter or disabling the last one goes through the limiter's silent delay switch. |
| `LIMITER_THRESHOLD` | `DYN.LIMITER_THRESHOLD` (`wValue` = `target`, float32 LE) | Ceiling -30..0 dBFS; ganged across the link group. |
| `LIMITER_RELEASE` | `DYN.LIMITER_RELEASE` (`wValue` = `target`, float32 LE) | Release 10..1000 ms, log stepping (`CS_UNIT_MS_LOG`); ganged across the link group. |
| `LIMITER_LINK` | `DYN.LIMITER_LINK_GROUP` (`wValue` = `target`, float32 LE) | Link group 0..4, 0 = unlinked. Joining a group adopts the group's enable, threshold and release. INC+WRAP cycles. Sent as an integer-valued float. |
| `LIMITER_GR` | (read-only) | Gain reduction the output applied during the latest audio packet, in dB (0 = none), clamped to 30. Drives `IND_ABOVE` (a "limiting" LED) and `IND_LEVEL` (a PWM gain-reduction meter). |
| `PRESET_SAVE` | `STORE.PRESET_SAVE` (zero-length SET, `wValue` = active slot) | `TRIGGER` saves the live state to the currently active preset slot via the deferred pipeline-safe path a host save takes. Device-global state (output config in independent mode, CS bindings) is not saved; those keep `STORE.OUTPUT_CONFIG_SAVE` and `CS.SAVE`. |
| `OUTPUT_LATENCY` | `OUTPUT.LATENCY` (SET, 1-byte option ID = value + 1) | Requests an output latency option. Deferred (`CS_NDF_DEFERRED`): the main loop stores it in the directory and restarts every output together at the new target, exactly as a host SET does, so detents in flight coalesce and slot alignment is kept. Reads the *requested* option, not the one in force; a stream-only option (0.67 or 1 ms) chosen on USB input runs as 2 ms but still reads as chosen. INC+WRAP cycles. |
| `BT_PLAY` .. `BT_PLAY_PAUSE` | `RADIO.BT_REMOTE` (SET, 1-byte action = noun - 80: 1 play, 2 pause, 3 stop, 4 next, 5 previous, 6 play/pause) | `TRIGGER` sends one AVRCP PASS THROUGH press and release to the connected phone. `BT_PLAY_PAUSE` sends pause while the phone streams, unless it already accepted a pause or stop on that stream, and play otherwise. With no AVRCP channel the press is dropped (`VC_ERR_STATE`, not retried); a full send queue answers `VC_ERR_BUSY`, which the engine retries. Reads 0. |
| `BT_TITLE`, `BT_ARTIST`, `BT_ALBUM` | (read-only, `RADIO.BT_NOW_PLAYING`) | The phone's AVRCP track title, artist and album, for display pages only (`control_surfaces_display_spec.md`, "Text pages"). No value: an indicator, encoder or button cannot bind them, and `CYCLE_ALL` skips them. Empty (shown as `--`) with no phone, no AVRCP channel, or a phone that sends no metadata. |
| `BT_PLAYING` | (read-only) | 1 while the phone reports playing (or seeking), 0 when stopped, paused or unknown. With no play status from the phone it falls back to the stream: 1 while it streams, unless the phone accepted our pause on that stream. Drives `IND_EQUALS` (a "playing" LED). A display shows `--`, `Stopped`, `Paused` or `Playing`. |
| `BT_PROGRESS` | (read-only, `RADIO.BT_NOW_PLAYING` bytes 164-171) | Elapsed time as a percent of the track length, 0 to 100, from the phone's AVRCP GetPlayStatus and track attributes, interpolated between the phone's reports. 0 while the length or the position is unknown (no phone, no AVRCP channel, a phone that gives neither). A percent rather than seconds, because the bar and `IND_LEVEL` need a fixed span and tracks have none: the level bar draws elapsed over total, `IND_LEVEL` brightens through the track, and `IND_ABOVE` with a threshold (say 90 %) lights near its end. A display page shows the times instead (`control_surfaces_display_spec.md`, "Text pages"). Never pops the overlay: it is read-only, which the host-change poll skips. |
| `BT_NOW_PLAYING`, `BT_TRACK` | (read-only, `RADIO.BT_NOW_PLAYING`) | Two-line display pages of the same track (`control_surfaces_display_spec.md`, "Text pages"). 92 shows `Title - Artist` on the label line and the track times of `BT_PROGRESS` on the value line, and its level bar, the one bar a text page may have, draws the track progress. 93 shows the title on the label line and `Artist - Album` on the value line, dropping an album that repeats the title (a single). Empty fields are skipped with their separator; an empty label line shows the noun label. No value: like `BT_TITLE`, nothing can bind them and `CYCLE_ALL` skips them. A new track pops 93 if configured, else 92, else `BT_TITLE`. |
| `WIFI_STATUS` | (read-only, `RADIO.WIFI_STATUS`) | Two-line display page. The label line is the stored network name, folded like the track text. With no network stored it keeps the noun label `Wi-Fi`. The value line is the state. Joined with an address it reads `-58 dBm ch 6` (`-58 dBm` without a channel reading, `Connected` before the first signal reading). Otherwise it reads `Getting IP`, `Joining`, `Starting`, `Radio error`, `Off` (disabled), `Idle`, `No network`, `Not found`, `Link lost`, `Retrying`, `Wrong key`, `Bad config` or `Failed`, and `No radio` on a board without one. A signal change alone does not restart a scrolling name. No value: nothing can bind it and `CYCLE_ALL` skips it. |
| `WIFI_IP` | (read-only, `RADIO.NET_STATUS`) | Display page: the noun label over the dotted address, `No address` while none is bound, `No radio` on a board without one. |
| `WIFI_RSSI` | (read-only, `RADIO.WIFI_STATUS` byte 4) | The station link's signal in dBm, clamped to -99..-20 (2026-12-14: a real reading never lands on the floor), refreshed every 2.5 s while joined. Reads -100 (the floor) while not joined and until the first reading, which a display shows as `--`; otherwise `-58 dBm`. A display page shows five signal blocks, a space and the number as one group placed by the value alignment (`####o -58 dBm`; display spec s5.4), or the number alone when the page has a bar. Drives the level bar, `IND_LEVEL` and `IND_ABOVE` (a weak-signal LED with a threshold). |
| `WIFI_CONNECTED` | (read-only) | 1 while joined with a DHCP address, else 0. A display shows `Connected` or `Offline`. |
| `WIFI_ENABLE` | `RADIO.WIFI_ENABLE` (SET, u8) | Switches joining the stored network on or off. Each change is a radio settings flash write, deferred to the main loop, which restarts every output together (audio drops briefly). A value equal to the current one sends nothing, so a `FOLLOW` switch costs no write at boot. Reads the queued value while a write waits, else the stored one, so a second press before the write undoes the first. Reads 0 on a board without a radio, where the SET is refused and dropped. A refused SET is not retried and the host is not told. |
| `BT_ENABLE` | `RADIO.WL_SOURCES` (SET `{0, bits}`; `RADIO.BT_CONFIG` before 2026-12-16) | Switches the Bluetooth audio sink on or off. Off clears `BT_CFG_ON` alone. On sets it, and when neither discoverable nor connectable is stored it sets both too, as a host "on" does, since otherwise no phone could find or reconnect to the sink. Auto switch is left as stored. Turning it off is refused (`VC_ERR_STATE`) while Bluetooth is the active or pending input, as a host SET is. Written, read and dropped like `WIFI_ENABLE`. A panel change raises no notification: a host polls `RADIO.BT_CONFIG`. |
| `AIRPLAY_ENABLE` | `RADIO.WL_SOURCES` (SET `{1, bits}`; `RADIO.AIRPLAY_CONFIG` before 2026-12-16) | Switches the AirPlay receiver on or off, keeping its auto switch as it stands. Written, read and dropped like `WIFI_ENABLE`, with no notification (a host polls `RADIO.WL_SOURCES`). Only images built with AirPlay offer it. |
| `BT_STREAM` | (read-only, `RADIO.BT_AUDIO_STATUS`, `RADIO.BT_AAC_STATUS`) | Display page: the noun label `Bluetooth` over `Off` (sink off), `Idle` (on, no phone), `Connected` (a phone, no stream) or, while the phone streams, the codec, bitrate and rate, `SBC 328k 44.1k` or `AAC 256k 44.1k` (the bitrate left out until known). `No radio` on a board without one. A bitrate change alone does not restart a scroll. No value: nothing can bind it and `CYCLE_ALL` skips it. |
| `BT_BITRATE` | (read-only) | The stream's bitrate in whole kbit/s, 0 while not streaming (a display shows `--`). SBC is calculated from the newest frame header (subbands, blocks, channel mode, bitpool, rate; A2DP 12.9), so it follows a bitpool the phone lowers below the negotiated maximum. AAC is the payload of the last whole second, as `RADIO.BT_AAC_STATUS` bytes 8-11 report it. |
| `BT_SIGNAL` | (read-only, `RADIO.BT_AUDIO_STATUS` byte 167, unclamped, -128 none) | The phone's link signal in dBm, from the Broadcom vendor command Read Raw RSSI (0xFC48), asked every 2.1 s while the phone is connected and encrypted and the command queue is idle. Clamped to -99..-20, so a real reading never lands on the floor. Reads -100 (shown `--`) with no phone or before the first reading; otherwise `-58 dBm`. Same scale and rendering as `WIFI_RSSI`, signal blocks included (display spec s5.4). |
| `BT_BUFFER` | (read-only, `RADIO.BT_AUDIO_STATUS` bytes 180 and 226) | The playout fill in ms while Bluetooth is the input and playing: the filtered fill once the stream has settled, the instantaneous fill before that. 0 (shown `--`) otherwise. |
| `AIRPLAY_STREAM` | (read-only, `RADIO.AIRPLAY_STATUS`) | Display page: the noun label `AirPlay` over `Off`, `Idle` (on, no sender), `Connected` (a sender's session before RECORD) or `ALAC 912k 44.1k` while recording. Images built with AirPlay only. |
| `AIRPLAY_BITRATE` | (read-only) | Received RTP audio payload (headers excluded) over the last whole second, in kbit/s; 0 while not recording or after 2 s without audio. Images built with AirPlay only. |
| `SPDIF_FORMAT` | (read-only, `INPUT.SPDIF_RX_BITSTREAM_STATUS`) | The format last reported by the `SPDIF_FORMAT` notification. |
| `BT_CONNECTED` | (read-only) | 1 while a phone is connected, playing or not. |
| `PRESET_PREVIOUS` | `STORE.PRESET_LOAD` | Does nothing until a preset change has happened. The slot survives a reboot, and deleting that preset forgets it. |
| `AUTOMATION_ARM` | `CS.AUTO_ARM` | Sends 0 or 1 only, so a control cannot clear a tripped automation. |
| `TONE` | `DYN.TONE_ENABLE` | |
| `TONE_BASS`, `TONE_TREBLE`, `TONE_TILT` | `DYN.TONE_BASS`, `DYN.TONE_TREBLE`, `DYN.TONE_TILT` | Reads the setting, not the gliding value. |

### 5.1 Enum stepping detail

For `STEP`/`INC`/`DEC` on enum nouns, `CS_FLAG_WRAP` makes the ends wrap; without
it the value clamps at 0 and `enum_count-1`. **`INC` + `WRAP` is the canonical
"cycle" button** (cycle inputs, cycle crossfeed presets, cycle presets).

Some enums are sparse at runtime, and stepping searches outward in the
requested direction for the next value actually on offer (honoring wrap):
`PRESET` skips empty slots, `DISPLAY_PAGE` skips inactive pages, and
`INPUT_SOURCE` skips sources that are not selectable, meaning a disabled
optional SPDIF input (2-4) and ADAT when disabled or unsupported. Without the
skip, a step lands on one of those values, its setter refuses it,
and the control reads as dead at the ends of the range.

### 5.2 Continuous stepping / adjust detail

- `INC`/`DEC`/`STEP` on a continuous noun move by `step` (unit default when 0),
  linearly for dB/percent/ms and multiplicatively for Hz/Q/log ms, clamped to the noun
  range. Encoder acceleration multiplies the number of steps (6.3).
- `ADJUST` (pot) maps the knob position across the noun's full range, or across
  `[range_min, range_max]` when either field is non-zero (a custom span,
  e.g. a volume knob limited to -30..0 dB, or a sub-crossover knob limited to
  40..200 Hz). Log-unit nouns map exponentially so knob travel is perceptually
  even.

### 5.3 Deferred nouns and the target shadow

Nouns flagged `CS_NDF_DEFERRED` (`PRESET`, `INPUT_SOURCE`, all `FILTER_*`)
apply asynchronously in the firmware (a preset load takes tens of ms; EQ writes
land on the next main-loop pass). The engine steps such nouns from a **target
shadow**, the last dispatched target, until the live value confirms it (or a
500 ms timeout drops it), so spinning an encoder several detents advances
several steps rather than re-targeting from a stale read.

The `FILTER_*` nouns additionally treat "an EQ apply is still owed" as BUSY
(the EQ handlers share one deferred packet slot); the engine retries next tick,
so rapid detents on two different filter knobs cannot overwrite each other.

---

## 6. Electrical / wiring reference

### 6.1 Buttons (1 GPIO): gestures, sharing, repeat

- **Default wiring is active-low with the internal pull-up**: wire the button
  between the GPIO and GND. **`CS_FLAG_INVERT`** selects active-high with the
  internal pull-down.
- **Debounce**: a level must be stable for **10 ms** before it is accepted.
- **Events.** Each button binding names the gesture that fires it
  (`CsBinding.event`): `PRESS` (0), `LONG` (1, held >= 500 ms), `DOUBLE` (2,
  two taps with the second press within 350 ms of the first release).
- **Pin sharing.** Several button bindings may share one GPIO, one per event
  (the same GPIO+event pair twice is `CS_STATUS_EVENT_IN_USE`). All bindings
  on a shared pin must agree on `CS_FLAG_INVERT` (`CS_STATUS_INVALID_VALUE`
  otherwise). Sharing with any non-button binding is `PIN_CONFIG_PIN_IN_USE`.
- **Gesture disambiguation** (per pin, automatic from which events are bound):
  - Only `PRESS` bound: fires on the press edge (immediate).
  - `LONG` also bound: `PRESS` fires on release before the 500 ms threshold;
    `LONG` fires once at the threshold while still held.
  - `DOUBLE` also bound: a second press inside the window fires `DOUBLE`; a
    lone tap fires `PRESS` when the window expires (the unavoidable cost of
    double-press detection is that latency on single presses).
  - A long hold of the second tap of a double does not additionally fire `LONG`.
- **Hold-to-repeat** (`CS_FLAG_REPEAT`, `INC`/`DEC` on the `PRESS` event):
  after 400 ms held, the action repeats at 12.5 Hz. Runtime-suppressed on pins
  that also carry `LONG` or `DOUBLE` bindings (the hold belongs to the gesture
  decoder there).
- **`MOMENTARY`** (press event only): on press the noun is set to `value`; on
  release it is restored to the value captured at the press. Both directions
  are absolute dispatches (7.1). Engages on the press edge regardless of other
  gestures on the pin; combining it with `LONG`/`DOUBLE` bindings on the same
  pin is legal but rarely what you want.
- A button held at boot (or when its binding is applied) is a sync, not a
  press; nothing fires, including `LONG`, until it is released and pressed
  again.

### 6.2 Switches (1 GPIO)

- `FOLLOW` only: the bound bool tracks the switch position, **including at
  boot** (boot-sync): the first stable read is dispatched as an absolute value,
  so the firmware state matches the physical switch immediately.
- Wiring/debounce as buttons; no events.

### 6.3 Rotary encoders (2 GPIOs)

- **2-pin incremental quadrature.** `gpio[0]` = channel A, `gpio[1]` = channel B;
  the two pins must differ. Both pins use the internal pull-up (or pull-down
  under `CS_FLAG_INVERT`), so wire the common terminal to GND (or 3V3).
- **One detent = 4 quarter-steps** (a full A/B cycle), decoded with a standard
  16-entry transition table; invalid two-bit jumps decode as no movement.
- **`CS_FLAG_REVERSE`** flips the direction.
- **Acceleration** (`CS_FLAG_ACCEL`, encoders only): the per-detent step count
  multiplies with rotation speed, measured as the gap between detents:
  >= 128 ms x1, < 128 ms x2, < 64 ms x4, < 32 ms x8. Enum nouns never
  accelerate (always one position per detent). Recommended for volume and
  frequency encoders; leave off for fine-trim duties.

### 6.4 Potentiometers / faders (ADC GPIO only)

- **Only GPIO 26, 27, 28** (ADC channels 0-2, on both RP2040 and RP2350). GPIO 29
  is the board's VSYS/3 monitor and is excluded. A pot on any other GPIO is
  rejected with `CS_STATUS_PIN_NOT_ADC`.
- **Full-range or custom span.** With `range_min == range_max == 0`, the knob
  spans the noun's full range; otherwise it spans `[range_min, range_max]`
  (unit-encoded, must satisfy `range_min < range_max` and lie inside the noun
  range).
- **`CS_FLAG_REVERSE`** inverts the direction (CW = down).
- **Conditioning**: the 12-bit ADC reading is smoothed with an EMA (shift 3),
  gated by a **12-count deadband** (~0.3%) so electrical jitter does not
  re-dispatch, and quantized per the noun's unit (half-dB / half-percent /
  1/24 octave).
- **Immediate takeover with boot sync.** At claim the engine seeds the filter
  and waits ~50 pot-service rounds for the EMA to settle (~50 ms with one pot;
  scaled by the round-robin, so ~150 ms with three), then takes the knob's
  physical position as the value (an absolute dispatch). There is no
  "pick-up"/"catch" behavior: the knob is authoritative as soon as it settles.
  **The knob owns its parameter**: shortly after boot (or binding apply) it
  overrides whatever value the preset or a host loaded, so wire pots only to
  parameters the panel should own.

### 6.5 LEDs (1 GPIO)

- Driven **active-high** by default: the GPIO is an output, high = lit.
  **`CS_FLAG_INVERT`** = active-low (drive low = lit), for LEDs wired to 3V3
  through a resistor.
- Actions: `IND_EQUALS` (lit while noun value == `value`) and `IND_ABOVE`
  (lit while noun value >= `value`, continuous nouns; e.g. a signal-present
  LED is `LEVEL` + `IND_ABOVE` with `value = -45 dB`).
- The pin is initialized to "off" at claim and only re-driven on change.
  Indicator evaluation is decimated to **every 8 ms**, staggered across slots.
- **Condition timing (caps v8):** `on_delay`/`off_delay` (0.1 s units) filter
  the raw condition like a PLC TON/TOF timer: it must hold continuously true
  for `on_delay` before the LED lights, and continuously false for
  `off_delay` before it goes out; any blip restarts the pending edge. 0 (the
  default) = immediate. The filter acts on the logical condition;
  `CS_FLAG_INVERT` then only flips drive polarity, so the delays keep their
  meaning for active-low wiring: `on_delay` always gates the
  condition-becoming-true edge, whichever pin level that maps to.
  Timing is wall-clock (`time_us_64`-derived), so a slow or stalled main
  loop (e.g. a flash-write blackout) can only make the LED follow an edge
  late, never early, and cannot stretch a minute-scale delay; a fresh
  binding starts "off" and counts `on_delay` from activation if its
  condition is already true. Delays on `IND_LEVEL` or any non-LED type are
  rejected with `CS_STATUS_INVALID_VALUE`.
- An LED may optionally follow `CS_NOUN_AUX` (`IND_EQUALS`, `value = 1`) as an
  extra indicator that an auxiliary output is on. Since caps v18 the aux
  output owns its own pin, so this is decoration rather than the mechanism.
  See `control_surfaces_aux_spec.md`.

### 6.6 PWM LEDs (1 GPIO, hardware PWM)

- `CS_TYPE_LED_PWM` drives the LED from the pin's hardware PWM slice
  (wrap 4095 at sysclk/16, a ~2 kHz carrier). Only Control Surfaces uses PWM,
  so all slices are free; still, two PWM components must not land on the
  same **slice+channel output** (e.g. GPIO 0 and GPIO 16 are both slice 0
  channel A on RP2040); that is rejected with `CS_STATUS_PWM_CONFLICT`.
  Two on the same slice but different channels (e.g. GPIO 0 and 1) are fine.
  `CS_TYPE_AUX_PWM` counts as a PWM component here and shares the same
  carrier, conflict rule and slice-release rule.
- Actions: `IND_LEVEL` (brightness follows the noun value across the noun
  range or the custom `[range_min, range_max]` span, with a squared
  perceptual curve; a per-channel VU-style meter LED is `LEVEL` +
  `IND_LEVEL`), plus `IND_EQUALS`/`IND_ABOVE` as full-on/off.
- **Brightness ceiling (caps v12):** `base_bright` (percent 1-100, 0 = full)
  scales the computed duty, so a meter keeps its whole sweep and only its top
  end moves; it applies to the full-on/off actions too, which is how a panel
  of indicators is dimmed as a set. The scale is **linear in duty** (the
  perceptual curve belongs to the `IND_LEVEL` mapping, and squaring here
  would round a 1% ceiling to fully off at wrap 4095). It is applied before
  `CS_FLAG_INVERT`, so an active-low LED keeps a full-rail off state.
  A future global Panel Brightness noun is intended to multiply into this
  per-LED value for LEDs that opt in, via bits in the `extras` byte at offset
  22 (caps v18 uses that byte only on the auxiliary output types).
- **`CS_FLAG_INVERT`** inverts the duty cycle for active-low wiring.
- Refresh is decimated like plain LEDs (8 ms); brightness changes are applied
  only when the computed level changes.
- `on_delay`/`off_delay` (6.5) apply to the `IND_EQUALS`/`IND_ABOVE` full-on/off
  actions; they are rejected on `IND_LEVEL` (a continuous level has no boolean
  edge to time).
- A PWM LED may optionally follow `CS_NOUN_AUX_LEVEL` (`IND_LEVEL`) as an
  extra indicator of an auxiliary output's level, with the same perceptual
  curve, `base_bright` ceiling and `range_min`/`range_max` span. Since caps
  v18 a `CS_TYPE_AUX_PWM` slot dims its own pin, so this is decoration rather
  than the mechanism. See `control_surfaces_aux_spec.md`.

### 6.7 Poll budget

The tick runs at **1 kHz**. A detented encoder needs 4 samples per detent, so the
poll comfortably tracks a fast hand-spin (~250 quarter-steps/s -> ~60 detents/s).
Pots are read **one ADC conversion per tick, round-robin** across active pots, so
with the maximum useful three pots each is sampled every ~3 ms; ample for a fader.
Buttons debounce per **pin group**, not per binding, so sharing costs nothing.

### 6.8 IR remote receiver (1 GPIO)

- **Use a demodulating IR receiver module** (e.g. TSOP38238 or any 36-40 kHz
  AGC receiver): VCC to 3V3, GND to GND, OUT to the chosen GPIO. These
  modules idle **high** and pull the line **low during a mark** (carrier
  present); that is the default sense. **`CS_FLAG_INVERT`** selects an
  idle-low / active-high receiver. The firmware enables the internal pull-up
  (pull-down under INVERT), so an open-collector output needs no external
  resistor.
- Any GPIO works (`CS_PINCLASS_ANY`); the receiver is the only Control
  Surfaces component captured by interrupt rather than polled. Both edges on
  the pin are timestamped by a tiny, lowest-priority, RAM-resident interrupt
  handler into a private ring; all decoding still happens on the 1 kHz tick.
  The handler only records timestamps, so it cannot disturb the audio path,
  and IR reception has no polling cost when the line is idle.
- **Carrier frequency tolerance.** A 38 kHz receiver demodulates 36-40 kHz
  remotes with reduced range; virtually every consumer remote works. The
  decoders match on demodulated mark/space timing with about 25 % tolerance.
- **Protocols.** NEC and extended NEC decode natively, including the
  dedicated repeat frame (so hold-to-repeat volume works exactly like a held
  button). RC5 and RC6 mode 0 (Philips and MCE-style remotes) decode
  natively with the **toggle bit masked**; without that, every second press
  of the same button would carry a different code and a learned button would
  only work half the time. Every other protocol falls back to a stable
  timing-signature hash, so **any remote can be learned**; such remotes
  repeat by re-transmission, which the hold model treats as repeats
  (section 7.5).

---

## 7. Runtime behavior details

### 7.1 BUSY retry latch (absolute targets, no double-toggle)

Actions resolve to an **absolute target** at event time, never a relative "toggle
again". If a dispatch returns `VC_ERR_BUSY` (a USB control SET is
mid-flight, or a shared deferred-apply slot is owed), the engine latches the
resolved target and retries it on the next tick, before sampling new events.
Because the target is absolute, a retry can never double-apply (e.g. a toggle
cannot flip twice; a `MOMENTARY` release restores exactly the captured value).
Rapid encoder detents accumulate correctly across a BUSY stall: the base for
the next step is the latched pending target, not the stale live value.

### 7.2 Boot bring-up order and pin collisions

`control_surfaces_init()` runs **last** in `core0_init()`, after `preset_boot_load`,
all audio/output pin claims, `notify_init`, and the UART/I2C control interfaces,
so pin-conflict checks are truthful and dispatched writes see initialized state.
For each stored non-empty binding it calls `control_surfaces_apply_binding`. If a
binding's pins now collide with something claimed earlier (a moved output pin, an
enabled control interface, etc.):

- The binding is **kept down** (inactive) but its config is **preserved** in the
  live table, so it round-trips unchanged and re-activates once the conflict
  clears.
- The failure code appears in that slot's `slot_status[]` (readable via
  `CS.STATUS`); the `active_mask` bit stays 0.

Pot and switch boot-sync dispatches do not fire from `init`; they happen from the
first main-loop ticks.

### 7.3 Notification behavior

- **Parameter changes a control makes DO notify.** Each dispatch is tagged
  `PARAM_SRC_GPIO` (5), so hosts see the normal `PARAM_CHANGED` event and can
  reflect a physical knob live.
- **Binding-config changes do NOT notify.** A `CS.BINDING` SET only does
  GPIO/flash work; there is no `PARAM_CHANGED` for the binding table itself. A
  host that just wrote a binding should **re-read** it (`CS.BINDING` GET) and
  poll `CS.STATUS` for the result; it will not receive a push.

### 7.4 Concurrent writers

A physical filter knob and a host editing the same filter both funnel through
the shared EQ handler; the last write wins per full packet. The engine's RMW
reads the live recipe at event time and its BUSY guard prevents it from
overwriting a not-yet-applied host write, but interleaved host and knob edits
of two different fields of the same band within one apply window resolve to
the later packet. This matches the existing multi-host behavior of the EQ
command surface.

### 7.5 IR runtime model (capture, hold, repeat, momentary)

Capture and decode: the receiver's edges are timestamped by the interrupt
handler; on each 1 kHz tick the engine drains them, and a space longer than
10 ms terminates a frame. The frame is tried against NEC (a 3-period frame
matching 9 ms / 2.25 ms / 560 us is the NEC repeat frame), then RC5, then
RC6 mode 0, then the hash fallback (frames of fewer than 8 periods that
match no protocol are discarded as ambient noise). The decoded
protocol+code fires every live command learned to it.

**Hold model (one button at a time).** A decoded frame marks its code as
held. The hold extends while frames keep arriving within **250 ms** of each
other: a NEC repeat frame, or a full re-transmission of the same code (how
RC5/RC6/Sony and most hash-protocol remotes signal a held button). Silence
past 250 ms is the release. A different code releases the old button and
presses the new one.

- **Press actions** (`INC`, `DEC`, `TOGGLE`, `SET`, `TRIGGER`) fire once on
  the initial frame.
- **Hold-to-repeat** (`CS_FLAG_REPEAT` on `INC`/`DEC`): repeats gate on the
  same feel as a physical button: nothing for the first **400 ms** of the
  hold, then at most one step per **80 ms** (12.5 Hz), clocked by the
  remote's own repeat cadence (NEC ~108 ms, RC5 ~114 ms). Remotes that send
  a fixed burst per tap (e.g. Sony SIRC transmits 3 frames per press) fall
  inside the 400 ms delay and do not spuriously step.
- **`MOMENTARY`** engages on the press and restores on the release, which is
  detected by the 250 ms silence, so an IR momentary releases about a
  quarter-second after the finger leaves the button. Removing or rebinding
  the IR component (including a revert) restores any engaged momentary
  first.
- Every dispatch is the same absolute-target, BUSY-retried, shadow-stepped
  path as a physical button (7.1, 5.3), tagged `PARAM_SRC_GPIO`.

While a **learn** is armed (section 3.6.1), decoded frames are captured
instead of dispatched, and the 250 ms hold state is force-released at arm
time so nothing stays engaged into the learn.

#### 7.5.1 Learn notification (event `0x0A`)

Learn completion is pushed on the notification stream (USB EP `0x83` and
UART type-`0x40` frames; see notification_protocol_v2_spec.md):

```
[ver=2, evt=0x0A, flags=0, seq, state, protocol, 0, 0, code_LE32]   (12 bytes)
```

`state` = 2 (`CS_IR_LEARN_DONE`, protocol/code valid) or 3
(`CS_IR_LEARN_TIMEOUT`, protocol/code zero). Exactly one event is pushed per
armed learn that completes; a cancel pushes nothing. Binding and IR command
**config** changes still push nothing (7.3); parameter changes an IR command
makes push the normal `PARAM_CHANGED` with `source = PARAM_SRC_GPIO`.

---

## 8. App integration patterns

All multi-byte fields little-endian. `slot` is 0-15. Field offsets per 2.2:
`type,noun,action,flags @0-3`, `gpio @4-5`, `targets @6`, `event,index @8-9`,
`base_bright,extras @10-11`, `value @12`, `step @14`, `range_min @16`,
`range_max @18`, `on_delay @20`, `off_delay @22`.

### 8.1 Enumerate capabilities (do this at connect)

1. GET `CS.CAPS` -> 51-byte `CsCapsHeader`. Read `type_count`,
   `noun_count`, `max_bindings`, and the `type_count` `CsTypeDesc` entries.
   Locate the tail fields at offset `4 + 4*type_count`; never assume a fixed
   header length.
2. For each noun `n` in `0 .. noun_count-1`: GET `CS.NOUN_DESC`, `wValue=n` -> 12-byte
   `CsNounDesc`. Cache kind, unit, enum_count, range, target kind/count,
   dflags, and the accepted-action mask. Skip nouns with `actions == 0`,
   except in the display page picker, which also offers `CS_NDF_DISPLAY` nouns.
3. Build the picker UI: for each type, offer the nouns whose action mask
   intersects the type's action mask; offer only the intersecting actions.
   For targeted nouns, offer a multi-select channel picker (and a band picker)
   sized by `target_count` (and the device's band layout).

### 8.2a Rotary encoder on GPIO 27/28, master volume, 1 dB/detent, accelerated

`type=ENCODER(4)`, `noun=MASTER_VOLUME(1)`, `action=STEP(1)`,
`flags=CS_FLAG_ACCEL(0x08)`, `gpio={27,28}`, `step=256`.

```
04 01 01 08 1B 1C 00 00 00 00 00 00 00 00 00 01 00 00 00 00 00 00 00 00
```

Send SET `CS.BINDING`, `wValue=<slot>`, payload=<24 bytes>, then poll GET `CS.STATUS` until
`last_slot == slot` and `last_status != 0x16` (expect `0x00`).

### 8.2b LED on GPIO 20 indicating loudness is on

`type=LED(5)`, `noun=LOUDNESS(3)`, `action=IND_EQUALS(8)`, `gpio={20,0xFF}`,
`value=1`.

```
05 03 08 00 14 FF 00 00 00 00 00 00 01 00 00 00 00 00 00 00 00 00 00 00
```

### 8.2c One button, three functions (GPIO 16): mute / next preset / input cycle

Three bindings sharing GPIO 16, distinguished by event:

Slot A, short press toggles user mute (`event=PRESS`):
```
01 02 04 00 10 FF 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
```
Slot B, long press steps to the next occupied preset with wrap
(`event=LONG(1)`, `action=INC(2)`, `flags=WRAP(0x04)`):
```
01 06 02 04 10 FF 00 00 01 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
```
Slot C, double press cycles the input source
(`event=DOUBLE(2)`, `action=INC(2)`, `flags=WRAP(0x04)`, `noun=INPUT_SOURCE(7)`):
```
01 07 02 04 10 FF 00 00 02 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
```

### 8.2d Sub-crossover frequency pot on GPIO 26, 40..200 Hz

RP2350 example: sub output is DSP channel 12 (8 inputs + output index 4),
crossover band 20. `type=POT(3)`, `noun=FILTER_FREQ(20=0x14)`,
`action=ADJUST(0)`, `targets=1<<12(0x1000)`, `index=20(0x14)`,
`range_min=40(0x0028)`, `range_max=200(0x00C8)`.

```
03 14 00 00 1A FF 00 10 00 14 00 00 00 00 00 00 28 00 C8 00 00 00 00 00
```

### 8.2e PWM meter LED on GPIO 21 following output 1's level

RP2350 example: output 1 is DSP channel 8. `type=LED_PWM(6)`,
`noun=LEVEL(28=0x1C)`, `action=IND_LEVEL(11=0x0B)`, `targets=1<<8(0x0100)`.

```
06 1C 0B 00 15 FF 00 01 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
```

### 8.2f Hold-to-test: momentary siggen button on GPIO 17

`type=BUTTON(1)`, `noun=SIGGEN(25=0x19)`, `action=MOMENTARY(9)`, `value=1`.

```
01 19 09 00 11 FF 00 00 00 00 00 00 01 00 00 00 00 00 00 00 00 00 00 00
```

Configure the signal first (`MEAS.SIGGEN_CONFIG`); the button starts and
stops whatever config is applied.

### 8.2g Amplifier trigger on GPIO 22: on with signal, off after 10 min idle

The GPIO (through a driver transistor) feeds an amplifier's 12 V trigger
input. `type=LED(5)`, `noun=INPUT_LEVEL_MAX(51=0x33)`,
`action=IND_ABOVE(10=0x0A)`, `value=-50 dB(0xCE00)`,
`off_delay=6000(0x1770)` = 600 s. The pin goes high the moment any channel
of the active input crosses -50 dB and drops only after 10 unbroken minutes
below it.

```
05 33 0A 00 16 FF 00 00 00 00 00 00 00 CE 00 00 00 00 00 00 00 00 70 17
```

Two integration cautions. Keep the threshold above -60 dB: the meter floor
is -60 (silence and "no stream" both read as it), and `IND_ABOVE` at exactly
-60 matches everything. And any rebind, `CS.REVERT`, or boot re-apply of
the slot briefly releases the GPIO and restarts the filter from "off"; for a
real amplifier trigger that is a power cycle, so reconfigure the panel with
the amp path muted or expect the amp to drop out.

### 8.3 Clear a binding

Send a binding with `type = 0` (`CS_TYPE_NONE`) to the slot; the rest of the
bytes are ignored. This releases the slot's pins and marks it idle.

```
SET CS.BINDING, wValue=<slot>, payload = 24 x 00
```

`last_status` returns `PIN_CONFIG_SUCCESS`.

### 8.4 Read back and display live status

- GET `CS.BINDING`, `wValue=<slot>` -> the live 24-byte `CsBinding` for editing/display.
- GET `CS.STATUS` -> `CsStatusPacket`: `active_mask` (uint16) tells you which slots
  are live; `slot_status[slot]` gives per-slot health (0 = ok, else a failure
  code from section 3.3, e.g. a boot pin collision).
- To reflect live control activity (a knob being turned), subscribe to the
  notification stream and watch for `PARAM_CHANGED` events with
  `source == PARAM_SRC_GPIO` (5).

### 8.5 IR remote walk-through (component, learn, commands, save)

The full Console flow for "volume up/down plus mute on the living-room
remote", receiver on GPIO 22:

1. **Create the component.** Binding with `type=IR(7)`, `gpio[0]=22`,
   everything else zero, to a free slot:
   ```
   07 00 00 00 16 FF 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
   ```
   SET `CS.BINDING`, `wValue=<slot>`, poll `CS.STATUS` until not PENDING.
   Optionally name the slot ("Living Room Remote") via `CS.SLOT_NAME`.
2. **Learn the first button.** SET `CS.IR_LEARN_ARM`, then prompt the user to
   press volume-up on the remote. Wait for notify event `0x0A` (or poll
   GET `CS.IR_LEARN_STATUS` until `state != 1`). Suppose the result is
   `protocol=1 (NEC), code=0xE718FF00`.
3. **Write the command.** Sub-slot 0: `noun=USER_VOLUME(0)`, `action=INC(2)`,
   `flags=REPEAT(0x10)` so holding the button ramps, `step=0x0100` (1 dB):
   ```
   00 02 10 00 00 01 00 00 00 01 00 00 00 FF 18 E7
   ```
   SET `CS.IR_CMD`, `wValue=0`, poll `CS.STATUS` (`last_slot` reads `0x80`).
4. **Repeat** for volume-down (`action=DEC`) into sub-slot 1 and mute
   (`action=TOGGLE`, `noun=USER_MUTE`) into sub-slot 2, learning each button
   first.
5. The commands are already live (that is the Apply); the user tries the
   remote. When happy: SET `CS.SAVE` (**Save**), poll `CS.STATUS` until not
   PENDING with `last_slot=0xFF`. To abandon instead: SET `CS.REVERT`
   (**Revert**).

To display the component later: GET `CS.BINDING` per slot to find `type=7`,
GET `CS.IR_CMD` per sub-slot for the commands (protocol `0` = empty),
GET `CS.STATUS` for `ir_active_mask` / `ir_cmd_status` health, and GET
`CS.SLOT_NAME` for the component name.

---

## 9. Extension guide (firmware)

The engine (control_surfaces.c) is noun-agnostic; parameter-specific code lives
in control_surfaces_nouns.c. Hosts read caps at runtime, so adding capability
does not break existing hosts.

### 9.1 Add a new noun

1. Append a value to `CsNoun` (never renumber; `CS_NOUN_COUNT` grows).
2. Add a `CsNounDesc` row in `cs_noun_table[]` (kind, unit, action mask, range,
   target kind/count, dflags) in control_surfaces_nouns.c.
3. Add a `case` in `cs_noun_get()` (live read, natural units) and in
   `cs_noun_dispatch()` (map to the underlying paged command, sent with
   `vc_set()`). For a deferred/pipeline-safe apply, dispatch the command's
   deferred SET like `PRESET` does (`STORE.PRESET_LOAD`), and set
   `CS_NDF_DEFERRED` so the engine uses a target shadow. If the apply shares a
   pending slot with other commands (like `FILTER.BAND`), the handler answers
   `VC_ERR_BUSY` while that slot is owed and `cs_noun_dispatch()` returns
   `false` so the engine retries.
4. If the noun is targeted, extend `cs_noun_validate_target_ch()` if the generic
   kinds do not cover it.
5. Document it in section 5 here.

### 9.2 Add a new action

1. Append to `CsAction` (never renumber; `CS_ACT_COUNT` grows). Bit position must
   stay `< 16` (the masks are `uint16`).
2. Add the bit to the relevant type masks (`s_caps.types[]` in
   control_surfaces.c) and the noun action groups (control_surfaces_nouns.c).
3. Implement the behavior in the tick/gesture handlers and any value-bounds
   check in `cs_validate()`.

### 9.3 Add a new component type (e.g. a character display)

1. Append to `CsType` (never renumber; `CS_TYPE_COUNT` grows). Add a `CsTypeDesc`
   row: its action mask, pin count, and pin class.
2. Handle it in `cs_claim_pins`, `cs_release_pins`, `cs_seed_runtime`, and the
   `control_surfaces_tick()` dispatch switch.
3. No wire-format change is needed: `CsBinding` already carries
   type/pins/event/target/value, and hosts pick up the new type from the caps
   header automatically.

`CS_TYPE_IR` is the template for a **container** type whose events arrive
out-of-band rather than by polling its pin: the binding validates with its
own rules (`cs_validate_ir_container`), claim/release attach and detach a
capture module (control_surfaces_ir.c), and per-event work happens in a
dedicated tick hook (`cs_tick_ir`) that funnels into the shared op helpers
(`cs_button_press` and friends) through a binding-shaped view of each
command. New decode protocols slot into `ir_frame_complete` in
control_surfaces_ir.c: append a `CS_IR_PROTO_*` value (never renumber; codes
are flash-persistent) and try the decoder before the hash fallback.

### 9.4 Versioning rules

- **Append-only** enum values; **never renumber** an existing `CsType`, `CsNoun`,
  `CsAction`, or `CsEvent` (they are wire- and flash-persistent).
- Bump `CS_CONFIG_VERSION` **only** when the `CsFlashConfig` byte layout changes
  (adding an enum value does not). A stored blob with a higher version than the
  firmware understands is ignored (feature stays idle) rather than misread.
- Bump `caps_version` when the descriptor semantics change so hosts can adapt.
- A `CsFlashConfig` **layout** change also needs a directory version bump: add a
  new `PresetDirectory_vN` snapshot, extend `load_directory()` with an
  N-1 -> N migration, bump `DIR_VERSION_CURRENT`, and extend
  `dir_sanitize_cs_config()` if new fields need bounds checks (see
  flash_storage.c for the V8 -> V9 pattern, which is exactly this feature's
  v1 -> v2 config migration).

---

## 10. Limits and constraints

- **16 bindings** (`CS_MAX_BINDINGS`). Slots are independent; a slot holds one
  component (or one gesture of a shared button). The IR component occupies
  one slot and carries its own **16 command sub-slots** (`CS_MAX_IR_COMMANDS`);
  one IR component per device.
- **Pin conflicts** use the shared `ctrl_iface_check_pin()`: a pin must be a valid
  GPIO, not already claimed by an output, MCK, SPDIF/I2S RX, ADAT, DAC
  hardware-mute, a UART/I2C control interface, or another live binding (the one
  sanctioned overlap is button-to-button sharing per 6.1). The **I2S clock pair
  is always treated as reserved**, matching the other control-interface pin
  checks. `control_surfaces_owns_pin()` is wired into
  `pin_used_by_fixed_peripheral()`, so no other subsystem can take a live CS pin.
- **One ADC conversion per tick** (round-robin), so pots share the single ADC
  fairly without stalling the 1 kHz loop.
- **No PIO** is used. The engine is main-loop polling with one exception: the
  IR receiver's edges are timestamped by the firmware's only GPIO interrupt
  (IO_IRQ_BANK0, lowest priority, RAM-resident, core 0); decoding still runs
  on the tick. The engine is a cheap no-op when no binding is active. PWM
  LEDs use the otherwise unused hardware PWM slices.
- **Indicator evaluation is decimated** to 8 ms and staggered across slots, so
  many LEDs (including status-struct reads and the meter dB conversion) stay
  cheap on the RP2040's software float.
- **RP2040 XIP placement**: control_surfaces.c, control_surfaces_nouns.c, and
  the decode side of control_surfaces_ir.c execute from flash (XIP); they
  contain no `DSP_TIME_CRITICAL` code and never run inside the IRQs-off
  flash-write window. The IR edge interrupt handler is RAM-resident
  (`__not_in_flash_func`) and touches only registers and its own RAM ring,
  so it survives the flash blackout; edges arriving while interrupts are
  disabled during a flash write are lost and the partial frame is discarded
  by the decoder (press the button again).
- **Platform differences** are carried entirely by the caps tables:
  `target_count` reflects the platform's channel counts, and `ADAT_ACTIVE`
  has an empty action mask on RP2040. Everything else is identical on RP2040
  and RP2350.
- **Output-slot alignment is unaffected.** Every apply goes through the existing,
  known-safe vendor handlers (e.g. preset load's deferred pipeline-safe path), so
  the inviolable inter-slot phase-alignment guarantee is preserved; the Control
  Surfaces engine adds no new audio-path or reset behavior of its own.

---

## 11. Compatibility

Caps v9 and later carry their compatibility notes in the companion specs.
Macros (caps v9, directory V18) and channel selection (caps v27, directory V30)
are in `control_surfaces_macros_spec.md`, the I2C display bundle (caps
v10-v13, directory V19) in `control_surfaces_display_spec.md`, and auxiliary
outputs (caps v18, directory V21) in `control_surfaces_aux_spec.md`. Caps
v14-v16 appended subharmonic synthesizer nouns and widened three of their
ranges, with no structure or stored-config change. Caps v19 appends the four
tube preamp nouns (70-73), again with no structure or stored-config change;
the effect itself is specified in `tube_preamp_spec.md`. Caps v20 appends the
five output limiter nouns (74-78) and unit `CS_UNIT_MS_LOG` (6), with no
structure or stored-config change; a host that predates it must not guess an
encoding for unit 6.

**Caps v17 never shipped.** It modelled auxiliary outputs as a separate table
of eight pinless on/off + level values (`CsAuxCfg` / `CsAuxConfig`, commands
`0x02`-`0x07`, directory V20) that an LED binding had to follow to reach a
pin. No device or host ever ran it. Caps v18 replaces it outright.

**Caps v16 -> v18.** An auxiliary output is a component in a binding slot that
owns its GPIO. Two type-table entries are appended, `CS_TYPE_AUX_OUT` (9) and
`CS_TYPE_AUX_PWM` (10), so `CS_TYPE_COUNT` is 11 and `CsCapsHeader` grows from
44 to 52 bytes. A host that already locates the v3 tail at `4 + 4*type_count`
needs no change; one that hardcoded the header length does. Two nouns are
appended (68, 69), one target kind is added (`CS_TARGET_AUX` = 5, addressing
the binding slot), one status code is added (`CS_STATUS_INVALID_AUX` =
`0x26`), and four runtime commands are added (`0x04`-`0x07`). `CsBinding` byte
22 becomes `extras`, which must stay 0 on every non-aux type, so pre-v18
bindings remain valid unchanged. Every other structure keeps its size and
every other GET keeps its length, so external clients doing exact-length
readback are unaffected until they opt in. The directory becomes V21, which is
byte-identical to V19; the V20 aux table is dropped, so any aux output
configured on a V20 build is lost and must be recreated as a binding slot.

### 11.0 v27 -> v28 (directory V31)

- Automations add `CS.AUTO_TRIGGER` 0x5A, `CS.AUTO_STATUS` 0x5B and
  `CS.AUTO_ARM` 0x5C. No existing command changes length or meaning.
- Four nouns (107-110) and two status codes (0x27, 0x28) are appended.
- A macro can refuse a manual fire, but only once its trigger sets
  `CS_AUTO_FLAG_GATE_MANUAL`. Stored macros are unaffected.
- The directory becomes V31. V30 data is kept and starts with no automations.

### 11.0.1 v26 -> v27 (directory V30)

- **`CsBinding` and `IrCommand` keep their size and change their layout.** The
  one-byte `target` becomes the 16-bit mask `targets`, and the other fields move
  so that every 16-bit field stays aligned (2.2, 2.7). Macro steps and display
  pages change the same way.
- **The reshaped records have new command numbers.** `CS.BINDING` is 0x23,
  `CS.IR_CMD` 0x34, `CS.MACRO` 0x53, `CS.MACRO_STEP` 0x54 and `CS.DISPLAY_PAGE`
  0x74. The old numbers are unknown commands, so a host built for v26 is refused
  rather than misread.
- Target groups are gone, with `CS_FLAG_GROUP`, `CS.GROUP` and status `0x1F`.
  `CS.CAPS` is 51 bytes and `CS.EXT_STATUS` 12.
- Stored settings convert on first boot. The rules are in
  `control_surfaces_macros_spec.md` section 5.

### 11.1 v7 -> v8 (caps version 8, directory unchanged)

- **No structure size or stored-config change.** `CsBinding` stays 24 bytes:
  `on_delay` (offset 18) and `off_delay` (offset 20) are carved from the
  former `reserved2[6]`, leaving `reserved2[2]`. Stored and in-flight v7
  bindings carry zeros there, which decode as "no delay", i.e. exactly the
  v7 behavior; the directory does not migrate.
- The delays are accepted only on `CS_TYPE_LED`/`CS_TYPE_LED_PWM` with
  `IND_EQUALS`/`IND_ABOVE`; every other type/action combination (and the IR
  container) must still write 0 there or the binding is rejected with
  `CS_STATUS_INVALID_VALUE`, so a v7 host that zero-fills reserved bytes
  keeps working unchanged.
- One appended noun: `INPUT_LEVEL_MAX` (51, `CS_UNIT_DB`, -60..0, read-only,
  untargeted). `noun_count` reads 52.
- **Downgrade:** a v8 config whose LED binding carries a nonzero delay fails
  v7 firmware's reserved2 all-zero check, so that slot loads inactive
  (`CS_STATUS_INVALID_VALUE` in `slot_status`) rather than reverting to
  undelayed behavior; clear the delays before downgrading if the binding
  must survive.

### 11.2 v6 -> v7 (caps version 7, directory unchanged)

- **No stored-config change and no structure size change.** The directory stays
  V17 and both caps and status structures keep their sizes; nothing migrates.
- The bump signals two appended nouns: `LOUDNESS_SPL` (49, `CS_UNIT_DB`,
  40..100 dB SPL) and `LOUDNESS_INTENSITY` (50, `CS_UNIT_PERCENT`, 0..127 %).
  `noun_count` reads 51. No new units or actions, so a v6 host that enumerates
  nouns from `noun_count` picks them up with no code change.
- The intensity noun's bindable span stops at 127 % even though
  `DYN.LOUDNESS_INTENSITY` accepts 0..200 %: 8.8 percent cannot encode a
  larger value in the int16 wire fields. A host wanting 128..200 % must set it
  over the vendor command directly.

### 11.3 v5 -> v6 (caps version 6, directory V17)

- **Stored configs migrate automatically.** A V16 directory migrates to V17 on
  first boot: `cs_ir` is the last directory member, so every earlier field keeps
  its offset, the eight learned commands carry over verbatim, and sub-slots 8-15
  start empty. Bindings and names are untouched.
- **Response sizes grew.** `CS.STATUS` returns 41 bytes: `ir_active_mask`
  is now a uint16 at offset 22, pushing `ir_learn_state` to 24 and
  `ir_cmd_status[16]` to 25. `CS.CAPS` is unchanged at 40 bytes, but
  `max_ir_commands` now reads 16.
- Hosts must size the IR command list from `max_ir_commands` rather than assume
  8, and must not read the status packet at the v5 offsets.
- Firmware downgrade: an older firmware reading a V17 directory fails the version
  check and rebuilds a fresh directory (presets and CS config are lost); it does
  not misparse.

### 11.4 v4 -> v5 (caps version 5, directory unchanged)

- **No stored-config change and no structure size change.** The directory stays
  V11 and both caps and status structures keep their sizes; nothing migrates.
- The bump signals one thing: `UPMIX_CENTER_MODE` now has three values instead
  of two, the third being `Off` (2). Hosts that read `enum_count` from the noun
  descriptor need no change at all; the bump exists for hosts that hard-code
  the mode labels.
- Note the centre enum puts `Off` last while `UPMIX_SURROUND_MODE` puts it
  first. `Off` was appended rather than renumbered because the vendor interface
  has no per-command version negotiation, so moving 0/1 would have silently
  remapped existing hosts and saved presets. A front panel is free to cycle the
  modes in any order it likes.

### 11.5 v3 -> v4 (caps version 4, directory unchanged)

- **No stored-config change.** The directory stays V11; bindings, IR commands,
  and names are byte-identical, so no migration runs and firmware
  up/downgrades across this boundary keep the stored CS config.
- **No structure size change.** `CS.CAPS` still returns 40 bytes and
  `CS.STATUS` 32 bytes. The `caps_version` bump to 4 signals the 14
  new nouns (35-48: stereo upmixer, psychoacoustic bass, per-output delay,
  preset reload) and the new `CS_UNIT_MS` unit (5) that `OUTPUT_DELAY` uses.
- A v3 host keeps working unchanged for nouns 0-34; before offering the new
  nouns it must learn `CS_UNIT_MS` (8.8 ms, linear, default step 0.1 ms).
- The six upmixer nouns are RP2350-only: on RP2040 their action masks read 0
  (unavailable), the same convention as `ADAT_ACTIVE`.

### 11.6 v2 -> v3 (caps version 3, directory V11)

- **Stored configs migrate automatically.** A V10 directory migrates to V11
  on first boot by appending the (empty) IR command table; bindings and
  names are untouched. All v2 types, nouns, actions, flags, and status
  codes kept their numeric values.
- **Response sizes grew.** `CS.CAPS` now returns
  40 bytes (8 type entries plus the v3 tail) and `CS.STATUS` returns
  32 bytes. Hosts must read `caps_version` (3) and use the v3 sizes; the
  first 22 status bytes kept their v2 layout except that the reserved byte
  at offset 3 became `dirty`.
- **`CS.BINDING` SET semantics changed: it no longer persists.** A v2
  host that writes bindings and never sends `CS.SAVE` will find them
  gone after a reboot. This is the one breaking behavioral change of v3;
  hosts must add Save (and should surface `dirty` / offer Revert).
- Firmware downgrade: an older firmware reading a V11 directory fails the
  version check and rebuilds a fresh directory (presets and CS config are
  lost); it does not misparse.

### 11.7 v1 -> v2

- **Stored configs migrate automatically.** A device with a V8 directory (v1
  16-byte bindings, 8 slots) migrates on first boot: the 8 bindings carry
  over with `event = PRESS`, `target = index = 0`; slots 8-15 are empty. All
  v1 nouns, actions, flags, and status codes kept their numeric values.
  A V9 directory migrates to V10 by appending the (empty) name block; the
  bindings are untouched.
- **The control wire format is NOT backward compatible.** A `CS.BINDING` SET
  requires 24 bytes (a 16-byte payload is refused, now with `VC_ERR_LENGTH`);
  `CS.BINDING`, `CS.CAPS`, and `CS.STATUS` GET responses
  grew. Hosts must read `caps_version` and use the current sizes.
- v1's `IND_EQUALS`-only LED bindings behave identically after migration; the
  `CLIP` noun's semantics are unchanged.
