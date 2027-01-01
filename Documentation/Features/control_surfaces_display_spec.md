# Control Surfaces: I2C Character Displays (caps v10 bundle)

*Spec version 3, implemented at caps v10 / directory V19. Companion to
`control_surfaces_spec.md` and `control_surfaces_macros_spec.md`.
Caps v10 bundles three additions: the display component, multi-channel IR
commands, and four new nouns (CPU_LOAD, DISPLAY_PAGE, DISPLAY_EDIT,
PAGE_VALUE). Caps v11 adds per-line horizontal alignment and the
edit markers (s5.1, marker placement revised 2026-08-24), and caps v13 adds
level bars (s5.2); no structure size changes.*

*Last updated: 2027-01-01 (caps v31: the overview page of a 128x64 OLED, s1.3 and s5.5, and the first page such a panel is seeded with, s1.3). Previously 2026-12-23 (every edit saves itself). Previously 2026-12-21 (caps v27: 24-byte pages with a channel mask and a custom label, s1.3 and s2.3; `CS.DISPLAY_PAGE` is 0x74; automatic titles, s1.3; groups are gone). Previously 2026-12-14 (s5.4: the signal meter's blocks and number are one group, placed by the value alignment). Previously 2026-12-14 (s5, s5.2, s5.4: the signal meter on pages 96 and 103, a sixth CGRAM glyph). Previously 2026-12-14 (s4, s5.3: `BT_SIGNAL` (103) renders dBm on the `WIFI_RSSI` scale). Previously 2026-12-14 (s4, s5.3: the stream pages 101-106, caps v26). Previously 2026-12-11 (s5.3: the Wi-Fi text pages 94 and 95, and the signal page 96, caps v25). Previously 2026-12-08 (s1.3, s1.4, s8, s10: trigger-only nouns are refused as pages and skipped by CYCLE_ALL, caps v24). Previously 2026-12-08 (s2.2, s5.3, s8, s10: `CsDisplayCfg.scroll_step`, the text scroll step per column). Previously 2026-12-08 (s5.3: the two-line now playing pages `BT_NOW_PLAYING` and `BT_TRACK`, one scroll clock for both lines). Previously 2026-12-08 (s5.3: the `BT_PROGRESS` page, elapsed and total times). Previously 2026-12-08 (s5.3 text pages: the Bluetooth now playing nouns, caps v24). Previously 2026-11-16 (s2.4 on the paged protocol of firmware 1.1.7)*

A display is a new Control Surfaces component: a small I2C character or
OLED module wired to two spare GPIOs that shows what the device is doing.
The content model is deliberately hi-fi-shaped: an **event overlay** pops
the parameter that just changed (volume, preset, input, or whatever knob
the user is turning) for a hold time, then the screen falls back to a
**home page**: either one fixed page, a rotation through a user-chosen
page set, or a rotation through everything, with a configurable dwell.

Displayable items are not a new catalog: a page is `{noun, targets}` from
the existing noun table, rendered generically by the noun's kind and unit.
Anything a control can bind to, a display can show, including several
channels at once ("Out1,2 Gain  -12.0 dB"), and future nouns appear on displays automatically.

## 1. Concepts

### 1.1 The component

`CS_TYPE_DISPLAY` (8) occupies one binding slot and is a container like the
IR receiver: one live display per device, `gpio[0]` = SDA, `gpio[1]` = SCL,
`index` = model, `value` = 7-bit I2C address (0 = the model's conventional
default), every other field 0. The device is I2C **master** on whichever
hardware I2C instance those pins map to; that instance must not be the one
the external control interface (I2C target mode) occupies. Validation
enforces: SDA on an even GPIO, SCL on an odd GPIO, both mapping to the same
instance per the RP2040/RP2350 pin mux (GPIO bit 1 selects i2c0/i2c1, bit 0
selects SDA/SCL), instance clear of the control interface
(`i2c_ctrl_live_instance()`), plus the standard pin-conflict checks. The
display module owns the pin mux, the internal pull-ups and the peripheral;
the engine only calls attach/detach.

### 1.2 Models (v1)

| Model | Module | Text geometry | Default addr | Bus |
|---|---|---|---|---|
| 1 | LCD1602 (HD44780 + PCF8574 backpack) | 16x2 | 0x27 | 100 kHz; 3.3 V wiring note in s7 |
| 2 | LCD2004 (HD44780 + PCF8574 backpack) | 20x4 | 0x27 | 100 kHz |
| 3 | Character OLED 16x2 (US2066/RW1063) | 16x2 | 0x3C | 400 kHz, native I2C, 3.3 V |
| 4 | Character OLED 20x2 (US2066/RW1063) | 20x2 | 0x3C | 400 kHz |
| 5 | Character OLED 20x4 (US2066/RW1063) | 20x4 | 0x3C | 400 kHz |
| 6 | SSD1306 128x64 | 21x8 small font (12 LARGE columns) | 0x3C | 400 kHz |
| 7 | SSD1306 128x32 | 21x4 small font (12 LARGE columns) | 0x3C | 400 kHz |
| 8 | SH1106 128x64 | 21x8 small font, 2-column panel offset | 0x3C | 400 kHz |

Model 0 marks the enum origin (no display); ST7032/AiP31068 modules are a
candidate model family for a later revision. Bus speed is fixed per model
(the PCF8574 tops out at 100 kHz; everything else runs 400 kHz). Each model
also fixes which physical row carries the label and which carries the value,
so 4-row modules render centred (label on row 1, value on row 2) rather than
against the top edge.

### 1.3 Pages

Up to 16 page slots, device-global, each 24 bytes: `{noun, index,
targets, flags, label}`. `targets` is the channel mask, with the same rules as
bindings. Flags: bit0 = ACTIVE (all-zero record = empty slot), bit2 = LARGE (render the
value pixel-doubled on graphic OLEDs; ignored on character modules), bit3 =
BAR (draw a level bar for the value; continuous nouns only, rejected with
`CS_STATUS_INVALID_PAGE` on bools and enums, see s5.2), bit4 = OVERVIEW (draw a
User or Master Volume page as one screen of volume, sample format and states on
a 128x64 graphic OLED, see s5.5; `CS_STATUS_INVALID_PAGE` on any other noun) and
bit5 = METERS (two input level bars on that screen; `CS_STATUS_INVALID_PAGE`
without OVERVIEW). Bit1 is unassigned and refused. Bits 4 and 5 are refused
before caps v31.

A noun whose action mask is exactly TRIGGER (it fires a command and has no
value, so a page would show its label over `Off`) is refused as a page with
`CS_STATUS_INVALID_PAGE` (caps v24). The rule reads the mask, so it follows
the platform: today it covers DAC_MUTE_TEST (26), PRESET_RELOAD (48) and
PRESET_SAVE (79) on every build, and the Bluetooth transport triggers 81-86
on radio builds (elsewhere their mask is 0, already refused as
`CS_STATUS_INVALID_NOUN`). A trigger noun with any other action, such as CLIP
(8, TRIGGER plus IND_EQUALS), stays a valid page. Hosts should hide
trigger-only nouns from their page pickers from caps v24.
Rendering is generic: the label line is the item's name, the value line its
value formatted by unit (dB, Hz, percent, ms, on/off, enum name). Labels
come from a flash string table per noun, and targeted pages prefix the channels.

**Custom label.** `label` holds up to 18 characters and a NUL. When it is set it
replaces the whole title, channels and function together, in every layout that
draws a title, including the row shared with the value on two-row panels. It
never replaces the value or its unit. A label too long for its row is cut. An
overlay uses the label of the page it matches. Three text pages fill the label
line with their own text and ignore the label: BT_NOW_PLAYING, BT_TRACK and
WIFI_STATUS.

**Automatic title.** With an empty label the title is the channels and then the
function.

| Channels | Title |
|---|---|
| One | `Out3 Gain` |
| Every input, or every output | `All Out Gain` |
| Every channel of both kinds | `All Ch Level` |
| Some inputs and some outputs | `3 ch Level` |
| Three or more in a row | `Out1-4 Gain` |
| Any other set | `In1,2 Mute` |
| A set too long for the row | `5 ch Gain` |
| None (idle after conversion) | `Gain` |

Nouns that take both kinds of channel use the same input and output numbers, so
DSP channel 9 on an RP2350 reads `Out1`. Band nouns add the band: `In3 B4 Freq`
for PEQ band 4, `Out1-6 X1 Freq` for crossover band 1. The two-row bar layout
shares one row between title and value, so it uses `O` and `I` prefixes and `5ch`.

A page that shows several channels reads the lowest one. Enum nouns
with fixed value sets render names from per-noun label tables: INPUT_SOURCE,
SAMPLE_RATE, CROSSFEED_PRESET (Default/Chu Moy/Meier/Custom), LEVELLER_SPEED
(Slow/Medium/Fast), FILTER_TYPE, and the upmix centre/surround modes
(passive = "Sinner", adaptive = "Logician"). FILTER_TYPE covers all PEQ
types 0-13 (including the host-only Linkwitz and first-order low/high pass)
with slope-based names: PEQ low/high pass display as High Cut / Low Cut, and
shelves and cuts carry their slope ("Low Shelf 12dB", "High Cut 6dB"). A
value rendered in the LARGE font swaps to an abbreviated table sized for its
12 columns ("LS 12dB/oct", "HC 6dB/oct"); character modules always use the
long names. Special cases: a PRESET page
shows the active preset's stored name, a MACRO page the macro's name, a
targeted page with no channels
renders `--`, and an enum value with no
table entry (out-of-range or unrecognised values) falls back to `#N`.

The first time a display component attaches with an all-empty page table, it
seeds pages 0-3 as volume (LARGE), preset, input source and sample rate. On a
128x64 graphic OLED the volume page is an overview with its volume and level
bars (OVERVIEW, BAR and METERS, s5.5) from caps v31. It also
fills in any unset timing defaults (overlay hold 2 s, dwell 3 s, edit timeout
10 s), and sets `CS_DCFG_EDIT_GATED`, so arm-before-edit is the out-of-box
behaviour (s3.3). Seeding deliberately does *not* mark the CS config dirty:
it is deterministic, so every boot reproduces the same live state. It also means
that a change of the seeds, such as the overview, reaches every device whose
pages were never edited at its first boot on the new firmware. A device with
saved pages keeps them. Every seeded
page is editable or clearable like any other page, and the first host edit
saves the seeded state with it.

### 1.4 Modes and the event overlay

`mode`: 0 = HOME_FIXED (show `home_page`), 1 = CYCLE_SELECTED (rotate the
active pages at `dwell`), 2 = CYCLE_ALL (rotate the untargeted,
platform-available nouns at `dwell`, no page table needed; MACRO and the
three display nouns are skipped, as are the text nouns (their action mask is
0, s5.3) and the trigger-only nouns (s1.3), and a rotation always renders in
the small font).

The overlay is orthogonal to mode and enabled by default: when a monitored
item changes, its page is shown for `overlay_hold`, then the home content
returns. An overlay always renders its value LARGE on graphic models, or the whole
overview when the page it matches is one (s5.5).
`overlay_hold` = 0 disables the overlay entirely. Two triggers:

- **Any CS dispatch** (physical control, IR, macro step): the engine's op
  initiators call `cs_display_note_adjust()` with `{noun, targets,
  index}`; the overlay shows the matching configured page, or a synthesized
  generic page when the adjusted item has none and `CS_DCFG_OVERLAY_ANY` is
  set. A knob always gives feedback, even for items the user never
  configured. A trigger-only noun can have no configured page, so its press
  pops only through `CS_DCFG_OVERLAY_ANY`, as before: the synthesized page
  shows its label over `Off` (for example `Save` / `Off`) for the hold. MACRO, DISPLAY_PAGE, DISPLAY_EDIT and PAGE_VALUE never pop as
  themselves; a PAGE_VALUE edit pops the item it resolved to, because that
  dispatch goes through the ordinary op path.
- **Host-side changes**: a compare-poll every 128 ticks (~8 Hz) over the
  active pages' items catches Console or UAC volume changes, with a 0.05
  natural-unit threshold. Read-only items are excluded from poll-triggered
  pops (meters churn constantly) but remain valid home pages.

`CS_NOUN_DISPLAY_PAGE` (see s4) lets any button, encoder, or remote key flip
through the active pages manually; a manual selection dismisses the overlay
and restarts the dwell timer.

### 1.5 Editing from the display (DISPLAY_EDIT / PAGE_VALUE)

Two further nouns make the display a front-panel editor. `DISPLAY_EDIT`
(bool) arms editing of the shown page, from a button, remote key, or
momentary hold, with an inactivity timeout (`edit_timeout`) so the panel
never stays hot; an LED can indicate the armed state (`IND_EQUALS`) and the
display brackets the value line with `>` and `<` while armed, or `!` on both
sides when the shown item is read-only (s5.1). `PAGE_VALUE` (virtual) resolves the currently shown page's
`{noun, targets, index}` at event time and applies STEP / INC / DEC / TOGGLE
through the normal dispatch path using the resolved noun's unit, step law,
and range: continuous items step, bools switch (a TOGGLE flips; an encoder
detent sets on for up and off for down), pages with several channels fan out
through the multi-channel engine, read-only pages no-op.

`CsDisplayCfg` flag bit1 (`CS_DCFG_EDIT_GATED`) gates `PAGE_VALUE` behind
edit mode, and page seeding sets it, so a fresh config is gated and a host
that wants direct adjust clears the bit; a config saved before 2026-08-24
keeps whatever it stored. While gated and edit is OFF, `PAGE_VALUE` steps
navigate pages instead and a `PAGE_VALUE` toggle does nothing (the edit
button owns arming). One encoder plus one button therefore forms the classic browse /
arm / adjust front panel with no additional machinery. ADJUST (pots) is
deliberately excluded: an absolute control against a changing target would
slam values on every page change. A `PAGE_VALUE` binding must carry zeroed
value/step/range fields (nothing static to validate them against); stepping
uses the resolved noun's defaults plus encoder acceleration, and the op and
gesture-session state reset whenever the resolved item changes (a per-binding
and per-IR-command resolved-item key).

Buttons, encoders and IR commands may bind `PAGE_VALUE`. **Macro steps may
not**: it is rejected at step validation exactly like `CS_NOUN_MACRO`,
because a stored sequence that edits whatever happens to be on screen is
non-deterministic.

### 1.6 Layers (forward compatibility)

The overlay keys off what was *dispatched*, not which physical control
moved, so future layered controls (one encoder, several nouns via a layer
switch) display correctly with no changes here. A layer-switch event would
simply become one more poppable page.

## 2. Wire reference

### 2.1 Display binding (existing 24-byte CsBinding)

`type` = CS_TYPE_DISPLAY (8), `gpio[0]` = SDA, `gpio[1]` = SCL, `index` =
model (1..8), `value` = I2C address (0, or 0x08-0x77) for the model default,
all other fields 0 (strict, like the IR container). Second display slot
rejected with `CS_STATUS_DISPLAY_IN_USE`.

### 2.2 `CsDisplayCfg` (12 bytes)

| Offset | Size | Field | Notes |
|---|---|---|---|
| 0 | 1 | `mode` | 0 FIXED / 1 CYCLE_SELECTED / 2 CYCLE_ALL |
| 1 | 1 | `home_page` | page slot shown in FIXED mode |
| 2 | 2 | `dwell` | rotation period, 0.1 s units (min 10 in cycle modes) |
| 4 | 2 | `overlay_hold` | pop-up hold, 0.1 s units (0 = overlay disabled) |
| 6 | 1 | `brightness` | 0-255; OLED contrast, applied by the init script (0 = the driver default) |
| 7 | 1 | `flags` | bit0 = overlay includes unconfigured dispatches; bit1 = PAGE_VALUE gated behind edit mode (steps navigate while unarmed); bits 3:2 = label alignment, bits 5:4 = value alignment (0 left, 1 centre, 2 right; 3 reserved and rejected) |
| 8 | 2 | `edit_timeout` | edit-mode inactivity auto-disarm, 0.1 s units (0 = manual only) |
| 10 | 1 | `scroll_step` | text page scroll, 10 ms a column (s5.3): 0 = the default 350 ms, else 10-250 (0.1-2.5 s); 1-9 and 251-255 are rejected. Caps v24 |
| 11 | 1 | `reserved` | write 0 |

Brightness reaches the panel through the init script, so a change takes
effect on the next attach or after an I2C fault re-init; character modules
ignore it (their backlight line is driven on unconditionally).

### 2.3 `CsDisplayPage` (24 bytes)

| Off | Size | Field | Meaning |
|---|---|---|---|
| 0 | 1 | `noun` | `CsNoun` to show |
| 1 | 1 | `index` | filter band for band nouns, else 0 |
| 2 | 2 | `targets` (uint16) | channel mask, 0 for untargeted nouns |
| 4 | 1 | `flags` | `CS_DPAGE_ACTIVE` 0x01, `CS_DPAGE_LARGE` 0x04, `CS_DPAGE_BAR` 0x08, `CS_DPAGE_OVERVIEW` 0x10, `CS_DPAGE_METERS` 0x20 |
| 5 | 19 | `label` | custom title, all zero = automatic. The firmware forces the last byte to 0 |

All-zero clears the slot.

### 2.4 Commands (`CS` page 0x0A)

| Command | Page | Cmd | Dir | Address (`wValue`) | Size | Notes |
|---|---|---|---|---|---|---|
| `CS.DISPLAY_CONFIG` | 0x0A | 0x70 | GET, SET | none (0) | GET 12, SET 12 | `CsDisplayCfg`. GET reads the live record, SET is deferred |
| `CS.DISPLAY_CAPS` | 0x0A | 0x71 | GET | none (0) | GET 4 | `{max_pages, model_count, reserved[2]}` |
| `CS.DISPLAY_PAGE` | 0x0A | 0x74 | GET, SET | page 0-15 | GET 24, SET 24 | `CsDisplayPage`. All-zero clears |
| `CS.DISPLAY_STATUS` | 0x0A | 0x73 | GET | none (0) | GET 8 | `CsDisplayStatus` |

In firmware 1.1.6 the config GET (opcode 0x28) returned 16 bytes, the four
limit bytes followed by the config. They are now two commands,
`CS.DISPLAY_CAPS` and `CS.DISPLAY_CONFIG`, and the config reads and writes
the same 12 bytes.

`CsDisplayStatus`: `init_state` (0 down / 1 initializing / 2 live / 3
error-backoff), `current_page` (0xFF = none or a synthesized overlay),
`flags` (bit0 overlay showing, bit1 edit armed), `model`, `nak_count`
(uint16, saturating count of I2C aborts), `reserved[2]`.

All SETs are deferred single-deep handoffs in the established shape. Every
change saves itself (see "Saving device settings" in `../commands.md`).
`cs_last_slot` tags:
`0x50` bare for the config, `0x50 | page` for a page (0x50 = display
namespace, distinct from 0x60 macros). New status codes:
`CS_STATUS_DISPLAY_IN_USE` 0x22, `CS_STATUS_PIN_NOT_I2C` 0x23,
`CS_STATUS_I2C_IN_USE` 0x24, `CS_STATUS_INVALID_PAGE` 0x25.
A bad page index or a wrong length STALLs with `VC_ERR_ADDRESS` or
`VC_ERR_LENGTH` and does not touch the status packet. A SET while one of the
same kind is pending STALLs with `VC_ERR_BUSY` and posts BUSY. The reason is
readable from `SYS.LAST_RESULT`.

**Caps discovery.** The fixed `CsCapsHeader` fields are unchanged and
`caps_version` becomes 10, but adding `CS_TYPE_DISPLAY` grows the caps
**type table** by one 4-byte `CsTypeDesc` row, so the `CS.CAPS`
header response goes from 40 to 44 bytes. This is the self-describing
mechanism documented since caps v3: hosts read `type_count` and locate the
post-table fields (`max_ir_commands`, `max_macros`, `max_macro_steps`) at offset `4 + 4 * type_count`, never at a hard-coded
offset. Every other structure (`CsBinding`, `IrCommand`, `CsStatusPacket`,
`CsExtStatusPacket`, `CsNounDesc`) is byte-identical to caps v9. This is the
one pre-existing GET whose length changes at caps v10; external clients that
do exact-length readback (see the ESP32 front-panel client) must be updated
before shipping this firmware to them. Display limits are served separately
by `CS.DISPLAY_CAPS`.

## 3. IR commands on several channels

An `IrCommand` may select several channels in `targets`, under the same
validation as bindings. All button-subset actions compose, including
hold-to-repeat on INC/DEC and MOMENTARY engage/restore.

Runtime cost is bounded by physics: an IR receiver delivers one key at a
time, so the IR path gets a pool of **2** shared multi-channel contexts (one may be
pinned by a held momentary while another key fires), not one per
command slot. Pool exhaustion (only reachable via a held momentary plus
interleaved multi-channel keys) drops the new op for that press. The tick pumps
BUSY channels, ages sessions, and frees an idle context back to the pool;
receiver teardown restores any engaged multi-channel momentary first.

IR commands may also bind `PAGE_VALUE` (INC / DEC / TOGGLE), so a remote can
drive the browse/arm/adjust panel. Each command carries its own resolved-item
key, and a resolved page with several channels borrows a context from the same pool.

## 4. New nouns

| Noun | Value | Kind | Notes |
|---|---|---|---|
| `CS_NOUN_CPU_LOAD` | 53 | continuous percent 0-100, read-only | `global_status.cpu0_load`, the same source as the cpu0 byte of `MEAS.LEVELS`; bindable to IND_ABOVE / IND_LEVEL (PWM meter LED) and displayable |
| `CS_NOUN_DISPLAY_PAGE` | 54 | enum 0-15 | STEP/INC/DEC/SET (+WRAP) select the shown page; read = current page (0xFF when none); steps skip empty page slots exactly like PRESET skips empty presets |
| `CS_NOUN_DISPLAY_EDIT` | 55 | bool | arm editing of the shown page (TOGGLE/SET/MOMENTARY; IND_EQUALS for an armed LED); auto-disarms after `edit_timeout` |
| `CS_NOUN_PAGE_VALUE` | 56 | virtual | STEP/INC/DEC/TOGGLE applied to the shown page's item, resolved at event time (s1.5); value/step/range fields must be 0; no ADJUST; not usable as a macro step or as a page noun |

All three display nouns are no-ops (and read idle) without a live display
component, so they are valid to configure in advance.

Caps v26 adds the stream page nouns (radio builds; the AirPlay two only in
images built with AirPlay). Rendering is in s5.3, "Stream pages".

| Noun | Value | Kind | Notes |
|---|---|---|---|
| `CS_NOUN_BT_STREAM` | 101 | text, display only | `Bluetooth` over `Off`, `Idle`, `Connected` or `SBC 328k 44.1k` |
| `CS_NOUN_BT_BITRATE` | 102 | continuous kbit/s 0-1000 (`CS_UNIT_KBPS`), read-only | SBC from the newest frame header, AAC measured; 0 (`--`) while not streaming |
| `CS_NOUN_BT_SIGNAL` | 103 | continuous dBm -100..-20, read-only | the phone's link signal (vendor Read Raw RSSI 0xFC48); -100 (`--`) with no reading |
| `CS_NOUN_BT_BUFFER` | 104 | continuous ms 1-500 (`CS_UNIT_MS_LOG`), read-only | the playout fill while Bluetooth plays; 0 (`--`) otherwise |
| `CS_NOUN_AIRPLAY_STREAM` | 105 | text, display only | `AirPlay` over `Off`, `Idle`, `Connected` or `ALAC 912k 44.1k` |
| `CS_NOUN_AIRPLAY_BITRATE` | 106 | continuous kbit/s 0-2000 (`CS_UNIT_KBPS`), read-only | audio payload over the last second; 0 (`--`) while not streaming |

## 5. Fonts and rendering (graphic OLEDs)

One font in flash, none in RAM: 5x8 (ASCII 32-126, 95 x 5 B = ~480 B) giving
21 columns at a 6 px pitch. There is no second font table: LARGE text is the
same font **pixel-doubled at render time** through a 16-entry nibble LUT,
producing 10x16 glyphs at a 10 px pitch, so 12 large columns fit across
128 px and the value occupies two page rows (`value_row` and `value_row + 1`).
Rendering is column-on-the-fly from the font into the transmit ring; there is
no pixel framebuffer and no staging bitmap, except for the overview page, which
also has digits of its own (s5.5). Character modules ignore fonts
entirely (glyphs in module ROM), apart from the CGRAM cells uploaded for level
bars (s5.2) and the signal meter (s5.4).

### 5.1 Line layout and edit markers (caps v11)

Each logical line is laid out across its physical width after formatting and
before the change diff, so alignment costs one pass over a 21-byte buffer at
the render decimation and never adds a byte of I2C traffic (a dirty row
already rewrites every column). The label uses the model's column count; the
value uses 12 when LARGE on a graphic panel and the model's count otherwise.
Alignment comes from the two `CsDisplayCfg.flags` fields (s2.2) and applies
to every view, including the overlay, CYCLE_ALL, and the idle "DSPi" line.

While edit is armed the value line carries the markers, `>` and its mirror
`<` (or `!` for a read-only item), in the margin the alignment is not using,
one blank column clear of the value: a left-flushed value takes the right
marker only, a right-flushed value the left marker only, and a centred value
both. The value's own placement is computed from the full line width whether
armed or not, so arming never moves it under any alignment; a marker follows
the value's length instead, stepping a column as `-9.5 dB` becomes
`-12.5 dB`. Only a value long enough to reach a marker gives up columns: it
is truncated to width minus 2 (minus 4 when centred), which is the one case
where arming reflows the line.

Character modules draw the markers from module ROM and graphic panels from
the 5x8 table, so no CGRAM glyph upload is needed; a filled-triangle marker
would require one and is deliberately out of scope.

### 5.2 Level bars (caps v13)

`CS_DPAGE_BAR` plots the value's position within the noun's full range
(`CsNounDesc.min_q`/`max_q`, so no page field is needed), mapped
logarithmically for Hz and Q as the `IND_LEVEL` meter LEDs are, linearly
otherwise. Validation rejects the flag on any noun with no usable span,
which is every bool and enum.

**Character panels** draw the bar from five CGRAM cells uploaded at the tail
of the init script (followed by the signal meter's outlined block, s5.4): codes 1-5 fill 1-5 of a glyph's 5 columns, giving
`5 * cols` steps (80 on a 16-column panel). Code 0 is deliberately unused so
bar strings stay ordinary NUL-terminated C strings, and building the solid
cell in CGRAM rather than using the ROM block at 0xFF removes any dependency
on what a given module has at that code point.

Where the bar goes depends on how many rows the model has spare:

| Model | Layout with BAR |
|---|---|
| 16x2, 20x2 | label and value share row 0, bar on row 1 |
| 20x4 | row 0 blank, label row 1, value row 2, bar row 3 |
| Graphic | no bar row; the value row's pixels invert instead |

On a 2-row panel the value is folded into the label row: the label switches
to compact channel prefixes (`O1`/`I2`/`I3B4`/`O1X1`), the value drops the
space before its unit, and the value is placed flush right and never
truncated, with the label giving up columns instead. `Volume   -12.5dB` and
`C2B4 Freq 1200Hz` both land in exactly 16. Neither the merged line nor the
bar takes the configured alignment: the merged line owns its own placement
and a bar is inherently full-width.

**Graphic panels** spend no row. The renderer already emits font columns one
at a time, so the bar is an inverted run: pixel columns below the bar extent
are XORed on the value row (both page rows when LARGE), giving a lit block
with the glyphs knocked out of it at 128 steps. This is why the model table
carries `DISP_NO_BAR_ROW` for them; a bar change dirties the value row, the
same row a value change would.

### 5.3 Text pages (caps v24)
*Last updated: 2026-12-14 (96 and 103 draw the signal meter, s5.4). Previously 2026-12-14 (stream pages 101-106, caps v26). Previously 2026-12-11 (Wi-Fi pages 94-96, caps v25). Previously 2026-12-08 (scroll step set by `CsDisplayCfg.scroll_step`, bus arithmetic at 100 ms). Previously 2026-12-08 (two-line pages 92 and 93, shared scroll clock, pop preference). Previously 2026-12-08 (track progress page). Previously 2026-12-08 (new)*

A text noun (`CS_KIND_TEXT`) has no value, only text. The only ones are
`BT_TITLE`, `BT_ARTIST` and `BT_ALBUM` (87-89), one field of what the
connected phone says it is playing on the value line, and the two-line pages
`BT_NOW_PLAYING` (92) and `BT_TRACK` (93) ("Two-line pages" below), and, from
caps v25, the radio page's `WIFI_STATUS` (94) and `WIFI_IP` (95) ("Wi-Fi
pages" below), and from caps v26 `BT_STREAM` (101) and `AIRPLAY_STREAM` (105)
("Stream pages" below; 105 only in images built with AirPlay). They exist in radio builds only. Their action
mask is 0 and their `dflags` carry `CS_NDF_DISPLAY` (`0x02`), so a page may
show them but no control, indicator, macro or CYCLE_ALL can use them. In a
build without a radio `dflags` reads 0 and a page naming one is refused with
`CS_STATUS_INVALID_NOUN`. `BT_PLAYING` (90) is an ordinary read-only bool and
renders as `--` (no phone), `Stopped`, `Paused` or `Playing`. `BT_PROGRESS`
(91) is an ordinary read-only percent that renders as times ("Track progress"
below).

**Fold.** The phone sends UTF-8 and the fonts are ASCII 32-126, so the text
is folded before layout (`control_surfaces_text.c`, both tables in flash):

- Latin-1 and Latin Extended-A letters (U+00C0-U+017F) become their base
  letter: `Beyoncé` reads `Beyonce`, `Æ` `A`, `ß` `s`, `Ł` `L`. Latin-1
  symbols (U+00A0-U+00BF) take the nearest ASCII (`©` `C`, `«` `<`, `¿` `?`).
- General punctuation (U+2000-U+203A) becomes ASCII: curly quotes straight,
  dashes `-`, the ellipsis `...`, spaces ` `. U+2212 (minus) is `-`.
- Soft hyphen, zero-width characters, combining marks (U+0300-U+036F),
  variation selectors and the BOM are dropped, so `e` plus a combining acute
  reads `e`.
- Controls become a space. Anything else, and every malformed, overlong or
  surrogate sequence, becomes `?` (one per code point, or per bad byte).

**Placeholder.** Empty text (no phone, no AVRCP channel, a phone that sends
no metadata, or an empty field) renders `--`.

**Two-line pages (92, 93).** These put the track on the label line in place
of the noun label, so the panel shows two lines of track:

| Noun | Label line | Value line |
|---|---|---|
| `BT_NOW_PLAYING` (92) | `Title - Artist` | the track times, exactly as `BT_PROGRESS` shows them |
| `BT_TRACK` (93) | the title | `Artist - Album` |

- A joined line skips an empty field with its separator, so there is never a
  leading, trailing or doubled ` - `: a title alone reads as the title, an
  artist alone as the artist. Each field is folded, then trimmed of leading
  and trailing spaces, so a field of spaces or control characters is empty.
- `BT_TRACK` drops the album when it repeats the title, compared after the
  fold and without regard to case, alone or followed by ` - Single`. A single
  is the commonest case (Spotify sends the title as the album, Apple Music
  appends ` - Single`), and the title is already on the line above, so the
  album would only spend columns. An album that merely contains the title
  (`Song - EP`, `Song (Deluxe)`) is kept, and the artist is never compared
  (`Weezer - Weezer` is real information).
- Empty label line: the noun label stands in (`Now Playing`, `BT Track`).
  Empty value line on 93: `--`. 92 always has its times (`--` with no
  position).
- Lengths: the longest joined line is 113 columns (63-byte title, ` - `,
  47-byte artist); `BT_TRACK`'s value line is at most 97. Folding never
  lengthens the text, so every length and offset fits `uint8_t` and the line
  is built in one 114-byte buffer (`BT_AUDIO_NP_LINE_MAX`), on the stack only
  while a render composes it.
- The label line is always the small font and never carries the edit marker,
  so it is `cols` wide (21 on a graphic panel); label alignment places a line
  that fits. The value line follows the value rules: 12 columns for LARGE on a
  graphic panel, less the marker room while edit is armed (a lock, `!`, since
  both are read-only), value alignment for a line that fits.
- 4-row character panels use rows 1 and 2 as for any page; graphic panels
  put the label line on page row 0 and the value line on row 3 (rows 3-4 for
  LARGE), or row 2 on a 128x32.
- Level bar: `BT_NOW_PLAYING` takes `CS_DPAGE_BAR` and its bar is the track
  progress, the value `BT_PROGRESS` feeds a bar (the display reads the bar of
  92 from noun 91; `cs_noun_get()` is unchanged and still reads 0 for a text
  noun). A 4-row panel draws it on row 3, a graphic panel as the inverted run
  behind the times. On a 2-row panel the times merge into the label line as
  for 91, tight form first, with 9 columns of the line reserved for the track
  rather than 91's 5 for the label, but never fewer than 7 for the times (an
  hour-long elapsed time): `Bohemian Rh 1:23` on 16 columns, since
  `1:23/3:45` does not fit 7. The scrolling track window is whatever the times
  leave, so it changes width (and restarts its scroll) only when the times
  change their width. `BT_TRACK` and 87-89 have no span, so a page asking for
  a bar on them is refused with `CS_STATUS_INVALID_PAGE`, at the wire and at
  boot, as before.
- The host-change poll skips read-only nouns, so a ticking position never pops
  92 or 93.

**Scroll.** Text wider than its line scrolls left one column per step:
the start is held 2 s, each step lasts 350 ms, the end is held 1.5 s, then
the text jumps back to its start. The same timeline serves every text line,
the long joined ones included. The step is the display config's
`scroll_step` (s2.2), 0.1 s to 2.5 s a column in 10 ms units, with 0 meaning
the 350 ms default; the two holds stay fixed. A config that changes the step
restarts the scroll from the start on the new timeline. The width is the line's columns (12 for a
LARGE value on a graphic panel) less the edit marker room, so arming edit
does not make scrolled text collide with a marker. The scroll restarts from
the start whenever the text changes, the page or window width changes, or the
text leaves the screen and comes back.

Both lines of a two-line page run on one clock: they hold, step and return
together, timed by the line with the most to scroll, and a shorter line waits
at its end until the longer has finished (`cs_text_scroll_span()`). A line
that fits never moves. In phase was chosen over a clock per line because a
step then costs one render and one movement for the eye, the bus carries the
same bytes either way, and two lines stepping out of step look restless; the
shorter line simply rests on its end. The value line of 92 (the times) is not
text and refreshes through the ordinary render without touching the clock.

The step is set by the slowest bus a display can sit on and by the panel
itself. A scroll step dirties one value line, which the driver rewrites whole:

| Model | One step costs | Share of a 350 ms step |
|---|---|---|
| HD44780 behind a PCF8574, 100 kHz | address write (5 B) plus 4 B per column (1 + 4 x 16 = 65 B, or 81 B at 20 columns), 9 bits a byte: about 6.4 ms (16 columns), 7.7 ms (20) | about 2 % |
| SSD1306 / SH1106, 400 kHz, LARGE value | two page rows of about 135 ring words each, drained at most 16 words per 1 ms tick: about 18 ms | about 5 % |

A two-line page that steps both lines at once rewrites both:

| Model | Both lines step | Share of a 350 ms step |
|---|---|---|
| HD44780 behind a PCF8574, 100 kHz | two rows of 70 B (16 columns) or 86 B (20): about 12.6 ms or 15.5 ms | about 4 % |
| SSD1306 / SH1106, 400 kHz, small font | two page rows: about 17 ms | about 5 % |
| SSD1306 / SH1106, 400 kHz, LARGE value (93) | the label page row and the two value page rows: about 26 ms | about 7.5 % |

On 92 the label line steps alone (6.3-7.7 ms on the LCDs, about 8.5 ms on a
graphic panel) and the times add one value rewrite a second.

At the fastest step the host may set, 100 ms, the same rows take a larger
share. Two 20-column LCD rows (2 x 86 B x 9 bits at 100 kHz) are about
15.5 ms, 16 % of the step; at 100 kHz the bus, not the ring, is the limit
(about 11 B leave a millisecond against 16 words queued a tick). The LARGE
93 page on a graphic panel is three page rows of about 135 words drained 16
a tick, about 26 ms or 26 %. In the second the 92 times change as well, one
more value rewrite (about 17 ms graphic, 7.7 ms LCD) lands in the same
100 ms, so the worst case is about 43 % busy and the ring is empty well
before the next step is due. Steps stay evenly spaced, nothing starves, and
100 ms stays the floor on every model.

So a step leaves the bus idle about 92 % of the time even in the worst case
and every other row change still lands on time. A step never tears: the render that applies it
starts only when the previous row has gone out whole, and the step is due
from the 1 ms tick rather than the 32-tick render decimation, so steps stay
evenly spaced. With two lines on one clock their step is due at the same
tick, so one forced render covers both, and the second row goes out right
after the first while no render may start (a render waits for the row in
flight and only refreshes a row still queued), so neither tears nor starves.

The default step is 350 ms and the end still jumps back rather than
wrapping. Faster fits the bus (above), but an HD44780's twisted-nematic glass
takes a few hundred ms to settle, longer when cold, so steps much under
300 ms smear on a character LCD rather than read faster; OLEDs follow at any
allowed step. The owner found 350 ms a little fast on character LCDs, hence
the setting: slower steps only lengthen the round (113 columns on 16 at 2.5 s
a column is a 243.5 s round, well inside the timeline's 32-bit arithmetic). A
wrap with a gap would shorten nothing that matters here: the longest line is
113 columns, a 37 s round on 16 columns (2 + 96 x 0.35 + 1.5 s), against a
track of several minutes, the title is at the start where the round begins,
and the 1.5 s hold shows the artist (92) or album (93) at rest. Keeping one
timeline also keeps 87-89 exactly as they were.

**Track change pop.** When the title changes to a non-empty one, the overlay
shows the fullest now playing page configured for `overlay_hold`: the
`BT_TRACK` page, else the `BT_NOW_PLAYING` page, else the `BT_TITLE` page, and
only when such a page is configured (untargeted). `BT_TRACK` comes
first because at a new track it names the track most fully (title, artist and
album), while 92 would show `0:00` beside the title and artist. `CS_DCFG_OVERLAY_ANY` does not
synthesize one, since it covers items the user adjusts, not tracks. No pop
happens while edit is armed (the overlay would become the edited item), for
the title already playing when the display comes up, or when the text clears.
A pop that also changes the title restarts the scroll, so a long title is held
at its start for the whole 2 s default hold.

**Track progress.** `BT_PROGRESS` (91) is an ordinary read-only CONT noun
(percent 0-100, the share of the track elapsed), so its page takes
`CS_DPAGE_BAR` like any meter and the bar draws elapsed over total with the
existing bar code: character cells on a character module, the inverted run
behind the value on a graphic panel. Its value line shows times instead of the
percent, formatted by `cs_text_progress()` in `control_surfaces_text.c`:

- `1:23 / 3:45`, elapsed then total, seconds truncated on both.
- Hours, `0:12:34 / 1:02:03`, on both times once the length reaches an hour
  (with no length, once the elapsed time does), so the line never changes
  shape at the hour.
- The widest form that fits the line wins: with the spaces, then without
  (`1:23/3:45`), then the elapsed time alone. A LARGE value on a graphic
  panel has 12 columns, so `12:34 / 45:00` shows as `12:34/45:00` and an
  hour-long track as its elapsed time alone; a 16-column LCD fits
  `1:02:03/2:03:04`. The edit marker's room comes off first, as for text.
- On a 2-row panel with the bar on (the value merged into the label row) the
  form without spaces is tried first and the label keeps 5 columns
  (`BT P 1:23/3:45` on 16 columns).
- No length: the elapsed time alone. No position (no phone, or a phone that
  gives none): `--`. The bar is empty while either is unknown.

The value refreshes through the ordinary render: every 32 ms render compares
the formatted line with what was sent, so the value row is rewritten only
when the seconds change, about once a second, and the bar row (or the
inverted run) only when its cell or pixel moves. No forced render, no full
redraw, and the text scroll clock is untouched (it belongs to the text nouns
alone). Rows never tear, since a render waits for the row in flight. The
host-change poll skips read-only nouns, so a ticking position never pops the
overlay; the pop at a track change is unchanged by it.

**Cost.** Radio builds only: the fold and scroll module is about 0.8 KB of
flash, 285 B of it the two tables, plus 14 B of statics in the display module
(the scroll clock and the pop's last seen title). The folded text is a 64 B
stack buffer during a render. The progress formatter adds about 0.6 KB of
flash and no statics. Plain builds carry only the five noun rows and labels.
The two-line pages (2026-12-08) add the join and the shared clock: about
1 KB of flash and 4 B of statics (the second line's length, width and
offset, and the shared span); the line buffer grows to 114 B and lives in its
own out-of-line frame so it never adds to the render's formatting stack (the
measured frame sizes are in `current_architecture.md`). Plain builds add only
the two noun rows and labels. The scroll step setting adds no RAM; plain
builds carry only its range check at apply and load (a few dozen bytes of
flash).

**Host harness.** `tools/radio_test/cs_display_harness.c` builds the real
`control_surfaces_display.c` on the host against an emulated panel (HD44780
DDRAM behind the PCF8574, SSD1306 pixels read back into glyphs) with fake
now playing text. Run with no argument it prints frames of these pages on
16x2, 20x4 and 128x64 panels; `run.sh` runs it with `--check`, which asserts
the glass matches the driver's lines whenever the bus is idle, both lines of
93 step together, a bar on 93 or 87 is refused while 92 takes one, and the
pop's preference.

**Wi-Fi pages (caps v25).** `WIFI_STATUS` (94) is a two-line text page: the
stored network name on the label line, folded like the track text (an empty
name keeps the label `Wi-Fi`), and the join state on the value line
(`control_surfaces_spec.md` section 5 lists the words; joined it reads
`-58 dBm ch 6`). `WIFI_IP` (95) keeps its label and shows the address on the
value line. Both scroll on the page scroll clock. Their change count hashes
the state, reason, address and stored name but not the signal, so a name that
is scrolling is not sent back to its start every 2.5 s by a new reading.
Neither takes a level bar. `WIFI_RSSI` (96) is an ordinary read-only meter
and does: put it on its own page with `CS_DPAGE_BAR` for a signal bar. It
renders `-61 dBm`, or `--` at the -100 floor it reads while not joined, beside
five signal blocks (s5.4) unless the page has the bar.
`WIFI_CONNECTED` (97) renders `Connected` or `Offline`. The read-only radio
nouns never pop the overlay. The enables (98-100) are ordinary writable bools
that render `On`/`Off`, can be edited from the page, and pop their configured
page when a host changes them, like any writable item.

**Stream pages (caps v26).** `BT_STREAM` (101) and `AIRPLAY_STREAM` (105) keep
their labels (`Bluetooth`, `AirPlay`) and put the stream on the value line:
`Off` (the receiver is switched off), `Idle` (on, no phone or sender),
`Connected` (a phone or sender is connected but not streaming), or a summary
while it streams, `SBC 328k 44.1k`, `AAC 256k 44.1k` or `ALAC 912k 44.1k`.
The bitrate is whole kbit/s and is left out until one is known (`AAC 44.1k`
for the first second of an AAC stream). A board without a radio reads
`No radio`. One formatter (`cs_text_stream()` in `control_surfaces_text.c`)
builds both lines, and every summary fits 16 columns. The text is read at each
render, so a new bitrate reaches the glass within a frame, but the change
count hashes only the state, codec and sample rate, so a bitrate wobble never
restarts a scroll. Neither takes a level bar.

The meters are ordinary read-only continuous nouns and take a bar on a page of
their own. `BT_BITRATE` (102) and `AIRPLAY_BITRATE` (106) render `328 kbps`
(unit `CS_UNIT_KBPS`, plain integer kbit/s), or `--` at 0, which they read
while nothing streams. The SBC figure is calculated from the newest frame
header (subbands, blocks, channel mode, bitpool and rate, A2DP 12.9), so it
follows a phone that lowers its bitpool under the negotiated maximum. The AAC
and AirPlay figures are the payload of the last whole second. `BT_SIGNAL`
(103) renders like `WIFI_RSSI`, `-58 dBm` with the same blocks: the phone's link signal from the
controller's vendor Read Raw RSSI. It reads its -100 floor, shown `--`, with
no phone or before the first reading, and a real reading is held at -99 or
above. `BT_BUFFER` (104) is the playout fill while Bluetooth plays, `180 ms`,
and `--` otherwise.

### 5.4 Signal meter (pages 96 and 103)
*Last updated: 2026-12-14 (blocks and number grouped and placed by the value alignment). Previously 2026-12-14 (new)*

`WIFI_RSSI` (96) and `BT_SIGNAL` (103) show the value as one group: five
blocks, one space, then the number, `####o -54 dBm` (`#` a filled block, `o`
an outlined one). No caps, wire or slot change: it is rendering only, for
every display model.

| Blocks | Reading |
|---|---|
| 5 | -50 dBm or better |
| 4 | -51 to -58 |
| 3 | -59 to -66 |
| 2 | -67 to -75 |
| 1 | -76 or worse (any real reading) |
| 0 | no reading (the -100 floor): five outlined blocks and `--` |

The thresholds are one table, `k_sig_edge` in `control_surfaces_display.c`,
shared by both nouns. `disp_format_value()` counts the blocks from the same
whole dBm it prints, so the two cannot disagree at a rounding edge (-50.6
shows `-51 dBm` and 4 blocks).

**Glyphs.** Both blocks are full 5x7 cells, the same size. Character panels
use the bar's solid CGRAM cell (code 5) for a filled block and a sixth CGRAM
glyph, code 6, for the outlined one (a 1-dot frame). It is uploaded after the
five bar cells at the tail of the init script on both the HD44780 and the
US2066 paths, one glyph per step as before: 36 ring words (the step waits for
40 free of the 63) on the HD44780 path and 18 (waits for 20) on the US2066
path, the same per glyph as the bar cells, so the 64-word ring does not grow.
Code 0 stays unused, code 7 is the one CGRAM slot left. Graphic panels map the
same two codes to font glyphs (all columns lit, and a frame), so the line
reads the same; codes 1-4 never reach a graphic panel's text because the bar
there is an inverted run.

**Fixed width.** The number sits in a field as wide as a real reading,
`-NN dBm` (7 columns), so the group is 13 columns. With no reading the blocks
stay in the same columns and `--` follows the space, padded to the field
(`ooooo --     `), so nothing moves when a reading arrives or goes.

**Placement.** The group is laid out like any other value: the configured
value alignment places it and the edit markers follow s5.1.

| Panel | Left | Centre | Right |
|---|---|---|---|
| 16 columns | `####o -54 dBm   ` | ` ####o -54 dBm  ` | `   ####o -54 dBm` |
| 20 columns | `####o -54 dBm       ` | `   ####o -54 dBm    ` | `       ####o -54 dBm` |
| Graphic, small font (21) | `####o -54 dBm        ` | `    ####o -54 dBm    ` | `        ####o -54 dBm` |
| Graphic, LARGE (12) | `####o -54dBm` | same | same |

**Fitting.** If the group (plus the marker columns while edit is armed: 2, or
4 when centred) does not fit, the field drops the space before the unit,
`-NNdBm` (6 columns, group 12). LARGE always takes this step and fills its 12
columns exactly. If that still does not fit, the blocks are dropped and the
number is laid out alone, as any other page; the number is never truncated.
The choice depends only on the field width, never on whether there is a
reading, so a page does not flip layouts as the phone comes and goes. Cases:

- Edit armed on 16 columns: left `####o -54 dBm ! `, right ` ! ####o -54 dBm`,
  centred `! ####o -54dBm !` (tightened, so the group sits one column right of
  where it is unarmed).
- Edit armed on LARGE: no room, `-54 dBm !` (and `-- !` with no reading).
- A 3-digit reading is wider than the field and stands alone; the whole-dBm
  readings (-99 to -20) never give one.

**With `CS_DPAGE_BAR`.** The bar is the meter, so the value line is the number
alone, exactly as before: folded into the label row on 2-row panels
(`BT Signal -58dBm` over the bar), on its own row over the bar on 4-row
panels, and inside the inverted run on graphic panels (inverted blocks would
read as their opposites).

**Cost.** No RAM: the glyph tables are const, and the group is built in a
22-byte stack buffer at the render decimation only while a signal page is
shown. The value line is diffed as before, so the row is sent again only when
the number or the block count changes. Init on a character panel sends one
more glyph (about 3.5 ms on the 100 kHz PCF8574 bus).

### 5.5 Overview page (caps v31)
*Last updated: 2027-01-01 (new)*

`CS_DPAGE_OVERVIEW` turns a page of `USER_VOLUME` (0) or `MASTER_VOLUME` (1)
into one screen that answers what a listener looks up most: how loud, in which
format, and is anything in the way. It needs 128x64 pixels (models 6 and 8).
Any other model draws the page as if the flag were not set, so one configuration
serves every panel.

It stays a volume page in every other respect: it takes part in the home modes,
pops when the volume changes, and `PAGE_VALUE` adjusts its volume. LARGE and the
alignment fields have no effect on it. CYCLE_ALL shows the volumes plainly,
since it has no pages and so no flags.

| Part | Shows | Asked for by |
|---|---|---|
| Top left | The custom label, else the sample format: `48 kHz 24-bit` | always |
| Top right | The states below | always |
| Middle | The page's volume, 26-pixel digits, with `dB` where it fits (not from -100.0 down) | always |
| Bar | That volume from -60 to 0 dB; a thin line marks the rest of the range | BAR |
| Two lines | Input channels 1 and 2, -60 to 0 dBFS | METERS |

**States.** From left to right:

| Word | When |
|---|---|
| `CLIP` | A clip flag is set, and for 3 s after it was last seen set, as a host may clear it at once |
| `USER-12` or `MASTER-12` | The volume the page is not about is at -0.5 dB or below |
| `LOUD` | Loudness compensation is on |
| `EDIT` | An edit is armed; this screen has no edit markers |

`MUTED` takes the place of the number whenever nothing can be heard: User Mute,
the host's mute with USB as the input, the User Volume at its bottom step
(-60 dB, which is silence) or the Master Volume at its mute step (-128).

The line holds 21 characters. The states go first: a label is cut to what they
leave, and the format shrinks to `48k/24`, then goes. Should the states not fit
either, LOUD is left out first, then the other volume.

**Format.** The rate is the one the device runs at, which follows whatever input
is active, as on the `SAMPLE_RATE` page. The bit depth is that of the open USB
stream, or the last one while the host pauses; it is left out before the first
stream and for every other input, whose word length the device does not know.

**Level bars.** A bar jumps to a higher level at once and falls 3 pixels a
render pass (32 ms). A source that stops delivering shows none.

**Burn-in.** This screen is meant to stay up, so the whole picture moves by up
to 3 pixels right and down, one pixel a minute, round a loop of 12 places. That
is why the layout is 125 pixels wide.

**Drawing.** The picture is drawn into a 1 KB framebuffer, a third of it a tick,
because drawing it at once delays the audio loop enough to drain an output ring.
No row is sent until it is complete. Each row's hash tells whether it changed,
so a volume step sends the rows of the number and the bar. The level bars are
not in the framebuffer: they are laid over their rows as these are sent, and a
moving level costs one or two rows a pass and no drawing. Nothing is drawn while
nothing changes. The drawing (`cs_overview.c`) is SDK-free.

The digits, `MUTED` and `dB` are drawn from IBM Plex Sans SemiBold by
`scripts/gen_overview_font.py`, under the SIL Open Font License 1.1
(`cs_overview_font_LICENSE.txt`). Everything else uses the 5x8 font.

Checked by `tools/radio_test/cs_display_harness.c` against an emulated panel, on
a fast and a slow bus. Run on a Pico 2 with an SSD1306 (2027-01-01): the lowest
output buffer fill is the same as with the plain page, also while the volume
moves ten times a second. Turning the knob very fast shows slight tearing, as
the panel refreshes while rows arrive. Not yet run on an SH1106 or an RP2040.

## 6. Driver architecture

One byte-budget state machine on the existing 1 kHz tick, per the
established rule that nothing on the main loop may block:

- Content is two logical text lines (label and value, 21 chars max) plus the
  last-transmitted copy of each; a render pass diffs them and sets a
  per-physical-row dirty bit. There is no full-screen shadow buffer. The
  overview page is the exception on both counts (s5.5).
- All bus traffic goes through a 64-entry uint16 TX ring whose words are the
  DW `data_cmd` encoding verbatim (low 8 bits data, bit 9 STOP), plus
  `0x8000 | ms` delay sentinels. Per tick the producer (init script, then
  dirty rows) fills the ring while space allows and the pump drains it into
  the I2C TX FIFO while the FIFO has room; the hardware transmits in the
  background. A dirty row lands in a few tens of ticks, well under
  perception.
- HD44780 long commands (clear/home) are delay sentinels in the ring, never
  busy-waits; the four expander writes that clock one HD44780 byte ride a
  single I2C transaction.
- Init is a per-model scripted sequence (HD44780 4-bit bring-up, US2066
  3.3 V sequence, SSD1306/SH1106 page-addressing setup) run in bounded
  bursts. A TX abort (NAK, arbitration loss) increments the saturating NAK
  counter, flushes the ring, parks the component in the ERROR state and
  re-runs init after ~1 s, so an unplugged or wedged module keeps retrying
  hot-plug style without disturbing the rest of the tick.
- Render runs on `s_render_now` or every 32 ticks; the host-change compare
  poll every 128 ticks.
- Flash blackouts: the I2C master finishes its FIFO on its own while the
  loop is stalled; the state machine resumes where it left off. Font reads
  are XIP but only ever happen from the tick, which does not run during a
  blackout.

The event hook is a call at each op initiator recording the last-adjusted
`{noun, targets, index}`; the compare poll walks only active pages'
items with quantized comparison.

## 7. Electrical notes

PCF8574 backpacks are 5 V modules; neither MCU has 5 V-tolerant GPIOs.
Users need a proper level shifter (bus is open-drain, so a MOSFET shifter
board works) or a module verified at 3.3 V (contrast often suffers). The
character OLEDs and SSD1306/SH1106 boards are 3.3 V native and are the
recommended pairing. The driver enables the internal pull-ups, but they are
not sufficient for I2C at 400 kHz with module capacitance; external
2.2-4.7 k pull-ups to 3.3 V are assumed and documented, not enforced.

## 8. Persistence

`CsDisplayFlash` (version + reserved[3] + `CsDisplayCfg` 12 B +
16 pages of 4 B = 80 B at V19, 24 B pages and 400 B since V30) is one versioned blob. Since 1.1.7-beta4 it is a settings record.
Before that it was part of the directory,
appended after `cs_macros`; the V18 prefix stays byte-identical (frozen
`PresetDirectory_v18` snapshot plus `_Static_assert`s), so the V18->V19
migration is a prefix copy with the new blob zero-filled. A migrated device
shows nothing until configured: the display feature is idle and page seeding
(s1.3) happens only when a display binding is first applied, never at
migration. The check on load resets the whole blob on an
implausible version or dirty reserved bytes, clamps `mode` and `home_page`,
and clears any page carrying unknown flag bits, which is what firmware before
caps v31 does to an overview page; noun validity is
platform-dependent and checked at apply/render time. `CsDisplayCfg.scroll_step`
needs no version bump: older firmware only ever stored 0 there (its apply
rejected a non-zero byte), which is the default. Loading a stored step outside
0 or 10-250 sets it to 0. A stored page that fails validation at load (a
page saved before trigger-only nouns were refused, or a noun this build lacks)
is cleared alone; the rest of the config and the other pages stay. If it was
the home page, `home_page` moves to the first page left, or to 0 when none is
left (attach then seeds the default pages there, s1.3), so the display never
comes up blank. A targeted page with no channels is the exception: it stays,
because the V30 conversion keeps such pages for the user to fix. The stored copy keeps the old page until the next
display edit is saved. The display binding itself lives in the ordinary binding
table, and the display config and pages are a settings record of their own.

## 9. Budget

| Resource | Cost |
|---|---|
| RAM | ~1070 B BSS on both platforms: ~690 B in the display module (400 B live blob, 128 B TX ring, 2 x 22 B last-transmitted line buffers, 64 B poll cache, driver state) plus the engine-side PAGE_VALUE keys (16 binding + 16 IR) and the 2-entry multi-channel IR context pool |
| Flash | ~12 KB: per-model drivers and init scripts, the ~480 B font table, the noun label table, plus the `dir_cache` mirror of the 400 B blob |
| Flash | 400 B settings record |
| Overview page (caps v31) | 1,096 B RAM, of which 1,024 B framebuffer; about 5 KB of flash, 1.4 KB of it glyphs |
| Overview page, redraw | About 5,500 to 6,700 instructions in each of three ticks on RP2350 and 7,400 to 9,100 on RP2040, counted in an emulator. At 307.2 MHz that is an estimated 25 to 45 us a tick |
| Main loop | a few microseconds per tick while redrawing; zero when idle |

## 10. Validation summary

Display binding: model 1..8, address 0 or 0x08-0x77, SDA even / SCL odd on
the same free I2C instance, one display per device, all other binding fields
0. Config: mode 0-2, `home_page` < 16, `dwell` >= 10 when a cycle mode is
set, no unknown flag bits, `scroll_step` 0 or 10-250, `reserved` (byte 11)
0. Every failure is `CS_STATUS_INVALID_VALUE` and leaves the config unchanged.
Page: ACTIVE implies the noun exists on this platform (non-empty action
mask, or `CS_NDF_DISPLAY` in its `dflags` for the text nouns of s5.3) and
its mask is not TRIGGER alone (`CS_STATUS_INVALID_PAGE`, s1.3); DISPLAY_PAGE, DISPLAY_EDIT and PAGE_VALUE are rejected as page nouns
(`CS_STATUS_INVALID_PAGE`); a non-ACTIVE record must be all-zero;
targets/index rules identical to bindings, and flag bits 1, 6 and 7 are refused.
OVERVIEW needs a volume noun and METERS needs OVERVIEW (`CS_STATUS_INVALID_PAGE`). A label is
not checked beyond its NUL. PAGE_VALUE bindings: actions STEP/INC/DEC/TOGGLE only, untargeted
(targets/index 0), value/step/range 0; PAGE_VALUE IR commands additionally
require value/step 0; PAGE_VALUE is rejected in macro steps. DISPLAY_EDIT
and PAGE_VALUE both require a live display component to act (no-op without
one, valid to configure in advance, matching the IR-commands-before-receiver
rule).
