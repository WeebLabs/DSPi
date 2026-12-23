/*
 * control_surfaces.h; user-wired physical controls and indicators on spare GPIOs.
 *
 * A Control Surface binding attaches one physical component (push button,
 * toggle switch, potentiometer, rotary encoder, LED, PWM-dimmed LED) to one
 * firmware parameter (a "noun") through one operation (an "action").
 * Bindings are configured through the CS page (CS.BINDING, CS.SAVE), persisted
 * device-global in the preset directory (V9+), and processed by a 1 kHz
 * main-loop tick.
 *
 * Every control action is applied by dispatching the SAME paged vendor
 * command a host would send, through vc_set() with CTRL_SOURCE_GPIO.
 * That reuses all existing validation, deferred-apply safety, and host
 * notifications (tagged PARAM_SRC_GPIO); nothing in the apply path is
 * duplicated here.
 *
 * Validity is table-driven, not hand-enumerated: each component type
 * declares the actions it can drive (plus pin count and pin class) and each
 * noun declares the actions it accepts, its value unit, and whether it is
 * addressed by a channel/band target.  A binding is valid iff its action is
 * in both masks, its targets/index address existing channels/bands, and its
 * pins pass the shared conflict checks.  Hosts read the same tables via
 * CS.CAPS and CS.NOUN_DESC, so new types/nouns/actions appear in the UI without
 * host-side hardcoding.
 *
 * Format v2 (config version 2, caps version 2): bindings are 24 bytes and
 * gain explicit event / targets / index fields; 16 slots.  Buttons support
 * press / long-press / double-press events (several bindings may share one
 * GPIO with distinct events), hold-to-repeat, and momentary (hold-to-engage)
 * actions; encoders support acceleration; nouns carry a unit so frequency
 * and Q step logarithmically.
 *
 * Caps v3 adds the IR remote component: one CS_TYPE_IR binding holds the
 * receiver GPIO and up to CS_MAX_IR_COMMANDS learned remote buttons live in
 * a separate command table (CS.IR_CMD and CS.IR_LEARN_*), each dispatching through
 * the same noun/action machinery as a physical button.  Binding, IR command
 * and slot-name SETs are apply-live-only previews; CS.SAVE persists the
 * whole live config and CS.REVERT reloads the stored one.
 *
 * Caps v4 adds the stereo upmixer, psychoacoustic bass, output delay, and
 * preset-reload nouns, plus the CS_UNIT_MS unit (8.8 milliseconds) the
 * delay noun uses.  No structure sizes change; the bump only signals the
 * new unit value to hosts.
 *
 * Caps v5 widened the upmix centre-mode enum to 3 (the third being Off).
 * Nothing else changed; the bump exists for hosts that hard-code the mode
 * labels instead of reading enum_count from the noun descriptor.
 *
 * Caps v6 doubles CS_MAX_IR_COMMANDS to 16.  CsStatusPacket grows to 41 bytes
 * (16-bit ir_active_mask, 16-entry ir_cmd_status) and the persisted CsIrConfig
 * to format v2; hosts must read max_ir_commands rather than assume 8.
 *
 * Caps v7 adds the loudness reference-SPL and intensity nouns.  No structure
 * sizes change; hosts pick them up from noun_count as usual.
 *
 * Caps v8 adds indicator timing (CsBinding on_delay/off_delay, 0.1 s units,
 * carved from reserved2; LED types with IND_EQUALS/IND_ABOVE only) and the
 * INPUT_LEVEL_MAX noun (loudest channel of the active input).  Struct sizes
 * are unchanged; pre-v8 configs carry zeros there, meaning no delay.
 *
 * Caps v9 adds macros (8 step sequences fired through the CS_NOUN_MACRO noun),
 * CS.MACRO and CS.MACRO_*, directory V18.
 * See Documentation/Features/control_surfaces_macros_spec.md.
 *
 * Caps v10 adds the I2C display component (CS_TYPE_DISPLAY container,
 * CS.DISPLAY_*, directory V19) and nouns 53-56 (CPU_LOAD,
 * DISPLAY_PAGE, DISPLAY_EDIT, PAGE_VALUE).  The caps type table grows by
 * one row (the documented self-describing mechanism); every fixed-offset
 * structure is unchanged.
 * See Documentation/Features/control_surfaces_display_spec.md.
 *
 * Caps v11 adds per-line horizontal alignment for the display (two 2-bit
 * fields in CsDisplayCfg.flags) and pins the edit markers to the outer
 * columns of the value line.  No structure sizes change; the bump only
 * tells hosts the flag bits are honoured rather than rejected.
 *
 * Caps v12 adds CsBinding.base_bright, a per-LED_PWM brightness ceiling
 * carved from the spare reserved byte, so a level meter keeps its full
 * sweep while its top end moves.  CsBinding stays 24 bytes and pre-v12
 * configs carry 0 there, meaning full brightness.
 *
 * Caps v13 adds display level bars: CsDisplayPage.flags gains CS_DPAGE_BAR
 * for continuous nouns.  Character panels draw the bar in CGRAM cells (a
 * 2-row panel folds the value into the label row to free one); graphic
 * panels invert the pixels behind the value instead.  No structure sizes
 * change.  See Documentation/Features/control_surfaces_display_spec.md.
 *
 * Caps v14 adds the subharmonic synthesizer nouns (57-60) and caps v15 the
 * rest of its parameters (61-67: third band, selectivity mode/depth/hold, sub
 * ceiling, pair link, solo).  Caps v16 widens the band-level nouns to +12 dB.
 * Noun additions and range changes only; no structure sizes change.
 *
 * Caps v17 (never shipped) modelled auxiliary outputs as a separate table of
 * eight pinless values that an LED binding had to follow.  Caps v18 replaces
 * it: an auxiliary output is a component in a binding slot (CS_TYPE_AUX_OUT
 * on/off, CS_TYPE_AUX_PWM dimmable) that owns its GPIO, name, invert sense,
 * delays and boot values.  Nouns 68-69 keep their numbers but target the
 * slot; CS.AUX_STATE and CS.AUX_LEVEL carry the slot and an 8.8 level; NOTIFY_EVT_CS_AUX
 * grows to 9 bytes.  Directory V21 drops the V20 table.
 * See Documentation/Features/control_surfaces_aux_spec.md.
 *
 * Caps v19 appends the tube preamp nouns (70-73: TUBE, TUBE_DRIVE,
 * TUBE_TYPE, TUBE_MIX).  All four dispatch through FX.TUBE_*, whose payload
 * is a float32 for every parameter kind, the bool and the enum included.
 * No structure sizes change.
 * See Documentation/Features/tube_preamp_spec.md.
 *
 * Caps v20 appends the output limiter nouns (74-78: LIMITER, _THRESHOLD,
 * _RELEASE, _LINK, _GR), all targeting an output, and the CS_UNIT_MS_LOG
 * unit the release noun needs.  No structure sizes change.
 * See Documentation/Features/output_limiter_spec.md.
 *
 * Caps v22 appends OUTPUT_LATENCY (80), a deferred enum over the output
 * latency options via OUTPUT.LATENCY.  No structure sizes change.
 *
 * Caps v23 appends the Bluetooth transport triggers (81-86) via
 * RADIO.BT_REMOTE.  Radio builds only: elsewhere their action mask is empty.
 *
 * Caps v24 appends Bluetooth now playing (87-93): three CS_KIND_TEXT nouns
 * for display pages, a read-only bool, the track progress (percent) and two
 * two-line CS_KIND_TEXT pages (92, 93, added before v24 shipped, so no bump).
 * Radio builds only.  Also in v24: CsDisplayCfg byte 10 becomes scroll_step,
 * the text scroll time per column (0 = the old 350 ms), stored on every build,
 * and a noun whose action mask is TRIGGER alone is refused as a display page.
 *
 * Caps v25 appends the radio page (94-100): Wi-Fi status and IP text pages, a
 * signal meter and connected flag, and Wi-Fi, Bluetooth and AirPlay enables.
 * Radio builds only (AirPlay only where it is built).  No structure sizes change.
 *
 * Caps v26 appends the stream pages (101-106): Bluetooth and AirPlay stream
 * text pages, bitrates, the Bluetooth link signal and playout buffer, and the
 * CS_UNIT_KBPS unit.  Radio builds only.  No structure sizes change.
 *
 * Caps v27 stores the channels a record acts on in the record itself:
 * `targets` is a bit mask in the noun's own target space on bindings, IR
 * commands, macro steps and display pages, and pages gain a custom label.
 * CS.CAPS is 51 bytes, CS.EXT_STATUS 12, and the resized or reordered records
 * have their own command numbers.  Directory V30 converts stored settings.
 *
 * Caps v28 adds automations: a trigger block per macro that fires it on events
 * (CS.AUTO_*, directory V31), and nouns 107-110.  No structure sizes change.
 * See Documentation/Features/automations_spec.md.
 *
 * Caps v29 appends the tone nouns (111-114: TONE, _BASS, _TREBLE, _TILT).
 */

#ifndef CONTROL_SURFACES_H
#define CONTROL_SURFACES_H

#include <stdint.h>
#include <stdbool.h>

// ---------------------------------------------------------------------------
// Component types.  Values are wire/flash-persistent; never renumber.
// ---------------------------------------------------------------------------
typedef enum {
    CS_TYPE_NONE    = 0,   // slot disabled
    CS_TYPE_BUTTON  = 1,   // momentary push button (1 GPIO, edge/gesture)
    CS_TYPE_SWITCH  = 2,   // latching toggle switch (1 GPIO, level-follow)
    CS_TYPE_POT     = 3,   // potentiometer / fader (1 ADC-capable GPIO)
    CS_TYPE_ENCODER = 4,   // quadrature rotary encoder (2 GPIOs)
    CS_TYPE_LED     = 5,   // indicator LED (1 GPIO, output)
    CS_TYPE_LED_PWM = 6,   // PWM-dimmed LED (1 GPIO, hardware PWM slice)
    CS_TYPE_IR      = 7,   // IR remote receiver (1 GPIO); a container slot
                           // whose commands live in the IrCommand table
    CS_TYPE_DISPLAY = 8,   // I2C character/OLED display (2 GPIOs: SDA, SCL);
                           // a container slot, content configured via CS.DISPLAY_*
    CS_TYPE_AUX_OUT = 9,   // auxiliary on/off output (1 GPIO, output); owns the
                           // pin a control switches through CS_NOUN_AUX
    CS_TYPE_AUX_PWM = 10,  // auxiliary dimmable output (1 GPIO, PWM slice);
                           // CS_NOUN_AUX gates it, CS_NOUN_AUX_LEVEL dims it
    CS_TYPE_COUNT
} CsType;

// ---------------------------------------------------------------------------
// Nouns; the firmware parameters a surface can control or indicate.
// Values are wire/flash-persistent; never renumber, append only.
// ---------------------------------------------------------------------------
typedef enum {
    CS_NOUN_USER_VOLUME    = 0,  // continuous dB, shared with the host OS slider
    CS_NOUN_MASTER_VOLUME  = 1,  // continuous dB, device output ceiling
    CS_NOUN_USER_MUTE      = 2,  // bool
    CS_NOUN_LOUDNESS       = 3,  // bool (loudness compensation enable)
    CS_NOUN_CROSSFEED      = 4,  // bool (crossfeed enable)
    CS_NOUN_LEVELLER       = 5,  // bool (volume leveller enable)
    CS_NOUN_PRESET         = 6,  // enum 0..9 (active preset slot)
    CS_NOUN_INPUT_SOURCE   = 7,  // enum 0..2 (USB / SPDIF / I2S)
    CS_NOUN_CLIP           = 8,  // bool latch (any-channel clip); trigger clears
    // --- v2 additions ---
    CS_NOUN_EQ_BYPASS      = 9,  // bool (1 = master EQ bypassed)
    CS_NOUN_LG_SYNC        = 10, // bool (LG Sound Sync enable)
    CS_NOUN_CROSSFEED_PRESET = 11, // enum 0..3 (crossfeed voicing preset)
    CS_NOUN_CROSSFEED_ITD  = 12, // bool (crossfeed ITD enable)
    CS_NOUN_LEVELLER_AMOUNT = 13, // continuous percent 0..100
    CS_NOUN_LEVELLER_SPEED = 14, // enum 0..2 (slow / medium / fast)
    CS_NOUN_LEVELLER_LOOKAHEAD = 15, // bool
    CS_NOUN_PREAMP         = 16, // continuous dB; target = input channel
    CS_NOUN_OUTPUT_GAIN    = 17, // continuous dB; target = output channel
    CS_NOUN_OUTPUT_MUTE    = 18, // bool; target = output channel
    CS_NOUN_OUTPUT_ENABLE  = 19, // bool; target = output channel
    CS_NOUN_FILTER_FREQ    = 20, // continuous Hz; target = channel, index = band
    CS_NOUN_FILTER_GAIN    = 21, // continuous dB; target = channel, index = PEQ band
    CS_NOUN_FILTER_Q       = 22, // continuous Q; target = channel, index = PEQ band
    CS_NOUN_FILTER_TYPE    = 23, // enum (PEQ FilterType); target = channel, index = PEQ band
    CS_NOUN_FILTER_BYPASS  = 24, // bool; target = channel, index = band
    CS_NOUN_SIGGEN         = 25, // bool (test signal generator running)
    CS_NOUN_DAC_MUTE_TEST  = 26, // trigger (pulse the DAC hardware mute ~1 s)
    CS_NOUN_CLIP_CH        = 27, // bool, read-only; target = channel clip latch
    CS_NOUN_LEVEL          = 28, // continuous dB, read-only; target = channel peak meter
    CS_NOUN_SPDIF_LOCK     = 29, // bool, read-only (SPDIF RX locked)
    CS_NOUN_SAMPLE_RATE    = 30, // enum, read-only (0=44.1k 1=48k 2=96k)
    CS_NOUN_USB_STREAMING  = 31, // bool, read-only (USB input actively streaming)
    CS_NOUN_ADAT_ACTIVE    = 32, // bool, read-only (ADAT out streaming, rate ok; RP2350)
    CS_NOUN_LG_PRESENT     = 33, // bool, read-only (LG Sound Sync source detected)
    CS_NOUN_LG_MUTED       = 34, // bool, read-only (LG source present and muted)
    // --- caps v4 additions ---
    CS_NOUN_UPMIX          = 35, // bool (stereo upmixer enable; RP2350)
    CS_NOUN_UPMIX_CENTER_MODE   = 36, // enum 0..2 (Passive / Adaptive / Off; RP2350)
    CS_NOUN_UPMIX_SURROUND_MODE = 37, // enum 0..2 (Off / Passive / Logic; RP2350)
    CS_NOUN_UPMIX_STRENGTH = 38, // continuous percent 0..100 (RP2350)
    CS_NOUN_UPMIX_WIDTH    = 39, // continuous percent 0..100 (centre width; RP2350)
    CS_NOUN_UPMIX_PRESENCE = 40, // continuous dB -12..+12 (centre presence bell; RP2350)
    CS_NOUN_PSYBASS        = 41, // bool (psychoacoustic bass enable)
    CS_NOUN_PSYBASS_CUTOFF = 42, // continuous Hz 30..300
    CS_NOUN_PSYBASS_HARMONICS = 43, // continuous dB -24..+12 (harmonics mix level)
    CS_NOUN_PSYBASS_DRIVE  = 44, // continuous dB 0..18
    CS_NOUN_PSYBASS_CHARACTER = 45, // continuous percent 0..100 (even<->odd blend)
    CS_NOUN_PSYBASS_ORIGINAL = 46, // continuous dB -60..0 (original low-band level)
    CS_NOUN_OUTPUT_DELAY   = 47, // continuous ms; target = output channel
    CS_NOUN_PRESET_RELOAD  = 48, // trigger (reload the active preset from flash,
                                 // discarding unsaved live edits)
    // --- caps v7 additions ---
    CS_NOUN_LOUDNESS_SPL   = 49, // continuous dB SPL 40..100 (reference listening level)
    CS_NOUN_LOUDNESS_INTENSITY = 50, // continuous percent 0..127 (compensation depth)
    // --- caps v8 additions ---
    CS_NOUN_INPUT_LEVEL_MAX = 51, // continuous dB, read-only; loudest channel of
                                  // the active input (signal-presence sensing)
    // --- caps v9 additions ---
    CS_NOUN_MACRO          = 52, // enum 0..CS_MAX_MACROS-1; SET fires macro
                                 // `value`, IND_EQUALS lights while it runs;
                                 // live read = running index, 255 idle
    // --- caps v10 additions ---
    CS_NOUN_CPU_LOAD       = 53, // continuous percent 0..100, read-only (core 0)
    CS_NOUN_DISPLAY_PAGE   = 54, // enum 0..15: shown display page; steps skip
                                 // empty page slots (like PRESET skips empties)
    CS_NOUN_DISPLAY_EDIT   = 55, // bool: edit mode armed (auto-clears after
                                 // the configured edit_timeout)
    CS_NOUN_PAGE_VALUE     = 56, // virtual: STEP/INC/DEC/TOGGLE the shown
                                 // page's item, resolved at event time
    // --- caps v14 additions ---
    CS_NOUN_SUBHARM        = 57, // bool (subharmonic synthesizer enable)
    CS_NOUN_SUBHARM_LOW    = 58, // continuous dB -30..+12 (24-36 Hz band level)
    CS_NOUN_SUBHARM_HIGH   = 59, // continuous dB -30..+12 (36-56 Hz band level)
    CS_NOUN_SUBHARM_BOOST  = 60, // continuous dB 0..+6 (LF boost bell)
    // --- caps v15 additions ---
    CS_NOUN_SUBHARM_TOP    = 61, // continuous dB -30..+12 (56-80 Hz band level)
    CS_NOUN_SUBHARM_SELECT = 62, // enum 0..2 (all / percussive / sustained)
    CS_NOUN_SUBHARM_DEPTH  = 63, // continuous percent 0..100 (selectivity depth)
    CS_NOUN_SUBHARM_HOLD   = 64, // continuous ms 50..400 (selectivity hold)
    CS_NOUN_SUBHARM_CEILING = 65, // continuous dB -40..0 (sub ceiling; 0 = off)
    CS_NOUN_SUBHARM_LINK   = 66, // bool (synthesize each pair from its mono sum)
    CS_NOUN_SUBHARM_SOLO   = 67, // bool (monitor the synthesized sub only)
    // --- caps v17/v18 additions ---
    CS_NOUN_AUX            = 68, // bool; target = binding slot holding an aux output
    CS_NOUN_AUX_LEVEL      = 69, // continuous percent 0..100; target = slot holding
                                 // a CS_TYPE_AUX_PWM output
    // --- caps v19 additions ---
    CS_NOUN_TUBE           = 70, // bool (tube preamp enable)
    CS_NOUN_TUBE_DRIVE     = 71, // continuous dB -30..24
    CS_NOUN_TUBE_TYPE      = 72, // enum 0..TUBE_TYPE_MAX (0 = Custom)
    CS_NOUN_TUBE_MIX       = 73, // continuous percent 0..100 (dry/wet)
    // --- caps v20 additions (target = output channel) ---
    CS_NOUN_LIMITER        = 74, // bool (output limiter enable)
    CS_NOUN_LIMITER_THRESHOLD = 75, // continuous dB -30..0
    CS_NOUN_LIMITER_RELEASE = 76, // continuous ms 10..1000 (CS_UNIT_MS_LOG)
    CS_NOUN_LIMITER_LINK   = 77, // enum 0..LIMITER_LINK_GROUP_MAX (0 = unlinked)
    CS_NOUN_LIMITER_GR     = 78, // continuous dB 0..30, read-only (gain reduction)
    // --- caps v21 additions ---
    CS_NOUN_PRESET_SAVE    = 79, // trigger (save live state to the active preset)
    // --- caps v22 additions ---
    CS_NOUN_OUTPUT_LATENCY = 80, // enum 0..6 = OutputLatencyId - 1 (requested option)
    // --- caps v23 additions (triggers; noun - 80 = RADIO.BT_REMOTE action) ---
    CS_NOUN_BT_PLAY        = 81,
    CS_NOUN_BT_PAUSE       = 82,
    CS_NOUN_BT_STOP        = 83,
    CS_NOUN_BT_NEXT        = 84,
    CS_NOUN_BT_PREV        = 85,
    CS_NOUN_BT_PLAY_PAUSE  = 86,
    // --- caps v24 additions (read-only; noun - 87 = text field of bt_audio_np_text) ---
    CS_NOUN_BT_TITLE       = 87, // text
    CS_NOUN_BT_ARTIST      = 88, // text
    CS_NOUN_BT_ALBUM       = 89, // text
    CS_NOUN_BT_PLAYING     = 90, // bool: the phone is playing
    CS_NOUN_BT_PROGRESS    = 91, // continuous percent 0..100: elapsed over track length (read-only)
    CS_NOUN_BT_NOW_PLAYING = 92, // text: "Title - Artist" over the track times; its bar is BT_PROGRESS
    CS_NOUN_BT_TRACK       = 93, // text: the title over "Artist - Album"
    // --- caps v25 additions (radio builds) ---
    CS_NOUN_WIFI_STATUS    = 94, // text: the network name over its state ("-58 dBm ch 6", "Joining", "Off")
    CS_NOUN_WIFI_IP        = 95, // text: the DHCP address
    CS_NOUN_WIFI_RSSI      = 96, // continuous dB(m) -100..-20, read-only; -100 while not joined
    CS_NOUN_WIFI_CONNECTED = 97, // bool, read-only: joined with an address
    CS_NOUN_WIFI_ENABLE    = 98, // bool: RADIO.WIFI_ENABLE (stored)
    CS_NOUN_BT_ENABLE      = 99, // bool: the BT_CFG_ON bit of RADIO.WL_SOURCES row 0 (stored)
    CS_NOUN_AIRPLAY_ENABLE = 100, // bool: the enable bit of RADIO.WL_SOURCES row 1 (stored; AirPlay images only)
    // --- caps v26 additions (radio builds) ---
    CS_NOUN_BT_STREAM      = 101, // text: "Off", "Idle", "Connected" or "SBC 328k 44.1k"
    CS_NOUN_BT_BITRATE     = 102, // continuous kbps 0..1000, read-only; 0 while not streaming
    CS_NOUN_BT_SIGNAL      = 103, // continuous dB(m) -100..-20, read-only; -100 with no reading
    CS_NOUN_BT_BUFFER      = 104, // continuous ms 1..500 (log), read-only: the playout fill; 0 while not playing
    CS_NOUN_AIRPLAY_STREAM = 105, // text: "Off", "Idle", "Connected" or "ALAC 912k 44.1k" (AirPlay images only)
    CS_NOUN_AIRPLAY_BITRATE = 106, // continuous kbps 0..2000, read-only (AirPlay images only)
    CS_NOUN_SPDIF_FORMAT   = 107, // enum, read-only: IEC61937_FORMAT_* of the active S/PDIF input
    CS_NOUN_BT_CONNECTED   = 108, // bool, read-only: a phone is connected
    CS_NOUN_PRESET_PREVIOUS = 109, // trigger (load the last preset that differs from the active one)
    CS_NOUN_AUTOMATION_ARM = 110, // bool: 0 stops every automation; stored by CS.SAVE
    CS_NOUN_TONE           = 111, // bool (tone controls enable)
    CS_NOUN_TONE_BASS      = 112, // continuous dB, -12..+12
    CS_NOUN_TONE_TREBLE    = 113, // continuous dB, -12..+12
    CS_NOUN_TONE_TILT      = 114, // continuous dB, -12..+12
    CS_NOUN_COUNT
} CsNoun;

// Nouns whose command is a USB-only SET (RADIO.WL_SOURCES). The front panel may
// send it, so only USB may bind one or fire a macro holding one; see current_architecture.md, "Radio page nouns".
static inline bool cs_noun_usb_only(uint8_t noun) {
    return noun == CS_NOUN_BT_ENABLE || noun == CS_NOUN_AIRPLAY_ENABLE;
}

// Value kinds (CsNounDesc.kind)
#define CS_KIND_CONTINUOUS  0
#define CS_KIND_BOOL        1
#define CS_KIND_ENUM        2
#define CS_KIND_TEXT        3   // free text with no value: display pages only (caps v24+)

// Value units (CsNounDesc.unit).  Encoding of value/range fields and the
// stepping law follow the unit; see the spec, section 2.1.
#define CS_UNIT_NONE     0   // bool/enum: plain integers
#define CS_UNIT_DB       1   // 8.8 signed fixed point dB; linear stepping
#define CS_UNIT_HZ       2   // plain integer Hz; log stepping (step = 8.8 octaves)
#define CS_UNIT_Q        3   // 8.8 fixed point Q; log stepping (step = 8.8 octaves)
#define CS_UNIT_PERCENT  4   // 8.8 fixed point percent; linear stepping
#define CS_UNIT_MS       5   // 8.8 fixed point milliseconds; linear stepping,
                             // default step 0.1 ms (caps v4+)
#define CS_UNIT_MS_LOG   6   // plain integer ms; log stepping (step = 8.8
                             // octaves); spans past 8.8's 127 ms (caps v20+)
#define CS_UNIT_KBPS     7   // plain integer kbit/s; linear stepping (caps v26+)

// Target kinds (CsNounDesc.target_kind); what a CsBinding.targets bit addresses.
#define CS_TARGET_NONE      0   // target/index ignored
#define CS_TARGET_INPUT_CH  1   // target = input channel (0..target_count-1)
#define CS_TARGET_OUTPUT_CH 2   // target = output channel (0..target_count-1)
#define CS_TARGET_DSP_CH    3   // target = DSP channel (inputs then outputs)
#define CS_TARGET_DSP_BAND  4   // target = DSP channel, index = filter band
#define CS_TARGET_AUX       5   // target = binding slot (0..CS_MAX_BINDINGS-1) whose
                                // type is CS_TYPE_AUX_*; index must be 0

// Noun descriptor flags (CsNounDesc.dflags)
#define CS_NDF_DEFERRED  0x01   // apply is deferred; engine steps from a target shadow
#define CS_NDF_DISPLAY   0x02   // available to display pages although no action applies (caps v24+)

// ---------------------------------------------------------------------------
// Actions (the "Parameter" of a binding).  Wire/flash-persistent values.
// Control actions (input components) and indicate actions (output
// components) share one namespace; the type/noun masks keep them apart.
// ---------------------------------------------------------------------------
typedef enum {
    CS_ACT_ADJUST     = 0,  // pot: absolute position maps onto a value range
    CS_ACT_STEP       = 1,  // encoder: +/- `step` per detent (enum: next/prev)
    CS_ACT_INC        = 2,  // button: + `step` per press (enum: next; +WRAP = cycle)
    CS_ACT_DEC        = 3,  // button: - `step` per press (enum: previous)
    CS_ACT_TOGGLE     = 4,  // button: invert a bool per press
    CS_ACT_SET        = 5,  // button: set the noun to `value` per press
    CS_ACT_FOLLOW     = 6,  // switch: bool tracks the switch position
    CS_ACT_TRIGGER    = 7,  // button: fire the noun's command (e.g. clip clear)
    CS_ACT_IND_EQUALS = 8,  // LED: lit while noun value == `value`
    CS_ACT_MOMENTARY  = 9,  // button: hold = set to `value`, release = restore
    CS_ACT_IND_ABOVE  = 10, // LED: lit while noun value >= `value`
    CS_ACT_IND_LEVEL  = 11, // PWM LED: brightness follows the noun value
    CS_ACT_COUNT
} CsAction;

#define CS_ACT_BIT(a)  (1u << (a))

// Button events (CsBinding.event; CS_TYPE_BUTTON only, 0 for other types).
// Bindings of button type may share one GPIO when their events differ.
typedef enum {
    CS_EVT_PRESS  = 0,   // short press (default)
    CS_EVT_LONG   = 1,   // held >= 500 ms
    CS_EVT_DOUBLE = 2,   // two presses within 350 ms
    CS_EVT_COUNT
} CsEvent;

// Binding flags
#define CS_FLAG_INVERT   0x01  // input: active-high w/ pull-down (default is
                               // active-low w/ pull-up); LED: drive low = lit
#define CS_FLAG_REVERSE  0x02  // pot/encoder: invert direction
#define CS_FLAG_WRAP     0x04  // enum STEP/INC/DEC wraps around the ends
#define CS_FLAG_ACCEL    0x08  // encoder: fast rotation multiplies the step
#define CS_FLAG_REPEAT   0x10  // button INC/DEC: auto-repeat while held
// Multi-channel modifiers, valid only with two or more bits in `targets`.
// MATCH_ABS: ADJUST drives every channel to one value instead of keeping their
// offsets.  REQUIRE_ALL: an indicator needs every channel, not any one.
#define CS_FLAG_MATCH_ABS   0x40
#define CS_FLAG_REQUIRE_ALL 0x80
#define CS_FLAG_MASK        0xDF    // every assigned bit; the rest are refused

// Pin classes (CsTypeDesc.pin_class)
#define CS_PINCLASS_ANY  0
#define CS_PINCLASS_ADC  1     // GPIO 26..28 (ADC0..2 on both platforms)

#define CS_MAX_BINDINGS  16
#define CS_GPIO_UNUSED   0xFF

// Macros (caps v9).  Sizes are frozen into the flash blob below; growing them
// later is a config-format bump.
#define CS_MAX_MACROS       8
#define CS_MAX_MACRO_STEPS  8

// I2C display (caps v10, line alignment v11); see
// control_surfaces_display_spec.md.
#define CS_MAX_DISPLAY_PAGES  16

// Display models (CsBinding.index on a CS_TYPE_DISPLAY slot).  Wire/flash
// persistent; never renumber.  Bus speed and geometry are fixed per model.
#define CS_DISP_MODEL_NONE           0
#define CS_DISP_MODEL_LCD1602        1   // HD44780 16x2 via PCF8574, 100 kHz
#define CS_DISP_MODEL_LCD2004        2   // HD44780 20x4 via PCF8574, 100 kHz
#define CS_DISP_MODEL_CHAR_OLED_16X2 3   // US2066/RW1063, 400 kHz
#define CS_DISP_MODEL_CHAR_OLED_20X2 4
#define CS_DISP_MODEL_CHAR_OLED_20X4 5
#define CS_DISP_MODEL_SSD1306_128X64 6   // graphic OLED, flash 5x8 font
#define CS_DISP_MODEL_SSD1306_128X32 7
#define CS_DISP_MODEL_SH1106_128X64  8
#define CS_DISP_MODEL_COUNT          9

// Display home-content modes (CsDisplayCfg.mode)
#define CS_DMODE_FIXED          0   // show cfg.home_page
#define CS_DMODE_CYCLE_SELECTED 1   // rotate the active pages at cfg.dwell
#define CS_DMODE_CYCLE_ALL      2   // rotate every displayable noun at cfg.dwell

// CsDisplayCfg.flags
#define CS_DCFG_OVERLAY_ANY  0x01   // overlay also pops unconfigured dispatches
#define CS_DCFG_EDIT_GATED   0x02   // PAGE_VALUE adjusts only while edit armed
                                    // (steps navigate pages while unarmed)
#define CS_DCFG_LABEL_ALIGN  0x0C   // CS_DALIGN_* for the label line
#define CS_DCFG_VALUE_ALIGN  0x30   // CS_DALIGN_* for the value line
#define CS_DCFG_LABEL_ALIGN_SHIFT  2
#define CS_DCFG_VALUE_ALIGN_SHIFT  4

// CsDisplayCfg.scroll_step range, 10 ms units (caps v24); 0 keeps the 350 ms default.
#define CS_DCFG_SCROLL_MIN   10     // 100 ms
#define CS_DCFG_SCROLL_MAX   250    // 2.5 s

// Horizontal alignment, both CS_DCFG_*_ALIGN fields.  Encoding 3 is
// reserved; the renderer treats it as LEFT.
#define CS_DALIGN_LEFT    0
#define CS_DALIGN_CENTRE  1
#define CS_DALIGN_RIGHT   2

// CsDisplayPage.flags
#define CS_DPAGE_ACTIVE  0x01       // slot in use (all-zero record = empty)
#define CS_DPAGE_LARGE   0x04       // big font on graphic OLEDs (2x scaled)
#define CS_DPAGE_BAR     0x08       // level bar for the value (continuous nouns
                                    // only); character rows draw it in CGRAM
                                    // cells, graphic panels invert behind text

// IR remote control.  One CS_TYPE_IR binding (the receiver) may be live at a
// time; its remote-button commands live in a separate table of sub-slots so
// the whole handset costs one binding slot and one GPIO.
#define CS_MAX_IR_COMMANDS  16

// IR code protocols (IrCommand.protocol).  Wire/flash-persistent values.
// NONE marks an empty sub-slot.  NEC and RC5/RC6 are decoded properly (NEC
// repeat frames drive hold-to-repeat; the RC5/RC6 toggle bit is masked out of
// the code so a learned button matches every press, and its value separates a
// hold from a re-press); everything else falls back to a timing-signature
// hash, matched by exact re-transmission.
#define CS_IR_PROTO_NONE   0
#define CS_IR_PROTO_NEC    1
#define CS_IR_PROTO_RC5    2
#define CS_IR_PROTO_RC6    3
#define CS_IR_PROTO_HASH   4
#define CS_IR_PROTO_COUNT  5

// Learn state (CsStatusPacket.ir_learn_state / CS.IR_LEARN_STATUS)
#define CS_IR_LEARN_IDLE     0
#define CS_IR_LEARN_ARMED    1   // listening; next decoded press is captured
#define CS_IR_LEARN_DONE     2   // result available (protocol + code)
#define CS_IR_LEARN_TIMEOUT  3   // nothing received within the learn window

// Per-slot user label ("Sub Level", "Mute All", ...), NUL-terminated, set by
// the host app and persisted device-global in the preset directory (V10+)
// so external MCUs and apps on other hosts can read what each control is
// for.  Same 32-byte convention as preset and channel names.  Names are
// slot metadata, independent of the binding: they survive binding changes
// and slot clears, and may be set before a binding exists.  Like bindings
// and IR commands, a name SET is an apply-live-only preview; CS.SAVE
// persists and CS.REVERT restores the stored names.
#define CS_NAME_LEN      32

// Display page label field: 18 characters and a NUL.
#define CS_PAGE_LABEL_LEN 19

// ---------------------------------------------------------------------------
// Wire / flash structures
// ---------------------------------------------------------------------------

// Auxiliary outputs (caps v18).  A CS_TYPE_AUX_OUT / CS_TYPE_AUX_PWM binding
// is a container like the IR slot: gpio[0] is the pin, INVERT the sense,
// on/off_delay the TON/TOF filter on the on/off flag, base_bright the PWM
// ceiling, value the boot level (8.8 percent, AUX_PWM only) and `extras`
// the flags below.  noun / action / event / targets / index / step / range
// must be 0.  The live on/off flag and level are runtime values in RAM.
#define CS_AUX_X_BOOT_ON    0x01  // boot with the output on (else off)
#define CS_AUX_X_BOOT_SAVED 0x02  // CS.SAVE folds the live on/off flag and
                                  // level into BOOT_ON / value before writing
#define CS_AUX_X_LINEAR     0x04  // AUX_PWM: linear duty instead of the squared
                                  // perceptual curve (fans, heaters)
#define CS_AUX_X_MASK       0x07

// One binding; 24 bytes, identical on the wire (CS.BINDING
// payload) and in flash.  value/step/range encoding follows the noun's unit
// (CS_UNIT_*); bool/enum values are plain integers.
// A CS_TYPE_IR binding is a container: gpio[0] is the receiver pin, INVERT
// selects an idle-low receiver (default is idle-high, e.g. TSOP38xx), and
// every other field must be 0.  Its commands live in the IrCommand table.
// A CS_TYPE_AUX_* binding is a container too; see the CS_AUX_X_* block.
typedef struct __attribute__((packed)) {
    uint8_t type;          // CsType
    uint8_t noun;          // CsNoun
    uint8_t action;        // CsAction
    uint8_t flags;         // CS_FLAG_*
    uint8_t gpio[2];       // gpio[1] = CS_GPIO_UNUSED unless type needs two
    uint16_t targets;      // channel mask in the noun's target space (0 if untargeted)
    uint8_t event;         // CsEvent (buttons; 0 otherwise)
    uint8_t index;         // filter band for CS_TARGET_DSP_BAND nouns (else 0)
    // Per-LED brightness ceiling (caps v12): scales the final PWM duty, so a
    // meter keeps its full sweep and only its top end moves.  Percent 1-100,
    // 0 = unset = full; LED_PWM only, every other type writes 0.
    uint8_t base_bright;
    uint8_t extras;        // type-extras flags: CS_AUX_X_* on aux slots; every
                           // other type writes 0 (room for a future LED byte)
    int16_t value;         // SET/MOMENTARY target, IND_EQUALS/IND_ABOVE comparand,
                           // AUX_PWM boot level (8.8 percent)
    int16_t step;          // STEP/INC/DEC size; 0 = per-unit default
    int16_t range_min;     // pot/IND_LEVEL span; both 0 = the noun's full range
    int16_t range_max;
    // Indicator condition timing (caps v8): the raw IND_EQUALS/IND_ABOVE
    // condition must hold continuously this long before the LED follows it
    // (PLC TON/TOF).  0.1 s units, 0 = immediate; LED types only.
    uint16_t on_delay;
    uint16_t off_delay;
} CsBinding;

// One IR remote command; 16 bytes, identical on the wire (CS.IR_CMD
// payload) and in flash.  Semantically a button-shaped binding: the same noun /
// action / targets / value / step rules apply (actions INC/DEC/TOGGLE/SET/
// TRIGGER/MOMENTARY; flags WRAP and REPEAT), fired by the learned code instead
// of a GPIO edge.  protocol == CS_IR_PROTO_NONE marks the sub-slot empty (all
// other fields must then be 0).
typedef struct __attribute__((packed)) {
    uint8_t  noun;         // CsNoun
    uint8_t  action;       // CsAction (button subset)
    uint8_t  flags;        // CS_FLAG_WRAP | CS_FLAG_REPEAT
    uint8_t  index;        // filter band for CS_TARGET_DSP_BAND nouns (else 0)
    uint16_t targets;      // as CsBinding.targets
    int16_t  value;        // SET/MOMENTARY target
    int16_t  step;         // INC/DEC size; 0 = per-unit default
    uint8_t  protocol;     // CS_IR_PROTO_*
    uint8_t  reserved;     // write 0
    uint32_t code;         // learned code (encoding per protocol; see spec)
} IrCommand;

// Directory-persisted blob (device-global, V9+).  All-zero = every slot
// CS_TYPE_NONE = feature idle; a fresh directory needs no special seeding.
#define CS_CONFIG_VERSION  3
typedef struct __attribute__((packed)) {
    uint8_t   version;     // CS_CONFIG_VERSION
    uint8_t   reserved[3];
    CsBinding bindings[CS_MAX_BINDINGS];
} CsFlashConfig;           // 388 bytes

// IR command table, directory-persisted (device-global, V11+) beside
// cs_config.  All-zero = every sub-slot empty; a fresh directory needs no
// seeding (protocol 0 = CS_IR_PROTO_NONE).  Older formats live in flash_storage.c.
#define CS_IR_CONFIG_VERSION  3
typedef struct __attribute__((packed)) {
    uint8_t   version;     // CS_IR_CONFIG_VERSION
    uint8_t   reserved[3];
    IrCommand cmds[CS_MAX_IR_COMMANDS];
} CsIrConfig;              // 260 bytes

// One macro step; 12 bytes, identical on the wire (CS.MACRO_STEP
// payload) and in flash.  A stripped button-shaped binding: actions SET /
// TOGGLE / INC / DEC / TRIGGER, flag WRAP, fired by the sequencer
// after pre_delay (10 ms units).  All-zero = empty step (skipped).
typedef struct __attribute__((packed)) {
    uint8_t  noun;         // CsNoun (not CS_NOUN_MACRO; no nesting)
    uint8_t  action;       // CsAction (step subset)
    uint8_t  flags;        // CS_FLAG_WRAP
    uint8_t  index;        // filter band for CS_TARGET_DSP_BAND nouns (else 0)
    uint16_t targets;      // as CsBinding.targets
    int16_t  value;        // as CsBinding.value
    int16_t  step;         // INC/DEC size; 0 = per-unit default
    uint16_t pre_delay;    // delay before this step runs, 10 ms units
} CsMacroStep;             // 12 bytes

typedef struct __attribute__((packed)) {
    char        name[CS_NAME_LEN];
    uint8_t     step_count;    // steps executed = steps[0..step_count-1]; 0 = empty
    uint8_t     reserved[3];   // write 0
    CsMacroStep steps[CS_MAX_MACRO_STEPS];
} CsMacro;                 // 132 bytes

// Macro table, directory-persisted (device-global, V18+).  All-zero = no
// macros.
#define CS_MACRO_CONFIG_VERSION  2
typedef struct __attribute__((packed)) {
    uint8_t  version;      // CS_MACRO_CONFIG_VERSION
    uint8_t  reserved[3];
    CsMacro  macros[CS_MAX_MACROS];
} CsMacroConfig;           // 1060 bytes

// CS.MACRO_HEADER payload: name + step count only.  Steps are SET one at a
// time (the whole 132-byte CsMacro exceeds the 64-byte vendor SET buffer);
// hosts should write steps first and the header last so a concurrent fire
// never sees step_count exceed the written steps.
typedef struct __attribute__((packed)) {
    char     name[CS_NAME_LEN];
    uint8_t  step_count;
    uint8_t  reserved[3];  // write 0
} CsMacroHeaderWire;       // 36 bytes

// Automations: trigger block n fires macro n.  Wire and flash layouts; rules in
// Documentation/Features/automations_spec.md.
#define CS_AUTO_MAX_EVENTS      3
#define CS_AUTO_MAX_CONDITIONS  3

#define CS_AUTO_OP_NONE  0      // empty term
#define CS_AUTO_OP_EQ    1      // bool and enum nouns
#define CS_AUTO_OP_NE    2
#define CS_AUTO_OP_GE    3      // continuous nouns
#define CS_AUTO_OP_LT    4

typedef struct __attribute__((packed)) {
    uint8_t  noun;
    uint8_t  op;           // CS_AUTO_OP_*
    uint8_t  flags;        // CS_FLAG_REQUIRE_ALL or 0
    uint8_t  index;        // filter band for CS_TARGET_DSP_BAND nouns (else 0)
    uint16_t targets;      // as CsBinding.targets
    int16_t  value;        // as CsBinding.value
} CsAutoTerm;              // 8 bytes

#define CS_AUTO_FLAG_ENABLED       0x01  // events are watched
#define CS_AUTO_FLAG_GATE_MANUAL   0x02  // manual fires obey the conditions
#define CS_AUTO_FLAG_FIRE_AT_BOOT  0x04  // events already true at power-on count
#define CS_AUTO_FLAG_ALL_EVENTS    0x08  // fire once every event is true, not on any one
#define CS_AUTO_FLAGS_ALL          0x0F

typedef struct __attribute__((packed)) {
    uint8_t    flags;      // CS_AUTO_FLAG_*
    uint8_t    reserved;   // write 0
    uint16_t   hold_off;   // 10 ms units an event must stay true before it counts
    uint16_t   release;    // 10 ms units it must stay false to rearm; 0 = CS_AUTO_RELEASE_DEFAULT
    CsAutoTerm events[CS_AUTO_MAX_EVENTS];
    CsAutoTerm conditions[CS_AUTO_MAX_CONDITIONS];
} CsAutoTrigger;           // 54 bytes

#define CS_AUTO_RELEASE_DEFAULT  200    // 2 s

#define CS_AUTO_CONFIG_VERSION   1
#define CS_AUTO_CFG_DISARMED     0x01   // inverted so an all-zero block is armed and empty
typedef struct __attribute__((packed)) {
    uint8_t       version;  // CS_AUTO_CONFIG_VERSION
    uint8_t       flags;    // CS_AUTO_CFG_*
    uint8_t       reserved[2];
    CsAutoTrigger triggers[CS_MAX_MACROS];
} CsAutoConfig;            // 436 bytes

#define CS_AUTO_STATE_ARMED        0x01
#define CS_AUTO_STATE_BOOT_WINDOW  0x02
// CS.AUTO_STATUS reply.
typedef struct __attribute__((packed)) {
    uint8_t max_events;
    uint8_t max_conditions;
    uint8_t state;          // CS_AUTO_STATE_*
    uint8_t running;        // automation whose automatic run is active; 0xFF = none
    uint8_t pending_mask;   // waiting for the sequencer
    uint8_t tripped_mask;   // stopped by the breaker
    uint8_t last_fired;     // last automatic run started; 0xFF = none since boot
    uint8_t last_event;     // event term that caused it
    uint8_t status[CS_MAX_MACROS];      // stored-record validity
    uint8_t fire_count[CS_MAX_MACROS];  // automatic runs since boot, saturating
} CsAutoStatusPacket;      // 24 bytes

// Display configuration; 12 bytes, identical on the wire
// (CS.DISPLAY_CONFIG payload) and inside CsDisplayFlash.
typedef struct __attribute__((packed)) {
    uint8_t  mode;          // CS_DMODE_*
    uint8_t  home_page;     // page slot shown in FIXED mode
    uint16_t dwell;         // cycle period, 0.1 s units (min 10 in cycle modes)
    uint16_t overlay_hold;  // event pop-up hold, 0.1 s units; 0 = overlay off
    uint8_t  brightness;    // 0-255; OLED contrast / backlight where supported
    uint8_t  flags;         // CS_DCFG_*
    uint16_t edit_timeout;  // edit-mode auto-disarm, 0.1 s units; 0 = manual only
    uint8_t  scroll_step;   // text scroll, 10 ms a column: 0 = 350 ms, else CS_DCFG_SCROLL_MIN..MAX
    uint8_t  reserved;      // write 0
} CsDisplayCfg;             // 12 bytes

// One display page; 24 bytes, wire (CS.DISPLAY_PAGE) and flash.
// All-zero = empty slot.  Rendering is generic from the noun's kind/unit.
typedef struct __attribute__((packed)) {
    uint8_t  noun;          // CsNoun to show
    uint8_t  index;         // filter band for CS_TARGET_DSP_BAND nouns (else 0)
    uint16_t targets;       // as CsBinding.targets; the lowest channel is shown
    uint8_t  flags;         // CS_DPAGE_*
    char     label[CS_PAGE_LABEL_LEN];   // replaces the title; all zero = automatic
} CsDisplayPage;            // 24 bytes

// Display blob, directory-persisted (device-global, V19+).  All-zero =
// feature idle; pages seed on first display apply, not at migration.
#define CS_DISPLAY_CONFIG_VERSION  2
typedef struct __attribute__((packed)) {
    uint8_t       version;  // CS_DISPLAY_CONFIG_VERSION
    uint8_t       reserved[3];
    CsDisplayCfg  cfg;
    CsDisplayPage pages[CS_MAX_DISPLAY_PAGES];
} CsDisplayFlash;           // 400 bytes

// CS.DISPLAY_STATUS reply.
typedef struct __attribute__((packed)) {
    uint8_t  init_state;    // 0 down, 1 initializing, 2 live, 3 error/backoff
    uint8_t  current_page;  // shown page slot (0xFF = none/synthesized overlay)
    uint8_t  flags;         // bit0 overlay showing, bit1 edit armed
    uint8_t  model;         // live CS_DISP_MODEL_*
    uint16_t nak_count;     // cumulative I2C aborts (saturating)
    uint8_t  reserved[2];
} CsDisplayStatus;          // 8 bytes

// CS.EXT_STATUS reply.  Macro validity mirrors slot_status semantics;
// macro_running is 0xFF when the sequencer is idle.
typedef struct __attribute__((packed)) {
    uint8_t max_macros;        // CS_MAX_MACROS
    uint8_t max_macro_steps;   // CS_MAX_MACRO_STEPS
    uint8_t macro_running;     // running macro index; 0xFF = idle
    uint8_t macro_step;        // current step index while running (else 0)
    uint8_t macro_status[CS_MAX_MACROS];   // worst step validity
} CsExtStatusPacket;       // 12 bytes

// Capability descriptors.  CS.CAPS returns the header + type table;
// CS.NOUN_DESC returns one noun's descriptor.
typedef struct __attribute__((packed)) {
    uint16_t actions;      // CS_ACT_BIT mask this component can drive
    uint8_t  pin_count;    // GPIOs consumed (1 or 2)
    uint8_t  pin_class;    // CS_PINCLASS_*
} CsTypeDesc;

typedef struct __attribute__((packed)) {
    uint8_t  caps_version; // capability format version (22); see the file
                           // header for what each version added
    uint8_t  max_bindings; // CS_MAX_BINDINGS
    uint8_t  type_count;   // CS_TYPE_COUNT (table follows, index = CsType)
    uint8_t  noun_count;   // CS_NOUN_COUNT
    CsTypeDesc types[CS_TYPE_COUNT];
    // v3 additions (hosts locate these at offset 4 + 4*type_count).  The
    // CS_TYPE_IR type descriptor's action mask describes what its COMMANDS
    // may do; the container binding itself carries noun/action 0.
    uint8_t  max_ir_commands;  // CS_MAX_IR_COMMANDS
    uint8_t  max_macros;       // CS_MAX_MACROS
    uint8_t  max_macro_steps;  // CS_MAX_MACRO_STEPS
} CsCapsHeader;            // 4 + 4*CS_TYPE_COUNT + 3 = 51 bytes at v27

typedef struct __attribute__((packed)) {
    uint8_t  kind;         // CS_KIND_*
    uint8_t  enum_count;   // CS_KIND_ENUM only
    uint16_t actions;      // CS_ACT_BIT mask this noun accepts (0 = unavailable
                           // on this platform, e.g. ADAT_ACTIVE on RP2040,
                           // unless dflags has CS_NDF_DISPLAY)
    int16_t  min_q;        // CS_KIND_CONTINUOUS range, unit-encoded
    int16_t  max_q;
    uint8_t  unit;         // CS_UNIT_*
    uint8_t  target_kind;  // CS_TARGET_*
    uint8_t  target_count; // valid target bits 0..target_count-1 (0 if untargeted)
    uint8_t  dflags;       // CS_NDF_*
} CsNounDesc;              // 12 bytes

// CS.STATUS reply.  last_status / last_slot report the most
// recent deferred SET of any CS kind (binding, name, IR command, save,
// revert); IR command slots are reported as 0x80 | sub-slot.
typedef struct __attribute__((packed)) {
    uint8_t  last_status;  // result of the most recent deferred CS SET
    uint8_t  last_slot;    // slot that SET targeted (0x80 | n = IR sub-slot)
    uint8_t  max_bindings; // CS_MAX_BINDINGS
    uint8_t  dirty;        // 1 = live config differs from flash (unsaved preview)
    uint16_t active_mask;  // bit N = binding N live
    uint8_t  slot_status[CS_MAX_BINDINGS];  // per-slot apply status
    // v3 additions (widened to 16 IR sub-slots at caps v6)
    uint16_t ir_active_mask;   // bit N = IR command N live (component up)
    uint8_t  ir_learn_state;   // CS_IR_LEARN_*
    uint8_t  ir_cmd_status[CS_MAX_IR_COMMANDS];  // per-sub-slot apply status
} CsStatusPacket;          // 41 bytes

// Status codes.  0x00..0x05 reuse the shared PIN_CONFIG_* namespace
// (config.h); Control Surfaces extends it from 0x10.
#define CS_STATUS_INVALID_SLOT    0x10
#define CS_STATUS_INVALID_TYPE    0x11
#define CS_STATUS_INVALID_NOUN    0x12
#define CS_STATUS_INVALID_ACTION  0x13  // action not allowed for type+noun
#define CS_STATUS_INVALID_VALUE   0x14  // value/step/range out of bounds
#define CS_STATUS_PIN_NOT_ADC     0x15  // pot on a non-ADC GPIO
#define CS_STATUS_PENDING         0x16  // SET accepted, apply not yet run
#define CS_STATUS_INVALID_TARGET  0x17  // targets/index not valid for the noun,
                                        // or a targeted noun with no channels
#define CS_STATUS_INVALID_EVENT   0x18  // bad event, or event on a non-button
#define CS_STATUS_PWM_CONFLICT    0x19  // PWM LED collides with another on the
                                        // same PWM slice+channel
#define CS_STATUS_EVENT_IN_USE    0x1A  // another button binding already has
                                        // this GPIO+event pair
#define CS_STATUS_BUSY            0x1B  // a previous SET is still queued for
                                        // apply, or a revert is running; retry
#define CS_STATUS_FLASH_ERROR     0x1C  // directory persist failed (CS.SAVE)
#define CS_STATUS_IR_IN_USE       0x1D  // another slot already holds the IR
                                        // component (one receiver per device)
#define CS_STATUS_NO_IR           0x1E  // IR command/learn needs a live
                                        // CS_TYPE_IR binding first
#define CS_STATUS_INVALID_MACRO   0x20  // bad macro index or step_count
#define CS_STATUS_INVALID_STEP    0x21  // macro step record invalid
#define CS_STATUS_DISPLAY_IN_USE  0x22  // another slot already holds the display
#define CS_STATUS_PIN_NOT_I2C     0x23  // SDA/SCL not a valid same-instance pair
#define CS_STATUS_I2C_IN_USE      0x24  // instance occupied by the I2C control
                                        // interface (target mode)
#define CS_STATUS_INVALID_PAGE    0x25  // display cfg/page record invalid
#define CS_STATUS_INVALID_AUX     0x26  // target slot is not an aux output, or the
                                        // level noun targets a non-PWM aux slot
#define CS_STATUS_INVALID_TRIGGER 0x27  // automation term, flag or reserved byte invalid
#define CS_STATUS_CONDITION_FALSE 0x28  // manual fire refused by the automation's conditions

// ---------------------------------------------------------------------------
// Public API (all main-loop context)
// ---------------------------------------------------------------------------

// Boot init: load the persisted config and bring up every valid binding.
// Call at the END of core0_init, after preset_boot_load, all audio pin
// claims, notify_init, and the UART/I2C control interfaces, so pin-conflict
// results are truthful and dispatches see initialised state.  A stored
// binding whose pins now collide is kept down (visible in slot_status).
void control_surfaces_init(void);

// 1 kHz poll: debounce buttons/switches, decode gestures, decode encoders,
// read pots, drive LEDs, and dispatch resulting parameter changes.
// Self-throttled with time_us_64; cheap no-op when no binding is active.
// Call once per main loop iteration.
void control_surfaces_tick(void);

// Validate and apply one binding (type CS_TYPE_NONE clears the slot).
// Releases the slot's old pins, claims the new ones, and activates the
// runtime state.  Returns PIN_CONFIG_* / CS_STATUS_*; on failure the old
// binding is restored.  Caller persists on success.
uint8_t control_surfaces_apply_binding(uint8_t slot, const CsBinding *b);

// Every binding's pins as claims (active while the binding is live), plus mid-revert
// the pins the stored config is about to reclaim. See vendor/vc_pins.h.
struct PinState;
void control_surfaces_add_pin_claims(struct PinState *st);

// CS.BINDING_PIN_AVAIL: the masks for a binding of `type` in `slot` (PinAvail in
// vendor/vc_pins.h; status in CS_STATUS_* space).
struct PinAvail;
void control_surfaces_pin_avail(uint8_t slot, uint8_t type, struct PinAvail *out);

// Live config (the persistence source for CS.SAVE) and read-only
// accessors for the vendor GET handlers.
const CsFlashConfig *control_surfaces_config(void);
const CsIrConfig *control_surfaces_ir_config(void);
const char (*control_surfaces_names(void))[CS_NAME_LEN];
const CsBinding *control_surfaces_get_binding(uint8_t slot);  // NULL if bad slot
const IrCommand *control_surfaces_get_ir_cmd(uint8_t sub);    // NULL if bad sub-slot
const char *control_surfaces_get_name(uint8_t slot);          // NULL if bad slot

// Update one live slot name (copied, NUL termination guaranteed).  Live-only,
// like apply_binding; the caller marks the config dirty.  Returns
// PIN_CONFIG_SUCCESS or CS_STATUS_INVALID_SLOT.
uint8_t control_surfaces_apply_name(uint8_t slot, const char *name);
void control_surfaces_get_status(CsStatusPacket *out);
const CsCapsHeader *control_surfaces_caps_header(void);
const CsNounDesc *control_surfaces_noun_desc(uint8_t noun);   // NULL if bad noun

// Validate and apply one IR command (protocol CS_IR_PROTO_NONE clears the
// sub-slot).  Live-only, like apply_binding; the caller marks the config
// dirty.  Commands may be set before the IR component exists; they activate
// when it comes up.  Returns PIN_CONFIG_* / CS_STATUS_*.
uint8_t control_surfaces_apply_ir_cmd(uint8_t sub, const IrCommand *c);

// Validate and apply a macro header (name + step_count) or one step (all-zero
// clears it).  Live-only previews; the caller marks the config dirty.  Steps
// are also re-validated at fire time, so a torn edit skips, never faults.
uint8_t control_surfaces_apply_macro_header(uint8_t idx, const CsMacroHeaderWire *h);
uint8_t control_surfaces_apply_macro_step(uint8_t idx, uint8_t step,
                                          const CsMacroStep *s);

// Fire macro `idx` by hand (cancelling any running macro at its step boundary)
// or cancel the running one.  Main-loop only.  Returns PIN_CONFIG_SUCCESS,
// CS_STATUS_INVALID_MACRO, or CS_STATUS_CONDITION_FALSE when its automation gates
// manual fires.  Firing an empty macro succeeds as a no-op.
uint8_t control_surfaces_macro_fire(uint8_t idx);
// True when the macro has a step on a noun that only a USB host may set up (cs_noun_usb_only()).
bool control_surfaces_macro_has_usb_only(uint8_t idx);
// The same over every stored step, those past step_count included.
bool control_surfaces_macro_stores_usb_only(uint8_t idx);
void    control_surfaces_macro_cancel(void);

// Validate and apply the display config / one page (all-zero page clears the
// slot).  Live-only previews under the shared dirty flag; CS.SAVE
// persists, CS.REVERT restores.  Returns PIN_CONFIG_* / CS_STATUS_*.
uint8_t control_surfaces_apply_display_cfg(const CsDisplayCfg *c);
uint8_t control_surfaces_apply_display_page(uint8_t idx, const CsDisplayPage *p);

// Live display config (persistence source for CS.SAVE) and GET accessors.
const CsDisplayFlash *control_surfaces_display_flash(void);
const CsDisplayPage *control_surfaces_get_display_page(uint8_t idx);  // NULL if bad
void control_surfaces_get_display_status(CsDisplayStatus *out);

// Live tables (persistence sources for CS.SAVE) and read-only accessors
// for the vendor GET handlers.
const CsMacroConfig *control_surfaces_macro_config(void);
const CsMacro *control_surfaces_get_macro(uint8_t idx);   // NULL if bad index
void control_surfaces_get_ext_status(CsExtStatusPacket *out);

// Auxiliary outputs (caps v18).  Slot-indexed runtime values of the aux
// component in that slot; never dirty, and carried across revert and a
// same-type re-apply so neither clicks a relay.  Getters read 0 and setters
// return false unless the slot is an aux output that is UP (the level setter
// also needs AUX_PWM).  Any dispatch context; the tick reads without a lock.
uint8_t  control_surfaces_slot_type(uint8_t slot);        // CS_TYPE_NONE if bad slot
bool     control_surfaces_slot_is_aux(uint8_t slot);      // either aux type (configured)
bool     control_surfaces_aux_up(uint8_t slot);           // aux type AND the slot is active
uint8_t  control_surfaces_aux_state(uint8_t slot);        // 0 if not an aux
uint16_t control_surfaces_aux_level(uint8_t slot);        // 8.8 percent; 0 if not an aux
bool     control_surfaces_set_aux_state(uint8_t slot, uint8_t state);
bool     control_surfaces_set_aux_level(uint8_t slot, uint16_t level_q8);  // clamps to 100 %
// Call immediately before CS.SAVE persists: folds the live on/off flag
// and level into the boot fields of every CS_AUX_X_BOOT_SAVED slot.
void control_surfaces_aux_prepare_save(void);

// Start re-applying the persisted config from the directory cache, discarding
// the live preview, as a background job (bg_job.h). Per-slot failures land in
// slot_status exactly as at boot; on completion the dirty flag clears and
// cs_last_status reads SUCCESS. Main-loop only (releases and reclaims GPIOs).
void control_surfaces_revert_begin(void);

// True while a revert runs: applies, aux writes, macro fire and IR learn refuse
// (CS_STATUS_BUSY or false); reads answer with the reverted or pre-revert state,
// never a torn one (current_architecture.md, Control Surfaces).
bool control_surfaces_busy(void);

// Preview dirty flag: set when a live apply diverges from flash, cleared by
// save (main.c, around the flash write) and by a revert's completion.
bool control_surfaces_dirty(void);
void control_surfaces_set_dirty(bool dirty);

// Learn result snapshot for CS.IR_LEARN_STATUS:
// {state, protocol, 0, 0, code_le32}, 8 bytes.
void control_surfaces_get_ir_learn(uint8_t out[8]);

// Deferred SET (written by the vendor handler, consumed by the main loop;
// same shape as ctrl_set_uart_pending).  cs_last_status / cs_last_slot feed
// CS.STATUS and report both binding and name SETs.
extern volatile bool    cs_set_binding_pending;
extern uint8_t          cs_set_binding_slot;
extern CsBinding        cs_set_binding_val;
extern volatile uint8_t cs_last_status;
extern volatile uint8_t cs_last_slot;

// Deferred slot-name SET (CS.SLOT_NAME); live-only preview like the
// binding SET, consumed in the main loop for the shared status channel.
extern volatile bool    cs_set_name_pending;
extern uint8_t          cs_set_name_slot;
extern char             cs_set_name_val[CS_NAME_LEN];

// Deferred IR-command SET (CS.IR_CMD); same single-deep handoff
// shape as the binding SET.  Results land in cs_last_status with
// cs_last_slot = 0x80 | sub-slot, plus the per-sub-slot status array.
extern volatile bool    cs_set_ir_cmd_pending;
extern uint8_t          cs_set_ir_cmd_slot;
extern IrCommand        cs_set_ir_cmd_val;

// Deferred macro SETs (CS.MACRO_HEADER / CS.MACRO_STEP); same single-deep
// handoff shape as the binding SET.  Results land in cs_last_status with
// cs_last_slot = 0x60 | macro.
extern volatile bool    cs_set_macro_hdr_pending;
extern uint8_t          cs_set_macro_hdr_slot;
extern CsMacroHeaderWire cs_set_macro_hdr_val;
extern volatile bool    cs_set_macro_step_pending;
extern uint8_t          cs_set_macro_step_slot;   // macro index
extern uint8_t          cs_set_macro_step_idx;    // step index
extern CsMacroStep      cs_set_macro_step_val;

// Deferred display SETs (CS.DISPLAY_CONFIG / CS.DISPLAY_PAGE); same single-deep
// handoff shape.  Results land in cs_last_status with cs_last_slot =
// 0x50 | page (0x50 alone for the cfg).
extern volatile bool    cs_set_disp_cfg_pending;
extern CsDisplayCfg     cs_set_disp_cfg_val;
extern volatile bool    cs_set_disp_page_pending;
extern uint8_t          cs_set_disp_page_slot;
extern CsDisplayPage    cs_set_disp_page_val;

// Deferred automation trigger SET (CS.AUTO_TRIGGER); same single-deep handoff
// shape.  Results land in cs_last_status with cs_last_slot = 0x70 | automation.
extern volatile bool    cs_set_auto_pending;
extern uint8_t          cs_set_auto_slot;
extern bool             cs_set_auto_usb;
extern CsAutoTrigger    cs_set_auto_val;

// Deferred save / revert (CS.SAVE / CS.REVERT).  Save persists the
// whole live CS config (bindings + IR commands + slot names + macros +
// display + automations) in one directory write; revert re-applies the
// stored config.  Results land in cs_last_status (cs_last_slot = 0xFF).
extern volatile bool    cs_save_pending;
extern volatile bool    cs_revert_pending;

// Learn control (CS.IR_LEARN_ARM / CS.IR_LEARN_CANCEL): op 1 = arm, anything else = cancel.
// Direct call; every dispatch transport runs on the core0 main loop.
// Returns PIN_CONFIG_SUCCESS or CS_STATUS_NO_IR (arm without a live IR
// component).  Completion is pushed on the notify EP and readable via
// control_surfaces_get_ir_learn.
uint8_t control_surfaces_ir_learn_control(uint8_t op);

// ---------------------------------------------------------------------------
// Internal interface between the engine (control_surfaces.c) and the noun
// catalog (control_surfaces_nouns.c).  Not part of the host-facing API.
// ---------------------------------------------------------------------------

// The noun descriptor table (indexed by CsNoun).
extern const CsNounDesc cs_noun_table[CS_NOUN_COUNT];

// Live value of a noun in its natural units (bool 0/1, enum index,
// continuous dB/Hz/Q/percent).  target/index are pre-validated.
float cs_noun_get(uint8_t noun, uint8_t target, uint8_t index);

// Dispatch a resolved absolute target through the shared vendor-command
// surface.  Returns false only on VC_ERR_BUSY (caller retries next tick);
// VC_OK and every other error count as done.
bool cs_noun_dispatch(uint8_t noun, uint8_t target, uint8_t index, float value);

// Validate a record's channel mask and index against the noun's addressing kind
// and the live channel/band layout: PIN_CONFIG_SUCCESS, CS_STATUS_INVALID_TARGET
// or CS_STATUS_INVALID_AUX.  A targeted noun needs at least one channel.
uint8_t cs_noun_validate_targets(uint8_t noun, uint16_t targets, uint8_t index);
uint8_t cs_noun_validate_target_ch(uint8_t noun, uint8_t ch, uint8_t index);

// Channel index to read for a validated mask: its lowest bit, 0 when empty.
static inline uint8_t cs_first_target(uint16_t targets) {
    return targets ? (uint8_t)__builtin_ctz(targets) : 0u;
}

// Two or more channels: the record takes the multi-channel path.
static inline bool cs_targets_multi(uint16_t targets) {
    return (targets & (targets - 1u)) != 0;
}

// True for units that step and map in octaves (Hz, Q, log ms); shared by
// the engine and the display bar so the two never disagree.
bool cs_unit_is_log(uint8_t unit);

// A continuous noun's full range in natural units, decoded from min_q/max_q;
// exported for the display module's level bars.  Returns false for nouns
// with no usable span (non-continuous, or min >= max).
bool cs_noun_span(uint8_t noun, float *lo, float *hi);

// Targets of `noun` that a channel link moves with `target`, itself included.  *keep: the link
// keeps their differences.  Just `target` when unlinked or when no link covers the noun.
uint16_t cs_noun_link_mates(uint8_t noun, uint8_t target, uint8_t index, bool *keep);

// Running macro index (255 = idle); the CS_NOUN_MACRO live read.
uint8_t cs_macro_running_index(void);

// Wire value field in natural units (dB, Hz, percent, ms).
float cs_decode(uint8_t unit, int16_t raw);

// For cs_automation.c: start macro `idx` as an automatic run, whether the active
// run is one, and whether its current step still owes a BUSY dispatch.
void cs_macro_start_auto(uint8_t idx);
bool cs_macro_run_is_auto(void);
bool cs_macro_dispatch_owed(void);
// A preset load, factory reset or bulk SET is queued behind the fade.
bool cs_state_replace_pending(void);

#endif // CONTROL_SURFACES_H
