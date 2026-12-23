/*
 * control_surfaces_nouns.c; the noun catalog for Control Surfaces.
 *
 * One row per noun in cs_noun_table (kind, unit, action mask, range,
 * target addressing), one case per noun in cs_noun_get (live read in
 * natural units) and cs_noun_dispatch (map an absolute target onto the
 * paged vendor command a host would send).  The engine in
 * control_surfaces.c is unit- and noun-agnostic; everything
 * parameter-specific lives here.
 *
 * Main-loop context only.  Live reads touch main-loop-owned state (or
 * volatile globals published by the audio path); dispatches go through
 * vc_set() with CTRL_SOURCE_GPIO, so validation, deferred apply, and
 * PARAM_SRC_GPIO notifications come from the shared handlers.
 */

#include "control_surfaces.h"
#include "cs_automation.h"
#include "control_surfaces_display.h"
#include "config.h"
#include "vc_core.h"
#include "usb_audio.h"
#include "audio_input.h"
#include "preset_store.h"
#include "settings_records.h"
#include "spdif_input.h"
#include "lg_sound_sync.h"
#include "iec61937.h"
#include "siggen.h"
#include "crossover.h"
#include "audio_pipeline.h"
#include "dsp_pipeline.h"
#include "psybass.h"
#include "subharm.h"
#include "tube.h"
#include "limiter.h"
#include "channel_links.h"
#include "upmix.h"
#include "loudness.h"
#include "tone.h"
#include "output_latency.h"
#if PICO_RP2350
#include "adat_output.h"
#endif
#ifdef DSPI_RADIO
#include "bt_audio.h"
#include "wireless.h"
#include "control_surfaces_text.h"
#endif
#if defined(DSPI_RADIO_AIRPLAY)
#include "airplay.h"
#endif

#include <math.h>
#include <stdio.h>
#include <string.h>

// PEQ filter types run 0..FILTER_HIGHSHELF1 contiguously (crossover types
// start at FILTER_XOVER_FIRST = 32 and are not front-panel material).
// FILTER_LINKWITZ_TRANSFORM (11) is deliberately excluded from cycling: its
// gain_db field carries a frequency and it needs a 4th parameter no CS noun
// edits; it is host-configurable only.
#define CS_PEQ_TYPE_COUNT  (FILTER_HIGHSHELF1 + 1)

// ---------------------------------------------------------------------------
// Action-mask groups
// ---------------------------------------------------------------------------
#define CS_CONT_RW  (CS_ACT_BIT(CS_ACT_ADJUST) | CS_ACT_BIT(CS_ACT_STEP) | \
                     CS_ACT_BIT(CS_ACT_INC) | CS_ACT_BIT(CS_ACT_DEC) | \
                     CS_ACT_BIT(CS_ACT_SET) | CS_ACT_BIT(CS_ACT_IND_ABOVE) | \
                     CS_ACT_BIT(CS_ACT_IND_LEVEL))
#define CS_BOOL_RW  (CS_ACT_BIT(CS_ACT_TOGGLE) | CS_ACT_BIT(CS_ACT_SET) | \
                     CS_ACT_BIT(CS_ACT_FOLLOW) | CS_ACT_BIT(CS_ACT_MOMENTARY) | \
                     CS_ACT_BIT(CS_ACT_IND_EQUALS))
#define CS_ENUM_RW  (CS_ACT_BIT(CS_ACT_STEP) | CS_ACT_BIT(CS_ACT_INC) | \
                     CS_ACT_BIT(CS_ACT_DEC) | CS_ACT_BIT(CS_ACT_SET) | \
                     CS_ACT_BIT(CS_ACT_IND_EQUALS))
#define CS_BOOL_RO  CS_ACT_BIT(CS_ACT_IND_EQUALS)
#define CS_ENUM_RO  CS_ACT_BIT(CS_ACT_IND_EQUALS)
#define CS_CONT_RO  (CS_ACT_BIT(CS_ACT_IND_ABOVE) | CS_ACT_BIT(CS_ACT_IND_LEVEL))

// ADAT output exists only on RP2350; an empty action mask marks the noun
// unavailable so bindings are rejected and hosts grey it out, while the
// noun keeps its wire value on both platforms.
#if PICO_RP2350
#define CS_ADAT_ACTS  CS_BOOL_RO
#else
#define CS_ADAT_ACTS  0
#endif

// The stereo upmixer is RP2350-only; same greyed-out pattern as ADAT.  The
// range/enum literals in the RP2040 rows mirror upmix.h (whose limits are
// compiled out there) so both platforms publish identical descriptors.
#if PICO_RP2350
#define CS_UPMIX_ACTS(group)     group
#define CS_UPMIX_CENTER_MODES    (UPMIX_CENTER_OFF + 1)
#define CS_UPMIX_SURROUND_MODES  (UPMIX_SURROUND_ADAPTIVE + 1)
#define CS_UPMIX_PRES_MIN        UPMIX_PRESENCE_MIN
#define CS_UPMIX_PRES_MAX        UPMIX_PRESENCE_MAX
#else
#define CS_UPMIX_ACTS(group)     0
#define CS_UPMIX_CENTER_MODES    3       // Passive / Logic / Off
#define CS_UPMIX_SURROUND_MODES  3       // Off / Passive / Logic
#define CS_UPMIX_PRES_MIN        -12.0f  // mirror UPMIX_PRESENCE_MIN/MAX
#define CS_UPMIX_PRES_MAX         12.0f
#endif

// Output-delay front-panel ceiling: the full delay ring at 48 kHz, floored
// to whole ms (21 ms on RP2040, 42 ms on RP2350), pre-encoded as 8.8.  At
// 96 kHz the pipeline clamps in samples, same as a host-set delay; the
// stored ms value round-trips unclamped.
#define CS_DELAY_MAX_MS_Q8  ((int16_t)((MAX_DELAY_SAMPLES / 48) * 256))

// Loudness intensity accepts up to 200 % over the wire, but the int16 8.8
// value fields top out at 127.99, so the front-panel span stops there.
#define CS_LOUDNESS_INTENSITY_MAX  127.0f

// Same 8.8 ceiling caps the subharm selectivity hold: the command accepts up
// to SUBHARM_HOLD_MAX (400 ms), the front panel reaches 127 ms.
#define CS_SUBHARM_HOLD_MAX_MS     127.0f

// Gain-reduction meter span.  The limiter reports up to 120 dB; past the
// deepest threshold the reading no longer tells a listener anything new.
#define CS_LIMITER_GR_MAX_DB       30.0f

// Bluetooth transport triggers need the radio image; same greyed-out
// pattern as ADAT.
#ifdef DSPI_RADIO
#define CS_BT_ACTS  CS_ACT_BIT(CS_ACT_TRIGGER)
#define CS_BT_RO    CS_BOOL_RO
#define CS_BT_TEXT  CS_NDF_DISPLAY
#define CS_BT_METER CS_CONT_RO
#else
#define CS_BT_ACTS  0
#define CS_BT_RO    0
#define CS_BT_TEXT  0
#define CS_BT_METER 0
#endif

// The radio page (94-100). AirPlay additionally needs the image that carries its receiver. Each change is a
// flash write with an output restart, so no MOMENTARY (two per press).
#define CS_STORED_BOOL_RW  (CS_ACT_BIT(CS_ACT_TOGGLE) | CS_ACT_BIT(CS_ACT_SET) | \
                            CS_ACT_BIT(CS_ACT_FOLLOW) | CS_ACT_BIT(CS_ACT_IND_EQUALS))
#ifdef DSPI_RADIO
#define CS_RADIO_RW   CS_STORED_BOOL_RW
#else
#define CS_RADIO_RW   0
#endif
#if defined(DSPI_RADIO_AIRPLAY)
#define CS_AIRPLAY_RW CS_STORED_BOOL_RW
#else
#define CS_AIRPLAY_RW 0
#endif
// Wi-Fi and Bluetooth signal meters, dBm. The floor means no reading and is shown "--".
#define CS_RSSI_MIN  -100.0f
#define CS_RSSI_MAX  -20.0f

// The stream pages (101-106). A meter reads its floor (shown "--") while it has nothing to show.
#if defined(DSPI_RADIO_AIRPLAY)
#define CS_AIRPLAY_TEXT   CS_NDF_DISPLAY
#define CS_AIRPLAY_METER  CS_CONT_RO
#else
#define CS_AIRPLAY_TEXT   0
#define CS_AIRPLAY_METER  0
#endif
#define CS_BT_KBPS_MAX       1000      // SBC at the sink's bitpool 53 tops out near 680 kbit/s, AAC at 320
#define CS_AP_KBPS_MAX       2000      // ALAC can exceed the 1,411 kbit/s of raw 16-bit stereo
#define CS_BT_BUFFER_MAX_MS  500

// Latency enum value v is option ID v + 1; the IDs are dense from 1.
#define CS_LATENCY_COUNT  OUTPUT_LATENCY_8MS

// Q(8.8) helper for table literals; rounds to nearest (a plain cast would
// truncate, encoding Q 0.1 as 25 instead of the documented 26).  Must stay a
// constant expression: the table below is a static initializer.
#define Q8(x)  ((int16_t)((x) * 256 + ((x) >= 0 ? 0.5f : -0.5f)))

// ---------------------------------------------------------------------------
// The catalog.  Ranges are conservative front-panel spans, inside whatever
// the underlying handler accepts.
// ---------------------------------------------------------------------------
const CsNounDesc cs_noun_table[CS_NOUN_COUNT] = {
    [CS_NOUN_USER_VOLUME]     = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  (int16_t)(-CENTER_VOLUME_INDEX * 256), 0,
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_MASTER_VOLUME]   = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(-127), 0, CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_USER_MUTE]       = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_LOUDNESS]        = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_CROSSFEED]       = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_LEVELLER]        = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_PRESET]          = { CS_KIND_ENUM, PRESET_SLOTS, CS_ENUM_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, CS_NDF_DEFERRED },
    [CS_NOUN_INPUT_SOURCE]    = { CS_KIND_ENUM, INPUT_SOURCE_LAST + 1, CS_ENUM_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, CS_NDF_DEFERRED },
    [CS_NOUN_CLIP]            = { CS_KIND_BOOL, 0,
                                  CS_ACT_BIT(CS_ACT_TRIGGER) | CS_ACT_BIT(CS_ACT_IND_EQUALS),
                                  0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_EQ_BYPASS]       = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_LG_SYNC]         = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_CROSSFEED_PRESET] = { CS_KIND_ENUM, CROSSFEED_PRESET_CUSTOM + 1, CS_ENUM_RW,
                                  0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_CROSSFEED_ITD]   = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_LEVELLER_AMOUNT] = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  0, Q8(100), CS_UNIT_PERCENT, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_LEVELLER_SPEED]  = { CS_KIND_ENUM, LEVELLER_SPEED_COUNT, CS_ENUM_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_LEVELLER_LOOKAHEAD] = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_PREAMP]          = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(-24), Q8(24), CS_UNIT_DB,
                                  CS_TARGET_INPUT_CH, NUM_INPUT_CHANNELS, 0 },
    [CS_NOUN_OUTPUT_GAIN]     = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(-60), Q8(12), CS_UNIT_DB,
                                  CS_TARGET_OUTPUT_CH, NUM_OUTPUT_CHANNELS, 0 },
    [CS_NOUN_OUTPUT_MUTE]     = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_OUTPUT_CH, NUM_OUTPUT_CHANNELS, 0 },
    [CS_NOUN_OUTPUT_ENABLE]   = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_OUTPUT_CH, NUM_OUTPUT_CHANNELS, 0 },
    [CS_NOUN_FILTER_FREQ]     = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  20, 20000, CS_UNIT_HZ,
                                  CS_TARGET_DSP_BAND, NUM_CHANNELS, CS_NDF_DEFERRED },
    [CS_NOUN_FILTER_GAIN]     = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(-24), Q8(24), CS_UNIT_DB,
                                  CS_TARGET_DSP_BAND, NUM_CHANNELS, CS_NDF_DEFERRED },
    [CS_NOUN_FILTER_Q]        = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(0.1f), Q8(10), CS_UNIT_Q,
                                  CS_TARGET_DSP_BAND, NUM_CHANNELS, CS_NDF_DEFERRED },
    [CS_NOUN_FILTER_TYPE]     = { CS_KIND_ENUM, CS_PEQ_TYPE_COUNT, CS_ENUM_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_DSP_BAND, NUM_CHANNELS,
                                  CS_NDF_DEFERRED },
    [CS_NOUN_FILTER_BYPASS]   = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_DSP_BAND, NUM_CHANNELS,
                                  CS_NDF_DEFERRED },
    [CS_NOUN_SIGGEN]          = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_DAC_MUTE_TEST]   = { CS_KIND_BOOL, 0, CS_ACT_BIT(CS_ACT_TRIGGER), 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_CLIP_CH]         = { CS_KIND_BOOL, 0, CS_BOOL_RO, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_DSP_CH, NUM_CHANNELS, 0 },
    [CS_NOUN_LEVEL]           = { CS_KIND_CONTINUOUS, 0, CS_CONT_RO,
                                  Q8(-60), 0, CS_UNIT_DB,
                                  CS_TARGET_DSP_CH, NUM_CHANNELS, 0 },
    [CS_NOUN_SPDIF_LOCK]      = { CS_KIND_BOOL, 0, CS_BOOL_RO, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_SAMPLE_RATE]     = { CS_KIND_ENUM, 3, CS_ENUM_RO, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_USB_STREAMING]   = { CS_KIND_BOOL, 0, CS_BOOL_RO, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_ADAT_ACTIVE]     = { CS_KIND_BOOL, 0, CS_ADAT_ACTS, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_LG_PRESENT]      = { CS_KIND_BOOL, 0, CS_BOOL_RO, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_LG_MUTED]        = { CS_KIND_BOOL, 0, CS_BOOL_RO, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_UPMIX]           = { CS_KIND_BOOL, 0, CS_UPMIX_ACTS(CS_BOOL_RW), 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_UPMIX_CENTER_MODE] = { CS_KIND_ENUM, CS_UPMIX_CENTER_MODES,
                                  CS_UPMIX_ACTS(CS_ENUM_RW), 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_UPMIX_SURROUND_MODE] = { CS_KIND_ENUM, CS_UPMIX_SURROUND_MODES,
                                  CS_UPMIX_ACTS(CS_ENUM_RW), 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_UPMIX_STRENGTH]  = { CS_KIND_CONTINUOUS, 0, CS_UPMIX_ACTS(CS_CONT_RW),
                                  0, Q8(100), CS_UNIT_PERCENT, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_UPMIX_WIDTH]     = { CS_KIND_CONTINUOUS, 0, CS_UPMIX_ACTS(CS_CONT_RW),
                                  0, Q8(100), CS_UNIT_PERCENT, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_UPMIX_PRESENCE]  = { CS_KIND_CONTINUOUS, 0, CS_UPMIX_ACTS(CS_CONT_RW),
                                  Q8(CS_UPMIX_PRES_MIN), Q8(CS_UPMIX_PRES_MAX),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_PSYBASS]         = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_PSYBASS_CUTOFF]  = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  (int16_t)PSYBASS_CUTOFF_MIN, (int16_t)PSYBASS_CUTOFF_MAX,
                                  CS_UNIT_HZ, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_PSYBASS_HARMONICS] = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(PSYBASS_HARMONICS_MIN), Q8(PSYBASS_HARMONICS_MAX),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_PSYBASS_DRIVE]   = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(PSYBASS_DRIVE_MIN), Q8(PSYBASS_DRIVE_MAX),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_PSYBASS_CHARACTER] = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(PSYBASS_CHARACTER_MIN), Q8(PSYBASS_CHARACTER_MAX),
                                  CS_UNIT_PERCENT, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_PSYBASS_ORIGINAL] = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(PSYBASS_ORIGINAL_MIN), Q8(PSYBASS_ORIGINAL_MAX),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_SUBHARM]         = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_SUBHARM_LOW]     = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(SUBHARM_LEVEL_MIN), Q8(SUBHARM_LEVEL_MAX),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_SUBHARM_HIGH]    = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(SUBHARM_LEVEL_MIN), Q8(SUBHARM_LEVEL_MAX),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_SUBHARM_BOOST]   = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(SUBHARM_BOOST_MIN), Q8(SUBHARM_BOOST_MAX),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_SUBHARM_TOP]     = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(SUBHARM_LEVEL_MIN), Q8(SUBHARM_LEVEL_MAX),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_SUBHARM_SELECT]  = { CS_KIND_ENUM, SUBHARM_SELECT_MODE_MAX + 1,
                                  CS_ENUM_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_SUBHARM_DEPTH]   = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(SUBHARM_DEPTH_MIN), Q8(SUBHARM_DEPTH_MAX),
                                  CS_UNIT_PERCENT, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_SUBHARM_HOLD]    = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(SUBHARM_HOLD_MIN), Q8(CS_SUBHARM_HOLD_MAX_MS),
                                  CS_UNIT_MS, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_SUBHARM_CEILING] = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(SUBHARM_CEILING_MIN), Q8(SUBHARM_CEILING_MAX),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_SUBHARM_LINK]    = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_SUBHARM_SOLO]    = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_OUTPUT_DELAY]    = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  0, CS_DELAY_MAX_MS_Q8, CS_UNIT_MS,
                                  CS_TARGET_OUTPUT_CH, NUM_OUTPUT_CHANNELS, 0 },
    [CS_NOUN_PRESET_RELOAD]   = { CS_KIND_BOOL, 0, CS_ACT_BIT(CS_ACT_TRIGGER), 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_PRESET_SAVE]     = { CS_KIND_BOOL, 0, CS_ACT_BIT(CS_ACT_TRIGGER), 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_OUTPUT_LATENCY]  = { CS_KIND_ENUM, CS_LATENCY_COUNT, CS_ENUM_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, CS_NDF_DEFERRED },
    [CS_NOUN_BT_PLAY]         = { CS_KIND_BOOL, 0, CS_BT_ACTS, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_BT_PAUSE]        = { CS_KIND_BOOL, 0, CS_BT_ACTS, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_BT_STOP]         = { CS_KIND_BOOL, 0, CS_BT_ACTS, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_BT_NEXT]         = { CS_KIND_BOOL, 0, CS_BT_ACTS, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_BT_PREV]         = { CS_KIND_BOOL, 0, CS_BT_ACTS, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_BT_PLAY_PAUSE]   = { CS_KIND_BOOL, 0, CS_BT_ACTS, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_BT_TITLE]        = { CS_KIND_TEXT, 0, 0, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, CS_BT_TEXT },
    [CS_NOUN_BT_ARTIST]       = { CS_KIND_TEXT, 0, 0, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, CS_BT_TEXT },
    [CS_NOUN_BT_ALBUM]        = { CS_KIND_TEXT, 0, 0, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, CS_BT_TEXT },
    [CS_NOUN_BT_PLAYING]      = { CS_KIND_BOOL, 0, CS_BT_RO, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_BT_PROGRESS]     = { CS_KIND_CONTINUOUS, 0, CS_BT_METER, 0, Q8(100), CS_UNIT_PERCENT,
                                  CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_BT_NOW_PLAYING]  = { CS_KIND_TEXT, 0, 0, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, CS_BT_TEXT },
    [CS_NOUN_BT_TRACK]        = { CS_KIND_TEXT, 0, 0, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, CS_BT_TEXT },
    [CS_NOUN_WIFI_STATUS]     = { CS_KIND_TEXT, 0, 0, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, CS_BT_TEXT },
    [CS_NOUN_WIFI_IP]         = { CS_KIND_TEXT, 0, 0, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, CS_BT_TEXT },
    [CS_NOUN_WIFI_RSSI]       = { CS_KIND_CONTINUOUS, 0, CS_BT_METER, Q8(CS_RSSI_MIN), Q8(CS_RSSI_MAX),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_WIFI_CONNECTED]  = { CS_KIND_BOOL, 0, CS_BT_RO, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_WIFI_ENABLE]     = { CS_KIND_BOOL, 0, CS_RADIO_RW, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_BT_ENABLE]       = { CS_KIND_BOOL, 0, CS_RADIO_RW, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_AIRPLAY_ENABLE]  = { CS_KIND_BOOL, 0, CS_AIRPLAY_RW, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_BT_STREAM]       = { CS_KIND_TEXT, 0, 0, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, CS_BT_TEXT },
    [CS_NOUN_BT_BITRATE]      = { CS_KIND_CONTINUOUS, 0, CS_BT_METER, 0, CS_BT_KBPS_MAX, CS_UNIT_KBPS,
                                  CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_BT_SIGNAL]       = { CS_KIND_CONTINUOUS, 0, CS_BT_METER, Q8(CS_RSSI_MIN), Q8(CS_RSSI_MAX),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_BT_BUFFER]       = { CS_KIND_CONTINUOUS, 0, CS_BT_METER, 1, CS_BT_BUFFER_MAX_MS, CS_UNIT_MS_LOG,
                                  CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_AIRPLAY_STREAM]  = { CS_KIND_TEXT, 0, 0, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, CS_AIRPLAY_TEXT },
    [CS_NOUN_AIRPLAY_BITRATE] = { CS_KIND_CONTINUOUS, 0, CS_AIRPLAY_METER, 0, CS_AP_KBPS_MAX, CS_UNIT_KBPS,
                                  CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_SPDIF_FORMAT]    = { CS_KIND_ENUM, IEC61937_FORMAT_OTHER + 1, CS_ENUM_RO, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_BT_CONNECTED]    = { CS_KIND_BOOL, 0, CS_BT_RO, 0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_PRESET_PREVIOUS] = { CS_KIND_BOOL, 0, CS_ACT_BIT(CS_ACT_TRIGGER), 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_AUTOMATION_ARM]  = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_TONE]            = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_TONE_BASS]       = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(-TONE_RANGE_DB), Q8(TONE_RANGE_DB),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_TONE_TREBLE]     = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(-TONE_RANGE_DB), Q8(TONE_RANGE_DB),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_TONE_TILT]       = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(-TONE_RANGE_DB), Q8(TONE_RANGE_DB),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_TONE_MODE]       = { CS_KIND_ENUM, TONE_MODE_COUNT, CS_ENUM_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_LOUDNESS_SPL]    = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(LOUDNESS_REF_SPL_MIN), Q8(LOUDNESS_REF_SPL_MAX),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_LOUDNESS_INTENSITY] = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(LOUDNESS_INTENSITY_MIN), Q8(CS_LOUDNESS_INTENSITY_MAX),
                                  CS_UNIT_PERCENT, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_INPUT_LEVEL_MAX] = { CS_KIND_CONTINUOUS, 0, CS_CONT_RO,
                                  Q8(-60), 0, CS_UNIT_DB,
                                  CS_TARGET_NONE, 0, 0 },
    // SET fires macro `value`; IND_EQUALS lights while it runs.  Stepping
    // through macros would fire them while browsing, so INC/DEC stay out.
    [CS_NOUN_MACRO]           = { CS_KIND_ENUM, CS_MAX_MACROS,
                                  CS_ACT_BIT(CS_ACT_SET) | CS_ACT_BIT(CS_ACT_IND_EQUALS),
                                  0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_CPU_LOAD]        = { CS_KIND_CONTINUOUS, 0, CS_CONT_RO,
                                  0, Q8(100), CS_UNIT_PERCENT,
                                  CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_DISPLAY_PAGE]    = { CS_KIND_ENUM, CS_MAX_DISPLAY_PAGES,
                                  CS_ENUM_RW, 0, 0, CS_UNIT_NONE,
                                  CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_DISPLAY_EDIT]    = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    // Virtual: the engine resolves the shown page at event time; scalar
    // fields must be zero (enforced in cs_validate / cs_validate_ir_cmd).
    [CS_NOUN_PAGE_VALUE]      = { CS_KIND_ENUM, 1,
                                  CS_ACT_BIT(CS_ACT_STEP) | CS_ACT_BIT(CS_ACT_INC) |
                                  CS_ACT_BIT(CS_ACT_DEC) | CS_ACT_BIT(CS_ACT_TOGGLE),
                                  0, 0, CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    // Aux outputs (caps v18): target = the binding slot holding the
    // CS_TYPE_AUX_* component (AUX_LEVEL needs the PWM kind).
    [CS_NOUN_AUX]             = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_AUX, CS_MAX_BINDINGS, 0 },
    [CS_NOUN_AUX_LEVEL]       = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  0, Q8(100), CS_UNIT_PERCENT,
                                  CS_TARGET_AUX, CS_MAX_BINDINGS, 0 },
    // Tube preamp (caps v19).  Untargeted: one global config with its own
    // output mask, as for psybass and subharm.
    [CS_NOUN_TUBE]            = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_TUBE_DRIVE]      = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(TUBE_DRIVE_MIN), Q8(TUBE_DRIVE_MAX),
                                  CS_UNIT_DB, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_TUBE_TYPE]       = { CS_KIND_ENUM, TUBE_TYPE_MAX + 1,
                                  CS_ENUM_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_NONE, 0, 0 },
    [CS_NOUN_TUBE_MIX]        = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(TUBE_MIX_MIN), Q8(TUBE_MIX_MAX),
                                  CS_UNIT_PERCENT, CS_TARGET_NONE, 0, 0 },
    // Output limiter (caps v20).  A write to one member of a link group
    // gangs the whole group inside limiter_set_param(), as a host SET does.
    [CS_NOUN_LIMITER]         = { CS_KIND_BOOL, 0, CS_BOOL_RW, 0, 0,
                                  CS_UNIT_NONE, CS_TARGET_OUTPUT_CH,
                                  NUM_OUTPUT_CHANNELS, 0 },
    [CS_NOUN_LIMITER_THRESHOLD] = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  Q8(LIMITER_THRESHOLD_MIN), Q8(LIMITER_THRESHOLD_MAX),
                                  CS_UNIT_DB, CS_TARGET_OUTPUT_CH,
                                  NUM_OUTPUT_CHANNELS, 0 },
    [CS_NOUN_LIMITER_RELEASE] = { CS_KIND_CONTINUOUS, 0, CS_CONT_RW,
                                  (int16_t)LIMITER_RELEASE_MIN, (int16_t)LIMITER_RELEASE_MAX,
                                  CS_UNIT_MS_LOG, CS_TARGET_OUTPUT_CH,
                                  NUM_OUTPUT_CHANNELS, 0 },
    [CS_NOUN_LIMITER_LINK]    = { CS_KIND_ENUM, LIMITER_LINK_GROUP_MAX + 1, CS_ENUM_RW,
                                  0, 0, CS_UNIT_NONE, CS_TARGET_OUTPUT_CH,
                                  NUM_OUTPUT_CHANNELS, 0 },
    [CS_NOUN_LIMITER_GR]      = { CS_KIND_CONTINUOUS, 0, CS_CONT_RO,
                                  0, Q8(CS_LIMITER_GR_MAX_DB), CS_UNIT_DB,
                                  CS_TARGET_OUTPUT_CH, NUM_OUTPUT_CHANNELS, 0 },
};

// ---------------------------------------------------------------------------
// Filter recipe access (FILTER_* nouns).  PEQ bands live in filter_recipes,
// crossover bands (XOVER_BAND_BASE..+3) in xover_recipes; both are applied
// deferred by the EQ handler, so the engine steps these nouns from a shadow.
// ---------------------------------------------------------------------------

static const EqParamPacket *cs_filter_recipe(uint8_t ch, uint8_t band) {
    if (band >= XOVER_BAND_BASE)
        return &xover_recipes[ch][band - XOVER_BAND_BASE];
    return &filter_recipes[ch][band];
}

// Read-modify-write one field of a band through FILTER.BAND, built from the
// live recipe so the untouched fields round-trip.  FILTER.BAND has no "keep
// the stored Qp" form, so the stored LT Qp must be sent back explicitly.
static VcResult cs_filter_rmw(uint8_t noun, uint8_t ch, uint8_t band, float value) {
    EqParamPacket p = *cs_filter_recipe(ch, band);
    p.bypass = (p.bypass == 1) ? 1 : 0;
    switch (noun) {
        case CS_NOUN_FILTER_FREQ:   p.freq = value;            break;
        // gain_db holds fp in Hz for LT; a dB clamp would corrupt it, so
        // report the adjust handled without touching the recipe.
        case CS_NOUN_FILTER_GAIN:
            if (p.type == FILTER_LINKWITZ_TRANSFORM) return VC_OK;
            p.gain_db = value;         break;
        case CS_NOUN_FILTER_Q:      p.Q = value;               break;
        case CS_NOUN_FILTER_TYPE:   p.type = (uint8_t)value;   break;
        default: return VC_OK;
    }
    uint16_t qp = (band < channel_band_counts[ch]) ? peq_qp_x512[ch][band] : 0;
    uint8_t pkt[16];
    pkt[0] = p.type;
    pkt[1] = p.bypass;
    pkt[2] = (uint8_t)qp;
    pkt[3] = (uint8_t)(qp >> 8);
    memcpy(&pkt[4], &p.freq, 4);
    memcpy(&pkt[8], &p.Q, 4);
    memcpy(&pkt[12], &p.gain_db, 4);
    return vc_set(CTRL_SOURCE_GPIO, VC_FILTER_BAND, (uint16_t)((ch << 8) | band),
                  pkt, sizeof(pkt));
}

// ---------------------------------------------------------------------------
// Radio page helpers
// ---------------------------------------------------------------------------

#ifdef DSPI_RADIO
// The Bluetooth config as it will stand once any queued write lands.
static uint8_t cs_bt_cfg_effective(void) {
    uint16_t q = wireless_bt_pending();
    const RadioStoreRec *r = wireless_store();
    return (q & 0x100u) ? (uint8_t)q : r ? r->bt_cfg : 0u;
}

// RADIO.WL_SOURCES rows and the bits the nouns touch (pages/radio.def).
enum { CS_WL_SRC_BT = 0, CS_WL_SRC_AIRPLAY = 1, CS_WL_ON = 0x01, CS_WL_AUTO = 0x08 };

#if defined(DSPI_RADIO_AIRPLAY)
// The AirPlay row (enable 1, auto switch 8) as it will stand once any queued write lands.
static uint8_t cs_ap_row_effective(void) {
    const RadioStoreRec *r = wireless_store();
    uint16_t qe = wireless_airplay_pending(), qa = wireless_ap_auto_pending();
    bool on = qe ? (qe & 1u) != 0 : (r && r->airplay);
    bool au = qa ? (qa & 1u) != 0 : (r && (r->wl_auto & RADIO_WL_AUTO_AIRPLAY));
    return (uint8_t)((on ? CS_WL_ON : 0u) | (au ? CS_WL_AUTO : 0u));
}
#endif

// The Wi-Fi state in a panel's ~10 value columns.
static const char *cs_wifi_state_text(const RadioStoreRec *r, const WifiJoin *w, bool ip) {
    switch (w->state) {
        case WIFI_ST_OFF:        return (r && r->wifi.ssid_len && !r->wifi_enable) ? "Off"
                                      : (r && r->wifi.ssid_len) ? "Idle" : "No network";
        case WIFI_ST_WAIT_RADIO: return wireless_radio()->state == RADIO_STATE_ERROR ? "Radio error" : "Starting";
        case WIFI_ST_JOINING:    return "Joining";
        case WIFI_ST_JOINED:     return ip ? NULL : "Getting IP";
        case WIFI_ST_RETRY_WAIT: return w->reason == WIFI_R_NOT_FOUND ? "Not found"
                                      : w->reason == WIFI_R_LINK_LOST ? "Link lost" : "Retrying";
        case WIFI_ST_FAILED:     return w->reason == WIFI_R_AUTH_FAILED ? "Wrong key"
                                      : w->reason == WIFI_R_BAD_CONFIG ? "Bad config" : "Failed";
        default:                 return "--";
    }
}

// A stream page's stream: "No radio" on a board without one.
static void cs_stream_of(uint8_t noun, CsStream *s) {
    memset(s, 0, sizeof *s);
    if (!wireless_present()) s->state = CS_STREAM_NO_RADIO;
#if defined(DSPI_RADIO_AIRPLAY)
    else if (noun == CS_NOUN_AIRPLAY_STREAM) airplay_stream_facts(s);
#endif
    else if (noun == CS_NOUN_BT_STREAM) bt_audio_stream_facts(s);
}

// A real signal reading in dBm, held above the floor so it never reads as "no reading".
static float cs_rssi_reading(float v) {
    return v <= CS_RSSI_MIN ? CS_RSSI_MIN + 1.0f : v > CS_RSSI_MAX ? CS_RSSI_MAX : v;
}

// Kilobits per second of a stream page's stream, 0 while it is not streaming.
static float cs_stream_kbps(uint8_t noun, float max) {
    CsStream s;
    cs_stream_of(noun, &s);
    float k = s.state == CS_STREAM_ON ? (float)s.bps * 0.001f : 0.0f;
    return k > max ? max : k;
}

uint8_t cs_radio_text(uint8_t noun, uint8_t r, char *out, uint8_t cap) {
    if (noun == CS_NOUN_BT_STREAM || noun == CS_NOUN_AIRPLAY_STREAM) {
        if (!r) return 0u;
        CsStream s;
        cs_stream_of(noun, &s);
        return cs_text_stream(&s, out, cap);
    }
    const RadioBoot *rb = wireless_radio();
    const RadioStoreRec *st = wireless_store();
    const WifiJoin *w = &rb->wifi;
    uint32_t ip = (w->state == WIFI_ST_JOINED) ? rb->net.ip : 0u;
    int n;
    if (noun == CS_NOUN_WIFI_IP) {
        if (!r) return 0u;
        if (!wireless_present()) n = snprintf(out, cap, "No radio");
        else if (!ip) n = snprintf(out, cap, "No address");
        else n = snprintf(out, cap, "%u.%u.%u.%u", (unsigned)(ip >> 24), (unsigned)(ip >> 16 & 0xFFu),
                          (unsigned)(ip >> 8 & 0xFFu), (unsigned)(ip & 0xFFu));
    } else if (!r) {
        // The stored SSID is not NUL terminated and may be UTF-8; an empty label keeps "Wi-Fi".
        char ssid[WIFI_SSID_MAX + 1] = "";
        if (wireless_present() && st && st->wifi.ssid_len <= WIFI_SSID_MAX) {
            memcpy(ssid, st->wifi.ssid, st->wifi.ssid_len);
            ssid[st->wifi.ssid_len] = '\0';
        }
        return cs_text_fold(ssid, out, cap);
    } else if (!wireless_present()) {
        n = snprintf(out, cap, "No radio");
    } else {
        const char *t = cs_wifi_state_text(st, w, ip != 0);
        if (t) n = snprintf(out, cap, "%s", t);
        else if (w->rssi < 0 && w->channel) n = snprintf(out, cap, "%d dBm ch %u", (int)w->rssi, (unsigned)w->channel);
        else if (w->rssi < 0) n = snprintf(out, cap, "%d dBm", (int)w->rssi);
        else n = snprintf(out, cap, "Connected");
    }
    return n < 0 ? 0u : n >= cap ? (uint8_t)(cap - 1u) : (uint8_t)n;
}

uint8_t cs_radio_text_seq(uint8_t noun) {
    // Changes with what the lines say, but not with the signal or bitrate, so a scrolling line is not restarted.
    uint32_t h;
    if (noun == CS_NOUN_BT_STREAM || noun == CS_NOUN_AIRPLAY_STREAM) {
        CsStream s;
        cs_stream_of(noun, &s);
        h = (uint32_t)s.state * 31u + (s.codec ? (uint8_t)s.codec[0] : 0u);
        h = h * 31u + s.hz;
        return (uint8_t)(h ^ h >> 8 ^ h >> 16 ^ h >> 24);
    }
    const RadioBoot *rb = wireless_radio();
    const RadioStoreRec *st = wireless_store();
    h = (uint32_t)rb->wifi.state * 31u + rb->wifi.reason;
    h = h * 31u + (rb->wifi.state == WIFI_ST_JOINED ? rb->net.ip : 0u);
    h = h * 31u + (st ? st->wifi.ssid_len : 0u);
    h = h * 31u + (st ? st->wifi_enable : 0u);
    h = h * 31u + rb->state;
    for (uint8_t i = 0; st && i < st->wifi.ssid_len && i < WIFI_SSID_MAX; i++) h = h * 31u + st->wifi.ssid[i];
    return (uint8_t)(h ^ h >> 8 ^ h >> 16 ^ h >> 24);
}
#endif

// ---------------------------------------------------------------------------
// Live reads
// ---------------------------------------------------------------------------

float cs_noun_get(uint8_t noun, uint8_t target, uint8_t index) {
    switch (noun) {
        case CS_NOUN_USER_VOLUME:   return (float)audio_state.volume * (1.0f / 256.0f);
        case CS_NOUN_MASTER_VOLUME: {
            float db = master_volume_db;   // -128 mute sentinel steps up from the floor
            return (db < MASTER_VOL_MIN_DB) ? MASTER_VOL_MIN_DB : db;
        }
        case CS_NOUN_USER_MUTE:     return user_mute ? 1.0f : 0.0f;
        case CS_NOUN_LOUDNESS:      return loudness_enabled ? 1.0f : 0.0f;
        case CS_NOUN_CROSSFEED:     return crossfeed_config.enabled ? 1.0f : 0.0f;
        case CS_NOUN_LEVELLER:      return leveller_config.enabled ? 1.0f : 0.0f;
        case CS_NOUN_PRESET:        return (float)preset_active();
        case CS_NOUN_INPUT_SOURCE:  return (float)active_input_source;
        case CS_NOUN_CLIP:          return global_status.clip_flags ? 1.0f : 0.0f;
        case CS_NOUN_EQ_BYPASS:     return bypass_master_eq ? 1.0f : 0.0f;
        case CS_NOUN_LG_SYNC: {
            LgSoundSyncStatus st;
            lg_sound_sync_get_status(&st);
            return st.enabled ? 1.0f : 0.0f;
        }
        case CS_NOUN_CROSSFEED_PRESET: return (float)crossfeed_config.preset;
        case CS_NOUN_CROSSFEED_ITD:    return crossfeed_config.itd_enabled ? 1.0f : 0.0f;
        case CS_NOUN_LEVELLER_AMOUNT:  return leveller_config.amount;
        case CS_NOUN_LEVELLER_SPEED:   return (float)leveller_config.speed;
        case CS_NOUN_LEVELLER_LOOKAHEAD: return leveller_config.lookahead ? 1.0f : 0.0f;
        case CS_NOUN_PREAMP:        return global_preamp_db[target];
        case CS_NOUN_OUTPUT_GAIN:   return matrix_mixer.outputs[target].gain_db;
        case CS_NOUN_OUTPUT_MUTE:   return matrix_mixer.outputs[target].mute ? 1.0f : 0.0f;
        case CS_NOUN_OUTPUT_ENABLE: return matrix_mixer.outputs[target].enabled ? 1.0f : 0.0f;
        case CS_NOUN_FILTER_FREQ:   return cs_filter_recipe(target, index)->freq;
        // LT bands report fp (Hz) here since gain_db is repurposed; writes are blocked.
        case CS_NOUN_FILTER_GAIN:   return cs_filter_recipe(target, index)->gain_db;
        case CS_NOUN_FILTER_Q:      return cs_filter_recipe(target, index)->Q;
        case CS_NOUN_FILTER_TYPE:   return (float)cs_filter_recipe(target, index)->type;
        case CS_NOUN_FILTER_BYPASS:
            return (cs_filter_recipe(target, index)->bypass == 1) ? 1.0f : 0.0f;
        case CS_NOUN_SIGGEN: {
            SiggenStatus st;
            siggen_get_status(&st);
            return (st.state != SIGGEN_STATE_IDLE) ? 1.0f : 0.0f;
        }
        case CS_NOUN_DAC_MUTE_TEST: return 0.0f;
        case CS_NOUN_CLIP_CH:
            return (global_status.clip_flags & (1u << target)) ? 1.0f : 0.0f;
        case CS_NOUN_LEVEL: {
            uint16_t pk = global_status.peaks[target];
            if (pk == 0) return -60.0f;
            float db = 20.0f * log10f((float)pk * (1.0f / 32767.0f));
            return (db < -60.0f) ? -60.0f : db;
        }
        case CS_NOUN_INPUT_LEVEL_MAX: {
            // peaks[] freezes at its last value when block delivery stops
            // (nothing clears it), so a dead source must read as silence or
            // an amp-trigger LED would latch on forever.
            if (!pipeline_input_is_live()) return -60.0f;
            // Inputs occupy peaks[0..n); inactive channels read 0, so the
            // max over the active count is the live signal-presence level.
            uint16_t pk = 0;
            uint8_t n = active_input_channel_count();
            for (uint8_t ch = 0; ch < n; ch++)
                if (global_status.peaks[ch] > pk) pk = global_status.peaks[ch];
            if (pk == 0) return -60.0f;
            float db = 20.0f * log10f((float)pk * (1.0f / 32767.0f));
            return (db < -60.0f) ? -60.0f : db;
        }
        case CS_NOUN_SPDIF_LOCK:
            return (spdif_input_get_state() == SPDIF_INPUT_LOCKED) ? 1.0f : 0.0f;
        case CS_NOUN_SAMPLE_RATE:
            // Enum index for IND_EQUALS; an unrecognised rate matches nothing.
            switch (audio_state.freq) {
                case 44100: return 0.0f;
                case 48000: return 1.0f;
                case 96000: return 2.0f;
                default:    return 255.0f;
            }
        case CS_NOUN_USB_STREAMING:
            return (active_input_source == INPUT_SOURCE_USB && usb_audio_stream_active()) ? 1.0f : 0.0f;
#if PICO_RP2350
        case CS_NOUN_ADAT_ACTIVE: {
            AdatStatus st;
            adat_output_get_status(&st);
            return (st.active && st.rate_ok) ? 1.0f : 0.0f;
        }
#else
        case CS_NOUN_ADAT_ACTIVE: return 0.0f;
#endif
        case CS_NOUN_LG_PRESENT:
        case CS_NOUN_LG_MUTED: {
            LgSoundSyncStatus st;
            lg_sound_sync_get_status(&st);
            if (noun == CS_NOUN_LG_PRESENT) return st.present ? 1.0f : 0.0f;
            return (st.present && st.muted) ? 1.0f : 0.0f;
        }
#if PICO_RP2350
        case CS_NOUN_UPMIX:               return upmix_profiles[0].enabled ? 1.0f : 0.0f;
        case CS_NOUN_UPMIX_CENTER_MODE:   return (float)upmix_profiles[0].center_mode;
        case CS_NOUN_UPMIX_SURROUND_MODE: return (float)upmix_profiles[0].surround_mode;
        case CS_NOUN_UPMIX_STRENGTH:      return upmix_profiles[0].strength_pct;
        case CS_NOUN_UPMIX_WIDTH:         return upmix_profiles[0].center_width_pct;
        case CS_NOUN_UPMIX_PRESENCE:      return upmix_profiles[0].presence_db;
#else
        case CS_NOUN_UPMIX:
        case CS_NOUN_UPMIX_CENTER_MODE:
        case CS_NOUN_UPMIX_SURROUND_MODE:
        case CS_NOUN_UPMIX_STRENGTH:
        case CS_NOUN_UPMIX_WIDTH:
        case CS_NOUN_UPMIX_PRESENCE:      return 0.0f;
#endif
        case CS_NOUN_PSYBASS:           return psybass_config.enabled ? 1.0f : 0.0f;
        case CS_NOUN_PSYBASS_CUTOFF:    return psybass_config.cutoff_hz;
        case CS_NOUN_PSYBASS_HARMONICS: return psybass_config.harmonics_db;
        case CS_NOUN_PSYBASS_DRIVE:     return psybass_config.drive_db;
        case CS_NOUN_PSYBASS_CHARACTER: return psybass_config.character_pct;
        case CS_NOUN_PSYBASS_ORIGINAL:  return psybass_config.original_db;
        case CS_NOUN_SUBHARM:           return subharm_config.enabled ? 1.0f : 0.0f;
        case CS_NOUN_SUBHARM_LOW:       return subharm_config.low_db;
        case CS_NOUN_SUBHARM_HIGH:      return subharm_config.high_db;
        case CS_NOUN_SUBHARM_BOOST:     return subharm_config.boost_db;
        case CS_NOUN_SUBHARM_TOP:       return subharm_config.top_db;
        case CS_NOUN_SUBHARM_SELECT:    return (float)subharm_config.select_mode;
        case CS_NOUN_SUBHARM_DEPTH:     return subharm_config.select_depth;
        case CS_NOUN_SUBHARM_HOLD:      return subharm_config.select_hold_ms;
        case CS_NOUN_SUBHARM_CEILING:   return subharm_config.ceiling_db;
        case CS_NOUN_SUBHARM_LINK:      return subharm_config.link_pairs ? 1.0f : 0.0f;
        case CS_NOUN_SUBHARM_SOLO:      return subharm_config.solo ? 1.0f : 0.0f;
        case CS_NOUN_OUTPUT_DELAY:      return matrix_mixer.outputs[target].delay_ms;
        case CS_NOUN_PRESET_RELOAD:     return 0.0f;
        case CS_NOUN_PRESET_SAVE:       return 0.0f;
        case CS_NOUN_PRESET_PREVIOUS:   return 0.0f;
        case CS_NOUN_AUTOMATION_ARM:    return cs_auto_armed() ? 1.0f : 0.0f;
        case CS_NOUN_SPDIF_FORMAT: {
            if (!input_source_is_spdif(active_input_source)) return 0.0f;
            SpdifBitstreamStatus st;
            spdif_input_get_bitstream_status(&st);
            return (float)st.format;
        }
        // The request, not the option in force: USB runs a stream-only
        // request as 2 ms, and reading that back would fight the step.
        case CS_NOUN_OUTPUT_LATENCY:    return (float)(output_latency_requested() - 1);
        // Both read live: the SET handler stores the value immediately and
        // only the table rebuild is deferred to the main loop.
        case CS_NOUN_LOUDNESS_SPL:       return loudness_ref_spl;
        case CS_NOUN_LOUDNESS_INTENSITY: return loudness_intensity_pct;
        case CS_NOUN_TONE:               return tone_config.enabled ? 1.0f : 0.0f;
        case CS_NOUN_TONE_BASS:          return tone_config.bass_db;
        case CS_NOUN_TONE_TREBLE:        return tone_config.treble_db;
        case CS_NOUN_TONE_TILT:          return tone_config.tilt_db;
        case CS_NOUN_TONE_MODE:          return (float)tone_config.mode;
        // 255 while idle so an IND_EQUALS comparand never matches.
        case CS_NOUN_MACRO:              return (float)cs_macro_running_index();
        case CS_NOUN_CPU_LOAD:           return (float)global_status.cpu0_load;
        // 255 with no shown page, same never-matches convention.
        case CS_NOUN_DISPLAY_PAGE:       return (float)cs_display_current_page();
        case CS_NOUN_DISPLAY_EDIT:       return cs_display_edit_armed() ? 1.0f : 0.0f;
        case CS_NOUN_AUX:                return control_surfaces_aux_state(target) ? 1.0f : 0.0f;
        case CS_NOUN_AUX_LEVEL:          return (float)control_surfaces_aux_level(target) / 256.0f;
        case CS_NOUN_TUBE:               return tube_config.enabled ? 1.0f : 0.0f;
        case CS_NOUN_TUBE_DRIVE:         return tube_config.drive_db;
        case CS_NOUN_TUBE_TYPE:          return (float)tube_config.tube_type;
        case CS_NOUN_TUBE_MIX:           return tube_config.mix_pct;
        case CS_NOUN_LIMITER:            return limiter_config[target].enabled ? 1.0f : 0.0f;
        case CS_NOUN_LIMITER_THRESHOLD:  return limiter_config[target].threshold_db;
        case CS_NOUN_LIMITER_RELEASE:    return limiter_config[target].release_ms;
        case CS_NOUN_LIMITER_LINK:       return (float)limiter_config[target].link_group;
        case CS_NOUN_LIMITER_GR: {
            float gr = (float)limiter_meter_centidb(target) * 0.01f;
            return (gr > CS_LIMITER_GR_MAX_DB) ? CS_LIMITER_GR_MAX_DB : gr;
        }
#ifdef DSPI_RADIO
        case CS_NOUN_BT_CONNECTED:       return bt_audio_connected() ? 1.0f : 0.0f;
        case CS_NOUN_BT_PLAYING:         return bt_audio_np_state() == BT_AUDIO_NP_PLAYING ? 1.0f : 0.0f;
        case CS_NOUN_BT_PROGRESS: {       // percent, so the bar and IND_LEVEL need no span of their own
            uint32_t pos, len;
            bt_audio_np_progress(&pos, &len);
            if (pos == BT_AUDIO_NP_UNKNOWN || len == BT_AUDIO_NP_UNKNOWN) return 0.0f;
            return (float)pos * 100.0f / (float)len;
        }
        case CS_NOUN_WIFI_RSSI: {
            const WifiJoin *w = &wireless_radio()->wifi;
            // 0 or above is no reading yet: the first link query lands up to 2.5 s after the join.
            if (!wireless_present() || w->state != WIFI_ST_JOINED || w->rssi >= 0) return CS_RSSI_MIN;
            return cs_rssi_reading((float)w->rssi);
        }
        case CS_NOUN_WIFI_CONNECTED: {
            const RadioBoot *rb = wireless_radio();
            return wireless_present() && rb->wifi.state == WIFI_ST_JOINED && rb->net.ip ? 1.0f : 0.0f;
        }
        // The enables read the queued write while one waits, so a second toggle undoes the first.
        case CS_NOUN_WIFI_ENABLE: {
            const RadioStoreRec *r = wireless_store();
            uint16_t q = wireless_wifi_enable_pending();
            if (!wireless_present()) return 0.0f;
            return (q ? (q & 1u) : r ? r->wifi_enable : 1u) ? 1.0f : 0.0f;
        }
        case CS_NOUN_BT_ENABLE:
            return wireless_present() && (cs_bt_cfg_effective() & BT_CFG_ON) ? 1.0f : 0.0f;
        case CS_NOUN_BT_BITRATE:  return cs_stream_kbps(CS_NOUN_BT_STREAM, (float)CS_BT_KBPS_MAX);
        case CS_NOUN_BT_SIGNAL: {
            int8_t v = wireless_present() ? bt_audio_signal() : (int8_t)BT_RSSI_NONE;
            return v == BT_RSSI_NONE ? CS_RSSI_MIN : cs_rssi_reading((float)v);
        }
        case CS_NOUN_BT_BUFFER: {
            uint16_t ms = wireless_present() ? bt_audio_buffer_ms() : 0u;
            return (float)(ms > CS_BT_BUFFER_MAX_MS ? CS_BT_BUFFER_MAX_MS : ms);
        }
#if defined(DSPI_RADIO_AIRPLAY)
        case CS_NOUN_AIRPLAY_ENABLE:
            return wireless_present() && (cs_ap_row_effective() & CS_WL_ON) ? 1.0f : 0.0f;
        case CS_NOUN_AIRPLAY_BITRATE: return cs_stream_kbps(CS_NOUN_AIRPLAY_STREAM, (float)CS_AP_KBPS_MAX);
#endif
#endif
        default: return 0.0f;   // text nouns have no value
    }
}

// ---------------------------------------------------------------------------
// Dispatch
// ---------------------------------------------------------------------------

bool cs_noun_dispatch(uint8_t noun, uint8_t target, uint8_t index, float value) {
    uint16_t id, addr = 0;
    float f = value;              // f32 payload (len 4)
    uint8_t u = (uint8_t)value;   // u8 payload (len 1)
    uint8_t wl[2] = { 0, 0 };     // RADIO.WL_SOURCES row SET (len 2)
    uint16_t len = 4;
    switch (noun) {
        case CS_NOUN_USER_VOLUME:        id = VC_ROUTE_USER_VOLUME;      break;
        case CS_NOUN_MASTER_VOLUME:      id = VC_ROUTE_MASTER_VOLUME;    break;
        case CS_NOUN_LEVELLER_AMOUNT:    id = VC_DYN_LEVELLER_AMOUNT;    break;
        case CS_NOUN_LOUDNESS_SPL:       id = VC_DYN_LOUDNESS_REF;       break;
        case CS_NOUN_LOUDNESS_INTENSITY: id = VC_DYN_LOUDNESS_INTENSITY; break;
        case CS_NOUN_TONE_BASS:          id = VC_DYN_TONE_BASS;          break;
        case CS_NOUN_TONE_TREBLE:        id = VC_DYN_TONE_TREBLE;        break;
        case CS_NOUN_TONE_TILT:          id = VC_DYN_TONE_TILT;          break;
        case CS_NOUN_PSYBASS_CUTOFF:     id = VC_FX_PSYBASS_CUTOFF;      break;
        case CS_NOUN_PSYBASS_HARMONICS:  id = VC_FX_PSYBASS_HARMONICS;   break;
        case CS_NOUN_PSYBASS_DRIVE:      id = VC_FX_PSYBASS_DRIVE;       break;
        case CS_NOUN_PSYBASS_CHARACTER:  id = VC_FX_PSYBASS_CHARACTER;   break;
        case CS_NOUN_PSYBASS_ORIGINAL:   id = VC_FX_PSYBASS_ORIGINAL;    break;
        case CS_NOUN_SUBHARM_LOW:        id = VC_FX_SUBHARM_LOW;         break;
        case CS_NOUN_SUBHARM_HIGH:       id = VC_FX_SUBHARM_HIGH;        break;
        case CS_NOUN_SUBHARM_BOOST:      id = VC_FX_SUBHARM_BOOST;       break;
        case CS_NOUN_SUBHARM_TOP:        id = VC_FX_SUBHARM_TOP;         break;
        case CS_NOUN_SUBHARM_DEPTH:      id = VC_FX_SUBHARM_DEPTH;       break;
        case CS_NOUN_SUBHARM_HOLD:       id = VC_FX_SUBHARM_HOLD;        break;
        case CS_NOUN_SUBHARM_CEILING:    id = VC_FX_SUBHARM_CEILING;     break;
        case CS_NOUN_PREAMP:       id = VC_ROUTE_PREAMP;       addr = target; break;
        case CS_NOUN_OUTPUT_GAIN:  id = VC_ROUTE_OUTPUT_GAIN;  addr = target; break;
        case CS_NOUN_OUTPUT_DELAY: id = VC_ROUTE_OUTPUT_DELAY; addr = target; break;
        // Tube and limiter take a float32 for every parameter, the bool and
        // the enum included, so those must not reach the u8 arm below.
        case CS_NOUN_TUBE:
            id = VC_FX_TUBE_ENABLE;
            f = (value != 0.0f) ? 1.0f : 0.0f;
            break;
        case CS_NOUN_TUBE_DRIVE: id = VC_FX_TUBE_DRIVE; break;
        case CS_NOUN_TUBE_TYPE:  id = VC_FX_TUBE_TYPE;  f = (float)(uint8_t)value; break;
        case CS_NOUN_TUBE_MIX:   id = VC_FX_TUBE_MIX;   break;
        case CS_NOUN_LIMITER:
            id = VC_DYN_LIMITER_ENABLE;
            addr = target;
            f = (value >= 0.5f) ? 1.0f : 0.0f;
            break;
        case CS_NOUN_LIMITER_THRESHOLD: id = VC_DYN_LIMITER_THRESHOLD; addr = target; break;
        case CS_NOUN_LIMITER_RELEASE:   id = VC_DYN_LIMITER_RELEASE;   addr = target; break;
        case CS_NOUN_LIMITER_LINK:
            id = VC_DYN_LIMITER_LINK_GROUP;
            addr = target;
            f = (float)(uint8_t)value;
            break;
#if PICO_RP2350
        // The handler rounds and clamps the enable and mode floats.
        case CS_NOUN_UPMIX:               id = VC_FX_UPMIX_ENABLE;        break;
        case CS_NOUN_UPMIX_CENTER_MODE:   id = VC_FX_UPMIX_CENTER_MODE;   break;
        case CS_NOUN_UPMIX_SURROUND_MODE: id = VC_FX_UPMIX_SURROUND_MODE; break;
        case CS_NOUN_UPMIX_STRENGTH:      id = VC_FX_UPMIX_STRENGTH;      break;
        case CS_NOUN_UPMIX_WIDTH:         id = VC_FX_UPMIX_CENTER_WIDTH;  break;
        case CS_NOUN_UPMIX_PRESENCE:      id = VC_FX_UPMIX_PRESENCE;      break;
#endif
        case CS_NOUN_PRESET_RELOAD:
            // Reload the active preset from flash, discarding unsaved live
            // edits; the same deferred, pipeline-safe path the PRESET noun
            // takes.  Device settings are untouched.
            id = VC_STORE_PRESET_LOAD;
            addr = preset_active();
            len = 0;
            break;
        case CS_NOUN_PRESET_SAVE:
            // Same deferred save a host issues.
            id = VC_STORE_PRESET_SAVE;
            addr = preset_active();
            len = 0;
            break;
        case CS_NOUN_PRESET_PREVIOUS:
            addr = preset_get_previous();
            if (addr == 0xFF) return true;   // no other preset has been active yet
            id = VC_STORE_PRESET_LOAD;
            len = 0;
            break;
        case CS_NOUN_PRESET:
            id = VC_STORE_PRESET_LOAD;
            addr = (uint16_t)value;
            len = 0;
            break;
        case CS_NOUN_OUTPUT_LATENCY:
            // Deferred to the main loop, which writes flash and restarts every
            // output together at the new target.
            id = VC_OUTPUT_LATENCY;
            u = (uint8_t)((int)value + 1);
            len = 1;
            break;
#ifdef DSPI_RADIO
        // No AVRCP channel answers VC_ERR_STATE: a press with no phone is dropped, not retried.
        case CS_NOUN_BT_PLAY: case CS_NOUN_BT_PAUSE: case CS_NOUN_BT_STOP:
        case CS_NOUN_BT_NEXT: case CS_NOUN_BT_PREV: case CS_NOUN_BT_PLAY_PAUSE:
            id = VC_RADIO_BT_REMOTE;
            u = (uint8_t)(noun - CS_NOUN_OUTPUT_LATENCY);
            len = 1;
            break;
        // Every write is a flash write with an output restart: a FOLLOW switch re-sends its position at
        // each boot, so an unchanged value sends nothing.
        case CS_NOUN_WIFI_ENABLE:
            u = (value >= 0.5f) ? 1 : 0;
            if ((cs_noun_get(noun, 0, 0) >= 0.5f) == (u != 0)) return true;
            id = VC_RADIO_WIFI_ENABLE;
            len = 1;
            break;
#if defined(DSPI_RADIO_AIRPLAY)
        case CS_NOUN_AIRPLAY_ENABLE: {
            // The row SET writes the auto switch too, so it carries the effective one unchanged.
            uint8_t row = cs_ap_row_effective();
            uint8_t on = (value >= 0.5f) ? CS_WL_ON : 0u;
            if ((row & CS_WL_ON) == on) return true;
            wl[0] = CS_WL_SRC_AIRPLAY;
            wl[1] = (uint8_t)((row & ~CS_WL_ON) | on);
            id = VC_RADIO_WL_SOURCES;
            len = 2;
            break;
        }
#endif
        case CS_NOUN_BT_ENABLE: {
            // Off clears the on bit alone. On with neither scan bit set adds both, as a host "on" does,
            // or no phone could find or reconnect to the sink.
            uint8_t cfg = cs_bt_cfg_effective();
            if (value >= 0.5f)
                u = (uint8_t)(cfg | BT_CFG_ON |
                    ((cfg & (BT_CFG_DISCOVERABLE | BT_CFG_CONNECTABLE)) ? 0u : BT_CFG_DISCOVERABLE | BT_CFG_CONNECTABLE));
            else
                u = (uint8_t)(cfg & ~BT_CFG_ON);
            if (u == cfg) return true;
            wl[0] = CS_WL_SRC_BT;
            wl[1] = u;
            id = VC_RADIO_WL_SOURCES;
            len = 2;
            break;
        }
#endif
        case CS_NOUN_CLIP:          id = VC_MEAS_CLIP_CLEAR;       len = 0; break;
        case CS_NOUN_DAC_MUTE_TEST: id = VC_OUTPUT_DAC_MUTE_TEST;  len = 0; break;
        case CS_NOUN_SIGGEN:
            id = (value >= 0.5f) ? VC_MEAS_SIGGEN_START : VC_MEAS_SIGGEN_STOP;
            len = 0;
            break;
        case CS_NOUN_FILTER_FREQ:
        case CS_NOUN_FILTER_GAIN:
        case CS_NOUN_FILTER_Q:
        case CS_NOUN_FILTER_TYPE:
            return cs_filter_rmw(noun, target, index, value) != VC_ERR_BUSY;
        case CS_NOUN_FILTER_BYPASS:
            // BUSY while another band write still waits for the main loop.
            id = VC_FILTER_BAND_BYPASS;
            addr = (uint16_t)((target << 8) | index);
            u = (value >= 0.5f) ? 1 : 0;
            len = 1;
            break;
        case CS_NOUN_MACRO:
            // Direct call, not a vendor command: the sequencer itself then
            // dispatches every step through the shared command surface.
            (void)control_surfaces_macro_fire((uint8_t)value);
            return true;
        case CS_NOUN_DISPLAY_PAGE:
            cs_display_select_page((uint8_t)value);
            return true;
        case CS_NOUN_DISPLAY_EDIT:
            cs_display_set_edit(value >= 0.5f);
            return true;
        case CS_NOUN_PAGE_VALUE:
            // Never dispatched directly; the engine routes it at the event
            // sources.  A stray dispatch is a safe no-op.
            return true;
        case CS_NOUN_OUTPUT_MUTE:
        case CS_NOUN_OUTPUT_ENABLE:
            id = (noun == CS_NOUN_OUTPUT_MUTE) ? VC_ROUTE_OUTPUT_MUTE : VC_ROUTE_OUTPUT_ENABLE;
            addr = target;
            u = (value >= 0.5f) ? 1 : 0;
            len = 1;
            break;
        case CS_NOUN_AUX:
        case CS_NOUN_AUX_LEVEL: {
            // Runtime-only values, but still routed through the command
            // surface so the host sees a GPIO-tagged NOTIFY_EVT_CS_AUX.  A write
            // during a revert is dropped, not retried: CS.AUX_* answers BUSY there.
            if (control_surfaces_busy()) return true;
            if (noun == CS_NOUN_AUX) {
                u = (value >= 0.5f) ? 1 : 0;
                return vc_set(CTRL_SOURCE_GPIO, VC_CS_AUX_STATE, target, &u, 1) != VC_ERR_BUSY;
            }
            float q = value * 256.0f + 0.5f;
            uint16_t lv = (q <= 0.0f) ? 0 : (q >= 25600.0f) ? 25600 : (uint16_t)q;
            uint8_t v[2] = { (uint8_t)(lv & 0xFF), (uint8_t)(lv >> 8) };
            return vc_set(CTRL_SOURCE_GPIO, VC_CS_AUX_LEVEL, target, v, 2) != VC_ERR_BUSY;
        }
        default:
            // u8 payload, no address (bool and enum nouns).
            len = 1;
            switch (noun) {
                case CS_NOUN_USER_MUTE:          id = VC_ROUTE_USER_MUTE;           break;
                case CS_NOUN_LOUDNESS:           id = VC_DYN_LOUDNESS_ENABLE;       break;
                case CS_NOUN_TONE:               id = VC_DYN_TONE_ENABLE;           break;
                case CS_NOUN_TONE_MODE:          id = VC_DYN_TONE_MODE;             break;
                case CS_NOUN_CROSSFEED:          id = VC_FX_CROSSFEED_ENABLE;       break;
                case CS_NOUN_LEVELLER:           id = VC_DYN_LEVELLER_ENABLE;       break;
                case CS_NOUN_INPUT_SOURCE:       id = VC_INPUT_SOURCE;              break;
                case CS_NOUN_EQ_BYPASS:          id = VC_FILTER_EQ_BYPASS;          break;
                case CS_NOUN_AUTOMATION_ARM:     id = VC_CS_AUTO_ARM;               break;
                case CS_NOUN_LG_SYNC:            id = VC_INPUT_LG_SOUND_SYNC_ENABLE; break;
                case CS_NOUN_CROSSFEED_PRESET:   id = VC_FX_CROSSFEED_PRESET;       break;
                case CS_NOUN_CROSSFEED_ITD:      id = VC_FX_CROSSFEED_ITD;          break;
                case CS_NOUN_LEVELLER_SPEED:     id = VC_DYN_LEVELLER_SPEED;        break;
                case CS_NOUN_LEVELLER_LOOKAHEAD: id = VC_DYN_LEVELLER_LOOKAHEAD;    break;
                case CS_NOUN_PSYBASS:            id = VC_FX_PSYBASS_ENABLE;         break;
                case CS_NOUN_SUBHARM:            id = VC_FX_SUBHARM_ENABLE;         break;
                case CS_NOUN_SUBHARM_SELECT:     id = VC_FX_SUBHARM_SELECT;         break;
                case CS_NOUN_SUBHARM_LINK:       id = VC_FX_SUBHARM_LINK;           break;
                case CS_NOUN_SUBHARM_SOLO:       id = VC_FX_SUBHARM_SOLO;           break;
                default:                         return true;   // read-only noun
            }
            break;
    }
    const void *payload = (len == 4) ? (const void *)&f : (len == 2) ? (const void *)wl
                        : (len == 1) ? (const void *)&u : NULL;
    return vc_set(CTRL_SOURCE_GPIO, id, addr, payload, len) != VC_ERR_BUSY;
}

// ---------------------------------------------------------------------------
// Target validation
// ---------------------------------------------------------------------------

uint16_t cs_noun_link_mates(uint8_t noun, uint8_t target, uint8_t index, bool *keep) {
    uint8_t setting, base = CH_OUT_1;
    *keep = false;
    switch (noun) {
        case CS_NOUN_PREAMP:       setting = LINK_S_GAIN;  base = 0; break;
        case CS_NOUN_OUTPUT_GAIN:  setting = LINK_S_GAIN;  break;
        case CS_NOUN_OUTPUT_MUTE:  setting = LINK_S_MUTE;  break;
        case CS_NOUN_OUTPUT_DELAY: setting = LINK_S_DELAY; break;
        case CS_NOUN_FILTER_FREQ:
        case CS_NOUN_FILTER_GAIN:
        case CS_NOUN_FILTER_Q:
        case CS_NOUN_FILTER_TYPE:
        case CS_NOUN_FILTER_BYPASS:
            setting = (index >= XOVER_BAND_BASE) ? LINK_S_XOVER : LINK_S_EQ;
            base = 0;
            break;
        default: return (uint16_t)(1u << target);
    }
    return (uint16_t)(links_members((uint8_t)(base + target), setting, index, keep) >> base);
}

// One channel (+ band for DSP_BAND nouns) of the mask check below.
uint8_t cs_noun_validate_target_ch(uint8_t noun, uint8_t ch, uint8_t index) {
    const CsNounDesc *nd = &cs_noun_table[noun];
    switch (nd->target_kind) {
        case CS_TARGET_INPUT_CH:
        case CS_TARGET_OUTPUT_CH:
        case CS_TARGET_DSP_CH:
            if (ch >= nd->target_count || index != 0)
                return CS_STATUS_INVALID_TARGET;
            return PIN_CONFIG_SUCCESS;
        case CS_TARGET_AUX: {
            // Strict: the slot must hold an aux output now (aux slots load
            // first at boot), and the level noun needs the PWM kind.
            if (ch >= nd->target_count || index != 0)
                return CS_STATUS_INVALID_TARGET;
            uint8_t t = control_surfaces_slot_type(ch);
            bool ok = (noun == CS_NOUN_AUX_LEVEL)
                    ? (t == CS_TYPE_AUX_PWM)
                    : (t == CS_TYPE_AUX_OUT || t == CS_TYPE_AUX_PWM);
            return ok ? PIN_CONFIG_SUCCESS : CS_STATUS_INVALID_AUX;
        }
        case CS_TARGET_DSP_BAND: {
            if (ch >= nd->target_count) return CS_STATUS_INVALID_TARGET;
            bool peq = (index < channel_band_counts[ch]);
            // Crossover bands exist on output channels only; the EQ handler
            // rejects them on inputs, so reject at bind time too.
            bool xover = (index >= XOVER_BAND_BASE &&
                          index < XOVER_BAND_BASE + MAX_XOVER_BANDS &&
                          ch >= CH_OUT_1);
            // Gain/Q/type only exist on PEQ bands; frequency and bypass also
            // apply to the crossover bands (a sub-crossover knob).
            if (noun == CS_NOUN_FILTER_FREQ || noun == CS_NOUN_FILTER_BYPASS)
                return (peq || xover) ? PIN_CONFIG_SUCCESS : CS_STATUS_INVALID_TARGET;
            return peq ? PIN_CONFIG_SUCCESS : CS_STATUS_INVALID_TARGET;
        }
        default:
            return CS_STATUS_INVALID_TARGET;
    }
}

uint8_t cs_noun_validate_targets(uint8_t noun, uint16_t targets, uint8_t index) {
    uint8_t kind = cs_noun_table[noun].target_kind;
    if (kind == CS_TARGET_NONE) {
        // Strict: untargeted nouns must carry zeros so a host bug is
        // caught at bind time, not silently ignored.
        return (targets == 0 && index == 0) ? PIN_CONFIG_SUCCESS : CS_STATUS_INVALID_TARGET;
    }
    if (targets == 0) return CS_STATUS_INVALID_TARGET;
    if (kind == CS_TARGET_AUX && cs_targets_multi(targets)) return CS_STATUS_INVALID_TARGET;
    for (uint32_t m = targets; m; m &= m - 1) {
        uint8_t st = cs_noun_validate_target_ch(noun, (uint8_t)__builtin_ctz(m), index);
        if (st != PIN_CONFIG_SUCCESS) return st;
    }
    return PIN_CONFIG_SUCCESS;
}
