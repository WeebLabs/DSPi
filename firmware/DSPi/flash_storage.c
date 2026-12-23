/*
 * flash_storage.c: the ten user presets. A slot is a full snapshot of the sound settings in its
 * own flash area; which slots exist, their names and every device-wide setting are records
 * (settings_records.h). Flash map: flash_layout.h.
 */

#include "flash_storage.h"
#include "config.h"
#include "audio_input.h"
#include "dsp_pipeline.h"
#include "crossover.h"
#include "usb_audio.h"
#include "crossfeed.h"
#include "core1_worker.h"     // core1_mode
#include "leveller.h"
#include "loudness.h"     // LOUDNESS_DEFAULT_OUTPUT_MASK
#include "lg_sound_sync.h"
#include "adat_output.h"     // adat_output_config_enabled/_pin/_set_config (RP2350)
#include "upmix.h"           // upmix_config + UPMIX_DEFAULT_* (RP2350 only)
#include "tube.h"            // tube_config + TUBE_DEFAULT_*
#include "spatial.h"         // spatial codec and defaults
#include "channel_links.h"
#include "tone.h"
#include "limiter.h"         // limiter_config + limiter_config_defaults
#include "ac3_config.h"      // ac3_config + defaults (slot V44)
#include "notify.h"
#include "vc_pins.h"         // pin_restore_apply: the restore paths' one pin check
#include "bulk_params.h"     // WireBulkParams offsets for user_mute notify
#include "crc32.h"
#include "flash_write.h"
#include "settings_records.h"
#include "transient_region.h"
#include "wiring_record.h"

#include "hardware/sync.h"

#include <string.h>
#include <math.h>    // powf(), isfinite() for master volume (db_to_linear() clamps at -60 dB)

// ============================================================================
// FLASH GEOMETRY
// ============================================================================

#define SLOT_ADDR(n)            ((const PresetSlot *)flash_read_ptr(SLOT_SECTOR_OFFSET(n)))

#define SLOT_MAGIC              0x44535033  // "DSP3"

// Current data version for preset slot contents.
//
//   V12: Per-channel preamp + master volume (struct grew)
//   V13: Input source + spdif_rx_pin (consumed V12 padding — same size)
//   V14: LG Sound Sync (consumed remaining padding — same size)
//   V15: User volume vol_index (consumed last padding byte — same size)
//   V16: Crossover bands appended (xover_recipes — struct grows). Older
//        versions retain their original on-disk size; the CRC validator
//        uses slot_data_size_for_version() to pick the right byte range
//        per stored version.
//   V17: I2S input pin + rate appended (i2s_rx_pin, i2s_input_rate;
//        struct grows by 2 bytes, same per-version CRC range mechanism
//        as V16).
//   V18: FilterType enum renumbered (first-order all-pass at 8, PEQ padding
//        9..31, crossover types shifted from 8..39 to 32..63). No struct
//        change — same on-disk size as V17. Pre-V18 slots are migrated on
//        load by remap_filter_type_pre_v18().
//   V19: First-order shelf PEQ types added (FILTER_LOWSHELF1=9,
//        FILTER_HIGHSHELF1=10). New enum values only; no struct change, no
//        renumber, no migration — same on-disk size as V17/V18.
//   V20: RP2350 8-channel USB input — matrix + preamp for inputs 2..7 (tail).
//   V21: Unified channel model — inputs are first-class channels (per-input PEQ
//        + metering, no "master"); NUM_CHANNELS grows (17 on RP2350); matrix +
//        preamp stored direct (all inputs inline).  Compatibility is broken
//        intentionally: ONLY V21 slots are accepted; pre-V21 slots fail
//        validation and load factory defaults (no migration).  The slot now
//        spans 2 flash sectors (SLOT_BYTES).
//   V22: I2S multichannel input appended (i2s_input_channels + i2s_rx_pin_ext[3];
//        struct grows by 4 bytes).  Backward-compatible tail-append: V21 slots
//        still load (the new fields default to unset) via the per-version CRC
//        range mechanism (slot_data_size_for_version).
//   V23: ADAT bulk output appended (adat_enabled + adat_pin; struct grows by 2
//        bytes).  Backward-compatible tail-append like V22: V21/V22 slots still
//        load (the new fields default to unset) via slot_data_size_for_version.
//   V24: Optional SPDIF inputs 2/3 appended (spdif_rx_enabled_ext +
//        spdif_rx_pin_ext[2]; struct grows by 3 bytes).  Backward-compatible
//        tail-append like V22/V23: older slots load with both extra inputs
//        disabled and their pins unset.
//   V25: Leveller channel masks appended (leveller_detector_mask +
//        leveller_apply_mask; struct grows by 2 bytes).  Backward-compatible
//        tail-append like V24: older slots load the all-channels default (0xFF).
//   V26: Loudness output mask appended (loudness_output_mask; struct grows by
//        2 bytes).  Backward-compatible tail-append like V25: older slots load
//        the all-outputs default (0xFFFF).
//   V27: Crossfeed output pair mask appended (crossfeed_output_pair_mask; struct
//        grows by 1 byte).  Backward-compatible tail-append like V26: older slots
//        load the pair-1-only default (0x01).
//   V28: I2S clock master/slave mode appended (i2s_clock_mode; struct grows by 1
//        byte).  Backward-compatible tail-append like V22..V27: older slots
//        still load via slot_data_size_for_version; the missing byte reads as 0
//        (= master), which is the correct default for older presets.
//   V29: I2S clock-pin mode + slave-pair BCK appended (i2s_clock_pin_mode +
//        i2s_bck_pin_slave; struct grows by 2 bytes).  Backward-compatible
//        tail-append like V22..V28: V21..V28 slots still load via
//        slot_data_size_for_version; the missing bytes read as 0 (= unified +
//        unset), the correct defaults for older presets.
//   V30: Linkwitz Transform per-band target Q appended (peq_qp_x512, Q*512;
//        struct grows by NUM_CHANNELS*MAX_BANDS*2 bytes).  Backward-compatible
//        tail-append like V22..V29: V21..V29 slots still load via
//        slot_data_size_for_version; the missing bytes read as 0 (= 0.707
//        default), the correct default for older presets.
//   V31: Psychoacoustic bass appended (psybass_enabled + reserved + output mask
//        + five floats; struct grows by 24 bytes).  Backward-compatible
//        tail-append like V22..V30: V21..V30 slots still load via
//        slot_data_size_for_version; older slots have no psybass data and load
//        the disabled/all-outputs defaults (see apply_slot_to_live).
//   V32: ADAT input config appended (adat_input_pin + adat_input_enabled +
//        adat_input_clock_mode; struct grows by 3 bytes).  Backward-compatible
//        tail-append like V22..V31: V21..V31 slots still load via
//        slot_data_size_for_version; older slots decode as disabled / pin unset
//        (0xFF) / master since wiring_from_slot gates the read on version >= 32.
//   V33: Stereo upmixer appended (upmix_enabled + center/surround modes +
//        reserved + ten floats; struct grows by 44 bytes; RP2350-only feature).
//        Backward-compatible tail-append like V22..V32: V21..V32 slots still load
//        via slot_data_size_for_version; older slots have no upmix data and load
//        the disabled defaults (apply is gated on version >= 33, RP2350 only).
//   V34: Upmixer presence bell claims the upmix reserved byte (int8, dB * 2;
//        struct size unchanged).  V33 slots always wrote 0 there, which decodes
//        as the 0 dB default, so V33 loads need no special handling.
//   V35: SPDIF input 4 pin appended (spdif_rx_pin4; struct grows by 1 byte).
//        Backward-compatible tail-append like V22..V33: V21..V34 slots still
//        load via slot_data_size_for_version and keep the device-level pin.
//        Input 4's enable bit is bit 2 of the existing V24 spdif_rx_enabled_ext
//        byte, which pre-V35 firmware masked to 0, so no gate is needed there.
//   V36: Subharmonic synthesizer appended (subharm_enabled + reserved + output
//        mask + three floats; struct grows by 16 bytes).  Backward-compatible
//        tail-append like V22..V35: V21..V35 slots still load via
//        slot_data_size_for_version; older slots have no subharm data and load
//        the disabled/all-outputs defaults (apply is gated on version >= 36).
//   V37: Subharmonic synthesizer third band, selectivity, ceiling and pair link
//        appended (four floats + mode + link + two reserved; struct grows by 20
//        bytes).  Backward-compatible tail-append like V22..V36: V21..V36 slots
//        still load via slot_data_size_for_version and take the SUBHARM_DEFAULT_*
//        values for the new fields (apply is gated on version >= 37).
//   V38: Tube preamp appended (four bytes + output mask + two reserved + nine
//        floats + one reserved float; struct grows by 48 bytes).  The output
//        stage carries a damping factor and a speaker resonance.  Tail-append
//        like V22..V37: older slots load via slot_data_size_for_version and
//        take the TUBE_DEFAULT_* values with the effect off (apply is gated on
//        version >= 38).
//   V39: Output limiter appended (per output: enabled, link group, threshold,
//        release; 10 bytes x NUM_OUTPUT_CHANNELS).  Tail-append like V22..V38:
//        older slots load with every limiter off at the defaults (apply is
//        gated on version >= 39).
//   V41: Input blocks.  The V24 spdif_rx_enabled_ext byte becomes input_blocks
//        (input_blocks_encode()); no size change.  V40 is never accepted: the
//        ac3-dts-decode branch wrote it before landing as V44.  Older slots map
//        their mask through input_blocks_from_legacy().
//   V42: Upmixer v2 appended (WireUpmixV2Params, 116 bytes: profile 0's sources,
//        active counts, back offset and routes, then profile 1 whole).  Older
//        slots with the upmixer on get routes from their matrix rows 0..4
//        (upmix_routes_from_v1(), spec 8.1); RP2350 only, zeros on RP2040.
//   V43: Stereo spatializer appended (WireSpatialParams, 32 bytes, both
//        platforms).  Older slots load the defaults with the stage off.
//   V44: AC-3 decode config appended (enabled, DRC mode, dialnorm mode; 3
//        bytes, both platforms).  Older slots load the defaults (apply is gated
//        on version >= 44 in apply_output_config_from_mode()).
//   V45: The last output (the sub) is gone, leaving 8/4 outputs and 4/2 pin outputs.
//        V21..V44 slots are rebuilt from PresetSlot_v44 by slot_from_v44() on load.
//        PWM output type (2) with a right pin and quality level per slot appended;
//        older slots take the left pin's partner and High, and never load as PWM.
//   V46: Channel links appended (ChannelLink x MAX_CHANNEL_LINKS, 288 bytes).  Older slots
//        get the IN1/IN2 link when those two inputs hold the same EQ and trim.
//   V47: Tone controls appended (WireToneParams, 16 bytes).  Older slots load the
//        defaults, which are flat.
#define SLOT_DATA_VERSION       47
// Oldest version in the current layout; V21..V44 are rebuilt by slot_from_v44().
#define SLOT_LAYOUT_VERSION     45

// ============================================================================
// ON-FLASH STRUCTURES
// ============================================================================

// Storage structure for matrix crosspoint (packed for flash)
typedef struct __attribute__((packed)) {
    uint8_t enabled;
    uint8_t phase_invert;
    uint8_t reserved[2];
    float gain_db;
} FlashMatrixCrosspoint;

// Storage structure for output channel (packed for flash)
typedef struct __attribute__((packed)) {
    uint8_t enabled;
    uint8_t mute;
    uint8_t reserved[2];
    float gain_db;
    float delay_ms;
} FlashOutputChannel;

// --- Preset Slot ---
// may_alias: preset_save() builds a slot in place in the byte-typed transient region.
typedef struct __attribute__((packed, may_alias)) {
    uint32_t magic;                          // SLOT_MAGIC
    uint16_t version;                        // Data format version (matches SLOT_DATA_VERSION)
    uint16_t slot_index;                     // Which slot this is (sanity check)
    uint32_t crc32;                          // CRC over data section

    // ====== DSP State  ======
    EqParamPacket filter_recipes[NUM_CHANNELS][MAX_BANDS];
    float preamp_db;
    uint8_t bypass;
    uint8_t padding[3];
    float delays_ms[NUM_CHANNELS];
    // Retired legacy per-channel gain/mute (V2): written as zero, ignored on load.
    float channel_gain_db[3];
    uint8_t channel_mute[3];
    uint8_t padding2;
    // Loudness (V3)
    uint8_t loudness_enabled;
    uint8_t loudness_treble_off;     // 1: bass shelf only.  Older slots hold 0 here (zeroed on save), so only 1 means off
    uint8_t padding3[2];
    float loudness_ref_spl;
    float loudness_intensity_pct;
    // Crossfeed (V4)
    uint8_t crossfeed_enabled;
    uint8_t crossfeed_preset;
    uint8_t crossfeed_itd_enabled;
    uint8_t padding4;
    float crossfeed_custom_fc;
    float crossfeed_custom_feed_db;
    // Matrix mixer — all inputs, direct (V21).
    FlashMatrixCrosspoint matrix_crosspoints[NUM_INPUT_CHANNELS][NUM_OUTPUT_CHANNELS];
    FlashOutputChannel matrix_outputs[NUM_OUTPUT_CHANNELS];
    // Pin configuration (V6) — always stored, conditionally loaded
    uint8_t output_pins[NUM_PIN_OUTPUTS];
    uint8_t pin_padding[8 - NUM_PIN_OUTPUTS];
    // Channel names (V8)
    char channel_names[NUM_CHANNELS][PRESET_NAME_LEN];
    // I2S output configuration (V9)
    uint8_t output_types[4];     // Per-slot type: 0=S/PDIF, 1=I2S (padded to 4)
    uint8_t i2s_bck_pin;         // BCK GPIO; LRCLK = BCK + 1
    uint8_t i2s_mck_pin;         // MCK GPIO
    uint8_t i2s_mck_enabled;     // MCK on/off (0 or 1)
    uint8_t i2s_mck_multiplier;  // MCK = multiplier × Fs (128 or 256)
    // Volume Leveller (V10)
    uint8_t leveller_enabled;
    uint8_t leveller_speed;
    uint8_t leveller_lookahead;
    uint8_t leveller_padding;
    float   leveller_amount;
    float   leveller_max_gain_db;
    float   leveller_gate_threshold_db;
    // Per-channel preamp + Master volume — all inputs, direct (V21).
    float   preamp_db_per_ch[NUM_INPUT_CHANNELS];  // Per-input-channel preamp (dB)
    float   master_volume_db;                       // Device master volume (-128 mute, -127..0 dB)
    // Input source selection (V13) + SPDIF RX pin
    //
    // spdif_rx_pin claims one of V13's three padding bytes without changing
    // the slot struct size, so existing V13 slots remain CRC-valid: their
    // padding bytes were zero-initialised by collect_live_state's memset
    // (line ~484), and apply_slot_to_live treats spdif_rx_pin == 0 as
    // invalid and falls through to the live default — same effect as if
    // the byte never existed. Forward saves write the live pin and the
    // CRC is recomputed at save time.
    uint8_t input_source;            // InputSource enum (0=USB, 1=SPDIF)
    uint8_t spdif_rx_pin;            // SPDIF RX GPIO (0 = absent → use default)
    // LG Sound Sync per-preset toggle (V14).  Claims one of V13's two
    // padding bytes WITHOUT changing the slot struct size, so existing
    // V13 slots remain CRC-valid: their padding bytes were zero-initialised
    // by collect_live_state's memset, and apply_slot_to_live() gates the
    // read on `slot->version >= 14` so pre-V14 reads ignore this byte
    // entirely and fall through to LG_SOUND_SYNC_DEFAULT_ENABLED.  This
    // mirrors the V12→V13 trick where `spdif_rx_pin` consumed one of V12's
    // padding bytes — the established pattern for adding bytes without
    // breaking CRC compatibility on already-saved user presets.
    uint8_t lg_sound_sync_enabled;
    // User volume vol_index (V15).  Claims V14's last padding byte using
    // the same trick as lg_sound_sync_enabled — pre-V15 slots have it
    // zero-initialised, and apply_slot_to_live gates the read on
    // `slot->version >= 15` so pre-V15 loads do NOT touch user volume
    // (preserving the listening level the user had set, rather than
    // surprise-muting on legacy preset load).  Stored as vol_index
    // (range [0, CENTER_VOLUME_INDEX]) rather than float dB because the
    // audio path quantizes to integer dB anyway (apply_vol_index_to_audio
    // truncates the 8-bit fractional part of audio_state.volume), so
    // single-byte storage is lossless for the actual audio behavior; the
    // fractional dB that Windows uses for UAC1 GET_CUR roundtrip is
    // rebuilt from the index at load time.
    uint8_t user_vol_index;

    // Crossover bands (V16+).  Stored with the same EqParamPacket shape as
    // PEQ; `band` MUST be the wire band index (XOVER_BAND_BASE + i) for every
    // entry, because live-edit dispatch (main.c::eq_update_pending) routes
    // by the recipe's `band` field.  apply_slot_to_live() re-normalizes on
    // load defensively.  See Documentation/Features/crossover_filters_spec.md.
    EqParamPacket xover_recipes[NUM_CHANNELS][MAX_XOVER_BANDS];

    // I2S input (V17+, struct grows by 2 bytes).  Same unset semantics as
    // spdif_rx_pin: i2s_rx_pin == 0 means "absent, use the live default".
    // i2s_input_rate uses the wire encoding (0=44100, 1=48000, 2=96000)
    // and is gated on version >= 17 in wiring_from_slot(), so the
    // missing-field case never decodes a bogus 44.1 kHz from a zero byte.
    uint8_t i2s_rx_pin;
    uint8_t i2s_input_rate;

    // I2S multichannel input (V22+, struct grows by 4 bytes).  Same 0 = unset
    // semantics as i2s_rx_pin; gated on version >= 22 in wiring_from_slot()
    // so pre-V22 slots never decode these as configured.
    uint8_t i2s_input_channels;      // 2/4/6/8 (0 = unset → device/live default)
    uint8_t i2s_rx_pin_ext[3];       // I2S RX data GPIOs, stereo pairs 1..3 (0 = unset)

    // ADAT bulk output (V23+, struct grows by 2 bytes).  Same 0 = unset
    // semantics as i2s_rx_pin for adat_pin; gated on version >= 23 in
    // wiring_from_slot() so pre-V23 slots never decode these as configured.
    // Fields are always stored (both platforms); RP2040 ignores them on apply.
    uint8_t adat_enabled;            // 0/1 configured ADAT enable
    uint8_t adat_pin;                // ADAT data GPIO (0 = unset → PICO_ADAT_PIN)

    // Optional SPDIF inputs 2/3 (V24+). The pins use 0 = unset. SPDIF 4's pin is
    // the V35 tail byte (this array is mid-struct and cannot grow).
    uint8_t input_blocks;            // V41+: input_blocks_encode(); V24..V39: SPDIF 2/3/4 mask
    uint8_t spdif_rx_pin_ext[2];     // SPDIF RX 2/3 GPIOs (0 = unset; defaults 20/21)

    // Leveller channel masks (V25+, struct grows by 2 bytes).  Gated on
    // version >= 25 in apply_slot_to_live(); older slots load the
    // all-channels default (0xFF).
    uint8_t leveller_detector_mask;
    uint8_t leveller_apply_mask;

    // Loudness output mask (V26+, struct grows by 2 bytes).  Gated on
    // version >= 26 in apply_slot_to_live(); older slots load the
    // all-outputs default (0xFFFF).
    uint16_t loudness_output_mask;

    // Crossfeed output pair mask (V27+, struct grows by 1 byte).  Gated on
    // version >= 27 in apply_slot_to_live(); older slots load the
    // pair-1-only default (0x01).
    uint8_t crossfeed_output_pair_mask;

    // I2S clock master/slave mode (V28+, struct grows by 1 byte).  Plain 0/1
    // (0=master, 1=slave); no +1 sentinel is needed because 0 (master) is the
    // correct default for a missing/zero-filled byte in pre-V28 slots.  Gated on
    // version >= 28 in wiring_from_slot() so older slots leave it at master.
    uint8_t i2s_clock_mode;          // 0=master, 1=slave

    // I2S clock-pin mode + slave-pair BCK (V29+, struct grows by 2 bytes).
    // i2s_clock_pin_mode is plain 0/1 (0=unified, 1=split); 0 (unified) is the
    // correct default for a missing/zero-filled byte, so no sentinel is needed.
    // i2s_bck_pin_slave uses the same 0 = unset convention as i2s_rx_pin
    // (falls back to the device baseline / PICO_I2S_BCK_PIN_SLAVE).  Both are
    // gated on version >= 29 in wiring_from_slot() so older slots leave the
    // live clock-pin mode untouched.
    uint8_t i2s_clock_pin_mode;      // 0=unified, 1=split
    uint8_t i2s_bck_pin_slave;       // slave-mode BCK GPIO (0 = unset → default)

    // Linkwitz Transform per-band target Q (V30+, struct grows by
    // NUM_CHANNELS*MAX_BANDS*2 bytes).  Stored as Q*512; 0 selects the 0.707
    // default.  Gated on version >= 30 in apply_slot_to_live(); older slots
    // have no qp data and load all-zero (= 0.707 default) for every band.
    uint16_t peq_qp_x512[NUM_CHANNELS][MAX_BANDS];

    // V31: psychoacoustic bass (one global config + output mask; see psybass.h)
    uint8_t  psybass_enabled;
    uint8_t  psybass_reserved;
    uint16_t psybass_output_mask;
    float    psybass_cutoff_hz;
    float    psybass_harmonics_db;
    float    psybass_drive_db;
    float    psybass_character_pct;
    float    psybass_original_db;

    // ADAT input (V32+, struct grows by 3 bytes).  Raw values: adat_input_pin
    // 0xFF = unset; adat_input_enabled 0/1; adat_input_clock_mode 0=master,
    // 1=slave.  Gated on version >= 32 in wiring_from_slot() so older slots
    // decode as disabled / pin unset / master (a zero-filled adat_input_pin
    // would misread as GPIO 0, hence the version gate rather than a 0 sentinel).
    // Fields are always stored (both platforms); RP2040 keeps them for
    // round-trips but never selects the source.
    uint8_t adat_input_pin;          // 0xFF = unset
    uint8_t adat_input_enabled;      // 0/1
    uint8_t adat_input_clock_mode;   // 0=master, 1=slave

    // Stereo upmixer (V33+, struct grows by 44 bytes; RP2350-only feature; see
    // upmix.h).  Layout mirrors UpmixConfigPacket: 4 bytes of flags/modes then
    // ten floats.  Fields are always stored (both platforms) for layout
    // uniformity; RP2040 writes zeros and never applies them.  Gated on version
    // >= 33 in apply_slot_to_live() so older slots load the disabled defaults.
    uint8_t upmix_enabled;           // 0/1
    uint8_t upmix_center_mode;       // UPMIX_CENTER_* (0..2; OFF = 2 added
                                     // without a layout change, so firmware
                                     // predating it clamps the byte to the
                                     // ADAPTIVE default rather than misreading)
    uint8_t upmix_surround_mode;     // UPMIX_SURROUND_* (0..2)
    int8_t  upmix_presence_q1;       // V34+: presence bell dB * 2 (was reserved,
                                     // always 0 in V33 slots = 0 dB default)
    float   upmix_strength_pct;
    float   upmix_center_width_pct;
    float   upmix_corr_threshold_pct;
    float   upmix_attack_ms;
    float   upmix_release_ms;
    float   upmix_detector_hpf_hz;
    float   upmix_surround_delay_ms;
    float   upmix_surround_hpf_hz;
    float   upmix_surround_lpf_hz;
    float   upmix_decorr_pct;

    // SPDIF input 4 GPIO (V35+, struct grows by 1 byte).  Same 0 = unset
    // semantics as spdif_rx_pin_ext[]; gated on version >= 35 in
    // wiring_from_slot() so older slots keep the device-level baseline.
    uint8_t spdif_rx_pin4;

    // V36: subharmonic synthesizer (one global config + output mask; see
    // subharm.h).  Gated on version >= 36 in apply_slot_to_live().
    uint8_t  subharm_enabled;
    uint8_t  subharm_reserved;
    uint16_t subharm_output_mask;
    float    subharm_low_db;
    float    subharm_high_db;
    float    subharm_boost_db;

    // V37: subharm third band, selectivity, sub ceiling and pair link.  Gated
    // on version >= 37 in apply_slot_to_live().  `solo` is runtime-only and
    // deliberately absent, so no stored slot can boot into monitoring mode.
    float    subharm_top_db;
    float    subharm_select_depth;
    float    subharm_select_hold_ms;
    float    subharm_ceiling_db;
    uint8_t  subharm_select_mode;
    uint8_t  subharm_link_pairs;
    uint8_t  subharm_reserved2[2];

    // V38: tube preamp (one global config + output mask; see tube.h).  Layout
    // mirrors WireTubeParams.  Gated on version >= 38 in apply_slot_to_live();
    // the stored character fields are restored verbatim, never re-derived from
    // the tube_type row, so a preset keeps its voicing across firmware.
    uint8_t  tube_enabled;
    uint8_t  tube_type;
    uint8_t  tube_rectifier;
    uint8_t  tube_xfmr_enabled;
    uint16_t tube_output_mask;
    uint8_t  tube_reserved[2];
    float    tube_drive_db;
    float    tube_bias_pct;
    float    tube_asym_db;
    float    tube_hardness_pct;
    float    tube_sag_pct;
    float    tube_xfmr_damping;
    float    tube_xfmr_res_hz;
    float    tube_mix_pct;
    float    tube_trim_db;
    float    tube_reserved_f;

    // V39: output limiter, one entry per output (see limiter.h).  Gated on
    // version >= 39 in apply_output_config_from_mode(); values are sanitized on apply.
    uint8_t  limiter_enabled[NUM_OUTPUT_CHANNELS];
    uint8_t  limiter_link_group[NUM_OUTPUT_CHANNELS];
    float    limiter_threshold_db[NUM_OUTPUT_CHANNELS];
    float    limiter_release_ms[NUM_OUTPUT_CHANNELS];

    // V42: upmixer v2, same layout as the wire section.  Gated on version >= 42.
    WireUpmixV2Params upmix_v2;

    // V43: stereo spatializer, same layout as the wire section.  Gated on version >= 43.
    WireSpatialParams spatial;

    // V44: AC-3 decode config (see ac3_config.h).  Gated on version >= 44 in
    // apply_output_config_from_mode(); out-of-range values take the defaults.
    uint8_t  ac3_enabled;
    uint8_t  ac3_drc_mode;
    uint8_t  ac3_dialnorm_mode;

    // V45: PWM right pin and quality level per output slot, stored for every type.
    // Gated on version >= 45 in wiring_from_slot().
    uint8_t  output_pins_r[NUM_PIN_OUTPUTS];
    uint8_t  output_pwm_levels[NUM_PIN_OUTPUTS];

    // V46: channel links (see channel_links.h).  Gated on version >= 46 in
    // apply_slot_to_live(); links_load() drops entries that do not hold together.
    ChannelLink channel_links[MAX_CHANNEL_LINKS];

    // V47: tone controls, same layout as the wire section.  Gated on version >= 47.
    WireToneParams tone;
} PresetSlot;

// The whole slot must fit its 2-sector (8 KB) flash allocation.
_Static_assert(sizeof(PresetSlot) <= SLOT_BYTES,
               "PresetSlot must fit within its 2-sector flash allocation");

// Frozen V21..V44 slot layout: one more output (the removed sub) on every
// output-dimensioned array, plus its pin entry.  Read only by slot_from_v44().
#if PICO_RP2350
#define V44_NUM_INPUTS   8
#define V44_NUM_OUTPUTS  9
#define V44_NUM_PINS     5
#else
#define V44_NUM_INPUTS   2
#define V44_NUM_OUTPUTS  5
#define V44_NUM_PINS     3
#endif
#define V44_NUM_CHANNELS (V44_NUM_INPUTS + V44_NUM_OUTPUTS)
_Static_assert(V44_NUM_INPUTS == NUM_INPUT_CHANNELS &&
               V44_NUM_OUTPUTS == NUM_OUTPUT_CHANNELS + 1 &&
               V44_NUM_PINS == NUM_PIN_OUTPUTS + 1,
               "slot_from_v44() drops exactly the last output and pin");

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t slot_index;
    uint32_t crc32;
    EqParamPacket filter_recipes[V44_NUM_CHANNELS][MAX_BANDS];
    float preamp_db;
    uint8_t bypass;
    uint8_t padding[3];
    float delays_ms[V44_NUM_CHANNELS];
    float channel_gain_db[3];
    uint8_t channel_mute[3];
    uint8_t padding2;
    uint8_t loudness_enabled;
    uint8_t padding3[3];
    float loudness_ref_spl;
    float loudness_intensity_pct;
    uint8_t crossfeed_enabled;
    uint8_t crossfeed_preset;
    uint8_t crossfeed_itd_enabled;
    uint8_t padding4;
    float crossfeed_custom_fc;
    float crossfeed_custom_feed_db;
    FlashMatrixCrosspoint matrix_crosspoints[V44_NUM_INPUTS][V44_NUM_OUTPUTS];
    FlashOutputChannel matrix_outputs[V44_NUM_OUTPUTS];
    uint8_t output_pins[V44_NUM_PINS];
    uint8_t pin_padding[8 - V44_NUM_PINS];
    char channel_names[V44_NUM_CHANNELS][PRESET_NAME_LEN];
    uint8_t output_types[4];
    uint8_t i2s_bck_pin;
    uint8_t i2s_mck_pin;
    uint8_t i2s_mck_enabled;
    uint8_t i2s_mck_multiplier;
    uint8_t leveller_enabled;
    uint8_t leveller_speed;
    uint8_t leveller_lookahead;
    uint8_t leveller_padding;
    float   leveller_amount;
    float   leveller_max_gain_db;
    float   leveller_gate_threshold_db;
    float   preamp_db_per_ch[V44_NUM_INPUTS];
    float   master_volume_db;
    uint8_t input_source;
    uint8_t spdif_rx_pin;
    uint8_t lg_sound_sync_enabled;
    uint8_t user_vol_index;
    EqParamPacket xover_recipes[V44_NUM_CHANNELS][MAX_XOVER_BANDS];
    uint8_t i2s_rx_pin;
    uint8_t i2s_input_rate;
    uint8_t i2s_input_channels;
    uint8_t i2s_rx_pin_ext[3];
    uint8_t adat_enabled;
    uint8_t adat_pin;
    uint8_t input_blocks;
    uint8_t spdif_rx_pin_ext[2];
    uint8_t leveller_detector_mask;
    uint8_t leveller_apply_mask;
    uint16_t loudness_output_mask;
    uint8_t crossfeed_output_pair_mask;
    uint8_t i2s_clock_mode;
    uint8_t i2s_clock_pin_mode;
    uint8_t i2s_bck_pin_slave;
    uint16_t peq_qp_x512[V44_NUM_CHANNELS][MAX_BANDS];
    uint8_t  psybass_enabled;
    uint8_t  psybass_reserved;
    uint16_t psybass_output_mask;
    float    psybass_cutoff_hz;
    float    psybass_harmonics_db;
    float    psybass_drive_db;
    float    psybass_character_pct;
    float    psybass_original_db;
    uint8_t adat_input_pin;
    uint8_t adat_input_enabled;
    uint8_t adat_input_clock_mode;
    uint8_t upmix_enabled;
    uint8_t upmix_center_mode;
    uint8_t upmix_surround_mode;
    int8_t  upmix_presence_q1;
    float   upmix_strength_pct;
    float   upmix_center_width_pct;
    float   upmix_corr_threshold_pct;
    float   upmix_attack_ms;
    float   upmix_release_ms;
    float   upmix_detector_hpf_hz;
    float   upmix_surround_delay_ms;
    float   upmix_surround_hpf_hz;
    float   upmix_surround_lpf_hz;
    float   upmix_decorr_pct;
    uint8_t spdif_rx_pin4;
    uint8_t  subharm_enabled;
    uint8_t  subharm_reserved;
    uint16_t subharm_output_mask;
    float    subharm_low_db;
    float    subharm_high_db;
    float    subharm_boost_db;
    float    subharm_top_db;
    float    subharm_select_depth;
    float    subharm_select_hold_ms;
    float    subharm_ceiling_db;
    uint8_t  subharm_select_mode;
    uint8_t  subharm_link_pairs;
    uint8_t  subharm_reserved2[2];
    uint8_t  tube_enabled;
    uint8_t  tube_type;
    uint8_t  tube_rectifier;
    uint8_t  tube_xfmr_enabled;
    uint16_t tube_output_mask;
    uint8_t  tube_reserved[2];
    float    tube_drive_db;
    float    tube_bias_pct;
    float    tube_asym_db;
    float    tube_hardness_pct;
    float    tube_sag_pct;
    float    tube_xfmr_damping;
    float    tube_xfmr_res_hz;
    float    tube_mix_pct;
    float    tube_trim_db;
    float    tube_reserved_f;
    uint8_t  limiter_enabled[V44_NUM_OUTPUTS];
    uint8_t  limiter_link_group[V44_NUM_OUTPUTS];
    float    limiter_threshold_db[V44_NUM_OUTPUTS];
    float    limiter_release_ms[V44_NUM_OUTPUTS];
    WireUpmixV2Params upmix_v2;
    WireSpatialParams spatial;
    uint8_t  ac3_enabled;
    uint8_t  ac3_drc_mode;
    uint8_t  ac3_dialnorm_mode;
} PresetSlot_v44;

// Pins the on-flash V44 geometry; a change here misreads every saved preset.
#if PICO_RP2350
_Static_assert(sizeof(PresetSlot_v44) == 6604, "V44 slot geometry is frozen");
#else
_Static_assert(sizeof(PresetSlot_v44) == 2836, "V44 slot geometry is frozen");
#endif

// slot_from_v44() copies the fixed-size fields between the dimensioned arrays
// as runs [a, b); each run must have the same length in both layouts.
#define SLOT_RUN_LEN(T, a, b)  (offsetof(T, b) - offsetof(T, a))
#define SLOT_RUN_MATCHES(a, b) (SLOT_RUN_LEN(PresetSlot, a, b) == SLOT_RUN_LEN(PresetSlot_v44, a, b))
_Static_assert(SLOT_RUN_MATCHES(magic, filter_recipes) &&
               SLOT_RUN_MATCHES(preamp_db, delays_ms) &&
               SLOT_RUN_MATCHES(channel_gain_db, matrix_crosspoints) &&
               SLOT_RUN_MATCHES(output_types, xover_recipes) &&
               SLOT_RUN_MATCHES(i2s_rx_pin, peq_qp_x512) &&
               SLOT_RUN_MATCHES(psybass_enabled, limiter_enabled) &&
               sizeof(PresetSlot_v44) - offsetof(PresetSlot_v44, upmix_v2) ==
                   offsetof(PresetSlot, ac3_dialnorm_mode) + 1 - offsetof(PresetSlot, upmix_v2),
               "V44 and current slots must agree outside the output-dimensioned arrays");

// ============================================================================
// EXTERNAL VARIABLES (defined in usb_audio.c / dsp_pipeline.c)
// ============================================================================

extern volatile float global_preamp_db[NUM_INPUT_CHANNELS];
extern volatile int32_t global_preamp_mul[NUM_INPUT_CHANNELS];
extern volatile float global_preamp_linear[NUM_INPUT_CHANNELS];
extern volatile float master_volume_db;
// Defined in usb_audio.c — clamps, emits v1/v2 host notifications.
extern void update_master_volume(float db);
extern volatile bool loudness_enabled;
extern volatile float loudness_ref_spl;
extern volatile float loudness_intensity_pct;
extern volatile bool loudness_treble_enabled;
extern volatile bool loudness_recompute_pending;
extern volatile uint16_t loudness_output_mask;
extern volatile CrossfeedConfig crossfeed_config;
extern volatile bool crossfeed_update_pending;
extern volatile LevellerConfig leveller_config;
extern volatile bool leveller_update_pending;
extern volatile bool leveller_reset_pending;
extern MatrixMixer matrix_mixer;
extern uint8_t output_pins[NUM_PIN_OUTPUTS];
// Physical IO config live globals (defined in usb_audio.c; spdif_rx_pin and
// active_input_source come from audio_input.h).  Owned by the output_config_mode
// mechanism below.
extern uint8_t  output_types[];
extern uint8_t  i2s_bck_pin;
extern uint8_t  i2s_mck_pin;
extern bool     i2s_mck_enabled;
extern uint16_t i2s_mck_multiplier;
extern char channel_names[NUM_CHANNELS][PRESET_NAME_LEN];

// ============================================================================
// MODULE STATE
// ============================================================================

// Audio mute flag for glitch-free preset switching
volatile bool preset_loading = false;
volatile uint32_t preset_mute_counter = 0;

static void apply_factory_defaults(void);
// Defined with validate_slot(): a save and a load must cover the same bytes.
static size_t slot_data_size_for_version(uint16_t version);

// ============================================================================
// dB-TO-LINEAR CONVERSION (no powf dependency in flash context)
// ============================================================================

// Compute 10^(db/20).  An earlier 4-term Taylor approximation here was
// catastrophically wrong beyond ~±10 dB (at -60 dB it returned ~58 instead
// of 0.001, producing loud/distorted output after preset load with any
// deeply-negative gain — see preamp/gain/matrix paths below).  powf is fine:
// this function runs from flash after XIP is up, no RAM-residency constraint.
static float db_to_linear(float db) {
    if (db <= -120.0f) return 0.0f;
    if (db >=  +80.0f) db = 80.0f;
    return powf(10.0f, db / 20.0f);
}

// preset_save() builds a slot in the flash stage.
_Static_assert(sizeof(PresetSlot) <= FLASH_STAGE_BYTES && sizeof(PresetSlot) <= SLOT_BYTES,
               "a slot must fit the stage and its flash area");

// ============================================================================
// WIRING, LIMITER AND AC-3 SOURCE
// ============================================================================
//
// output_config_mode says where the wiring, the output limiter and the AC-3 options come from:
// the preset (WITH_PRESET) or the device's own records (INDEPENDENT).  The input source is
// always the preset's.

// A slot's wiring.  What it predates, or stores as unset, comes from the device's record.
static void wiring_from_slot(const PresetSlot *slot, WiringRecord *cfg) {
    settings_get(REC_WIRING, cfg);
    for (int i = 0; i < NUM_PIN_OUTPUTS; i++) cfg->output_pins[i] = slot->output_pins[i];
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) cfg->output_types[i] = slot->output_types[i];
    cfg->i2s_bck_pin        = slot->i2s_bck_pin;
    cfg->i2s_mck_pin        = slot->i2s_mck_pin;
    cfg->i2s_mck_enabled    = slot->i2s_mck_enabled ? 1 : 0;
    cfg->i2s_mck_multiplier = (slot->i2s_mck_multiplier == 1) ? 1 : 0;
    if (slot->spdif_rx_pin != 0) cfg->spdif_rx_pin = slot->spdif_rx_pin;
    if (slot->i2s_rx_pin != 0) cfg->i2s_rx_pin = slot->i2s_rx_pin;
    cfg->i2s_input_rate_p1 = (uint8_t)(slot->i2s_input_rate + 1);

    if (slot->version >= 22) {
        if (slot->i2s_input_channels != 0) cfg->i2s_input_channels = slot->i2s_input_channels;
        for (int p = 0; p < 3; p++)
            if (slot->i2s_rx_pin_ext[p] != 0) cfg->i2s_rx_pin_ext[p] = slot->i2s_rx_pin_ext[p];
    }
    if (slot->version >= 23) {
        cfg->adat_enabled = slot->adat_enabled ? 1 : 0;
        if (slot->adat_pin != 0) cfg->adat_pin = slot->adat_pin;
    }
    if (slot->version >= 24) {
        cfg->input_blocks = slot->version >= 41 ? slot->input_blocks
                                                : input_blocks_from_legacy(slot->input_blocks);
        for (int i = 0; i < 2; i++)
            if (slot->spdif_rx_pin_ext[i] != 0) cfg->spdif_rx_pin_ext[i] = slot->spdif_rx_pin_ext[i];
    }
    if (slot->version >= 28 && slot->i2s_clock_mode <= 1) cfg->i2s_clock_mode = slot->i2s_clock_mode;
    if (slot->version >= 29) {
        if (slot->i2s_clock_pin_mode <= 1) cfg->i2s_clock_pin_mode = slot->i2s_clock_pin_mode;
        if (slot->i2s_bck_pin_slave != 0) cfg->i2s_bck_pin_slave = slot->i2s_bck_pin_slave;
    }
    if (slot->version >= 32) {
        cfg->adat_input_enabled = slot->adat_input_enabled ? 1 : 0;
        if (slot->adat_input_clock_mode <= 1) cfg->adat_input_clock_mode = slot->adat_input_clock_mode;
        if (slot->adat_input_pin != 0xFF) cfg->adat_input_pin = slot->adat_input_pin;
    }
    if (slot->version >= 35 && slot->spdif_rx_pin4 != 0) cfg->spdif_rx_pin4 = slot->spdif_rx_pin4;

    // Slots before V45 predate PWM: partner pins, the default level, and never that type.
    for (int i = 0; i < NUM_PIN_OUTPUTS; i++) {
        bool pwm = slot->version >= 45;
        cfg->output_pins_r[i] = pwm ? slot->output_pins_r[i] : pin_pwm_partner(cfg->output_pins[i], 0xFF);
        cfg->output_pwm_levels[i] = pwm ? slot->output_pwm_levels[i] : OUTPUT_PWM_LEVEL_DEFAULT;
        if (!pwm && cfg->output_types[i] == OUTPUT_TYPE_PWM) cfg->output_types[i] = OUTPUT_TYPE_SPDIF;
    }
    wiring_check(cfg);
}

static void limiter_from_slot(const PresetSlot *slot) {
    for (int k = 0; k < NUM_OUTPUT_CHANNELS; k++) {
        limiter_config[k].enabled      = (slot->limiter_enabled[k] != 0);
        limiter_config[k].link_group   = slot->limiter_link_group[k];
        limiter_config[k].threshold_db = slot->limiter_threshold_db[k];
        limiter_config[k].release_ms   = slot->limiter_release_ms[k];
    }
}

static void limiter_from_record(void) {
    WireLimiterOutput rec[NUM_OUTPUT_CHANNELS];
    settings_get(REC_LIMITER, rec);
    for (int k = 0; k < NUM_OUTPUT_CHANNELS; k++) {
        limiter_config[k].enabled      = (rec[k].enabled != 0);
        limiter_config[k].link_group   = rec[k].link_group;
        limiter_config[k].threshold_db = rec[k].threshold_db;
        limiter_config[k].release_ms   = rec[k].release_ms;
    }
}

static void ac3_from_slot(const PresetSlot *slot) {
    Ac3Config c = { slot->ac3_enabled, slot->ac3_drc_mode, slot->ac3_dialnorm_mode };
    ac3_config_sanitize(&c);
    ac3_config = c;
}

// Re-derive the live physical IO config for a preset *context* change — the
// exact analog of apply_master_volume_from_mode().  IO is sourced ONLY here;
// apply_slot_to_live() / apply_factory_defaults() no longer touch it.
//
//   WITH_PRESET: IO travels with the preset.  A configured slot supplies it; an
//     empty/factory-default context (slot_or_null == NULL) gets firmware
//     defaults — exactly as EQ resets to flat.
//   INDEPENDENT: IO is device-global.  Only a BOOT restore re-applies the
//     device's records; runtime context changes leave the live IO untouched, so
//     loading a preset never re-wires outputs.
//
// `slot_or_null` is the loaded slot, or NULL for an empty/factory context.
// `is_boot` is true only on the power-on restore path.
static void apply_output_config_from_mode(const PresetSlot *slot_or_null, bool is_boot) {
    WiringRecord cfg;
    const uint8_t pin_flags = is_boot ? PIN_VALIDATE_BOOT : 0;
    if (device_settings.index.output_config_mode == OUTPUT_CONFIG_MODE_WITH_PRESET) {
        if (slot_or_null) wiring_from_slot(slot_or_null, &cfg);
        else              wiring_defaults(&cfg);
        wiring_apply(&cfg, pin_flags);
        // Slots before V39 carry no limiter: every output off at the defaults.
        if (slot_or_null && slot_or_null->version >= 39) limiter_from_slot(slot_or_null);
        else                                             limiter_config_defaults();
        limiter_update_pending = true;
        // Slots before V44 carry no AC-3 config: the defaults.
        if (slot_or_null && slot_or_null->version >= 44) ac3_from_slot(slot_or_null);
        else                                             ac3_config_defaults(&ac3_config);
    } else if (is_boot) {
        settings_get(REC_WIRING, &cfg);
        wiring_apply(&cfg, pin_flags);
        limiter_from_record();
        limiter_update_pending = true;
        settings_get(REC_AC3, &ac3_config);
    } else {
        // INDEPENDENT + runtime: live IO and limiter survive, but the preset's
        // input source still has to claim its pins.
        PinConfig pc;
        PinValidateResult res;
        pin_config_capture(&pc);
        if (input_source_change_pending) pc.input_source = pending_input_source;
        if (i2s_clock_mode_change_pending) pc.clock_mode = pending_i2s_clock_mode;
        pin_config_admit_source(&pc, pc.input_source);
        pin_restore_apply(&pc, PIN_VALIDATE_FIXED_PINS, &res);
    }
}

// ============================================================================
// COLLECT / APPLY DSP STATE
// ============================================================================

// Snapshot the current live DSP state into a PresetSlot structure.
static void collect_live_state(PresetSlot *slot, uint8_t slot_index) {
    memset(slot, 0, sizeof(*slot));

    slot->magic = SLOT_MAGIC;
    slot->version = SLOT_DATA_VERSION;
    slot->slot_index = slot_index;

    // EQ
    memcpy(slot->filter_recipes, (void *)filter_recipes, sizeof(slot->filter_recipes));

    // Preamp — legacy field stores channel 0 for backward compat
    slot->preamp_db = global_preamp_db[0];

    // Bypass
    slot->bypass = bypass_master_eq ? 1 : 0;

    // Delays
    memcpy(slot->delays_ms, (void *)channel_delays_ms, sizeof(slot->delays_ms));

    // Loudness
    slot->loudness_enabled = loudness_enabled ? 1 : 0;
    slot->loudness_treble_off = loudness_treble_enabled ? 0 : 1;
    slot->loudness_output_mask = loudness_output_mask;
    slot->loudness_ref_spl = loudness_ref_spl;
    slot->loudness_intensity_pct = loudness_intensity_pct;

    // Crossfeed
    slot->crossfeed_enabled = crossfeed_config.enabled ? 1 : 0;
    slot->crossfeed_preset = crossfeed_config.preset;
    slot->crossfeed_itd_enabled = crossfeed_config.itd_enabled ? 1 : 0;
    slot->crossfeed_output_pair_mask = crossfeed_config.output_pair_mask;
    slot->crossfeed_custom_fc = crossfeed_config.custom_fc;
    slot->crossfeed_custom_feed_db = crossfeed_config.custom_feed_db;

    // Matrix mixer — all inputs, direct.
    for (int in = 0; in < NUM_INPUT_CHANNELS; in++) {
        for (int out = 0; out < NUM_OUTPUT_CHANNELS; out++) {
            slot->matrix_crosspoints[in][out].enabled = matrix_mixer.crosspoints[in][out].enabled;
            slot->matrix_crosspoints[in][out].phase_invert = matrix_mixer.crosspoints[in][out].phase_invert;
            slot->matrix_crosspoints[in][out].gain_db = matrix_mixer.crosspoints[in][out].gain_db;
        }
    }
    for (int out = 0; out < NUM_OUTPUT_CHANNELS; out++) {
        slot->matrix_outputs[out].enabled = matrix_mixer.outputs[out].enabled;
        slot->matrix_outputs[out].mute = matrix_mixer.outputs[out].mute;
        slot->matrix_outputs[out].gain_db = matrix_mixer.outputs[out].gain_db;
        slot->matrix_outputs[out].delay_ms = matrix_mixer.outputs[out].delay_ms;
    }

    // Pin configuration (always stored; loaded per output_config_mode —
    // WITH_PRESET applies it, INDEPENDENT ignores it in favor of the device's record).
    memcpy(slot->output_pins, output_pins, sizeof(slot->output_pins));

    // SPDIF RX pin: stored alongside output_pins, applied per output_config_mode.
    slot->spdif_rx_pin = spdif_rx_pin;

    // Input blocks (V41) and the SPDIF 2..4 pins (V24; input 4's pin V35), same apply model.
    slot->input_blocks = input_blocks_encode(spdif_rx_enabled, spdif_rx_count, i2s_input_enabled);
    slot->spdif_rx_pin_ext[0]  = spdif_rx_pin_ext[0];
    slot->spdif_rx_pin_ext[1]  = spdif_rx_pin_ext[1];
    slot->spdif_rx_pin4        = spdif_rx_pin_ext[2];

    // I2S input pin + rate (V17): same storage/apply model as spdif_rx_pin.
    slot->i2s_rx_pin = i2s_rx_pin[0];
    slot->i2s_input_rate = i2s_rate_encode(i2s_input_rate);

    // I2S multichannel input (V22): channel count + extra data pins.
    slot->i2s_input_channels = i2s_input_channels;
    for (int p = 0; p < 3; p++)
        slot->i2s_rx_pin_ext[p] = (p + 1 < I2S_RX_MAX_PAIRS) ? i2s_rx_pin[p + 1] : 0;

    // ADAT bulk output (V23): configured enable + data pin (RP2350 only;
    // zeros on RP2040 where the feature is absent).
#if PICO_RP2350
    slot->adat_enabled = adat_output_config_enabled() ? 1 : 0;
    slot->adat_pin     = adat_output_pin();
#else
    slot->adat_enabled = 0;
    slot->adat_pin     = 0;
#endif

    // I2S clock master/slave mode (V28): plain 0/1, same storage/apply model.
    slot->i2s_clock_mode = i2s_clock_mode;

    // I2S clock-pin mode + slave-pair BCK (V29): plain 0/1 + 0-unset pin.
    slot->i2s_clock_pin_mode = i2s_clock_pin_mode;
    slot->i2s_bck_pin_slave  = i2s_bck_pin_slave;

    // Linkwitz Transform per-band target Q (V30): Q*512, 0 = 0.707 default.
    memcpy(slot->peq_qp_x512, peq_qp_x512, sizeof(slot->peq_qp_x512));

    // Psychoacoustic bass (V31): one global config, enabled + mask + 5 floats.
    slot->psybass_enabled       = psybass_config.enabled ? 1 : 0;
    slot->psybass_reserved      = 0;
    slot->psybass_output_mask   = psybass_config.output_mask;
    slot->psybass_cutoff_hz     = psybass_config.cutoff_hz;
    slot->psybass_harmonics_db  = psybass_config.harmonics_db;
    slot->psybass_drive_db      = psybass_config.drive_db;
    slot->psybass_character_pct = psybass_config.character_pct;
    slot->psybass_original_db   = psybass_config.original_db;

    // Subharmonic synthesizer (V36): one global config, enabled + mask + 3 floats.
    slot->subharm_enabled     = subharm_config.enabled ? 1 : 0;
    slot->subharm_reserved    = 0;
    slot->subharm_output_mask = subharm_config.output_mask;
    slot->subharm_low_db      = subharm_config.low_db;
    slot->subharm_high_db     = subharm_config.high_db;
    slot->subharm_boost_db    = subharm_config.boost_db;
    // V37 tail; `solo` is runtime-only and never stored.
    slot->subharm_top_db         = subharm_config.top_db;
    slot->subharm_select_depth   = subharm_config.select_depth;
    slot->subharm_select_hold_ms = subharm_config.select_hold_ms;
    slot->subharm_ceiling_db     = subharm_config.ceiling_db;
    slot->subharm_select_mode    = subharm_config.select_mode;
    slot->subharm_link_pairs     = subharm_config.link_pairs ? 1 : 0;
    slot->subharm_reserved2[0]   = 0;
    slot->subharm_reserved2[1]   = 0;

    // Tube preamp (V38): one global config, four bytes + mask + 10 floats.
    slot->tube_enabled      = tube_config.enabled ? 1 : 0;
    slot->tube_type         = tube_config.tube_type;
    slot->tube_rectifier    = tube_config.rectifier;
    slot->tube_xfmr_enabled = tube_config.xfmr_enabled ? 1 : 0;
    slot->tube_output_mask  = tube_config.output_mask;
    slot->tube_reserved[0]  = 0;
    slot->tube_reserved[1]  = 0;
    slot->tube_drive_db     = tube_config.drive_db;
    slot->tube_bias_pct     = tube_config.bias_pct;
    slot->tube_asym_db      = tube_config.asym_db;
    slot->tube_hardness_pct = tube_config.hardness_pct;
    slot->tube_sag_pct      = tube_config.sag_pct;
    slot->tube_xfmr_damping = tube_config.xfmr_damping;
    slot->tube_xfmr_res_hz  = tube_config.xfmr_res_hz;
    slot->tube_mix_pct      = tube_config.mix_pct;
    slot->tube_trim_db      = tube_config.trim_db;
    slot->tube_reserved_f   = 0.0f;

    // Output limiter (V39): one entry per output.
    for (int k = 0; k < NUM_OUTPUT_CHANNELS; k++) {
        slot->limiter_enabled[k]      = limiter_config[k].enabled ? 1 : 0;
        slot->limiter_link_group[k]   = limiter_config[k].link_group;
        slot->limiter_threshold_db[k] = limiter_config[k].threshold_db;
        slot->limiter_release_ms[k]   = limiter_config[k].release_ms;
    }

    // Stereo spatializer (V43), both platforms.
    {
        SpatialConfigPacket sp;
        spatial_config_to_packet(&sp);
        memcpy(&slot->spatial, &sp, sizeof(sp));
    }

    // AC-3 decode config (V44; both platforms round-trip it).
    slot->ac3_enabled       = ac3_config.enabled;
    slot->ac3_drc_mode      = ac3_config.drc_mode;
    slot->ac3_dialnorm_mode = ac3_config.dialnorm_mode;

    // ADAT input (V32): raw pin (0xFF unset) + enable + clock mode (both
    // platforms; RP2040 stores its default state for round-trips).
    slot->adat_input_pin        = adat_input_pin;
    slot->adat_input_enabled    = adat_input_enabled ? 1 : 0;
    slot->adat_input_clock_mode = adat_clock_mode;

    // Stereo upmixer (V33; presence byte V34): RP2350 stores the live config;
    // RP2040 has no upmix config, so it zero-fills (fields are round-tripped
    // but never applied).
#if PICO_RP2350
    slot->upmix_enabled            = upmix_profiles[0].enabled ? 1 : 0;
    slot->upmix_center_mode        = upmix_profiles[0].center_mode;
    slot->upmix_surround_mode      = upmix_profiles[0].surround_mode;
    slot->upmix_presence_q1        = upmix_presence_encode(upmix_profiles[0].presence_db);
    slot->upmix_strength_pct       = upmix_profiles[0].strength_pct;
    slot->upmix_center_width_pct   = upmix_profiles[0].center_width_pct;
    slot->upmix_corr_threshold_pct = upmix_profiles[0].corr_threshold_pct;
    slot->upmix_attack_ms          = upmix_profiles[0].attack_ms;
    slot->upmix_release_ms         = upmix_profiles[0].release_ms;
    slot->upmix_detector_hpf_hz    = upmix_profiles[0].detector_hpf_hz;
    slot->upmix_surround_delay_ms  = upmix_profiles[0].surround_delay_ms;
    slot->upmix_surround_hpf_hz    = upmix_profiles[0].surround_hpf_hz;
    slot->upmix_surround_lpf_hz    = upmix_profiles[0].surround_lpf_hz;
    slot->upmix_decorr_pct         = upmix_profiles[0].decorr_pct;
    {
        UpmixConfigPacket pkt;
        upmix_config_to_packet(0, &pkt);
        memcpy(&slot->upmix_v2.p0_ext, (const uint8_t *)&pkt + UPMIX_PACKET_V1_SIZE, sizeof(slot->upmix_v2.p0_ext));
        upmix_config_to_packet(1, &pkt);
        memcpy(&slot->upmix_v2.p1, &pkt, sizeof(slot->upmix_v2.p1));
        memcpy(&slot->upmix_v2.p1_ext, (const uint8_t *)&pkt + UPMIX_PACKET_V1_SIZE, sizeof(slot->upmix_v2.p1_ext));
    }
#else
    memset(&slot->upmix_v2, 0, sizeof(slot->upmix_v2));
    slot->upmix_enabled            = 0;
    slot->upmix_center_mode        = 0;
    slot->upmix_surround_mode      = 0;
    slot->upmix_presence_q1        = 0;
    slot->upmix_strength_pct       = 0.0f;
    slot->upmix_center_width_pct   = 0.0f;
    slot->upmix_corr_threshold_pct = 0.0f;
    slot->upmix_attack_ms          = 0.0f;
    slot->upmix_release_ms         = 0.0f;
    slot->upmix_detector_hpf_hz    = 0.0f;
    slot->upmix_surround_delay_ms  = 0.0f;
    slot->upmix_surround_hpf_hz    = 0.0f;
    slot->upmix_surround_lpf_hz    = 0.0f;
    slot->upmix_decorr_pct         = 0.0f;
#endif

    // Channel names
    memcpy(slot->channel_names, channel_names, sizeof(slot->channel_names));

    // Channel links (V46)
    memcpy(slot->channel_links, channel_links, sizeof(slot->channel_links));

    // Tone controls (V47)
    {
        ToneConfigPacket tp;
        tone_config_to_packet(&tp);
        memcpy(&slot->tone, &tp, sizeof(tp));
    }

    // I2S configuration (V9)
    extern uint8_t output_types[];
    extern uint8_t i2s_bck_pin;
    extern uint8_t i2s_mck_pin;
    extern bool    i2s_mck_enabled;
    extern uint16_t i2s_mck_multiplier;
    memcpy(slot->output_types, output_types, NUM_SPDIF_INSTANCES);
    // Zero-pad remaining entries (RP2040 has 2 slots, array is 4)
    for (int i = NUM_SPDIF_INSTANCES; i < 4; i++) slot->output_types[i] = 0;
    // PWM right pins and levels (V45), applied with the pins per output_config_mode.
    memcpy(slot->output_pins_r, output_pins_r, sizeof(slot->output_pins_r));
    for (int i = 0; i < NUM_PIN_OUTPUTS; i++) slot->output_pwm_levels[i] = output_pwm_level_eventual((uint8_t)i);
    slot->i2s_bck_pin = i2s_bck_pin;
    slot->i2s_mck_pin = i2s_mck_pin;
    slot->i2s_mck_enabled = i2s_mck_enabled ? 1 : 0;
    slot->i2s_mck_multiplier = (i2s_mck_multiplier == 256) ? 1 : 0;  // 0=128x, 1=256x

    // Volume Leveller (V10)
    slot->leveller_enabled = leveller_config.enabled ? 1 : 0;
    slot->leveller_speed = leveller_config.speed;
    slot->leveller_lookahead = leveller_config.lookahead ? 1 : 0;
    slot->leveller_amount = leveller_config.amount;
    slot->leveller_max_gain_db = leveller_config.max_gain_db;
    slot->leveller_gate_threshold_db = leveller_config.gate_threshold_db;
    slot->leveller_detector_mask = leveller_config.detector_mask;
    slot->leveller_apply_mask = leveller_config.apply_mask;

    // Per-channel preamp + Master volume — all inputs, direct.
    for (int i = 0; i < NUM_INPUT_CHANNELS; i++)
        slot->preamp_db_per_ch[i] = global_preamp_db[i];
    slot->master_volume_db = master_volume_db;

    // Input source (V13)
    slot->input_source = active_input_source;

    // LG Sound Sync (V14) — per-preset feature gate.  Live state captured
    // here; the runtime fields (present/volume/muted) are deliberately NOT
    // saved because they're observations of an external device and have no
    // meaning across a preset save/load cycle.
    slot->lg_sound_sync_enabled = lg_sound_sync_get_enabled() ? 1 : 0;

    // User volume (V15) — vol_index in [0, CENTER_VOLUME_INDEX].  Same shift
    // arithmetic as audio_set_volume(): audio_state.volume is signed 8.8 dB
    // with the slider's zero point at the centre, so add CENTER*256, clamp,
    // and truncate the 8-bit fractional to recover the index that the audio
    // path actually uses (db_to_vol[] lookup).
    {
        int32_t vol = (int32_t)audio_state.volume + (int32_t)CENTER_VOLUME_INDEX * 256;
        if (vol < 0) vol = 0;
        int32_t hi = ((int32_t)CENTER_VOLUME_INDEX + 1) * 256 - 1;
        if (vol > hi) vol = hi;
        slot->user_vol_index = (uint8_t)((uint32_t)vol >> 8u);
    }

    // Crossover bands (V16+).  Copy the recipes; the wire band index
    // (XOVER_BAND_BASE + i) is already baked into xover_recipes[][] by
    // xover_init_default_filters() and the live-edit path in main.c, so no
    // normalization is needed here.
    memcpy(slot->xover_recipes, (void *)xover_recipes, sizeof(slot->xover_recipes));

    // Compute CRC over the data section using THIS version's byte range
    // (immutable for the version we're saving; the validator looks it up
    // again on load via slot_data_size_for_version()).
    const uint8_t *data_start = (const uint8_t *)&slot->filter_recipes;
    slot->crc32 = crc32_update(0, data_start, slot_data_size_for_version(SLOT_DATA_VERSION));
}

// Apply a dB value to the live master volume globals.  NaN/Inf falls back
// to unity so a stale/garbage slot field can't silently mute the device.
// Delegates to update_master_volume() (in usb_audio.c) for the actual
// clamp + globals update + host notification, keeping a single canonical
// path for any master-volume change.
static void apply_master_volume_db(float db) {
    if (!isfinite(db)) db = MASTER_VOL_MAX_DB;
    update_master_volume(db);
}

// Re-derive the live master volume for a given preset *context*.  This is the
// single source of truth for what master volume becomes whenever the active
// preset context changes (preset load, active-slot delete, boot).  Callers that
// only reset the DSP processing chain without switching context (factory reset)
// must NOT call it — they leave the master-volume ceiling intact.
//
//   mode 1 (per-preset): master volume travels with the preset.  A configured
//     V12+ slot carries its own value; any context without a per-preset value
//     (an empty slot, or a legacy pre-V12 preset) is "factory defaults" and so
//     gets the power-on default — exactly as EQ resets to flat, delays to zero.
//   mode 0 (independent): master volume is decoupled from presets.  Only a BOOT
//     restore re-applies the saved device-level value; runtime context changes
//     leave the live value untouched, honoring the console contract "loading a
//     preset never changes it".  See
//     Documentation/Features/master_volume_independent_load.md.
//
// `slot_or_null` is the loaded slot, or NULL for an empty/factory-default
// context.  `is_boot` is true only on the power-on restore path.
static void apply_master_volume_from_mode(const PresetSlot *slot_or_null,
                                          bool is_boot) {
    if (device_settings.index.master_volume_mode == MASTER_VOLUME_MODE_WITH_PRESET) {
        bool slot_has_value = slot_or_null && slot_or_null->version >= 12;
        apply_master_volume_db(slot_has_value ? slot_or_null->master_volume_db
                                              : MASTER_VOL_DEFAULT_DB);
    } else if (is_boot) {
        float db;
        settings_get(REC_MASTER_VOLUME, &db);
        apply_master_volume_db(db);
    }
    // Independent mode + runtime: intentionally a no-op (live value survives).
}

// Translate a filter type value stored by pre-V18 firmware into the current
// FilterType numbering.  Pre-V18 stored crossover types at 8..39; V18 moved
// them to 32..63 (putting the new first-order all-pass at 8 and leaving 9..31
// as PEQ padding).  PEQ types 0..7 are unchanged, and no first-order all-pass
// existed before V18, so only the old crossover range shifts (+24).  The
// literals 8/39/24 are the frozen pre-V18 wire values, deliberately NOT the
// (now-renumbered) FILTER_* names.
static inline uint8_t remap_filter_type_pre_v18(uint8_t old_type) {
    if (old_type >= 8 && old_type <= 39) return (uint8_t)(old_type + 24);
    return old_type;
}

// Live IN1 and IN2 hold the same EQ and trim, so linking them changes nothing.
static bool stereo_inputs_match(void) {
    if (global_preamp_db[0] != global_preamp_db[1]) return false;
    for (int b = 0; b < channel_band_counts[0]; b++) {
        const EqParamPacket *l = &filter_recipes[0][b], *r = &filter_recipes[1][b];
        if (l->type != r->type || l->bypass != r->bypass || l->freq != r->freq || l->Q != r->Q ||
            l->gain_db != r->gain_db || peq_qp_x512[0][b] != peq_qp_x512[1][b]) return false;
    }
    return true;
}

// Apply a validated PresetSlot to the live DSP state.
// Physical IO config (output pins/types, I2S MCK/BCK, SPDIF RX pin) and master
// volume are *not* touched here — callers invoke apply_output_config_from_mode()
// and apply_master_volume_from_mode() separately after this returns, so each is
// sourced per its own mode (per-preset vs device-global) without requiring a
// preset reload to take effect.
// Does NOT trigger filter recalculation — caller must do that.
static void apply_slot_to_live(const PresetSlot *slot) {
    // EQ
    memcpy((void *)filter_recipes, slot->filter_recipes, sizeof(filter_recipes));
    // Normalize the per-band bypass byte at the boundary.  Legacy presets
    // saved before this field existed stored 0 in that slot (the old
    // EqParamPacket.reserved); pre-existing 0 → not bypassed → safe.  The
    // explicit normalization defends against garbage from any future code
    // path or corrupted flash.  See Documentation/Features/band_bypass_spec.md.
    // Also normalize .channel/.band.  Presets saved before the
    // dsp_init_default_filters() channel/band fix (or by any path that
    // didn't fully populate the recipe) may have these at zero, which would
    // cause FILTER.BAND_BYPASS to misroute writes to slot (0,0).
    // V18 renumbered the FilterType value space; migrate type values from any
    // pre-V18 slot as they are loaded so existing presets keep their filters.
    bool pre_v18 = (slot->version < 18);
    for (int ch = 0; ch < NUM_CHANNELS; ch++) {
        for (int b = 0; b < MAX_BANDS; b++) {
            filter_recipes[ch][b].bypass = (filter_recipes[ch][b].bypass == 1) ? 1 : 0;
            filter_recipes[ch][b].channel = ch;
            filter_recipes[ch][b].band = b;
            if (pre_v18)
                filter_recipes[ch][b].type = remap_filter_type_pre_v18(filter_recipes[ch][b].type);
        }
    }

    // Linkwitz Transform per-band target Q (V30): older slots have no qp data,
    // so restore all-zero (0 selects the 0.707 default) for them.
    if (slot->version >= 30)
        memcpy(peq_qp_x512, slot->peq_qp_x512, sizeof(peq_qp_x512));
    else
        memset(peq_qp_x512, 0, sizeof(peq_qp_x512));

    // Per-channel preamp — all inputs, direct.
    for (int i = 0; i < NUM_INPUT_CHANNELS; i++) {
        global_preamp_db[i] = slot->preamp_db_per_ch[i];
        float linear = db_to_linear(slot->preamp_db_per_ch[i]);
        global_preamp_mul[i] = preamp_linear_to_q28(linear);
        global_preamp_linear[i] = linear;
    }

    // Master volume is applied separately by callers via
    // apply_master_volume_from_mode() so a mode change takes effect without
    // a preset reload.
    // Bypass
    bypass_master_eq = (slot->bypass != 0);

    // Delays
    memcpy((void *)channel_delays_ms, slot->delays_ms, sizeof(channel_delays_ms));

    // Loudness
    loudness_enabled = (slot->loudness_enabled != 0);
    loudness_treble_enabled = (slot->loudness_treble_off != 1);
    if (slot->version >= 26) loudness_output_mask = slot->loudness_output_mask;
    else loudness_output_mask = LOUDNESS_DEFAULT_OUTPUT_MASK;
    loudness_ref_spl = slot->loudness_ref_spl;
    loudness_intensity_pct = slot->loudness_intensity_pct;
    loudness_recompute_pending = true;

    // Crossfeed
    crossfeed_config.enabled = (slot->crossfeed_enabled != 0);
    crossfeed_config.preset = slot->crossfeed_preset;
    crossfeed_config.itd_enabled = (slot->crossfeed_itd_enabled != 0);
    crossfeed_config.output_pair_mask = (slot->version >= 27)
        ? (slot->crossfeed_output_pair_mask & ((1u << NUM_SPDIF_INSTANCES) - 1))
        : 0x01;
    crossfeed_config.custom_fc = slot->crossfeed_custom_fc;
    crossfeed_config.custom_feed_db = slot->crossfeed_custom_feed_db;
    crossfeed_update_pending = true;

    // Psychoacoustic bass (V31): older slots have no psybass data, so restore
    // the disabled/all-outputs defaults for them.  The pending flag is raised in
    // both branches so a load that turns psybass off unpublishes its coefficients.
    if (slot->version >= 31) {
        psybass_config.enabled       = (slot->psybass_enabled != 0);
        psybass_config.output_mask   = slot->psybass_output_mask;
        psybass_config.cutoff_hz     = slot->psybass_cutoff_hz;
        psybass_config.harmonics_db  = slot->psybass_harmonics_db;
        psybass_config.drive_db      = slot->psybass_drive_db;
        psybass_config.character_pct = slot->psybass_character_pct;
        psybass_config.original_db   = slot->psybass_original_db;
    } else {
        psybass_config.enabled       = false;
        psybass_config.output_mask   = PSYBASS_DEFAULT_OUTPUT_MASK;
        psybass_config.cutoff_hz     = PSYBASS_DEFAULT_CUTOFF;
        psybass_config.harmonics_db  = PSYBASS_DEFAULT_HARMONICS;
        psybass_config.drive_db      = PSYBASS_DEFAULT_DRIVE;
        psybass_config.character_pct = PSYBASS_DEFAULT_CHARACTER;
        psybass_config.original_db   = PSYBASS_DEFAULT_ORIGINAL;
    }
    psybass_update_pending = true;

    // Subharmonic synthesizer (V36): older slots have no subharm data, so
    // restore the disabled/all-outputs defaults for them.  Pending is raised in
    // both branches so a load that turns it off unpublishes its coefficients.
    if (slot->version >= 36) {
        subharm_config.enabled     = (slot->subharm_enabled != 0);
        subharm_config.output_mask = slot->subharm_output_mask;
        subharm_config.low_db      = slot->subharm_low_db;
        subharm_config.high_db     = slot->subharm_high_db;
        subharm_config.boost_db    = slot->subharm_boost_db;
    } else {
        subharm_config.enabled     = false;
        subharm_config.output_mask = SUBHARM_DEFAULT_OUTPUT_MASK;
        subharm_config.low_db      = SUBHARM_DEFAULT_LOW;
        subharm_config.high_db     = SUBHARM_DEFAULT_HIGH;
        subharm_config.boost_db    = SUBHARM_DEFAULT_BOOST;
    }
    // V37 tail; V36 slots predate these fields and take the defaults.  `solo`
    // is runtime-only, so a preset load never changes it.
    if (slot->version >= 37) {
        subharm_config.top_db         = slot->subharm_top_db;
        subharm_config.select_depth   = slot->subharm_select_depth;
        subharm_config.select_hold_ms = slot->subharm_select_hold_ms;
        subharm_config.ceiling_db     = slot->subharm_ceiling_db;
        subharm_config.select_mode    = (slot->subharm_select_mode > SUBHARM_SELECT_MODE_MAX)
                                        ? SUBHARM_SELECT_MODE_MAX : slot->subharm_select_mode;
        subharm_config.link_pairs     = (slot->subharm_link_pairs != 0);
    } else {
        subharm_config.top_db         = SUBHARM_DEFAULT_TOP;
        subharm_config.select_depth   = SUBHARM_DEFAULT_DEPTH;
        subharm_config.select_hold_ms = SUBHARM_DEFAULT_HOLD_MS;
        subharm_config.ceiling_db     = SUBHARM_DEFAULT_CEILING;
        subharm_config.select_mode    = SUBHARM_DEFAULT_SELECT_MODE;
        subharm_config.link_pairs     = SUBHARM_DEFAULT_LINK_PAIRS;
    }
    subharm_update_pending = true;

    // Tube preamp (V38): older slots have no tube data, so restore the
    // disabled/all-outputs defaults for them.  Pending is raised in both
    // branches so a load that turns it off unpublishes its coefficients.
    if (slot->version >= 38) {
        tube_config.enabled      = (slot->tube_enabled != 0);
        tube_config.tube_type    = (slot->tube_type > TUBE_TYPE_MAX)
                                   ? TUBE_TYPE_MAX : slot->tube_type;
        tube_config.rectifier    = (slot->tube_rectifier > TUBE_RECT_MAX)
                                   ? TUBE_RECT_MAX : slot->tube_rectifier;
        tube_config.xfmr_enabled = (slot->tube_xfmr_enabled != 0);
        tube_config.output_mask  = slot->tube_output_mask;
        tube_config.drive_db     = slot->tube_drive_db;
        tube_config.bias_pct     = slot->tube_bias_pct;
        tube_config.asym_db      = slot->tube_asym_db;
        tube_config.hardness_pct = slot->tube_hardness_pct;
        tube_config.sag_pct      = slot->tube_sag_pct;
        tube_config.xfmr_damping = slot->tube_xfmr_damping;
        tube_config.xfmr_res_hz  = slot->tube_xfmr_res_hz;
        tube_config.mix_pct      = slot->tube_mix_pct;
        tube_config.trim_db      = slot->tube_trim_db;
    } else {
        tube_config.enabled      = false;
        tube_config.tube_type    = TUBE_DEFAULT_TUBE_TYPE;
        tube_config.rectifier    = TUBE_DEFAULT_RECTIFIER;
        tube_config.xfmr_enabled = TUBE_DEFAULT_XFMR_ENABLED;
        tube_config.output_mask  = TUBE_DEFAULT_OUTPUT_MASK;
        tube_config.drive_db     = TUBE_DEFAULT_DRIVE;
        tube_config.bias_pct     = TUBE_DEFAULT_BIAS;
        tube_config.asym_db      = TUBE_DEFAULT_ASYM;
        tube_config.hardness_pct = TUBE_DEFAULT_HARDNESS;
        tube_config.sag_pct      = TUBE_DEFAULT_SAG;
        tube_config.xfmr_damping = TUBE_DEFAULT_XFMR_DAMPING;
        tube_config.xfmr_res_hz  = TUBE_DEFAULT_XFMR_RES;
        tube_config.mix_pct      = TUBE_DEFAULT_MIX;
        tube_config.trim_db      = TUBE_DEFAULT_TRIM;
    }
    tube_update_pending = true;

    // Tone controls (V47): the codec sanitizes; older slots load the defaults, flat.
    if (slot->version >= 47) {
        ToneConfigPacket tp;
        memcpy(&tp, &slot->tone, sizeof(tp));
        tone_packet_to_config(&tp);
    } else {
        tone_config_defaults();
    }
    tone_settings_loaded();

    // Stereo spatializer (V43): the codec sanitizes and masks the pairs; older slots load defaults, off.
    if (slot->version >= 43) {
        SpatialConfigPacket sp;
        memcpy(&sp, &slot->spatial, sizeof(sp));
        spatial_packet_to_config(&sp);
    } else {
        spatial_config_defaults(&spatial_config);
    }
    spatial_update_pending = true;

    // Output limiter: sourced by apply_output_config_from_mode(), which follows
    // output_config_mode like the physical IO config.

    // Upmixer (RP2350): every profile from defaults, then profile 0's v1 fields
    // (V33+), the v2 tail (V42) or routes migrated from the matrix, all through
    // the sanitizing decoder.  The pending flag always rises, so a load that turns
    // the upmixer off unpublishes its coefficients.
#if PICO_RP2350
    for (int p = 0; p < UPMIX_NUM_PROFILES; p++) upmix_profile_defaults(&upmix_profiles[p]);
    if (slot->version >= 33) {
        UpmixConfigPacket pkt;
        memset(&pkt, 0, sizeof(pkt));
        pkt.enabled            = slot->upmix_enabled;
        pkt.center_mode        = slot->upmix_center_mode;
        pkt.surround_mode      = slot->upmix_surround_mode;
        pkt.presence_q1        = slot->upmix_presence_q1;   // V33 wrote 0 here: the 0 dB default
        pkt.strength_pct       = slot->upmix_strength_pct;
        pkt.center_width_pct   = slot->upmix_center_width_pct;
        pkt.corr_threshold_pct = slot->upmix_corr_threshold_pct;
        pkt.attack_ms          = slot->upmix_attack_ms;
        pkt.release_ms         = slot->upmix_release_ms;
        pkt.detector_hpf_hz    = slot->upmix_detector_hpf_hz;
        pkt.surround_delay_ms  = slot->upmix_surround_delay_ms;
        pkt.surround_hpf_hz    = slot->upmix_surround_hpf_hz;
        pkt.surround_lpf_hz    = slot->upmix_surround_lpf_hz;
        pkt.decorr_pct         = slot->upmix_decorr_pct;
        upmix_packet_to_config(0, &pkt, UPMIX_PKT_HEAD);
    }
    if (slot->version >= 42) {
        UpmixConfigPacket pkt;
        upmix_config_to_packet(0, &pkt);
        memcpy((uint8_t *)&pkt + UPMIX_PACKET_V1_SIZE, &slot->upmix_v2.p0_ext, sizeof(slot->upmix_v2.p0_ext));
        upmix_packet_to_config(0, &pkt, UPMIX_PKT_TAIL);
        memcpy(&pkt, &slot->upmix_v2.p1, sizeof(slot->upmix_v2.p1));
        memcpy((uint8_t *)&pkt + UPMIX_PACKET_V1_SIZE, &slot->upmix_v2.p1_ext, sizeof(slot->upmix_v2.p1_ext));
        upmix_packet_to_config(1, &pkt, UPMIX_PKT_ALL);
    } else {
        // Older presets delivered through matrix rows 2..4, enabled or not, so
        // turning the upmixer on later sounds as it did on v1.  Defaults match v1 activation.
        UpmixV1Crosspoint xp[5][NUM_OUTPUT_CHANNELS];
        uint16_t out_en = 0;
        for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
            if (slot->matrix_outputs[o].enabled) out_en |= (uint16_t)(1u << o);
            for (int r = 0; r < 5; r++) {
                xp[r][o].enabled = slot->matrix_crosspoints[r][o].enabled;
                xp[r][o].invert  = slot->matrix_crosspoints[r][o].phase_invert;
                xp[r][o].gain_db = slot->matrix_crosspoints[r][o].gain_db;
            }
        }
        UpmixRoute routes[UPMIX_NUM_GEN];
        upmix_routes_from_v1(routes, xp, out_en);
        for (int g = 0; g < UPMIX_NUM_GEN; g++) {
            upmix_profiles[0].routes[g].out_mask = routes[g].out_mask;
            upmix_profiles[0].routes[g].trim_q1  = routes[g].trim_q1;
            upmix_profiles[0].routes[g].flags    = routes[g].flags;
        }
    }
    upmix_update_pending = true;
#endif

    // Matrix mixer — all inputs, direct.
    for (int in = 0; in < NUM_INPUT_CHANNELS; in++) {
        for (int out = 0; out < NUM_OUTPUT_CHANNELS; out++) {
            matrix_mixer.crosspoints[in][out].enabled = slot->matrix_crosspoints[in][out].enabled;
            matrix_mixer.crosspoints[in][out].phase_invert = slot->matrix_crosspoints[in][out].phase_invert;
            matrix_mixer.crosspoints[in][out].gain_db = slot->matrix_crosspoints[in][out].gain_db;
            matrix_mixer.crosspoints[in][out].gain_linear = db_to_linear(slot->matrix_crosspoints[in][out].gain_db);
        }
    }
    for (int out = 0; out < NUM_OUTPUT_CHANNELS; out++) {
        matrix_mixer.outputs[out].enabled = slot->matrix_outputs[out].enabled;
        matrix_mixer.outputs[out].mute = slot->matrix_outputs[out].mute;
        matrix_mixer.outputs[out].gain_db = slot->matrix_outputs[out].gain_db;
        matrix_mixer.outputs[out].gain_linear = db_to_linear(slot->matrix_outputs[out].gain_db);
        matrix_mixer.outputs[out].delay_ms = slot->matrix_outputs[out].delay_ms;
        channel_delays_ms[CH_OUT_1 + out] = slot->matrix_outputs[out].delay_ms;
    }

    // Pin configuration, output types, I2S MCK/BCK and the SPDIF RX pin are
    // applied by apply_output_config_from_mode() (per output_config_mode), not
    // here — see the PHYSICAL IO / OUTPUT CONFIG section above.

    // Channel names (V8+).  Pre-V8 slots predate output_types (V9+) and
    // input_source (V13+) too, so fall back to firmware boot defaults
    // (INPUT_SOURCE_USB, all-SPDIF outputs via NULL output_types).
    if (slot->version >= 8) {
        memcpy(channel_names, slot->channel_names, sizeof(channel_names));
    } else {
        for (int ch = 0; ch < NUM_CHANNELS; ch++)
            get_default_channel_name(ch, INPUT_SOURCE_USB, NULL, channel_names[ch]);
    }

    // I2S/output-type config moved to apply_output_config_from_mode() (above).

    // Volume Leveller (V10+)
    if (slot->version >= 10) {
        leveller_config.enabled = (slot->leveller_enabled != 0);
        leveller_config.speed = slot->leveller_speed;
        leveller_config.lookahead = (slot->leveller_lookahead != 0);
        leveller_config.amount = slot->leveller_amount;
        leveller_config.max_gain_db = slot->leveller_max_gain_db;
        leveller_config.gate_threshold_db = slot->leveller_gate_threshold_db;
        // Channel masks are V25+; older slots load the all-channels default.
        if (slot->version >= 25) {
            leveller_config.detector_mask = slot->leveller_detector_mask;
            leveller_config.apply_mask = slot->leveller_apply_mask;
        } else {
            leveller_config.detector_mask = LEVELLER_DEFAULT_DETECTOR_MASK;
            leveller_config.apply_mask = LEVELLER_DEFAULT_APPLY_MASK;
        }
    } else {
        leveller_config.enabled = LEVELLER_DEFAULT_ENABLED;
        leveller_config.amount = LEVELLER_DEFAULT_AMOUNT;
        leveller_config.speed = LEVELLER_DEFAULT_SPEED;
        leveller_config.max_gain_db = LEVELLER_DEFAULT_MAX_GAIN_DB;
        leveller_config.lookahead = LEVELLER_DEFAULT_LOOKAHEAD;
        leveller_config.gate_threshold_db = LEVELLER_DEFAULT_GATE_DB;
        leveller_config.detector_mask = LEVELLER_DEFAULT_DETECTOR_MASK;
        leveller_config.apply_mask = LEVELLER_DEFAULT_APPLY_MASK;
    }
    leveller_update_pending = true;
    leveller_reset_pending = true;

    // Input source (V13+)
    if (slot->version >= 13) {
        uint8_t src = slot->input_source;
        if (input_source_valid(src) && src != active_input_source) input_source_queue(src, INPUT_REQ_HAND);
    }
    // V12 and earlier: leave input source at current value (USB by default)

    // LG Sound Sync per-preset toggle (V14+).  Pre-V14 slots fall back to
    // the firmware default (off), so existing user presets continue to
    // behave exactly as they always did until the user explicitly enables
    // the feature and re-saves.  Using the public setter here is correct:
    //   - We're inside preset_load's notify_begin_bulk() bracket, so the
    //     PARAM_CHANGED it emits is suppressed (BULK_INVALIDATED at end
    //     covers it).
    //   - The setter's side-effects (demote+restore on disable, streak
    //     reset on enable) are exactly what we want when a preset load
    //     changes the gate.
    //   - lg_sound_sync_on_preset_loaded() below handles the streaks-reset
    //     case where the gate did NOT change but the TV state may have.
    bool lg_en = (slot->version >= 14)
                     ? (slot->lg_sound_sync_enabled != 0)
                     : (LG_SOUND_SYNC_DEFAULT_ENABLED != 0);
    /* Two calls, two responsibilities — keep both:
     *   set_enabled() handles the enable-bit transition and its side-
     *     effects (notify, streak reset on dis→en, demote+restore on
     *     en→dis).  No-op when the loaded slot's enabled matches live.
     *   on_preset_loaded() resets the detection streaks unconditionally
     *     so the next tick re-evaluates the signature even when the
     *     enable bit didn't change.  The TV may have changed state
     *     during the preset transition, so volume/muted observed
     *     before the load are non-authoritative.
     * Dropping either call introduces a subtle bug — the redundancy in
     * the en→dis case (both demote) is harmless and well worth the
     * clarity of having each function own its single concern. */
    lg_sound_sync_set_enabled(lg_en);
    lg_sound_sync_on_preset_loaded();

    // User volume (V15+).  Pre-V15 slots leave user volume UNTOUCHED — the
    // user wasn't expecting that preset to set their listening level when
    // they originally saved it, so don't surprise them on load.  Asymmetric
    // vs master volume, which always applies a value (independent or per-
    // preset) — but master volume's "default" is the device's saved value,
    // which user volume doesn't have.  When this hook IS taken, route the
    // restore through update_user_volume() so vol_mul + the loudness
    // coefficient pointer + the LG cache invalidation + the v2 notify all
    // happen via the single funnel, the same path ROUTE.USER_VOLUME uses.
    // The notify's PARAM_CHANGED is suppressed by the surrounding bulk
    // bracket; BULK_INVALIDATED at notify_end_bulk() covers it.
    if (slot->version >= 15) {
        uint8_t idx = slot->user_vol_index;
        if (idx > CENTER_VOLUME_INDEX) idx = CENTER_VOLUME_INDEX;
        // Reconstruct integer dB from the saved index.  Lossless against the
        // index storage; fractional dB in audio_state.volume is rebuilt as
        // exactly N.0 dB (which is what apply_vol_index_to_audio uses anyway
        // since it truncates the fractional).
        float db = (float)((int32_t)idx - (int32_t)CENTER_VOLUME_INDEX);
        update_user_volume(db);
    }

    // Crossover bands (V16+).  Pre-V16 slots predate this feature; reset
    // crossovers to defaults rather than leaving whatever live values
    // existed (matches the model where preset load is a complete state
    // restore).  In either case re-normalize the wire band index
    // (XOVER_BAND_BASE + i) defensively; a stale local index leaking into pending_packet via
    // FILTER.BAND_BYPASS would misroute the next live edit into PEQ band 0.
    if (slot->version >= 16) {
        memcpy((void *)xover_recipes, slot->xover_recipes, sizeof(xover_recipes));
        for (int ch = 0; ch < NUM_CHANNELS; ch++) {
            for (int i = 0; i < MAX_XOVER_BANDS; i++) {
                xover_recipes[ch][i].channel = (uint8_t)ch;
                xover_recipes[ch][i].band    = (uint8_t)(XOVER_BAND_BASE + i);
                xover_recipes[ch][i].bypass  = (xover_recipes[ch][i].bypass == 1) ? 1 : 0;
                if (pre_v18)
                    xover_recipes[ch][i].type = remap_filter_type_pre_v18(xover_recipes[ch][i].type);
            }
        }
    } else {
        // V<16: no crossover data in the slot — apply defaults.
        xover_init_default_filters();
    }

    // Channel links (V46).  The values above are never rewritten to satisfy a link.
    if (slot->version >= 46) links_load(slot->channel_links);
    else                     links_defaults(stereo_inputs_match());
}

// ============================================================================
// SLOT VALIDATION
// ============================================================================

// CRC byte range = the slot data section (filter_recipes .. end of the version's
// fields).  V21 ended at i2s_input_rate; V22 appended the I2S multichannel
// fields, so V21's range stops where those begin.  V23 appended the ADAT
// fields, so V22's range stops where those begin.  V24 appended the optional
// SPDIF inputs 2/3; V25 appended the leveller channel masks; V26 appended the
// loudness output mask; V27 appended the crossfeed output pair mask; V28
// appended i2s_clock_mode; V29 appended i2s_clock_pin_mode + i2s_bck_pin_slave;
// V30 appended peq_qp_x512; V31 appended psybass; V32 appended the ADAT input
// fields; V33 appended the stereo upmixer config; V35 appended the SPDIF input
// 4 pin; V36 appended the subharmonic synthesizer config; V37 appended the
// subharm third band / selectivity / ceiling / link; V38 appended the tube
// preamp config, so each version's range stops where the next version's
// fields begin
// (a stored slot's CRC was computed without the fields its version predates).
// V21..V44 offsets come from the frozen PresetSlot_v44 layout.
#define SLOT_DATA_SIZE_V21 \
    (offsetof(PresetSlot_v44, i2s_input_channels) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V22 \
    (offsetof(PresetSlot_v44, adat_enabled) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V23 \
    (offsetof(PresetSlot_v44, input_blocks) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V24 \
    (offsetof(PresetSlot_v44, leveller_detector_mask) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V25 \
    (offsetof(PresetSlot_v44, loudness_output_mask) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V26 \
    (offsetof(PresetSlot_v44, crossfeed_output_pair_mask) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V27 \
    (offsetof(PresetSlot_v44, i2s_clock_mode) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V28 \
    (offsetof(PresetSlot_v44, i2s_clock_pin_mode) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V29 \
    (offsetof(PresetSlot_v44, peq_qp_x512) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V30 \
    (offsetof(PresetSlot_v44, psybass_enabled) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V31 \
    (offsetof(PresetSlot_v44, adat_input_pin) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V32 \
    (offsetof(PresetSlot_v44, upmix_enabled) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V33 \
    (offsetof(PresetSlot_v44, spdif_rx_pin4) - offsetof(PresetSlot_v44, filter_recipes))
// V34 claims the upmix reserved byte (presence); no size change.
#define SLOT_DATA_SIZE_V34 SLOT_DATA_SIZE_V33
#define SLOT_DATA_SIZE_V35 \
    (offsetof(PresetSlot_v44, subharm_enabled) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V36 \
    (offsetof(PresetSlot_v44, subharm_top_db) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V37 \
    (offsetof(PresetSlot_v44, tube_enabled) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V38 \
    (offsetof(PresetSlot_v44, limiter_enabled) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V39 \
    (offsetof(PresetSlot_v44, upmix_v2) - offsetof(PresetSlot_v44, filter_recipes))
// V41 only changes what the input_blocks byte means.
#define SLOT_DATA_SIZE_V41 SLOT_DATA_SIZE_V39
#define SLOT_DATA_SIZE_V42 \
    (offsetof(PresetSlot_v44, spatial) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V43 \
    (offsetof(PresetSlot_v44, ac3_enabled) - offsetof(PresetSlot_v44, filter_recipes))
#define SLOT_DATA_SIZE_V44 \
    (sizeof(PresetSlot_v44) - offsetof(PresetSlot_v44, filter_recipes))
// V45 is the first current-layout version.
#define SLOT_DATA_SIZE_V45 \
    (offsetof(PresetSlot, channel_links) - offsetof(PresetSlot, filter_recipes))
#define SLOT_DATA_SIZE_V46 \
    (offsetof(PresetSlot, tone) - offsetof(PresetSlot, filter_recipes))
#define SLOT_DATA_SIZE_V47 \
    (sizeof(PresetSlot) - offsetof(PresetSlot, filter_recipes))

// Stored byte range per accepted slot version; 0 rejects (older than V21, V40 of
// the pre-merge ac3-dts-decode branch, unknown).  History: the SLOT_DATA_VERSION comment above.
static size_t slot_data_size_for_version(uint16_t version) {
    switch (version) {
        case SLOT_DATA_VERSION:   // 47
            return SLOT_DATA_SIZE_V47;
        case 46:
            return SLOT_DATA_SIZE_V46;
        case 45:
            return SLOT_DATA_SIZE_V45;
        case 44:
            return SLOT_DATA_SIZE_V44;
        case 43:
            return SLOT_DATA_SIZE_V43;
        case 42:
            return SLOT_DATA_SIZE_V42;
        case 41:
            return SLOT_DATA_SIZE_V41;
        case 39:
            return SLOT_DATA_SIZE_V39;
        case 38:
            return SLOT_DATA_SIZE_V38;
        case 37:
            return SLOT_DATA_SIZE_V37;
        case 36:
            return SLOT_DATA_SIZE_V36;
        case 35:
            return SLOT_DATA_SIZE_V35;
        case 34:
            return SLOT_DATA_SIZE_V34;
        case 33:
            return SLOT_DATA_SIZE_V33;
        case 32:
            return SLOT_DATA_SIZE_V32;
        case 31:
            return SLOT_DATA_SIZE_V31;
        case 30:
            return SLOT_DATA_SIZE_V30;
        case 29:
            return SLOT_DATA_SIZE_V29;
        case 28:
            return SLOT_DATA_SIZE_V28;
        case 27:
            return SLOT_DATA_SIZE_V27;
        case 26:
            return SLOT_DATA_SIZE_V26;
        case 25:
            return SLOT_DATA_SIZE_V25;
        case 24:
            return SLOT_DATA_SIZE_V24;
        case 23:
            return SLOT_DATA_SIZE_V23;
        case 22:
            return SLOT_DATA_SIZE_V22;
        case 21:
            return SLOT_DATA_SIZE_V21;
        default:
            return 0;
    }
}

// Rebuild a V21..V44 slot in the current layout.  The old last output (the
// sub) loses its channel rows, matrix column, pin entry and mask bits; every
// other output keeps its index because inputs come first.  version is kept so
// the apply paths' version gates still see what the slot holds.
static void slot_from_v44(PresetSlot *d, const PresetSlot_v44 *s) {
#define SLOT_COPY_RUN(a, b)  memcpy(&d->a, &s->a, SLOT_RUN_LEN(PresetSlot, a, b))
#define SLOT_COPY_FIRST(f)   memcpy(&d->f, &s->f, sizeof(d->f))
    memset(d, 0, sizeof(*d));
    SLOT_COPY_RUN(magic, filter_recipes);
    SLOT_COPY_FIRST(filter_recipes);
    SLOT_COPY_RUN(preamp_db, delays_ms);
    SLOT_COPY_FIRST(delays_ms);
    SLOT_COPY_RUN(channel_gain_db, matrix_crosspoints);
    for (int in = 0; in < NUM_INPUT_CHANNELS; in++)
        SLOT_COPY_FIRST(matrix_crosspoints[in]);
    SLOT_COPY_FIRST(matrix_outputs);
    SLOT_COPY_FIRST(output_pins);
    SLOT_COPY_FIRST(channel_names);
    SLOT_COPY_RUN(output_types, xover_recipes);
    SLOT_COPY_FIRST(xover_recipes);
    SLOT_COPY_RUN(i2s_rx_pin, peq_qp_x512);
    SLOT_COPY_FIRST(peq_qp_x512);
    SLOT_COPY_RUN(psybass_enabled, limiter_enabled);
    SLOT_COPY_FIRST(limiter_enabled);
    SLOT_COPY_FIRST(limiter_link_group);
    SLOT_COPY_FIRST(limiter_threshold_db);
    SLOT_COPY_FIRST(limiter_release_ms);
    memcpy(&d->upmix_v2, &s->upmix_v2, sizeof(*s) - offsetof(PresetSlot_v44, upmix_v2));
#undef SLOT_COPY_RUN
#undef SLOT_COPY_FIRST

    // Existing outputs keep their bits; the rest read as the fresh default, so an
    // old all-outputs mask equals a fresh preset's. Upmix routes default to 0.
    const uint16_t keep = (uint16_t)~(1u << NUM_OUTPUT_CHANNELS);
    const uint16_t live = (uint16_t)((1u << NUM_OUTPUT_CHANNELS) - 1u);
    d->loudness_output_mask = (uint16_t)((d->loudness_output_mask & live) | (LOUDNESS_DEFAULT_OUTPUT_MASK & ~live));
    d->psybass_output_mask  = (uint16_t)((d->psybass_output_mask  & live) | (PSYBASS_DEFAULT_OUTPUT_MASK  & ~live));
    d->subharm_output_mask  = (uint16_t)((d->subharm_output_mask  & live) | (SUBHARM_DEFAULT_OUTPUT_MASK  & ~live));
    d->tube_output_mask     = (uint16_t)((d->tube_output_mask     & live) | (TUBE_DEFAULT_OUTPUT_MASK     & ~live));
    for (int g = 0; g < 7; g++) {
        d->upmix_v2.p0_ext.routes[g].out_mask &= keep;
        d->upmix_v2.p1_ext.routes[g].out_mask &= keep;
    }
}

// Read and validate a preset slot from flash in the current layout.  V45 onward is the
// flash copy itself; V21..V44 is rebuilt in the flash stage, valid while the
// region is held and until the next flash write.  NULL with *err when unusable.
static const PresetSlot *validate_slot(uint8_t slot, uint8_t *err) {
    const PresetSlot_v44 *s = (const PresetSlot_v44 *)SLOT_ADDR(slot);
    *err = PRESET_ERR_CRC;
    if (s->magic != SLOT_MAGIC) return NULL;
    if (s->slot_index != slot) return NULL;

    size_t data_len = slot_data_size_for_version(s->version);
    if (data_len == 0) return NULL;

    const uint8_t *data_start = (const uint8_t *)&s->filter_recipes;
    if (crc32_update(0, data_start, data_len) != s->crc32) return NULL;
    if (s->version >= SLOT_LAYOUT_VERSION) return SLOT_ADDR(slot);

    if (!transient_region_flash_holds()) {
        *err = PRESET_ERR_BUSY;   // stage owned by a bulk transfer; the caller retries
        return NULL;
    }
    PresetSlot *conv = (PresetSlot *)flash_stage_bytes;
    slot_from_v44(conv, s);
    return conv;
}

// ============================================================================
// PUBLIC PRESET API
// ============================================================================

// Loading or saving the active slot again leaves "previous" alone.
static void set_active(uint8_t slot) {
    if (slot != device_settings.index.last_active_slot)
        device_settings.index.previous_slot = (uint8_t)(device_settings.index.last_active_slot + 1);
    device_settings.index.last_active_slot = slot;
}

uint8_t preset_save(uint8_t slot) {
    if (slot >= PRESET_SLOTS) return PRESET_ERR_INVALID_SLOT;

    if (!settings_writable() || !flash_stage_held()) return PRESET_ERR_FLASH_WRITE;

    memset(flash_stage_bytes, 0xFF, FLASH_STAGE_BYTES);
    collect_live_state((PresetSlot *)flash_stage_bytes, slot);

    // Engage mute before flash writes to prevent audio glitches
    preset_mute_counter = flash_mute_hold_samples();
    preset_loading = true;
    __dmb();

    // Write slot to flash
    if (flash_write_stage(SLOT_SECTOR_OFFSET(slot), sizeof(PresetSlot)) != 0) {
        return PRESET_ERR_FLASH_WRITE;
    }

    device_settings.index.slot_occupied |= (1u << slot);
    set_active(slot);
    return settings_save(REC_BIT(REC_PRESET_INDEX));
}

bool preset_load_needs_stage(uint8_t slot) {
    if (slot >= PRESET_SLOTS) return false;
    return (device_settings.index.slot_occupied & (1u << slot)) && SLOT_ADDR(slot)->version < SLOT_LAYOUT_VERSION;
}

uint8_t preset_load(uint8_t slot) {
    if (slot >= PRESET_SLOTS) return PRESET_ERR_INVALID_SLOT;

    // NOTE: muting is now handled by prepare_pipeline_reset() in the main
    // loop caller, which also waits for Core 1 idle before we modify state.

    // Bracket the wholesale state rewrite so per-field param_write calls
    // are suppressed; notify_end_bulk() emits a single BULK_INVALIDATED.
    // PRESET_LOADED is pushed here (ahead of the bulk) so the host sees
    // the two events in order: preset-loaded, then invalidate.
    // A pre-V45 slot is rebuilt in the flash stage, so it needs the region even
    // when the caller could not take it; held until the reads below are done.
    // Without it nothing is touched or announced, so a retry starts clean.
    bool took_region = false;
    bool occupied = (device_settings.index.slot_occupied & (1u << slot)) != 0;
    if (occupied && SLOT_ADDR(slot)->version < SLOT_LAYOUT_VERSION && !transient_region_flash_holds()) {
        took_region = transient_region_flash_acquire();
        if (!took_region) return PRESET_ERR_BUSY;
    }

    notify_push_preset_loaded(slot);
    notify_begin_bulk(PARAM_SRC_PRESET);

    const PresetSlot *loaded_slot = NULL;
    if (occupied) {
        // Slot has user data — validate and load it
        uint8_t err;
        const PresetSlot *s = validate_slot(slot, &err);
        if (!s) {
            if (took_region) transient_region_flash_release();
            preset_loading = false;
            notify_end_bulk();
            return err;
        }
        apply_slot_to_live(s);
        loaded_slot = s;
    } else {
        // Slot not configured — apply factory defaults
        apply_factory_defaults();
    }
    // Runtime context switch: re-derive master volume AND physical IO config for
    // the loaded context (loaded_slot, or NULL for the empty/factory case).  In
    // each subsystem's independent mode this is a no-op so the live value
    // survives — loading a preset never changes a device-global setting.
    apply_master_volume_from_mode(loaded_slot, false);
    apply_output_config_from_mode(loaded_slot, false);

    // Recalculate filters and delays for the current sample rate
    extern volatile AudioState audio_state;
    float rate = (float)audio_state.freq;
    dsp_recalculate_all_filters(rate);
    dsp_update_delay_samples(rate);

    // Zero all delay line buffers.  Without this, stale audio from the
    // previous preset's delay lines bleeds through — e.g. switching from
    // a 40ms delay to 0ms would replay ~40ms of old audio as the write
    // index wraps past the old data.
    delay_lines_clear();
    limiter_reset_all();   // its lookahead rings are delay lines too

    // Transition Core 1 mode to match the new output enable state
    Core1Mode new_mode = derive_core1_mode();
    if (new_mode != core1_mode) {
        core1_mode = new_mode;
        __sev();  // Wake Core 1 to pick up mode change
    }

    // Best effort: the preset is loaded either way.  Last, as the save reuses the stage.
    set_active(slot);
    settings_save_or_defer(REC_BIT(REC_PRESET_INDEX));
    if (took_region) transient_region_flash_release();

    // Close the bulk bracket; emits one BULK_INVALIDATED with source=PRESET.
    notify_end_bulk();
    return PRESET_OK;
}

uint8_t preset_delete(uint8_t slot) {
    if (slot >= PRESET_SLOTS) return PRESET_ERR_INVALID_SLOT;
    if (!settings_writable()) return PRESET_ERR_FLASH_WRITE;

    __dmb();
    // The whole area, so no stale data stays in a second sector.  The caller holds the mute.
    flash_write_begin();
    flash_write_erase(SLOT_SECTOR_OFFSET(slot), SLOT_BYTES);
    flash_write_end();

    // The deleted slot stays selected if it was active.
    device_settings.index.slot_occupied &= ~(1u << slot);
    memset(device_settings.preset_names[slot], 0, PRESET_NAME_LEN);
    if (device_settings.index.previous_slot == slot + 1) device_settings.index.previous_slot = 0;
    settings_save_or_defer(REC_BIT(REC_PRESET_INDEX) | REC_BIT(REC_PRESET_NAMES));

    // If deleting the active slot, apply factory defaults to live state
    if (slot == device_settings.index.last_active_slot) {
        // Not PRESET_MUTE_SAMPLES: that would cut a pending hardware-mute hold short.
        preset_mute_counter = flash_mute_hold_samples();
        preset_loading = true;
        __dmb();

        apply_factory_defaults();
        // The active preset context is now empty — re-derive master volume and
        // physical IO the same way loading an empty preset does (with-preset =>
        // factory default, independent => untouched).
        apply_master_volume_from_mode(NULL, false);
        apply_output_config_from_mode(NULL, false);

        extern volatile AudioState audio_state;
        float rate = (float)audio_state.freq;
        dsp_recalculate_all_filters(rate);
        dsp_update_delay_samples(rate);

        // Transition Core 1 mode (factory defaults disable outputs 2+)
        Core1Mode new_mode = derive_core1_mode();
        if (new_mode != core1_mode) {
            core1_mode = new_mode;
            __sev();
        }
    }

    return PRESET_OK;
}

uint8_t preset_get_name(uint8_t slot, char *name_out) {
    if (slot >= PRESET_SLOTS) return PRESET_ERR_INVALID_SLOT;
    memcpy(name_out, device_settings.preset_names[slot], PRESET_NAME_LEN);
    return PRESET_OK;
}

uint8_t preset_set_name(uint8_t slot, const char *name) {
    if (slot >= PRESET_SLOTS) return PRESET_ERR_INVALID_SLOT;
    // Copy name with guaranteed NUL termination
    memset(device_settings.preset_names[slot], 0, PRESET_NAME_LEN);
    strncpy(device_settings.preset_names[slot], name, PRESET_NAME_LEN - 1);
    return settings_save(REC_BIT(REC_PRESET_NAMES));
}

uint8_t preset_set_startup(uint8_t mode, uint8_t default_slot) {
    if (mode > PRESET_STARTUP_LAST_ACTIVE) return PRESET_ERR_INVALID_SLOT;
    if (default_slot >= PRESET_SLOTS) return PRESET_ERR_INVALID_SLOT;
    device_settings.index.startup_mode = mode;
    device_settings.index.default_slot = default_slot;
    return settings_save(REC_BIT(REC_PRESET_INDEX));
}

void preset_set_output_config_mode(uint8_t mode) {
    if (mode > OUTPUT_CONFIG_MODE_WITH_PRESET) mode = OUTPUT_CONFIG_MODE_INDEPENDENT;
    device_settings.index.output_config_mode = mode;
    (void)settings_save(REC_BIT(REC_PRESET_INDEX));
}

void preset_set_master_volume_mode(uint8_t mode) {
    if (mode > MASTER_VOLUME_MODE_WITH_PRESET) mode = MASTER_VOLUME_MODE_INDEPENDENT;
    device_settings.index.master_volume_mode = mode;
    (void)settings_save(REC_BIT(REC_PRESET_INDEX));
}

uint8_t preset_get_previous(void) {
    uint8_t p = device_settings.index.previous_slot;
    return (p >= 1 && p <= PRESET_SLOTS) ? (uint8_t)(p - 1) : 0xFF;
}

// ============================================================================
// BOOT
// ============================================================================

void preset_boot_load(void) {
    settings_init();

    PresetIndex *ix = &device_settings.index;
    uint8_t slot = (ix->startup_mode == PRESET_STARTUP_LAST_ACTIVE) ? ix->last_active_slot
                                                                    : ix->default_slot;
    // An empty or unreadable slot starts at the factory defaults.
    const PresetSlot *s = NULL;
    uint8_t err;
    if (ix->slot_occupied & (1u << slot)) s = validate_slot(slot, &err);
    if (s) apply_slot_to_live(s);
    else   apply_factory_defaults();
    apply_master_volume_from_mode(s, true);
    apply_output_config_from_mode(s, true);

    ix->last_active_slot = slot;
    if (ix->previous_slot == slot + 1) ix->previous_slot = 0;
}

// ============================================================================
// FACTORY DEFAULTS
// ============================================================================

// Reset the live DSP state to factory defaults.
// Does NOT modify the stored records or active slot tracking.
static void apply_factory_defaults(void) {
    dsp_init_default_filters();

    // Preamp — reset all input channels to unity
    for (int i = 0; i < NUM_INPUT_CHANNELS; i++) {
        global_preamp_db[i]      = 0.0f;
        global_preamp_mul[i]     = (1 << 28);
        global_preamp_linear[i]  = 1.0f;
    }

    // Master volume is intentionally NOT touched here.  This resets only the
    // DSP processing chain; the master-volume ceiling is owned exclusively by
    // apply_master_volume_from_mode(), which the preset-*context* callers
    // (preset_load / preset_delete / preset_boot_load) invoke after this
    // returns.  flash_factory_reset() deliberately does not, so a factory reset
    // leaves the ceiling intact.  See
    // Documentation/Features/master_volume_independent_load.md.

    // Vendor user mute — session-only flag (not persisted); clear on factory
    // reset so a previously-asserted vendor mute doesn't leave the device
    // silent with no UI handle on it.  When called from flash_factory_reset()
    // and preset_load() the surrounding bulk bracket suppresses this notify
    // and emits BULK_INVALIDATED instead; from preset_delete() (active-slot
    // branch) and preset_boot_load() the notify fires bare — same pattern as
    // the pre-existing master-volume / lg-sound-sync notifies in those paths.
    // Defensive guard avoids a no-op notify when already false.
    if (user_mute) {
        user_mute = false;
        uint8_t v = 0;
        notify_param_write(offsetof(WireBulkParams, user_volume.user_mute),
                           sizeof(uint8_t), &v);
    }

    // Bypass
    bypass_master_eq = false;

    // Loudness
    loudness_enabled = false;
    loudness_treble_enabled = true;
    loudness_output_mask = LOUDNESS_DEFAULT_OUTPUT_MASK;
    loudness_ref_spl = 87.0f;
    loudness_intensity_pct = 100.0f;
    loudness_recompute_pending = true;

    // Crossfeed
    crossfeed_config.enabled = false;
    crossfeed_config.itd_enabled = true;
    crossfeed_config.preset = CROSSFEED_PRESET_DEFAULT;
    crossfeed_config.output_pair_mask = 0x01;
    crossfeed_config.custom_fc = 700.0f;
    crossfeed_config.custom_feed_db = 4.5f;
    crossfeed_update_pending = true;

    // Psychoacoustic bass
    psybass_config.enabled       = false;
    psybass_config.output_mask   = PSYBASS_DEFAULT_OUTPUT_MASK;
    psybass_config.cutoff_hz     = PSYBASS_DEFAULT_CUTOFF;
    psybass_config.harmonics_db  = PSYBASS_DEFAULT_HARMONICS;
    psybass_config.drive_db      = PSYBASS_DEFAULT_DRIVE;
    psybass_config.character_pct = PSYBASS_DEFAULT_CHARACTER;
    psybass_config.original_db   = PSYBASS_DEFAULT_ORIGINAL;
    psybass_update_pending = true;

    // Subharmonic synthesizer
    subharm_config.enabled     = false;
    subharm_config.output_mask = SUBHARM_DEFAULT_OUTPUT_MASK;
    subharm_config.low_db      = SUBHARM_DEFAULT_LOW;
    subharm_config.high_db     = SUBHARM_DEFAULT_HIGH;
    subharm_config.boost_db    = SUBHARM_DEFAULT_BOOST;
    subharm_config.top_db         = SUBHARM_DEFAULT_TOP;
    subharm_config.select_depth   = SUBHARM_DEFAULT_DEPTH;
    subharm_config.select_hold_ms = SUBHARM_DEFAULT_HOLD_MS;
    subharm_config.ceiling_db     = SUBHARM_DEFAULT_CEILING;
    subharm_config.select_mode    = SUBHARM_DEFAULT_SELECT_MODE;
    subharm_config.link_pairs     = SUBHARM_DEFAULT_LINK_PAIRS;
    // The one place solo is written outside its own vendor SET: a factory reset
    // must not leave the device monitoring the sub only.
    subharm_config.solo           = false;
    subharm_update_pending = true;

    // Tube preamp
    tube_config.enabled      = false;
    tube_config.tube_type    = TUBE_DEFAULT_TUBE_TYPE;
    tube_config.rectifier    = TUBE_DEFAULT_RECTIFIER;
    tube_config.xfmr_enabled = TUBE_DEFAULT_XFMR_ENABLED;
    tube_config.output_mask  = TUBE_DEFAULT_OUTPUT_MASK;
    tube_config.drive_db     = TUBE_DEFAULT_DRIVE;
    tube_config.bias_pct     = TUBE_DEFAULT_BIAS;
    tube_config.asym_db      = TUBE_DEFAULT_ASYM;
    tube_config.hardness_pct = TUBE_DEFAULT_HARDNESS;
    tube_config.sag_pct      = TUBE_DEFAULT_SAG;
    tube_config.xfmr_damping = TUBE_DEFAULT_XFMR_DAMPING;
    tube_config.xfmr_res_hz  = TUBE_DEFAULT_XFMR_RES;
    tube_config.mix_pct      = TUBE_DEFAULT_MIX;
    tube_config.trim_db      = TUBE_DEFAULT_TRIM;
    tube_update_pending = true;

    spatial_config_defaults(&spatial_config);
    spatial_update_pending = true;
    tone_config_defaults();
    tone_settings_loaded();

    // Output limiter: left to apply_output_config_from_mode() (see IO note above).

    // Stereo upmixer (RP2350-only): every profile disabled, default engine params.
#if PICO_RP2350
    for (int p = 0; p < UPMIX_NUM_PROFILES; p++) upmix_profile_defaults(&upmix_profiles[p]);
    upmix_update_pending = true;
#endif

    // Matrix mixer: stereo pass-through on first pair
    memset(&matrix_mixer, 0, sizeof(matrix_mixer));
    matrix_mixer.crosspoints[0][0].enabled = 1;
    matrix_mixer.crosspoints[0][0].gain_db = 0.0f;
    matrix_mixer.crosspoints[0][0].gain_linear = 1.0f;
    matrix_mixer.crosspoints[1][1].enabled = 1;
    matrix_mixer.crosspoints[1][1].gain_db = 0.0f;
    matrix_mixer.crosspoints[1][1].gain_linear = 1.0f;
    matrix_mixer.outputs[0].enabled = 1;
    matrix_mixer.outputs[0].gain_linear = 1.0f;
    matrix_mixer.outputs[1].enabled = 1;
    matrix_mixer.outputs[1].gain_linear = 1.0f;
    for (int out = 2; out < NUM_OUTPUT_CHANNELS; out++) {
        matrix_mixer.outputs[out].enabled = 0;
        matrix_mixer.outputs[out].gain_linear = 1.0f;
    }

    // Physical IO config (output pins/types, I2S MCK/BCK, SPDIF RX pin) is NOT
    // reset here — it is owned by apply_output_config_from_mode(), which the
    // preset-context callers invoke after this returns (WITH_PRESET → firmware
    // IO defaults; INDEPENDENT → device-global value preserved).  Mirrors how
    // master volume is left to apply_master_volume_from_mode().

    links_defaults(true);   // IN1/IN2, whose EQ and trim were reset alike above

    // Reset channel names to factory defaults (USB input, all-SPDIF outputs).
    // The source switch to USB is queued below; pass NULL for output_types so
    // the function uses its all-SPDIF fallback for naming purposes.
    for (int ch = 0; ch < NUM_CHANNELS; ch++)
        get_default_channel_name(ch, INPUT_SOURCE_USB, NULL, channel_names[ch]);

    // Volume Leveller
    leveller_config.enabled = LEVELLER_DEFAULT_ENABLED;
    leveller_config.amount = LEVELLER_DEFAULT_AMOUNT;
    leveller_config.speed = LEVELLER_DEFAULT_SPEED;
    leveller_config.max_gain_db = LEVELLER_DEFAULT_MAX_GAIN_DB;
    leveller_config.lookahead = LEVELLER_DEFAULT_LOOKAHEAD;
    leveller_config.gate_threshold_db = LEVELLER_DEFAULT_GATE_DB;
    leveller_config.detector_mask = LEVELLER_DEFAULT_DETECTOR_MASK;
    leveller_config.apply_mask = LEVELLER_DEFAULT_APPLY_MASK;
    leveller_update_pending = true;
    leveller_reset_pending = true;

    // Input source: default to USB through the deferred switch handler, never by
    // writing active_input_source.  Only the handler restores the USB rate and
    // nominal dividers.  Also retargets an in-flight switch to another source.
    if (active_input_source != INPUT_SOURCE_USB || input_source_change_pending)
        input_source_queue(INPUT_SOURCE_USB, INPUT_REQ_HAND);

    // LG Sound Sync — reset to firmware default (off).  Run through the
    // public setter so any side-effects (demote, restore vol_mul) fire
    // correctly if the feature happened to be active at the moment of
    // factory reset.  Inside flash_factory_reset() this is bracketed by
    // notify_begin_bulk(PARAM_SRC_FACTORY) so the PARAM_CHANGED is
    // suppressed in favor of the single trailing BULK_INVALIDATED.
    lg_sound_sync_set_enabled(LG_SOUND_SYNC_DEFAULT_ENABLED != 0);
}

void flash_factory_reset(void) {
    // Bracket so per-field writes in apply_factory_defaults() are suppressed
    // and the host sees exactly one BULK_INVALIDATED(source=FACTORY).
    notify_begin_bulk(PARAM_SRC_FACTORY);
    apply_factory_defaults();
    // Physical IO: WITH_PRESET => reset to firmware defaults (matches the old
    // factory-reset behavior); INDEPENDENT => leave the device-global config
    // intact (a DSP factory reset shouldn't wipe device-level wiring — same
    // philosophy as leaving the master-volume ceiling intact).
    apply_output_config_from_mode(NULL, false);
    notify_end_bulk();
}
