#ifndef BULK_PARAMS_H
#define BULK_PARAMS_H

/*
 * bulk_params.h: the whole live state as one little-endian struct, for STORE.ALL_PARAMS. A preset
 * stores the same sections as records (sound_records.h), so a section only grows at its end and
 * any change of layout raises WIRE_FORMAT_VERSION. Version history: current_architecture.md
 * "Bulk Parameter Transfer".
 */

#include <stdint.h>
#include <stdbool.h>
#include "channel_links.h"
#include "limiter.h"
#include "wiring_record.h"

// Arrays have the RP2350 sizes; the header's counts say how many entries are live, the rest are 0.
// Channels are numbered inputs first: [ inputs ][ outputs ], as NUM_CHANNELS.
#define WIRE_MAX_INPUT_CHANNELS   8
#define WIRE_MAX_OUTPUT_CHANNELS  8
#define WIRE_MAX_CHANNELS        16
#define WIRE_MAX_BANDS           12
#define WIRE_MAX_XOVER_BANDS      4
#define WIRE_NAME_LEN            32   // PRESET_NAME_LEN

#define WIRE_FORMAT_VERSION      41

// Platform IDs
#define WIRE_PLATFORM_RP2040      0
#define WIRE_PLATFORM_RP2350      1

typedef struct __attribute__((packed)) {
    uint8_t  format_version;         // WIRE_FORMAT_VERSION
    uint8_t  platform_id;            // WIRE_PLATFORM_RP2040 or _RP2350
    uint8_t  num_channels;           // 6 or 16
    uint8_t  num_output_channels;    // 4 or 8; two per output slot
    uint8_t  num_input_channels;     // 2 or 8
    uint8_t  max_bands;              // bands per channel (12)
    uint16_t payload_length;         // sizeof(WireBulkParams)
    uint16_t fw_version_major;
    uint16_t fw_version_minor;
    uint32_t flags;                  // WIRE_FLAG_*, a GET sends 0
} WireHeader;                        // 16 bytes

// On a SET: apply the preset options and the device sections too. Without it only the sound changes.
#define WIRE_FLAG_DEVICE  0x00000001u

// ============================================================================
// Sound: what every preset stores
// ============================================================================

typedef struct __attribute__((packed)) {
    uint8_t  bypass;                 // master EQ bypass, 0/1
    uint8_t  reserved[3];
} WireBypass;                        // 4 bytes

typedef struct __attribute__((packed)) {
    uint8_t  enabled;                // 0/1
    uint8_t  treble;                 // 0/1: compensate the treble too
    uint16_t output_mask;            // bit k = output k
    float    ref_spl;
    float    intensity_pct;
} WireLoudnessParams;                // 12 bytes

typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  preset;
    uint8_t  itd_enabled;
    uint8_t  output_pair_mask;       // bit p = output pair p
    float    custom_fc;              // Hz
    float    custom_feed_db;
    uint32_t reserved2;
} WireCrossfeedParams;               // 16 bytes

typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  phase_invert;
    uint8_t  reserved[2];
    float    gain_db;
} WireCrosspoint;                    // 8 bytes

typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  mute;
    uint8_t  reserved[2];
    float    gain_db;
    float    delay_ms;
} WireOutputChannel;                 // 12 bytes

// Every channel. The output rows repeat outputs[].delay_ms, which wins on a SET.
typedef struct __attribute__((packed)) {
    float    delay_ms[WIRE_MAX_CHANNELS];
} WireChannelDelays;                 // 64 bytes

typedef struct __attribute__((packed)) {
    uint8_t  type;                   // FILTER_*
    uint8_t  bypass;                 // exactly 1 = bypassed (band_bypass_spec.md)
    uint8_t  reserved[2];            // Linkwitz Transform: target Q * 512, u16; else 0
    float    freq;                   // Hz
    float    q;
    float    gain_db;
} WireBandParams;                    // 16 bytes

typedef struct __attribute__((packed)) {
    char names[WIRE_MAX_CHANNELS][WIRE_NAME_LEN];
} WireChannelNames;                  // 512 bytes

typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  speed;                  // 0 slow, 1 medium, 2 fast
    uint8_t  lookahead;
    uint8_t  reserved;
    float    amount;                 // %
    float    max_gain_db;
    float    gate_threshold_db;
    uint8_t  detector_mask;          // bit k: input k feeds the detector
    uint8_t  apply_mask;             // bit k: gain applied to input k
    uint8_t  reserved2[2];
} WireLevellerConfig;                // 20 bytes

typedef struct __attribute__((packed)) {
    float    preamp_db[WIRE_MAX_INPUT_CHANNELS];
} WirePreampConfig;                  // 32 bytes

// psybass.h, psychoacoustic_bass_spec.md
typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  reserved0;
    uint16_t output_mask;
    float    cutoff_hz;              // 30..300
    float    harmonics_db;           // -24..+12
    float    drive_db;               // 0..18
    float    character_pct;
    float    original_db;            // -60..0
} WirePsybassParams;                 // 24 bytes

// subharm.h, subharmonic_synth_spec.md. Solo is a monitoring switch, so it is not here.
typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  reserved0;
    uint16_t output_mask;
    float    low_db;                 // 24-36 Hz band, -30..+6 (-30 = off), as are the next two bands
    float    high_db;                // 36-56 Hz
    float    boost_db;               // 0..+6
    float    top_db;                 // 56-80 Hz
    float    select_depth;           // %
    float    select_hold_ms;         // 50..400
    float    ceiling_db;             // -40..0 dBFS (0 = off)
    uint8_t  select_mode;            // SUBHARM_SELECT_*
    uint8_t  link_pairs;
    uint8_t  reserved1[2];
} WireSubharmParams;                 // 36 bytes

// tube.h, tube_preamp_spec.md
typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  tube_type;              // 0 = custom, 1..TUBE_TYPE_MAX
    uint8_t  rectifier;              // 0..TUBE_RECT_MAX
    uint8_t  xfmr_enabled;           // output stage
    uint16_t output_mask;
    uint8_t  reserved[2];
    float    drive_db;               // -30..24
    float    bias_pct;               // -100..+100
    float    asym_db;                // -12..+12
    float    hardness_pct;
    float    sag_pct;
    float    xfmr_damping;           // 1..20
    float    xfmr_res_hz;            // 30..150
    float    mix_pct;
    float    trim_db;                // -12..+12
    float    reserved_f;
} WireTubeParams;                    // 48 bytes

// Layout of SpatialConfigPacket (spatial.h).
typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  mode;                   // 0 width, 1 crosstalk cancellation
    uint8_t  pair_mask;              // bit p = output pair p
    uint8_t  reserved;
    float    width_pct;
    float    bass_width_pct;
    float    shelf_hz;
    float    span_deg;
    float    atten_db;
    float    mid_pct;
    float    trim_db;
} WireSpatialParams;                 // 32 bytes

// One upmixer profile, the layout of UpmixConfigPacket (upmix.h). All zero on RP2040.
typedef struct __attribute__((packed)) {
    uint16_t out_mask;               // bit k = output k
    int8_t   trim_q1;                // dB * 2, -80..+12
    uint8_t  flags;                  // bit 0 polarity invert
} WireUpmixRoute;                    // 4 bytes

typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  center_mode;            // UPMIX_CENTER_*
    uint8_t  surround_mode;          // UPMIX_SURROUND_*
    int8_t   presence_q1;            // dB * 2
    float    strength_pct;
    float    center_width_pct;
    float    corr_threshold_pct;
    float    attack_ms;
    float    release_ms;
    float    detector_hpf_hz;
    float    surround_delay_ms;
    float    surround_hpf_hz;
    float    surround_lpf_hz;
    float    decorr_pct;
    uint8_t  src_a, src_b;           // source input channels
    uint8_t  active_counts;          // bit k = 2(k+1) input channels
    uint8_t  reserved;
    float    back_offset_ms;
    WireUpmixRoute routes[7];        // A', B', C, SA, SB, BA, BB
} WireUpmixProfile;                  // 80 bytes
#define WIRE_UPMIX_PROFILES  2

// channel_links.h
typedef struct __attribute__((packed)) {
    ChannelLink entries[MAX_CHANNEL_LINKS];
} WireLinkParams;                    // 288 bytes

// Layout of ToneConfigPacket (tone.h).
typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  mode;                   // TONE_MODE_*; unknown values load as Standard
    uint16_t output_mask;
    float    bass_db;                // -12..+12, as are the next two
    float    treble_db;
    float    tilt_db;
} WireToneParams;                    // 16 bytes

// ============================================================================
// The active preset's options, then the device. A SET applies them with WIRE_FLAG_DEVICE only.
// ============================================================================

typedef struct __attribute__((packed)) {
    uint8_t  recall;                 // PRESET_RECALL_* (preset_store.h)
    uint8_t  reserved[3];
} WirePresetOptions;                 // 4 bytes

// The preset's own when recall has PRESET_RECALL_WIRING, else the device's.
typedef struct __attribute__((packed)) {
    WiringRecord record;
    uint8_t  reserved;
} WireWiring;                        // 44 bytes

typedef struct __attribute__((packed)) {
    uint8_t  source;                 // INPUT_SOURCE_*
    uint8_t  reserved[3];
} WireInputSource;                   // 4 bytes

typedef struct __attribute__((packed)) {
    float    master_volume_db;       // -128 = muted, else -127..0
    uint8_t  reserved[12];
} WireMasterVolume;                  // 16 bytes

typedef struct __attribute__((packed)) {
    float    user_volume_db;         // -CENTER_VOLUME_INDEX..0
    uint8_t  user_mute;              // the vendor mute, not audio_state.mute
    uint8_t  reserved[11];
} WireUserVolume;                    // 16 bytes

// Layout of LgSoundSyncStatus (lg_sound_sync.h). Only `enabled` counts on a SET.
typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  present;                // detected now
    uint8_t  volume;                 // 0..100, 0xFF = never decoded
    uint8_t  muted;
    uint8_t  reserved[12];
} WireLgSoundSync;                   // 16 bytes

// Layout of DacHwMuteConfig (dac_hw_mute.h).
typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  active_low;             // 1 = low mutes
    uint8_t  pin;                    // 0xFF = none
    uint8_t  reserved0;
    uint16_t hold_ms;
    uint16_t release_ms;
    uint8_t  reserved[8];
} WireDacHwMute;                     // 16 bytes

typedef LimiterOutputConfig WireLimiterOutput;
typedef struct __attribute__((packed)) {
    WireLimiterOutput outputs[WIRE_MAX_OUTPUT_CHANNELS];
} WireLimiterParams;                 // 96 bytes

// Layout of Ac3Config (ac3_config.h), padded.
typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  drc_mode;               // AC3_DRC_*
    uint8_t  dialnorm_mode;          // AC3_DIALNORM_*
    uint8_t  reserved[5];
} WireAc3Params;                     // 8 bytes

// ============================================================================
// Complete packet
// ============================================================================
typedef struct __attribute__((packed)) WireBulkParams {
    WireHeader          header;                                                 //    0
    WireBypass          bypass;                                                 //   16
    WireLoudnessParams  loudness;                                               //   20
    WireCrossfeedParams crossfeed;                                              //   32
    WireCrosspoint      crosspoints[WIRE_MAX_INPUT_CHANNELS][WIRE_MAX_OUTPUT_CHANNELS]; // 48
    WireOutputChannel   outputs[WIRE_MAX_OUTPUT_CHANNELS];                      //  560
    WireChannelDelays   delays;                                                 //  656
    WirePreampConfig    preamp;                                                 //  720
    WireBandParams      eq[WIRE_MAX_CHANNELS][WIRE_MAX_BANDS];                  //  752
    WireBandParams      crossovers[WIRE_MAX_OUTPUT_CHANNELS][WIRE_MAX_XOVER_BANDS]; // 3824, by output
    WireChannelNames    channel_names;                                          // 4336
    WireLevellerConfig  leveller;                                               // 4848
    WirePsybassParams   psybass;                                                // 4868
    WireSubharmParams   subharm;                                                // 4892
    WireTubeParams      tube;                                                   // 4928
    WireSpatialParams   spatial;                                                // 4976
    WireUpmixProfile    upmix[WIRE_UPMIX_PROFILES];                             // 5008
    WireLinkParams      links;                                                  // 5168
    WireToneParams      tone;                                                   // 5456
    WirePresetOptions   preset;                                                 // 5472
    WireWiring          wiring;                                                 // 5476
    WireInputSource     input;                                                  // 5520
    WireMasterVolume    master_volume;                                          // 5524
    WireUserVolume      user_volume;                                            // 5540
    WireLgSoundSync     lg_sound_sync;                                          // 5556
    WireDacHwMute       dac_hw_mute;                                            // 5572
    WireLimiterParams   limiter;                                                // 5588
    WireAc3Params       ac3;                                                    // 5684
} WireBulkParams;                                                               // 5692 bytes

#define WIRE_BULK_PARAMS_SIZE  sizeof(WireBulkParams)

// Shared bulk transfer buffer size.  Every writer bounds itself by
// sizeof(WireBulkParams); the RTA bands-all response is asserted to fit.
#define WIRE_BULK_BUF_SIZE     WIRE_BULK_PARAMS_SIZE

// Live state to wire format.
void bulk_params_collect(WireBulkParams *out);

// Why this firmware would refuse the header: 0, or -2 platform, -3 channel counts, -4 version or size.
int bulk_params_check(const WireHeader *h);

// Wire format to live state, main loop only, muted. Returns bulk_params_check().
// The caller must then call sound_state_replaced().
int bulk_params_apply(const WireBulkParams *in);

#endif // BULK_PARAMS_H
