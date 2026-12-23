#ifndef BULK_PARAMS_H
#define BULK_PARAMS_H

/*
 * bulk_params.h — Wire format for bulk parameter transfer
 *
 * Defines a platform-independent binary format for transferring the complete
 * DSP state in a single USB control transfer.  Used for:
 *   - App startup (GET: read all params in one shot)
 *   - Post-preset-load UI sync (GET: refresh after preset switch)
 *   - Configuration restore (SET: apply a saved state)
 *
 * All multi-byte fields are little-endian (native ARM).  All float fields
 * are IEEE 754 single-precision.  Floats are at 4-byte-aligned offsets.
 *
 * Variable-dimension arrays (channels, outputs) are sized at platform
 * maximums.  The header's num_channels / num_output_channels fields tell
 * the host how many entries are valid; remaining entries are zero-padded.
 */

#include <stdint.h>
#include "channel_links.h"
#include <stdbool.h>

// Wire layout sizes, the RP2350 output, channel and pin counts.  The header
// counts say how many entries are live; the rest are zero (RP2040).
// Channel index space: [ inputs 0..NUM_INPUT_CHANNELS-1 ][ outputs ... ],
// matching the firmware NUM_CHANNELS layout.
#define WIRE_MAX_INPUT_CHANNELS   8   // RP2350 input channels
#define WIRE_MAX_OUTPUT_CHANNELS  8   // RP2350 output channels
#define WIRE_MAX_CHANNELS        16   // RP2350 channels
#define WIRE_MAX_BANDS           12   // Same on both
#define WIRE_MAX_PIN_OUTPUTS      4   // RP2350 output slots
#define WIRE_NAME_LEN            32   // Must match PRESET_NAME_LEN

#define WIRE_FORMAT_VERSION      40   // V40: tone controls appended (WireToneParams, 16 bytes). V39: channel links appended (WireLinkParams, 288 bytes). V38: the sub output is gone: num_output_channels 8/4 and num_pin_outputs 4/2 (RP2350/RP2040), and every output-, channel- and pin-dimensioned array shrinks by one entry; the pin section grows 8 to 16 bytes with the PWM right pins and quality levels; output type 2 is PWM; total 5920 bytes. V37: append AC-3 decode config section (8 bytes; enable, DRC mode and dialnorm mode stored PLUS ONE so an all-zero section reads as absent; both platforms). V36: append stereo spatializer section (32 bytes; both platforms). V35: append upmixer v2 section (116 bytes; profile 0's sources, active counts, back offset and routes, then profile 1 whole; RP2350, zeroed on RP2040). V34: input blocks; input-config spdif_rx_enabled_ext_p1 becomes spdif_rx_count and adat_input_enabled_p1 becomes input_enable_p1 (S/PDIF, I2S, ADAT switch mask + 1); sizes unchanged. V33 is unused: the ac3-dts-decode branch held it before landing as V37. V32: append output limiter section (108 bytes; per-output enable, link group, threshold, release; both platforms). V31: append tube preamp section (48 bytes; biased asymmetric waveshaper with sag and a damping-factor output stage, both platforms). V30: subharmonic synthesizer section grows 16 to 36 bytes (third band top_db, selectivity mode/depth/hold, sub ceiling, pair link); solo is runtime-only and stays off the wire. V29: append subharmonic synthesizer section (16 bytes; dbx-style octave divider, both platforms). V28: fourth selectable SPDIF input; input-config spdif_rx_pin_ext grows 2 to 3 entries, shifting the fields below it down one byte and consuming that section's last reserved byte (section size unchanged). V27: upmixer centre mode gains OFF (2), a surrounds-only setting that leaves L/R bit-exact; enum widening only, no struct or offset changes. V26: upmixer presence bell claims the upmix section reserved byte (int8, dB*2; struct sizes unchanged). V25: append upmixer section (44 bytes; RP2350 stereo upmixer, zeroed/ignored on RP2040). V24: ADAT input config (pin/enable/clock mode) claimed from the input-config reserved bytes (struct size unchanged). V23: append psybass section (24 bytes; psychoacoustic bass enhancement). V22: Linkwitz Transform target Q carried in the EQ WireBandParams reserved[2] bytes (uint16 LE, Q*512; zero for non-LT types; struct size unchanged). V21: I2S clock master/slave mode in the input-config section (claims one reserved byte; size unchanged). V20: crossfeed output_pair_mask replaces WireCrossfeedParams reserved byte; struct sizes unchanged. V19: loudness_output_mask replaces global reserved[2]; struct sizes unchanged. V18: leveller detector/apply channel masks (WireLevellerConfig grows 16 to 20 bytes). V17: append ADAT output config section (RP2350; zeroed/ignored on RP2040). V16: unified channel model (inputs are first-class channels with PEQ + metering; no "master"); matrix/preamp direct (8 inputs); compat-breaking, no migration.
#define WIRE_MAX_SPDIF_INSTANCES  4   // RP2350 max

// Platform IDs
#define WIRE_PLATFORM_RP2040      0
#define WIRE_PLATFORM_RP2350      1

// ============================================================================
// Section 1: Packet Header (16 bytes)
// ============================================================================
typedef struct __attribute__((packed)) {
    uint8_t  format_version;         // WIRE_FORMAT_VERSION
    uint8_t  platform_id;            // WIRE_PLATFORM_RP2040 or _RP2350
    uint8_t  num_channels;           // Actual channel count (6 or 16)
    uint8_t  num_output_channels;    // Actual output count (4 or 8)
    uint8_t  num_input_channels;     // Actual input count (2 or 8)
    uint8_t  max_bands;              // Bands per channel in this payload (12)
    uint16_t payload_length;         // Total packet size including header
    uint16_t fw_version_major;       // Firmware version
    uint16_t fw_version_minor;
    uint32_t reserved;               // Zero, future flags
} WireHeader;                        // 16 bytes

// ============================================================================
// Section 2: Global Parameters (16 bytes)
// ============================================================================
typedef struct __attribute__((packed)) {
    float    preamp_gain_db;         // Preamp gain
    uint8_t  bypass;                 // Master EQ bypass (0/1)
    uint8_t  loudness_enabled;       // Bit 0 on, bit 1 treble off (only while on): loudness_wire_enable()
    uint16_t loudness_output_mask;   // Bit k: loudness processes output channel k (V19+)
    float    loudness_ref_spl;       // Reference SPL
    float    loudness_intensity_pct; // Intensity percentage
} WireGlobalParams;                  // 16 bytes

// ============================================================================
// Section 3: Crossfeed Parameters (16 bytes)
// ============================================================================
typedef struct __attribute__((packed)) {
    uint8_t  enabled;                // Crossfeed on/off
    uint8_t  preset;                 // Preset index
    uint8_t  itd_enabled;            // ITD simulation on/off
    uint8_t  output_pair_mask;       // Bit p: crossfeed runs on output pair p (V20+)
    float    custom_fc;              // Custom crossover frequency (Hz)
    float    custom_feed_db;         // Custom feed level (dB)
    uint32_t reserved2;              // Future expansion
} WireCrossfeedParams;               // 16 bytes

// ============================================================================
// Section 4: Legacy Channel Gain/Mute (16 bytes)
// ============================================================================
// Retired: always sent as zero (0 dB, unmuted) and ignored on SET.
typedef struct __attribute__((packed)) {
    float    gain_db[3];
    uint8_t  mute[3];
    uint8_t  reserved;
} WireLegacyChannels;                // 16 bytes

// ============================================================================
// Section 5: Per-Channel Delays (fixed at WIRE_MAX_CHANNELS)
// ============================================================================
typedef struct __attribute__((packed)) {
    float    delay_ms[WIRE_MAX_CHANNELS];  // ms, zero-padded beyond num_channels
} WireChannelDelays;                 // 64 bytes (16 channels)

// ============================================================================
// Section 6: Matrix Crosspoint (8 bytes each)
// Layout: input 0 outputs 0..7, then input 1 outputs 0..7 (row-major);
// columns at and past num_output_channels are zero padding
// ============================================================================
typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  phase_invert;
    uint8_t  reserved[2];
    float    gain_db;
} WireCrosspoint;                    // 8 bytes

// ============================================================================
// Section 7: Matrix Output Channel (12 bytes each)
// ============================================================================
typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  mute;
    uint8_t  reserved[2];
    float    gain_db;
    float    delay_ms;
} WireOutputChannel;                 // 12 bytes

// ============================================================================
// Section 8: Pin Configuration (16 bytes)
// ============================================================================
// Per output slot: its data pin (a PWM slot's left pin), its PWM right pin and its
// PWM quality level.  Right pins travel with the pins (apply_pins); levels always apply.
typedef struct __attribute__((packed)) {
    uint8_t  num_pin_outputs;                  // 2 on RP2040, 4 on RP2350
    uint8_t  pins[WIRE_MAX_PIN_OUTPUTS];       // GPIO pin numbers, zero-padded
    uint8_t  pins_r[WIRE_MAX_PIN_OUTPUTS];     // PWM right-channel GPIOs, zero-padded
    uint8_t  pwm_levels[WIRE_MAX_PIN_OUTPUTS]; // OUTPUT_PWM_LEVEL_*, zero-padded
    uint8_t  reserved[3];
} WirePinConfig;                               // 16 bytes

// ============================================================================
// Section 9: EQ Band Parameters (16 bytes each)
// Layout: channel 0 bands 0..11, channel 1 bands 0..11, ... (row-major)
// ============================================================================
typedef struct __attribute__((packed)) {
    uint8_t  type;                   // Filter type enum
    uint8_t  bypass;                 // 1 = user-bypassed, anything else = active. See band_bypass_spec.md.
    uint8_t  reserved[2];            // Since V22: Linkwitz Transform target Q (uint16 LE, Q*512,
                                     // 0 = 0.707 default) when type == FILTER_LINKWITZ_TRANSFORM;
                                     // zero for all other types.
    float    freq;                   // Hz
    float    q;                      // Q factor
    float    gain_db;                // dB
} WireBandParams;                    // 16 bytes

// ============================================================================
// Section 10: Channel Names (512 bytes)
// ============================================================================
typedef struct __attribute__((packed)) {
    char names[WIRE_MAX_CHANNELS][WIRE_NAME_LEN];
} WireChannelNames;                  // 512 bytes (16 × 32)

// ============================================================================
// Section 11: I2S Configuration (16 bytes) — V3+
// ============================================================================
typedef struct __attribute__((packed)) {
    uint8_t  output_types[WIRE_MAX_SPDIF_INSTANCES]; // Per-slot: 0=S/PDIF, 1=I2S, 2=PWM
    uint8_t  bck_pin;                // BCK GPIO (LRCLK = BCK + 1)
    uint8_t  mck_pin;                // MCK GPIO
    uint8_t  mck_enabled;            // 0 = off, 1 = on
    uint8_t  mck_multiplier;         // 128 or 256
    // I2S clock-pin mode + slave pair.  Claimed from the reserved bytes with
    // "0 = absent, keep live" conventions so the wire layout/size and format
    // version are unchanged (old hosts send zeros here).  The mode needs a +1
    // sentinel because 0 (unified) is a meaningful value.
    uint8_t  clock_pin_mode_p1;      // 0 = absent; 1 = unified, 2 = split
    uint8_t  bck_pin_slave;          // Slave-mode BCK GPIO, LRCLK = +1 (0 = absent)
    uint8_t  reserved[6];            // Future expansion (must be 0)
} WireI2SConfig;                     // 16 bytes

// ============================================================================
// Section 12: Volume Leveller Configuration (20 bytes) — V4+
// ============================================================================
typedef struct __attribute__((packed)) {
    uint8_t  enabled;                // 0/1
    uint8_t  speed;                  // 0=Slow, 1=Medium, 2=Fast
    uint8_t  lookahead;              // 0/1 (10ms lookahead delay)
    uint8_t  reserved;
    float    amount;                 // 0.0-100.0 (compression strength %)
    float    max_gain_db;            // 0.0-35.0 (max boost for quiet content)
    float    gate_threshold_db;      // -96.0-0.0 (silence gate level dBFS)
    uint8_t  detector_mask;          // Bit k: input channel k feeds the detector (V18+)
    uint8_t  apply_mask;             // Bit k: gain applied to input channel k (V18+)
    uint8_t  reserved2[2];           // Pad to 4-byte multiple
} WireLevellerConfig;                // 20 bytes

// ============================================================================
// Section 13: Per-Channel Preamp Configuration (32 bytes)
// ============================================================================
typedef struct __attribute__((packed)) {
    float    preamp_db[WIRE_MAX_INPUT_CHANNELS]; // Per-input-channel preamp (dB), 0..7
} WirePreampConfig;                              // 32 bytes (8 inputs)

// ============================================================================
// Section 14: Master Volume (16 bytes) — V6+
// ============================================================================
typedef struct __attribute__((packed)) {
    float    master_volume_db;   // Device master volume: -128 (mute sentinel), -127..0 dB range
    uint8_t  reserved[12];       // Future expansion (pad to 16 bytes)
} WireMasterVolume;              // 16 bytes

// ============================================================================
// Section 15: Input Source Configuration (16 bytes) — V7+
// ============================================================================
typedef struct __attribute__((packed)) {
    uint8_t  input_source;           // InputSource enum (0=USB, 1=SPDIF, 2=I2S)
    uint8_t  spdif_rx_pin;          // SPDIF RX GPIO pin (applied on SET when apply_pins=true)
    uint8_t  i2s_rx_pin;             // I2S RX data GPIO, stereo pair 0 (V12+)
    uint8_t  i2s_input_rate;         // I2S input rate enum: 0=44100, 1=48000, 2=96000 (V12+)
    // I2S multichannel input (RP2350).  Claimed from the reserved bytes with a
    // 0 = "absent, keep live value" convention (matching i2s_rx_pin), so the
    // wire layout/size is unchanged and the format version need not bump.
    uint8_t  i2s_input_channels;     // Active I2S input channels: 2/4/6/8 (0 = absent)
    uint8_t  i2s_rx_pin_ext[3];      // I2S RX data GPIOs for stereo pairs 1..3 (0 = unset)
    // Optional SPDIF inputs 2..4 and the S/PDIF block count (V34), with the same
    // 0 = "absent, keep live value" convention as the I2S fields above.
    uint8_t  spdif_rx_pin_ext[3];    // SPDIF RX 2/3/4 GPIOs (0 = absent, keep live)
    uint8_t  spdif_rx_count;         // S/PDIF inputs in the block, 1..4 (0 = absent)
    uint8_t  i2s_clock_mode;         // I2S clock: 0=master, 1=slave.  Valid from wire V21;
                                     // pre-V21 readers see this as a reserved (zero) byte,
                                     // which decodes as master (the correct legacy default).
    // ADAT input pin and clock mode (V24+, RP2350) and the input block switches
    // (V34). Plus-one fields keep 0 as "absent", not "off".
    uint8_t  adat_input_pin;         // ADAT RX GPIO (0 = absent, keep live)
    uint8_t  input_enable_p1;        // INPUT_ENABLE_* mask + 1 (0 absent): S/PDIF, I2S, ADAT
    uint8_t  adat_clock_mode_p1;     // clock mode + 1 (0 absent, 1 master, 2 slave)
} WireInputConfig;                   // 16 bytes (full; no reserved bytes left)

// ============================================================================
// Section 16: LG Sound Sync (16 bytes) — V8+
// ============================================================================
//
// Per-preset toggle plus runtime observation of LG TV's volume/mute output.
// Only `enabled` is honored on bulk SET; `present`, `volume`, `muted` are
// runtime-only fields produced by the detection state machine and ignored
// on SET (a host pushing them would be claiming knowledge it cannot have).
//
// See Documentation/Features/lg_sound_sync_spec.md for protocol decoding,
// the detection hysteresis, and the host volume integration.  The struct
// layout intentionally matches LgSoundSyncStatus (lg_sound_sync.h) so the
// INPUT.LG_SOUND_SYNC_STATUS reply and the WireBulkParams
// section share one source of truth — no parallel field-list to drift.
typedef struct __attribute__((packed)) {
    uint8_t  enabled;                // 0/1 — user gate, honored on bulk SET
    uint8_t  present;                // 0/1 — detection state, read-only
    uint8_t  volume;                 // 0..100 (or 0xFF if never decoded), read-only
    uint8_t  muted;                  // 0/1 — last decoded mute, read-only
    uint8_t  reserved[12];           // Pad to 16 bytes (future fields here)
} WireLgSoundSync;                   // 16 bytes

// ============================================================================
// Section 17: User Volume / Mute (16 bytes) — V9+
// ============================================================================
//
// Vendor-channel user-perceived volume + mute.  `user_volume_db` mirrors the
// same quantity the UAC1 host slider drives (`audio_state.volume`), expressed
// here as float dB to match every other dB field in this packet.  `user_mute`
// is the standalone vendor mute (NOT audio_state.mute — they have different
// gating semantics in the audio pipeline; see Documentation/current_architecture.md
// "Volume & Mute").  Both fields are honored on bulk SET and roundtrip
// independently of UAC1 mute state.
//
// Layout fixed at 16 bytes for forward compatibility — extending in the
// future just shrinks `reserved`, leaving offsets stable.
typedef struct __attribute__((packed)) {
    float    user_volume_db;         // [-CENTER_VOLUME_INDEX, 0] dB; clamped on apply
    uint8_t  user_mute;              // 0/1 — vendor mute, always honored regardless of input source
    uint8_t  reserved[11];           // Pad to 16 bytes (future fields here)
} WireUserVolume;                    // 16 bytes

// ============================================================================
// Section 18: DAC Hardware Mute (16 bytes) — V10+
// ============================================================================
//
// Board-level configuration for an external DAC's MUTE pin.  Wire-stable
// layout that matches `DacHwMuteConfig` in dac_hw_mute.h exactly so the
// dispatcher can memcpy between them.  See dac_hw_mute.h and
// Documentation/Features/dac_hardware_mute_spec.md for field semantics.
typedef struct __attribute__((packed)) {
    uint8_t  enabled;                // 0 = feature off, 1 = on
    uint8_t  active_low;             // 1 = assert LOW to mute, 0 = assert HIGH
    uint8_t  pin;                    // GPIO; 0xFF = no pin
    uint8_t  reserved0;              // alignment for hold_ms
    uint16_t hold_ms;                // mute-attack hold before clock-stop
    uint16_t release_ms;             // post-clock-restart hold before unmute
    uint8_t  reserved[8];            // zero-fill
} WireDacHwMute;                     // 16 bytes

// ============================================================================
// Section 19: Crossover Bands (1024 bytes); V11+
// ============================================================================
//
// Per-channel crossover bands, layout exactly mirrors `eq[][]` but with
// MAX_XOVER_BANDS columns (4 vs 12 for EQ).  Wire band indices for crossover
// are XOVER_BAND_BASE..XOVER_BAND_BASE+MAX_XOVER_BANDS-1 (20..23) when
// addressed via vendor commands; see
// Documentation/Features/crossover_filters_spec.md.
// `band` field in WireBandParams (which the legacy EQ section also doesn't
// carry) is implicit in the section's array position; row index = channel,
// column index = local crossover-band index (0..3).
//
// `q` and `gain_db` are unused for crossover filter types (any value in the
// FILTER_XOVER_FIRST..FILTER_XOVER_LAST range); the design code ignores
// them, but they exist in the struct for wire-format parity with EQ.
// Master rows (channel 0..1, the CH_MASTER_* slots) are zeroed on collect
// and skipped on apply because crossovers are an output-channel-only
// feature; storage symmetry with EQ is a UI convenience, not a usable slot.
#define WIRE_MAX_XOVER_BANDS  4   // == MAX_XOVER_BANDS

typedef struct __attribute__((packed)) {
    WireBandParams bands[WIRE_MAX_CHANNELS][WIRE_MAX_XOVER_BANDS];  // 16 × 4 × 16 = 1024
} WireCrossoverConfig;                                              // 1024 bytes (input rows unused)

// ============================================================================
// Section 20: ADAT Output Configuration (8 bytes); V17+
// ============================================================================
//
// ADAT lightpipe output (RP2350 only); streams the 8 post-gain output channels
// as one ADAT frame per sample (see adat_output.h).  Zeroed on collect and
// ignored on apply on RP2040.  `pin == 0` on apply means the platform default
// (PICO_ADAT_PIN).
typedef struct __attribute__((packed)) {
    uint8_t  enabled;                // 0/1 configured enable (persisted intent)
    uint8_t  pin;                    // data GPIO (0 = platform default on apply)
    uint8_t  reserved[6];            // Pad to 8 bytes (future fields here)
} WireAdatConfig;                    // 8 bytes

// ============================================================================
// Section 21: Psychoacoustic Bass (24 bytes); V23+
// ============================================================================
//
// Missing-fundamental bass enhancement (see psybass.h and
// Documentation/Features/psychoacoustic_bass_spec.md).  One global parameter
// set applied to the output channels selected by output_mask.
typedef struct __attribute__((packed)) {
    uint8_t  enabled;                // 0/1
    uint8_t  reserved0;              // Zero
    uint16_t output_mask;            // Bit k: psybass processes output channel k
    float    cutoff_hz;              // Speaker LF limit, 30-300 Hz
    float    harmonics_db;           // Harmonic mix level, -24..+12 dB
    float    drive_db;               // Odd-path clipper drive, 0..18 dB
    float    character_pct;          // Even<->odd harmonic blend, 0..100
    float    original_db;            // Original low-band level, -60..0 dB
} WirePsybassParams;                 // 24 bytes

// ============================================================================
// Section 22: Stereo Upmixer (44 bytes); V25+ (presence byte V26+)
// ============================================================================
//
// RP2350-only upmixer (see upmix.h).  Profile 0, UpmixConfigPacket bytes 0..43;
// the rest of both profiles is section 26.  Zeroed on collect and ignored on apply on
// RP2040.  Float ranges are clamped downstream in upmix_compute_coefficients,
// so only enabled/mode fields need validation on apply.
typedef struct __attribute__((packed)) {
    uint8_t  enabled;                // 0/1
    uint8_t  center_mode;            // UPMIX_CENTER_* (0-2)
    uint8_t  surround_mode;          // UPMIX_SURROUND_* (0-2)
    int8_t   presence_q1;            // V26+: presence bell dB * 2 (was reserved)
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
} WireUpmixParams;                   // 44 bytes

// ============================================================================
// Section 23: Subharmonic Synthesizer (36 bytes); V29+ (V30 tail extension)
// ============================================================================
//
// dbx-style octave divider (see subharm.h and
// Documentation/Features/subharmonic_synth_spec.md).  One global parameter
// set applied to the output channels selected by output_mask.  `solo` is
// deliberately absent: it is runtime-only, so no saved blob can restore it.
typedef struct __attribute__((packed)) {
    uint8_t  enabled;                // 0/1
    uint8_t  reserved0;              // Zero
    uint16_t output_mask;            // Bit k: subharm processes output channel k
    float    low_db;                 // 24-36 Hz band level, -30..+6 dB (-30 = off)
    float    high_db;                // 36-56 Hz band level, -30..+6 dB (-30 = off)
    float    boost_db;               // LF boost bell, 0..+6 dB
    // V30 additions
    float    top_db;                 // 56-80 Hz band level, -30..+6 dB (-30 = off)
    float    select_depth;           // Selectivity depth, 0..100 %
    float    select_hold_ms;         // Selectivity hold time, 50..400 ms
    float    ceiling_db;             // Sub ceiling, -40..0 dBFS (0 = off)
    uint8_t  select_mode;            // SUBHARM_SELECT_* (0-2)
    uint8_t  link_pairs;             // 0/1: synthesize each pair from its mono sum
    uint8_t  reserved1[2];           // Zero
} WireSubharmParams;                 // 36 bytes

// ============================================================================
// Section 24: Tube Preamp (48 bytes); V31+
// ============================================================================
//
// One global parameter set, applied to the channels output_mask selects
// (see tube.h and Documentation/Features/tube_preamp_spec.md).  Apply copies
// the character fields verbatim: re-running the tube_type row lookup here
// would overwrite a saved Custom voicing.
typedef struct __attribute__((packed)) {
    uint8_t  enabled;                // 0/1
    uint8_t  tube_type;              // 0 = custom, 1..TUBE_TYPE_MAX
    uint8_t  rectifier;              // 0..TUBE_RECT_MAX
    uint8_t  xfmr_enabled;           // 0/1: output stage
    uint16_t output_mask;            // Bit k: tube processes output channel k
    uint8_t  reserved[2];            // Zero
    float    drive_db;               // Gain into the shaper, -30..24 dB
    float    bias_pct;               // Operating point, -100..+100 %
    float    asym_db;                // Negative-knee offset, -12..+12 dB
    float    hardness_pct;           // Cubic to quintic knee blend, 0..100
    float    sag_pct;                // Supply sag depth, 0..100 %
    float    xfmr_damping;           // Output-stage damping factor, 1..20
    float    xfmr_res_hz;            // Speaker resonance (bell centre), 30..150 Hz
    float    mix_pct;                // Dry/wet blend, 0..100 %
    float    trim_db;                // Wet-path level, -12..+12 dB
    float    reserved_f;             // Zero; holds the section at 48 bytes
} WireTubeParams;                    // 48 bytes

// ============================================================================
// Section 25: Output Limiter (96 bytes); V32+
// ============================================================================
//
// One record per output (see limiter.h and
// Documentation/Features/output_limiter_spec.md).  Entries past
// num_output_channels are zero on GET and ignored on SET.
typedef struct __attribute__((packed)) {
    uint8_t  enabled;                // 0/1
    uint8_t  link_group;             // 0 = unlinked, 1..4
    uint8_t  reserved[2];            // Zero
    float    threshold_db;           // Ceiling, -30..0 dBFS
    float    release_ms;             // 10..1000 ms
} WireLimiterOutput;                 // 12 bytes

typedef struct __attribute__((packed)) {
    WireLimiterOutput outputs[WIRE_MAX_OUTPUT_CHANNELS];
} WireLimiterParams;                 // 96 bytes

// ============================================================================
// Section 26: Upmixer v2 profiles (116 bytes); V35+
// ============================================================================
//
// Profile 0 keeps its first 44 bytes in section 22; this section holds its v2
// tail and the whole of profile 1.  Each part mirrors UpmixConfigPacket (upmix.h).
// Zeroed on collect and ignored on apply on RP2040.
typedef struct __attribute__((packed)) {
    uint16_t out_mask;               // bit k = output k
    int8_t   trim_q1;                // dB * 2, -80..+12
    uint8_t  flags;                  // bit 0 polarity invert
} WireUpmixRoute;                    // 4 bytes

typedef struct __attribute__((packed)) {
    uint8_t  src_a, src_b;           // source input channels
    uint8_t  active_counts;          // bit k = 2(k+1) input channels
    uint8_t  reserved;
    float    back_offset_ms;
    WireUpmixRoute routes[7];        // A', B', C, SA, SB, BA, BB
} WireUpmixExt;                      // 36 bytes

typedef struct __attribute__((packed)) {
    WireUpmixExt    p0_ext;          // profile 0, packet bytes 44..79
    WireUpmixParams p1;              // profile 1, packet bytes 0..43
    WireUpmixExt    p1_ext;          // profile 1, packet bytes 44..79
} WireUpmixV2Params;                 // 116 bytes

// ============================================================================
// Section 27: Stereo spatializer (32 bytes); V36+
// ============================================================================
//
// Both platforms.  Layout mirrors SpatialConfigPacket (spatial.h, spec 8.2).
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

// ============================================================================
// Section 28: AC-3 decode config (8 bytes); V37+
// ============================================================================
//
// Both platforms (see ac3_config.h).  Each field is stored PLUS ONE: 0 means
// absent and keeps the live value.
typedef struct __attribute__((packed)) {
    uint8_t enabled_p1;        // 1 off, 2 on
    uint8_t drc_mode_p1;       // 1 off, 2 full, 3 half
    uint8_t dialnorm_mode_p1;  // 1 ignore, 2 apply
    uint8_t reserved[5];
} WireAc3Params;                     // 8 bytes

// ============================================================================
// Section 29: Channel links (288 bytes); V39+
// ============================================================================
//
// Both platforms, same entries as LINK.ENTRY (see channel_links.h).
typedef struct __attribute__((packed)) {
    ChannelLink entries[MAX_CHANNEL_LINKS];
} WireLinkParams;                    // 288 bytes

// ============================================================================
// Section 30: Tone controls (16 bytes); V40+
// ============================================================================
//
// Both platforms.  Layout mirrors ToneConfigPacket (tone.h).
typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  reserved;
    uint16_t output_mask;            // bit k = output k
    float    bass_db;                // -12..+12, as are the next two
    float    treble_db;
    float    tilt_db;
} WireToneParams;                    // 16 bytes

// ============================================================================
// Complete Packet
// ============================================================================
typedef struct __attribute__((packed)) {
    WireHeader          header;          //   16
    WireGlobalParams    global;          //   16
    WireCrossfeedParams crossfeed;       //   16
    WireLegacyChannels  legacy;          //   16
    WireChannelDelays   delays;          //   64  (16 channels)
    WireCrosspoint      crosspoints[WIRE_MAX_INPUT_CHANNELS][WIRE_MAX_OUTPUT_CHANNELS];  // 512 (8×8)
    WireOutputChannel   outputs[WIRE_MAX_OUTPUT_CHANNELS];               //   96
    WirePinConfig       pins;            //   16
    WireBandParams      eq[WIRE_MAX_CHANNELS][WIRE_MAX_BANDS];           // 3072 (16×12)
    WireChannelNames    channel_names;   //  512  (16 channels)
    WireI2SConfig       i2s_config;      //   16
    WireLevellerConfig  leveller;        //   20
    WirePreampConfig    preamp;          //   32  (8 inputs)
    WireMasterVolume    master_volume;   //   16
    WireInputConfig     input_config;    //   16
    WireLgSoundSync     lg_sound_sync;   //   16
    WireUserVolume      user_volume;     //   16
    WireDacHwMute       dac_hw_mute;     //   16
    WireCrossoverConfig crossovers;      // 1024 (16×4; input rows unused)
    WireAdatConfig      adat_config;     //    8
    WirePsybassParams   psybass;         //   24  (V23+)
    WireUpmixParams     upmix;           //   44  (V25+)
    WireSubharmParams   subharm;         //   36  (V29+; 36 bytes at V30)
    WireTubeParams      tube;            //   48  (V31+)
    WireLimiterParams   limiter;         //   96  (V32+)
    WireUpmixV2Params   upmix2;          //  116  (V35+)
    WireSpatialParams   spatial;         //   32  (V36+)
    WireAc3Params       ac3;             //    8  (V37+)
    WireLinkParams      links;           //  288  (V39+)
    WireToneParams      tone;            //   16  (V40+)
} WireBulkParams;                        // Total: 6224 bytes (V40)

#define WIRE_BULK_PARAMS_SIZE  sizeof(WireBulkParams)

// Backward compatibility is intentionally broken at V16 (unified channel model).
// Only the current full-size layout is accepted; there are no legacy size
// anchors or per-section version gates; every section is always present.
// bulk_params_apply() rejects any payload whose format_version != current or
// whose length != sizeof(WireBulkParams).

// Shared bulk transfer buffer size.  Every writer bounds itself by
// sizeof(WireBulkParams); the RTA bands-all response is asserted to fit.
#define WIRE_BULK_BUF_SIZE     WIRE_BULK_PARAMS_SIZE

// Collect current live DSP state into wire format
void bulk_params_collect(WireBulkParams *out);

// Apply wire format to live DSP state.  Returns 0 on success, nonzero on error.
// Caller must recalculate filters and delays after this returns.
// If apply_pins is true (output_config_mode WITH_PRESET), the output pin
// assignments and the output limiter settings from the payload are applied.
int bulk_params_apply(const WireBulkParams *in, bool apply_pins);

#endif // BULK_PARAMS_H
