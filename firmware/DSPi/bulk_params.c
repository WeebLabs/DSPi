/*
 * bulk_params.c — Bulk parameter collect/apply for DSPi
 *
 * Snapshots the entire live DSP state into the wire format (GET), or
 * applies a received wire-format payload back to live state (SET).
 *
 * bulk_params_apply() writes to the same globals as
 * apply_slot_to_live() in flash_storage.c but does NOT recalculate
 * filters or delays — the caller must do that.
 */

#include "bulk_params.h"
#include "config.h"
#include "audio_input.h"
#include "dsp_pipeline.h"
#include "crossover.h"
#include "usb_audio.h"
#include "loudness.h"     // loudness_wire_enable
#include "crossfeed.h"
#include "leveller.h"
#include "lg_sound_sync.h"
#include "dac_hw_mute.h"
#include "settings_records.h"
#include "wiring_record.h"
#include "adat_output.h"
#include "upmix.h"     // upmix_config / upmix_update_pending (RP2350; header body #if-guarded)
#include "tube.h"      // tube_config / tube_update_pending
#include "spatial.h"   // spatial codec / spatial_update_pending
#include "tone.h"
#include "limiter.h"   // limiter_config / limiter_update_pending
#include "ac3_config.h" // ac3_config / ac3_config_sanitize
#include "notify.h"
#include "vc_pins.h"

#include <string.h>
#include <math.h>
#include <assert.h>  // _Static_assert
#include <stddef.h>  // offsetof

#include "hardware/sync.h"    // __dmb()

// LgSoundSyncStatus (lg_sound_sync.h, used by INPUT.LG_SOUND_SYNC_STATUS)
// and WireLgSoundSync (this file's WireBulkParams section) must have
// identical wire layout — bulk_params_collect() field-copies between them
// and the host SDK consumes both via the same parser.  If they ever drift
// (someone adds a field to one but not the other), this static assert
// fails at compile time before silent struct mismatches reach runtime.
_Static_assert(sizeof(WireInputConfig) == 16,
               "input-config additions must be claimed from this section's "
               "reserved bytes; growing it shifts every later wire offset");
_Static_assert(sizeof(WireLgSoundSync) == sizeof(LgSoundSyncStatus),
               "WireLgSoundSync and LgSoundSyncStatus must have identical layout");
_Static_assert(sizeof(WireUpmixParams) == 44, "V25 upmixer section must be 44 bytes");
// Wire ABI pins: hosts hard-code these numbers (see upmixer_spec.md).  A
// mid-struct edit that shifts them must bump WIRE_FORMAT_VERSION instead.
_Static_assert(offsetof(WireBulkParams, upmix) == 5540,
               "V25 upmixer section must sit at wire offset 5540");
_Static_assert(sizeof(WireSubharmParams) == 36, "V30 subharm section must be 36 bytes");
_Static_assert(offsetof(WireBulkParams, subharm) == 5584,
               "V29 subharm section must sit at wire offset 5584");
_Static_assert(sizeof(WireTubeParams) == 48, "V31 tube section must be 48 bytes");
_Static_assert(offsetof(WireBulkParams, tube) == 5620,
               "V31 tube section must sit at wire offset 5620");
_Static_assert(sizeof(WireLimiterParams) == 96, "limiter section must be 96 bytes");
_Static_assert(offsetof(WireBulkParams, limiter) == 5668,
               "V32 limiter section must sit at wire offset 5668");
_Static_assert(sizeof(WireUpmixV2Params) == 116, "V35 upmixer v2 section must be 116 bytes");
_Static_assert(offsetof(WireBulkParams, upmix2) == 5764,
               "V35 upmixer v2 section must sit at wire offset 5764");
_Static_assert(sizeof(WireSpatialParams) == 32 && sizeof(WireSpatialParams) == sizeof(SpatialConfigPacket),
               "V36 spatializer section must be 32 bytes, layout-identical to SpatialConfigPacket");
_Static_assert(offsetof(WireBulkParams, spatial) == 5880,
               "V36 spatializer section must sit at wire offset 5880");
_Static_assert(sizeof(WireAc3Params) == 8, "V37 AC-3 section must be 8 bytes");
_Static_assert(offsetof(WireBulkParams, ac3) == 5912,
               "V37 AC-3 section must sit at wire offset 5912");
_Static_assert(sizeof(WirePinConfig) == 16, "V38 pin section must be 16 bytes");
_Static_assert(offsetof(WireBulkParams, links) == 5920 && sizeof(WireLinkParams) == 288,
               "V39 link section must be 288 bytes at wire offset 5920");
_Static_assert(offsetof(WireBulkParams, tone) == 6208 && sizeof(WireToneParams) == sizeof(ToneConfigPacket),
               "V40 tone section must be 16 bytes at wire offset 6208");
_Static_assert(sizeof(WireBulkParams) == 6224, "V40 wire total must be 6224 bytes");
_Static_assert(NUM_OUTPUT_CHANNELS <= WIRE_MAX_OUTPUT_CHANNELS &&
               NUM_CHANNELS <= WIRE_MAX_CHANNELS &&
               NUM_INPUT_CHANNELS <= WIRE_MAX_INPUT_CHANNELS &&
               NUM_PIN_OUTPUTS <= WIRE_MAX_PIN_OUTPUTS,
               "live counts must fit the wire maxima");
#if PICO_RP2350
_Static_assert(NUM_OUTPUT_CHANNELS == WIRE_MAX_OUTPUT_CHANNELS && NUM_CHANNELS == WIRE_MAX_CHANNELS &&
               NUM_PIN_OUTPUTS == WIRE_MAX_PIN_OUTPUTS, "RP2350 fills the wire arrays: no dead entries");
#endif
#if PICO_RP2350
// upmix_notify_config() and collect/apply map packet offsets onto these sections.
_Static_assert(sizeof(WireUpmixParams) == UPMIX_PACKET_V1_SIZE &&
               sizeof(WireUpmixParams) + sizeof(WireUpmixExt) == sizeof(UpmixConfigPacket) &&
               offsetof(UpmixConfigPacket, back_offset_ms) - UPMIX_PACKET_V1_SIZE == offsetof(WireUpmixExt, back_offset_ms) &&
               offsetof(UpmixConfigPacket, routes) - UPMIX_PACKET_V1_SIZE == offsetof(WireUpmixExt, routes),
               "UpmixConfigPacket must be WireUpmixParams then WireUpmixExt");
#endif

// External variables (defined in usb_audio.c)
extern volatile float global_preamp_db[NUM_INPUT_CHANNELS];
extern volatile float master_volume_db;
extern volatile float master_volume_linear;
extern volatile int32_t master_volume_q15;
extern volatile bool user_mute;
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

// Must match the vendor setters exactly, or a bulk push leaves different gains
// than the per-parameter path for the same gain_db.
static float db_to_linear(float db) {
    if (db <= -120.0f) return 0.0f;
    if (db >=  +80.0f) db = 80.0f;
    return powf(10.0f, db / 20.0f);
}

// ============================================================================
// COLLECT: Live state → wire format
// ============================================================================

void bulk_params_collect(WireBulkParams *out) {
    memset(out, 0, sizeof(*out));

    // Header
    out->header.format_version = WIRE_FORMAT_VERSION;
#if PICO_RP2350
    out->header.platform_id = WIRE_PLATFORM_RP2350;
#else
    out->header.platform_id = WIRE_PLATFORM_RP2040;
#endif
    out->header.num_channels = NUM_CHANNELS;
    out->header.num_output_channels = NUM_OUTPUT_CHANNELS;
    out->header.num_input_channels = NUM_INPUT_CHANNELS;
    out->header.max_bands = MAX_BANDS;
    out->header.payload_length = sizeof(WireBulkParams);
    out->header.fw_version_major = FW_VERSION_MAJOR;
    out->header.fw_version_minor = FW_VERSION_MINOR;

    // Global params
    out->global.preamp_gain_db = global_preamp_db[0];  // Legacy field: channel 0
    out->global.bypass = bypass_master_eq ? 1 : 0;
    out->global.loudness_enabled = loudness_wire_enable(loudness_enabled, loudness_treble_enabled);
    out->global.loudness_output_mask = loudness_output_mask;
    out->global.loudness_ref_spl = loudness_ref_spl;
    out->global.loudness_intensity_pct = loudness_intensity_pct;

    // Crossfeed
    out->crossfeed.enabled = crossfeed_config.enabled ? 1 : 0;
    out->crossfeed.preset = crossfeed_config.preset;
    out->crossfeed.itd_enabled = crossfeed_config.itd_enabled ? 1 : 0;
    out->crossfeed.output_pair_mask = crossfeed_config.output_pair_mask;
    out->crossfeed.custom_fc = crossfeed_config.custom_fc;
    out->crossfeed.custom_feed_db = crossfeed_config.custom_feed_db;

    // Delays
    for (int i = 0; i < NUM_CHANNELS; i++) {
        out->delays.delay_ms[i] = channel_delays_ms[i];
    }

    // Matrix crosspoints — inputs 0..N_in-1, direct (row-major).
    for (int in = 0; in < NUM_INPUT_CHANNELS; in++) {
        for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
            out->crosspoints[in][o].enabled = matrix_mixer.crosspoints[in][o].enabled;
            out->crosspoints[in][o].phase_invert = matrix_mixer.crosspoints[in][o].phase_invert;
            out->crosspoints[in][o].gain_db = matrix_mixer.crosspoints[in][o].gain_db;
        }
    }

    // Matrix outputs
    for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
        out->outputs[o].enabled = matrix_mixer.outputs[o].enabled;
        out->outputs[o].mute = matrix_mixer.outputs[o].mute;
        out->outputs[o].gain_db = matrix_mixer.outputs[o].gain_db;
        out->outputs[o].delay_ms = matrix_mixer.outputs[o].delay_ms;
    }

    // Pin config (always included in GET regardless of include_pins setting)
    out->pins.num_pin_outputs = NUM_PIN_OUTPUTS;
    for (int i = 0; i < NUM_PIN_OUTPUTS; i++) {
        out->pins.pins[i] = output_pins[i];
        out->pins.pins_r[i] = output_pins_r[i];
        out->pins.pwm_levels[i] = output_pwm_level_eventual((uint8_t)i);
    }

    // EQ bands
    for (int ch = 0; ch < NUM_CHANNELS; ch++) {
        for (int b = 0; b < MAX_BANDS; b++) {
            out->eq[ch][b].type = filter_recipes[ch][b].type;
            out->eq[ch][b].bypass = (filter_recipes[ch][b].bypass == 1) ? 1 : 0;
            // LT bands carry the target Q (Q*512) in reserved[2] LE; zero otherwise.
            if (filter_recipes[ch][b].type == FILTER_LINKWITZ_TRANSFORM) {
                uint16_t qp = peq_qp_x512[ch][b];
                out->eq[ch][b].reserved[0] = (uint8_t)(qp & 0xFF);
                out->eq[ch][b].reserved[1] = (uint8_t)(qp >> 8);
            } else {
                out->eq[ch][b].reserved[0] = 0;
                out->eq[ch][b].reserved[1] = 0;
            }
            out->eq[ch][b].freq = filter_recipes[ch][b].freq;
            out->eq[ch][b].q = filter_recipes[ch][b].Q;
            out->eq[ch][b].gain_db = filter_recipes[ch][b].gain_db;
        }
    }

    // Channel names
    for (int ch = 0; ch < NUM_CHANNELS; ch++) {
        memcpy(out->channel_names.names[ch], channel_names[ch], PRESET_NAME_LEN);
    }

    // I2S configuration (V3)
    {
        extern uint8_t output_types[];
        extern uint8_t i2s_bck_pin;
        extern uint8_t i2s_mck_pin;
        extern bool    i2s_mck_enabled;
        extern uint16_t i2s_mck_multiplier;
        memset(&out->i2s_config, 0, sizeof(out->i2s_config));
        memcpy(out->i2s_config.output_types, output_types, NUM_SPDIF_INSTANCES);
        out->i2s_config.bck_pin = i2s_bck_pin;
        // Clock-pin mode + slave BCK: +1 encoding so 0 stays "absent/keep-live".
        out->i2s_config.clock_pin_mode_p1 = (uint8_t)(i2s_clock_pin_mode + 1);
        out->i2s_config.bck_pin_slave = i2s_bck_pin_slave;
        out->i2s_config.mck_pin = i2s_mck_pin;
        out->i2s_config.mck_enabled = i2s_mck_enabled ? 1 : 0;
        out->i2s_config.mck_multiplier = (i2s_mck_multiplier == 256) ? 1 : 0;  // 0=128x, 1=256x
    }

    // Volume Leveller (V4+)
    out->leveller.enabled = leveller_config.enabled ? 1 : 0;
    out->leveller.speed = leveller_config.speed;
    out->leveller.lookahead = leveller_config.lookahead ? 1 : 0;
    out->leveller.amount = leveller_config.amount;
    out->leveller.max_gain_db = leveller_config.max_gain_db;
    out->leveller.gate_threshold_db = leveller_config.gate_threshold_db;
    out->leveller.detector_mask = leveller_config.detector_mask;
    out->leveller.apply_mask = leveller_config.apply_mask;

    // Per-channel preamp (V6+)
    for (int i = 0; i < NUM_INPUT_CHANNELS && i < WIRE_MAX_INPUT_CHANNELS; i++)
        out->preamp.preamp_db[i] = global_preamp_db[i];

    // Master volume (V6+)
    out->master_volume.master_volume_db = master_volume_db;

    // Input source configuration (V7+; I2S fields V12+)
    out->input_config.input_source = active_input_source;
    out->input_config.spdif_rx_pin = spdif_rx_pin;
    out->input_config.i2s_rx_pin = i2s_rx_pin[0];
    out->input_config.i2s_input_rate = i2s_rate_encode(i2s_input_rate);
    out->input_config.i2s_input_channels = i2s_input_channels;
    for (int p = 0; p < 3; p++)
        out->input_config.i2s_rx_pin_ext[p] =
            (p + 1 < I2S_RX_MAX_PAIRS) ? i2s_rx_pin[p + 1] : 0;
    for (int i = 0; i < SPDIF_RX_NUM_INPUTS - 1; i++)
        out->input_config.spdif_rx_pin_ext[i] = spdif_rx_pin_ext[i];
    out->input_config.spdif_rx_count = spdif_rx_count;
    // I2S clock master/slave mode (V21+).
    out->input_config.i2s_clock_mode = i2s_clock_mode;
    // ADAT input pin (0xFF unset → 0 absent), block switches + 1, ADAT mode + 1.
    out->input_config.adat_input_pin        = (adat_input_pin == 0xFF) ? 0 : adat_input_pin;
    out->input_config.input_enable_p1       = (uint8_t)(input_enable_mask() + 1);
    out->input_config.adat_clock_mode_p1    = (uint8_t)(adat_clock_mode + 1);

    // LG Sound Sync (V8+).  All four fields are filled here so a single
    // GET round-trips both the user toggle and the runtime observation.
    // bulk_params_apply() honors only `enabled`; the other three are
    // produced by the detection state machine and have no meaningful
    // host-pushable value.
    {
        LgSoundSyncStatus s;
        lg_sound_sync_get_status(&s);
        out->lg_sound_sync.enabled = s.enabled;
        out->lg_sound_sync.present = s.present;
        out->lg_sound_sync.volume  = s.volume;
        out->lg_sound_sync.muted   = s.muted;
    }

    // User volume / mute (V9+).  audio_state.volume is in 8.8 fixed-point
    // dB; convert to float so the wire field matches the vendor command's
    // float dB convention and every other dB field in this packet.
    out->user_volume.user_volume_db = (float)audio_state.volume / 256.0f;
    out->user_volume.user_mute      = user_mute ? 1 : 0;

    // DAC hardware mute (V10+).  Pulled from the module's live config
    // (the stored value is a settings record).  The struct
    // layout matches WireDacHwMute byte-for-byte so we can copy directly.
    {
        DacHwMuteConfig hw;
        dac_hw_mute_get_config(&hw);
        memcpy(&out->dac_hw_mute, &hw, sizeof(out->dac_hw_mute));
    }

    // Crossover bands (V11+).  Mirror PEQ's per-band copy but with the
    // crossover-side recipe array.  Master rows (channel < CH_OUT_1) are
    // zeroed: crossovers are an output-channel-only feature, and emitting
    // their live state on master rows would mislead the host into thinking
    // crossover bands exist for inputs.
    for (int ch = 0; ch < NUM_CHANNELS; ch++) {
        bool is_master = (ch < CH_OUT_1);
        for (int b = 0; b < MAX_XOVER_BANDS; b++) {
            WireBandParams *wb = &out->crossovers.bands[ch][b];
            if (is_master) {
                memset(wb, 0, sizeof(*wb));
                continue;
            }
            wb->type    = xover_recipes[ch][b].type;
            wb->bypass  = (xover_recipes[ch][b].bypass == 1) ? 1 : 0;
            wb->reserved[0] = 0;
            wb->reserved[1] = 0;
            wb->freq    = xover_recipes[ch][b].freq;
            wb->q       = xover_recipes[ch][b].Q;
            wb->gain_db = xover_recipes[ch][b].gain_db;
        }
    }

    // ADAT output configuration (V17+).  RP2350 only; the whole section (including
    // reserved) stays zeroed on RP2040 from the memset above.
#if PICO_RP2350
    out->adat_config.enabled = adat_output_config_enabled() ? 1 : 0;
    out->adat_config.pin     = adat_output_pin();
#endif

    // Psychoacoustic bass (V23+).  One global config: enabled + output mask +
    // five float parameters, copied straight from the live config.
    out->psybass.enabled       = psybass_config.enabled ? 1 : 0;
    out->psybass.reserved0     = 0;
    out->psybass.output_mask   = psybass_config.output_mask;
    out->psybass.cutoff_hz     = psybass_config.cutoff_hz;
    out->psybass.harmonics_db  = psybass_config.harmonics_db;
    out->psybass.drive_db      = psybass_config.drive_db;
    out->psybass.character_pct = psybass_config.character_pct;
    out->psybass.original_db   = psybass_config.original_db;

    // Subharmonic synthesizer (V29+).  One global config copied straight in.
    out->subharm.enabled     = subharm_config.enabled ? 1 : 0;
    out->subharm.reserved0   = 0;
    out->subharm.output_mask = subharm_config.output_mask;
    out->subharm.low_db      = subharm_config.low_db;
    out->subharm.high_db     = subharm_config.high_db;
    out->subharm.boost_db    = subharm_config.boost_db;
    out->subharm.top_db         = subharm_config.top_db;
    out->subharm.select_depth   = subharm_config.select_depth;
    out->subharm.select_hold_ms = subharm_config.select_hold_ms;
    out->subharm.ceiling_db     = subharm_config.ceiling_db;
    out->subharm.select_mode    = subharm_config.select_mode;
    out->subharm.link_pairs     = subharm_config.link_pairs ? 1 : 0;
    out->subharm.reserved1[0]   = 0;
    out->subharm.reserved1[1]   = 0;

    // Tube preamp (V31+).  One global config copied straight from live state.
    out->tube.enabled      = tube_config.enabled ? 1 : 0;
    out->tube.tube_type    = tube_config.tube_type;
    out->tube.rectifier    = tube_config.rectifier;
    out->tube.xfmr_enabled = tube_config.xfmr_enabled ? 1 : 0;
    out->tube.output_mask  = tube_config.output_mask;
    out->tube.reserved[0]  = 0;
    out->tube.reserved[1]  = 0;
    out->tube.drive_db     = tube_config.drive_db;
    out->tube.bias_pct     = tube_config.bias_pct;
    out->tube.asym_db      = tube_config.asym_db;
    out->tube.hardness_pct = tube_config.hardness_pct;
    out->tube.sag_pct      = tube_config.sag_pct;
    out->tube.xfmr_damping = tube_config.xfmr_damping;
    out->tube.xfmr_res_hz  = tube_config.xfmr_res_hz;
    out->tube.mix_pct      = tube_config.mix_pct;
    out->tube.trim_db      = tube_config.trim_db;
    out->tube.reserved_f   = 0.0f;

    // Output limiter (V32+).  One record per output; the rest stay zeroed.
    for (int k = 0; k < NUM_OUTPUT_CHANNELS; k++) {
        out->limiter.outputs[k].enabled      = limiter_config[k].enabled ? 1 : 0;
        out->limiter.outputs[k].link_group   = limiter_config[k].link_group;
        out->limiter.outputs[k].threshold_db = limiter_config[k].threshold_db;
        out->limiter.outputs[k].release_ms   = limiter_config[k].release_ms;
    }

    // Stereo spatializer (V36+), both platforms.
    {
        SpatialConfigPacket sp;
        spatial_config_to_packet(&sp);
        memcpy(&out->spatial, &sp, sizeof(sp));
    }

    // AC-3 decode config (V37+), each field PLUS ONE.
    out->ac3.enabled_p1       = (uint8_t)(ac3_config.enabled + 1);
    out->ac3.drc_mode_p1      = (uint8_t)(ac3_config.drc_mode + 1);
    out->ac3.dialnorm_mode_p1 = (uint8_t)(ac3_config.dialnorm_mode + 1);

    // Channel links (V39+).
    memcpy(out->links.entries, channel_links, sizeof(out->links.entries));

    // Tone controls (V40+).
    {
        ToneConfigPacket tp;
        tone_config_to_packet(&tp);
        memcpy(&out->tone, &tp, sizeof(tp));
    }

    // Stereo upmixer (V25+).  RP2350 only; the whole section (including reserved)
    // stays zeroed on RP2040 from the memset above.
#if PICO_RP2350
    UpmixConfigPacket pkt;
    upmix_config_to_packet(0, &pkt);   // layout identity asserted above
    memcpy(&out->upmix, &pkt, sizeof(out->upmix));
    memcpy(&out->upmix2.p0_ext, (const uint8_t *)&pkt + UPMIX_PACKET_V1_SIZE, sizeof(out->upmix2.p0_ext));
    upmix_config_to_packet(1, &pkt);
    memcpy(&out->upmix2.p1, &pkt, sizeof(out->upmix2.p1));
    memcpy(&out->upmix2.p1_ext, (const uint8_t *)&pkt + UPMIX_PACKET_V1_SIZE, sizeof(out->upmix2.p1_ext));
#endif
}

// ============================================================================
// APPLY: Wire format → live state
// ============================================================================

int bulk_params_apply(const WireBulkParams *in, bool apply_pins) {
#if PICO_RP2350
    if (in->header.platform_id != WIRE_PLATFORM_RP2350)
        return -2;
#else
    if (in->header.platform_id != WIRE_PLATFORM_RP2040)
        return -2;
#endif

    if (in->header.num_channels != NUM_CHANNELS)
        return -3;
    if (in->header.num_input_channels != NUM_INPUT_CHANNELS)
        return -3;
    if (in->header.num_output_channels != NUM_OUTPUT_CHANNELS)
        return -3;
    // Backward compatibility is intentionally broken at V16: accept ONLY the
    // current full-size layout.  Every section is then guaranteed present, so
    // the apply path below is unconditional (no per-version gates).
    if (in->header.format_version != WIRE_FORMAT_VERSION ||
        in->header.payload_length != sizeof(WireBulkParams))
        return -4;

    // Bracket the wholesale state rewrite.  Per-field writes are suppressed
    // and one BULK_INVALIDATED(source=BULK_SET) is emitted at notify_end_bulk().
    notify_begin_bulk(PARAM_SRC_BULK_SET);

    bypass_master_eq = (in->global.bypass != 0);

    // Any non-zero enables; with loudness off the stored treble choice is kept.
    loudness_enabled = (in->global.loudness_enabled != 0);
    if (loudness_enabled) loudness_treble_enabled = !(in->global.loudness_enabled & 2);
    loudness_output_mask = in->global.loudness_output_mask;
    loudness_ref_spl = in->global.loudness_ref_spl;
    loudness_intensity_pct = in->global.loudness_intensity_pct;
    loudness_recompute_pending = true;

    // Crossfeed
    crossfeed_config.enabled = (in->crossfeed.enabled != 0);
    crossfeed_config.preset = in->crossfeed.preset;
    crossfeed_config.itd_enabled = (in->crossfeed.itd_enabled != 0);
    crossfeed_config.output_pair_mask = in->crossfeed.output_pair_mask & ((1u << NUM_SPDIF_INSTANCES) - 1);
    crossfeed_config.custom_fc = in->crossfeed.custom_fc;
    crossfeed_config.custom_feed_db = in->crossfeed.custom_feed_db;
    crossfeed_update_pending = true;

    // Delays
    for (int i = 0; i < NUM_CHANNELS; i++) {
        channel_delays_ms[i] = in->delays.delay_ms[i];
    }

    // Matrix crosspoints — inputs 0..N_in-1, direct.
    for (int inp = 0; inp < NUM_INPUT_CHANNELS; inp++) {
        for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
            matrix_mixer.crosspoints[inp][o].enabled = in->crosspoints[inp][o].enabled;
            matrix_mixer.crosspoints[inp][o].phase_invert = in->crosspoints[inp][o].phase_invert;
            float db = in->crosspoints[inp][o].gain_db;
            if (isfinite(db)) {   // non-finite keeps the live gain, as the vendor setter does
                matrix_mixer.crosspoints[inp][o].gain_db = db;
                matrix_mixer.crosspoints[inp][o].gain_linear = db_to_linear(db);
            }
        }
    }

    // Matrix outputs
    for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
        matrix_mixer.outputs[o].enabled = in->outputs[o].enabled;
        matrix_mixer.outputs[o].mute = in->outputs[o].mute;
        float db = in->outputs[o].gain_db;
        if (isfinite(db)) {
            matrix_mixer.outputs[o].gain_db = db;
            matrix_mixer.outputs[o].gain_linear = db_to_linear(db);
        }
        matrix_mixer.outputs[o].delay_ms = in->outputs[o].delay_ms;
        channel_delays_ms[CH_OUT_1 + o] = in->outputs[o].delay_ms;
    }

    // Pins: one proposed config from the payload, judged as a unit and installed
    // (vc_pins.h, pin_availability_query_spec.md section 7). Fields the payload leaves
    // absent (0, or +1-encoded 0) keep their live value. Without apply_pins the
    // SPDIF, I2S RX and ADAT input fields stay live as well.
    PinConfig pc;
    pin_config_capture(&pc);
    if (input_source_change_pending) pc.input_source = pending_input_source;
    if (i2s_clock_mode_change_pending) pc.clock_mode = pending_i2s_clock_mode;
    uint8_t old_types[NUM_SPDIF_INSTANCES];
    memcpy(old_types, output_types, NUM_SPDIF_INSTANCES);
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        uint8_t t = in->i2s_config.output_types[i];
        pc.output_types[i] = (t < OUTPUT_TYPE_COUNT) ? t : OUTPUT_TYPE_SPDIF;
    }
    if (apply_pins) {
        memcpy(pc.output_pins, in->pins.pins, NUM_PIN_OUTPUTS);
        memcpy(pc.output_pins_r, in->pins.pins_r, NUM_PIN_OUTPUTS);
        if (in->input_config.spdif_rx_pin != 0) pc.spdif_rx_pin[0] = in->input_config.spdif_rx_pin;
        for (int i = 0; i < SPDIF_RX_NUM_INPUTS - 1; i++)
            if (in->input_config.spdif_rx_pin_ext[i] != 0)
                pc.spdif_rx_pin[i + 1] = in->input_config.spdif_rx_pin_ext[i];
        uint8_t cnt = in->input_config.spdif_rx_count;
        if (cnt >= 1 && cnt <= SPDIF_RX_NUM_INPUTS) pc.spdif_rx_count = cnt;
        uint8_t en = in->input_config.input_enable_p1;
        if (en >= 1 && en <= INPUT_ENABLE_MASK + 1) {
            en = (uint8_t)(en - 1);
            pc.spdif_rx_enabled = (en & INPUT_ENABLE_SPDIF) ? 1 : 0;
            pc.i2s_rx_enabled = (en & INPUT_ENABLE_I2S) ? 1 : 0;
#if PICO_RP2350
            pc.adat_rx_enabled = (en & INPUT_ENABLE_ADAT) ? 1 : 0;
#endif
        }

        if (in->input_config.i2s_rx_pin != 0) pc.i2s_rx_pin[0] = in->input_config.i2s_rx_pin;
#if I2S_RX_MAX_PAIRS > 1
        for (int p = 1; p < I2S_RX_MAX_PAIRS; p++)
            if (in->input_config.i2s_rx_pin_ext[p - 1] != 0)
                pc.i2s_rx_pin[p] = in->input_config.i2s_rx_pin_ext[p - 1];
#endif
        uint8_t ch = in->input_config.i2s_input_channels;
        if ((ch == 2 || ch == 4 || ch == 6 || ch == 8) && ch / 2 <= I2S_RX_MAX_PAIRS)
            pc.i2s_rx_pairs = (uint8_t)(ch / 2);
#if PICO_RP2350
        if (in->input_config.adat_input_pin != 0) pc.adat_rx_pin = in->input_config.adat_input_pin;
#endif
    }
    pc.mck_pin = in->i2s_config.mck_pin;
    pc.mck_enabled = (in->i2s_config.mck_enabled != 0);
    pc.bck_pin[0] = in->i2s_config.bck_pin;
    if (in->i2s_config.bck_pin_slave != 0) pc.bck_pin[1] = in->i2s_config.bck_pin_slave;
    if (in->i2s_config.clock_pin_mode_p1 != 0 && (uint8_t)(in->i2s_config.clock_pin_mode_p1 - 1) <= 1)
        pc.clock_pin_mode = (uint8_t)(in->i2s_config.clock_pin_mode_p1 - 1);
    if (in->input_config.i2s_clock_mode <= 1) pc.clock_mode = in->input_config.i2s_clock_mode;
#if PICO_RP2350
    pc.adat_tx_enabled = (in->adat_config.enabled != 0);
    pc.adat_tx_pin = (in->adat_config.pin != 0) ? in->adat_config.pin : PICO_ADAT_PIN;
#endif
    if (input_source_valid(in->input_config.input_source))
        pc.input_source = in->input_config.input_source;
    // The pushed source and the one the device is listening to, or switching to, keep their
    // blocks on, so selecting an input and switching its block on can share one payload.
    pin_config_admit_source(&pc, pc.input_source);
    pin_config_admit_source(&pc, active_input_source);
    if (input_source_change_pending) pin_config_admit_source(&pc, pending_input_source);
    // A DAC mute section with bad timing or a pin that can never work is ignored whole.
    DacHwMuteConfig dac;
    _Static_assert(sizeof(dac) == sizeof(in->dac_hw_mute), "WireDacHwMute and DacHwMuteConfig must match");
    memcpy(&dac, &in->dac_hw_mute, sizeof(dac));
    if (dac_hw_mute_scalars_valid(&dac) &&
        (dac.pin == DAC_HW_MUTE_PIN_NONE || is_valid_gpio_pin(dac.pin))) {
        pc.has_dac_mute = 1;
        pc.dac_mute_enabled = (dac.enabled != 0);
        pc.dac_mute_pin = dac.pin;
    }

    PinValidateResult pin_res;
    pin_restore_apply(&pc, 0, &pin_res);
    output_pwm_levels_restore(in->pins.pwm_levels, old_types, false);
    i2s_mck_multiplier = (in->i2s_config.mck_multiplier == 1) ? 256 : 128;
    if (pc.has_dac_mute) {
        dac.enabled = pc.dac_mute_enabled;
        dac.pin = pc.dac_mute_pin;
        dac_hw_mute_apply_live(&dac);
        device_settings.dac_mute = dac;
        settings_defer(REC_BIT(REC_DAC_MUTE));
    }

    // EQ bands
    for (int ch = 0; ch < NUM_CHANNELS; ch++) {
        for (int b = 0; b < MAX_BANDS; b++) {
            filter_recipes[ch][b].channel = ch;
            filter_recipes[ch][b].band = b;
            filter_recipes[ch][b].type = in->eq[ch][b].type;
            // Normalize at the boundary: 0xFF padding from legacy hosts
            // must not accidentally bypass the band.
            filter_recipes[ch][b].bypass = (in->eq[ch][b].bypass == 1) ? 1 : 0;
            filter_recipes[ch][b].freq = in->eq[ch][b].freq;
            filter_recipes[ch][b].Q = in->eq[ch][b].q;
            filter_recipes[ch][b].gain_db = in->eq[ch][b].gain_db;
            // LT target Q rides in reserved[2] (Q*512 LE); zero for non-LT types.
            // Caller recomputes all filters after apply returns.
            if (in->eq[ch][b].type == FILTER_LINKWITZ_TRANSFORM) {
                peq_qp_x512[ch][b] = (uint16_t)(in->eq[ch][b].reserved[0] |
                                                (in->eq[ch][b].reserved[1] << 8));
            } else {
                peq_qp_x512[ch][b] = 0;
            }
        }
    }

    // Channel names
    for (int ch = 0; ch < NUM_CHANNELS; ch++) {
        memcpy(channel_names[ch], in->channel_names.names[ch], PRESET_NAME_LEN);
        channel_names[ch][PRESET_NAME_LEN - 1] = '\0';  // Enforce NUL termination
    }

    // Volume Leveller
    {
        leveller_config.enabled = (in->leveller.enabled != 0);
        leveller_config.speed = in->leveller.speed;
        leveller_config.lookahead = (in->leveller.lookahead != 0);
        leveller_config.amount = in->leveller.amount;
        leveller_config.max_gain_db = in->leveller.max_gain_db;
        leveller_config.gate_threshold_db = in->leveller.gate_threshold_db;
        leveller_config.detector_mask = in->leveller.detector_mask;
        leveller_config.apply_mask = in->leveller.apply_mask;
    }
    leveller_update_pending = true;
    leveller_reset_pending = true;

    // Per-channel preamp.  The legacy global.preamp_gain_db field is ignored:
    // this section is always present and supersedes it.
    for (int i = 0; i < NUM_INPUT_CHANNELS; i++)
        update_preamp((uint8_t)i, in->preamp.preamp_db[i]);

    // Master volume (bulk params always applies, ignoring the persistence mode).
    // Delegated to update_master_volume() for consistent clamping and to emit
    // a device→host notification via interrupt EP 0x83.
    {
        update_master_volume(in->master_volume.master_volume_db);  // non-finite keeps live
    }

    // Input source, as the pin validation left it (a switch whose pins could not
    // claim was dropped there).
    {
        // Gated on selectable inside: the block install above runs first.
        // A bulk apply that restates the input already playing or queued is not a choice of input.
        uint8_t target = input_source_change_pending ? pending_input_source : active_input_source;
        input_source_request(pc.input_source, pc.input_source == target ? INPUT_REQ_RESTATE : INPUT_REQ_HAND);
    }

    // I2S input rate.  Store only; the bulk_params_pending handler in main.c
    // owns triggering a deferred rate change after it restarts the input, and
    // an input-source switch picks the rate up on its own.
    i2s_input_rate = i2s_rate_decode(in->input_config.i2s_input_rate);

    // I2S clock master/slave mode (V21+).  Deferred, same semantics as the
    // vendor path: the main loop rebuilds I2S clocking when the source is live.
    if (pc.clock_mode != i2s_clock_mode || i2s_clock_mode_change_pending) {
        pending_i2s_clock_mode = pc.clock_mode;
        __dmb();
        i2s_clock_mode_change_pending = true;
    }

    // ADAT input clock master/slave mode (V24+).  Deferred like i2s_clock_mode;
    // the main-loop handler applies dormant or live and notifies at apply time.
    // enc PLUS ONE on the wire: 0 = absent (keep live), 1 = master, 2 = slave.
    {
        uint8_t enc = in->input_config.adat_clock_mode_p1;
        if (enc == 1 || enc == 2) {
            uint8_t m = (uint8_t)(enc - 1);
            if (m != adat_clock_mode || adat_clock_mode_change_pending) {
                pending_adat_clock_mode = m;
                __dmb();
                adat_clock_mode_change_pending = true;
            }
        }
    }

    // LG Sound Sync (V8+ payloads).  Only `enabled` is honored — the
    // other three fields are runtime observations the host cannot push.
    // Using the public setter ensures any side-effects (demote on
    // disable, streak reset on enable) fire correctly; the PARAM_CHANGED
    // notification it emits is suppressed by the bulk bracket and
    // replaced by a single BULK_INVALIDATED at end.
    lg_sound_sync_set_enabled(in->lg_sound_sync.enabled != 0);

    // User volume + mute (V9+ payloads).  Routed through update_user_volume()
    // so the same clamp/encode/apply funnel runs as on ROUTE.USER_VOLUME
    // (vol_mul + loudness coefficient pointer move together, LG cache is
    // invalidated).  user_mute is a plain bool so the apply is just a
    // store + notify_param_write, suppressed by the bulk bracket.
    {
        update_user_volume(in->user_volume.user_volume_db);
        user_mute = (in->user_volume.user_mute != 0);
        uint8_t mv = user_mute ? 1 : 0;
        notify_param_write(offsetof(WireBulkParams, user_volume.user_mute),
                           sizeof(uint8_t), &mv);
    }

    // Crossover bands.  Output rows applied; input rows skipped (crossover is
    // output-channel-only).  Band-field is always overwritten with the wire
    // index `XOVER_BAND_BASE + i` so a stale local index in the payload cannot
    // trigger the live-edit misrouting bug described in crossover_filters_spec.md.
    for (int ch = CH_OUT_1; ch < NUM_CHANNELS; ch++) {
        for (int b = 0; b < MAX_XOVER_BANDS; b++) {
            const WireBandParams *wb = &in->crossovers.bands[ch][b];
            xover_recipes[ch][b].channel = (uint8_t)ch;
            xover_recipes[ch][b].band    = (uint8_t)(XOVER_BAND_BASE + b);
            xover_recipes[ch][b].type    = wb->type;
            xover_recipes[ch][b].bypass  = (wb->bypass == 1) ? 1 : 0;
            xover_recipes[ch][b].freq    = wb->freq;
            xover_recipes[ch][b].Q       = wb->q;
            xover_recipes[ch][b].gain_db = wb->gain_db;
        }
    }
    // Caller invokes dsp_recalculate_all_filters() after this returns.

    // Psychoacoustic bass (V23+).  One global config copied straight in; the
    // main loop recomputes coefficients from the raised pending flag, mirroring
    // crossfeed_update_pending above.
    psybass_config.enabled       = (in->psybass.enabled != 0);
    psybass_config.output_mask   = in->psybass.output_mask;
    psybass_config.cutoff_hz     = in->psybass.cutoff_hz;
    psybass_config.harmonics_db  = in->psybass.harmonics_db;
    psybass_config.drive_db      = in->psybass.drive_db;
    psybass_config.character_pct = in->psybass.character_pct;
    psybass_config.original_db   = in->psybass.original_db;
    psybass_update_pending = true;

    // Subharmonic synthesizer (V29+).  Same raw-copy-then-recompute model as
    // psybass; floats are clamped downstream in subharm_compute_coefficients.
    subharm_config.enabled     = (in->subharm.enabled != 0);
    subharm_config.output_mask = in->subharm.output_mask;
    subharm_config.low_db      = in->subharm.low_db;
    subharm_config.high_db     = in->subharm.high_db;
    subharm_config.boost_db    = in->subharm.boost_db;
    // V30 tail.  select_mode is clamped here because the kernel indexes on it;
    // solo is absent from the wire and left untouched by design.
    subharm_config.top_db         = in->subharm.top_db;
    subharm_config.select_depth   = in->subharm.select_depth;
    subharm_config.select_hold_ms = in->subharm.select_hold_ms;
    subharm_config.ceiling_db     = in->subharm.ceiling_db;
    subharm_config.select_mode    = (in->subharm.select_mode > SUBHARM_SELECT_MODE_MAX)
                                    ? SUBHARM_SELECT_MODE_MAX : in->subharm.select_mode;
    subharm_config.link_pairs     = (in->subharm.link_pairs != 0);
    subharm_update_pending = true;

    // Tube preamp (V31+).  Fields are copied verbatim with no tube_type row
    // lookup: applying the row would overwrite a saved Custom voicing.  Enums
    // are clamped here because the coefficient tables index on them; floats
    // are clamped downstream in tube_compute_coefficients.
    tube_config.enabled      = (in->tube.enabled != 0);
    tube_config.tube_type    = (in->tube.tube_type > TUBE_TYPE_MAX)
                               ? TUBE_TYPE_MAX : in->tube.tube_type;
    tube_config.rectifier    = (in->tube.rectifier > TUBE_RECT_MAX)
                               ? TUBE_RECT_MAX : in->tube.rectifier;
    tube_config.xfmr_enabled = (in->tube.xfmr_enabled != 0);
    tube_config.output_mask  = in->tube.output_mask;
    tube_config.drive_db     = in->tube.drive_db;
    tube_config.bias_pct     = in->tube.bias_pct;
    tube_config.asym_db      = in->tube.asym_db;
    tube_config.hardness_pct = in->tube.hardness_pct;
    tube_config.sag_pct      = in->tube.sag_pct;
    tube_config.xfmr_damping = in->tube.xfmr_damping;
    tube_config.xfmr_res_hz  = in->tube.xfmr_res_hz;
    tube_config.mix_pct      = in->tube.mix_pct;
    tube_config.trim_db      = in->tube.trim_db;
    tube_update_pending = true;

    // Stereo spatializer (V36+), both platforms; the codec sanitizes and masks the pairs.
    {
        SpatialConfigPacket sp;
        memcpy(&sp, &in->spatial, sizeof(sp));
        spatial_packet_to_config(&sp);
        spatial_update_pending = true;
    }

    // Output limiter (V32+).  Follows output_config_mode like the pins: in
    // INDEPENDENT mode a bulk push leaves the device-global settings alone.
    // Values are sanitized in limiter_apply_config.
    if (apply_pins) {
        for (int k = 0; k < NUM_OUTPUT_CHANNELS; k++) {
            const WireLimiterOutput *w = &in->limiter.outputs[k];
            limiter_config[k].enabled      = (w->enabled != 0);
            limiter_config[k].link_group   = w->link_group;
            limiter_config[k].threshold_db = w->threshold_db;
            limiter_config[k].release_ms   = w->release_ms;
        }
        limiter_update_pending = true;
    }

    // AC-3 decode config (V37+).  Follows output_config_mode like the limiter;
    // 0 = absent keeps the live value, out-of-range values take the defaults.
    if (apply_pins) {
        Ac3Config c = ac3_config;
        if (in->ac3.enabled_p1)       c.enabled       = (uint8_t)(in->ac3.enabled_p1 - 1);
        if (in->ac3.drc_mode_p1)      c.drc_mode      = (uint8_t)(in->ac3.drc_mode_p1 - 1);
        if (in->ac3.dialnorm_mode_p1) c.dialnorm_mode = (uint8_t)(in->ac3.dialnorm_mode_p1 - 1);
        ac3_config_sanitize(&c);
        ac3_config = c;
    }

    // Upmixer profiles (V25+, both profiles V35+).  RP2350 only; RP2040 ignores
    // the sections.  upmix_packet_to_config() sanitizes; floats clamp at recompute.
#if PICO_RP2350
    {
        UpmixConfigPacket pkt;
        memcpy(&pkt, &in->upmix, sizeof(in->upmix));
        memcpy((uint8_t *)&pkt + UPMIX_PACKET_V1_SIZE, &in->upmix2.p0_ext, sizeof(in->upmix2.p0_ext));
        upmix_packet_to_config(0, &pkt, UPMIX_PKT_ALL);
        memcpy(&pkt, &in->upmix2.p1, sizeof(in->upmix2.p1));
        memcpy((uint8_t *)&pkt + UPMIX_PACKET_V1_SIZE, &in->upmix2.p1_ext, sizeof(in->upmix2.p1_ext));
        upmix_packet_to_config(1, &pkt, UPMIX_PKT_ALL);
        upmix_update_pending = true;
    }
#endif

    // Tone controls (V40+); the codec sanitizes.
    {
        ToneConfigPacket tp;
        memcpy(&tp, &in->tone, sizeof(tp));
        tone_packet_to_config(&tp);
        tone_settings_loaded();
    }

    // Channel links (V39+).  The values above stand as sent, linked or not.
    links_load(in->links.entries);

    // Close the bulk bracket — emits BULK_INVALIDATED(source=BULK_SET).
    notify_end_bulk();
    return 0;
}
