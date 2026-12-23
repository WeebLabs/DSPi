/*
 * sound_records.c: see sound_records.h.
 */
#include "sound_records.h"
#include "audio_input.h"
#include "audio_pipeline.h"
#include "config.h"
#include "core1_worker.h"
#include "crossfeed.h"
#include "crossover.h"
#include "dsp_pipeline.h"
#include "leveller.h"
#include "limiter.h"
#include "loudness.h"
#include "matrix_gain.h"
#include "preset_store.h"
#include "psybass.h"
#include "spatial.h"
#include "subharm.h"
#include "tone.h"
#include "tube.h"
#include "upmix.h"
#include "usb_audio.h"

#include "hardware/sync.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

typedef struct {
    void (*pack)(WireBulkParams *out);      // the image is zeroed before
    void (*defaults)(WireBulkParams *out);  // NULL: all zeros
    void (*apply)(const WireBulkParams *in);
} SoundRow;

// ---------------------------------------------------------------------------
// Routing, levels and filters
// ---------------------------------------------------------------------------

static void bypass_pack(WireBulkParams *out) { out->bypass.bypass = bypass_master_eq ? 1 : 0; }
static void bypass_apply(const WireBulkParams *in) { bypass_master_eq = in->bypass.bypass != 0; }

static void loudness_pack(WireBulkParams *out) {
    out->loudness = (WireLoudnessParams){.enabled = loudness_enabled, .treble = loudness_treble_enabled,
                                         .output_mask = loudness_output_mask, .ref_spl = loudness_ref_spl,
                                         .intensity_pct = loudness_intensity_pct};
}
static void loudness_defaults(WireBulkParams *out) {
    out->loudness = (WireLoudnessParams){.treble = 1, .output_mask = LOUDNESS_DEFAULT_OUTPUT_MASK,
                                         .ref_spl = 87.0f, .intensity_pct = 100.0f};
}
static void loudness_apply(const WireBulkParams *in) {
    loudness_enabled = in->loudness.enabled != 0;
    loudness_treble_enabled = in->loudness.treble != 0;
    loudness_output_mask = in->loudness.output_mask;
    loudness_ref_spl = in->loudness.ref_spl;
    loudness_intensity_pct = in->loudness.intensity_pct;
    loudness_recompute_pending = true;
}

static void crossfeed_pack(WireBulkParams *out) {
    out->crossfeed = (WireCrossfeedParams){
        .enabled = crossfeed_config.enabled, .preset = crossfeed_config.preset,
        .itd_enabled = crossfeed_config.itd_enabled, .output_pair_mask = crossfeed_config.output_pair_mask,
        .custom_fc = crossfeed_config.custom_fc, .custom_feed_db = crossfeed_config.custom_feed_db};
}
static void crossfeed_defaults(WireBulkParams *out) {
    out->crossfeed = (WireCrossfeedParams){.preset = CROSSFEED_PRESET_DEFAULT, .itd_enabled = 1,
                                           .output_pair_mask = 0x01, .custom_fc = 700.0f, .custom_feed_db = 4.5f};
}
static void crossfeed_apply(const WireBulkParams *in) {
    crossfeed_config.enabled = in->crossfeed.enabled != 0;
    crossfeed_config.preset = in->crossfeed.preset;
    crossfeed_config.itd_enabled = in->crossfeed.itd_enabled != 0;
    crossfeed_config.output_pair_mask = in->crossfeed.output_pair_mask & ((1u << NUM_SPDIF_INSTANCES) - 1);
    crossfeed_config.custom_fc = in->crossfeed.custom_fc;
    crossfeed_config.custom_feed_db = in->crossfeed.custom_feed_db;
    crossfeed_update_pending = true;
}

static void matrix_pack(WireBulkParams *out) {
    for (int i = 0; i < NUM_INPUT_CHANNELS; i++)
        for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
            const MatrixCrosspoint *x = &matrix_mixer.crosspoints[i][o];
            out->crosspoints[i][o] = (WireCrosspoint){.enabled = x->enabled, .phase_invert = x->phase_invert,
                                                      .gain_db = x->gain_db};
        }
}
// Stereo straight through on the first pair.
static void matrix_defaults(WireBulkParams *out) {
    out->crosspoints[0][0].enabled = out->crosspoints[1][1].enabled = 1;
}
static void matrix_apply(const WireBulkParams *in) {
    for (int i = 0; i < NUM_INPUT_CHANNELS; i++)
        for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
            const WireCrosspoint *w = &in->crosspoints[i][o];
            MatrixCrosspoint *x = &matrix_mixer.crosspoints[i][o];
            x->enabled = w->enabled;
            x->phase_invert = w->phase_invert;
            if (!isfinite(w->gain_db)) continue;   // keeps the live gain, as the single command does
            x->gain_db = w->gain_db;
            x->gain_linear = matrix_db_to_linear(w->gain_db);
        }
}

static void outputs_pack(WireBulkParams *out) {
    for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
        const OutputChannel *c = &matrix_mixer.outputs[o];
        out->outputs[o] = (WireOutputChannel){.enabled = c->enabled, .mute = c->mute, .gain_db = c->gain_db,
                                              .delay_ms = c->delay_ms};
    }
}
static void outputs_defaults(WireBulkParams *out) { out->outputs[0].enabled = out->outputs[1].enabled = 1; }
static void outputs_apply(const WireBulkParams *in) {
    for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
        const WireOutputChannel *w = &in->outputs[o];
        OutputChannel *c = &matrix_mixer.outputs[o];
        c->enabled = w->enabled;
        c->mute = w->mute;
        c->delay_ms = channel_delays_ms[CH_OUT_1 + o] = w->delay_ms;
        if (!isfinite(w->gain_db)) continue;
        c->gain_db = w->gain_db;
        c->gain_linear = matrix_db_to_linear(w->gain_db);
    }
}

static void delays_pack(WireBulkParams *out) {
    memcpy(out->delays.delay_ms, channel_delays_ms, sizeof channel_delays_ms);
}
static void delays_apply(const WireBulkParams *in) {
    memcpy(channel_delays_ms, in->delays.delay_ms, CH_OUT_1 * sizeof(float));   // outputs_apply() has the rest
}

static void preamp_pack(WireBulkParams *out) {
    for (int i = 0; i < NUM_INPUT_CHANNELS; i++) out->preamp.preamp_db[i] = global_preamp_db[i];
}
static void preamp_apply(const WireBulkParams *in) {
    for (int i = 0; i < NUM_INPUT_CHANNELS; i++) update_preamp((uint8_t)i, in->preamp.preamp_db[i]);
}

static WireBandParams band_to_wire(const EqParamPacket *p) {
    return (WireBandParams){.type = p->type, .bypass = p->bypass == 1, .freq = p->freq, .q = p->Q,
                            .gain_db = p->gain_db};
}
static EqParamPacket band_from_wire(const WireBandParams *w, int channel, int band) {
    return (EqParamPacket){.channel = (uint8_t)channel, .band = (uint8_t)band, .type = w->type,
                           .bypass = w->bypass == 1, .freq = w->freq, .Q = w->q, .gain_db = w->gain_db};
}
static const WireBandParams k_flat_band = {.type = FILTER_FLAT, .freq = 1000.0f, .q = 0.707f};

static void eq_pack(WireBulkParams *out) {
    for (int c = 0; c < NUM_CHANNELS; c++)
        for (int b = 0; b < MAX_BANDS; b++) {
            WireBandParams *w = &out->eq[c][b];
            *w = band_to_wire(&filter_recipes[c][b]);
            if (w->type == FILTER_LINKWITZ_TRANSFORM) memcpy(w->reserved, &peq_qp_x512[c][b], 2);
        }
}
static void eq_defaults(WireBulkParams *out) {
    for (int c = 0; c < NUM_CHANNELS; c++)
        for (int b = 0; b < MAX_BANDS; b++) out->eq[c][b] = k_flat_band;
}
static void eq_apply(const WireBulkParams *in) {
    for (int c = 0; c < NUM_CHANNELS; c++)
        for (int b = 0; b < MAX_BANDS; b++) {
            const WireBandParams *w = &in->eq[c][b];
            filter_recipes[c][b] = band_from_wire(w, c, b);
            peq_qp_x512[c][b] = 0;
            if (w->type == FILTER_LINKWITZ_TRANSFORM) memcpy(&peq_qp_x512[c][b], w->reserved, 2);
        }
}

static void crossovers_pack(WireBulkParams *out) {
    for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++)
        for (int b = 0; b < MAX_XOVER_BANDS; b++) out->crossovers[o][b] = band_to_wire(&xover_recipes[CH_OUT_1 + o][b]);
}
static void crossovers_defaults(WireBulkParams *out) {
    for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++)
        for (int b = 0; b < MAX_XOVER_BANDS; b++) out->crossovers[o][b] = k_flat_band;
}
// The stored band number is the wire's: a local one would send the next live edit to PEQ band 0.
static void crossovers_apply(const WireBulkParams *in) {
    for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++)
        for (int b = 0; b < MAX_XOVER_BANDS; b++)
            xover_recipes[CH_OUT_1 + o][b] = band_from_wire(&in->crossovers[o][b], CH_OUT_1 + o, XOVER_BAND_BASE + b);
}

static void names_pack(WireBulkParams *out) { memcpy(out->channel_names.names, channel_names, sizeof channel_names); }
// Named for USB input and all-S/PDIF outputs, whatever is wired: NULL selects that.
static void names_defaults(WireBulkParams *out) {
    for (int c = 0; c < NUM_CHANNELS; c++)
        get_default_channel_name(c, INPUT_SOURCE_USB, NULL, out->channel_names.names[c]);
}
static void names_apply(const WireBulkParams *in) {
    memcpy(channel_names, in->channel_names.names, sizeof channel_names);
    for (int c = 0; c < NUM_CHANNELS; c++) channel_names[c][PRESET_NAME_LEN - 1] = '\0';
}

static void links_pack(WireBulkParams *out) { memcpy(out->links.entries, channel_links, sizeof channel_links); }
static void links_default_entries(WireBulkParams *out) {
    links_defaults(true);
    links_pack(out);
}
// The values stand as given, linked or not.
static void links_apply(const WireBulkParams *in) { links_load(in->links.entries); }

// ---------------------------------------------------------------------------
// Effects
// ---------------------------------------------------------------------------

static void leveller_pack(WireBulkParams *out) {
    out->leveller = (WireLevellerConfig){
        .enabled = leveller_config.enabled, .speed = leveller_config.speed, .lookahead = leveller_config.lookahead,
        .amount = leveller_config.amount, .max_gain_db = leveller_config.max_gain_db,
        .gate_threshold_db = leveller_config.gate_threshold_db, .detector_mask = leveller_config.detector_mask,
        .apply_mask = leveller_config.apply_mask};
}
static void leveller_defaults(WireBulkParams *out) {
    out->leveller = (WireLevellerConfig){
        .enabled = LEVELLER_DEFAULT_ENABLED, .speed = LEVELLER_DEFAULT_SPEED, .lookahead = LEVELLER_DEFAULT_LOOKAHEAD,
        .amount = LEVELLER_DEFAULT_AMOUNT, .max_gain_db = LEVELLER_DEFAULT_MAX_GAIN_DB,
        .gate_threshold_db = LEVELLER_DEFAULT_GATE_DB, .detector_mask = LEVELLER_DEFAULT_DETECTOR_MASK,
        .apply_mask = LEVELLER_DEFAULT_APPLY_MASK};
}
static void leveller_apply(const WireBulkParams *in) {
    leveller_config.enabled = in->leveller.enabled != 0;
    leveller_config.speed = in->leveller.speed;
    leveller_config.lookahead = in->leveller.lookahead != 0;
    leveller_config.amount = in->leveller.amount;
    leveller_config.max_gain_db = in->leveller.max_gain_db;
    leveller_config.gate_threshold_db = in->leveller.gate_threshold_db;
    leveller_config.detector_mask = in->leveller.detector_mask;
    leveller_config.apply_mask = in->leveller.apply_mask;
    leveller_update_pending = true;
    leveller_reset_pending = true;
}

static void psybass_pack(WireBulkParams *out) {
    out->psybass = (WirePsybassParams){
        .enabled = psybass_config.enabled, .output_mask = psybass_config.output_mask,
        .cutoff_hz = psybass_config.cutoff_hz, .harmonics_db = psybass_config.harmonics_db,
        .drive_db = psybass_config.drive_db, .character_pct = psybass_config.character_pct,
        .original_db = psybass_config.original_db};
}
static void psybass_defaults(WireBulkParams *out) {
    out->psybass = (WirePsybassParams){
        .output_mask = PSYBASS_DEFAULT_OUTPUT_MASK, .cutoff_hz = PSYBASS_DEFAULT_CUTOFF,
        .harmonics_db = PSYBASS_DEFAULT_HARMONICS, .drive_db = PSYBASS_DEFAULT_DRIVE,
        .character_pct = PSYBASS_DEFAULT_CHARACTER, .original_db = PSYBASS_DEFAULT_ORIGINAL};
}
static void psybass_apply(const WireBulkParams *in) {
    psybass_config.enabled = in->psybass.enabled != 0;
    psybass_config.output_mask = in->psybass.output_mask;
    psybass_config.cutoff_hz = in->psybass.cutoff_hz;
    psybass_config.harmonics_db = in->psybass.harmonics_db;
    psybass_config.drive_db = in->psybass.drive_db;
    psybass_config.character_pct = in->psybass.character_pct;
    psybass_config.original_db = in->psybass.original_db;
    psybass_update_pending = true;
}

static uint8_t at_most(uint8_t v, uint8_t max) { return v > max ? max : v; }

static void subharm_pack(WireBulkParams *out) {
    out->subharm = (WireSubharmParams){
        .enabled = subharm_config.enabled, .output_mask = subharm_config.output_mask,
        .low_db = subharm_config.low_db, .high_db = subharm_config.high_db, .boost_db = subharm_config.boost_db,
        .top_db = subharm_config.top_db, .select_depth = subharm_config.select_depth,
        .select_hold_ms = subharm_config.select_hold_ms, .ceiling_db = subharm_config.ceiling_db,
        .select_mode = subharm_config.select_mode, .link_pairs = subharm_config.link_pairs};
}
static void subharm_defaults(WireBulkParams *out) {
    out->subharm = (WireSubharmParams){
        .output_mask = SUBHARM_DEFAULT_OUTPUT_MASK, .low_db = SUBHARM_DEFAULT_LOW, .high_db = SUBHARM_DEFAULT_HIGH,
        .boost_db = SUBHARM_DEFAULT_BOOST, .top_db = SUBHARM_DEFAULT_TOP, .select_depth = SUBHARM_DEFAULT_DEPTH,
        .select_hold_ms = SUBHARM_DEFAULT_HOLD_MS, .ceiling_db = SUBHARM_DEFAULT_CEILING,
        .select_mode = SUBHARM_DEFAULT_SELECT_MODE, .link_pairs = SUBHARM_DEFAULT_LINK_PAIRS};
}
static void subharm_apply(const WireBulkParams *in) {
    subharm_config.enabled = in->subharm.enabled != 0;
    subharm_config.output_mask = in->subharm.output_mask;
    subharm_config.low_db = in->subharm.low_db;
    subharm_config.high_db = in->subharm.high_db;
    subharm_config.boost_db = in->subharm.boost_db;
    subharm_config.top_db = in->subharm.top_db;
    subharm_config.select_depth = in->subharm.select_depth;
    subharm_config.select_hold_ms = in->subharm.select_hold_ms;
    subharm_config.ceiling_db = in->subharm.ceiling_db;
    subharm_config.select_mode = at_most(in->subharm.select_mode, SUBHARM_SELECT_MODE_MAX);   // the kernel indexes on it
    subharm_config.link_pairs = in->subharm.link_pairs != 0;
    subharm_update_pending = true;
}

static void tube_pack(WireBulkParams *out) {
    out->tube = (WireTubeParams){
        .enabled = tube_config.enabled, .tube_type = tube_config.tube_type, .rectifier = tube_config.rectifier,
        .xfmr_enabled = tube_config.xfmr_enabled, .output_mask = tube_config.output_mask,
        .drive_db = tube_config.drive_db, .bias_pct = tube_config.bias_pct, .asym_db = tube_config.asym_db,
        .hardness_pct = tube_config.hardness_pct, .sag_pct = tube_config.sag_pct,
        .xfmr_damping = tube_config.xfmr_damping, .xfmr_res_hz = tube_config.xfmr_res_hz,
        .mix_pct = tube_config.mix_pct, .trim_db = tube_config.trim_db};
}
static void tube_defaults(WireBulkParams *out) {
    out->tube = (WireTubeParams){
        .tube_type = TUBE_DEFAULT_TUBE_TYPE, .rectifier = TUBE_DEFAULT_RECTIFIER,
        .xfmr_enabled = TUBE_DEFAULT_XFMR_ENABLED, .output_mask = TUBE_DEFAULT_OUTPUT_MASK,
        .drive_db = TUBE_DEFAULT_DRIVE, .bias_pct = TUBE_DEFAULT_BIAS, .asym_db = TUBE_DEFAULT_ASYM,
        .hardness_pct = TUBE_DEFAULT_HARDNESS, .sag_pct = TUBE_DEFAULT_SAG,
        .xfmr_damping = TUBE_DEFAULT_XFMR_DAMPING, .xfmr_res_hz = TUBE_DEFAULT_XFMR_RES,
        .mix_pct = TUBE_DEFAULT_MIX, .trim_db = TUBE_DEFAULT_TRIM};
}
// No lookup of the tube type's values: that would overwrite a custom voicing.
static void tube_apply(const WireBulkParams *in) {
    tube_config.enabled = in->tube.enabled != 0;
    tube_config.tube_type = at_most(in->tube.tube_type, TUBE_TYPE_MAX);
    tube_config.rectifier = at_most(in->tube.rectifier, TUBE_RECT_MAX);
    tube_config.xfmr_enabled = in->tube.xfmr_enabled != 0;
    tube_config.output_mask = in->tube.output_mask;
    tube_config.drive_db = in->tube.drive_db;
    tube_config.bias_pct = in->tube.bias_pct;
    tube_config.asym_db = in->tube.asym_db;
    tube_config.hardness_pct = in->tube.hardness_pct;
    tube_config.sag_pct = in->tube.sag_pct;
    tube_config.xfmr_damping = in->tube.xfmr_damping;
    tube_config.xfmr_res_hz = in->tube.xfmr_res_hz;
    tube_config.mix_pct = in->tube.mix_pct;
    tube_config.trim_db = in->tube.trim_db;
    tube_update_pending = true;
}

_Static_assert(sizeof(WireSpatialParams) == sizeof(SpatialConfigPacket), "one layout");
static void spatial_pack(WireBulkParams *out) { spatial_config_to_packet((SpatialConfigPacket *)&out->spatial); }
static void spatial_defaults(WireBulkParams *out) {
    spatial_config_defaults(&spatial_config);
    spatial_pack(out);
}
static void spatial_apply(const WireBulkParams *in) {
    spatial_packet_to_config((const SpatialConfigPacket *)&in->spatial);
    spatial_update_pending = true;
}

_Static_assert(sizeof(WireToneParams) == sizeof(ToneConfigPacket), "one layout");
static void tone_pack(WireBulkParams *out) { tone_config_to_packet((ToneConfigPacket *)&out->tone); }
static void tone_defaults(WireBulkParams *out) {
    tone_config_defaults();
    tone_pack(out);
}
static void tone_apply(const WireBulkParams *in) {
    tone_packet_to_config((const ToneConfigPacket *)&in->tone);
    tone_settings_loaded();
}

#if PICO_RP2350
_Static_assert(sizeof(WireUpmixProfile) == sizeof(UpmixConfigPacket) && WIRE_UPMIX_PROFILES == UPMIX_NUM_PROFILES,
               "one layout");
static void upmix_pack(WireBulkParams *out) {
    for (int p = 0; p < UPMIX_NUM_PROFILES; p++) upmix_config_to_packet((uint8_t)p, (UpmixConfigPacket *)&out->upmix[p]);
}
static void upmix_defaults(WireBulkParams *out) {
    for (int p = 0; p < UPMIX_NUM_PROFILES; p++) upmix_profile_defaults(&upmix_profiles[p]);
    upmix_pack(out);
}
static void upmix_apply(const WireBulkParams *in) {
    for (int p = 0; p < UPMIX_NUM_PROFILES; p++)
        upmix_packet_to_config((uint8_t)p, (const UpmixConfigPacket *)&in->upmix[p], UPMIX_PKT_ALL);
    upmix_update_pending = true;
}
#endif

// ---------------------------------------------------------------------------
// Tables
// ---------------------------------------------------------------------------

static const SoundRow k_rows[] = {
    {bypass_pack, NULL, bypass_apply},
    {loudness_pack, loudness_defaults, loudness_apply},
    {crossfeed_pack, crossfeed_defaults, crossfeed_apply},
    {matrix_pack, matrix_defaults, matrix_apply},
    {outputs_pack, outputs_defaults, outputs_apply},
    {delays_pack, NULL, delays_apply},
    {preamp_pack, NULL, preamp_apply},
    {eq_pack, eq_defaults, eq_apply},
    {crossovers_pack, crossovers_defaults, crossovers_apply},
    {names_pack, names_defaults, names_apply},
    {leveller_pack, leveller_defaults, leveller_apply},
    {psybass_pack, psybass_defaults, psybass_apply},
    {subharm_pack, subharm_defaults, subharm_apply},
    {tube_pack, tube_defaults, tube_apply},
    {spatial_pack, spatial_defaults, spatial_apply},
#if PICO_RP2350
    {upmix_pack, upmix_defaults, upmix_apply},
#endif
    {links_pack, links_default_entries, links_apply},
    {tone_pack, tone_defaults, tone_apply},
};

#define AT(field)          offsetof(WireBulkParams, field)
#define SIZE(field)        sizeof(((WireBulkParams *)0)->field)
#define WHOLE(field)       AT(field), SIZE(field)
#define ROWS(array, n)     AT(array), (n) * SIZE(array[0])
#define ROWS_AFTER(array, first, n)  AT(array) + (first) * SIZE(array[0]), (n) * SIZE(array[0])
const SoundRecord k_sound_records[] = {
    {SND_OPTIONS,       1, 0, WHOLE(preset)},
    {SND_BYPASS,        1, 0, WHOLE(bypass)},
    {SND_LOUDNESS,      1, 0, WHOLE(loudness)},
    {SND_CROSSFEED,     1, 0, WHOLE(crossfeed)},
    {SND_MATRIX,        1, 0, ROWS(crosspoints, NUM_INPUT_CHANNELS)},
    {SND_OUTPUTS,       1, 0, ROWS(outputs, NUM_OUTPUT_CHANNELS)},
    {SND_DELAYS_IN,     1, 0, ROWS(delays.delay_ms, NUM_INPUT_CHANNELS)},
    {SND_PREAMP,        1, 0, ROWS(preamp.preamp_db, NUM_INPUT_CHANNELS)},
    {SND_EQ_IN,         1, 0, ROWS(eq, NUM_INPUT_CHANNELS)},
    {SND_EQ_OUT,        1, 0, ROWS_AFTER(eq, NUM_INPUT_CHANNELS, NUM_OUTPUT_CHANNELS)},
    {SND_CROSSOVERS,    1, 0, ROWS(crossovers, NUM_OUTPUT_CHANNELS)},
    {SND_NAMES_IN,      1, 0, ROWS(channel_names.names, NUM_INPUT_CHANNELS)},
    {SND_NAMES_OUT,     1, 0, ROWS_AFTER(channel_names.names, NUM_INPUT_CHANNELS, NUM_OUTPUT_CHANNELS)},
    {SND_LEVELLER,      1, 0, WHOLE(leveller)},
    {SND_PSYBASS,       1, 0, WHOLE(psybass)},
    {SND_SUBHARM,       1, 0, WHOLE(subharm)},
    {SND_TUBE,          1, 0, WHOLE(tube)},
    {SND_SPATIAL,       1, 0, WHOLE(spatial)},
#if PICO_RP2350
    {SND_UPMIX,         1, 0, WHOLE(upmix)},
#endif
    {SND_LINKS,         1, 0, WHOLE(links)},
    {SND_TONE,          1, 0, WHOLE(tone)},
    {SND_WIRING,        1, PRESET_RECALL_WIRING,        WHOLE(wiring.record)},
    {SND_INPUT,         1, PRESET_RECALL_INPUT,         WHOLE(input)},
    {SND_MASTER_VOLUME, 1, PRESET_RECALL_MASTER_VOLUME, WHOLE(master_volume)},
    {SND_USER_VOLUME,   1, PRESET_RECALL_USER_VOLUME,   WHOLE(user_volume.user_volume_db)},
};
const uint8_t k_sound_record_count = sizeof k_sound_records / sizeof k_sound_records[0];

#define FOR_ROWS(r) for (const SoundRow *r = k_rows; r < k_rows + sizeof k_rows / sizeof k_rows[0]; r++)

void sound_pack(WireBulkParams *out) { FOR_ROWS(r) r->pack(out); }

void sound_defaults(WireBulkParams *out) {
    memset(out, 0, sizeof *out);
    FOR_ROWS(r) if (r->defaults) r->defaults(out);
}

void sound_apply(const WireBulkParams *in) { FOR_ROWS(r) r->apply(in); }

void sound_state_replaced(void) {
    float rate = (float)audio_state.freq;
    dsp_recalculate_all_filters(rate);
    dsp_update_delay_samples(rate);
    // Audio still in the delay lines, the limiter's lookahead included, belongs to the old state.
    delay_lines_clear();
    limiter_reset_all();
    Core1Mode new_mode = derive_core1_mode();
    if (new_mode != core1_mode) {
        core1_mode = new_mode;
        __sev();
    }
}
