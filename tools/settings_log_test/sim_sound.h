/*
 * sim_sound.h: the live sound behind sound_records.c and bulk_params.c. Include after
 * sim_device.h with SIM_REAL_PRESETS. Tone, spatializer and upmixer settings are kept as packets.
 */
#pragma once
#include "core1_worker.h"
#include "dsp_pipeline.h"
#include "leveller.h"
#include "loudness.h"
#include "psybass.h"
#include "spatial.h"
#include "subharm.h"
#include "tone.h"
#include "tube.h"
#include "upmix.h"

volatile bool bypass_master_eq, user_mute, loudness_enabled, loudness_treble_enabled, loudness_recompute_pending;
volatile bool crossfeed_update_pending, leveller_update_pending, leveller_reset_pending, psybass_update_pending;
volatile bool subharm_update_pending, tube_update_pending, spatial_update_pending, upmix_update_pending;
volatile float global_preamp_db[NUM_INPUT_CHANNELS], loudness_ref_spl, loudness_intensity_pct;
volatile uint16_t loudness_output_mask;
volatile CrossfeedConfig crossfeed_config;
volatile LevellerConfig leveller_config;
volatile PsybassConfig psybass_config;
volatile SubharmConfig subharm_config;
volatile TubeConfig tube_config;
volatile SpatialConfig spatial_config;
MatrixMixer matrix_mixer;
float channel_delays_ms[NUM_CHANNELS];
EqParamPacket filter_recipes[NUM_CHANNELS][MAX_BANDS], xover_recipes[NUM_CHANNELS][MAX_XOVER_BANDS];
uint16_t peq_qp_x512[NUM_CHANNELS][MAX_BANDS];
char channel_names[NUM_CHANNELS][PRESET_NAME_LEN];
volatile Core1Mode core1_mode;
int16_t delay_hi[NUM_DELAY_CHANNELS][MAX_DELAY_SAMPLES];
uint8_t delay_lo[NUM_DELAY_CHANNELS][MAX_DELAY_SAMPLES];
static int g_state_replaced;

static ToneConfigPacket g_tone;
static SpatialConfigPacket g_spatial;
void tone_config_defaults(void) { g_tone = (ToneConfigPacket){.output_mask = 0xFFFF}; }
void tone_config_to_packet(ToneConfigPacket *o) { *o = g_tone; }
void tone_packet_to_config(const ToneConfigPacket *i) { g_tone = *i; }
void tone_settings_loaded(void) {}
void spatial_config_defaults(volatile SpatialConfig *c) { (void)c; g_spatial = (SpatialConfigPacket){.pair_mask = 1, .width_pct = 100}; }
void spatial_config_to_packet(SpatialConfigPacket *o) { *o = g_spatial; }
void spatial_packet_to_config(const SpatialConfigPacket *i) { g_spatial = *i; }
#if PICO_RP2350
volatile UpmixConfig upmix_profiles[UPMIX_NUM_PROFILES];
static UpmixConfigPacket g_upmix[UPMIX_NUM_PROFILES];
void upmix_profile_defaults(volatile UpmixConfig *c) { g_upmix[c - upmix_profiles] = (UpmixConfigPacket){.strength_pct = 50}; }
void upmix_config_to_packet(uint8_t p, UpmixConfigPacket *o) { *o = g_upmix[p]; }
void upmix_packet_to_config(uint8_t p, const UpmixConfigPacket *i, uint8_t parts) { (void)parts; g_upmix[p] = *i; }
#include "upmix_v1.inc"
#endif

void update_preamp(uint8_t ch, float db) { global_preamp_db[ch] = db; }
void update_master_volume(float db) { master_volume_db = db; save_policy_applied(REC_MASTER_VOLUME); }
void update_user_volume(float db) { audio_state.volume = (int16_t)(db * 256.0f); save_policy_applied(REC_USER_VOLUME); }
void get_default_channel_name(int ch, uint8_t src, const uint8_t *types, char *out) {
    (void)src, (void)types;
    snprintf(out, PRESET_NAME_LEN, "Ch %d", ch + 1);
}
void dsp_recalculate_all_filters(float fs) { (void)fs; g_state_replaced++; }
void dsp_update_delay_samples(float fs) { (void)fs; }
void limiter_reset_all(void) {}
Core1Mode derive_core1_mode(void) { return CORE1_MODE_IDLE; }

static int g_bulk_depth, g_loaded_slot;
void notify_begin_bulk(ParamSource s) { (void)s; g_bulk_depth++; }
void notify_end_bulk(void) { g_bulk_depth--; }
void notify_push_preset_loaded(uint8_t slot) { g_loaded_slot = slot; }
void lg_sound_sync_on_preset_loaded(void) {}
void lg_sound_sync_get_status(LgSoundSyncStatus *o) { memset(o, 0, sizeof *o); o->enabled = g_lg; }
void dac_hw_mute_get_config(DacHwMuteConfig *o) { *o = device_settings.dac_mute; }
void dac_hw_mute_commit(const DacHwMuteConfig *c) { device_settings.dac_mute = *c; }
bool is_valid_gpio_pin(uint8_t p) { return p < 48; }
bool bt_audio_selectable(void) { return false; }

// Switches are made at once, or wait with g_input_waits.
static bool g_input_waits;
void input_source_queue(uint8_t src, uint8_t by) {
    (void)by;
    if (g_input_waits) { pending_input_source = src; input_source_change_pending = true; }
    else active_input_source = src;
}
void input_source_settle(uint8_t src, uint8_t by) { if (src != active_input_source) input_source_queue(src, by); }
