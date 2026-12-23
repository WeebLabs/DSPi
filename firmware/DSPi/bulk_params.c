/*
 * bulk_params.c: see bulk_params.h. The sound is packed and applied by sound_records.c; here are
 * the header, the preset options and the device's sections.
 */
#include "bulk_params.h"
#include "ac3_config.h"
#include "audio_input.h"
#include "config.h"
#include "dac_hw_mute.h"
#include "lg_sound_sync.h"
#include "limiter.h"
#include "notify.h"
#include "preset_store.h"
#include "save_policy.h"
#include "settings_records.h"
#include "sound_records.h"
#include "usb_audio.h"
#include "vc_pins.h"

#include <stddef.h>
#include <string.h>

// Hosts have these numbers built in: any change raises WIRE_FORMAT_VERSION.
#define AT(field, offset) \
    _Static_assert(offsetof(WireBulkParams, field) == (offset), "wire offset of " #field)
AT(bypass, 16);         AT(loudness, 20);       AT(crossfeed, 32);      AT(crosspoints, 48);
AT(outputs, 560);       AT(delays, 656);        AT(preamp, 720);        AT(eq, 752);
AT(crossovers, 3824);   AT(channel_names, 4336); AT(leveller, 4848);    AT(psybass, 4868);
AT(subharm, 4892);      AT(tube, 4928);         AT(spatial, 4976);      AT(upmix, 5008);
AT(links, 5168);        AT(tone, 5456);         AT(preset, 5472);       AT(wiring, 5476);
AT(input, 5520);        AT(master_volume, 5524); AT(user_volume, 5540); AT(lg_sound_sync, 5556);
AT(dac_hw_mute, 5572);  AT(limiter, 5588);      AT(ac3, 5684);
#undef AT
_Static_assert(sizeof(WireBulkParams) == 5692, "wire size");
_Static_assert(NUM_OUTPUT_CHANNELS <= WIRE_MAX_OUTPUT_CHANNELS && NUM_CHANNELS <= WIRE_MAX_CHANNELS &&
               NUM_INPUT_CHANNELS <= WIRE_MAX_INPUT_CHANNELS && MAX_BANDS == WIRE_MAX_BANDS &&
               MAX_XOVER_BANDS == WIRE_MAX_XOVER_BANDS && PRESET_NAME_LEN == WIRE_NAME_LEN,
               "live counts must fit the wire maxima");
#if PICO_RP2350
#define PLATFORM  WIRE_PLATFORM_RP2350
_Static_assert(NUM_OUTPUT_CHANNELS == WIRE_MAX_OUTPUT_CHANNELS && NUM_CHANNELS == WIRE_MAX_CHANNELS,
               "RP2350 fills the wire arrays: no dead entries");
#else
#define PLATFORM  WIRE_PLATFORM_RP2040
#endif
_Static_assert(sizeof(WireLgSoundSync) == sizeof(LgSoundSyncStatus) &&
               sizeof(WireDacHwMute) == sizeof(DacHwMuteConfig) &&
               sizeof(Ac3Config) <= offsetof(WireAc3Params, reserved),
               "sections copied whole share their layout");

void bulk_params_collect(WireBulkParams *out) {
    memset(out, 0, sizeof(*out));
    out->header = (WireHeader){
        .format_version = WIRE_FORMAT_VERSION, .platform_id = PLATFORM, .num_channels = NUM_CHANNELS,
        .num_output_channels = NUM_OUTPUT_CHANNELS, .num_input_channels = NUM_INPUT_CHANNELS,
        .max_bands = MAX_BANDS, .payload_length = sizeof(WireBulkParams),
        .fw_version_major = FW_VERSION_MAJOR, .fw_version_minor = FW_VERSION_MINOR};
    sound_pack(out);
    out->preset.recall = preset_recall();
    wiring_from_live(&out->wiring.record);
    out->input.source = active_input_source;
    out->master_volume.master_volume_db = master_volume_db;
    out->user_volume.user_volume_db = (float)audio_state.volume / 256.0f;
    out->user_volume.user_mute = user_mute ? 1 : 0;
    lg_sound_sync_get_status((LgSoundSyncStatus *)&out->lg_sound_sync);
    dac_hw_mute_get_config((DacHwMuteConfig *)&out->dac_hw_mute);
    memcpy(out->limiter.outputs, limiter_config, sizeof limiter_config);
    memcpy(&out->ac3, &ac3_config, sizeof ac3_config);
}

int bulk_params_check(const WireHeader *h) {
    if (h->platform_id != PLATFORM) return -2;
    if (h->num_channels != NUM_CHANNELS || h->num_input_channels != NUM_INPUT_CHANNELS ||
        h->num_output_channels != NUM_OUTPUT_CHANNELS) return -3;
    if (h->format_version != WIRE_FORMAT_VERSION || h->payload_length != sizeof(WireBulkParams)) return -4;
    return 0;
}

static void apply_wiring(const WireBulkParams *in) {
    const uint8_t now = input_source_change_pending ? pending_input_source : active_input_source;
    const uint8_t source = input_source_valid(in->input.source) ? in->input.source : now;
    // A DAC mute section with bad timing or a pin that can never work is ignored whole.
    DacHwMuteConfig dac;
    memcpy(&dac, &in->dac_hw_mute, sizeof dac);
    const bool dac_ok = dac_hw_mute_scalars_valid(&dac) &&
                        (dac.pin == DAC_HW_MUTE_PIN_NONE || is_valid_gpio_pin(dac.pin));
    WiringRecord w = in->wiring.record;
    wiring_check(&w);

    uint8_t plays = (in->preset.recall & PRESET_RECALL_WIRING)
                        ? wiring_use_own(&w, dac_ok ? &dac : NULL, source)
                        : wiring_use_device(&w, dac_ok ? &dac : NULL, source, 0);
    if (dac_ok) dac_hw_mute_commit(&dac);
    // Restating the input already playing or queued is not a choice of input.
    input_source_settle(plays, plays == now ? INPUT_REQ_RESTATE : INPUT_REQ_HAND);
    save_policy_changed(REC_WIRING);
}

static void apply_device(const WireBulkParams *in) {
    apply_wiring(in);
    preset_recall_applied(in->preset.recall);

    lg_sound_sync_set_enabled(in->lg_sound_sync.enabled != 0);   // the other fields are observations
    save_policy_applied(REC_LG_SOUND_SYNC);

    // Each through its one funnel; non-finite keeps the live value.
    update_master_volume(in->master_volume.master_volume_db);
    update_user_volume(in->user_volume.user_volume_db);
    user_mute = in->user_volume.user_mute != 0;

    memcpy(limiter_config, in->limiter.outputs, sizeof limiter_config);
    limiter_config_check(limiter_config);
    limiter_update_pending = true;
    save_policy_applied(REC_LIMITER);

    memcpy(&ac3_config, &in->ac3, sizeof ac3_config);
    ac3_config_sanitize(&ac3_config);
    save_policy_changed(REC_AC3);
}

int bulk_params_apply(const WireBulkParams *in) {
    int err = bulk_params_check(&in->header);
    if (err) return err;
    notify_begin_bulk(PARAM_SRC_BULK_SET);
    sound_apply(in);
    if (in->header.flags & WIRE_FLAG_DEVICE) apply_device(in);
    notify_end_bulk();
    return 0;
}
