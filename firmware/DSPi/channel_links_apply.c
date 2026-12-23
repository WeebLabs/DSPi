/*
 * channel_links_apply.c: gain, mute and delay setters that carry a linked channel's partners
 * along, and the link match.  Main loop only.  EQ and crossover bands follow in main.c.
 */

#include <math.h>
#include <stddef.h>
#include <string.h>
#include "channel_links.h"
#include "usb_audio.h"
#include "dsp_pipeline.h"
#include "crossover.h"
#include "bulk_params.h"
#include "matrix_gain.h"
#include "notify.h"

// The Console slider floor; both sides' tops match their Control Surfaces nouns.
#define LINK_GAIN_MIN_DB   (-60.0f)
#define LINK_TRIM_MAX_DB   24.0f
#define LINK_GAIN_MAX_DB   12.0f
#define LINK_DELAY_MAX_MS  ((float)(MAX_DELAY_SAMPLES / 48))

uint16_t links_follow = LINK_FOLLOW_ALL;

// Hosts may skip an echo of their own write, so a value they did not send (a partner's, or
// one a limit changed) goes out under the firmware's tag.
static void link_notify(uint16_t off, uint16_t size, const void *v, bool as_sent) {
    ParamSource src = notify_get_source();
    if (!as_sent) notify_set_source(PARAM_SRC_INTERNAL);
    notify_param_write(off, size, v);
    notify_set_source(src);
}

static uint16_t link_out_off(uint8_t out, size_t field) {
    return (uint16_t)(offsetof(WireBulkParams, outputs) + (uint16_t)out * sizeof(WireOutputChannel) + field);
}

void links_set_gain(uint8_t ch, float db) {
    float vals[NUM_CHANNELS];
    bool input = ch < CH_OUT_1;
    for (uint8_t c = 0; c < NUM_CHANNELS; c++)
        vals[c] = (c < CH_OUT_1) ? global_preamp_db[c] : matrix_mixer.outputs[c - CH_OUT_1].gain_db;
    uint16_t mask = links_resolve(ch, LINK_S_GAIN, db, links_follow, LINK_GAIN_MIN_DB,
                                  input ? LINK_TRIM_MAX_DB : LINK_GAIN_MAX_DB, vals);
    ParamSource src = notify_get_source();
    for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
        if (!(mask & (1u << c))) continue;
        bool as_sent = (c == ch && vals[c] == db);
        if (c < CH_OUT_1) {
            if (!as_sent) notify_set_source(PARAM_SRC_INTERNAL);
            update_preamp(c, vals[c]);
            notify_set_source(src);
        } else {
            uint8_t out = (uint8_t)(c - CH_OUT_1);
            matrix_mixer.outputs[out].gain_db = vals[c];
            matrix_mixer.outputs[out].gain_linear = matrix_db_to_linear(vals[c]);
            link_notify(link_out_off(out, offsetof(WireOutputChannel, gain_db)), sizeof(float), &vals[c], as_sent);
        }
    }
}

void links_set_mute(uint8_t out, uint8_t mute) {
    uint8_t ch = (uint8_t)(CH_OUT_1 + out);
    uint16_t mask = (uint16_t)((links_members(ch, LINK_S_MUTE, 0, NULL) & links_follow) | (1u << ch));
    for (uint8_t o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
        if (!(mask & (1u << (CH_OUT_1 + o)))) continue;
        matrix_mixer.outputs[o].mute = mute;
        link_notify(link_out_off(o, offsetof(WireOutputChannel, mute)), 1, &mute, o == out);
    }
}

void links_set_delay(uint8_t out, float ms) {
    float vals[NUM_CHANNELS];
    uint8_t ch = (uint8_t)(CH_OUT_1 + out);
    if (ms < 0) ms = 0;
    for (uint8_t c = 0; c < NUM_CHANNELS; c++)
        vals[c] = (c < CH_OUT_1) ? 0.0f : matrix_mixer.outputs[c - CH_OUT_1].delay_ms;
    uint16_t mask = links_resolve(ch, LINK_S_DELAY, ms, links_follow, 0.0f, LINK_DELAY_MAX_MS, vals);
    for (uint8_t o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
        uint8_t c = (uint8_t)(CH_OUT_1 + o);
        if (!(mask & (1u << c))) continue;
        matrix_mixer.outputs[o].delay_ms = vals[c];
        channel_delays_ms[c] = vals[c];
    }
    // One recompute for the whole link, so its channels move on the same block.
    dsp_update_delay_samples((float)audio_state.freq);
    for (uint8_t o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
        uint8_t c = (uint8_t)(CH_OUT_1 + o);
        if (!(mask & (1u << c))) continue;
        bool as_sent = (o == out && vals[c] == ms);
        link_notify(link_out_off(o, offsetof(WireOutputChannel, delay_ms)), sizeof(float), &vals[c], as_sent);
        link_notify((uint16_t)(offsetof(WireBulkParams, delays.delay_ms) + c * sizeof(float)),
                    sizeof(float), &vals[c], as_sent);
    }
}

// links_match_bands: bit b = PEQ band b, bit 16 + b = crossover band b, copied from this channel.
static uint8_t match_ch;

bool links_match(uint8_t idx, uint8_t src) {
    const ChannelLink *l = &channel_links[idx];
    uint32_t bands = 0;
    if (l->settings & LINK_S_EQ)    bands |= l->eq_bands & ((1u << channel_band_counts[src]) - 1u);
    if (l->settings & LINK_S_XOVER) bands |= ((1u << MAX_XOVER_BANDS) - 1u) << 16;
    if (bands && links_match_bands) return false;
    uint8_t same = (uint8_t)(l->settings & ~l->keep);
    if (same & LINK_S_GAIN)
        links_set_gain(src, src < CH_OUT_1 ? global_preamp_db[src] : matrix_mixer.outputs[src - CH_OUT_1].gain_db);
    if (same & LINK_S_MUTE)  links_set_mute((uint8_t)(src - CH_OUT_1), matrix_mixer.outputs[src - CH_OUT_1].mute);
    if (same & LINK_S_DELAY) links_set_delay((uint8_t)(src - CH_OUT_1), matrix_mixer.outputs[src - CH_OUT_1].delay_ms);
    if (bands) {
        links_match_bands = bands;
        match_ch = src;
    }
    return true;
}

// Re-sends one of the source's own bands through the pending slot; the band apply does the rest.
void links_task(void) {
    if (!links_match_bands || eq_update_pending) return;
    uint8_t b = (uint8_t)__builtin_ctz(links_match_bands);
    links_match_bands &= links_match_bands - 1u;
    bool xover = b >= 16;
    EqParamPacket p = xover ? xover_recipes[match_ch][b - 16] : filter_recipes[match_ch][b];
    p.channel = match_ch;
    p.band = xover ? (uint8_t)(XOVER_BAND_BASE + b - 16) : b;
    memcpy((void *)&pending_packet, &p, sizeof(p));
    pending_eq_qp_x512 = xover ? 0 : peq_qp_x512[match_ch][b];
    eq_update_pending = true;
}
