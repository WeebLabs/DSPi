/*
 * vc_page_link.c: LINK page.  Rules: Documentation/Features/channel_links_plan.md.
 */

#include <math.h>
#include <stddef.h>
#include "vc_core.h"
#include "config.h"
#include "usb_audio.h"
#include "channel_links.h"
#include "bulk_params.h"
#include "notify.h"

static VcResult link_entry_get(VcCtx *c) {
    if (c->addr >= MAX_CHANNEL_LINKS) return VC_ERR_ADDRESS;
    memcpy(c->out, &channel_links[c->addr], sizeof(ChannelLink));
    return VC_OK;
}

static VcResult link_entry_set(VcCtx *c) {
    if (c->addr >= MAX_CHANNEL_LINKS) return VC_ERR_ADDRESS;
    ChannelLink l;
    memcpy(&l, c->in, sizeof(l));
    switch (links_check(channel_links, (uint8_t)c->addr, &l)) {
        case LINK_OK:    break;
        case LINK_TAKEN: return VC_ERR_STATE;
        default:         return VC_ERR_VALUE;
    }
    if (l.channels == 0) memset(&l, 0, sizeof(l));
    l.name[LINK_NAME_LEN - 1] = '\0';
    channel_links[c->addr] = l;
    notify_param_write((uint16_t)(offsetof(WireBulkParams, links) + c->addr * sizeof(ChannelLink)),
                       sizeof(ChannelLink), &l);
    return VC_OK;
}

static VcResult link_match_set(VcCtx *c) {
    uint8_t src = vc_in_u8(c, 0);
    if (c->addr >= MAX_CHANNEL_LINKS) return VC_ERR_ADDRESS;
    if (src >= NUM_CHANNELS || !(channel_links[c->addr].channels & (1u << src))) return VC_ERR_VALUE;
    return links_match((uint8_t)c->addr, src) ? VC_OK : VC_ERR_BUSY;
}

// A setting held identical has no difference to set.
static bool link_holds_identical(uint8_t ch, uint8_t setting) {
    bool keep;
    return links_members(ch, setting, 0, &keep) != (uint16_t)(1u << ch) && !keep;
}

static VcResult link_gain_get(VcCtx *c) {
    uint8_t ch = (uint8_t)c->addr;
    vc_out_f32(c, 0, ch < CH_OUT_1 ? global_preamp_db[ch] : matrix_mixer.outputs[ch - CH_OUT_1].gain_db);
    return VC_OK;
}

static VcResult link_gain_set(VcCtx *c) {
    float db = vc_in_f32(c, 0);
    if (!isfinite(db)) return VC_ERR_VALUE;
    if (link_holds_identical((uint8_t)c->addr, LINK_S_GAIN)) return VC_ERR_STATE;
    links_follow = 0;
    links_set_gain((uint8_t)c->addr, db);
    links_follow = LINK_FOLLOW_ALL;
    return VC_OK;
}

static VcResult link_delay_get(VcCtx *c) {
    vc_out_f32(c, 0, matrix_mixer.outputs[c->addr].delay_ms);
    return VC_OK;
}

static VcResult link_delay_set(VcCtx *c) {
    float ms = vc_in_f32(c, 0);
    if (!isfinite(ms)) return VC_ERR_VALUE;
    if (link_holds_identical((uint8_t)(CH_OUT_1 + c->addr), LINK_S_DELAY)) return VC_ERR_STATE;
    links_follow = 0;
    links_set_delay((uint8_t)c->addr, ms);
    links_follow = LINK_FOLLOW_ALL;
    return VC_OK;
}

#define VC_PAGE_DEF "pages/link.def"
#include "vc_page_table.inc"
