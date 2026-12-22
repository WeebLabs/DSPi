/*
 * channel_links.c: the link table and its rules, with no hardware or DSP access so
 * tools/links_test runs it on the host.
 */

#include "channel_links.h"
#include <string.h>

ChannelLink channel_links[MAX_CHANNEL_LINKS];
uint32_t links_match_bands;

#define LINK_INPUT_MASK   ((uint16_t)((1u << NUM_INPUT_CHANNELS) - 1u))
#define LINK_CHANNEL_MASK ((uint16_t)((1u << NUM_CHANNELS) - 1u))
#define LINK_BAND_MASK    ((uint16_t)((1u << MAX_BANDS) - 1u))

LinkCheck links_check(const ChannelLink *table, uint8_t idx, const ChannelLink *l) {
    if (l->channels == 0) return LINK_OK;   // clears the entry
    uint16_t ch = l->channels;
    bool in = (ch & LINK_INPUT_MASK) != 0, out = (ch & (uint16_t)~LINK_INPUT_MASK) != 0;
    if ((ch & (uint16_t)~LINK_CHANNEL_MASK) || in == out || (ch & (ch - 1u)) == 0) return LINK_BAD_VALUE;
    if (l->settings == 0 || (l->settings & ~(in ? LINK_S_INPUTS : LINK_S_OUTPUTS))) return LINK_BAD_VALUE;
    if (l->keep & ~(l->settings & LINK_S_KEEPABLE)) return LINK_BAD_VALUE;
    bool eq = (l->settings & LINK_S_EQ) != 0;
    if ((l->eq_bands & (uint16_t)~LINK_BAND_MASK) || eq != (l->eq_bands != 0) || l->reserved) return LINK_BAD_VALUE;

    for (uint8_t i = 0; i < MAX_CHANNEL_LINKS; i++) {
        const ChannelLink *o = &table[i];
        if (i == idx || !(o->channels & ch)) continue;
        if ((o->settings & l->settings & ~LINK_S_EQ) || (o->eq_bands & l->eq_bands)) return LINK_TAKEN;
    }
    return LINK_OK;
}

void links_load(const ChannelLink *src) {
    links_match_bands = 0;
    memset(channel_links, 0, sizeof(channel_links));
    for (uint8_t i = 0; i < MAX_CHANNEL_LINKS; i++) {
        ChannelLink l;
        memcpy(&l, &src[i], sizeof(l));
        if (l.channels == 0 || links_check(channel_links, i, &l) != LINK_OK) continue;
        l.name[LINK_NAME_LEN - 1] = '\0';
        channel_links[i] = l;
    }
}

void links_defaults(bool stereo_input_link) {
    links_match_bands = 0;
    memset(channel_links, 0, sizeof(channel_links));
    if (!stereo_input_link) return;
    channel_links[0].channels = 0x0003;
    channel_links[0].settings = LINK_S_INPUTS;
    channel_links[0].keep     = LINK_S_GAIN;
    channel_links[0].eq_bands = LINK_BAND_MASK;
}

uint16_t links_members(uint8_t ch, uint8_t setting, uint8_t band, bool *keep) {
    uint16_t bit = (uint16_t)(1u << ch);
    if (keep) *keep = false;
    for (uint8_t i = 0; i < MAX_CHANNEL_LINKS; i++) {
        const ChannelLink *l = &channel_links[i];
        if (!(l->channels & bit) || !(l->settings & setting)) continue;
        if (setting == LINK_S_EQ && !(l->eq_bands & (1u << band))) continue;
        if (keep) *keep = (l->keep & setting) != 0;
        return l->channels;
    }
    return bit;
}

uint16_t links_resolve(uint8_t ch, uint8_t setting, float v, uint16_t follow,
                       float lo, float hi, float vals[NUM_CHANNELS]) {
    bool keep;
    uint16_t bit = (uint16_t)(1u << ch);
    uint16_t mask = (uint16_t)((links_members(ch, setting, 0, &keep) & follow) | bit);
    if (!keep || mask == bit) {
        for (uint8_t c = 0; c < NUM_CHANNELS; c++)
            if (mask & (1u << c)) vals[c] = v;
        return mask;
    }
    float d = v - vals[ch];
    for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
        if (!(mask & (1u << c))) continue;
        // A member stored beyond a limit may come back but goes no further out.
        float up = (hi > vals[c]) ? hi - vals[c] : 0.0f;
        float dn = (lo < vals[c]) ? lo - vals[c] : 0.0f;
        if (d > up) d = up;
        if (d < dn) d = dn;
    }
    // ch takes v exactly unless a limit stopped it, so a host reads back what it wrote.
    bool whole = (d == v - vals[ch]);
    for (uint8_t c = 0; c < NUM_CHANNELS; c++)
        if (mask & (1u << c)) vals[c] = (c == ch && whole) ? v : vals[c] + d;
    return mask;
}
