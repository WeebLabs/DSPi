/*
 * channel_links.h: links that make a set of channels share chosen settings.
 * Behaviour and rules: Documentation/Features/channel_links_plan.md.
 */

#ifndef CHANNEL_LINKS_H
#define CHANNEL_LINKS_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#define MAX_CHANNEL_LINKS        12
#define LINK_NAME_LEN   16

// Settings a link can share.  Bit values are on the wire and in presets.
#define LINK_S_EQ       0x01u   // the bands in eq_bands, always identical
#define LINK_S_XOVER    0x02u   // every crossover band, always identical; outputs only
#define LINK_S_GAIN     0x04u   // input trim or output gain
#define LINK_S_MUTE     0x08u   // always identical; outputs only
#define LINK_S_DELAY    0x10u   // outputs only
#define LINK_S_INPUTS   (LINK_S_EQ | LINK_S_GAIN)
#define LINK_S_OUTPUTS  (LINK_S_INPUTS | LINK_S_XOVER | LINK_S_MUTE | LINK_S_DELAY)
#define LINK_S_KEEPABLE (LINK_S_GAIN | LINK_S_DELAY)

// One link, also its wire and preset form.  channels == 0 is an empty entry.
typedef struct __attribute__((packed)) {
    uint16_t channels;              // bit c = channel c (inputs first)
    uint8_t  settings;              // LINK_S_*
    uint8_t  keep;                  // LINK_S_KEEPABLE bits that move together instead of matching
    uint16_t eq_bands;              // bit b = PEQ band b, zero without LINK_S_EQ
    uint16_t reserved;              // zero
    char     name[LINK_NAME_LEN];   // NUL padded; empty lets the host name it from its channels
} ChannelLink;
_Static_assert(sizeof(ChannelLink) == 24, "ChannelLink is a wire and flash layout");
_Static_assert(NUM_CHANNELS <= 16 && MAX_BANDS <= 16, "ChannelLink masks are 16 bits wide");

typedef enum { LINK_OK = 0, LINK_BAD_VALUE, LINK_TAKEN } LinkCheck;

extern ChannelLink channel_links[MAX_CHANNEL_LINKS];

// Checks l as entry idx against the rest of the table.  LINK_TAKEN: another link
// already holds one of these settings on one of these channels.
LinkCheck links_check(const ChannelLink *table, uint8_t idx, const ChannelLink *l);

// Loads a whole table, dropping entries that fail links_check(); the first claim wins.
void links_load(const ChannelLink *src);
void links_defaults(ChannelLink out[MAX_CHANNEL_LINKS], bool stereo_input_link);

// Channels that share `setting` with ch, ch included.  band matters for LINK_S_EQ only.
uint16_t links_members(uint8_t ch, uint8_t setting, uint8_t band, bool *keep);

// Resolves a gain or delay write of v to ch.  vals[] holds the live value of every channel on
// entry and the new ones on return; the result is the mask to apply.  Channels outside
// `follow` stay put.  A link that keeps differences stops when a moving member reaches lo or hi.
uint16_t links_resolve(uint8_t ch, uint8_t setting, float v, uint16_t follow,
                       float lo, float hi, float vals[NUM_CHANNELS]);

// ---- channel_links_apply.c: setters behind the vendor commands ----

// Channels a write may drag along; the Control Surfaces fan-out narrows it around its own writes.
#define LINK_FOLLOW_ALL 0xFFFFu
extern uint16_t links_follow;

void links_set_gain(uint8_t ch, float db);
void links_set_mute(uint8_t out, uint8_t mute);
void links_set_delay(uint8_t out, float ms);

// Copies src's shared identical settings to the rest of link idx.  Gain, mute and delay land at
// once; bands go one per links_task() pass.  False while an earlier match is still copying.
bool links_match(uint8_t idx, uint8_t src);
extern uint32_t links_match_bands;   // still to copy; replacing the table clears it
void links_task(void);

#endif // CHANNEL_LINKS_H
