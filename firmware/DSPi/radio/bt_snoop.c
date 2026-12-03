/*
 * bt_snoop.c: bench HCI capture into a linear RAM log (SDK-free). Format: bt_snoop.h.
 */
#include "bt_snoop.h"

#include <string.h>

void bt_snoop_clear(BtSnoop *s) {
    s->used = 0;
    s->dropped = 0;
}

void bt_snoop_add(BtSnoop *s, uint8_t dir, uint8_t type, const uint8_t *p, uint16_t n, uint32_t now_us) {
    uint16_t keep = n < BT_SNOOP_KEEP ? n : (uint16_t)BT_SNOOP_KEEP;
    uint32_t rec = (8u + keep + 3u) & ~3u;
    if (s->used + rec > BT_SNOOP_BYTES) {
        s->dropped++;
        return;
    }
    uint8_t *d = s->log + s->used;
    d[0] = (uint8_t)((dir ? 0x80u : 0u) | (type & 0x7Fu));
    d[1] = (uint8_t)keep;
    d[2] = (uint8_t)n;
    d[3] = (uint8_t)(n >> 8);
    memcpy(d + 4, &now_us, 4);
    memcpy(d + 8, p, keep);
    memset(d + 8 + keep, 0, rec - 8u - keep);
    s->used = (uint16_t)(s->used + rec);
}
