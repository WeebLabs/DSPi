/*
 * bt_rsv.h: the send reserve of the headphone host (bt_src.h): finished media packets waiting in memory
 * that is lent to it, oldest out first. Each waits as an 8-byte header (its RTP time, what it counts
 * towards the limit, its length) and its bytes, wrapping at the end of the block.
 *
 * A packet is refused when it does not fit, or when it would take the waiting ones over `limit` units
 * (0: no such limit); a refusal while others wait shuts the reserve until it is half empty by bytes and
 * by units, so that a stall costs one gap and not one at every packet (the rule of bt_tap.h).
 * Without memory nothing is taken. No locking: one caller.
 */
#ifndef DSPI_BT_RSV_H
#define DSPI_BT_RSV_H

#include <stdbool.h>
#include <stdint.h>

#define BT_RSV_HDR 8u

typedef struct {
    uint8_t *mem;      // NULL: none lent
    uint32_t cap;      // its size in bytes
    uint32_t r, w;     // offsets of the oldest packet and of the next free byte
    uint32_t fill;     // bytes held, headers included
    uint32_t units;    // what waits, in the caller's unit (bt_src.c: samples)
    uint32_t limit;    // at most that many units wait, 0: as many as fit
    uint32_t count;    // packets held
    bool shut;         // refusing until half empty
} BtRsv;

// Lends `bytes` at mem (NULL or 0 bytes: takes it back) and empties the reserve.
void bt_rsv_set(BtRsv *v, void *mem, uint32_t bytes, uint32_t limit);
// Keeps a packet of n bytes (n > 0). False: refused, nothing kept.
bool bt_rsv_put(BtRsv *v, uint32_t ts, uint16_t units, const uint8_t *d, uint16_t n);
// The oldest packet's length, time and units; 0: none waits.
uint16_t bt_rsv_next(const BtRsv *v, uint32_t *ts, uint16_t *units);
// Takes the oldest packet out, into `out` (its length is bt_rsv_next()'s; NULL: dropped).
void bt_rsv_get(BtRsv *v, uint8_t *out);

#endif
