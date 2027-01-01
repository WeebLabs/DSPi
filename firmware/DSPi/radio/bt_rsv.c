/*
 * bt_rsv.c: see bt_rsv.h.
 */
#include "bt_rsv.h"

#include <string.h>

static void wr(BtRsv *v, const uint8_t *d, uint32_t n) {
    uint32_t a = v->cap - v->w;
    if (a > n) a = n;
    memcpy(v->mem + v->w, d, a);
    if (n > a) memcpy(v->mem, d + a, n - a);
    v->w = v->w + n >= v->cap ? v->w + n - v->cap : v->w + n;
}

static void rd(const BtRsv *v, uint32_t at, uint8_t *d, uint32_t n) {
    uint32_t a = v->cap - at;
    if (a > n) a = n;
    memcpy(d, v->mem + at, a);
    if (n > a) memcpy(d + a, v->mem, n - a);
}

void bt_rsv_set(BtRsv *v, void *mem, uint32_t bytes, uint32_t limit) {
    memset(v, 0, sizeof *v);
    if (!mem || !bytes) return;
    v->mem = mem;
    v->cap = bytes;
    v->limit = limit;
}

bool bt_rsv_put(BtRsv *v, uint32_t ts, uint16_t units, const uint8_t *d, uint16_t n) {
    uint8_t hd[BT_RSV_HDR];
    if (!n || v->shut) return false;
    // Without memory cap is 0 (bt_rsv_set()), and nothing fits.
    if (BT_RSV_HDR + (uint32_t)n > v->cap - v->fill || (v->limit && v->units + units > v->limit)) {
        v->shut = v->count != 0;   // with none waiting it would never open again
        return false;
    }
    hd[0] = (uint8_t)ts, hd[1] = (uint8_t)(ts >> 8), hd[2] = (uint8_t)(ts >> 16), hd[3] = (uint8_t)(ts >> 24);
    hd[4] = (uint8_t)units, hd[5] = (uint8_t)(units >> 8);
    hd[6] = (uint8_t)n, hd[7] = (uint8_t)(n >> 8);
    wr(v, hd, BT_RSV_HDR);
    wr(v, d, n);
    v->fill += BT_RSV_HDR + n;
    v->units += units;
    v->count++;
    return true;
}

uint16_t bt_rsv_next(const BtRsv *v, uint32_t *ts, uint16_t *units) {
    uint8_t hd[BT_RSV_HDR];
    if (!v->count) return 0;
    rd(v, v->r, hd, BT_RSV_HDR);
    *ts = hd[0] | (uint32_t)hd[1] << 8 | (uint32_t)hd[2] << 16 | (uint32_t)hd[3] << 24;
    *units = (uint16_t)(hd[4] | hd[5] << 8);
    return (uint16_t)(hd[6] | hd[7] << 8);
}

void bt_rsv_get(BtRsv *v, uint8_t *out) {
    uint32_t ts, at;
    uint16_t units, n = bt_rsv_next(v, &ts, &units);
    if (!n) return;
    at = v->r + BT_RSV_HDR >= v->cap ? v->r + BT_RSV_HDR - v->cap : v->r + BT_RSV_HDR;
    if (out) rd(v, at, out, n);
    v->r = at + n >= v->cap ? at + n - v->cap : at + n;
    v->fill -= BT_RSV_HDR + n;
    v->units -= units;
    v->count--;
    if (v->shut && v->fill <= v->cap / 2u && (!v->limit || v->units <= v->limit / 2u)) v->shut = false;
}
