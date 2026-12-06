/*
 * bt_ring.c: HCI over the CYW43439 shared-bus rings (SDK-free).
 * Protocol: research_bus.md 6.4.
 */
#include "bt_ring.h"
#include "radio_ram.h"

#include <string.h>

#define MASK (BT_RING_SIZE - 1u)

static uint32_t round4(uint32_t n) { return (n + 3u) & ~3u; }
static bool bad_index(uint32_t v) { return v >= BT_RING_SIZE || (v & 3u); }

int bt_ring_reset(BtRing *r, RadioBus *b, uint32_t base) {
    memset(r, 0, sizeof *r);
    r->base = base;
    for (uint32_t off = BT_RING_H2B_IN; off <= BT_RING_B2H_OUT; off += 4u) {
        int e = radio_bp_write32(b, base + off, 0);
        if (e < 0) return e;
    }
    return RADIO_OK;
}

int bt_ring_host_ctrl(BtRing *r, RadioBus *b, uint32_t set, uint32_t clear) {
    uint32_t v = (r->host_ctrl | set) & ~clear;
    int e = radio_bp_write32(b, BT_REG_HOST_CTRL, v);
    if (e >= 0) r->host_ctrl = v;
    return e;
}

int bt_ring_doorbell(BtRing *r, RadioBus *b) {
    return bt_ring_host_ctrl(r, b, r->host_ctrl & BT_HOST_DATA_VALID ? 0u : BT_HOST_DATA_VALID,
                             r->host_ctrl & BT_HOST_DATA_VALID);
}

// len bytes (multiple of 4) at ring offset off of the ring starting at ring, split at the end.
static int ring_xfer(RadioBus *b, bool wr, uint32_t ring, uint32_t off, uint8_t *p, uint32_t len) {
    uint32_t first = BT_RING_SIZE - off < len ? BT_RING_SIZE - off : len;
    int e = wr ? radio_bp_write(b, ring + off, p, first) : radio_bp_read(b, ring + off, p, first);
    if (e < 0 || first == len) return e;
    return wr ? radio_bp_write(b, ring, p + first, len - first) : radio_bp_read(b, ring, p + first, len - first);
}

int bt_ring_send(BtRing *r, RadioBus *b, uint8_t type, const uint8_t *pkt, uint16_t n, uint8_t *buf) {
    uint32_t out = 0, total = BT_RING_REC_HDR + round4(n);
    int e = radio_bp_read32(b, r->base + BT_RING_H2B_OUT, &out);
    if (e < 0) return e;
    if (bad_index(out)) {
        r->faults++;
        return RADIO_ERR_FRAME;
    }
    if (total > bt_ring_space(r->h2b_in, out)) return RADIO_ERR_BUSY;
    memmove(buf + BT_RING_REC_HDR, pkt, n);
    memset(buf + BT_RING_REC_HDR + n, 0, total - BT_RING_REC_HDR - n);
    buf[0] = (uint8_t)n;
    buf[1] = (uint8_t)(n >> 8);
    buf[2] = 0;
    buf[3] = type;
    e = ring_xfer(b, true, r->base + BT_RING_H2B, r->h2b_in, buf, total);
    if (e < 0) return e;
    uint16_t in = (uint16_t)((r->h2b_in + total) & MASK);
    e = radio_bp_write32(b, r->base + BT_RING_H2B_IN, in);
    if (e < 0) return e;
    r->h2b_in = in;
    return bt_ring_doorbell(r, b);
}

// Read index published and doorbell rung: the radio may reuse the space. Once a record, so flash.
static RADIO_COLD int consume(BtRing *r, RadioBus *b, uint32_t out) {
    int e = radio_bp_write32(b, r->base + BT_RING_B2H_OUT, out);
    if (e < 0) return e;
    r->b2h_out = (uint16_t)out;
    return bt_ring_doorbell(r, b);
}

int bt_ring_recv(BtRing *r, RadioBus *b, uint8_t *buf, uint16_t cap, uint8_t *type, uint16_t *n) {
    uint32_t in = 0, out = r->b2h_out;
    int e = radio_bp_read32(b, r->base + BT_RING_B2H_IN, &in);
    if (e < 0) return e;
    if (bad_index(in)) {
        r->faults++;
        return RADIO_ERR_FRAME;
    }
    r->b2h_in = (uint16_t)in;
    uint32_t used = bt_ring_used(in, out);
    if (used == 0) return 0;
    if (used >= BT_RING_REC_HDR) e = radio_bp_read(b, r->base + BT_RING_B2H + out, buf, BT_RING_REC_HDR);
    if (e < 0) return e;
    uint32_t len = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) | ((uint32_t)buf[2] << 16);
    uint32_t rec = BT_RING_REC_HDR + round4(len);
    if (used < BT_RING_REC_HDR || rec > used) {
        // The record does not fit what the radio published: resynchronise on its index.
        r->faults++;
        e = consume(r, b, in);
        return e < 0 ? e : RADIO_ERR_FRAME;
    }
    uint32_t next = (out + rec) & MASK;
    if (rec > cap) {
        r->drops++;
        e = consume(r, b, next);
        return e < 0 ? e : 0;
    }
    if (rec > BT_RING_REC_HDR) {
        e = ring_xfer(b, false, r->base + BT_RING_B2H, (out + BT_RING_REC_HDR) & MASK,
                      buf + BT_RING_REC_HDR, rec - BT_RING_REC_HDR);
        if (e < 0) return e;
    }
    e = consume(r, b, next);
    if (e < 0) return e;
    *type = buf[3];
    *n = (uint16_t)len;
    return 1;
}

int RADIO_HOT_RAM(bt_ring_rx_peek)(BtRing *r, RadioBus *b, uint8_t hdr[BT_RING_REC_HDR]) {
    uint32_t in = 0, out = r->b2h_out;
    int e = radio_bp_read32(b, r->base + BT_RING_B2H_IN, &in);
    if (e < 0) return e;
    if (bad_index(in)) {
        r->faults++;
        return RADIO_ERR_FRAME;
    }
    r->b2h_in = (uint16_t)in;
    uint32_t used = bt_ring_used(in, out);
    if (used == 0) return 0;
    if (used >= BT_RING_REC_HDR) e = radio_bp_read(b, r->base + BT_RING_B2H + out, hdr, BT_RING_REC_HDR);
    if (e < 0) return e;
    uint32_t len = (uint32_t)hdr[0] | ((uint32_t)hdr[1] << 8) | ((uint32_t)hdr[2] << 16);
    if (used < BT_RING_REC_HDR || BT_RING_REC_HDR + round4(len) > used) {
        r->faults++;
        e = consume(r, b, in);
        return e < 0 ? e : RADIO_ERR_FRAME;
    }
    return 1;
}

int RADIO_HOT_RAM(bt_ring_rx_part_start)(BtRing *r, RadioBus *b, uint32_t off, uint32_t *buf, uint32_t n) {
    uint32_t o = (r->b2h_out + BT_RING_REC_HDR + off) & MASK, a = r->base + BT_RING_B2H + o;
    if (n > BT_RING_SIZE - o) n = BT_RING_SIZE - o;
    int e = radio_bp_set_window(b, a);
    return e < 0 ? e : radio_bus_lease_read(b, RADIO_LEASE_BT, a, buf, n);
}

int bt_ring_rx_skip(BtRing *r, RadioBus *b, uint32_t len) {
    return consume(r, b, (r->b2h_out + BT_RING_REC_HDR + round4(len)) & MASK);
}

int bt_ring_tx_room(BtRing *r, RadioBus *b, uint32_t total) {
    uint32_t out = 0;
    int e = radio_bp_read32(b, r->base + BT_RING_H2B_OUT, &out);
    if (e < 0) return e;
    if (bad_index(out)) {
        r->faults++;
        return RADIO_ERR_FRAME;
    }
    return total <= bt_ring_space(r->h2b_in, out) ? 1 : 0;
}

int bt_ring_tx_part(BtRing *r, RadioBus *b, uint32_t off, const uint8_t *src, uint32_t n) {
    return ring_xfer(b, true, r->base + BT_RING_H2B, (r->h2b_in + off) & MASK, (uint8_t *)(uintptr_t)src, n);
}

int bt_ring_tx_publish(BtRing *r, RadioBus *b, uint32_t total) {
    uint16_t in = (uint16_t)((r->h2b_in + total) & MASK);
    int e = radio_bp_write32(b, r->base + BT_RING_H2B_IN, in);
    if (e < 0) return e;
    r->h2b_in = in;
    return bt_ring_doorbell(r, b);
}
