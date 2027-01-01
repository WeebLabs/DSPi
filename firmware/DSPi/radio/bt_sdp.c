/*
 * bt_sdp.c: SDP server of the Bluetooth host (see bt_host.h): the SDP server, A2DP sink, Device ID
 * and AVRCP Target and Controller records; search, attribute and search-attribute requests with continuation.
 * Protocol: Core Vol 3 Part B (big-endian); records: research_bluetooth.md 4.
 */
#include "bt_host.h"

#include <string.h>

enum { PDU_ERROR = 0x01, PDU_SS_REQ = 0x02, PDU_SS_RSP, PDU_SA_REQ, PDU_SA_RSP, PDU_SSA_REQ, PDU_SSA_RSP };
enum { E_BAD_HANDLE = 0x0002, E_SYNTAX = 0x0003, E_PDU_SIZE = 0x0004, E_CONT = 0x0005 };
#define DID_PRODUCT 0x0202u
#define DID_VERSION 0x0203u
#define PATTERN_MAX 12u

typedef struct {
    uint32_t       handle;
    const uint8_t *attrs;   // attribute ID and value data elements, ascending IDs
    uint16_t       len;
    uint16_t       uuids[6];
} SdpRec;

static const uint8_t k_rec_sdp[] = {
    0x09, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00,
    0x09, 0x00, 0x01, 0x35, 0x03, 0x19, 0x10, 0x00,
    0x09, 0x00, 0x04, 0x35, 0x0D, 0x35, 0x06, 0x19, 0x01, 0x00, 0x09, 0x00, 0x01, 0x35, 0x03, 0x19, 0x00, 0x01,
    0x09, 0x00, 0x05, 0x35, 0x03, 0x19, 0x10, 0x02,
    0x09, 0x02, 0x00, 0x35, 0x03, 0x09, 0x01, 0x00,
    0x09, 0x02, 0x01, 0x0A, 0x00, 0x00, 0x00, 0x02,   // ServiceDatabaseState: bump on any record change (iOS caches)
};
static const uint8_t k_rec_a2dp[] = {
    0x09, 0x00, 0x00, 0x0A, 0x00, 0x01, 0x00, 0x01,
    0x09, 0x00, 0x01, 0x35, 0x03, 0x19, 0x11, 0x0B,   // Audio Sink
    0x09, 0x00, 0x04, 0x35, 0x10, 0x35, 0x06, 0x19, 0x01, 0x00, 0x09, 0x00, 0x19,
                      0x35, 0x06, 0x19, 0x00, 0x19, 0x09, 0x01, 0x03,   // L2CAP PSM 25, AVDTP 1.3
    0x09, 0x00, 0x05, 0x35, 0x03, 0x19, 0x10, 0x02,
    0x09, 0x00, 0x06, 0x35, 0x09, 0x09, 0x65, 0x6E, 0x09, 0x00, 0x6A, 0x09, 0x01, 0x00,
    0x09, 0x00, 0x09, 0x35, 0x08, 0x35, 0x06, 0x19, 0x11, 0x0D, 0x09, 0x01, 0x03,   // A2DP 1.3
    0x09, 0x01, 0x00, 0x25, 0x0A, 'A', 'u', 'd', 'i', 'o', ' ', 'S', 'i', 'n', 'k',
    0x09, 0x03, 0x11, 0x09, 0x00, 0x02,   // supported features: speaker
};
static const uint8_t k_rec_did[] = {
    0x09, 0x00, 0x00, 0x0A, 0x00, 0x01, 0x00, 0x02,
    0x09, 0x00, 0x01, 0x35, 0x03, 0x19, 0x12, 0x00,
    0x09, 0x00, 0x05, 0x35, 0x03, 0x19, 0x10, 0x02,
    0x09, 0x02, 0x00, 0x09, 0x01, 0x03,
    0x09, 0x02, 0x01, 0x09, 0x2E, 0x8B,   // decision B6: the USB vendor ID
    0x09, 0x02, 0x02, 0x09, 0x00, 0x00,   // product and version: from BtHostOps
    0x09, 0x02, 0x03, 0x09, 0x00, 0x00,
    0x09, 0x02, 0x04, 0x28, 0x01,
    0x09, 0x02, 0x05, 0x09, 0x00, 0x02,   // vendor ID source: USB-IF
};
// AVRCP 1.6 over AVCTP 1.4; both records profile 0x110E. Android enables absolute volume only with the
// Controller record present too (research_bluetooth.md 6.1).
static const uint8_t k_rec_avrcp_tg[] = {
    0x09, 0x00, 0x00, 0x0A, 0x00, 0x01, 0x00, 0x03,
    0x09, 0x00, 0x01, 0x35, 0x03, 0x19, 0x11, 0x0C,   // A/V Remote Control Target
    0x09, 0x00, 0x04, 0x35, 0x10, 0x35, 0x06, 0x19, 0x01, 0x00, 0x09, 0x00, 0x17,
                      0x35, 0x06, 0x19, 0x00, 0x17, 0x09, 0x01, 0x04,   // L2CAP PSM 23, AVCTP 1.4
    0x09, 0x00, 0x05, 0x35, 0x03, 0x19, 0x10, 0x02,
    0x09, 0x00, 0x09, 0x35, 0x08, 0x35, 0x06, 0x19, 0x11, 0x0E, 0x09, 0x01, 0x06,   // AVRCP 1.6
    0x09, 0x03, 0x11, 0x09, 0x00, 0x02,   // Category 2 (amplifier): absolute volume
};
static const uint8_t k_rec_avrcp_ct[] = {
    0x09, 0x00, 0x00, 0x0A, 0x00, 0x01, 0x00, 0x04,
    0x09, 0x00, 0x01, 0x35, 0x06, 0x19, 0x11, 0x0E, 0x19, 0x11, 0x0F,   // A/V Remote Control, its Controller
    0x09, 0x00, 0x04, 0x35, 0x10, 0x35, 0x06, 0x19, 0x01, 0x00, 0x09, 0x00, 0x17,
                      0x35, 0x06, 0x19, 0x00, 0x17, 0x09, 0x01, 0x04,
    0x09, 0x00, 0x05, 0x35, 0x03, 0x19, 0x10, 0x02,
    0x09, 0x00, 0x09, 0x35, 0x08, 0x35, 0x06, 0x19, 0x11, 0x0E, 0x09, 0x01, 0x06,
    0x09, 0x03, 0x11, 0x09, 0x00, 0x01,   // Category 1
};
static const SdpRec k_recs[] = {
    { 0x00000000u, k_rec_sdp, sizeof k_rec_sdp, { 0x1000, 0x0100, 0x0001, 0x1002, 0, 0 } },
    { 0x00010001u, k_rec_a2dp, sizeof k_rec_a2dp, { 0x110B, 0x0100, 0x0019, 0x1002, 0x110D, 0 } },
    { 0x00010002u, k_rec_did, sizeof k_rec_did, { 0x1200, 0x1002, 0, 0, 0, 0 } },
    { 0x00010003u, k_rec_avrcp_tg, sizeof k_rec_avrcp_tg, { 0x110C, 0x0100, 0x0017, 0x1002, 0x110E, 0 } },
    { 0x00010004u, k_rec_avrcp_ct, sizeof k_rec_avrcp_ct, { 0x110E, 0x110F, 0x0100, 0x0017, 0x1002, 0 } },
};
#define RECS (sizeof k_recs / sizeof k_recs[0])
#ifdef DSPI_BT_SOURCE
// The source role's versions of the A2DP and AVRCP records: Audio Source, a player as the remote control's
// Target (Category 1) and an amplifier's Controller (Category 2).
static const uint8_t k_rec_src[] = {
    0x09, 0x00, 0x00, 0x0A, 0x00, 0x01, 0x00, 0x01,
    0x09, 0x00, 0x01, 0x35, 0x03, 0x19, 0x11, 0x0A,   // Audio Source
    0x09, 0x00, 0x04, 0x35, 0x10, 0x35, 0x06, 0x19, 0x01, 0x00, 0x09, 0x00, 0x19,
                      0x35, 0x06, 0x19, 0x00, 0x19, 0x09, 0x01, 0x03,   // L2CAP PSM 25, AVDTP 1.3
    0x09, 0x00, 0x05, 0x35, 0x03, 0x19, 0x10, 0x02,
    0x09, 0x00, 0x06, 0x35, 0x09, 0x09, 0x65, 0x6E, 0x09, 0x00, 0x6A, 0x09, 0x01, 0x00,
    0x09, 0x00, 0x09, 0x35, 0x08, 0x35, 0x06, 0x19, 0x11, 0x0D, 0x09, 0x01, 0x03,   // A2DP 1.3
    0x09, 0x01, 0x00, 0x25, 0x0C, 'A', 'u', 'd', 'i', 'o', ' ', 'S', 'o', 'u', 'r', 'c', 'e',
    0x09, 0x03, 0x11, 0x09, 0x00, 0x01,   // supported features: player
};
static const uint8_t k_rec_src_tg[] = {
    0x09, 0x00, 0x00, 0x0A, 0x00, 0x01, 0x00, 0x03,
    0x09, 0x00, 0x01, 0x35, 0x03, 0x19, 0x11, 0x0C,
    0x09, 0x00, 0x04, 0x35, 0x10, 0x35, 0x06, 0x19, 0x01, 0x00, 0x09, 0x00, 0x17,
                      0x35, 0x06, 0x19, 0x00, 0x17, 0x09, 0x01, 0x04,
    0x09, 0x00, 0x05, 0x35, 0x03, 0x19, 0x10, 0x02,
    0x09, 0x00, 0x09, 0x35, 0x08, 0x35, 0x06, 0x19, 0x11, 0x0E, 0x09, 0x01, 0x06,
    0x09, 0x03, 0x11, 0x09, 0x00, 0x01,
};
static const uint8_t k_rec_src_ct[] = {
    0x09, 0x00, 0x00, 0x0A, 0x00, 0x01, 0x00, 0x04,
    0x09, 0x00, 0x01, 0x35, 0x06, 0x19, 0x11, 0x0E, 0x19, 0x11, 0x0F,
    0x09, 0x00, 0x04, 0x35, 0x10, 0x35, 0x06, 0x19, 0x01, 0x00, 0x09, 0x00, 0x17,
                      0x35, 0x06, 0x19, 0x00, 0x17, 0x09, 0x01, 0x04,
    0x09, 0x00, 0x05, 0x35, 0x03, 0x19, 0x10, 0x02,
    0x09, 0x00, 0x09, 0x35, 0x08, 0x35, 0x06, 0x19, 0x11, 0x0E, 0x09, 0x01, 0x06,
    0x09, 0x03, 0x11, 0x09, 0x00, 0x02,
};
static const SdpRec k_recs_src[] = {
    { 0x00000000u, k_rec_sdp, sizeof k_rec_sdp, { 0x1000, 0x0100, 0x0001, 0x1002, 0, 0 } },
    { 0x00010001u, k_rec_src, sizeof k_rec_src, { 0x110A, 0x0100, 0x0019, 0x1002, 0x110D, 0 } },
    { 0x00010002u, k_rec_did, sizeof k_rec_did, { 0x1200, 0x1002, 0, 0, 0, 0 } },
    { 0x00010003u, k_rec_src_tg, sizeof k_rec_src_tg, { 0x110C, 0x0100, 0x0017, 0x1002, 0x110E, 0 } },
    { 0x00010004u, k_rec_src_ct, sizeof k_rec_src_ct, { 0x110E, 0x110F, 0x0100, 0x0017, 0x1002, 0 } },
};
_Static_assert(sizeof k_recs_src == sizeof k_recs, "both roles have the same handles");
#define REC(h, i) (BT_IS_SRC(h) ? &k_recs_src[i] : &k_recs[i])
#else
#define REC(h, i) (&k_recs[i])
#endif

static const uint8_t k_base_uuid[12] = { 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0x80, 0x5F, 0x9B, 0x34, 0xFB };

static uint16_t be16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }
static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
static void wbe16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

// One data element at p (n bytes): type, header length and data length. False if malformed.
static bool de(const uint8_t *p, uint32_t n, uint8_t *type, uint8_t *hl, uint32_t *dl) {
    if (n < 1) return false;
    uint8_t t = p[0] >> 3, s = p[0] & 7u;
    *type = t;
    if (t == 0) {
        *hl = 1;
        *dl = 0;
    } else if (s < 5) {
        *hl = 1;
        *dl = 1u << s;
    } else {
        *hl = (uint8_t)(1u + (1u << (s - 5u)));
        if (n < *hl) return false;
        *dl = s == 5 ? p[1] : s == 6 ? be16(p + 1) : be32(p + 1);
    }
    return *hl + *dl <= n;
}

// Data element sequence at p: its body and length. False unless a well-formed sequence.
static bool des(const uint8_t *p, uint32_t n, const uint8_t **body, uint32_t *bl, uint32_t *total) {
    uint8_t t, hl;
    uint32_t dl;
    if (!de(p, n, &t, &hl, &dl) || t != 6) return false;
    *body = p + hl;
    *bl = dl;
    *total = hl + dl;
    return true;
}

// UUID pattern into 32-bit values; false on a malformed pattern or a non-base 128-bit UUID.
static bool pattern(const uint8_t *p, uint32_t n, uint32_t *u, uint8_t *cnt, uint32_t *used) {
    const uint8_t *b;
    uint32_t bl;
    if (!des(p, n, &b, &bl, used)) return false;
    *cnt = 0;
    for (uint32_t o = 0; o < bl;) {
        uint8_t t, hl;
        uint32_t dl;
        if (!de(b + o, bl - o, &t, &hl, &dl) || t != 3 || *cnt >= PATTERN_MAX) return false;
        const uint8_t *v = b + o + hl;
        if (dl == 2) u[*cnt] = be16(v);
        else if (dl == 4) u[*cnt] = be32(v);
        else if (dl == 16) u[*cnt] = memcmp(v + 4, k_base_uuid, 12) == 0 ? be32(v) : 0xFFFFFFFFu;
        else return false;
        (*cnt)++;
        o += hl + dl;
    }
    return *cnt > 0;
}

static bool matches(const SdpRec *r, const uint32_t *u, uint8_t cnt) {
    for (uint8_t i = 0; i < cnt; i++) {
        bool found = false;
        for (unsigned k = 0; k < 6 && r->uuids[k]; k++) found |= r->uuids[k] == u[i];
        if (!found) return false;
    }
    return true;
}

// Attribute ID list: up to 16 ranges [lo, hi].
typedef struct { uint16_t lo[16], hi[16]; uint8_t n; } Ranges;
static bool ranges(const uint8_t *p, uint32_t n, Ranges *r, uint32_t *used) {
    const uint8_t *b;
    uint32_t bl;
    if (!des(p, n, &b, &bl, used)) return false;
    r->n = 0;
    for (uint32_t o = 0; o < bl;) {
        uint8_t t, hl;
        uint32_t dl;
        if (!de(b + o, bl - o, &t, &hl, &dl) || t != 1 || (dl != 2 && dl != 4) || r->n >= 16) return false;
        const uint8_t *v = b + o + hl;
        r->lo[r->n] = be16(v);
        r->hi[r->n] = dl == 4 ? be16(v + 2) : be16(v);
        r->n++;
        o += hl + dl;
    }
    return r->n > 0;
}

// Appends a sequence header for len body bytes already at out + 3; returns the sequence length.
static uint32_t seal_des(uint8_t *out, uint32_t len) {
    if (len < 256u) {
        memmove(out + 2, out + 3, len);
        out[0] = 0x35;
        out[1] = (uint8_t)len;
        return len + 2u;
    }
    out[0] = 0x36;
    wbe16(out + 1, (uint16_t)len);
    return len + 3u;
}

// The selected attributes of record r as a sequence at out (cap bytes). 0 when none or no room.
static uint32_t attr_list(const BtHost *h, const SdpRec *r, const Ranges *rg, uint8_t *out, uint32_t cap) {
    uint32_t len = 0;
    for (uint32_t o = 0; o < r->len;) {
        uint8_t t, hl, vt, vhl;
        uint32_t dl, vdl;
        de(r->attrs + o, r->len - o, &t, &hl, &dl);
        de(r->attrs + o + 3, r->len - o - 3, &vt, &vhl, &vdl);
        uint16_t id = be16(r->attrs + o + 1);
        uint32_t al = 3u + vhl + vdl;
        bool want = false;
        for (uint8_t i = 0; i < rg->n; i++) want |= id >= rg->lo[i] && id <= rg->hi[i];
        if (want) {
            if (3u + len + al > cap) return 0;
            memcpy(out + 3 + len, r->attrs + o, al);
            if (r->attrs == k_rec_did && (id == DID_PRODUCT || id == DID_VERSION))
                wbe16(out + 3 + len + 4, id == DID_PRODUCT ? h->ops.did_product : h->ops.did_version);
            len += al;
        }
        o += al;
    }
    return len ? seal_des(out, len) : 0;
}

static void reply(BtHost *h, uint8_t idx, uint8_t id, uint16_t tid, const uint8_t *body, uint16_t n,
                  const uint8_t *tail, uint16_t tn) {
    uint8_t *p = bt_l2_alloc(h, h->ch[idx].rcid, (uint16_t)(5u + n + tn));
    if (!p) return;
    p[0] = id;
    wbe16(p + 1, tid);
    wbe16(p + 3, (uint16_t)(n + tn));
    memcpy(p + 5, body, n);
    if (tn) memcpy(p + 5 + n, tail, tn);
    bt_l2_commit(h, (uint16_t)(5u + n + tn));
}

static void error(BtHost *h, uint8_t idx, uint16_t tid, uint16_t code) {
    uint8_t b[2];
    wbe16(b, code);
    reply(h, idx, PDU_ERROR, tid, b, 2, NULL, 0);
}

// Sends part of the attribute data in h->sdp (total bytes) from the continuation offset.
static void attr_reply(BtHost *h, uint8_t idx, uint8_t id, uint16_t tid, uint32_t total, uint16_t max,
                       const uint8_t *cont, uint32_t cn) {
    uint16_t off = 0;
    if (cn < 1 || (cont[0] != 0 && cont[0] != 2) || cn < 1u + cont[0]) {
        error(h, idx, tid, E_SYNTAX);
        return;
    }
    if (cont[0] == 2) {
        off = be16(cont + 1);
        if (off >= total) {
            error(h, idx, tid, E_CONT);
            return;
        }
    }
    uint32_t room = h->ch[idx].rmtu > 5u + 2u + 3u ? h->ch[idx].rmtu - 5u - 2u - 3u : 0u;
    uint32_t chunk = total - off;
    if (chunk > max) chunk = max;
    if (chunk > room) chunk = room;
    if (chunk == 0) {
        error(h, idx, tid, E_PDU_SIZE);
        return;
    }
    uint8_t tail[2 + 3];
    wbe16(tail, (uint16_t)chunk);   // AttributeListByteCount, then the bytes, then continuation
    uint8_t c[3] = { 0, 0, 0 };
    uint16_t cl = 1;
    if (off + chunk < total) {
        c[0] = 2;
        wbe16(c + 1, (uint16_t)(off + chunk));
        cl = 3;
    }
    uint8_t *p = bt_l2_alloc(h, h->ch[idx].rcid, (uint16_t)(5u + 2u + chunk + cl));
    if (!p) return;
    p[0] = id;
    wbe16(p + 1, tid);
    wbe16(p + 3, (uint16_t)(2u + chunk + cl));
    memcpy(p + 5, tail, 2);
    memcpy(p + 7, h->sdp + off, chunk);
    memcpy(p + 7 + chunk, c, cl);
    bt_l2_commit(h, (uint16_t)(5u + 2u + chunk + cl));
}

void bt_sdp_rx(BtHost *h, uint8_t idx, const uint8_t *p, uint16_t n) {
    h->n[BT_N_SDP_REQS]++;
    if (n < 5) return;
    uint8_t id = p[0];
    uint16_t tid = be16(p + 1), plen = be16(p + 3);
    if (plen + 5u > n) {
        error(h, idx, tid, E_PDU_SIZE);
        return;
    }
    const uint8_t *q = p + 5;
    uint32_t u[PATTERN_MAX], used = 0, used2 = 0;
    uint8_t cnt = 0;
    Ranges rg;
    if (id == PDU_SS_REQ) {
        if (!pattern(q, plen, u, &cnt, &used) || used + 3u > plen) {
            error(h, idx, tid, E_SYNTAX);
            return;
        }
        uint16_t maxc = be16(q + used);
        uint8_t b[4 + 4 * RECS];
        uint16_t k = 0;
        for (unsigned i = 0; i < RECS && k < maxc; i++)
            if (matches(REC(h, i), u, cnt)) {
                uint32_t hd = k_recs[i].handle;
                b[4 + 4 * k] = (uint8_t)(hd >> 24);
                b[5 + 4 * k] = (uint8_t)(hd >> 16);
                b[6 + 4 * k] = (uint8_t)(hd >> 8);
                b[7 + 4 * k] = (uint8_t)hd;
                k++;
            }
        wbe16(b, k);
        wbe16(b + 2, k);
        uint8_t cont = 0;
        reply(h, idx, PDU_SS_RSP, tid, b, (uint16_t)(4u + 4u * k), &cont, 1);
    } else if (id == PDU_SA_REQ) {
        if (plen < 6u + 1u) {
            error(h, idx, tid, E_SYNTAX);
            return;
        }
        uint32_t hd = be32(q);
        uint16_t max = be16(q + 4);
        if (!ranges(q + 6, plen - 6u, &rg, &used2) || 6u + used2 >= plen || max < 7) {
            error(h, idx, tid, E_SYNTAX);
            return;
        }
        const SdpRec *r = NULL;
        for (unsigned i = 0; i < RECS; i++)
            if (k_recs[i].handle == hd) r = REC(h, i);
        if (!r) {
            error(h, idx, tid, E_BAD_HANDLE);
            return;
        }
        uint32_t total = attr_list(h, r, &rg, h->sdp, BT_SDP_SCRATCH);
        if (!total) {
            h->sdp[0] = 0x35;
            h->sdp[1] = 0;
            total = 2;
        }
        attr_reply(h, idx, PDU_SA_RSP, tid, total, max, q + 6 + used2, plen - 6u - used2);
    } else if (id == PDU_SSA_REQ) {
        if (!pattern(q, plen, u, &cnt, &used) || used + 2u >= plen) {
            error(h, idx, tid, E_SYNTAX);
            return;
        }
        uint16_t max = be16(q + used);
        if (!ranges(q + used + 2, plen - used - 2u, &rg, &used2) || used + 2u + used2 >= plen || max < 7) {
            error(h, idx, tid, E_SYNTAX);
            return;
        }
        uint32_t len = 0;
        for (unsigned i = 0; i < RECS; i++) {
            if (!matches(REC(h, i), u, cnt)) continue;
            len += attr_list(h, REC(h, i), &rg, h->sdp + 3 + len, BT_SDP_SCRATCH - 3u - len);
        }
        uint32_t total = seal_des(h->sdp, len);
        attr_reply(h, idx, PDU_SSA_RSP, tid, total, max, q + used + 2 + used2, plen - used - 2u - used2);
    } else {
        error(h, idx, tid, E_SYNTAX);
    }
}
