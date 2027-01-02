/*
 * ctrl_wire.c: UDP and BLE control framing (SDK-free). Wire format and security model:
 * current_architecture.md "UDP control transport (Phase 4)" and "BLE control transport (Phase 8)".
 */
#include "ctrl_wire.h"
#include "radio_ram.h"

#include <string.h>

// Wire status codes shared with vc_ctrl.h (kept literal so this file stays SDK-free).
#define ST_OK        0x00u
#define ST_BUSY      0x01u
#define ST_LOCKED    0x04u
#define ST_OVERSIZE  0x06u
#define ST_FRAME     0x07u
#define ST_AUTH      0x08u
#define ST_DISABLED  0x09u
#define ST_VC_BUSY   0x17u

typedef struct {
    uint8_t  type, bReq, flags;
    uint16_t seq, wValue, wIndex, wLength;
} Req;

static uint16_t RADIO_UDP_RAM(le16)(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void RADIO_UDP_RAM(put16)(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

bool RADIO_UDP_RAM(ctrl_wire_token_eq)(const uint8_t *a, const uint8_t *b, uint8_t n) {
    volatile uint8_t d = 0;   // volatile: the loop must not end early on a mismatch
    for (uint8_t i = 0; i < n; i++) d = (uint8_t)(d | (a[i] ^ b[i]));
    return d == 0;
}

void ctrl_wire_init(CtrlWire *w) {
    memset(w, 0, sizeof *w);
    w->port = CTRL_WIRE_PORT_DEFAULT;
}

// Telemetry belongs to the holder: every way the holder goes or changes ends it.
static RADIO_COLD void telem_end(CtrlWire *w, uint8_t why) {
    if (!w->tm.interval_ms) return;
    w->tm.interval_ms = 0;
    w->tm.next_item = 0;
    w->tm.end = why;
}

void ctrl_wire_drop_peer(CtrlWire *w, const CtrlWireOps *ops, uint8_t why) {
    if (w->has_peer && ops) ops->peer_active(false);
    w->has_peer = false;
    w->taken_owed = false;
    w->out_wait = CW_OW_NONE;
    w->ded_valid = false;
    telem_end(w, why);
}

void ctrl_wire_config(CtrlWire *w, const CtrlWireOps *ops, bool enabled, bool open, uint16_t port,
                      const uint8_t *token) {
    bool same = w->open == open && w->token == token;
    w->enabled = enabled;
    w->open = open;
    w->port = port ? port : (uint16_t)CTRL_WIRE_PORT_DEFAULT;
    w->token = token;
    if (!same) ctrl_wire_drop_peer(w, ops, CW_TE_CONFIG);
    else if (!enabled) ctrl_wire_drop_xport(w, ops, false, CW_TE_CONFIG);
}

void ctrl_wire_config_ble(CtrlWire *w, const CtrlWireOps *ops, bool on) {
    w->ble_on = on;
    if (!on) ctrl_wire_drop_xport(w, ops, true, CW_TE_CONFIG);
}

// ---- bad-token limiter: fixed 10 s windows, CTRL_WIRE_LIMIT_SLOTS addresses plus a shared bucket ----

static void RADIO_UDP_RAM(lim_window)(CtrlWire *w, uint32_t now) {
    if (now - w->lim_t0 < CTRL_WIRE_LIMIT_US) return;
    w->lim_t0 = now;
    memset(w->lim_count, 0, sizeof w->lim_count);
}

// Slot of ip, a free slot claimed for it, or the shared bucket.
static unsigned RADIO_UDP_RAM(lim_slot)(CtrlWire *w, uint32_t ip, bool claim) {
    unsigned free_at = CTRL_WIRE_LIMIT_SLOTS;
    for (unsigned i = 0; i < CTRL_WIRE_LIMIT_SLOTS; i++) {
        if (w->lim_count[i] && w->lim_ip[i] == ip) return i;
        if (!w->lim_count[i] && free_at == CTRL_WIRE_LIMIT_SLOTS) free_at = i;
    }
    if (claim && free_at < CTRL_WIRE_LIMIT_SLOTS) w->lim_ip[free_at] = ip;
    return free_at;
}

static bool RADIO_UDP_RAM(lim_blocked)(CtrlWire *w, uint32_t ip) {
    return w->lim_count[lim_slot(w, ip, false)] >= CTRL_WIRE_LIMIT_BAD;
}

static void RADIO_UDP_RAM(lim_bad)(CtrlWire *w, uint32_t ip) {
    unsigned i = lim_slot(w, ip, true);
    if (w->lim_count[i] < 0xFFu) w->lim_count[i]++;
}

// ---- replies ----

static bool RADIO_UDP_RAM(send_reply)(CtrlWire *w, const CtrlWireOps *ops, void *ctx, const CtrlAddr *to,
                       uint8_t *buf, uint8_t type, uint16_t seq, uint8_t status, uint16_t len) {
    buf[0] = CTRL_WIRE_SYNC;
    buf[1] = (uint8_t)(type | CW_REPLY);
    put16(buf + 2, seq);
    buf[4] = status;
    buf[5] = 0;
    put16(buf + 6, len);
    if (ops->tx_send(ctx, to, (uint16_t)(CTRL_WIRE_REPLY_HDR + len))) return true;
    w->st.tx_lost++;
    return false;
}

// A status-only reply (also every reply an unauthenticated sender can get, bar DISCOVER).
static void RADIO_UDP_RAM(reply_status)(CtrlWire *w, const CtrlWireOps *ops, void *ctx, const CtrlAddr *to,
                         const Req *q, uint8_t status) {
    uint16_t cap;
    uint8_t *buf = ops->tx_buf(ctx, &cap);
    if (!buf || cap < CTRL_WIRE_REPLY_HDR) {
        w->st.tx_lost++;
        return;
    }
    send_reply(w, ops, ctx, to, buf, q->type, q->seq, status, 0);
}

static bool RADIO_UDP_RAM(transient)(uint8_t st) { return st == ST_BUSY || st == ST_LOCKED || st == ST_VC_BUSY; }

static void RADIO_UDP_RAM(note_time)(CtrlWire *w, const CtrlWireOps *ops, void *ctx, uint32_t t0, const Req *q) {
    uint32_t dt = ops->now_us(ctx) - t0;
    if (dt > w->st.worst_us) {
        w->st.worst_us = (uint16_t)(dt > 0xFFFFu ? 0xFFFFu : dt);
        w->st.worst_id = (uint16_t)((q->wIndex & 0xFF00u) | q->bReq);
    }
}

static void RADIO_UDP_RAM(do_set)(CtrlWire *w, const CtrlWireOps *ops, void *ctx, const CtrlAddr *from,
                   const Req *q, const uint8_t *payload, uint16_t plen) {
    if (w->ded_valid && w->ded_ip == from->ip && w->ded_port == from->port && w->ded_seq == q->seq) {
        w->st.dedupe++;
        reply_status(w, ops, ctx, from, q, w->ded_status);
        return;
    }
    uint8_t small[CTRL_WIRE_SMALL_SET];
    const uint8_t *p = payload;
    if (plen <= sizeof small) {   // a handler may reuse the packet buffer (an ioctl, say)
        memcpy(small, payload, plen);
        p = small;
    }
    uint32_t t0 = ops->now_us(ctx);
    uint8_t st = ops->set(q->bReq, q->wValue, q->wIndex, p, plen);
    note_time(w, ops, ctx, t0, q);
    w->st.ran++;
    if (transient(st)) {
        w->st.busy++;
    } else {
        w->ded_valid = true;
        w->ded_ip = from->ip;
        w->ded_port = from->port;
        w->ded_seq = q->seq;
        w->ded_status = st;
    }
    reply_status(w, ops, ctx, from, q, st);
}

static void RADIO_UDP_RAM(do_get)(CtrlWire *w, const CtrlWireOps *ops, void *ctx, const CtrlAddr *from, const Req *q) {
    uint16_t want = q->wLength;
    if (want == 0 || want > CTRL_WIRE_CHUNK_MAX) want = CTRL_WIRE_CHUNK_MAX;
    const uint8_t *resp = NULL;
    uint16_t len = 0;
    uint32_t t0 = ops->now_us(ctx);
    uint8_t st = ops->get(q->bReq, q->wValue, q->wIndex, want, &resp, &len);
    note_time(w, ops, ctx, t0, q);
    w->st.ran++;
    if (transient(st)) w->st.busy++;
    uint16_t cap;
    uint8_t *buf = ops->tx_buf(ctx, &cap);
    if (st != ST_OK || !resp) len = 0;
    if (!buf || cap < CTRL_WIRE_REPLY_HDR + len) {
        w->st.tx_lost++;
        if (st == ST_OK) ops->get_done();
        return;
    }
    if (len) memmove(buf + CTRL_WIRE_REPLY_HDR, resp, len);
    if (st == ST_OK) ops->get_done();
    send_reply(w, ops, ctx, from, buf, q->type, q->seq, st, len);
}

// ---- the holder (flash: HELLO, BYE, claims and lapses; the request path only compares addresses) ----

static bool RADIO_UDP_RAM(expired)(const CtrlWire *w, uint32_t now) {
    return (int32_t)(now - w->peer_until) >= 0;   // valid while held: the poll lapses it in time
}

// The holder changed or left: the next one starts with no chunked transfer and no saved SET.
static RADIO_COLD void holder_clean(CtrlWire *w, const CtrlWireOps *ops, uint8_t why) {
    w->out_wait = CW_OW_NONE;   // never commit a send on behalf of a holder or notice that has changed
    w->ded_valid = false;
    telem_end(w, why);
    ops->session_reset();
}

// ID and name stay readable for a control-taken notice still owed; readers gate them on has_peer.
static RADIO_COLD void holder_drop(CtrlWire *w, const CtrlWireOps *ops, uint8_t why) {
    if (w->has_peer) ops->peer_active(false);
    w->has_peer = false;
    holder_clean(w, ops, why);
}

void ctrl_wire_drop_xport(CtrlWire *w, const CtrlWireOps *ops, bool ble, uint8_t why) {
    if (w->taken_owed && ctrl_wire_addr_ble(&w->taken_to) == ble) w->taken_owed = false;
    if (ble) w->out_wait = CW_OW_NONE;
    if (w->has_peer && ctrl_wire_addr_ble(&w->peer) == ble) holder_drop(w, ops, why);
}

void ctrl_wire_drop_addr(CtrlWire *w, const CtrlWireOps *ops, const CtrlAddr *a, uint8_t why) {
    if (w->taken_owed && w->taken_to.ip == a->ip && w->taken_to.port == a->port) w->taken_owed = false;
    if (w->has_peer && w->peer.ip == a->ip && w->peer.port == a->port) holder_drop(w, ops, why);
}

static RADIO_COLD void holder_lapse(CtrlWire *w, const CtrlWireOps *ops) {
    holder_drop(w, ops, CW_TE_LAPSE);
    w->hst.lapses++;
}

// The new holder's address; a new address starts the notification consumer with no backlog.
static RADIO_COLD void peer_set(CtrlWire *w, const CtrlWireOps *ops, const CtrlAddr *from, uint32_t now) {
    bool same = w->has_peer && w->peer.ip == from->ip && w->peer.port == from->port;
    if (w->has_peer && !same) ops->peer_active(false);
    w->peer = *from;
    w->peer_until = now + CTRL_WIRE_PEER_US;
    w->wake_at = w->peer_until;
    if (!same) ops->peer_active(true);
    w->has_peer = true;
}

static RADIO_COLD void holder_ident(CtrlWire *w, const uint8_t *id, const uint8_t *name) {
    memcpy(w->holder_id, id, CTRL_WIRE_ID_LEN);
    memset(w->holder_name, 0, CTRL_WIRE_NAME_LEN);
    for (unsigned i = 0; i < CTRL_WIRE_NAME_LEN && name[i]; i++) w->holder_name[i] = name[i];
}

// Control was free. id and name are those of an anonymous client for a GET, SET or legacy HELLO.
static RADIO_COLD void holder_claim(CtrlWire *w, const CtrlWireOps *ops, const CtrlAddr *from,
                                    const uint8_t *id, const uint8_t *name, uint32_t now) {
    holder_clean(w, ops, CW_TE_HOLDER);
    peer_set(w, ops, from, now);
    holder_ident(w, id, name);
    w->hst.claims++;
}

static RADIO_COLD void reply_name(CtrlWire *w, const CtrlWireOps *ops, void *ctx, const CtrlAddr *to,
                                  const Req *q, uint8_t status) {
    uint16_t cap;
    uint8_t *buf = ops->tx_buf(ctx, &cap);
    if (!buf || cap < CTRL_WIRE_REPLY_HDR + CTRL_WIRE_NAME_LEN) {
        w->st.tx_lost++;
        return;
    }
    memcpy(buf + CTRL_WIRE_REPLY_HDR, w->holder_name, CTRL_WIRE_NAME_LEN);
    send_reply(w, ops, ctx, to, buf, q->type, q->seq, status, CTRL_WIRE_NAME_LEN);
}

// HELLO and BYE, authenticated. Layouts: current_architecture.md "One network controller".
static RADIO_COLD void hello_bye(CtrlWire *w, const CtrlWireOps *ops, void *ctx, const CtrlAddr *from,
                                 const Req *q, const uint8_t *payload, uint16_t plen, uint32_t now, bool mine) {
    if (q->type == CW_BYE) {
        if (mine) {
            holder_drop(w, ops, CW_TE_BYE);
            w->hst.releases++;
        }
        reply_status(w, ops, ctx, from, q, ST_OK);
        return;
    }
    if (plen && plen < CTRL_WIRE_HELLO_LEN) {
        w->st.malformed++;
        reply_status(w, ops, ctx, from, q, ST_FRAME);
        return;
    }
    // Copied out first: the payload may lie in the reply buffer.
    uint8_t id[CTRL_WIRE_ID_LEN] = { 0 }, name[CTRL_WIRE_NAME_LEN] = { 0 };
    bool take = false;
    if (plen) {
        memcpy(id, payload, sizeof id);
        memcpy(name, payload + CTRL_WIRE_ID_LEN, sizeof name);
        take = (payload[CTRL_WIRE_ID_LEN + CTRL_WIRE_NAME_LEN] & 1u) != 0;
    }
    uint8_t any = 0;
    for (unsigned i = 0; i < sizeof id; i++) any |= id[i];
    if (!w->has_peer) {
        holder_claim(w, ops, from, id, name, now);
    } else if (mine) {
        if (plen) holder_ident(w, id, name);
    } else if (any && memcmp(id, w->holder_id, sizeof id) == 0) {
        holder_clean(w, ops, CW_TE_HOLDER);   // the same client from a new socket: its old transfers are dead
        peer_set(w, ops, from, now);
        holder_ident(w, id, name);
        w->hst.reclaims++;
    } else if (take) {
        w->taken_to = w->peer;
        w->taken_owed = true;
        holder_clean(w, ops, CW_TE_HOLDER);
        peer_set(w, ops, from, now);
        holder_ident(w, id, name);
        w->hst.takeovers++;
    } else {
        w->hst.in_use++;
        reply_name(w, ops, ctx, from, q, CTRL_WIRE_ST_IN_USE);
        return;
    }
    reply_status(w, ops, ctx, from, q, ST_OK);
}

// Not the live holder's GET or SET. Returns true when the request is to run (a claim while free).
static RADIO_COLD bool holder_slow(CtrlWire *w, const CtrlWireOps *ops, void *ctx, const CtrlAddr *from,
                                   const Req *q, const uint8_t *payload, uint16_t plen, uint32_t now, bool mine) {
    static const uint8_t anon[CTRL_WIRE_NAME_LEN];
    if (w->has_peer && expired(w, now)) holder_lapse(w, ops);
    if (q->type == CW_HELLO || q->type == CW_BYE) {
        hello_bye(w, ops, ctx, from, q, payload, plen, now, mine);
        return false;
    }
    if (!w->has_peer) {
        holder_claim(w, ops, from, anon, anon, now);
        return true;
    }
    w->hst.in_use++;
    reply_status(w, ops, ctx, from, q, CTRL_WIRE_ST_IN_USE);
    return false;
}

void ctrl_wire_discover(const CtrlWire *w, const CtrlWireOps *ops, void *ctx, uint8_t p[CTRL_WIRE_DISCOVER_LEN]) {
    ops->discover(p);
    p[0] = CTRL_WIRE_VERSION;
    // Bit 0 token required (clear in open mode; only answered while on), bit 1 one is provisioned.
    p[7] = (uint8_t)((w->open ? 0u : 1u) | (w->token ? 2u : 0u));
    put16(p + 14, w->port);
    uint8_t *h = p + CTRL_WIRE_DISC_HOLDER;
    bool held = w->has_peer && !expired(w, ops->now_us(ctx));
    memset(h, 0, CTRL_WIRE_DISCOVER_LEN - CTRL_WIRE_DISC_HOLDER);
    h[0] = (uint8_t)((w->open ? 1u : 0u) | (held ? 2u : 0u) | (held && ctrl_wire_addr_ble(&w->peer) ? 4u : 0u));
    if (held) {
        memcpy(h + 1, w->holder_id, CTRL_WIRE_ID_LEN);
        memcpy(h + 1 + CTRL_WIRE_ID_LEN, w->holder_name, CTRL_WIRE_NAME_LEN);
    }
}

static RADIO_COLD void do_discover(CtrlWire *w, const CtrlWireOps *ops, void *ctx, const CtrlAddr *from,
                                   const Req *q) {
    uint16_t cap;
    uint8_t *buf = ops->tx_buf(ctx, &cap);
    if (!buf || cap < CTRL_WIRE_REPLY_HDR + CTRL_WIRE_DISCOVER_LEN) {
        w->st.tx_lost++;
        return;
    }
    ctrl_wire_discover(w, ops, ctx, buf + CTRL_WIRE_REPLY_HDR);
    if (send_reply(w, ops, ctx, from, buf, q->type, q->seq, ST_OK, CTRL_WIRE_DISCOVER_LEN)) w->st.discovers++;
}

void RADIO_UDP_RAM(ctrl_wire_rx)(CtrlWire *w, const CtrlWireOps *ops, void *ctx, const CtrlAddr *from, bool bcast,
                  const uint8_t *d, uint16_t n) {
    w->st.rx++;
    if (n < CTRL_WIRE_REQ_HDR || d[0] != CTRL_WIRE_SYNC) {
        w->st.malformed++;
        return;
    }
    Req q = { d[1], d[12], d[13], le16(d + 2), le16(d + 14), le16(d + 16), le16(d + 18) };
    uint8_t tok[CTRL_WIRE_TOKEN_LEN];
    memcpy(tok, d + 4, sizeof tok);
    const uint8_t *payload = d + CTRL_WIRE_REQ_HDR;
    uint16_t plen = (uint16_t)(n - CTRL_WIRE_REQ_HDR);
    bool known = q.type == CW_SET || q.type == CW_GET || q.type == CW_DISCOVER || q.type == CW_HELLO ||
                 q.type == CW_BYE;
    if (!known || (bcast && q.type != CW_DISCOVER)) {
        w->st.malformed++;
        return;
    }
    bool en = (from->ip | from->port) ? w->enabled : w->ble_on;   // ctrl_wire_addr_ble(), 12 B less RAM
    if (q.type == CW_DISCOVER) {
        // Off means invisible: no answer of any kind.
        if (!en) w->st.disabled++;
        else do_discover(w, ops, ctx, from, &q);
        return;
    }
    uint32_t now = ops->now_us(ctx);
    // Token first, every time: the limiter only mutes AUTH replies, so a flood of bad tokens
    // (spoofed source or not) can never lock the real token holder out. Open mode skips both.
    if (!(w->open && en) && (!w->token || !ctrl_wire_token_eq(tok, w->token, CTRL_WIRE_TOKEN_LEN))) {
        lim_window(w, now);
        if (lim_blocked(w, from->ip)) {
            w->st.limited++;
            return;
        }
        lim_bad(w, from->ip);
        w->st.auth++;
        if (en) reply_status(w, ops, ctx, from, &q, ST_AUTH);
        else w->st.disabled++;
        return;
    }
    if (!en) {
        // Only a holder of the token learns that control was switched off.
        w->st.disabled++;
        reply_status(w, ops, ctx, from, &q, ST_DISABLED);
        return;
    }
    bool mine = w->has_peer && w->peer.ip == from->ip && w->peer.port == from->port && !expired(w, now);
    // Any authenticated request from the holder keeps it, and refreshes its MAC.
    if (mine) {
        memcpy(w->peer.mac, from->mac, 6);
        w->peer_until = now + CTRL_WIRE_PEER_US;
    }
    // The holder's GET and SET stay in RAM; everything else takes one call into flash.
    if ((!mine || q.type > CW_GET) && !holder_slow(w, ops, ctx, from, &q, payload, plen, now, mine)) return;
    if (q.type == CW_GET) {
        if (plen) {
            w->st.malformed++;
            reply_status(w, ops, ctx, from, &q, ST_FRAME);
            return;
        }
        do_get(w, ops, ctx, from, &q);
        return;
    }
    if (plen != q.wLength) {
        w->st.malformed++;
        reply_status(w, ops, ctx, from, &q, ST_FRAME);
        return;
    }
    if (plen > CTRL_WIRE_CHUNK_MAX) {
        w->st.malformed++;
        reply_status(w, ops, ctx, from, &q, ST_OVERSIZE);
        return;
    }
    do_set(w, ops, ctx, from, &q, payload, plen);
}

// The holder a takeover displaced: one datagram, A5 41, 0 u16, length u16, the new holder's name.
static RADIO_COLD void send_taken(CtrlWire *w, const CtrlWireOps *ops, void *ctx) {
    uint16_t cap;
    uint8_t *buf = ops->tx_buf(ctx, &cap);
    if (!buf || cap < CTRL_WIRE_NOTIFY_HDR + CTRL_WIRE_NAME_LEN) return;
    buf[0] = CTRL_WIRE_SYNC;
    buf[1] = CW_TAKEN;
    buf[2] = buf[3] = 0;
    put16(buf + 4, CTRL_WIRE_NAME_LEN);
    memcpy(buf + CTRL_WIRE_NOTIFY_HDR, w->holder_name, CTRL_WIRE_NAME_LEN);
    if (!ops->tx_send(ctx, &w->taken_to, (uint16_t)(CTRL_WIRE_NOTIFY_HDR + CTRL_WIRE_NAME_LEN))) return;
    if (ops->tx_track) {
        ops->tx_track(ctx, true);
        w->out_wait = CW_OW_TAKEN;
        return;
    }
    w->taken_owed = false;
    w->hst.taken_sent++;
}

// ---- telemetry push (flash; main loop only). Wire format: current_architecture.md "Telemetry push" ----

#define TELEM_ITEMS 23u   // LEVELS, RTA_BANDS for channels 0 to 15, then sections 3 to 8

// GET id per section id, as listed beside CW_TS_* in ctrl_wire.h.
static const uint16_t k_telem_cmd[CW_TS_LAST + 1] = {
    0, CW_TS_CMD_LEVELS, CW_TS_CMD_RTA_BANDS, CW_TS_CMD_RTA_STATUS, CW_TS_CMD_LIMITER, CW_TS_CMD_SUBHARM,
    CW_TS_CMD_UPMIX, CW_TS_CMD_SYSTEM, CW_TS_CMD_SIGGEN,
};

uint16_t ctrl_wire_telem_cmd(uint8_t section) { return section <= CW_TS_LAST ? k_telem_cmd[section] : 0; }

static void tw16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static uint16_t tr16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static uint8_t telem_item(unsigned it, uint16_t *wv) {
    *wv = it >= 1 && it <= 16 ? (uint16_t)(it - 1) : 0;
    return it == 0 ? CW_TS_LEVELS : it <= 16 ? CW_TS_RTA_BANDS : (uint8_t)(it - 14);
}

static bool telem_wanted(const CtrlTelem *t, unsigned it, bool slow) {
    uint16_t wv;
    uint8_t sec = telem_item(it, &wv);
    if (!(t->mask & (1u << sec))) return false;
    if (sec == CW_TS_RTA_BANDS && !(t->rta_mask & (1u << wv))) return false;
    return slow || !(t->slow_mask & (1u << sec));
}

static void telem_advance(CtrlTelem *t, uint32_t now, uint32_t iv) {
    t->due += iv;
    if ((int32_t)(now - t->due) >= 0) t->due = now + iv;   // late: resynchronise, never catch up
}

// One telemetry datagram: a new refresh when due, else the second part of the last one.
static RADIO_COLD void telem_poll(CtrlWire *w, const CtrlWireOps *ops, void *ctx, uint32_t now) {
    CtrlTelem *t = &w->tm;
    uint32_t iv = (uint32_t)t->interval_ms * 1000u;
    bool first = t->next_item == 0;
    if (first) {
        int32_t late = (int32_t)(now - t->due);
        if (late < 0) return;
        if ((uint32_t)late >= iv / 2) {   // no buffer for half an interval: this refresh is skipped
            t->skipped++;
            telem_advance(t, now, iv);
            return;
        }
    } else if ((int32_t)(now - t->due) >= 0) {   // part 2 never delays the next refresh
        t->next_item = 0;
        t->skipped++;
        return;
    }
    uint16_t cap;
    uint8_t *buf = ops->tx_buf(ctx, &cap);
    if (!buf || cap < CTRL_WIRE_TELEM_HDR) return;
    uint32_t t0 = ops->now_us(ctx);
    bool slow = first ? t->slow_n == 0 : t->slow_now;
    uint16_t off = CTRL_WIRE_TELEM_HDR;
    unsigned it = first ? 0 : t->next_item;
    for (; it < TELEM_ITEMS; it++) {
        if (!telem_wanted(t, it, slow)) continue;
        uint16_t wv, n = 0;
        uint8_t sec = telem_item(it, &wv);
        if (!ops->telem_live(sec)) continue;
        const uint8_t *r = NULL;
        uint8_t st = ops->peek(k_telem_cmd[sec], wv, &r, &n);
        if (st == ST_BUSY || st == ST_LOCKED || st == ST_VC_BUSY) return;   // retried by a later poll
        if (st != ST_OK || !r) continue;   // not on this build, or a channel the GET refuses
        if ((uint32_t)off + CTRL_WIRE_TELEM_SEC_HDR + n > cap) break;
        buf[off] = sec;
        tw16(buf + off + 1, n);
        memcpy(buf + off + CTRL_WIRE_TELEM_SEC_HDR, r, n);
        off = (uint16_t)(off + CTRL_WIRE_TELEM_SEC_HDR + n);
    }
    uint16_t cut = 0;
    if (!first)
        for (unsigned k = it; k < TELEM_ITEMS; k++) cut = (uint16_t)(cut + telem_wanted(t, k, slow));
    buf[0] = CTRL_WIRE_SYNC;
    buf[1] = CW_TELEM;
    tw16(buf + 2, t->seq);
    tw16(buf + 4, (uint16_t)(off - CTRL_WIRE_TELEM_HDR));
    memcpy(buf + 6, &t0, 4);   // little-endian on every DSPi target and host test
    buf[10] = first ? 0 : 1;
    buf[11] = (!first || it < TELEM_ITEMS) ? 2 : 1;
    buf[12] = t->epoch;
    if (!ops->tx_send(ctx, &w->peer, off)) return;
    t->seq++;
    t->sent++;
    t->cut = (uint16_t)(t->cut + cut);
    if (first) {
        t->slow_now = slow;
        t->slow_n = slow ? (uint8_t)(t->slow_div - 1u) : (uint8_t)(t->slow_n - 1u);
        t->next_item = it < TELEM_ITEMS ? (uint8_t)it : 0;
        telem_advance(t, now, iv);
    } else {
        t->next_item = 0;
    }
    uint32_t dt = ops->now_us(ctx) - t0;
    t->last_us = (uint16_t)(dt > 0xFFFFu ? 0xFFFFu : dt);
    if (t->last_us > t->worst_us) t->worst_us = t->last_us;
}

uint8_t ctrl_wire_telem_set(CtrlWire *w, uint32_t now, const uint8_t *p, uint16_t n) {
    if (n != CTRL_WIRE_TELEM_SUB_LEN) return 0x12u;   // VC_ERR_LENGTH
    CtrlTelem *t = &w->tm;
    uint16_t ms = tr16(p), mask = tr16(p + 2), slow = tr16(p + 6);
    if (!ms) {
        telem_end(w, CW_TE_UNSUB);
        return ST_OK;
    }
    if (!mask || (mask & ~CTRL_WIRE_TELEM_MASK) || (slow & ~CTRL_WIRE_TELEM_MASK)) return 0x14u;   // VC_ERR_VALUE
    if (!w->has_peer) return 0x18u;   // VC_ERR_STATE: telemetry goes to the holder only
    if (ms < CTRL_WIRE_TELEM_MIN_MS) ms = CTRL_WIRE_TELEM_MIN_MS;
    if (ms > CTRL_WIRE_TELEM_MAX_MS) ms = CTRL_WIRE_TELEM_MAX_MS;
    if (ctrl_wire_addr_ble(&w->peer) && ms < CTRL_WIRE_TELEM_BLE_MS) ms = CTRL_WIRE_TELEM_BLE_MS;
    bool was = t->interval_ms != 0;
    if (!was) {
        uint8_t end = t->end, epoch = t->epoch;
        memset(t, 0, sizeof *t);
        t->end = end;
        t->epoch = (uint8_t)(epoch + 1u);
    }
    t->interval_ms = ms;
    t->mask = mask;
    t->rta_mask = tr16(p + 4);
    t->slow_mask = slow;
    t->slow_div = p[8] ? p[8] : 1u;
    if (t->slow_n >= t->slow_div) t->slow_n = 0;
    // A first subscription, or a shorter interval than the wait left, sends at once.
    if (!was || (int32_t)(t->due - now) > (int32_t)((uint32_t)ms * 1000u)) t->due = now;
    w->wake_at = now;
    return ST_OK;
}

void ctrl_wire_telem_get(const CtrlWire *w, uint8_t out[CTRL_WIRE_TELEM_GET_LEN]) {
    const CtrlTelem *t = &w->tm;
    memset(out, 0, CTRL_WIRE_TELEM_GET_LEN);
    out[0] = (uint8_t)((t->interval_ms ? 1u : 0u) | (t->next_item ? 2u : 0u));
    out[1] = t->end;
    tw16(out + 2, t->interval_ms);
    if (t->interval_ms) {
        tw16(out + 4, t->mask);
        tw16(out + 6, t->rta_mask);
        tw16(out + 8, t->slow_mask);
        out[10] = t->slow_div;
    }
    out[11] = t->epoch;
    tw16(out + 12, t->seq);
    tw16(out + 14, t->sent);
    tw16(out + 16, t->skipped);
    tw16(out + 18, t->cut);
    tw16(out + 20, t->worst_us);
    tw16(out + 22, t->last_us);
}

// The poll gate's deadline: the holder's lapse, or sooner the telemetry it owes.
static RADIO_COLD void wake_update(CtrlWire *w, uint32_t now) {
    w->wake_at = w->peer_until;
    uint32_t r = now + CTRL_WIRE_OUT_RETRY_US;
    if (w->out_wait && (!w->has_peer || (int32_t)(r - w->wake_at) < 0)) w->wake_at = r;
    if (!w->has_peer || !w->tm.interval_ms) return;
    uint32_t t = w->tm.next_item ? now : w->tm.due;
    if ((int32_t)(t - w->wake_at) < 0) w->wake_at = t;
}

// The holder's callbacks are the same in every ops table; only the packet path differs.
static RADIO_COLD void poll_one(CtrlWire *w, const CtrlWireOps *u, void *uc, const CtrlWireOps *b, void *bc,
                                uint32_t now) {
    if (w->has_peer && expired(w, now)) holder_lapse(w, u ? u : b);
    if (w->out_wait) {   // BLE: commit on the last fragment, resend whole if it was preempted or lost
        uint8_t ow = w->out_wait, st = b && ow != CW_OW_BLOCKED ? b->tx_track(bc, false) : CW_TX_LOST;
        if (st == CW_TX_BUSY) return;
        w->out_wait = CW_OW_NONE;
        if (st == CW_TX_SENT && ow == CW_OW_NOTIFY) {
            b->notify_commit();
            w->st.notifies++;
        } else if (st == CW_TX_SENT) {
            w->taken_owed = false;
            w->hst.taken_sent++;
        }
    }
    if (w->taken_owed) {
        bool ble = ctrl_wire_addr_ble(&w->taken_to);
        if (ble ? b : u) send_taken(w, ble ? b : u, ble ? bc : uc);
        else w->taken_owed = false;   // its transport is down
        if (w->taken_owed && ble && !w->out_wait) w->out_wait = CW_OW_BLOCKED;
        return;
    }
    bool ble = ctrl_wire_addr_ble(&w->peer);
    const CtrlWireOps *ops = ble ? b : u;
    void *ctx = ble ? bc : uc;
    if (!w->has_peer || !ops) return;
    uint16_t cap;
    uint8_t *buf = ops->tx_buf(ctx, &cap);
    uint16_t len = buf && cap > CTRL_WIRE_NOTIFY_HDR
                       ? ops->notify_peek(buf + CTRL_WIRE_NOTIFY_HDR, (uint16_t)(cap - CTRL_WIRE_NOTIFY_HDR)) : 0;
    if (!len) {
        // A BLE holder with no buffer may have a notification waiting: retry on the timer, not every pass.
        if (!buf && ops->tx_track) w->out_wait = CW_OW_BLOCKED;
        if (w->tm.interval_ms) telem_poll(w, ops, ctx, now);   // also with no buffer: it skips a late refresh
        return;
    }
    buf[0] = CTRL_WIRE_SYNC;
    buf[1] = CW_NOTIFY;
    buf[2] = buf[3] = 0;
    put16(buf + 4, len);
    if (!ops->tx_send(ctx, &w->peer, (uint16_t)(CTRL_WIRE_NOTIFY_HDR + len))) {
        if (ops->tx_track) w->out_wait = CW_OW_BLOCKED;
        return;
    }
    if (ops->tx_track) {   // popped only once the last fragment is out (above, on a later pass)
        ops->tx_track(ctx, true);
        w->out_wait = CW_OW_NOTIFY;
        return;
    }
    ops->notify_commit();
    w->st.notifies++;
}

void ctrl_wire_poll2(CtrlWire *w, const CtrlWireOps *udp, void *uctx, const CtrlWireOps *ble, void *bctx) {
    if (!ble || (!w->has_peer && !w->taken_owed)) w->out_wait = CW_OW_NONE;   // nothing in flight to wait on
    if ((!w->has_peer && !w->taken_owed) || (!udp && !ble)) return;
    uint32_t now = udp ? udp->now_us(uctx) : ble->now_us(bctx);
    poll_one(w, udp, uctx, ble, bctx, now);
    wake_update(w, now);
}
