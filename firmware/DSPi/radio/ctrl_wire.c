/*
 * ctrl_wire.c: UDP control framing (SDK-free). Wire format and security model:
 * current_architecture.md "UDP control transport (Phase 4)".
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

void ctrl_wire_drop_peer(CtrlWire *w, const CtrlWireOps *ops) {
    if (w->has_peer && ops) ops->peer_active(false);
    w->has_peer = false;
    w->taken_owed = false;
    w->ded_valid = false;
}

void ctrl_wire_config(CtrlWire *w, const CtrlWireOps *ops, bool enabled, bool open, uint16_t port,
                      const uint8_t *token) {
    bool same = w->enabled == enabled && w->open == open && w->token == token;
    w->enabled = enabled;
    w->open = open;
    w->port = port ? port : (uint16_t)CTRL_WIRE_PORT_DEFAULT;
    w->token = token;
    if (!same || !enabled) ctrl_wire_drop_peer(w, ops);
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
static RADIO_COLD void holder_clean(CtrlWire *w, const CtrlWireOps *ops) {
    w->ded_valid = false;
    ops->session_reset();
}

// ID and name stay readable for a control-taken notice still owed; readers gate them on has_peer.
static RADIO_COLD void holder_drop(CtrlWire *w, const CtrlWireOps *ops) {
    if (w->has_peer) ops->peer_active(false);
    w->has_peer = false;
    holder_clean(w, ops);
}

static RADIO_COLD void holder_lapse(CtrlWire *w, const CtrlWireOps *ops) {
    holder_drop(w, ops);
    w->hst.lapses++;
}

// The new holder's address; a new address starts the notification consumer with no backlog.
static RADIO_COLD void peer_set(CtrlWire *w, const CtrlWireOps *ops, const CtrlAddr *from, uint32_t now) {
    bool same = w->has_peer && w->peer.ip == from->ip && w->peer.port == from->port;
    if (w->has_peer && !same) ops->peer_active(false);
    w->peer = *from;
    w->peer_until = now + CTRL_WIRE_PEER_US;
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
    holder_clean(w, ops);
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
            holder_drop(w, ops);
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
        holder_clean(w, ops);   // the same client from a new socket: its old transfers are dead
        peer_set(w, ops, from, now);
        holder_ident(w, id, name);
        w->hst.reclaims++;
    } else if (take) {
        w->taken_to = w->peer;
        w->taken_owed = true;
        holder_clean(w, ops);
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

static RADIO_COLD void do_discover(CtrlWire *w, const CtrlWireOps *ops, void *ctx, const CtrlAddr *from,
                                   const Req *q) {
    uint16_t cap;
    uint8_t *buf = ops->tx_buf(ctx, &cap);
    if (!buf || cap < CTRL_WIRE_REPLY_HDR + CTRL_WIRE_DISCOVER_LEN) {
        w->st.tx_lost++;
        return;
    }
    uint8_t *p = buf + CTRL_WIRE_REPLY_HDR;
    ops->discover(p);
    p[0] = CTRL_WIRE_VERSION;
    // Bit 0 token required (clear in open mode; only answered while on), bit 1 one is provisioned.
    p[7] = (uint8_t)((w->open ? 0u : 1u) | (w->token ? 2u : 0u));
    put16(p + 14, w->port);
    uint8_t *h = p + CTRL_WIRE_DISC_HOLDER;
    bool held = w->has_peer && !expired(w, ops->now_us(ctx));
    memset(h, 0, CTRL_WIRE_DISCOVER_LEN - CTRL_WIRE_DISC_HOLDER);
    h[0] = (uint8_t)((w->open ? 1u : 0u) | (held ? 2u : 0u));
    if (held) {
        memcpy(h + 1, w->holder_id, CTRL_WIRE_ID_LEN);
        memcpy(h + 1 + CTRL_WIRE_ID_LEN, w->holder_name, CTRL_WIRE_NAME_LEN);
    }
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
    if (q.type == CW_DISCOVER) {
        // Off means invisible: no answer of any kind.
        if (!w->enabled) w->st.disabled++;
        else do_discover(w, ops, ctx, from, &q);
        return;
    }
    uint32_t now = ops->now_us(ctx);
    // Token first, every time: the limiter only mutes AUTH replies, so a flood of bad tokens
    // (spoofed source or not) can never lock the real token holder out. Open mode skips both.
    if (!(w->open && w->enabled) && (!w->token || !ctrl_wire_token_eq(tok, w->token, CTRL_WIRE_TOKEN_LEN))) {
        lim_window(w, now);
        if (lim_blocked(w, from->ip)) {
            w->st.limited++;
            return;
        }
        lim_bad(w, from->ip);
        w->st.auth++;
        if (w->enabled) reply_status(w, ops, ctx, from, &q, ST_AUTH);
        else w->st.disabled++;
        return;
    }
    if (!w->enabled) {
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
    w->taken_owed = false;
    w->hst.taken_sent++;
}

void ctrl_wire_poll(CtrlWire *w, const CtrlWireOps *ops, void *ctx) {
    if (!w->has_peer && !w->taken_owed) return;
    if (w->has_peer && expired(w, ops->now_us(ctx))) holder_lapse(w, ops);
    if (w->taken_owed) {
        send_taken(w, ops, ctx);
        return;
    }
    if (!w->has_peer) return;
    uint16_t cap;
    uint8_t *buf = ops->tx_buf(ctx, &cap);
    if (!buf || cap <= CTRL_WIRE_NOTIFY_HDR) return;
    uint16_t len = ops->notify_peek(buf + CTRL_WIRE_NOTIFY_HDR, (uint16_t)(cap - CTRL_WIRE_NOTIFY_HDR));
    if (!len) return;
    buf[0] = CTRL_WIRE_SYNC;
    buf[1] = CW_NOTIFY;
    buf[2] = buf[3] = 0;
    put16(buf + 4, len);
    if (!ops->tx_send(ctx, &w->peer, (uint16_t)(CTRL_WIRE_NOTIFY_HDR + len))) return;
    ops->notify_commit();
    w->st.notifies++;
}
