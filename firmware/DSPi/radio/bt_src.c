/*
 * bt_src.c: A2DP source role of the Bluetooth host (see bt_src.h).
 * Protocol: Core Vol 4 Part E 7.1.1 and 7.7 (inquiry), RFC 3550, A2DP 1.3 4.3 (SBC media payload).
 */
#include "bt_host.h"
#include "bt_tap.h"
#include "sbc_enc.h"

#include <string.h>

#define OP_INQUIRY          0x0401u
#define OP_INQUIRY_CANCEL   0x0402u
#define OP_INQUIRY_MODE     0x0C45u
#define EVT_INQ_COMPLETE    0x01u
#define EVT_INQ_RESULT      0x02u
#define EVT_INQ_RSSI        0x22u
#define EVT_INQ_EIR         0x2Fu
#define RSSI_UNKNOWN        127
#define RTP_HDR             12u
#define MEDIA_HDR           (RTP_HDR + 1u)

static void wbe16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

// ---- inquiry ----

static void found_name(BtSrcFound *f, const uint8_t *e, uint16_t n) {
    for (uint16_t o = 0; o + 1u < n && e[o] && o + 1u + e[o] <= n; o = (uint16_t)(o + 1u + e[o])) {
        if (e[o + 1] != 0x08u && e[o + 1] != 0x09u) continue;   // shortened or complete local name
        uint8_t k = (uint8_t)(e[o] - 1u);
        if (k > BT_SRC_NAME - 1u) k = BT_SRC_NAME - 1u;
        memset(f->name, 0, sizeof f->name);
        memcpy(f->name, e + o + 2, k);
        return;
    }
}

static BtSrcFound *found_at(BtSrc *s, const uint8_t addr[6]) {
    for (uint8_t i = 0; i < s->n_found; i++)
        if (!memcmp(s->found[i].addr, addr, 6)) return &s->found[i];
    if (s->n_found >= BT_SRC_FOUND) return NULL;
    BtSrcFound *f = &s->found[s->n_found++];
    memset(f, 0, sizeof *f);
    memcpy(f->addr, addr, 6);
    f->rssi = RSSI_UNKNOWN;
    return f;
}

void bt_src_event(BtHost *h, uint8_t code, const uint8_t *q, uint8_t len) {
    BtSrc *s = &h->src;
    if (code == EVT_INQ_COMPLETE) {
        s->scanning = false;
        return;
    }
    if ((code != EVT_INQ_RESULT && code != EVT_INQ_RSSI && code != EVT_INQ_EIR) || len < 1) return;
    unsigned n = q[0];
    if (code == EVT_INQ_EIR && n != 1u) return;
    if (len < 1u + 14u * n) return;
    for (unsigned i = 0; i < n; i++) {
        const uint8_t *cod = q + 1u + (code == EVT_INQ_RESULT ? 9u : 8u) * n + 3u * i;
        if ((cod[1] & 0x1Fu) != 0x04u) continue;   // major class audio/video only
        BtSrcFound *f = found_at(s, q + 1u + 6u * i);
        if (!f) return;
        memcpy(f->cod, cod, 3);
        if (code != EVT_INQ_RESULT) f->rssi = (int8_t)q[1u + 13u * n + i];
        if (code == EVT_INQ_EIR) found_name(f, q + 15, (uint16_t)(len - 15u));
    }
}

// ---- user actions ----

bool bt_src_scan(BtHost *h, uint8_t len) {
    if (h->state == BT_HOST_IDLE || h->connected || !len || len > 30u || h->src.user || h->src.page_want) return false;
    h->src.scan_want = len;
    bt_host_round_stop(h);
    return true;
}

bool bt_src_connect(BtHost *h, const uint8_t addr[6], bool repair) {
    BtSrc *s = &h->src;
    if (h->state == BT_HOST_IDLE || h->connected || s->user) return false;
    memcpy(s->target, addr, 6);
    s->parked = false;
    s->calls = s->missed = 0;
    s->repair = repair;
    s->page_want = true;
    s->scan_want = 0;
    if (s->scanning && bt_host_cmd(h, OP_INQUIRY_CANCEL, NULL, 0)) s->scanning = false;
    bt_host_round_stop(h);
    return true;
}

void bt_src_disconnect(BtHost *h) {
    h->src.parked = true;
    h->src.coming_at = 0;
#ifdef DSPI_BT_DUO
    // A connect that still waits for the other host's call is withdrawn too. (A search that waits is not: Disconnect
    // does not end a running one either.)
    h->src.page_want = false;
    if (!h->src.scan_want) h->waited &= (uint8_t)~BT_WAITED_USER;
#endif
    if (h->connected) bt_host_disconnect(h);
    else bt_host_round_stop(h);
}

bool bt_src_may_pair(const BtHost *h, const uint8_t addr[6]) {
    return (h->src.user || h->src.page_want) && !memcmp(addr, h->src.target, 6);
}

// Headphones switched on for pairing often call the last device they knew: us. The link that comes of it is the
// one the user asked for, whether our own call is out by then, waits its turn or has just failed.
void bt_src_accepted(BtHost *h, const uint8_t addr[6]) {
    BtSrc *s = &h->src;
    s->coming_at = h->now_us | 1u;   // whoever it is: no call of ours beside the link that comes
    if (!bt_src_may_pair(h, addr)) return;
    s->user = true;
    s->page_want = false;
#ifdef DSPI_BT_DUO
    h->waited &= (uint8_t)~BT_WAITED_USER;
#endif
}

void bt_src_no_link(BtHost *h) { h->src.coming_at = 0; }

bool bt_src_calling(const BtHost *h) {
    return !h->connected && BT_INI_PH(h->ini) == BT_INI_PAGE && (h->ini & BT_INI_SENT);
}

void bt_src_scan_failed(BtHost *h) { h->src.scanning = false; }

static bool may_start(const BtHost *h) { return h->src.claim || !h->ops.start_ok || h->ops.start_ok(h->ops.ctx); }

// Our Start, unless a Wi-Fi stream plays: then as a phone's would be, refused. A stream once running keeps its right.
void bt_src_start(BtHost *h) {
    if (may_start(h)) bt_host_ini(h, BT_INI(BT_INI_START, 0));
    else h->ini = 0;
}

// A set-up step unanswered, or a link left without a stream (they suspended or closed it, or refused our Start).
static void recover(BtHost *h, uint32_t now_us) {
    BtSrc *s = &h->src;
    uint8_t ph = BT_INI_PH(h->ini), step = (uint8_t)(ph << 4 | h->av.state);
    if (step != s->step) {
        s->step = step;
        s->step_at = now_us;
    }
    uint32_t t = now_us - s->step_at;
    if (h->av.state == BT_AV_STREAMING && !ph && t >= BT_SRC_IDLE_US) s->tries = 0;
    bool stuck = ((ph >= BT_INI_DISCOVER && ph <= BT_INI_OPEN) || ph >= BT_INI_START) && t >= BT_SRC_STEP_US;
    bool idle = !ph && h->av.state != BT_AV_STREAMING && h->encrypted && t >= BT_SRC_IDLE_US;
    if ((!stuck && !idle) || s->reopen || h->disc_sent) return;
    if (idle && !may_start(h)) return;
    s->step_at = now_us;
    if (s->tries >= BT_SRC_TRIES) {
        h->ini = 0;
        s->claim = false;
        return;
    }
    s->tries++;
    if (idle && h->av.state == BT_AV_OPEN && h->av.media) bt_src_start(h);
    else bt_src_reopen(h);
}

#ifdef DSPI_BT_DUO
bool bt_src_let_be(const BtHost *h) { return h->src.missed >= BT_SRC_BESIDE && BT_OTHER_PLAYS(h); }
#define BT_LET_BE(h) bt_src_let_be(h)
#else
#define BT_LET_BE(h) false
#endif

void bt_src_tick(BtHost *h, uint32_t now_us) {
    BtSrc *s = &h->src;
    if (h->state != BT_HOST_READY) return;
    if (!h->connected) {
        s->kicked = false;
        s->up_at = s->asked = 0;
        s->reopen = s->tries = s->step = 0;
        s->claim = false;
        if (h->ini || s->scanning) s->idle_at = 0;
        // What the user wants goes before a round of this host's own that is not in the air: a call that waits its
        // turn, or the pause before a retry. Kept, a waiting call would wait for the phone host's call, which
        // waits for the user's wish, which waits for this round: for good.
        if ((s->page_want || s->scan_want) && (BT_INI_PH(h->ini) == BT_INI_WAIT || (BT_INI_PH(h->ini) == BT_INI_PAGE && !(h->ini & BT_INI_SENT))))
            bt_host_round_stop(h);
        if (h->ini) return;
        if (s->coming_at) {   // a call was taken, its link is being made: nothing else starts
            if (now_us - s->coming_at < BT_SRC_COMING_US) return;
            s->coming_at = 0;
        }
        s->user = false;   // the user's page or link is over
        if ((s->page_want || s->scan_want) && !s->scanning && !BT_CALL_OK(h, true, BT_WAITED_USER)) return;   // the other host is calling
        if (s->page_want && !s->scanning) {
            s->page_want = false;
            s->user = true;
            bt_host_ini(h, BT_INI(BT_INI_PAGE, BT_INI_ARG));   // the last index: a failure ends the round
        } else if (s->scan_want && !s->scanning) {
            static const uint8_t mode = 2;   // with RSSI, or extended inquiry results
            uint8_t p[5] = { 0x33, 0x8B, 0x9E, s->scan_want, 0 };   // general inquiry access code, no result limit
            s->scan_want = 0;
            s->n_found = 0;
            s->scanning = bt_host_cmd(h, OP_INQUIRY_MODE, &mode, 1) && bt_host_cmd(h, OP_INQUIRY, p, 5);
        } else if (!s->scanning && !s->idle_at) {
            s->idle_at = now_us | 1u;
        } else if (!s->scanning && !s->hold && !BT_LET_BE(h) &&
                   now_us - s->idle_at >= (s->calls < BT_SRC_CALLS && !BT_OTHER_PLAYS(h) ? BT_SRC_CALL_US : s->calls < BT_SRC_CALLS2 ? BT_SRC_CALL2_US : BT_SRC_CALL3_US)) {
            s->idle_at = 0;
            if (s->calls < BT_SRC_CALLS2) s->calls++;
            if (!s->parked) bt_host_call(h);   // headphones switched on wait to be called
        }
        return;
    }
    s->idle_at = 0;
    s->calls = s->missed = 0;
    s->coming_at = 0;
    if (s->page_want) s->user = true;   // connected before the user's call left; if by another device, see below
    if (h->encrypted && !h->disc_sent) s->parked = false;
    if (!s->up_at) {
        s->up_at = now_us | 1u;
        s->step_at = now_us;
    }
    if (s->user && memcmp(h->peer, s->target, 6) != 0) s->user = false;   // others came first
    s->page_want = false;
    s->scan_want = 0;
#ifdef DSPI_BT_DUO
    h->waited &= (uint8_t)~BT_WAITED_USER;   // nothing of the user's waits once a link is there
#endif
    recover(h, now_us);
    if (s->reopen == 1u) {
        if (h->av.sig) bt_l2_disconnect(h, (uint8_t)(h->av.sig - 1u));   // takes the media channel along
        s->reopen = 2;
    } else if (s->reopen == 2u) {
        s->reopen = 0;
        if (!h->ini && !h->av.sig && !h->disc_sent) bt_host_ini(h, BT_INI(BT_INI_L2SIG, 0));   // else they opened it
    }
    if (!s->kicked && !s->reopen && !h->ini && !h->av.sig && !h->disc_sent && now_us - s->up_at >= BT_SRC_KICK_US) {
        s->kicked = true;
        bt_host_ini(h, BT_INI(BT_INI_AUTH, BT_INI_ARG));
    }
}

// The rate could not be changed in place: the audio channels are closed and opened again, the link stays.
void bt_src_reopen(BtHost *h) {
    h->ini = 0;
    h->src.reopen = 1;
}

// ---- media out ----

static void begin(BtHost *h, uint32_t now_us) {
    BtSrc *s = &h->src;
    const uint8_t *c = h->av.sbc;
    memcpy(s->cfg, c, 4);
    s->running = sbc_enc_init(c);
    s->spf = sbc_enc_samples(c);
    s->flen = sbc_enc_frame_len(c);
    s->rate = c[0] & 0x10u ? 48000u : 44100u;
    uint32_t room = h->ch[h->av.media - 1u].rmtu;
    if (room > h->acl_mtu - BT_L2_HDR) room = h->acl_mtu - BT_L2_HDR;
    if (room > BT_SRC_PKT_MAX) room = BT_SRC_PKT_MAX;
    uint32_t k = room > MEDIA_HDR && s->flen ? (room - MEDIA_HDR) / s->flen : 0u;
    s->fpp = (uint8_t)(k > BT_SRC_FRAMES_MAX ? BT_SRC_FRAMES_MAX : k);
    if (!s->fpp) s->running = false;
    s->refused = !s->running;
    s->in_pkt = 0;
    s->full = false;
    s->ts = s->ts_gap = s->seq = 0;
    s->last_us = s->fed_us = now_us;
    s->claim = true;
    s->due = 0;
    s->quiet = true;
    bt_tap_flush();
    s->tap_w = bt_tap.w;
    s->tap_skipped = bt_tap.skipped;
    s->packets = s->frames = s->skipped = s->waits = s->silent = 0;
    s->backlog_max_ms = 0;
    s->starts++;
#ifdef DSPI_BT_DUO
    bt_rsv_set(&s->rsv, s->rsv.mem, s->rsv.cap, s->rate * BT_SRC_RSV_MS / 1000u);
    s->rsv_max = s->rsv_drops = 0;
#endif
}

#ifdef DSPI_BT_DUO
// ---- the send reserve (bt_src.h) ----

// The finished packet waits in the reserve, from its SBC header on: its RTP time is fixed here, its sequence
// number when it goes out. Refused (the reserve is full), it is left out.
static void keep(BtSrc *s) {
    uint16_t smp = (uint16_t)(s->in_pkt * s->spf);
    s->pkt[RTP_HDR] = s->in_pkt;
    s->waits++;
    if (bt_rsv_put(&s->rsv, s->ts, smp, s->pkt + RTP_HDR, (uint16_t)(1u + s->in_pkt * s->flen))) {
        if (s->rsv.units > s->rsv_max) s->rsv_max = s->rsv.units;
    } else {
        s->skipped += smp;
        s->rsv_drops++;
    }
    s->ts += smp + s->ts_gap;
    s->ts_gap = 0;
    s->in_pkt = 0;
    s->full = false;
}
#endif

// The 12 bytes before the SBC header.
static void rtp_head(uint8_t *o, uint16_t seq, uint32_t ts) {
    o[0] = 0x80;   // RTP version 2
    o[1] = 0x60;   // dynamic payload type 96
    wbe16(o + 2, seq);
    wbe16(o + 4, (uint16_t)(ts >> 16));
    wbe16(o + 6, (uint16_t)ts);
    memcpy(o + 8, "DSPi", 4);   // SSRC
}

#ifdef DSPI_BT_DUO
static bool send_kept(BtHost *h) {   // the oldest waiting packet; the host's queue is free
    BtSrc *s = &h->src;
    uint32_t ts;
    uint16_t smp, n = (uint16_t)(RTP_HDR + bt_rsv_next(&s->rsv, &ts, &smp));
    uint8_t *o = bt_l2_alloc(h, h->ch[h->av.media - 1u].rcid, n);
    if (!o) return false;
    rtp_head(o, s->seq, ts);
    bt_rsv_get(&s->rsv, o + RTP_HDR);
    bt_l2_commit(h, n);
    s->seq++;
    s->packets++;
    return true;
}

void bt_src_reserve(BtHost *h, void *mem, uint32_t bytes) {
    BtSrc *s = &h->src;
    s->skipped += s->rsv.units;   // their time is in ts already: the gap shows in the next packet's time
    s->rsv_drops += s->rsv.count;
    bt_rsv_set(&s->rsv, mem, bytes, s->rate * BT_SRC_RSV_MS / 1000u);
}
#endif

static void skip(BtSrc *s, uint32_t n) {   // time that passes unsent: the RTP time shows it
    s->skipped += n;
    if (s->in_pkt) s->ts_gap += n;
    else s->ts += n;
}

static bool send(BtHost *h) {
    BtSrc *s = &h->src;
    uint16_t n = (uint16_t)(MEDIA_HDR + s->in_pkt * s->flen);
    if (h->aclq_len || h->disc_sent) {   // one media packet queued at a time: signalling always finds room
        s->waits++;
        return false;
    }
    uint8_t *p = s->pkt;
    rtp_head(p, s->seq, s->ts);
    p[RTP_HDR] = s->in_pkt;
    uint8_t *o = bt_l2_alloc(h, h->ch[h->av.media - 1u].rcid, n);
    if (!o) return false;
    memcpy(o, p, n);
    bt_l2_commit(h, n);
    s->seq++;
    s->ts += (uint32_t)s->in_pkt * s->spf + s->ts_gap;
    s->ts_gap = 0;
    s->packets++;
    s->in_pkt = 0;
    s->full = false;
    return true;
}

// Whether a frame is due, into pcm: audio as soon as the tap holds a whole frame, so the audio clock paces
// the stream; silence by our own clock once nothing has come for BT_SRC_QUIET_US.
static bool next_pcm(BtSrc *s, uint32_t now_us, int16_t *pcm) {
    if (bt_tap_fill() >= s->spf) {
        bt_tap_get(pcm, s->spf);
        s->last_us = now_us;
        s->due = 0;
        return true;
    }
    if (!s->quiet) {
        if (now_us - s->fed_us < BT_SRC_QUIET_US) return false;
        s->quiet = true;
    }
    s->due += (uint64_t)(uint32_t)(now_us - s->last_us) * s->rate;
    s->last_us = now_us;
    uint32_t owed = (uint32_t)(s->due / 1000000u);
    if (owed * 1000u / s->rate > BT_SRC_BACKLOG_MS) {
        uint32_t drop = owed / s->spf * s->spf;
        s->due -= (uint64_t)drop * 1000000u;
        skip(s, drop);
        owed -= drop;
    }
    if (owed < s->spf) return false;
    bt_tap_get(pcm, s->spf);   // what the audio left of a frame, then silence
    s->due -= (uint64_t)s->spf * 1000000u;
    s->silent++;
    return true;
}

bool bt_src_run(BtHost *h, uint32_t now_us, uint32_t hz) {
    BtSrc *s = &h->src;
    bool usable = hz == 44100u || hz == 48000u;
    if (usable) s->want48 = hz == 48000u;
    if (!h->connected || h->av.state != BT_AV_STREAMING || !h->av.media || BT_INI_PH(h->ini) == BT_INI_SUSPEND) {
        s->running = s->refused = false;
        bt_tap.on = false;
#ifdef DSPI_BT_DUO
        if (s->rsv.count) bt_rsv_set(&s->rsv, s->rsv.mem, s->rsv.cap, s->rsv.limit);   // the stream is over: nothing waits for it
#endif
        return false;
    }
    if (!s->running) {
        bt_tap.on = false;
        if (!s->refused) begin(h, now_us);
        return false;
    }
    bool fits = hz == s->rate;
    if (fits) s->asked = 0;
    if (usable && !fits && !h->ini && s->asked != hz) {   // one try, so a refusal never loops
        s->asked = hz;
        s->running = false;
        bt_tap.on = false;
        bt_host_ini(h, BT_INI(BT_INI_SUSPEND, 0));
        return true;
    }
    bt_tap.on = fits;
    if (bt_tap.w != s->tap_w) {
        s->tap_w = bt_tap.w;
        s->fed_us = now_us;
        s->quiet = false;
    }
    uint32_t lost = bt_tap.skipped - s->tap_skipped, ms = bt_tap_fill() * 1000u / s->rate;
    if (lost) {
        s->tap_skipped += lost;
        skip(s, lost);
    }
    if (ms > s->backlog_max_ms) s->backlog_max_ms = (uint16_t)ms;
#ifdef DSPI_BT_DUO
    if (s->rsv.mem) {   // one step a pass, and packets go out in the order they were finished
        bool room = !h->aclq_len && !h->disc_sent;
        if (s->rsv.count && room) return send_kept(h);
        if (s->full && !room) {   // with room, nothing waits here: what waited went out above
            keep(s);
            return false;
        }
    }
#endif
    if (s->full) return send(h);
    int16_t pcm[2u * BT_SRC_SPF_MAX];
    if (!next_pcm(s, now_us, pcm)) return false;
#ifdef DSPI_BT_DUO
    if (s->rsv.shut) {   // full until half of it has gone out: this frame would be left out anyway, so it is not encoded
        skip(s, s->spf);
        return false;
    }
#endif
    uint16_t n = sbc_enc_frame(pcm, s->pkt + MEDIA_HDR + s->in_pkt * s->flen);
    if (n != s->flen) {   // never expected: the formula and the encoder disagree
        s->running = false;
        s->refused = true;
        return false;
    }
    s->frames++;
    s->full = ++s->in_pkt >= s->fpp;
    return false;
}
