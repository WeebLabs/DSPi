/*
 * bt_duo_test.c: the splitter (radio/bt_duo.c) with two hosts on one simulated controller: a phone that plays
 * to the DSPi and headphones the DSPi plays to, both at once. The controller keeps the rules a real one has:
 * one command out, a fixed number of ACL packets, handles of its own choosing. The headphones are those of
 * bt_src_test.c; the phone connects, authenticates with its stored key, sets an SBC stream up and sends it.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "bt_duo.h"
#include "bt_hci.h"
#include "bt_tap.h"
#include "sbc_bench_frames.h"
#include "sbc_dec.h"
#include "sbc_enc.h"
#include "test_util.h"

#define SCRIPT_OPS 0x0C01, 0x0C56, 0x080F, 0x0C24, 0x0C13, 0x0C52, 0x0C47, 0x0C43, 0x0C18, 0x0C6D, 0x2001, 0x2024
#define ACL_SLOTS  8

static BtHost g_sink, g_src;   // the phone's host and the headphones'
static BtDuo g_duo;
static uint32_t g_now;
static const uint8_t k_phone[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 }, k_hp[6] = { 0xBC, 0x9A, 0x78, 0x56, 0x34, 0x12 };
static const uint8_t k_other[6] = { 1, 2, 3, 4, 5, 6 };

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v, p[1] = (uint8_t)(v >> 8); }
static uint16_t be16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }
static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }

// ---- bond stores, one a host ----
typedef struct {
    bool have, page;   // page: the host calls it in its reconnect round
    uint8_t addr[6], key[16];
    int news;
    int n;             // stored devices the round calls: addr, then addr with its first byte counted up. 0: one
} Bond;
static Bond g_bp, g_bs;   // the phone host's and the headphone host's

static bool bond_find(void *c, const uint8_t a[6], uint8_t k[16]) {
    Bond *b = c;
    if (!b->have || memcmp(a, b->addr, 6)) return false;
    memcpy(k, b->key, 16);
    return true;
}
static void bond_new(void *c, const uint8_t a[6], const uint8_t k[16], uint8_t t) {
    Bond *b = c;
    (void)t;
    memcpy(b->addr, a, 6);
    memcpy(b->key, k, 16);
    b->have = true;
    b->news++;
}
static bool bond_at(void *c, uint8_t i, uint8_t a[6]) {
    Bond *b = c;
    if (i >= (b->n ? b->n : 1) || !b->have || !b->page) return false;
    memcpy(a, b->addr, 6);
    a[0] = (uint8_t)(a[0] + i);
    return true;
}
static bool peer_ok(void *c, const uint8_t a[6]) { uint8_t k[16]; return bond_find(c, a, k); }
static bool g_store_blind;   // the store does not know the headphone host's own pairing as headphones
static bool is_hp(void *c, const uint8_t a[6]) { (void)c; return !g_store_blind && g_bs.have && !memcmp(a, g_bs.addr, 6); }
static void name(char o[32]) { memset(o, 0, 32); memcpy(o, "DSPi", 4); }
static void bonds(bool phone, bool hp) {
    memset(&g_bp, 0, sizeof g_bp);
    memset(&g_bs, 0, sizeof g_bs);
    g_bp.have = phone, g_bs.have = g_bs.page = hp;   // the headphones are called, the phone calls us
    memcpy(g_bp.addr, k_phone, 6);
    memcpy(g_bs.addr, k_hp, 6);
    memset(g_bp.key, 0xA5, 16);
    memset(g_bs.key, 0x5A, 16);
}

// What the phone host hands on: the phone's SBC frames.
static struct { uint32_t frames, pkts, lost, unsure, bad; } g_pm;
static void sink_media(void *c, const uint8_t *f, uint16_t flen, uint8_t cnt) {
    (void)c;
    if (!f) {
        g_pm.lost += flen & (uint16_t)~BT_LOST_UNSURE;
        g_pm.unsure += (flen & BT_LOST_UNSURE) != 0;
        return;
    }
    g_pm.bad += flen != SBC_BENCH_FRAME_LEN || memcmp(f, k_sbc_bench[0], SBC_BENCH_FRAME_LEN) != 0;
    g_pm.frames += cnt;
    g_pm.pkts++;
}

// ---- the two devices ----
typedef struct Peer {
    const uint8_t *addr;
    bool present, want, up, knocking, paged;   // want: it calls us; knocking: its Connection Request waits; paged: our page to it stays open
    bool quiet;                   // it does not answer a page: the page stays open
    uint32_t cod;                 // its class of device, 0 the usual one
    uint32_t up_at, fail_at;      // the controller is making its link; a Connection Complete with fail_st is on its way
    uint8_t fail_st;
    bool acc;                     // the link being made is one it called for and we accepted
    bool hold, forgot;            // hold: no credits come back; forgot: it refuses our key
    // The timing role. role: 0 it gives the role when the DSPi accepts its call asking for it, 1 it refuses then and
    // refuses Switch Role, 2 it gives it only to Switch Role, 3 as 2 but it never answers Switch Role.
    uint8_t role;
    bool acc_lead;                // the accept under way asked for the role
    bool dspi_central;            // who sets the timing on the link now
    uint16_t policy;              // the link's policy as last written, 0xFFFF: the default
    bool secure, auth_ours;       // encrypted; the authentication under way is ours
    uint16_t handle;
    int out;                      // our ACL packets the controller still holds for it
    uint8_t reasm[2048];
    uint16_t have;
    uint8_t id;                   // its next L2CAP signalling identifier
    uint16_t sig_l, med_l;        // the host's CIDs of the AVDTP channels
    uint16_t qcid, q_l;           // a channel of its own for a question (SDP): its CID and the host's
    uint8_t ans[2048];            // the answers on it, one after another
    uint16_t ans_n, ans_last;     // ans_last: where the newest starts
    // The phone: an A2DP source that sets its stream up itself. Its CIDs are 0x80 and 0x81.
    bool l2_started, sig_open, med_open, streaming, playing, rate48;
    bool reopen;                  // it closes its stream to set it up again (another rate)
    uint8_t cfg_ok, label;        // cfg_ok: bit 0, 1 signalling configured in and out, bit 2, 3 media
    uint16_t seq;
    uint32_t ts, next_at, sent_pkts, sent_frames;
    int odd;                      // packets the DSPi sent it that a sink never sends
    // The headphones, as in bt_src_test.c. Their CIDs are 0x71 and 0x72.
    bool drives, refuse_start;
    uint16_t mtu;
    int chans, asked, starts, confs, reconfs, suspends, closed;
    uint8_t cfg[4];
    SbcDec dec;
    uint32_t pkts, frames, bad, seq_err, ts_err, samples, ts_last, smp_last, cross;
    uint16_t rseq;
    double sq;
    int peak, step;
    int16_t prev;
    bool low, dec_on;
    uint16_t last_n;
} Peer;
static Peer g_ph, g_hd;

// ---- the controller ----
typedef struct {
    bool mute_end;                // the end of a withdrawn call is never reported
    bool cmd_out, mute_cmd;       // mute_cmd: a command is never answered
    uint16_t mute_op;             // nor is this one, while it is the command out
    uint8_t cmd[260];
    uint8_t cmd_owner;            // g_duo.owner when it left
    uint16_t next_handle;
    uint8_t scan;                 // Write_Scan_Enable as last written
    int scan_writes;              // writes it took
    int scan_tries, scan_refuse;  // all it saw; scan_refuse: how many of the next it turns down
    bool scan_cs;                 // it answers the next with a Command Status
    uint32_t link_us;             // a link it makes comes this much later (0: in the same pass as the command)
    uint32_t fail_us;             // and a Connection Complete that reports none (a withdrawn call, "exists")
    bool exists_late;             // a call to a device it has a link with is refused in a Connection Complete, not in the status
    // One call or search at a time, as a controller has it: a second while one is open is refused (0x0C) and counted.
    uint32_t page_us;             // a call to a device that is away ends this much later (0: in the same pass)
    uint32_t page_at, inq_at;     // when the open call times out; when the open search ends (0: none)
    bool page_open;               // a call is open: from its Command Status to its Connection Complete
    uint8_t page_addr[6];
    uint32_t page_end;            // when the last call or search ended
    int clashes;
    struct { uint8_t a[6]; uint8_t who, role; uint32_t at; } calls[64];   // the calls and searches it took (a search: a[0] 0xFF)
    int n_calls;
    uint32_t cod;
    uint16_t eir_uuid;
    int cmds, rejects, accepts, pages;
    int role_asks, policy_writes;
    uint8_t policy_st;            // the status a policy write gets (0: it is taken)
    uint8_t accept_role, page_role;
    uint16_t ops[256];
    uint8_t who[256];
    int n_ops;
    // An LE central: the controller holds its link, the test plays the central.
    bool le_up;
    uint16_t le_handle;
    int le_out, le_pkts;
    uint8_t le_last[64];
    uint16_t le_last_n;
} Ctl;
static Ctl ctl;

static Peer *peer_by_addr(const uint8_t *a) { return !memcmp(a, k_phone, 6) ? &g_ph : !memcmp(a, k_hp, 6) ? &g_hd : NULL; }
static Peer *peer_on(uint16_t handle) {
    return g_ph.up && g_ph.handle == handle ? &g_ph : g_hd.up && g_hd.handle == handle ? &g_hd : NULL;
}

static void evt(uint8_t code, const void *p, uint8_t n) {
    uint8_t *e = malloc(2u + n);   // exact size: ASan sees a read past the event
    e[0] = code, e[1] = n;
    if (n) memcpy(e + 2, p, n);
    // A Connection Complete ends the call to that device, an Inquiry Complete the search, whoever sends the event.
    if (code == 0x03 && n >= 9 && ctl.page_open && !memcmp(e + 5, ctl.page_addr, 6)) ctl.page_open = false, ctl.page_at = 0, ctl.page_end = g_now;
    if (code == 0x01 && ctl.inq_at) ctl.inq_at = 0, ctl.page_end = g_now;
    bt_duo_rx(&g_duo, BT_PKT_EVT, e, (uint16_t)(2u + n), g_now);
    free(e);
}
static void cc_n(uint16_t op, uint8_t credits, uint8_t st, const uint8_t *r, uint8_t rn) {
    uint8_t p[64] = { credits };
    wr16(p + 1, op);
    p[3] = st;
    if (rn) memcpy(p + 4, r, rn);
    evt(HCI_EVT_CMD_COMPLETE, p, (uint8_t)(4u + rn));
}
static void cc(uint16_t op, uint8_t st, const uint8_t *r, uint8_t rn) { cc_n(op, 1, st, r, rn); }
static void cs(uint16_t op, uint8_t st) {
    uint8_t p[4] = { st, 1 };
    wr16(p + 2, op);
    evt(HCI_EVT_CMD_STATUS, p, 4);
}
static void conn_complete(const uint8_t *addr, uint8_t st, uint16_t handle) {
    uint8_t c[11] = { st };
    wr16(c + 1, handle);
    memcpy(c + 3, addr, 6);
    c[9] = 1;
    evt(0x03, c, 11);
}
static void ev_handle(uint8_t code, uint8_t st, uint16_t handle, uint8_t last, uint8_t n) {
    uint8_t e[4] = { st };
    wr16(e + 1, handle);
    e[3] = last;
    evt(code, e, n);
}

// One L2CAP PDU from a device, in one ACL packet on its handle.
static void peer_pdu(Peer *p, uint16_t cid, const uint8_t *d, uint16_t n) {
    uint8_t *a = malloc(8u + n);
    wr16(a, (uint16_t)(p->handle | 0x2000u));
    wr16(a + 2, (uint16_t)(n + 4u));
    wr16(a + 4, n);
    wr16(a + 6, cid);
    if (n) memcpy(a + 8, d, n);
    bt_duo_rx(&g_duo, BT_PKT_ACL, a, (uint16_t)(8u + n), g_now);
    free(a);
}
static void peer_sig(Peer *p, uint8_t code, uint8_t id, const uint8_t *d, uint16_t n) {
    uint8_t s[64] = { code, id };
    wr16(s + 2, n);
    memcpy(s + 4, d, n);
    peer_pdu(p, 1, s, (uint16_t)(4u + n));
}

// The link's own state goes; what the test counted stays.
static void link_clear(Peer *p) {
    p->up = p->knocking = p->paged = p->secure = p->auth_ours = p->acc = false;
    p->dspi_central = false;
    p->policy = 0xFFFF;
    p->up_at = 0;
    p->out = 0;
    p->have = 0;
    p->sig_l = p->med_l = p->q_l = 0;
    p->l2_started = p->sig_open = p->med_open = p->streaming = false;
    p->cfg_ok = 0;
    p->chans = 0;
    p->dec_on = false;
}
static void link_up(Peer *p) {
    link_clear(p);
    p->up = true;
    p->handle = ctl.next_handle++;
    conn_complete(p->addr, 0, p->handle);
}
// A real controller takes tens to hundreds of ms from a command to the link, and a tick, a user's action or the
// other host's traffic falls between: link_us and fail_us say how long. 0: in the same pass.
static void role_change(const uint8_t *addr, uint8_t st, uint8_t role) {
    uint8_t e[8] = { st };
    memcpy(e + 1, addr, 6);
    e[7] = role;
    evt(0x12, e, 8);
}
static void link_made(Peer *p) {
    bool acc = p->acc, lead = !acc || (p->acc_lead && p->role == 0);
    if (acc && lead) role_change(p->addr, 0, 0x00);   // the role changed while the link was made: reported before the link
    link_up(p);
    p->dspi_central = lead;
    if (acc && p == &g_ph) evt(0x17, p->addr, 6);   // a phone authenticates the link it made
}
static void link_soon(Peer *p, bool acc) {
    p->acc = acc;
    if (ctl.link_us) p->up_at = (g_now + ctl.link_us) | 1u;
    else link_made(p);
}
static void fail_soon(Peer *p, const uint8_t *addr, uint8_t st) {
    if (p && ctl.fail_us) p->fail_at = (g_now + ctl.fail_us) | 1u, p->fail_st = st;
    else conn_complete(addr, st, 0);
}
// The device goes out of range or is switched off.
static void peer_drops(Peer *p, uint8_t reason) {
    uint16_t handle = p->handle;
    if (!p->up) return;
    link_clear(p);
    ev_handle(0x05, 0, handle, reason, 4);
}

// A channel of the device's own for a question (SDP). True when the PDU was that channel's business.
static bool ask_l2cap(Peer *p, const uint8_t *d, uint16_t n, uint16_t cid) {
    uint8_t r[8] = { 0 };
    if (cid == p->qcid) {
        CHECK(p->ans_n + n <= sizeof p->ans, "answer of %u", n);
        if (p->ans_n + n > sizeof p->ans) return true;
        p->ans_last = p->ans_n;
        memcpy(p->ans + p->ans_n, d, n);
        p->ans_n = (uint16_t)(p->ans_n + n);
        return true;
    }
    if (cid != 1 || n < 8) return false;
    if (d[0] == 3 && n >= 12 && rd16(d + 6) == p->qcid) {
        if (rd16(d + 8)) return true;
        p->q_l = rd16(d + 4);
        wr16(r, p->q_l);
        r[4] = 1, r[5] = 2;
        wr16(r + 6, 672);
        peer_sig(p, 0x04, p->id++, r, 8);
        return true;
    }
    if (d[0] == 4 && rd16(d + 4) == p->qcid) {
        wr16(r, p->q_l);
        peer_sig(p, 0x05, d[1], r, 6);
        return true;
    }
    return d[0] == 5 && rd16(d + 4) == p->qcid;
}

// ---- the headphones (bt_src_test.c's, on a Peer) ----
static void hd_av(const uint8_t *d, uint16_t n) { peer_pdu(&g_hd, g_hd.sig_l, d, n); }
static void hd_conf(uint16_t host_cid) {
    uint8_t d[8] = { 0 };
    wr16(d, host_cid);
    d[4] = 1, d[5] = 2;
    wr16(d + 6, g_hd.mtu);
    peer_sig(&g_hd, 0x04, g_hd.id++, d, 8);
}
static void hd_open(void) {   // the headphones open an AVDTP channel
    uint8_t d[4];
    wr16(d, 0x19);
    wr16(d + 2, (uint16_t)(0x71 + g_hd.chans));
    peer_sig(&g_hd, 0x02, g_hd.id++, d, 4);
}

static void hd_media(const uint8_t *p, uint16_t n) {
    Peer *h = &g_hd;
    CHECK(n > 13 && p[0] == 0x80 && p[1] == 0x60 && n <= h->mtu, "RTP packet of %u", n);
    uint16_t seq = (uint16_t)(p[2] << 8 | p[3]);
    uint32_t ts = be32(p + 4);
    if (h->pkts) {
        h->seq_err += seq != (uint16_t)(h->rseq + 1u);
        h->ts_err += ts != h->ts_last + h->smp_last;
    }
    if (!h->dec_on) sbc_dec_reset(&h->dec), h->dec_on = true;   // once a stream: a reset in mid-tone is a jump
    h->rseq = seq;
    h->ts_last = ts;
    h->last_n = n;
    h->pkts++;
    uint16_t o = 13;
    h->smp_last = 0;
    for (unsigned i = 0; i < (p[12] & 15u); i++) {
        int l = sbc_dec_begin(&h->dec, p + o, (uint16_t)(n - o));
        if (l <= 0) {
            h->bad++;
            return;
        }
        int16_t lr[16];
        while (sbc_dec_block16(&h->dec, lr))
            for (unsigned k = 0; k < h->dec.h.subbands; k++) {
                int16_t v = lr[2 * k];
                if (abs(v) > h->peak) h->peak = abs(v);
                if (v < -30) h->low = true;   // a crossing by hysteresis: codec noise around zero is none
                h->cross += h->low && v > 30;
                if (v > 30) h->low = false;
                if (abs(v - h->prev) > h->step) h->step = abs(v - h->prev);
                h->prev = v;
                h->sq += (double)v * v;
                h->samples++;
                h->smp_last++;
            }
        o = (uint16_t)(o + l);
        h->frames++;
    }
    CHECK(o == n, "frames fill the packet (%u of %u)", o, n);
}
static void meter(void) {
    g_hd.sq = 0, g_hd.samples = g_hd.cross = g_hd.pkts = g_hd.frames = 0, g_hd.peak = g_hd.step = 0;
    g_hd.seq_err = g_hd.ts_err = g_hd.bad = 0;
}

static void hd_avdtp(const uint8_t *p, uint16_t n) {
    Peer *h = &g_hd;
    uint8_t lab = p[0] & 0xF0u, msg = p[0] & 3u, sig = p[1];
    if (msg == 0) {   // a command from the DSPi
        switch (sig) {
        case 1: {   // a source decoy, an AAC sink, an SBC sink in use, the SBC sink
            const uint8_t r[] = { (uint8_t)(lab | 2), 1, 1 << 2, 0x00, 2 << 2, 0x08, 3 << 2 | 2, 0x08, 5 << 2, 0x08 };
            hd_av(r, sizeof r);
            break;
        }
        case 2: case 12: {
            const uint8_t aac[] = { (uint8_t)(lab | 2), sig, 1, 0, 7, 8, 0, 2, 0x80, 1, 0x8C, 0x83, 0xE8, 0 };
            const uint8_t sbc[] = { (uint8_t)(lab | 2), sig, 1, 0, 7, 6, 0, 0, 0x3F, 0xFF, 2, 53, 4, 2, 2, 0 };
            CHECK((p[2] >> 2) == 2 || (p[2] >> 2) == 5, "asks a usable sink, not SEID %d", p[2] >> 2);
            if ((p[2] >> 2) == 2) hd_av(aac, sizeof aac);
            else hd_av(sbc, sizeof sbc);
            break;
        }
        case 3: {
            CHECK((p[2] >> 2) == 5 && n >= 14 && p[6] == 7 && p[8] == 0 && p[9] == 0, "configures the SBC sink");
            memcpy(h->cfg, p + 10, 4);
            h->confs++;
            const uint8_t r[] = { (uint8_t)(lab | 2), 3 };
            hd_av(r, 2);
            break;
        }
        case 5: {
            CHECK(n == 11 && (p[2] >> 2) == 5 && p[3] == 7 && p[4] == 6 && !p[5] && !p[6], "reconfigures the codec alone");
            CHECK(p[8] == h->cfg[1] && p[9] == h->cfg[2] && p[10] == h->cfg[3] && (p[7] ^ h->cfg[0]) == 0x30, "only the rate moves");
            memcpy(h->cfg, p + 7, 4);
            h->reconfs++;
            const uint8_t r[] = { (uint8_t)(lab | 2), 5 };
            hd_av(r, 2);
            break;
        }
        case 9: {
            h->suspends++;
            const uint8_t r[] = { (uint8_t)(lab | 2), 9 };
            hd_av(r, 2);
            break;
        }
        case 7: {
            CHECK((p[2] >> 2) == (h->drives ? 1 : 5) || h->drives, "starts the endpoint it configured");
            h->asked++;
            if (h->refuse_start) {
                const uint8_t r[] = { (uint8_t)(lab | 3), 7, p[2], 0x31 };
                hd_av(r, 4);
                break;
            }
            h->starts++;
            h->dec_on = false;
            const uint8_t r[] = { (uint8_t)(lab | 2), 7 };
            hd_av(r, 2);
            break;
        }
        default: {
            const uint8_t r[] = { (uint8_t)(lab | 2), sig };
            hd_av(r, 2);
        }
        }
        return;
    }
    if (!h->drives) return;
    CHECK(msg == 2, "signal %d accepted", sig);
    static const uint8_t caps[] = { 0x20, 2, 1 << 2 }, conf[] = { 0x30, 3, 1 << 2, 5 << 2, 1, 0, 7, 6, 0, 0, 0x21, 0x15, 2, 53, 8, 0 },
                         open[] = { 0x40, 6, 1 << 2 };
    if (sig == 1) hd_av(caps, 3);
    if (sig == 2) hd_av(conf, sizeof conf);
    if (sig == 3) hd_av(open, 3);
    if (sig == 3) memcpy(h->cfg, conf + 10, 4);
    if (sig == 6) hd_open();
}

static void hd_l2cap(const uint8_t *d, uint16_t n, uint16_t cid) {
    Peer *h = &g_hd;
    if (ask_l2cap(h, d, n, cid)) return;
    if (cid == 0x71) hd_avdtp(d, n);
    else if (cid == 0x72) hd_media(d, n);
    if (cid != 1) return;
    uint8_t code = d[0], id = d[1], r[8] = { 0 };
    d += 4;
    if (code == 2) {
        CHECK(rd16(d) == 0x19, "opens AVDTP only");
        uint16_t mine = (uint16_t)(0x71 + h->chans++), theirs = rd16(d + 2);
        if (mine == 0x71) h->sig_l = theirs;
        else h->med_l = theirs;
        wr16(r, mine);
        wr16(r + 2, theirs);
        peer_sig(h, 3, id, r, 8);
        hd_conf(theirs);
    } else if (code == 6) {   // a channel of ours is closed
        h->closed++;
        memcpy(r, d, 4);
        peer_sig(h, 7, id, r, 4);
        if (rd16(d) == 0x71 || rd16(d) == 0x72) h->chans--;
    } else if (code == 3 && rd16(d + 4) == 0) {   // the DSPi took ours
        if (h->chans++ == 0) h->sig_l = rd16(d);
        else h->med_l = rd16(d);
        hd_conf(rd16(d));
    } else if (code == 4) {
        wr16(r, rd16(d) == 0x71 ? h->sig_l : h->med_l);
        peer_sig(h, 5, id, r, 6);
        static const uint8_t disc[] = { 0x10, 1 };
        if (rd16(d) == 0x71 && h->drives) hd_av(disc, 2);
    }
}

// ---- the phone ----
static void ph_av(uint8_t sig, const uint8_t *d, uint16_t n) {
    uint8_t p[32] = { (uint8_t)(g_ph.label << 4), sig };
    if (n) memcpy(p + 2, d, n);
    g_ph.label = (uint8_t)((g_ph.label + 1u) & 15u);
    peer_pdu(&g_ph, g_ph.sig_l, p, (uint16_t)(2u + n));
}
static void ph_open(uint16_t mine) {
    uint8_t d[4];
    wr16(d, 0x19);
    wr16(d + 2, mine);
    peer_sig(&g_ph, 0x02, g_ph.id++, d, 4);
}
static void ph_set_config(void) {
    const uint8_t cfg[12] = { 1 << 2, 2 << 2, 1, 0, 7, 6, 0, 0, g_ph.rate48 ? 0x11 : 0x21, 0x15, 2, 53 };
    ph_av(3, cfg, 12);
}
// The phone sets its stream up again at another rate. The DSPi's sink takes no Reconfigure, so it is Close,
// the media channel released, and the configuration as at first.
static void ph_rate(bool rate48) {
    static const uint8_t seid[1] = { 1 << 2 };
    g_ph.rate48 = rate48;
    g_ph.streaming = false;
    g_ph.reopen = true;
    ph_av(8, seid, 1);
}
static void ph_avdtp(const uint8_t *p, uint16_t n) {
    static const uint8_t seid[1] = { 1 << 2 };
    uint8_t msg = p[0] & 3u, sig = p[1];
    (void)n;
    if (msg == 0) {   // a sink has nothing to ask of this phone
        g_ph.odd++;
        return;
    }
    CHECK(msg == 2, "the DSPi accepts the phone's signal %u (answer %u)", sig, msg);
    if (msg != 2) return;
    switch (sig) {
    case 1: ph_av(2, seid, 1); break;
    case 2: ph_set_config(); break;
    case 3: ph_av(6, seid, 1); break;
    case 8: {   // closed: the media channel goes, then the configuration again
        uint8_t r[4];
        wr16(r, g_ph.med_l);
        wr16(r + 2, 0x81);
        peer_sig(&g_ph, 0x06, g_ph.id++, r, 4);
        break;
    }
    case 6: ph_open(0x81); break;
    case 7:
        g_ph.streaming = true;
        g_ph.next_at = g_now;
        break;
    default: break;
    }
}
static void ph_l2cap(const uint8_t *d, uint16_t n, uint16_t cid) {
    Peer *p = &g_ph;
    if (ask_l2cap(p, d, n, cid)) return;
    if (cid == 0x80) ph_avdtp(d, n);
    else if (cid != 1) p->odd++;
    if (cid != 1) return;
    uint8_t code = d[0], id = d[1], r[8] = { 0 };
    d += 4;
    if (code == 3) {   // the phone's channel is answered
        uint16_t theirs = rd16(d), mine = rd16(d + 2), result = rd16(d + 4);
        if (result == 1) return;   // pending: the answer follows
        CHECK(result == 0, "the DSPi takes the phone's channel %04X (result %u)", mine, result);
        if (result) return;
        if (mine == 0x80) p->sig_l = theirs;
        else p->med_l = theirs;
        wr16(r, theirs);
        r[4] = 1, r[5] = 2;
        wr16(r + 6, mine == 0x80 ? 672 : 895);
        peer_sig(p, 0x04, p->id++, r, 8);
    } else if (code == 4) {   // the DSPi's configuration of it
        uint16_t mine = rd16(d);
        wr16(r, mine == 0x80 ? p->sig_l : p->med_l);
        peer_sig(p, 0x05, id, r, 6);
        p->cfg_ok |= mine == 0x80 ? 1 : 4;
    } else if (code == 5) {
        CHECK(rd16(d + 4) == 0, "the DSPi takes the phone's configuration");
        p->cfg_ok |= rd16(d) == 0x80 ? 2 : 8;
    } else if (code == 6) {
        memcpy(r, d, 4);
        peer_sig(p, 7, id, r, 4);
    } else if (code == 7 && rd16(d + 2) == 0x81 && p->reopen) {   // its media channel is released
        p->reopen = p->med_open = false;
        p->cfg_ok &= 3;
        p->med_l = 0;
        ph_set_config();
    }
    if ((p->cfg_ok & 3) == 3 && !p->sig_open) {
        p->sig_open = true;
        ph_av(1, NULL, 0);   // Discover
    }
    if ((p->cfg_ok & 12) == 12 && !p->med_open) {
        static const uint8_t seid[1] = { 1 << 2 };
        p->med_open = true;
        ph_av(7, seid, 1);   // Start
    }
}
// One media packet as bt_host_test.c builds it: frames of the bench stream, 128 samples each.
static void ph_media(unsigned frames) {
    Peer *p = &g_ph;
    uint8_t m[13 + 15 * SBC_BENCH_FRAME_LEN];
    m[0] = 0x80, m[1] = 96;
    m[2] = (uint8_t)(p->seq >> 8), m[3] = (uint8_t)p->seq;
    m[4] = (uint8_t)(p->ts >> 24), m[5] = (uint8_t)(p->ts >> 16), m[6] = (uint8_t)(p->ts >> 8), m[7] = (uint8_t)p->ts;
    memset(m + 8, 0x5A, 4);
    m[12] = (uint8_t)frames;
    for (unsigned i = 0; i < frames; i++) memcpy(m + 13 + SBC_BENCH_FRAME_LEN * i, k_sbc_bench[i % SBC_BENCH_FRAMES], SBC_BENCH_FRAME_LEN);
    peer_pdu(p, p->med_l, m, (uint16_t)(13u + SBC_BENCH_FRAME_LEN * frames));
    p->seq++;
    p->ts += 128u * frames;
    p->sent_pkts++;
    p->sent_frames += frames;
}

// A device calls the DSPi.
static void knock(Peer *p) {
    uint8_t e[10];
    memcpy(e, p->addr, 6);
    uint32_t cod = p->cod ? p->cod : p == &g_hd ? 0x240418u : 0x5A020Cu;   // headphones, a phone
    e[6] = (uint8_t)cod, e[7] = (uint8_t)(cod >> 8), e[8] = (uint8_t)(cod >> 16);
    e[9] = 0x01;
    if (!(ctl.scan & 0x02)) return;   // nobody listens for calls: it is not heard
    p->knocking = true;
    evt(0x04, e, 10);
}

// What the devices do of their own accord, once a pass.
static void peers_step(void) {
    for (Peer *p = &g_ph; p; p = p == &g_ph ? &g_hd : NULL)
        if (p->present && p->want && !p->up && !p->knocking) knock(p);
    Peer *p = &g_ph;
    if (p->up && p->secure && !p->l2_started) {
        p->l2_started = true;
        ph_open(0x80);
    }
    if (p->streaming && p->playing && (int32_t)(g_now - p->next_at) >= 0) {
        ph_media(8);
        p->next_at += 8u * 128u * 1000000u / (p->rate48 ? 48000u : 44100u);   // as fast as the frames play
    }
}

// ---- the controller's answers ----
static void ctl_answer(const uint8_t *c) {
    uint16_t op = rd16(c);
    const uint8_t *p = c + 3;
    uint8_t e[24] = { 0 };
    Peer *pe;
    switch (op) {
    case 0x0405:   // Create_Connection
        if (ctl.page_open || ctl.inq_at) {   // one at a time
            ctl.clashes++;
            cs(op, 0x0C);
            break;
        }
        ctl.pages++;
        ctl.page_role = p[12];
        if (ctl.n_calls < 64) memcpy(ctl.calls[ctl.n_calls].a, p, 6), ctl.calls[ctl.n_calls].who = ctl.cmd_owner, ctl.calls[ctl.n_calls].role = p[12], ctl.calls[ctl.n_calls++].at = g_now;
        pe = peer_by_addr(p);
        if (pe && (pe->up || pe->up_at)) {   // a link to it exists or is being made: refused, at once or late
            if (ctl.exists_late) ctl.page_open = true, memcpy(ctl.page_addr, p, 6);
            else ctl.page_end = g_now;
            cs(op, ctl.exists_late ? 0 : 0x0B);
            if (ctl.exists_late) fail_soon(pe, p, 0x0B);
            break;
        }
        ctl.page_open = true;
        memcpy(ctl.page_addr, p, 6);
        cs(op, 0);
        if (pe && pe->quiet) pe->paged = true;
        else if (pe && pe->present) link_soon(pe, false);
        else if (ctl.page_us) ctl.page_at = (g_now + ctl.page_us) | 1u;
        else conn_complete(p, 0x04, 0);
        break;
    case 0x0401:   // Inquiry: open until its length has passed, or until the test ends it
        if (ctl.page_open || ctl.inq_at) {
            ctl.clashes++;
            cs(op, 0x0C);
            break;
        }
        if (ctl.n_calls < 64) memset(ctl.calls[ctl.n_calls].a, 0xFF, 6), ctl.calls[ctl.n_calls].who = ctl.cmd_owner, ctl.calls[ctl.n_calls++].at = g_now;
        ctl.inq_at = (g_now + p[3] * 1280000u) | 1u;
        cs(op, 0);
        break;
    case 0x0402:   // Inquiry_Cancel: the search ends at once, and no Inquiry Complete follows
        if (ctl.inq_at) ctl.inq_at = 0, ctl.page_end = g_now;
        cc(op, 0, NULL, 0);
        break;
    case 0x0408:   // Create_Connection_Cancel
        pe = peer_by_addr(p);
        if (pe && pe->paged) {
            pe->paged = false;
            cc(op, 0, p, 6);
            fail_soon(pe, p, 0x02);
        } else if (ctl.page_open && ctl.page_at && !memcmp(ctl.page_addr, p, 6)) {   // a call nobody has answered yet
            uint8_t a[6];
            memcpy(a, p, 6);
            cc(op, 0, a, 6);
            ctl.page_at = 0;
            if (ctl.mute_end) ctl.page_open = false;
            else conn_complete(a, 0x02, 0);
        } else {
            cc(op, pe && pe->up ? 0x0B : 0x02, p, 6);
        }
        break;
    case 0x0409:   // Accept_Connection_Request
        ctl.accepts++;
        ctl.accept_role = p[6];
        cs(op, 0);
        pe = peer_by_addr(p);
        if (pe) pe->acc_lead = p[6] == 0x00;
        if (pe && pe->knocking) link_soon(pe, true);
        break;
    case 0x080B:   // Switch_Role
        ctl.role_asks++;
        pe = peer_by_addr(p);
        cs(op, !pe || !pe->up ? 0x02 : pe->role == 4 ? 0x0C : 0);   // kind 4: the controller itself turns the command down
        if (!pe || !pe->up || pe->role >= 3) break;
        if (pe->role == 1) {
            role_change(p, 0x21, pe->dspi_central ? 0x00 : 0x01);   // role change not allowed
        } else {
            pe->dspi_central = p[6] == 0x00;
            role_change(p, 0, p[6]);
        }
        break;
    case 0x080D:   // Write_Link_Policy_Settings
        ctl.policy_writes++;
        pe = peer_on(rd16(p));
        if (pe && !ctl.policy_st) pe->policy = rd16(p + 2);
        cc(op, pe ? ctl.policy_st : 0x02, p, 2);
        break;
    case 0x040A:   // Reject_Connection_Request
        ctl.rejects++;
        cs(op, 0);
        pe = peer_by_addr(p);
        if (pe) pe->knocking = false;
        conn_complete(p, p[6], 0);
        break;
    case 0x0406:   // Disconnect
        pe = peer_on(rd16(p));
        cs(op, pe ? 0 : 0x02);
        if (pe) peer_drops(pe, 0x16);
        break;
    case 0x0411:   // Authentication_Requested
        pe = peer_on(rd16(p));
        cs(op, pe ? 0 : 0x02);
        if (!pe) break;
        pe->auth_ours = true;
        evt(0x17, pe->addr, 6);
        break;
    case 0x040B:   // Link_Key_Request_Reply
        cc(op, 0, p, 6);
        pe = peer_by_addr(p);
        if (!pe || !pe->up) break;
        if (pe->auth_ours) {
            pe->auth_ours = false;
            ev_handle(0x06, pe->forgot ? 0x06 : 0, pe->handle, 0, 3);
        } else {
            ev_handle(0x08, 0, pe->handle, 1, 4);   // the device switches encryption on
        }
        break;
    case 0x040C: cc(op, 0, p, 6); evt(0x31, p, 6); break;
    case 0x0434:
        cc(op, 0, p, 6);
        pe = peer_by_addr(p);
        if (pe && pe->up) ev_handle(0x06, 0x18, pe->handle, 0, 3);
        break;
    case 0x042B: cc(op, 0, p, 6); memcpy(e, p, 6); evt(0x33, e, 10); break;
    case 0x042C:
        cc(op, 0, p, 6);
        memcpy(e + 1, p, 6);
        evt(0x36, e, 7);
        memcpy(e, p, 6);
        memset(e + 6, 0x5A, 16);
        e[22] = 4;
        evt(0x18, e, 23);
        pe = peer_by_addr(p);
        if (!pe || !pe->up) break;
        if (pe->auth_ours) ev_handle(0x06, 0, pe->handle, 0, 3);
        else ev_handle(0x08, 0, pe->handle, 1, 4);
        pe->auth_ours = false;
        break;
    case 0x0413:
        pe = peer_on(rd16(p));
        cs(op, pe ? 0 : 0x02);
        if (pe) ev_handle(0x08, 0, pe->handle, 1, 4);
        break;
    case 0x1408:
        pe = peer_on(rd16(p));
        wr16(e, rd16(p));
        e[2] = 16;
        cc(op, pe ? 0 : 0x02, e, 3);
        if (pe) pe->secure = true;
        break;
    case 0x0C1A:
        ctl.scan_tries++;
        CHECK(ctl.cmd_owner == BT_DUO_SELF, "Write_Scan_Enable from host %u: the splitter alone writes it", ctl.cmd_owner);
        if (ctl.scan_refuse) {
            ctl.scan_refuse--;
            if (ctl.scan_cs) cs(op, 0x0C);
            else cc(op, 0x0C, NULL, 0);
            ctl.scan_cs = false;
            break;
        }
        ctl.scan = p[0];
        ctl.scan_writes++;
        if (ctl.scan_cs) cs(op, 0);
        else cc(op, 0, NULL, 0);
        ctl.scan_cs = false;
        break;
    case 0x0C24:
        ctl.cod = (uint32_t)(p[0] | p[1] << 8 | p[2] << 16);
        cc(op, 0, NULL, 0);
        break;
    case 0x0C52:
        for (unsigned o = 1; o + 1u < 241u && p[o]; o += 1u + p[o])
            if (p[o + 1] == 0x03) ctl.eir_uuid = rd16(p + o + 2);
        cc(op, 0, NULL, 0);
        break;
    default: cc(op, 0, NULL, 0); break;
    }
}

// The end of a pass: packets the devices took free their slots, and the command out is answered.
static void ctl_step(void) {
    for (Peer *p = &g_ph; p; p = p == &g_ph ? &g_hd : NULL) {
        if (p->fail_at && (int32_t)(g_now - p->fail_at) >= 0) {
            p->fail_at = 0;
            conn_complete(p->addr, p->fail_st, 0);
        }
        if (p->up_at && (int32_t)(g_now - p->up_at) >= 0) link_made(p);
    }
    if (ctl.page_at && (int32_t)(g_now - ctl.page_at) >= 0) {   // nobody answered the call
        uint8_t a[6];
        memcpy(a, ctl.page_addr, 6);
        conn_complete(a, 0x04, 0);
    }
    if (ctl.inq_at && ctl.page_us && (int32_t)(g_now - ctl.inq_at) >= 0) {   // tests that let time pass: the search ends by itself
        uint8_t st = 0;
        evt(0x01, &st, 1);
    }
    for (Peer *p = &g_ph; p; p = p == &g_ph ? &g_hd : NULL) {
        if (!p->up || p->hold || !p->out) continue;
        uint8_t e[5] = { 1 };
        wr16(e + 1, p->handle);
        wr16(e + 3, (uint16_t)p->out);
        p->out = 0;
        evt(0x13, e, 5);
    }
    if (ctl.le_up && ctl.le_out) {
        uint8_t e[5] = { 1 };
        wr16(e + 1, ctl.le_handle);
        wr16(e + 3, (uint16_t)ctl.le_out);
        ctl.le_out = 0;
        evt(0x13, e, 5);
    }
    if (ctl.cmd_out && !ctl.mute_cmd && !(ctl.mute_op && rd16(ctl.cmd) == ctl.mute_op)) {
        uint8_t c[260];
        memcpy(c, ctl.cmd, sizeof c);
        ctl.cmd_out = false;
        ctl_answer(c);
    }
}

// One packet from the hosts.
static void to_ctl(const uint8_t *out, uint16_t n, uint8_t type) {
    if (type == BT_PKT_CMD) {
        CHECK(!ctl.cmd_out, "one command at a time: 0x%04X while 0x%04X is out", rd16(out), rd16(ctl.cmd));
        CHECK(n >= 3 && n == 3u + out[2] && n <= sizeof ctl.cmd, "command of %u", n);
        memset(ctl.cmd, 0, sizeof ctl.cmd);
        memcpy(ctl.cmd, out, n <= sizeof ctl.cmd ? n : sizeof ctl.cmd);
        ctl.cmd_out = true;
        ctl.cmd_owner = g_duo.owner;
        ctl.cmds++;
        if (ctl.n_ops < 256) ctl.ops[ctl.n_ops] = rd16(out), ctl.who[ctl.n_ops++] = g_duo.owner;
        return;
    }
    CHECK(type == BT_PKT_ACL && n >= 4, "packet type %u of %u", type, n);
    uint16_t len = rd16(out + 2);
    Peer *p = peer_on(rd16(out) & 0x0FFFu);
    CHECK(len + 4u == n && n + 4u <= 1060u, "ACL packet of %u", n);
    if (ctl.le_up && (rd16(out) & 0x0FFFu) == ctl.le_handle) {
        ctl.le_out++;
        ctl.le_pkts++;
        ctl.le_last_n = n < sizeof ctl.le_last ? n : (uint16_t)sizeof ctl.le_last;
        memcpy(ctl.le_last, out, ctl.le_last_n);
        return;
    }
    CHECK(p != NULL, "ACL packet for handle %u, which no device has", rd16(out) & 0x0FFFu);
    if (!p) return;
    p->out++;
    CHECK(p->out <= (p == &g_hd ? 3 : 2), "%d packets out for the %s", p->out, p == &g_hd ? "headphones" : "phone");
    CHECK(g_ph.out + g_hd.out <= ACL_SLOTS, "%d packets out", g_ph.out + g_hd.out);
    if ((rd16(out) & 0x3000u) == 0x2000u) p->have = 0;
    if (p->have + len > sizeof p->reasm) return;
    memcpy(p->reasm + p->have, out + 4, len);
    p->have = (uint16_t)(p->have + len);
    if (p->have >= 4 && rd16(p->reasm) + 4u == p->have) {
        uint8_t copy[2048];
        uint16_t m = rd16(p->reasm), cid = rd16(p->reasm + 2);
        memcpy(copy, p->reasm + 4, m);
        if (p == &g_hd) hd_l2cap(copy, m, cid);
        else ph_l2cap(copy, m, cid);
    }
}

// As bt_ctl.c drives a link: a packet is fetched only while one is due.
static void pump(void) {
    uint8_t out[1100], type = 0;
    uint16_t n;
    while (bt_duo_tx_due(&g_duo)) {
        n = bt_duo_tx(&g_duo, out, sizeof out, &type);
        CHECK(n, "a packet is due and none comes");
        if (!n) return;
        to_ctl(out, n, type);
    }
    n = bt_duo_tx(&g_duo, out, sizeof out, &type);
    CHECK(!n, "a packet of %u waits that was not due (type %u)", n, type);
    if (n) to_ctl(out, n, type);
}

// ---- the audio pipeline: blocks of 24-bit rows at the pipeline's rate, a 440 Hz tone on the first pair ----
static uint32_t g_hz = 44100;
static bool g_audio;
static double g_tone_ph, g_db = -40, g_owed;
static int32_t g_row[2][192];

static void pipeline_block(uint32_t n) {
    bt_tap_begin(n);
    double step = 2 * M_PI * 440 / g_hz;
    if (bt_tap.put && bt_tap.pair == 0) {
        for (uint32_t i = 0; i < n; i++) g_row[0][i] = (int32_t)(8388607 * pow(10, g_db / 20) * sin(g_tone_ph + step * i));
        for (uint32_t i = 0; i < n; i++) g_row[1][i] = -g_row[0][i];
        bt_tap_put(0, g_row[0], n);
        bt_tap_put(1, g_row[1], n);
    }
    g_tone_ph = fmod(g_tone_ph + step * n, 2 * M_PI);
}

static uint32_t g_tick = 100000;   // the hosts' tick; the firmware's is 0.5 s or less
static void run_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms * 5u; i++) {   // a main-loop pass every 200 us
        g_now += 200;
        if (g_audio) g_owed += g_hz * 200e-6;
        while (g_audio && g_owed >= 48) {
            pipeline_block(48);
            g_owed -= 48;
        }
        if (g_now % g_tick < 200u) bt_duo_tick(&g_duo, g_now);
        bt_src_run(g_duo.hp, g_now, g_hz);
        peers_step();
        pump();
        ctl_step();
    }
}

static bool g_le;   // BLE control is on at the next start
static bool le_addr(void *c, uint8_t a[6]) {
    static const uint8_t k[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0xC6 };   // random static, as bt_le_test.c's
    (void)c;
    memcpy(a, k, 6);
    return true;
}

// Both hosts from nothing, as bt_ctl.c starts a link. input_on: the Bluetooth input is selected, so the DSPi
// shows itself as a speaker; without it only as a source, and the phone host is not to be found.
static bool g_no_lead;   // the hosts are not told to take the timing role
static void duo_start(bool input_on, uint16_t acl_num) {
    BtHostOps p = { 0 }, s = { 0 };
    p.lead = s.lead = !g_no_lead;
    p.bond_find = s.bond_find = bond_find;
    p.bond_new = s.bond_new = bond_new;
    p.bond_at = s.bond_at = bond_at;
    p.name = s.name = name;
    p.media = sink_media;
    p.ctx = &g_bp;
    p.id_src = !input_on;
    p.le_on = g_le;
    p.le_addr = le_addr;
    s.ctx = &g_bs;
    s.source = true;
    s.peer_ok = peer_ok;
#ifdef DSPI_BT_AAC
    p.aac_off = s.aac_off = true;
#endif
#ifdef DSPI_BT_APTX
    p.aptx_off = s.aptx_off = true;
#endif
    memset(&g_sink, 0, sizeof g_sink);
    memset(&g_src, 0, sizeof g_src);
    memset(&g_duo, 0, sizeof g_duo);
    g_sink.ops = p;
    g_src.ops = s;
    g_duo.phone = &g_sink;
    g_duo.hp = &g_src;
    g_duo.hp_scan = BT_SCAN_PAGE;
    g_duo.ops.is_hp = is_hp;
    bt_duo_start(&g_duo, input_on ? BT_SCAN_INQUIRY | BT_SCAN_PAGE : 0, 1021, acl_num, 251, 8);
}
static uint8_t g_roles[2];   // Peer.role of the phone and of the headphones from the next reset on
static void duo_reset(bool input_on) {
    memset(&g_ph, 0, sizeof g_ph);
    memset(&g_hd, 0, sizeof g_hd);
    g_ph.role = g_roles[0], g_hd.role = g_roles[1];
    memset(&ctl, 0, sizeof ctl);
    memset(&bt_tap, 0, sizeof bt_tap);
    memset(&g_pm, 0, sizeof g_pm);
    g_ph.addr = k_phone, g_hd.addr = k_hp;
    g_ph.policy = g_hd.policy = 0xFFFF;
    g_ph.id = 0x10, g_hd.id = 0x40;
    g_ph.seq = 100, g_ph.ts = 5000;
    g_hd.mtu = 1005;
    g_hd.qcid = 0x75, g_ph.qcid = 0x85;
    ctl.next_handle = 0x000B;
    g_audio = false;
    g_owed = 0;
    g_hz = 44100;
    g_now += 1000000;
    duo_start(input_on, ACL_SLOTS);
}
static void duo_boot(bool input_on) {
    duo_reset(input_on);
    run_ms(200);
}

static void hp_present(bool on) { g_hd.present = on; }
static void phone_connects(void) {
    g_ph.present = g_ph.want = true;
    run_ms(300);
    CHECK(g_sink.connected && g_sink.encrypted && g_ph.streaming && g_sink.av.state == BT_AV_STREAMING,
          "the phone connects and starts its stream (connected %d, stream state %d)", g_sink.connected, g_sink.av.state);
}
static void phone_plays(uint32_t ms) {
    g_ph.playing = true;
    run_ms(ms);
}

static void check_tone(double hz, double db, uint32_t rate, const char *what) {
    Peer *h = &g_hd;
    double rms = 20 * log10(sqrt(h->sq / h->samples) * sqrt(2) / 32768), f = (double)h->cross * rate / h->samples;
    CHECK(fabs(rms - db) < 0.5, "%s: level %.2f dB, want %.2f", what, rms, db);
    CHECK(fabs(f - hz) < 2, "%s: %.1f Hz, want %.1f", what, f, hz);
    double most = 32768 * pow(10, db / 20) * 2 * M_PI * hz / rate;
    CHECK(h->step < most * 1.3 + 12, "%s: no jumps, largest step %d, the tone's own %.0f", what, h->step, most);
}

// ---- tests ----

static void t_start(void) {
    static const uint16_t ops[] = { SCRIPT_OPS };
    bonds(false, false);
    duo_boot(true);
    CHECK(ctl.n_ops >= 12, "the set-up script ran: %d commands", ctl.n_ops);
    for (int i = 0; i < 12 && i < ctl.n_ops; i++)
        CHECK(ctl.ops[i] == ops[i] && ctl.who[i] == BT_DUO_PHONE, "script step %d: 0x%04X from %u", i, ctl.ops[i], ctl.who[i]);
    for (int i = 12; i < ctl.n_ops; i++)
        for (int k = 0; k < 12; k++) CHECK(ctl.ops[i] != ops[k], "script command 0x%04X came again", ops[k]);
    CHECK(g_sink.state == BT_HOST_READY && g_src.state == BT_HOST_READY && g_duo.hp_up, "both hosts ready (%d, %d)", g_sink.state, g_src.state);
    CHECK(g_sink.acl_credits_max == 2 && g_src.acl_credits_max == 3, "ACL packets: phone %u, headphones %u", g_sink.acl_credits_max,
          g_src.acl_credits_max);
    CHECK(ctl.cod == 0x240428 && ctl.eir_uuid == 0x110B, "a speaker: class %06X, service %04X", ctl.cod, ctl.eir_uuid);
    CHECK(!ctl.pages && !g_sink.connected && !g_src.connected, "nothing stored: nobody is called");
    duo_boot(false);
    CHECK(ctl.cod == 0x200408 && ctl.eir_uuid == 0x110A, "input off, a source alone: class %06X, service %04X", ctl.cod, ctl.eir_uuid);
    CHECK(g_sink.state == BT_HOST_READY && g_src.state == BT_HOST_READY && !(g_sink.scan & 3), "both ready, the phone host not to be found");
}

static void t_slots(void) {
    static const struct { uint16_t num; uint8_t phone, hp; } k[] = { { 8, 2, 3 }, { 5, 2, 3 }, { 4, 1, 3 }, { 3, 1, 2 }, { 2, 1, 1 },
                                                                      { 1, 1, 1 }, { 0, 1, 1 } };
    bonds(false, false);
    for (unsigned i = 0; i < sizeof k / sizeof k[0]; i++) {
        duo_start(true, k[i].num);
        CHECK(g_sink.acl_credits_max == k[i].phone && g_src.acl_credits_max == k[i].hp && g_sink.acl_credits == k[i].phone &&
              g_src.acl_credits == k[i].hp,
              "%u ACL packets reported: phone %u, headphones %u", k[i].num, g_sink.acl_credits_max, g_src.acl_credits_max);
        CHECK(k[i].num < 2 || g_sink.acl_credits_max + g_src.acl_credits_max <= k[i].num, "%u reported, not more given out", k[i].num);
    }
}

static void t_cmd_lock(void) {
    uint8_t out[300], type = 0;
    bonds(false, false);
    duo_boot(true);
    CHECK(g_duo.owner == BT_DUO_NONE && g_sink.cmd_credits == 1 && g_src.cmd_credits == 1, "idle: either host may send a command");
    CHECK(bt_host_cmd(&g_sink, 0x0C14, NULL, 0) && bt_host_cmd(&g_src, 0x0C14, NULL, 0), "a command queued on each host");
    CHECK(bt_duo_tx_due(&g_duo), "due");
    uint16_t n = bt_duo_tx(&g_duo, out, sizeof out, &type);
    CHECK(n == 3 && type == BT_PKT_CMD && rd16(out) == 0x0C14 && g_duo.owner == BT_DUO_PHONE && g_sink.waiting && !g_sink.cmdq_len,
          "the phone host's goes first (owner %u)", g_duo.owner);
    CHECK(g_src.cmd_credits == 0 && g_src.cmdq_len, "the headphone host has no credit meanwhile");
    CHECK(!bt_duo_tx_due(&g_duo) && !bt_duo_tx(&g_duo, out, sizeof out, &type), "no second command while one is out");
    cc(0x0C14, 0, NULL, 0);
    CHECK(g_duo.owner == BT_DUO_NONE && !g_sink.waiting && g_src.cmd_credits == 1, "answered: the lock is free");
    n = bt_duo_tx(&g_duo, out, sizeof out, &type);
    CHECK(n == 3 && type == BT_PKT_CMD && g_duo.owner == BT_DUO_HP && g_src.waiting && g_sink.cmd_credits == 0,
          "then the headphone host's (owner %u)", g_duo.owner);
    cs(0x0C14, 0);
    CHECK(g_duo.owner == BT_DUO_NONE && g_sink.cmd_credits == 1 && g_src.cmd_credits == 1, "a Command Status frees it as well");
    cc_n(0, 1, 0, NULL, 0);
    CHECK(g_duo.owner == BT_DUO_NONE && g_sink.cmd_credits == 1 && g_src.cmd_credits == 1, "a credit report with nothing out: one each");
    cc_n(0, 0, 0, NULL, 0);
    bt_host_cmd(&g_src, 0x0C14, NULL, 0);
    CHECK(g_sink.cmd_credits == 0 && g_src.cmd_credits == 0 && !bt_duo_tx_due(&g_duo) && !bt_duo_tx(&g_duo, out, sizeof out, &type),
          "the controller takes none: both wait");
    cc_n(0, 1, 0, NULL, 0);
    n = bt_duo_tx(&g_duo, out, sizeof out, &type);
    CHECK(n == 3 && g_duo.owner == BT_DUO_HP, "until it reports a credit");
    cc(0x0C14, 0, NULL, 0);
    // An answer to a command nobody sent moves nothing.
    bt_host_cmd(&g_sink, 0x0C14, NULL, 0);
    n = bt_duo_tx(&g_duo, out, sizeof out, &type);
    cc(0x0C23, 0, NULL, 0);
    CHECK(n == 3 && g_duo.owner == BT_DUO_PHONE && g_sink.waiting && g_src.cmd_credits == 0, "another command's answer does not free the lock");
    cc(0x0C14, 0, NULL, 0);
    CHECK(g_duo.owner == BT_DUO_NONE, "its own does");
}

// Commands, then the phone host's packets, then the headphones' audio.
static void t_order(void) {
    uint8_t out[300], type = 0, *b;
    bonds(false, false);
    duo_boot(true);
    g_sink.connected = g_src.connected = true;   // forced: only the order is looked at
    g_sink.handle = 0x000B, g_src.handle = 0x000C;
    b = bt_l2_alloc(&g_src, 0x0041, 4);
    CHECK(b != NULL, "room on the headphone host");
    if (!b) return;
    memset(b, 0x55, 4);
    bt_l2_commit(&g_src, 4);
    b = bt_l2_alloc(&g_sink, 0x0041, 4);
    CHECK(b != NULL, "room on the phone host");
    if (!b) return;
    memset(b, 0xAA, 4);
    bt_l2_commit(&g_sink, 4);
    bt_host_cmd(&g_src, 0x0C14, NULL, 0);
    uint16_t n = bt_duo_tx(&g_duo, out, sizeof out, &type);
    CHECK(n == 3 && type == BT_PKT_CMD && g_duo.owner == BT_DUO_HP, "first the command, though it is the headphone host's");
    n = bt_duo_tx(&g_duo, out, sizeof out, &type);
    CHECK(n == 12 && type == BT_PKT_ACL && (rd16(out) & 0x0FFFu) == 0x000B && out[8] == 0xAA, "then the phone host's packet");
    n = bt_duo_tx(&g_duo, out, sizeof out, &type);
    CHECK(n == 12 && type == BT_PKT_ACL && (rd16(out) & 0x0FFFu) == 0x000C && out[8] == 0x55, "then the headphones'");
    CHECK(!bt_duo_tx_due(&g_duo) && !bt_duo_tx(&g_duo, out, sizeof out, &type), "nothing more");
}

// Both streams up: the headphones stored and called, the phone calling us. Leaves the tone and the phone playing.
static void role_true(const char *what);
static void both_up(bool phone_first) {
    bonds(true, true);
    duo_boot(true);
    if (phone_first) {
        phone_connects();
        hp_present(true);
        run_ms(11000);
        CHECK(!g_src.connected, "the phone's stream is open: stored headphones are not called every 10 s any more");
        run_ms(20000);   // but every 30 s
    } else {
        hp_present(true);
        run_ms(11000);
        phone_connects();
    }
    CHECK(g_src.connected && g_src.encrypted && g_src.av.state == BT_AV_STREAMING, "the headphones are connected and take a stream (state %d)",
          g_src.av.state);
    CHECK(g_sink.connected && g_sink.handle != g_src.handle && g_sink.av.state == BT_AV_STREAMING, "beside the phone's (state %d)", g_sink.av.state);
    g_audio = true;
    phone_plays(500);
    role_true("both links up");
}

static void t_both_streams(bool phone_first) {
    both_up(phone_first);
    meter();
    uint32_t sent = g_ph.sent_frames, got = g_pm.frames, pkts = g_ph.sent_pkts;
    uint16_t in = g_sink.n[BT_N_ACL_IN];
    run_ms(2000);
    CHECK(g_sink.av.state == BT_AV_STREAMING && g_src.av.state == BT_AV_STREAMING, "both stream");
    CHECK(g_ph.sent_frames - sent >= 680 && g_pm.frames - got == g_ph.sent_frames - sent && !g_pm.lost && !g_pm.unsure && !g_pm.bad,
          "every frame of the phone arrives: %u of %u, %u lost", g_pm.frames - got, g_ph.sent_frames - sent, g_pm.lost);
    CHECK((uint16_t)(g_sink.n[BT_N_ACL_IN] - in) == g_ph.sent_pkts - pkts && !g_ph.odd, "the phone host got the phone's packets and no others: %u of %u",
          (uint16_t)(g_sink.n[BT_N_ACL_IN] - in), g_ph.sent_pkts - pkts);
    CHECK(fabs((double)g_hd.samples - 2.0 * 44100) <= 1024, "2 s of audio reach the headphones: %u samples", g_hd.samples);
    CHECK(!g_hd.bad && !g_hd.seq_err && !g_hd.ts_err && !g_src.src.skipped, "clean: bad %u, sequence %u, time %u, skipped %u", g_hd.bad,
          g_hd.seq_err, g_hd.ts_err, g_src.src.skipped);
    check_tone(440, -40, 44100, phone_first ? "tone, phone first" : "tone, headphones first");
    CHECK(g_duo.stray == 0, "no packet without a host (%u)", g_duo.stray);
}

// A command that is never answered holds commands back, not audio.
static void t_cmd_unanswered(void) {
    both_up(false);
    ctl.mute_cmd = true;
    bt_host_cmd(&g_sink, 0x0C14, NULL, 0);
    run_ms(10);
    meter();
    int cmds = ctl.cmds;
    uint32_t sent = g_ph.sent_frames, got = g_pm.frames;
    bt_host_cmd(&g_src, 0x0C14, NULL, 0);
    run_ms(1000);
    CHECK(ctl.cmd_out && g_duo.owner == BT_DUO_PHONE && ctl.cmds == cmds, "the command stays out and no other leaves (%d)", ctl.cmds - cmds);
    CHECK(g_hd.pkts >= 40 && fabs((double)g_hd.samples - 44100) <= 1024 && !g_hd.seq_err && !g_hd.ts_err,
          "the headphones keep their audio: %u packets, %u samples", g_hd.pkts, g_hd.samples);
    CHECK(g_pm.frames - got == g_ph.sent_frames - sent && g_ph.sent_frames - sent >= 340, "and the phone's arrives: %u frames", g_pm.frames - got);
    ctl.mute_cmd = false;
    run_ms(10);
    CHECK(g_duo.owner == BT_DUO_NONE && !g_sink.cmdq_len && !g_src.cmdq_len, "answered at last: both commands went");
}

// Both streams go on for ms: every frame of the phone arrives, and the headphones' audio has no gap.
static void still_playing(uint32_t ms, const char *what, bool phone, bool hp) {
    meter();
    uint32_t sent = g_ph.sent_frames, got = g_pm.frames, lost = g_pm.lost;
    run_ms(ms);
    if (phone)
        CHECK(g_sink.av.state == BT_AV_STREAMING && g_ph.sent_frames - sent >= ms * 3u / 10u && g_pm.frames - got == g_ph.sent_frames - sent &&
              g_pm.lost == lost && !g_pm.bad,
              "%s: the phone's stream goes on: %u of %u frames (state %d)", what, g_pm.frames - got, g_ph.sent_frames - sent, g_sink.av.state);
    if (hp)
        CHECK(g_src.av.state == BT_AV_STREAMING && fabs((double)g_hd.samples - ms * (g_hz / 1000.0)) <= 1024 && !g_hd.seq_err && !g_hd.ts_err && !g_hd.bad,
              "%s: the headphones' audio goes on: %u samples, sequence %u, time %u (state %d)", what, g_hd.samples, g_hd.seq_err, g_hd.ts_err,
              g_src.av.state);
}
static int sent_op(uint16_t op) {
    int k = 0;
    for (int i = 0; i < ctl.n_ops; i++) k += ctl.ops[i] == op;
    return k;
}

static void t_stranger(void) {
    both_up(false);
    int rej = ctl.rejects, acc = ctl.accepts;
    uint16_t a = g_sink.n[BT_N_CONN_REJECTS], b = g_src.n[BT_N_CONN_REJECTS];
    uint8_t e[10] = { 0 };
    memcpy(e, k_other, 6);
    e[9] = 1;
    evt(0x04, e, 10);
    still_playing(500, "a stranger calls", true, true);
    CHECK(ctl.rejects == rej + 1 && ctl.accepts == acc, "refused once (%d refusals, %d accepts)", ctl.rejects - rej, ctl.accepts - acc);
    CHECK(g_sink.n[BT_N_CONN_REJECTS] == a + 1 && g_src.n[BT_N_CONN_REJECTS] == b, "by the phone host alone");
}

static void t_hp_calls_during_page(void) {
    bonds(true, true);
    g_bp.page = true;
    duo_reset(true);
    g_ph.quiet = true;   // the phone is away: the call to it stays in the air
    run_ms(200);
    CHECK(BT_INI_PH(g_sink.ini) == BT_INI_PAGE && (g_sink.ini & BT_INI_SENT) && g_ph.paged, "the phone host calls its phone");
    CHECK(ctl.pages == 1 && !ctl.clashes && (g_src.waited & BT_WAITED_CALL) && !g_src.connected, "the headphones' call waits for that one (%d calls, %d refused)", ctl.pages, ctl.clashes);
    g_hd.present = g_hd.want = true;   // switched on, they call us
    run_ms(4000);
    CHECK(ctl.accepts == 1 && ctl.accept_role == 0x00 && !ctl.rejects, "the headphone host takes their call and becomes central (%d, role %u)",
          ctl.accepts, ctl.accept_role);
    CHECK(g_src.connected && g_src.av.state == BT_AV_STREAMING, "and streams to them (state %d)", g_src.av.state);
    CHECK(BT_INI_PH(g_sink.ini) == BT_INI_PAGE && !g_sink.connected && g_ph.paged, "the phone host's call is still out");
    g_ph.paged = false;
    conn_complete(k_phone, 0x04, 0);
    CHECK(BT_INI_PH(g_sink.ini) == BT_INI_WAIT && (g_sink.retry & BT_RETRY_ON), "its time-out is the phone host's, as without headphones (ini %02X)",
          g_sink.ini);
    g_audio = true;
    run_ms(300);
    still_playing(500, "after the phone's time-out", false, true);
}

static void t_refused_key(bool hp_side) {
    bonds(true, true);
    if (hp_side) {
        duo_reset(true);
        g_hd.forgot = true;
        run_ms(200);
        phone_connects();
        g_audio = true;
        phone_plays(300);
        uint8_t err = g_sink.err;
        hp_present(true);
        run_ms(31000);   // called every 30 s while the phone plays
        CHECK((g_src.err == BT_HE_SECURITY || g_src.err == BT_HE_PAIRING) && !g_src.connected && g_src.src.parked,
              "the headphones refuse our key: that link ends (error %u)", g_src.err);
        CHECK(g_sink.connected && !g_sink.disc_reason && g_sink.err == err, "the phone's link knows nothing of it (error %u)", g_sink.err);
        still_playing(500, "headphones refused the key", true, false);
    } else {
        g_bp.page = true;
        duo_reset(true);
        g_ph.present = g_ph.forgot = true;
        hp_present(true);
        run_ms(700);
        CHECK((g_sink.err == BT_HE_SECURITY || g_sink.err == BT_HE_PAIRING) && !g_sink.connected && !g_ph.up,
              "the phone refuses our key: that link ends (error %u)", g_sink.err);
        CHECK(g_src.connected && !g_src.disc_reason && g_src.av.state == BT_AV_STREAMING, "the headphones' link knows nothing of it");
        g_audio = true;
        run_ms(300);
        still_playing(500, "phone refused the key", false, true);
    }
}

static void t_inquiry_while_playing(void) {
    bonds(true, false);
    duo_boot(true);
    phone_connects();
    phone_plays(300);
    uint32_t sent = g_ph.sent_frames, got = g_pm.frames;
    CHECK(bt_src_scan(&g_src, 4), "the search is taken");
    run_ms(200);
    CHECK(g_src.src.scanning && sent_op(0x0401) == 1, "the controller searches");
    uint16_t ev = g_sink.n[BT_N_EVENTS];
    uint8_t r[15] = { 1, 0, 0, 0, 0, 0, 0, 1, 0, 0x04, 0x04, 0x24, 0, 0, 0xC4 }, st = 0;
    memcpy(r + 1, k_hp, 6);
    evt(0x22, r, 15);   // headphones
    memcpy(r + 1, k_other, 6);
    r[9] = 0x0C, r[10] = 0x02, r[11] = 0x5A;
    evt(0x22, r, 15);   // a phone
    evt(0x01, &st, 1);
    CHECK(g_src.src.n_found == 1 && !memcmp(g_src.src.found[0].addr, k_hp, 6) && !g_src.src.scanning, "one audio device found (%u)",
          g_src.src.n_found);
    CHECK(g_sink.n[BT_N_EVENTS] == ev, "the phone host saw none of the search (%u events)", (uint16_t)(g_sink.n[BT_N_EVENTS] - ev));
    still_playing(500, "after the search", true, false);
    CHECK(g_pm.frames - got == g_ph.sent_frames - sent && !g_pm.lost, "every frame of the phone arrived through it");
}

static void t_drop(bool hp_side) {
    both_up(false);
    Peer *p = hp_side ? &g_hd : &g_ph;
    BtHost *h = hp_side ? &g_src : &g_sink, *o = hp_side ? &g_sink : &g_src;
    const char *what = hp_side ? "the headphones went" : "the phone went";
    p->present = false;
    peer_drops(p, 0x08);
    CHECK(!h->connected && h->disc_reason == 0x08 && h->av.state == BT_AV_IDLE, "%s: that host is down (reason %02X)", what, h->disc_reason);
    CHECK(o->connected && !o->disc_reason, "%s: the other is not", what);
    still_playing(1000, what, hp_side, !hp_side);
    p->present = true;
    if (hp_side) {   // the DSPi calls them: every 30 s while the phone plays, not every 10 s
        run_ms(11000);
        CHECK(!h->connected, "%s: not called within 11 s while the phone plays", what);
        run_ms(20500);
    } else {
        run_ms(500);
    }
    CHECK(h->connected && h->av.state == BT_AV_STREAMING, "%s and came back: connected and streaming (state %d)", what, h->av.state);
    run_ms(300);
    still_playing(1000, hp_side ? "the headphones are back" : "the phone is back", true, true);
    CHECK(g_duo.stray == 0, "no packet without a host (%u)", g_duo.stray);
}

// The controller gives the phone's new link the handle the headphones' old link had.
static void t_handle_reuse(void) {
    both_up(false);
    uint16_t old = g_hd.handle;
    g_hd.present = g_ph.present = false;
    peer_drops(&g_hd, 0x08);
    peer_drops(&g_ph, 0x08);
    run_ms(100);
    CHECK(!g_src.connected && !g_sink.connected && g_src.handle == old, "both gone; the headphone host still holds handle %u", g_src.handle);
    ctl.next_handle = old;
    g_ph.present = true;
    run_ms(500);
    CHECK(g_ph.up && g_ph.handle == old && g_sink.connected && g_sink.handle == old && g_sink.av.state == BT_AV_STREAMING,
          "the phone is back on that handle (%u, state %d)", g_ph.handle, g_sink.av.state);
    uint16_t in = g_src.n[BT_N_ACL_IN];
    still_playing(1000, "the phone on the headphones' old handle", true, false);
    CHECK(g_src.n[BT_N_ACL_IN] == in && !g_src.connected && g_duo.stray == 0, "none of it reached the headphone host (%u packets, %u stray)",
          (uint16_t)(g_src.n[BT_N_ACL_IN] - in), g_duo.stray);
    // And the other way round: the headphones come back on a handle the phone had.
    uint16_t was = g_sink.handle;
    g_ph.present = false;
    peer_drops(&g_ph, 0x08);
    ctl.next_handle = was;
    g_hd.present = true;
    run_ms(11000);
    g_ph.present = true;
    run_ms(500);
    CHECK(g_hd.up && g_hd.handle == was && g_ph.up && g_ph.handle == was + 1u, "the headphones on handle %u, the phone on %u", g_hd.handle, g_ph.handle);
    run_ms(300);
    still_playing(1000, "handles swapped", true, true);
}

// The user picks as headphones the device that is connected as the phone.
static void t_phone_as_headphones(void) {
    bonds(true, false);
    duo_boot(true);
    phone_connects();
    phone_plays(300);
    CHECK(bt_src_connect(&g_src, k_phone, false), "the connect is taken");
    uint16_t kf = g_sink.n[BT_N_KEY_FOUND], sf = g_src.n[BT_N_KEY_FOUND], sm = g_src.n[BT_N_KEY_MISSING];
    evt(0x17, k_phone, 6);   // the phone authenticates its link again
    CHECK(g_sink.n[BT_N_KEY_FOUND] == kf + 1 && g_src.n[BT_N_KEY_FOUND] == sf && g_src.n[BT_N_KEY_MISSING] == sm,
          "the phone's key request reaches the phone host");
    run_ms(300);
    CHECK(ctl.pages == 1 && !g_src.connected && !g_src.ini && !g_src.src.user, "the call to it is refused at once and over (ini %02X)", g_src.ini);
    still_playing(500, "picked as headphones", true, false);
    CHECK(bt_src_connect(&g_src, k_phone, false), "picked again");
    g_ph.present = false;
    peer_drops(&g_ph, 0x08);
    CHECK(!g_sink.connected && g_sink.disc_reason == 0x08, "its Disconnection reaches the phone host");
}

static void t_pair_while_playing(void) {
    bonds(true, false);
    duo_boot(true);
    phone_connects();
    g_audio = true;
    phone_plays(300);
    hp_present(true);
    uint16_t pairs = g_sink.n[BT_N_PAIRINGS];
    uint32_t sent = g_ph.sent_frames, got = g_pm.frames;
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user connects new headphones");
    run_ms(1000);
    CHECK(g_bs.news == 1 && g_bs.have && !memcmp(g_bs.addr, k_hp, 6) && g_bp.news == 0, "paired once, into the headphone host's store (%d, %d)",
          g_bs.news, g_bp.news);
    CHECK(g_src.connected && g_src.encrypted && g_src.av.state == BT_AV_STREAMING, "and streaming (state %d)", g_src.av.state);
    CHECK(g_sink.n[BT_N_PAIRINGS] == pairs && g_pm.frames - got == g_ph.sent_frames - sent && !g_pm.lost,
          "the phone host saw no pairing and lost no frame (%u of %u)", g_pm.frames - got, g_ph.sent_frames - sent);
    still_playing(500, "after pairing", true, true);
}

// The device's question on a channel of its own; an answer in parts is asked for to its end.
static void ask(Peer *p, uint8_t psm, const uint8_t *q, uint16_t n) {
    if (!p->q_l) {
        uint8_t d[4];
        wr16(d, psm);
        wr16(d + 2, p->qcid);
        peer_sig(p, 0x02, p->id++, d, 4);
        run_ms(5);
    }
    peer_pdu(p, p->q_l, q, n);
    run_ms(5);
}
static bool has(const Peer *p, const uint8_t *d, uint16_t n) {
    for (unsigned i = 0; i + n <= p->ans_n; i++)
        if (!memcmp(p->ans + i, d, n)) return true;
    return false;
}
static void sdp_all(Peer *p) {
    uint8_t q[40] = { 6, 0, 1, 0, 15, 0x35, 3, 0x19, 0x01, 0x00, 2, 0, 0x35, 5, 0x0A, 0, 0, 0xFF, 0xFF, 0 };
    uint16_t n = 20;
    p->ans_n = 0;
    for (int i = 0; i < 8; i++) {
        uint16_t before = p->ans_n;
        ask(p, 1, q, n);
        if (p->ans_n == before) return;
        const uint8_t *a = p->ans + p->ans_last;
        uint16_t al = (uint16_t)(p->ans_n - p->ans_last), cnt = al >= 8 ? be16(a + 5) : 0;
        if (al < 8 || a[0] != 0x07 || 7u + cnt >= al) return;
        uint8_t cl = a[7 + cnt];
        if (!cl || cl > 16 || 8u + cnt + cl > al) return;
        q[4] = (uint8_t)(15u + cl);
        q[19] = cl;
        memcpy(q + 20, a + 8 + cnt, cl);
        n = (uint16_t)(20u + cl);
    }
}
static void t_sdp(void) {
    static const uint8_t src[] = { 0x19, 0x11, 0x0A }, sink[] = { 0x19, 0x11, 0x0B };
    both_up(false);
    sdp_all(&g_ph);
    CHECK(g_ph.ans_n > 20 && has(&g_ph, sink, 3) && !has(&g_ph, src, 3), "the phone is told of a sink (%u B)", g_ph.ans_n);
    sdp_all(&g_hd);
    CHECK(g_hd.ans_n > 20 && has(&g_hd, src, 3) && !has(&g_hd, sink, 3), "the headphones of a source (%u B)", g_hd.ans_n);
    still_playing(300, "after the questions", true, true);
}

static void le_central(uint16_t handle) {
    uint8_t m[19] = { 0x01, 0x00, (uint8_t)handle, (uint8_t)(handle >> 8), 0x01, 0x01, 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 24, 0, 0, 0, 0xC8, 0, 0 };   // the central of bt_le_test.c
    ctl.le_up = true;
    ctl.le_handle = handle;
    ctl.le_out = 0;
    evt(0x3E, m, 19);
}
static void le_mtu(void) {   // ATT Exchange MTU Request
    uint8_t a[11] = { 0, 0, 7, 0, 3, 0, 4, 0, 0x02, 0xF7, 0x00 };
    wr16(a, (uint16_t)(ctl.le_handle | 0x2000u));
    uint8_t *b = malloc(sizeof a);
    memcpy(b, a, sizeof a);
    bt_duo_rx(&g_duo, BT_PKT_ACL, b, sizeof a, g_now);
    free(b);
}
static void t_ble(void) {
    g_le = true;
    both_up(false);
    g_le = false;
    // The parameters are written again, slower, once the phone's stream runs (bt_le.c BT_LE_A_SLOW).
    CHECK(sent_op(0x2005) == 1 && sent_op(0x2006) == 2 && sent_op(0x2008) == 1 && sent_op(0x2009) == 1 && sent_op(0x200A) == 3,
          "advertising is set up, each command in its turn (%d %d %d %d %d)", sent_op(0x2005), sent_op(0x2006), sent_op(0x2008), sent_op(0x2009),
          sent_op(0x200A));
    for (int i = 0; i < ctl.n_ops; i++)
        if ((ctl.ops[i] & 0xFC00u) == 0x2000u) CHECK(ctl.who[i] == BT_DUO_PHONE, "LE command 0x%04X from host %u", ctl.ops[i], ctl.who[i]);
    uint16_t ev = g_src.n[BT_N_EVENTS], in = g_src.n[BT_N_ACL_IN];
    le_central(0x0040);
    CHECK(g_sink.le_conn && g_sink.le.handle == 0x0040 && g_src.n[BT_N_EVENTS] == ev, "an LE central connects to the phone host alone");
    le_mtu();
    run_ms(5);
    CHECK(ctl.le_pkts == 1 && rd16(ctl.le_last + 6) == 0x0004 && ctl.le_last[8] == 0x03, "its MTU request is answered on its handle (%d packets)",
          ctl.le_pkts);
    CHECK(g_src.n[BT_N_ACL_IN] == in, "the headphone host got none of it");
    still_playing(500, "with an LE central", true, true);
    // The central goes and comes back on the handle the headphones had before they dropped.
    uint8_t e[4] = { 0, 0x40, 0x00, 0x13 };
    ctl.le_up = false;
    evt(0x05, e, 4);
    CHECK(!g_sink.le_conn && g_sink.connected && g_src.connected, "the central goes; both audio links stay");
    uint16_t old = g_hd.handle;
    g_hd.present = false;
    peer_drops(&g_hd, 0x08);
    le_central(old);
    in = g_src.n[BT_N_ACL_IN];
    le_mtu();
    run_ms(5);
    CHECK(g_sink.le_conn && ctl.le_pkts == 2 && g_src.n[BT_N_ACL_IN] == in && g_duo.stray == 0,
          "on the headphones' old handle its request still reaches the phone host (%d packets)", ctl.le_pkts);
    still_playing(300, "LE on an old handle", true, false);
}

// The user connects new headphones, and they call the DSPi before its own call to them is out: they are the
// headphone host's from the moment they are picked, so the phone host never takes them as a phone.
static const char *calls_made(void);
static int op_who(uint16_t op);
static bool calls_are(const char *want);
#define NO_CLASH(what) CHECK(ctl.clashes == 0, "%s: the controller never had two calls or searches at once (%d refused)", what, ctl.clashes)
static void phones_away(int n);
static void ctl_restart(void);
static void t_both_call(void);
static void t_round_before_hp(void);
static void t_target_calls_first(void) {
    bonds(true, false);
    duo_boot(true);
    hp_present(true);
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user connects new headphones");
    knock(&g_hd);
    run_ms(2);
    CHECK(!g_sink.connected && !g_sink.n[BT_N_CONNS] && ctl.accepts == 1 && op_who(0x0409) == BT_DUO_HP && !ctl.rejects,
          "their call is the headphone host's, which takes it: it is what the user asked for (%d accepts, by %d)", ctl.accepts, op_who(0x0409));
    run_ms(1000);
    CHECK(g_src.connected && g_src.encrypted && g_src.av.state == BT_AV_STREAMING && !g_sink.connected && g_bs.news == 1 && !g_bp.news,
          "they pair and stream (state %d)", g_src.av.state);
}

// The headphones the user connects call the DSPi themselves meanwhile, as headphones do once they are switched on. That
// call is taken and is the user's: the pairing the user asked for happens on it. waits: the user's call has not left
// yet (the phone host is calling); stored: the headphones have a key, which the user wants replaced.
static void t_target_calls_meanwhile(bool waits, bool stored) {
    const char *what = waits ? stored ? "stored, call waits" : "new, call waits" : stored ? "stored, call out" : "new, call out";
    bonds(true, stored);
    duo_reset(true);
    if (waits) phones_away(1);
    run_ms(1000);
    if (waits) CHECK(ctl.page_open && !memcmp(ctl.page_addr, k_phone, 6), "%s: the phone host's call is out (%s)", what, calls_made());
    g_hd.quiet = !waits;
    ctl.link_us = 700000;   // longer than a tick of 0.5 s
    ctl.fail_us = 100000;
    CHECK(bt_src_connect(&g_src, k_hp, true), "%s: the user pairs the headphones", what);
    run_ms(waits ? 100u + g_tick / 1000u : 600u);
    if (waits) CHECK(g_src.src.page_want && (g_src.waited & BT_WAITED_USER), "%s: the call waits its turn (waited %02X)", what, g_src.waited);
    else CHECK(g_hd.paged && BT_INI_PH(g_src.ini) == BT_INI_PAGE, "%s: the call is in the air (ini %02X)", what, g_src.ini);
    g_hd.present = true;
    int calls = ctl.n_calls;
    knock(&g_hd);
    run_ms(100);
    CHECK(ctl.accepts == 1 && op_who(0x0409) == BT_DUO_HP && !ctl.rejects, "%s: their call is taken (%d accepts, %d refusals)", what, ctl.accepts, ctl.rejects);
    CHECK(g_src.src.user && !g_src.src.page_want && !(g_src.waited & BT_WAITED_USER), "%s: and is the user's (user %d, want %d, waited %02X)", what, g_src.src.user, g_src.src.page_want,
          g_src.waited);
    run_ms(4500);
    CHECK(g_src.connected && g_src.encrypted && g_bs.news == 1, "%s: they are paired afresh on it (connected %d, encrypted %d, %d pairings)", what, g_src.connected, g_src.encrypted,
          g_bs.news);
    CHECK(g_src.av.state == BT_AV_STREAMING && !g_sink.connected, "%s: and play (state %d)", what, g_src.av.state);
    for (int i = calls; i < ctl.n_calls; i++) CHECK(ctl.calls[i].who == BT_DUO_PHONE, "%s: they are not called on top of it (%s)", what, calls_made());
    ctl.link_us = ctl.fail_us = 0;
    NO_CLASH(what);
}

// The call the headphone host took for the user never becomes a link: the user's wish ends with it, and Bluetooth goes on.
static void t_target_call_lost(bool told) {
    bonds(true, false);
    duo_boot(true);
    g_hd.quiet = true;
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user connects new headphones");
    run_ms(600);
    g_hd.present = true;
    knock(&g_hd);
    g_hd.up_at = 0, g_hd.knocking = false;
    ctl.link_us = 0x7FFFFFFF;
    run_ms(700);
    CHECK(g_src.src.user && !g_src.connected && !g_src.ini, "their call is taken, the link does not come (user %d, ini %02X)", g_src.src.user, g_src.ini);
    g_hd.present = false, g_hd.quiet = false, g_hd.up_at = 0;
    ctl.link_us = 0;
    if (told) conn_complete(k_hp, 0x10, 0);
    run_ms(told ? 600 : 9000);
    CHECK(g_src.src.user == !told, "%s", told ? "the controller says so: the wish is over" : "the controller says nothing: the wish still stands after 9 s");
    run_ms(4000);
    CHECK(!g_src.src.user && !g_src.connected, "it does not stand for good");
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user may connect again");
}

// Whose call counts as the user's: only one of the device the user is connecting, and only one that is taken.
static void t_wish_and_calls(void) {
    // Another pair the DSPi knows calls while the user's connect waits.
    bonds(true, true);
    duo_reset(true);
    phones_away(1);
    run_ms(1000);
    CHECK(ctl.page_open && bt_src_connect(&g_src, k_other, false), "the user connects new headphones while a phone is called");
    CHECK(bt_src_may_pair(&g_src, k_other) && !bt_src_may_pair(&g_src, k_hp), "only those may pair");
    ctl.link_us = 700000;
    g_hd.present = true;
    knock(&g_hd);
    run_ms(100);
    CHECK(ctl.accepts == 1 && op_who(0x0409) == BT_DUO_HP && !g_src.src.user && g_src.src.page_want, "the known pair calls and is taken, but is not what the user asked for (user %d)",
          g_src.src.user);
    run_ms(2000);
    CHECK(g_src.connected && !g_src.src.user && !g_src.src.page_want, "connected, it is not taken for it either (user %d, want %d)", g_src.src.user, g_src.src.page_want);
    // The user connects a known pair whose own call was taken a moment before.
    bonds(true, true);
    duo_boot(true);
    ctl.link_us = 700000;
    g_hd.present = true;
    knock(&g_hd);
    run_ms(50);
    CHECK(ctl.accepts == 1 && !g_src.connected && bt_src_connect(&g_src, k_hp, false), "their call is taken; now the user connects them");
    run_ms(800u + g_tick / 1000u);
    CHECK(g_src.connected && g_src.src.user, "the link that comes is the user's (connected %d, user %d)", g_src.connected, g_src.src.user);
    // A call that is refused is nobody's link on its way.
    bonds(true, false);
    duo_reset(true);
    phones_away(1);
    run_ms(1000);
    bt_host_set_scan(&g_src, 0);
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user connects headphones");
    uint8_t e[10] = { 0 };
    memcpy(e, k_hp, 6);
    e[9] = 0x01;
    evt(0x04, e, 10);
    CHECK(g_src.src.page_want && !g_src.src.coming_at && !g_src.src.user, "their call is refused: the user's own still has to go out (want %d)", g_src.src.page_want);
    // Taken, and nothing comes of it.
    bt_host_set_scan(&g_src, BT_SCAN_PAGE);
    evt(0x04, e, 10);
    CHECK(g_src.src.coming_at, "taken: their link is on its way");
    conn_complete(k_hp, 0x10, 0);
    CHECK(!g_src.src.coming_at, "until its failure is reported");
    ctl.link_us = 0;
    // A restart forgets what was out.
    bonds(true, true);
    duo_reset(true);
    phones_away(1);
    run_ms(1000);
    CHECK(g_duo.out_id[0], "a call is out and timed");
    ctl_restart();
    CHECK(!g_duo.out_id[0] && !g_duo.out_id[1], "after a restart none is");
}

// The end of a call, or of a search, never reaches the host. The other host is not held for good.
static void t_lost_end(int v) {
    static const char *const what[4] = { "the phone host's call", "the headphone host's call", "a search", "a call being withdrawn" };
    bonds(true, true);
    duo_reset(true);
    phones_away(2);
    if (v == 1 || v == 2) g_bp.page = false;
    run_ms(1000);
    if (v == 2) {
        run_ms(4000);
        CHECK(bt_src_scan(&g_src, 2), "the user searches");
        run_ms(600);
    }
    CHECK(v == 2 ? g_src.src.scanning : ctl.page_open, "%s is out (%s)", what[v], calls_made());
    if (v == 3) ctl.mute_end = true;
    else ctl.page_at = ctl.inq_at = 0, ctl.page_open = false;   // over for the controller, and nobody is told
    int n = ctl.n_calls;
    if (v == 3) {   // the input is no longer reachable: its round is over, its call withdrawn, and nobody says so
        bt_host_set_scan(&g_sink, 0);
        CHECK(BT_INI_PH(g_sink.ini) == BT_INI_CANCEL, "the call is being withdrawn (ini %02X)", g_sink.ini);
        run_ms(9000);
        CHECK(ctl.n_calls == n && !g_duo.lost, "%s: for a while nobody else calls (%s)", what[v], calls_made());
        run_ms(8000);
        CHECK(g_duo.lost == 1 && !g_sink.ini && strstr(calls_made(), "Hh"), "%s: then the headphones are called (%s, %u lost, ini %02X)", what[v], calls_made(), g_duo.lost, g_sink.ini);
        ctl.mute_end = false;
        return;
    }
    if (v) g_bp.page = true, bt_host_set_scan(&g_sink, 0), bt_host_set_scan(&g_sink, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    run_ms(v == 2 ? 40000 : 9000);
    CHECK(ctl.n_calls == n, "%s: for a while nobody else calls (%s)", what[v], calls_made());
    run_ms(8000);
    CHECK(ctl.n_calls > n && g_duo.lost == 1, "%s: then Bluetooth goes on (%s), and it was counted (%u)", what[v], calls_made(), g_duo.lost);
    run_ms(20000);
    CHECK(strstr(calls_made(), "Pp1") && strstr(calls_made() + (v == 1 ? 3 : 0), "Hh"), "%s: and both hosts have called (%s)", what[v], calls_made());
    NO_CLASH(what[v]);
}

// Wi-Fi joins a network: nobody is called but by the user, neither the rest of a round nor a call that waited.
static void t_wifi_hold(void) {
    bonds(true, true);
    duo_reset(true);
    phones_away(3);
    run_ms(1000);
    CHECK(calls_are("Pp0") && (g_src.waited & BT_WAITED_CALL), "a round has begun, the headphones' call waits (%s)", calls_made());
    g_src.src.hold = true;
    run_ms(15000);
    CHECK(calls_are("Pp0"), "Wi-Fi joins: the call in the air was the last (%s)", calls_made());
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user connects the headphones");
    run_ms(500u + 2u * g_tick / 1000u);
    CHECK(calls_are("Pp0 Hh"), "that call goes out (%s)", calls_made());
    run_ms(8000);
    CHECK(calls_are("Pp0 Hh"), "and no other after it (%s)", calls_made());
    g_src.src.hold = false;
    run_ms(8000);
    CHECK(!strncmp(calls_made(), "Pp0 Hh Pp1 Pp2", 14), "Wi-Fi has joined: the round goes on (%s)", calls_made());
    NO_CLASH("Wi-Fi joins");
    bonds(true, true);
    duo_reset(true);
    phones_away(2);
    g_src.src.hold = true;   // as at power-on
    run_ms(6000);
    CHECK(!ctl.n_calls, "held from the start: no call (%s)", calls_made());
    g_src.src.hold = false;
    run_ms(12000);
    CHECK(!strncmp(calls_made(), "Pp0 Pp1 Hh", 10), "then the usual order (%s)", calls_made());
    NO_CLASH("Wi-Fi joins at the start");
}

// Headphones the DSPi has forgotten call it, as they call the last device they knew. They would hold the phone's place.
static void t_sound_devices_no_phone(void) {
    static const struct { uint32_t cod; bool taken; const char *what; } k[] = {
        { 0x240404, false, "a headset" }, { 0x340408, false, "a hands-free set" }, { 0x240414, false, "a loudspeaker" }, { 0x240418, false, "headphones" },
        { 0x240428, false, "a hi-fi set" }, { 0x24041C, true, "a portable player" }, { 0x5A020C, true, "a phone" }, { 0x5A0204, true, "a cordless or simple phone" },
        { 0x2A010C, true, "a laptop" }, { 0x1A0114, true, "a tablet" }, { 0x08043C, true, "a television" }, { 0x1000000, true, "a device without a class" },
    };
    for (unsigned i = 0; i < sizeof k / sizeof *k; i++) {
        bonds(false, false);
        duo_boot(true);
        g_ph.present = true;
        g_ph.cod = k[i].cod;
        knock(&g_ph);
        run_ms(300);
        CHECK(g_sink.connected == k[i].taken && ctl.rejects == !k[i].taken && !g_src.connected, "%s calls: %s (connected %d, %d refused)", k[i].what,
              k[i].taken ? "taken" : "refused", g_sink.connected, ctl.rejects);
    }
}

// A round of eight phones is one call after another for 26 s. No call in it is taken for a lost one.
static void t_long_round(void) {
    bonds(true, true);
    duo_reset(true);
    phones_away(7);
    run_ms(23500);
    CHECK(!strncmp(calls_made(), "Pp0 Pp1 Pp2 Pp3 Pp4 Pp5 Pp6", 27), "seven phones, each called for its whole 3.2 s (%s)", calls_made());
    CHECK(!g_duo.lost && ctl.calls[6].at - ctl.calls[0].at >= 6u * 3200000u, "none was cut short");
    NO_CLASH("a long round");
}

// The store's list of headphones and the headphone host's own pairing disagree: what the headphone host calls
// and what it is connected to is still its own.
static void t_store_disagrees(void) {
    bonds(true, true);
    g_store_blind = true;
    duo_reset(true);
    hp_present(true);
    run_ms(700);
    g_store_blind = false;
    CHECK(g_src.connected && g_src.encrypted && g_src.av.state == BT_AV_STREAMING, "the headphone host's call reaches its headphones (state %d)",
          g_src.av.state);
    CHECK(!g_sink.connected && !g_sink.n[BT_N_CONNS] && !g_sink.n[BT_N_KEY_FOUND] && !g_sink.n[BT_N_KEY_MISSING],
          "and nothing of it the phone host (%u links, %u key requests)", g_sink.n[BT_N_CONNS],
          (unsigned)(g_sink.n[BT_N_KEY_FOUND] + g_sink.n[BT_N_KEY_MISSING]));
}

// The phone host's call to its phone is in the air when the user picks that phone as headphones: the call's
// end is still the phone host's.
static void t_call_out_then_picked(void) {
    bonds(true, false);
    g_bp.page = true;
    duo_reset(true);
    g_ph.quiet = true;
    run_ms(200);
    CHECK(BT_INI_PH(g_sink.ini) == BT_INI_PAGE && g_ph.paged, "the phone host calls its phone");
    CHECK(bt_src_connect(&g_src, k_phone, false), "the user picks that phone as headphones");
    g_ph.present = true;
    link_up(&g_ph);   // the phone answers the call
    CHECK(g_sink.connected && g_sink.handle == g_ph.handle && !g_src.connected, "its answer is the phone host's link");
    run_ms(300);
    CHECK(g_sink.connected && !g_src.connected && !g_src.ini, "and stays it; the user's call to it ends (ini %02X)", g_src.ini);
}

// With the Bluetooth input off the phone host is there to set the controller up, no more: a pairing request
// for a device nobody is connecting (it reaches the phone host, as everything unknown does) is refused. With
// the input on it is answered as a sink answers it alone.
static void t_input_off_pairs_nobody(void) {
    bonds(false, false);
    duo_boot(false);
    evt(0x31, k_other, 6);
    run_ms(5);
    CHECK(sent_op(0x0434) == 1 && !sent_op(0x042B) && !g_bp.news && !g_bs.news, "input off: refused, nothing stored (%d refusals, %d replies, %d)",
          sent_op(0x0434), sent_op(0x042B), g_bp.news);
    for (int i = 0; i < ctl.n_ops; i++)
        if (ctl.ops[i] == 0x0434) CHECK(ctl.who[i] == BT_DUO_PHONE, "by the phone host (%u)", ctl.who[i]);
    duo_boot(true);
    evt(0x31, k_other, 6);
    run_ms(5);
    CHECK(sent_op(0x042B) == 1 && !sent_op(0x0434), "input on: answered as a sink does alone (%d replies, %d refusals)", sent_op(0x042B), sent_op(0x0434));
}

// The controller starts over, as after a fault: bt_ctl.c starts both hosts anew.
static void ctl_restart(void) {
    link_clear(&g_ph);
    link_clear(&g_hd);
    memset(&ctl, 0, sizeof ctl);
    ctl.next_handle = 0x000B;   // its handles start over: the old values come again
    bt_duo_start(&g_duo, BT_SCAN_INQUIRY | BT_SCAN_PAGE, 1021, ACL_SLOTS, 251, 8);
}

// ---- links that take their time ----
static int op_who(uint16_t op) {   // whose the last command op was (BT_DUO_*), -1: never sent
    for (int i = ctl.n_ops - 1; i >= 0; i--)
        if (ctl.ops[i] == op) return ctl.who[i];
    return -1;
}
// Runs to ms milliseconds after a tick of the hosts (run_ms() ticks every 100 ms), so that a test can say
// what falls between two ticks.
static void after_tick(uint32_t ms) {
    for (int i = 0; i < 1000 && g_now % 100000u / 1000u != ms; i++) run_ms(1);
}

// New headphones call back while the user is connecting them, the headphone host takes their call, and the
// link comes 300 ms later, after two ticks: it is the headphone host's, whatever the hosts did meanwhile.
// v 0: the user's own call had just failed, input on; 1: the same, input off; 2: they call while the user's
// call is in the air and the phone plays; 3: as 2, and the controller reports the withdrawn call 100 ms after
// it took the accept.
static void t_accept_late(int v) {
    static const char *const what[4] = { "input on", "input off", "the phone plays", "withdrawn late" };
    bonds(true, false);
    duo_boot(v != 1);
    if (v >= 2) {
        phone_connects();
        phone_plays(300);
        g_hd.quiet = true;   // the user's call to them stays in the air
    }
    ctl.link_us = 300000;
    ctl.fail_us = v == 3 ? 100000 : 0;
    after_tick(10);
    int pages = ctl.pages, acc = ctl.accepts;
    CHECK(bt_src_connect(&g_src, k_hp, false), "%s: the user connects new headphones", what[v]);
    after_tick(1);   // the tick has sent the call
    run_ms(4);
    if (v >= 2) CHECK(BT_INI_PH(g_src.ini) == BT_INI_PAGE && (g_src.ini & BT_INI_SENT) && g_hd.paged, "%s: the call is in the air (ini %02X)", what[v], g_src.ini);
    else CHECK(ctl.pages == pages + 1 && !g_src.ini && g_src.src.user, "%s: nobody answers the call (ini %02X)", what[v], g_src.ini);
    g_hd.present = true;
    knock(&g_hd);   // they call back
    run_ms(10);
    CHECK(ctl.accepts == acc + 1 && op_who(0x0409) == BT_DUO_HP && !ctl.rejects && !g_hd.up, "%s: the headphone host takes their call (%d accepts, by %d)",
          what[v], ctl.accepts - acc, op_who(0x0409));
    if (v >= 2) CHECK(sent_op(0x0408) == 1 && (v == 2 ? !g_src.ini : BT_INI_PH(g_src.ini) == BT_INI_CANCEL), "%s: its own call is withdrawn (ini %02X)", what[v], g_src.ini);
    int disc = sent_op(0x0406);
    uint16_t conns = g_sink.n[BT_N_CONNS];
    for (int i = 0; i < 600 && !g_hd.up; i++) run_ms(1);   // two ticks pass before the link is there
    CHECK(!g_src.ini && g_src.src.user, "%s: the headphone host calls nobody when it comes, and the link stays the user's (ini %02X)", what[v], g_src.ini);
    CHECK(g_hd.up && g_src.connected && g_src.handle == g_hd.handle && !memcmp(g_src.peer, k_hp, 6), "%s: the link that comes of it is the headphone host's",
          what[v]);
    CHECK(g_sink.n[BT_N_CONNS] == conns && (v >= 2 ? g_sink.connected && g_sink.handle == g_ph.handle : !g_sink.connected),
          "%s: and nothing of it the phone host's", what[v]);
    run_ms(2);
    CHECK(sent_op(0x0406) == disc, "%s: nobody ends it (%d)", what[v], sent_op(0x0406) - disc);
    if (v >= 2) still_playing(500, "headphones accepted late", true, false);
}

// A call a host accepted is remembered until its link has come, no longer: the phone, connected and gone again,
// is then picked as headphones, and the link of the headphone host's call to it is the headphone host's.
// And a controller restart forgets a call that was accepted.
static void t_call_forgotten(void) {
    bonds(true, false);
    duo_boot(true);
    phone_connects();
    CHECK(op_who(0x0409) == BT_DUO_PHONE && !g_duo.acc_on, "the phone host accepted the phone; with the link the call is over");
    // A link that exists decides before a call that was only accepted. No controller makes a link beside a call
    // it still holds for the same device, so the state is set by hand: the order is the rule's own.
    memcpy(g_duo.acc[1], k_phone, 6);
    g_duo.acc_on = 2;
    uint16_t kf = g_sink.n[BT_N_KEY_FOUND], sm = g_src.n[BT_N_KEY_MISSING];
    evt(0x17, k_phone, 6);
    CHECK(g_sink.n[BT_N_KEY_FOUND] == kf + 1 && g_src.n[BT_N_KEY_MISSING] == sm, "the connected phone's key request is the phone host's, whoever accepted a call");
    g_duo.acc_on = 0;
    run_ms(5);
    g_ph.want = false;
    peer_drops(&g_ph, 0x13);
    run_ms(50);
    CHECK(!g_sink.connected && !g_src.connected, "the phone has gone");
    uint16_t conns = g_sink.n[BT_N_CONNS];
    CHECK(bt_src_connect(&g_src, k_phone, false), "the user picks it as headphones");
    for (int i = 0; i < 300 && !g_ph.up; i++) run_ms(1);
    CHECK(g_ph.up && g_src.connected && g_src.handle == g_ph.handle && !g_sink.connected && g_sink.n[BT_N_CONNS] == conns,
          "the link of the headphone host's call is the headphone host's");
    bonds(true, false);
    duo_boot(true);
    ctl.link_us = 300000;
    g_ph.present = true;
    knock(&g_ph);
    run_ms(10);
    CHECK(g_duo.acc_on == 1 && !g_ph.up, "a call is accepted and its link not there yet");
    ctl_restart();
    CHECK(!g_duo.acc_on, "a controller restart forgets it");
}

// The user picks the connected phone as headphones and the controller takes the call, to say "that link
// exists" only in a Connection Complete 300 ms later: that is the call's end, so the call ends, and until then
// the phone's events stay the phone host's.
static void t_exists_late(void) {
    bonds(true, false);
    duo_boot(true);
    phone_connects();
    phone_plays(300);
    ctl.exists_late = true;
    ctl.fail_us = 300000;
    after_tick(10);
    CHECK(bt_src_connect(&g_src, k_phone, false), "the connect is taken");
    after_tick(1);
    run_ms(4);
    CHECK(BT_INI_PH(g_src.ini) == BT_INI_PAGE && (g_src.ini & BT_INI_SENT) && !g_src.waiting && g_duo.owner == BT_DUO_NONE,
          "the call is out and the controller took it (ini %02X)", g_src.ini);
    uint16_t kf = g_sink.n[BT_N_KEY_FOUND], sf = g_src.n[BT_N_KEY_FOUND], sm = g_src.n[BT_N_KEY_MISSING];
    evt(0x17, k_phone, 6);   // the phone authenticates its link again
    CHECK(g_sink.n[BT_N_KEY_FOUND] == kf + 1 && g_src.n[BT_N_KEY_FOUND] == sf && g_src.n[BT_N_KEY_MISSING] == sm,
          "while the call is out the phone's key request still reaches the phone host");
    run_ms(600);
    CHECK(!g_src.connected && !g_src.ini && !g_src.src.user, "the late refusal ends the call (ini %02X, user %d)", g_src.ini, g_src.src.user);
    CHECK(g_sink.connected && g_sink.handle == g_ph.handle, "the phone's link is untouched");
    still_playing(500, "picked as headphones, refused late", true, false);
    ctl.exists_late = false;
    ctl.fail_us = 0;
    hp_present(true);
    CHECK(bt_src_connect(&g_src, k_hp, false), "real headphones can be connected afterwards");
    run_ms(1500);
    CHECK(g_src.connected && g_src.encrypted && g_src.av.state == BT_AV_STREAMING && g_bs.news == 1, "and are (state %d)", g_src.av.state);
}

// The phone host has accepted its phone's call and the link is not there yet when the user picks that phone as
// headphones: the link is still the phone host's. v 0: the pick is only wished when the link comes; 1: the
// headphone host's own call to it is out (a controller that refuses it late), and its refusal ends that call.
static void t_accept_then_picked(int v) {
    bonds(true, false);
    duo_boot(true);
    ctl.link_us = 300000;
    ctl.exists_late = v == 1;
    ctl.fail_us = v == 1 ? 300000 : 0;
    after_tick(50);
    g_ph.present = true;
    knock(&g_ph);
    run_ms(10);
    CHECK(ctl.accepts == 1 && op_who(0x0409) == BT_DUO_PHONE && !g_ph.up, "%d: the phone host takes the phone's call (%d accepts)", v, ctl.accepts);
    after_tick(v == 1 ? 50 : 20);   // v 1: before the tick that sends the call
    if (v == 0) run_ms(200);        // v 0: after the last tick before the link
    CHECK(!g_ph.up && bt_src_connect(&g_src, k_phone, false), "%d: the user picks that phone as headphones", v);
    for (int i = 0; i < 600 && !g_ph.up; i++) run_ms(1);
    if (v == 1) CHECK(BT_INI_PH(g_src.ini) == BT_INI_PAGE && (g_src.ini & BT_INI_SENT), "%d: the headphone host's call to it is out (ini %02X)", v, g_src.ini);
    else CHECK(g_src.src.page_want && !g_src.ini, "%d: the headphone host's call is only wished", v);
    CHECK(g_ph.up && g_sink.connected && g_sink.handle == g_ph.handle && !g_src.connected, "%d: the link is the phone host's", v);
    run_ms(800);
    CHECK(g_sink.connected && g_sink.encrypted && !g_src.connected && !g_src.ini && !g_src.src.user, "%d: and stays it; the user's call ends (ini %02X)", v,
          g_src.ini);
    CHECK(!sent_op(0x0406), "%d: nobody ends the phone's link", v);
}

// The phone host withdraws its call to its phone for another caller, and before the controller says so the
// user picks that phone as headphones: the withdrawn call's end is still the phone host's.
static void t_cancel_then_picked(void) {
    bonds(true, false);
    g_bp.page = true;
    duo_reset(true);
    g_ph.quiet = true;
    run_ms(200);
    CHECK(BT_INI_PH(g_sink.ini) == BT_INI_PAGE && (g_sink.ini & BT_INI_SENT) && g_ph.paged, "the phone host calls its phone");
    ctl.fail_us = 50000;
    after_tick(10);
    uint8_t e[10] = { 0 };
    memcpy(e, k_other, 6);
    e[9] = 1;
    evt(0x04, e, 10);   // another phone calls
    run_ms(10);
    CHECK(BT_INI_PH(g_sink.ini) == BT_INI_CANCEL && sent_op(0x0408) == 1 && ctl.accepts == 1, "it withdraws its call and takes theirs (ini %02X)", g_sink.ini);
    CHECK(bt_src_connect(&g_src, k_phone, false), "the user picks the phone that was being called as headphones");
    run_ms(70);   // the controller reports the call withdrawn; no tick yet
    CHECK(!g_sink.ini && g_src.src.page_want, "the withdrawn call's end reaches the phone host (ini %02X)", g_sink.ini);
}

// With the input off the phone host takes no link either: one it is shown, which nobody accepted or called
// for, is ended. With the input on it is taken as a sink takes it alone.
static void t_input_off_takes_no_link(void) {
    bonds(false, false);
    duo_boot(false);
    conn_complete(k_other, 0, 0x0042);
    run_ms(5);
    CHECK(!g_sink.connected && !g_src.connected && !g_sink.n[BT_N_CONNS], "input off: a link nobody asked for is not taken");
    CHECK(sent_op(0x0406) == 1 && op_who(0x0406) == BT_DUO_PHONE, "and is ended (%d)", sent_op(0x0406));
    duo_boot(true);
    conn_complete(k_other, 0, 0x0042);
    run_ms(5);
    CHECK(g_sink.connected && g_sink.handle == 0x0042 && !sent_op(0x0406), "input on: taken, as a sink alone takes it");
}

// What the link's check interval reads (bt_ctl.c rx_gap()), with two hosts: either host's link, stream and
// debt count, and so do a command out and a controller that takes none.
static void t_ring_inputs(void) {
    bonds(true, true);
    duo_boot(true);
    run_ms(300);
    CHECK(g_duo.owner == BT_DUO_NONE && !bt_duo_linked(&g_duo) && !bt_duo_streaming(&g_duo) && !bt_duo_owes(&g_duo),
          "nobody connected: no link, no stream, nothing owed");
    hp_present(true);
    run_ms(11000);
    CHECK(g_src.av.state == BT_AV_STREAMING && !g_sink.connected && bt_duo_linked(&g_duo) && bt_duo_streaming(&g_duo),
          "the headphones alone: their link and their stream count");
    CHECK(!bt_duo_owes(&g_duo), "nothing owed while they take their packets");
    g_hd.hold = true;   // they take no more packets
    for (int i = 0; i < 4; i++) peer_sig(&g_hd, 0x08, (uint8_t)(0x60 + i), NULL, 0);   // and ask four echoes
    run_ms(5);
    CHECK(g_src.aclq_len && !g_src.acl_credits && g_duo.owner == BT_DUO_NONE && g_duo.credits, "the headphone host has packets and no slot (%u bytes, %u slots)",
          g_src.aclq_len, g_src.acl_credits);
    CHECK(bt_duo_owes(&g_duo), "that is owed");
    g_hd.hold = false;
    run_ms(5);
    CHECK(!g_src.aclq_len && !bt_duo_owes(&g_duo), "taken: nothing owed");
    ctl.mute_cmd = true;
    bt_host_cmd(&g_src, 0x0C14, NULL, 0);
    run_ms(2);
    CHECK(g_duo.owner == BT_DUO_HP && bt_duo_owes(&g_duo), "the headphone host's command out is owed");
    ctl.mute_cmd = false;
    run_ms(2);
    CHECK(g_duo.owner == BT_DUO_NONE && !bt_duo_owes(&g_duo), "answered: nothing owed");
    uint8_t z[3] = { 0, 0, 0 };   // a Command Complete for no command: the controller takes none now
    evt(HCI_EVT_CMD_COMPLETE, z, 3);
    CHECK(g_duo.owner == BT_DUO_NONE && !g_duo.credits && bt_duo_owes(&g_duo), "a controller that takes no command: owed");
    z[0] = 1;
    evt(HCI_EVT_CMD_COMPLETE, z, 3);
    CHECK(!bt_duo_owes(&g_duo), "it takes one again: nothing owed");

    bonds(true, false);
    duo_boot(true);
    phone_connects();
    CHECK(!g_src.connected && bt_duo_linked(&g_duo) && bt_duo_streaming(&g_duo), "the phone alone: its link and its stream count");
    CHECK(!bt_duo_owes(&g_duo), "nothing owed while it takes its packets");
    g_ph.hold = true;
    for (int i = 0; i < 4; i++) peer_sig(&g_ph, 0x08, (uint8_t)(0x60 + i), NULL, 0);
    run_ms(5);
    CHECK(g_sink.aclq_len && !g_sink.acl_credits && g_duo.owner == BT_DUO_NONE && bt_duo_owes(&g_duo), "the phone host's packets without a slot are owed (%u bytes)",
          g_sink.aclq_len);
    g_ph.hold = false;
    run_ms(5);
    CHECK(!bt_duo_owes(&g_duo), "taken: nothing owed");
    ctl.mute_cmd = true;
    bt_host_cmd(&g_sink, 0x0C14, NULL, 0);
    run_ms(2);
    CHECK(g_duo.owner == BT_DUO_PHONE && bt_duo_owes(&g_duo), "the phone host's command out is owed");
    ctl.mute_cmd = false;
    run_ms(2);
    CHECK(!bt_duo_owes(&g_duo), "answered: nothing owed");
}

// ---- one call or search at a time ----
// The calls and searches the controller took so far, in order: who started it (P the phone host, H the headphone
// host), then what it was (p0 to p7 a stored phone, h the headphones, o another device, s a search).
static const char *calls_made(void) {
    static char b[400];
    char *o = b;
    for (int i = 0; i < ctl.n_calls; i++) {
        const uint8_t *a = ctl.calls[i].a;
        if (i) *o++ = ' ';
        *o++ = ctl.calls[i].who == BT_DUO_PHONE ? 'P' : ctl.calls[i].who == BT_DUO_HP ? 'H' : '?';
        if (a[0] == 0xFF && a[1] == 0xFF) *o++ = 's';
        else if (!memcmp(a, k_hp, 6)) *o++ = 'h';
        else if (!memcmp(a + 1, k_phone + 1, 5) && (uint8_t)(a[0] - k_phone[0]) < 8u) *o++ = 'p', *o++ = (char)('0' + (uint8_t)(a[0] - k_phone[0]));
        else *o++ = 'o';
    }
    *o = 0;
    return b;
}
static bool calls_are(const char *want) { return !strcmp(calls_made(), want); }
// Stored phones the round calls, all away, each call open for 3.2 s as the controller is set up to keep it.
static void phones_away(int n) {
    g_bp.have = g_bp.page = true;
    g_bp.n = n;
    ctl.page_us = 3200000;
}

// Both hosts want to call at the same moment, at the start: the phone host's round goes first, the headphones are
// called when it is through, and they connect.
static void t_both_call(void) {
    bonds(true, true);
    duo_reset(true);
    phones_away(1);
    g_hd.present = true;   // switched on and in range; they do not call us
    run_ms(200);
    CHECK(calls_are("Pp0"), "the phone host calls first (%s)", calls_made());
    CHECK((g_src.waited & BT_WAITED_CALL) && g_src.call_waits == 1 && BT_INI_PH(g_src.ini) == BT_INI_PAGE && !(g_src.ini & BT_INI_SENT),
          "the headphone host's call waits its turn, counted once (waited %u, %u waits, ini %02X)", g_src.waited, g_src.call_waits, g_src.ini);
    run_ms(2900);
    CHECK(calls_are("Pp0") && g_src.call_waits == 1 && !g_src.connected, "and still waits 3.1 s later (%s, %u waits)", calls_made(), g_src.call_waits);
    run_ms(200u + g_tick / 1000u);
    CHECK(calls_are("Pp0 Hh"), "the phone did not answer: now the headphones are called (%s)", calls_made());
    CHECK(ctl.calls[1].at - ctl.page_end < g_tick + 300000u && !g_src.waited, "within a tick of the first call's end (waited %u)", g_src.waited);
    run_ms(600);
    CHECK(g_src.connected && g_src.av.state == BT_AV_STREAMING, "and they connect (stream state %d)", g_src.av.state);
    NO_CLASH("both call at the start");
}

// The regular call to the headphones waits for the whole round, not only for the call in the air, and goes out at
// the headphone host's tick: the controller says nothing to that host when the other's call ends.
static void t_round_before_hp(void) {
    bonds(true, true);
    duo_reset(true);
    phones_away(3);
    run_ms(9500);
    CHECK(calls_are("Pp0 Pp1 Pp2"), "the round's three phones, one after the other (%s)", calls_made());
    CHECK(ctl.page_open && g_src.call_waits == 1, "the third call is out, the headphone host has waited all along (%u waits)", g_src.call_waits);
    run_ms(200u + 2u * g_tick / 1000u);
    CHECK(calls_are("Pp0 Pp1 Pp2 Hh"), "then the headphones (%s)", calls_made());
    uint32_t end3 = ctl.calls[2].at + 3200000u, at = ctl.n_calls > 3 ? ctl.calls[3].at : 0;
    CHECK(at - end3 <= g_tick + 400u && at % g_tick < 600u, "at the headphone host's next tick, not before and not later (%u us after the round, %u us into the tick period)",
          at - end3, at % g_tick);
    NO_CLASH("round, then headphones");
}

// The user's action goes before the rest of the phone's round, but not into a call that is in the air.
static void t_user_first(void) {
    bonds(true, false);
    duo_reset(true);
    phones_away(3);
    run_ms(1000);
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user connects headphones (they are away) during the round's first call");
    run_ms(300);
    CHECK(calls_are("Pp0") && (g_src.waited & BT_WAITED_USER) && g_src.src.page_want, "it waits for the call in the air (%s, waited %u)", calls_made(), g_src.waited);
    run_ms(2100);
    CHECK(calls_are("Pp0 Hh") && !(g_src.waited & BT_WAITED_USER), "and is next, before the round's second phone: it waits no longer (%s, waited %u)", calls_made(), g_src.waited);
    CHECK((g_sink.waited & BT_WAITED_CALL) && g_sink.call_waits == 1, "the phone host's round waits (waited %u, %u waits)", g_sink.waited, g_sink.call_waits);
    run_ms(7000);
    CHECK(!strncmp(calls_made(), "Pp0 Hh Pp1 Pp2", 14), "the round goes on after the user's call (%s)", calls_made());
    CHECK(g_src.call_waits == 1 && !(g_src.waited & BT_WAITED_USER), "the user's call waited once (%u)", g_src.call_waits);
    NO_CLASH("the user's call in a round");
    // The same with the headphones there: they are connected before the round's second phone is called.
    bonds(true, false);
    duo_reset(true);
    phones_away(3);
    g_hd.present = true;
    run_ms(1000);
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user connects headphones that are there");
    run_ms(2400);
    CHECK(!strncmp(calls_made(), "Pp0 Hh", 6) && g_src.connected, "they are called next and connect (%s)", calls_made());
    NO_CLASH("the user's call in a round, answered");
}

// A search is the radio's as a call is: it waits for a call in the air, and the round's next call waits for it.
static void t_search_waits(void) {
    bonds(true, false);
    duo_reset(true);
    phones_away(2);
    run_ms(1000);
    CHECK(bt_src_scan(&g_src, 2), "the user searches during the round's first call");
    run_ms(300);
    CHECK(calls_are("Pp0") && !g_src.src.scanning && g_src.src.scan_want == 2 && (g_src.waited & BT_WAITED_USER), "the search waits (%s)", calls_made());
    run_ms(2100);
    CHECK(calls_are("Pp0 Hs") && g_src.src.scanning, "and starts when the call has ended (%s)", calls_made());
    run_ms(2400);
    CHECK(calls_are("Pp0 Hs") && (g_sink.waited & BT_WAITED_CALL), "the round's second call waits for the search (%s)", calls_made());
    run_ms(400);
    CHECK(calls_are("Pp0 Hs Pp1") && !g_src.src.scanning, "and goes when the search is over (%s)", calls_made());
    NO_CLASH("a search in a round");
    // A search is running when Bluetooth becomes reachable: the round's first call waits for it.
    run_ms(15000);
    bt_host_set_scan(&g_sink, 0);
    run_ms(200);
    int n = ctl.n_calls;
    CHECK(bt_src_scan(&g_src, 2), "the user searches again");
    run_ms(300);
    CHECK(g_src.src.scanning && ctl.n_calls == n + 1, "the search runs");
    bt_host_set_scan(&g_sink, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    run_ms(300);
    CHECK(ctl.n_calls == n + 1 && (g_sink.waited & BT_WAITED_CALL), "reachable again: the round waits for the search (%s)", calls_made());
    run_ms(2500);
    CHECK(ctl.n_calls >= n + 2 && ctl.calls[n + 1].who == BT_DUO_PHONE, "and starts after it (%s)", calls_made());
    NO_CLASH("a round started during a search");
}

// A host that waits to call a device is not calling it. The headphone host waits (its last call was to the very
// device the phone host is calling now); the device answers: the link is the phone host's.
static void t_waiting_is_not_calling(void) {
    bonds(true, false);
    g_bp.page = true;
    duo_reset(true);
    g_ph.quiet = true;
    run_ms(200);
    CHECK(calls_are("Pp0") && ctl.page_open, "the phone host's call to the phone is out");
    g_src.ini = BT_INI(BT_INI_PAGE, 0);   // as bt_host_call() leaves it when its turn has not come
    memcpy(g_src.peer, k_phone, 6);
    g_ph.quiet = g_ph.paged = false;
    g_ph.present = true;
    link_up(&g_ph);
    CHECK(g_sink.connected && !g_src.connected, "the phone answers: the link is the phone host's (%d %d)", g_sink.connected, g_src.connected);
    run_ms(300);
    CHECK(g_sink.connected && !g_src.connected && !ctl.rejects && sent_op(0x0406) == 0, "nobody ends it");
    NO_CLASH("a waiting host and the other's link");
}

// The controller restarts while one host's call waits behind the other's: nothing of the wait is left, and both
// call again, one after the other.
static void t_restart_while_waiting(void) {
    bonds(true, true);
    duo_reset(true);
    phones_away(1);
    run_ms(500);
    CHECK(calls_are("Pp0") && (g_src.waited & BT_WAITED_CALL), "the headphone host waits behind the phone host's call");
    ctl_restart();
    phones_away(1);
    CHECK(!g_src.waited && !g_sink.waited && !g_src.ini, "the controller restarts: no wait is left (%u %u)", g_src.waited, g_sink.waited);
    run_ms(500);
    CHECK(calls_are("Pp0") && (g_src.waited & BT_WAITED_CALL), "the phone host calls again, the headphone host waits again (%s)", calls_made());
    run_ms(3200);
    CHECK(calls_are("Pp0 Hh") && !g_src.waited, "and has its turn (%s)", calls_made());
    NO_CLASH("a restart while a call waits");
}


// ---- who is called while the other side plays ----
static int hp_calls(void) {
    int n = 0;
    for (int i = 0; i < ctl.n_calls; i++) n += !memcmp(ctl.calls[i].a, k_hp, 6);
    return n;
}

static void ph_pause(bool on) {
    static const uint8_t seid[1] = { 1 << 2 };
    if (on) g_ph.streaming = false;
    ph_av(on ? 9 : 7, seid, 1);   // Suspend, Start
}

// A call takes the radio for 3.2 s and about half of a playing phone's packets with it (measured on the board: 50 lost
// a call). Headphones that stay away are called every 10 s at first; while a phone plays to the DSPi, 30 s apart and
// only until two calls went unanswered. The phone's next pause, the user, or their own call brings them back.
static void t_hp_called_slowly(void) {
    bonds(true, true);
    duo_reset(true);
    ctl.page_us = 3200000;
    run_ms(100000);
    int fast = hp_calls();
    CHECK(fast >= 6 && fast <= 8, "nothing plays: headphones that stay away are called %d times in 100 s", fast);
    NO_CLASH("calls to absent headphones");
    phone_connects();
    g_ph.playing = true;
    run_ms(3500);   // a call that was out ends
    fast = hp_calls();
    run_ms(200000);
    CHECK(hp_calls() == fast, "already away before the phone played: not called while it plays (%d calls)", hp_calls() - fast);

    bonds(true, true);
    duo_reset(true);
    ctl.page_us = 3200000;
    run_ms(200);
    phone_connects();
    g_ph.playing = true;
    uint32_t sent = g_ph.sent_frames, got = g_pm.frames;
    run_ms(300000);
    int slow = hp_calls();
    CHECK(slow == 2, "a phone plays: they are called twice, then left alone, %d times in 300 s (%s)", slow, calls_made());
    for (int i = 1; i < ctl.n_calls; i++)
        CHECK(ctl.calls[i].at - ctl.calls[i - 1].at >= 3200000u + 30000000u, "call %d comes %u ms after the one before: 30 s after its end at the least", i,
              (ctl.calls[i].at - ctl.calls[i - 1].at) / 1000u);
    CHECK(g_pm.frames - got == g_ph.sent_frames - sent && !g_pm.lost && sent != g_ph.sent_frames, "every frame of the phone arrived through the calls (%u of %u)",
          g_pm.frames - got, g_ph.sent_frames - sent);
    ph_pause(true);
    run_ms(500);
    CHECK(g_sink.connected && g_sink.av.state == BT_AV_OPEN && hp_calls() == slow + 1, "the phone pauses: they are called at once (%d calls, stream state %d)",
          hp_calls() - slow, g_sink.av.state);
    run_ms(3500);
    ph_pause(false);
    run_ms(500);
    CHECK(g_sink.av.state == BT_AV_STREAMING, "it plays on (stream state %d)", g_sink.av.state);
    slow = hp_calls();
    run_ms(100000);
    CHECK(hp_calls() == slow, "and they are left alone again (%d calls)", hp_calls() - slow);
    g_ph.playing = false;   // its stream stays open, without packets: a long play in little time
    run_ms(2400000);
    CHECK(hp_calls() == slow, "nor in 40 minutes (%d calls)", hp_calls() - slow);
    ph_pause(true);
    run_ms(500);
    CHECK(hp_calls() == slow + 1, "a pause after those 40 minutes: called at once (%d calls)", hp_calls() - slow);
    run_ms(3500);
    ph_pause(false);
    g_ph.playing = true;
    run_ms(500);
    slow = hp_calls();
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user connects them while the phone plays");
    run_ms(500);
    CHECK(hp_calls() == slow + 1, "they are called at once (%d calls)", hp_calls() - slow);
    run_ms(100000);
    CHECK(hp_calls() == slow + 2, "still away: once more, then left alone (%d calls)", hp_calls() - slow);
    g_hd.present = g_hd.want = true;   // switched on, they call us
    run_ms(3000);
    CHECK(g_src.connected && g_src.encrypted, "switched on, they connect by themselves while the phone plays");
    g_hd.present = g_hd.want = false;
    peer_drops(&g_hd, 0x08);
    slow = hp_calls();
    run_ms(200000);
    CHECK(hp_calls() == slow + 2, "out of reach after a connection: called twice again (%d calls)", hp_calls() - slow);
    NO_CLASH("calls to absent headphones while the phone plays");
}

// Bluetooth becomes reachable while the headphones are connected: the calls the phone host makes in the next 60 s.
static const char *round_beside_hp(int phones, bool hp_plays) {
    static char b[400];
    bonds(true, true);
    duo_reset(true);
    g_hd.present = true;
    g_hd.refuse_start = !hp_plays;
    g_audio = true;
    run_ms(8000);
    CHECK(g_src.connected && (g_src.av.state == BT_AV_STREAMING) == hp_plays, "the headphones are connected and %s (stream state %d)",
          hp_plays ? "play" : "do not play", g_src.av.state);
    bt_host_set_scan(&g_sink, 0);
    run_ms(200);
    ctl.n_calls = 0;
    phones_away(phones);
    bt_host_set_scan(&g_sink, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    run_ms(60000);
    if (hp_plays) still_playing(500, "through the phone host's calls", false, true);
    strcpy(b, calls_made());
    return b;
}
// Upstream calls up to eight stored phones one after the other, 26 s of calls. While the headphones play only
// the most recently used one is called, with its usual retries.
static void t_one_phone_while_hp_plays(void) {
    char one[400], eight[400];
    strcpy(one, round_beside_hp(1, true));
    strcpy(eight, round_beside_hp(8, true));
    CHECK(strlen(one) >= 3 && !strncmp(one, "Pp0", 3) && !strstr(one, "p1"), "one stored phone, headphones playing: it is called (%s)", one);
    CHECK(!strcmp(one, eight), "eight stored phones: the same calls, to the newest alone (%s)", eight);
    CHECK(!strcmp(one, round_beside_hp(1, false)) && !strcmp(one, "Pp0 Pp0 Pp0 Pp0"), "and as often as beside silent headphones: the phone host's retries stay 10 s apart (%s)", one);
    NO_CLASH("a round beside playing headphones");
    strcpy(eight, round_beside_hp(8, false));
    CHECK(!strncmp(eight, "Pp0 Pp1 Pp2 Pp3 Pp4 Pp5 Pp6 Pp7", 31), "headphones connected that do not play: all eight are called (%s)", eight);
    NO_CLASH("a round beside silent headphones");
}

// The cut is the phone host's alone: a headphone host with two stored devices calls both while the phone plays.
static void t_hp_round_whole(void) {
    bonds(true, true);
    g_bs.n = 2;
    duo_reset(true);
    ctl.page_us = 3200000;
    run_ms(8000);
    CHECK(calls_are("Hh Ho"), "two stored headphones, both away: the start's round calls both (%s)", calls_made());
    phone_connects();
    g_ph.playing = true;
    run_ms(1000);
    ctl.n_calls = 0;
    bt_host_set_scan(&g_src, 0);
    bt_host_set_scan(&g_src, BT_SCAN_INQUIRY | BT_SCAN_PAGE);   // reachable again: a round
    run_ms(8000);
    CHECK(calls_are("Hh Ho"), "the phone plays: a round of the headphone host still calls both (%s)", calls_made());
    NO_CLASH("the headphone host's round beside a playing phone");
}

// ---- the timing role ----
static int call_role(uint8_t who) {   // "the other side may take the role" of that host's last call, -1: it made none
    for (int i = ctl.n_calls - 1; i >= 0; i--)
        if (ctl.calls[i].who == who) return ctl.calls[i].role;
    return -1;
}
// What a host told to lead believes ("held") against who sets the timing on its link in truth.
static void role_true(const char *what) {
    if (g_no_lead) return;
    if (g_sink.connected && g_ph.up && g_sink.handle == g_ph.handle)
        CHECK(((g_sink.lead & BT_LEAD_HELD) != 0) == g_ph.dspi_central, "%s: what the phone host holds is the truth (lead %02X, central %d)", what, g_sink.lead, g_ph.dspi_central);
    if (g_src.connected && g_hd.up && g_src.handle == g_hd.handle)
        CHECK(((g_src.lead & BT_LEAD_HELD) != 0) == g_hd.dspi_central, "%s: what the headphone host holds is the truth (lead %02X, central %d)", what, g_src.lead, g_hd.dspi_central);
}
// While the DSPi sends to headphones it must set the timing on both links (central): measured, a phone that sets
// it costs dropouts. hp_side: the headphones' link, else the phone's. The device calls the DSPi.
static Peer *role_link(bool hp_side, uint8_t role) {
    bonds(true, true);
    duo_reset(true);
    Peer *p = hp_side ? &g_hd : &g_ph;
    p->role = role;
    g_audio = true;
    run_ms(200);
    if (hp_side) {
        g_hd.present = g_hd.want = true;
        run_ms(2000);
    } else {
        phone_connects();
        g_ph.playing = true;
        run_ms(500);
    }
    role_true(hp_side ? "headphones that call" : "a phone that calls");
    return p;
}
static void t_role(bool hp_side) {
    BtHost *h = hp_side ? &g_src : &g_sink;
    const char *who = hp_side ? "headphones" : "phone";
    // 0: the role comes with the accept.
    Peer *p = role_link(hp_side, 0);
    CHECK(h->connected && ctl.accept_role == 0x00, "%s: their call is accepted asking for the role (%u)", who, ctl.accept_role);
    CHECK(h->lead == (BT_LEAD_HELD | BT_LEAD_POLICY) && !ctl.role_asks, "%s give the role: held, nothing more asked (lead %02X, %d asks)", who, h->lead, ctl.role_asks);
    CHECK(p->policy == 0x0000 && ctl.policy_writes == 1, "%s: the link's policy is written to 0, once (%04X, %d writes)", who, p->policy, ctl.policy_writes);
    // 1: refused at the accept and at Switch Role.
    p = role_link(hp_side, 1);
    CHECK(h->connected && h->lead == (BT_LEAD_ASKED | BT_LEAD_REFUSED) && ctl.role_asks == 1, "%s refuse: asked once more, refused (lead %02X, %d asks)", who,
          h->lead, ctl.role_asks);
    CHECK(p->policy == 0xFFFF && !ctl.policy_writes && !p->dspi_central, "%s refuse: the policy stays (%04X)", who, p->policy);
    run_ms(30000);
    CHECK(h->connected && ctl.role_asks == 1 && !sent_op(0x0406), "%s refuse: the link stays, nobody asks again (%d asks)", who, ctl.role_asks);
    if (hp_side) still_playing(1000, "headphones that keep the role", false, true);
    else CHECK(g_pm.frames > 1000 && !g_pm.lost, "the phone that keeps the role plays on (%u frames)", g_pm.frames);
    // 2: given to Switch Role.
    p = role_link(hp_side, 2);
    CHECK(h->lead == (BT_LEAD_HELD | BT_LEAD_ASKED | BT_LEAD_POLICY) && ctl.role_asks == 1 && p->dspi_central, "%s give the role late (lead %02X, %d asks)", who,
          h->lead, ctl.role_asks);
    CHECK(p->policy == 0x0000 && ctl.policy_writes == 1, "%s give it late: then the policy is written (%04X)", who, p->policy);
    // 3: Switch Role is never answered.
    p = role_link(hp_side, 3);
    run_ms(30000);
    CHECK(h->connected && h->lead == BT_LEAD_ASKED && ctl.role_asks == 1 && p->policy == 0xFFFF, "%s never answer: asked once, the link stays (lead %02X, %d asks)", who,
          h->lead, ctl.role_asks);
    if (hp_side) still_playing(1000, "headphones that never answer", false, true);
    else CHECK(g_pm.frames > 1000 && !g_pm.lost, "the phone that never answers plays on (%u frames)", g_pm.frames);
    // The role is taken back before the policy write has landed: shown, and not asked for again.
    p = role_link(hp_side, 0);
    h->lead &= (uint8_t)~BT_LEAD_POLICY;   // as it is while the write is out
    role_change(p->addr, 0, 0x01);
    CHECK(!(h->lead & (BT_LEAD_HELD | BT_LEAD_POLICY)), "%s take the role back: it shows (lead %02X)", who, h->lead);
    run_ms(2000);
    CHECK(h->connected && !ctl.role_asks && !(h->lead & BT_LEAD_HELD), "%s took it back: no Switch Role follows (%d)", who, ctl.role_asks);
    // A Role Change for another device, a failed one for this, and one cut short change nothing.
    p = role_link(hp_side, 0);
    uint8_t was = h->lead, cut[7] = { 0 };
    role_change(k_other, 0, 0x01);
    role_change(p->addr, 0x21, 0x01);
    memcpy(cut + 1, p->addr, 6);
    evt(0x12, cut, 7);
    CHECK(h->lead == was && was == (BT_LEAD_HELD | BT_LEAD_POLICY), "%s: Role Changes that are not theirs, failed or cut short change nothing (lead %02X)", who, h->lead);
}

// The DSPi's own calls offer no role change, on either host, and the policy is written at once.
static void t_role_own_call(void) {
    bonds(true, true);
    g_bp.page = true;
    duo_reset(true);
    g_ph.present = true;
    run_ms(500);
    CHECK(g_sink.connected && call_role(BT_DUO_PHONE) == 0x00, "the phone host's own call offers no role change (%d)", call_role(BT_DUO_PHONE));
    CHECK(g_sink.lead == (BT_LEAD_HELD | BT_LEAD_POLICY) && g_ph.policy == 0 && !ctl.role_asks, "its link: role held, policy 0, nothing asked (lead %02X)", g_sink.lead);
    g_hd.present = true;
    run_ms(31000);   // the phone's stream is open: the headphones are called every 30 s
    CHECK(g_src.connected && call_role(BT_DUO_HP) == 0x00 && g_src.lead == (BT_LEAD_HELD | BT_LEAD_POLICY) && g_hd.policy == 0 && !ctl.role_asks,
          "the headphone host's own call likewise (lead %02X, policy %04X)", g_src.lead, g_hd.policy);
    peer_drops(&g_hd, 0x08);
    CHECK(!g_src.lead, "the link is gone: nothing of the role is kept (lead %02X)", g_src.lead);
}

// Hosts not told to lead do as upstream: a phone's call is accepted without asking for the role, and nothing is
// asked or written afterwards.
static void t_role_not_wanted(void) {
    g_no_lead = true;
    bonds(true, true);
    g_bp.page = true;
    duo_reset(true);
    g_ph.present = true;
    run_ms(500);
    CHECK(g_sink.connected && call_role(BT_DUO_PHONE) == 0x01, "the phone host's own call lets the phone take the role (%d)", call_role(BT_DUO_PHONE));
    bonds(true, true);
    duo_boot(true);
    phone_connects();
    CHECK(ctl.accept_role == 0x01 && !g_sink.lead, "a phone's call is accepted as it is (%u, lead %02X)", ctl.accept_role, g_sink.lead);
    role_change(k_phone, 0, 0x00);   // the phone hands the role over by itself
    role_change(k_hp, 0, 0x00);      // and a Role Change comes for headphones that are not connected yet
    run_ms(300);
    CHECK(!g_sink.lead && !g_src.lead && !ctl.policy_writes, "Role Changes mean nothing to them (lead %02X %02X, %d writes)", g_sink.lead, g_src.lead, ctl.policy_writes);
    g_hd.present = g_hd.want = true;
    run_ms(2000);
    CHECK(g_src.connected && ctl.accept_role == 0x00 && !g_src.lead, "the headphone host asks for the role at the accept, as a source does (%u, lead %02X)",
          ctl.accept_role, g_src.lead);
    run_ms(3000);
    CHECK(!ctl.role_asks && !ctl.policy_writes && g_ph.policy == 0xFFFF && g_hd.policy == 0xFFFF, "no Switch Role, no policy write (%d, %d)", ctl.role_asks,
          ctl.policy_writes);
    g_no_lead = false;
}


// Switch Role is at the controller when the link goes; its answer comes afterwards and says there is no such
// link. Nothing of the role may be left on a host without a link.
static void t_role_late_answer(void) {
    bonds(true, true);
    duo_reset(true);
    g_ph.role = 2;
    ctl.mute_op = 0x080B;
    run_ms(200);
    g_ph.present = g_ph.want = true;
    run_ms(300);
    CHECK(g_sink.connected && g_sink.lead == BT_LEAD_ASKED && ctl.cmd_out && rd16(ctl.cmd) == 0x080B, "Switch Role is out and unanswered (lead %02X)", g_sink.lead);
    g_ph.present = false;
    peer_drops(&g_ph, 0x08);
    CHECK(!g_sink.connected && !g_sink.lead, "the link goes: no role state (%02X)", g_sink.lead);
    ctl.mute_op = 0;
    run_ms(5);
    CHECK(ctl.role_asks == 1 && !ctl.cmd_out && !g_sink.lead, "the controller's late \"no such link\" changes nothing (lead %02X)", g_sink.lead);
}

// What the role tests above leave out.
static void t_role_more(void) {
    // The controller itself turns Switch Role down (in the command's status): a refusal like the device's own.
    Peer *p = role_link(false, 4);
    CHECK(g_sink.connected && g_sink.lead == (BT_LEAD_ASKED | BT_LEAD_REFUSED) && ctl.role_asks == 1 && p->policy == 0xFFFF,
          "Switch Role turned down by the controller: refused, asked once (lead %02X, %d asks)", g_sink.lead, ctl.role_asks);
    run_ms(5000);
    CHECK(g_sink.connected && ctl.role_asks == 1 && !ctl.policy_writes, "and left at that (%d asks, %d writes)", ctl.role_asks, ctl.policy_writes);
    // The controller refuses the policy write: the role is held, the policy is not shown as written, once is enough.
    bonds(true, true);
    duo_reset(true);
    ctl.policy_st = 0x0C;
    run_ms(200);
    phone_connects();
    run_ms(3000);
    CHECK(g_sink.lead == BT_LEAD_HELD && ctl.policy_writes == 1 && g_ph.policy == 0xFFFF, "a policy write the controller refuses: held, not written, not tried again (lead %02X, %d writes)",
          g_sink.lead, ctl.policy_writes);
    // The role is taken back while the policy write is out; the write's answer then says nothing about the role.
    bonds(true, true);
    duo_reset(true);
    ctl.mute_op = 0x080D;
    run_ms(200);
    g_ph.present = g_ph.want = true;
    run_ms(300);
    CHECK(g_sink.connected && g_sink.lead == BT_LEAD_HELD && ctl.cmd_out && rd16(ctl.cmd) == 0x080D, "the policy write is out and unanswered (lead %02X)", g_sink.lead);
    role_change(k_phone, 0, 0x01);
    ctl.mute_op = 0;
    run_ms(300);
    CHECK(g_sink.connected && !g_sink.lead && ctl.policy_writes == 1, "the role went meanwhile: the write's answer does not bring \"written\" (lead %02X)", g_sink.lead);
    // The link comes while the host's command queue is full: what is owed, Switch Role (the phone of kind 2) or the
    // policy write (kind 0), goes at a tick once there is room.
    for (int kind = 0; kind <= 2; kind += 2) {
        static const uint8_t z[13] = { 0 };
        bonds(true, true);
        duo_reset(true);
        g_ph.role = (uint8_t)kind;
        ctl.link_us = 300000;
        run_ms(200);
        g_ph.present = g_ph.want = true;
        int ms = 0, n = 0;
        for (; ms < 1000 && !g_ph.up_at; ms++) run_ms(1);
        while (n < 100 && bt_host_cmd(&g_sink, 0x0C14, z, 13)) n++;   // Read_Local_Name, answered and ignored
        while (n < 200 && bt_host_cmd(&g_sink, 0x0C14, z, 0)) n++;    // to the last byte
        g_ph.up_at = 0;
        link_made(&g_ph);   // now, with the queue full
        CHECK(g_sink.connected && g_sink.lead == (kind ? BT_LEAD_ASK : BT_LEAD_HELD | BT_LEAD_WRITE) && !ctl.role_asks && !ctl.policy_writes,
              "the link is there and the queue is full (%d commands): %s is owed (lead %02X)", n, kind ? "Switch Role" : "the policy write", g_sink.lead);
        run_ms(1500);
        CHECK(g_sink.lead == (kind ? BT_LEAD_HELD | BT_LEAD_ASKED | BT_LEAD_POLICY : BT_LEAD_HELD | BT_LEAD_POLICY) && ctl.role_asks == (kind ? 1 : 0) && ctl.policy_writes == 1,
              "it went when there was room (lead %02X, %d asks, %d writes)", g_sink.lead, ctl.role_asks, ctl.policy_writes);
    }
    // Between the accept and the link: a Role Change for another device, one to peripheral, a failed one. None is
    // the role: the link comes without it and Switch Role asks, once.
    for (int v = 0; v < 3; v++) {
        bonds(true, true);
        duo_reset(true);
        g_ph.role = 2;
        ctl.link_us = 300000;
        run_ms(200);
        g_ph.present = g_ph.want = true;
        int ms = 0;
        for (; ms < 1000 && !ctl.accepts; ms++) run_ms(1);
        CHECK(ctl.accepts == 1 && ctl.accept_role == 0x00 && !g_sink.connected, "the phone's call is accepted asking for the role, the link is not there yet (%d ms)", ms);
        if (v == 0) role_change(k_other, 0, 0x00);
        else if (v == 1) role_change(k_phone, 0, 0x01);
        else role_change(k_phone, 0x21, 0x00);
        run_ms(1500);
        CHECK(g_sink.connected && ctl.role_asks == 1 && g_sink.lead == (BT_LEAD_HELD | BT_LEAD_ASKED | BT_LEAD_POLICY),
              "%s before the link is not the role: Switch Role asks (lead %02X, %d asks)",
              v == 0 ? "a Role Change of another device" : v == 1 ? "a Role Change to peripheral" : "a failed Role Change", g_sink.lead, ctl.role_asks);
    }
}

// The phone host's command queue filled to the last byte, well away from the next tick: what the host owes then
// stays owed until the test lets time pass.
static int queue_full(BtHost *h) {
    static const uint8_t z[13] = { 0 };
    int n = 0;
    while (g_now % 100000u < 10000u || g_now % 100000u > 30000u) run_ms(1);
    while (n < 100 && bt_host_cmd(h, 0x0C14, z, 13)) n++;   // Read_Local_Name, answered and ignored
    while (n < 200 && bt_host_cmd(h, 0x0C14, z, 0)) n++;    // to the last byte
    return n;
}
// The phone calls and is accepted; its link is made by the test, with the phone host's queue full.
static void role_link_queue_full(uint8_t kind) {
    bonds(true, true);
    duo_reset(true);
    g_ph.role = kind;
    ctl.link_us = 300000;
    run_ms(200);
    g_ph.present = g_ph.want = true;
    int ms = 0;
    for (; ms < 1000 && !g_ph.up_at; ms++) run_ms(1);
    int n = queue_full(&g_sink);
    g_ph.up_at = 0;
    link_made(&g_ph);
    CHECK(g_sink.connected && g_sink.lead == (kind ? BT_LEAD_ASK : BT_LEAD_HELD | BT_LEAD_WRITE) && !ctl.role_asks && !ctl.policy_writes,
          "the link is there with the queue full (%d commands): %s is owed (lead %02X)", n, kind ? "Switch Role" : "the policy write", g_sink.lead);
}

// A role reported for a call that never became a link is not the next link's role.
static void t_role_stale(void) {
    for (int v = 0; v < 2; v++) {
        const char *how = v ? "the failed link is never reported" : "the link fails";
        bonds(true, true);
        duo_reset(true);
        g_ph.role = 0;
        ctl.link_us = 300000;
        run_ms(200);
        g_ph.present = g_ph.want = true;
        int ms = 0;
        for (; ms < 1000 && !ctl.accepts; ms++) run_ms(1);
        CHECK(ctl.accepts == 1 && !g_sink.connected, "%s: the phone's call is accepted (%d ms)", how, ms);
        g_ph.want = false;
        role_change(k_phone, 0, 0x00);   // the role changes while the link is made
        g_ph.up_at = 0, g_ph.knocking = false, g_ph.acc = false;
        if (!v) conn_complete(k_phone, 0x08, 0);   // and the link never comes (connection timeout)
        run_ms(500);
        CHECK(!g_sink.connected && (v || !g_sink.lead), "%s: no link, and no role kept for one (lead %02X)", how, g_sink.lead);
        g_ph.role = 2;   // the same phone again: this time it keeps the role at the accept and gives it to Switch Role
        ctl.link_us = 0;
        g_ph.want = true;
        run_ms(3000);
        CHECK(g_sink.connected && ctl.role_asks == 1 && g_sink.lead == (BT_LEAD_HELD | BT_LEAD_ASKED | BT_LEAD_POLICY),
              "%s: the phone's next link is asked for the role like any other (lead %02X, %d asks)", how, g_sink.lead, ctl.role_asks);
        CHECK(g_ph.dspi_central && g_ph.policy == 0x0000 && ctl.policy_writes == 1, "%s: the DSPi leads it in truth, the policy is written once (central %d, %04X, %d writes)", how,
              g_ph.dspi_central, g_ph.policy, ctl.policy_writes);
        role_true(how);
    }
}

// A role reported for a call that is still becoming a link stays that link's when something of another device
// comes in between: a failed link, or a call that is accepted.
static void t_role_early_kept(void) {
    for (int v = 0; v < 2; v++) {
        bonds(true, true);
        duo_reset(true);
        g_ph.role = 2;   // the test reports the role itself
        ctl.link_us = 300000;
        run_ms(200);
        g_ph.present = g_ph.want = true;
        int ms = 0;
        for (; ms < 1000 && !ctl.accepts; ms++) run_ms(1);
        role_change(k_phone, 0, 0x00);
        CHECK(!g_sink.connected && g_sink.lead == BT_LEAD_EARLY, "the role is reported before the link (lead %02X)", g_sink.lead);
        if (!v) {
            uint8_t c[11] = { 0x04 };
            memcpy(c + 3, k_other, 6);
            c[9] = 1;
            bt_host_rx(&g_sink, BT_PKT_EVT, (uint8_t[]){ 0x03, 11, c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7], c[8], c[9], c[10] }, 13, g_now);
        } else {
            uint8_t q[12] = { 0x04, 10, 0, 0, 0, 0, 0, 0, 0x0C, 0x02, 0x5A, 0x01 };
            memcpy(q + 2, k_other, 6);
            bt_host_rx(&g_sink, BT_PKT_EVT, q, 12, g_now);
        }
        CHECK(g_sink.lead == BT_LEAD_EARLY, "%s: the phone's role stays noted (lead %02X)", v ? "another device's call" : "another device's failed link", g_sink.lead);
        g_ph.up_at = 0;
        link_up(&g_ph);
        g_ph.dspi_central = true;
        CHECK(g_sink.connected && (g_sink.lead & BT_LEAD_HELD) && !(g_sink.lead & (BT_LEAD_ASK | BT_LEAD_ASKED)), "%s: the phone's link holds the role, nothing is asked (lead %02X)",
              v ? "another device's call" : "another device's failed link", g_sink.lead);
    }
}

// The role's state in the corners a refusal, a late gift and a full command queue make.
static void t_role_corners(void) {
    // Refused at the accept and at Switch Role; later the phone gives the role by itself.
    Peer *p = role_link(false, 1);
    CHECK(g_sink.lead == (BT_LEAD_ASKED | BT_LEAD_REFUSED), "the phone refuses (lead %02X)", g_sink.lead);
    p->dspi_central = true;
    role_change(k_phone, 0, 0x00);
    run_ms(300);
    CHECK(g_sink.lead == (BT_LEAD_HELD | BT_LEAD_ASKED | BT_LEAD_POLICY) && ctl.role_asks == 1 && ctl.policy_writes == 1 && p->policy == 0x0000,
          "refused, then given: held, the refusal is gone, the policy written (lead %02X, %d asks, %d writes)", g_sink.lead, ctl.role_asks, ctl.policy_writes);
    role_true("refused, then given");
    // Said once more on a role already held: nothing is written again.
    role_change(k_phone, 0, 0x00);
    run_ms(300);
    CHECK(g_sink.lead == (BT_LEAD_HELD | BT_LEAD_ASKED | BT_LEAD_POLICY) && ctl.policy_writes == 1 && ctl.role_asks == 1, "the role reported again: nothing more is sent (lead %02X, %d writes)",
          g_sink.lead, ctl.policy_writes);
    // Switch Role is out and unanswered; the phone gives the role by itself; then the controller turns the command
    // down. That is no refusal: the role is held.
    bonds(true, true);
    duo_reset(true);
    g_ph.role = 4;
    ctl.mute_op = 0x080B;
    run_ms(200);
    g_ph.present = g_ph.want = true;
    run_ms(300);
    CHECK(g_sink.connected && g_sink.lead == BT_LEAD_ASKED && ctl.cmd_out && rd16(ctl.cmd) == 0x080B, "Switch Role is out and unanswered (lead %02X)", g_sink.lead);
    g_ph.dspi_central = true;
    role_change(k_phone, 0, 0x00);
    ctl.mute_op = 0;
    run_ms(300);
    CHECK(g_sink.lead == (BT_LEAD_HELD | BT_LEAD_ASKED | BT_LEAD_POLICY) && ctl.role_asks == 1 && ctl.policy_writes == 1,
          "given while Switch Role was out, which then fails: held, not refused (lead %02X)", g_sink.lead);
    role_true("given while Switch Role was out");
    // Switch Role is owed (the queue is full) and the phone gives the role by itself: nothing is asked any more.
    role_link_queue_full(2);
    g_ph.dspi_central = true;
    role_change(k_phone, 0, 0x00);
    CHECK(g_sink.lead == (BT_LEAD_HELD | BT_LEAD_WRITE), "given while Switch Role was owed: held, the policy owed instead (lead %02X)", g_sink.lead);
    run_ms(1500);
    CHECK(g_sink.lead == (BT_LEAD_HELD | BT_LEAD_POLICY) && !ctl.role_asks && ctl.policy_writes == 1, "and Switch Role is never sent (lead %02X, %d asks, %d writes)", g_sink.lead,
          ctl.role_asks, ctl.policy_writes);
    role_true("given while Switch Role was owed");
    // The role is taken back while the policy write is owed, or a Role Change to peripheral comes while Switch
    // Role is owed: it shows, and what was owed is not sent.
    for (int kind = 0; kind <= 2; kind += 2) {
        role_link_queue_full((uint8_t)kind);
        g_ph.dspi_central = false;
        role_change(k_phone, 0, 0x01);
        CHECK(!g_sink.lead, "the role goes to the phone while %s is owed: nothing is held or owed (lead %02X)", kind ? "Switch Role" : "the policy write", g_sink.lead);
        run_ms(1500);
        CHECK(g_sink.connected && !g_sink.lead && !ctl.role_asks && !ctl.policy_writes && g_ph.policy == 0xFFFF, "and nothing is sent for it later (%d asks, %d writes)",
              ctl.role_asks, ctl.policy_writes);
        role_true("the role taken while a step was owed");
    }
    // The link is being ended (Disconnect is out and unanswered) while a role step is owed: the step stays unsent.
    for (int kind = 0; kind <= 2; kind += 2) {
        role_link_queue_full((uint8_t)kind);
        g_ph.want = false;   // it will not call again once the link has gone
        uint8_t owed = g_sink.lead;
        int ms = 0;
        for (; ms < 60 && g_sink.cmdq_len + 6u > BT_CMDQ_BYTES; ms++) run_ms(1);   // room for a Disconnect, before the next tick
        CHECK(g_sink.lead == owed && !ctl.role_asks && !ctl.policy_writes, "room in the queue after %d ms, before a tick (lead %02X)", ms, g_sink.lead);
        ctl.mute_op = 0x0406;
        bt_host_disconnect(&g_sink);
        run_ms(500);
        CHECK(g_sink.connected && g_sink.disc_sent && g_sink.lead == owed && !ctl.role_asks && !ctl.policy_writes,
              "the link is being ended: %s stays unsent (lead %02X, %d asks, %d writes)", kind ? "Switch Role" : "the policy write", g_sink.lead, ctl.role_asks, ctl.policy_writes);
        ctl.mute_op = 0;
        run_ms(500);
        CHECK(!g_sink.connected && !g_sink.lead, "the link is gone, and the role's state with it (lead %02X)", g_sink.lead);
    }
}

// The user searches and, while the search still runs, connects a device it found. The search is ended for the
// call; the phone host's round, which waited for the search, goes after the user's call.
static void t_connect_during_search(void) {
    bonds(true, false);
    duo_reset(true);
    phones_away(2);
    bt_host_set_scan(&g_sink, 0);
    run_ms(300);
    ctl.n_calls = 0;
    CHECK(bt_src_scan(&g_src, 8), "the user searches");
    run_ms(300);
    bt_host_set_scan(&g_sink, BT_SCAN_INQUIRY | BT_SCAN_PAGE);   // the phone host's round waits for the search
    run_ms(2000);
    CHECK(g_src.src.scanning && calls_are("Hs") && g_sink.waited, "2.3 s into the search the phone host's round waits (%s, waited %02X)", calls_made(), g_sink.waited);
    g_hd.present = true;
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user connects a device the search has found");
    run_ms(1500);
    CHECK(g_src.connected && !g_src.src.scanning && !strncmp(calls_made(), "Hs Hh", 5), "the search is ended and the headphones are called and connected (%s, connected %d)", calls_made(),
          g_src.connected);
    run_ms(4000);
    CHECK(calls_are("Hs Hh Pp0"), "the phone host's round follows the user's call (%s)", calls_made());
    NO_CLASH("a connect while the search runs");
}

// The user's connect waits for the phone host's call, and the user disconnects meanwhile: the connect is withdrawn.
static void t_disconnect_withdraws(void) {
    bonds(true, true);
    duo_reset(true);
    phones_away(1);
    g_hd.present = true;
    run_ms(1000);
    CHECK(calls_are("Pp0") && bt_src_connect(&g_src, k_hp, false), "the phone host's call is out and the user connects headphones (%s)", calls_made());
    run_ms(300);
    CHECK(g_src.src.page_want && (g_src.waited & BT_WAITED_USER), "the user's connect waits its turn (waited %02X)", g_src.waited);
    bt_src_disconnect(&g_src);
    CHECK(!g_src.src.page_want && !(g_src.waited & BT_WAITED_USER) && g_src.src.parked, "Disconnect: the waiting connect is withdrawn (want %d, waited %02X)", g_src.src.page_want,
          g_src.waited);
    run_ms(4000);
    CHECK(!g_src.connected && !strstr(calls_made(), "Hh"), "and the headphones are not called (%s, connected %d)", calls_made(), g_src.connected);
    NO_CLASH("a connect withdrawn while it waited");
    // A search that waits is not withdrawn by Disconnect, and its wait is counted once.
    bonds(true, true);
    duo_reset(true);
    phones_away(1);
    run_ms(1000);
    uint16_t waits = g_src.call_waits;
    CHECK(calls_are("Pp0") && bt_src_scan(&g_src, 2), "the phone host's call is out and the user searches (%s)", calls_made());
    run_ms(300);
    bt_src_disconnect(&g_src);
    CHECK(g_src.src.scan_want && (g_src.waited & BT_WAITED_USER), "Disconnect: the waiting search stays wanted (want %d, waited %02X)", g_src.src.scan_want, g_src.waited);
    run_ms(4000);
    CHECK(calls_are("Pp0 Hs") && (uint16_t)(g_src.call_waits - waits) == 1, "and runs after the phone host's call, its wait counted once (%s, %u waits)", calls_made(),
          (uint16_t)(g_src.call_waits - waits));
    NO_CLASH("a search that waited through a Disconnect");
}

// The headphone host searches and is made reachable again meanwhile, which starts a round of its own: that
// round's call waits for the host's own search like for anybody's.
static void t_no_call_in_own_search(void) {
    bonds(false, true);
    duo_reset(true);
    ctl.page_us = 3200000;
    run_ms(5000);   // the start's call to the stored headphones, which are away, is over
    ctl.n_calls = 0;
    CHECK(bt_src_scan(&g_src, 8), "the user searches");
    run_ms(300);
    CHECK(g_src.src.scanning && calls_are("Hs"), "the search runs (%s)", calls_made());
    bt_host_set_scan(&g_src, 0);
    bt_host_set_scan(&g_src, BT_SCAN_PAGE);   // reachable again: a round
    run_ms(300);
    CHECK(g_src.src.scanning && calls_are("Hs") && (g_src.waited & BT_WAITED_CALL), "the round's call waits for the search (%s, waited %02X)", calls_made(), g_src.waited);
    NO_CLASH("a round begun during the host's own search");
    run_ms(11000);
    CHECK(!g_src.src.scanning && !strncmp(calls_made(), "Hs Hh", 5) && !g_src.waited, "the search over, the call goes (%s, waited %02X)", calls_made(), g_src.waited);
    NO_CLASH("the call after the host's own search");
}

// The user's own call is over and, before the headphone host's next tick has seen it, the host is made
// reachable again and starts a round of its own while the phone host's call is out. That round's call is not
// the user's: it waits like any other and holds nobody up. (Each host waiting for the other would never end.)
static void t_no_mutual_wait(void) {
    bonds(true, true);
    duo_reset(true);
    phones_away(2);
    bt_host_set_scan(&g_sink, 0);   // the phone host keeps quiet for now
    run_ms(300);
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user connects headphones that are away");
    int ms = 0;
    for (; ms < 8000 && !(g_src.src.user && !g_src.ini && !g_src.src.page_want); ms++) run_ms(1);
    CHECK(g_src.src.user && !g_src.ini, "the user's call is over, the tick has not seen it yet (%s, after %d ms)", calls_made(), ms);
    ctl.n_calls = 0;
    bt_host_set_scan(&g_sink, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    bt_host_set_scan(&g_src, 0);
    bt_host_set_scan(&g_src, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    run_ms(5);
    CHECK(calls_are("Pp0") && (g_src.waited & BT_WAITED_CALL) && g_src.src.user, "the phone host calls, a round of the headphone host waits (%s, waited %u, user %d)",
          calls_made(), g_src.waited, g_src.src.user);
    run_ms(12000);
    CHECK(!strncmp(calls_made(), "Pp0 Pp1 Hh", 10), "the phone host's round goes on, then the headphones are called (%s)", calls_made());
    CHECK(!((g_sink.waited & g_src.waited) & BT_WAITED_CALL), "neither host waits for the other (waits %u %u)", g_sink.waited, g_src.waited);
    NO_CLASH("a round begun before the tick");
}

// The user's connect waits for the phone host's call, and meanwhile the headphones, which are stored, call the
// DSPi themselves: the link is there, and nothing waits any more. A later wait is counted like the first.
static void t_wait_ends_with_link(void) {
    bonds(true, true);
    duo_reset(true);
    phones_away(1);
    run_ms(1000);
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user connects headphones during the phone host's call");
    run_ms(300);
    CHECK((g_src.waited & BT_WAITED_USER) && g_src.src.page_want && calls_are("Pp0"), "it waits (waited %u, %s)", g_src.waited, calls_made());
    g_hd.present = g_hd.want = true;   // they call first
    run_ms(1500);
    CHECK(g_src.connected && !g_src.src.page_want && !g_src.waited, "the headphones called themselves: connected, nothing waits (connected %d, want %d, waited %u)",
          g_src.connected, g_src.src.page_want, g_src.waited);
    g_hd.present = g_hd.want = false;
    peer_drops(&g_hd, 0x13);
    run_ms(4000);
    bt_host_set_scan(&g_sink, 0);
    bt_host_set_scan(&g_sink, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    run_ms(500);
    uint16_t w = g_src.call_waits;
    CHECK(bt_src_connect(&g_src, k_hp, false) && bt_src_calling(&g_sink), "again during a call of the phone host (%s)", calls_made());
    run_ms(300);
    CHECK((g_src.waited & BT_WAITED_USER) && g_src.call_waits == w + 1, "the second wait is counted too (%u after %u)", g_src.call_waits, w);
    NO_CLASH("a wait that ends with the device's own call");
}

// The user's connect (or search) waits for the phone host's call, and before it is taken up the headphone host
// is made reachable again and starts a round of its own, which waits as well. The user's wish goes first all the
// same. (Were the waiting round kept, it would wait for the phone host's next call, which waits for the wish,
// and the wish for the round: nobody would ever call again.)
static void t_wish_before_waiting_round(bool search) {
    bonds(true, true);
    duo_reset(true);
    phones_away(2);
    run_ms(1000);
    CHECK(calls_are("Pp0"), "the phone host's first call is in the air (%s)", calls_made());
    CHECK(search ? bt_src_scan(&g_src, 2) : bt_src_connect(&g_src, k_hp, false), "the user %s during it", search ? "starts a search" : "connects headphones that are away");
    run_ms(150);
    CHECK((g_src.waited & BT_WAITED_USER) && !g_src.ini, "that waits (waited %u, ini %02X)", g_src.waited, g_src.ini);
    bt_host_set_scan(&g_src, 0);
    bt_host_set_scan(&g_src, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    CHECK(BT_INI_PH(g_src.ini) == BT_INI_PAGE && !(g_src.ini & BT_INI_SENT) && (g_src.waited & BT_WAITED_CALL), "made reachable again: a round of the headphone host waits too (ini %02X, waited %u)",
          g_src.ini, g_src.waited);
    run_ms(2400);
    CHECK(calls_are(search ? "Pp0 Hs" : "Pp0 Hh") && (search ? g_src.src.scanning : g_src.src.user), "the user's %s is next (%s, user %d, searching %d)", search ? "search" : "call",
          calls_made(), g_src.src.user, g_src.src.scanning);
    run_ms(12000);
    CHECK(!strncmp(calls_made(), search ? "Pp0 Hs Pp1" : "Pp0 Hh Pp1", 10), "then the phone host's round goes on (%s)", calls_made());
    CHECK(!((g_sink.waited | g_src.waited) & (BT_WAITED_CALL | BT_WAITED_USER)) || bt_src_calling(&g_sink) || bt_src_calling(&g_src), "nobody waits while nobody calls (waits %u %u, %s)",
          g_sink.waited, g_src.waited, calls_made());
    NO_CLASH("a wish and a waiting round");
}

// The phone host's call waits for the user's call. That call ends, and before either host's tick the headphone
// host is made reachable again and starts a round of its own: it is behind the phone host's waiting call, with
// or without the user's mark still standing.
static void t_waiting_call_before_round(void) {
    bonds(true, true);
    duo_reset(true);
    phones_away(2);
    bt_host_set_scan(&g_sink, 0);   // the phone host keeps quiet for now
    run_ms(300);
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user connects headphones that are away");
    int ms = 0;
    for (; ms < 500 && !(g_src.src.user && (g_src.ini & BT_INI_SENT)); ms++) run_ms(1);
    run_ms(5);
    ctl.n_calls = 0;
    bt_host_set_scan(&g_sink, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    CHECK(BT_INI_PH(g_sink.ini) == BT_INI_PAGE && !(g_sink.ini & BT_INI_SENT) && (g_sink.waited & BT_WAITED_CALL), "the phone host's round waits for the user's call (ini %02X, waited %u)",
          g_sink.ini, g_sink.waited);
    for (ms = 0; ms < 8000 && !(g_src.src.user && !g_src.ini); ms++) run_ms(1);
    CHECK(g_src.src.user && !g_src.ini && (g_sink.waited & BT_WAITED_CALL) && !(g_sink.ini & BT_INI_SENT), "the user's call is over, no tick has seen it yet (after %d ms, waited %u)", ms, g_sink.waited);
    bt_host_set_scan(&g_src, 0);
    bt_host_set_scan(&g_src, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    run_ms(5);
    CHECK(calls_are("") && (g_src.waited & BT_WAITED_CALL), "a round of the headphone host begun now waits: the phone host's call was there first (%s, waited %u)", calls_made(), g_src.waited);
    run_ms(12000);
    CHECK(!strncmp(calls_made(), "Pp0 Pp1 Hh", 10), "the phone host's round, then the headphones (%s)", calls_made());
    NO_CLASH("a round behind a waiting call");
}

// The user's own call that the host could not hand to its command queue yet (the queue is full) is still first
// in line: the phone host's round does not start before it.
static void t_user_call_not_queued(void) {
    static const uint8_t z[13] = { 0 };
    bonds(true, false);
    duo_reset(true);
    phones_away(2);
    bt_host_set_scan(&g_sink, 0);   // the phone host keeps quiet for now
    run_ms(300);
    ctl.n_calls = 0;
    int n = 0;
    while (n < 100 && bt_host_cmd(&g_src, 0x0C14, z, 13)) n++;   // Read_Local_Name, answered and ignored
    while (n < 200 && bt_host_cmd(&g_src, 0x0C14, z, 0)) n++;    // to the last byte
    CHECK(bt_src_connect(&g_src, k_hp, false), "the user connects headphones while the host's command queue is full (%d commands)", n);
    bt_duo_tick(&g_duo, g_now);
    CHECK(g_src.src.user && g_src.ini == BT_INI(BT_INI_PAGE, BT_INI_ARG), "the user's call is begun and not in the queue (user %d, ini %02X)", g_src.src.user, g_src.ini);
    bt_host_set_scan(&g_sink, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    CHECK(BT_INI_PH(g_sink.ini) == BT_INI_PAGE && !(g_sink.ini & BT_INI_SENT) && (g_sink.waited & BT_WAITED_CALL), "the phone host's round waits for it (ini %02X, waited %u)", g_sink.ini, g_sink.waited);
    run_ms(8000);
    CHECK(!strncmp(calls_made(), "Hh Pp0 Pp1", 10), "the user's call goes out first, then the round (%s)", calls_made());
    NO_CLASH("a call the queue could not take");
}

// A round the headphone host begins after the user's wish, and whose call is already out, stays: the wish follows
// it, and the controller is never asked for two calls.
static void t_wish_behind_call_out(void) {
    bonds(false, true);
    duo_reset(true);
    ctl.page_us = 3200000;
    bt_host_set_scan(&g_src, 0);   // the headphone host keeps quiet for now
    run_ms(300);
    CHECK(calls_are("") && bt_src_connect(&g_src, k_other, false), "the user connects other headphones (%s)", calls_made());
    bt_host_set_scan(&g_src, BT_SCAN_INQUIRY | BT_SCAN_PAGE);   // reachable in the same moment: a round begins before the tick
    run_ms(5);
    CHECK(calls_are("Hh") && g_src.src.page_want, "the round's call to the stored headphones is out, the wish waits (%s, want %d)", calls_made(), g_src.src.page_want);
    run_ms(8000);
    CHECK(calls_are("Hh Ho"), "the user's call follows it (%s)", calls_made());
    NO_CLASH("a wish behind a call that is out");
}

// ---- the send reserve ----
// Headphones that take no packets for a while (their send slots do not come back): with memory lent, up to
// 400 ms of finished packets wait and go out afterwards, in order, with nothing left out.
#define RSV_BYTES 18432u   // the ADAT output's ring (adat_output.c), which the board lends while ADAT is off
static uint8_t *rsv_lend(void) {
    uint8_t *mem = malloc(RSV_BYTES);
    bt_src_reserve(&g_src, mem, RSV_BYTES);
    return mem;
}
static void rsv_back(uint8_t *mem) {
    bt_src_reserve(&g_src, NULL, 0);
    memset(mem, 0xEE, RSV_BYTES);
    free(mem);   // from here the memory checker sees any use of it
}
static uint32_t rsv_ms(uint32_t samples) { return (uint32_t)(samples * 1000ull / g_hz); }
static void stall(uint32_t ms, uint32_t then_ms) {
    g_hd.hold = true;
    run_ms(ms);
    g_hd.hold = false;
    run_ms(then_ms);
}

static void t_stall(uint32_t ms) {
    both_up(false);
    BtSrc *s = &g_src.src;
    uint8_t *mem = rsv_lend();
    uint32_t limit = g_hz * BT_SRC_RSV_MS / 1000u, pk = (uint32_t)s->fpp * s->spf;
    CHECK(s->rsv.mem == mem && s->rsv.limit == limit, "memory lent in mid-stream: at most 400 ms wait (%u samples)", s->rsv.limit);
    run_ms(500);
    CHECK(!s->rsv.count && !s->rsv_max && !s->skipped, "headphones that take their packets: nothing waits (%u packets, most %u samples)", s->rsv.count,
          s->rsv_max);
    meter();
    uint32_t sent = g_ph.sent_frames, got = g_pm.frames, p0 = s->packets, t_exp = g_hd.ts_last + g_hd.smp_last;
    stall(ms, 1000);
    double all = (ms + 1000) * (g_hz / 1000.0);
    CHECK(g_pm.frames - got == g_ph.sent_frames - sent && !g_pm.lost && g_ph.sent_frames != sent, "a stall of %u ms: every frame of the phone arrived (%u of %u)", ms,
          g_pm.frames - got, g_ph.sent_frames - sent);
    CHECK(!g_hd.seq_err && !g_hd.bad && s->packets - p0 - g_hd.pkts <= 1u && !s->rsv.count, "a stall of %u ms: every packet sent arrived, in order, none waits (%u of %u, %u wait)",
          ms, g_hd.pkts, s->packets - p0, s->rsv.count);
    CHECK(g_hd.ts_last + g_hd.smp_last - t_exp == g_hd.samples + s->skipped, "a stall of %u ms: the packets' time counts what was left out (%u and %u)", ms,
          g_hd.ts_last + g_hd.smp_last - t_exp, g_hd.samples + s->skipped);
    printf("stall of %u ms, %u frames a packet: up to %u ms waited in the reserve, %u ms were left out\n", ms, s->fpp, rsv_ms(s->rsv_max), rsv_ms(s->skipped));
    if (ms <= 300) {
        CHECK(!s->skipped && !s->rsv_drops && !g_hd.ts_err, "a stall of %u ms: nothing is left out (%u samples, %u packets, %u gaps)", ms, s->skipped, s->rsv_drops,
              g_hd.ts_err);
        CHECK(fabs((double)g_hd.samples - all) <= 1024, "all of it reaches the headphones (%u samples of %.0f)", g_hd.samples, all);
        CHECK(s->rsv_max + 6u * pk >= ms * (g_hz / 1000u) && s->rsv_max <= limit && s->rsv_max, "meanwhile up to %u ms waited", rsv_ms(s->rsv_max));
        check_tone(440, -40, g_hz, "the tone through the stall");
    } else {
        CHECK(s->skipped && s->rsv_drops && s->rsv_max <= limit && s->rsv_max + pk > limit, "a stall of %u ms: 400 ms waited, %u ms were left out (most %u samples)", ms,
              rsv_ms(s->skipped), s->rsv_max);
        CHECK(g_hd.ts_err == 1, "one gap, behind the packets that waited (%u)", g_hd.ts_err);
        CHECK(fabs((double)g_hd.samples + s->skipped - all) <= 1024, "sent and left out make up the whole time (%u + %u of %.0f)", g_hd.samples, s->skipped, all);
        uint32_t sk = s->skipped;
        meter();
        run_ms(5000);
        CHECK(s->skipped == sk && !s->rsv.count && !g_hd.seq_err && !g_hd.ts_err && !g_hd.bad && fabs((double)g_hd.samples - 5 * g_hz) <= 1024,
              "5 s more: nothing else is left out (%u samples skipped, %u received)", s->skipped - sk, g_hd.samples);
        check_tone(440, -40, g_hz, "the tone after the stall");
    }
    rsv_back(mem);
}

// Without lent memory nothing changes: the audio ring's 85 ms and the packets under way are all there is.
static void t_stall_no_reserve(void) {
    both_up(false);
    BtSrc *s = &g_src.src;
    run_ms(500);
    meter();
    uint32_t t_exp = g_hd.ts_last + g_hd.smp_last;
    stall(300, 1000);
    CHECK(s->skipped && !s->rsv_max && !s->rsv_drops && !s->rsv.mem, "no memory lent: a stall of 300 ms leaves audio out, as before (%u ms)", rsv_ms(s->skipped));
    CHECK(!g_hd.seq_err && !g_hd.bad && g_hd.ts_last + g_hd.smp_last - t_exp == g_hd.samples + s->skipped, "and the packets' time counts it");
}

// The memory is taken back while packets wait in it (the user switches ADAT on): what waited is left out,
// nothing reads the memory afterwards, the stream goes on. Lent again in mid-stream it serves at once.
static void t_reserve_taken(void) {
    both_up(false);
    BtSrc *s = &g_src.src;
    uint8_t *mem = rsv_lend();
    run_ms(500);
    meter();
    uint32_t t_exp = g_hd.ts_last + g_hd.smp_last;
    g_hd.hold = true;
    run_ms(250);
    uint32_t held = s->rsv.units, n = s->rsv.count;
    CHECK(n >= 3 && !s->skipped, "250 ms into a stall packets wait (%u)", n);
    rsv_back(mem);
    CHECK(!s->rsv.mem && !s->rsv.count && !s->rsv.units && s->skipped == held && s->rsv_drops == n, "taken back: what waited is left out and counted (%u samples, %u packets)",
          s->skipped, s->rsv_drops);
    g_hd.hold = false;
    run_ms(1000);
    CHECK(g_src.av.state == BT_AV_STREAMING && !g_hd.seq_err && !g_hd.bad && g_hd.ts_err == 1, "the stream goes on with one gap (sequence %u, time %u)", g_hd.seq_err,
          g_hd.ts_err);
    CHECK(g_hd.ts_last + g_hd.smp_last - t_exp == g_hd.samples + s->skipped, "the packets' time counts what was left out");
    mem = rsv_lend();
    uint32_t sk = s->skipped;
    meter();
    stall(300, 1000);
    CHECK(s->skipped == sk && !g_hd.seq_err && !g_hd.ts_err && !g_hd.bad && fabs((double)g_hd.samples - 1300 * (g_hz / 1000.0)) <= 1024,
          "lent again in mid-stream: a stall of 300 ms loses nothing (%u samples skipped, %u received)", s->skipped - sk, g_hd.samples);
    rsv_back(mem);
    still_playing(500, "without the memory again", true, true);
}

// Corners of the reserve's use.
static void t_reserve_corners(void) {
    // Memory too small for one packet: a packet that can neither go out nor wait is left out, and its time passes.
    both_up(false);
    BtSrc *s = &g_src.src;
    uint8_t *mem = malloc(50);
    bt_src_reserve(&g_src, mem, 50);
    run_ms(500);
    meter();
    uint32_t t_exp = g_hd.ts_last + g_hd.smp_last;
    stall(300, 1000);
    CHECK(s->rsv_drops && s->skipped && !s->rsv_max && !s->rsv.count, "memory that holds no packet: they are left out (%u packets, %u ms)", s->rsv_drops, rsv_ms(s->skipped));
    CHECK(!g_hd.seq_err && !g_hd.bad && g_hd.ts_last + g_hd.smp_last - t_exp == g_hd.samples + s->skipped, "and the packets' time counts them (%u and %u)",
          g_hd.ts_last + g_hd.smp_last - t_exp, g_hd.samples + s->skipped);
    bt_src_reserve(&g_src, NULL, 0);
    free(mem);
    // A stall begins without memory: a full packet waits and audio behind it is lost, its time owed until the
    // packet goes. The memory is lent then: the packet is kept, and the time owed goes with it.
    both_up(false);
    s = &g_src.src;
    run_ms(500);
    meter();
    t_exp = g_hd.ts_last + g_hd.smp_last;
    g_hd.hold = true;
    run_ms(300);
    CHECK(s->full && s->ts_gap && s->skipped, "300 ms into a stall without memory: a packet waits, audio behind it was left out (%u samples owed)", s->ts_gap);
    mem = rsv_lend();
    run_ms(100);
    CHECK(s->rsv.count && !s->ts_gap, "memory lent: the packet waits in it now (%u wait)", s->rsv.count);
    g_hd.hold = false;
    run_ms(1000);
    CHECK(!g_hd.seq_err && !g_hd.bad && !s->rsv.count && g_hd.ts_last + g_hd.smp_last - t_exp == g_hd.samples + s->skipped,
          "the packets' time counts all that was left out (%u and %u)", g_hd.ts_last + g_hd.smp_last - t_exp, g_hd.samples + s->skipped);
    rsv_back(mem);
    // A kept packet is complete by itself: nothing of it is left to what an earlier packet wrote into the buffer.
    both_up(false);
    s = &g_src.src;
    mem = rsv_lend();
    run_ms(500);
    meter();
    g_hd.hold = true;
    int ms = 0;
    for (; ms < 500 && !s->rsv.count; ms++) run_ms(1);   // the packets under way are out: from here every packet is kept
    memset(s->pkt, 0xEE, 13);   // the header's place, as if no packet had been sent from it yet
    run_ms(200);
    g_hd.hold = false;
    run_ms(1000);
    CHECK(s->rsv_max && !g_hd.bad && !g_hd.seq_err && !g_hd.ts_err && !s->skipped, "packets kept behind a wiped header arrive whole (%u bad, most %u samples waited)", g_hd.bad, s->rsv_max);
    rsv_back(mem);
    // The link is being ended (Disconnect is out, the controller has not answered): what waits stays where it is.
    both_up(false);
    s = &g_src.src;
    mem = rsv_lend();
    run_ms(500);
    g_hd.hold = true;
    run_ms(200);
    CHECK(s->rsv.count >= 2, "packets wait (%u)", s->rsv.count);
    ctl.mute_op = 0x0406;
    bt_src_disconnect(&g_src);
    uint32_t p0 = s->packets;
    g_hd.hold = false;
    run_ms(200);
    CHECK(g_src.connected && g_src.disc_sent && s->packets == p0, "the link is being ended: no packet goes out any more (%u, connected %d)", s->packets - p0, g_src.connected);
    ctl.mute_op = 0;
    run_ms(500);
    CHECK(!g_src.connected && !s->rsv.count && s->rsv.mem == mem, "the link is gone: nothing waits, the memory stays lent (%u wait)", s->rsv.count);
    rsv_back(mem);
}

// Headphones that never take a packet again: the reserve stops at 400 ms and costs nothing more, the phone's
// stream and both hosts' commands go on, and a new link starts empty.
static void t_stall_forever(void) {
    both_up(false);
    BtSrc *s = &g_src.src;
    uint8_t *mem = rsv_lend();
    uint32_t limit = g_hz * BT_SRC_RSV_MS / 1000u, most = 0, sent = g_ph.sent_frames, got = g_pm.frames;
    run_ms(500);
    uint32_t f0 = s->frames;
    g_hd.hold = true;
    for (int i = 0; i < 300; i++) {
        run_ms(100);
        if (s->rsv.units > most) most = s->rsv.units;
    }
    CHECK(most && most <= limit && s->rsv_max <= limit && s->rsv.shut, "30 s without a send slot: never more than 400 ms wait (%u ms, shut %d)", rsv_ms(most), s->rsv.shut);
    CHECK(s->frames - f0 <= (limit + 8u * s->fpp * s->spf) / s->spf, "and nothing more is encoded for it (%u frames in 30 s)", s->frames - f0);
    CHECK(g_pm.frames - got == g_ph.sent_frames - sent && !g_pm.lost && g_ph.sent_frames - sent > 9000, "the phone's stream is whole (%u of %u frames)", g_pm.frames - got,
          g_ph.sent_frames - sent);
    int cmds = ctl.cmds;
    bt_host_cmd(&g_src, 0x0C14, NULL, 0);
    bt_host_cmd(&g_sink, 0x0C14, NULL, 0);
    run_ms(5);
    CHECK(ctl.cmds == cmds + 2 && g_duo.owner == BT_DUO_NONE && !g_src.cmdq_len && !g_sink.cmdq_len, "a command of each host is answered (%d)", ctl.cmds - cmds);
    g_hd.hold = false;
    g_hd.present = false;
    peer_drops(&g_hd, 0x08);
    run_ms(1);
    CHECK(!g_src.connected && !s->rsv.count && !s->rsv.units && !s->rsv.shut && s->rsv.mem == mem, "the link drops: nothing waits any more, the memory stays lent (%u)",
          s->rsv.count);
    g_hd.present = true;
    run_ms(31500);
    CHECK(g_src.av.state == BT_AV_STREAMING && !s->rsv_max && !s->rsv_drops && !s->skipped && s->rsv.limit == limit, "the next stream starts with an empty reserve (most %u)",
          s->rsv_max);
    still_playing(1000, "after the endless stall", true, true);
    rsv_back(mem);
}


// The controller starts over while packets wait: the host is set up anew, but the memory is still lent (its
// owner knows nothing of the restart). What waited is gone with the link.
static void t_reserve_restart(void) {
    both_up(false);
    BtSrc *s = &g_src.src;
    uint8_t *mem = rsv_lend();
    run_ms(500);
    g_hd.hold = true;
    run_ms(250);
    CHECK(s->rsv.count >= 3, "packets wait (%u)", s->rsv.count);
    ctl_restart();
    CHECK(s->rsv.mem == mem && s->rsv.cap == RSV_BYTES && !s->rsv.count && !s->rsv.fill, "the controller restarts: the memory stays lent and is empty (%p, %u packets)",
          (void *)s->rsv.mem, s->rsv.count);
    g_hd.hold = false;
    g_hd.present = true;
    run_ms(32000);   // the phone is back first and plays: the headphones are called after 30 s
    CHECK(g_src.av.state == BT_AV_STREAMING && s->rsv.limit == g_hz * BT_SRC_RSV_MS / 1000u, "the headphones are called again and play (state %d; phone connected %d, stream %d)",
          g_src.av.state, g_sink.connected, g_sink.av.state);
    g_audio = true;
    run_ms(300);
    meter();
    stall(300, 1000);
    CHECK(!s->skipped && s->rsv_max && !g_hd.seq_err && !g_hd.ts_err && fabs((double)g_hd.samples - 1300 * (g_hz / 1000.0)) <= 1024,
          "a stall of 300 ms after the restart loses nothing (%u samples skipped, %u ms waited)", s->skipped, rsv_ms(s->rsv_max));
    rsv_back(mem);
}


// Only the splitter writes the scan setting: one value for the two hosts' wishes.
static void t_scan(void) {
    bonds(true, true);
    duo_boot(true);
    CHECK(ctl.scan == 0x03 && ctl.scan_writes == 1, "nobody there: to be found and to be called, written once (%02X, %d writes)", ctl.scan,
          ctl.scan_writes);
    hp_present(true);
    run_ms(11000);
    CHECK(g_src.connected && ctl.scan == 0x03 && ctl.scan_writes == 1, "the headphones connect: still as the phone host wishes, no write (%02X, %d)",
          ctl.scan, ctl.scan_writes);
    phone_connects();
    CHECK(ctl.scan == 0x00 && ctl.scan_writes == 2, "the phone as well: nothing left to find, one write (%02X, %d)", ctl.scan, ctl.scan_writes);
    g_ph.want = false;
    peer_drops(&g_ph, 0x08);
    run_ms(50);
    CHECK(!g_sink.connected && ctl.scan == 0x03 && ctl.scan_writes == 3, "the phone goes: to be found again (%02X, %d)", ctl.scan, ctl.scan_writes);
    g_hd.present = false;
    peer_drops(&g_hd, 0x08);
    run_ms(50);
    CHECK(!g_src.connected && ctl.scan == 0x03 && ctl.scan_writes == 3, "the headphones too: no write (%02X, %d)", ctl.scan, ctl.scan_writes);

    duo_boot(true);
    phone_connects();
    CHECK(ctl.scan == 0x02 && ctl.scan_writes == 2, "the phone alone: the headphones may still call (%02X, %d)", ctl.scan, ctl.scan_writes);

    duo_boot(false);
    CHECK(ctl.scan == 0x02 && ctl.scan_writes == 1, "input off: only to be called, by headphones (%02X, %d)", ctl.scan, ctl.scan_writes);
    hp_present(true);
    run_ms(11000);
    CHECK(g_src.connected && ctl.scan == 0x00 && ctl.scan_writes == 2, "they connect: nothing (%02X, %d)", ctl.scan, ctl.scan_writes);

    duo_reset(true);
    uint8_t small[8], ty = 0;   // too small for the set-up script's command, large enough for the write
    CHECK(bt_duo_tx(&g_duo, small, sizeof small, &ty) == 0 && g_duo.owner == BT_DUO_NONE && !ctl.cmds, "no write before the set-up script is through");
    run_ms(200);
#ifdef WL_SHARE_WIFI_STREAMS
    // A Wi-Fi stream holds either host: nothing is written but 0.
    bt_host_scan_hold(&g_sink, true);
    run_ms(5);
    CHECK(ctl.scan == 0x00 && ctl.scan_writes == 2, "the phone host held: 0 (%02X, %d)", ctl.scan, ctl.scan_writes);
    bt_host_scan_hold(&g_src, true);
    bt_host_scan_hold(&g_sink, false);
    run_ms(5);
    CHECK(ctl.scan == 0x00 && ctl.scan_writes == 2, "the headphone host held instead: still 0, no write (%02X, %d)", ctl.scan, ctl.scan_writes);
    bt_host_scan_hold(&g_src, false);
    run_ms(5);
    CHECK(ctl.scan == 0x03 && ctl.scan_writes == 3, "released: the value from before (%02X, %d)", ctl.scan, ctl.scan_writes);
#endif

    // The wishes: the phone host's two bits, and of the headphone host's only "may be called".
    int w = ctl.scan_writes;
    unsigned ev = g_sink.n[BT_N_EVENTS] + g_src.n[BT_N_EVENTS];
    bt_host_set_scan(&g_sink, 0);
    run_ms(5);
    CHECK(ctl.scan == 0x02 && ctl.scan_writes == w + 1, "the phone host wants nothing, the headphones are away: they may call (%02X, %d)", ctl.scan,
          ctl.scan_writes - w);
    CHECK(g_sink.n[BT_N_EVENTS] + g_src.n[BT_N_EVENTS] == ev, "the write's answer is the splitter's: no host sees it");
    bt_host_set_scan(&g_src, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    run_ms(5);
    CHECK(ctl.scan == 0x02 && ctl.scan_writes == w + 1, "the headphone host is never to be found (%02X, %d)", ctl.scan, ctl.scan_writes - w);
    bt_host_set_scan(&g_src, 0);
    run_ms(5);
    CHECK(ctl.scan == 0x00 && ctl.scan_writes == w + 2, "neither wants anything (%02X, %d)", ctl.scan, ctl.scan_writes - w);
    bt_host_set_scan(&g_sink, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    bt_host_set_scan(&g_src, BT_SCAN_PAGE);
    run_ms(5);
    CHECK(ctl.scan == 0x03 && ctl.scan_writes == w + 3, "both again, in one write (%02X, %d)", ctl.scan, ctl.scan_writes - w);

    // A host's command that waits goes first.
    int n0 = ctl.n_ops;
    bt_host_cmd(&g_src, 0x0C14, NULL, 0);
    bt_host_set_scan(&g_sink, 0);
    run_ms(5);
    CHECK(ctl.n_ops == n0 + 2 && ctl.ops[n0] == 0x0C14 && ctl.who[n0] == BT_DUO_HP && ctl.ops[n0 + 1] == 0x0C1A && ctl.who[n0 + 1] == BT_DUO_SELF,
          "a host's command first, then the write (%d commands)", ctl.n_ops - n0);
    CHECK(ctl.scan == 0x02 && ctl.scan_tries == ctl.scan_writes, "every write so far was taken (%d of %d)", ctl.scan_writes, ctl.scan_tries);

    // Refused: counted, and not tried again until the value changes.
    int tries = ctl.scan_tries;
    ctl.scan_refuse = 1;
    bt_host_set_scan(&g_src, 0);
    run_ms(300);
    CHECK(g_duo.cmd_fails == 1 && ctl.scan == 0x02 && ctl.scan_tries == tries + 1 && g_duo.owner == BT_DUO_NONE,
          "the controller refuses a write: counted once, not repeated (%u, %d tries)", g_duo.cmd_fails, ctl.scan_tries - tries);
    bt_host_set_scan(&g_src, BT_SCAN_PAGE);
    bt_host_set_scan(&g_sink, BT_SCAN_PAGE);
    run_ms(5);
    CHECK(g_duo.cmd_fails == 1 && ctl.scan == 0x02 && ctl.scan_tries == tries + 2, "a changed value is written (%02X, %d tries)", ctl.scan,
          ctl.scan_tries - tries);
    // A controller that answers with a Command Status: its status is read where that event has it.
    uint8_t e1 = g_sink.err, e2 = g_src.err;
    ctl.scan_cs = true;
    bt_host_set_scan(&g_sink, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
    run_ms(5);
    CHECK(g_duo.cmd_fails == 1 && g_duo.owner == BT_DUO_NONE && ctl.scan == 0x03 && ctl.scan_tries == tries + 3,
          "taken with a Command Status: no failure (%u, %02X, %d tries)", g_duo.cmd_fails, ctl.scan, ctl.scan_tries - tries);
    ctl.scan_cs = true;
    ctl.scan_refuse = 1;
    bt_host_set_scan(&g_sink, 0);
    run_ms(5);
    CHECK(g_duo.cmd_fails == 2 && g_duo.owner == BT_DUO_NONE && ctl.scan == 0x03 && ctl.scan_tries == tries + 4,
          "refused with a Command Status: counted (%u, %02X, %d tries)", g_duo.cmd_fails, ctl.scan, ctl.scan_tries - tries);
    CHECK(g_sink.err == e1 && g_src.err == e2, "no host took a refusal for its own (%u, %u)", g_sink.err, g_src.err);

    // From the moment the write leaves, no host has a credit for a command of its own.
    ctl.mute_cmd = true;
    bt_host_set_scan(&g_src, 0);
    pump();
    CHECK(ctl.cmd_out && rd16(ctl.cmd) == 0x0C1A && g_duo.owner == BT_DUO_SELF && !g_sink.cmd_credits && !g_src.cmd_credits,
          "the write is out: the hosts' credits are gone at once (%u, %u)", g_sink.cmd_credits, g_src.cmd_credits);
    bt_host_cmd(&g_sink, 0x0C14, NULL, 0);
    bt_host_cmd(&g_src, 0x0C14, NULL, 0);
    pump();
    CHECK(rd16(ctl.cmd) == 0x0C1A && g_sink.cmdq_len && g_src.cmdq_len, "and their commands wait");
    ctl.mute_cmd = false;
    run_ms(5);
    CHECK(!g_sink.cmdq_len && !g_src.cmdq_len && g_duo.owner == BT_DUO_NONE && ctl.scan == 0x00, "until its answer (%02X)", ctl.scan);

    // The write is a command like any other: while it is unanswered no host's command leaves, and audio goes on.
    bonds(true, false);
    duo_boot(true);
    phone_connects();
    phone_plays(300);
    ctl.mute_cmd = true;
    bt_host_set_scan(&g_src, 0);
    run_ms(10);
    int cmds = ctl.cmds;
    bt_host_cmd(&g_sink, 0x0C14, NULL, 0);
    uint8_t nop[3] = { 1, 0, 0 };   // the controller hands out a credit: no answer to the write
    evt(0x0E, nop, 3);
    still_playing(1000, "a scan write unanswered", true, false);
    CHECK(ctl.cmd_out && g_duo.owner == BT_DUO_SELF && ctl.cmds == cmds && !g_sink.cmd_credits && !g_src.cmd_credits,
          "it stays out and no host's command leaves (%d)", ctl.cmds - cmds);
    ctl.mute_cmd = false;
    run_ms(10);
    CHECK(g_duo.owner == BT_DUO_NONE && !g_sink.cmdq_len && ctl.scan == 0x00 && ctl.cmds == cmds + 1, "answered: the host's command follows (%d)",
          ctl.cmds - cmds);
}

// The controller restarts and bt_ctl.c starts the link's hosts afresh: what the controller held is gone.
static void restarted(const char *what, uint16_t starts) {
    static const uint16_t ops[] = { SCRIPT_OPS };
    CHECK(g_duo.owner == BT_DUO_NONE && g_duo.scan_set == 0xFF && !g_duo.hp_up && g_duo.credits == 1, "%s: the splitter starts afresh (owner %u)", what,
          g_duo.owner);
    CHECK(g_sink.state == BT_HOST_CONFIG && g_src.state == BT_HOST_IDLE && !g_sink.connected && !g_src.connected && !g_sink.waiting && !g_src.waiting,
          "%s: and both hosts", what);
    CHECK(g_sink.ms.starts == starts, "%s: the phone host's count of stream starts is not rewound (%u)", what, g_sink.ms.starts);
    run_ms(100);
    CHECK(ctl.n_ops >= 13, "%s: the set-up script runs once more (%d commands)", what, ctl.n_ops);
    for (int i = 0; i < 12 && i < ctl.n_ops; i++)
        CHECK(ctl.ops[i] == ops[i] && ctl.who[i] == BT_DUO_PHONE, "%s: script step %d is 0x%04X from %u", what, i, ctl.ops[i], ctl.who[i]);
    // The headphone host calls its stored headphones at once, and a host's commands go first.
    int at = 12;
    while (at < ctl.n_ops && ctl.ops[at] != 0x0C1A && ctl.who[at] == BT_DUO_HP) at++;
    CHECK(at < ctl.n_ops && at < 20 && ctl.ops[at] == 0x0C1A && ctl.who[at] == BT_DUO_SELF && ctl.scan_writes >= 1,
          "%s: then the scan setting is written again (command %d, 0x%04X from %u)", what, at, ctl.ops[at < 255 ? at : 255], ctl.who[at < 255 ? at : 255]);
    run_ms(11500);
    CHECK(g_sink.connected && g_src.connected && g_sink.handle != g_src.handle && ctl.scan == 0x00, "%s: both devices are back (%d, %d)", what,
          g_sink.connected, g_src.connected);
    CHECK(g_sink.ms.starts == starts + 1, "%s: the phone started its stream once more (%u)", what, g_sink.ms.starts);
    still_playing(1000, what, true, true);
}
static void t_restart(void) {
    both_up(false);
    uint16_t starts = g_sink.ms.starts;
    CHECK(starts == 1, "one stream start so far (%u)", starts);
    // A command of the headphone host is out, and packets of both, when the controller goes.
    ctl.mute_cmd = true;
    g_ph.hold = g_hd.hold = true;
    bt_host_cmd(&g_src, 0x0C14, NULL, 0);
    run_ms(100);
    CHECK(g_duo.owner == BT_DUO_HP && g_hd.out == 3 && !g_src.acl_credits, "a command and three packets are out (%d)", g_hd.out);
    ctl_restart();
    g_ph.hold = g_hd.hold = false;
    restarted("a restart under a host's command", starts);
    // And with the splitter's own command out.
    ctl.mute_cmd = true;
    g_hd.present = false;
    peer_drops(&g_hd, 0x08);
    run_ms(5);
    CHECK(g_duo.owner == BT_DUO_SELF && ctl.cmd_out, "the scan write is out");
    g_hd.present = true;
    ctl_restart();
    restarted("a restart under the scan write", (uint16_t)(starts + 1));
    CHECK(g_duo.stray == 0 && g_duo.cmd_fails == 0, "nothing went astray (%u, %u)", g_duo.stray, g_duo.cmd_fails);
}

// The phone changes its rate and the pipeline follows: the headphones are set up again beside a running stream.
static void t_rate_change(void) {
    both_up(false);
    meter();
    still_playing(1000, "at 44.1 kHz", true, true);
    check_tone(440, -40, 44100, "tone at 44.1 kHz");
    CHECK(g_hd.cfg[0] == 0x21 && g_hd.reconfs == 0 && g_sink.av.sbc[0] == 0x21, "both at 44.1 kHz (%02X, %02X)", g_hd.cfg[0], g_sink.av.sbc[0]);
    uint16_t starts = g_sink.ms.starts;
    ph_rate(true);
    run_ms(300);
    CHECK(g_ph.streaming && !g_ph.odd && g_sink.av.state == BT_AV_STREAMING && g_sink.av.sbc[0] == 0x11 && g_sink.ms.starts == starts + 1,
          "the phone sets its stream up again at 48 kHz (state %d, %02X)", g_sink.av.state, g_sink.av.sbc[0]);
    CHECK(g_src.connected && g_src.av.state == BT_AV_STREAMING && g_hd.reconfs == 0, "the headphones' stream was not touched by it");
    uint32_t sent = g_ph.sent_frames, got = g_pm.frames, lost = g_pm.lost;
    g_hz = 48000;   // the pipeline follows the input
    run_ms(1500);
    CHECK(g_hd.reconfs == 1 && g_hd.cfg[0] == 0x11 && g_src.av.state == BT_AV_STREAMING, "the headphones are set up again for 48 kHz (%d, %02X)",
          g_hd.reconfs, g_hd.cfg[0]);
    CHECK(g_sink.av.state == BT_AV_STREAMING && g_ph.sent_frames - sent >= 540 && g_pm.frames - got == g_ph.sent_frames - sent && g_pm.lost == lost &&
          g_sink.ms.starts == starts + 1,
          "the phone's stream never stopped meanwhile: %u of %u frames", g_pm.frames - got, g_ph.sent_frames - sent);
    meter();
    still_playing(1000, "at 48 kHz", true, true);
    check_tone(440, -40, 48000, "tone at 48 kHz");
    CHECK(g_duo.stray == 0, "no packet without a host (%u)", g_duo.stray);
}

// Events too short for their address, and ACL packets too short for their header.
static void t_short(void) {
    static const struct { uint8_t code, need; } k[] = { { 0x04, 6 }, { 0x03, 9 }, { 0x16, 6 }, { 0x17, 6 }, { 0x18, 6 }, { 0x31, 6 }, { 0x32, 6 },
                                                        { 0x33, 6 }, { 0x36, 7 }, { 0x12, 7 } };
    both_up(false);
    uint16_t es = g_src.n[BT_N_EVENTS], ep = g_sink.n[BT_N_EVENTS], as = g_src.n[BT_N_ACL_IN], cq = g_src.cmdq_len;
    unsigned sent = 0;
    for (unsigned i = 0; i < sizeof k / sizeof k[0]; i++) {
        uint8_t b[12];
        for (unsigned o = 0; o < sizeof b; o++) b[o] = k_hp[(o + 6u - (k[i].need - 6u) % 6u) % 6u];   // the headphones' address, where it would be
        evt(k[i].code, b, (uint8_t)(k[i].need - 1u));
        evt(k[i].code, NULL, 0);
        sent += 2;
    }
    CHECK(g_src.n[BT_N_EVENTS] == es && g_src.cmdq_len == cq, "short events never reach the headphone host (%u)", (uint16_t)(g_src.n[BT_N_EVENTS] - es));
    CHECK((uint16_t)(g_sink.n[BT_N_EVENTS] - ep) == sent, "the phone host gets them all: %u of %u", (uint16_t)(g_sink.n[BT_N_EVENTS] - ep), sent);
    // Cut off: a lone code, nothing at all, and an event that claims more than came.
    uint8_t *one = malloc(1), *three = malloc(3), *acl = malloc(3);
    one[0] = 0x03;
    three[0] = 0x03, three[1] = 11, three[2] = 0;
    wr16(acl, (uint16_t)(g_hd.handle | 0x2000u));
    acl[2] = 0;
    bt_duo_rx(&g_duo, BT_PKT_EVT, one, 1, g_now);
    bt_duo_rx(&g_duo, BT_PKT_EVT, one, 0, g_now);
    bt_duo_rx(&g_duo, BT_PKT_EVT, three, 3, g_now);
    bt_duo_rx(&g_duo, BT_PKT_ACL, acl, 3, g_now);
    bt_duo_rx(&g_duo, BT_PKT_ACL, acl, 0, g_now);
    bt_duo_rx(&g_duo, 0x7F, acl, 3, g_now);   // no HCI packet type at all
    free(one), free(three), free(acl);
    CHECK(g_src.n[BT_N_EVENTS] == es && g_src.n[BT_N_ACL_IN] == as, "nor do cut-off packets");
    // Command answers too short for their credit and opcode, and one in a packet that is no event: no credit is
    // taken from them.
    static const uint8_t cc5[6] = { 0x0E, 4, 5, 0x14, 0x0C, 0 }, cs5[6] = { 0x0F, 4, 0, 5, 0x14, 0x0C };
    uint8_t five[4] = { 5, 5, 5, 5 };
    evt(0x0E, NULL, 0);
    evt(0x0E, five, 2);
    evt(0x0F, NULL, 0);
    evt(0x0F, five, 3);
    for (int i = 0; i < 2; i++) {
        uint8_t *x = malloc(6);
        memcpy(x, i ? cs5 : cc5, 6);
        bt_duo_rx(&g_duo, 0x7F, x, 6, g_now);
        bt_duo_rx(&g_duo, BT_PKT_EVT, x, 5, g_now);   // and cut off by one byte
        free(x);
    }
    CHECK(g_duo.credits == 1 && g_sink.cmd_credits == 1 && g_src.cmd_credits == 1 && g_duo.owner == BT_DUO_NONE,
          "short or foreign command answers change no credit (%u, %u, %u)", g_duo.credits, g_sink.cmd_credits, g_src.cmd_credits);
    // A whole packet for a handle nobody is connected on: counted, and dropped.
    uint16_t ap = g_sink.n[BT_N_ACL_IN];
    uint8_t lost[12] = { 0x7E, 0x20, 8, 0, 4, 0, 0x41, 0, 1, 2, 3, 4 }, *l = malloc(sizeof lost);
    memcpy(l, lost, sizeof lost);
    bt_duo_rx(&g_duo, BT_PKT_ACL, l, sizeof lost, g_now);
    free(l);
    CHECK(g_duo.stray == 1 && g_src.n[BT_N_ACL_IN] == as && g_sink.n[BT_N_ACL_IN] == ap, "a packet for no link is counted and dropped (%u stray)",
          g_duo.stray);
    still_playing(500, "after short packets", true, true);
}

// ---- random input ----
// A controller that has lost its mind, around two devices in whatever state they were: nothing is read past its
// end, one command is out at a time, the lock and the hosts agree, and no host has more packets out than its
// share. The controller keeps two rules a real one keeps: a new link gets a handle no live link has, and
// packets are reported sent only when they were. And it remembers whose Accept_Connection_Request it took:
// the link of a call a host accepted never lands at the other host, whatever came between.
static struct {
    bool cmd_out;
    uint16_t op;
    uint8_t reported;   // command credits as last reported
    int out_ph, out_hp; // ACL packets out, the controller's count
    uint16_t stale;     // a handle that was a link's once
    bool acc_on[2];     // the phone host [0], the headphone host [1] accepted a call whose Connection Complete has not come
    uint8_t acc[2][6];
    int owned, taken;   // links that came of an accepted call, and how many of them the accepting host took
    uint8_t *mem;       // lent to the send reserve, allocated at its exact size
    int idle_waits;     // ticks in a row with a host waiting for its turn while nobody calls or searches
} fz;
static int fz_lends, fz_kept, fz_role_held, fz_role_refused, fz_waits;
static void fz_lend(uint32_t bytes) {   // 0: taken back
    bt_src_reserve(&g_src, NULL, 0);
    free(fz.mem);
    fz.mem = bytes ? malloc(bytes) : NULL;
    if (fz.mem) bt_src_reserve(&g_src, fz.mem, bytes), fz_lends++;
}
static bool fz_out(const BtHost *h) {   // the host's call is at the controller
    uint8_t ph = BT_INI_PH(h->ini);
    return (ph == BT_INI_PAGE && (h->ini & BT_INI_SENT)) || ph == BT_INI_CANCEL;
}
static bool fz_calling(const BtHost *h, const uint8_t *a) {
    uint8_t ph = BT_INI_PH(h->ini);
    return !h->connected && (ph == BT_INI_PAGE || ph == BT_INI_CANCEL) && !memcmp(h->peer, a, 6);
}

static void fz_raw(uint8_t type, const uint8_t *b, uint16_t n) {
    uint8_t *e = malloc(n ? n : 1u);   // exact size: ASan sees a read past the end
    if (n) memcpy(e, b, n);
    bool pc = g_sink.connected, hc = g_src.connected;
    uint16_t ph = g_sink.handle, hh = g_src.handle;
    bt_duo_rx(&g_duo, type, e, n, g_now);
    free(e);
    if (pc && !g_sink.connected) fz.out_ph = 0, fz.stale = ph;   // the controller dropped what it held for the link
    if (hc && !g_src.connected) fz.out_hp = 0, fz.stale = hh;
}
static bool fz_live(uint16_t hd) {
    return (g_sink.connected && g_sink.handle == hd) || (g_src.connected && g_src.handle == hd) || (g_sink.le_conn && g_sink.le.handle == hd);
}
static uint16_t fz_handle(void) {
    switch (rand() % 6) {
    case 0: return g_sink.handle;
    case 1: return g_src.handle;
    case 2: return fz.stale;
    case 3: return g_sink.le.handle;
    default: return (uint16_t)(rand() & 0x0FFF);
    }
}
static const uint8_t *fz_addr(void) {
    static uint8_t any[6];
    switch (rand() % 5) {
    case 0: return k_phone;
    case 1: return k_hp;
    case 2: return k_other;
    case 3: return rand() & 1 ? g_sink.peer : g_src.peer;
    default:
        for (int i = 0; i < 6; i++) any[i] = (uint8_t)rand();
        return any;
    }
}
// One event. own 0 or 1: the Connection Complete of the call that host accepted, as a controller sends it.
static void fz_event(int own) {
    static const uint8_t codes[] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x08, 0x0E, 0x0F, 0x12, 0x13, 0x16, 0x17,
                                     0x18, 0x22, 0x2F, 0x31, 0x32, 0x33, 0x36, 0x3E, 0x07, 0x0B, 0x0C, 0x1B, 0x30 };
    uint8_t b[2 + 255], code = rand() % 8 ? codes[(unsigned)rand() % sizeof codes] : (uint8_t)rand();
    unsigned len = (unsigned)rand() % 41u;
    uint8_t *q = b + 2;
    for (unsigned i = 0; i < 255; i++) q[i] = (uint8_t)rand();
    if (rand() % 4) q[0] = 0;   // mostly "success", where the first byte is a status
    int at = code == 0x03 ? 3 : code == 0x12 || code == 0x36 ? 1 : 0;
    if (rand() % 4) memcpy(q + at, fz_addr(), 6);
    if (code == 0x03 || code == 0x05 || code == 0x06 || code == 0x08) wr16(q + 1, fz_handle());
    if (code == 0x03 && rand() % 4) q[9] = 0x01;   // an ACL link
    if (code == 0x12 && rand() % 4) q[7] = (uint8_t)(rand() & 1);   // a Role Change to central or to peripheral
    if (code == 0x04 && rand() % 4) q[9] = 0x01;
    if (own >= 0) {
        code = 0x03, len = 11;
        q[0] = rand() % 8 ? 0 : 0x04;
        wr16(q + 1, fz_handle());
        memcpy(q + 3, fz.acc[own], 6);
        q[9] = 0x01;
    }
    if (code == 0x3E && rand() % 2) {
        q[0] = 0x01;
        q[1] = rand() % 4 ? 0 : (uint8_t)rand();
        wr16(q + 2, fz_handle());
        q[4] = rand() % 4 ? 0x01 : (uint8_t)rand();
    }
    // A new link never gets a live link's handle.
    if (code == 0x03 && !q[0])
        while (fz_live(rd16(q + 1) & 0x0FFFu)) wr16(q + 1, (uint16_t)((rd16(q + 1) + 1u) & 0x0FFFu));
    if (code == 0x3E && q[0] == 0x01 && !q[1])
        while (fz_live(rd16(q + 2) & 0x0FFFu)) wr16(q + 2, (uint16_t)((rd16(q + 2) + 1u) & 0x0FFFu));
    b[0] = code;
    b[1] = (uint8_t)len;
    unsigned n = 2u + len;
    if (own < 0 && rand() % 16 == 0) n = (unsigned)rand() % (n + 1u);   // cut off: nobody may read it, so this model does not either
    bool cut = n < 2u + len;
    if (code == 0x13) {   // packets are reported sent only when they were
        q[0] = (uint8_t)(rand() % 4);
        for (unsigned i = 0; i < q[0]; i++) {
            uint16_t hd = fz_handle() & 0x0FFFu, cnt = (uint16_t)(rand() % 5);
            bool seen = !cut && len >= 1u + 4u * (i + 1u);   // a pair cut off is not read
            if (g_sink.le_conn && hd == g_sink.le.handle) cnt = 0;   // the LE link's packets are not counted here
            else if (g_sink.connected && hd == g_sink.handle) {
                if (cnt > fz.out_ph) cnt = (uint16_t)fz.out_ph;
                if (seen) fz.out_ph -= cnt;
            } else if (g_src.connected && hd == g_src.handle) {
                if (cnt > fz.out_hp) cnt = (uint16_t)fz.out_hp;
                if (seen) fz.out_hp -= cnt;
            }
            wr16(q + 1 + 4 * i, hd);
            wr16(q + 3 + 4 * i, cnt);
        }
    }
    if (code == 0x0E || code == 0x0F) {
        uint8_t *cr = q + (code == 0x0E ? 0 : 1), *op = q + (code == 0x0E ? 1 : 2);
        *cr = (uint8_t)(rand() % 8 ? 1 : rand() % 4);
        int k = rand() % 6;
        wr16(op, k < 2 ? fz.op : k == 2 ? 0x0C1A : k == 3 ? 0 : (uint16_t)rand());
        if (!cut && len >= (code == 0x0E ? 3u : 4u)) {
            fz.reported = *cr;
            if (fz.cmd_out && rd16(op) == fz.op) fz.cmd_out = false;   // its answer
        }
    }
    // A Connection Complete ends the accepted call to that device, unless it is the end of a host's own call
    // to it (one that reports no link while a host is calling: bt_duo.c).
    int was = -1;
    bool pc = g_sink.connected, hc = g_src.connected, free_before = false;
    if (code == 0x03 && !cut && len >= 9u && !(q[0] && (fz_calling(&g_src, q + 3) || fz_calling(&g_sink, q + 3)))) {
        for (int w = 0; w < 2; w++)
            if (fz.acc_on[w] && !memcmp(fz.acc[w], q + 3, 6)) fz.acc_on[w] = false, was = was < 0 ? w : 2;
        if (was == 0 || was == 1) {
            const BtHost *o = was ? &g_src : &g_sink, *x = was ? &g_sink : &g_src;
            free_before = !o->connected && !o->ini && !(x->connected && !memcmp(x->peer, q + 3, 6));
        }
    }
    fz_raw(BT_PKT_EVT, b, (uint16_t)n);
    if ((was == 0 || was == 1) && !q[0] && len >= 11u && q[9] == 0x01) {
        const BtHost *o = was ? &g_src : &g_sink, *x = was ? &g_sink : &g_src;
        uint16_t hd = rd16(q + 1) & 0x0FFFu;
        fz.owned++;
        CHECK(!(!(was ? pc : hc) && x->connected && x->handle == hd), "fuzz: the link of a call the %s host accepted landed at the other host",
              was ? "headphone" : "phone");
        if (free_before && !BT_SETUP_ONLY(o)) {
            fz.taken++;
            CHECK(o->connected && o->handle == hd && !memcmp(o->peer, q + 3, 6), "fuzz: the %s host did not get the link of the call it accepted",
                  was ? "headphone" : "phone");
        }
    }
}
static void fz_acl(void) {
    uint8_t b[80];
    unsigned n = (unsigned)rand() % 61u;
    for (unsigned i = 0; i < sizeof b; i++) b[i] = (uint8_t)rand();
    wr16(b, (uint16_t)(fz_handle() | (rand() % 4 ? 0x2000u : (unsigned)(rand() & 3) << 12)));
    if (rand() % 4) wr16(b + 2, (uint16_t)(n >= 4 ? n - 4 : 0));
    if (rand() % 4) wr16(b + 4, (uint16_t)(n >= 8 ? n - 8 : 0));
    int k = rand() % 6;
    BtHost *h = rand() & 1 ? &g_sink : &g_src;
    wr16(b + 6, k < 2 ? 1 : k == 2 ? 4 : k == 3 ? 6 : k == 4 ? h->ch[(unsigned)rand() % BT_L2_CHANS].lcid : (uint16_t)(0x40 + rand() % 8));
    if (k < 2) b[8] = (uint8_t)(rand() % 12);                                                    // an L2CAP signal
    else if (k == 4) b[8] = (uint8_t)(rand() % 16 << 4 | rand() % 4), b[9] = (uint8_t)(rand() % 14);   // an AVDTP signal
    fz_raw(BT_PKT_ACL, b, (uint16_t)n);
}
static void fz_drain(void) {
    uint8_t out[1100], type = 0;
    for (int i = 0; i < 24; i++) {
        uint8_t cp = g_sink.acl_credits, ch = g_src.acl_credits;
        bool due = bt_duo_tx_due(&g_duo);
        uint16_t n = bt_duo_tx(&g_duo, out, sizeof out, &type);
        CHECK(due == (n != 0), "fuzz: due %d and a packet of %u", due, n);
        if (!n) return;
        if (type == BT_PKT_CMD) {
            CHECK(!fz.cmd_out, "fuzz: command 0x%04X while 0x%04X is out", rd16(out), fz.op);
            CHECK(n == 3u + out[2] && fz.reported, "fuzz: command of %u with %u credits reported", n, fz.reported);
            CHECK(rd16(out) != 0x0C1A || g_duo.owner == BT_DUO_SELF, "fuzz: a host wrote the scan setting");
            fz.cmd_out = true;
            fz.op = rd16(out);
            if (fz.op == 0x0409 && n >= 9 && (g_duo.owner == BT_DUO_PHONE || g_duo.owner == BT_DUO_HP)) {
                int w = g_duo.owner == BT_DUO_HP;
                fz.acc_on[w] = true;
                memcpy(fz.acc[w], out + 3, 6);
            }
        } else {
            CHECK(type == BT_PKT_ACL && n >= 4 && rd16(out + 2) + 4u == n, "fuzz: packet type %u of %u", type, n);
            uint16_t hd = rd16(out) & 0x0FFFu;
            if (g_src.acl_credits < ch) {
                fz.out_hp++;
                CHECK(g_src.connected && hd == g_src.handle, "fuzz: the headphone host's packet on handle %u", hd);
            } else if (g_sink.acl_credits < cp) {
                fz.out_ph++;
                CHECK(g_sink.connected && hd == g_sink.handle, "fuzz: the phone host's packet on handle %u", hd);
            } else {
                CHECK(g_sink.le_conn && hd == g_sink.le.handle, "fuzz: a packet nobody paid for, on handle %u", hd);
            }
        }
    }
}
#ifndef FZ_SEED
#define FZ_SEED 11
#endif
static void t_fuzz(int rounds) {
    static const uint8_t *const who[3] = { k_hp, k_phone, k_other };
    int owned = 0, taken = 0;
    srand(FZ_SEED);
    for (int r = 0; r < rounds; r++) {
        if (r % 250 == 0) {   // from a sane state, a different one each time
            int st = r / 250 % 5;
            fz_lend(0);
            g_le = st == 4;
            g_roles[0] = (uint8_t)(rand() % 4), g_roles[1] = (uint8_t)(rand() % 4);   // how each device answers about the timing role
            if (st >= 2) {
                both_up(st == 3);
                if (r / 250 % 2) fz_lend(RSV_BYTES);
                stall((uint32_t)rand() % 600u, 20);   // the headphones take no packets for a while
                // The headphones were called, the phone called: its kind decides what became of the role.
                static const uint8_t want[4] = { BT_LEAD_HELD | BT_LEAD_POLICY, BT_LEAD_ASKED | BT_LEAD_REFUSED, BT_LEAD_HELD | BT_LEAD_ASKED | BT_LEAD_POLICY,
                                                 BT_LEAD_ASKED };
                CHECK(g_src.lead == (BT_LEAD_HELD | BT_LEAD_POLICY) && g_sink.lead == want[g_roles[0]], "fuzz start: the timing role with a phone of kind %u: %02X, headphones %02X",
                      g_roles[0], g_sink.lead, g_src.lead);
                role_true("fuzz start");
                fz_role_held += (g_sink.lead & BT_LEAD_HELD) != 0, fz_role_refused += (g_sink.lead & BT_LEAD_REFUSED) != 0;
                fz_kept += g_src.src.rsv_max != 0;
            } else {
                bonds(true, rand() & 1);
                g_bp.page = rand() & 1;   // the phone host calls its phone, which is not there
                g_bp.n = rand() % 3, g_bs.n = rand() % 3;   // or its phones: rounds of more than one call, on either host
                duo_reset(rand() & 1);
                ctl.page_us = rand() % 3 ? 200000u + (uint32_t)rand() % 3000000u : 0;   // and such a call takes its time
                run_ms(200);
                if (st == 1) hp_present(true), run_ms(11000);
            }
            CHECK(!ctl.clashes, "fuzz start: %d calls or searches while one was open", ctl.clashes);
            g_roles[0] = g_roles[1] = 0;
            g_le = false;
            if (r / 250 % 7 == 6) fz_lend(0), duo_start(true, (uint16_t)(1 + rand() % 8)), run_ms(100);   // other slot counts
            owned += fz.owned, taken += fz.taken;
            uint8_t *lent = fz.mem;
            memset(&fz, 0, sizeof fz);
            fz.mem = lent;
            fz.cmd_out = ctl.cmd_out;
            fz.op = rd16(ctl.cmd);
            fz.reported = g_duo.credits;
            fz.out_ph = g_ph.out, fz.out_hp = g_hd.out;
            fz.stale = (uint16_t)(ctl.next_handle - 1u);
        }
        int k = rand() % 20;
        bool ticked = false;
        if (k < 7) fz_event(-1);
        else if (k < 12) fz_acl();
        else if (k == 17 && (fz.acc_on[0] || fz.acc_on[1]) && rand() % 3 == 0) fz_event(fz.acc_on[1] && (!fz.acc_on[0] || (rand() & 1)));
        else if (k == 18 && rand() % 2) {   // a device calls, often one whose link has just gone
            uint8_t e[12] = { 0x04, 10 }, x[6] = { 0x05, 4, 0, 0, 0, 0x08 };
            BtHost *h = rand() & 1 ? &g_sink : &g_src;
            if (h->connected && rand() % 3) {
                wr16(x + 3, h->handle);
                memcpy(e + 2, h->peer, 6);
                fz_raw(BT_PKT_EVT, x, 6);
            } else {
                memcpy(e + 2, who[rand() % 3], 6);
            }
            e[11] = 0x01;
            fz_raw(BT_PKT_EVT, e, 12);
        }
        else if (k == 12) {
            int a = rand() % 3;
            if (a == 0) bt_src_scan(&g_src, (uint8_t)(1 + rand() % 30));
            else if (a == 1) bt_src_connect(&g_src, who[rand() % 3], rand() & 1);
            else bt_src_disconnect(&g_src);
            if (a < 2 && rand() % 3 == 0) {   // and the host is made reachable again before it has taken the wish up: a round of its own
                bt_host_set_scan(&g_src, 0);
                bt_host_set_scan(&g_src, BT_SCAN_INQUIRY | BT_SCAN_PAGE);
            }
        } else if (k == 13) {
            BtHost *h = rand() & 1 ? &g_sink : &g_src;
            int a = rand() % 4;
            if (a == 0) {
                if (rand() & 1) bt_host_set_scan(h, 0);   // off and on again in one step starts a round
                bt_host_set_scan(h, (uint8_t)(rand() & 3));
            }
            else if (a == 1) bt_host_disconnect(h);
#ifdef WL_SHARE_WIFI_STREAMS
            else if (a == 2) bt_host_scan_hold(h, rand() & 1);
#endif
            else bt_host_cmd(h, 0x0C14, NULL, 0);
        } else if (k == 14 && fz.cmd_out) {   // the command's answer, as a controller gives it
            uint8_t e[6] = { 0x0E, 4, 1, (uint8_t)fz.op, (uint8_t)(fz.op >> 8), (uint8_t)(rand() % 8 ? 0 : rand()) };
            fz.cmd_out = false;
            fz.reported = 1;
            fz_raw(BT_PKT_EVT, e, 6);
        } else if (k == 15) {   // every packet out is reported sent
            uint8_t e[11] = { 0x13, 9, 2 };
            wr16(e + 3, g_sink.handle), wr16(e + 5, (uint16_t)fz.out_ph);
            wr16(e + 7, g_src.handle), wr16(e + 9, (uint16_t)fz.out_hp);
            if (g_sink.connected) fz.out_ph = 0;
            if (g_src.connected) fz.out_hp = 0;
            fz_raw(BT_PKT_EVT, e, 11);
        } else if (k == 19 && rand() % 4 == 0) {   // the reserve's memory is lent, exchanged or taken back
            static const uint32_t sizes[] = { 0, 0, 5, 9, 137, 1100, 4000, RSV_BYTES };
            fz_lend(sizes[(unsigned)rand() % 8u]);
        } else if (k == 16 && rand() % 40 == 0) {   // the controller restarts
            bt_duo_start(&g_duo, (uint8_t)(rand() & 3), 1021, (uint16_t)(1 + rand() % 8), 251, 8);
            fz.cmd_out = false;
            fz.reported = 1;
            fz.out_ph = fz.out_hp = 0;
            fz.acc_on[0] = fz.acc_on[1] = false;
        } else {
            g_now += (uint32_t)rand() % 20000u;
            if (rand() % 50 == 0) g_hz = rand() & 1 ? 44100 : 48000;
            if (rand() & 1) pipeline_block(1u + (uint32_t)rand() % 192u);
            bt_src_run(g_duo.hp, g_now, g_hz);
            bt_duo_tick(&g_duo, g_now);
            ticked = true;
        }
        fz_drain();
        // One call or search at a time, and nobody waits for a turn that is free.
        // A wish of the user's that is not taken up is not "somebody calling": it waits too, and what waits for it waits for nothing.
        bool busy = fz_out(&g_sink) || fz_out(&g_src) || g_src.src.scanning;
        CHECK(!(fz_out(&g_sink) && (fz_out(&g_src) || g_src.src.scanning)), "fuzz: the phone host's call is out beside the headphone host's call or search (%02X %02X %d)",
              g_sink.ini, g_src.ini, g_src.src.scanning);
        fz_waits += ticked && (g_sink.waited | g_src.waited) != 0;
        if (busy || !(g_sink.waited | g_src.waited) || g_sink.state != BT_HOST_READY || g_src.state != BT_HOST_READY) fz.idle_waits = 0;
        else if (ticked) fz.idle_waits++;
        CHECK(fz.idle_waits <= 2, "fuzz: a host waits for its turn while nobody calls or searches (waits %02X %02X, steps %02X %02X, user %d)", g_sink.waited,
              g_src.waited, g_sink.ini, g_src.ini, g_src.src.user);
        // The reserve keeps its limits, in whatever memory it has.
        const BtRsv *v = &g_src.src.rsv;
        CHECK(v->mem == fz.mem && v->fill <= v->cap && (!v->limit || v->units <= v->limit) && !v->count == !v->fill && !v->count == !v->units && (v->count || !v->shut),
              "fuzz: the reserve holds %u packets, %u of %u bytes, %u of %u samples, shut %d", v->count, v->fill, v->cap, v->units, v->limit, v->shut);
        // The timing role: only on a link, held or refused but not both, the policy only on a role held.
        for (const BtHost *h = &g_sink; h; h = h == &g_sink ? &g_src : NULL) {
            uint8_t l = h->lead;
            CHECK((h->connected || !(l & (uint8_t)~BT_LEAD_EARLY)) && (l & (BT_LEAD_HELD | BT_LEAD_REFUSED)) != (BT_LEAD_HELD | BT_LEAD_REFUSED) &&
                  (!(l & (BT_LEAD_POLICY | BT_LEAD_WRITE)) || (l & BT_LEAD_HELD)) && (l & (BT_LEAD_ASK | BT_LEAD_ASKED)) != (BT_LEAD_ASK | BT_LEAD_ASKED),
                  "fuzz: the %s host's role state %02X (connected %d)", h == &g_sink ? "phone" : "headphone", l, h->connected);
        }
        bool pw = g_sink.waiting, hw = g_src.waiting;
        uint8_t o = g_duo.owner;
        CHECK(o == BT_DUO_PHONE ? pw && !hw : o == BT_DUO_HP ? hw && !pw : !pw && !hw, "fuzz: owner %u, the hosts wait %d %d", o, pw, hw);
        CHECK(o == BT_DUO_NONE ? !fz.cmd_out : o != BT_DUO_SELF || (fz.cmd_out && fz.op == 0x0C1A), "fuzz: owner %u, command out %d (0x%04X)", o,
              fz.cmd_out, fz.op);
        if (o != BT_DUO_NONE) CHECK(g_sink.cmd_credits + g_src.cmd_credits <= fz.reported, "fuzz: command credits %u + %u of %u reported",
                                    g_sink.cmd_credits, g_src.cmd_credits, fz.reported);
        else CHECK(g_sink.cmd_credits == fz.reported && g_src.cmd_credits == fz.reported, "fuzz: nothing out, credits %u and %u of %u",
                   g_sink.cmd_credits, g_src.cmd_credits, fz.reported);
        CHECK(fz.out_hp <= 3 && fz.out_ph <= 2 && fz.out_hp <= g_src.acl_credits_max && fz.out_ph <= g_sink.acl_credits_max,
              "fuzz: %d packets out for the headphones, %d for the phone", fz.out_hp, fz.out_ph);
        CHECK(g_sink.aclq_len <= BT_ACLQ_BYTES && g_src.aclq_len <= BT_ACLQ_BYTES && g_sink.cmdq_len <= BT_CMDQ_BYTES && g_src.cmdq_len <= BT_CMDQ_BYTES &&
              g_src.src.in_pkt <= BT_SRC_FRAMES_MAX && bt_tap_fill() <= BT_TAP_FRAMES, "fuzz: bounds");
    }
    owned += fz.owned, taken += fz.taken;
    // The rule above is worth what it saw: accepted calls whose link came, on either side.
    if (rounds >= 20000) CHECK(owned >= 40 && taken >= 20, "fuzz: %d links of accepted calls, %d taken by the host that accepted", owned, taken);
    printf("fuzz: %d links of accepted calls followed, %d taken by the host that accepted\n", owned, taken);
    fz_lend(0);
    // Likewise for the rules of the calls and the role: they were met.
    if (rounds >= 20000)
        CHECK(fz_lends >= 100 && fz_kept >= 10 && fz_role_held >= 10 && fz_role_refused >= 5 && fz_waits >= 10,
              "fuzz: memory lent %d times, packets waited in %d starts, the role held in %d and refused in %d, %d ticks with a call or a wish waiting", fz_lends, fz_kept,
              fz_role_held, fz_role_refused, fz_waits);
    printf("fuzz: memory lent %d times, packets waited in %d starts, the role held in %d and refused in %d, %d ticks with a call or a wish waiting\n", fz_lends, fz_kept,
           fz_role_held, fz_role_refused, fz_waits);
}

int main(int argc, char **argv) {
    int rounds = argc > 1 ? atoi(argv[1]) : 2000;
    (void)rounds;
    t_start();
    t_slots();
    t_cmd_lock();
    t_order();
    t_both_streams(false);
    t_both_streams(true);
    t_cmd_unanswered();
    t_stranger();
    t_hp_calls_during_page();
    t_refused_key(true);
    t_refused_key(false);
    t_inquiry_while_playing();
    t_drop(true);
    t_drop(false);
    t_handle_reuse();
    t_phone_as_headphones();
    t_pair_while_playing();
    t_sdp();
    t_ble();
    t_target_calls_first();
    for (int slow = 0; slow < 2; slow++) {   // at the firmware's slowest tick too
        g_tick = slow ? 500000 : 100000;
        for (int v = 0; v < 4; v++) t_target_calls_meanwhile(v & 1, v & 2);
        t_target_call_lost(true);
        t_target_call_lost(false);
        for (int v = 0; v < 4; v++) t_lost_end(v);
        t_wish_and_calls();
        t_long_round();
        t_wifi_hold();
        t_both_call();
        t_round_before_hp();
    }
    g_tick = 100000;
    t_sound_devices_no_phone();
    t_store_disagrees();
    t_call_out_then_picked();
    t_input_off_pairs_nobody();
    for (int v = 0; v < 4; v++) t_accept_late(v);
    t_call_forgotten();
    t_exists_late();
    t_accept_then_picked(0);
    t_accept_then_picked(1);
    t_cancel_then_picked();
    t_input_off_takes_no_link();
    t_ring_inputs();
    t_both_call();
    t_round_before_hp();
    t_user_first();
    t_search_waits();
    t_waiting_is_not_calling();
    t_restart_while_waiting();
    t_hp_called_slowly();
    t_one_phone_while_hp_plays();
    t_hp_round_whole();
    t_role(false);
    t_role(true);
    t_role_own_call();
    t_role_not_wanted();
    t_role_late_answer();
    t_role_more();
    t_role_stale();
    t_role_early_kept();
    t_role_corners();
    t_no_mutual_wait();
    t_wait_ends_with_link();
    t_wish_before_waiting_round(false);
    t_wish_before_waiting_round(true);
    t_waiting_call_before_round();
    t_user_call_not_queued();
    t_wish_behind_call_out();
    t_connect_during_search();
    t_disconnect_withdraws();
    t_no_call_in_own_search();
    t_stall(300);
    t_stall(1000);
    t_stall_no_reserve();
    t_reserve_taken();
    t_stall_forever();
    t_reserve_restart();
    t_reserve_corners();
    t_scan();
    t_restart();
    t_rate_change();
    t_short();
    t_fuzz(argc > 1 ? atoi(argv[1]) : 5000);
    return test_summary("bt_duo_test");
}
