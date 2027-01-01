/*
 * bt_src_test.c: the A2DP source role (bt_src.c) and its output tap (bt_tap.c) against simulated
 * headphones: inquiry, a user's connect with pairing, reconnects both ways, stream set-up by either side,
 * sample rate changes, and the media, decoded with the firmware's own SBC decoder and checked for level,
 * pitch, clock and RTP time.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "bt_host.h"
#include "bt_hci.h"
#include "bt_tap.h"
#include "sbc_dec.h"
#include "sbc_enc.h"
#include "test_util.h"
#include "via_duo.h"   // last: with -DTEST_VIA_DUO the host calls below go through the splitter

#define HANDLE 0x000Bu
static BtHost g_h;
static uint32_t g_now;
static const uint8_t k_hp[6] = { 0xBC, 0x9A, 0x78, 0x56, 0x34, 0x12 }, k_tv[6] = { 1, 2, 3, 4, 5, 6 };
static uint8_t g_key[16], g_bond[6];
static int g_have_bond, g_new_bonds;

static bool bond_find(void *c, const uint8_t a[6], uint8_t k[16]) {
    (void)c;
    if (!g_have_bond || memcmp(a, g_bond, 6)) return false;
    memcpy(k, g_key, 16);
    return true;
}
static void bond_new(void *c, const uint8_t a[6], const uint8_t k[16], uint8_t t) {
    (void)c, (void)t;
    memcpy(g_bond, a, 6);
    memcpy(g_key, k, 16);
    g_have_bond = 1;
    g_new_bonds++;
}
static bool bond_at(void *c, uint8_t i, uint8_t a[6]) {
    (void)c;
    if (i || !g_have_bond) return false;
    memcpy(a, g_bond, 6);
    return true;
}
static bool peer_ok(void *c, const uint8_t a[6]) { uint8_t k[16]; return bond_find(c, a, k); }
static void name(char o[32]) { memset(o, 0, 32); memcpy(o, "DSPi", 4); }

// ---- the headphones ----
typedef struct {
    bool present, drives, refuse_start, refuse_suspend, refuse_reconf, mute_reconf, mute_start, only44, hold, forgot, questions;   // drives: they configure us; hold: no credits come back
    uint16_t mtu;
    uint16_t sig_l, med_l;        // our (headphones') CIDs are 0x71 and 0x72; these are the host's
    int chans, asked, starts, confs, reconfs, suspends, closed;
    uint8_t ans[512];             // the last answer on a channel the headphones opened for a question
    uint16_t ans_n, q_l;
    uint8_t cfg[4];
    int held;
    uint8_t reasm[2048];
    uint16_t have;
    // media
    SbcDec dec;
    uint32_t pkts, frames, bad, seq_err, ts_err, samples, ts0, ts_last, smp_last, cross;
    uint16_t seq;
    double sq;
    int peak;
    int16_t prev;
    bool low, dec_on;
    int step;                     // the largest between two samples
    uint16_t last_n;
} Hp;
static Hp hp;
static bool g_inq_no;   // the controller refuses an inquiry
static int g_rejects, g_neg_io, g_pages, g_inq, g_cmds;
static bool g_page_quiet, g_boot_hold;   // a page stays unanswered; Wi-Fi joins from the start

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v, p[1] = (uint8_t)(v >> 8); }
static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }

static void evt(uint8_t code, const void *p, uint8_t n) {
    uint8_t *e = malloc(2u + n);   // exact size: ASan sees a read past the event
    e[0] = code, e[1] = n;
    memcpy(e + 2, p, n);
    bt_host_rx(&g_h, BT_PKT_EVT, e, (uint16_t)(2u + n), g_now);
    free(e);
}
static void cc(uint16_t op, uint8_t st, const uint8_t *r, uint8_t rn) {
    uint8_t p[64] = { 1 };
    wr16(p + 1, op);
    p[3] = st;
    if (rn) memcpy(p + 4, r, rn);
    evt(HCI_EVT_CMD_COMPLETE, p, (uint8_t)(4u + rn));
}
static void cs(uint16_t op, uint8_t st) {
    uint8_t p[4] = { st, 1 };
    wr16(p + 2, op);
    evt(HCI_EVT_CMD_STATUS, p, 4);
}
static void hp_pdu(uint16_t cid, const uint8_t *d, uint16_t n) {
    uint8_t *a = malloc(8u + n);
    wr16(a, HANDLE | 0x2000u);
    wr16(a + 2, (uint16_t)(n + 4u));
    wr16(a + 4, n);
    wr16(a + 6, cid);
    memcpy(a + 8, d, n);
    bt_host_rx(&g_h, BT_PKT_ACL, a, (uint16_t)(8u + n), g_now);
    free(a);
}
static uint8_t g_id = 0x40;
static void hp_sig(uint8_t code, uint8_t id, const uint8_t *d, uint16_t n) {
    uint8_t s[64] = { code, id };
    wr16(s + 2, n);
    memcpy(s + 4, d, n);
    hp_pdu(1, s, (uint16_t)(4u + n));
}
static void hp_av(const uint8_t *d, uint16_t n) { hp_pdu(hp.sig_l, d, n); }
static void hp_conf(uint16_t host_cid) {
    uint8_t d[8] = { 0 };
    wr16(d, host_cid);
    d[4] = 1, d[5] = 2;
    wr16(d + 6, hp.mtu);
    hp_sig(0x04, g_id++, d, 8);
}
static void hp_open_psm(uint8_t psm, uint16_t cid) {
    uint8_t d[4];
    wr16(d, psm);
    wr16(d + 2, cid);
    hp_sig(0x02, g_id++, d, 4);
}
static void hp_open(void) {   // the headphones open an AVDTP channel
    uint8_t d[4];
    wr16(d, 0x19);
    wr16(d + 2, (uint16_t)(0x71 + hp.chans));
    hp_sig(0x02, g_id++, d, 4);
}

static void media(const uint8_t *p, uint16_t n) {
    CHECK(n > 13 && p[0] == 0x80 && p[1] == 0x60 && n <= hp.mtu, "RTP packet of %u", n);
    uint16_t seq = (uint16_t)(p[2] << 8 | p[3]);
    uint32_t ts = be32(p + 4);
    if (hp.pkts) {
        hp.seq_err += seq != (uint16_t)(hp.seq + 1u);
        hp.ts_err += ts != hp.ts_last + hp.smp_last;
    } else {
        hp.ts0 = ts;
    }
    if (!hp.dec_on) sbc_dec_reset(&hp.dec), hp.dec_on = true;   // once a stream: a reset in mid-tone is a jump
    hp.seq = seq;
    hp.ts_last = ts;
    hp.last_n = n;
    hp.pkts++;
    uint16_t o = 13;
    hp.smp_last = 0;
    for (unsigned i = 0; i < (p[12] & 15u); i++) {
        int l = sbc_dec_begin(&hp.dec, p + o, (uint16_t)(n - o));
        if (l <= 0) {
            hp.bad++;
            return;
        }
        int16_t lr[16];
        while (sbc_dec_block16(&hp.dec, lr))
            for (unsigned k = 0; k < hp.dec.h.subbands; k++) {
                int16_t v = lr[2 * k];
                if (abs(v) > hp.peak) hp.peak = abs(v);
                if (v < -30) hp.low = true;   // a crossing by hysteresis: codec noise around zero is none
                hp.cross += hp.low && v > 30;
                if (v > 30) hp.low = false;
                if (abs(v - hp.prev) > hp.step) hp.step = abs(v - hp.prev);
                hp.prev = v;
                hp.sq += (double)v * v;
                hp.samples++;
                hp.smp_last++;
            }
        o = (uint16_t)(o + l);
        hp.frames++;
    }
    CHECK(o == n, "frames fill the packet (%u of %u)", o, n);
}
static void meter(void) { hp.sq = 0, hp.samples = hp.cross = hp.pkts = hp.frames = 0, hp.peak = hp.step = 0; }

static void avdtp(const uint8_t *p, uint16_t n) {
    uint8_t lab = p[0] & 0xF0u, msg = p[0] & 3u, sig = p[1];
    if (msg == 0) {   // a command from the DSPi
        switch (sig) {
        case 1: {   // a source decoy, an AAC sink, an SBC sink in use, the SBC sink
            const uint8_t r[] = { (uint8_t)(lab | 2), 1, 1 << 2, 0x00, 2 << 2, 0x08, 3 << 2 | 2, 0x08, 5 << 2, 0x08 };
            hp_av(r, sizeof r);
            break;
        }
        case 2: case 12: {
            const uint8_t aac[] = { (uint8_t)(lab | 2), sig, 1, 0, 7, 8, 0, 2, 0x80, 1, 0x8C, 0x83, 0xE8, 0 };
            const uint8_t sbc[] = { (uint8_t)(lab | 2), sig, 1, 0, 7, 6, 0, 0, hp.only44 ? 0x2F : 0x3F, 0xFF, 2, 53, 4, 2, 2, 0 };
            CHECK((p[2] >> 2) == 2 || (p[2] >> 2) == 5, "asks a usable sink, not SEID %d", p[2] >> 2);
            if ((p[2] >> 2) == 2) hp_av(aac, sizeof aac);
            else hp_av(sbc, sizeof sbc);
            break;
        }
        case 3: {
            CHECK((p[2] >> 2) == 5 && n >= 14 && p[6] == 7 && p[8] == 0 && p[9] == 0, "configures the SBC sink");
            memcpy(hp.cfg, p + 10, 4);
            hp.confs++;
            const uint8_t r[] = { (uint8_t)(lab | 2), 3 };
            hp_av(r, 2);
            break;
        }
        case 5: {
            CHECK(n == 11 && (p[2] >> 2) == 5 && p[3] == 7 && p[4] == 6 && !p[5] && !p[6], "reconfigures the codec alone");
            if (hp.mute_reconf) break;
            if (hp.refuse_reconf) {
                const uint8_t r[] = { (uint8_t)(lab | 3), 5, 7, 0x29 };
                hp_av(r, 4);
                break;
            }
            CHECK(p[8] == hp.cfg[1] && p[9] == hp.cfg[2] && p[10] == hp.cfg[3] && (p[7] ^ hp.cfg[0]) == 0x30, "only the rate moves");
            memcpy(hp.cfg, p + 7, 4);
            hp.reconfs++;
            const uint8_t r[] = { (uint8_t)(lab | 2), 5 };
            hp_av(r, 2);
            break;
        }
        case 9: {
            hp.suspends++;
            const uint8_t no[] = { (uint8_t)(lab | 3), 9, p[2], 0x31 }, r[] = { (uint8_t)(lab | 2), 9 };
            hp_av(hp.refuse_suspend ? no : r, hp.refuse_suspend ? 4 : 2);
            break;
        }
        case 7: {
            CHECK((p[2] >> 2) == (hp.drives ? 1 : 5) || hp.drives, "starts the endpoint it configured");
            hp.asked++;
            if (hp.mute_start) break;
            if (hp.refuse_start) {
                const uint8_t r[] = { (uint8_t)(lab | 3), 7, p[2], 0x31 };
                hp_av(r, 4);
                break;
            }
            hp.starts++;
            hp.dec_on = false;
            const uint8_t r[] = { (uint8_t)(lab | 2), 7 };
            hp_av(r, 2);
            break;
        }
        default: {
            const uint8_t r[] = { (uint8_t)(lab | 2), sig };
            hp_av(r, 2);
        }
        }
        return;
    }
    if (!hp.drives) return;
    CHECK(msg == 2, "signal %d accepted", sig);
    static const uint8_t caps[] = { 0x20, 2, 1 << 2 }, conf[] = { 0x30, 3, 1 << 2, 5 << 2, 1, 0, 7, 6, 0, 0, 0x11, 0x15, 2, 53, 8, 0 },
                         open[] = { 0x40, 6, 1 << 2 };
    if (sig == 1) {
        CHECK(p[2] == 1 << 2 && p[3] == 0x00, "one source endpoint: %02X %02X", p[2], p[3]);
        hp_av(caps, 3);
    }
    if (sig == 2) hp_av(conf, sizeof conf);
    if (sig == 3) hp_av(open, 3);
    if (sig == 3) memcpy(hp.cfg, conf + 10, 4);
    if (sig == 6) hp_open();
}

static void l2cap(const uint8_t *d, uint16_t n, uint16_t cid) {
    if (cid == 0x71) avdtp(d, n);
    else if (cid == 0x72) media(d, n);
    else if (cid == 0x75) {
        CHECK(n <= sizeof hp.ans, "answer of %u", n);
        memcpy(hp.ans, d, n);
        hp.ans_n = n;
    }
    if (cid != 1) return;
    uint8_t code = d[0], id = d[1], r[8] = { 0 };
    d += 4;
    if (code == 2) {
        CHECK(rd16(d) == 0x19, "opens AVDTP only");
        uint16_t mine = (uint16_t)(0x71 + hp.chans++), theirs = rd16(d + 2);
        if (mine == 0x71) hp.sig_l = theirs;
        else hp.med_l = theirs;
        wr16(r, mine);
        wr16(r + 2, theirs);
        hp_sig(3, id, r, 8);
        hp_conf(theirs);
    } else if (code == 6) {   // a channel of ours is closed
        hp.closed++;
        memcpy(r, d, 4);
        hp_sig(7, id, r, 4);
        if (rd16(d) == 0x71 || rd16(d) == 0x72) hp.chans--;
    } else if (code == 3 && rd16(d + 2) == 0x75) {
        hp.q_l = rd16(d);
        if (!rd16(d + 4)) hp_conf(hp.q_l);
    } else if (code == 3 && rd16(d + 4) == 0) {   // the DSPi took ours
        if (hp.chans++ == 0) hp.sig_l = rd16(d);
        else hp.med_l = rd16(d);
        hp_conf(rd16(d));
    } else if (code == 4) {
        wr16(r, rd16(d) == 0x71 ? hp.sig_l : rd16(d) == 0x75 ? hp.q_l : hp.med_l);
        hp_sig(5, id, r, 6);
        static const uint8_t disc[] = { 0x10, 1 };
        if (rd16(d) == 0x71 && (hp.drives || hp.questions)) hp_av(disc, 2);
    }
}

static void conn_done(const uint8_t *addr, uint8_t st) {
    uint8_t c[11] = { st };
    wr16(c + 1, HANDLE);
    memcpy(c + 3, addr, 6);
    c[9] = 1;
    evt(0x03, c, 11);
}

static void answer(const uint8_t *c) {
    uint16_t op = rd16(c);
    const uint8_t *p = c + 3;
    uint8_t e[24] = { 0 };
    g_cmds++;
    switch (op) {
    case 0x0401: g_inq++; cs(op, g_inq_no ? 0x0C : 0); break;
    case 0x0405:
        g_pages++;
        CHECK(p[12] == 0, "stays central");
        cs(op, 0);
        if (g_page_quiet) break;
        conn_done(p, hp.present && !memcmp(p, k_hp, 6) ? 0 : 0x04);
        break;
    case 0x0409: CHECK(p[6] == 0, "becomes central"); cs(op, 0); conn_done(p, 0); break;
    case 0x040A: g_rejects++; cs(op, 0); break;
    case 0x0406: cs(op, 0); wr16(e + 1, HANDLE); e[3] = 0x16; evt(0x05, e, 4); break;
    case 0x0411: cs(op, 0); evt(0x17, k_hp, 6); break;
    case 0x040B:
        cc(op, 0, p, 6);
        e[0] = hp.forgot ? 0x06 : 0;
        wr16(e + 1, HANDLE);
        evt(0x06, e, 3);
        break;
    case 0x040C: cc(op, 0, p, 6); evt(0x31, k_hp, 6); break;
    case 0x0434: g_neg_io++; cc(op, 0, p, 6); e[0] = 0x18; wr16(e + 1, HANDLE); evt(0x06, e, 3); break;
    case 0x042B: cc(op, 0, p, 6); memcpy(e, k_hp, 6); evt(0x33, e, 10); break;
    case 0x042C:
        cc(op, 0, p, 6);
        memcpy(e, k_hp, 6);
        memset(e + 6, 0x5A, 16);
        e[22] = 4;
        evt(0x18, e, 23);
        memset(e, 0, sizeof e);
        wr16(e + 1, HANDLE);
        evt(0x06, e, 3);
        break;
    case 0x0413: cs(op, 0); wr16(e + 1, HANDLE); e[3] = 1; evt(0x08, e, 4); break;
    case 0x1408: wr16(e, HANDLE); e[2] = 16; cc(op, 0, e, 3); break;
    default: cc(op, 0, NULL, 0); break;
    }
}

static void credit(void) {
    uint8_t p[5] = { 1 };
    wr16(p + 1, HANDLE);
    wr16(p + 3, 1);
    evt(0x13, p, 5);
}
static void pump(void) {
    uint8_t out[1100], type;
    uint16_t n;
    while ((n = bt_host_tx(&g_h, out, sizeof out, &type)) != 0) {
        if (type == BT_PKT_CMD) {
            answer(out);
            continue;
        }
        uint16_t len = rd16(out + 2);
        CHECK(len + 4u == n && len <= g_h.acl_mtu && n + 4u <= 1060u, "ACL packet of %u", n);
        if ((rd16(out) & 0x3000u) == 0x2000u) hp.have = 0;
        memcpy(hp.reasm + hp.have, out + 4, len);
        hp.have = (uint16_t)(hp.have + len);
        if (hp.hold) hp.held++;
        else credit();
        if (hp.have >= 4 && rd16(hp.reasm) + 4u == hp.have) {
            uint8_t copy[2048];
            uint16_t m = rd16(hp.reasm), cid = rd16(hp.reasm + 2);
            memcpy(copy, hp.reasm + 4, m);
            l2cap(copy, m, cid);
        }
    }
}
// ---- the audio pipeline: blocks of 24-bit rows at the pipeline's rate, a tone of its own on each pair ----
static uint32_t g_hz = 44100, g_block = 48;
static bool g_audio;              // an input feeds the pipeline
static double g_ph[4], g_db = -40, g_owed;
static const double k_tone[4] = { 440, 660, 880, 1320 };
static int32_t g_row[2][192];

static void pipeline_block(uint32_t n) {
    bt_tap_begin(n);
    int puts = 0;
    for (unsigned p = 0; p < 4; p++) {
        double step = 2 * M_PI * k_tone[p] / g_hz;
        if (bt_tap.put && bt_tap.pair == p) {
            for (uint32_t i = 0; i < n; i++) g_row[0][i] = (int32_t)(8388607 * pow(10, g_db / 20) * sin(g_ph[p] + step * i));
            for (uint32_t i = 0; i < n; i++) g_row[1][i] = -g_row[0][i];
            bt_tap_put(0, g_row[0], n);
            bt_tap_put(1, g_row[1], n);
            puts++;
        }
        g_ph[p] = fmod(g_ph[p] + step * n, 2 * M_PI);
    }
    CHECK(puts <= 1, "one writer a block");
}

static void run_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms * 5u; i++) {   // a main-loop pass every 200 us
        g_now += 200;
        if (g_audio) g_owed += g_hz * 200e-6;
        while (g_audio && g_owed >= g_block) {
            pipeline_block(g_block);
            g_owed -= g_block;
        }
        if (g_now % 100000u < 200u) bt_host_tick(&g_h, g_now);
        bt_src_run(&g_h, g_now, g_hz);
        pump();
    }
}

static void boot(uint32_t now) {
    BtHostOps o = { 0 };
    o.bond_find = bond_find;
    o.bond_new = bond_new;
    o.bond_at = bond_at;
    o.name = name;
    o.source = true;
    o.peer_ok = peer_ok;
#ifdef DSPI_BT_AAC
    o.aac_off = true;
#endif
#ifdef DSPI_BT_APTX
    o.aptx_off = true;
#endif
    memset(&hp, 0, sizeof hp);
    memset(&bt_tap, 0, sizeof bt_tap);
    g_audio = false;
    hp.present = true;
    hp.mtu = 1005;
    g_now = now;
    bt_host_init(&g_h, &o, BT_SCAN_PAGE, 1021, 8);
    g_h.src.hold = g_boot_hold;
    run_ms(200);
    CHECK(g_h.state == BT_HOST_READY, "host ready");
}

static void check_tone(double hz, double db, uint32_t rate, const char *what) {
    double rms = 20 * log10(sqrt(hp.sq / hp.samples) * sqrt(2) / 32768), f = (double)hp.cross * rate / hp.samples;
    CHECK(fabs(rms - db) < 0.5, "%s: level %.2f dB, want %.2f", what, rms, db);
    CHECK(fabs(f - hz) < 2, "%s: %.1f Hz, want %.1f", what, f, hz);
    double most = 32768 * pow(10, db / 20) * 2 * M_PI * hz / rate;
    CHECK(hp.step < most * 1.3 + 12, "%s: no jumps, largest step %d, the tone's own %.0f", what, hp.step, most);
}

static void t_user_connect(uint32_t now, bool want48) {
    g_have_bond = 0;
    g_new_bonds = g_pages = 0;
    boot(now);
    CHECK(g_pages == 0 && !g_h.connected, "nothing bonded: nobody is paged");
    g_hz = want48 ? 48000 : 44100;
    run_ms(1);
    CHECK(bt_src_connect(&g_h, k_hp, false), "connect taken");
    run_ms(300);
    CHECK(g_h.connected && g_h.encrypted && g_new_bonds == 1, "paired");
    CHECK(g_h.av.state == BT_AV_STREAMING && hp.starts == 1 && hp.confs == 1, "streaming (state %d, %d starts)", g_h.av.state, hp.starts);
    CHECK(hp.cfg[0] == (want48 ? 0x11 : 0x21) && hp.cfg[1] == 0x15 && hp.cfg[3] == 53, "configuration %02X %02X", hp.cfg[0], hp.cfg[1]);
    uint32_t rate = want48 ? 48000 : 44100;
    run_ms(200);
    CHECK(hp.pkts && !hp.peak && g_h.src.quiet, "silence while no input plays: peak %d", hp.peak);
    g_audio = true;
    run_ms(500);
    meter();
    uint32_t skipped = g_h.src.skipped, silent = g_h.src.silent;
    run_ms(20000);
    double err = (double)hp.samples - 20.0 * rate;
    CHECK(fabs(err) <= 1024, "20 s of audio are 20 s of samples: off by %.0f", err);
    CHECK(!hp.bad && !hp.seq_err && !hp.ts_err && g_h.src.skipped == skipped, "clean media: bad %u seq %u ts %u", hp.bad, hp.seq_err, hp.ts_err);
    CHECK(g_h.src.silent == silent, "the audio paces the stream: %u frames of silence", g_h.src.silent - silent);
    CHECK(hp.last_n == 13 + 8 * 119, "eight frames a packet, %u B", hp.last_n);
    CHECK(g_h.src.backlog_max_ms <= 6, "no backlog: %u ms", g_h.src.backlog_max_ms);
    check_tone(440, -40, rate, "tone");
    // The input stops in mid-frame: silence by our clock, no time lost; it returns: audio again.
    uint32_t ts = hp.ts_last, t1 = g_now;
    g_audio = false;
    run_ms(100);
    meter();
    run_ms(5000);
    CHECK(!hp.peak && g_h.src.quiet && !bt_tap_fill(), "silence: peak %d", hp.peak);
    CHECK(fabs((double)hp.samples - 5.0 * rate) <= 1024, "5 s of silence: %u samples", hp.samples);
    g_audio = true;
    run_ms(200);
    meter();
    run_ms(2000);
    CHECK(fabs((double)(hp.ts_last - ts) - (double)(g_now - t1) * rate / 1e6) < 0.06 * rate, "the stream keeps time across it");
    CHECK(!hp.ts_err && !hp.seq_err && g_h.src.skipped == skipped, "without a gap");
    check_tone(440, -40, rate, "tone after the pause");
    // Every pair, chosen while the stream runs.
    for (unsigned p = 0; p < 5; p++) {
        bt_tap.want = (uint8_t)(p % 4);
        run_ms(200);
        meter();
        run_ms(1000);
        CHECK(bt_tap.pair == p % 4, "pair %u", bt_tap.pair);
        check_tone(k_tone[p % 4], -40, rate, "pair");
    }
    CHECK(hp.starts == 1 && !hp.ts_err && !hp.seq_err, "the stream ran through");
    // A stalled link: old audio is skipped, the RTP time keeps to the clock, and the stream goes on.
    uint32_t t0 = g_now, ts0 = hp.ts_last;
    hp.hold = true;
    run_ms(600);
    CHECK(g_h.src.skipped > skipped && g_h.src.backlog_max_ms <= 93, "a stall skips (backlog %u ms)", g_h.src.backlog_max_ms);
    hp.hold = false;
    while (hp.held) hp.held--, credit();
    run_ms(400);
    double want = (double)(g_now - t0) * rate / 1e6, got = (double)(hp.ts_last - ts0);
    CHECK(fabs(want - got) < 0.16 * rate, "RTP time after the stall: %.0f, clock %.0f", got, want);
    CHECK(!hp.bad && !hp.seq_err, "still in sequence");
    uint32_t s = g_h.src.skipped;
    run_ms(1000);
    CHECK(g_h.src.skipped == s, "no skips once the link is back");
    meter();
    run_ms(1000);
    check_tone(440, -40, rate, "tone after the stall");
    // Suspend and Start from the headphones.
    const uint8_t sus[] = { 0x50, 9, 1 << 2 }, sta[] = { 0x60, 7, 1 << 2 };
    hp_av(sus, 3);
    run_ms(50);
    meter();
    run_ms(200);
    CHECK(g_h.av.state == BT_AV_OPEN && !hp.pkts, "suspended: nothing sent");
    hp_av(sta, 3);
    hp.pkts = 0;
    run_ms(200);
    CHECK(g_h.av.state == BT_AV_STREAMING && hp.pkts > 5, "started again: %u packets", hp.pkts);
}

// The pipeline changes its rate with the stream up.
static void t_rate(void) {
    g_have_bond = 1;
    memcpy(g_bond, k_hp, 6);
    g_hz = 44100;
    boot(4000);
    g_audio = true;
    run_ms(500);
    CHECK(g_h.av.state == BT_AV_STREAMING && hp.cfg[0] == 0x21, "44.1 kHz");
    g_hz = 48000;
    run_ms(300);
    CHECK(hp.reconfs == 1 && hp.suspends == 1 && hp.starts == 2 && hp.confs == 1 && !hp.closed && hp.cfg[0] == 0x11,
          "reconfigured in place (%d, %d, %d)", hp.reconfs, hp.suspends, hp.starts);
    meter();
    run_ms(2000);
    check_tone(440, -40, 48000, "at 48 kHz");
    g_hz = 96000;   // no Bluetooth rate: silence, the stream stays
    run_ms(200);
    meter();
    run_ms(1000);
    CHECK(!hp.peak && hp.samples > 47000 && hp.starts == 2 && hp.reconfs == 1, "96 kHz is silence: peak %d, %u samples", hp.peak, hp.samples);
    g_hz = 48000;
    run_ms(200);
    meter();
    run_ms(1000);
    check_tone(440, -40, 48000, "back from 96 kHz");
    // They refuse in one way or another: the audio channels start over, the link stays.
    for (int way = 0; way < 3; way++) {
        hp.refuse_suspend = way == 0, hp.refuse_reconf = way == 1, hp.mute_reconf = way == 2;
        int confs = hp.confs;
        g_hz = g_hz == 48000 ? 44100 : 48000;
        run_ms(4000);
        CHECK(g_h.connected && g_h.av.state == BT_AV_STREAMING && hp.confs == confs + 1, "way %d: set up again (state %d, %d)", way, g_h.av.state, hp.confs - confs);
        CHECK(hp.cfg[0] == (g_hz == 48000 ? 0x11 : 0x21), "way %d: at the new rate", way);
        meter();
        run_ms(1000);
        check_tone(440, -40, g_hz, "after starting over");
    }
    // Headphones without the new rate: one try, then silence, and audio when the rate returns.
    hp.refuse_suspend = hp.mute_reconf = false;
    hp.refuse_reconf = hp.only44 = true;
    g_hz = 44100;
    run_ms(4000);
    CHECK(hp.cfg[0] == 0x21, "44.1 kHz");
    int confs = hp.confs, sus = hp.suspends;
    g_hz = 48000;
    run_ms(10000);
    CHECK(hp.confs == confs + 1 && hp.suspends == sus + 1 && g_h.av.state == BT_AV_STREAMING, "no loop: %d set-ups, %d suspends", hp.confs - confs, hp.suspends - sus);
    meter();
    run_ms(500);
    CHECK(!hp.peak && hp.samples, "silence at the wrong rate");
    g_hz = 44100;
    run_ms(500);
    meter();
    run_ms(1000);
    check_tone(440, -40, 44100, "the rate returned");
    // The rate changes while the headphones suspended the stream themselves.
    hp.only44 = hp.refuse_reconf = false;
    const uint8_t sus_by_them[] = { 0x50, 9, 1 << 2 }, sta[] = { 0x60, 7, 1 << 2 };
    hp_av(sus_by_them, 3);
    run_ms(50);
    g_hz = 48000;
    run_ms(500);
    hp_av(sta, 3);
    run_ms(500);
    meter();
    run_ms(1000);
    check_tone(440, -40, 48000, "changed while suspended");
    g_hz = 44100;
}

// What the headphones ask on channels of their own: our records, and our play status.
static void ask(uint8_t psm, const uint8_t *q, uint16_t n) {
    hp_open_psm(psm, 0x75);
    run_ms(5);
    hp.ans_n = 0;
    hp_pdu(hp.q_l, q, n);
    run_ms(5);
}
static bool has(const uint8_t *d, uint16_t n) {
    for (unsigned i = 0; i + n <= hp.ans_n; i++) if (!memcmp(hp.ans + i, d, n)) return true;
    return false;
}
static void t_questions(void) {
    g_have_bond = 1;
    boot(6000);
    run_ms(500);
    static const uint8_t all[] = { 6, 0, 1, 0, 15, 0x35, 3, 0x19, 0x01, 0x00, 2, 0, 0x35, 5, 0x0A, 0, 0, 0xFF, 0xFF, 0 };
    static const uint8_t src[] = { 0x19, 0x11, 0x0A }, sink[] = { 0x19, 0x11, 0x0B };
    ask(1, all, sizeof all);
    CHECK(has(src, 3) && !has(sink, 3), "our record is a source's (%u B)", hp.ans_n);
    static const uint8_t reg[] = { 0x20, 0x11, 0x0E, 3, 0x48, 0, 0, 0x19, 0x58, 0x31, 0, 0, 5, 1, 0, 0, 0, 0 };
    static const uint8_t playing[] = { 0x22, 0x11, 0x0E, 0x0F, 0x48, 0, 0, 0x19, 0x58, 0x31, 0, 0, 2, 1, 1 };
    g_h.err = 0;
    ask(0x17, reg, sizeof reg);
    CHECK(hp.ans_n == sizeof playing && !memcmp(hp.ans, playing, sizeof playing) && !g_h.err, "play status: playing (err %d)", g_h.err);
    static const uint8_t caps[] = { 0x30, 0x11, 0x0E, 1, 0x48, 0, 0, 0x19, 0x58, 0x10, 0, 0, 1, 3 }, ev[] = { 0x10, 0, 0, 3, 3, 1, 1 };
    hp_pdu(hp.q_l, caps, sizeof caps);
    run_ms(5);
    CHECK(has(ev, sizeof ev), "offers that event alone");
    CHECK(g_h.av.state == BT_AV_STREAMING, "still streaming");
}

// The tap alone: levels, limits, fades without a jump, one skip a stall, any block length.
static void t_tap(void) {
    static int32_t l[192], r[192];
    static int16_t o[2 * BT_TAP_FRAMES];
    memset(&bt_tap, 0, sizeof bt_tap);
    srand(3);
    bt_tap_begin(48);
    CHECK(!bt_tap.put && !bt_tap_fill(), "off: nothing is taken");
    bt_tap.w = bt_tap.r = 0xFFFFFFFFu - 1000u;   // the counters wrap
    bt_tap.on = true;
    for (int i = 0; i < 192; i++) l[i] = 8388607, r[i] = -8388608;
    int prev = 0, jump = 0, got = 0, zero = 0;
    for (int k = 0; k < 400; k++) {
        if (k % 40 == 20) bt_tap.want = (uint8_t)(k / 40 % 4);
        uint32_t n = 1u + (uint32_t)rand() % 192u;
        bt_tap_begin(n);
        CHECK(bt_tap.put, "taken");
        bt_tap_put(0, l, n);
        bt_tap_put(1, r, n);
        uint32_t m = bt_tap_get(o, BT_TAP_FRAMES);
        CHECK(m == n, "%u of %u", m, n);
        for (uint32_t i = 0; i < m; i++) {
            int v = o[2 * i];
            CHECK(v + o[2 * i + 1] <= 1 && v + o[2 * i + 1] >= -1, "left and right: %d %d", v, o[2 * i + 1]);
            if (abs(v - prev) > jump) jump = abs(v - prev);
            zero += v < 80;
            got += v == 32767;
            prev = v;
        }
    }
    CHECK(jump <= 80 && got > 20000 && zero >= 9, "fades: largest step %d, %d at full level, %d near silence", jump, got, zero);
    bt_tap_begin(0);
    CHECK(!bt_tap.put, "a block no output takes");
    bt_tap_begin(10);
    bt_tap_put(0, l, 10);
    bt_tap_put(1, NULL, 10);
    CHECK(bt_tap_get(o, 16) == 10 && o[0] == 32767 && !o[1] && !o[20], "a disabled output is silence, a short read is padded");
    uint32_t before = bt_tap.skipped, taken = 0;
    for (int k = 0; k < 200; k++) {   // nobody reads
        bt_tap_begin(100);
        if (bt_tap.put) bt_tap_put(0, l, 100), bt_tap_put(1, r, 100), taken += 100;
    }
    CHECK(taken == BT_TAP_FRAMES / 100 * 100 && bt_tap.skipped - before == 20000 - taken && bt_tap_fill() == taken, "full: %u taken", taken);
    bt_tap_get(o, 1000);
    bt_tap_begin(100);
    CHECK(!bt_tap.put, "still left out until half is read");
    bt_tap_get(o, 1200);
    bt_tap_begin(100);
    CHECK(bt_tap.put && !bt_tap.gain, "taken again, faded in");
    bt_tap.on = false;
    bt_tap.gain = 0;
    bt_tap_begin(100);
    CHECK(!bt_tap.put, "off again");
}

static void t_reconnect(void) {   // g_have_bond is set by the test before
    g_pages = g_new_bonds = 0;
    boot(5000);
    run_ms(300);
    CHECK(g_pages == 1 && g_h.av.state == BT_AV_STREAMING && !g_new_bonds, "the bonded headphones are fetched at boot");
    // They forgot us: no silent new pairing.
    hp.forgot = true;
    boot(5000);
    hp.forgot = true;
    g_neg_io = 0;
    bt_host_disconnect(&g_h);
    run_ms(300);
    CHECK(!g_h.connected, "link down");
    memset(&hp, 0, sizeof hp);
    hp.present = hp.forgot = true;
    hp.mtu = 1005;
    CHECK(bt_src_connect(&g_h, k_hp, false), "connect");
    run_ms(500);
    CHECK(!g_h.connected && !g_new_bonds && g_h.err == BT_HE_SECURITY, "a stale key fails (err %d)", g_h.err);
    CHECK(bt_src_connect(&g_h, k_hp, true), "connect, pairing afresh");
    run_ms(500);
    CHECK(g_h.av.state == BT_AV_STREAMING && g_new_bonds == 1, "paired afresh");
}

// The link ends as the headphones' doing (switched off, out of reach), not ours.
static void hp_gone(uint8_t reason) {
    uint8_t p[4] = { 0 };
    wr16(p + 1, HANDLE);
    p[3] = reason;
    memset(&hp, 0, sizeof hp);
    hp.mtu = 1005;
    evt(0x05, p, 4);
}

static void t_call_again(void) {   // g_have_bond is set by the test before
    static const uint8_t why[] = { 0x08, 0x13, 0x15 };   // out of reach, their user, their power switch
    for (unsigned i = 0; i < sizeof why; i++) {
        boot(5000);
        run_ms(300);
        CHECK(g_h.av.state == BT_AV_STREAMING, "playing");
        hp_gone(why[i]);
        run_ms(90000);
        CHECK(!g_h.connected, "away");
        hp.present = true;
        run_ms(35000);   // after a minute they are called every 30 s
        CHECK(g_h.av.state == BT_AV_STREAMING, "back on after 90 s, fetched again (reason %02X)", why[i]);
    }
    boot(5000);   // the DSPi was switched on long before them
    hp_gone(0x08);
    boot(5000);
    hp_gone(0x08);
    g_pages = 0;
    run_ms(180000);
    CHECK(g_pages >= 6 && g_pages <= 10, "called now and then while away (%d pages in 180 s)", g_pages);
    run_ms(600000);
    g_pages = 0;
    run_ms(600000);
    CHECK(g_pages >= 8 && g_pages <= 10, "about once a minute later on (%d pages in 10 min)", g_pages);
    g_h.src.hold = true;
    g_pages = 0;
    run_ms(120000);
    CHECK(!g_pages && !bt_src_calling(&g_h), "not while Wi-Fi joins (%d pages)", g_pages);
    g_page_quiet = true;
    g_h.src.hold = false;
    run_ms(200);
    CHECK(g_pages == 1 && bt_src_calling(&g_h), "due once it is over, and in the air until answered (%d pages)", g_pages);
    conn_done(k_hp, 0x04);
    CHECK(!bt_src_calling(&g_h), "over with the time-out");
    g_page_quiet = false;
    // The calls right after the start, and their repeats, wait as well.
    g_boot_hold = true;
    g_pages = 0;
    boot(5000);
    hp.present = false;
    run_ms(20000);
    CHECK(!g_pages, "started while Wi-Fi joins: no call (%d pages)", g_pages);
    g_boot_hold = g_h.src.hold = false;
    run_ms(300);
    CHECK(g_pages == 1, "then called (%d pages)", g_pages);
    boot(5000);
    hp_gone(0x08);                      // lost: paged again and again for a while
    run_ms(1000);
    g_h.src.hold = true;
    g_pages = 0;
    run_ms(60000);
    CHECK(!g_pages, "no repeat while Wi-Fi joins (%d pages)", g_pages);
    g_h.src.hold = false;
    hp.present = true;
    run_ms(300);
    CHECK(g_pages == 1 && g_h.connected, "then fetched (%d pages)", g_pages);

    boot(5000);   // the user's Disconnect holds, until the user or the headphones say otherwise
    run_ms(300);
    bt_src_disconnect(&g_h);
    run_ms(200);
    g_pages = 0;
    run_ms(60000);
    CHECK(!g_h.connected && !g_pages, "not called after Disconnect (%d pages)", g_pages);
    hp.present = false;
    CHECK(bt_src_connect(&g_h, k_hp, false), "connect");
    run_ms(5000);
    memset(&hp, 0, sizeof hp);
    hp.mtu = 1005;
    hp.present = true;
    run_ms(20000);
    CHECK(g_h.av.state == BT_AV_STREAMING, "Connect while they are off: fetched once they are on");

    boot(5000);   // dropped by the DSPi for a Wi-Fi stream, not by the user
    run_ms(300);
    bt_host_disconnect(&g_h);
    run_ms(200);
    memset(&hp, 0, sizeof hp);
    hp.mtu = 1005;
    hp.present = true;
    run_ms(20000);
    CHECK(g_h.av.state == BT_AV_STREAMING, "fetched again after a drop of our own");

    boot(5000);   // they forgot us: asking for ever would not help
    run_ms(300);
    hp_gone(0x13);
    hp.present = hp.forgot = true;
    g_pages = g_new_bonds = 0;
    run_ms(90000);
    CHECK(g_pages == 1 && !g_new_bonds && !g_h.connected, "a refused key is not tried again (%d pages)", g_pages);

    boot(5000);   // not connectable: silent
    run_ms(300);
    hp_gone(0x08);
    bt_host_set_scan(&g_h, 0);
    g_pages = 0;
    run_ms(60000);
    CHECK(!g_pages, "Bluetooth off: no calls");

    boot(5000);   // a search has the radio to itself
    run_ms(300);
    hp_gone(0x08);
    CHECK(bt_src_scan(&g_h, 30), "search");
    run_ms(200);
    g_pages = 0;
    run_ms(30000);
    CHECK(!g_pages, "no calls during a search");
}

static void incoming(const uint8_t *addr) {
    uint8_t p[10];
    memcpy(p, addr, 6);
    p[6] = 0x18, p[7] = 0x04, p[8] = 0x24, p[9] = 1;
    evt(0x04, p, 10);
}

// Headphones that are away: the DSPi's own call to them has failed and the next is some seconds off. What the user
// asks for does not wait for that round to end.
static void t_wish_before_round(void) {   // g_have_bond is set by the test before
    for (int search = 0; search < 2; search++) {
        boot(5000);
        hp_gone(0x08);
        boot(5000);
        hp_gone(0x08);
        g_h.retry = BT_RETRY_ON;   // the pause before the round's retry
        g_h.retry_left = 40;
        g_h.retry_at = g_now + 9000000u;
        g_h.ini = BT_INI(BT_INI_WAIT, 0);
        g_pages = 0;
        hp.present = true;
        if (search) g_h.src.scan_want = 2;
        else memcpy(g_h.src.target, k_hp, 6), g_h.src.page_want = true;
        run_ms(300);
        CHECK(search ? g_h.src.scanning : (g_pages == 1 && g_h.connected), "%s starts at the next tick (%d pages, scanning %d)", search ? "a search" : "a connect", g_pages, g_h.src.scanning);
    }
}

static void t_incoming(void) {
    hp.present = false;
    g_have_bond = 0;
    boot(7000);
    g_rejects = 0;
    incoming(k_tv);
    run_ms(50);
    CHECK(g_rejects == 1 && !g_h.connected, "a stranger is refused");
    g_have_bond = 1;
    memcpy(g_bond, k_hp, 6);
    incoming(k_hp);
    run_ms(2500);   // they connect and wait
    CHECK(g_h.connected && g_h.av.state == BT_AV_STREAMING, "silent headphones are driven (state %d)", g_h.av.state);

    boot(7000);   // fetched by the boot round; drop, then they come and configure us
    bt_host_disconnect(&g_h);
    run_ms(200);
    memset(&hp, 0, sizeof hp);
    hp.mtu = 672;
    hp.drives = true;
    incoming(k_hp);
    pump();
    hp_open();
    run_ms(600);
    CHECK(g_h.av.state == BT_AV_STREAMING && hp.starts == 2 && hp.reconfs == 1 && !hp.confs && hp.cfg[0] == 0x21,
          "configured by them at 48 kHz, moved to the pipeline's rate and started by us (%d, %d, %d)", g_h.av.state, hp.starts, hp.confs);
    CHECK(g_h.src.fpp == (672 - 13) / 119 && hp.pkts && !hp.bad, "their MTU holds %d frames", g_h.src.fpp);

    boot(7000);
    bt_host_disconnect(&g_h);
    run_ms(200);
    memset(&hp, 0, sizeof hp);
    hp.mtu = 895;
    hp.present = hp.questions = true;   // they ask while we configure
    CHECK(bt_src_connect(&g_h, k_hp, false), "connect");
    run_ms(500);
    CHECK(g_h.av.state == BT_AV_STREAMING && hp.pkts, "their Discover does not end ours");
}

static void t_refused(void) {
    g_have_bond = 1;
    boot(9000);
    bt_host_disconnect(&g_h);
    run_ms(200);
    memset(&hp, 0, sizeof hp);
    hp.mtu = 1005;
    hp.present = hp.refuse_start = true;
    CHECK(bt_src_connect(&g_h, k_hp, false), "connect");
    run_ms(500);
    CHECK(g_h.connected && g_h.av.state == BT_AV_OPEN && !hp.pkts && g_h.err == BT_HE_AVDTP, "Start refused: open, nothing sent");
    g_have_bond = 0;
    boot(9000);
    hp.present = false;
    g_pages = 0;
    CHECK(bt_src_connect(&g_h, k_hp, false), "connect");
    run_ms(500);
    CHECK(!g_h.connected && g_pages == 1 && !g_h.src.user && g_h.err == BT_HE_PAGE, "absent: one page, reported");
    g_neg_io = 0;   // a pairing nobody asked for
    evt(0x31, k_tv, 6);
    pump();
    CHECK(g_neg_io == 1, "pairing refused");
}

static bool g_wifi;
static bool start_ok(void *ctx) { (void)ctx; return !g_wifi; }

// A link without a stream is taken up again, a bounded number of times.
static void t_recover(void) {
    g_have_bond = 1;
    boot(20000);
    run_ms(300);
    CHECK(g_h.av.state == BT_AV_STREAMING && g_h.src.claim, "streaming");
    const uint8_t susp[] = { 0x50, 9, 1 << 2 }, clos[] = { 0x60, 8, 1 << 2 };
    int n = hp.starts;
    hp_av(susp, 3);
    pump();
    run_ms(1000);
    CHECK(g_h.av.state == BT_AV_OPEN && hp.starts == n && g_h.src.claim, "suspended by them: left alone at first, still claimed");
    run_ms(5000);
    CHECK(g_h.av.state == BT_AV_STREAMING && hp.starts == n + 1, "then started again (%d)", g_h.av.state);
    hp_av(clos, 3);
    pump();
    run_ms(1000);
    CHECK(g_h.av.state != BT_AV_STREAMING, "closed by them");
    run_ms(6000);
    CHECK(g_h.connected && g_h.av.state == BT_AV_STREAMING && hp.starts == n + 2, "set up afresh on the same link (%d)", g_h.av.state);
    hp.refuse_start = true;
    hp.asked = 0;
    hp_av(susp, 3);
    pump();
    run_ms(60000);
    CHECK(hp.asked >= 3 && hp.asked <= (int)BT_SRC_TRIES && !g_h.ini && g_h.connected && !g_h.src.claim, "refused: given up after %d", hp.asked);

    boot(20000);
    bt_host_disconnect(&g_h);
    run_ms(200);
    memset(&hp, 0, sizeof hp);
    hp.mtu = 1005;
    hp.present = hp.mute_start = true;
    CHECK(bt_src_connect(&g_h, k_hp, false), "connect");
    run_ms(1000);
    CHECK(hp.asked == 1 && BT_INI_PH(g_h.ini) == BT_INI_START, "Start unanswered");
    hp.mute_start = false;
    run_ms(4000);
    CHECK(g_h.av.state == BT_AV_STREAMING, "opened again (%d)", g_h.av.state);

    boot(20000);   // a Wi-Fi stream plays: no Start of ours; one that ran keeps its right
    bt_host_disconnect(&g_h);
    run_ms(200);
    g_h.ops.start_ok = start_ok;
    g_wifi = true;
    memset(&hp, 0, sizeof hp);
    hp.mtu = 1005;
    hp.present = true;
    CHECK(bt_src_connect(&g_h, k_hp, false), "connect");
    run_ms(20000);
    CHECK(g_h.connected && !hp.asked && !g_h.src.claim && !g_h.src.tries, "Wi-Fi plays: not started");
    g_wifi = false;
    run_ms(5500);
    CHECK(g_h.av.state == BT_AV_STREAMING && g_h.src.claim, "it stopped: started");
    g_wifi = true;
    g_hz = 48000;
    run_ms(600);
    CHECK(g_h.av.state == BT_AV_STREAMING && hp.cfg[0] == 0x11, "a rate change does not ask");
    g_hz = 44100;
    g_wifi = false;

    boot(20000);   // others are first: the wish for the target ends
    bt_host_disconnect(&g_h);
    run_ms(200);
    hp.present = false;
    CHECK(bt_src_connect(&g_h, k_tv, false), "connect elsewhere");
    g_h.src.page_want = false, g_h.src.user = true;
    incoming(k_hp);
    run_ms(300);
    CHECK(g_h.connected && !memcmp(g_h.peer, k_hp, 6) && !g_h.src.user && !g_h.src.page_want, "not taken for the target");

    BtHost idle;
    memset(&idle, 0, sizeof idle);
    CHECK(!bt_src_scan(&idle, 8) && !bt_src_connect(&idle, k_hp, false), "before the controller is up: refused");
}

static void t_scan(void) {
    g_have_bond = 0;
    boot(11000);
    g_inq = 0;
    CHECK(bt_src_scan(&g_h, 8), "scan taken");
    run_ms(200);
    CHECK(g_inq == 1 && g_h.src.scanning, "inquiry running");
    uint8_t e[255] = { 1 };
    memcpy(e + 1, k_hp, 6);
    e[9] = 0x04, e[10] = 0x04, e[11] = 0x24;
    e[14] = (uint8_t)-51;
    const uint8_t eir[] = { 3, 3, 0x0B, 0x11, 11, 9, 'W', 'H', '-', '1', '0', '0', '0', 'X', 'M', '4' };
    memcpy(e + 15, eir, sizeof eir);
    evt(0x2F, e, 255);
    evt(0x2F, e, 255);
    e[1] ^= 1, e[10] = 0x01;   // a computer
    evt(0x2F, e, 255);
    CHECK(g_h.src.n_found == 1 && !strcmp(g_h.src.found[0].name, "WH-1000XM4") && g_h.src.found[0].rssi == -51,
          "found %d, '%s' %d dBm", g_h.src.n_found, g_h.src.found[0].name, g_h.src.found[0].rssi);
    const uint8_t two[] = { 2, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2, 1, 1, 0, 0, 0x04, 0x04, 0x24, 0x18, 0x04, 0x24, 0, 0, 0, 0, 0xC0, 0xB0 };
    evt(0x22, two, sizeof two);
    CHECK(g_h.src.n_found == 3 && g_h.src.found[2].addr[0] == 2 && g_h.src.found[2].cod[0] == 0x18 && g_h.src.found[2].rssi == (int8_t)0xB0,
          "results with RSSI");
    for (int i = 0; i < 20; i++) {
        e[1] = (uint8_t)(0x80 + i), e[10] = 0x04;
        evt(0x2F, e, 255);
    }
    CHECK(g_h.src.n_found == BT_SRC_FOUND, "the table is bounded");
    const uint8_t done = 0;
    evt(0x01, &done, 1);
    CHECK(!g_h.src.scanning, "inquiry over");
    g_inq_no = true;
    CHECK(bt_src_scan(&g_h, 8), "scan taken");
    run_ms(200);
    CHECK(g_inq == 2 && !g_h.src.scanning, "inquiry refused");
    g_inq_no = false;
    CHECK(bt_src_scan(&g_h, 8), "scan taken");
    run_ms(200);
    CHECK(g_inq == 3 && g_h.src.scanning, "a refused inquiry does not block the next");
}

// Every SBC configuration: frame length formula against the encoder, and the decoder's own check.
static void t_encoder(void) {
    static const uint8_t rates[2] = { 0x20, 0x10 };
    static SbcDec d;
    for (unsigned r = 0; r < 2; r++) for (unsigned m = 0; m < 4; m++) for (unsigned b = 0; b < 4; b++)
    for (unsigned sb = 0; sb < 2; sb++) for (unsigned al = 0; al < 2; al++) for (unsigned bp = 8; bp <= 53; bp += 9) {
        uint8_t c[4] = { (uint8_t)(rates[r] | 1u << m), (uint8_t)(0x10u << b | 4u << sb | 1u << al), 2, (uint8_t)bp };
        CHECK(sbc_enc_init(c), "init");
        sbc_dec_reset(&d);
        for (int k = 0; k < 4; k++) {
            int16_t pcm[256];
            for (int i = 0; i < 256; i++) pcm[i] = (int16_t)(rand() % 60000 - 30000);
            uint8_t out[600];
            uint16_t n = sbc_enc_frame(pcm, out);
            int32_t l[128], rr[128];
            int s = sbc_dec_frame(&d, out, n, l, rr);
            CHECK(n == sbc_enc_frame_len(c) && s == sbc_enc_samples(c), "config %02X %02X bitpool %u: %u B (formula %u), %d samples", c[0], c[1], bp, n, sbc_enc_frame_len(c), s);
        }
    }
    uint8_t bad[4] = { 0x31, 0x15, 2, 53 };
    CHECK(!sbc_enc_init(bad) && !sbc_enc_frame_len(bad), "two rates are no configuration");
}

static void t_fuzz(int rounds) {
    srand(7);
    for (int r = 0; r < rounds; r++) {
        if (r % 200 == 0) {
            g_have_bond = r % 400 == 0;
            boot((uint32_t)rand());
            bt_src_connect(&g_h, k_hp, rand() & 1);
            run_ms(200);
        }
        uint8_t b[255];
        unsigned n = (unsigned)rand() % 255u;
        for (unsigned i = 0; i < n; i++) b[i] = (uint8_t)rand();
        static const uint8_t codes[] = { 1, 2, 3, 4, 5, 6, 8, 0x13, 0x17, 0x22, 0x2F, 0x31, 0x33, 0x36 };
        int k = rand() % 8;
        if (k < 3) {
            if (n) b[0] = (uint8_t)(rand() % 20);
            evt(codes[(unsigned)rand() % sizeof codes], b, (uint8_t)n);
        } else if (k < 7) {
            if (n > 1) b[0] = (uint8_t)(rand() % 16 << 4 | rand() % 4), b[1] = (uint8_t)(rand() % 14);
            if (n > 2 && rand() % 2) b[2] = 1 << 2;
            if (g_h.connected && g_h.av.sig) hp_pdu(g_h.ch[g_h.av.sig - 1].lcid, b, (uint16_t)(n % 40u));
        } else {
            if (n) b[0] = (uint8_t)(rand() % 12);
            hp_pdu(1, b, (uint16_t)(n % 60u));
        }
        g_now += (uint32_t)rand() % 20000u;
        if (rand() % 50 == 0) g_hz = rand() & 1 ? 44100 : rand() & 1 ? 48000 : 96000;
        if (rand() & 1) pipeline_block(1u + (uint32_t)rand() % 192u);
        bt_src_run(&g_h, g_now, g_hz);
        bt_host_tick(&g_h, g_now);
        uint8_t out[1100], type;   // drained, not answered: the peer is not sane any more
        while (bt_host_tx(&g_h, out, sizeof out, &type)) if (type == BT_PKT_CMD) cc(rd16(out), 0, NULL, 0);
        CHECK(g_h.aclq_len <= BT_ACLQ_BYTES && g_h.cmdq_len <= BT_CMDQ_BYTES && g_h.src.in_pkt <= BT_SRC_FRAMES_MAX && bt_tap_fill() <= BT_TAP_FRAMES, "bounds");
    }
}

int main(int argc, char **argv) {
    t_encoder();
    t_tap();
    t_user_connect(1000, false);
    t_user_connect(0xFFFFFFFFu - 10000000u, true);   // the microsecond clock wraps during the run
    t_rate();
    t_questions();
    t_reconnect();
    t_call_again();
    t_wish_before_round();
    t_incoming();
    t_refused();
    t_recover();
    t_scan();
    t_fuzz(argc > 1 ? atoi(argv[1]) : 5000);
    return test_summary("bt_src_test");
}
