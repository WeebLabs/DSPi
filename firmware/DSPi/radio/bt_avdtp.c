/*
 * bt_avdtp.c: AVDTP of the Bluetooth host (see bt_host.h): the sink endpoints (SBC, AAC, aptX HD, aptX), stream signalling
 * as acceptor and, after a reconnect page, as initiator; delay reports; media packet statistics, and the
 * frames handed to playout (bt_play.c).
 * Protocol: AVDTP 1.3 and A2DP 1.3; research_bluetooth.md 5 and 6.
 */
#include "bt_host.h"
#include "sbc_dec.h"

#include <string.h>

enum { SIG_DISCOVER = 0x01, SIG_GET_CAPS, SIG_SET_CONFIG, SIG_GET_CONFIG, SIG_RECONFIG, SIG_OPEN, SIG_START,
       SIG_CLOSE, SIG_SUSPEND, SIG_ABORT, SIG_SECURITY, SIG_GET_ALL_CAPS, SIG_DELAY_REPORT };
enum { MSG_CMD = 0, MSG_GEN_REJECT, MSG_ACCEPT, MSG_REJECT };
enum { E_BAD_ACP_SEID = 0x12, E_SEP_IN_USE = 0x13, E_UNSUPPORTED_CONFIG = 0x29, E_BAD_STATE = 0x31 };
#define SEID          1u
#define TSEP_SINK     0x08u      // audio, sink; clear in a source's
#define TSEP_OURS(h)  (BT_IS_SRC(h) ? 0x00u : TSEP_SINK)
#define CAT_TRANSPORT 0x01u
#define CAT_CODEC     0x07u
#define CAT_DELAY     0x08u
#ifdef DSPI_BT_SOURCE
#define DELAY_OK(h)   (BT_IS_SRC(h) || (h)->ops.delay_get)   // headphones report theirs to us
#define SRC_PH(ph)    ((ph) >= BT_INI_START)   // the phases only a source has
#else
#define DELAY_OK(h)   ((h)->ops.delay_get)
#define SRC_PH(ph)    false      // the phone sends Start
#endif
#define RELOCK_US     5000000u
#define LEAK_US       5000u      // the line rises 1 us and may fall 5 us per this long (200 and 1000 ppm)
#define WIN_US        1000000u
#define SEQ_DROPOUT   128        // packets a sequence may skip and still be the same stream
#define SEQ_MISORDER  16         // packets behind the expected one that count as old, not a jump
#define SEQ_GAP_US    500000u    // after this long without media, an out-of-window sequence starts afresh

// 44.1 and 48 kHz only (A2DP makes both mandatory for a sink); the pipeline runs neither 16 nor 32 kHz.
// Delay reporting last: Get Capabilities stops before it (AVDTP 1.3 keeps 1.3 categories to Get All).
static const uint8_t k_caps[] = { CAT_TRANSPORT, 0, CAT_CODEC, 6, 0x00, 0x00, 0x3F, 0xFF, 2, BT_SBC_MAX_BITPOOL, CAT_DELAY, 0 };
#define CAPS_BASIC    (sizeof k_caps - 2u)
static const uint16_t k_hyp_ms[BT_HYP] = { 20, 40, 60, 100, 150, 200, 300 };
static const uint16_t k_gap_ms[BT_GAP_BINS - 1] = { 10, 20, 50, 100, 200 };

#ifdef DSPI_BT_AAC
#define SEID_AAC      2u
// MPEG-2 and MPEG-4 AAC LC, 44.1 and 48 kHz, 1 and 2 channels, VBR, 256,000 bit/s (plan section 6.1).
static const uint8_t k_caps_aac[] = { CAT_TRANSPORT, 0, CAT_CODEC, 8, 0x00, 0x02, 0xC0, 0x01, 0x8C, 0x83, 0xE8, 0x00, CAT_DELAY, 0 };

#ifdef DSPI_BT_APTX
#define SEID_APTX     3u
// aptX HD (vendor 0x000000D7, codec 0x0024), 44.1 and 48 kHz, stereo, four reserved bytes zero (AOSP a2dp_vendor_aptx_hd).
static const uint8_t k_caps_aptx[] = { CAT_TRANSPORT, 0, CAT_CODEC, 13, 0x00, 0xFF, 0xD7, 0x00, 0x00, 0x00, 0x24, 0x00, 0x32,
                                       0, 0, 0, 0, CAT_DELAY, 0 };
#define SEID_APTX_LO  4u
// Plain aptX (vendor 0x0000004F, codec 0x0001), same rate and channel byte, nothing after it (AOSP a2dp_vendor_aptx).
static const uint8_t k_caps_aptx_lo[] = { CAT_TRANSPORT, 0, CAT_CODEC, 9, 0x00, 0xFF, 0x4F, 0x00, 0x00, 0x00, 0x01, 0x00, 0x32,
                                          CAT_DELAY, 0 };
#endif

// Every endpoint while idle (SEID 2 and 3 unless switched off); once configured, only the one the stream is on.
static bool seid_ours(const BtHost *h, uint8_t s) {
#ifdef DSPI_BT_APTX
    if (h->av.state == BT_AV_IDLE)
        return s == SEID || (s == SEID_AAC && !h->ops.aac_off) || ((s == SEID_APTX || s == SEID_APTX_LO) && !h->ops.aptx_off);
    return s == (h->av.codec == BT_CODEC_AAC ? SEID_AAC : h->av.codec == BT_CODEC_APTX_HD ? SEID_APTX
                 : h->av.codec == BT_CODEC_APTX ? SEID_APTX_LO : SEID);
#else
    if (h->av.state == BT_AV_IDLE) return s == SEID || (s == SEID_AAC && !h->ops.aac_off);
    return s == (h->av.codec == BT_CODEC_AAC ? SEID_AAC : SEID);
#endif
}
#else
#define seid_ours(h, s) ((s) == SEID)
#endif

static uint16_t be16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }
static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
static bool one_bit(uint8_t v) { return v && !(v & (v - 1u)); }

static bool put(BtHost *h, uint8_t label, uint8_t sig, uint8_t msg, const uint8_t *d, uint16_t n) {
    if (!h->av.sig) return false;
    uint8_t *p = bt_l2_alloc(h, h->ch[h->av.sig - 1u].rcid, (uint16_t)(2u + n));
    if (!p) return false;
    p[0] = (uint8_t)(label << 4 | msg);
    p[1] = sig;
    if (n) memcpy(p + 2, d, n);
    bt_l2_commit(h, (uint16_t)(2u + n));
    return true;
}

static void rsp(BtHost *h, uint8_t label, uint8_t sig, uint8_t msg, const uint8_t *d, uint16_t n) {
    if (put(h, label, sig, msg, d, n) && msg != MSG_ACCEPT) {
        h->n[BT_N_AV_REJECTS]++;
        h->err = BT_HE_AVDTP;
        h->err_status = sig;
    }
}

static void reject1(BtHost *h, uint8_t label, uint8_t sig, uint8_t a, uint8_t b, bool two) {
    uint8_t d[2] = { a, b };
    rsp(h, label, sig, MSG_REJECT, two ? d : d + 1, two ? 2u : 1u);
}

// SBC information element: one choice in every field, rate and bitpools within what we offered.
static bool sbc_ok(const uint8_t *s) {
    return one_bit(s[0] & 0xF0u) && !(s[0] & 0xC0u) && one_bit(s[0] & 0x0Fu) && one_bit(s[1] & 0xF0u) && one_bit(s[1] & 0x0Cu) &&
           one_bit(s[1] & 0x03u) && s[2] >= 2u && s[3] <= BT_SBC_MAX_BITPOOL && s[2] <= s[3];
}


#ifdef DSPI_BT_AAC
static uint32_t aac_bitrate(const uint8_t *c) { return (uint32_t)(c[3] & 0x7Fu) << 16 | (uint32_t)c[4] << 8 | c[5]; }

// AAC information element: one object type (MPEG-2 or MPEG-4 LC), one rate (44.1 or 48 kHz), one channel
// count, and a bitrate of 0 (unknown) or at most what we offered.
static bool aac_ok(const uint8_t *c) {
    bool r44 = c[1] == 0x01u && !(c[2] & 0xF0u), r48 = !c[1] && (c[2] & 0xF0u) == 0x80u;
    uint8_t ch = c[2] & 0x0Fu;
    return one_bit(c[0]) && !(c[0] & 0x3Fu) && (r44 || r48) && (ch == 0x08u || ch == 0x04u) &&
           aac_bitrate(c) <= BT_AAC_MAX_BITRATE;
}

// The element parser starts from the configured rate and channels: an in-band StreamMuxConfig must match them.
static void aac_latm_for(BtAvdtp *a) {
    aac_latm_init(&a->latm, (a->aac[2] & 0x80u) ? 3u : 4u, (a->aac[2] & 0x04u) ? 2u : 1u);
    a->smc_all = true;
}

static uint8_t set_config_aac(BtHost *h, const uint8_t *d, uint16_t n, uint8_t *cat) {
    if (h->av.state != BT_AV_IDLE) return E_SEP_IN_USE;
    const uint8_t *aac = NULL;
    uint8_t dr = 0;
    for (uint16_t o = 2; o + 2u <= n; o = (uint16_t)(o + 2u + d[o + 1])) {
        if (o + 2u + d[o + 1] > n) return E_UNSUPPORTED_CONFIG;
        if (d[o] == CAT_CODEC) {
            *cat = CAT_CODEC;
            if (d[o + 1] != 8 || d[o + 2] != 0x00 || d[o + 3] != 0x02 || !aac_ok(d + o + 4)) return E_UNSUPPORTED_CONFIG;
            aac = d + o + 4;
        } else if (d[o] == CAT_DELAY && !d[o + 1] && h->ops.delay_get) {
            dr = BT_DR_ON;
        } else if (d[o] != CAT_TRANSPORT) {
            *cat = d[o];
            return E_UNSUPPORTED_CONFIG;
        }
    }
    if (!aac) return E_UNSUPPORTED_CONFIG;
    h->av.int_seid = (uint8_t)(d[1] >> 2);
    h->av.codec = BT_CODEC_AAC;
    memcpy(h->av.aac, aac, 6);
    aac_latm_for(&h->av);
    memset(h->av.sbc, 0, sizeof h->av.sbc);
    h->av.state = BT_AV_CONFIGURED;
    h->av.dr = dr;
    h->av.dr_sent = 0;
    return 0;
}
#endif

#ifdef DSPI_BT_APTX
static bool aptx_cfg_ok(uint8_t c) { return ((c & 0xF0u) == 0x20u || (c & 0xF0u) == 0x10u) && (c & 0x0Fu) == 0x02u; }

// The vendor element from its codec type byte: aptX HD's (or plain aptX's) vendor and codec IDs, then the rate byte.
static bool aptx_is(const uint8_t *c, bool hd) {
    return c[0] == 0xFFu && !memcmp(c + 1, (hd ? k_caps_aptx : k_caps_aptx_lo) + 6, 6);
}

// One rate (44.1 or 48 kHz) and stereo; aptX HD's reserved bytes are not checked.
static uint8_t set_config_aptx(BtHost *h, const uint8_t *d, uint16_t n, uint8_t *cat, bool hd) {
    if (h->av.state != BT_AV_IDLE) return E_SEP_IN_USE;
    uint8_t cfg = 0, dr = 0;
    for (uint16_t o = 2; o + 2u <= n; o = (uint16_t)(o + 2u + d[o + 1])) {
        if (o + 2u + d[o + 1] > n) return E_UNSUPPORTED_CONFIG;
        if (d[o] == CAT_CODEC) {
            *cat = CAT_CODEC;
            if (d[o + 1] != (hd ? 13 : 9) || d[o + 2] != 0x00 || !aptx_is(d + o + 3, hd) || !aptx_cfg_ok(d[o + 10]))
                return E_UNSUPPORTED_CONFIG;
            cfg = d[o + 10];
        } else if (d[o] == CAT_DELAY && !d[o + 1] && h->ops.delay_get) {
            dr = BT_DR_ON;
        } else if (d[o] != CAT_TRANSPORT) {
            *cat = d[o];
            return E_UNSUPPORTED_CONFIG;
        }
    }
    if (!cfg) return E_UNSUPPORTED_CONFIG;
    h->av.int_seid = (uint8_t)(d[1] >> 2);
    h->av.codec = hd ? BT_CODEC_APTX_HD : BT_CODEC_APTX;
    h->av.aptx = cfg;
    memset(h->av.sbc, 0, sizeof h->av.sbc);
    h->av.state = BT_AV_CONFIGURED;
    h->av.dr = dr;
    h->av.dr_sent = 0;
    return 0;
}
#endif

static uint8_t set_config(BtHost *h, const uint8_t *d, uint16_t n, uint8_t *cat) {
    *cat = 0;
#ifdef DSPI_BT_APTX
    if (n >= 2 && ((d[0] >> 2) == SEID_APTX || (d[0] >> 2) == SEID_APTX_LO) && !h->ops.aptx_off)
        return set_config_aptx(h, d, n, cat, (d[0] >> 2) == SEID_APTX);
#endif
#ifdef DSPI_BT_AAC
    if (n >= 2 && (d[0] >> 2) == SEID_AAC && !h->ops.aac_off) return set_config_aac(h, d, n, cat);
#endif
    if (n < 2 || (d[0] >> 2) != SEID) return E_BAD_ACP_SEID;
    if (h->av.state != BT_AV_IDLE) return E_SEP_IN_USE;
    const uint8_t *sbc = NULL;
    uint8_t dr = 0;
    for (uint16_t o = 2; o + 2u <= n; o = (uint16_t)(o + 2u + d[o + 1])) {
        if (o + 2u + d[o + 1] > n) return E_UNSUPPORTED_CONFIG;
        if (d[o] == CAT_CODEC) {
            *cat = CAT_CODEC;
            if (d[o + 1] != 6 || d[o + 2] != 0x00 || d[o + 3] != 0x00 || !sbc_ok(d + o + 4)) return E_UNSUPPORTED_CONFIG;
            sbc = d + o + 4;
        } else if (d[o] == CAT_DELAY && !d[o + 1] && DELAY_OK(h)) {
            dr = BT_DR_ON;
        } else if (d[o] != CAT_TRANSPORT) {
            *cat = d[o];
            return E_UNSUPPORTED_CONFIG;
        }
    }
    if (!sbc) return E_UNSUPPORTED_CONFIG;
    h->av.int_seid = (uint8_t)(d[1] >> 2);
    memcpy(h->av.sbc, sbc, 4);
#ifdef DSPI_BT_AAC
    h->av.codec = BT_CODEC_SBC;
#endif
    h->av.state = BT_AV_CONFIGURED;
    h->av.dr = dr;   // the initial report goes after the accept, at the end of the packet (bt_host_rx)
    h->av.dr_sent = 0;
    return 0;
}

// ---- initiator, after a reconnect page: Discover, Get Capabilities, Set Configuration, Open ----

static const uint8_t k_ini_sig[4] = { SIG_DISCOVER, SIG_GET_CAPS, SIG_SET_CONFIG, SIG_OPEN };

// CAPS arg 0 asks Get All Capabilities, to see delay reporting; arg 1 is the plain fallback for AVDTP 1.0 to 1.2.
static uint8_t ini_sig(uint8_t v) {
    uint8_t ph = BT_INI_PH(v);
    if (SRC_PH(ph)) return ph == BT_INI_START ? SIG_START : ph == BT_INI_SUSPEND ? SIG_SUSPEND : SIG_RECONFIG;
    return ph == BT_INI_CAPS && !(v & 1u) ? SIG_GET_ALL_CAPS : k_ini_sig[ph - BT_INI_DISCOVER];
}

static uint8_t low_bit(uint8_t v) { return (uint8_t)(v & -v); }

// Our pick from the phone's SBC capabilities: 44.1 kHz, joint stereo, 16 blocks, 8 subbands, loudness
// first, the bitpool range both sides take. False when nothing overlaps.
static bool sbc_pick(const uint8_t *c, uint8_t out[4]) {
    uint8_t f = c[0] & 0x30u, b = c[1] & 0xF0u, sb = c[1] & 0x0Cu, a = c[1] & 0x03u;
    out[0] = (uint8_t)((f & 0x20u ? 0x20u : f) | low_bit(c[0] & 0x0Fu));
    out[1] = (uint8_t)(low_bit(b) | (sb & 0x04u ? 0x04u : sb) | (a & 0x01u ? 0x01u : a));
    out[2] = c[2] > 2u ? c[2] : 2u;
    out[3] = c[3] < BT_SBC_MAX_BITPOOL ? c[3] : BT_SBC_MAX_BITPOOL;
    return sbc_ok(out);
}
#ifdef DSPI_BT_SOURCE
// A source's rate follows the audio chain: 44.1 kHz is not on offer when 48 is wanted and both are there.
static bool src_pick(const BtHost *h, const uint8_t *c, uint8_t out[4]) {
    uint8_t k[4];
    memcpy(k, c, 4);
    if (BT_IS_SRC(h) && h->src.want48 && (k[0] & 0x10u)) k[0] &= (uint8_t)~0x20u;
    return sbc_pick(k, out);
}
#define SBC_PICK(h, c, out) src_pick(h, c, out)
#else
#define SBC_PICK(h, c, out) sbc_pick(c, out)
#endif

#ifdef DSPI_BT_AAC
// Our pick from the phone's AAC capabilities: MPEG-2 LC, 44.1 kHz and stereo first, VBR when offered,
// the phone's bitrate up to ours (ours when it gives none). False when nothing overlaps.
static bool aac_pick(const uint8_t *c, uint8_t out[6]) {
    uint32_t br = aac_bitrate(c);
    if (!br || br > BT_AAC_MAX_BITRATE) br = BT_AAC_MAX_BITRATE;
    out[0] = c[0] & 0x80u ? 0x80u : c[0] & 0x40u;
    out[1] = c[1] & 0x01u;
    out[2] = (uint8_t)((out[1] ? 0u : c[2] & 0x80u) | (c[2] & 0x04u ? 0x04u : c[2] & 0x08u));
    out[3] = (uint8_t)((c[3] & 0x80u) | br >> 16);
    out[4] = (uint8_t)(br >> 8);
    out[5] = (uint8_t)br;
    return aac_ok(out);
}
#ifdef DSPI_BT_APTX
// Our pick from the phone's aptX HD rate and channel byte: 44.1 kHz first, stereo. 0 when nothing overlaps.
static uint8_t aptx_pick(uint8_t c) {
    uint8_t r = c & 0x20u ? 0x20u : (uint8_t)(c & 0x10u);
    return r && (c & 0x02u) ? (uint8_t)(r | 0x02u) : 0u;
}
#define AV_SEND_MAX 21u
#else
#define AV_SEND_MAX 16u
#endif
#else
#define AV_SEND_MAX 14u
#endif

bool bt_av_send(BtHost *h) {
    uint8_t ph = BT_INI_PH(h->ini), d[AV_SEND_MAX], n = 1;
    BtAvdtp *a = &h->av;
    d[0] = (uint8_t)(a->int_seid << 2);
    if (ph == BT_INI_DISCOVER) n = 0;
#ifdef DSPI_BT_APTX
    if (ph == BT_INI_SETCONF && a->pass == 2u) {
        const uint8_t c[20] = { SEID_APTX << 2, CAT_TRANSPORT, 0, CAT_CODEC, 13, 0x00, 0xFF, 0xD7, 0x00, 0x00, 0x00, 0x24, 0x00,
                                a->aptx, 0, 0, 0, 0, CAT_DELAY, 0 };
        memcpy(d + 1, c, sizeof c);
        n = (h->ini & 1u) ? 21 : 19;
    } else if (ph == BT_INI_SETCONF && a->pass == 3u) {
        const uint8_t c[16] = { SEID_APTX_LO << 2, CAT_TRANSPORT, 0, CAT_CODEC, 9, 0x00, 0xFF, 0x4F, 0x00, 0x00, 0x00, 0x01, 0x00,
                                a->aptx, CAT_DELAY, 0 };
        memcpy(d + 1, c, sizeof c);
        n = (h->ini & 1u) ? 17 : 15;
    } else
#endif
#ifdef DSPI_BT_AAC
    if (ph == BT_INI_SETCONF && !a->pass) {
        const uint8_t c[15] = { SEID_AAC << 2, CAT_TRANSPORT, 0, CAT_CODEC, 8, 0x00, 0x02, a->aac[0], a->aac[1],
                                a->aac[2], a->aac[3], a->aac[4], a->aac[5], CAT_DELAY, 0 };
        memcpy(d + 1, c, sizeof c);
        n = (h->ini & 1u) ? 16 : 14;
    } else
#endif
    if (ph == BT_INI_SETCONF) {
        const uint8_t c[10] = { SEID << 2, CAT_TRANSPORT, 0, CAT_CODEC, 6, 0x00, 0x00, a->sbc[0], a->sbc[1], a->sbc[2] };
        memcpy(d + 1, c, sizeof c);
        d[11] = a->sbc[3];
        d[12] = CAT_DELAY;
        d[13] = 0;
        n = (h->ini & 1u) ? 14 : 12;   // arg 1: the phone offered delay reporting
    }
#ifdef DSPI_BT_SOURCE
    if (ph == BT_INI_RECONF) {
        const uint8_t c[8] = { CAT_CODEC, 6, 0x00, 0x00, (uint8_t)(a->sbc[0] ^ 0x30u), a->sbc[1], a->sbc[2], a->sbc[3] };
        memcpy(d + 1, c, sizeof c);
        n = 9;
    }
#endif
    if (!put(h, ph, ini_sig(h->ini), MSG_CMD, d, n)) return false;
    if (ph == BT_INI_SETCONF) a->state = BT_AV_CONFIGURED;   // ours from here: a phone's Set Configuration finds it in use
#ifdef DSPI_BT_APTX
    if (ph == BT_INI_SETCONF)
        a->codec = a->pass == 2u ? BT_CODEC_APTX_HD : a->pass == 3u ? BT_CODEC_APTX : a->pass ? BT_CODEC_SBC : BT_CODEC_AAC;
#elif defined(DSPI_BT_AAC)
    if (ph == BT_INI_SETCONF) a->codec = a->pass ? BT_CODEC_SBC : BT_CODEC_AAC;   // sbc kept until AAC is accepted
#endif
#ifdef DSPI_BT_AAC
    if (ph == BT_INI_SETCONF && !a->pass) aac_latm_for(a);

#endif
    return true;
}

// The procedure ends with the link and channel up, for the phone to drive.
static void ini_end(BtHost *h, uint8_t sig) {
    h->ini = 0;
    h->err = BT_HE_AVDTP;
    h->err_status = sig;
}

// The source endpoint after int_seid, lowest SEID first: audio, source, not in use. 0 when none.
#ifdef DSPI_BT_SOURCE   // a source looks for sinks
#define OURS_PAR    uint8_t ours,
#define OURS_ARG(h) TSEP_OURS(h),
#else
#define OURS_PAR
#define OURS_ARG(h)
#define ours        TSEP_SINK
#endif
static uint8_t next_source(OURS_PAR const uint8_t *d, uint16_t n, uint8_t after) {
    uint8_t best = 0;
    for (uint16_t i = 0; i + 1u < n; i += 2) {
        uint8_t seid = d[i] >> 2;
        if ((d[i] & 2u) || (d[i + 1] >> 4) != 0 || (d[i + 1] & TSEP_SINK) == ours || seid <= after) continue;
        if (!best || seid < best) best = seid;
    }
    return best;
}
#undef ours

// The first capability of category cat, NULL when none.
static const uint8_t *cap_find(const uint8_t *d, uint16_t n, uint8_t cat) {
    for (uint16_t o = 0; o + 2u <= n && o + 2u + d[o + 1] <= n; o = (uint16_t)(o + 2u + d[o + 1]))
        if (d[o] == cat) return d + o;
    return NULL;
}

static const uint8_t *sbc_caps(const uint8_t *d, uint16_t n) {
    const uint8_t *c = cap_find(d, n, CAT_CODEC);
    return c && c[1] >= 6 && (c[2] >> 4) == 0 && c[3] == 0x00 ? c + 4 : NULL;
}

#ifdef DSPI_BT_AAC
static const uint8_t *aac_caps(const uint8_t *d, uint16_t n) {
    const uint8_t *c = cap_find(d, n, CAT_CODEC);
    return c && c[1] >= 8 && (c[2] >> 4) == 0 && c[3] == 0x02 ? c + 4 : NULL;
}
#endif
#ifdef DSPI_BT_APTX
// The phone's aptX HD (or plain aptX) rate and channel byte, 0 when this source does not offer it.
static uint8_t aptx_caps(const uint8_t *d, uint16_t n, bool hd) {
    const uint8_t *c = cap_find(d, n, CAT_CODEC);
    return c && c[1] >= 9 && (c[2] >> 4) == 0 && aptx_is(c + 3, hd) ? c[10] : 0u;
}
#endif

// An answer to our command: the label is the phase, so anything else is stale. A General Reject of Get
// All Capabilities may carry no signal identifier (AVDTP 1.0), so the label alone matches it.
#ifdef DSPI_BT_AAC
// Pass 0's next listed source after SEID after, 0 when none.
static uint8_t next_src(const BtAvdtp *a, uint8_t after) {
    for (uint8_t s = (uint8_t)(after + 1u); s < 64u; s++)
        if (a->srcs[s >> 3] >> (s & 7u) & 1u) return s;
    return 0;
}

// No AAC: the SBC source pass 0 found, else the plain SBC search from a fresh Discover.
static void sbc_fallback(BtHost *h) {
    BtAvdtp *a = &h->av;
    a->pass = 1;
    a->int_seid = (uint8_t)(a->sbc_at & 0x3Fu);
    if (a->sbc_at) bt_host_ini(h, BT_INI(BT_INI_SETCONF, a->sbc_at >> 7));
    else bt_host_ini(h, BT_INI(BT_INI_DISCOVER, 0));
}
#endif
#ifdef DSPI_BT_APTX
// No aptX HD source, or ours was refused: the plain aptX source pass 2 saw, else the AAC one, else (a refusal
// stopped it early) the AAC search from the first listed source, else SBC.
static void aptx_fallback(BtHost *h, bool all_seen) {
    BtAvdtp *a = &h->av;
    if (a->pass == 2u && a->lo_at) {
        a->pass = 3;
        a->aptx = a->lo_cfg;
        a->int_seid = (uint8_t)(a->lo_at & 0x3Fu);
        bt_host_ini(h, BT_INI(BT_INI_SETCONF, a->lo_at >> 7));
        return;
    }
    a->pass = 0;
    if (!h->ops.aac_off && a->aac_at) {
        a->int_seid = (uint8_t)(a->aac_at & 0x3Fu);
        bt_host_ini(h, BT_INI(BT_INI_SETCONF, a->aac_at >> 7));
    } else if (h->ops.aac_off || all_seen || !(a->int_seid = next_src(a, 0))) {
        sbc_fallback(h);
    } else {
        bt_host_ini(h, BT_INI(BT_INI_CAPS, h->ops.delay_get ? 0 : 1));
    }
}
#endif

static void ini_rsp(BtHost *h, uint8_t label, uint8_t sig, uint8_t msg, uint8_t type, const uint8_t *d, uint16_t n) {
    uint8_t ph = BT_INI_PH(h->ini), v = h->ini;
    bool all = ph == BT_INI_CAPS && !(v & 1u), ok = msg == MSG_ACCEPT && type == 0;
    if (ph < BT_INI_DISCOVER || (ph > BT_INI_OPEN && !SRC_PH(ph)) || !(v & BT_INI_SENT) || label != ph ||
        (sig != ini_sig(v) && !(all && msg == MSG_GEN_REJECT)))
        return;
    BtAvdtp *a = &h->av;
    const uint8_t *c;
    switch (ph) {
    case BT_INI_DISCOVER:
#ifdef DSPI_BT_APTX
        if (ok && a->pass != 1u) {   // passes 2 and 0 ask every listed source in turn without discovering again
            memset(a->srcs, 0, sizeof a->srcs);
            a->sbc_at = a->aac_at = a->lo_at = 0;
            for (uint8_t s = next_source(OURS_ARG(h) d, n, 0); s; s = next_source(OURS_ARG(h) d, n, s)) a->srcs[s >> 3] |= (uint8_t)(1u << (s & 7u));
            a->int_seid = 0;
        }
        if (!ok || !(a->int_seid = a->pass == 1u ? next_source(OURS_ARG(h) d, n, a->int_seid) : next_src(a, 0))) ini_end(h, sig);
#elif defined(DSPI_BT_AAC)
        if (ok && !a->pass) {   // pass 0 asks every listed source in turn without discovering again
            memset(a->srcs, 0, sizeof a->srcs);
            a->sbc_at = 0;
            for (uint8_t s = next_source(OURS_ARG(h) d, n, 0); s; s = next_source(OURS_ARG(h) d, n, s)) a->srcs[s >> 3] |= (uint8_t)(1u << (s & 7u));
            a->int_seid = 0;
        }
        if (!ok || !(a->int_seid = a->pass ? next_source(OURS_ARG(h) d, n, a->int_seid) : next_src(a, 0))) ini_end(h, sig);
#else
        if (!ok || !(a->int_seid = next_source(OURS_ARG(h) d, n, a->int_seid))) ini_end(h, sig);   // no SBC source to use
#endif
        else bt_host_ini(h, BT_INI(BT_INI_CAPS, h->ops.delay_get ? 0 : 1));
        break;
    case BT_INI_CAPS:   // not SBC, or nothing in common: the next endpoint, found by discovering again
#ifdef DSPI_BT_APTX
        if (a->pass == 2u) {   // aptX HD first, across every source; aptX, AAC and SBC remembered for the fallback
            bool dr = all && h->ops.delay_get && cap_find(d, n, CAT_DELAY);
            uint8_t nx;
            if (ok && (a->aptx = aptx_pick(aptx_caps(d, n, true))) != 0) {
                bt_host_ini(h, BT_INI(BT_INI_SETCONF, dr ? 1 : 0));
                break;
            }
            if (all && !ok) {
                bt_host_ini(h, BT_INI(BT_INI_CAPS, 1));
                break;
            }
            if (!a->sbc_at && ok && (c = sbc_caps(d, n)) != NULL && SBC_PICK(h, c, a->sbc))
                a->sbc_at = (uint8_t)(a->int_seid | (dr ? 0x80u : 0u));
            if (!a->aac_at && ok && (c = aac_caps(d, n)) != NULL && aac_pick(c, a->aac))
                a->aac_at = (uint8_t)(a->int_seid | (dr ? 0x80u : 0u));
            if (!a->lo_at && ok && (a->lo_cfg = aptx_pick(aptx_caps(d, n, false))) != 0)
                a->lo_at = (uint8_t)(a->int_seid | (dr ? 0x80u : 0u));
            if ((nx = next_src(a, a->int_seid)) != 0) {
                a->int_seid = nx;
                bt_host_ini(h, BT_INI(BT_INI_CAPS, h->ops.delay_get ? 0 : 1));
            } else {
                aptx_fallback(h, true);
            }
            break;
        }
#endif
#ifdef DSPI_BT_AAC
        if (!a->pass) {   // a phone that answered Get All Capabilities shows the same codec to the plain one
            bool dr = all && h->ops.delay_get && cap_find(d, n, CAT_DELAY);
            uint8_t nx;
            if (ok && (c = aac_caps(d, n)) != NULL && aac_pick(c, a->aac)) {
                bt_host_ini(h, BT_INI(BT_INI_SETCONF, dr ? 1 : 0));
                break;
            }
            if (all && !ok) {
                bt_host_ini(h, BT_INI(BT_INI_CAPS, 1));
                break;
            }
            if (!a->sbc_at && ok && (c = sbc_caps(d, n)) != NULL && SBC_PICK(h, c, a->sbc))
                a->sbc_at = (uint8_t)(a->int_seid | (dr ? 0x80u : 0u));
            if ((nx = next_src(a, a->int_seid)) != 0) {
                a->int_seid = nx;
                bt_host_ini(h, BT_INI(BT_INI_CAPS, h->ops.delay_get ? 0 : 1));
            } else {
                sbc_fallback(h);
            }
            break;
        }
#endif
        if (ok && (c = sbc_caps(d, n)) != NULL && SBC_PICK(h, c, a->sbc))
            bt_host_ini(h, BT_INI(BT_INI_SETCONF, all && h->ops.delay_get && cap_find(d, n, CAT_DELAY) ? 1 : 0));
        else if (all) bt_host_ini(h, BT_INI(BT_INI_CAPS, 1));   // retried as plain Get Capabilities
        else bt_host_ini(h, BT_INI(BT_INI_DISCOVER, 0));
        break;
#ifdef DSPI_BT_SOURCE
    case BT_INI_SUSPEND:
        if (ok || a->state == BT_AV_OPEN) {   // open as well when they suspended it at the same moment
            a->state = BT_AV_OPEN;
            bt_host_ini(h, BT_INI(BT_INI_RECONF, 0));
        } else {
            bt_src_reopen(h);
        }
        break;
    case BT_INI_RECONF:
        if (ok) {
            a->sbc[0] ^= 0x30u;   // the other rate, all else as it was
            bt_host_ini(h, BT_INI(BT_INI_START, 0));
        } else {
            bt_src_reopen(h);
        }
        break;
    case BT_INI_START:
        h->ini = 0;
        if (ok) a->state = BT_AV_STREAMING;   // bt_src_run() takes it from here
        else if (a->state != BT_AV_STREAMING) ini_end(h, sig);   // open, for the headphones to start
        break;
#endif
    case BT_INI_SETCONF:
        if (ok) {
#ifdef DSPI_BT_APTX
            if (a->codec != BT_CODEC_SBC) memset(a->sbc, 0, sizeof a->sbc);
#elif defined(DSPI_BT_AAC)
            if (a->codec == BT_CODEC_AAC) memset(a->sbc, 0, sizeof a->sbc);
#endif
            a->dr = (v & 1u) ? BT_DR_ON : 0;
            a->dr_sent = 0;
            bt_av_kick(h, h->now_us);   // the initial report goes before Open
            bt_host_ini(h, BT_INI(BT_INI_OPEN, 0));
        } else {
            a->state = BT_AV_IDLE;
#ifdef DSPI_BT_APTX
            if (a->pass == 2u) {   // aptX HD refused
                aptx_fallback(h, false);
                break;
            }
            if (a->pass == 3u) {   // plain aptX refused
                a->pass = 2u;
                a->lo_at = 0;
                aptx_fallback(h, false);
                break;
            }
#endif
#ifdef DSPI_BT_AAC
            if (!a->pass) {   // AAC refused
                sbc_fallback(h);
                break;
            }
#endif
            ini_end(h, sig);
        }
        break;
    default:
        if (ok) {
            a->state = BT_AV_OPEN;
            bt_host_ini(h, BT_INI(BT_INI_L2MEDIA, 0));   // the Open initiator opens the media channel
        } else {
            ini_end(h, sig);
        }
        break;
    }
}

static void signal(BtHost *h, const uint8_t *p, uint16_t n) {
    if (n < 2) return;
    uint8_t label = p[0] >> 4, type = (uint8_t)((p[0] >> 2) & 3u), msg = p[0] & 3u, sig = p[1] & 0x3Fu;
    if (msg != MSG_CMD) {
        if (label == BT_DR_LABEL && sig == SIG_DELAY_REPORT && (h->av.dr & BT_DR_SENT))
            h->av.dr = (uint8_t)((h->av.dr & ~(BT_DR_ACK | BT_DR_NAK)) | (msg == MSG_ACCEPT ? BT_DR_ACK : BT_DR_NAK));
        else
            ini_rsp(h, label, sig, msg, type, p + 2, (uint16_t)(n - 2u));
        return;
    }
    h->n[BT_N_AV_SIGNALS]++;
    // The phone signalling first wins; past our Set Configuration only a stream change it makes stops us.
    uint8_t ph = BT_INI_PH(h->ini), before = h->av.state;
    bool ini = ph >= BT_INI_DISCOVER && ph <= BT_INI_L2MEDIA;
    bool committed = ph > BT_INI_SETCONF || (ph == BT_INI_SETCONF && (h->ini & BT_INI_SENT));
    // Headphones may ask questions while we drive; a configuration of theirs ends it below.
    if (ini && !committed && !BT_IS_SRC(h)) h->ini = 0;
    if (type != 0) {   // fragmented commands: nothing this endpoint takes is that long
        rsp(h, label, sig, MSG_GEN_REJECT, NULL, 0);
        return;
    }
    const uint8_t *d = p + 2;
    uint16_t dn = (uint16_t)(n - 2u);
    bool seid_ok = dn >= 1 && seid_ours(h, d[0] >> 2);
    uint8_t st = h->av.state, e, cat;
    switch (sig) {
    case SIG_DISCOVER: {
#ifdef DSPI_BT_APTX
        uint8_t use = st != BT_AV_IDLE ? 2u : 0u, k = 2;   // one decoder: a configured stream takes every endpoint
        uint8_t info[8] = { (uint8_t)(SEID << 2 | use), TSEP_OURS(h) };
        if (!h->ops.aac_off) {
            info[k++] = (uint8_t)(SEID_AAC << 2 | use);
            info[k++] = 0x08;
        }
        if (!h->ops.aptx_off) {
            info[k++] = (uint8_t)(SEID_APTX << 2 | use);
            info[k++] = 0x08;
            info[k++] = (uint8_t)(SEID_APTX_LO << 2 | use);
            info[k++] = 0x08;
        }
        rsp(h, label, sig, MSG_ACCEPT, info, k);
#elif defined(DSPI_BT_AAC)
        uint8_t use = st != BT_AV_IDLE ? 2u : 0u;   // one decoder: a configured stream takes both endpoints
        uint8_t info[4] = { (uint8_t)(SEID << 2 | use), TSEP_OURS(h), (uint8_t)(SEID_AAC << 2 | use), 0x08 };
        rsp(h, label, sig, MSG_ACCEPT, info, h->ops.aac_off ? 2u : 4u);
#else
        uint8_t info[2] = { (uint8_t)(SEID << 2 | (st != BT_AV_IDLE ? 2u : 0u)), TSEP_OURS(h) };   // audio, sink
        rsp(h, label, sig, MSG_ACCEPT, info, 2);
#endif
        break;
    }
    case SIG_GET_CAPS:
    case SIG_GET_ALL_CAPS:
#ifdef DSPI_BT_APTX
        if (dn >= 1 && (d[0] >> 2) == SEID_APTX && !h->ops.aptx_off) {
            rsp(h, label, sig, MSG_ACCEPT, k_caps_aptx, sig == SIG_GET_ALL_CAPS && h->ops.delay_get ? sizeof k_caps_aptx : sizeof k_caps_aptx - 2u);
            break;
        }
        if (dn >= 1 && (d[0] >> 2) == SEID_APTX_LO && !h->ops.aptx_off) {
            rsp(h, label, sig, MSG_ACCEPT, k_caps_aptx_lo,
                sig == SIG_GET_ALL_CAPS && h->ops.delay_get ? sizeof k_caps_aptx_lo : sizeof k_caps_aptx_lo - 2u);
            break;
        }
#endif
#ifdef DSPI_BT_AAC
        if (dn >= 1 && (d[0] >> 2) == SEID_AAC && !h->ops.aac_off) {   // capabilities hold whatever the state
            rsp(h, label, sig, MSG_ACCEPT, k_caps_aac, sig == SIG_GET_ALL_CAPS && h->ops.delay_get ? sizeof k_caps_aac : sizeof k_caps_aac - 2u);
            break;
        }
        seid_ok = dn >= 1 && (d[0] >> 2) == SEID;
#endif
        if (seid_ok) rsp(h, label, sig, MSG_ACCEPT, k_caps, sig == SIG_GET_ALL_CAPS && h->ops.delay_get ? sizeof k_caps : CAPS_BASIC);
        else reject1(h, label, sig, 0, E_BAD_ACP_SEID, false);
        break;
    case SIG_SET_CONFIG:
        e = set_config(h, d, dn, &cat);
        if (e) reject1(h, label, sig, cat, e, true);
        else rsp(h, label, sig, MSG_ACCEPT, NULL, 0);
        break;
    case SIG_GET_CONFIG:
#ifdef DSPI_BT_APTX
        if (seid_ok && st != BT_AV_IDLE && h->av.codec == BT_CODEC_APTX_HD) {
            uint8_t c[19];
            memcpy(c, k_caps_aptx, sizeof c);
            c[12] = h->av.aptx;
            rsp(h, label, sig, MSG_ACCEPT, c, (h->av.dr & BT_DR_ON) ? 19u : 17u);
            break;
        }
        if (seid_ok && st != BT_AV_IDLE && h->av.codec == BT_CODEC_APTX) {
            uint8_t c[15];
            memcpy(c, k_caps_aptx_lo, sizeof c);
            c[12] = h->av.aptx;
            rsp(h, label, sig, MSG_ACCEPT, c, (h->av.dr & BT_DR_ON) ? 15u : 13u);
            break;
        }
#endif
#ifdef DSPI_BT_AAC
        if (seid_ok && st != BT_AV_IDLE && h->av.codec == BT_CODEC_AAC) {
            uint8_t c[14] = { [12] = CAT_DELAY };
            memcpy(c, k_caps_aac, 6);
            memcpy(c + 6, h->av.aac, 6);
            rsp(h, label, sig, MSG_ACCEPT, c, (h->av.dr & BT_DR_ON) ? 14u : 12u);
            break;
        }
#endif
        if (seid_ok && st != BT_AV_IDLE) {
            uint8_t c[12] = { [10] = CAT_DELAY };
            memcpy(c, k_caps, 6);
            memcpy(c + 6, h->av.sbc, 4);
            rsp(h, label, sig, MSG_ACCEPT, c, (h->av.dr & BT_DR_ON) ? 12u : 10u);
        } else {
            reject1(h, label, sig, 0, seid_ok ? E_BAD_STATE : E_BAD_ACP_SEID, false);
        }
        break;
    case SIG_RECONFIG:
        reject1(h, label, sig, CAT_CODEC, seid_ok ? E_UNSUPPORTED_CONFIG : E_BAD_ACP_SEID, true);
        break;
    case SIG_OPEN:
        if (seid_ok && st == BT_AV_CONFIGURED) {
            h->av.state = BT_AV_OPEN;
            rsp(h, label, sig, MSG_ACCEPT, NULL, 0);
        } else {
            reject1(h, label, sig, 0, seid_ok ? E_BAD_STATE : E_BAD_ACP_SEID, false);
        }
        break;
    case SIG_START:
#ifdef DSPI_BT_SOURCE
        if (BT_IS_SRC(h)) {
            if (seid_ok && (st == BT_AV_OPEN || st == BT_AV_STREAMING) && h->av.media) {   // ours may be out as well
                h->av.state = BT_AV_STREAMING;
                rsp(h, label, sig, MSG_ACCEPT, NULL, 0);
            } else {
                reject1(h, label, sig, dn ? d[0] : 0, seid_ok ? E_BAD_STATE : E_BAD_ACP_SEID, true);
            }
            break;
        }
#endif
        if (seid_ok && st == BT_AV_OPEN && h->av.media && (!h->ops.start_ok || h->ops.start_ok(h->ops.ctx))) {
            h->av.state = BT_AV_STREAMING;
            h->av.timed = false;
            h->av.seq_ok = false;   // phones restart or jump the RTP sequence at a start (iPhone)
            h->av.last_us = 0;
            h->av.hyp_prev = 0;
            h->ms.starts++;
            rsp(h, label, sig, MSG_ACCEPT, NULL, 0);
        } else {
            reject1(h, label, sig, dn ? d[0] : 0, seid_ok ? E_BAD_STATE : E_BAD_ACP_SEID, true);
        }
        break;
    case SIG_SUSPEND:
        if (seid_ok && st == BT_AV_STREAMING) {
            h->av.state = BT_AV_OPEN;
            rsp(h, label, sig, MSG_ACCEPT, NULL, 0);
        } else {
            reject1(h, label, sig, dn ? d[0] : 0, seid_ok ? E_BAD_STATE : E_BAD_ACP_SEID, true);
        }
        break;
    case SIG_CLOSE:
        if (seid_ok && (st == BT_AV_OPEN || st == BT_AV_STREAMING)) {
            h->av.state = BT_AV_IDLE;   // the peer then releases the media channel
            rsp(h, label, sig, MSG_ACCEPT, NULL, 0);
        } else {
            reject1(h, label, sig, 0, seid_ok ? E_BAD_STATE : E_BAD_ACP_SEID, false);
        }
        break;
    case SIG_ABORT:
        h->av.state = BT_AV_IDLE;
        rsp(h, label, sig, MSG_ACCEPT, NULL, 0);
        break;
#ifdef DSPI_BT_SOURCE
    case SIG_DELAY_REPORT:
        rsp(h, label, sig, BT_IS_SRC(h) ? MSG_ACCEPT : MSG_GEN_REJECT, NULL, 0);
        break;
#endif
    default:   // security control, delay report (a source's signal) and anything newer
        rsp(h, label, sig, MSG_GEN_REJECT, NULL, 0);
        break;
    }
    if (ini && h->av.state != before) h->ini = 0;
}

static const uint32_t k_rates[4] = { 16000u, 32000u, 44100u, 48000u };
enum { CUT_NONE, CUT_START, CUT_JUMP };   // what came before a packet: its stream, nothing (a start), or a sequence jump

// Media time is counted in SBC samples, not RTP time: phones differ in RTP units and send a burst at
// start. lost: packets missing just before this one, assumed to be as long as it.
static void timing(BtHost *h, uint32_t ts, uint16_t smp, uint16_t lost, uint32_t rate) {
    BtAvdtp *a = &h->av;
    BtMediaStats *m = &h->ms;
    uint32_t now = h->now_us;
    if (a->last_us) {
        uint32_t gap = now - a->last_us;
        unsigned b = 0;
        while (b < BT_GAP_BINS - 1u && gap >= k_gap_ms[b] * 1000u) b++;
        m->hist[b]++;
        if (gap > m->max_gap_us) m->max_gap_us = gap;
    }
    a->last_us = now ? now : 1u;
    if (a->timed && !lost && a->smp_prev) {
        uint32_t q = (uint32_t)(((uint64_t)(ts - a->ts_prev) << 8) / a->smp_prev);
        m->rtp_q8 = (uint16_t)(q > 0xFFFFu ? 0xFFFFu : q);
    }
    a->ts_prev = ts;
    a->smp_prev = smp;
    if (!a->timed) {
        a->timed = true;
        a->pos = smp;
        a->t0_us = a->floor_t = a->win_t = now;
        a->late_min = a->win_min[0] = a->win_min[1] = 0;
        return;
    }
    a->pos += (uint32_t)lost * smp;
    uint32_t media_us = (uint32_t)((uint64_t)a->pos * 1000000u / rate);
    a->pos += smp;
    int32_t l = (int32_t)((now - a->t0_us) - media_us);
    if (now - a->win_t >= WIN_US) {   // two one-second buckets: the line's target is their minimum
        a->win_t = now;
        a->win_min[1] = a->win_min[0];
        a->win_min[0] = l;
    }
    if (l < a->win_min[0]) a->win_min[0] = l;
    int32_t target = a->win_min[0] < a->win_min[1] ? a->win_min[0] : a->win_min[1];
    uint32_t up = (now - a->floor_t) / LEAK_US;
    a->floor_t += up * LEAK_US;
    int64_t line = a->late_min;
    if (target > line) line = target < line + up ? target : line + up;
    else line = target > line - 5 * (int64_t)up ? target : line - 5 * (int64_t)up;
    a->late_min = (int32_t)line;
    int64_t dl = (int64_t)l - a->late_min;
    if (dl < 0) dl = 0;
    if (dl > (int64_t)RELOCK_US) {   // seconds behind: a stall the phone never reported, start a new line
        a->timed = false;
        return;
    }
    uint32_t late = (uint32_t)dl;
    if (late > m->worst_late_us) m->worst_late_us = late;
    for (unsigned i = 0; i < BT_HYP; i++) {
        uint8_t bit = (uint8_t)(1u << i);
        if (late > k_hyp_ms[i] * 1000u) {
            m->hyp_miss[i]++;
            if (!(a->hyp_prev & bit)) m->hyp_ev[i]++;
            a->hyp_prev |= bit;
        } else {
            a->hyp_prev &= (uint8_t)~bit;
        }
    }
}

#ifdef DSPI_BT_AAC
static uint16_t sat16(uint32_t v) { return (uint16_t)(v < 0xFFFFu ? v : 0xFFFFu); }
#endif

#ifdef DSPI_BT_AAC
static void aac_piece(BtHost *h, const uint8_t *d, uint16_t n, uint8_t flags) {
    if (h->av.state == BT_AV_STREAMING && h->ops.media_aac) h->ops.media_aac(h->ops.ctx, d, n, h->av.need, flags);
}

// A loss is reported at the next element start: the elements between it and the last one begun, from
// RTP time over the learned step, kept within what the lost packets and refused headers could have held.
static void aac_lost(BtHost *h) {
    BtAvdtp *a = &h->av;
    uint32_t hi = (uint32_t)a->tl + a->refused, b;
    if (a->aborted && hi > a->refused) hi--;   // one lost packet was the aborted element's own
    bool unsure = !a->beg_ok || (!a->step && a->frag), unknown = unsure;
    b = hi;
    if (!unsure && a->step) {
        uint32_t d = a->ts_el - a->ts_beg;
        uint32_t e = d < 0x80000000u ? (uint32_t)((((uint64_t)d << 9) / a->step + 1u) >> 1) : 0u;
        b = e ? e - 1u : 0u;
        unsure = b < a->refused || b > hi;
        b = b < a->refused ? a->refused : b > hi ? hi : b;
    }   // else, with no step yet and nothing fragmented: one element a packet
    uint32_t n = unknown ? 0u : b + a->aborted;
    if (n > BT_AAC_LOST_MAX) {
        n = 0;
        unsure = true;
    }
    if (!n && !unsure) return;   // a sequence gap that carried no media time
    h->ms.lost += n;
    h->ms.lost_unsure += unsure;
    if (h->av.state == BT_AV_STREAMING && h->ops.media_aac)
        h->ops.media_aac(h->ops.ctx, NULL, 0, (uint16_t)(n | (unsure ? BT_AAC_UNSURE : 0u)), BT_AAC_LOST);
}

// Steps between consecutive elements; 0 is kept (a second element in a packet), a jump past two steps is not.
static void aac_step_learn(BtAvdtp *a) {
    uint32_t d = a->ts_el - a->ts_beg;
    if (!a->step) {
        if (d && d < 0x10000u) a->step = d << 8;
    } else if (d <= 2u * (a->step >> 8) + 1u) {
        a->step = (uint32_t)((int32_t)a->step + (((int32_t)(d << 8) - (int32_t)a->step) >> 4));
    }
}

// One media packet of an AAC stream: LATM elements end where their header says, which may be in a later
// packet; the marker bit is checked against that, never trusted. Rules: current_architecture.md "Bluetooth AAC stream".
static void aac_media(BtHost *h, const uint8_t *p, uint16_t hl, uint16_t n, uint16_t lost, uint8_t cut) {
    BtAvdtp *a = &h->av;
    BtMediaStats *m = &h->ms;
    const uint8_t *f = p + hl;
    uint16_t fn = (uint16_t)(n - hl), o = 0, started = 0;
    uint32_t ts = be32(p + 4);
    rate_win_add(&m->aac_rate, h->now_us, fn);
    if (cut || lost) {   // what was open is gone; this packet may be the rest of an element whose start was lost
        bool inside = (a->need || a->hn) && ts == a->ts_cur;
        if (a->need) aac_piece(h, NULL, 0, BT_AAC_ABORT);
        a->aborted = a->aborted || a->need;
        a->need = a->have = 0;
        a->hn = 0;
        a->gap = true;
        a->tl = cut == CUT_START ? 0u : sat16((uint32_t)a->tl + lost);
        a->resync = cut != CUT_START;
        a->skip = a->resync && inside;
        a->ts_skip = ts;
        a->lpend = cut != CUT_START;
        if (cut) {   // a new stream, or a sequence jump: RTP time before it says nothing
            a->beg_ok = a->aborted = false;
            a->refused = 0;
        }
        if (cut == CUT_START) {
            a->step = 0;
            a->frag = false;
        }
    }
    if (a->skip) {
        if (ts == a->ts_skip) {
            m->aac_skipped++;
            return;
        }
        a->skip = false;
    }
    while (o < fn) {
        uint8_t fl = 0;
        if (!a->need) {   // an element starts: its header, gathered across packets when it must be
            uint16_t k = (uint16_t)(fn - o < BT_AAC_HDR - a->hn ? fn - o : BT_AAC_HDR - a->hn);
            memcpy(a->hdr + a->hn, f + o, k);
            AacBits b;
            aac_bits_init(&b, a->hdr, BT_AAC_HDR, 0, (uint32_t)(a->hn + k));
            int sz = aac_latm_size(&a->latm, &b);
            if (!a->hn) {
                a->ts_cur = ts;
                a->ts_el = ts + (uint32_t)(((uint64_t)started * a->step) >> 8);
            }
            if (sz == AAC_E_SHORT && a->hn + k < BT_AAC_HDR) {
                a->hn = (uint8_t)(a->hn + k);
                break;
            }
            bool same = a->hdr[0] & 0x80u;   // useSameStreamMux: a lost element's rest passes for one too easily
            if (sz < 0 || sz > (int)BT_AAC_ELEM_MAX || sz <= (int)a->hn || (same && a->resync && a->smc_all)) {   // no way to the next element in this frame
                if (a->resync) m->aac_skipped++;
                else {
                    m->aac_hdr_errs++;
                    m->frame_errs++;
                    a->lpend = true;
                    if (a->refused < 0xFFu) a->refused++;
                }
                a->hn = 0;
                a->gap = a->skip = true;
                a->resync = false;
                a->ts_skip = ts;
                break;
            }
            if (same) a->smc_all = false;
            if (a->lpend) aac_lost(h);
            else if (a->beg_ok) aac_step_learn(a);
            a->ts_beg = a->ts_el;
            a->beg_ok = true;
            a->lpend = a->aborted = false;
            a->refused = 0;
            fl = (uint8_t)(BT_AAC_BEGIN | (a->gap ? BT_AAC_GAP : 0u));
            a->gap = a->resync = false;
            a->need = (uint16_t)sz;
            a->have = 0;
            started++;
            if (a->hn) {   // bytes held from earlier packets go first
                aac_piece(h, a->hdr, a->hn, fl);
                a->have = a->hn;
                a->hn = 0;
                fl = 0;
            }
        }
        uint16_t k = (uint16_t)(a->need - a->have < fn - o ? a->need - a->have : fn - o);
        aac_piece(h, f + o, k, fl);
        a->have = (uint16_t)(a->have + k);
        o = (uint16_t)(o + k);
        if (a->have == a->need) a->need = a->have = 0;
    }
    if (a->need || a->hn) a->frag = true;
    if ((p[1] & 0x80u) && (a->need || a->hn)) m->aac_mark_mis++;
    if (!started) return;
    m->frames += started;
    m->aac_elems += started;
    if (a->state == BT_AV_STREAMING)
        timing(h, ts, (uint16_t)(started < 60u ? started * AAC_FRAME : 60u * AAC_FRAME), a->tl, (a->aac[2] & 0x80u) ? 48000u : 44100u);
    a->tl = 0;
}
#endif


#ifdef DSPI_BT_APTX
static void sbc_step_learn(BtAvdtp *a, uint32_t ts, uint16_t spf);

// aptX HD blocks lost before this packet, reported ahead of it: RTP time over the learned step per block,
// kept within what the lost and refused packets could carry at this stream's packet sizes.
static void aptx_lost(BtHost *h, uint32_t ts, uint16_t lost, bool jump) {
    BtAvdtp *a = &h->av;
    uint32_t pk = (uint32_t)lost + a->refused, c = a->smp_prev / 4u, n = 0;
    uint32_t lo = pk * a->bpp_lo, hi = pk * a->bpp_hi;
    bool unsure = jump || !a->bpp_hi || !c;   // nothing of this stream to count from: unknown
    if (unsure) {
    } else if (a->step) {
        uint32_t d = ts - a->ts_prev;
        uint32_t e = d < 0x80000000u ? (uint32_t)((((uint64_t)d << 13) / a->step + 1u) >> 1) : 0u;
        n = e > c ? e - c : 0u;
        unsure = n < lo || n > hi;
        n = n < lo ? lo : n > hi ? hi : n;
    } else {   // no step yet: the packets lost at the size this stream sends
        n = pk * c;
        unsure = a->bpp_lo != a->bpp_hi;
    }
    if (n * 4u > BT_LOST_MAX_SMP) {
        n = 0;
        unsure = true;
    }
    a->refused = 0;
    if (!n && !unsure) return;
    h->ms.lost += n;
    h->ms.lost_unsure += unsure;
    if (h->ops.media_aptx) h->ops.media_aptx(h->ops.ctx, NULL, 0, (uint16_t)(n | (unsure ? BT_LOST_UNSURE : 0u)));
}

// One media packet of an aptX HD stream: the RTP header, then whole blocks and nothing else (AOSP sends no
// payload header). A packet that is not whole blocks is refused and its time counted at the next.
static void aptx_media(BtHost *h, const uint8_t *p, uint16_t hl, uint16_t n, uint16_t lost, uint8_t cut) {
    BtAvdtp *a = &h->av;
    BtMediaStats *m = &h->ms;
    uint16_t fn = (uint16_t)(n - hl), blocks = (uint16_t)(fn / BT_APTX_BLOCK);
    bool streaming = a->state == BT_AV_STREAMING;
    rate_win_add(&m->aac_rate, h->now_us, fn);
    if (cut || !streaming) {   // RTP time before a cut says nothing; a start learns the step afresh
        a->bpp_lo = a->bpp_hi = 0;
        a->refused = 0;
        if (cut != CUT_JUMP) a->step = 0;
    }
    if (!blocks || fn % BT_APTX_BLOCK || blocks > 0xFFu) {
        m->frame_errs++;
        a->refused = (uint8_t)(a->refused + (a->refused < 0xFFu));
        return;
    }
    m->frames += blocks;
    if (!streaming) return;
    uint32_t ts = be32(p + 4);
    if (lost || a->refused || cut == CUT_JUMP) aptx_lost(h, ts, lost, cut == CUT_JUMP);
    else if (a->bpp_hi) sbc_step_learn(a, ts, 4u);
    if (!a->bpp_lo || blocks < a->bpp_lo) a->bpp_lo = (uint8_t)blocks;
    if (blocks > a->bpp_hi) a->bpp_hi = (uint8_t)blocks;
    timing(h, ts, (uint16_t)(blocks * 4u), lost, (a->aptx & 0x10u) ? 48000u : 44100u);
    if (h->ops.media_aptx) h->ops.media_aptx(h->ops.ctx, p + hl, fn, 0);
}
#endif

#ifdef DSPI_BT_APTX
// One media packet of a plain aptX stream: codewords only, no RTP header (AOSP A2DP_VendorUsesRtpHeaderAptx),
// so no loss can be counted. A packet that is not whole blocks, or one after BT_APTX_GAP_US, restarts the decoder.
static void aptx_lo_media(BtHost *h, const uint8_t *p, uint16_t n) {
    BtAvdtp *a = &h->av;
    BtMediaStats *m = &h->ms;
    uint32_t now = h->now_us;
    bool streaming = a->state == BT_AV_STREAMING, unknown = n % BT_APTX_LO_BLOCK != 0u;
    rate_win_add(&m->aac_rate, now, n);
    if (!n || unknown) m->frame_errs++;
    else m->frames += n / BT_APTX_LO_BLOCK;
    if (!streaming || !n) return;
    if (a->last_us && now - a->last_us >= BT_APTX_GAP_US) {   // after a stall: the arrival line starts afresh
        unknown = true;
        a->timed = false;
    }
    if (unknown) {
        m->lost_unsure++;
        if (h->ops.media_aptx) h->ops.media_aptx(h->ops.ctx, NULL, 0, BT_LOST_UNSURE);
        if (n % BT_APTX_LO_BLOCK) {
            a->last_us = now ? now : 1u;
            return;
        }
    }
    timing(h, 0, (uint16_t)(n / BT_APTX_LO_BLOCK * 4u), 0, (a->aptx & 0x10u) ? 48000u : 44100u);
    if (h->ops.media_aptx) h->ops.media_aptx(h->ops.ctx, p, n, 0);
}

void bt_av_media_drop(BtHost *h) {
    if (h->av.state != BT_AV_STREAMING || h->av.codec != BT_CODEC_APTX) return;
    h->ms.lost_unsure++;
    if (h->ops.media_aptx) h->ops.media_aptx(h->ops.ctx, NULL, 0, BT_LOST_UNSURE);
}
#endif

// RTP time per SBC frame (Q12: a frame can be under a tick), from consecutive packets: the first delta over
// the frames before it, then a rounded 1/16 average that ignores deltas more than 25 % off (a jump).
static void sbc_step_learn(BtAvdtp *a, uint32_t ts, uint16_t spf) {
    uint32_t c = a->smp_prev / spf, d = ts - a->ts_prev;
    if (!c || !d || d >= 0x10000u * c) return;
    uint32_t s = (d << 12) / c;
    if (!a->step) a->step = s;
    else if (4u * s <= 5u * a->step && 4u * s >= 3u * a->step)
        a->step = (uint32_t)((int32_t)a->step + (((int32_t)s - (int32_t)a->step + 8) >> 4));
}

// SBC frames lost before this packet, reported ahead of it: RTP time over the learned step, kept within what
// the lost and refused packets could carry. Rules: current_architecture.md "Bluetooth loss concealment".
static void sbc_lost(BtHost *h, uint32_t ts, uint16_t lost, uint16_t spf, bool jump) {
    BtAvdtp *a = &h->av;
    uint32_t pk = (uint32_t)lost + a->refused, c = a->smp_prev / spf, n = 0;
    uint32_t lo = pk, hi = (pk + a->rfrag) * (a->fpp >> 4);
    bool unsure = jump || !a->fpp || !c;   // nothing of this stream to count from: unknown
    bool same = (a->fpp & 0x0Fu) == (a->fpp >> 4) && !a->rfrag;   // every packet so far the same size
    if (unsure) {
    } else if (a->step) {
        uint32_t d = ts - a->ts_prev;
        uint32_t e = d < 0x80000000u ? (uint32_t)((((uint64_t)d << 13) / a->step + 1u) >> 1) : 0u;
        n = e > c ? e - c : 0u;
        if (a->step <= 8192u && same) {   // a tick is half a frame or more: RTP time only checks the packets
            uint32_t tol = (4096u + a->step - 1u) / a->step;
            unsure = n + tol < pk * c || n > pk * c + tol;
            n = pk * c;
        } else {
            unsure = n < lo || n > hi;
            n = n < lo ? lo : n > hi ? hi : n;
        }
    } else {   // no step yet: the packets lost at the size this stream sends
        n = pk * c;
        unsure = !same;
    }
    if (n * spf > BT_LOST_MAX_SMP) {
        n = 0;
        unsure = true;
    }
    a->refused = a->rfrag = 0;
    if (!n && !unsure) return;
    h->ms.lost += n;
    h->ms.lost_unsure += unsure;
    if (h->ops.media) h->ops.media(h->ops.ctx, NULL, (uint16_t)(n | (unsure ? BT_LOST_UNSURE : 0u)), 0);
}

static void media(BtHost *h, const uint8_t *p, uint16_t n) {
    BtAvdtp *a = &h->av;
    BtMediaStats *m = &h->ms;
    m->packets++;
    m->bytes += n;
    if (!m->smallest || n < m->smallest) m->smallest = n;
    if (n > m->largest) m->largest = n;
#ifdef DSPI_BT_APTX
    if (a->codec == BT_CODEC_APTX) {
        aptx_lo_media(h, p, n);
        return;
    }
#endif
    uint16_t hl = (uint16_t)(12u + 4u * (p[0] & 0x0Fu));
    if (n < 13 || (p[0] & 0xC0u) != 0x80u || n < hl + 1u) {
        m->frame_errs++;
        return;
    }
    if (p[0] & 0x10u) {   // RTP header extension
        if (n < hl + 4u) return;
        hl = (uint16_t)(hl + 4u + 4u * be16(p + hl + 2));
        if (n < hl + 1u) {
            m->frame_errs++;
            return;
        }
    }
    uint16_t seq = be16(p + 2), lost = 0;
    uint8_t cut = a->seq_ok ? CUT_NONE : CUT_START;
    if (a->seq_ok) {
        int16_t d = (int16_t)(seq - (uint16_t)(a->seq + 1u));
        bool silent = a->last_us && h->now_us - a->last_us >= SEQ_GAP_US;
        if (d >= 0 && d <= SEQ_DROPOUT && !a->seq_probe) {
            m->gaps += (uint16_t)d;
            lost = (uint16_t)d;
        } else if ((d >= 0 && d <= SEQ_DROPOUT) || silent) {   // a jump confirmed, or after a silence
            a->timed = false;
            if (m->resyncs < 0xFFu) m->resyncs++;
            cut = CUT_JUMP;
        } else {   // old, or a jump on probation: kept only if the next packet follows it
            if (d < 0) m->reorder++;
            m->seq_drops++;
            if (d < -SEQ_MISORDER || d > SEQ_DROPOUT) {
                a->seq = seq;
                a->seq_probe = true;
            }
            return;
        }
    }
    a->seq = seq;
    a->seq_ok = true;
    a->seq_probe = false;
#ifdef DSPI_BT_AAC
    if (a->codec == BT_CODEC_AAC) {
        aac_media(h, p, hl, n, lost, cut);
        return;
    }
#endif
#ifdef DSPI_BT_APTX
    if (a->codec == BT_CODEC_APTX_HD) {
        aptx_media(h, p, hl, n, lost, cut);
        return;
    }
#endif
    // SBC payload: a count of frames, then the frames, all with the stream's one header.
    const uint8_t *f = p + hl + 1;
    uint16_t fn = (uint16_t)(n - hl - 1u), cnt = p[hl] & 0x0Fu;
    SbcHdr sh;
    int len = sbc_parse_header(f, fn, &sh);
    bool streaming = a->state == BT_AV_STREAMING;
    if (cut || !streaming) {   // RTP time before a cut says nothing; a start learns the step afresh
        a->fpp = a->refused = a->rfrag = 0;
        if (cut != CUT_JUMP) a->step = 0;
    }
    if (len <= 0 || (uint32_t)len * cnt != fn) {   // fragmented frames too: their time is counted at the next packet
        m->frame_errs++;
        if (p[hl] & 0x80u) a->rfrag = (uint8_t)(a->rfrag + (a->rfrag < 0xFFu));
        else a->refused = (uint8_t)(a->refused + (a->refused < 0xFFu));
        return;
    }
    m->frames += cnt;
    memcpy(m->last_hdr, f + 1, 3);
    if (!streaming) return;
    uint32_t ts = be32(p + 4);
    uint16_t spf = (uint16_t)(sh.blocks * sh.subbands);
    if (lost || a->refused || a->rfrag || cut == CUT_JUMP) sbc_lost(h, ts, lost, spf, cut == CUT_JUMP);
    else if (a->fpp) sbc_step_learn(a, ts, spf);
    uint8_t lo = a->fpp & 0x0Fu, hi = a->fpp >> 4;
    a->fpp = (uint8_t)((!a->fpp || cnt < lo ? cnt : lo) | (cnt > hi ? cnt : hi) << 4);
    timing(h, ts, (uint16_t)(cnt * spf), lost, k_rates[sh.freq & 3u]);
    if (h->ops.media) h->ops.media(h->ops.ctx, f, (uint16_t)len, (uint8_t)cnt);
}

void bt_av_open(BtHost *h, uint8_t idx) {
    uint8_t ph = BT_INI_PH(h->ini);
    if (h->ch[idx].role == BT_ROLE_AV_SIG) h->av.sig = (uint8_t)(idx + 1u);
    else h->av.media = (uint8_t)(idx + 1u);
#ifdef DSPI_BT_APTX
    if (h->ch[idx].role == BT_ROLE_AV_SIG) h->av.pass = !h->ops.aptx_off ? 2u : h->ops.aac_off ? 1u : 0u;
#elif defined(DSPI_BT_AAC)
    if (h->ch[idx].role == BT_ROLE_AV_SIG) h->av.pass = h->ops.aac_off ? 1u : 0u;   // the initiator's first pass
#endif
    if (h->ch[idx].role == BT_ROLE_AV_MEDIA) h->av.seq_ok = h->av.seq_probe = false;
#ifdef DSPI_BT_SOURCE
    if (BT_IS_SRC(h)) {   // whoever opened the channels: the source sets the stream up and starts it
#ifdef DSPI_BT_AAC
        h->av.pass = 1;   // SBC only
#endif
        if (h->ch[idx].role == BT_ROLE_AV_SIG) bt_host_ini(h, BT_INI(BT_INI_DISCOVER, 0));
        else bt_src_start(h);
        return;
    }
#endif
    if (ph == BT_INI_L2SIG && h->ch[idx].role == BT_ROLE_AV_SIG) bt_host_ini(h, BT_INI(BT_INI_DISCOVER, 0));
    else if (ph == BT_INI_L2MEDIA && h->ch[idx].role == BT_ROLE_AV_MEDIA) h->ini = 0;   // done: the phone sends Start
}

void bt_av_closed(BtHost *h, uint8_t idx) {
    if (h->av.sig == idx + 1u) {
        uint8_t m = h->av.media;
        bt_av_reset(h);
        if ((BT_INI_PH(h->ini) >= BT_INI_DISCOVER && BT_INI_PH(h->ini) <= BT_INI_L2MEDIA) || SRC_PH(BT_INI_PH(h->ini))) h->ini = 0;
        if (m) bt_l2_disconnect(h, (uint8_t)(m - 1u));
    } else if (h->av.media == idx + 1u) {
        h->av.media = 0;
        if (SRC_PH(BT_INI_PH(h->ini))) h->ini = 0;
        if (h->av.state == BT_AV_STREAMING || h->av.state == BT_AV_OPEN) h->av.state = BT_AV_IDLE;
    }
}

void bt_av_rx(BtHost *h, uint8_t idx, const uint8_t *p, uint16_t n) {
    if (h->av.sig == idx + 1u) signal(h, p, n);
    else if (h->av.media == idx + 1u && !BT_IS_SRC(h)) media(h, p, n);   // nothing comes back on a source's
}

void bt_av_kick(BtHost *h, uint32_t now_us) {
    BtAvdtp *a = &h->av;
    uint8_t t = (uint8_t)(now_us >> 20);
    if (!(a->dr & BT_DR_ON) || a->state == BT_AV_IDLE || !h->ops.delay_get) return;
    if ((a->dr & BT_DR_SENT) && (uint8_t)(t - a->dr_at) < BT_DR_GAP) return;   // before the call: ticks are frequent
    uint16_t v = h->ops.delay_get(h->ops.ctx);
    uint16_t move = v > a->dr_sent ? (uint16_t)(v - a->dr_sent) : (uint16_t)(a->dr_sent - v);
    if ((a->dr & BT_DR_SENT) && move < BT_DR_STEP) {
        a->dr_at = t;   // checked: the next look is a gap away
        return;
    }
    const uint8_t d[3] = { (uint8_t)(a->int_seid << 2), (uint8_t)(v >> 8), (uint8_t)v };
    if (!put(h, BT_DR_LABEL, SIG_DELAY_REPORT, MSG_CMD, d, 3)) return;
    a->dr = (uint8_t)((a->dr & ~(BT_DR_ACK | BT_DR_NAK)) | BT_DR_SENT);
    a->dr_sent = v;
    a->dr_at = t;
}

void bt_av_reset(BtHost *h) {
    memset(&h->av, 0, sizeof h->av);
}
