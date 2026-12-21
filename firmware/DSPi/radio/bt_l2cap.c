/*
 * bt_l2cap.c: L2CAP of the Bluetooth host (see bt_host.h): ACL reassembly, the signalling
 * channel (connect, configure, disconnect, echo, information) and basic-mode channels; the
 * AVDTP channels the reconnect opens as initiator, and AVCTP when the phone opens none.
 * Protocol: Core Vol 3 Part A; research_bluetooth.md 3.
 */
#include "bt_host.h"
#include "bt_prof.h"

#include <string.h>

#define CID_SIGNAL      0x0001u
#define SIG_REJECT      0x01u
#define SIG_CONN_REQ    0x02u
#define SIG_CONN_RSP    0x03u
#define SIG_CONF_REQ    0x04u
#define SIG_CONF_RSP    0x05u
#define SIG_DISC_REQ    0x06u
#define SIG_DISC_RSP    0x07u
#define SIG_ECHO_REQ    0x08u
#define SIG_ECHO_RSP    0x09u
#define SIG_INFO_REQ    0x0Au
#define SIG_INFO_RSP    0x0Bu
#define ECHO_MAX        64u

enum { CONN_OK = 0, CONN_PENDING = 1, CONN_BAD_PSM = 2, CONN_SECURITY = 3, CONN_NO_RES = 4 };

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

// Signalling command: code, ident, then n bytes of data filled by the caller.
static uint8_t *sig(BtHost *h, uint8_t code, uint8_t ident, uint16_t n) {
    uint8_t *p = bt_l2_alloc(h, CID_SIGNAL, (uint16_t)(4u + n));
    if (!p) return NULL;
    p[0] = code;
    p[1] = ident;
    wr16(p + 2, n);
    return p + 4;
}

static void sig_done(BtHost *h, uint16_t n) { bt_l2_commit(h, (uint16_t)(4u + n)); }

static void conn_rsp(BtHost *h, uint8_t ident, uint16_t lcid, uint16_t rcid, uint16_t result, uint16_t status) {
    uint8_t *p = sig(h, SIG_CONN_RSP, ident, 8);
    if (!p) return;
    wr16(p, lcid);
    wr16(p + 2, rcid);
    wr16(p + 4, result);
    wr16(p + 6, status);
    sig_done(h, 8);
    if (result > CONN_PENDING) h->n[BT_N_L2_REJECTS]++;
}

static uint8_t next_ident(BtHost *h) {
    h->l2_ident = (uint8_t)(h->l2_ident + 1u);
    if (!h->l2_ident) h->l2_ident = 1;
    return h->l2_ident;
}

static void conf_req(BtHost *h, BtL2Chan *c) {
    uint8_t *p = sig(h, SIG_CONF_REQ, next_ident(h), 8);
    if (!p) return;
    wr16(p, c->rcid);
    wr16(p + 2, 0);
    p[4] = 0x01;   // MTU option
    p[5] = 2;
    wr16(p + 6, c->role == BT_ROLE_AV_MEDIA ? BT_L2_MTU_MEDIA : BT_L2_MTU_SIG);
    sig_done(h, 8);
    c->cfg |= BT_CFG_SENT;
}

static BtL2Chan *by_lcid(BtHost *h, uint16_t cid) {
    for (unsigned i = 0; i < BT_L2_CHANS; i++)
        if (h->ch[i].state != BT_CH_FREE && h->ch[i].lcid == cid) return &h->ch[i];
    return NULL;
}

static void free_chan(BtHost *h, BtL2Chan *c) {
    uint8_t role = c->role, idx = (uint8_t)(c - h->ch);
    bool was_open = c->state == BT_CH_OPEN;
    memset(c, 0, sizeof *c);
    if (was_open && (role == BT_ROLE_AV_SIG || role == BT_ROLE_AV_MEDIA)) bt_av_closed(h, idx);
    if (was_open && role == BT_ROLE_AVCTP) bt_rc_closed(h, idx);
}

static void maybe_open(BtHost *h, BtL2Chan *c) {
    if (c->state != BT_CH_CONFIG || (c->cfg & (BT_CFG_OURS_OK | BT_CFG_THEIRS_OK)) != (BT_CFG_OURS_OK | BT_CFG_THEIRS_OK))
        return;
    c->state = BT_CH_OPEN;
    if (c->role == BT_ROLE_AV_SIG || c->role == BT_ROLE_AV_MEDIA) bt_av_open(h, (uint8_t)(c - h->ch));
    if (c->role == BT_ROLE_AVCTP) bt_rc_open(h, (uint8_t)(c - h->ch));
}

static void accept_chan(BtHost *h, BtL2Chan *c) {
    conn_rsp(h, c->ident, c->lcid, c->rcid, CONN_OK, 0);
    c->state = BT_CH_CONFIG;
    conf_req(h, c);
}

static void new_cid(BtHost *h, BtL2Chan *c) {
    do {
        h->l2_next_cid = h->l2_next_cid < 0x0040u ? 0x0040u : h->l2_next_cid;
        c->lcid = h->l2_next_cid++;
    } while (by_lcid(h, c->lcid));
}

static void disc_req(BtHost *h, uint16_t rcid, uint16_t lcid) {
    uint8_t *p = sig(h, SIG_DISC_REQ, next_ident(h), 4);
    if (!p) return;
    wr16(p, rcid);
    wr16(p + 2, lcid);
    sig_done(h, 4);
}

static void conn_req(BtHost *h, uint8_t ident, const uint8_t *d, uint16_t n) {
    if (n < 4) return;
    uint16_t psm = rd16(d), rcid = rd16(d + 2);
    if (psm != BT_PSM_SDP && psm != BT_PSM_AVDTP && psm != BT_PSM_AVCTP) {   // browsing (0x001B) included
        conn_rsp(h, ident, 0, rcid, CONN_BAD_PSM, 0);
        return;
    }
    uint8_t role = BT_ROLE_SDP, av = 0, rc = 0;
    BtL2Chan *c = NULL;
    for (unsigned i = 0; psm != BT_PSM_SDP && i < BT_L2_CHANS; i++) {
        BtL2Chan *k = &h->ch[i];
        if (k->state != BT_CH_WAIT || k->psm != psm || k->role == BT_ROLE_AV_MEDIA) continue;
        memset(k, 0, sizeof *k);   // the phone's channel instead: a late success of ours is disconnected
        if (psm == BT_PSM_AVDTP) h->ini = 0;
    }
    for (unsigned i = 0; i < BT_L2_CHANS; i++) {
        if (!c && h->ch[i].state == BT_CH_FREE) c = &h->ch[i];
        if (h->ch[i].state != BT_CH_FREE && h->ch[i].psm == BT_PSM_AVDTP) av++;
        if (h->ch[i].state != BT_CH_FREE && h->ch[i].psm == BT_PSM_AVCTP) rc++;
    }
    // AVDTP: the first channel signals; the second carries media once a stream is configured.
    if (psm == BT_PSM_AVDTP) role = av == 0 ? BT_ROLE_AV_SIG : BT_ROLE_AV_MEDIA;
    if (psm == BT_PSM_AVCTP) role = BT_ROLE_AVCTP;
    if (!c || (psm == BT_PSM_AVCTP && rc) ||
        (psm == BT_PSM_AVDTP && (av > 1 || (av == 1 && h->av.state != BT_AV_CONFIGURED && h->av.state != BT_AV_OPEN)))) {
        conn_rsp(h, ident, 0, rcid, CONN_NO_RES, 0);
        return;
    }
    new_cid(h, c);
    c->rcid = rcid;
    c->psm = psm;
    c->role = role;
    c->rmtu = 672u;   // the default until the peer's configuration says otherwise
    c->ident = ident;
    h->n[BT_N_L2_CONNS]++;
    if (psm != BT_PSM_SDP && !bt_host_secure(h)) {
        c->state = BT_CH_SECURITY;
        conn_rsp(h, ident, c->lcid, rcid, CONN_PENDING, 1);   // authentication pending
        return;
    }
    accept_chan(h, c);
}

// The reconnect's channels: signalling once the link is encrypted, media once our Open is accepted;
// AVCTP when the phone has opened none (bt_rc_kick()).
int bt_l2_connect(BtHost *h, uint8_t role) {
    BtL2Chan *c = NULL;
    uint16_t psm = role == BT_ROLE_AVCTP ? BT_PSM_AVCTP : BT_PSM_AVDTP;
    for (unsigned i = 0; i < BT_L2_CHANS; i++) {
        BtL2Chan *k = &h->ch[i];
        if (role != BT_ROLE_AV_MEDIA && k->state != BT_CH_FREE && k->psm == psm) return -1;   // the phone's
        if (!c && k->state == BT_CH_FREE) c = k;
    }
    if (!c) return -1;
    uint8_t ident = next_ident(h);
    uint8_t *p = sig(h, SIG_CONN_REQ, ident, 4);
    if (!p) return 0;
    new_cid(h, c);
    wr16(p, psm);
    wr16(p + 2, c->lcid);
    sig_done(h, 4);
    c->psm = psm;
    c->role = role;
    c->rmtu = 672u;
    c->ident = ident;
    c->state = BT_CH_WAIT;
    h->n[BT_N_L2_CONNS]++;
    return 1;
}

static BtL2Chan *ours(BtHost *h, uint8_t ident) {
    for (unsigned i = 0; i < BT_L2_CHANS; i++)
        if (h->ch[i].state == BT_CH_WAIT && h->ch[i].ident == ident) return &h->ch[i];
    return NULL;
}

// The phone refused our channel: it stays the phone's to drive, the link stays up.
static void refused(BtHost *h, BtL2Chan *c, uint16_t result) {
    bool av = c->psm == BT_PSM_AVDTP;
    memset(c, 0, sizeof *c);
    h->n[BT_N_L2_REJECTS]++;
    h->err = BT_HE_L2CAP;
    h->err_status = (uint8_t)result;
    uint8_t ph = BT_INI_PH(h->ini);
    if (av && (ph == BT_INI_L2SIG || ph == BT_INI_L2MEDIA)) h->ini = 0;
}

static void conn_rsp_in(BtHost *h, uint8_t ident, const uint8_t *d, uint16_t n) {
    if (n < 8) return;
    uint16_t dcid = rd16(d), scid = rd16(d + 2), result = rd16(d + 4);
    BtL2Chan *c = ours(h, ident);
    if (!c || c->lcid != scid) {
        if (result == CONN_OK && dcid && !by_lcid(h, scid)) disc_req(h, dcid, scid);   // one we gave up on
        return;
    }
    if (result == CONN_PENDING) return;
    if (result != CONN_OK) {
        refused(h, c, result);
        return;
    }
    c->rcid = dcid;
    c->state = BT_CH_CONFIG;
    conf_req(h, c);
}

void bt_l2_security(BtHost *h, bool ok) {
    for (unsigned i = 0; i < BT_L2_CHANS; i++) {
        BtL2Chan *c = &h->ch[i];
        if (c->state != BT_CH_SECURITY) continue;
        if (ok) {
            accept_chan(h, c);
        } else {
            conn_rsp(h, c->ident, c->lcid, c->rcid, CONN_SECURITY, 0);
            free_chan(h, c);
        }
    }
}

static void conf_req_in(BtHost *h, uint8_t ident, const uint8_t *d, uint16_t n) {
    if (n < 4) return;
    BtL2Chan *c = by_lcid(h, rd16(d));
    if (!c || c->state == BT_CH_SECURITY || c->state == BT_CH_WAIT) {
        uint8_t *p = sig(h, SIG_REJECT, ident, 6);   // invalid CID
        if (!p) return;
        wr16(p, 0x0002u);
        wr16(p + 2, rd16(d));
        wr16(p + 4, 0);
        sig_done(h, 6);
        return;
    }
    uint16_t result = 0;
    for (uint16_t o = 4; o + 2u <= n && o + 2u + d[o + 1] <= n; o = (uint16_t)(o + 2u + d[o + 1])) {
        uint8_t type = d[o] & 0x7Fu, len = d[o + 1];
        if (type == 0x01 && len >= 2) c->rmtu = rd16(d + o + 2);
        if (type == 0x04 && len >= 1 && d[o + 2] != 0) result = 1;   // only basic mode
    }
    uint16_t extra = result ? 11u : 0u;
    uint8_t *p = sig(h, SIG_CONF_RSP, ident, (uint16_t)(6u + extra));
    if (!p) return;
    wr16(p, c->rcid);
    wr16(p + 2, 0);
    wr16(p + 4, result);
    if (result) {   // counter-proposal: retransmission and flow control option, basic mode
        memset(p + 6, 0, 11);
        p[6] = 0x04;
        p[7] = 9;
        h->n[BT_N_L2_REJECTS]++;
    } else {
        c->cfg |= BT_CFG_THEIRS_OK;
    }
    sig_done(h, (uint16_t)(6u + extra));
    if (!(c->cfg & BT_CFG_SENT)) conf_req(h, c);
    maybe_open(h, c);
}

static void conf_rsp_in(BtHost *h, const uint8_t *d, uint16_t n) {
    if (n < 6) return;
    BtL2Chan *c = by_lcid(h, rd16(d));
    if (!c || c->state != BT_CH_CONFIG) return;
    if (rd16(d + 4) == 0) {
        c->cfg |= BT_CFG_OURS_OK;
        maybe_open(h, c);
    } else {
        h->n[BT_N_L2_REJECTS]++;
        h->err = BT_HE_L2CAP;
        h->err_status = (uint8_t)rd16(d + 4);
        bt_l2_disconnect(h, (uint8_t)(c - h->ch));
    }
}

void bt_l2_disconnect(BtHost *h, uint8_t idx) {
    BtL2Chan *c = &h->ch[idx];
    if (c->state == BT_CH_FREE) return;
    if (c->state != BT_CH_WAIT) disc_req(h, c->rcid, c->lcid);
    free_chan(h, c);
}

static void signal(BtHost *h, const uint8_t *s, uint16_t n) {
    while (n >= 4) {
        uint8_t code = s[0], ident = s[1];
        uint16_t len = rd16(s + 2);
        if (len + 4u > n) return;
        const uint8_t *d = s + 4;
        uint8_t *p;
        switch (code) {
        case SIG_CONN_REQ: conn_req(h, ident, d, len); break;
        case SIG_CONF_REQ: conf_req_in(h, ident, d, len); break;
        case SIG_CONF_RSP: conf_rsp_in(h, d, len); break;
        case SIG_CONN_RSP: conn_rsp_in(h, ident, d, len); break;
        case SIG_REJECT: {
            BtL2Chan *c = ours(h, ident);
            if (c) refused(h, c, 0xFFFFu);
            break;
        }
        case SIG_DISC_REQ: {
            if (len < 4) break;
            BtL2Chan *c = by_lcid(h, rd16(d));
            if ((p = sig(h, SIG_DISC_RSP, ident, 4)) != NULL) {
                memcpy(p, d, 4);
                sig_done(h, 4);
            }
            if (c && c->rcid == rd16(d + 2)) free_chan(h, c);
            break;
        }
        case SIG_DISC_RSP:
        case SIG_ECHO_RSP:
        case SIG_INFO_RSP:
            break;
        case SIG_ECHO_REQ: {
            uint16_t e = len > ECHO_MAX ? ECHO_MAX : len;
            if ((p = sig(h, SIG_ECHO_RSP, ident, e)) != NULL) {
                memcpy(p, d, e);
                sig_done(h, e);
            }
            break;
        }
        case SIG_INFO_REQ: {
            if (len < 2) break;
            uint16_t type = rd16(d);
            bool ext = type == 0x0002u;   // extended features: none beyond basic mode
            if ((p = sig(h, SIG_INFO_RSP, ident, ext ? 8u : 4u)) != NULL) {
                wr16(p, type);
                wr16(p + 2, ext ? 0u : 1u);
                if (ext) memset(p + 4, 0, 4);
                sig_done(h, ext ? 8u : 4u);
            }
            break;
        }
        default:
            if ((p = sig(h, SIG_REJECT, ident, 2)) != NULL) {   // command not understood
                wr16(p, 0);
                sig_done(h, 2);
            }
            break;
        }
        s += 4u + len;
        n = (uint16_t)(n - 4u - len);
    }
}

static void pdu(BtHost *h, const uint8_t *p, uint16_t n) {
    uint16_t len = rd16(p), cid = rd16(p + 2);
    if (len + BT_L2_HDR != n) return;
    if (cid == CID_SIGNAL) {
        signal(h, p + BT_L2_HDR, len);
        return;
    }
    BtL2Chan *c = by_lcid(h, cid);
    if (!c || c->state != BT_CH_OPEN) return;
    uint8_t idx = (uint8_t)(c - h->ch);
    if (c->role == BT_ROLE_SDP) bt_sdp_rx(h, idx, p + BT_L2_HDR, len);
    else if (c->role == BT_ROLE_AVCTP) bt_rc_rx(h, idx, p + BT_L2_HDR, len);
    else {
        BTP(uint32_t btp_t = time_us_32();)
        bt_av_rx(h, idx, p + BT_L2_HDR, len);
        BTP(btp_add(BTP_AV_RX, time_us_32() - btp_t);)
    }
}

#ifdef DSPI_BT_APTX
static void reasm_drop(BtHost *h) {
    BtL2Chan *c = by_lcid(h, rd16(h->reasm + 2));
    if (c && c->role == BT_ROLE_AV_MEDIA) bt_av_media_drop(h);
}
#define REASM_DROP(h) reasm_drop(h)
#else
#define REASM_DROP(h) ((void)0)
#endif

// One whole ACL packet, header included.
void bt_l2_acl(BtHost *h, const uint8_t *p, uint16_t n) {
    uint8_t pb = (uint8_t)((p[1] >> 4) & 3u);
    const uint8_t *d = p + BT_ACL_HDR;
    uint16_t dn = (uint16_t)(n - BT_ACL_HDR);
    if (pb != 1u) {   // a first fragment (flushable or not)
        if (h->reasm_want) {
            h->n[BT_N_REASM_DROPS]++;
            REASM_DROP(h);
        }
        h->reasm_want = h->reasm_len = 0;
        if (dn < BT_L2_HDR) {
            h->n[BT_N_REASM_DROPS]++;
            return;
        }
        uint32_t want = (uint32_t)rd16(d) + BT_L2_HDR;
        if (dn == want) {
            pdu(h, d, dn);
        } else if (dn < want && want <= BT_L2_REASM) {
            memcpy(h->reasm, d, dn);
            h->reasm_len = dn;
            h->reasm_want = (uint16_t)want;
        } else {
            h->n[BT_N_REASM_DROPS]++;
        }
        return;
    }
    if (!h->reasm_want || h->reasm_len + dn > h->reasm_want) {
        if (h->reasm_want) {
            h->n[BT_N_REASM_DROPS]++;
            REASM_DROP(h);
        }
        h->reasm_want = h->reasm_len = 0;
        return;
    }
    memcpy(h->reasm + h->reasm_len, d, dn);
    h->reasm_len = (uint16_t)(h->reasm_len + dn);
    if (h->reasm_len == h->reasm_want) {
        h->reasm_want = 0;
        pdu(h, h->reasm, h->reasm_len);
    }
}

void bt_l2_reset(BtHost *h) {
    memset(h->ch, 0, sizeof h->ch);
    h->reasm_len = h->reasm_want = 0;
    bt_av_reset(h);
    bt_rc_reset(h);
}
