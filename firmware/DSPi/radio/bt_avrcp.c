/*
 * bt_avrcp.c: AVCTP and AVRCP of the Bluetooth host (see bt_host.h): one control channel, the
 * Target's absolute volume (Category 2), the Controller's pass-through transport commands and now playing
 * (track text and play status from the phone), and the proper refusal of everything else.
 * Protocol: AVCTP 1.4 and AVRCP 1.6 (big-endian); research_bluetooth.md 6.
 */
#include "bt_host.h"

#include <string.h>

#define PID_AVRCP     0x110Eu
#define SUB_PANEL     0x48u
#define SUB_UNIT      0xFFu
#define EVT_PLAY      0x01u
#define EVT_TRACK     0x02u
#define EVT_VOLUME    0x0Du
#define VOL_NONE      0xFFu    // vol_get(): no value the phone holds
enum { PKT_SINGLE = 0, PKT_START, PKT_CONTINUE, PKT_END };
enum { CT_CONTROL = 0x0, CT_STATUS = 0x1, CT_NOTIFY = 0x3 };
enum { R_NOT_IMPL = 0x8, R_ACCEPTED = 0x9, R_REJECTED = 0xA, R_STABLE = 0xC, R_CHANGED = 0xD, R_INTERIM = 0xF };
enum { OP_VENDOR = 0x00, OP_UNIT_INFO = 0x30, OP_SUBUNIT_INFO = 0x31, OP_PASS = 0x7C };
enum { PT_PLAY = 0x44, PT_STOP = 0x45, PT_PAUSE = 0x46, PT_FORWARD = 0x4B, PT_BACKWARD = 0x4C, PT_RELEASED = 0x80 };
enum { PDU_GET_CAPS = 0x10, PDU_GET_ATTRS = 0x20, PDU_REGISTER = 0x31, PDU_ABORT = 0x41, PDU_SET_VOLUME = 0x50 };
enum { PS_PLAYING = 1, PS_FWD_SEEK = 3, PS_REV_SEEK = 4 };
enum { ST_INVALID_CMD = 0x00, ST_INVALID_PARAM = 0x01 };

static const uint8_t k_bt_sig[3] = { 0x00, 0x19, 0x58 };   // company ID of vendor-dependent AVRCP PDUs

static uint16_t be16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }
static uint32_t be32(const uint8_t *p) { return (uint32_t)be16(p) << 16 | be16(p + 2); }

uint8_t bt_rc_level(uint8_t vol, uint8_t top) {
    if (vol > 127u) vol = 127u;
    return (uint8_t)(((uint32_t)vol * top + 63u) / 127u);
}

uint8_t bt_rc_vol(uint8_t level, uint8_t top) {
    if (!top) return 127u;
    if (level > top) level = top;
    return (uint8_t)(((uint32_t)level * 127u + top / 2u) / top);
}

// One single-packet AVCTP response (b0: label and flags, then the PID) carrying an AV/C frame, cut to the
// phone's MTU. code, unless 0, replaces the frame's first byte (the echo of a command).
static bool send(BtHost *h, uint8_t b0, uint16_t pid, const uint8_t *f, uint16_t n, uint8_t code) {
    BtAvrcp *r = &h->rc;
    if (!r->ch) return false;
    const BtL2Chan *c = &h->ch[r->ch - 1u];
    if (3u + n > c->rmtu) n = c->rmtu > 3u ? (uint16_t)(c->rmtu - 3u) : 0u;
    uint8_t *p = bt_l2_alloc(h, c->rcid, (uint16_t)(3u + n));
    if (!p) return false;
    p[0] = b0;
    p[1] = (uint8_t)(pid >> 8);
    p[2] = (uint8_t)pid;
    if (n) memcpy(p + 3, f, n);
    if (n && code) p[3] = code;
    bt_l2_commit(h, (uint16_t)(3u + n));
    return true;
}

static bool rsp(BtHost *h, uint8_t label, const uint8_t *f, uint16_t n) {
    return send(h, (uint8_t)(label << 4 | 0x02u), PID_AVRCP, f, n, 0);
}

static void noted(BtHost *h, uint8_t op, uint8_t detail) {
    h->err = BT_HE_AVRCP;
    h->err_op = op;
    h->err_status = detail;
}

// The command frame echoed with NOT_IMPLEMENTED: unknown opcodes, pass-through, other company IDs.
static void not_impl(BtHost *h, uint8_t label, const uint8_t *f, uint16_t n) {
    noted(h, f[2], 0xFF);
    send(h, (uint8_t)(label << 4 | 0x02u), PID_AVRCP, f, n, R_NOT_IMPL);
}

static bool vendor(BtHost *h, uint8_t label, uint8_t code, uint8_t pdu, const uint8_t *d, uint8_t n) {
    uint8_t f[10 + 8] = { code, SUB_PANEL, OP_VENDOR, 0x00, 0x19, 0x58, pdu, 0x00, 0x00, n };
    memcpy(f + 10, d, n);
    return rsp(h, label, f, (uint16_t)(10u + n));
}

static void reject(BtHost *h, uint8_t label, uint8_t pdu, uint8_t status) {
    noted(h, OP_VENDOR, pdu);
    vendor(h, label, R_REJECTED, pdu, &status, 1);
}

static bool vol_rsp(BtHost *h, uint8_t label, uint8_t code, uint8_t v) {
    uint8_t d[2] = { EVT_VOLUME, v };
    if (code == R_ACCEPTED) return vendor(h, label, code, PDU_SET_VOLUME, &v, 1);
    return vendor(h, label, code, PDU_REGISTER, d, 2);
}

static uint8_t vol_now(const BtHost *h, uint8_t known) {
    if (!h->ops.vol_get) return known <= 127u ? known : 127u;
    return (uint8_t)(h->ops.vol_get(h->ops.ctx, known) & 0x7Fu);
}

static void vendor_cmd(BtHost *h, uint8_t label, const uint8_t *f, uint16_t n) {
    BtAvrcp *r = &h->rc;
    uint8_t ct = f[0] & 0x0Fu, pdu = f[6];
    uint16_t pl = be16(f + 8);
    const uint8_t *d = f + 10;
    if (f[7] & 3u) {   // a command never comes in AVRCP fragments
        reject(h, label, pdu, ST_INVALID_CMD);
        return;
    }
    if (pl + 10u > n) {
        reject(h, label, pdu, ST_INVALID_PARAM);
        return;
    }
    switch (pdu) {
    case PDU_GET_CAPS:
        if (ct != CT_STATUS) {
            reject(h, label, pdu, ST_INVALID_CMD);
        } else if (pl == 1 && d[0] == 0x02) {   // company IDs: the SIG's alone
            uint8_t c[5] = { 0x02, 1, 0x00, 0x19, 0x58 };
            vendor(h, label, R_STABLE, pdu, c, 5);
        } else if (pl == 1 && d[0] == 0x03) {   // events: volume changed alone
            uint8_t c[3] = { 0x03, 1, EVT_VOLUME };
            vendor(h, label, R_STABLE, pdu, c, 3);
        } else {
            reject(h, label, pdu, ST_INVALID_PARAM);
        }
        break;
    case PDU_REGISTER:
        if (ct != CT_NOTIFY) {
            reject(h, label, pdu, ST_INVALID_CMD);
        } else if (pl != 5 || d[0] != EVT_VOLUME) {
            reject(h, label, pdu, ST_INVALID_PARAM);
        } else {   // a newer registration replaces the held one
            r->reg = (uint8_t)(BT_RC_REG | label);
            uint8_t v = vol_now(h, r->vol);
            if (vol_rsp(h, label, R_INTERIM, v)) {
                r->vol = v;
                r->flags &= (uint8_t)~BT_RC_INTERIM;
            } else {
                r->flags |= BT_RC_INTERIM;
            }
        }
        break;
    case PDU_SET_VOLUME:
        if (ct != CT_CONTROL) {
            reject(h, label, pdu, ST_INVALID_CMD);
        } else if (pl != 1) {
            reject(h, label, pdu, ST_INVALID_PARAM);
        } else {   // bit 7 is reserved; the answer carries the volume set, and is owed until it is queued
            uint8_t v = d[0] & 0x7Fu;
            r->vol = h->ops.vol_set ? (uint8_t)(h->ops.vol_set(h->ops.ctx, v) & 0x7Fu) : v;
            r->flags |= BT_RC_SET;
            if (!vol_rsp(h, label, R_ACCEPTED, r->vol)) r->acc |= (uint16_t)(1u << label);
        }
        break;
    default:
        reject(h, label, pdu, ST_INVALID_CMD);
        break;
    }
}

static void command(BtHost *h, uint8_t label, const uint8_t *f, uint16_t n) {
    uint8_t ct = f[0] & 0x0Fu, op = f[2];
    if ((op == OP_UNIT_INFO || op == OP_SUBUNIT_INFO) && ct == CT_STATUS && f[1] == SUB_UNIT) {
        // UNIT INFO: unit type panel, the SIG's company ID; SUBUNIT INFO: page 0, one panel subunit.
        uint8_t u[8] = { R_STABLE, SUB_UNIT, op, 0x07, SUB_PANEL, 0x00, 0x19, 0x58 };
        if (op == OP_SUBUNIT_INFO) u[5] = u[6] = u[7] = 0xFF;
        rsp(h, label, u, 8);
    } else if (op == OP_VENDOR && f[1] == SUB_PANEL && n >= 10 && !memcmp(f + 3, k_bt_sig, 3)) {
        vendor_cmd(h, label, f, n);
    } else {
        not_impl(h, label, f, n);
    }
}

// The phone's answer to one of our presses. An accepted pause or stop holds for this stream only, since a
// phone may keep AVDTP streaming for a while after it pauses.
static void pass_rsp(BtHost *h, uint8_t code, uint8_t op) {
    BtAvrcp *r = &h->rc;
    r->pt = (uint8_t)((r->pt & 0x0Fu) | code << 4);
    if (code != R_ACCEPTED) return;
    if (op == PT_PLAY) {
        r->flags &= (uint8_t)~BT_RC_PAUSED;
    } else if (op == PT_PAUSE || op == PT_STOP) {
        r->flags |= BT_RC_PAUSED;
        r->paused = h->ms.starts;
    }
}

bool bt_rc_toggle_pauses(const BtHost *h) {
    const BtAvrcp *r = &h->rc;
    uint8_t ps = h->np.ps;
    if (h->np.flags & BT_NP_PS_KNOWN) return ps == PS_PLAYING || ps == PS_FWD_SEEK || ps == PS_REV_SEEK;
    return h->av.state == BT_AV_STREAMING && !((r->flags & BT_RC_PAUSED) && r->paused == h->ms.starts);
}

int bt_rc_pass(BtHost *h, uint8_t action) {
    static const uint8_t k_op[BT_PT_TOGGLE] = { 0, PT_PLAY, PT_PAUSE, PT_STOP, PT_FORWARD, PT_BACKWARD };
    BtAvrcp *r = &h->rc;
    if (action == BT_PT_TOGGLE) action = bt_rc_toggle_pauses(h) ? BT_PT_PAUSE : BT_PT_PLAY;
    if (!r->ch || action == BT_PT_NONE || action >= BT_PT_TOGGLE) return -1;
    uint8_t f[5] = { CT_CONTROL, SUB_PANEL, OP_PASS, k_op[action], 0 };
    // Both or neither: a press queued without its release would read as a held button.
    if (!h->connected || h->aclq_len + 2u * (2u + BT_ACL_HDR + BT_L2_HDR + 3u + sizeof f) > BT_ACLQ_BYTES) return 0;
    for (unsigned i = 0; i < 2; i++, f[3] |= PT_RELEASED) {
        uint8_t label = r->pt & 0x0Fu;
        r->pt = (uint8_t)((label + 1u) % BT_RC_PT_LABELS);   // the answer field now waits for this press
        send(h, (uint8_t)(label << 4), PID_AVRCP, f, sizeof f, 0);
    }
    return 1;
}

// ---- Now playing (Controller): registrations, the attribute request and its answer ----

static const uint8_t k_np_event[2] = { EVT_TRACK, EVT_PLAY };
static const uint8_t k_np_cap[3] = { BT_NP_TITLE, BT_NP_ARTIST, BT_NP_ALBUM };

static char *np_field(BtNowPlaying *np, unsigned i) { return i == 0 ? np->title : i == 1 ? np->artist : np->album; }

// Empties the text and status, keeping seq moving so a reader sees the text go.
static void np_clear(BtHost *h) {
    BtNowPlaying *np = &h->np;
    uint8_t seq = (uint8_t)(np->seq + (np->title[0] || np->artist[0] || np->album[0]));
    memset(np, 0, sizeof *np);
    np->seq = seq;
}

// A vendor-dependent command of ours: one single AVCTP packet.
static bool ct_send(BtHost *h, uint8_t label, uint8_t ct, uint8_t pdu, const uint8_t *d, uint8_t n) {
    uint8_t f[10 + 21] = { ct, SUB_PANEL, OP_VENDOR, 0x00, 0x19, 0x58, pdu, 0x00, 0x00, n };
    memcpy(f + 10, d, n);
    return send(h, (uint8_t)(label << 4), PID_AVRCP, f, (uint16_t)(10u + n), 0);
}

// Owed registrations, an abort, then the attribute request (one at a time; one never answered is given up).
static void np_kick(BtHost *h, uint32_t now_us) {
    BtNowPlaying *np = &h->np;
    uint8_t now = (uint8_t)(now_us >> 20);
    if ((np->flags & BT_NP_ATTR_OUT) && (uint8_t)(now - np->at) >= BT_NP_ATTR_WAIT) np->flags &= (uint16_t)~BT_NP_ATTR_OUT;
    for (unsigned e = 0; e < 2; e++) {
        if (!(np->flags & BT_NP_EV(e, BT_NP_OWED))) continue;
        uint8_t d[5] = { k_np_event[e], 0, 0, 0, 0 };   // no playback interval: neither event is a position
        if (!ct_send(h, (uint8_t)(BT_RC_LBL_TRACK + e), CT_NOTIFY, PDU_REGISTER, d, 5)) return;
        np->flags = (uint16_t)((np->flags & ~BT_NP_EV(e, BT_NP_OWED)) | BT_NP_EV(e, BT_NP_OUT));
    }
    if (np->flags & BT_NP_ABORT_OWED) {
        uint8_t d = PDU_GET_ATTRS;
        if (!ct_send(h, BT_RC_LBL_ABORT, CT_CONTROL, PDU_ABORT, &d, 1)) return;
        np->flags &= (uint16_t)~BT_NP_ABORT_OWED;
    }
    if ((np->flags & (BT_NP_ATTR_OWED | BT_NP_ATTR_OUT)) == BT_NP_ATTR_OWED) {
        // The playing track (identifier 0), three attributes: title, artist, album.
        static const uint8_t k_req[21] = { 0, 0, 0, 0, 0, 0, 0, 0, 3, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 3 };
        if (!ct_send(h, BT_RC_LBL_ATTR, CT_STATUS, PDU_GET_ATTRS, k_req, sizeof k_req)) return;
        np->flags = (uint16_t)((np->flags & ~BT_NP_ATTR_OWED) | BT_NP_ATTR_OUT);
        np->at = now;
    }
}

// Length of a value kept in cap - 1 bytes: up to an embedded NUL, and when it was cut (here, or short of its
// declared length), back to the start of a character the cut split.
static uint16_t np_keep(const uint8_t *v, uint16_t n, bool cut, uint8_t cap) {
    for (uint16_t i = 0; i < n; i++) {   // not memchr: on RP2040 it would join the RAM-resident mem* family
        if (!v[i]) {
            n = i;
            cut = false;
        }
    }
    if (n > cap - 1u) {
        n = (uint16_t)(cap - 1u);
        cut = true;
    }
    if (!cut || !n) return n;
    uint16_t j = n;
    while (j > 0 && n - j < 4u && (v[j - 1] & 0xC0u) == 0x80u) j--;   // back over continuation bytes
    if (!j || v[j - 1] < 0xC0u) return n;                             // ends on ASCII, or no lead found
    uint8_t c = v[j - 1], need = c >= 0xF0u ? 4u : c >= 0xE0u ? 3u : 2u;
    return n - (j - 1u) >= need ? n : (uint16_t)(j - 1u);
}

// GetElementAttributes answer: a count, then per attribute u32 ID, u16 character set, u16 length, the value.
// Only what arrived is read: an attribute past the end is absent, a value the end cuts is kept as far as it goes.
static void np_parse(BtHost *h, const uint8_t *d, uint16_t n) {
    BtNowPlaying *np = &h->np;
    const uint8_t *v[3] = { NULL, NULL, NULL };
    uint16_t vl[3] = { 0, 0, 0 };
    bool cut[3] = { false, false, false };
    uint16_t i = 1;
    for (uint8_t k = n ? d[0] : 0u; k && i + 8u <= n; k--) {
        uint32_t id = be32(d + i);
        uint16_t len = be16(d + i + 6), left = (uint16_t)(n - i - 8u);
        i = (uint16_t)(i + 8u);
        uint16_t take = len < left ? len : left;
        if (id >= 1u && id <= 3u && !v[id - 1u]) {
            v[id - 1u] = d + i;
            vl[id - 1u] = take;
            cut[id - 1u] = take < len;
        }
        i = (uint16_t)(i + take);
    }
    bool moved = false;
    for (unsigned f = 0; f < 3; f++) {
        char *dst = np_field(np, f);
        uint16_t keep = v[f] ? np_keep(v[f], vl[f], cut[f], k_np_cap[f]) : 0u;
        if (strlen(dst) == keep && (!keep || !memcmp(dst, v[f], keep))) continue;
        memset(dst, 0, k_np_cap[f]);
        if (keep) memcpy(dst, v[f], keep);
        moved = true;
    }
    if (moved) np->seq++;
}

// RegisterNotification answers. A CHANGED spends the registration (AVRCP 1.6 6.7.2), so it is sent again;
// a refusal is final for this channel. Without track events the text follows play status changes instead.
static void np_event(BtHost *h, unsigned e, uint8_t code, const uint8_t *d, uint16_t n) {
    BtNowPlaying *np = &h->np;
    uint16_t out = BT_NP_EV(e, BT_NP_OUT), held = BT_NP_EV(e, BT_NP_HELD);
    if (!(np->flags & (out | held))) return;   // no registration of ours waits for this
    if (code == R_INTERIM || code == R_CHANGED) {
        if (n < 2u || d[0] != k_np_event[e]) return;
        if (e == 1) {
            np->ps = d[1];
            np->flags |= BT_NP_PS_KNOWN;
        }
        np->flags &= (uint16_t)~(out | held);
        np->flags |= code == R_INTERIM ? held : BT_NP_EV(e, BT_NP_OWED);
        if (e == 0 || (np->flags & BT_NP_EV(0, BT_NP_OFF))) np->flags |= BT_NP_ATTR_OWED;
    } else if (code == R_REJECTED || code == R_NOT_IMPL) {
        np->flags = (uint16_t)((np->flags & ~(out | held)) | BT_NP_EV(e, BT_NP_OFF));
        if (e == 0) np->flags |= BT_NP_ATTR_OWED;   // the text once, then at each play status change
        else np->flags &= (uint16_t)~BT_NP_PS_KNOWN;   // no longer followed: the toggle goes back to its guess
    }
}

// A response to one of our commands, matched by its label and then its opcode or PDU. Of an AVCTP-fragmented
// response only the first packet is read; its continuations are dropped with every other response packet.
static void rsp_in(BtHost *h, uint8_t label, uint8_t type, const uint8_t *p, uint16_t n) {
    if (type == PKT_CONTINUE || type == PKT_END) return;
    uint16_t hl = type == PKT_START ? 4u : 3u;
    if (n < hl + 4u || be16(p + hl - 2u) != PID_AVRCP) return;
    const uint8_t *f = p + hl;
    uint16_t fn = (uint16_t)(n - hl);
    uint8_t code = f[0] & 0x0Fu;
    if (label < BT_RC_PT_LABELS) {
        if (f[2] == OP_PASS && !(f[3] & PT_RELEASED)) pass_rsp(h, code, f[3]);
        return;
    }
    if (fn < 10u || f[2] != OP_VENDOR || memcmp(f + 3, k_bt_sig, 3)) return;
    uint8_t pdu = f[6], pkt = f[7] & 3u;
    uint16_t pl = be16(f + 8);
    if (pl > fn - 10u) pl = (uint16_t)(fn - 10u);   // an AVCTP start, or a length that lies
    if (label == BT_RC_LBL_TRACK || label == BT_RC_LBL_PLAY) {
        if (pdu == PDU_REGISTER && pkt == PKT_SINGLE) np_event(h, label - BT_RC_LBL_TRACK, code, f + 10, pl);
    } else if (label == BT_RC_LBL_ATTR && pdu == PDU_GET_ATTRS && (pkt == PKT_SINGLE || pkt == PKT_START)) {
        // Continuations are never asked for: an AVRCP start is read as far as it goes, then the rest abandoned.
        h->np.flags &= (uint16_t)~BT_NP_ATTR_OUT;
        if (code == R_STABLE) np_parse(h, f + 10, pl);
        else np_parse(h, NULL, 0);   // refused: nothing to show
        if (code == R_STABLE && pkt == PKT_START) h->np.flags |= BT_NP_ABORT_OWED;
    }
}

void bt_rc_rx(BtHost *h, uint8_t idx, const uint8_t *p, uint16_t n) {
    BtAvrcp *r = &h->rc;
    if (r->ch != idx + 1u || n < 1) return;
    uint8_t label = p[0] >> 4, type = (uint8_t)((p[0] >> 2) & 3u);
    if (p[0] & 0x02u) {   // a response; with IPID set the phone has no AVRCP to answer with
        if (!(p[0] & 0x01u)) rsp_in(h, label, type, p, n);
        return;
    }
    if (type == PKT_CONTINUE || type == PKT_END) {   // AVCTP fragments: dropped, the end answered
        if (r->frag != (BT_RC_REG | label)) return;
        if (type == PKT_END) {
            uint8_t f[3] = { R_NOT_IMPL, r->frag_sub, r->frag_op };
            r->frag = 0;
            noted(h, f[2], 0xFE);
            rsp(h, label, f, 3);
        }
        return;
    }
    uint16_t hl = type == PKT_START ? 4u : 3u;   // a start also carries the packet count
    if (n < hl) return;
    uint16_t pid = be16(p + hl - 2u);
    if (pid != PID_AVRCP) {   // invalid profile: the header back with IPID, no body
        send(h, (uint8_t)(label << 4 | 0x03u), pid, NULL, 0, 0);
        return;
    }
    const uint8_t *f = p + hl;
    uint16_t fn = (uint16_t)(n - hl);
    if (type == PKT_START) {
        r->frag = (uint8_t)(BT_RC_REG | label);
        r->frag_sub = fn > 1u ? f[1] : SUB_PANEL;
        r->frag_op = fn > 2u ? f[2] : OP_VENDOR;
        return;
    }
    if (fn >= 3u) command(h, label, f, fn);
}

// Owed volume replies, ACCEPTEDs then INTERIM, then a local volume change (one CHANGED per registration).
// False when the queue held one back.
static bool vol_kick(BtHost *h) {
    BtAvrcp *r = &h->rc;
    for (uint8_t i = 0; r->acc && i < 16; i++) {
        if (!(r->acc & (1u << i))) continue;
        if (!vol_rsp(h, i, R_ACCEPTED, r->vol)) return false;
        r->acc &= (uint16_t)~(1u << i);
    }
    if (!(r->reg & BT_RC_REG)) return true;
    uint8_t label = r->reg & 0x0Fu, v = vol_now(h, r->vol);
    if (r->flags & BT_RC_INTERIM) {
        if (!vol_rsp(h, label, R_INTERIM, v)) return false;
        r->vol = v;
        r->flags &= (uint8_t)~BT_RC_INTERIM;
    } else if (v != r->vol) {
        if (!vol_rsp(h, label, R_CHANGED, v)) return false;
        r->vol = v;
        r->reg = 0;
    }
    return true;
}

// The Target's replies go first, then our own now playing commands.
void bt_rc_kick(BtHost *h, uint32_t now_us) {
    BtAvrcp *r = &h->rc;
    if (!r->ch) {   // the open fallback, once per link, only where volume is offered
        if (!h->ops.vol_get || !h->encrypted || !h->av.media || (r->flags & BT_RC_TRIED)) return;
        if (!(r->flags & BT_RC_ARMED)) {
            r->flags |= BT_RC_ARMED;
            r->open_at = now_us + BT_RC_OPEN_US;
        } else if ((int32_t)(now_us - r->open_at) >= 0 && bt_l2_connect(h, BT_ROLE_AVCTP) != 0) {
            r->flags |= BT_RC_TRIED;   // queued, or the phone's own channel is under way
        }
        return;
    }
    if (vol_kick(h)) np_kick(h, now_us);
}

void bt_rc_open(BtHost *h, uint8_t idx) {
    BtAvrcp *r = &h->rc;
    uint8_t keep = r->flags & (BT_RC_TRIED | BT_RC_ARMED);
    memset(r, 0, sizeof *r);
    r->ch = (uint8_t)(idx + 1u);
    r->flags = (uint8_t)(keep | BT_RC_TRIED);
    r->vol = vol_now(h, VOL_NONE);
    np_clear(h);
    h->np.flags = BT_NP_EV(0, BT_NP_OWED) | BT_NP_EV(1, BT_NP_OWED);
}

// The phone closed AVCTP with the link up: it is not reopened on this link.
void bt_rc_closed(BtHost *h, uint8_t idx) {
    BtAvrcp *r = &h->rc;
    if (r->ch != idx + 1u) return;
    uint8_t keep = r->flags & (BT_RC_TRIED | BT_RC_ARMED);
    memset(r, 0, sizeof *r);
    r->flags = keep;
    np_clear(h);
}

void bt_rc_reset(BtHost *h) {
    memset(&h->rc, 0, sizeof h->rc);
    np_clear(h);
}
