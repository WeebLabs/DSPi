/*
 * bt_avrcp.c: AVCTP and AVRCP of the Bluetooth host (see bt_host.h): one control channel, the
 * Target's absolute volume (Category 2), the Controller's pass-through transport commands to the phone,
 * and the proper refusal of everything else.
 * Protocol: AVCTP 1.4 and AVRCP 1.6 (big-endian); research_bluetooth.md 6.
 */
#include "bt_host.h"

#include <string.h>

#define PID_AVRCP     0x110Eu
#define SUB_PANEL     0x48u
#define SUB_UNIT      0xFFu
#define EVT_VOLUME    0x0Du
#define VOL_NONE      0xFFu    // vol_get(): no value the phone holds
enum { PKT_SINGLE = 0, PKT_START, PKT_CONTINUE, PKT_END };
enum { CT_CONTROL = 0x0, CT_STATUS = 0x1, CT_NOTIFY = 0x3 };
enum { R_NOT_IMPL = 0x8, R_ACCEPTED = 0x9, R_REJECTED = 0xA, R_STABLE = 0xC, R_CHANGED = 0xD, R_INTERIM = 0xF };
enum { OP_VENDOR = 0x00, OP_UNIT_INFO = 0x30, OP_SUBUNIT_INFO = 0x31, OP_PASS = 0x7C };
enum { PT_PLAY = 0x44, PT_STOP = 0x45, PT_PAUSE = 0x46, PT_FORWARD = 0x4B, PT_BACKWARD = 0x4C, PT_RELEASED = 0x80 };
enum { PDU_GET_CAPS = 0x10, PDU_REGISTER = 0x31, PDU_SET_VOLUME = 0x50 };
enum { ST_INVALID_CMD = 0x00, ST_INVALID_PARAM = 0x01 };

static const uint8_t k_bt_sig[3] = { 0x00, 0x19, 0x58 };   // company ID of vendor-dependent AVRCP PDUs

static uint16_t be16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }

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
        r->pt = (uint8_t)((label + 1u) & 0x0Fu);   // the answer field now waits for this press
        send(h, (uint8_t)(label << 4), PID_AVRCP, f, sizeof f, 0);
    }
    return 1;
}

void bt_rc_rx(BtHost *h, uint8_t idx, const uint8_t *p, uint16_t n) {
    BtAvrcp *r = &h->rc;
    if (r->ch != idx + 1u || n < 1) return;
    uint8_t label = p[0] >> 4, type = (uint8_t)((p[0] >> 2) & 3u);
    if (p[0] & 0x02u) {   // a response: only the answers to our presses are read
        if (type == PKT_SINGLE && n >= 7u && be16(p + 1) == PID_AVRCP && p[5] == OP_PASS && !(p[6] & PT_RELEASED))
            pass_rsp(h, p[3] & 0x0Fu, p[6]);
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

// What a full queue held back goes first; then a local volume change (one CHANGED per registration).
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
    for (uint8_t i = 0; r->acc && i < 16; i++) {
        if (!(r->acc & (1u << i))) continue;
        if (!vol_rsp(h, i, R_ACCEPTED, r->vol)) return;
        r->acc &= (uint16_t)~(1u << i);
    }
    if (!(r->reg & BT_RC_REG)) return;
    uint8_t label = r->reg & 0x0Fu, v = vol_now(h, r->vol);
    if (r->flags & BT_RC_INTERIM) {
        if (!vol_rsp(h, label, R_INTERIM, v)) return;
        r->vol = v;
        r->flags &= (uint8_t)~BT_RC_INTERIM;
    } else if (v != r->vol && vol_rsp(h, label, R_CHANGED, v)) {
        r->vol = v;
        r->reg = 0;
    }
}

void bt_rc_open(BtHost *h, uint8_t idx) {
    BtAvrcp *r = &h->rc;
    uint8_t keep = r->flags & (BT_RC_TRIED | BT_RC_ARMED);
    memset(r, 0, sizeof *r);
    r->ch = (uint8_t)(idx + 1u);
    r->flags = (uint8_t)(keep | BT_RC_TRIED);
    r->vol = vol_now(h, VOL_NONE);
}

// The phone closed AVCTP with the link up: it is not reopened on this link.
void bt_rc_closed(BtHost *h, uint8_t idx) {
    BtAvrcp *r = &h->rc;
    if (r->ch != idx + 1u) return;
    uint8_t keep = r->flags & (BT_RC_TRIED | BT_RC_ARMED);
    memset(r, 0, sizeof *r);
    r->flags = keep;
}

void bt_rc_reset(BtHost *h) { memset(&h->rc, 0, sizeof h->rc); }
