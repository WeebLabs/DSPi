/*
 * bt_host.c: HCI part of the Bluetooth host (see bt_host.h): configuration script, command and
 * ACL credits, connection accept, Secure Simple Pairing as NoInputNoOutput, link keys, and the
 * reconnect round that pages bonded phones.
 * Opcodes and events: Core Vol 4 Part E 7.x; sequence: research_bluetooth.md 1 and 2.
 */
#include "bt_host.h"
#include "bt_hci.h"
#include "bt_le.h"
#include "radio_name.h"
#include "radio_ram.h"

#include <string.h>

#define OP_CREATE_CONN      0x0405u
#define OP_DISCONNECT       0x0406u
#define OP_CREATE_CANCEL    0x0408u
#define OP_ACCEPT_CONN      0x0409u
#define OP_REJECT_CONN      0x040Au
#define OP_LINK_KEY_REPLY   0x040Bu
#define OP_LINK_KEY_NEG     0x040Cu
#define OP_PIN_NEG          0x040Eu
#define OP_AUTH_REQ         0x0411u
#define OP_SET_ENCRYPTION   0x0413u
#define OP_IO_CAP_REPLY     0x042Bu
#define OP_USER_CONFIRM     0x042Cu
#define OP_IO_CAP_NEG       0x0434u
#define OP_DEF_LINK_POLICY  0x080Fu
#define OP_SWITCH_ROLE      0x080Bu
#define OP_LINK_POLICY      0x080Du
#define EVT_ROLE_CHANGE     0x12u
#define OP_EVENT_MASK       0x0C01u
#define OP_LOCAL_NAME       0x0C13u
#define OP_PAGE_TIMEOUT     0x0C18u
#define OP_SCAN_ENABLE      0x0C1Au
#define OP_COD              0x0C24u
#define OP_INQ_SCAN_TYPE    0x0C43u
#define OP_PAGE_SCAN_TYPE   0x0C47u
#define OP_EIR              0x0C52u
#define OP_SSP_MODE         0x0C56u
#define OP_READ_RAW_RSSI    0xFC48u    // Broadcom vendor Read Raw RSSI: Read_RSSI's params and reply, in dBm
#define OP_KEY_SIZE         0x1408u
#define OP_LE_HOST_SUPPORT  0x0C6Du
#define OP_LE_EVENT_MASK    0x2001u
#define OP_LE_DEFAULT_DLEN  0x2024u

#define EVT_CONN_COMPLETE   0x03u
#define EVT_CONN_REQUEST    0x04u
#define EVT_DISCONNECTED    0x05u
#define EVT_AUTH_COMPLETE   0x06u
#define EVT_ENC_CHANGE      0x08u
#define EVT_NOCP            0x13u
#define EVT_PIN_REQUEST     0x16u
#define EVT_LINK_KEY_REQ    0x17u
#define EVT_LINK_KEY_NOTIFY 0x18u
#define EVT_IO_CAP_REQUEST  0x31u
#define EVT_USER_CONFIRM    0x33u
#define EVT_SSP_COMPLETE    0x36u
#define EVT_LE_META         0x3Eu

#define REASON_AUTH_FAIL    0x05u
#define REASON_RESOURCES    0x0Du
#define REASON_USER_ENDED   0x13u
#define REASON_NO_PAIRING   0x18u
#define STATUS_UNKNOWN_CONN 0x02u
#define STATUS_PAGE_TIMEOUT 0x04u
#define STATUS_CONN_EXISTS  0x0Bu     // from a phone still holding a link we lost (a quick restart), or our controller
#define PAGE_TIMEOUT_SLOTS  0x1400u     // 3.2 s: the controller ends each page, the host has no clock
#define ACL_PACKET_TYPES    0xCC18u     // DM1 DH1 DM3 DH3 DM5 DH5, EDR allowed
#define MIN_KEY_SIZE        7u
#define COD_SPEAKER         0x240428u   // decision B9: rendering + audio, audio/video, loudspeaker
#define COD_SOURCE          0x200408u   // source role: audio, audio/video
#define IO_NO_IN_NO_OUT     0x03u
#define AUTH_GENERAL_BOND   0x04u       // general bonding, no MITM (Just Works)

static const uint8_t k_event_mask[8] = { 0xFF, 0xFF, 0xFB, 0xFF, 0x07, 0xF8, 0xBF, 0x3D };
enum { S_MASK = 0, S_SSP, S_POLICY, S_COD, S_NAME, S_EIR, S_PAGE_TYPE, S_INQ_TYPE, S_PAGE_TO, S_LE_HOST, S_LE_MASK,
       S_LE_DLEN, S_COUNT };

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void note(BtHost *h, uint8_t err, uint16_t op, uint8_t status) {
    h->err = err;
    h->err_op = op;
    h->err_status = status;
}

// Queue record: u16 length, then the packet.
static bool q_put(BtHost *h, uint8_t *q, uint16_t *len, uint16_t cap, const uint8_t *a, uint16_t an,
                  const uint8_t *b, uint16_t bn) {
    if ((uint32_t)*len + 2u + an + bn > cap) {
        h->n[BT_N_QUEUE_FULL]++;
        note(h, BT_HE_QUEUE, 0, 0);
        return false;
    }
    uint8_t *p = q + *len;
    wr16(p, (uint16_t)(an + bn));
    memcpy(p + 2, a, an);
    if (bn) memcpy(p + 2 + an, b, bn);
    *len = (uint16_t)(*len + 2u + an + bn);
    return true;
}

static uint16_t q_pop(uint8_t *q, uint16_t *len, uint8_t *out, uint16_t cap) {
    uint16_t n = rd16(q), rec = (uint16_t)(n + 2u);
    if (n <= cap) memcpy(out, q + 2, n);
    memmove(q, q + rec, (size_t)(*len - rec));
    *len = (uint16_t)(*len - rec);
    return n <= cap ? n : 0;
}

bool bt_host_cmd(BtHost *h, uint16_t op, const uint8_t *p, uint8_t n) {
    uint8_t hdr[3] = { (uint8_t)op, (uint8_t)(op >> 8), n };
    return q_put(h, h->cmdq, &h->cmdq_len, BT_CMDQ_BYTES, hdr, 3, p, n);
}

static void cmd_addr(BtHost *h, uint16_t op, const uint8_t addr[6], const uint8_t *extra, uint8_t n) {
    uint8_t p[6 + 16];
    memcpy(p, addr, 6);
    if (n) memcpy(p + 6, extra, n);
    bt_host_cmd(h, op, p, (uint8_t)(6u + n));
}

static bool cmd_handle(BtHost *h, uint16_t op, uint8_t extra, bool has_extra) {
    uint8_t p[3];
    wr16(p, h->handle);
    p[2] = extra;
    return bt_host_cmd(h, op, p, has_extra ? 3u : 2u);
}

// ---- L2CAP allocation: [u16 queue length][ACL header][L2CAP header][payload] ----

uint8_t *bt_l2_alloc(BtHost *h, uint16_t cid, uint16_t n) {
    uint32_t need = 2u + BT_ACL_HDR + BT_L2_HDR + n;
    if (!h->connected || h->aclq_len + need > BT_ACLQ_BYTES) {
        h->n[BT_N_QUEUE_FULL]++;
        note(h, BT_HE_QUEUE, cid, 0);
        return NULL;
    }
    uint8_t *p = h->aclq + h->aclq_len;
    h->alloc_at = h->aclq_len;
    wr16(p + 2 + BT_ACL_HDR + 2, cid);
    return p + 2 + BT_ACL_HDR + BT_L2_HDR;
}

// Writes the headers; splits into ACL fragments when the PDU exceeds what the controller takes.
void bt_l2_commit(BtHost *h, uint16_t n) {
    uint8_t *p = h->aclq + h->alloc_at;
    uint16_t pdu = (uint16_t)(BT_L2_HDR + n);
    wr16(p + 2 + BT_ACL_HDR, n);
    uint16_t frag = h->acl_mtu, k = (uint16_t)((pdu + frag - 1u) / frag);
    uint32_t extra = (uint32_t)(k - 1u) * (2u + BT_ACL_HDR);
    if (h->alloc_at + 2u + BT_ACL_HDR + pdu + extra > BT_ACLQ_BYTES) {
        h->n[BT_N_QUEUE_FULL]++;
        note(h, BT_HE_QUEUE, 0, 1);
        return;
    }
    // Last fragment first, so each move goes toward the end over bytes already moved.
    const uint8_t *src = p + 2 + BT_ACL_HDR;
    for (uint16_t i = k; i-- > 0;) {
        uint16_t off = (uint16_t)(i * frag), len = (uint16_t)(pdu - off < frag ? pdu - off : frag);
        uint8_t *rec = p + (uint32_t)i * (2u + BT_ACL_HDR + frag);
        memmove(rec + 2 + BT_ACL_HDR, src + off, len);
        wr16(rec, (uint16_t)(BT_ACL_HDR + len));
        wr16(rec + 2, (uint16_t)(h->handle | (i ? 0x1000u : 0x2000u)));
        wr16(rec + 4, len);
        if (i) h->n[BT_N_ACL_FRAGS_OUT]++;
    }
    h->aclq_len = (uint16_t)(h->alloc_at + (uint32_t)k * (2u + BT_ACL_HDR) + pdu);
}

// ---- script and transmit ----

// Write_Local_Name or the EIR from the unit name as it is now, so whichever send is last carries the latest.
static uint16_t name_cmd(const BtHost *h, uint16_t op, uint8_t *o) {
    uint8_t *p = o + 3, n;
    char name[32];
    memset(name, 0, sizeof name);
    if (h->ops.name) h->ops.name(name);
    uint8_t nl = radio_name_prep(name);
    if (op == OP_LOCAL_NAME) {
        n = 248;
        memset(p, 0, n);
        memcpy(p, name, nl);
    } else {
        n = 241;
        memset(p, 0, n);
        p[1] = (uint8_t)(nl + 1u);
        p[2] = 0x09;   // complete local name
        memcpy(p + 3, name, nl);
        uint8_t *u = p + 3 + nl;
        u[0] = 3;
        u[1] = 0x03;   // complete list of 16-bit service UUIDs: Audio Sink
        wr16(u + 2, BT_ID_SRC(h) ? 0x110Au : 0x110Bu);
    }
    wr16(o, op);
    o[2] = n;
    return (uint16_t)(3u + n);
}

static uint16_t script_cmd(BtHost *h, uint8_t *o) {
    uint16_t op = 0, n = 0;
    uint8_t *p = o + 3;
    switch (h->step) {
    case S_MASK: op = OP_EVENT_MASK; memcpy(p, k_event_mask, 8); n = 8; break;
    case S_SSP: op = OP_SSP_MODE; p[0] = 1; n = 1; break;
    case S_POLICY: op = OP_DEF_LINK_POLICY; wr16(p, 0x0005u); n = 2; break;   // role switch, sniff
    case S_COD: {
        uint32_t cod = BT_ID_SRC(h) ? COD_SOURCE : COD_SPEAKER;
        op = OP_COD; p[0] = (uint8_t)cod; p[1] = (uint8_t)(cod >> 8); p[2] = (uint8_t)(cod >> 16); n = 3; break;
    }
    case S_NAME: return name_cmd(h, OP_LOCAL_NAME, o);
    case S_EIR: return name_cmd(h, OP_EIR, o);
    case S_PAGE_TYPE: op = OP_PAGE_SCAN_TYPE; p[0] = 1; n = 1; break;   // interlaced
    case S_INQ_TYPE: op = OP_INQ_SCAN_TYPE; p[0] = 1; n = 1; break;
    case S_PAGE_TO: op = OP_PAGE_TIMEOUT; wr16(p, PAGE_TIMEOUT_SLOTS); n = 2; break;
    case S_LE_HOST: op = OP_LE_HOST_SUPPORT; p[0] = 1; p[1] = 0; n = 2; break;
    // Connection complete, connection update, LTK request, parameter request, data length change.
    case S_LE_MASK: op = OP_LE_EVENT_MASK; memset(p, 0, 8); p[0] = 0x75; n = 8; break;
    case S_LE_DLEN: op = OP_LE_DEFAULT_DLEN; wr16(p, 251); wr16(p + 2, 2120); n = 4; break;
    default: return 0;
    }
    wr16(o, op);
    o[2] = (uint8_t)n;
    return (uint16_t)(3u + n);
}

// A rename queues Write_Local_Name and the EIR as parameterless records; the name goes in when sent.
static bool is_rename(const uint8_t *rec) {
    uint16_t op = rd16(rec + 2);
    return rd16(rec) == 3u && rec[4] == 0 && (op == OP_LOCAL_NAME || op == OP_EIR);
}

static void rename_queue(BtHost *h, uint16_t op) {
    for (uint16_t at = 0; at < h->cmdq_len; at = (uint16_t)(at + 2u + rd16(h->cmdq + at)))
        if (is_rename(h->cmdq + at) && rd16(h->cmdq + at + 2) == op) return;   // one already waits
    bt_host_cmd(h, op, NULL, 0);
}

// Only what the controller has already been sent is sent again: the script reads the name when it gets
// there. A record never completes on its own script step, so the step sequence is untouched.
void bt_host_rename(BtHost *h) {
    bool ready = h->state == BT_HOST_READY, cfg = h->state == BT_HOST_CONFIG;
    if (ready || (cfg && (h->step > S_NAME || (h->step == S_NAME && h->waiting && h->wait_op == OP_LOCAL_NAME))))
        rename_queue(h, OP_LOCAL_NAME);
    if (ready || (cfg && (h->step > S_EIR || (h->step == S_EIR && h->waiting && h->wait_op == OP_EIR))))
        rename_queue(h, OP_EIR);
    bt_le_rename(h);
}

bool RADIO_HOT_RAM(bt_host_tx_due)(const BtHost *h) {
    if ((h->aclq_len && h->acl_credits) || ((h->le_owed & BT_LE_OWED_ACL) && h->le_credits)) return true;
    if (h->waiting || !h->cmd_credits) return false;
    return h->cmdq_len || h->state == BT_HOST_CONFIG || (h->state == BT_HOST_READY && bt_host_scan_out(h) != h->scan_set) ||
           (h->le_owed & BT_LE_OWED_CMD);
}

static uint16_t host_tx(BtHost *h, uint8_t *out, uint16_t cap, uint8_t *type) {
    if (!h->waiting && h->cmd_credits) {
        uint16_t n = 0;
        bool le = false;
        if (h->cmdq_len && is_rename(h->cmdq)) {
            if (cap >= 3u + 248u) {
                uint16_t op = rd16(h->cmdq + 2);
                q_pop(h->cmdq, &h->cmdq_len, out, cap);
                n = name_cmd(h, op, out);
            }
        } else if (h->cmdq_len) {
            n = q_pop(h->cmdq, &h->cmdq_len, out, cap);
        } else if (h->state == BT_HOST_CONFIG && cap >= 3u + 248u) {
            n = script_cmd(h, out);
        } else if (h->state == BT_HOST_READY && bt_host_scan_out(h) != h->scan_set && cap >= 4u) {
            wr16(out, OP_SCAN_ENABLE);
            out[2] = 1;
            out[3] = bt_host_scan_out(h);
            h->scan_set = out[3];
            n = 4;
        } else if (h->le_owed & BT_LE_OWED_CMD) {
            n = bt_le_cmd(h, out, cap);
            le = true;
        }
        if (n >= 3) {
            h->waiting = true;
            h->wait_le = le;
            h->wait_op = rd16(out);
            h->cmd_credits--;
            h->n[BT_N_CMDS]++;
            *type = BT_PKT_CMD;
            return n;
        }
    }
    if (h->aclq_len && h->acl_credits) {
        uint16_t n = q_pop(h->aclq, &h->aclq_len, out, cap);
        if (!n) return 0;
        h->acl_credits--;
        h->n[BT_N_ACL_OUT]++;
        *type = BT_PKT_ACL;
        return n;
    }
    uint16_t n = bt_le_acl_tx(h, out, cap);
    if (n) *type = BT_PKT_ACL;
    return n;
}

uint16_t bt_host_tx(BtHost *h, uint8_t *out, uint16_t cap, uint8_t *type) {
    uint16_t n = host_tx(h, out, cap, type);
    bt_le_sync(h);
    return n;
}

// ---- connection and security ----

static void link_down(BtHost *h) {
    bt_l2_reset(h);
#ifdef DSPI_BT_DUO
    h->lead &= BT_LEAD_EARLY;   // the role went with the link; one reported for a link still to come stays (until that link, its failure or the device's next call)
#endif
    h->connected = h->encrypted = h->auth_pending = h->disc_sent = false;
    h->key_size = 0;
    h->rssi = BT_RSSI_NONE;
    h->acl_credits = h->acl_credits_max;
    h->aclq_len = 0;
}

static bool disconnect_handle(BtHost *h, uint16_t handle, uint8_t reason) {
    uint8_t p[3];
    wr16(p, handle);
    p[2] = reason;
    return bt_host_cmd(h, OP_DISCONNECT, p, 3);
}

static void disconnect(BtHost *h, uint8_t reason) { h->disc_sent = disconnect_handle(h, h->handle, reason); }

void bt_host_disconnect(BtHost *h) {
    if (h->connected && !h->disc_sent) disconnect(h, REASON_USER_ENDED);
}

#ifdef DSPI_BT_DUO
// ---- the timing role (BT_LEAD_*) ----

// Sends what is owed: Switch Role, once a link, or the policy that keeps a role held. One the queue refused
// goes at the next tick.
static void lead_kick(BtHost *h) {
    uint8_t p[7];
    if (!h->connected || h->disc_sent) return;
    if (h->lead & BT_LEAD_ASK) {
        memcpy(p, h->peer, 6);
        p[6] = 0x00;   // central
        if (bt_host_cmd(h, OP_SWITCH_ROLE, p, 7)) h->lead = (uint8_t)((h->lead & ~BT_LEAD_ASK) | BT_LEAD_ASKED);
    } else if (h->lead & BT_LEAD_WRITE) {
        wr16(p, h->handle);
        wr16(p + 2, 0x0000u);   // no role change, no hold, no sniff
        if (bt_host_cmd(h, OP_LINK_POLICY, p, 4)) h->lead &= (uint8_t)~BT_LEAD_WRITE;
    }
}

// A link has come. ours: the DSPi called, and such a call offers no role change.
static void lead_up(BtHost *h, bool ours) {
    bool early = (h->lead & BT_LEAD_EARLY) && !memcmp(h->lead_addr, h->peer, 6);
    h->lead = 0;
    if (!BT_LEAD(h)) return;
    h->lead = ours || early ? BT_LEAD_HELD | BT_LEAD_WRITE : BT_LEAD_ASK;
    lead_kick(h);
}

static void lead_event(BtHost *h, const uint8_t *q, uint8_t len) {   // Role Change: status, address, new role
    if (len < 8 || !BT_LEAD(h)) return;
    bool central = q[7] == 0x00;
    if (!h->connected) {   // while a call the host accepted asking for the role becomes a link
        if (!q[0] && central) {
            memcpy(h->lead_addr, q + 1, 6);
            h->lead |= BT_LEAD_EARLY;
        }
        return;
    }
    if (memcmp(q + 1, h->peer, 6)) return;
    if (q[0]) {   // only an answer to our own asking is a refusal
        if ((h->lead & (BT_LEAD_ASKED | BT_LEAD_HELD)) == BT_LEAD_ASKED) h->lead |= BT_LEAD_REFUSED;
    } else if (central) {
        if (!(h->lead & BT_LEAD_HELD)) h->lead = (uint8_t)((h->lead & ~(BT_LEAD_REFUSED | BT_LEAD_ASK)) | BT_LEAD_HELD | BT_LEAD_WRITE);
        lead_kick(h);
    } else {   // taken back: it shows, and is not asked for again
        h->lead &= (uint8_t)~(BT_LEAD_HELD | BT_LEAD_POLICY | BT_LEAD_WRITE | BT_LEAD_ASK);
    }
}
#endif

// ---- reconnect round: page bonded phones, newest first, each once ----

static void page_at(BtHost *h, uint8_t i) { h->ini = i <= BT_INI_ARG ? BT_INI(BT_INI_PAGE, i) : 0u; }

#ifdef DSPI_BT_DUO
bool bt_host_may_call(BtHost *h, bool user, uint8_t bit) {
    if (!h->duo || bt_duo_may_call(h->duo, h, user)) {
        h->waited &= (uint8_t)~bit;
        return true;
    }
    if (!(h->waited & bit)) {
        h->waited |= bit;
        if (h->call_waits < 0xFFFFu) h->call_waits++;
    }
    return false;
}
#endif

// Each phase sends at most one packet; one the queue refused goes at the next packet in (its queue drains).
static void ini_kick(BtHost *h) {
    uint8_t v = h->ini, ph = BT_INI_PH(v), arg = v & BT_INI_ARG;
#ifdef DSPI_BT_DUO
    if (ph != BT_INI_PAGE || (v & BT_INI_SENT)) h->waited &= (uint8_t)~BT_WAITED_CALL;   // no call waits any more
#endif
    if (ph == BT_INI_NEXT) {   // the paged phone refused our key: off the link, then the next bond
        if (h->connected && !h->disc_sent) disconnect(h, REASON_AUTH_FAIL);
        return;
    }
    if (!ph || ph == BT_INI_WAIT || (v & BT_INI_SENT)) return;
    if (ph == BT_INI_PAGE ? h->connected : ph >= BT_INI_AUTH && (!h->connected || h->disc_sent)) {
        h->ini = 0;
        return;
    }
    bool sent;
    switch (ph) {
    case BT_INI_PAGE: {
        uint8_t p[13];
#ifdef DSPI_BT_SOURCE
        if (h->src.user && arg == BT_INI_ARG) memcpy(p, h->src.target, 6);
        else
#endif
        if (BT_ROUND_CUT(h, arg) || !h->ops.bond_at || !h->ops.bond_at(h->ops.ctx, arg, p)) {   // the round is over
            if (h->retry & BT_RETRY_OUT) h->retry = 0;   // the bond in retry is gone
            h->ini = h->retry ? BT_INI(BT_INI_WAIT, 0) : 0u;
            return;
        }
#ifdef DSPI_BT_DUO
        // There is somebody to call, and it is the other host's turn: this call waits here and is tried again at the tick.
        if (!BT_CALL_OK(h, h->src.user && arg == BT_INI_ARG, BT_WAITED_CALL)) return;
#endif
        memcpy(h->peer, p, 6);   // reads back as the phone being paged
        wr16(p + 6, ACL_PACKET_TYPES);
        p[8] = 0x01;   // page scan repetition R1 (1.28 s), the phones' default
        p[9] = p[10] = p[11] = 0;   // reserved, clock offset unknown
        p[12] = BT_IS_SRC(h) || BT_LEAD(h) ? 0x00 : 0x01;   // the phone may take central: A2DP sources want it (so do we as one)
        sent = bt_host_cmd(h, OP_CREATE_CONN, p, 13);
        break;
    }
    case BT_INI_CANCEL: sent = bt_host_cmd(h, OP_CREATE_CANCEL, h->peer, 6); break;
    case BT_INI_AUTH:
        if (bt_host_secure(h)) {
            bt_host_ini(h, BT_INI(BT_INI_L2SIG, 0));
            return;
        }
        sent = h->auth_pending;
        break;
    case BT_INI_L2SIG:
    case BT_INI_L2MEDIA: {
        int r = bt_l2_connect(h, ph == BT_INI_L2SIG ? BT_ROLE_AV_SIG : BT_ROLE_AV_MEDIA);
        if (r < 0) {
            h->ini = 0;
            return;
        }
        sent = r > 0;
        break;
    }
    default: sent = bt_av_send(h); break;
    }
    if (sent) h->ini |= BT_INI_SENT;
}

void bt_host_ini(BtHost *h, uint8_t ini) {
    h->ini = ini;
    ini_kick(h);
}

static void round_start(BtHost *h) {
#ifdef WL_SHARE_WIFI_STREAMS
    if (h->scan & BT_SCAN_HELD) return;
#endif
#ifdef DSPI_BT_SOURCE
    if (BT_IS_SRC(h) && h->src.hold) return;   // bt_src_tick() calls them later
#endif
    if (h->state == BT_HOST_READY && (h->scan & BT_SCAN_PAGE) && !h->connected && !h->ini) bt_host_ini(h, BT_INI(BT_INI_PAGE, 0));
}

#ifdef DSPI_BT_DUO
void bt_host_ready(BtHost *h) {
    h->state = BT_HOST_READY;
    round_start(h);
}
#endif

#ifdef DSPI_BT_SOURCE
// As a retry with no window left: a time-out schedules no other, a refused key ends it.
void bt_host_call(BtHost *h) {
    if (h->state != BT_HOST_READY || h->connected || h->ini) return;
    h->retry = BT_RETRY_ON | BT_RETRY_OUT;
    h->retry_left = 0;
    round_start(h);
    if (!h->ini) h->retry = 0;   // not connectable, held, or no bond
}
#endif

void bt_host_tick(BtHost *h, uint32_t now_us) {
    bt_rc_kick(h, now_us);
    bt_av_kick(h, now_us);
    if (h->le_conn) bt_le_tick(h, now_us);
#ifdef DSPI_BT_SOURCE
    if (BT_IS_SRC(h)) bt_src_tick(h, now_us);
#endif
#ifdef DSPI_BT_DUO
    if (h->waited & BT_WAITED_CALL) ini_kick(h);   // a call that waited for the other host's: its turn may have come
    if (h->lead & (BT_LEAD_ASK | BT_LEAD_WRITE)) lead_kick(h);
#endif
    if (BT_INI_PH(h->ini) != BT_INI_WAIT || (int32_t)(now_us - h->retry_at) < 0) return;
#ifdef DSPI_BT_SOURCE
    if (BT_IS_SRC(h) && h->src.hold) return;
#endif
#ifdef DSPI_BT_DUO
    if (BT_IS_SRC(h) && bt_src_let_be(h)) {
        h->retry_at = now_us;   // due the moment the phone pauses, however long it played
        return;
    }
    // While the phone plays the headphones' retries keep the distance their regular calls keep (bt_src.c): 30 s, not 10 s.
    if (BT_IS_SRC(h) && BT_OTHER_PLAYS(h) && (int32_t)(now_us - h->retry_at) < (int32_t)(BT_SRC_CALL2_US - BT_RETRY_TIMEOUT_US)) return;
#endif
    h->retry |= BT_RETRY_OUT;
    bt_host_ini(h, BT_INI(BT_INI_PAGE, h->retry & BT_INI_ARG));
}

// Not connectable any more: a page out is cancelled. A link already up is reach_sync()'s to drop.
static void round_stop(BtHost *h) {
    uint8_t ph = BT_INI_PH(h->ini);
    h->retry = 0;
    if (ph == BT_INI_WAIT) h->ini = 0;
    if (ph == BT_INI_PAGE) {
        if (h->ini & BT_INI_SENT) bt_host_ini(h, BT_INI(BT_INI_CANCEL, 0));
        else h->ini = 0;
    } else if (ph == BT_INI_NEXT) {
        h->ini = 0;
        if (h->connected && !h->disc_sent) disconnect(h, REASON_AUTH_FAIL);
    }
}

#ifdef DSPI_BT_SOURCE
void bt_host_round_stop(BtHost *h) { round_stop(h); }
#endif

#ifdef WL_SHARE_WIFI_STREAMS
void bt_host_scan_hold(BtHost *h, bool on) {
    if (on && !(h->scan & BT_SCAN_HELD)) round_stop(h);   // a phone it reached would only be dropped again
    h->scan = (uint8_t)(on ? h->scan | BT_SCAN_HELD : h->scan & ~BT_SCAN_HELD);
}
#endif

// The link went down: only a paged phone that refused our key goes on to the next bond.
static void link_gone(BtHost *h) {
    link_down(h);
    uint8_t v = h->ini;
    h->ini = 0;
    if (BT_INI_PH(v) == BT_INI_NEXT) {
        page_at(h, v & BT_INI_ARG);
        ini_kick(h);
    }
}

// Schedules the next retry page, spaced for the outcome; false once the window cannot pay for it.
static bool retry_next(BtHost *h, uint8_t status) {
    bool exists = status == STATUS_CONN_EXISTS;
    uint8_t cost = exists ? BT_RETRY_EXISTS_S : status == STATUS_PAGE_TIMEOUT ? BT_RETRY_TIMEOUT_S : 0xFFu;
    if (cost > h->retry_left) return false;
    h->retry_left = (uint8_t)(h->retry_left - cost);
    h->retry_at = h->now_us + (exists ? BT_RETRY_EXISTS_US : BT_RETRY_TIMEOUT_US);
    h->retry = (uint8_t)((h->retry & ~(BT_RETRY_OUT | BT_RETRY_QUIET)) | BT_RETRY_ON | (exists ? 0u : BT_RETRY_QUIET));
    return true;
}

// A phone still holding the link we lost answers 0x0B or ignores the page until its supervision
// timeout drops it: one bond is paged again after the round (see "Bluetooth reconnect").
static void page_failed(BtHost *h, uint8_t status) {
    note(h, BT_HE_PAGE, OP_CREATE_CONN, status);
#ifdef DSPI_BT_DUO
    if (BT_IS_SRC(h) && status == STATUS_PAGE_TIMEOUT && h->src.missed < 0xFFu) h->src.missed++;
#endif
    uint8_t i = h->ini & BT_INI_ARG;
    if (BT_INI_PH(h->ini) != BT_INI_PAGE) {
        h->ini = h->retry = 0;   // a cancel: the round was already over
    } else if (h->retry & BT_RETRY_OUT) {
        if (!retry_next(h, status)) h->retry = 0;
        h->ini = h->retry ? BT_INI(BT_INI_WAIT, 0) : 0u;
    } else {
        bool exists = status == STATUS_CONN_EXISTS;
        if (exists ? !h->retry || (h->retry & BT_RETRY_QUIET) : !h->retry && !i && status == STATUS_PAGE_TIMEOUT) {
            h->retry = (uint8_t)i;
            h->retry_left = BT_RETRY_WINDOW_S;
            if (!retry_next(h, status)) h->retry = 0;
        }
        page_at(h, (uint8_t)(i + 1u));
    }
    ini_kick(h);
}

#ifdef DSPI_BT_DUO
void bt_host_call_lost(BtHost *h) {
    h->src.scanning = false;
    if (BT_INI_PH(h->ini) == BT_INI_PAGE || BT_INI_PH(h->ini) == BT_INI_CANCEL) page_failed(h, STATUS_PAGE_TIMEOUT);
}
#endif

static void security_done(BtHost *h, bool ok) {
    h->auth_pending = false;
    if (!ok) note(h, BT_HE_SECURITY, 0, 0);
#ifdef DSPI_BT_SOURCE
    if (!ok) h->src.parked = true;
#endif
    bt_l2_security(h, ok);
    if (BT_INI_PH(h->ini) != BT_INI_AUTH) return;
    if (ok) {
        bt_host_ini(h, BT_INI(BT_INI_L2SIG, 0));
        return;
    }
    uint8_t next = (uint8_t)((h->ini & BT_INI_ARG) + 1u);   // the phone forgot us: never re-pair from a page
    h->ini = next <= BT_INI_ARG ? BT_INI(BT_INI_NEXT, next) : 0u;
    if (h->connected && !h->disc_sent) disconnect(h, REASON_AUTH_FAIL);
}

bool bt_host_secure(BtHost *h) {
    if (h->encrypted) return true;
    if (!h->auth_pending) h->auth_pending = cmd_handle(h, OP_AUTH_REQ, 0, false);
    return false;
}

static uint16_t script_op(uint8_t step) {
    static const uint16_t ops[S_COUNT] = { OP_EVENT_MASK, OP_SSP_MODE, OP_DEF_LINK_POLICY, OP_COD,
                                           OP_LOCAL_NAME, OP_EIR, OP_PAGE_SCAN_TYPE, OP_INQ_SCAN_TYPE,
                                           OP_PAGE_TIMEOUT, OP_LE_HOST_SUPPORT, OP_LE_EVENT_MASK,
                                           OP_LE_DEFAULT_DLEN };
    return step < S_COUNT ? ops[step] : 0u;
}

static void cmd_done(BtHost *h, uint16_t op, uint8_t status, const uint8_t *r, uint8_t rn) {
    if (h->wait_le) {
        h->wait_le = false;
        if (status) {
            h->n[BT_N_CMD_FAILS]++;
            note(h, BT_HE_CMD, op, status);
        }
        bt_le_cmd_done(h, op, status);
        return;
    }
    if (op == OP_READ_RAW_RSSI) {   // fails when the link drops meanwhile: counted, never the last error
        if (status) h->n[BT_N_CMD_FAILS]++;
        else if (rn >= 3 && h->connected && (rd16(r) & 0x0FFFu) == h->handle) h->rssi = (int8_t)r[2];
        return;
    }
#ifdef DSPI_BT_DUO
    // The controller would not even ask. (An answer that comes after the link has gone finds nothing asked.)
    if (op == OP_SWITCH_ROLE && status && (h->lead & (BT_LEAD_ASKED | BT_LEAD_HELD)) == BT_LEAD_ASKED) h->lead |= BT_LEAD_REFUSED;
    if (op == OP_LINK_POLICY && !status && (h->lead & BT_LEAD_HELD)) h->lead |= BT_LEAD_POLICY;   // not for a role that went meanwhile
#endif
    if (status) {
        h->n[BT_N_CMD_FAILS]++;
        note(h, BT_HE_CMD, op, status);
        if (op == OP_AUTH_REQ || op == OP_SET_ENCRYPTION || op == OP_KEY_SIZE) security_done(h, false);
        if (op == OP_DISCONNECT) {   // retried by the next bt_host_disconnect(); an unknown handle is already gone
            h->disc_sent = false;
            if (status == STATUS_UNKNOWN_CONN && h->connected) link_gone(h);
        }
#ifdef DSPI_BT_SOURCE
        if (op == 0x0401u && BT_IS_SRC(h)) bt_src_scan_failed(h);   // Inquiry
#endif
        uint8_t ph = BT_INI_PH(h->ini);
        if (op == OP_CREATE_CONN && (ph == BT_INI_PAGE || ph == BT_INI_CANCEL)) page_failed(h, status);
        // No page left to cancel: its Connection Complete has been and gone. One already up still reports.
        if (op == OP_CREATE_CANCEL && ph == BT_INI_CANCEL && status != STATUS_CONN_EXISTS) h->ini = 0;
    } else if (op == OP_KEY_SIZE && rn >= 3) {
        h->key_size = r[2];
        if (h->key_size < MIN_KEY_SIZE) {
            note(h, BT_HE_KEY_SIZE, op, h->key_size);
            disconnect(h, REASON_AUTH_FAIL);
            security_done(h, false);
        } else {
            h->encrypted = true;
            security_done(h, true);
        }
    }
    if (h->state == BT_HOST_CONFIG && op == script_op(h->step)) {
        if (++h->step >= S_COUNT) {
            h->state = BT_HOST_READY;
            round_start(h);
        }
    }
}

#ifdef DSPI_BT_DUO
// Class of device: headset, hands-free set, loudspeaker, headphones or hi-fi set. With the output on such a caller is
// never a phone: headphones the DSPi has forgotten still call it, and would hold the one link phones have.
static bool plays_sound(const uint8_t cod[3]) {
    uint8_t minor = cod[0] >> 2;
    return (cod[1] & 0x1Fu) == 4u && (minor == 1u || minor == 2u || minor == 5u || minor == 6u || minor == 10u);
}
#endif

static void event(BtHost *h, const uint8_t *e, uint16_t n) {
    h->n[BT_N_EVENTS]++;
    if (n < 2 || e[1] + 2u > n) return;
    uint8_t code = e[0], len = e[1];
    const uint8_t *q = e + 2;
    switch (code) {
    case HCI_EVT_CMD_COMPLETE:
        if (len < 3) break;
        h->cmd_credits = q[0];
        if (rd16(q + 1) && h->waiting && rd16(q + 1) == h->wait_op) {
            h->waiting = false;
            cmd_done(h, rd16(q + 1), len >= 4 ? q[3] : 0, q + 4, (uint8_t)(len >= 4 ? len - 4 : 0));
        }
        break;
    case HCI_EVT_CMD_STATUS:
        if (len < 4) break;
        h->cmd_credits = q[1];
        if (rd16(q + 2) && h->waiting && rd16(q + 2) == h->wait_op) {
            h->waiting = false;
            cmd_done(h, rd16(q + 2), q[0], NULL, 0);
        }
        break;
    case EVT_CONN_REQUEST: {
        if (len < 10) break;
        // ACL, nobody else, and connectable as wanted (a scan 0 not yet written lets a page through)
        bool ok = q[9] == 0x01 && !h->connected && h->state == BT_HOST_READY && (h->scan & BT_SCAN_PAGE);
#ifdef DSPI_BT_SOURCE
        ok = ok && (bt_src_may_pair(h, q) || !h->ops.peer_ok || h->ops.peer_ok(h->ops.ctx, q));
#endif
#ifdef DSPI_BT_DUO
        ok = ok && !(h->duo && !BT_IS_SRC(h) && plays_sound(q + 6));
#endif
        uint8_t ph = BT_INI_PH(h->ini), same = memcmp(q, h->peer, 6) == 0;
        if (ok) h->retry = 0;
#ifdef DSPI_BT_DUO
        // A role reported for an earlier call of this device that never became a link is not this call's.
        if (ok && !memcmp(q, h->lead_addr, 6)) h->lead &= (uint8_t)~BT_LEAD_EARLY;
#endif
        if (ok && ph == BT_INI_WAIT) {
            h->ini = 0;
        } else if (ok && ph == BT_INI_PAGE) {   // the phone coming to us wins: cancel queued ahead of the accept
            if (h->ini & BT_INI_SENT) bt_host_ini(h, BT_INI(BT_INI_CANCEL, same));
            else h->ini = 0;
        } else if (ok && ph == BT_INI_CANCEL) {
            h->ini |= same;
        }
        // accept: stay peripheral (a source becomes central); reject: decision B10
        uint8_t x = ok ? (BT_IS_SRC(h) || BT_LEAD(h) ? 0x00u : 0x01u) : REASON_RESOURCES;
        cmd_addr(h, ok ? OP_ACCEPT_CONN : OP_REJECT_CONN, q, &x, 1);
#ifdef DSPI_BT_SOURCE
        if (ok && BT_IS_SRC(h)) bt_src_accepted(h, q);
#endif
        if (!ok) h->n[BT_N_CONN_REJECTS]++;
        break;
    }
    case EVT_CONN_COMPLETE: {
        if (len < 11 || q[9] != 0x01) break;
        uint8_t v = h->ini, ph = BT_INI_PH(v);
        bool ours = (ph == BT_INI_PAGE || ph == BT_INI_CANCEL) && memcmp(q + 3, h->peer, 6) == 0;
        uint16_t handle = rd16(q + 1) & 0x0FFFu;
        if (q[0] == 0) {
            // One link only. A page that completed past its cancel goes, unless that phone is the one calling us.
            // A host kept only to set the controller up takes none: it asked for none (BT_SETUP_ONLY).
            if (h->connected && handle == h->handle) break;   // the link we have, reported twice
            if (h->connected || (ours && ph == BT_INI_CANCEL && !(v & 1u)) || BT_SETUP_ONLY(h)) {
                disconnect_handle(h, handle, REASON_USER_ENDED);
                if (!h->connected) h->ini = 0;
                break;
            }
            link_down(h);
            h->connected = true;
            h->handle = handle;
            memcpy(h->peer, q + 3, 6);
            h->disc_reason = 0;
            h->n[BT_N_CONNS]++;
            h->ini = 0;   // any link ends the round; only our own page goes on to drive it
            // A retried phone refusing our key ends the round (index 7 has no next).
            uint8_t arg = h->retry & BT_RETRY_OUT ? BT_INI_ARG : v & BT_INI_ARG;
            h->retry = 0;
#ifdef DSPI_BT_DUO
            lead_up(h, ours && ph == BT_INI_PAGE);
#endif
            if (ours && ph == BT_INI_PAGE) bt_host_ini(h, BT_INI(BT_INI_AUTH, arg));
        } else {
#ifdef DSPI_BT_DUO
            if (!memcmp(q + 3, h->lead_addr, 6)) h->lead &= (uint8_t)~BT_LEAD_EARLY;   // the link it was reported for did not come
#endif
            if (ours) page_failed(h, q[0]);
#ifdef DSPI_BT_SOURCE
            else if (BT_IS_SRC(h)) bt_src_no_link(h);
#endif
        }
        break;
    }
#ifdef DSPI_BT_DUO
    case EVT_ROLE_CHANGE:
        lead_event(h, q, len);
        break;
#endif
    case EVT_LE_META:
        bt_le_meta(h, q, len);
        break;
    case EVT_DISCONNECTED:
        if (len >= 4 && !q[0] && h->le_conn && (rd16(q + 1) & 0x0FFFu) == h->le.handle) {   // the LE link first:
            bt_le_down(h);   // a BR/EDR handle no longer connected may hold the same value
            break;
        }
        if (len < 4 || q[0] || !h->connected || (rd16(q + 1) & 0x0FFFu) != h->handle) break;
        h->disc_reason = q[3];
        h->n[BT_N_DISCONNECTS]++;
        link_gone(h);
        break;
    case EVT_AUTH_COMPLETE:
        if (len < 3 || !h->connected || (rd16(q + 1) & 0x0FFFu) != h->handle) break;
        if (q[0]) {
            note(h, BT_HE_PAIRING, OP_AUTH_REQ, q[0]);
            security_done(h, false);
        } else if (h->auth_pending && !h->encrypted) {
            cmd_handle(h, OP_SET_ENCRYPTION, 1, true);
        }
        break;
    case EVT_ENC_CHANGE:
        if (len < 4 || !h->connected || (rd16(q + 1) & 0x0FFFu) != h->handle) break;
        if (q[0] || !q[3]) {
            h->encrypted = false;
            if (q[0]) security_done(h, false);
        } else {
            cmd_handle(h, OP_KEY_SIZE, 0, false);
        }
        break;
    case EVT_NOCP:
        for (uint8_t i = 0; len >= 1u + 4u * (i + 1u) && i < q[0]; i++) {
            uint16_t hd = rd16(q + 1 + 4 * i) & 0x0FFFu;
            if (h->le_conn && hd == h->le.handle) {
                uint16_t c = (uint16_t)(h->le_credits + rd16(q + 3 + 4 * i));
                h->le_credits = (uint8_t)(c > h->le.credits_max ? h->le.credits_max : c);
                continue;
            }
            if (hd != h->handle) continue;
            uint16_t c = (uint16_t)(h->acl_credits + rd16(q + 3 + 4 * i));
            h->acl_credits = (uint8_t)(c > h->acl_credits_max ? h->acl_credits_max : c);
        }
        break;
    case EVT_PIN_REQUEST:   // decision B3: no legacy PIN pairing
        if (len < 6) break;
        h->n[BT_N_PIN_REJECTS]++;
        cmd_addr(h, OP_PIN_NEG, q, NULL, 0);
        break;
    case EVT_LINK_KEY_REQ: {
        if (len < 6) break;
        uint8_t key[16];
#ifdef DSPI_BT_SOURCE
        bool stale = h->src.repair && bt_src_may_pair(h, q);   // the user asked to pair afresh
#else
        const bool stale = false;
#endif
        if (!stale && h->ops.bond_find && h->ops.bond_find(h->ops.ctx, q, key)) {
            h->n[BT_N_KEY_FOUND]++;
            cmd_addr(h, OP_LINK_KEY_REPLY, q, key, 16);
        } else {
            h->n[BT_N_KEY_MISSING]++;
            cmd_addr(h, OP_LINK_KEY_NEG, q, NULL, 0);
        }
        memset(key, 0, sizeof key);
        break;
    }
    case EVT_LINK_KEY_NOTIFY:
        if (len < 23) break;
        h->n[BT_N_PAIRINGS]++;
        if (h->ops.bond_new) h->ops.bond_new(h->ops.ctx, q, q + 6, q[22]);
        break;
    case EVT_IO_CAP_REQUEST: {
        if (len < 6) break;
#ifdef DSPI_BT_SOURCE
        // A source pairs only with what the user is connecting. A sink does not pair anew with a phone it paged
        // without our key, and not at all while it is kept only to set the controller up (BT_SETUP_ONLY).
        if (BT_IS_SRC(h) ? !bt_src_may_pair(h, q) : (BT_INI_PH(h->ini) == BT_INI_AUTH || BT_SETUP_ONLY(h))) {
#else
        if (BT_INI_PH(h->ini) == BT_INI_AUTH) {   // a phone we paged without our key: no new pairing
#endif
            uint8_t r = REASON_NO_PAIRING;
            cmd_addr(h, OP_IO_CAP_NEG, q, &r, 1);
            break;
        }
        uint8_t x[3] = { IO_NO_IN_NO_OUT, 0x00, AUTH_GENERAL_BOND };
        cmd_addr(h, OP_IO_CAP_REPLY, q, x, 3);
        break;
    }
    case EVT_USER_CONFIRM:   // Just Works: nothing to show, nothing to compare
        if (len < 6) break;
        cmd_addr(h, OP_USER_CONFIRM, q, NULL, 0);
        break;
    case EVT_SSP_COMPLETE:
        if (len >= 7 && q[0]) note(h, BT_HE_PAIRING, 0, q[0]);
        break;
    default:
#ifdef DSPI_BT_SOURCE
        if (BT_IS_SRC(h)) bt_src_event(h, code, q, len);
#endif
        break;
    }
}

void bt_host_rssi_kick(BtHost *h, uint32_t now_us) {
    uint8_t t = (uint8_t)(now_us >> 20);
    if (h->state != BT_HOST_READY || !h->connected || !h->encrypted || h->disc_sent || h->waiting || h->cmdq_len ||
        (uint8_t)(t - h->rssi_at) < BT_RSSI_EVERY)
        return;
    if (cmd_handle(h, OP_READ_RAW_RSSI, 0, false)) h->rssi_at = t;
}

void bt_host_init(BtHost *h, const BtHostOps *ops, uint8_t scan, uint16_t acl_len, uint16_t acl_num) {
    uint16_t starts = h->ms.starts;   // bt_audio.c follows this count; a controller restart must not rewind it
    BtHostOps o = *ops;               // ops may be h's own (bt_ctl.c restarts the host with them)
    if (h->le_conn && o.le_link) o.le_link(o.ctx, false);   // a controller restart drops the central
#ifdef DSPI_BT_DUO
    uint8_t *lent = h->src.rsv.mem;   // the send reserve's memory is its owner's to take back, not a restart's
    uint32_t lent_bytes = h->src.rsv.cap;
#endif
    memset(h, 0, sizeof *h);
#ifdef DSPI_BT_DUO
    bt_rsv_set(&h->src.rsv, lent, lent_bytes, 0);   // empty; the next stream sets its limit
#endif
    h->ms.starts = starts;
    h->ops = o;
    h->rssi = BT_RSSI_NONE;
    h->scan = scan;
    h->scan_set = 0xFF;
    h->cmd_credits = 1;
    h->acl_mtu = acl_len ? acl_len : 27u;
    if (h->acl_mtu > BT_ACLQ_BYTES / 2u) h->acl_mtu = BT_ACLQ_BYTES / 2u;
    h->acl_credits_max = (uint8_t)(acl_num < BT_ACL_CREDITS_MAX ? (acl_num ? acl_num : 1u) : BT_ACL_CREDITS_MAX);
    h->acl_credits = h->acl_credits_max;
    h->l2_next_cid = 0x0040u;
    h->state = BT_HOST_CONFIG;
}

// Connectable again (reachable, or the setting) starts a round; no longer connectable ends one.
void bt_host_set_scan(BtHost *h, uint8_t scan) {
    uint8_t was = h->scan;
#ifdef WL_SHARE_WIFI_STREAMS
    h->scan = (uint8_t)((was & BT_SCAN_HELD) | (scan & (BT_SCAN_INQUIRY | BT_SCAN_PAGE)));
#else
    h->scan = scan & (BT_SCAN_INQUIRY | BT_SCAN_PAGE);
#endif
    if (!(h->scan & BT_SCAN_PAGE)) round_stop(h);
    else if (!(was & BT_SCAN_PAGE)) {
#ifdef DSPI_BT_SOURCE
        h->src.parked = false;   // switched on again: an earlier Disconnect no longer holds
#endif
        round_start(h);
    }
}

void bt_host_rx(BtHost *h, uint8_t type, const uint8_t *p, uint16_t n, uint32_t now_us) {
    h->now_us = now_us;
    if (type == BT_PKT_EVT) {
        event(h, p, n);
    } else if (type == BT_PKT_ACL && n >= BT_ACL_HDR && h->le_conn && (rd16(p) & 0x0FFFu) == h->le.handle) {
        bt_le_acl(h, p, n);
    } else if (type == BT_PKT_ACL && n >= BT_ACL_HDR && h->connected) {
        uint16_t hd = rd16(p), len = rd16(p + 2);
        if ((hd & 0x0FFFu) != h->handle || len + BT_ACL_HDR > n) return;
        h->n[BT_N_ACL_IN]++;
        bt_l2_acl(h, p, (uint16_t)(len + BT_ACL_HDR));
    }
    ini_kick(h);
    bt_rc_kick(h, now_us);
    if ((h->av.dr & (BT_DR_ON | BT_DR_SENT)) == BT_DR_ON) bt_av_kick(h, now_us);   // the initial report, owed
    bt_le_sync(h);
}
