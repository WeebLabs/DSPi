/*
 * bt_le.c: LE half of the Bluetooth host (see bt_le.h). Commands and events: Core Vol 4 Part E 7.8
 * and 7.7.65; fixed channels and refusals: research_bluetooth.md 1.6, 3.5, 3.6 and 7.
 */
#include "bt_le.h"
#include "radio_name.h"

#include <string.h>

#define OP_DISCONNECT       0x0406u
#define OP_LE_RAND_ADDR     0x2005u
#define OP_LE_ADV_PARAMS    0x2006u
#define OP_LE_ADV_DATA      0x2008u
#define OP_LE_SCAN_RSP      0x2009u
#define OP_LE_ADV_ENABLE    0x200Au
#define OP_LE_LTK_NEG       0x201Bu
#define OP_LE_PARAM_REPLY   0x2020u

#define CID_ATT             0x0004u
#define CID_SIG             0x0005u
#define CID_SMP             0x0006u
#define REASON_USER_ENDED   0x13u
#define ADV_WANT_ON         0x80u     // adv: the enable value of the Set_Advertising_Enable out

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

void bt_le_init(BtHost *h, uint16_t len, uint8_t num) {
    BtLe *l = &h->le;
    l->tx_max = len < 27u ? 27u : len;
    l->credits_max = num < BT_LE_CREDITS_MAX ? num : BT_LE_CREDITS_MAX;
    h->le_credits = l->credits_max;
    l->att.mtu = BT_ATT_MTU_MIN;
    bt_le_sync(h);
}

static bool streaming(const BtHost *h) { return h->av.state == BT_AV_STREAMING; }

// Advertising and a new central: BLE control on, and no Wi-Fi stream hold.
static bool le_open(const BtHost *h) {
#ifdef WL_SHARE_WIFI_STREAMS
    if (h->le.hold & BT_LE_H_ON) return false;
#endif
    return h->ops.le_on;
}

static bool hold_drop(const BtLe *l) {
#ifdef WL_SHARE_WIFI_STREAMS
    return (l->hold & BT_LE_H_DROP) != 0;
#else
    (void)l;
    return false;
#endif
}

// The advertising command owed, 0 when none: set up step by step while wanted, else switched off.
static uint16_t adv_next(const BtHost *h) {
    const BtLe *l = &h->le;
    uint8_t a = l->adv;
    if (h->state != BT_HOST_READY) return 0;
    if (l->kill || (h->le_conn && (l->idle_drop || !h->ops.le_on || hold_drop(l)) && !l->disc_sent)) return OP_DISCONNECT;
    if (a & BT_LE_A_FAIL) return 0;
    if (!le_open(h) || !l->credits_max || h->le_conn) return a & BT_LE_A_ON ? OP_LE_ADV_ENABLE : 0u;
    if (!(a & BT_LE_A_ADDR)) {
        uint8_t t[6];   // no stored address yet: nothing to advertise from
        return h->ops.le_addr && h->ops.le_addr(h->ops.ctx, t) ? OP_LE_RAND_ADDR : 0u;
    }
    if (!(a & BT_LE_A_PARAMS) || !(a & BT_LE_A_SLOW) != !streaming(h))
        return a & BT_LE_A_ON ? OP_LE_ADV_ENABLE : OP_LE_ADV_PARAMS;   // parameters change only while off
    if (!(a & BT_LE_A_DATA)) return OP_LE_ADV_DATA;
    if (!(a & BT_LE_A_RSP)) return OP_LE_SCAN_RSP;
    return a & BT_LE_A_ON ? 0u : OP_LE_ADV_ENABLE;
}

void bt_le_sync(BtHost *h) {
    const BtLe *l = &h->le;
    uint8_t o = adv_next(h) ? BT_LE_OWED_CMD : 0u;
    if (h->le_conn && (l->rsp_len || l->mst == BT_LE_M_TX)) o |= BT_LE_OWED_ACL;
    h->le_owed = o;
}

// Advertising data: flags (general discoverable, LE only) and the vendor service UUID.
static uint8_t adv_data(uint8_t *p) {
    static const uint8_t head[5] = { 0x02, 0x01, 0x06, 0x11, 0x07 };
    memcpy(p, head, sizeof head);
    memcpy(p + 5, bt_gatt_uuid_svc, 16);
    return 21;
}

// Scan response: the name, shortened (cut at a character) past the 29 bytes it has room for.
static uint8_t scan_rsp(const BtHost *h, uint8_t *p) {
    char name[32];
    memset(name, 0, sizeof name);
    if (h->ops.name) h->ops.name(name);
    uint8_t full = radio_name_prep(name);
    memset(name + 29, 0, 3);
    uint8_t nl = radio_name_prep(name);
    p[0] = (uint8_t)(nl + 1u);
    p[1] = nl < full ? 0x08u : 0x09u;
    memcpy(p + 2, name, nl);
    return (uint8_t)(nl + 2u);
}

uint16_t bt_le_cmd(BtHost *h, uint8_t *out, uint16_t cap) {
    BtLe *l = &h->le;
    uint16_t op = adv_next(h);
    uint8_t *p = out + 3, n;
    if (!op || cap < 3u + 32u) return 0;
    switch (op) {
    case OP_DISCONNECT:   // a second central, else our own link once BLE control is off or it went idle
        l->kill_out = l->kill != 0;
        wr16(p, l->kill_out ? (uint16_t)(l->kill & 0x0FFFu) : l->handle);
        p[2] = REASON_USER_ENDED;
        if (l->kill_out) l->kill = 0;
        else l->disc_sent = true;
#ifdef WL_SHARE_WIFI_STREAMS
        if (!l->kill_out) l->hold &= (uint8_t)~BT_LE_H_DROP;   // one try: a failed one waits for the next pass
#endif
        n = 3;
        break;
    case OP_LE_RAND_ADDR:
        h->ops.le_addr(h->ops.ctx, p);
        n = 6;
        break;
    case OP_LE_ADV_PARAMS: {
        uint16_t iv = streaming(h) ? BT_LE_ADV_SLOW : BT_LE_ADV_FAST;
        memset(p, 0, 15);
        wr16(p, iv);
        wr16(p + 2, iv);
        p[5] = 0x01;   // own address: random (static)
        p[13] = 0x07;  // all three channels
        l->adv = (uint8_t)(streaming(h) ? l->adv | BT_LE_A_SLOW : l->adv & ~BT_LE_A_SLOW);
        n = 15;
        break;
    }
    case OP_LE_ADV_DATA:
    case OP_LE_SCAN_RSP:
        memset(p, 0, 32);
        p[0] = op == OP_LE_ADV_DATA ? adv_data(p + 1) : scan_rsp(h, p + 1);
        n = 32;
        break;
    default: {
        bool on = !(l->adv & BT_LE_A_ON);
        p[0] = on ? 1u : 0u;
        l->adv = (uint8_t)(on ? l->adv | ADV_WANT_ON : l->adv & ~ADV_WANT_ON);
        n = 1;
        break;
    }
    }
    wr16(out, op);
    out[2] = n;
    return (uint16_t)(3u + n);
}

void bt_le_cmd_done(BtHost *h, uint16_t op, uint8_t status) {
    BtLe *l = &h->le;
    if (op == OP_DISCONNECT) {
        if (!status || l->kill_out || !h->le_conn) return;
        if (status == 0x02u) bt_le_down(h);   // unknown connection: already gone
        else l->disc_sent = false;            // tried again
        return;
    }
    if (status) {
        l->adv |= BT_LE_A_FAIL;   // until the setting, the name or the link changes
        l->n[BT_LE_N_ADV_ERR]++;
        return;
    }
    switch (op) {
    case OP_LE_RAND_ADDR: l->adv |= BT_LE_A_ADDR; break;
    case OP_LE_ADV_PARAMS: l->adv |= BT_LE_A_PARAMS; break;
    case OP_LE_ADV_DATA: l->adv |= BT_LE_A_DATA; break;
    case OP_LE_SCAN_RSP: l->adv |= BT_LE_A_RSP; break;
    case OP_LE_ADV_ENABLE:
        l->adv = (uint8_t)(l->adv & ADV_WANT_ON ? l->adv | BT_LE_A_ON : l->adv & ~BT_LE_A_ON);
        break;
    default: break;
    }
}

void bt_le_enable(BtHost *h, bool on) {
    h->ops.le_on = on;
    h->le.adv &= (uint8_t)~BT_LE_A_FAIL;
    bt_le_sync(h);
}

void bt_le_rename(BtHost *h) {
    h->le.adv &= (uint8_t)~(BT_LE_A_RSP | BT_LE_A_FAIL);
    bt_le_sync(h);
}

#ifdef WL_SHARE_WIFI_STREAMS
void bt_le_hold(BtHost *h, bool on) {
    BtLe *l = &h->le;
    uint8_t v = (uint8_t)(on ? l->hold | BT_LE_H_ON : l->hold & ~BT_LE_H_ON);
    if (v == l->hold) return;
    l->hold = v;
    l->adv &= (uint8_t)~BT_LE_A_FAIL;   // each edge is a fresh try, as a setting change is
    bt_le_sync(h);
}

void bt_le_hold_drop(BtHost *h) {
    if (!h->le_conn) return;
    h->le.hold |= BT_LE_H_DROP;
    bt_le_sync(h);
}
#endif

// ---- link ----

static void link_reset(BtLe *l) {
    l->mst = BT_LE_M_IDLE;
    l->track = BT_LE_T_NONE;
    l->rsp_len = l->l2_left = l->mlen = l->moff = l->dl_tx = 0;
    l->l2_stream = l->wr_ok = l->disc_sent = l->idle_drop = false;
#ifdef WL_SHARE_WIFI_STREAMS
    l->hold &= (uint8_t)~BT_LE_H_DROP;
#endif
    l->att.mtu = BT_ATT_MTU_MIN;
    l->att.cccd = 0;
}

void bt_le_meta(BtHost *h, const uint8_t *q, uint8_t len) {
    BtLe *l = &h->le;
    if (!len) return;
    switch (q[0]) {
    case 0x01: {   // LE Connection Complete
        if (len < 19) break;
        l->adv &= (uint8_t)~BT_LE_A_ON;   // a connection, or its failure, ends undirected advertising
        if (q[1]) break;
        uint16_t handle = rd16(q + 2) & 0x0FFFu;
        if (!le_open(h) || h->le_conn || q[4] != 0x01) {   // one central, and only while on and not held
            if (!l->kill) {
                l->kill = (uint16_t)(handle | 0x8000u);
            } else {   // a third at once: the queue (its failure would read as the A2DP link's)
                uint8_t p[3];
                wr16(p, handle);
                p[2] = REASON_USER_ENDED;
                bt_host_cmd(h, OP_DISCONNECT, p, 3);
            }
            l->n[BT_LE_N_REJECTS]++;
            break;
        }
        link_reset(l);
        h->le_conn = true;
        h->le_credits = l->credits_max;
        l->handle = handle;
        l->req_at = h->now_us;
        memcpy(l->peer, q + 5, 7);
        l->n[BT_LE_N_CONNS]++;
        if (h->ops.le_link) h->ops.le_link(h->ops.ctx, true);
        break;
    }
    case 0x05: {   // LTK Request: no pairing, so no key; the link stays unencrypted
        if (len < 13) break;
        uint8_t p[2] = { q[1], q[2] };
        bt_host_cmd(h, OP_LE_LTK_NEG, p, 2);
        break;
    }
    case 0x06: {   // Remote Connection Parameter Request: accepted as asked
        if (len < 11) break;
        uint8_t p[14];
        memcpy(p, q + 1, 10);
        memset(p + 10, 0, 4);
        bt_host_cmd(h, OP_LE_PARAM_REPLY, p, 14);
        break;
    }
    case 0x07:   // Data Length Change
        if (len >= 11 && (rd16(q + 1) & 0x0FFFu) == l->handle) l->dl_tx = rd16(q + 3);
        break;
    default: break;
    }
}

// wr_ok goes too: a late continuation of the dropped write must not land in a reply built in msg.
void bt_le_tick(BtHost *h, uint32_t now_us) {
    BtLe *l = &h->le;
    if (l->mst == BT_LE_M_RX && (int32_t)(now_us - l->frag_at) >= (int32_t)BT_LE_RX_TIMEOUT_US) {
        l->mst = BT_LE_M_IDLE;
        l->wr_ok = false;
        l->n[BT_LE_N_FRAG_DROP]++;
    }
    if (l->idle_drop || (int32_t)(now_us - l->req_at) < (int32_t)BT_LE_IDLE_US) return;
    l->idle_drop = true;
    bt_le_sync(h);
}

void bt_le_down(BtHost *h) {
    BtLe *l = &h->le;
    h->le_conn = false;
    h->le_credits = l->credits_max;   // the controller frees the link's buffers
    link_reset(l);
    l->adv &= (uint8_t)~BT_LE_A_FAIL;
    l->n[BT_LE_N_DISCONNECTS]++;
    if (h->ops.le_link) h->ops.le_link(h->ops.ctx, false);
}

// ---- responses: one ACL packet in rsp, PB 00 as LE-U requires ----

static uint16_t rsp_cap(const BtLe *l) {
    uint16_t c = (uint16_t)(l->tx_max + 4u < BT_LE_RSP ? l->tx_max + 4u : BT_LE_RSP);
    return (uint16_t)(c - BT_ACL_HDR - BT_L2_HDR);
}

static void rsp_commit(BtHost *h, uint16_t cid, uint16_t n) {
    uint8_t *p = h->le.rsp;
    wr16(p, h->le.handle);
    wr16(p + 2, (uint16_t)(BT_L2_HDR + n));
    wr16(p + 4, n);
    wr16(p + 6, cid);
    h->le.rsp_len = (uint16_t)(BT_ACL_HDR + BT_L2_HDR + n);
}

static uint8_t *rsp_alloc(BtHost *h) {
    if (!h->le.rsp_len) return h->le.rsp + BT_ACL_HDR + BT_L2_HDR;
    h->le.n[BT_LE_N_RSP_DROP]++;
    return NULL;
}

// ---- the command characteristic: fragments of one request gathered into msg ----

static void wr_data(BtLe *l, const uint8_t *d, uint16_t k) {
    if (!l->wr_ok) return;
    if (l->mlen + k > BT_LE_MSG_MAX) {   // larger than any request: dropped, the client times out
        l->wr_ok = false;
        l->mst = BT_LE_M_IDLE;
        l->n[BT_LE_N_FRAG_DROP]++;
        return;
    }
    memcpy(l->msg + l->mlen, d, k);
    l->mlen = (uint16_t)(l->mlen + k);
}

// v: the written value as far as this fragment holds it (fragment header first).
static void wr_begin(BtLe *l, const uint8_t *v, uint16_t k, bool req, uint32_t now) {
    l->wr_req = req;
    l->wr_ok = false;
    if (!k) {
        l->n[BT_LE_N_FRAG_DROP]++;
        return;
    }
    uint8_t fh = v[0];
    if (fh & BT_FRAG_FIRST) {
        if (l->mst == BT_LE_M_TX) l->n[BT_LE_N_PREEMPT]++;   // a new request wins over output still draining
        if (l->mst != BT_LE_M_REQ) {
            l->mst = BT_LE_M_RX;
            l->mlen = 0;
            l->frag = 0;
        }
    }
    if (l->mst == BT_LE_M_RX && (fh & BT_FRAG_INDEX) == (l->frag & BT_FRAG_INDEX)) {
        l->wr_ok = true;
        l->wfh = fh;
        l->frag_at = now;
        l->frag++;
        wr_data(l, v + 1, (uint16_t)(k - 1u));
        return;
    }
    if (l->mst == BT_LE_M_RX) l->mst = BT_LE_M_IDLE;   // out of order: the message is lost
    l->n[BT_LE_N_FRAG_DROP]++;
}

static void wr_end(BtHost *h) {
    BtLe *l = &h->le;
    if (l->wr_ok && (l->wfh & BT_FRAG_LAST)) {
        l->mst = BT_LE_M_REQ;
        l->n[BT_LE_N_MSG_IN]++;
        if (h->ops.le_msg) h->ops.le_msg(h->ops.ctx, l->msg, l->mlen);
    }
    l->wr_ok = false;
    if (l->wr_req) {
        uint8_t *r = rsp_alloc(h);
        if (r) {
            r[0] = 0x13;   // Write Response
            rsp_commit(h, CID_ATT, 1);
        }
    }
}

// ---- fixed channels ----

static void att(BtHost *h, const uint8_t *q, uint16_t n) {
    BtLe *l = &h->le;
    char name[32];
    uint8_t nl = 0, scratch[8];
    if (bt_gatt_att_reads_name(q, n)) {   // only a read can return it: a command write skips the copy
        memset(name, 0, sizeof name);
        if (h->ops.name) h->ops.name(name);
        nl = radio_name_prep(name);
    }
    uint8_t *r = rsp_alloc(h);
    BtGattWrite wr;
    l->n[BT_LE_N_ATT_IN]++;
    // Without a free slot the request still takes effect; its response is lost (counted).
    uint16_t rn = bt_gatt_att(&l->att, q, n, name, nl, r ? r : scratch, r ? rsp_cap(l) : sizeof scratch, &wr);
    if (rn && r) {
        if (r[0] == 0x01) l->n[BT_LE_N_ATT_ERR]++;
        rsp_commit(h, CID_ATT, rn);
    }
    if (!wr.hit) return;
    wr_begin(l, q + wr.off, (uint16_t)(n - wr.off), wr.req, h->now_us);
    l->l2_stream = l->l2_left != 0;
    if (!l->l2_stream) wr_end(h);
}

// LE signalling: credit-based channels refused (LE_PSM not supported), anything else rejected.
static void sig(BtHost *h, const uint8_t *q, uint16_t n) {
    if (n < 4) return;
    uint8_t code = q[0];
    if (code == 0x01 || code == 0x07 || code == 0x13 || code == 0x15 || code == 0x16 || code == 0x18 || code == 0x1A)
        return;   // responses and credit indications: nothing of ours to answer
    uint8_t *r = rsp_alloc(h);
    if (!r) return;
    r[1] = q[1];
    if (code == 0x14) {
        r[0] = 0x15;
        wr16(r + 2, 10);
        memset(r + 4, 0, 8);
        wr16(r + 12, 0x0002u);
        rsp_commit(h, CID_SIG, 14);
    } else {
        r[0] = 0x01;
        wr16(r + 2, 2);
        wr16(r + 4, 0x0000u);   // command not understood
        rsp_commit(h, CID_SIG, 6);
    }
}

// SMP: Pairing Failed, Pairing Not Supported, to anything but a Pairing Failed.
static void smp(BtHost *h, const uint8_t *q, uint16_t n) {
    if (!n || q[0] == 0x05) return;
    h->le.n[BT_LE_N_SMP]++;
    uint8_t *r = rsp_alloc(h);
    if (!r) return;
    r[0] = 0x05;
    r[1] = 0x05;
    rsp_commit(h, CID_SMP, 2);
}

void bt_le_acl(BtHost *h, const uint8_t *p, uint16_t n) {
    BtLe *l = &h->le;
    uint16_t len = rd16(p + 2);
    const uint8_t *d = p + BT_ACL_HDR;
    if (len + BT_ACL_HDR > n) return;
    if (((rd16(p) >> 12) & 3u) == 1u) {   // continuation
        if (!l->l2_left) return;
        uint16_t k = len < l->l2_left ? len : l->l2_left;
        l->l2_left = (uint16_t)(l->l2_left - k);
        if (!l->l2_stream) return;
        wr_data(l, d, k);
        if (!l->l2_left) {
            l->l2_stream = false;
            wr_end(h);
        }
        return;
    }
    if (l->l2_left) {   // a new PDU cut the last one short
        if (l->l2_stream && l->mst == BT_LE_M_RX) l->mst = BT_LE_M_IDLE;
        l->n[BT_LE_N_FRAG_DROP]++;
        l->l2_left = 0;
        l->l2_stream = false;
    }
    if (len < BT_L2_HDR) return;
    uint16_t plen = rd16(d), cid = rd16(d + 2), have = (uint16_t)(len - BT_L2_HDR);
    if (have > plen) have = plen;
    l->l2_left = (uint16_t)(plen - have);
    if (cid == CID_ATT) att(h, d + BT_L2_HDR, have);
    else if (cid == CID_SIG) sig(h, d + BT_L2_HDR, have);
    else if (cid == CID_SMP) smp(h, d + BT_L2_HDR, have);
}

uint16_t bt_le_acl_tx(BtHost *h, uint8_t *out, uint16_t cap) {
    BtLe *l = &h->le;
    if (l->mst == BT_LE_M_TX && !(l->att.cccd & BT_GATT_CCCD_NOTIFY)) {   // the client stopped listening
        l->mst = BT_LE_M_IDLE;
        l->n[BT_LE_N_NOTIFY_OFF]++;
    }
    if (!h->le_conn || !h->le_credits) return 0;
    uint16_t n;
    if (l->rsp_len) {
        if (cap < l->rsp_len) return 0;
        n = l->rsp_len;
        memcpy(out, l->rsp, n);
        l->rsp_len = 0;
    } else if (l->mst == BT_LE_M_TX) {
        uint16_t room = (uint16_t)(l->att.mtu - 3u < l->tx_max - 7u ? l->att.mtu - 3u : l->tx_max - 7u);
        uint16_t k = (uint16_t)(l->mlen - l->moff);
        if (k > room - 1u) k = (uint16_t)(room - 1u);
        n = (uint16_t)(BT_ACL_HDR + BT_L2_HDR + 4u + k);
        if (cap < n) return 0;
        wr16(out, l->handle);
        wr16(out + 2, (uint16_t)(n - BT_ACL_HDR));
        wr16(out + 4, (uint16_t)(4u + k));
        wr16(out + 6, CID_ATT);
        out[8] = 0x1B;   // Handle Value Notification
        wr16(out + 9, BT_GATT_H_RPL);
        out[11] = (uint8_t)((l->moff ? 0u : BT_FRAG_FIRST) | (l->moff + k == l->mlen ? BT_FRAG_LAST : 0u) |
                            (l->frag & BT_FRAG_INDEX));
        memcpy(out + 12, l->msg + l->moff, k);
        l->moff = (uint16_t)(l->moff + k);
        l->frag++;
        if (l->moff == l->mlen) {
            l->mst = BT_LE_M_IDLE;
            if (l->track == BT_LE_T_BUSY) l->track = BT_LE_T_SENT;
            l->n[BT_LE_N_MSG_OUT]++;
        }
    } else {
        return 0;
    }
    h->le_credits--;
    return n;
}

// ---- message layer ----

// now_us here is the arrival of the last packet bt_host_rx() took: the request's, or just after it.
const uint8_t *bt_le_req(BtHost *h, uint16_t *n) {
    BtLe *l = &h->le;
    if (!h->le_conn || l->mst != BT_LE_M_REQ) return NULL;
    if (!(l->att.cccd & BT_GATT_CCCD_NOTIFY)) {   // its reply could not go out: not activity either
        l->mst = BT_LE_M_IDLE;
        l->n[BT_LE_N_NOTIFY_OFF]++;
        return NULL;
    }
    l->req_at = h->now_us;
    *n = l->mlen;
    return l->msg;
}

void bt_le_req_done(BtHost *h) {
    if (h->le.mst == BT_LE_M_REQ) h->le.mst = BT_LE_M_IDLE;
}

uint8_t *bt_le_msg_buf(BtHost *h, uint16_t *cap) {
    uint8_t m = h->le.mst;
    if (!h->le_conn || m == BT_LE_M_RX || m == BT_LE_M_TX) return NULL;
    *cap = BT_LE_MSG_MAX;
    return h->le.msg;
}

bool bt_le_msg_send(BtHost *h, uint16_t n) {
    BtLe *l = &h->le;
    if (!h->le_conn || l->mst == BT_LE_M_RX || l->mst == BT_LE_M_TX || !n || n > BT_LE_MSG_MAX ||
        !(l->att.cccd & BT_GATT_CCCD_NOTIFY))
        return false;
    l->mst = BT_LE_M_TX;
    if (l->track == BT_LE_T_BUSY) l->track = BT_LE_T_NONE;   // a SENT result stays until ctrl_wire reads it
    l->mlen = n;
    l->moff = 0;
    l->frag = 0;
    bt_le_sync(h);
    return true;
}

// Busy only while the tracked message is still going out. Any other way out of TX (a request's first
// fragment, notifications off, the link) lost it, and the next send starts untracked.
uint8_t bt_le_msg_track(BtHost *h, bool mark) {
    BtLe *l = &h->le;
    if (mark) l->track = l->mst == BT_LE_M_TX ? BT_LE_T_BUSY : BT_LE_T_NONE;
    if (l->track == BT_LE_T_BUSY && l->mst != BT_LE_M_TX) l->track = BT_LE_T_NONE;
    return l->track;
}
