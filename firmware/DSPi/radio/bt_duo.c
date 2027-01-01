/*
 * bt_duo.c: the splitter between bt_ctl.c and two Bluetooth hosts (see bt_duo.h).
 *
 * The controller is one: it takes one command at a time and a fixed number of ACL packets, and it tells both
 * hosts' links apart only by handle and address. The phone host sets it up (its script) and owns BLE; the
 * headphone host starts when that is done. A host never learns the other exists: while the other's command
 * is out it simply has no command credit.
 */
#include "bt_duo.h"
#include "bt_hci.h"
#include "bt_le.h"
#include "radio_ram.h"

#include <stddef.h>
#include <string.h>

// Events that name a device by address, and those of the search only the headphone host runs.
#define EVT_INQ_COMPLETE    0x01u
#define EVT_INQ_RESULT      0x02u
#define EVT_CONN_COMPLETE   0x03u
#define EVT_CONN_REQUEST    0x04u
#define EVT_ROLE_CHANGE     0x12u
#define EVT_PIN_REQUEST     0x16u
#define EVT_LINK_KEY_REQ    0x17u
#define EVT_LINK_KEY_NOTIFY 0x18u
#define EVT_INQ_RSSI        0x22u
#define EVT_INQ_EIR         0x2Fu
#define EVT_IO_CAP_REQUEST  0x31u
#define EVT_IO_CAP_RESPONSE 0x32u
#define EVT_USER_CONFIRM    0x33u
#define EVT_SSP_COMPLETE    0x36u
#define EVT_LE_META         0x3Eu

#define OP_WRITE_SCAN_ENABLE 0x0C1Au   // the one command the splitter sends itself
#define OP_ACCEPT_CONN       0x0409u   // a host's, read on its way out: the link that comes of it is that host's

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

// Upstream lets a host have three ACL packets out (BT_ACL_CREDITS_MAX). Both together must fit what the
// controller reported: the audio out gets three where there are five, else what is left beside the phone's one.
static void slots(BtHost *h, uint8_t n) { h->acl_credits = h->acl_credits_max = n; }

void bt_duo_start(BtDuo *d, uint8_t scan, uint16_t acl_len, uint16_t acl_num, uint16_t le_len, uint8_t le_num) {
    bt_host_init(d->phone, &d->phone->ops, scan, acl_len, acl_num);
    bt_le_init(d->phone, le_len, le_num);
    if (!d->hp) return;   // as bt_ctl.c restarts a single host
    bt_host_init(d->hp, &d->hp->ops, d->hp_scan, acl_len, acl_num);
    d->hp->state = BT_HOST_IDLE;   // until the phone host's script has set the controller up
    d->phone->duo = d->hp->duo = d;   // each asks before it calls or searches: bt_duo_may_call()
    bool five = acl_num >= 5u;
    slots(d->phone, five ? 2u : 1u);
    slots(d->hp, five || acl_num == 4u ? BT_ACL_CREDITS_MAX : acl_num > 2u ? (uint8_t)(acl_num - 1u) : 1u);
    d->owner = BT_DUO_NONE;
    d->credits = 1;
    d->scan_set = 0xFF;
    d->hp_up = false;
    d->acc_on = 0;
    d->out_id[0] = d->out_id[1] = 0;
}

// A command is out: its sender waits for the answer and the other host has no credit. None out: both
// have what the controller last reported.
static void lock_sync(BtDuo *d) {
    BtHost *o = d->owner == BT_DUO_PHONE ? d->phone : d->owner == BT_DUO_HP ? d->hp : NULL;
    if (o && !o->waiting) {
        d->owner = BT_DUO_NONE;
        o = NULL;
    }
    if (d->owner == BT_DUO_NONE) {
        d->phone->cmd_credits = d->hp->cmd_credits = d->credits;
    } else {
        if (o != d->phone) d->phone->cmd_credits = 0;
        if (o != d->hp) d->hp->cmd_credits = 0;
    }
}

// This host's call is in the air (its command queued or out) or being withdrawn. A call that waits its turn is not.
static bool call_out(const BtHost *h) {
    uint8_t ph = BT_INI_PH(h->ini);
    return (ph == BT_INI_PAGE && (h->ini & BT_INI_SENT)) || ph == BT_INI_CANCEL;
}
static bool call_waits(const BtHost *h) { return BT_INI_PH(h->ini) == BT_INI_PAGE && !(h->ini & BT_INI_SENT); }

// A call of this host to a is in the air, or being withdrawn.
static bool calling(const BtHost *h, const uint8_t a[6]) { return !h->connected && call_out(h) && !memcmp(h->peer, a, 6); }

// One call or search at a time: either takes the radio for seconds, and the controller refuses a second. First
// the user's action (a connect or a search, both the headphone host's), then the phone host's reconnect round,
// then the headphone host's regular call. Whoever is refused asks again at its tick.
bool bt_duo_may_call(const BtDuo *d, const BtHost *h, bool user) {
    const BtHost *ph = d->phone, *hp = d->hp, *o = h == hp ? ph : hp;
    if (hp->src.hold && !user) return false;   // Wi-Fi is joining a network
    if (call_out(o) || (BT_IS_SRC(o) && o->src.scanning) || (BT_IS_SRC(h) && h->src.scanning)) return false;   // a host's own search counts too
    // The user's own call goes before the phone host's round. Only that call: a round of the headphone host
    // begun while `user` still stands gives way like any other, or each host would wait for the other for good.
    if (h == ph) return !(hp->src.page_want || hp->src.scan_want || (hp->src.user && call_waits(hp) && (hp->ini & BT_INI_ARG) == BT_INI_ARG));
    return user || !call_waits(ph);
}

bool bt_duo_other_plays(const BtDuo *d, const BtHost *h) {
    const BtHost *o = h == d->hp ? d->phone : d->hp;
    return o->connected && o->av.state == BT_AV_STREAMING;
}

// The host that is calling a, or NULL.
static BtHost *caller(const BtDuo *d, const uint8_t a[6]) { return calling(d->hp, a) ? d->hp : calling(d->phone, a) ? d->phone : NULL; }

// Whose device a is. A link that exists decides before anything that is only wanted: the user may pick as
// headphones the very device that is connected as the phone, and its events stay the phone host's. Then a
// call a host has accepted: its link comes tens to hundreds of ms later, and what made the host take the
// call (the user's wish, a stored pairing) may be gone by then.
static BtHost *by_addr(const BtDuo *d, const uint8_t a[6]) {
    BtHost *ph = d->phone, *hp = d->hp;
    if (hp->connected && !memcmp(hp->peer, a, 6)) return hp;
    if (ph->connected && !memcmp(ph->peer, a, 6)) return ph;
    if ((d->acc_on & 2u) && !memcmp(d->acc[1], a, 6)) return hp;
    if ((d->acc_on & 1u) && !memcmp(d->acc[0], a, 6)) return ph;
    if (calling(hp, a)) return hp;
    if (calling(ph, a)) return ph;
    if ((hp->src.user || hp->src.page_want) && !memcmp(hp->src.target, a, 6)) return hp;   // the user is connecting it
    if (d->ops.is_hp && d->ops.is_hp(d->ops.ctx, a)) return hp;                            // stored as headphones
    return ph;
}

// Where an event's device address starts, or -1 when it names none.
static int addr_at(uint8_t code) {
    switch (code) {
    case EVT_CONN_REQUEST: case EVT_PIN_REQUEST: case EVT_LINK_KEY_REQ: case EVT_LINK_KEY_NOTIFY:
    case EVT_IO_CAP_REQUEST: case EVT_IO_CAP_RESPONSE: case EVT_USER_CONFIRM:
        return 0;
    case EVT_ROLE_CHANGE: case EVT_SSP_COMPLETE: return 1;
    case EVT_CONN_COMPLETE: return 3;
    default: return -1;
    }
}

void bt_duo_rx(BtDuo *d, uint8_t type, const uint8_t *p, uint16_t n, uint32_t now_us) {
    BtHost *ph = d->phone, *hp = d->hp;
    if (!hp) {
        bt_host_rx(ph, type, p, n, now_us);
        return;
    }
    if (type == BT_PKT_ACL) {
        // The LE handle first: a BR/EDR handle no longer connected may hold the same value.
        BtHost *to = NULL;
        if (n >= BT_ACL_HDR) {
            uint16_t hd = rd16(p) & 0x0FFFu;
            to = ph->le_conn && hd == ph->le.handle ? ph : hp->connected && hd == hp->handle ? hp : ph->connected && hd == ph->handle ? ph : NULL;
            if (!to && d->stray < 0xFFFFu) d->stray++;
        }
        bt_host_rx(to ? to : ph, type, p, n, now_us);   // a packet nobody is connected for is dropped by the phone host
        return;
    }
    bool whole = type == BT_PKT_EVT && n >= 2u && p[1] + 2u <= n;
    uint8_t code = whole ? p[0] : 0, len = whole ? p[1] : 0;
    const uint8_t *q = p + 2;
    int at = addr_at(code);
    if (!whole) {   // cut off, or no HCI packet at all: the phone host drops it and does its housekeeping
        bt_host_rx(ph, type, p, n, now_us);
    } else if ((code == HCI_EVT_CMD_COMPLETE && len >= 3u) || (code == HCI_EVT_CMD_STATUS && len >= 4u)) {
        bool cc = code == HCI_EVT_CMD_COMPLETE;
        d->credits = cc ? q[0] : q[1];
        if (d->owner == BT_DUO_SELF && rd16(q + (cc ? 1 : 2)) == OP_WRITE_SCAN_ENABLE) {   // the splitter's own write
            uint8_t status = cc ? (len >= 4u ? q[3] : 0u) : q[0];
            if (status && d->cmd_fails < 0xFFFFu) d->cmd_fails++;   // scan_set stays: not tried again until the value changes
            d->owner = BT_DUO_NONE;
        } else {
            bt_host_rx(d->owner == BT_DUO_HP ? hp : ph, type, p, n, now_us);
        }
    } else if (at >= 0) {   // exactly one host: one that is connected would end a second link it was shown
        BtHost *to = ph;
        if (len >= at + 6) {
            const uint8_t *a = q + at;
            bool cc = code == EVT_CONN_COMPLETE;
            // A Connection Complete that reports no link is the end of a call, if a host is calling that device:
            // it cannot be about a link that exists, whoever has one.
            to = cc && q[0] ? caller(d, a) : NULL;
            if (!to) {
                to = by_addr(d, a);
                if (cc)   // any other is the end of an accepted call, whatever came of it
                    for (unsigned w = 0; w < 2u; w++)
                        if (!memcmp(d->acc[w], a, 6)) d->acc_on &= (uint8_t)~(1u << w);
            }
        }
        bt_host_rx(to, type, p, n, now_us);
    } else if (code == EVT_INQ_COMPLETE || code == EVT_INQ_RESULT || code == EVT_INQ_RSSI || code == EVT_INQ_EIR) {
        bt_host_rx(hp, type, p, n, now_us);
    } else if (code == EVT_LE_META) {
        bt_host_rx(ph, type, p, n, now_us);
    } else {   // by handle (each host knows its own), and whatever else comes
        bt_host_rx(ph, type, p, n, now_us);
        bt_host_rx(hp, type, p, n, now_us);
    }
    if (!d->hp_up && ph->state == BT_HOST_READY) {
        d->hp_up = true;
        bt_host_ready(hp);
    }
    lock_sync(d);
}

static bool wants_cmd(const BtHost *h) {
    return h->cmdq_len || h->state == BT_HOST_CONFIG || (h->le_owed & BT_LE_OWED_CMD);
}

// One host's next packet. Its scan setting is the splitter's to write, so it is told it is written.
static uint16_t host_tx(BtDuo *d, BtHost *h, uint8_t *out, uint16_t cap, uint8_t *type) {
    h->scan_set = bt_host_scan_out(h);
    uint16_t n = bt_host_tx(h, out, cap, type);
    if (n && *type == BT_PKT_CMD) {
        unsigned w = h == d->hp;
        d->owner = w ? BT_DUO_HP : BT_DUO_PHONE;
        if (n >= 9u && rd16(out) == OP_ACCEPT_CONN) {   // by_addr(): until its Connection Complete
            memcpy(d->acc[w], out + 3, 6);
            d->acc_on |= (uint8_t)(1u << w);
        }
        lock_sync(d);
    }
    return n;
}

// Commands first (the phone host's, then the headphone host's, then the scan setting), then the phone host's
// packets, then the headphones' audio.
uint16_t bt_duo_tx(BtDuo *d, uint8_t *out, uint16_t cap, uint8_t *type) {
    BtHost *ph = d->phone, *hp = d->hp;
    if (!hp) return bt_host_tx(ph, out, cap, type);
    uint16_t n;
    if (d->owner == BT_DUO_NONE && d->credits) {
        BtHost *c = wants_cmd(ph) ? ph : wants_cmd(hp) ? hp : NULL;
        if (c && (n = host_tx(d, c, out, cap, type)) != 0) return n;
        if (ph->state == BT_HOST_READY && bt_duo_scan_out(d) != d->scan_set && cap >= 4u) {
            out[0] = (uint8_t)OP_WRITE_SCAN_ENABLE;
            out[1] = (uint8_t)(OP_WRITE_SCAN_ENABLE >> 8);
            out[2] = 1;
            out[3] = d->scan_set = bt_duo_scan_out(d);
            d->owner = BT_DUO_SELF;
            lock_sync(d);
            *type = BT_PKT_CMD;
            return 4;
        }
    }
    if ((n = host_tx(d, ph, out, cap, type)) != 0) return n;
    return host_tx(d, hp, out, cap, type);
}

bool RADIO_HOT_RAM(bt_duo_tx_due)(const BtDuo *d) {
    const BtHost *ph = d->phone, *hp = d->hp;
    if (!hp) return bt_host_tx_due(ph);
    if ((ph->aclq_len && ph->acl_credits) || ((ph->le_owed & BT_LE_OWED_ACL) && ph->le_credits) || (hp->aclq_len && hp->acl_credits)) return true;
    if (d->owner != BT_DUO_NONE || !d->credits) return false;
    return ph->cmdq_len || ph->state == BT_HOST_CONFIG || (ph->le_owed & BT_LE_OWED_CMD) || hp->cmdq_len ||
           (ph->state == BT_HOST_READY && bt_duo_scan_out(d) != d->scan_set);
}

void bt_duo_tick(BtDuo *d, uint32_t now_us) {
    bt_host_tick(d->phone, now_us);
    if (!d->hp) return;
    bt_host_tick(d->hp, now_us);
    for (unsigned w = 0; w < 2u; w++) {
        BtHost *h = w ? d->hp : d->phone;
        bool search = BT_IS_SRC(h) && h->src.scanning;
        uint8_t id = search ? 0xFFu : call_out(h) ? h->ini : 0u;   // the calls of a round differ in their index
        if (!id || id != d->out_id[w]) {
            d->out_id[w] = id;
            d->out_at[w] = now_us;
        } else if (now_us - d->out_at[w] >= (search ? BT_DUO_SEARCH_US : BT_DUO_CALL_US)) {
            if (d->lost < 0xFFFFu) d->lost++;
            d->out_id[w] = 0;
            bt_host_call_lost(h);
        }
    }
}
