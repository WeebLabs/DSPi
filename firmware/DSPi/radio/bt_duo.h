/*
 * bt_duo.h: two Bluetooth hosts on one controller (DSPI_BT_DUO builds, which need DSPI_BT_SOURCE): the phone's,
 * a sink (bt_host.h), and the headphones', a source (bt_src.h). The splitter sits between bt_ctl.c and the hosts
 * and offers bt_ctl.c what one host offers: start, receive, transmit, "is something due", and what the ring check
 * interval reads. With no headphone host everything is the phone host's, unchanged. SDK-free.
 * Design: current_architecture.md "Bluetooth both ways: the splitter".
 */
#ifndef BT_DUO_H
#define BT_DUO_H

#ifndef DSPI_BT_SOURCE
#error "DSPI_BT_DUO needs DSPI_BT_SOURCE"
#endif

#include <stdbool.h>
#include <stdint.h>
#include "bt_host.h"

typedef struct {
    bool (*is_hp)(void *ctx, const uint8_t addr[6]);   // a stored pairing marked as headphones. NULL: none is
    void *ctx;
} BtDuoOps;

enum { BT_DUO_NONE = 0, BT_DUO_PHONE, BT_DUO_HP, BT_DUO_SELF };   // whose command is out

// The hosts first: bt_duo_tx_due() and the inline inputs below read them from RAM.
typedef struct BtDuo {
    BtHost  *phone;        // the sink host: controller set-up and BLE. Never NULL
    BtHost  *hp;           // the source host. NULL: one direction, everything is the phone host's
    uint8_t  owner;        // BT_DUO_*
    uint8_t  credits;      // command packets the controller last said it takes
    uint8_t  scan_set;     // Write_Scan_Enable as the splitter last wrote it, 0xFF never
    uint8_t  hp_scan;      // the scan the headphone host starts with (the glue's; BtLink.scan is the phone host's)
    bool     hp_up;        // the headphone host was made ready after the phone host's script
    uint8_t  acc_on;       // bit 0: acc[0] is a call the phone host accepted whose link has not come; bit 1: acc[1], the headphone host
    uint8_t  acc[2][6];
    uint16_t stray;        // ACL packets for a handle neither host is connected on
    uint16_t cmd_fails;    // the splitter's own commands the controller refused
    uint8_t  out_id[2];    // the call or search each host has out, as last seen by the tick; 0 none
    uint32_t out_at[2];    // since when
    uint16_t lost;         // calls and searches given up because their end was never reported
    BtDuoOps ops;
} BtDuo;

// Starts both hosts over, at each controller READY: each with its own ops, the phone host with scan. acl and le
// as Read_Buffer_Size and LE_Read_Buffer_Size reported them.
void bt_duo_start(BtDuo *d, uint8_t scan, uint16_t acl_len, uint16_t acl_num, uint16_t le_len, uint8_t le_num);
// One HCI packet from the controller, to the host or hosts it concerns.
void bt_duo_rx(BtDuo *d, uint8_t type, const uint8_t *p, uint16_t n, uint32_t now_us);
// The next packet for the controller, as bt_host_tx(): 0 when none.
uint16_t bt_duo_tx(BtDuo *d, uint8_t *out, uint16_t cap, uint8_t *type);
bool bt_duo_tx_due(const BtDuo *d);
// bt_host_tick() of each host. A call or a search whose end the controller never reports
// would hold both hosts for good: it is given up after BT_DUO_CALL_US or BT_DUO_SEARCH_US.
#define BT_DUO_CALL_US   12000000u   // a call ends after 3.2 s, a withdrawn one sooner
#define BT_DUO_SEARCH_US 42000000u   // the longest search is 30 * 1.28 s
void bt_duo_tick(BtDuo *d, uint32_t now_us);
// What a host asks of the splitter (bt_host.h BT_CALL_OK, BT_OTHER_PLAYS); d has two hosts.
bool bt_duo_may_call(const BtDuo *d, const BtHost *h, bool user);   // h may start a call or a search now
bool bt_duo_other_plays(const BtDuo *d, const BtHost *h);           // the stream of the host that is not h plays

// Write_Scan_Enable as the splitter writes it for two hosts: nothing while a Wi-Fi stream holds either; else
// what the phone host wants until it has its link, and "may be called" for the headphone host until it has
// its own. Inlined for bt_duo_tx_due() in RAM.
static inline __attribute__((always_inline)) uint8_t bt_duo_scan_out(const BtDuo *d) {
    const BtHost *ph = d->phone, *hp = d->hp;
    uint8_t want = (uint8_t)((ph->connected ? 0u : ph->scan & (BT_SCAN_INQUIRY | BT_SCAN_PAGE)) | (hp->connected ? 0u : hp->scan & BT_SCAN_PAGE));
#ifdef WL_SHARE_WIFI_STREAMS
    return wl_share_bt_scan_out(want, ((ph->scan | hp->scan) & BT_SCAN_HELD) != 0);
#else
    return want;
#endif
}

// What bt_ctl.c rx_gap() reads. One host: the terms it read from that host.
static inline __attribute__((always_inline)) bool bt_duo_owes(const BtDuo *d) {   // a reply or a credit is owed
    const BtHost *h = d->phone, *s = d->hp;
    if (!s) return h->waiting || !h->cmd_credits || (h->aclq_len && !h->acl_credits);
    return d->owner != BT_DUO_NONE || !d->credits || (h->aclq_len && !h->acl_credits) || (s->aclq_len && !s->acl_credits);
}
static inline __attribute__((always_inline)) bool bt_duo_streaming(const BtDuo *d) {
    return d->phone->av.state == BT_AV_STREAMING || (d->hp && d->hp->av.state == BT_AV_STREAMING);
}
static inline __attribute__((always_inline)) bool bt_duo_linked(const BtDuo *d) {
    return d->phone->connected || d->phone->le_conn || (d->hp && d->hp->connected);
}

#endif // BT_DUO_H
