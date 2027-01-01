/*
 * via_duo.h: runs a host test through the splitter (radio/bt_duo.h), so what was proven for one host is
 * proven again behind it. Include it last: the macros below would break a later declaration.
 *
 *   -DTEST_VIA_DUO   every bt_host_rx(), bt_host_tx(), bt_host_tx_due() and bt_host_tick() of the test goes
 *                    through a splitter whose phone host is the test's host, with no headphone host.
 *   -DTEST_DUO_HP    as well: the test's host is the headphone host, started by the splitter beside an idle
 *                    phone host (a sink that is not to be found, as with the Bluetooth input off), so
 *                    bt_host_init() of the test becomes bt_duo_start(). Stored headphones are what the
 *                    test's own bond store knows.
 */
#ifndef RADIO_TEST_VIA_DUO_H
#define RADIO_TEST_VIA_DUO_H

#ifdef TEST_VIA_DUO
#include "bt_duo.h"

static BtDuo g_via;

#ifdef TEST_DUO_HP
static BtHost g_via_phone;

static inline bool via_is_hp(void *ctx, const uint8_t addr[6]) {
    BtHost *h = ctx;
    uint8_t key[16];
    return h->ops.bond_find && h->ops.bond_find(h->ops.ctx, addr, key);
}

static inline void via_init(BtHost *h, const BtHostOps *o, uint8_t scan, uint16_t acl_len, uint16_t acl_num) {
    BtHostOps hp = *o, ph;   // o may be h's own
    memset(&ph, 0, sizeof ph);
    ph.id_src = true;      // input off: the controller is set up as a source alone
    ph.name = hp.name;     // one device, one name
    ph.ctx = hp.ctx;
#ifdef DSPI_BT_AAC
    ph.aac_off = true;
#endif
#ifdef DSPI_BT_APTX
    ph.aptx_off = true;
#endif
    g_via_phone.ops = ph;
    h->ops = hp;
    g_via.phone = &g_via_phone;
    g_via.hp = h;
    g_via.hp_scan = scan;
    g_via.ops.is_hp = via_is_hp;
    g_via.ops.ctx = h;
    bt_duo_start(&g_via, 0, acl_len, acl_num, 0, 0);
}

static inline BtDuo *via_duo(const BtHost *h) {
    (void)h;
    return &g_via;
}

#define bt_host_init(h, o, scan, len, num) via_init(h, o, scan, len, num)
#else
static inline BtDuo *via_duo(const BtHost *h) {
    g_via.phone = (BtHost *)(uintptr_t)h;   // the tests' hosts are never const objects
    g_via.hp = NULL;
    return &g_via;
}
#endif

#define bt_host_rx(h, t, p, n, now) bt_duo_rx(via_duo(h), t, p, n, now)
#define bt_host_tx(h, o, cap, t)    bt_duo_tx(via_duo(h), o, cap, t)
#define bt_host_tx_due(h)           bt_duo_tx_due(via_duo(h))
#define bt_host_tick(h, now)        bt_duo_tick(via_duo(h), now)
#endif

#endif // RADIO_TEST_VIA_DUO_H
