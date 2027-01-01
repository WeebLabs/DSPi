/*
 * wifi_ap_test.c: the DSPi's own network on the fake radio: the ioctls that start and stop it, when it
 * starts and ends, and what the devices in it get (addresses, name refusals, ping). net_dhcps.h, wifi_ap.h.
 */
#define RADIO_BOOT_TEST_NO_MAIN
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-const-variable"
#include "radio_boot_test.c"

#include "net_test_util.h"
#include "radio_store.h"

enum { E_SET_SSID = 0, E_ASSOC_IND = 8, E_REASSOC_IND = 10, E_LINK = 16, E_PSK_SUP = 46 };
enum { D_DISCOVER = 1, D_OFFER, D_REQUEST, D_DECLINE, D_ACK, D_NAK, D_RELEASE, D_INFORM };
#define AP_IP t_ip(192, 168, 4, 1)

static WifiCreds C;
static const WifiApCfg CFG = { 9, 14, (const uint8_t *)"DSPi-1a2b", (const uint8_t *)"abcd-efgh-jkmn" };
static uint8_t g_f[700];         // the last data frame the DSPi sent
static uint16_t g_n;
static unsigned g_sent;
static unsigned g_udp;           // datagrams that reached the receiver behind
static unsigned g_big_if;        // frames sent on the wrong interface

static void tx_hook(FakeRadio *f, const uint8_t *eth, uint16_t n) {
    g_sent++;
    g_n = n < sizeof g_f ? n : (uint16_t)sizeof g_f;
    memcpy(g_f, eth, g_n);
    g_big_if += f->eth_if != (RB.ap.state == WIFI_AP_UP);
}
static bool udp_behind(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    (void)ctx, (void)n, (void)s;
    g_udp++;
    return u->dport == 43715;
}

static void up_pass(void) {
    radio_boot_poll(&RB);
    fake_advance(&F, PASS_US);
}
static void run_us(double us) {
    for (double t0 = F.now; F.now - t0 < us;) up_pass();
}
// The seconds clock jumps; the radio's own time does not.
static void skip_s(uint32_t s) {
    RB.net.sec += s;
    run_us(3000);
    RB.net.sec_us = (uint32_t)F.now;
}
static bool until(uint8_t state, double limit_us) {
    for (double t0 = F.now; RB.ap.state != state && F.now - t0 < limit_us;) up_pass();
    return RB.ap.state == state;
}
static void event(uint8_t itf, uint32_t type, uint32_t status, uint16_t flags) {
    F.ev_if = itf;
    fake_queue_event_ex(&F, type, status, 0, flags);
    F.ev_if = 0;
}
static bool home_up(void) {      // the home network lets us in and gives an address
    for (double t0 = F.now; RB.wifi.state != WIFI_ST_JOINED && F.now - t0 < 4e6;) {
        if (RB.wifi.state == WIFI_ST_JOINING && RB.wifi.step == 12) {
            F.nlog = 0;
            event(0, E_SET_SSID, 0, 0);
            event(0, E_LINK, 0, 1);
            event(0, E_PSK_SUP, 6, 0);
        }
        if (F.nlog > 60) F.nlog = 0;
        up_pass();
    }
    if (RB.wifi.state != WIFI_ST_JOINED) return false;
    run_us(2000);
    RB.net.dhcp.state = DHCP_BOUND;
    RB.net.dhcp.step = DHCP_ANNOUNCES;
    RB.net.dhcp.t1 = RB.net.dhcp.expire = 0xFFFFFFFFu;
    RB.net.ip = t_ip(192, 168, 1, 50);
    run_us(2000);
    return true;
}

static void ap_setup(bool stored, bool automatic) {
    bt_setup(&g_blobs);
    boot(false);
    CHECK(RB.state == RADIO_STATE_UP && bt_run(3e6), "setup: radio UP and Bluetooth READY");
    F.channel = 6;
    F.rssi = -50;
    F.on_eth_tx = tx_hook;
    F.assoc = 0;
    RB.net.on_udp = udp_behind;
    g_n = 0;
    g_udp = g_sent = g_big_if = 0;
    memset(&C, 0, sizeof C);
    C.ssid_len = 4;
    memcpy(C.ssid, "home", 4);
    C.key_len = 9;
    memcpy(C.key, "secret123", 9);
    C.key_kind = WIFI_KEY_PASSPHRASE;
    C.security = WIFI_SEC_WPA2;
    F.nlog = 0;
    wifi_join_set(&RB.wifi, stored ? &C : NULL, true, (uint32_t)F.now);
    wifi_ap_config(&RB.ap, &CFG, automatic, false);
    RB.ap.since_s = RB.net.sec;
}
static bool bring_up(void) {     // from LEAVING to UP
    if (!until(WIFI_AP_STARTING, 3e6)) return false;
    F.nlog = 0;
    for (double t0 = F.now; RB.ap.step != 11 && F.now - t0 < 3e6;) up_pass();
    event(1, E_LINK, 0, 1);
    return until(WIFI_AP_UP, 1e6);
}

static uint32_t u32le(const uint8_t *p) { return (uint32_t)p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

static void test_recipe(void) {
    static const struct { uint32_t cmd; const char *name; uint8_t itf; int at; uint32_t v; } x[] = {
        { 263, "ampdu_ba_wsize", 0, 0, 2 }, { 263, "bsscfg:ssid", 0, 4, 9 }, { 30, "", 0, 0, 1 },
        { 263, "bsscfg:wsec", 0, 4, 4 },    { 263, "mfp", 1, 0, 0 },         { 263, "bsscfg:wpa_auth", 0, 4, 0x80 },
        { 268, "", 1, 0, 14u | 1u << 16 },  { 110, "", 1, 0, 1 },            { 263, "2g_mrate", 1, 0, 22 },
        { 78, "", 1, 0, 1 },                { 263, "bss", 0, 4, 1 },
    };
    ap_setup(true, false);
    CHECK(home_up() && RB.net.ip == t_ip(192, 168, 1, 50), "at home first");
    run_us(200000);
    CHECK(RB.wifi.last_channel == 6, "on channel 6");
    CHECK(wifi_ap_ask(&RB.ap, true, RB.net.sec), "switched on");
    skip_s(1);
    CHECK(RB.wifi.state == WIFI_ST_JOINED, "the answer still gets out");
    F.nlog = 0;
    RB.net.sec += 2;
    up_pass();
    CHECK(RB.wifi.state == WIFI_ST_OFF && RB.net.ip == 0 && !RB.net.link, "home is left, its address given back");
    CHECK(until(WIFI_AP_STARTING, 1e6) && F.log[0].cmd == 52, "disassociated before anything else");
    F.nlog = 0;
    for (double t0 = F.now; RB.ap.step != 11 && F.now - t0 < 5e6;) up_pass();
    CHECK(F.nlog == (int)(sizeof x / sizeof x[0]), "%d commands start it", F.nlog);
    for (int i = 0; i < F.nlog && i < (int)(sizeof x / sizeof x[0]); i++)
        CHECK(F.log[i].cmd == x[i].cmd && !strcmp(F.log[i].name, x[i].name) && F.log[i].iface == x[i].itf &&
                  u32le(F.log[i].data + x[i].at) == x[i].v, "command %d is %u '%s' (got %u '%s' if %u value %x)", i, x[i].cmd,
              x[i].name, F.log[i].cmd, F.log[i].name, F.log[i].iface, u32le(F.log[i].data + x[i].at));
    CHECK(!memcmp(F.log[1].data + 8, "DSPi-1a2b", 9) && u32le(F.log[1].data) == 1, "the name goes to the second network");
    CHECK(!memcmp(F.log[6].data + 4, "abcd-efgh-jkmn", 14), "and the password with it");
    CHECK(RB.net.ip == 0, "no address before it is up");
    event(1, E_LINK, 0, 1);
    CHECK(until(WIFI_AP_UP, 1e6), "up");
    run_us(1000);
    CHECK(RB.net.ip == AP_IP && RB.net.link && RB.net.dhcp.state == DHCP_OFF, "with its fixed address");
    // Off again.
    F.nlog = 0;
    wifi_ap_ask(&RB.ap, false, RB.net.sec);
    skip_s(2);
    CHECK(until(WIFI_AP_OFF, 1e6), "off");
    CHECK(!strcmp(F.log[0].name, "bss") && u32le(F.log[0].data) == 1 && u32le(F.log[0].data + 4) == 0 &&
          !strcmp(F.log[1].name, "ampdu_ba_wsize") && u32le(F.log[1].data) == 8, "stopped and the radio as before");
    CHECK(!RB.net.link || RB.wifi.state == WIFI_ST_JOINED, "its address is gone");
    CHECK(home_up() && !RB.net.host_ip && RB.svc.sdpcm.iface == 0, "and home again, with the stored network untouched");
    CHECK(C.key_len == 9 && !memcmp(C.key, "secret123", 9), "key kept");
}

static void test_when(void) {
    // By itself after 90 s without home, not before, and not when home comes back in between.
    ap_setup(true, true);
    skip_s(80);
    CHECK(RB.ap.state == WIFI_AP_OFF, "80 s away: not yet");
    CHECK(home_up(), "home came back");
    skip_s(300);
    CHECK(RB.ap.state == WIFI_AP_OFF, "at home it never starts");
    event(0, E_LINK, 0, 0);
    run_us(5000);
    CHECK(RB.wifi.state != WIFI_ST_JOINED, "home is gone");
    skip_s(1);
    RB.net.sec += 91;
    run_us(3000);
    CHECK(RB.ap.session && RB.ap.by_itself && bring_up(), "90 s later the own network is up");
    // Nobody comes: after 10 min it looks for home, 60 s, and returns.
    skip_s(599);
    CHECK(RB.ap.state == WIFI_AP_UP, "599 s alone: still on");
    RB.net.sec += 2;
    CHECK(until(WIFI_AP_HOME, 1e6) && !RB.wifi.parked && RB.ap.session, "601 s alone: looking for home");
    skip_s(59);
    CHECK(RB.ap.state == WIFI_AP_HOME, "for 60 s");
    RB.net.sec += 2;
    run_us(3000);
    CHECK(bring_up(), "home did not answer: on again");
    // Somebody is there: it stays.
    F.assoc = 1;
    run_us(3.3e6);
    CHECK(RB.ap.clients == 1, "one device counted");
    skip_s(5000);
    CHECK(RB.ap.state == WIFI_AP_UP, "with a device in it, it stays");
    F.assoc = 0;
    run_us(3.3e6);
    RB.net.sec += 601;
    CHECK(until(WIFI_AP_HOME, 1e6), "the device left: looking for home");
    CHECK(home_up() && until(WIFI_AP_OFF, 1e5) && !RB.ap.session, "home is there: done");

    // No home network stored: 10 s, and it never searches.
    ap_setup(false, true);
    skip_s(8);
    CHECK(RB.ap.state == WIFI_AP_OFF, "nothing stored, 8 s");
    skip_s(3);
    CHECK(RB.ap.session && bring_up(), "nothing stored, 10 s: on");
    skip_s(20000);
    CHECK(RB.ap.state == WIFI_AP_UP, "and it stays on");

    // Off by default, off with Wi-Fi switched off, never without a password.
    ap_setup(true, false);
    skip_s(5000);
    CHECK(RB.ap.state == WIFI_AP_OFF, "not without the setting");
    ap_setup(true, true);
    wifi_join_set(&RB.wifi, &C, false, (uint32_t)F.now);
    skip_s(5000);
    CHECK(RB.ap.state == WIFI_AP_OFF, "not with Wi-Fi switched off");
    wifi_ap_config(&RB.ap, NULL, true, true);
    CHECK(!wifi_ap_ask(&RB.ap, true, RB.net.sec), "not without a password");
    skip_s(5000);
    CHECK(RB.ap.state == WIFI_AP_OFF, "never open");
}

static void test_trouble(void) {
    // The radio refuses: three tries, then home again.
    ap_setup(true, false);
    F.fail_iovar = "bsscfg:wsec";
    F.fail_status = -23;
    wifi_ap_ask(&RB.ap, true, RB.net.sec);
    RB.net.sec += 3;
    run_us(1e6);
    CHECK(until(WIFI_AP_OFF, 3e6) && RB.ap.fault && RB.ap.last_status == -23 && !RB.wifi.parked, "refused: back home, and it says so");
    F.fail_iovar = NULL;
    F.nlog = 0;
    CHECK(home_up(), "home works");
    // No word that it is up: the same.
    wifi_ap_ask(&RB.ap, true, RB.net.sec);
    RB.net.sec += 3;
    run_us(1000);
    CHECK(until(WIFI_AP_OFF, 20e6) && RB.ap.fault, "never up: given up");
    // Off while it starts, and on again while it stops.
    ap_setup(true, false);
    wifi_ap_ask(&RB.ap, true, RB.net.sec);
    RB.net.sec += 3;
    CHECK(until(WIFI_AP_STARTING, 1e6), "starting");
    wifi_ap_ask(&RB.ap, false, RB.net.sec);
    RB.net.sec += 3;
    CHECK(until(WIFI_AP_STOPPING, 1e6), "off meanwhile: stops");
    wifi_ap_ask(&RB.ap, true, RB.net.sec);
    RB.ap.ask_s -= 5;
    CHECK(until(WIFI_AP_LEAVING, 1e6) && bring_up(), "on meanwhile: starts again");
    // New password: over with the new one.
    static const WifiApCfg c2 = { 4, 8, (const uint8_t *)"Room", (const uint8_t *)"12345678" };
    wifi_ap_config(&RB.ap, &c2, false, true);
    CHECK(until(WIFI_AP_STOPPING, 1e6) && bring_up() && !memcmp(F.log[1].data + 8, "Room", 4) &&
          !memcmp(F.log[6].data + 4, "12345678", 8), "a new password starts it over");
    wifi_ap_config(&RB.ap, &c2, true, false);
    run_us(10000);
    CHECK(RB.ap.state == WIFI_AP_UP, "another setting does not");
    // The radio takes it down by itself, or restarts.
    event(1, E_LINK, 0, 0);
    CHECK(until(WIFI_AP_STOPPING, 1e6) && bring_up(), "taken down: up again");
    radio_boot_restart(&RB, false);
    CHECK(RB.net.on_udp == udp_behind, "a radio restart puts the receiver back");
    for (double t0 = F.now; RB.state != RADIO_STATE_UP && F.now - t0 < 10e6;) up_pass();
    CHECK(bring_up(), "after a radio restart it is up again");
}

// ---- devices ----

static uint16_t dhcp_msg(uint8_t *f, uint8_t dev, uint8_t type, uint32_t ci, uint32_t want, uint32_t server) {
    uint8_t mac[6] = { 0x02, 0, 0, 0, 0, dev }, *m = f + 42;
    uint16_t o = t_dhcp_reply(m, 0x1000u + dev, mac, 0);
    m[0] = 1;
    t_put32(m + 12, ci);
    o = t_opt(m, o, 53, 1, type);
    if (want) o = t_opt(m, o, 50, 4, want);
    if (server) o = t_opt(m, o, 54, 4, server);
    m[o++] = 255;
    while (o < 300) m[o++] = 0;
    return t_udp(f, ci ? RB.mac : T_BCAST, mac, ci, ci ? AP_IP : 0xFFFFFFFFu, 68, 67, o);
}
// Sends it, returns the type of the answer (0 none) and the address in *yi.
static uint8_t ask(uint8_t dev, uint8_t type, uint32_t ci, uint32_t want, uint32_t server, uint32_t *yi) {
    static uint8_t f[700];
    uint16_t n = dhcp_msg(f, dev, type, ci, want, server);
    g_n = 0;
    fake_queue_eth(&F, f, n);
    run_us(3000);
    if (g_n < 42 + 241 || t_get16(g_f + 34) != 67) return 0;
    uint8_t l;
    const uint8_t *m = g_f + 42;
    int at = t_find_opt(m, (uint16_t)(g_n - 42), 53, &l);
    CHECK(t_udp_valid(g_f, g_n) && m[0] == 2 && t_get32(m + 4) == 0x1000u + dev && m[33] == dev, "a proper answer to device %u", dev);
    if (yi) *yi = t_get32(m + 16);
    return at < 0 ? 0 : m[at];
}
static uint32_t join_dev(uint8_t dev) {
    uint32_t a = 0, b = 0;
    if (ask(dev, D_DISCOVER, 0, 0, 0, &a) != D_OFFER || ask(dev, D_REQUEST, 0, a, AP_IP, &b) != D_ACK || a != b) return 0;
    return a;
}

static void test_devices(void) {
    ap_setup(true, false);
    wifi_ap_ask(&RB.ap, true, RB.net.sec);
    RB.net.sec += 3;
    CHECK(bring_up(), "up");
    F.assoc = 3;
    run_us(3.3e6);
    uint32_t a = 0;
    CHECK(join_dev(1) == t_ip(192, 168, 4, 2), "the first device gets .2");
    uint8_t l;
    const uint8_t *m = g_f + 42;
    int mask = t_find_opt(m, 300, 1, &l), rt = t_find_opt(m, 300, 3, &l), dns = t_find_opt(m, 300, 6, &l), t = t_find_opt(m, 300, 51, &l);
    CHECK(mask > 0 && t_get32(m + mask) == 0xFFFFFF00u && rt > 0 && t_get32(m + rt) == AP_IP && dns > 0 &&
          t_get32(m + dns) == AP_IP && t > 0 && t_get32(m + t) == DHCPS_LEASE_S, "with mask, router, name server and lease time");
    CHECK(!memcmp(g_f, T_BCAST, 6), "to everybody, it has no address yet");
    CHECK(join_dev(1) == t_ip(192, 168, 4, 2), "and the same again");
    for (uint8_t d = 2; d <= 8; d++) CHECK(join_dev(d) == t_ip(192, 168, 4, 1 + d), "device %u gets .%u", d, 1 + d);
    CHECK(ask(9, D_DISCOVER, 0, 0, 0, NULL) == 0 && RB.dhcps.full == 1, "the ninth gets nothing");
    CHECK(dhcps_leases(&RB.dhcps, RB.net.sec) == 8, "eight in use");
    CHECK(ask(3, D_REQUEST, t_ip(192, 168, 4, 4), 0, 0, &a) == D_ACK && a == t_ip(192, 168, 4, 4) && g_f[5] == 3 &&
          t_get32(g_f + 30) == t_ip(192, 168, 4, 4), "a renewal is answered to the device itself");
    ask(5, D_RELEASE, t_ip(192, 168, 4, 6), 0, AP_IP, NULL);
    CHECK(join_dev(9) == t_ip(192, 168, 4, 6), "a returned address goes to the next");
    skip_s(DHCPS_LEASE_S - 60);
    CHECK(ask(3, D_REQUEST, t_ip(192, 168, 4, 4), 0, 0, NULL) == D_ACK, "one renews");
    skip_s(120);
    CHECK(dhcps_leases(&RB.dhcps, RB.net.sec) == 1, "the others ran out");
    CHECK(join_dev(20) != 0 && join_dev(21) != 0, "new ones find room");
    CHECK(ask(30, D_REQUEST, 0, t_ip(192, 168, 1, 77), 0, NULL) == D_NAK, "an address from another network is refused");
    CHECK(ask(31, D_REQUEST, 0, t_ip(192, 168, 4, 4), 0, NULL) == D_NAK, "as is one in use");
    CHECK(ask(32, D_REQUEST, 0, t_ip(192, 168, 4, 9), 0, &a) == D_ACK && a == t_ip(192, 168, 4, 9), "one remembered from before is granted");
    CHECK(ask(33, D_REQUEST, 0, t_ip(192, 168, 4, 8), t_ip(192, 168, 4, 99), NULL) == 0, "another server's business");
    a = 1;
    CHECK(ask(3, D_INFORM, t_ip(192, 168, 4, 4), 0, 0, &a) == D_ACK && a == 0, "information only");

    // Every name is ours: the question repeated, then our address, to be kept by nobody.
    static uint8_t f[700];
    uint8_t mac[6] = { 0x02, 0, 0, 0, 0, 3 }, *q = f + 42;
    static const uint8_t dq[] = { 0x12, 0x34, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 3, 'w', 'w', 'w', 2, 'a', 'b', 0, 0, 1, 0, 1,
                                  0, 0, 41, 4, 0, 0, 0, 0, 0, 0, 0 };
    memcpy(q, dq, sizeof dq);
    g_n = 0;
    fake_queue_eth(&F, f, t_udp(f, RB.mac, mac, t_ip(192, 168, 4, 4), AP_IP, 5000, 53, sizeof dq));
    run_us(3000);
    static const uint8_t rr[] = { 0xC0, 12, 0, 1, 0, 1, 0, 0, 0, 0, 0, 4, 192, 168, 4, 1 };
    CHECK(g_n >= 42 + 40 && t_udp_valid(g_f, g_n) && t_get16(g_f + 38) == 8 + 40 && t_get16(g_f + 36) == 5000 &&
          g_f[42] == 0x12 && g_f[44] == 0x85 && g_f[45] == 0x80 && t_get16(g_f + 46) == 1 && t_get16(g_f + 48) == 1 && t_get16(g_f + 52) == 0 &&
          !memcmp(g_f + 54, dq + 12, 12) && !memcmp(g_f + 66, rr, sizeof rr) && !memcmp(g_f, mac, 6), "every name is our address");
    q[21] = 28;                    // AAAA: a name we know, without one of those
    g_n = 0;
    fake_queue_eth(&F, f, t_udp(f, RB.mac, mac, t_ip(192, 168, 4, 4), AP_IP, 5000, 53, sizeof dq));
    run_us(3000);
    CHECK(g_n >= 42 + 24 && t_udp_valid(g_f, g_n) && t_get16(g_f + 38) == 8 + 24 && g_f[45] == 0x80 && t_get16(g_f + 48) == 0, "no IPv6 one");
    memset(q + 12, 0, 300);        // the longest name there is, and one longer than allowed
    for (int over = 0; over < 2; over++) {
        int at = 12;
        for (int left = over ? 5 : 4; left; left--, at += 62) q[at] = 61, memset(q + at + 1, 'x', 61);
        if (!over) q[at] = 5, memset(q + at + 1, 'y', 5), at += 6;
        q[at++] = 0;
        t_put16(q + at, 1);
        t_put16(q + at + 2, 1);
        at += 4;
        g_n = 0;
        fake_queue_eth(&F, f, t_udp(f, RB.mac, mac, t_ip(192, 168, 4, 4), AP_IP, 5000, 53, (uint16_t)at));
        run_us(3000);
        CHECK(over ? g_n == 0 : g_n >= 42 + at + 16 && t_udp_valid(g_f, g_n) && !memcmp(g_f + 42 + at, rr, sizeof rr), "name of %d bytes", at - 16);
    }
    // Who went on from the welcome page stays so until it joins again.
    CHECK(dhcps_guest(&RB.dhcps, mac, 0) == 1 && dhcps_guest(&RB.dhcps, mac, 2) == 2 && dhcps_guest(&RB.dhcps, mac, 0) == 2, "went on");
    CHECK(ask(3, D_REQUEST, t_ip(192, 168, 4, 4), 0, 0, NULL) == D_ACK && dhcps_guest(&RB.dhcps, mac, 0) == 2, "still after renewing");
    ask(3, D_RELEASE, t_ip(192, 168, 4, 4), 0, AP_IP, NULL);
    CHECK(dhcps_guest(&RB.dhcps, mac, 2) == 1, "gone: unknown");
    CHECK(join_dev(3) == t_ip(192, 168, 4, 4) && dhcps_guest(&RB.dhcps, mac, 0) == 1, "back again: greeted again");
    CHECK(dhcps_guest(&RB.dhcps, mac, 2) == 2 && join_dev(3) == t_ip(192, 168, 4, 4) && dhcps_guest(&RB.dhcps, mac, 0) == 1,
          "also when it left without a word");
    CHECK(dhcps_guest(&RB.dhcps, mac, 3) == 3 && dhcps_guest(&RB.dhcps, mac, 0) == 3 && dhcps_guest(&RB.dhcps, mac, 2) == 2 &&
          dhcps_guest(&RB.dhcps, mac, 3) == 3 && ask(3, D_REQUEST, t_ip(192, 168, 4, 4), 0, 0, NULL) == D_ACK && dhcps_guest(&RB.dhcps, mac, 0) == 3 &&
          join_dev(3) == t_ip(192, 168, 4, 4) && dhcps_guest(&RB.dhcps, mac, 0) == 1, "the other way to go on is kept alike");
    CHECK(dhcps_guest(&RB.dhcps, mac, 2) == 2 && ask(3, D_REQUEST, 0, t_ip(192, 168, 4, 4), 0, NULL) == D_ACK &&
          dhcps_guest(&RB.dhcps, mac, 0) == 1, "or asks for the address it had");
    CHECK(dhcps_guest(&RB.dhcps, mac, 2) == 2 && ask(3, D_REQUEST, 0, t_ip(192, 168, 4, 5), 0, NULL) == D_ACK &&
          dhcps_guest(&RB.dhcps, mac, 0) == 1, "or for another");
    ask(3, D_RELEASE, t_ip(192, 168, 4, 5), 0, AP_IP, NULL);
    CHECK(join_dev(3) != 0, "in");
    // Some go on with their address without asking: then the radio tells of the join.
    uint8_t m9[6] = { 0x02, 0, 0, 0, 0, 9 };
    for (int re = 0; re < 2; re++) {
        CHECK(dhcps_guest(&RB.dhcps, mac, 2) == 2, "went on");
        memcpy(F.ev_addr, m9, 6);
        event(1, re ? E_REASSOC_IND : E_ASSOC_IND, 0, 0);
        run_us(3000);
        CHECK(dhcps_guest(&RB.dhcps, mac, 0) == 2, "another device's join is not its own");
        memcpy(F.ev_addr, mac, 6);
        event(0, re ? E_REASSOC_IND : E_ASSOC_IND, 0, 0);
        event(1, E_LINK, 0, 1);
        run_us(3000);
        CHECK(dhcps_guest(&RB.dhcps, mac, 0) == 2, "nor is anything else the radio tells");
        event(1, re ? E_REASSOC_IND : E_ASSOC_IND, 0, 0);
        run_us(3000);
        CHECK(dhcps_guest(&RB.dhcps, mac, 0) == 1 && RB.ap.state == WIFI_AP_UP, "joined again: greeted again");
    }
    memset(F.ev_addr, 0, 6);
    ask(3, D_RELEASE, t_ip(192, 168, 4, 4), 0, AP_IP, NULL);
    uint8_t m40[6] = { 0x02, 0, 0, 0, 0, 40 };
    CHECK(ask(40, D_REQUEST, 0, t_ip(192, 168, 4, 4), 0, NULL) == D_ACK && dhcps_guest(&RB.dhcps, m40, 0) == 1, "another one in its place is new");
    ask(40, D_RELEASE, t_ip(192, 168, 4, 4), 0, AP_IP, NULL);
    CHECK(join_dev(3) == t_ip(192, 168, 4, 4) && dhcps_guest(&RB.dhcps, mac, 0) == 1, "and then it is new too");
    // Everything else goes on to the receiver behind, and ping works.
    g_udp = 0;
    fake_queue_eth(&F, f, t_udp(f, RB.mac, mac, t_ip(192, 168, 4, 4), AP_IP, 5000, 43715, 20));
    run_us(3000);
    CHECK(g_udp == 1, "control reaches its receiver");
    uint32_t e = RB.net.st.echoes;
    fake_queue_eth(&F, f, t_echo(f, RB.mac, mac, t_ip(192, 168, 4, 4), AP_IP, 1, 1, 32));
    run_us(3000);
    CHECK(RB.net.st.echoes == e + 1, "ping");
    fake_queue_eth(&F, f, t_arp(f, T_BCAST, mac, 1, t_ip(192, 168, 4, 4), NULL, AP_IP));
    run_us(3000);
    CHECK(t_get16(g_f + 12) == 0x0806 && t_get32(g_f + 28) == AP_IP && !memcmp(g_f + 22, RB.mac, 6), "it answers for its address itself");
    CHECK(g_big_if == 0, "every frame on the right interface");

    // Rubbish.
    uint32_t r = 1;
    for (int i = 0; i < 4000; i++) {
        uint16_t n = dhcp_msg(f, (uint8_t)i, (uint8_t)(1 + i % 9), i & 64 ? t_ip(192, 168, 4, 4) : 0, i & 32 ? r : 0, 0);
        bool dns_q = (i % 3) == 0;
        if (dns_q) {
            memcpy(q, dq, sizeof dq);
            n = 0;
        }
        for (int k = i % 7; k > 0; k--) {
            r = r * 1103515245u + 12345u;
            q[(r >> 8) % (dns_q ? sizeof dq : 300u)] = (uint8_t)(r >> 20);
        }
        uint16_t len = dns_q ? (uint16_t)(1 + (r >> 9) % sizeof dq) : (uint16_t)(200 + (r >> 9) % 100u);
        uint8_t from[6] = { 0x02, 0, 0, 0, 1, (uint8_t)i };
        n = dns_q ? t_udp(f, RB.mac, from, t_ip(192, 168, 4, 4), AP_IP, 5000, 53, len) : t_udp(f, T_BCAST, from, 0, 0xFFFFFFFFu, 68, 67, len);
        fake_queue_eth(&F, f, n);
        run_us(400);
    }
    run_us(20000);
    CHECK(RB.ap.state == WIFI_AP_UP && RB.net.ip == AP_IP && dhcps_leases(&RB.dhcps, RB.net.sec) <= 8, "rubbish does no harm");
    wifi_ap_ask(&RB.ap, false, RB.net.sec);
    RB.net.sec += 3;
    CHECK(until(WIFI_AP_OFF, 1e6), "off");
    run_us(1000);
    CHECK(RB.net.on_udp == udp_behind, "and the receiver is itself again");
}

static void test_store(void) {
    static _Alignas(4) uint8_t sector[512];
    RadioStoreRec *r = (RadioStoreRec *)(void *)sector;
    RadioApRec a;
    memset(sector, 0xFF, sizeof sector);
    radio_store_defaults(r);
    radio_ap_load(&a, sector);
    CHECK(!a.key_len && !a.flags, "older records hold no network of our own");
    uint8_t rnd[12] = { 0, 1, 2, 3, 31, 32, 63, 255, 24, 25, 26, 7 };
    radio_ap_random_key(&a, rnd);
    CHECK(a.key_len == 14 && a.key[4] == '-' && a.key[9] == '-' && !(a.flags & RADIO_AP_OWN_KEY), "a random password");
    CHECK(strlen((const char *)a.key) == 14 && !strpbrk((const char *)a.key, "lo01"), "nothing to mix up in it");
    CHECK(!radio_ap_key(&a, (const uint8_t *)"1234567", 7) && !radio_ap_key(&a, (const uint8_t *)"1234567\n", 8), "8 printable characters at least");
    CHECK(radio_ap_key(&a, (const uint8_t *)"12345678", 8) && (a.flags & RADIO_AP_OWN_KEY) && !a.key[8], "typed");
    CHECK(radio_ap_name(&a, (const uint8_t *)"Room", 4) && a.name_len == 4 && !radio_ap_name(&a, (const uint8_t *)"a\tb", 3), "named");
    CHECK(radio_ap_name(&a, (const uint8_t *)"", 1) && a.name_len == 0, "its own name again");
    a.flags |= RADIO_AP_AUTO;
    radio_ap_seal(&a);
    memcpy(sector + RADIO_AP_OFF, &a, sizeof a);
    RadioApRec b;
    radio_ap_load(&b, sector);
    CHECK(!memcmp(&a, &b, sizeof a) && radio_store_view(sector, sizeof *r) == r, "stored beside the record, which stays valid");
    sector[RADIO_AP_OFF + 50] ^= 1;
    radio_ap_load(&b, sector);
    CHECK(!b.key_len, "a damaged one counts as none");
}

int main(void) {
    make_synthetic();
    make_synthetic_bt();
    RadioBlobs syn = { syn_fw, syn_fw_len, syn_clm, syn_clm_len, syn_nvram, syn_nvram_len, syn_bt, syn_bt_len };
    g_blobs = syn;
    test_store();
    test_recipe();
    test_when();
    test_trouble();
    test_devices();
    fake_free(&F);
    free(syn_fw);
    free(syn_clm);
    free(syn_nvram);
    return test_summary("wifi_ap_test");
}
