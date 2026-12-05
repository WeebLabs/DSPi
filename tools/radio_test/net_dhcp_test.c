/*
 * net_dhcp_test.c: DHCP client and IP end to end on the fake radio: boot, join, lease, ping,
 * renewal, NAK, conflict, link restarts, and a ping flood. research_wifi.md 5.2 to 5.4.
 */
#define RADIO_BOOT_TEST_NO_MAIN
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-const-variable"
#include "radio_boot_test.c"

#include "net_test_util.h"
#include "wifi_join.h"

enum { E_SET_SSID = 0, E_LINK = 16, E_PSK_SUP = 46 };
enum { D_DISCOVER = 1, D_OFFER, D_REQUEST, D_DECLINE, D_ACK, D_NAK };

static const uint8_t ROUTER_MAC[6] = { 0xC4, 0x0F, 0xA6, 0x20, 0x15, 0x0A };
static const uint8_t PEER[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
static const uint8_t OTHER[6] = { 0x02, 0x00, 0x00, 0xAA, 0xBB, 0xCC };
#define ROUTER_IP t_ip(192, 168, 1, 1)
#define LEASE_IP  t_ip(192, 168, 1, 32)
#define PEER_IP   t_ip(192, 168, 1, 10)

static WifiCreds C;
static double g_worst_up;

// Frames the device sent, in order.
typedef struct {
    double t;
    uint16_t len;
    uint8_t dtype;          // DHCP message type, 0 for anything else
    uint8_t f[700];
} Sent;
#define SENT_MAX 512
static Sent g_sent[SENT_MAX];
static int g_nsent;

// Server behaviour.
static struct {
    bool offer, ack, nak, silent_renew, conflict, big, late_opts, unicast;
    uint32_t yi, lease, t1, t2, xid_xor;
    uint8_t chaddr_xor;
    int offers, acks;
} SRV;

static uint32_t now32(void) { return (uint32_t)F.now; }

#ifdef RADIO_TEST_GATED
static unsigned g_gate_passes, g_gate_idle;   // UP passes, and those whose Wi-Fi share was not due at entry
#endif

static void up_pass(void) {
    double t0 = F.now;
#ifdef RADIO_TEST_GATED
    // The gated pass (wireless_poll() between housekeeping runs): the Wi-Fi share only when due.
    if (RB.state == RADIO_STATE_UP) {
        g_gate_passes++;
        g_gate_idle += !radio_boot_wifi_due(&RB, now32());
        radio_boot_up_pass(&RB, false);
    } else
#endif
    radio_boot_poll(&RB);
    if (F.now - t0 > g_worst_up) g_worst_up = F.now - t0;
    fake_advance(&F, PASS_US);
}

static void run_us(double us) {
    double t0 = F.now;
    while (F.now - t0 < us) up_pass();
}

static const uint8_t *dmsg(const Sent *s) { return s->f + 42; }
static uint16_t dlen(const Sent *s) { return (uint16_t)(s->len - 42); }

static void srv_reply(uint8_t type, uint32_t xid, uint32_t dst) {
    static uint8_t f[1400];
    uint8_t *m = f + 42;
    uint16_t o = t_dhcp_reply(m, xid ^ SRV.xid_xor, RB.mac, type == D_NAK ? 0 : SRV.yi);
    m[28] ^= SRV.chaddr_xor;
    o = t_opt(m, o, 53, 1, type);
    if (!SRV.late_opts) o = t_opt(m, o, 54, 4, ROUTER_IP);
    if (type != D_NAK) {
        if (!SRV.late_opts) o = t_opt(m, o, 51, 4, SRV.lease);
        if (SRV.t1) o = t_opt(m, o, 58, 4, SRV.t1);
        if (SRV.t2) o = t_opt(m, o, 59, 4, SRV.t2);
        o = t_opt(m, o, 1, 4, 0xFFFFFF00u);
        o = t_opt(m, o, 3, 4, ROUTER_IP);
    }
    // Vendor options until the reply runs past the 640-byte packet buffer.
    for (int i = 0; SRV.big && i < 4; i++) o = t_opt(m, o, 43, 200, 0x5A);
    if (SRV.late_opts) {
        o = t_opt(m, o, 54, 4, t_ip(10, 9, 9, 9));
        o = t_opt(m, o, 51, 4, 99);
    }
    m[o++] = 255;
    while (o < 300) m[o++] = 0;
    uint16_t n = t_udp(f, dst == 0xFFFFFFFFu ? T_BCAST : RB.mac, ROUTER_MAC, ROUTER_IP, dst, 67, 68, o);
    fake_queue_eth(&F, f, n);
}

static void srv_hook(FakeRadio *f, const uint8_t *eth, uint16_t n) {
    (void)f;
    if (g_nsent >= SENT_MAX) return;
    Sent *s = &g_sent[g_nsent++];
    s->t = F.now;
    s->len = n < sizeof s->f ? n : (uint16_t)sizeof s->f;
    memcpy(s->f, eth, s->len);
    s->dtype = 0;
    if (n >= 42 + 241 && t_get16(eth + 12) == 0x0800 && eth[23] == 17 && t_get16(eth + 36) == 67) {
        uint8_t l;
        int at = t_find_opt(eth + 42, (uint16_t)(n - 42), 53, &l);
        if (at >= 0) s->dtype = eth[42 + at];
    }
    uint32_t xid = n >= 50 ? t_get32(eth + 46) : 0;
    if (s->dtype == D_DISCOVER && SRV.offer) {
        SRV.offers++;
        srv_reply(D_OFFER, xid, 0xFFFFFFFFu);
    } else if (s->dtype == D_REQUEST && (SRV.ack || SRV.nak)) {
        bool renewing = t_get32(eth + 42 + 12) != 0;
        if (renewing && SRV.silent_renew) return;
        SRV.acks++;
        srv_reply(SRV.nak ? D_NAK : D_ACK, xid, renewing || SRV.unicast ? SRV.yi : 0xFFFFFFFFu);
    } else if (SRV.conflict && t_get16(eth + 12) == 0x0806 && t_get32(eth + 28) == 0 && t_get32(eth + 38) == SRV.yi) {
        uint8_t a[64];
        t_arp(a, RB.mac, OTHER, 2, SRV.yi, RB.mac, 0);
        fake_queue_eth(&F, a, 60);
    }
}

static void srv_default(void) {
    memset(&SRV, 0, sizeof SRV);
    SRV.offer = SRV.ack = true;
    SRV.yi = LEASE_IP;
    SRV.lease = 86400;
}

static int sent_from;
static int next_sent(int from, uint8_t dtype, int arp_op) {
    for (int i = from; i < g_nsent; i++) {
        if (dtype && g_sent[i].dtype == dtype) return i;
        if (arp_op && t_get16(g_sent[i].f + 12) == 0x0806 && t_get16(g_sent[i].f + 20) == arp_op) return i;
    }
    return -1;
}

static bool until_sent(int from, uint8_t dtype, int arp_op, double limit_us) {
    double t0 = F.now;
    while (next_sent(from, dtype, arp_op) < 0 && F.now - t0 < limit_us) up_pass();
    return next_sent(from, dtype, arp_op) >= 0;
}

static bool until_dhcp(uint8_t st, double limit_us) {
    double t0 = F.now;
    while (RB.net.dhcp.state != st && F.now - t0 < limit_us) up_pass();
    return RB.net.dhcp.state == st;
}

// Boots, joins an open network, with the fake DHCP server armed as SRV says.
static void join(void) {
    bt_setup(&g_blobs);
    F.on_eth_tx = srv_hook;
    g_nsent = 0;
    boot(false);
    CHECK(RB.state == RADIO_STATE_UP && bt_run(3e6), "setup: radio UP, Bluetooth READY");
    memset(&C, 0, sizeof C);
    C.ssid_len = 7;
    memcpy(C.ssid, "TestNet", 7);
    C.security = WIFI_SEC_OPEN;
    wifi_join_set(&RB.wifi, &C, true, now32());
    double t0 = F.now;
    while (fake_find_ioctl(&F, 26, NULL) < 0 && F.now - t0 < 1e6) up_pass();
    fake_queue_event_ex(&F, E_SET_SSID, 0, 0, 0);
    fake_queue_event_ex(&F, E_LINK, 0, 0, 1);
    t0 = F.now;
    while (RB.wifi.state != WIFI_ST_JOINED && F.now - t0 < 1e6) up_pass();
    CHECK(RB.wifi.state == WIFI_ST_JOINED, "setup: JOINED");
    g_worst_up = 0;
}

static void check_discover(const Sent *s, const char *what) {
    const uint8_t *f = s->f, *m = dmsg(s);
    CHECK(s->len == 342 && memcmp(f, T_BCAST, 6) == 0 && memcmp(f + 6, RB.mac, 6) == 0, "%s: 342-byte broadcast frame", what);
    CHECK(t_udp_valid(f, s->len) && t_get32(f + 26) == 0 && t_get32(f + 30) == 0xFFFFFFFFu && f[22] == 64,
          "%s: IP 0.0.0.0 to 255.255.255.255, TTL 64, checksums valid", what);
    CHECK(t_get16(f + 34) == 68 && t_get16(f + 36) == 67, "%s: UDP 68 to 67", what);
    CHECK(m[0] == 1 && m[1] == 1 && m[2] == 6 && t_get16(m + 10) == 0x8000 && t_get32(m + 12) == 0 &&
          memcmp(m + 28, RB.mac, 6) == 0 && t_get32(m + 236) == 0x63825363u,
          "%s: BOOTP request, broadcast flag, chaddr, cookie", what);
    uint8_t l = 0;
    int o = t_find_opt(m, dlen(s), 61, &l);
    CHECK(o >= 0 && l == 7 && m[o] == 1 && memcmp(m + o + 1, RB.mac, 6) == 0, "%s: client id 1 + MAC", what);
    o = t_find_opt(m, dlen(s), 12, &l);
    char host[16] = { 0 };
    snprintf(host, sizeof host, "dspi-%02x%02x%02x", RB.mac[3], RB.mac[4], RB.mac[5]);
    CHECK(o >= 0 && l == 11 && memcmp(m + o, host, 11) == 0, "%s: host name %s", what, host);
    o = t_find_opt(m, dlen(s), 55, &l);
    static const uint8_t prl[5] = { 1, 3, 51, 58, 59 };
    CHECK(o >= 0 && l == 5 && memcmp(m + o, prl, 5) == 0, "%s: short parameter list", what);
    o = t_find_opt(m, dlen(s), 57, &l);
    CHECK(o >= 0 && l == 2 && t_get16(m + o) == 576, "%s: max message 576", what);
}

static void test_lease(void) {
    srv_default();
    join();
    CHECK(until_sent(0, D_DISCOVER, 0, 1e6), "DISCOVER right after joining");
    int d = next_sent(0, D_DISCOVER, 0);
    if (d < 0) return;
    check_discover(&g_sent[d], "DISCOVER");
    uint8_t l;
    CHECK(t_find_opt(dmsg(&g_sent[d]), dlen(&g_sent[d]), 50, &l) < 0, "DISCOVER: no requested address");
    CHECK(until_sent(d, D_REQUEST, 0, 1e6), "REQUEST after the OFFER");
    int r = next_sent(d, D_REQUEST, 0);
    if (r < 0) return;
    const Sent *rq = &g_sent[r];
    check_discover(rq, "REQUEST");
    CHECK(t_get32(dmsg(rq) + 4) == t_get32(dmsg(&g_sent[d]) + 4), "REQUEST: same xid as the DISCOVER");
    int o = t_find_opt(dmsg(rq), dlen(rq), 50, &l);
    CHECK(o >= 0 && l == 4 && t_get32(dmsg(rq) + o) == LEASE_IP, "REQUEST: option 50 the offered address");
    o = t_find_opt(dmsg(rq), dlen(rq), 54, &l);
    CHECK(o >= 0 && l == 4 && t_get32(dmsg(rq) + o) == ROUTER_IP, "REQUEST: option 54 the server");
    CHECK(until_dhcp(DHCP_PROBING, 1e6) && RB.net.ip == 0, "ACK: probing, address not yet in use");
    CHECK(memcmp(RB.net.dhcp.server_mac, ROUTER_MAC, 6) == 0, "ACK frame's source MAC stored");
    CHECK(until_dhcp(DHCP_BOUND, 2e6) && RB.net.ip == LEASE_IP, "bound after the probes");
    // Probes: three, 250 ms apart, sender IP 0, target the address, broadcast.
    int p[3], k = r;
    for (int i = 0; i < 3; i++) {
        p[i] = next_sent(k + 1, 0, 1);
        k = p[i] < 0 ? k : p[i];
    }
    CHECK(p[0] >= 0 && p[1] >= 0 && p[2] >= 0, "three ARP probes");
    if (p[2] >= 0) {
        const uint8_t *a = g_sent[p[0]].f;
        CHECK(memcmp(a, T_BCAST, 6) == 0 && t_get32(a + 28) == 0 && t_get32(a + 38) == LEASE_IP &&
              memcmp(a + 22, RB.mac, 6) == 0, "probe: broadcast, sender 0.0.0.0, target the lease");
        double g1 = g_sent[p[1]].t - g_sent[p[0]].t, g2 = g_sent[p[2]].t - g_sent[p[1]].t;
        CHECK(g1 >= 250e3 && g1 < 252e3 && g2 >= 250e3 && g2 < 252e3, "probes 250 ms apart (%.0f, %.0f us)", g1, g2);
    }
    run_us(1.2e6);
    int a1 = next_sent(k + 1, 0, 1), a2 = a1 >= 0 ? next_sent(a1 + 1, 0, 1) : -1;
    CHECK(a1 >= 0 && a2 >= 0 && t_get32(g_sent[a1].f + 28) == LEASE_IP && t_get32(g_sent[a1].f + 38) == LEASE_IP,
          "two gratuitous announces (sender = target = lease)");
    if (a2 >= 0) CHECK(g_sent[a2].t - g_sent[a1].t >= 1e6, "announces 1 s apart");
    CHECK(RB.net.dhcp.leases == 1 && RB.net.dhcp.mask == 0xFFFFFF00u && RB.net.dhcp.router == ROUTER_IP,
          "lease recorded: mask, router");
    uint32_t left = RB.net.dhcp.expire - RB.net.sec, t1 = RB.net.dhcp.t1 - RB.net.sec;
    CHECK(left > 86390 && left <= 86400 && t1 > 43190 && t1 <= 43200, "timers: lease %u s, T1 %u s", left, t1);

    // Ping and ARP end to end through the fake radio.
    uint8_t f[200];
    uint16_t n = t_echo(f, RB.mac, PEER, PEER_IP, LEASE_IP, 7, 1, 56);
    int from = g_nsent;
    fake_queue_eth(&F, f, n);
    run_us(5e3);
    CHECK(g_nsent == from + 1 && t_get16(g_sent[from].f + 12) == 0x0800 && g_sent[from].f[34] == 0 &&
          memcmp(g_sent[from].f + 38, f + 38, 60) == 0, "echo reply end to end (padded SDPCM header frame)");
    t_arp(f, T_BCAST, PEER, 1, PEER_IP, NULL, LEASE_IP);
    from = g_nsent;
    fake_queue_eth(&F, f, 60);
    run_us(5e3);
    CHECK(g_nsent == from + 1 && t_get16(g_sent[from].f + 20) == 2, "ARP reply end to end");
    F.pad_data = false;
    from = g_nsent;
    n = t_echo(f, RB.mac, PEER, PEER_IP, LEASE_IP, 7, 2, 56);
    fake_queue_eth(&F, f, n);
    run_us(5e3);
    CHECK(g_nsent == from + 1, "echo reply end to end (14-byte SDPCM header frame)");
    CHECK(F.violations == 0 && RB.bt.state == BT_STATE_READY, "lease: no violations (%s), Bluetooth READY",
          F.first_violation);
    printf("lease: worst radio_boot_poll while UP %.1f us\n", g_worst_up);
}

static void test_big_replies(void) {
    srv_default();
    SRV.big = true;
    join();
    CHECK(until_dhcp(DHCP_BOUND, 4e6) && RB.net.ip == LEASE_IP, "replies past the packet buffer: leased");
    CHECK(RB.net.dhcp.expire - RB.net.sec > 86000u, "early options read from a cut reply");
    srv_default();
    SRV.big = SRV.late_opts = true;
    join();
    CHECK(until_dhcp(DHCP_BOUND, 4e6), "server id and lease past the buffer: still leased");
    CHECK(RB.net.dhcp.server == ROUTER_IP && RB.net.dhcp.expire - RB.net.sec <= 3600u &&
          RB.net.dhcp.expire - RB.net.sec > 3590u, "unread server id from the IP source, lease defaulted to 3600 s");
    CHECK(F.violations == 0, "big replies: no violations (%s)", F.first_violation);
}

static void test_mismatch_and_nak(void) {
    srv_default();
    SRV.xid_xor = 1;
    join();
    run_us(1e6);
    CHECK(SRV.offers >= 1 && RB.net.dhcp.state == DHCP_SELECTING && next_sent(0, D_REQUEST, 0) < 0,
          "OFFER with a wrong xid ignored");
    srv_default();
    SRV.chaddr_xor = 1;
    join();
    run_us(1e6);
    CHECK(SRV.offers >= 1 && RB.net.dhcp.state == DHCP_SELECTING, "OFFER for another client ignored");
    srv_default();
    SRV.nak = true;
    SRV.ack = false;
    join();
    CHECK(until_sent(0, D_REQUEST, 0, 1e6), "NAK test: REQUEST sent");
    int r = next_sent(0, D_REQUEST, 0);
    run_us(2e3);
    CHECK(RB.net.dhcp.naks == 1 && RB.net.ip == 0, "NAK counted, no address");
    CHECK(until_sent(r + 1, D_DISCOVER, 0, 1e6), "NAK: back to DISCOVER");
    int d2 = next_sent(r + 1, D_DISCOVER, 0);
    if (d2 >= 0) CHECK(t_get32(dmsg(&g_sent[d2]) + 4) != t_get32(dmsg(&g_sent[r]) + 4), "NAK: a new xid");
}

static void test_retransmit(void) {
    srv_default();
    SRV.offer = false;
    join();
    CHECK(until_sent(0, D_DISCOVER, 0, 1e6), "silent server: first DISCOVER");
    int prev = next_sent(0, D_DISCOVER, 0);
    static const double base[5] = { 2e6, 4e6, 8e6, 16e6, 16e6 };
    for (int i = 0; i < 5 && prev >= 0; i++) {
        CHECK(until_sent(prev + 1, D_DISCOVER, 0, 20e6), "DISCOVER retransmit %d", i + 1);
        int nx = next_sent(prev + 1, D_DISCOVER, 0);
        if (nx < 0) break;
        double gap = g_sent[nx].t - g_sent[prev].t;
        CHECK(gap >= base[i] && gap < base[i] + 1.06e6, "retransmit %d after %.2f s (base %.0f s)", i + 1, gap / 1e6,
              base[i] / 1e6);
        prev = nx;
    }
    // REQUESTING without an answer: four REQUESTs, then a new DISCOVER.
    srv_default();
    SRV.ack = false;
    join();
    CHECK(until_sent(0, D_REQUEST, 0, 1e6), "silent ACK: REQUEST");
    int r0 = next_sent(0, D_REQUEST, 0);
    SRV.offer = false;
    run_us(36e6);
    int nreq = 0, nd = -1;
    for (int i = r0; i < g_nsent; i++) {
        if (g_sent[i].dtype == D_REQUEST) nreq++;
        if (g_sent[i].dtype == D_DISCOVER && nd < 0) nd = i;
    }
    CHECK(nreq == 4 && nd > r0 && RB.net.dhcp.state == DHCP_SELECTING, "four REQUESTs then DISCOVER (%d)", nreq);
}

static void test_renewal(void) {
    srv_default();
    SRV.lease = 40;   // T1 20 s, T2 35 s
    join();
    CHECK(until_dhcp(DHCP_BOUND, 2e6), "short lease bound");
    int from = g_nsent;
    run_us(18e6);
    CHECK(next_sent(from, D_REQUEST, 0) < 0 && RB.net.dhcp.state == DHCP_BOUND, "nothing before T1");
    CHECK(until_sent(from, D_REQUEST, 0, 2e6), "REQUEST at T1");
    int r = next_sent(from, D_REQUEST, 0);
    if (r < 0) return;
    const Sent *s = &g_sent[r];
    uint8_t l;
    CHECK(memcmp(s->f, ROUTER_MAC, 6) == 0 && t_get32(s->f + 26) == LEASE_IP && t_get32(s->f + 30) == ROUTER_IP &&
          t_udp_valid(s->f, s->len), "renew: unicast to the server's MAC and address, from the lease");
    CHECK(t_get32(dmsg(s) + 12) == LEASE_IP && t_get16(dmsg(s) + 10) == 0 &&
          t_find_opt(dmsg(s), dlen(s), 50, &l) < 0 && t_find_opt(dmsg(s), dlen(s), 54, &l) < 0,
          "renew: ciaddr set, no broadcast flag, no options 50 or 54");
    run_us(5e3);
    CHECK(RB.net.dhcp.state == DHCP_BOUND && RB.net.dhcp.renewals == 1 && RB.net.ip == LEASE_IP,
          "renew ACK: bound, same address, renewals 1");
    CHECK(next_sent(r + 1, 0, 1) < 0, "renew: no probe or announce");
    uint32_t t1 = RB.net.dhcp.t1 - RB.net.sec;
    CHECK(t1 >= 19 && t1 <= 20, "renew: T1 restarted (%u s)", t1);

    // Silent server: retransmits, then REBINDING at T2 by broadcast, then expiry.
    SRV.silent_renew = true;
    SRV.offer = false;
    from = g_nsent;
    CHECK(until_dhcp(DHCP_RENEWING, 21e6), "second T1");
    CHECK(until_dhcp(DHCP_REBINDING, 16e6), "T2: rebinding");
    int nren = 0, nreb = -1;
    for (int i = from; i < g_nsent; i++)
        if (g_sent[i].dtype == D_REQUEST) {
            if (memcmp(g_sent[i].f, ROUTER_MAC, 6) == 0) nren++;
            else if (nreb < 0) nreb = i;
        }
    CHECK(nren >= 2 && nren <= 4, "renewing: %d unicast REQUESTs between T1 and T2 (4 s floor)", nren);
    run_us(10e3);
    for (int i = from; i < g_nsent && nreb < 0; i++)
        if (g_sent[i].dtype == D_REQUEST && memcmp(g_sent[i].f, T_BCAST, 6) == 0) nreb = i;
    CHECK(nreb >= 0 && t_get32(dmsg(&g_sent[nreb]) + 12) == LEASE_IP && t_get32(g_sent[nreb].f + 30) == 0xFFFFFFFFu,
          "rebinding: broadcast REQUEST with ciaddr");
    CHECK(until_dhcp(DHCP_SELECTING, 6e6) && RB.net.ip == 0, "expiry: address dropped, back to DISCOVER");

    // The bench hook: renew now, rebind now, expire now.
    srv_default();
    join();
    until_dhcp(DHCP_BOUND, 2e6);
    run_us(2.2e6);
    from = g_nsent;
    dhcp_force(&RB.net, 1);
    CHECK(until_sent(from, D_REQUEST, 0, 2e6) && memcmp(g_sent[next_sent(from, D_REQUEST, 0)].f, ROUTER_MAC, 6) == 0,
          "force 1: unicast renewal");
    run_us(5e3);
    CHECK(RB.net.dhcp.state == DHCP_BOUND && RB.net.dhcp.renewals == 1, "force 1: renewed");
    from = g_nsent;
    dhcp_force(&RB.net, 2);
    CHECK(until_sent(from, D_REQUEST, 0, 3e6) && RB.net.dhcp.renewals == 1, "force 2: REQUEST");
    run_us(5e3);
    CHECK(RB.net.dhcp.state == DHCP_BOUND && RB.net.dhcp.renewals == 2, "force 2: rebound");
    dhcp_force(&RB.net, 3);
    run_us(1.5e6);
    CHECK(RB.net.dhcp.leases == 2 && RB.net.dhcp.state == DHCP_BOUND, "force 3: expired and leased again");
    CHECK(F.violations == 0, "renewal: no violations (%s)", F.first_violation);
}

static void test_conflict(void) {
    srv_default();
    SRV.conflict = true;
    join();
    CHECK(until_sent(0, D_DECLINE, 0, 2e6), "address answered a probe: DECLINE");
    int k = next_sent(0, D_DECLINE, 0);
    if (k < 0) return;
    const Sent *s = &g_sent[k];
    uint8_t l;
    int o50 = t_find_opt(dmsg(s), dlen(s), 50, &l), o54 = t_find_opt(dmsg(s), dlen(s), 54, &l);
    CHECK(o50 >= 0 && t_get32(dmsg(s) + o50) == LEASE_IP && o54 >= 0 && t_get32(dmsg(s) + o54) == ROUTER_IP &&
          memcmp(s->f, T_BCAST, 6) == 0, "DECLINE: broadcast, options 50 and 54");
    CHECK(RB.net.dhcp.conflicts == 1 && RB.net.ip == 0, "conflict counted, address never used");
    SRV.conflict = false;
    CHECK(until_sent(k + 1, D_DISCOVER, 0, 11e6), "DISCOVER after the decline wait");
    int d = next_sent(k + 1, D_DISCOVER, 0);
    if (d >= 0) CHECK(g_sent[d].t - s->t >= 10e6, "wait %.1f s", (g_sent[d].t - s->t) / 1e6);
    CHECK(until_dhcp(DHCP_BOUND, 3e6), "then leased");
}

static void test_link_restart(void) {
    srv_default();
    join();
    CHECK(until_dhcp(DHCP_BOUND, 2e6), "bound before the link loss");
    uint32_t xid = RB.net.dhcp.xid;
    fake_queue_event_ex(&F, E_LINK, 0, 0, 0);
    double t0 = F.now;
    while (RB.wifi.state == WIFI_ST_JOINED && F.now - t0 < 1e6) up_pass();
    up_pass();
    CHECK(RB.net.ip == 0 && RB.net.dhcp.state == DHCP_OFF && !RB.net.link, "link down: address dropped");
    int from = g_nsent;
    t0 = F.now;
    while (fake_find_ioctl(&F, 26, NULL) < 0 && F.now - t0 < 3e6) up_pass();
    F.nlog = 0;
    t0 = F.now;
    while (RB.wifi.state != WIFI_ST_JOINING && F.now - t0 < 3e6) up_pass();
    run_us(50e3);
    fake_queue_event_ex(&F, E_SET_SSID, 0, 0, 0);
    fake_queue_event_ex(&F, E_LINK, 0, 0, 1);
    CHECK(until_sent(from, D_DISCOVER, 0, 3e6), "link up again: DISCOVER");
    CHECK(RB.net.dhcp.xid != xid && until_dhcp(DHCP_BOUND, 2e6), "new xid, leased again");
    // A radio restart drops the address at once and leases again after the rejoin.
    radio_boot_restart(&RB, false);
    CHECK(RB.net.ip == 0 && RB.net.dhcp.state == DHCP_OFF, "radio restart: address dropped");
    CHECK(RB.net.dhcp.leases == 2, "leases counted across link changes");
}

// Echo requests as fast as the fake delivers them, with broadcast noise between.
static void test_flood(void) {
    srv_default();
    join();
    until_dhcp(DHCP_BOUND, 2e6);
    run_us(2.2e6);
    g_worst_up = 0;
    uint32_t e0 = RB.net.st.echoes, drops0 = RB.svc.stats.eth_drops;
    int sent = 0;
    double t_start = F.now;
    uint8_t f[200], a[64];
    for (int i = 0; i < 2000; i++) {
        uint16_t n = t_echo(f, RB.mac, PEER, PEER_IP, LEASE_IP, 1, (uint16_t)i, 56);
        fake_queue_eth(&F, f, n);
        sent++;
        if (i % 4 == 0) {
            t_arp(a, T_BCAST, OTHER, 1, t_ip(192, 168, 1, 77), NULL, t_ip(192, 168, 1, 78));
            fake_queue_eth(&F, a, 60);
        }
        for (int p = 0; p < 6; p++) up_pass();
    }
    double t_end = F.now;
    run_us(3e6);   // the fake's queue drains
    uint32_t got = RB.net.st.echoes - e0;
    printf("flood: %d echo requests in %.2f s, %u replies, %u Ethernet drops, worst radio_boot_poll %.1f us\n", sent,
           (t_end - t_start) / 1e6, got, RB.svc.stats.eth_drops - drops0, g_worst_up);
    CHECK(got >= (uint32_t)sent * 99 / 100, "flood: at least 99%% answered (%u of %d)", got, sent);
    CHECK(g_worst_up < 100.0, "flood: worst radio_boot_poll %.1f us under 100", g_worst_up);
    CHECK(RB.net.ip == LEASE_IP && RB.wifi.state == WIFI_ST_JOINED && RB.bt.state == BT_STATE_READY,
          "flood: lease, link and Bluetooth intact");
    CHECK(F.violations == 0, "flood: no violations (%s)", F.first_violation);
}

// A queued reply that cannot go (F2 not ready) gives way to an event, and times out.
static void test_tx_preempt(void) {
    srv_default();
    join();
    until_dhcp(DHCP_BOUND, 2e6);
    run_us(2.2e6);
    RadioSvcStats *st = &RB.svc.stats;
    uint32_t d0 = st->eth_drops, ev0 = st->events;
    uint8_t f[200];
    uint16_t n = t_echo(f, RB.mac, PEER, PEER_IP, LEASE_IP, 3, 1, 56);
    F.no_f2 = true;
    fake_queue_eth(&F, f, n);
    run_us(2e3);
    CHECK(RB.svc.tx_eth_len != 0 && radio_eth_tx_buf(&RB.svc) == NULL, "reply queued and holding the buffer");
    fake_queue_event(&F, 69, 8);
    run_us(2e3);
    CHECK(RB.svc.tx_eth_len == 0 && st->eth_drops == d0 + 1 && st->events == ev0 + 1,
          "an event takes the buffer from a queued reply");
    fake_queue_eth(&F, f, n);
    run_us(2e3);
    fake_queue_eth(&F, f, n);
    run_us(2e3);
    CHECK(st->eth_drops == d0 + 2, "a frame arriving while a reply waits is dropped");
    run_us(20e3);
    CHECK(RB.svc.tx_eth_len == 0 && st->eth_drops == d0 + 3, "a reply that cannot go is dropped after 20 ms");
    F.no_f2 = false;
    uint32_t e0 = RB.net.st.echoes;
    int from = g_nsent;
    fake_queue_eth(&F, f, n);
    run_us(5e3);
    CHECK(RB.net.st.echoes == e0 + 1 && g_nsent == from + 1, "replies flow again");
    CHECK(F.violations == 0, "preempt: no violations (%s)", F.first_violation);
}

// Pings plus a UDP stream to a closed port, faster than the host drains, freeze the radio's
// credit (hardware, 2026-12-03). Replies must leave the control reserve to the link queries.
static void test_combined_flood(void) {
    srv_default();
    join();
    until_dhcp(DHCP_BOUND, 2e6);
    run_us(2.2e6);
    uint16_t losses = RB.wifi.losses;
    uint32_t e0 = RB.net.st.echoes, to0 = RB.svc.stats.ioctl_timeouts, tx0 = F.eth_tx_frames;
    F.nlog = 0;   // the ioctl log keeps the first FAKE_LOG_MAX only
    int nq = 0, nl0 = 0;
    uint8_t f[200];
    F.credit_frozen = true;
    double t0 = F.now;
    uint16_t k = 0;
    while (F.now - t0 < 20e6) {
        for (; fake_queue_len(&F) < 12; k++) {
            uint16_t n = (k & 1) ? t_echo(f, RB.mac, PEER, PEER_IP, LEASE_IP, 1, k, 56)
                                 : t_udp(f, RB.mac, PEER, PEER_IP, LEASE_IP, 5000, 9, 32);
            fake_queue_eth(&F, f, n);
        }
        up_pass();
    }
    for (int i = nl0; i < F.nlog; i++) nq += F.log[i].cmd == 23 || F.log[i].cmd == 127;
    printf("combined flood: 20 s with credit frozen, %u replies queued, %u sent, %d link queries sent, "
           "%u ioctl timeouts, state %u\n", RB.net.st.echoes - e0, F.eth_tx_frames - tx0, nq,
           RB.svc.stats.ioctl_timeouts - to0, RB.wifi.state);
    CHECK(RB.wifi.state == WIFI_ST_JOINED && RB.wifi.losses == losses && RB.net.ip == LEASE_IP,
          "combined flood: JOINED and lease kept (state %u reason %u)", RB.wifi.state, RB.wifi.reason);
    CHECK(nq >= 2, "combined flood: link queries still went out (%d)", nq);
    CHECK(F.violations == 0, "combined flood: replies never spent the control reserve (%s)", F.first_violation);
    F.credit_frozen = false;
    F.stall_pending = true;
    run_us(3e6);
    uint32_t e1 = RB.net.st.echoes;
    uint16_t n = t_echo(f, RB.mac, PEER, PEER_IP, LEASE_IP, 2, 1, 56);
    fake_queue_eth(&F, f, n);
    run_us(5e3);
    CHECK(RB.net.st.echoes == e1 + 1 && RB.bt.state == BT_STATE_READY, "combined flood over: ping answered");
}

#ifndef NET_DHCP_TEST_NO_MAIN
int main(void) {
    make_synthetic();
    make_synthetic_bt();
    RadioBlobs syn = { syn_fw, syn_fw_len, syn_clm, syn_clm_len, syn_nvram, syn_nvram_len, syn_bt, syn_bt_len };
    g_blobs = syn;
    test_lease();
    test_big_replies();
    test_mismatch_and_nak();
    test_retransmit();
    test_renewal();
    test_conflict();
    test_link_restart();
    test_flood();
    test_tx_preempt();
    test_combined_flood();
    fake_free(&F);
    free(syn_fw);
    free(syn_clm);
    free(syn_nvram);
#ifdef RADIO_TEST_GATED
    printf("gate: Wi-Fi share not due at entry in %u of %u UP passes\n", g_gate_idle, g_gate_passes);
#endif
    return test_summary("net_dhcp_test");
}
#endif
