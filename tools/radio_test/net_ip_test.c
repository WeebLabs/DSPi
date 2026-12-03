/*
 * net_ip_test.c: Ethernet, IPv4, ARP, ICMP and UDP (net_ip.c) driven straight through the
 * RadioSvc callbacks, plus a fuzz loop. research_wifi.md 5.1 to 5.3.
 *   net_ip_test [fuzz frames]   (default 1,000,000)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fake_radio.h"
#include "net_ip.h"
#include "net_test_util.h"
#include "test_util.h"

static FakeRadio F;
static RadioBus B;
static RadioSvc S;
static NetIf N;

static const uint8_t MAC[6] = { 0x2C, 0xCF, 0x67, 0x9F, 0xA7, 0xE8 };
static const uint8_t PEER[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
static const uint8_t OTHER[6] = { 0x02, 0x00, 0x00, 0xAA, 0xBB, 0xCC };
static uint32_t IP, PEER_IP;

static uint8_t out[RADIO_PKT_BYTES];
static uint16_t out_len;

static void setup(void) {
    if (F.ram) fake_free(&F);
    fake_init(&F);
    radio_bus_init(&B, &fake_ops, &F);
    radio_svc_init(&S, &B);
    S.sdpcm.credit = 16;   // a running radio's credit window; data needs credit above the reserve
    net_init(&N, MAC);
    IP = t_ip(192, 168, 1, 32);
    PEER_IP = t_ip(192, 168, 1, 10);
    N.link = true;
    N.ip = IP;
    N.dhcp.state = DHCP_BOUND;
    N.dhcp.step = DHCP_ANNOUNCES;
    N.dhcp.addr = IP;
    N.dhcp.mask = 0xFFFFFF00u;
}

// Runs a received frame through filter and receive as radio_svc would. The frame may be cut
// to the buffer (len > have). Returns true when a reply was queued, copied to out.
static bool deliver(const uint8_t *frame, uint16_t len) {
    uint16_t have = len < RADIO_ETH_MAX ? len : (uint16_t)RADIO_ETH_MAX;
    out_len = 0;
    S.tx_eth_len = 0;
    if (!net_eth_filter(&N, frame, have < 14 ? have : 14, len)) return false;
    memcpy(radio_pkt + RADIO_ETH_OFF, frame, have);
    net_eth_rx(&N, &S, radio_pkt + RADIO_ETH_OFF, have, len);
    if (!S.tx_eth_len) return false;
    out_len = (uint16_t)(S.tx_eth_len - RADIO_ETH_OFF);
    memcpy(out, radio_pkt + RADIO_ETH_OFF, out_len);
    S.tx_eth_len = 0;
    return true;
}

static void test_checksums(void) {
    // RFC 1071 section 3 example: sum 0xDDF2, checksum 0x220D.
    static const uint8_t v1[8] = { 0x00, 0x01, 0xF2, 0x03, 0xF4, 0xF5, 0xF6, 0xF7 };
    CHECK(net_csum(net_sum(v1, 8, 0)) == 0x220D, "RFC 1071 vector: 0x%04X", net_csum(net_sum(v1, 8, 0)));
    static const uint8_t odd[3] = { 0x01, 0x02, 0x03 };
    CHECK(net_csum(net_sum(odd, 3, 0)) == 0xFBFD, "odd length pads with zero");
    // A textbook IPv4 header (checksum 0xB861) and its verification to zero.
    uint8_t h[20] = { 0x45, 0, 0, 0x73, 0, 0, 0x40, 0, 0x40, 0x11, 0, 0, 0xC0, 0xA8, 0, 1, 0xC0, 0xA8, 0, 0xC7 };
    CHECK(net_csum(net_sum(h, 20, 0)) == 0xB861, "IPv4 header vector 0xB861");
    h[10] = 0xB8;
    h[11] = 0x61;
    CHECK(net_csum(net_sum(h, 20, 0)) == 0, "a correct header sums to zero");
    // Carries past 16 bits fold, and the chained form equals one pass.
    uint8_t ff[1000];
    memset(ff, 0xFF, sizeof ff);
    CHECK(net_csum(net_sum(ff, 1000, 0)) == t_csum(ff, 1000, 0), "carry folding over 1000 bytes");
    CHECK(net_csum(net_sum(ff + 500, 500, net_sum(ff, 500, 0))) == net_csum(net_sum(ff, 1000, 0)), "chained sums");
    for (int n = 0; n < 200; n++) {
        uint8_t r[64];
        for (int i = 0; i < 64; i++) r[i] = (uint8_t)rand();
        int len = rand() % 64;
        CHECK(net_csum(net_sum(r, (uint32_t)len, 0)) == t_csum(r, (size_t)len, 0), "random vector %d", n);
    }
}

static void test_arp(void) {
    setup();
    uint8_t f[64];
    t_arp(f, T_BCAST, PEER, 1, PEER_IP, NULL, IP);
    CHECK(deliver(f, 60), "ARP request for our address answered");
    static const uint8_t want[42] = {
        0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x2C, 0xCF, 0x67, 0x9F, 0xA7, 0xE8, 0x08, 0x06,
        0x00, 0x01, 0x08, 0x00, 0x06, 0x04, 0x00, 0x02,
        0x2C, 0xCF, 0x67, 0x9F, 0xA7, 0xE8, 192, 168, 1, 32,
        0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 192, 168, 1, 10,
    };
    CHECK(out_len == 60 && memcmp(out, want, 42) == 0, "ARP reply bytes (length %u)", out_len);
    bool pad0 = true;
    for (int i = 42; i < 60; i++) pad0 = pad0 && out[i] == 0;
    CHECK(pad0, "ARP reply padded to 60 bytes with zeros");
    CHECK(N.st.arp_replies == 1, "ARP replies counted");

    t_arp(f, T_BCAST, PEER, 1, 0, NULL, IP);   // probe (RFC 5227) for our address: defended
    CHECK(deliver(f, 60) && t_get32(out + 38) == 0 && memcmp(out + 32, PEER, 6) == 0 && memcmp(out, PEER, 6) == 0,
          "ARP probe for our address answered to the prober's MAC, target IP 0");
    uint32_t d0 = N.st.dropped;
    t_arp(f, T_BCAST, PEER, 1, PEER_IP, NULL, t_ip(192, 168, 1, 33));
    CHECK(!deliver(f, 60) && N.st.dropped == d0 + 1, "ARP request for another address ignored");
    t_arp(f, MAC, PEER, 2, PEER_IP, MAC, IP);
    CHECK(!deliver(f, 60), "ARP reply never answered");
    t_arp(f, T_BCAST, MAC, 1, IP, NULL, IP);
    CHECK(!deliver(f, 60), "our own announce echoed back is ignored");
    t_arp(f, T_BCAST, PEER, 1, PEER_IP, NULL, IP);
    f[18] = 8;   // hardware size wrong
    CHECK(!deliver(f, 60), "ARP with a bad hardware size dropped");
    t_arp(f, T_BCAST, PEER, 1, PEER_IP, NULL, IP);
    CHECK(!deliver(f, 30), "short ARP dropped");
    N.ip = 0;
    t_arp(f, T_BCAST, PEER, 1, PEER_IP, NULL, IP);
    CHECK(!deliver(f, 60), "no ARP reply while unconfigured");
}

static void check_echo_reply(const uint8_t *req, uint16_t plen, const char *what) {
    const uint8_t *ip = out + 14, *ic = out + 34;
    CHECK(out_len == (42u + plen < 60u ? 60u : 42u + plen), "%s: reply length %u", what, out_len);
    CHECK(memcmp(out, PEER, 6) == 0 && memcmp(out + 6, MAC, 6) == 0 && t_get16(out + 12) == 0x0800,
          "%s: Ethernet addresses swapped", what);
    CHECK(ip[0] == 0x45 && ip[8] == 64 && ip[9] == 1 && t_get16(ip + 6) == 0x4000 && t_csum(ip, 20, 0) == 0,
          "%s: IP header 20 bytes, TTL 64, DF, checksum valid", what);
    CHECK(t_get32(ip + 12) == IP && t_get32(ip + 16) == PEER_IP && t_get16(ip + 2) == 28 + plen,
          "%s: addresses swapped, total length", what);
    CHECK(ic[0] == 0 && ic[1] == 0 && t_csum(ic, 8u + plen, 0) == 0, "%s: echo reply, ICMP checksum", what);
    CHECK(memcmp(ic + 4, req, 4u + plen) == 0, "%s: id, sequence and payload copied", what);
}

static void test_icmp(void) {
    setup();
    uint8_t f[700];
    uint16_t n = t_echo(f, MAC, PEER, PEER_IP, IP, 0x77, 1, 56);
    CHECK(deliver(f, n), "echo request answered");
    check_echo_reply(f + 38, 56, "ping 56");
    n = t_echo(f, MAC, PEER, PEER_IP, IP, 0x77, 2, 0);
    CHECK(deliver(f, n), "empty echo answered");
    check_echo_reply(f + 38, 0, "ping 0");
    uint16_t big = (uint16_t)(RADIO_ETH_MAX - 42);
    n = t_echo(f, MAC, PEER, PEER_IP, IP, 0x77, 3, big);
    CHECK(deliver(f, n), "echo filling the buffer answered");
    check_echo_reply(f + 38, big, "ping max");
    uint32_t o0 = N.st.oversize;
    n = t_echo(f, MAC, PEER, PEER_IP, IP, 0x77, 4, (uint16_t)(big + 1));
    CHECK(!deliver(f, n) && N.st.oversize == o0 + 1, "echo one byte past the buffer: oversize, no reply");
    CHECK(N.st.echoes == 3, "echoes counted (%u)", N.st.echoes);

    // IP options: the reply goes out with a 20-byte header and the same ICMP bytes.
    uint8_t g[200];
    t_eth(g, MAC, PEER, 0x0800);
    uint8_t *ic = g + 14 + 24;
    memset(ic, 0, 8);
    ic[0] = 8;
    t_put16(ic + 4, 9);
    for (int i = 0; i < 32; i++) ic[8 + i] = (uint8_t)i;
    t_put16(ic + 2, t_csum(ic, 40, 0));
    t_ipv4(g, 6, 24 + 40, 1, PEER_IP, IP, 0);
    uint8_t req[44];
    memcpy(req, ic + 4, 36);
    CHECK(deliver(g, 14 + 24 + 40), "echo with IP options answered");
    check_echo_reply(req, 32, "ping with options");

    // Refusals.
    struct { const char *what; uint16_t frag; uint32_t dst, src; int corrupt; } bad[] = {
        { "more-fragments set", 0x2000, 0, 0, 0 }, { "fragment offset", 0x0001, 0, 0, 0 },
        { "to broadcast", 0, 0xFFFFFFFFu, 0, 0 }, { "to the subnet broadcast", 0, t_ip(192, 168, 1, 255), 0, 0 },
        { "to another host", 0, t_ip(192, 168, 1, 33), 0, 0 }, { "from broadcast", 0, 0, 0xFFFFFFFFu, 0 },
        { "from the subnet broadcast", 0, 0, t_ip(192, 168, 1, 255), 0 }, { "from 0.0.0.0", 0, 0, 1, 0 },
        { "from multicast", 0, 0, t_ip(224, 0, 0, 1), 0 }, { "bad ICMP checksum", 0, 0, 0, 1 },
        { "bad IP checksum", 0, 0, 0, 2 }, { "version 6", 0, 0, 0, 3 }, { "header length 4 words", 0, 0, 0, 4 },
        { "total length past the frame", 0, 0, 0, 5 }, { "total length under the header", 0, 0, 0, 6 },
        { "echo reply type", 0, 0, 0, 7 }, { "code 1", 0, 0, 0, 8 }, { "frame cut in the IP header", 0, 0, 0, 9 },
    };
    for (unsigned k = 0; k < sizeof bad / sizeof bad[0]; k++) {
        uint32_t src = bad[k].src == 1 ? 0 : bad[k].src ? bad[k].src : PEER_IP;
        n = t_echo(f, bad[k].dst == 0xFFFFFFFFu ? T_BCAST : MAC, PEER, src, bad[k].dst ? bad[k].dst : IP, 1, 1, 24);
        uint8_t *ip = f + 14;
        if (bad[k].frag) {
            t_put16(ip + 6, bad[k].frag);
            ip[10] = ip[11] = 0;
            t_put16(ip + 10, t_csum(ip, 20, 0));
        }
        switch (bad[k].corrupt) {
        case 1: f[34 + 9] ^= 1; break;
        case 2: ip[10] ^= 1; break;
        case 3: ip[0] = 0x65; break;
        case 4: ip[0] = 0x44; break;
        case 5: t_put16(ip + 2, (uint16_t)(n - 14 + 1)); ip[10] = ip[11] = 0; t_put16(ip + 10, t_csum(ip, 20, 0)); break;
        case 6: t_put16(ip + 2, 19); ip[10] = ip[11] = 0; t_put16(ip + 10, t_csum(ip, 20, 0)); break;
        case 7: f[34] = 0; break;
        case 8: f[35] = 1; break;
        case 9: n = 30; break;
        default: break;
        }
        uint32_t d0 = N.st.dropped;
        CHECK(!deliver(f, n) && N.st.dropped == d0 + 1, "no reply, dropped: %s", bad[k].what);
    }
    // Ethernet padding past the IP length is ignored.
    n = t_echo(f, MAC, PEER, PEER_IP, IP, 5, 5, 4);
    memset(f + n, 0xA5, 60 - n);
    CHECK(deliver(f, 60), "padded short frame: IP length trusted");
    check_echo_reply(f + 38, 4, "padded ping");
}

static void test_filter_and_udp(void) {
    setup();
    uint8_t f[700];
    uint16_t n = t_echo(f, MAC, PEER, PEER_IP, IP, 1, 1, 8);
    t_put16(f + 12, 0x86DD);
    CHECK(!net_eth_filter(&N, f, 14, n), "IPv6 filtered at the header");
    t_eth(f, OTHER, PEER, 0x0800);
    CHECK(!net_eth_filter(&N, f, 14, n), "another host's unicast filtered");
    static const uint8_t mc[6] = { 0x01, 0x00, 0x5E, 0x00, 0x00, 0xFB };
    t_eth(f, mc, PEER, 0x0800);
    CHECK(!net_eth_filter(&N, f, 14, n), "multicast filtered (no group joined in this phase)");
    t_eth(f, MAC, PEER, 0x0800);
    CHECK(net_eth_filter(&N, f, 14, n) && net_eth_filter(&N, f, 5, n), "ours passes; under 14 bytes passes");
    N.link = false;
    CHECK(!net_eth_filter(&N, f, 14, n), "nothing passes with the link down");
    N.link = true;

    // UDP to a closed port: dropped silently, no port unreachable.
    for (int i = 0; i < 20; i++) f[42 + i] = (uint8_t)i;
    n = t_udp(f, MAC, PEER, PEER_IP, IP, 5000, 9999, 20);
    uint32_t d0 = N.st.dropped;
    CHECK(!deliver(f, n) && N.st.dropped == d0 + 1, "UDP to a closed port dropped, nothing sent");
    // Cut UDP that is not a DHCP reply counts as oversize.
    uint8_t big[1000];
    memset(big + 42, 0x5A, 900);
    n = t_udp(big, MAC, PEER, PEER_IP, IP, 5000, 9999, 900);
    uint32_t o0 = N.st.oversize;
    CHECK(!deliver(big, n) && N.st.oversize == o0 + 1, "cut UDP datagram counted oversize");
    // A DHCP reply with a bad UDP checksum never reaches the client (xid check would also drop it).
    N.dhcp.state = DHCP_SELECTING;
    N.ip = 0;
    uint8_t *m = f + 42;
    uint16_t o = t_dhcp_reply(m, N.dhcp.xid, MAC, t_ip(192, 168, 1, 50));
    o = t_opt(m, o, 53, 1, 2);
    o = t_opt(m, o, 54, 4, t_ip(192, 168, 1, 1));
    m[o++] = 255;
    n = t_udp(f, T_BCAST, PEER, t_ip(192, 168, 1, 1), 0xFFFFFFFFu, 67, 68, o);
    f[40] ^= 0x10;
    deliver(f, n);
    CHECK(N.dhcp.state == DHCP_SELECTING, "bad UDP checksum: OFFER ignored");
    f[40] ^= 0x10;
    deliver(f, n);
    CHECK(N.dhcp.state == DHCP_REQUESTING && N.dhcp.addr == t_ip(192, 168, 1, 50), "good checksum: OFFER taken");
    // Zero UDP checksum is legal.
    N.dhcp.state = DHCP_SELECTING;
    f[40] = f[41] = 0;
    deliver(f, n);
    CHECK(N.dhcp.state == DHCP_REQUESTING, "zero UDP checksum accepted");
    // Unconfigured, only UDP is looked at: no echo replies.
    N.dhcp.state = DHCP_SELECTING;
    n = t_echo(f, MAC, PEER, PEER_IP, IP, 1, 1, 8);
    CHECK(!deliver(f, n), "no echo reply while unconfigured");
}

// The upper-layer UDP hook (Phase 4 control): bound address only, never a cut datagram.
static NetUdpRx hook_rx;
static int hook_calls;
static uint8_t hook_first;
static bool hook(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    (void)ctx; (void)n; (void)s;
    hook_calls++;
    hook_rx = *u;
    hook_first = u->len ? u->data[0] : 0;
    return u->dport == 43715;
}

static void test_udp_hook(void) {
    setup();
    N.on_udp = hook;
    uint8_t f[1000];
    for (int i = 0; i < 30; i++) f[42 + i] = (uint8_t)(0xA0 + i);
    uint16_t n = t_udp(f, MAC, PEER, PEER_IP, IP, 5000, 43715, 30);
    uint32_t d0 = N.st.dropped;
    hook_calls = 0;
    deliver(f, n);
    CHECK(hook_calls == 1 && hook_rx.src == PEER_IP && hook_rx.dst == IP && hook_rx.sport == 5000 &&
          hook_rx.dport == 43715 && hook_rx.len == 30 && hook_first == 0xA0 && !hook_rx.bcast &&
          memcmp(hook_rx.smac, PEER, 6) == 0 && N.st.dropped == d0, "unicast datagram handed up and taken");
    n = t_udp(f, MAC, PEER, PEER_IP, IP, 5000, 9999, 30);
    deliver(f, n);
    CHECK(hook_calls == 2 && N.st.dropped == d0 + 1, "refused by the hook: counted dropped");
    n = t_udp(f, T_BCAST, PEER, PEER_IP, 0xFFFFFFFFu, 5000, 43715, 30);
    deliver(f, n);
    CHECK(hook_calls == 3 && hook_rx.bcast, "broadcast flagged");
    memset(f + 42, 0x5A, 900);
    n = t_udp(f, MAC, PEER, PEER_IP, IP, 5000, 43715, 900);
    deliver(f, n);
    CHECK(hook_calls == 3, "cut datagram never handed up");
    N.ip = 0;
    n = t_udp(f, MAC, PEER, PEER_IP, IP, 5000, 43715, 30);
    deliver(f, n);
    CHECK(hook_calls == 3, "no address held: not handed up");
    N.on_udp = NULL;
}

// Our UDP sender: checksums valid, and a computed zero goes out as 0xFFFF.
static void test_udp_send(void) {
    setup();
    bool saw_ffff = false;
    for (uint32_t v = 0; v < 65536 && !saw_ffff; v++) {
        uint8_t *eth = radio_eth_tx_buf(&S);
        CHECK(eth != NULL, "buffer free");
        if (!eth) return;
        t_put16(eth + NET_UDP_OFF, (uint16_t)v);
        t_put16(eth + NET_UDP_OFF + 2, 0x1234);
        int r = net_udp_send(&N, &S, PEER, IP, PEER_IP, 4000, 4001, 4);
        if (r != RADIO_OK || !t_udp_valid(eth, 46)) {
            CHECK(0, "UDP send %u valid (r %d)", v, r);
            return;
        }
        saw_ffff = t_get16(eth + 40) == 0xFFFF;
        S.tx_eth_len = 0;
    }
    CHECK(saw_ffff, "a zero UDP checksum is sent as 0xFFFF");
    uint8_t *eth = radio_eth_tx_buf(&S);
    CHECK(net_udp_send(&N, &S, PEER, IP, PEER_IP, 1, 2, (uint16_t)(RADIO_ETH_MAX - NET_UDP_OFF + 1)) == RADIO_ERR_ARG,
          "a datagram past the buffer is refused");
    CHECK(net_udp_send(&N, &S, NULL, IP, PEER_IP, 1, 2, 0) == RADIO_OK && memcmp(eth, T_BCAST, 6) == 0 &&
          S.tx_eth_len == RADIO_ETH_OFF + 60, "NULL MAC broadcasts; padded to 60");
    CHECK(radio_eth_tx_buf(&S) == NULL && net_arp_request(&N, &S, 0, IP) == RADIO_ERR_BUSY,
          "one frame at a time: the buffer is held until sent");
}

// Random and mutated frames. Nothing may crash, and every reply must be well formed.
static void fuzz(unsigned long count) {
    setup();
    uint8_t tpl[6][700];
    uint16_t tl[6];
    tl[0] = t_arp(tpl[0], T_BCAST, PEER, 1, PEER_IP, NULL, IP);
    tl[1] = t_echo(tpl[1], MAC, PEER, PEER_IP, IP, 1, 1, 56);
    uint8_t *m = tpl[2] + 42;
    uint16_t o = t_dhcp_reply(m, 0x01020304u, MAC, t_ip(192, 168, 1, 50));
    o = t_opt(m, o, 53, 1, 2);
    o = t_opt(m, o, 54, 4, t_ip(192, 168, 1, 1));
    o = t_opt(m, o, 51, 4, 3600);
    o = t_opt(m, o, 1, 4, 0xFFFFFF00u);
    m[o++] = 255;
    tl[2] = t_udp(tpl[2], T_BCAST, PEER, t_ip(192, 168, 1, 1), 0xFFFFFFFFu, 67, 68, o);
    memcpy(tpl[3], tpl[2], tl[2]);
    tpl[3][42 + 242] = 5;   // the same as an ACK
    t_put16(tpl[3] + 40, 0);
    tl[3] = tl[2];
    tl[4] = t_udp(tpl[4], MAC, PEER, PEER_IP, IP, 1, 9, 100);
    tl[5] = t_arp(tpl[5], T_BCAST, OTHER, 2, t_ip(192, 168, 1, 50), NULL, 0);
    uint8_t f[RADIO_ETH_MAX + 400];
    unsigned long replies = 0, bad = 0;
    srand(12345);
    for (unsigned long i = 0; i < count; i++) {
        if ((i & 0xFFFF) == 0) {
            // Walk the client through states so the DHCP and probe paths see fuzz too.
            static const uint8_t st[] = { DHCP_SELECTING, DHCP_REQUESTING, DHCP_PROBING, DHCP_BOUND, DHCP_RENEWING };
            N.dhcp.state = st[(i >> 16) % 5];
            N.dhcp.xid = 0x01020304u;
            N.dhcp.addr = t_ip(192, 168, 1, 50);
            N.ip = N.dhcp.state == DHCP_BOUND ? IP : 0;
        }
        uint16_t n;
        int k = rand() % 8;
        if (k >= 6) {
            n = (uint16_t)(rand() % (int)sizeof f);
            for (uint16_t j = 0; j < n; j++) f[j] = (uint8_t)rand();
            if (rand() & 1) memcpy(f, rand() & 1 ? MAC : T_BCAST, 6);
            if (rand() & 1) t_put16(f + 12, rand() & 1 ? 0x0800 : 0x0806);
        } else {
            n = tl[k];
            memcpy(f, tpl[k], n);
            int flips = 1 + rand() % 4;
            for (int j = 0; j < flips; j++) f[rand() % n] ^= (uint8_t)(1u << (rand() % 8));
            if (rand() % 4 == 0) n = (uint16_t)(rand() % (n + 1));
            if (rand() % 8 == 0) n = (uint16_t)(n + rand() % 400);   // claim a longer, cut frame
        }
        uint16_t have = n < RADIO_ETH_MAX ? n : (uint16_t)RADIO_ETH_MAX;
        // Bytes past what was "received" are stale buffer contents in the firmware: poison them.
        memset(radio_pkt + RADIO_ETH_OFF + have, 0xEE, RADIO_ETH_MAX - have);
        if (deliver(f, n)) {
            replies++;
            const uint8_t *ip = out + 14;
            bool ok = out_len >= 60 && out_len <= RADIO_ETH_MAX && memcmp(out + 6, MAC, 6) == 0;
            if (ok && t_get16(out + 12) == 0x0800)
                ok = ip[0] == 0x45 && t_csum(ip, 20, 0) == 0 && t_get16(ip + 2) + 14u <= out_len &&
                     (ip[9] != 1 || t_csum(out + 34, t_get16(ip + 2) - 20u, 0) == 0);
            if (!ok && bad++ < 5) printf("fuzz: malformed reply at frame %lu\n", i);
        }
        N.dhcp.state = N.dhcp.state == DHCP_DECLINED ? DHCP_PROBING : N.dhcp.state;
    }
    CHECK(bad == 0, "fuzz: %lu malformed replies", bad);
    printf("fuzz: %lu frames, %lu replies, dropped %u, oversize %u\n", count, replies, N.st.dropped, N.st.oversize);
}

int main(int argc, char **argv) {
    unsigned long count = argc > 1 ? strtoul(argv[1], NULL, 0) : 1000000ul;
    test_checksums();
    test_arp();
    test_icmp();
    test_filter_and_udp();
    test_udp_send();
    test_udp_hook();
    fuzz(count);
    fake_free(&F);
    return test_summary("net_ip_test");
}
