/*
 * radio_big_test.c: the large-frame receive path (radio_svc_lend_big, airplay_plan.md section 3,
 * option B) end to end on the fake radio: sizes 640 to 1,514 B, lend and withdraw, floods from
 * the wrong address, link loss and radio restart while a frame is held or still being read.
 */
#define NET_DHCP_TEST_NO_MAIN
#include "net_dhcp_test.c"

#define SINK_PORT 9u
#define BIG_CAP   1536u
static _Alignas(4) uint8_t g_big[BIG_CAP];
static const uint8_t WRONG[6] = { 0x02, 0x00, 0x00, 0x99, 0x88, 0x77 };

// The consumer: datagrams for SINK_PORT from the peer, as the RTP consumer filters them.
static struct {
    uint32_t got, wrong_src, other_port, bytes, bad_data;
    uint16_t last_len;
    uint32_t peer;
} K;

static bool k_media;   // the consumer marks its datagrams as a running stream's

static bool k_udp(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    (void)ctx, (void)n;
    if (u->dport != SINK_PORT) {
        K.other_port++;
        return false;
    }
    if (K.peer && u->src != K.peer) {
        K.wrong_src++;
        return true;
    }
    // Payload byte i is (seq + i * 13): the sender wrote it so, so any shift or cut shows.
    uint32_t seq = u->len >= 4 ? t_get32(u->data) : 0;
    for (uint16_t i = 4; i < u->len; i++)
        if (u->data[i] != (uint8_t)(seq + i * 13u)) {
            K.bad_data++;
            break;
        }
    K.got++;
    K.bytes += u->len;
    K.last_len = u->len;
    if (k_media) s->media = true;
    return true;
}

static uint16_t big_udp(uint8_t *f, const uint8_t dmac[6], uint32_t src, uint32_t dst, uint16_t dport,
                        uint32_t seq, uint16_t plen) {
    uint8_t *p = f + 42;
    t_put32(p, seq);
    for (uint16_t i = 4; i < plen; i++) p[i] = (uint8_t)(seq + i * 13u);
    return t_udp(f, dmac, PEER, src, dst, 5000, dport, plen);
}

static void ready(void) {
    srv_default();
    join();
    CHECK(until_dhcp(DHCP_BOUND, 2e6), "setup: leased");
    run_us(2.2e6);
    memset(&K, 0, sizeof K);
    RB.net.on_big_udp = k_udp;
    RB.net.big_ctx = NULL;
}

static bool drain(double limit_us) {
    double t0 = F.now;
    while ((fake_queue_len(&F) || RB.svc.rx_phase != RADIO_RX_IDLE || RB.svc.big_held || RB.svc.rx_held) &&
           F.now - t0 < limit_us)
        up_pass();
    up_pass();
    return fake_queue_len(&F) == 0;
}

static void test_no_lend(void) {
    ready();
    static uint8_t f[1600];
    uint32_t ov = RB.net.st.oversize;
    fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, 1, 1200));
    drain(20e3);
    CHECK(K.got == 0 && RB.net.st.oversize == ov + 1, "no lend: a large datagram is cut and dropped as before");
    CHECK(F.violations == 0, "no lend: no violations (%s)", F.first_violation);
}

static void test_sizes(void) {
    ready();
    radio_svc_lend_big(&RB.svc, g_big, sizeof g_big);
    CHECK(RB.svc.big_buf == g_big && RB.svc.big_cap == BIG_CAP, "lent");
    static uint8_t f[1600];
    uint32_t seq = 100, small = 0, big = 0, ov = RB.net.st.oversize;
    // SDPCM length = 18 + Ethernet; 580 B of payload is the last frame that fits radio_pkt.
    for (uint16_t plen = 560; plen <= 1472; plen = (uint16_t)(plen + (plen < 600 ? 1 : 37))) {
        uint32_t g0 = K.got;
        fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, seq++, plen));
        drain(20e3);
        if (plen <= 580) {
            small++;
            CHECK(K.got == g0, "payload %u: small frame stays on the 640 B path (not offered as large)", plen);
        } else {
            big++;
            CHECK(K.got == g0 + 1 && K.last_len == plen, "payload %u: delivered whole (got %u, len %u)", plen,
                  K.got - g0, K.last_len);
        }
    }
    fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, seq++, 1472));
    drain(20e3);
    CHECK(K.last_len == 1472 && K.bad_data == 0, "1,472 B payload (1,514 B frame) intact, no byte wrong");
    CHECK(RB.net.st.oversize == ov, "nothing cut while lent");
    printf("sizes: %u on the 640 B path, %u large, %u delivered, worst radio_boot_poll %.1f us\n", small, big + 1,
           K.got, g_worst_up);
    // Pings and the control path still work between large frames.
    uint32_t e0 = RB.net.st.echoes;
    for (int i = 0; i < 50; i++) {
        uint16_t n = t_echo(f, RB.mac, PEER, PEER_IP, LEASE_IP, 9, (uint16_t)i, 56);
        fake_queue_eth(&F, f, n);
        fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, seq++, 1400));
        drain(20e3);
    }
    CHECK(RB.net.st.echoes == e0 + 50, "pings answered between large frames (%u of 50)", RB.net.st.echoes - e0);
    CHECK(K.bad_data == 0, "large frames intact when interleaved with pings");
    // A frame longer than the lent buffer is cut and dropped, as with no buffer.
    radio_svc_lend_big(&RB.svc, g_big, 1024);
    uint32_t g0 = K.got;
    ov = RB.net.st.oversize;
    fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, seq++, 1200));
    drain(20e3);
    CHECK(K.got == g0 && RB.net.st.oversize == ov + 1, "frame over the lent capacity cut and dropped");
    fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, seq++, 900));
    drain(20e3);
    CHECK(K.got == g0 + 1, "a frame inside the smaller capacity still delivered");
    // Misaligned or tiny buffers are refused.
    radio_svc_lend_big(&RB.svc, g_big + 2, 1500);
    CHECK(RB.svc.big_buf == NULL, "misaligned buffer refused");
    radio_svc_lend_big(&RB.svc, g_big, 512);
    CHECK(RB.svc.big_buf == NULL, "buffer under the packet size refused");
    CHECK(F.violations == 0 && RB.bt.state == BT_STATE_READY, "sizes: no violations (%s)", F.first_violation);
}

static void test_wrong_address_flood(void) {
    ready();
    radio_svc_lend_big(&RB.svc, g_big, sizeof g_big);
    K.peer = PEER_IP;
    static uint8_t f[1600];
    uint32_t seq = 1, good = 0, e0 = RB.net.st.echoes;
    uint32_t d0 = RB.net.st.dropped;
    double t0 = F.now;
    memset(g_big, 0xEE, sizeof g_big);
    // Other MACs are filtered on the header peek and never read into the buffer.
    for (int i = 0; i < 200; i++) fake_queue_eth(&F, f, big_udp(f, WRONG, PEER_IP, LEASE_IP, SINK_PORT, 7, 1400));
    drain(2e6);
    bool untouched = true;
    for (unsigned i = 0; i < sizeof g_big; i++) untouched = untouched && g_big[i] == 0xEE;
    CHECK(untouched && K.got == 0, "200 large frames to another MAC: buffer untouched, nothing offered");
    for (int i = 0; i < 2000; i++) {
        int kind = i % 5;
        uint16_t n;
        if (kind == 0) n = big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, seq++, 1300), good++;
        else if (kind == 1) n = big_udp(f, RB.mac, t_ip(192, 168, 1, 66), LEASE_IP, SINK_PORT, 9, 1300);
        else if (kind == 2) n = big_udp(f, RB.mac, PEER_IP, t_ip(192, 168, 1, 99), SINK_PORT, 9, 1300);
        else if (kind == 3) n = big_udp(f, RB.mac, PEER_IP, LEASE_IP, 6000, 9, 1300);
        else {
            n = big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, 9, 1300);
            f[60] ^= 0x40;   // payload corrupted after the checksum: dropped by the UDP check
        }
        fake_queue_eth(&F, f, n);
        if (i % 10 == 0) {
            uint16_t m = t_echo(f, RB.mac, PEER, PEER_IP, LEASE_IP, 4, (uint16_t)i, 56);
            fake_queue_eth(&F, f, m);
        }
        for (int p = 0; p < 4; p++) up_pass();
    }
    drain(5e6);
    printf("wrong-address flood: %u good, %u wrong source, %u other port, %u dropped by IP or UDP, %u echoes, "
           "%.2f s, worst radio_boot_poll %.1f us\n", K.got, K.wrong_src, K.other_port,
           RB.net.st.dropped - d0, RB.net.st.echoes - e0, (F.now - t0) / 1e6, g_worst_up);
    CHECK(K.got == good && K.bad_data == 0, "every frame from the peer delivered intact (%u of %u)", K.got, good);
    CHECK(K.wrong_src == 400 && K.other_port == 400, "wrong source and wrong port seen by the consumer, counted");
    CHECK(RB.net.st.echoes - e0 == 200, "pings answered through the flood (%u of 200)", RB.net.st.echoes - e0);
    CHECK(RB.wifi.state == WIFI_ST_JOINED && RB.net.ip == LEASE_IP && F.violations == 0,
          "flood: link and lease kept, no violations (%s)", F.first_violation);
}

static void test_withdraw_and_link_loss(void) {
    ready();
    radio_svc_lend_big(&RB.svc, g_big, sizeof g_big);
    static uint8_t f[1600];
    // Held one pass, then withdrawn before delivery: never offered.
    fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, 1, 1400));
    double t0 = F.now;
    while (!RB.svc.big_held && F.now - t0 < 20e3) up_pass();
    CHECK(RB.svc.big_held, "frame held after the read");
    CHECK(radio_pkt_free(&RB.svc) && !radio_boot_idle(&RB), "held large frame: radio_pkt free, radio not idle");
    radio_svc_take_big(&RB.svc);
    drain(20e3);
    CHECK(!RB.svc.big_held && RB.svc.big_buf == NULL && K.got == 0, "withdrawn while held: never offered");
    // Withdrawn mid-read: the DMA stops, the radio drops the frame, the bus stays healthy.
    radio_svc_lend_big(&RB.svc, g_big, sizeof g_big);
    fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, 2, 1400));
    t0 = F.now;
    while (!(RB.svc.rx_phase == RADIO_RX_BODY && RB.svc.rx_kind == 4) && F.now - t0 < 20e3) up_pass();
    bool mid = RB.svc.rx_phase == RADIO_RX_BODY;
    uint32_t ab = F.aborts;
    radio_svc_take_big(&RB.svc);
    CHECK(mid && RB.svc.rx_phase == RADIO_RX_IDLE && F.aborts == ab + 1, "withdrawn mid-read: transfer aborted");
    memset(g_big, 0x55, sizeof g_big);
    drain(20e3);
    bool untouched = true;
    for (unsigned i = 0; i < sizeof g_big; i++) untouched = untouched && g_big[i] == 0x55;
    CHECK(untouched && K.got == 0, "nothing written to the buffer after the withdraw");
    uint32_t e0 = RB.net.st.echoes;
    uint16_t n = t_echo(f, RB.mac, PEER, PEER_IP, LEASE_IP, 5, 1, 56);
    fake_queue_eth(&F, f, n);
    drain(20e3);
    CHECK(RB.net.st.echoes == e0 + 1, "ping answered after the aborted read");
    radio_svc_lend_big(&RB.svc, g_big, sizeof g_big);
    fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, 3, 1400));
    drain(20e3);
    CHECK(K.got == 1 && K.bad_data == 0, "lent again: delivered");
    // Link loss while a frame is held: the lend goes with the link, nothing stale is offered.
    fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, 4, 1400));
    t0 = F.now;
    while (!RB.svc.big_held && F.now - t0 < 20e3) up_pass();
    fake_queue_event_ex(&F, E_LINK, 0, 0, 0);
    t0 = F.now;
    while (RB.net.link && F.now - t0 < 1e6) up_pass();
    up_pass();
    CHECK(!RB.net.link && RB.svc.big_buf == NULL && !RB.svc.big_held, "link loss: lend withdrawn");
    CHECK(K.got == 1 || K.got == 2, "link loss: at most the frame read before it offered (%u)", K.got);
    // Radio restart while lent.
    radio_svc_lend_big(&RB.svc, g_big, sizeof g_big);
    radio_boot_restart(&RB, false);
    CHECK(RB.svc.big_buf == NULL && RB.svc.on_big != NULL, "radio restart: lend withdrawn, route kept");
    CHECK(F.violations == 0, "withdraw: no violations (%s)", F.first_violation);
}

// A full-rate stream (125 frames/s of 1,472 B) for 10 s with the LED ioctl running.
static void test_stream(void) {
    ready();
    radio_svc_lend_big(&RB.svc, g_big, sizeof g_big);
    static uint8_t f[1600];
    g_worst_up = 0;
    double t0 = F.now, next = F.now;
    uint32_t seq = 0, ioctl0 = RB.svc.stats.ioctl_timeouts;
    while (F.now - t0 < 10e6) {
        if (F.now >= next) {
            fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, seq++, 1472));
            next += 8000.0;
        }
        if (seq % 125 == 0 && radio_ioctl_idle(&RB.svc)) radio_iovar_set(&RB.svc, "gpioout", "\1\0\0\0\1\0\0\0", 8);
        up_pass();
        uint16_t l;
        int32_t st;
        if (!radio_ioctl_idle(&RB.svc)) radio_ioctl_poll(&RB.svc, &l, &st);
    }
    drain(50e3);
    printf("stream: %u sent, %u delivered in 10 s, worst radio_boot_poll %.1f us\n", seq, K.got, g_worst_up);
    CHECK(K.got == seq && K.bad_data == 0, "stream: zero lost at 125 frames/s (%u of %u)", K.got, seq);
    CHECK(RB.svc.stats.ioctl_timeouts == ioctl0, "stream: ioctls unaffected");
    CHECK(F.violations == 0, "stream: no violations (%s)", F.first_violation);
}

#define LOOP_US 25.0   // a main-loop pass while Wi-Fi audio streams

// A VBAN-sized stream through wireless_tick()'s rule, at the real 19.2 Mbit/s read clock: no poll while a body
// is on the wire, the body collected as soon as it is in, and no pass forced after a media frame.
static void test_body_wait(void) {
    ready();
    radio_svc_lend_big(&RB.svc, g_big, sizeof g_big);
    static uint8_t f[1600];
    double sck = F.sck_mhz;
    F.sck_mhz = 19.2;
    k_media = true;
    uint32_t seq = 0, due = fake_ops.now_us(&F), body_polls = 0, bodies = 0, follows = 0, late = 0;
    double next = F.now, t0 = F.now;
    uint8_t handed = RB.svc.handed;
    while (F.now - t0 < 2e6) {
        if (F.now >= next) {
            fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, seq++, 1052));
            next += 5333.0;
        }
        uint32_t now = fake_ops.now_us(&F);
        const RadioBus *b = &RB.bus;
        bool go = b->wait_us ? (uint16_t)(now - b->wait_t0) >= b->wait_us
                             : (int32_t)(now - due) >= 0 || fake_ops.irq_line(&F);
        if (go) {
            bool body = RB.svc.rx_phase == RADIO_RX_BODY;
            if (body && (uint16_t)(now - b->wait_t0) > b->wait_us + 3u * (uint32_t)LOOP_US) late++;
            follows += radio_boot_up_pass(&RB, false);
            due = radio_boot_poll_due(&RB, fake_ops.now_us(&F), 5000u);
            body_polls += body;
            bodies += !body && RB.svc.rx_phase == RADIO_RX_BODY;
            CHECK(RB.svc.rx_phase == RADIO_RX_BODY || !RB.bus.wait_us || RB.bus.lease, "body wait: cleared with the body");
        }
        fake_advance(&F, LOOP_US);
    }
    drain(50e3);
    CHECK(K.got == seq && K.bad_data == 0 && seq > 370u, "body wait: every frame whole (%u of %u)", K.got, seq);
    CHECK(bodies >= seq - 1u && body_polls <= bodies * 2u && !late, "body wait: %u polls for %u bodies, %u late", body_polls,
          bodies, late);
    CHECK(follows <= 4u, "body wait: %u passes forced by %u media frames", follows, seq);   // link query answers

    // The same datagram outside a running stream is handed up as any other frame.
    k_media = false;
    handed = RB.svc.handed;
    fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, seq++, 1052));
    CHECK(drain(50e3) && RB.svc.handed != handed && K.got == seq, "body wait: not media, handed up");

    // Withdrawn mid-read, and a power cycle mid-read: no wait may outlive its transfer.
    for (int k = 0; k < 2; k++) {
        fake_queue_eth(&F, f, big_udp(f, RB.mac, PEER_IP, LEASE_IP, SINK_PORT, seq++, 1052));
        for (int n = 0; n < 2000 && RB.svc.rx_phase != RADIO_RX_BODY; n++) up_pass();
        CHECK(RB.bus.wait_us > 300u, "body wait: %u us set", RB.bus.wait_us);
        if (k == 0) radio_svc_take_big(&RB.svc);
        else radio_boot_restart(&RB, false);
        CHECK(RB.bus.wait_us == 0, "body wait: cleared by %s", k ? "a restart" : "a withdraw");
        if (k == 0) radio_svc_lend_big(&RB.svc, g_big, sizeof g_big);
    }
    CHECK(F.violations == 0, "body wait: no violations (%s)", F.first_violation);
    F.sck_mhz = sck;
}

int main(void) {
    make_synthetic();
    make_synthetic_bt();
    RadioBlobs syn = { syn_fw, syn_fw_len, syn_clm, syn_clm_len, syn_nvram, syn_nvram_len, syn_bt, syn_bt_len };
    g_blobs = syn;
    test_no_lend();
    test_sizes();
    test_wrong_address_flood();
    test_withdraw_and_link_loss();
    test_stream();
    test_body_wait();
    fake_free(&F);
    free(syn_fw);
    free(syn_clm);
    free(syn_nvram);
    return test_summary("radio_big_test");
}
