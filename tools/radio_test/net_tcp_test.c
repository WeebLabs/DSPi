/*
 * net_tcp_test.c: the minimal TCP (net_tcp.c) driven through net_ip.c as radio_svc would,
 * one peer simulated by hand, plus a fuzz loop.
 *   net_tcp_test [fuzz segments]   (default 300,000)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fake_radio.h"
#include "net_ip.h"
#include "net_tcp.h"
#include "net_test_util.h"
#include "test_util.h"

static FakeRadio F;
static RadioBus B;
static RadioSvc S;
static NetIf N;
static NetTcp T;

static const uint8_t MAC[6] = { 0x2C, 0xCF, 0x67, 0x9F, 0xA7, 0xE8 };
static const uint8_t PEER[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
static uint32_t IP, PEER_IP;
#define PORT   5000u
#define PPORT  49152u

// ---- test app ----
static uint8_t app_rx[8192];
static uint16_t app_rxl, app_space = 4096;
static uint8_t app_tx[2048];
static int ev_open, ev_fin, ev_end, ev_end_why = -1, accepts;
static bool app_refuse, app_close_on_fin;

static bool a_accept(void *ctx, uint32_t ip, uint16_t port) {
    (void)ctx, (void)ip, (void)port;
    accepts++;
    return !app_refuse;
}
static uint16_t a_recv(void *ctx, NetTcp *t, const uint8_t *d, uint16_t n) {
    (void)ctx, (void)t;
    if (n > app_space) n = app_space;
    if (n > sizeof app_rx - app_rxl) n = (uint16_t)(sizeof app_rx - app_rxl);
    memcpy(app_rx + app_rxl, d, n);
    app_rxl = (uint16_t)(app_rxl + n);
    app_space = (uint16_t)(app_space - n);
    return n;
}
static uint16_t a_space(void *ctx) { (void)ctx; return app_space; }
static void a_event(void *ctx, NetTcp *t, uint8_t ev, uint8_t why) {
    (void)ctx;
    if (ev == TCP_EV_OPEN) ev_open++;
    if (ev == TCP_EV_PEER_FIN) {
        ev_fin++;
        if (app_close_on_fin) net_tcp_close(t);
    }
    if (ev == TCP_EV_END) {
        ev_end++;
        ev_end_why = why;
    }
}
static const NetTcpOps OPS = { a_accept, a_recv, a_space, a_event, NULL };

// ---- harness ----
static uint8_t out[RADIO_PKT_BYTES];
static uint16_t out_len;
static uint32_t now_us = 1000;

typedef struct {
    uint8_t fl;
    uint16_t sport, dport, wnd, dlen, mss;
    uint32_t seq, ack;
    const uint8_t *data;
} Seg;
static Seg o;   // the last segment we sent, parsed

static void set_now(uint32_t t) {
    now_us = t;
    F.now = t;
}

static void setup(void) {
    if (F.ram) fake_free(&F);
    fake_init(&F);
    radio_bus_init(&B, &fake_ops, &F);
    radio_svc_init(&S, &B);
    S.sdpcm.credit = 16;
    net_init(&N, MAC);
    IP = t_ip(192, 168, 1, 32);
    PEER_IP = t_ip(192, 168, 1, 29);
    N.link = true;
    N.ip = IP;
    N.dhcp.state = DHCP_BOUND;
    N.dhcp.step = DHCP_ANNOUNCES;
    N.dhcp.addr = IP;
    N.dhcp.mask = 0xFFFFFF00u;
    net_tcp_init(&T, &N);
    net_tcp_listen(&T, 0, PORT, &OPS, NULL, app_tx, sizeof app_tx);
    app_rxl = 0;
    app_space = 4096;
    ev_open = ev_fin = ev_end = accepts = 0;
    ev_end_why = -1;
    app_refuse = app_close_on_fin = false;
    set_now(1000);
}

// Parses and checks our frame in out. Returns false (and fails a check) when malformed.
static bool parse(void) {
    memset(&o, 0, sizeof o);
    const uint8_t *ip = out + 14;
    bool ok = out_len >= 54 && memcmp(out, PEER, 6) == 0 && memcmp(out + 6, MAC, 6) == 0 &&
              t_get16(out + 12) == 0x0800 && ip[0] == 0x45 && ip[9] == 6 && t_csum(ip, 20, 0) == 0 &&
              t_get32(ip + 12) == IP && t_get32(ip + 16) == PEER_IP;
    uint16_t tot = ok ? t_get16(ip + 2) : 0;
    ok = ok && tot >= 40 && tot + 14u <= out_len;
    const uint8_t *h = out + 34;
    uint16_t tl = (uint16_t)(tot - 20);
    ok = ok && t_csum(h, tl, t_pseudo(IP, PEER_IP, 6, tl)) == 0;
    uint16_t hl = ok ? (uint16_t)((h[12] >> 4) * 4) : 0;
    ok = ok && hl >= 20 && hl <= tl;
    CHECK(ok, "our segment is well formed (length %u)", out_len);
    if (!ok) return false;
    o.sport = t_get16(h);
    o.dport = t_get16(h + 2);
    o.seq = t_get32(h + 4);
    o.ack = t_get32(h + 8);
    o.fl = h[13];
    o.wnd = t_get16(h + 14);
    o.dlen = (uint16_t)(tl - hl);
    o.data = h + hl;
    if (hl == 24 && h[20] == 2 && h[21] == 4) o.mss = t_get16(h + 22);
    return true;
}

static bool capture(void) {
    out_len = 0;
    if (!S.tx_eth_len) return false;
    out_len = (uint16_t)(S.tx_eth_len - RADIO_ETH_OFF);
    memcpy(out, radio_pkt + RADIO_ETH_OFF, out_len);
    S.tx_eth_len = 0;
    return parse();
}

// Delivers a frame as radio_svc would. Returns true when a reply (an RST) was built in place.
static bool deliver(const uint8_t *frame, uint16_t len) {
    uint16_t have = len < RADIO_ETH_MAX ? len : (uint16_t)RADIO_ETH_MAX;
    S.tx_eth_len = 0;
    if (!net_eth_filter(&N, frame, have < 14 ? have : 14, len)) return false;
    memcpy(radio_pkt + RADIO_ETH_OFF, frame, have);
    net_eth_rx(&N, &S, radio_pkt + RADIO_ETH_OFF, have, len);
    return capture();
}

// One poll. Returns true when a segment went out (parsed into o).
static bool poll(void) {
    S.tx_eth_len = 0;
    net_tcp_poll(&T, &N, &S, now_us);
    return capture();
}

static uint8_t fr[RADIO_ETH_MAX + 64];
static uint16_t fr_len;

// Builds a peer segment in fr. mss 0: no option.
static uint16_t build(uint16_t sport, uint16_t dport, uint32_t seq, uint32_t ack, uint8_t fl, uint16_t wnd,
                      const uint8_t *d, uint16_t dlen, uint16_t mss) {
    t_eth(fr, MAC, PEER, 0x0800);
    uint8_t *h = fr + 34;
    uint16_t hl = mss ? 24 : 20;
    memset(h, 0, hl);
    t_put16(h, sport);
    t_put16(h + 2, dport);
    t_put32(h + 4, seq);
    t_put32(h + 8, ack);
    h[12] = (uint8_t)((hl / 4) << 4);
    h[13] = fl;
    t_put16(h + 14, wnd);
    if (mss) {
        h[20] = 2;
        h[21] = 4;
        t_put16(h + 22, mss);
    }
    if (dlen) memcpy(h + hl, d, dlen);
    uint16_t tl = (uint16_t)(hl + dlen);
    t_put16(h + 16, t_csum(h, tl, t_pseudo(PEER_IP, IP, 6, tl)));
    t_ipv4(fr, 5, (uint16_t)(20 + tl), 6, PEER_IP, IP, 0x4000);
    fr_len = (uint16_t)(34 + tl);
    return fr_len;
}

#define F_FIN 0x01
#define F_SYN 0x02
#define F_RST 0x04
#define F_PSH 0x08
#define F_ACK 0x10

// Peer state for the connection under test.
static uint32_t p_seq, p_ack;   // next peer sequence, what the peer acknowledges of ours

static bool send_p(uint8_t fl, const uint8_t *d, uint16_t n) {
    build(PPORT, PORT, p_seq, p_ack, fl, 65535, d, n, 0);
    return deliver(fr, fr_len);
}
static bool send_pw(uint8_t fl, uint16_t wnd, const uint8_t *d, uint16_t n) {
    build(PPORT, PORT, p_seq, p_ack, fl, wnd, d, n, 0);
    return deliver(fr, fr_len);
}

// Full handshake to ESTABLISHED with peer ISS piss and MSS option mss.
static void open_conn(uint32_t piss, uint16_t mss) {
    p_seq = piss;
    build(PPORT, PORT, p_seq, 0, F_SYN, 65535, NULL, 0, mss);
    CHECK(!deliver(fr, fr_len), "SYN gets no in-place reply");
    p_seq++;
    CHECK(poll() && o.fl == (F_SYN | F_ACK) && o.ack == p_seq, "SYN-ACK (fl %02X)", o.fl);
    p_ack = o.seq + 1;
    CHECK(!send_p(F_ACK, NULL, 0), "handshake ACK silent");
    CHECK(T.state == TCP_ESTABLISHED && ev_open == 1, "established (state %u)", T.state);
}

static uint8_t pat[2048];

// ---- tests ----

static void test_checksums(void) {
    setup();
    // A fixed vector checked by hand: SYN 10.0.0.1:1234 -> 10.0.0.2:80, seq 1, wnd 1024.
    uint8_t h[20] = { 0x04, 0xD2, 0x00, 0x50, 0, 0, 0, 1, 0, 0, 0, 0, 0x50, 0x02, 0x04, 0x00, 0, 0, 0, 0 };
    uint32_t a = t_ip(10, 0, 0, 1), b = t_ip(10, 0, 0, 2);
    uint16_t c = t_csum(h, 20, t_pseudo(a, b, 6, 20));
    CHECK(c == 0x92BD, "hand vector 0x%04X", c);
    CHECK(net_csum(net_sum(h, 20, (a >> 16) + (a & 0xFFFF) + (b >> 16) + (b & 0xFFFF) + 6 + 20)) == c,
          "net_sum agrees on the TCP vector");
    // Odd payload lengths survive both directions.
    open_conn(1000, 0);
    for (uint16_t n = 1; n <= 9; n += 2) {
        send_p(F_ACK | F_PSH, pat, n);
        p_seq += n;
    }
    CHECK(app_rxl == 25 && T.st.bad == 0, "odd-length segments accepted (%u bytes)", app_rxl);
    build(PPORT, PORT, p_seq, p_ack, F_ACK, 65535, pat, 3, 0);
    fr[54] ^= 0x01;
    uint16_t bad0 = T.st.bad;
    CHECK(!deliver(fr, fr_len) && T.st.bad == bad0 + 1 && app_rxl == 25, "one flipped payload bit: dropped");
    build(PPORT, PORT, p_seq, p_ack, F_ACK, 65535, NULL, 0, 0);
    fr[34 + 12] = 0x40;   // data offset 16 bytes
    CHECK(!deliver(fr, fr_len) && T.st.bad == bad0 + 2, "short data offset dropped");
    net_tcp_write(&T, pat, 7);
    CHECK(poll() && o.dlen == 7 && memcmp(o.data, pat, 7) == 0, "odd-length send checksummed (parse checks)");
}

static void test_handshake(void) {
    setup();
    p_seq = 0x12345678u;
    build(PPORT, PORT, p_seq, 0, F_SYN, 30000, NULL, 0, 1460);
    CHECK(!deliver(fr, fr_len) && T.state == TCP_SYN_RCVD && accepts == 1 && ev_open == 0,
          "SYN accepted, app not told yet");
    CHECK(net_tcp_owed(&T), "SYN-ACK owed");
    CHECK(poll() && o.fl == (F_SYN | F_ACK) && o.ack == 0x12345679u && o.mss == NET_TCP_MSS &&
          o.wnd == NET_TCP_WND_MAX && o.sport == PORT && o.dport == PPORT,
          "SYN-ACK: ack %08X mss %u wnd %u", o.ack, o.mss, o.wnd);
    CHECK(T.mss == NET_TCP_MSS, "peer MSS 1460 clamped to ours (%u)", T.mss);
    CHECK(!poll(), "nothing more owed");
    p_seq++;
    p_ack = o.seq + 1;
    build(PPORT, PORT, p_seq, p_ack + 5, F_ACK, 65535, NULL, 0, 0);
    CHECK(deliver(fr, fr_len) && o.fl == F_RST && o.seq == p_ack + 5, "bad ACK in SYN_RCVD: RST seq=ack");
    CHECK(T.state == TCP_SYN_RCVD, "and the half-open connection stays");
    CHECK(!send_p(F_ACK, NULL, 0) && T.state == TCP_ESTABLISHED && ev_open == 1, "ACK opens");
    CHECK(T.swnd == 65535, "peer window taken");

    setup();   // no MSS option: RFC default 536; small MSS honoured
    p_seq = 5;
    build(PPORT, PORT, p_seq, 0, F_SYN, 65535, NULL, 0, 0);
    deliver(fr, fr_len);
    CHECK(T.mss == 536, "absent MSS option: 536");
    setup();
    open_conn(77, 100);
    CHECK(T.mss == 100, "MSS 100 honoured");
    net_tcp_write(&T, pat, 250);
    CHECK(poll() && o.dlen == 100, "segments cut to 100 (%u)", o.dlen);
    CHECK(poll() && o.dlen == 100, "second 100");
    CHECK(!poll(), "two segments in flight at most");

    setup();   // app refuses
    app_refuse = true;
    p_seq = 9;
    build(PPORT, PORT, p_seq, 0, F_SYN, 65535, NULL, 0, 0);
    CHECK(deliver(fr, fr_len) && o.fl == (F_RST | F_ACK) && o.ack == 10 && T.state == TCP_CLOSED,
          "refused by the app: RST-ACK");
}

static void test_data(void) {
    setup();
    open_conn(0xABCDEF00u, 0);
    for (int i = 0; i < (int)sizeof pat; i++) pat[i] = (uint8_t)(i * 13 + 1);
    CHECK(!send_p(F_ACK | F_PSH, pat, 100) && app_rxl == 100 && memcmp(app_rx, pat, 100) == 0, "100 bytes in");
    p_seq += 100;
    CHECK(poll() && o.fl == F_ACK && o.ack == p_seq && o.dlen == 0, "ACKed (ack %08X)", o.ack);
    CHECK(o.wnd == NET_TCP_WND_MAX, "window capped at two segments");
    CHECK(!poll(), "one ACK only");
    // Out: 1500 bytes; two segments fly, the rest waits for an ACK.
    CHECK(net_tcp_write(&T, pat, 1500) == 1500, "write 1500");
    CHECK(poll() && o.dlen == 536 && o.seq == p_ack && (o.fl & F_PSH) && memcmp(o.data, pat, 536) == 0, "seg 1");
    CHECK(poll() && o.dlen == 536 && o.seq == p_ack + 536, "seg 2");
    CHECK(!poll(), "window of two segments");
    p_ack += 536;
    send_p(F_ACK, NULL, 0);
    CHECK(T.txl == 964, "acked bytes leave the buffer (%u)", T.txl);
    CHECK(poll() && o.dlen == 428 && o.seq == p_ack + 536 && memcmp(o.data, pat + 1072, 428) == 0, "seg 3");
    p_ack += 964;
    send_p(F_ACK, NULL, 0);
    CHECK(T.txl == 0 && !(T.flags & 0x10), "all acked, timer off");
    // Our zero window and its update.
    app_space = 0;
    send_p(F_ACK | F_PSH, pat, 50);
    CHECK(app_rxl == 100, "nothing taken at zero space");
    CHECK(poll() && o.ack == p_seq && o.wnd == 0, "ACK advertises zero (ack %08X wnd %u)", o.ack, o.wnd);
    app_space = 600;
    CHECK(poll() && o.wnd == 600, "window update once space returns (%u)", o.wnd);
    send_p(F_ACK | F_PSH, pat, 50);
    p_seq += 50;
    CHECK(app_rxl == 150, "resent data taken");
    // ACK of data never sent: ACK back, nothing taken.
    build(PPORT, PORT, p_seq, p_ack + 999, F_ACK, 65535, pat, 10, 0);
    deliver(fr, fr_len);
    CHECK(app_rxl == 150 && poll() && o.ack == p_seq, "ACK beyond nxt: dropped, ACK sent");
}

static void test_retransmit(void) {
    setup();
    open_conn(100, 0);
    net_tcp_write(&T, pat, 50);
    CHECK(poll() && o.dlen == 50, "sent");
    uint32_t s0 = o.seq;
    set_now(now_us + 249000);
    CHECK(!poll(), "not before 250 ms");
    set_now(now_us + 1000);
    CHECK(poll() && o.seq == s0 && o.dlen == 50 && T.st.retransmits == 1, "retransmit at 250 ms");
    set_now(now_us + 499000);
    CHECK(!poll(), "back-off: not before 500 ms");
    set_now(now_us + 1000);
    CHECK(poll() && o.seq == s0 && T.st.retransmits == 2, "second retransmit at 500 ms");
    p_ack += 50;
    send_p(F_ACK, NULL, 0);
    CHECK(T.rto_ms == 250 && T.retries == 0 && T.txl == 0, "ACK resets RTO (%u ms)", T.rto_ms);
    // Give up after NET_TCP_RETRIES.
    net_tcp_write(&T, pat, 10);
    poll();
    int n = 0;
    for (int i = 0; i < 40 && T.state == TCP_ESTABLISHED; i++) {
        set_now(now_us + 1000000);
        if (poll() && !(o.fl & F_RST)) n++;
    }
    CHECK(o.fl == (F_RST | F_ACK) && T.state == TCP_CLOSED, "RST after retries (fl %02X)", o.fl);
    CHECK(n == (int)NET_TCP_RETRIES && ev_end == 1 && ev_end_why == TCP_END_TIMEOUT,
          "%d retransmits, end why %d", n, ev_end_why);
    // SYN-ACK retransmit.
    setup();
    p_seq = 1;
    build(PPORT, PORT, p_seq, 0, F_SYN, 65535, NULL, 0, 0);
    deliver(fr, fr_len);
    poll();
    uint32_t iss = o.seq;
    set_now(now_us + 250000);
    CHECK(poll() && o.fl == (F_SYN | F_ACK) && o.seq == iss, "SYN-ACK retransmitted");
    // No buffer or credit: owed, nothing lost.
    setup();
    open_conn(5, 0);
    net_tcp_write(&T, pat, 20);
    S.sdpcm.credit = 0;
    S.tx_eth_len = 0;
    CHECK(net_tcp_poll(&T, &N, &S, now_us) && !S.tx_eth_len, "no credit: still owed, nothing queued");
    S.sdpcm.credit = 16;
    CHECK(poll() && o.dlen == 20, "sent once credit returns");
}

static void test_dup_syn(void) {
    setup();
    p_seq = 500;
    build(PPORT, PORT, p_seq, 0, F_SYN, 65535, NULL, 0, 0);
    deliver(fr, fr_len);
    poll();
    uint32_t iss = o.seq;
    CHECK(!deliver(fr, fr_len) && poll() && o.fl == (F_SYN | F_ACK) && o.seq == iss && accepts == 1,
          "duplicate SYN in SYN_RCVD: same SYN-ACK again");
    p_seq++;
    p_ack = iss + 1;
    send_p(F_ACK, NULL, 0);
    build(PPORT, PORT, 500, 0, F_SYN, 65535, NULL, 0, 0);
    CHECK(!deliver(fr, fr_len) && T.state == TCP_ESTABLISHED, "old SYN in ESTABLISHED: kept");
    CHECK(poll() && o.fl == F_ACK && o.ack == p_seq, "challenge ACK");
}

static void test_ooo(void) {
    setup();
    open_conn(1000, 0);
    build(PPORT, PORT, p_seq + 10, p_ack, F_ACK, 65535, pat + 10, 10, 0);
    deliver(fr, fr_len);
    CHECK(app_rxl == 0 && T.st.ooo == 1, "out-of-order dropped");
    CHECK(poll() && o.ack == p_seq, "duplicate ACK for the gap");
    send_p(F_ACK, pat, 10);
    CHECK(app_rxl == 10, "in-order taken");
    // Overlap: bytes 5..19 where 0..9 are taken: only 10..19 delivered.
    build(PPORT, PORT, p_seq + 5, p_ack, F_ACK, 65535, pat + 5, 15, 0);
    deliver(fr, fr_len);
    CHECK(app_rxl == 20 && memcmp(app_rx, pat, 20) == 0, "overlap trimmed (%u)", app_rxl);
    p_seq += 20;
    build(PPORT, PORT, p_seq - 20, p_ack, F_ACK, 65535, pat, 20, 0);
    deliver(fr, fr_len);
    CHECK(app_rxl == 20 && poll() && o.ack == p_seq, "full duplicate: ACK only");
}

static void test_zero_window(void) {
    setup();
    open_conn(1, 0);
    send_pw(F_ACK, 0, NULL, 0);
    CHECK(T.swnd == 0, "peer window zero");
    net_tcp_write(&T, pat, 300);
    CHECK(!poll(), "nothing sent into a zero window");
    set_now(now_us + 250000);
    CHECK(poll() && o.dlen == 1 && o.seq == p_ack, "persist probe of one byte (%u)", o.dlen);
    send_pw(F_ACK, 0, NULL, 0);   // probe refused
    CHECK(T.state == TCP_ESTABLISHED && T.retries == 0, "refused probe keeps the connection");
    set_now(now_us + 500000);
    CHECK(poll() && o.dlen == 1 && o.seq == p_ack, "probe again after back-off");
    for (int i = 0; i < 20; i++) {   // a peer that answers every probe is never dropped
        send_pw(F_ACK, 0, NULL, 0);
        set_now(now_us + 8000000);
        poll();
    }
    CHECK(T.state == TCP_ESTABLISHED, "answered probes never time out");
    send_pw(F_ACK, 4000, NULL, 0);
    // The last probe byte may still be in flight: the rest follows it.
    CHECK(poll() && o.seq + o.dlen == p_ack + 300u && o.dlen >= 299, "window opens: data flows (%u)", o.dlen);
}

// A listener refreshed on the same port (AirPlay's doorman handing a connection to the receiver): the
// connection stays and moves to the new buffer while the old one holds nothing; otherwise it is aborted.
static int ev2_open, ev2_end;
static uint16_t space2 = 4096;
static uint16_t b_recv(void *ctx, NetTcp *t, const uint8_t *d, uint16_t n) {
    (void)ctx, (void)t, (void)d;
    return n;
}
static uint16_t b_space(void *ctx) { (void)ctx; return space2; }
static void b_event(void *ctx, NetTcp *t, uint8_t ev, uint8_t why) {
    (void)ctx, (void)t, (void)why;
    ev2_open += ev == TCP_EV_OPEN;
    ev2_end += ev == TCP_EV_END;
}
static const NetTcpOps OPS2 = { a_accept, b_recv, b_space, b_event, NULL };

static void test_handover(void) {
    static uint8_t tx2[1024];
    setup();
    app_space = 8;
    p_seq = 500;
    build(PPORT, PORT, p_seq, 0, F_SYN, 65535, NULL, 0, 1460);
    deliver(fr, fr_len);
    p_seq++;
    CHECK(poll() && o.fl == (F_SYN | F_ACK) && o.wnd == 8, "SYN-ACK offers the 8-byte peek (wnd %u)", o.wnd);
    p_ack = o.seq + 1;
    send_p(F_ACK, NULL, 0);
    send_p(F_ACK | F_PSH, (const uint8_t *)"OPTIONS * RTSP/1.0\r\n", 20);
    p_seq += 8;
    CHECK(app_rxl == 8 && poll() && o.ack == p_seq && o.wnd == 0, "8 bytes taken, window shut (wnd %u)", o.wnd);
    ev2_open = ev2_end = 0;
    space2 = 4096;
    net_tcp_listen(&T, 0, PORT, &OPS2, NULL, tx2, sizeof tx2);
    CHECK(T.state == TCP_ESTABLISHED && ev_end == 0 && ev2_end == 0, "refresh keeps the connection (state %u)", T.state);
    CHECK(poll() && o.wnd >= NET_TCP_MSS && o.ack == p_seq, "window update at once (wnd %u)", o.wnd);
    CHECK(net_tcp_write(&T, "RTSP/1.0 200 OK", 15) == 15 && poll() && o.dlen == 15 && !memcmp(o.data, "RTSP/1.0 200 OK", 15),
          "the new buffer sends");
    // Unacknowledged bytes in the new buffer: a refresh to yet another buffer cannot keep them.
    net_tcp_listen(&T, 0, PORT, &OPS, NULL, app_tx, sizeof app_tx);
    CHECK(ev2_end == 1 && T.state != TCP_ESTABLISHED, "refresh with bytes owed in the old buffer aborts");
    CHECK(poll() && (o.fl & F_RST), "and the RST goes out");
}

static void test_fin(void) {
    // Passive close: data + FIN in one segment.
    setup();
    open_conn(10, 0);
    send_p(F_ACK | F_PSH | F_FIN, pat, 30);
    p_seq += 31;
    CHECK(app_rxl == 30 && ev_fin == 1 && T.state == TCP_CLOSE_WAIT, "data then FIN (state %u)", T.state);
    CHECK(poll() && o.ack == p_seq, "ACK covers the FIN");
    net_tcp_write(&T, pat, 40);
    net_tcp_close(&T);
    CHECK(net_tcp_tx_free(&T) == 0, "no writes after close");
    CHECK(poll() && o.dlen == 40 && (o.fl & F_FIN) && T.state == TCP_LAST_ACK, "data and FIN together");
    p_ack += 41;
    send_p(F_ACK, NULL, 0);
    CHECK(T.state == TCP_CLOSED && ev_end == 1 && ev_end_why == TCP_END_CLOSED, "LAST_ACK closes");
    // FIN with data the app cannot take yet: FIN waits for the data.
    setup();
    open_conn(10, 0);
    app_space = 10;
    send_p(F_ACK | F_FIN, pat, 30);
    CHECK(app_rxl == 10 && T.state == TCP_ESTABLISHED, "FIN not taken past untaken data");
    // Active close.
    setup();
    open_conn(10, 0);
    net_tcp_close(&T);
    CHECK(poll() && o.fl == (F_FIN | F_ACK) && T.state == TCP_FIN_WAIT_1, "FIN sent");
    set_now(now_us + 250000);
    CHECK(poll() && (o.fl & F_FIN) && T.st.retransmits == 1, "FIN retransmitted");
    p_ack += 1;
    send_p(F_ACK, NULL, 0);
    CHECK(T.state == TCP_FIN_WAIT_2, "FIN_WAIT_2");
    send_p(F_ACK, pat, 5);
    p_seq += 5;
    CHECK(app_rxl == 5, "half-closed: data still received");
    send_p(F_ACK | F_FIN, NULL, 0);
    p_seq++;
    CHECK(T.state == TCP_TIME_WAIT && ev_end == 1 && ev_end_why == TCP_END_CLOSED, "TIME_WAIT, app told");
    CHECK(poll() && o.ack == p_seq, "final ACK");
    send_p(F_ACK | F_FIN, NULL, 0);   // our ACK was lost: FIN again
    CHECK(poll() && o.ack == p_seq && T.state == TCP_TIME_WAIT, "retransmitted FIN re-ACKed in TIME_WAIT");
    set_now(now_us + NET_TCP_TIME_WAIT_US);
    CHECK(!poll() && T.state == TCP_CLOSED && ev_end == 1, "TIME_WAIT expires silently");
    // New SYN from the same pair during TIME_WAIT starts afresh.
    setup();
    open_conn(10, 0);
    net_tcp_close(&T);
    poll();
    p_ack++;
    send_p(F_ACK | F_FIN, NULL, 0);
    CHECK(T.state == TCP_TIME_WAIT, "FIN+ACK of our FIN: TIME_WAIT at once");
    build(PPORT, PORT, p_seq + 100000, 0, F_SYN, 65535, NULL, 0, 0);
    deliver(fr, fr_len);
    CHECK(T.state == TCP_SYN_RCVD && accepts == 2, "SYN in TIME_WAIT reopens");
}

static void test_simultaneous_close(void) {
    setup();
    open_conn(10, 0);
    net_tcp_close(&T);
    poll();   // our FIN
    send_p(F_ACK | F_FIN, NULL, 0);   // theirs, not acking ours
    p_seq++;
    CHECK(T.state == TCP_CLOSING, "CLOSING (state %u)", T.state);
    CHECK(poll() && o.ack == p_seq && !(o.fl & F_FIN), "ACK of their FIN");
    set_now(now_us + 250000);
    CHECK(poll() && (o.fl & F_FIN) && T.state == TCP_LAST_ACK, "our FIN retransmitted from CLOSING (state %u)",
          T.state);
    p_ack++;
    send_p(F_ACK, NULL, 0);
    CHECK(T.state == TCP_CLOSED && ev_end == 1 && ev_end_why == TCP_END_CLOSED, "closed (state %u why %d)",
          T.state, ev_end_why);
    setup();
    open_conn(10, 0);
    net_tcp_close(&T);
    poll();
    send_p(F_ACK | F_FIN, NULL, 0);
    p_seq++;
    p_ack++;
    send_p(F_ACK, NULL, 0);
    CHECK(T.state == TCP_TIME_WAIT && ev_end == 1, "CLOSING to TIME_WAIT on our FIN's ACK");
}

// Drives a fresh connection into state st.
static void to_state(uint8_t st) {
    setup();
    if (st == TCP_SYN_RCVD) {
        p_seq = 10;
        build(PPORT, PORT, p_seq, 0, F_SYN, 65535, NULL, 0, 0);
        deliver(fr, fr_len);
        poll();
        p_seq++;
        return;
    }
    open_conn(10, 0);
    if (st == TCP_CLOSE_WAIT || st == TCP_LAST_ACK) {
        send_p(F_ACK | F_FIN, NULL, 0);
        p_seq++;
        poll();
        if (st == TCP_LAST_ACK) {
            net_tcp_close(&T);
            poll();
        }
    } else if (st == TCP_FIN_WAIT_1 || st == TCP_FIN_WAIT_2 || st == TCP_CLOSING || st == TCP_TIME_WAIT) {
        net_tcp_close(&T);
        poll();
        if (st == TCP_FIN_WAIT_2) {
            p_ack++;
            send_p(F_ACK, NULL, 0);
        } else if (st == TCP_CLOSING) {
            send_p(F_ACK | F_FIN, NULL, 0);
            p_seq++;
        } else if (st == TCP_TIME_WAIT) {
            p_ack++;
            send_p(F_ACK | F_FIN, NULL, 0);
            p_seq++;
        }
        poll();
    }
}

static void test_rst(void) {
    static const uint8_t states[] = { TCP_SYN_RCVD, TCP_ESTABLISHED, TCP_CLOSE_WAIT, TCP_LAST_ACK, TCP_FIN_WAIT_1,
                                      TCP_FIN_WAIT_2, TCP_CLOSING, TCP_TIME_WAIT };
    for (unsigned i = 0; i < sizeof states; i++) {
        to_state(states[i]);
        CHECK(T.state == states[i], "reached state %u (got %u)", states[i], T.state);
        int told = ev_end;
        // In window but not exact: challenge ACK (synchronised states), connection kept.
        if (states[i] != TCP_SYN_RCVD && states[i] != TCP_TIME_WAIT) {
            build(PPORT, PORT, p_seq + 5, 0, F_RST, 0, NULL, 0, 0);
            CHECK(!deliver(fr, fr_len) && T.state == states[i], "state %u: in-window RST kept", states[i]);
            CHECK(poll() && o.fl == F_ACK && o.ack == p_seq, "state %u: challenge ACK", states[i]);
            build(PPORT, PORT, p_seq + 100000, 0, F_RST, 0, NULL, 0, 0);
            CHECK(!deliver(fr, fr_len) && T.state == states[i] && !poll(), "state %u: out-of-window RST ignored",
                  states[i]);
        }
        build(PPORT, PORT, p_seq, 0, F_RST, 0, NULL, 0, 0);
        CHECK(!deliver(fr, fr_len) && T.state == TCP_CLOSED, "state %u: exact RST closes", states[i]);
        bool app_knew = states[i] != TCP_SYN_RCVD && states[i] != TCP_TIME_WAIT;
        CHECK(ev_end == told + (app_knew ? 1 : 0) && (!app_knew || ev_end_why == TCP_END_RESET),
              "state %u: app told %d (why %d)", states[i], ev_end - told, ev_end_why);
        CHECK(!poll(), "state %u: nothing sent after RST", states[i]);
    }
}

static void test_refuse_and_closed(void) {
    setup();
    open_conn(10, 0);
    build(PPORT + 1, PORT, 7777, 0, F_SYN, 65535, NULL, 0, 1460);
    CHECK(deliver(fr, fr_len) && o.fl == (F_RST | F_ACK) && o.ack == 7778 && o.seq == 0 && o.dport == PPORT + 1,
          "second connection: RST-ACK (fl %02X ack %u)", o.fl, o.ack);
    CHECK(T.state == TCP_ESTABLISHED && T.st.refused == 1 && T.pport == PPORT, "first connection untouched");
    send_p(F_ACK, pat, 5);
    CHECK(app_rxl == 5, "first still receives");
    build(PPORT, PORT + 1, 1, 0, F_SYN, 65535, NULL, 0, 0);
    CHECK(deliver(fr, fr_len) && o.fl == (F_RST | F_ACK) && T.st.closed_port == 1, "closed port: RST");
    build(PPORT + 2, PORT, 1, 4242, F_ACK, 65535, NULL, 0, 0);
    CHECK(deliver(fr, fr_len) && o.fl == F_RST && o.seq == 4242, "stray ACK: RST seq=ack");
    build(PPORT + 2, PORT, 1, 4242, F_RST, 65535, NULL, 0, 0);
    CHECK(!deliver(fr, fr_len), "stray RST: no reply");
    build(PPORT, PORT, 1, 0, F_SYN, 65535, NULL, 0, 0);
    t_ipv4(fr, 5, 40, 6, PEER_IP, t_ip(192, 168, 1, 255), 0x4000);
    CHECK(!deliver(fr, fr_len), "SYN to a broadcast address ignored");
    // Second listener slot works independently.
    static uint8_t tx2[64];
    net_tcp_listen(&T, 1, 7, &OPS, NULL, tx2, sizeof tx2);
    build(PPORT + 3, 7, 1, 0, F_SYN, 65535, NULL, 0, 0);
    CHECK(deliver(fr, fr_len) && o.fl == (F_RST | F_ACK), "busy: the other listener refuses too");
    // Unlisten with a connection: app told now, RST at next poll.
    net_tcp_listen(&T, 0, 0, NULL, NULL, NULL, 0);
    CHECK(ev_end == 1 && ev_end_why == TCP_END_ABORT, "unlisten aborts the connection now");
    CHECK(poll() && o.fl == (F_RST | F_ACK) && o.sport == PORT && T.state == TCP_CLOSED && ev_end == 1,
          "RST from the old port, no second event");
    // Abort and idle timeout.
    setup();
    open_conn(10, 0);
    net_tcp_abort(&T);
    CHECK(poll() && (o.fl & F_RST) && ev_end_why == TCP_END_ABORT && T.state == TCP_CLOSED, "abort: RST");
    setup();
    open_conn(10, 0);
    set_now(now_us + 60000000);
    send_p(F_ACK, NULL, 0);
    set_now(now_us + 60000000);
    CHECK(!poll() && T.state == TCP_ESTABLISHED, "a minute idle after traffic: kept");
    set_now(now_us + NET_TCP_IDLE_US);
    CHECK(poll() && (o.fl & F_RST) && ev_end_why == TCP_END_TIMEOUT, "idle timeout: RST");
    // Link drop: told, nothing sent.
    setup();
    open_conn(10, 0);
    N.link = false;
    CHECK(!poll() && T.state == TCP_CLOSED && ev_end_why == TCP_END_LINK, "link loss ends it silently");
}

static void test_wrap(void) {
    setup();
    p_seq = 0xFFFFFFF0u;
    build(PPORT, PORT, p_seq, 0, F_SYN, 65535, NULL, 0, 0);
    deliver(fr, fr_len);
    T.iss = T.una = T.nxt = 0xFFFFFF00u;   // our side near the wrap too
    p_seq++;
    poll();
    CHECK(o.seq == 0xFFFFFF00u, "ISS forced");
    p_ack = o.seq + 1;
    send_p(F_ACK, NULL, 0);
    for (int i = 0; i < 4; i++) {
        send_p(F_ACK, pat + i * 10, 10);
        p_seq += 10;
    }
    CHECK(app_rxl == 40 && memcmp(app_rx, pat, 40) == 0 && T.rcv == 0x00000019u, "receive across the wrap");
    build(PPORT, PORT, p_seq - 30, p_ack, F_ACK, 65535, pat, 10, 0);
    deliver(fr, fr_len);
    CHECK(app_rxl == 40, "old bytes from before the wrap dropped");
    net_tcp_write(&T, pat, 600);
    poll();
    poll();
    CHECK(T.nxt == 0xFFFFFF01u + 600u, "send across the wrap");
    p_ack += 600;
    send_p(F_ACK, NULL, 0);
    CHECK(T.txl == 0 && T.una == p_ack, "ACK across the wrap");
}

// net_tcp_next_us() against net_tcp_poll(), on copies that are put back: a poll before it changes
// nothing and sends nothing, and a poll at it has work (when a frame could go out).
static unsigned long gate_checks, gate_early, gate_idle_at_next;
static void gate_poll(uint32_t at, bool *changed, bool *sent) {
    static NetTcp keep;
    int e[4] = { ev_open, ev_fin, ev_end, ev_end_why };
    memcpy(&keep, &T, sizeof T);
    S.tx_eth_len = 0;
    net_tcp_poll(&T, &N, &S, at);
    *changed = memcmp(&keep, &T, sizeof T) != 0;
    *sent = S.tx_eth_len != 0;
    memcpy(&T, &keep, sizeof T);
    S.tx_eth_len = 0;
    ev_open = e[0], ev_fin = e[1], ev_end = e[2], ev_end_why = e[3];
}
static void gate_check(void) {
    uint32_t nx = net_tcp_next_us(&T, now_us);
    bool changed, sent;
    gate_checks++;
    if (nx != now_us) {
        CHECK((int32_t)(nx - now_us) > 0, "next is ahead of now");
        gate_poll(now_us + (uint32_t)((uint64_t)rand() * (nx - now_us) / ((uint64_t)RAND_MAX + 1u)), &changed, &sent);
        if (changed || sent) gate_early++;
    }
    if (T.state == TCP_CLOSED || !radio_eth_tx_buf(&S)) return;
    gate_poll(nx, &changed, &sent);
    if (!changed && !sent) gate_idle_at_next++;
}

static void fuzz(unsigned long count) {
    unsigned long sent = 0, bad = 0;
    srand(4242);
    setup();
    for (unsigned long i = 0; i < count; i++) {
        if ((i & 1023) == 0) {
            static const uint8_t st[] = { TCP_CLOSED, TCP_SYN_RCVD, TCP_ESTABLISHED, TCP_CLOSE_WAIT, TCP_LAST_ACK,
                                          TCP_FIN_WAIT_1, TCP_FIN_WAIT_2, TCP_CLOSING, TCP_TIME_WAIT };
            uint8_t want = st[(i >> 10) % 9];
            if (want == TCP_CLOSED) setup();
            else to_state(want);
            if (rand() & 1) net_tcp_write(&T, pat, (uint16_t)(rand() % 2048));
        }
        uint8_t fl = (uint8_t)(rand() & 0x3F);
        if (rand() % 3) fl = (uint8_t)((fl & ~F_SYN) | F_ACK);
        uint32_t seq = p_seq + (uint32_t)(rand() % 3000) - 1500u, ack = p_ack + (uint32_t)(rand() % 3000) - 1500u;
        if (rand() & 1) seq = p_seq;
        if (rand() & 1) ack = p_ack;
        uint16_t dlen = (uint16_t)(rand() % 600);
        uint16_t sport = rand() % 8 ? PPORT : (uint16_t)rand();
        uint16_t dport = rand() % 8 ? PORT : (uint16_t)rand();
        build(sport, dport, seq, ack, fl, (uint16_t)rand(), pat, dlen, rand() % 4 ? 0 : (uint16_t)rand());
        if (rand() % 3 == 0) {   // corrupt options, header fields or bytes after the checksum
            int flips = 1 + rand() % 6;
            for (int j = 0; j < flips; j++) fr[34 + rand() % (fr_len - 34)] ^= (uint8_t)(1u << (rand() % 8));
            if (rand() & 1) {   // re-checksum so malformed fields reach the parser
                uint8_t *h = fr + 34;
                uint16_t tl = (uint16_t)(fr_len - 34);
                h[16] = h[17] = 0;
                t_put16(h + 16, t_csum(h, tl, t_pseudo(PEER_IP, IP, 6, tl)));
            }
        }
        if (fr_len < RADIO_ETH_MAX) memset(radio_pkt + RADIO_ETH_OFF + fr_len, 0xEE, RADIO_ETH_MAX - fr_len);
        if (deliver(fr, fr_len)) sent++;
        if (rand() % 4 == 0) set_now(now_us + (uint32_t)(rand() % 400000));
        gate_check();
        if (rand() % 2 && poll()) sent++;
        if (rand() % 50 == 0) app_space = (uint16_t)(rand() % 3000);
        if (app_rxl > 4096) app_rxl = 0;
        if (T.txl > sizeof app_tx || T.state > TCP_TIME_WAIT) bad++;
    }
    CHECK(bad == 0, "fuzz: %lu inconsistencies", bad);
    CHECK(gate_checks > 0 && gate_early == 0 && gate_idle_at_next == 0, "next_us: %lu polls acted early, %lu had no work at next (of %lu)",
          gate_early, gate_idle_at_next, gate_checks);
    printf("fuzz: %lu segments, %lu sent, bad %u, ooo %u, rst out %u\n", count, sent, T.st.bad, T.st.ooo,
           T.st.rst_out);
}

int main(int argc, char **argv) {
    unsigned long count = argc > 1 ? strtoul(argv[1], NULL, 0) : 300000ul;
    for (int i = 0; i < (int)sizeof pat; i++) pat[i] = (uint8_t)(i * 13 + 1);
    test_checksums();
    test_handshake();
    test_data();
    test_retransmit();
    test_dup_syn();
    test_ooo();
    test_zero_window();
    test_handover();
    test_fin();
    test_simultaneous_close();
    test_rst();
    test_refuse_and_closed();
    test_wrap();
    fuzz(count);
    fake_free(&F);
    return test_summary("net_tcp_test");
}
