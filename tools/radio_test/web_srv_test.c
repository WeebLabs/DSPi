/*
 * web_srv_test.c: the web console server (web_srv.c) driven through net_ip.c and net_tcp.c by
 * several simulated browsers at once, with loss, plus a fuzz loop over request bytes and frames.
 *   web_srv_test [fuzz rounds]   (default 20,000; the counters wrap from about 1,000,000)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fake_radio.h"
#include "net_ip.h"
#include "net_tcp.h"
#include "net_test_util.h"
#include "test_util.h"
#include "web_srv.h"

static FakeRadio F;
static RadioBus B;
static RadioSvc S;
static NetIf N;
static NetTcp OTHER;
static WebSrv W;

static const uint8_t MAC[6] = { 0x2C, 0xCF, 0x67, 0x9F, 0xA7, 0xE8 };
static const uint8_t PEER[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
static uint32_t IP, PEER_IP;
static uint32_t now_us = 1000;

// ---- the server's surroundings ----
static uint8_t page[70001], list[3000];
static bool no_list;
static int closed_n;
static CtrlAddr closed_a;
static uint8_t about[CTRL_WIRE_DISCOVER_LEN];

static WebFile op_file(void *ctx, uint8_t id) {
    (void)ctx;
    WebFile f = { id == WEB_F_PAGE ? page : list, id == WEB_F_PAGE ? sizeof page : no_list ? 0u : (uint32_t)sizeof list };
    return f;
}
static void op_about(void *ctx, uint8_t out[CTRL_WIRE_DISCOVER_LEN]) { (void)ctx; memcpy(out, about, sizeof about); }
static void op_closed(void *ctx, const CtrlAddr *a) { (void)ctx; closed_n++; closed_a = *a; }
static uint8_t guest;   // op_guest's answer: WEB_GUEST_*
static uint8_t op_guest(void *ctx, const uint8_t mac[6], uint8_t now) {
    (void)ctx;
    CHECK(!memcmp(mac, PEER, 6), "asked about the device itself");
    if (now && guest) guest = now;
    return guest;
}
static const WebOps OPS = { op_file, op_about, op_closed, op_guest };

// ---- browsers ----
#define F_FIN 0x01
#define F_SYN 0x02
#define F_RST 0x04
#define F_PSH 0x08
#define F_ACK 0x10
typedef struct {
    uint16_t port;
    uint32_t seq, ack;          // next to send, next expected
    uint32_t una;               // oldest unacknowledged of ours
    bool open, fin, rst;        // connected; the server's FIN or RST arrived
    uint16_t wnd;               // the server's window
    uint8_t *rx;
    uint32_t n, cap;
    int segs;
} Peer;
#define PEERS 9
static Peer P[PEERS];
static int lose;                // percent of segments lost, either way
static bool other;              // this segment goes to a port that is not the server's
static uint32_t rnd = 1;
static uint32_t rand32(void) { rnd ^= rnd << 13; rnd ^= rnd >> 17; rnd ^= rnd << 5; return rnd; }

static void set_now(uint32_t t) { now_us = t; F.now = t; }

static void from_server(const uint8_t *f, uint16_t len) {
    const uint8_t *ip = f + 14, *h = f + 34;
    uint16_t tot = t_get16(ip + 2), tl = (uint16_t)(tot - 20), hl = (uint16_t)((h[12] >> 4) * 4);
    CHECK(len >= 54 && tot + 14u <= len && t_csum(ip, 20, 0) == 0 && t_csum(h, tl, t_pseudo(IP, PEER_IP, 6, tl)) == 0 &&
          t_get16(h) == (other ? 5000 : 80), "a well formed segment from the port asked");
    if (lose && rand32() % 100 < (unsigned)lose) return;
    uint16_t dport = t_get16(h + 2), dlen = (uint16_t)(tl - hl);
    for (int i = 0; i < PEERS; i++) {
        Peer *p = &P[i];
        if (!p->port || p->port != dport) continue;
        p->segs++;
        uint32_t seq = t_get32(h + 4);
        if (h[13] & F_RST) { p->rst = true; return; }
        if (h[13] & F_SYN) { p->ack = seq + 1; p->open = true; p->wnd = t_get16(h + 14); p->una = t_get32(h + 8); return; }
        if (h[13] & F_ACK) { p->una = t_get32(h + 8); p->wnd = t_get16(h + 14); }
        if (seq != p->ack) return;
        if (dlen) {
            if (p->n + dlen > p->cap) p->rx = realloc(p->rx, p->cap = (p->n + dlen) * 2);
            memcpy(p->rx + p->n, h + hl, dlen);
            p->n += dlen;
            p->ack += dlen;
        }
        if (h[13] & F_FIN) { p->ack++; p->fin = true; }
        return;
    }
}

static bool capture(void) {
    if (!S.tx_eth_len) return false;
    static uint8_t out[RADIO_PKT_BYTES];
    uint16_t len = (uint16_t)(S.tx_eth_len - RADIO_ETH_OFF);
    memcpy(out, radio_pkt + RADIO_ETH_OFF, len);
    S.tx_eth_len = 0;
    from_server(out, len);
    return true;
}

static void raw(uint16_t sport, uint16_t dport, uint32_t seq, uint32_t ack, uint8_t fl, const void *d, uint16_t n) {
    static uint8_t fr[RADIO_ETH_MAX + 64];
    t_eth(fr, MAC, PEER, 0x0800);
    uint8_t *h = fr + 34;
    memset(h, 0, 20);
    t_put16(h, sport);
    t_put16(h + 2, dport);
    t_put32(h + 4, seq);
    t_put32(h + 8, ack);
    h[12] = 0x50;
    h[13] = fl;
    t_put16(h + 14, 65000);
    if (n) memcpy(h + 20, d, n);
    uint16_t tl = (uint16_t)(20 + n);
    t_put16(h + 16, t_csum(h, tl, t_pseudo(PEER_IP, IP, 6, tl)));
    t_ipv4(fr, 5, (uint16_t)(20 + tl), 6, PEER_IP, IP, 0x4000);
    if (lose && rand32() % 100 < (unsigned)lose) return;
    uint16_t len = (uint16_t)(34 + tl);
    S.tx_eth_len = 0;
    if (!net_eth_filter(&N, fr, 14, len)) return;
    memcpy(radio_pkt + RADIO_ETH_OFF, fr, len);
    net_eth_rx(&N, &S, radio_pkt + RADIO_ETH_OFF, len, len);
    capture();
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
    N.dhcp.addr = IP;
    N.dhcp.mask = 0xFFFFFF00u;
    net_tcp_init(&OTHER, &N);
    web_srv_init(&W, &N, &OPS, NULL);
    web_srv_config(&W, true);
    for (int i = 0; i < PEERS; i++) free(P[i].rx);
    memset(P, 0, sizeof P);
    closed_n = 0;
    no_list = false;
    lose = 0;
    set_now(1000);
}

static void syn(int i, uint16_t port) {
    Peer *p = &P[i];
    uint8_t *rx = p->rx;
    uint32_t cap = p->cap;
    *p = (Peer){ .port = port, .seq = 5000u * (uint32_t)(i + 1), .rx = rx, .cap = cap };
    raw(port, 80, p->seq++, 0, F_SYN, NULL, 0);
}

// Passes until the server has nothing due; every browser acknowledges what came.
static void run(void) {
    for (int k = 0; k < 4000; k++) {
        S.tx_eth_len = 0;
        bool sent = web_srv_poll(&W, &S, now_us);
        CHECK(sent == (S.tx_eth_len != 0), "true exactly with a segment built");
        if (!capture()) {
            uint32_t a = web_srv_next_us(&W, now_us);
            CHECK(a != now_us || web_srv_req(&W, now_us, &(CtrlAddr){ 0 }, &(uint16_t){ 0 }), "nothing sent, so nothing was due");
            return;
        }
        for (int i = 0; i < PEERS; i++) {
            Peer *p = &P[i];
            if (!p->segs || p->rst || !p->open) continue;
            p->segs = 0;
            raw(p->port, 80, p->seq, p->ack, F_ACK, NULL, 0);
        }
        set_now(now_us + 300);
    }
    CHECK(false, "the server comes to rest");
}

static void tick(uint32_t us) { set_now(now_us + us); run(); }

static void say(int i, const void *d, uint32_t n) {
    const uint8_t *b = d;
    while (n) {
        uint16_t k = (uint16_t)(n > 536 ? 536 : n);
        for (int t = 0; t < 40; t++) {   // resent until acknowledged, as a real peer would
            raw(P[i].port, 80, P[i].seq, P[i].ack, F_ACK | F_PSH, b, k);
            run();
            if (P[i].una == P[i].seq + k || P[i].rst || P[i].fin) break;
            tick(200000);
        }
        P[i].seq += k;
        b += k;
        n -= k;
    }
}
static void say_s(int i, const char *s) { say(i, s, (uint32_t)strlen(s)); }

static void open_peer(int i, uint16_t port) {
    syn(i, port);
    run();
    CHECK(P[i].open, "connection %d opens", i);
}

static const char *text(int i) {
    static char b[4096];
    uint32_t n = P[i].n < sizeof b - 1 ? P[i].n : (uint32_t)sizeof b - 1;
    if (n) memcpy(b, P[i].rx, n);
    b[n] = 0;
    return b;
}
static uint32_t body_at(int i) {
    const char *t = text(i), *e = strstr(t, "\r\n\r\n");
    return e ? (uint32_t)(e - t) + 4u : 0;
}
// One request on a fresh connection; the answer's text.
static const char *fetch(int i, uint16_t port, const char *req) {
    open_peer(i, port);
    say_s(i, req);
    tick(1000);
    return text(i);
}
#define HOST "Host: 192.168.1.32\r\n"

static void hang_up(int i) {
    raw(P[i].port, 80, P[i].seq, P[i].ack, F_ACK | F_FIN, NULL, 0);
    P[i].seq++;
    run();
}

// ---- tests ----

static void test_page(void) {
    setup();
    const char *t = fetch(0, 40000, "GET / HTTP/1.1\r\n" HOST "Accept: text/html\r\nCookie: a=b\r\n\r\n");
    CHECK(strncmp(t, "HTTP/1.1 200 OK\r\n", 17) == 0 && strstr(t, "Content-Encoding: gzip\r\n") &&
          strstr(t, "Content-Type: text/html; charset=utf-8\r\n") && strstr(t, "Content-Length: 70001\r\n") &&
          strstr(t, "frame-ancestors 'none'"), "the page's head");
    uint32_t at = body_at(0);
    CHECK(P[0].n == at + sizeof page && memcmp(P[0].rx + at, page, sizeof page) == 0, "the page is whole (%u)", P[0].n);
    CHECK(P[0].fin, "and the connection is closed after it");
    char tag[64] = "";
    const char *e = strstr(t, "ETag: ");
    if (e) sscanf(e + 6, "%40s", tag);
    CHECK(strlen(tag) == 18, "it has a tag (%s)", tag);
    char req[300];
    snprintf(req, sizeof req, "GET /?x=1 HTTP/1.1\r\n" HOST "If-None-Match: %s\r\n\r\n", tag);
    t = fetch(1, 40001, req);
    CHECK(strncmp(t, "HTTP/1.1 304", 12) == 0 && P[1].n == body_at(1) && P[1].fin, "unchanged: nothing is sent again");
    t = fetch(2, 40002, "GET / HTTP/1.1\r\n" HOST "If-None-Match: \"0123\"\r\n\r\n");
    CHECK(strncmp(t, "HTTP/1.1 200", 12) == 0 && P[2].n > sizeof page, "another tag: the page is sent");
    CHECK(W.st.pages == 2 && W.st.requests == 3, "counted (%u, %u)", W.st.pages, W.st.requests);
}

static void test_list_and_devices(void) {
    setup();
    const char *t = fetch(0, 40000, "GET /api/autoeq HTTP/1.1\r\n" HOST "\r\n");
    CHECK(strstr(t, "application/octet-stream") && P[0].n == body_at(0) + sizeof list, "the headphone list");
    no_list = true;
    t = fetch(1, 40001, "GET /api/autoeq HTTP/1.1\r\n" HOST "\r\n");
    CHECK(strncmp(t, "HTTP/1.1 404", 12) == 0, "no list in this image");
    memset(about, 0, sizeof about);
    about[2] = 1; about[3] = 1; about[4] = 8;
    memcpy(about + 16, "Kit\"chen\\\n", 10);
    memcpy(about + 48, "E6614C311B7D8A2F", 16);
    t = fetch(2, 40002, "GET /api/devices HTTP/1.1\r\n" HOST "\r\n");
    CHECK(strcmp(t + body_at(2), "[{\"here\":true,\"host\":\"192.168.1.32\",\"name\":\"Kit\\\"chen\\\\ \",\"firmware\":\"1.1.8\","
                 "\"serial\":\"E6614C311B7D8A2F\",\"needsKey\":false,\"heldBy\":\"\"}]") == 0, "itself: %s", t + body_at(2));
    CHECK(P[2].fin, "closed after it");
    about[5] = 2; about[7] = 1; about[64] = 2;
    t = fetch(3, 40003, "GET /api/devices HTTP/1.1\r\n" HOST "\r\n");
    CHECK(strstr(t, "1.1.8 beta 2") && strstr(t, "\"needsKey\":true") && strstr(t, "\"heldBy\":\"another console\""), "held by a nameless one");
    memcpy(about + 73, "Laptop", 6);
    t = fetch(4, 40004, "GET /api/devices HTTP/1.1\r\n" HOST "\r\n");
    CHECK(strstr(t, "\"heldBy\":\"Laptop\""), "held by name");
    // The worst name fits.
    memset(about + 16, '"', 32);
    memset(about + 73, '\\', 24);
    t = fetch(0, 40005, "GET /api/devices HTTP/1.1\r\n" HOST "\r\n");
    CHECK(strcmp(t + strlen(t) - 2, "}]") == 0, "the longest answer is whole");
}

static void test_refusals(void) {
    static const struct { const char *req, *want; } k[] = {
        { "GET / HTTP/1.1\r\nHost: evil.example\r\n\r\n", "403" },
        { "GET / HTTP/1.1\r\nHost: 1.2.3.4.evil.example\r\n\r\n", "403" },
        { "GET / HTTP/1.1\r\nHost: evil.local.example:80\r\n\r\n", "403" },
        { "GET / HTTP/1.1\r\nhost:  DSPi-A7E8.local:80 \r\n\r\n", "200" },
        { "GET / HTTP/1.1\r\nHost: dspi\r\n\r\n", "200" },
        { "GET / HTTP/1.1\r\n\r\n", "200" },
        { "GET / HTTP/1.1\r\n" HOST "Origin: http://192.168.1.32\r\n\r\n", "200" },
        { "GET / HTTP/1.1\r\n" HOST "Origin: http://evil.example\r\n\r\n", "403" },
        { "GET / HTTP/1.1\r\n" HOST "Origin: null\r\n\r\n", "403" },
        { "POST / HTTP/1.1\r\n" HOST "\r\n", "405" },
        { "GET /etc/passwd HTTP/1.1\r\n" HOST "\r\n", "404" },
        { "GET /indexhtml HTTP/1.1\r\n" HOST "\r\n", "404" },
        { "GET /ws HTTP/1.1\r\n" HOST "\r\n", "400" },
        { "\r\nGET / HTTP/1.1\n" "Host: 192.168.1.32\n\n", "200" },
    };
    setup();
    for (unsigned i = 0; i < sizeof k / sizeof k[0]; i++) {
        const char *t = fetch(0, (uint16_t)(41000 + i), k[i].req);
        CHECK(strncmp(t + 9, k[i].want, 3) == 0 && P[0].fin, "case %u: %.12s, not %s", i, t, k[i].want);
        hang_up(0);
        tick(2100000);
    }
    // Long lines are cut, a cut Origin is foreign, and an endless head is ended.
    char big[1200];
    memset(big, 'a', sizeof big);
    int n = snprintf(big, 60, "GET / HTTP/1.1\r\n" HOST "Cookie: ");
    big[n] = 'a';
    memcpy(big + 1100, "\r\n\r\n", 5);
    CHECK(strncmp(fetch(0, 42000, big) + 9, "200", 3) == 0, "a long cookie does no harm");
    n = snprintf(big, 80, "GET / HTTP/1.1\r\n" HOST "Origin: http://192.168.1.32");
    big[n] = 'a';
    CHECK(strncmp(fetch(1, 42001, big) + 9, "403", 3) == 0, "a cut Origin is foreign");
    open_peer(2, 42002);
    memset(big, 'a', sizeof big);
    for (int i = 0; i < 9 && !P[2].rst; i++) say(2, big, 1000);
    CHECK(P[2].rst && W.st.bad == 1, "an endless head is ended");
    open_peer(3, 42003);
    say_s(3, "GET / HT");
    tick(9000000);
    CHECK(!P[3].rst, "a slow request is waited for");
    tick(1100000);
    CHECK(P[3].rst, "but not for ever");
}

static void test_many(void) {
    // A browser opens more connections than there are, all asking at once, with losses.
    for (int l = 0; l <= 20; l += 10) {
        setup();
        for (int i = 0; i < 5; i++) open_peer(i, (uint16_t)(43000 + i));
        lose = l;
        for (int i = 0; i < 5; i++) say_s(i, i == 3 ? "GET /api/devices HTTP/1.1\r\n" HOST "\r\n" : "GET / HTTP/1.1\r\n" HOST "\r\n");
        for (int k = 0; k < 900; k++) {
            tick(50000);
            bool all = true;
            for (int i = 0; i < 5; i++) all = all && P[i].fin;
            if (all) break;
        }
        for (int i = 0; i < 5; i++)
            CHECK(i == 3 || (P[i].n == body_at(i) + sizeof page && !memcmp(P[i].rx + body_at(i), page, sizeof page)),
                  "loss %d: page %d whole", l, i);
    }
    // Spare connections give way to a new one, busy ones do not.
    setup();
    for (int i = 0; i < 5; i++) open_peer(i, (uint16_t)(44000 + i));
    syn(5, 44005);
    run();
    CHECK(!P[5].open && !P[5].rst && W.st.full == 1, "full: no answer, so the browser asks again");
    tick(1000000);
    syn(5, 44005);
    run();
    int gone = 0;
    for (int i = 0; i < 5; i++) gone += P[i].rst;
    CHECK(gone == 1 && !P[5].open, "one spare connection is let go");
    syn(5, 44005);
    run();
    CHECK(P[5].open, "and the repeat gets it");
    // Other ports go to the TCP behind.
    P[6] = (Peer){ .port = 0 };
    uint16_t before = OTHER.st.closed_port;
    P[6].port = 45000;
    other = true;
    raw(45000, 5000, 1, 0, F_SYN, NULL, 0);
    other = false;
    CHECK(OTHER.st.closed_port == before + 1, "another port is not ours");
}

// Beside Bluetooth audio the file goes out two segments at a time, and not at all while it is held.
static void test_pace(void) {
    setup();
    web_srv_pace(&W, 10000);
    open_peer(0, 48000);
    say_s(0, "GET / HTTP/1.1\r\n" HOST "\r\n");
    uint32_t most = 0, t0 = now_us;
    while (!P[0].fin && now_us - t0 < 5000000) {
        uint32_t n = P[0].n, a = web_srv_next_us(&W, now_us);
        CHECK(a - now_us <= 10000, "the next piece is due in time");
        tick(a == now_us ? 100 : a - now_us);
        if (P[0].n - n > most) most = P[0].n - n;
    }
    CHECK(P[0].n == body_at(0) + sizeof page && !memcmp(P[0].rx + body_at(0), page, sizeof page), "paced: the page is whole");
    CHECK(most <= 1072 && now_us - t0 > 600000 && now_us - t0 < 1000000, "at the pace set (%u, %u us)", most, now_us - t0);
    open_peer(1, 48001);
    web_srv_hold(&W, now_us + 40000);
    say_s(1, "GET / HTTP/1.1\r\n" HOST "\r\n");
    uint32_t n = P[1].n;
    tick(35000);
    CHECK(P[1].n == n && n < 1000, "held: only the head went (%u)", n);
    tick(40000);
    CHECK(P[1].n > n, "and then the page goes on");
}

#define KEY "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
#define UP  "Connection: Upgrade\r\nUpgrade: websocket\r\nSec-WebSocket-Version: 13\r\n"
static void open_ws(int i, uint16_t port) {
    const char *t = fetch(i, port, "GET /ws?host=192.168.1.32 HTTP/1.1\r\n" HOST "Origin: http://192.168.1.32\r\n" UP KEY "\r\n");
    CHECK(strncmp(t, "HTTP/1.1 101", 12) == 0 && strstr(t, "Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=\r\n"),
          "the key of RFC 6455 1.3 is answered");
    CHECK(P[i].n == body_at(i) + 6 && !memcmp(P[i].rx + body_at(i), "\x81\x04" "dspi", 6), "and the greeting follows");
    P[i].n = 0;
}
static uint32_t ws_frame(uint8_t *o, uint8_t op, const uint8_t *d, uint16_t n) {
    static const uint8_t m[4] = { 0x37, 0xfa, 0x21, 0x3d };
    uint32_t h = 2;
    o[0] = (uint8_t)(0x80 | op);
    o[1] = (uint8_t)(0x80 | (n < 126 ? n : 126));
    if (n >= 126) { t_put16(o + 2, n); h = 4; }
    memcpy(o + h, m, 4);
    for (uint16_t i = 0; i < n; i++) o[h + 4 + i] = d[i] ^ m[i & 3];
    return h + 4 + n;
}

// Beside Bluetooth audio requests have a pace too: a console that starts asks for some eighty things one after the
// other, and their answers took all the air.
static void test_ask_pace(void) {
    setup();
    open_ws(0, 46100);
    open_ws(1, 46101);
    web_srv_pace(&W, 20000);
    uint8_t f[64], msg[20] = { CTRL_WIRE_SYNC };
    CtrlAddr a;
    uint16_t n = 0;
    uint32_t t0 = now_us;
    for (int k = 0; k < 20; k++) {
        say(k & 1, f, ws_frame(f, 2, msg, sizeof msg));
        uint32_t at = web_srv_next_us(&W, now_us);
        CHECK(at - now_us <= 20000, "the next request is due in time");
        if (k) CHECK(at != now_us && !web_srv_req(&W, now_us, &a, &n), "not at once, from whichever page");
        if (at != now_us) tick(at - now_us);
        CHECK(web_srv_next_us(&W, now_us) == now_us && web_srv_req(&W, now_us, &a, &n) && n == sizeof msg, "then it is offered");
        web_srv_send(&W, &a, msg, sizeof msg);
        web_srv_req_done(&W, now_us, &a);
        run();
    }
    CHECK(now_us - t0 >= 19 * 20000 && now_us - t0 < 25 * 20000, "twenty at the pace set (%u us)", now_us - t0);
    say(0, f, ws_frame(f, 2, msg, sizeof msg));
    CHECK(!web_srv_req(&W, now_us, &a, &n), "one waits");
    web_srv_pace(&W, 0);
    CHECK(web_srv_next_us(&W, now_us) == now_us && web_srv_req(&W, now_us, &a, &n), "the music ends: at once");
    web_srv_req_done(&W, now_us, &a);
    web_srv_pace(&W, 20000);
    tick(30000);
    say(0, f, ws_frame(f, 2, msg, sizeof msg));
    CHECK(web_srv_req(&W, now_us, &a, &n), "a single one after a rest does not wait");
}

// While sound waits for the headphones requests wait as well, but none longer than WEB_ASK_MAX_US: headphones out
// of range must not stop the console.
static void test_ask_hold(void) {
    setup();
    open_ws(0, 46150);
    web_srv_pace(&W, 20000);
    uint8_t f[64], msg[20] = { CTRL_WIRE_SYNC };
    CtrlAddr a;
    uint16_t n = 0;
    uint32_t fl = ws_frame(f, 2, msg, sizeof msg);
    say(0, f, fl);
    CHECK(web_srv_req(&W, now_us, &a, &n), "the first");
    web_srv_req_done(&W, now_us, &a);
    say(0, f, fl);
    tick(19000);
    web_srv_hold(&W, now_us + 40000);   // behind for a moment
    tick(39000);
    CHECK(!web_srv_req(&W, now_us, &a, &n) && web_srv_next_us(&W, now_us) != now_us, "held past its pace");
    tick(1100);
    CHECK(web_srv_req(&W, now_us, &a, &n) && web_srv_next_us(&W, now_us) == now_us, "then it is offered");
    for (int k = 0; k < 5; k++) {   // behind all the time, as wireless.c says it: at each pass, before the requests
        web_srv_req_done(&W, now_us, &a);
        say(0, f, fl);
        uint32_t t0 = now_us;
        while (now_us - t0 < 1000000) {
            web_srv_hold(&W, now_us + 40000);
            if (web_srv_req(&W, now_us, &a, &n)) break;
            uint32_t at = web_srv_next_us(&W, now_us);
            tick(at - now_us > 0 && at - now_us < 40000 ? at - now_us : 1000);
        }
        CHECK(now_us - t0 >= WEB_ASK_MAX_US - 1000 && now_us - t0 <= WEB_ASK_MAX_US + 2000, "answered all the same (%u us)", now_us - t0);
    }
    web_srv_req_done(&W, now_us, &a);
    tick(3000000);   // nothing asked for a while, then one while behind
    say(0, f, fl);
    web_srv_hold(&W, now_us + 40000);
    CHECK(web_srv_req(&W, now_us, &a, &n), "one after a rest does not wait");
    web_srv_req_done(&W, now_us, &a);
    web_srv_hold(&W, now_us + 40000);
    web_srv_pace(&W, 0);
    say(0, f, fl);
    CHECK(web_srv_req(&W, now_us, &a, &n), "nor does any without music");
}

// The clock wraps after 71 minutes. What was sent last before a long rest holds nothing back after it.
static void test_pace_rest(void) {
    static const uint32_t rest_min[] = { 1, 30, 37, 50, 70, 72 };
    for (unsigned k = 0; k < sizeof rest_min / sizeof rest_min[0]; k++) {
        setup();
        web_srv_pace(&W, 10000);
        open_ws(0, 46200);
        uint8_t f[64], msg[20] = { CTRL_WIRE_SYNC };
        CtrlAddr a;
        uint16_t n = 0;
        say(0, f, ws_frame(f, 2, msg, sizeof msg));
        CHECK(web_srv_req(&W, now_us, &a, &n), "the first request");
        web_srv_req_done(&W, now_us, &a);
        web_srv_hold(&W, now_us + 40000);
        hang_up(0);
        set_now(now_us + rest_min[k] * 60000000u);
        web_srv_drop(&W);
        open_ws(1, 46201);
        say(1, f, ws_frame(f, 2, msg, sizeof msg));
        CHECK(web_srv_req(&W, now_us, &a, &n), "a request after %u minutes", rest_min[k]);
        open_peer(2, 46202);
        say_s(2, "GET / HTTP/1.1\r\n" HOST "\r\n");
        for (int i = 0; i < 3000 && !P[2].fin; i++) tick(1000);
        CHECK(P[2].fin && P[2].n == body_at(2) + sizeof page, "the page after %u minutes (%u bytes)", rest_min[k], P[2].n);
    }
}

static void test_ws(void) {
    setup();
    open_ws(0, 46000);
    uint8_t msg[600], f[700];
    for (int i = 0; i < 600; i++) msg[i] = (uint8_t)(i * 3);
    msg[0] = CTRL_WIRE_SYNC;
    CtrlAddr a;
    uint16_t n = 0;
    CHECK(!web_srv_req(&W, now_us, &a, &n), "nothing asked yet");
    static const uint16_t sizes[] = { 1, 20, 125, 126, 300, 527, 528, 532 };
    for (unsigned k = 0; k < sizeof sizes / sizeof sizes[0]; k++) {
        uint32_t fl = ws_frame(f, 2, msg, sizes[k]);
        say(0, f, fl);
        const uint8_t *q = web_srv_req(&W, now_us, &a, &n);
        CHECK(q && n == sizes[k] && memcmp(q, msg, n) == 0 && web_addr(&a), "a request of %u bytes", sizes[k]);
        CHECK(P[0].wnd == 0, "nothing more is taken meanwhile");
        CHECK(web_srv_next_us(&W, now_us) == now_us, "and it is due");
        P[0].n = 0;
        CHECK(web_srv_room(&W, &a) && web_srv_send(&W, &a, msg, sizes[k]), "answered");
        web_srv_req_done(&W, now_us, &a);
        CHECK(!web_srv_req(&W, now_us, &a, &n), "once");
        run();
        uint32_t h = sizes[k] < 126 ? 2 : 4;
        CHECK(P[0].n == h + sizes[k] && P[0].rx[0] == 0x82 && !memcmp(P[0].rx + h, msg, sizes[k]), "the answer's frame");
        CHECK(P[0].wnd >= 536, "the window is open again (%u)", P[0].wnd);
    }
    uint32_t ip;
    uint16_t port;
    CHECK(web_srv_peer(&W, &a, &ip, &port) && ip == PEER_IP && port == 46000, "its real address");
    // Byte by byte, and with a ping in front.
    P[0].n = 0;
    uint32_t fl = ws_frame(f, 9, (const uint8_t *)"abc", 3);
    fl += ws_frame(f + fl, 2, (const uint8_t *)"\1\2", 2);   // no control message: ignored
    fl += ws_frame(f + fl, 1, (const uint8_t *)"\xA5text", 5);   // text: ignored
    fl += ws_frame(f + fl, 2, msg, 20);
    for (uint32_t i = 0; i < fl; i++) say(0, f + i, 1);
    CHECK(P[0].n == 5 && P[0].rx[0] == 0x8A && !memcmp(P[0].rx + 2, "abc", 3), "ping is answered");
    CHECK(web_srv_req(&W, now_us, &a, &n) && n == 20, "the request behind it is there");
    web_srv_req_done(&W, now_us, &a);
    // A full send buffer holds a request back instead of losing its answer.
    P[0].open = false;   // no acknowledgements
    int sent = 0;
    while (web_srv_send(&W, &a, msg, 532)) sent++;
    CHECK(sent == 2 && !web_srv_room(&W, &a), "two answers fill the buffer (%d)", sent);
    say(0, f, ws_frame(f, 2, msg, 20));
    CHECK(!web_srv_req(&W, now_us, &a, &n), "a request waits for room");
    P[0].open = true;
    P[0].segs = 1;
    for (int i = 0; i < 20; i++) tick(300000);
    CHECK(web_srv_req(&W, now_us, &a, &n) && n == 20, "and is offered once there is");
    web_srv_req_done(&W, now_us, &a);
    // Closing.
    P[0].n = 0;
    say(0, f, ws_frame(f, 8, NULL, 0));
    CHECK(closed_n == 1 && closed_a.ip == a.ip && closed_a.port == a.port && !web_srv_live(&W, &a), "its end is told once");
    CHECK(P[0].n == 2 && P[0].rx[0] == 0x88 && P[0].fin, "close is answered");
    CHECK(!web_srv_send(&W, &a, msg, 5), "nothing goes to it any more");
    // The same place again is another address.
    hang_up(0);
    tick(2100000);
    open_ws(0, 46001);
    say(0, f, ws_frame(f, 2, msg, 20));
    CtrlAddr b;
    CHECK(web_srv_req(&W, now_us, &b, &n) && b.port != a.port, "a new WebSocket is a new client");
    raw(P[0].port, 80, P[0].seq, P[0].ack, F_RST | F_ACK, NULL, 0);
    CHECK(closed_n == 2, "a reset ends it too");
    // Too many.
    for (int i = 0; i < 3; i++) open_ws(i, (uint16_t)(46010 + i));
    CHECK(strncmp(fetch(3, 46013, "GET /ws HTTP/1.1\r\n" HOST UP KEY "\r\n") + 9, "503", 3) == 0, "a fourth page is refused");
    web_srv_config(&W, false);
    run();
    CHECK(closed_n == 5 && P[0].rst && P[1].rst && P[2].rst, "switched off, all end");
    syn(5, 46020);
    CHECK(P[5].rst, "and the port is closed");
    // Bad frames.
    static const uint8_t bad[][10] = { { 0x82, 0x01, 1 }, { 0x02, 0x81, 1 }, { 0xC2, 0x81, 1 }, { 0x82, 0xFF, 0 },
                                       { 0x82, 0xFE, 0x02, 0x15, 1, 2, 3, 4 } };
    for (unsigned i = 0; i < 5; i++) {
        setup();
        open_ws(0, 47000);
        say(0, bad[i], 8);
        CHECK(closed_n == 1 && P[0].fin && W.st.bad == 1, "bad frame %u ends it", i);
    }
    // The link goes away.
    setup();
    open_ws(0, 47001);
    N.ip = 0;
    run();
    CHECK(closed_n == 1 && !web_srv_open(&W), "no address: every connection is gone");
}

static void fuzz(unsigned long rounds) {
    setup();
    static const char *const seeds[] = { "GET / HTTP/1.1\r\n" HOST "\r\n", "GET /ws HTTP/1.1\r\n" HOST UP KEY "\r\n",
                                         "GET /api/devices HTTP/1.1\r\n" HOST "If-None-Match: \"x\"\r\n\r\n" };
    uint8_t b[700];
    for (unsigned long r = 0; r < rounds; r++) {
        int i = (int)(rand32() % 7);
        if (!P[i].open || P[i].rst || P[i].fin || rand32() % 16 == 0) {
            if (P[i].open && !P[i].rst) raw(P[i].port, 80, P[i].seq, P[i].ack, rand32() & 1 ? F_RST | F_ACK : F_FIN | F_ACK, NULL, 0);
            syn(i, (uint16_t)(1024 + rand32() % 60000));
        } else {
            uint16_t n;
            uint32_t how = rand32() % 4;
            if (how == 0) {
                n = (uint16_t)(1 + rand32() % 536);
                for (uint16_t k = 0; k < n; k++) b[k] = (uint8_t)rand32();
            } else if (how == 1) {
                b[0] = CTRL_WIRE_SYNC;
                for (int k = 1; k < 520; k++) b[k] = (uint8_t)rand32();
                static uint8_t tmp[700];
                uint32_t fl = ws_frame(tmp, (uint8_t)(rand32() % 8 ? 2 : rand32() % 11), b, (uint16_t)(rand32() % 520));
                n = (uint16_t)(fl > 536 ? 536 : fl);
                memcpy(b, tmp, n);
            } else {
                const char *s = seeds[rand32() % 3];
                n = (uint16_t)strlen(s);
                memcpy(b, s, n);
                if (rand32() & 1) b[rand32() % n] = (uint8_t)rand32();
            }
            raw(P[i].port, 80, P[i].seq, P[i].ack, F_ACK | F_PSH, b, n);
        }
        for (int k = 0; k < 3; k++) {
            S.tx_eth_len = 0;
            web_srv_poll(&W, &S, now_us);
            capture();
        }
        for (int k = 0; k < PEERS; k++) if (P[k].open && !P[k].rst) P[k].seq = P[k].una, raw(P[k].port, 80, P[k].seq, P[k].ack, F_ACK, NULL, 0), P[k].n = 0;
        CtrlAddr a;
        uint16_t n;
        const uint8_t *q = web_srv_req(&W, now_us, &a, &n);
        if (q) {
            CHECK(n >= 1 && n <= WEB_MSG_MAX && q[0] == CTRL_WIRE_SYNC, "a request in bounds");
            web_srv_send(&W, &a, q, n);
            web_srv_req_done(&W, now_us, &a);
        }
        set_now(now_us + rand32() % 40000);
    }
    CHECK(W.st.requests > rounds / 100 && W.st.upgrades > 0, "the fuzz got through (%u requests, %u pages open)", W.st.requests, W.st.upgrades);
}

// The own network: every name leads here, and nothing but the way to the welcome page is served under a foreign one.
static void test_guests(void) {
    static const char *const to = "HTTP/1.1 302 Found\r\nLocation: http://192.168.1.32/welcome\r\n";
    static const struct { const char *req, *ok; } probe[] = {
        { "GET /generate_204 HTTP/1.1\r\nHost: connectivitycheck.gstatic.com\r\n\r\n", "204" },
        { "GET /gen_204 HTTP/1.1\r\nHost: www.google.com\r\n\r\n", "204" },
        { "GET /hotspot-detect.html HTTP/1.0\r\nHost: captive.apple.com\r\n\r\n", "<BODY>Success</BODY></HTML>" },
        { "GET /library/test/success.html HTTP/1.1\r\nHost: www.apple.com\r\n\r\n", "<BODY>Success</BODY></HTML>" },
        { "GET /connecttest.txt HTTP/1.1\r\nHost: www.msftconnecttest.com\r\n\r\n", "Microsoft Connect Test" },
        { "GET /ncsi.txt HTTP/1.1\r\nHost: www.msftncsi.com\r\n\r\n", "Microsoft NCSI" },
        { "GET /canonical.html HTTP/1.1\r\nHost: detectportal.firefox.com\r\n\r\n", "captive-portal\"/>" },
        { "GET /success.txt?ipv4 HTTP/1.1\r\nHost: detectportal.firefox.com\r\n\r\n", "success\n" },
    };
    static const char *const other[] = {
        "GET / HTTP/1.1\r\nHost: example.com\r\n\r\n",
        "GET /redirect HTTP/1.1\r\nHost: www.msftconnecttest.com\r\n\r\n",
        "GET /api/devices HTTP/1.1\r\nHost: evil.example\r\n\r\n",
        "GET /welcome?on HTTP/1.1\r\nHost: evil.example\r\n\r\n",
        "GET /ws HTTP/1.1\r\nHost: evil.example\r\nOrigin: http://evil.example\r\nUpgrade: websocket\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n",
        "POST /form HTTP/1.1\r\nHost: example.com\r\n\r\n",
    };
    setup();
    uint16_t port = 44000;
    const char *t;
#define ASK(req) (hang_up(0), tick(2100000), t = fetch(0, port++, req))
    guest = 0;
    CHECK(strncmp(ASK(probe[0].req) + 9, "403", 3) == 0, "at home a foreign name stays refused");
    CHECK(strncmp(ASK("GET /welcome HTTP/1.1\r\n" HOST "\r\n") + 9, "404", 3) == 0, "and there is no welcome");
    CHECK(strncmp(ASK("GET /welcome?app HTTP/1.1\r\n" HOST "\r\n") + 9, "404", 3) == 0 && guest == 0, "nor a way out of one");
    for (guest = 1; guest <= 3; guest++) {
        for (unsigned i = 0; i < sizeof other / sizeof *other; i++) {
            uint8_t g = guest;
            CHECK(strncmp(ASK(other[i]), to, strlen(to)) == 0 && P[0].fin && guest == g, "guest %u, foreign %u: %.40s", guest, i, t);
            CHECK(strcmp(t + body_at(0), "") == 0, "with nothing in it");
        }
        CHECK(strncmp(ASK("GET / HTTP/1.1\r\n" HOST "\r\n") + 9, "200", 3) == 0, "the console is there");
    }
    // Android's sign-in window: its next page opens the browser at the welcome's address, which leads to the console.
    // Until then the network must go on looking like one to sign in to, or the window closes by itself.
    guest = 1;
    CHECK(strncmp(ASK("GET /welcome?app HTTP/1.1\r\n" HOST "Origin: http://evil.example\r\n\r\n") + 9, "403", 3) == 0 && guest == 1,
          "a foreign page cannot ask for the browser");
    CHECK(strncmp(ASK("GET /welcome?app HTTP/1.1\r\n" HOST "\r\n") + 9, "204", 3) == 0 && P[0].fin && guest == 3, "on the way to the browser: %.40s", t);
    for (unsigned i = 0; i < sizeof probe / sizeof *probe; i++)
        CHECK(strncmp(ASK(probe[i].req), to, strlen(to)) == 0 && guest == 3, "question %u still leads to the welcome: %.40s", i, t);
    static const char *const home = "HTTP/1.1 302 Found\r\nLocation: http://192.168.1.32/\r\nContent-Length: 0\r\n";
    CHECK(strncmp(ASK("GET /welcome HTTP/1.1\r\n" HOST "\r\n"), home, strlen(home)) == 0 && P[0].fin && guest == 3, "and that to the console: %.80s", t);
    CHECK(strstr(t, "Cache-Control: no-store") && !strcmp(t + body_at(0), ""), "this time only");
    CHECK(strncmp(ASK("GET /welcome?on HTTP/1.1\r\n" HOST "\r\n") + 9, "200", 3) == 0 && guest == 2, "it can still go on the other way");
    guest = 1;
    for (unsigned i = 0; i < sizeof probe / sizeof *probe; i++)
        CHECK(strncmp(ASK(probe[i].req), to, strlen(to)) == 0, "a new device's question %u leads to the welcome: %.40s", i, t);
    CHECK(strncmp(ASK("GET /welcome HTTP/1.1\r\n" HOST "\r\n") + 9, "200", 3) == 0 && guest == 1, "seeing it changes nothing");
    CHECK(strncmp(ASK("GET /welcome?on HTTP/1.1\r\n" HOST "Origin: http://evil.example\r\n\r\n") + 9, "403", 3) == 0 && guest == 1,
          "a foreign page cannot go on for the user");
    CHECK(strncmp(ASK("GET /welcome?on HTTP/1.1\r\n" HOST "\r\n") + 9, "200", 3) == 0 && guest == 2, "going on does");
    for (unsigned i = 0; i < sizeof probe / sizeof *probe; i++) {
        ASK(probe[i].req);
        bool none = !strcmp(probe[i].ok, "204");
        const char *b = t + body_at(0);
        CHECK(none ? !strncmp(t + 9, "204", 3) && !*b
                   : !strncmp(t + 9, "200", 3) && strlen(b) >= strlen(probe[i].ok) && !strcmp(b + strlen(b) - strlen(probe[i].ok), probe[i].ok),
              "then question %u is answered: %s", i, t);
        CHECK(P[0].fin && strstr(t, "Cache-Control: no-store"), "and forgotten");
    }
#undef ASK
    guest = 0;
}

int main(int argc, char **argv) {
    unsigned long rounds = argc > 1 ? strtoul(argv[1], NULL, 0) : 20000ul;
    for (unsigned i = 0; i < sizeof page; i++) page[i] = (uint8_t)(i * 31 + (i >> 8));
    for (unsigned i = 0; i < sizeof list; i++) list[i] = (uint8_t)(i * 7);
    test_page();
    test_list_and_devices();
    test_refusals();
    test_guests();
    test_many();
    test_pace();
    test_ask_pace();
    test_ask_hold();
    test_pace_rest();
    test_ws();
    fuzz(rounds);
    fake_free(&F);
    for (int i = 0; i < PEERS; i++) free(P[i].rx);
    return test_summary("web_srv_test");
}
