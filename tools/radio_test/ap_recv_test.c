/*
 * ap_recv_test.c: the AirPlay receiver core (ap_recv.c) over the real net_tcp.c and net_ip.c, one
 * RTSP client simulated by hand: iPhone-shaped sessions, malformed input, link loss, and a fuzz loop.
 *   ap_recv_test [fuzz conversations]   (default 3,000)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ap_recv.h"
#include "fake_radio.h"
#include "net_ip.h"
#include "net_tcp.h"
#include "net_test_util.h"
#include "test_util.h"
#include "airplay_key.h"
#include "ap_recv_vectors.h"

static FakeRadio F;
static RadioBus B;
static RadioSvc S;
static NetIf N;
static NetTcp T;
static ApRecv A;

static const uint8_t MAC[6] = { 0x2C, 0xCF, 0x67, 0x9F, 0xA7, 0xE8 };
static const uint8_t PEER[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
static uint32_t IP, PEER_IP;
#define PORT   AP_PORT_RTSP
static uint16_t pport = 49152;

static uint32_t now_us = 1000;
static int kicks;
static uint32_t clock_fn(void) { return now_us; }
static void kick_fn(void) { kicks++; }

static bool udp_hook(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    (void)ctx, (void)n, (void)s;
    return ap_recv_udp(&A, u);
}

// ---- harness (as net_tcp_test.c) ----
static uint8_t out[RADIO_PKT_BYTES];
static uint16_t out_len;
typedef struct {
    uint8_t fl;
    uint16_t sport, dport, wnd, dlen;
    uint32_t seq, ack;
    const uint8_t *data;
} Seg;
static Seg o;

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
    N.on_udp = udp_hook;
    N.on_big_udp = udp_hook;
    net_tcp_init(&T, &N);
    memset(&A, 0x5A, sizeof A);   // ap_recv_start must not rely on zeroed memory
    A.tcp = &T;
    A.net = &N;
    A.key = &ap_airplay_key;
    A.now_us = clock_fn;
    A.kick = kick_fn;
    ap_recv_start(&A);
    set_now(1000);
}

static bool parse(void) {
    memset(&o, 0, sizeof o);
    const uint8_t *ip = out + 14;
    bool ok = out_len >= 54 && ip[9] == 6 && t_csum(ip, 20, 0) == 0 && t_get32(ip + 16) == PEER_IP;
    uint16_t tot = ok ? t_get16(ip + 2) : 0;
    const uint8_t *h = out + 34;
    uint16_t tl = (uint16_t)(tot - 20);
    ok = ok && t_csum(h, tl, t_pseudo(IP, PEER_IP, 6, tl)) == 0;
    CHECK(ok, "our segment is well formed");
    if (!ok) return false;
    uint16_t hl = (uint16_t)((h[12] >> 4) * 4);
    o.sport = t_get16(h);
    o.dport = t_get16(h + 2);
    o.seq = t_get32(h + 4);
    o.ack = t_get32(h + 8);
    o.fl = h[13];
    o.wnd = t_get16(h + 14);
    o.dlen = (uint16_t)(tl - hl);
    o.data = h + hl;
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

static bool deliver(const uint8_t *frame, uint16_t len) {
    uint16_t have = len < RADIO_ETH_MAX ? len : (uint16_t)RADIO_ETH_MAX;
    S.tx_eth_len = 0;
    if (len > RADIO_ETH_MAX) {   // radio_svc reads these whole into the lent buffer
        static _Alignas(4) uint8_t big[2048];
        memcpy(big, frame, len);
        net_eth_rx_big(&N, &S, big, len);
        return false;
    }
    if (!net_eth_filter(&N, frame, have < 14 ? have : 14, len)) return false;
    memcpy(radio_pkt + RADIO_ETH_OFF, frame, have);
    net_eth_rx(&N, &S, radio_pkt + RADIO_ETH_OFF, have, len);
    return capture();
}

static bool poll(void) {
    S.tx_eth_len = 0;
    net_tcp_poll(&T, &N, &S, now_us);
    return capture();
}

static uint8_t fr[2048];
static uint16_t fr_len;
#define F_FIN 0x01
#define F_SYN 0x02
#define F_RST 0x04
#define F_PSH 0x08
#define F_ACK 0x10

static uint16_t build(uint16_t sport, uint32_t seq, uint32_t ack, uint8_t fl, const uint8_t *d, uint16_t dlen) {
    t_eth(fr, MAC, PEER, 0x0800);
    uint8_t *h = fr + 34;
    memset(h, 0, 20);
    t_put16(h, sport);
    t_put16(h + 2, PORT);
    t_put32(h + 4, seq);
    t_put32(h + 8, ack);
    h[12] = 0x50;
    h[13] = fl;
    t_put16(h + 14, 65535);
    if (dlen) memcpy(h + 20, d, dlen);
    uint16_t tl = (uint16_t)(20 + dlen);
    t_put16(h + 16, t_csum(h, tl, t_pseudo(PEER_IP, IP, 6, tl)));
    t_ipv4(fr, 5, (uint16_t)(20 + tl), 6, PEER_IP, IP, 0x4000);
    fr_len = (uint16_t)(34 + tl);
    return fr_len;
}

// The client: what it has sent and had acknowledged, and what the receiver sent back.
static uint32_t p_seq, p_ack;
static char rx[16384];
static size_t rx_n;
static bool fin_in, rst_in;
static int steps;

static void take(void) {
    if (o.fl & F_RST) {
        rst_in = true;
        return;
    }
    bool news = o.dlen && o.seq == p_ack;
    if (news && rx_n + o.dlen < sizeof rx) {
        memcpy(rx + rx_n, o.data, o.dlen);
        rx_n += o.dlen;
    }
    if (news) p_ack += o.dlen;
    if ((o.fl & F_FIN) && o.seq + o.dlen == p_ack) {
        fin_in = true;
        p_ack++;
    }
    if (news || (o.fl & F_FIN)) {
        build(pport, p_seq, p_ack, F_ACK, NULL, 0);
        if (deliver(fr, fr_len)) take();
    }
}

// Runs the background job and TCP until both are quiet.
static void pump(void) {
    for (int i = 0; i < 20000; i++) {
        bool any = false;
        if (ap_recv_busy(&A)) {
            ap_recv_step(&A, now_us + 100);
            steps++;
            any = true;
        }
        set_now(now_us + 1000);
        while (poll()) {
            take();
            any = true;
        }
        if (!any && !net_tcp_owed(&T)) break;
    }
}

static void open_conn(void) {
    p_seq = 0x1000u + pport;
    rx_n = 0;
    fin_in = rst_in = false;
    build(pport, p_seq, 0, F_SYN, NULL, 0);
    deliver(fr, fr_len);
    p_seq++;
    CHECK(poll() && o.fl == (F_SYN | F_ACK), "SYN-ACK");
    p_ack = o.seq + 1;
    build(pport, p_seq, p_ack, F_ACK, NULL, 0);
    deliver(fr, fr_len);
    CHECK(T.state == TCP_ESTABLISHED && A.info.state == AP_ST_CONNECTED, "connected (state %u)", A.info.state);
}

// Sends bytes as segments of up to seg, resending whatever the receiver has not acknowledged.
static void send_bytes(const char *d, size_t n, uint16_t seg) {
    uint32_t base = p_seq;
    size_t off = 0;
    for (int guard = 0; off < n && guard < 100000; guard++) {
        uint16_t k = (uint16_t)(n - off < seg ? n - off : seg);
        build(pport, base + (uint32_t)off, p_ack, F_ACK | F_PSH, (const uint8_t *)d + off, k);
        if (deliver(fr, fr_len)) take();
        // What the receiver acknowledged is how far the next segment starts.
        uint32_t acked = T.rcv - base;
        pump();
        acked = T.rcv - base;
        if (T.state == TCP_CLOSED) break;
        off = acked;
    }
    p_seq = base + (uint32_t)off;
}

static void send_str(const char *s) { send_bytes(s, strlen(s), 536); }

// The receiver's next reply: rx up to the blank line (plus any body). Returns it, removed from rx.
static char reply[4096];
static bool next_reply(void) {
    char *e = NULL;
    for (size_t i = 0; i + 3 < rx_n; i++)
        if (memcmp(rx + i, "\r\n\r\n", 4) == 0) {
            e = rx + i + 4;
            break;
        }
    if (!e) {
        reply[0] = 0;
        return false;
    }
    size_t n = (size_t)(e - rx);
    const char *cl = strstr(rx, "Content-Length: ");
    if (cl && cl < e) n += (size_t)atoi(cl + 16);
    if (n >= sizeof reply || n > rx_n) n = rx_n < sizeof reply - 1 ? rx_n : sizeof reply - 1;
    memcpy(reply, rx, n);
    reply[n] = 0;
    memmove(rx, rx + n, rx_n - n);
    rx_n -= n;
    return true;
}

static bool has(const char *s) { return strstr(reply, s) != NULL; }

// One request, one reply.
static bool req(const char *s) {
    send_str(s);
    return next_reply();
}

static char sdp[2048];
static char announce[4096];
static void make_announce(int cseq, const char *key, const char *iv) {
    snprintf(sdp, sizeof sdp,
             "v=0\r\no=AirTunes 14232744959281153091 0 IN IP4 192.168.1.29\r\ns=AirTunes\r\ni=Test iPhone\r\n"
             "c=IN IP4 192.168.1.29\r\nt=0 0\r\nm=audio 0 RTP/AVP 96\r\na=rtpmap:96 AppleLossless\r\n"
             "a=fmtp:96 352 0 16 40 10 14 2 255 0 0 44100\r\na=rsaaeskey:%s\r\na=aesiv:%s\r\n"
             "a=min-latency:11025\r\na=max-latency:88200\r\n", key, iv);
    snprintf(announce, sizeof announce,
             "ANNOUNCE rtsp://192.168.1.32/14232744959281153091 RTSP/1.0\r\nContent-Length: %zu\r\n"
             "Content-Type: application/sdp\r\nCSeq: %d\r\nDACP-ID: 53C461C6D28C8281\r\nActive-Remote: 844203502\r\n"
             "User-Agent: AirPlay/980.77.1\r\n\r\n%s", strlen(sdp), cseq, sdp);
}

static char rq[8192];
static const char *simple(const char *method, int cseq, const char *extra) {
    snprintf(rq, sizeof rq,
             "%s %s RTSP/1.0\r\n%sCSeq: %d\r\nDACP-ID: 53C461C6D28C8281\r\nActive-Remote: 844203502\r\n"
             "User-Agent: AirPlay/980.77.1\r\n\r\n",
             method, strcmp(method, "OPTIONS") ? "rtsp://192.168.1.32/14232744959281153091" : "*", extra, cseq);
    return rq;
}

// RTP to the audio port: seq, RTP time, payload (first 32 bytes from p, rest filler).
static void rtp(uint16_t dport, uint32_t src, uint16_t seq, uint32_t ts, const uint8_t *p, uint16_t plen) {
    static uint8_t f[2048];
    uint8_t *d = f + 42;
    d[0] = 0x80;
    d[1] = 0x60;
    t_put16(d + 2, seq);
    t_put32(d + 4, ts);
    t_put32(d + 8, 0x12345678u);
    for (uint16_t i = 0; i < plen; i++) d[12 + i] = i < 32 && p ? p[i] : (uint8_t)i;
    uint16_t len = t_udp(f, MAC, PEER, src, IP, 53000, dport, (uint16_t)(12 + plen));
    deliver(f, len);
}

// ---- tests ----

static int cs;
static void to_record(void) {
    open_conn();
    CHECK(req(simple("OPTIONS", cs++, "")) && has("RTSP/1.0 200 OK") && has("Public: ANNOUNCE"), "OPTIONS");
    char ex[96];
    snprintf(ex, sizeof ex, "Apple-Challenge: %s\r\n", apv_chal);
    CHECK(req(simple("OPTIONS", cs++, ex)), "OPTIONS with challenge answered");
    char want[400];
    snprintf(want, sizeof want, "Apple-Response: %s\r\n", apv_resp);
    CHECK(has(want), "Apple-Response is the openssl signature of challenge, IP, MAC");
    make_announce(cs++, apv_key, apv_iv);
    CHECK(req(announce) && has("200 OK") && A.key_ready, "ANNOUNCE: key unwrapped (err %u)", A.info.err);
    CHECK(req(simple("SETUP", cs++, "Transport: RTP/AVP/UDP;unicast;mode=record;timing_port=62040;control_port=51132\r\n")) &&
          has("server_port=6000;control_port=6001;timing_port=6002") && has("Session: 1"), "SETUP: our ports");
    CHECK(req(simple("RECORD", cs++, "Range: npt=0-\r\nRTP-Info: seq=1;rtptime=0\r\n")) && has("Audio-Latency: 11025") &&
          A.info.state == AP_ST_RECORD, "RECORD");
}

static void test_session(void) {
    setup();
    cs = 0;
    to_record();
    CHECK(A.info.connect_us > 0 && A.info.sign_us > 0 && A.info.unwrap_us > 0, "connect %u us, sign %u, unwrap %u",
          A.info.connect_us, A.info.sign_us, A.info.unwrap_us);
    CHECK(A.info.job_worst_us <= 100, "every background step bounded (worst %u us of fake time)", A.info.job_worst_us);
    const char *vol = "volume: -20.000000\r\n";
    snprintf(announce, sizeof announce, "%s", simple("SET_PARAMETER", cs++, "Content-Length: 20\r\nContent-Type: text/parameters\r\n"));
    strcat(announce, vol);
    CHECK(req(announce) && has("200 OK") && A.info.volume_cdb == -2000, "volume -20 dB (%d)", A.info.volume_cdb);
    CHECK(req(simple("FLUSH", cs++, "RTP-Info: seq=38344;rtptime=2317288813\r\n")) && A.info.flushes == 1, "FLUSH");
    // Cover art far bigger than any buffer: read and dropped.
    static char art[200000];
    size_t h = (size_t)snprintf(art, 1024, "%s", simple("SET_PARAMETER", cs++, "RTP-Info: rtptime=2317260805\r\n"
                                                                    "Content-Length: 180224\r\nContent-Type: image/jpeg\r\n"));
    for (size_t i = 0; i < 180224; i++) art[h + i] = (char)(i * 31u);
    send_bytes(art, h + 180224, 536);
    CHECK(next_reply() && has("200 OK") && A.info.discarded == 180224, "image/jpeg body discarded (%u)", A.info.discarded);
    snprintf(announce, sizeof announce, "%s", simple("SET_PARAMETER", cs++, "Content-Length: 43\r\nContent-Type: text/parameters\r\n"));
    strcat(announce, "progress: 2312981361/2317268197/2324444185\r\n");
    CHECK(req(announce) && has("200 OK") && A.info.volume_cdb == -2000, "progress ignored");
    snprintf(announce, sizeof announce, "%s", simple("SET_PARAMETER", cs++, "Content-Length: 228\r\nContent-Type: application/x-dmap-tagged\r\n"));
    size_t k = strlen(announce);
    memset(announce + k, 'm', 228);
    send_bytes(announce, k + 228, 100);
    CHECK(next_reply() && has("200 OK"), "dmap ignored, sent in 100-byte segments");
    snprintf(announce, sizeof announce, "%s", simple("GET_PARAMETER", cs++, "Content-Length: 8\r\nContent-Type: text/parameters\r\n"));
    strcat(announce, "volume\r\n");
    CHECK(req(announce) && has("Content-Length: 20") && has("\r\n\r\nvolume: -20.000000\r\n"), "GET_PARAMETER volume");

    // RTP: 125 packets/s, sizes 44 to 1,424 B, one gap, one reordered, control and timing traffic.
    uint32_t t = now_us;
    uint16_t seq = 1000;
    for (int i = 0; i < 300; i++) {
        set_now(t + (uint32_t)((uint64_t)i * 352u * 1000000u / 44100u));
        uint16_t plen = (uint16_t)(32 + (i * 37) % (1424 - 44));
        if (i == 100) seq++;                                  // one lost
        if (i == 200) rtp(AP_PORT_AUDIO, PEER_IP, (uint16_t)(seq - 3), (uint32_t)(i - 3) * 352u, apv_good, 32);   // reordered
        rtp(AP_PORT_AUDIO, PEER_IP, seq++, (uint32_t)i * 352u, i == 150 ? apv_bad : apv_good, plen);
        if (i % 125 == 0) rtp(AP_PORT_CONTROL, PEER_IP, 7, 0, NULL, 8);
        if (i == 10) rtp(AP_PORT_TIMING, PEER_IP, 7, 0, NULL, 20);
        if (i == 20) rtp(AP_PORT_AUDIO, PEER_IP + 1, 1, 0, NULL, 20);   // someone else
        pump();
    }
    const ApRtpStats *r = &A.rtp;
    CHECK(r->packets == 301 && r->gaps == 1 && r->reorder == 1, "packets %u gaps %u reorder %u", r->packets, r->gaps,
          r->reorder);
    CHECK(r->largest == 12 + 32 + (uint16_t)((299 * 37) % 1380) || r->largest >= 1300, "largest %u", r->largest);
    CHECK(r->control == 3 && r->timing == 1 && r->foreign == 1, "control %u timing %u foreign %u", r->control, r->timing,
          r->foreign);
    CHECK(r->proofs_ok >= 2 && r->proofs_bad == 0, "key proofs: %u good, %u bad", r->proofs_ok, r->proofs_bad);
    CHECK(r->hist[0] == 300 && r->max_gap_us <= 8000, "8 ms arrivals in the first bin (max %u us)", r->max_gap_us);
    CHECK(r->worst_late_us > 23000 && r->worst_late_us < 25000, "worst lateness is the reordered packet, 3 frames (%u us)",
          r->worst_late_us);
    // A packet 30 ms late, then the bad-header proof.
    set_now(now_us + 38000);
    rtp(AP_PORT_AUDIO, PEER_IP, seq++, 300u * 352u, apv_good, 100);
    CHECK(r->worst_late_us >= 29000 && r->hist[2] == 1, "late packet seen (%u us)", r->worst_late_us);
    set_now(now_us + 1100000);
    rtp(AP_PORT_AUDIO, PEER_IP, seq++, 301u * 352u, apv_bad, 100);
    pump();
    CHECK(r->proofs_bad == 1, "a wrong header is caught");

    // Pause: FLUSH then TEARDOWN; resume: a new connection.
    CHECK(req(simple("FLUSH", cs++, "")) && has("200 OK"), "pause FLUSH");
    CHECK(req(simple("TEARDOWN", cs++, "")) && has("Connection: close"), "TEARDOWN");
    pump();
    CHECK(fin_in && A.info.state == AP_ST_IDLE, "receiver closes after TEARDOWN");
    build(pport, p_seq, p_ack, F_ACK | F_FIN, NULL, 0);
    deliver(fr, fr_len);
    p_seq++;
    pump();
    set_now(now_us + 3000000);
    pump();
    uint32_t pk = r->packets;
    rtp(AP_PORT_AUDIO, PEER_IP, seq++, 0, apv_good, 100);
    CHECK(r->packets == pk && r->foreign >= 2, "no session: RTP counted foreign");
    pport++;
    to_record();
    CHECK(A.info.sessions == 2 && A.info.state == AP_ST_RECORD, "resumed on a new connection");
}

static void test_malformed(void) {
    setup();
    cs = 0;
    open_conn();
    CHECK(req("GARBAGE\r\n\r\n") && has("400 Bad Request") && has("Connection: close"), "garbage: 400 and close");
    pump();
    CHECK(fin_in && A.info.bad == 1, "closed after garbage");

    setup();
    pport++;
    open_conn();
    static char longh[3000];
    memset(longh, 'x', sizeof longh);
    memcpy(longh, "X-Long: ", 8);
    memcpy(longh + 2995, "\r\n", 3);
    CHECK(req(simple("OPTIONS", 1, longh)) && has("200 OK") && has("CSeq: 1"), "a header past the line buffer is skipped");
    CHECK(req(simple("RECORD", 2, "")) && has("455"), "RECORD before SETUP: 455");
    CHECK(req(simple("SETUP", 3, "")) && has("455"), "SETUP before ANNOUNCE: 455");
    CHECK(req(simple("GET", 4, "")) && has("501"), "GET: 501");
    CHECK(req(simple("OPTIONS", 5, "Apple-Challenge: !!!!\r\n")) && has("400") && A.info.err == AP_E_CHALLENGE,
          "bad challenge: 400");
    make_announce(6, "QUJD", apv_iv);
    CHECK(req(announce) && has("400") && !A.key_ready && A.info.err == AP_E_KEY, "short key: 400");
    char badkey[400];
    snprintf(badkey, sizeof badkey, "%s", apv_key);
    badkey[10] = badkey[10] == 'A' ? 'B' : 'A';
    make_announce(7, badkey, apv_iv);
    CHECK(req(announce) && has("400") && A.info.err == AP_E_UNWRAP, "corrupt key: unwrap fails, 400");
    make_announce(8, apv_key, apv_iv);
    CHECK(req(announce) && has("200") && A.key_ready, "good key after bad ones");
    // A parameter body with one line far longer than the buffer.
    static char big[6000];
    size_t h = (size_t)snprintf(big, 1024, "%s", simple("SET_PARAMETER", 9, "Content-Length: 5000\r\nContent-Type: text/parameters\r\n"));
    memset(big + h, '7', 5000);
    memcpy(big + h, "volume: -1", 10);
    send_bytes(big, h + 5000, 536);
    CHECK(next_reply() && has("200") && A.info.volume_cdb == 0, "overlong body line ignored");
    // Two requests in one segment: the second waits for the first reply and is resent.
    char two[600];
    snprintf(two, sizeof two, "%s", simple("OPTIONS", 10, ""));
    strcat(two, simple("OPTIONS", 11, ""));
    send_str(two);
    CHECK(next_reply() && has("CSeq: 10") && next_reply() && has("CSeq: 11"), "pipelined requests both answered");
    CHECK(req(simple("OPTIONS", 12, "Content-Length: 99999999999\r\n")) && has("400") && has("Connection: close"),
          "absurd Content-Length: 400 and close");

    // No newline at all: nothing parsed, nothing held past the line buffer, the window stays open.
    setup();
    pport++;
    open_conn();
    static char bin[4000];
    for (size_t i = 0; i < sizeof bin; i++) bin[i] = (char)(i % 9 == 0 ? '\r' : 'A' + i % 26);
    send_bytes(bin, sizeof bin, 536);
    CHECK(T.rcv - p_seq == 0 && rx_n == 0 && T.state == TCP_ESTABLISHED, "binary without newlines: taken, no reply");
    CHECK(req("\n") && has("400"), "its end: 400");
}

static void test_second_client_and_link(void) {
    setup();
    cs = 0;
    to_record();
    uint16_t r0 = T.st.refused;
    build((uint16_t)(pport + 77), 1, 0, F_SYN, NULL, 0);
    CHECK(deliver(fr, fr_len) && (o.fl & F_RST), "second client: RST");
    CHECK(T.st.refused == r0 + 1 && A.info.state == AP_ST_RECORD, "first session untouched");

    // Link loss mid-session, and in the middle of an RSA job.
    net_tcp_drop(&T);
    CHECK(A.info.state == AP_ST_IDLE && !ap_recv_busy(&A), "link loss: idle, nothing owed");
    pport++;
    open_conn();
    char ex[96];
    snprintf(ex, sizeof ex, "Apple-Challenge: %s\r\n", apv_chal);
    build(pport, p_seq, p_ack, F_ACK | F_PSH, (const uint8_t *)simple("OPTIONS", 1, ex), (uint16_t)strlen(rq));
    deliver(fr, fr_len);
    for (int i = 0; i < 5; i++) ap_recv_step(&A, now_us);
    CHECK(ap_recv_busy(&A) && A.rsa.state == AP_RSA_BUSY, "signature in progress");
    net_tcp_drop(&T);
    CHECK(!ap_recv_busy(&A) && ap_recv_step(&A, now_us), "link loss drops the job");
    // The receiver stopped while connected: the connection is reset, the struct is free.
    pport++;
    open_conn();
    ap_recv_stop(&A);
    CHECK(poll() && (o.fl & F_RST) && T.lst[0].ops == NULL, "stop: RST, no listener");
}

// ---- fuzz: an iPhone session with bytes changed, cut and resegmented ----

static uint32_t rs = 4242;
static uint32_t rnd32(void) {
    rs ^= rs << 13;
    rs ^= rs >> 17;
    rs ^= rs << 5;
    return rs;
}

static void fuzz(long n) {
    static char script[8192];
    char ex[96];
    snprintf(ex, sizeof ex, "Apple-Challenge: %s\r\n", apv_chal);
    size_t k = 0;
    k += (size_t)snprintf(script + k, sizeof script - k, "%s", simple("OPTIONS", 0, ex));
    make_announce(1, apv_key, apv_iv);
    k += (size_t)snprintf(script + k, sizeof script - k, "%s", announce);
    k += (size_t)snprintf(script + k, sizeof script - k, "%s", simple("SETUP", 2, ""));
    k += (size_t)snprintf(script + k, sizeof script - k, "%s", simple("RECORD", 3, ""));
    k += (size_t)snprintf(script + k, sizeof script - k, "%s%s",
                          simple("SET_PARAMETER", 4, "Content-Length: 20\r\nContent-Type: text/parameters\r\n"),
                          "volume: -20.000000\r\n");
    k += (size_t)snprintf(script + k, sizeof script - k, "%s%s",
                          simple("GET_PARAMETER", 5, "Content-Length: 8\r\nContent-Type: text/parameters\r\n"), "volume\r\n");
    k += (size_t)snprintf(script + k, sizeof script - k, "%s", simple("TEARDOWN", 6, ""));
    static char m[8192];
    long replies = 0;
    for (long i = 0; i < n; i++) {
        setup();
        pport = (uint16_t)(40000 + i % 20000);
        open_conn();
        memcpy(m, script, k);
        size_t mk = k;
        int mode = (int)(rnd32() % 4);
        int edits = 1 + (int)(rnd32() % 8);
        for (int e = 0; e < edits; e++) {
            size_t at = rnd32() % mk;
            if (mode == 0) m[at] = (char)rnd32();
            else if (mode == 1) m[at] = "\r\n: 0=9-"[rnd32() % 8];
            else if (mode == 2) mk = at + 1;
            else m[at] ^= (char)(1u << (rnd32() % 8));
        }
        send_bytes(m, mk, (uint16_t)(1 + rnd32() % 536));
        // Packets in any state, from the peer and others.
        for (int j = 0; j < 4; j++) rtp((uint16_t)(AP_PORT_AUDIO + rnd32() % 3), PEER_IP, (uint16_t)rnd32(), rnd32(),
                                       apv_good, (uint16_t)(rnd32() % 1500));
        pump();
        if (rnd32() & 1) net_tcp_drop(&T);
        pump();
        replies += A.info.requests;
        CHECK(!ap_recv_busy(&A) || T.state != TCP_CLOSED, "fuzz %ld: nothing owed once closed", i);
    }
    printf("fuzz: %ld conversations, %ld requests answered\n", n, replies);
}

int main(int argc, char **argv) {
    long n = argc > 1 ? atol(argv[1]) : 3000;
    test_session();
    test_malformed();
    test_second_client_and_link();
    fuzz(n);
    fake_free(&F);
    return test_summary("ap_recv_test");
}
