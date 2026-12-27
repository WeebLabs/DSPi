/*
 * ap_recv_test.c: the AirPlay receiver core (ap_recv.c) and its playout (ap_play.c, alac_dec.c) over the
 * real net_tcp.c and net_ip.c, one RTSP client simulated by hand: sessions, malformed input, link loss, the
 * jitter ring, real encrypted ALAC played against a simulated output clock, and fuzz loops.
 *   ap_recv_test [fuzz conversations]   (default 3,000)
 *   ap_recv_test --replay FILE CAP LAT_MS   (arrivals "A us seq ts len" from a capture: the counters)
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ap_aes.h"
#include "ap_door.h"
#include "ap_play.h"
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
static ApPlay P;
static int vol_calls;
static void out_tick(uint32_t dt_us);
static void out_reset(void);
static uint32_t out_last;
static int16_t vol_cdb;
void ap_recv_volume(int16_t cdb) {
    vol_calls++;
    vol_cdb = cdb;
}

static const uint8_t MAC[6] = { 0x2C, 0xCF, 0x67, 0x9F, 0xA7, 0xE8 };
static const uint8_t PEER[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
static uint32_t IP, PEER_IP;
#define PORT   AP_PORT_RTSP
static uint16_t pport = 49152;

static uint32_t now_us = 1000;
static int kicks;
// ap_recv_source_busy() as airplay.c answers it: true while A2DP streams.
static bool bt_streaming;
bool ap_recv_source_busy(void) { return bt_streaming; }
// The shared region: RSA scratch, then the ring, as airplay.c leaves it past the lease and the playout;
// the ring runs on into the lent codec_dec block (U2), whose own buffer lets ASan catch a seam overrun.
#define U_RP2350 28608u   // 32,768 B less the lease (the playout has its own block)
#define U2_RP2350 18976u  // sizeof(CodecDecoder) on RP2350
static _Alignas(8) uint8_t ubuf[U_RP2350];
static _Alignas(8) uint8_t ubuf2[U2_RP2350];
static uint16_t ucap = U_RP2350, u2cap = U2_RP2350;
static uint16_t lat_ms;
typedef struct { uint16_t first, n; uint32_t at; } RsReq;
static RsReq rsq[4096];
static int rsq_n, bad_ctl;
static bool send_ctl_fn(const uint8_t *p, uint16_t n, uint32_t ip, uint16_t port, const uint8_t mac[6]);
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
    A.send_ctl = send_ctl_fn;
    // Each span ends at its buffer's end, so ASan sees any write past the seam or the ring's end.
    A.u = ubuf + ((sizeof ubuf - (ucap & ~3u)) & ~(size_t)3);
    A.u_cap = ucap;
    A.u2 = u2cap ? ubuf2 + ((sizeof ubuf2 - (u2cap & ~3u)) & ~(size_t)3) : NULL;
    A.u2_cap = u2cap;
    A.lat_ms = lat_ms;
    A.play = &P;
    memset(ubuf, 0xA5, sizeof ubuf);
    memset(ubuf2, 0xA5, sizeof ubuf2);
    memset(&P, 0x5A, sizeof P);
    rsq_n = bad_ctl = 0;
    vol_calls = 0;
    ap_recv_start(&A);
    set_now(1000);
    ap_play_init(&P, now_us);
    out_reset();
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

// The poll deadline: ap_recv_due() is true from ap_recv_next_us() on, and not before it.
static void next_check(const char *where) {
    if (!ap_recv_timed(&A)) return;
    uint32_t nx = ap_recv_next_us(&A, now_us);
    CHECK(ap_recv_due(&A, now_us) == (nx == now_us), "%s: next is now exactly when due", where);
    // Playing, the playout's pulls drive consumption: the receiver's own timers are resends and the idle end.
    CHECK(nx == now_us || ((int32_t)(nx - now_us) > 0 && !ap_recv_due(&A, nx - 1u) &&
                           (ap_recv_due(&A, nx) || nx == now_us + 30000u)),
          "%s: not due before next, due at it (or no timer)", where);
}

// Runs the background job and TCP until both are quiet, the outputs pulling up to now (a gap past 50 ms is
// the outputs stopped).
static void pump(void) {
    if (now_us - out_last > 50000u) out_last = now_us;
    for (; now_us - out_last >= 500u; out_last += 500u) out_tick(500);
    for (int i = 0; i < 20000; i++) {
        bool any = false;
        CHECK(!ap_recv_due(&A, now_us) || ap_recv_timed(&A), "pump: due implies timed");
        next_check("pump");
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
static const char *fmtp = "a=fmtp:96 352 0 16 40 10 14 2 255 0 0 44100\r\n";   // the line every sender sends
static void make_announce(int cseq, const char *key, const char *iv) {
    snprintf(sdp, sizeof sdp,
             "v=0\r\no=AirTunes 14232744959281153091 0 IN IP4 192.168.1.29\r\ns=AirTunes\r\ni=Test iPhone\r\n"
             "c=IN IP4 192.168.1.29\r\nt=0 0\r\nm=audio 0 RTP/AVP 96\r\na=rtpmap:96 AppleLossless\r\n"
             "%sa=rsaaeskey:%s\r\na=aesiv:%s\r\n"
             "a=min-latency:11025\r\na=max-latency:88200\r\n", fmtp, key, iv);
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

    // RTP: 125 packets/s, sizes 44 to 1,424 B, one gap, one reordered (past the 5 s holdoff), control and timing traffic.
    uint32_t t = now_us;
    uint16_t seq = 1000;
    for (int i = 0; i < 800; i++) {
        set_now(t + (uint32_t)((uint64_t)i * 352u * 1000000u / 44100u));
        uint16_t plen = (uint16_t)(32 + (i * 37) % (1424 - 44));
        if (i == 100) seq++;                                  // one lost
        if (i == 700) rtp(AP_PORT_AUDIO, PEER_IP, (uint16_t)(seq - 3), (uint32_t)(i - 3) * 352u, apv_good, 32);   // reordered
        rtp(AP_PORT_AUDIO, PEER_IP, seq++, (uint32_t)i * 352u, i == 150 ? apv_bad : apv_good, plen);
        if (i % 125 == 0) rtp(AP_PORT_CONTROL, PEER_IP, 7, 0, NULL, 8);
        if (i == 10) rtp(AP_PORT_TIMING, PEER_IP, 7, 0, NULL, 20);
        if (i == 20) rtp(AP_PORT_AUDIO, PEER_IP + 1, 1, 0, NULL, 20);   // someone else
        pump();
    }
    const ApRtpStats *r = &A.rtp;
    CHECK(r->packets == 801 && r->gaps == 1 && r->reorder == 1, "packets %u gaps %u reorder %u", r->packets, r->gaps,
          r->reorder);
    CHECK(r->largest == 12 + 32 + (uint16_t)((299 * 37) % 1380) || r->largest >= 1300, "largest %u", r->largest);
    CHECK(r->control == 7 && r->timing == 1 && r->foreign == 1, "control %u timing %u foreign %u", r->control, r->timing,
          r->foreign);
    CHECK(r->proofs_ok >= 6 && r->proofs_bad == 0, "key proofs: %u good, %u bad", r->proofs_ok, r->proofs_bad);
    // Arrivals in the first 5 s of the stream (627 packets) are not counted.
    CHECK(r->hist[0] > 150 && r->hist[0] < 200 && r->hist[0] + r->hist[1] + r->hist[2] == r->hist[0] && r->max_gap_us <= 8000,
          "8 ms arrivals after the holdoff in the first bin (%u, max %u us)", r->hist[0], r->max_gap_us);
    CHECK(r->worst_late_us > 23000 && r->worst_late_us < 25000, "worst lateness is the reordered packet, 3 frames (%u us)",
          r->worst_late_us);
    // A packet 30 ms late, then a second of packets with a bad header: the proof catches it.
    set_now(now_us + 38000);
    rtp(AP_PORT_AUDIO, PEER_IP, seq++, 800u * 352u, apv_good, 100);
    pump();   // arrival statistics are taken in by the job
    CHECK(r->worst_late_us >= 29000 && r->hist[2] == 1, "late packet seen (%u us)", r->worst_late_us);
    t = now_us;
    for (int i = 0; i < 150; i++) {
        set_now(t + (uint32_t)((uint64_t)i * 352u * 1000000u / 44100u));
        rtp(AP_PORT_AUDIO, PEER_IP, seq++, (801u + (uint32_t)i) * 352u, apv_bad, 100);
        pump();
    }
    CHECK(r->proofs_bad >= 1, "a wrong header is caught");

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

// AirPlay's doorman (airplay.c, radio/ap_door.c) accepted the connection and peeked at 8 bytes while the
// input switched: the receiver adopts it and the session runs exactly as one it accepted itself.
static ApDoor door;
static bool d_accept(void *ctx, uint32_t ip, uint16_t port) {
    (void)ctx, (void)ip, (void)port;
    return true;
}
static uint16_t d_recv(void *ctx, NetTcp *t, const uint8_t *d, uint16_t n) {
    (void)ctx, (void)t;
    return ap_door_peek(&door, d, n);
}
static uint16_t d_space(void *ctx) {
    (void)ctx;
    return (uint16_t)(AP_DOOR_PEEK_N - door.n);
}
static void d_event(void *ctx, NetTcp *t, uint8_t ev, uint8_t why) { (void)ctx, (void)t, (void)ev, (void)why; }
static const NetTcpOps DOOR_OPS = { d_accept, d_recv, d_space, d_event, NULL };

static void test_adopt(void) {
    for (int lost_update = 0; lost_update < 2; lost_update++) {
        setup();
        memset(&door, 0, sizeof door);
        door.st = AP_DOOR_PEEK;
        net_tcp_listen(&T, 0, AP_PORT_RTSP, &DOOR_OPS, NULL, door.buf, AP_DOOR_BUF);   // the lease ended: the doorman
        p_seq = 0x7000u;
        rx_n = 0;
        fin_in = rst_in = false;
        build(pport, p_seq, 0, F_SYN, NULL, 0);
        deliver(fr, fr_len);
        p_seq++;
        CHECK(poll() && o.fl == (F_SYN | F_ACK) && o.wnd == AP_DOOR_PEEK_N, "doorman SYN-ACK offers 8 (%u)", o.wnd);
        p_ack = o.seq + 1;
        build(pport, p_seq, p_ack, F_ACK, NULL, 0);
        deliver(fr, fr_len);
        char ex[96];
        snprintf(ex, sizeof ex, "Apple-Challenge: %s\r\n", apv_chal);
        const char *r1 = simple("OPTIONS", 1, ex);
        size_t n1 = strlen(r1);
        build(pport, p_seq, p_ack, F_ACK | F_PSH, (const uint8_t *)r1, (uint16_t)n1);
        deliver(fr, fr_len);
        CHECK(door.n == 8 && ap_door_peek_ok(&door) && T.rcv == p_seq + 8, "8 bytes peeked, the rest not acknowledged");
        CHECK(poll() && o.wnd == 0, "window shut while the switch runs (%u)", o.wnd);
        set_now(now_us + 30000);   // the input switch
        ap_recv_start(&A);
        ap_recv_adopt(&A, door.buf, door.n);
        CHECK(T.state == TCP_ESTABLISHED && A.info.state == AP_ST_CONNECTED, "adopted (state %u)", A.info.state);
        CHECK(poll() && o.wnd >= NET_TCP_MSS, "window update at once (%u)", o.wnd);
        if (lost_update) set_now(now_us + 400000);   // the update lost: the sender's zero-window probe finds it open
        p_seq += 8;
        send_bytes(r1 + 8, n1 - 8, 536);
        char want[400];
        snprintf(want, sizeof want, "Apple-Response: %s\r\n", apv_resp);
        CHECK(next_reply() && has("RTSP/1.0 200 OK") && has("CSeq: 1") && has(want), "the peeked OPTIONS is answered, signed");
        cs = 2;
        make_announce(cs++, apv_key, apv_iv);
        CHECK(req(announce) && has("200 OK") && A.key_ready, "ANNOUNCE after adoption (err %u)", A.info.err);
        CHECK(req(simple("SETUP", cs++, "Transport: RTP/AVP/UDP;unicast;mode=record;timing_port=62040;control_port=51132\r\n")) &&
                  has("Session: 1"),
              "SETUP");
        CHECK(req(simple("RECORD", cs++, "Range: npt=0-\r\nRTP-Info: seq=1;rtptime=0\r\n")) && A.info.state == AP_ST_RECORD,
              "RECORD after adoption");
    }
    // Nothing to adopt: a connection on another listener, or none, is left alone.
    setup();
    ap_recv_adopt(&A, (const uint8_t *)"OPTIONS ", 8);
    CHECK(A.info.state == AP_ST_IDLE && T.state == TCP_CLOSED, "no connection: nothing adopted");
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

    // The first sender left without a word (a phone out of range): after 30 s a new one takes its place.
    // One that still plays, though quiet here, keeps it.
    uint16_t old = pport;
    set_now(now_us + 29900000u);
    build((uint16_t)(old + 78), 1, 0, F_SYN, NULL, 0);
    CHECK(deliver(fr, fr_len) && (o.fl & F_RST) && !net_tcp_quiet(&T, now_us), "quiet for 29.9 s: still refused");
    set_now(now_us + 200000u);
    A.st.playing = true;
    build((uint16_t)(old + 79), 1, 0, F_SYN, NULL, 0);
    CHECK(deliver(fr, fr_len) && (o.fl & F_RST) && A.info.state == AP_ST_RECORD, "quiet but playing: refused");
    A.st.playing = false;
    pport = (uint16_t)(old + 80);
    cs = 0;
    uint16_t taken = T.st.accepted;
    to_record();
    CHECK(T.pport == pport && T.st.accepted == taken + 1, "gone: the new client has the receiver");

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

// A2DP streaming (wl_share.h): a new stream gets 453 at ANNOUNCE, SETUP or RECORD with no key work, a probe
// is still answered, a session already set up keeps its other requests, and the refusal ends with the phone's stream.
static void test_busy(void) {
    setup();
    cs = 0;
    bt_streaming = true;
    open_conn();
    char ex[96];
    snprintf(ex, sizeof ex, "Apple-Challenge: %s\r\n", apv_chal);
    CHECK(req(simple("OPTIONS", cs++, ex)) && has("200 OK") && has("Apple-Response: "), "busy: a probe is answered");
    CHECK(!ap_recv_playing(&A) && A.refused == 0 && !ap_recv_timed(&A), "busy: a probe is not a stream, no timers");
    make_announce(cs++, apv_key, apv_iv);
    uint32_t unwrap0 = A.info.unwrap_us;
    CHECK(req(announce) && has("RTSP/1.0 453 Not Enough Bandwidth") && has("CSeq: 1"), "busy: ANNOUNCE refused with 453");
    CHECK(!A.key_ready && A.info.unwrap_us == unwrap0 && A.info.err == AP_E_BUSY && A.refused == 1 &&
              A.info.state == AP_ST_CONNECTED && T.state == TCP_ESTABLISHED,
          "busy: no unwrap, state kept, connection kept (err %u, refused %u)", A.info.err, A.refused);
    CHECK(req(simple("SETUP", cs++, "Transport: RTP/AVP/UDP;unicast;mode=record\r\n")) && has("453") && A.refused == 2,
          "busy: SETUP refused with 453");
    bt_streaming = false;   // the phone suspended: no setting changes
    make_announce(cs++, apv_key, apv_iv);
    CHECK(req(announce) && has("200 OK") && A.key_ready && A.info.state == AP_ST_ANNOUNCED, "phone stopped: ANNOUNCE accepted");
    CHECK(req(simple("SETUP", cs++, "Transport: RTP/AVP/UDP;unicast;mode=record;control_port=51132\r\n")) && has("200 OK"),
          "SETUP accepted");
    bt_streaming = true;
    CHECK(req(simple("RECORD", cs++, "Range: npt=0-\r\nRTP-Info: seq=1;rtptime=0\r\n")) && has("453") &&
              A.info.state == AP_ST_SETUP && A.refused == 3, "busy again: RECORD refused, still set up");
    bt_streaming = false;
    CHECK(req(simple("RECORD", cs++, "Range: npt=0-\r\nRTP-Info: seq=1;rtptime=0\r\n")) && has("200 OK") &&
              A.info.state == AP_ST_RECORD, "RECORD accepted");
    CHECK(!ap_recv_playing(&A), "recording but no audio yet: not playing");
    uint32_t t = now_us;
    for (int i = 0; i < 40; i++) {
        set_now(t + (uint32_t)i * 7982u);   // 352 frames at 44.1 kHz
        rtp(AP_PORT_AUDIO, PEER_IP, (uint16_t)(1 + i), (uint32_t)i * 352u, apv_good, 200);
        pump();
    }
    CHECK(ap_recv_playing(&A) && ap_recv_timed(&A), "audio arriving: playing, timed");
    bt_streaming = true;   // not a new stream: the session's own requests go on
    CHECK(req(simple("OPTIONS", cs++, "")) && has("200 OK") && ap_recv_playing(&A), "playing: keepalive OPTIONS answered");
    snprintf(announce, sizeof announce, "%s", simple("SET_PARAMETER", cs++, "Content-Length: 20\r\nContent-Type: text/parameters\r\n"));
    strcat(announce, "volume: -12.000000\r\n");
    CHECK(req(announce) && has("200 OK") && A.info.volume_cdb == -1200 && vol_calls == 1 && vol_cdb == -1200,
          "playing: volume answered and handed on (%d calls)", vol_calls);
    bt_streaming = false;
    CHECK(req(simple("FLUSH", cs++, "RTP-Info: seq=41;rtptime=14080\r\n")) && has("200 OK") && !ap_recv_playing(&A),
          "FLUSH: not playing (a pause)");
    CHECK(ap_play_locked(&P, &A) && P.state == AP_PL_RUN, "paused: the playout stays locked, playing silence (%u)", P.state);
    t = now_us;
    for (int i = 0; i < 10; i++) {
        set_now(t + (uint32_t)i * 7982u);   // 352 frames at 44.1 kHz
        rtp(AP_PORT_AUDIO, PEER_IP, (uint16_t)(41 + i), (uint32_t)(40 + i) * 352u, apv_good, 200);
        pump();
    }
    CHECK(ap_recv_playing(&A), "resumed: playing");
    set_now(now_us + 6000000);   // the sender went quiet without a FLUSH
    pump();
    CHECK(!ap_recv_playing(&A), "5 s without audio: not playing");
    CHECK(req(simple("TEARDOWN", cs++, "")) && has("Connection: close"), "TEARDOWN");
    pump();
    CHECK(A.info.state == AP_ST_IDLE && !ap_recv_playing(&A) && !ap_recv_timed(&A), "after TEARDOWN: idle, no timers");
    CHECK(!ap_play_locked(&P, &A) && P.state == AP_PL_IDLE, "after TEARDOWN: the playout unlocked");
    CHECK(A.refused == 3, "refusals kept across the session (%u)", A.refused);
    ap_recv_clear(&A);
    CHECK(A.refused == 0, "clear zeroes the refusals");
}

static uint32_t rs = 4242;
static uint32_t rnd32(void) {
    rs ^= rs << 13;
    rs ^= rs >> 17;
    rs ^= rs << 5;
    return rs;
}

// ---- stage 5: the jitter ring, the simulated consumer and resends ----

static bool send_ctl_fn(const uint8_t *p, uint16_t n, uint32_t ip, uint16_t port, const uint8_t mac[6]) {
    if (n == 8 && p[0] == 0x80 && p[1] == 0xD5 && ip == PEER_IP && port == 51132 && memcmp(mac, PEER, 6) == 0 &&
        rsq_n < (int)(sizeof rsq / sizeof rsq[0])) {
        rsq[rsq_n].first = (uint16_t)(p[4] << 8 | p[5]);
        rsq[rsq_n].n = (uint16_t)(p[6] << 8 | p[7]);
        rsq[rsq_n].at = now_us;
        rsq_n++;
    } else {
        bad_ctl++;
    }
    return true;
}

static void udp_raw(uint16_t dport, const uint8_t *d, uint16_t n) {
    static uint8_t f[2048];
    memcpy(f + 42, d, n);
    deliver(f, t_udp(f, MAC, PEER, PEER_IP, IP, 53000, dport, n));
}

// ---- real ALAC packets, encrypted as a sender does (AES-128-CBC over whole blocks, IV fresh each packet) ----

static uint8_t sbox[256];
static uint8_t rotl8(uint8_t x, unsigned k) { return (uint8_t)(x << k | x >> (8 - k)); }
static uint8_t xt(uint8_t x) { return (uint8_t)(x << 1 ^ (x & 0x80 ? 0x1B : 0)); }
static void sbox_init(void) {
    uint8_t p = 1, q = 1;
    do {
        p = (uint8_t)(p ^ (uint8_t)(p << 1) ^ (p & 0x80 ? 0x1B : 0));
        q ^= (uint8_t)(q << 1);
        q ^= (uint8_t)(q << 2);
        q ^= (uint8_t)(q << 4);
        if (q & 0x80) q ^= 0x09;
        sbox[p] = (uint8_t)(q ^ rotl8(q, 1) ^ rotl8(q, 2) ^ rotl8(q, 3) ^ rotl8(q, 4) ^ 0x63);
    } while (p != 1);
    sbox[0] = 0x63;
}
static uint8_t rk[176];
static void aes_key(const uint8_t k[16]) {
    memcpy(rk, k, 16);
    uint8_t rc = 1;
    for (unsigned i = 16; i < 176; i += 4) {
        uint8_t t[4] = { rk[i - 4], rk[i - 3], rk[i - 2], rk[i - 1] };
        if (i % 16 == 0) {
            uint8_t u = t[0];
            t[0] = (uint8_t)(sbox[t[1]] ^ rc);
            t[1] = sbox[t[2]];
            t[2] = sbox[t[3]];
            t[3] = sbox[u];
            rc = xt(rc);
        }
        for (unsigned j = 0; j < 4; j++) rk[i + j] = (uint8_t)(rk[i - 16 + j] ^ t[j]);
    }
}
static void aes_enc(uint8_t b[16]) {
    for (unsigned j = 0; j < 16; j++) b[j] ^= rk[j];
    for (unsigned r = 1; r <= 10; r++) {
        uint8_t t[16];
        for (unsigned j = 0; j < 16; j++) t[j] = sbox[b[(j + 4 * (j % 4)) % 16]];   // SubBytes, ShiftRows
        for (unsigned c = 0; c < 4 && r < 10; c++) {
            uint8_t *x = t + 4 * c, a0 = x[0], a1 = x[1], a2 = x[2], a3 = x[3], e = (uint8_t)(a0 ^ a1 ^ a2 ^ a3);
            x[0] ^= (uint8_t)(e ^ xt((uint8_t)(a0 ^ a1)));
            x[1] ^= (uint8_t)(e ^ xt((uint8_t)(a1 ^ a2)));
            x[2] ^= (uint8_t)(e ^ xt((uint8_t)(a2 ^ a3)));
            x[3] ^= (uint8_t)(e ^ xt((uint8_t)(a3 ^ a0)));
        }
        for (unsigned j = 0; j < 16; j++) b[j] = (uint8_t)(t[j] ^ rk[16 * r + j]);
    }
}
static void cbc_enc(uint8_t *d, uint32_t n) {
    uint8_t iv[16];
    memcpy(iv, apv_aes_iv, 16);
    for (uint32_t k = 0; k + 16 <= n; k += 16) {
        for (unsigned j = 0; j < 16; j++) d[k + j] ^= iv[j];
        aes_enc(d + k);
        memcpy(iv, d + k, 16);
    }
}

// The test signal: a function of RTP time alone, noise whose amplitude (and so the packet size, about
// 700 to 1,100 B) steps from packet to packet.
static uint32_t sig_ts0;
static bool sig_full;       // full-scale noise: every packet an escape frame
static bool sig_tone;       // a loud 100 Hz tone, whose own steps are small: a larger one is a click
static uint16_t pkt_pad;    // packets padded with zeros to this length (ALAC ignores bytes past its end)
static int16_t sig(uint32_t ts, unsigned ch) {
    if (sig_tone) return (int16_t)lround((ch ? -16000.0 : 16000.0) * sin(6.283185307 * (double)(ts % 441u) / 441.0));
    uint32_t i = (ts - sig_ts0) / AP_FRAMES, h = (ts * 2654435761u) ^ (ch ? 0x9E3779B9u : 0u);
    h ^= h >> 15;
    h *= 0x85EBCA6Bu;
    h ^= h >> 13;
    if (sig_full) return (int16_t)h;
    int32_t amp = 48 << (i * 7u % 5u);
    return (int16_t)((int32_t)(h % (uint32_t)(2 * amp + 1)) - amp);
}

typedef struct { uint8_t *b; uint32_t pos; } BitW;
static void wb(BitW *w, uint32_t v, unsigned n) {
    for (unsigned i = n; i--;) {
        if ((v >> i) & 1u) w->b[w->pos >> 3] |= (uint8_t)(0x80u >> (w->pos & 7u));
        w->pos++;
    }
}
static void golomb_w(BitW *w, uint32_t n, unsigned k, unsigned esc) {
    uint32_t m = (1u << k) - 1u, q = k == 1 ? n : n / m, r = k == 1 ? 0 : n % m;
    if (q >= 9u) {
        wb(w, 0x1FFu, 9);
        wb(w, n, esc);
        return;
    }
    wb(w, (1u << q) - 1u, q);
    wb(w, 0, 1);
    if (k == 1) return;
    if (r == 0) wb(w, 0, k - 1);
    else wb(w, r + 1u, k);
}
// Residuals of an order-0 predictor are the samples: the adaptive Rice coder alone (alac_test.c has the rest).
static void rice_w(BitW *w, const int32_t *x, unsigned n) {
    uint32_t mb = 10, pb = 40, kb = 14, zmode = 0;
    for (unsigned i = 0; i < n;) {
        uint32_t f = x[i] >= 0 ? 2u * (uint32_t)x[i] : 2u * (uint32_t)(-(x[i] + 1)) + 1u;
        uint32_t k = 31u - (uint32_t)__builtin_clz((mb >> 9) + 3u);
        if (k > kb) k = kb;
        golomb_w(w, f - zmode, k, 17);   // after a zero run the next value is sent less one
        i++;
        mb = pb * f + mb - ((pb * mb) >> 9);
        if (f - zmode > 0xFFFFu) mb = 0xFFFFu;
        zmode = 0;
        if ((mb << 2) < 512u && i < n) {
            zmode = 1;
            k = (uint32_t)__builtin_clz(mb) - 24u + ((mb + 16u) >> 6);
            uint32_t z = 0;
            while (i + z < n && x[i + z] == 0 && z < 60000u) z++;
            golomb_w(w, z, k, 16);
            i += z;
            mb = 0;
        }
    }
}
// One stereo packet of AP_FRAMES frames at RTP time ts (fmtp 352 0 16 40 10 14 2): its length.
static uint16_t alac_pkt(uint8_t *b, uint32_t ts) {
    static int32_t x[2][AP_FRAMES];
    for (unsigned i = 0; i < AP_FRAMES; i++)
        for (unsigned c = 0; c < 2; c++) x[c][i] = sig(ts + i, c);
    memset(b, 0, 1500);
    BitW w = { b, 0 };
    wb(&w, 1, 3);   // CPE
    wb(&w, 0, 4 + 12 + 4);
    wb(&w, 0, 16);   // mixbits, mixres: left and right as they are
    for (unsigned c = 0; c < 2; c++) {
        wb(&w, 9, 8);        // mode 0, denominator shift 9
        wb(&w, 4u << 5, 8);  // pb factor 4, order 0
    }
    for (unsigned c = 0; c < 2; c++) rice_w(&w, x[c], AP_FRAMES);
    wb(&w, 7, 3);
    if ((w.pos + 7) / 8 > 8u + 4u * AP_FRAMES) {   // larger than raw: an escape frame
        memset(b, 0, 1500);
        w.pos = 0;
        wb(&w, 1, 3);
        wb(&w, 0, 4 + 12);
        wb(&w, 1, 4);
        for (unsigned i = 0; i < AP_FRAMES; i++)
            for (unsigned c = 0; c < 2; c++) wb(&w, (uint32_t)x[c][i] & 0xFFFFu, 16);
        wb(&w, 7, 3);
    }
    return (uint16_t)((w.pos + 7) / 8);
}

static uint16_t pkt(uint8_t *d, uint16_t seq, uint32_t ts) {
    d[0] = 0x80;
    d[1] = 0x60;
    t_put16(d + 2, seq);
    t_put32(d + 4, ts);
    t_put32(d + 8, 0x12345678u);
    uint16_t n = alac_pkt(d + 12, ts);
    if (n < pkt_pad) {
        memset(d + 12 + n, 0, (size_t)(pkt_pad - n));
        n = pkt_pad;
    }
    cbc_enc(d + 12, n);
    return (uint16_t)(12 + n);
}

// The encryption round-trips through the receiver's decryptor and the packet through the decoder.
static void test_alac_packets(void) {
    sbox_init();
    aes_key(apv_aes_key);
    ApAes128 k;
    ap_aes128_dec_key(&k, apv_aes_key);
    static uint8_t a[1600], b[1600];
    static int32_t u[AP_FRAMES], v[AP_FRAMES];
    unsigned bad = 0, lo = 0xFFFF, hi = 0;
    sig_ts0 = 777;
    for (uint32_t i = 0; i < 40; i++) {
        uint32_t ts = sig_ts0 + i * AP_FRAMES;
        uint16_t n = alac_pkt(a, ts);
        if (n < lo) lo = n;
        if (n > hi) hi = n;
        memcpy(b, a, n);
        cbc_enc(b, n);
        uint8_t iv[16];
        memcpy(iv, apv_aes_iv, 16);
        ap_aes128_cbc_dec(&k, iv, b, n / 16u);
        bad += memcmp(a, b, n) != 0;
        memset(b + n, 0, ALAC_PAD);
        AlacConfig c = { AP_FRAMES, 16, 40, 10, 14, 2 };
        AlacDec d;
        int r = alac_dec_init(&d, &c, u, v);
        r = r ? r : alac_dec_begin(&d, b, n);
        if (!r)
            do r = alac_dec_step(&d);
            while (r > 0);
        int16_t o[AP_FRAMES][2];
        if (r == 0) alac_dec_output(&d, o, AP_FRAMES);
        for (unsigned j = 0; r == 0 && j < AP_FRAMES; j++)
            if (o[j][0] != sig(ts + j, 0) || o[j][1] != sig(ts + j, 1)) r = -9;
        bad += r != 0;
    }
    CHECK(bad == 0, "test packets: encryption round-trips and ALAC decodes bit-exact (%u bad)", bad);
    printf("test ALAC packets: %u to %u B\n", lo, hi);
}

#define NP_MAX 10000
#define LOST   0xFFFFFFFFu
#define LEAD_FRAMES 1984u   // packets arrive about 45 ms ahead of the sender's sync "now"
static struct {
    int n;
    uint16_t seq0;
    uint32_t ts0;
    uint32_t arr[NP_MAX];   // arrival, us after the start, or LOST
    uint8_t dup[NP_MAX];
    uint32_t answer_us;     // resend replies this long after a request, 0 none
    uint32_t tail_us;
    double rate;            // sender clock against ours (arrivals scale by it)
    bool sync;
    uint32_t flush_at;      // FLUSH (RTP-Info seq flush_seq) at this time, 0 none
    uint16_t flush_seq;
    uint32_t teardown_at;   // TEARDOWN without a FLUSH at this time, 0 none
    uint32_t chal_at;       // OPTIONS with Apple-Challenge at this time, 0 none
    uint32_t garbage;       // fuzz: odds in 1000 of a junk control datagram each tick
    uint32_t age_at;        // at this time the stream is aged as if 71.6 min (start) and 31 min (clock) had passed
    bool aged_ok;           // 2 s after age_at: still locked, clock reference moved
    uint32_t blackout_at;   // a flash write: the main loop stops this long from here, 0 none
    uint32_t blackout_us;
    uint32_t stale_skip;    // slot 0's skip count moved by this before the lock (airplay.c reports it once)
    uint32_t skip_at, skip_n;   // from skip_at the outputs play skip_n frames dry
} sc;
static int order[NP_MAX];
static struct { uint16_t seq; uint32_t at; } pend[8192];
static int pend_n;
static uint32_t pkt_us(int i) { return (uint32_t)((uint64_t)(uint32_t)i * 352u * 1000000u / 44100u); }
static uint32_t S5(unsigned i) { return A.sess.n[i]; }

static void sc_reset(int n, uint32_t tail_us) {
    memset(&sc, 0, sizeof sc);
    sc.n = n;
    sc.seq0 = 1000;
    sc.ts0 = 5000;
    sc.tail_us = tail_us;
    sc.rate = 1.0;
    sc.sync = true;
    sig_ts0 = sc.ts0;
    for (int i = 0; i < n; i++) sc.arr[i] = pkt_us(i);
}

// The outputs as airplay.c drives them: the lock handshake (hold, then resync), pulls at 44.1 kHz trimmed
// by the playout's own ppm, and every frame checked against the signal at its RTP time. A frame may be
// the signal, the signal faded (same sign, no larger) or silence; anything else is wrong audio or time.
#define COVER_US 4000u
static struct {
    bool locked;
    double acc;
    uint32_t frames, exact, faded, wrong, locks;
    int32_t err_worst;   // |timing error| of the closed windows after the first two, us
    uint32_t skip_n, skip;   // dry frames still to play; skipped frames owed to the next pull
    bool skip_go;
    int32_t last, step;         // left: the last sample out and the largest step between two
} ov;
static void out_reset(void) {
    memset(&ov, 0, sizeof ov);
    ov.skip_n = sc.skip_n;
    out_last = now_us;
}
static void out_tick(uint32_t dt_us) {
    bool lk = ap_play_locked(&P, &A);
    if (lk && !ov.locked) {
        ap_play_hold(&P);
        ap_play_resync(&P);
        ov.locks++;
        ov.acc = 0;
        ov.skip += sc.stale_skip;
    }
    ov.locked = lk;
    if (lk) {
        ov.acc += (double)dt_us * 44100e-6 * (1.0 + (double)P.ppm * 1e-6);
        uint32_t n = (uint32_t)ov.acc;
        ov.acc -= n;
        if (ov.skip_n && ov.skip_go) {
            uint32_t s = n < ov.skip_n ? n : ov.skip_n;
            n -= s;
            ov.skip_n -= s;
            ov.skip += s;
        }
        while (n) {
            uint32_t k = n > 192u ? 192u : n, r0 = P.rts;
            int16_t o[192][2];
            ap_play_pull(&P, &A, o, k, now_us, COVER_US);
            ap_play_skipped(&P, ov.skip);   // the outputs' dry spell before these frames, seen after the write
            ov.skip = 0;
            for (uint32_t i = 0; i < k; i++) {
                int32_t d = abs(o[i][0] - ov.last);
                if (d > ov.step) ov.step = d;
                ov.last = o[i][0];
            }
            for (uint32_t i = 0; i < k; i++)
                for (unsigned c = 0; c < 2; c++) {
                    int32_t e = sig(r0 + i, c), g = o[i][c];
                    if (!g) continue;
                    if (g == e) ov.exact++;
                    else if ((g > 0) == (e > 0) && (g > 0 ? g < e : g > e)) ov.faded++;
                    else ov.wrong++;
                }
            ov.frames += k;
            n -= k;
        }
    }
    if (!lk) {   // the outputs go to silence without the playout
        if (abs(ov.last) > ov.step) ov.step = abs(ov.last);
        ov.last = 0;
    }
    if (ap_play_tick(&P, now_us) && P.st.windows > 2) {
        int32_t e = P.st.err_us < 0 ? -P.st.err_us : P.st.err_us;
        if (e > ov.err_worst) ov.err_worst = e;
    }
}

static int cmp_arr(const void *x, const void *y) {
    int a = *(const int *)x, b = *(const int *)y;
    if (sc.arr[a] != sc.arr[b]) return sc.arr[a] < sc.arr[b] ? -1 : 1;
    return a - b;
}

static void send_audio(int i) {
    static uint8_t d[1600];
    udp_raw(AP_PORT_AUDIO, d, pkt(d, (uint16_t)(sc.seq0 + i), sc.ts0 + 352u * (uint32_t)i));
}

static void send_resent(int i) {
    static uint8_t d[1600];
    d[0] = 0x80;
    d[1] = 0xD6;
    t_put16(d + 2, 1);
    udp_raw(AP_PORT_CONTROL, d, (uint16_t)(4 + pkt(d + 4, (uint16_t)(sc.seq0 + i), sc.ts0 + 352u * (uint32_t)i)));
}

static void send_sync(bool first, uint32_t t) {
    uint8_t d[20] = { first ? 0x90 : 0x80, 0xD4, 0, 7 };
    uint32_t now_ts = sc.ts0 + (uint32_t)((double)t * 0.0441 / sc.rate) - LEAD_FRAMES;
    t_put32(d + 4, now_ts - 77175u);
    t_put32(d + 8, 0xE0000000u + t / 1000u);
    t_put32(d + 16, now_ts);
    udp_raw(AP_PORT_CONTROL, d, 20);
}

// A request sent without pump(): its reply is taken as the stream runs.
static void send_req_inline(const char *r) {
    build(pport, p_seq, p_ack, F_ACK | F_PSH, (const uint8_t *)r, (uint16_t)strlen(r));
    if (deliver(fr, fr_len)) take();
    p_seq += (uint32_t)strlen(r);
}

// A record as ap_recv.c lays it out (ApRec), and where its bytes fell against the span ends.
typedef struct { uint32_t t, ts; uint16_t seq, len; } TRec;
static struct { unsigned fill, cross, hdr_end, end_cross, seen2; } seam;
static void check_ring(const char *where) {
    const ApStream *s = &A.st;
    bool two = A.u2 && s->seam < s->cap;
    CHECK(s->used <= s->cap && s->seam <= s->cap && s->cap <= A.u_cap + (A.u2 ? A.u2_cap : 0) &&
              (s->used == 0) == (s->have == 0 && s->raw == 0) && (s->dec & ~s->have) == 0,
          "%s: ring consistent (used %u cap %u)", where, s->used, s->cap);
    if (!s->on) return;
    for (unsigned k = 0; k < AP_IDX; k++) {
        if (!(s->have >> k & 1u)) continue;
        uint16_t off = s->idx[k], end = off < s->seam ? s->seam : s->cap;
        const TRec *r = (const TRec *)(const void *)(off < s->seam ? A.u + off : A.u2 + (off - s->seam));
        uint32_t sz = 12u + (((r->len & 0x0FFFu) + 3u) & ~3u);
        CHECK(end - off >= 12u && (r->seq & (AP_IDX - 1u)) == k, "%s: record header at %u inside its span", where, off);
        seam.seen2 += two && off >= s->seam;
        if (!two) continue;
        seam.fill += off + sz == s->seam;
        seam.cross += off < s->seam && off + sz > s->seam;
        seam.hdr_end += off + 12u == s->seam;
        seam.end_cross += off >= s->seam && off + sz > s->cap;
    }
}

static void stream_run(void) {
    for (int i = 0; i < sc.n; i++) order[i] = i;
    qsort(order, (size_t)sc.n, sizeof order[0], cmp_arr);
    uint32_t t0 = now_us, last = 0;
    for (int i = 0; i < sc.n; i++)
        if (sc.arr[i] != LOST && sc.arr[i] > last) last = sc.arr[i];
    int k = 0, seen = rsq_n;
    uint32_t next_sync = 0;
    bool first_sync = true, flushed = false, chal = false, down = false;
    pend_n = 0;
    out_reset();
    for (uint32_t t = 0; t <= last + sc.tail_us; t += 500) {
        set_now(t0 + t);
        while (k < sc.n && sc.arr[order[k]] <= t) {
            send_audio(order[k]);
            if (sc.dup[order[k]]) send_audio(order[k]);
            k++;
        }
        if (sc.sync && t >= next_sync && t <= last) {
            send_sync(first_sync, t);
            first_sync = false;
            next_sync += 1000000u;
        }
        if (sc.flush_at && !flushed && t >= sc.flush_at) {
            char ex[64];
            snprintf(ex, sizeof ex, "RTP-Info: seq=%u;rtptime=0\r\n", sc.flush_seq);
            send_req_inline(simple("FLUSH", cs++, ex));
            flushed = true;
        }
        if (sc.teardown_at && !down && t >= sc.teardown_at) {
            send_req_inline(simple("TEARDOWN", cs++, ""));
            down = true;
        }
        if (sc.chal_at && !chal && t >= sc.chal_at) {
            char ex[96];
            snprintf(ex, sizeof ex, "Apple-Challenge: %s\r\n", apv_chal);
            send_req_inline(simple("OPTIONS", cs++, ex));
            chal = true;
        }
        if (sc.age_at && t == sc.age_at) {
            A.st.start_t = now_us;   // the same as 2^32 us ago
            A.st.ref_t -= 0x70000000u;
            A.st.ref_base += (int32_t)((int64_t)A.sess.ppm_x100 * 0x70000000 / 100000000);
        }
        if (sc.age_at && t == sc.age_at + 2000000u)
            sc.aged_ok = A.st.locked && !A.st.hold && now_us - A.st.ref_t < 2000000u;
        if (sc.garbage && rnd32() % 1000u < sc.garbage) {
            uint8_t g[64];
            uint16_t gn = (uint16_t)(rnd32() % sizeof g);
            for (uint16_t j = 0; j < gn; j++) g[j] = (uint8_t)rnd32();
            if (gn > 1) g[1] = (uint8_t)(rnd32() & 1 ? 0xD6 : 0xD4);
            udp_raw((uint16_t)(AP_PORT_AUDIO + rnd32() % 2), g, gn);
        }
        for (int j = 0; j < pend_n;) {
            if ((int32_t)(now_us - pend[j].at) >= 0) {
                int i = (uint16_t)(pend[j].seq - sc.seq0);
                if (i < sc.n) send_resent(i);
                pend[j] = pend[--pend_n];
            } else {
                j++;
            }
        }
        while (poll()) take();
        if (sc.blackout_at && t >= sc.blackout_at && t < sc.blackout_at + sc.blackout_us) {
            if (t == sc.blackout_at) ap_play_hold(&P);   // airplay_flash_restart(); outputs and job stop
            ov.locked = false;                            // the lock handshake runs again after it
            continue;
        }
        for (int g = 0; g < 64 && ap_recv_busy(&A); g++) ap_recv_step(&A, now_us + 100);
        if (sc.skip_n && t >= sc.skip_at) ov.skip_go = true;
        out_tick(500);
        out_last = now_us;
        for (int g = 0; g < 64 && ap_recv_busy(&A); g++) ap_recv_step(&A, now_us + 100);
        next_check("stream");
        while (poll()) take();
        for (; seen < rsq_n; seen++)
            for (uint16_t q = 0; sc.answer_us && q < rsq[seen].n && pend_n < (int)(sizeof pend / sizeof pend[0]); q++) {
                pend[pend_n].seq = (uint16_t)(rsq[seen].first + q);
                pend[pend_n].at = now_us + sc.answer_us;
                pend_n++;
            }
        check_ring("stream");
    }
}

// The playout's invariants after a stream: no wrong sample, nothing refused or run dry, every packet played
// heard whole (fades aside), and the resyncs expected (-1 any).
static void ov_check(const char *what, int resyncs) {
    CHECK(ov.wrong == 0 && P.st.bad == 0 && P.st.dry == 0, "%s: %u wrong samples, %u refused, %u dry", what, ov.wrong,
          P.st.bad, P.st.dry);
    CHECK((double)(ov.exact + ov.faded) >= 0.99 * 2.0 * AP_FRAMES * S5(AP_S_PLAYED), "%s: %u samples heard for %u packets",
          what, ov.exact + ov.faded, S5(AP_S_PLAYED));
    CHECK(resyncs < 0 || P.st.resyncs == (uint32_t)resyncs, "%s: %u resyncs (want %d)", what, P.st.resyncs, resyncs);
    if (!getenv("AP_VERBOSE")) return;
    printf("  %s: %u frames out, %u samples exact, %u faded, %u wrong; resyncs %u dry %u bad %u late %u, ppm %.1f, "
           "worst window error %d us, fill min %u, units %u worst %u us\n", what, ov.frames, ov.exact, ov.faded, ov.wrong,
           P.st.resyncs, P.st.dry, P.st.bad, P.st.late, (double)P.ppm, ov.err_worst, P.st.fill_min, P.st.units,
           P.st.unit_worst_us);
}

static void s5_begin2(uint16_t cap, uint16_t cap2, uint16_t lat) {
    ucap = cap;
    u2cap = cap2;
    lat_ms = lat;
    setup();
    pport++;
    cs = 0;
    to_record();
    rsq_n = 0;
}
static void s5_begin(uint16_t cap, uint16_t lat) { s5_begin2(cap, U2_RP2350, lat); }

static void expect_hyp(const unsigned want[AP_HYP], const char *what) {
    for (unsigned k = 0; k < AP_HYP; k++) {
        uint32_t got = S5(AP_S_HYP_MISS0 + k);
        CHECK(got + 1u >= want[k] && got <= want[k] + 1u, "%s: depth %u misses %u (want %u)", what, k, got, want[k]);
    }
}

static void test_stream_steady(void) {
    // A short latency (40 ms), small jitter, syncs: everything plays.
    s5_begin(U_RP2350, 40);
    sc_reset(1000, 6000000u);
    for (int i = 0; i < sc.n; i++) sc.arr[i] += (uint32_t)(i * 7919) % 3000u;
    stream_run();
    ov_check("stream_steady 1", 1);
    CHECK(S5(AP_S_STARTS) == 1 && S5(AP_S_ARRIVED) == 1000 && S5(AP_S_STORED) == 1000 && S5(AP_S_PLAYED) == 1000,
          "steady: 1000 stored and played (stored %u played %u)", S5(AP_S_STORED), S5(AP_S_PLAYED));
    CHECK(S5(AP_S_MISSED) == 0 && S5(AP_S_UNDERRUNS) == 0 && S5(AP_S_LATE) == 0 && S5(AP_S_OVERFLOW) == 0 &&
          S5(AP_S_DEC_LATE) == 0, "steady: no miss %u, underrun %u, late %u, overflow %u, decrypt late %u",
          S5(AP_S_MISSED), S5(AP_S_UNDERRUNS), S5(AP_S_LATE), S5(AP_S_OVERFLOW), S5(AP_S_DEC_LATE));
    CHECK(S5(AP_S_DECRYPTED) == 1000 && A.rtp.proofs_ok >= 7 && A.rtp.proofs_bad == 0, "steady: all decrypted, proofs %u",
          A.rtp.proofs_ok);
    CHECK(S5(AP_S_SYNC) == 8 && A.sess.min[AP_X_SLAT] == 77175 && A.sess.max[AP_X_SLAT] == 77175, "syncs %u, sender latency %d",
          S5(AP_S_SYNC), A.sess.max[AP_X_SLAT]);
    CHECK(!A.st.playing && A.st.used == 0 && A.sess.max[AP_X_BYTES] <= (int32_t)A.st.cap, "stream ended, ring empty");
    CHECK(rsq_n == 0 && bad_ctl == 0, "no resend requests (%d)", rsq_n);
    unsigned zero[AP_HYP] = { 0 };
    expect_hyp(zero, "steady");
    uint32_t fill = 0;
    for (unsigned b = 0; b < AP_FILL_BINS; b++) fill += S5(AP_S_FILL0 + b);
    CHECK(fill == 1000 && S5(AP_S_FILL0) == 0, "fill histogram sampled once a packet (%u)", fill);

    // RP2350 ring, iPhone-like bursts of three: still nothing lost.
    s5_begin(U_RP2350, 0);
    sc_reset(1000, 6000000u);
    for (int i = 0; i < sc.n; i++) sc.arr[i] = pkt_us(i - i % 3);
    stream_run();
    ov_check("stream_steady 2", 1);
    printf("RP2350 ring %u B: default latency %u ms, peak %d B in %d packets\n", A.st.cap, ap_recv_default_ms(&A),
           A.sess.max[AP_X_BYTES], A.sess.max[AP_X_PKTS]);
    CHECK(S5(AP_S_PLAYED) == 1000 && S5(AP_S_MISSED) == 0 && S5(AP_S_OVERFLOW) == 0, "bursts: all played (missed %u)",
          S5(AP_S_MISSED));
}

static void test_stream_loss(void) {
    // Depths count only packets judged after the 5 s holdoff: of the ten lost, 637 to 937.
    unsigned four[AP_HYP] = { 4, 4, 4, 4, 4, 4, 4 };
    // 1% loss, nobody answers: two requests each, nine one-packet underruns (packet 37 falls while the stream settles).
    s5_begin(U_RP2350, 100);
    sc_reset(1000, 6000000u);
    for (int i = 37; i < sc.n; i += 100) sc.arr[i] = LOST;
    stream_run();
    ov_check("stream_loss 1", 1);
    CHECK(S5(AP_S_PLAYED) == 990 && S5(AP_S_MISSED) == 9 && S5(AP_S_UNDERRUNS) == 9 && A.sess.max[AP_X_RUN] == 1,
          "loss: played %u missed %u underruns %u longest %d", S5(AP_S_PLAYED), S5(AP_S_MISSED), S5(AP_S_UNDERRUNS),
          A.sess.max[AP_X_RUN]);
    CHECK(S5(AP_S_RS_REQ) == 20 && S5(AP_S_RS_ASKED) == 20 && S5(AP_S_RS_GOT) == 0, "loss: 20 requests (%u)", S5(AP_S_RS_REQ));
    CHECK(rsq_n == 20 && rsq[0].first == sc.seq0 + 37 && rsq[0].n == 1 && rsq[1].first == sc.seq0 + 37 &&
          rsq[1].at - rsq[0].at >= 30000u && rsq[1].at - rsq[0].at <= 31000u, "loss: request, then one more 30 ms later");
    expect_hyp(four, "loss");
    CHECK(S5(AP_S_HYP_EV0) == 4 && S5(AP_S_HYP_EV0 + 6) == 4, "loss: four events at every depth");

    // Answered after 5 ms: nothing missed, one request each.
    s5_begin(U_RP2350, 100);
    sc_reset(1000, 6000000u);
    for (int i = 37; i < sc.n; i += 100) sc.arr[i] = LOST;
    sc.answer_us = 5000;
    stream_run();
    ov_check("stream_loss 2", 1);
    CHECK(S5(AP_S_PLAYED) == 1000 && S5(AP_S_MISSED) == 0 && S5(AP_S_RS_REQ) == 10 && S5(AP_S_RS_GOT) == 10 &&
          S5(AP_S_RS_USEFUL) == 10, "resend: played %u, requests %u, got %u, useful %u", S5(AP_S_PLAYED), S5(AP_S_RS_REQ),
          S5(AP_S_RS_GOT), S5(AP_S_RS_USEFUL));
    unsigned zero[AP_HYP] = { 0 };
    expect_hyp(zero, "resend");

    // Answered after 150 ms with 100 ms of latency: both copies come too late.
    s5_begin(U_RP2350, 100);
    sc_reset(1000, 6000000u);
    for (int i = 37; i < sc.n; i += 100) sc.arr[i] = LOST;
    sc.answer_us = 150000;
    stream_run();
    ov_check("stream_loss 3", 1);
    CHECK(S5(AP_S_MISSED) == 9 && S5(AP_S_RS_REQ) == 20 && S5(AP_S_RS_GOT) == 20 && S5(AP_S_RS_USEFUL) == 0 &&
          S5(AP_S_LATE) == 20, "late resends: missed %u, requests %u, got %u, useful %u, late %u", S5(AP_S_MISSED),
          S5(AP_S_RS_REQ), S5(AP_S_RS_GOT), S5(AP_S_RS_USEFUL), S5(AP_S_LATE));
    unsigned want[AP_HYP] = { 4, 4, 4, 4, 0, 0, 0 };   // best copy about 158 ms late
    expect_hyp(want, "late resends");
}

// After a pause (FLUSH, then a new stream 2 s on) a packet lost 160 ms into the new stream is a miss
// and an underrun: only the session's first settling is exempt.
static void test_restart_misses(void) {
    s5_begin(U_RP2350, 100);
    sc_reset(1000, 6000000u);
    for (int i = 400; i < sc.n; i++) sc.arr[i] = pkt_us(i) + 2000000u;
    sc.arr[420] = LOST;
    sc.flush_at = pkt_us(400);
    sc.flush_seq = (uint16_t)(sc.seq0 + 400);
    stream_run();
    ov_check("restart misses", 2);
    CHECK(S5(AP_S_STARTS) == 2 && S5(AP_S_MISSED) == 1 && S5(AP_S_UNDERRUNS) == 1, "restart: starts %u missed %u underruns %u",
          S5(AP_S_STARTS), S5(AP_S_MISSED), S5(AP_S_UNDERRUNS));
}

static void test_stream_reorder_dup(void) {
    s5_begin(U_RP2350, 100);
    sc_reset(1000, 6000000u);
    for (int i = 10; i + 1 < sc.n; i += 50) sc.arr[i] = pkt_us(i + 1) + 2000u;
    for (int i = 5; i < sc.n; i += 10) sc.dup[i] = 1;
    stream_run();
    ov_check("stream_reorder_dup 1", 1);
    CHECK(S5(AP_S_PLAYED) == 1000 && S5(AP_S_MISSED) == 0 && S5(AP_S_DUP) == 100, "reorder and dup: played %u, dup %u",
          S5(AP_S_PLAYED), S5(AP_S_DUP));
    CHECK(S5(AP_S_RS_REQ) == 20, "reorder: one request each, none repeated (%u)", S5(AP_S_RS_REQ));
}

static void test_stream_stall(void) {
    // Packets 700 to 824 (a second, past the holdoff) all arrive with 825: what was due meanwhile is late.
    s5_begin(U_RP2350, 143);
    sc_reset(1000, 6000000u);
    for (int i = 700; i < 825; i++) sc.arr[i] = pkt_us(825);
    stream_run();
    ov_check("stream_stall 1", 1);
    // 109: the playout gives a packet up AP_GIVEUP frames (4.4 ms) before the outputs reach it, one more than at its due time.
    CHECK(S5(AP_S_LATE) == 109 && S5(AP_S_MISSED) == 109 && S5(AP_S_UNDERRUNS) == 1 && A.sess.max[AP_X_RUN] == 109 &&
          S5(AP_S_OVERFLOW) == 0, "stall: late %u missed %u underruns %u longest %d overflow %u", S5(AP_S_LATE),
          S5(AP_S_MISSED), S5(AP_S_UNDERRUNS), A.sess.max[AP_X_RUN], S5(AP_S_OVERFLOW));
    unsigned want[AP_HYP];
    for (unsigned k = 0; k < AP_HYP; k++) {
        static const unsigned d[AP_HYP] = { 40, 60, 100, 150, 200, 250, 300 };
        want[k] = 0;
        for (int i = 700; i < 825; i++)
            if ((pkt_us(825) - pkt_us(i)) / 2000u * 2u > d[k]) want[k]++;
    }
    expect_hyp(want, "stall");
    CHECK(S5(AP_S_HYP_EV0) == 1 && S5(AP_S_HYP_EV0 + 6) == 1, "stall: one event at each depth");

    // The same stall at a short latency (40 ms).
    s5_begin(U_RP2350, 40);
    sc_reset(1000, 6000000u);
    for (int i = 300; i < 425; i++) sc.arr[i] = pkt_us(425);
    stream_run();
    ov_check("stream_stall 2", 1);
    CHECK(S5(AP_S_MISSED) >= 110 && S5(AP_S_UNDERRUNS) == 1 && S5(AP_S_PLAYED) + S5(AP_S_MISSED) == 1000,
          "short stall: missed %u, overflow %u", S5(AP_S_MISSED), S5(AP_S_OVERFLOW));
}

static void test_stream_start_stall(void) {
    // Packets 20 to 75 all arrive with 76, inside the first second: the start, so no gap, lateness or underrun.
    s5_begin(U_RP2350, 143);
    sc_reset(1000, 6000000u);
    for (int i = 20; i < 76; i++) sc.arr[i] = pkt_us(76);
    stream_run();
    CHECK(S5(AP_S_MISSED) == 0 && S5(AP_S_UNDERRUNS) == 0, "start stall: missed %u underruns %u", S5(AP_S_MISSED),
          S5(AP_S_UNDERRUNS));
    CHECK(A.rtp.max_gap_us < 20000u && A.rtp.worst_late_us < 20000u, "start stall: gap %u us, lateness %u us not counted",
          A.rtp.max_gap_us, A.rtp.worst_late_us);
}

// Packets first to first + n - 1 all arrive with first + n: a 479 ms stall when n is 60.
static void stall_at(int first, int n) {
    for (int i = first; i < first + n; i++) sc.arr[i] = sc.arr[first + n];
}
static uint32_t hyp_total(void) {
    uint32_t m = 0;
    for (unsigned k = 0; k < AP_HYP; k++) m += S5(AP_S_HYP_MISS0 + k);
    return m;
}
static bool hold_clean(void) {
    return A.rtp.max_gap_us < 20000u && A.rtp.worst_late_us < 20000u && A.rtp.hist[5] == 0 && hyp_total() == 0;
}
static bool hold_seen(void) {
    return A.rtp.max_gap_us > 470000u && A.rtp.worst_late_us > 470000u && A.rtp.hist[5] == 1 && hyp_total() > 0;
}

// Gaps, lateness and depths wait 5 s after each stream start (first packet, after FLUSH, after an idle end).
static void test_stream_holdoff(void) {
    s5_begin(U_RP2350, 143);
    sc_reset(1000, 6000000u);
    stall_at(250, 60);   // 2 s in
    stream_run();
    CHECK(hold_clean() && A.rtp.hist[0] > 300, "holdoff: stall 2 s in not recorded (gap %u us, lateness %u us, depth "
          "misses %u, 8 ms arrivals after it %u)", A.rtp.max_gap_us, A.rtp.worst_late_us, hyp_total(), A.rtp.hist[0]);
    CHECK(!A.st.playing && A.st.hold, "holdoff: set again once the stream has ended");

    s5_begin(U_RP2350, 143);
    sc_reset(1000, 6000000u);
    stall_at(800, 60);   // 6.4 s in
    stream_run();
    CHECK(hold_seen(), "holdoff: the same stall 6.4 s in recorded (gap %u us, lateness %u us, depth misses %u)",
          A.rtp.max_gap_us, A.rtp.worst_late_us, hyp_total());

    // FLUSH at 6.4 s, the next stream 2 s later: the stall 2 s into it is not recorded, one 6 s into it is.
    for (int late = 0; late < 2; late++) {
        s5_begin(U_RP2350, 143);
        sc_reset(late ? 1800 : 1500, 6000000u);
        for (int i = 800; i < sc.n; i++) sc.arr[i] = pkt_us(i) + 2000000u;
        sc.flush_at = pkt_us(800);
        sc.flush_seq = (uint16_t)(sc.seq0 + 800);
        stall_at(late ? 1550 : 1050, 60);
        stream_run();
        CHECK(S5(AP_S_STARTS) == 2 && (late ? hold_seen() : hold_clean()), "holdoff after FLUSH, stall %s s in: %s (gap %u "
              "us, lateness %u us, depth misses %u)", late ? "6" : "2", late ? "recorded" : "not recorded",
              A.rtp.max_gap_us, A.rtp.worst_late_us, hyp_total());
    }

    // No FLUSH: 7 s without packets end the stream. The gap is not recorded and lateness restarts its line.
    s5_begin(U_RP2350, 143);
    sc_reset(1700, 6000000u);
    for (int i = 800; i < sc.n; i++) sc.arr[i] = pkt_us(i) + 7000000u;
    stream_run();
    CHECK(S5(AP_S_STARTS) == 2 && hold_clean() && A.rtp.hist[0] > 300, "holdoff after an idle end: gap %u us, lateness "
          "%u us, depth misses %u", A.rtp.max_gap_us, A.rtp.worst_late_us, hyp_total());
}

static void test_stream_flush(void) {
    s5_begin(U_RP2350, 100);
    sc_reset(1000, 6000000u);
    for (int i = 500; i < 600; i++) sc.arr[i] = i < 503 ? pkt_us(500) + 1000u : LOST;
    for (int i = 600; i < sc.n; i++) sc.arr[i] = pkt_us(i + 100);
    sc.flush_at = pkt_us(500);
    sc.flush_seq = (uint16_t)(sc.seq0 + 600);
    stream_run();
    ov_check("stream_flush 1", 2);
    CHECK(S5(AP_S_STARTS) == 2 && S5(AP_S_STALE) == 3 && S5(AP_S_MISSED) == 0 && S5(AP_S_RS_REQ) == 0,
          "flush: starts %u stale %u missed %u requests %u", S5(AP_S_STARTS), S5(AP_S_STALE), S5(AP_S_MISSED), S5(AP_S_RS_REQ));
    CHECK(S5(AP_S_PLAYED) >= 880 && S5(AP_S_PLAYED) <= 900 && A.info.flushes == 1, "flush: played %u", S5(AP_S_PLAYED));
}

// A pause and resume, and a TEARDOWN without a FLUSH, at several points of a packet: no step larger than
// the tone's own (228) plus its ramp's (16000 / 64).
static void test_no_click(void) {
    sig_tone = true;
    for (unsigned j = 0; j < 12; j++) {
        s5_begin(U_RP2350, 0);
        sc_reset(1000, 3000000u);
        uint32_t at = pkt_us(400) + (j % 6u) * 1500u;
        if (j < 6) {
            for (int i = 400; i < sc.n; i++) sc.arr[i] = pkt_us(i) + 2000000u;
            sc.flush_at = at;
            sc.flush_seq = (uint16_t)(sc.seq0 + 400);
        } else {
            sc.teardown_at = at;
        }
        stream_run();
        CHECK(ov.exact > 100000u && ov.wrong == 0, "no click %u: %u exact, %u wrong", j, ov.exact, ov.wrong);
        CHECK(ov.step < 500, "no click %u: a step of %d", j, ov.step);
        CHECK(j < 6 || (P.state == AP_PL_IDLE && !ov.locked), "no click %u: idle after the TEARDOWN", j);
    }
    sig_tone = false;
}

static void test_stream_wrap_and_clock(void) {
    // Sequence and RTP time wrap, 24 s (the anchor moves twice), 1% loss answered, sender 100 ppm fast.
    s5_begin(U_RP2350, 100);
    sc_reset(3000, 6000000u);
    sc.seq0 = 65000;
    sc.ts0 = 0xFFFFFFFFu - 352u * 200u;
    sc.rate = 1.0 - 100e-6;
    for (int i = 0; i < sc.n; i++) sc.arr[i] = (uint32_t)((double)pkt_us(i) * sc.rate);
    for (int i = 37; i < sc.n; i += 100) sc.arr[i] = LOST;
    sc.answer_us = 5000;
    stream_run();
    ov_check("stream_wrap_and_clock 1", 1);
    CHECK(S5(AP_S_PLAYED) == 3000 && S5(AP_S_MISSED) == 0 && S5(AP_S_RS_USEFUL) == 30,
          "wrap: played %u missed %u useful %u", S5(AP_S_PLAYED), S5(AP_S_MISSED), S5(AP_S_RS_USEFUL));
    CHECK(A.sess.ppm_x100 > 9000 && A.sess.ppm_x100 < 11000, "sender clock +100 ppm (%d.%02d)", A.sess.ppm_x100 / 100,
          A.sess.ppm_x100 % 100);
    CHECK(A.sess.min[AP_X_LEAD] > 40000 && A.sess.max[AP_X_LEAD] < 50000, "sync lead about 45 ms (%d to %d us)",
          A.sess.min[AP_X_LEAD], A.sess.max[AP_X_LEAD]);

    // A sender 150 ppm slow: the timeline floor rises with it, nothing is late.
    s5_begin(U_RP2350, 40);
    sc_reset(3000, 6000000u);
    sc.rate = 1.0 + 150e-6;
    for (int i = 0; i < sc.n; i++) sc.arr[i] = (uint32_t)((double)pkt_us(i) * sc.rate);
    stream_run();
    ov_check("stream_wrap_and_clock 2", 1);
    CHECK(S5(AP_S_PLAYED) == 3000 && S5(AP_S_MISSED) == 0 && S5(AP_S_HYP_MISS0) == 0, "slow sender: played %u missed %u",
          S5(AP_S_PLAYED), S5(AP_S_MISSED));
    CHECK(A.sess.ppm_x100 < -14000 && A.sess.ppm_x100 > -16000, "sender clock -150 ppm (%d.%02d)", A.sess.ppm_x100 / 100,
          -A.sess.ppm_x100 % 100);

    // A long stream: the lock flag and the clock figure survive the 32-bit us wrap.
    s5_begin(U_RP2350, 100);
    sc_reset(5000, 6000000u);
    sc.rate = 1.0 - 100e-6;
    for (int i = 0; i < sc.n; i++) sc.arr[i] = (uint32_t)((double)pkt_us(i) * sc.rate);
    sc.age_at = 25000000u;
    stream_run();
    ov_check("stream_wrap_and_clock 3", 1);
    CHECK(sc.aged_ok, "aged stream: still locked, holdoff still over, clock reference moved before the wrap");
    CHECK(A.sess.ppm_x100 > 9000 && A.sess.ppm_x100 < 11000, "aged stream: sender clock +100 ppm (%d.%02d)",
          A.sess.ppm_x100 / 100, A.sess.ppm_x100 % 100);
}

static void test_stream_challenge_and_depths(void) {
    // A signature mid-stream borrows the ring; the stream comes back and the signature is right.
    s5_begin(U_RP2350, 100);
    sc_reset(600, 6000000u);
    sc.chal_at = pkt_us(300);
    rx_n = 0;
    stream_run();
    ov_check("stream_challenge_and_depths 1", 2);
    char want[400];
    snprintf(want, sizeof want, "Apple-Response: %s\r\n", apv_resp);
    CHECK(next_reply() && has(want), "mid-stream signature correct");
    CHECK(S5(AP_S_STARTS) == 2 && S5(AP_S_MISSED) == 0 && S5(AP_S_PLAYED) >= 580, "mid-stream signature: starts %u played %u",
          S5(AP_S_STARTS), S5(AP_S_PLAYED));

    // Lateness by design: past the holdoff, every 50th packet late by 50 to 320 ms. Each depth misses what exceeds it.
    s5_begin(U_RP2350, 100);
    sc_reset(1750, 6000000u);
    static const uint32_t late[7] = { 50, 80, 120, 170, 220, 270, 320 };
    for (int i = 675, j = 0; i < sc.n; i += 50, j++) sc.arr[i] += late[j % 7] * 1000u;
    stream_run();
    ov_check("stream_challenge_and_depths 2", 1);
    unsigned want_h[AP_HYP] = { 21, 18, 15, 12, 9, 6, 3 };
    expect_hyp(want_h, "depths");
    CHECK(S5(AP_S_MISSED) == 15 && S5(AP_S_LATE) == 15, "depths: at 100 ms, %u missed", S5(AP_S_MISSED));

    // Statistics: the session merges into the cumulative copy at its end; clear zeroes both.
    ApStreamStats c;
    ap_recv_stats(&A, true, &c);
    CHECK(c.n[AP_S_PLAYED] == S5(AP_S_PLAYED), "cumulative includes the live session");
    net_tcp_drop(&T);
    ap_recv_stats(&A, true, &c);
    CHECK(c.n[AP_S_PLAYED] == S5(AP_S_PLAYED) && !A.sess_live, "session added once at its end");
    ap_recv_clear(&A);
    ap_recv_stats(&A, true, &c);
    CHECK(c.n[AP_S_PLAYED] == 0 && A.sess.n[AP_S_PLAYED] == 0 && A.info.job_worst_us == 0, "clear");
}

// The playout alone: clock tracking over a minute, a flash write, a pause and resume, the format refused.
// Escape packets padded to AP_WORST_PAY at the default latency and at the most the ring holds: the ring
// never overflows. Arrivals on time, in bursts of three, and with the floor set by one early packet.
static void test_worst_packets(void) {
    s5_begin(U_RP2350, 0);
    uint16_t top = ap_recv_max_ms(&A);
    CHECK(ap_recv_default_ms(&A) == AP_LAT_DEFAULT_MS && top >= AP_LAT_DEFAULT_MS, "RP2350 ring: default %u ms, most %u ms",
          ap_recv_default_ms(&A), top);
    for (int m = 0; m < 6; m++) {
        s5_begin(U_RP2350, m < 3 ? 0 : top);
        sc_reset(1500, 6000000u);
        sig_full = true;
        pkt_pad = AP_WORST_PAY;
        for (int i = 0; i < sc.n; i++)
            sc.arr[i] = m % 3 == 1 ? pkt_us(i - i % 3) : pkt_us(i) + (m % 3 == 2 && i != 5 ? 3000u : 0u);
        stream_run();
        ov_check("worst packets", 1);
        printf("worst packets %d: ring %u B, latency %u ms, peak %d B in %d packets\n", m, A.st.cap,
               m < 3 ? ap_recv_default_ms(&A) : top, A.sess.max[AP_X_BYTES], A.sess.max[AP_X_PKTS]);
        CHECK(A.rtp.largest == 12u + AP_WORST_PAY && S5(AP_S_OVERFLOW) == 0 && S5(AP_S_MISSED) == 0,
              "worst packets %d: largest %u, overflow %u, missed %u", m, A.rtp.largest, S5(AP_S_OVERFLOW),
              S5(AP_S_MISSED));
        sig_full = false;
        pkt_pad = 0;
    }
}

// The ring over the arena and the lent block. Worst packets (1,428 B records) over spans cut so a record
// fills span 0 exactly, leaves 4 or 8 B too few for a header, ends its header at the seam or splits its
// payload (and an AES block) across it; latency at the most the ring holds. Every sample is checked.
static void test_ring_seam(void) {
    static const uint16_t cut[] = { 0, 4, 8, 12, 20, 700 };
    memset(&seam, 0, sizeof seam);
    for (unsigned g = 0; g < 12; g++) {
        uint16_t c0 = (uint16_t)(1428u * (g < 6 ? 14u : 9u) + cut[g % 6]);
        uint16_t c1 = (uint16_t)(1428u * (g < 6 ? 6u : 12u) + cut[(g + 3) % 6]);
        s5_begin2(c0, c1, 0);
        uint16_t top = ap_recv_max_ms(&A);
        s5_begin2(c0, c1, top);
        sc_reset(1500, 6000000u);
        sc.sync = g & 1;   // without syncs the first pass lays records at 1428 k exactly
        sig_full = true;
        pkt_pad = AP_WORST_PAY;
        stream_run();
        ov_check("ring seam", 1);
        CHECK(A.st.seam == c0 && A.st.cap == c0 + c1 && S5(AP_S_OVERFLOW) == 0 && S5(AP_S_MISSED) == 0 &&
                  S5(AP_S_PLAYED) == 1500 && A.sess.max[AP_X_BYTES] > (int32_t)c0,
              "ring seam %u (%u + %u B, %u ms): played %u, missed %u, overflow %u, peak %d B", g, c0, c1, top, S5(AP_S_PLAYED),
              S5(AP_S_MISSED), S5(AP_S_OVERFLOW), A.sess.max[AP_X_BYTES]);
        sig_full = false;
        pkt_pad = 0;
    }
    CHECK(seam.fill && seam.cross && seam.hdr_end && seam.end_cross && seam.seen2,
          "seam cases met: span 0 filled %u, payload across %u, header at the seam %u, across the end %u", seam.fill,
          seam.cross, seam.hdr_end, seam.end_cross);

    // A 60-packet burst at once, far past the ring: the excess counts as overflow and what was kept plays right.
    s5_begin(U_RP2350, 0);
    sc_reset(600, 6000000u);
    sig_full = true;
    pkt_pad = AP_WORST_PAY;
    for (int i = 200; i < 260; i++) sc.arr[i] = pkt_us(200);
    stream_run();
    ov_check("ring burst", -1);
    CHECK(S5(AP_S_OVERFLOW) > 0 && A.sess.max[AP_X_BYTES] <= (int32_t)A.st.cap && A.sess.max[AP_X_BYTES] > (int32_t)U_RP2350,
          "ring burst: overflow %u, peak %d of %u B", S5(AP_S_OVERFLOW), A.sess.max[AP_X_BYTES], A.st.cap);
    sig_full = false;
    pkt_pad = 0;

    // The lent span is used only when both spans hold the largest record; otherwise the arena-only ring,
    // whose latency clamps to what it holds. 47,584 B hold 33 worst records: 32 packets, 255 ms.
    static const uint16_t c2[] = { U2_RP2350, 0, AP_SPAN_MIN - 4u, AP_SPAN_MIN };
    for (unsigned k = 0; k < 4; k++) {
        s5_begin2(U_RP2350, c2[k], 0);
        bool used = k != 1 && k != 2;
        uint16_t top = ap_recv_max_ms(&A), want = k == 0 ? 255u : k == 3 ? 167u : 151u;
        CHECK(A.st.cap == U_RP2350 + (used ? c2[k] : 0u) && A.st.seam == U_RP2350 && top == want &&
                  ap_recv_default_ms(&A) == (top < AP_LAT_DEFAULT_MS ? top : AP_LAT_DEFAULT_MS),
              "lent span %u B: ring %u B, most %u ms (want %u), default %u ms", c2[k], A.st.cap, top, want,
              ap_recv_default_ms(&A));
    }
    // Spans whose total passes 16 bits: the lent span is cut to fit, and dropped when the cut leaves it too small.
    for (unsigned k = 0; k < 2; k++) {
        ApRecv x;
        memset(&x, 0, sizeof x);
        x.u = ubuf;
        x.u2 = ubuf2;
        x.u_cap = k ? 61440u : 50000u;
        x.u2_cap = U2_RP2350;
        uint16_t want = k ? 61440u : 0xFFFCu;
        CHECK(ap_recv_ring_bytes(&x) == want, "spans %u + %u B: ring %u B (want %u)", x.u_cap, x.u2_cap,
              ap_recv_ring_bytes(&x), want);
    }
    s5_begin2(AP_SPAN_MIN - 4u, U2_RP2350, 0);
    CHECK(A.st.cap == AP_SPAN_MIN - 4u, "a span 0 under the largest record keeps the ring to it (%u B)", A.st.cap);
    s5_begin2(U_RP2350, 0, 0);
    sc_reset(1000, 6000000u);
    sig_full = true;
    pkt_pad = AP_WORST_PAY;
    stream_run();
    ov_check("arena-only ring", 1);
    CHECK(S5(AP_S_PLAYED) == 1000 && S5(AP_S_OVERFLOW) == 0 && A.st.lat_us == 151000u && A.sess.max[AP_X_BYTES] <= (int32_t)U_RP2350,
          "arena-only ring: played %u, overflow %u", S5(AP_S_PLAYED), S5(AP_S_OVERFLOW));
    sig_full = false;
    pkt_pad = 0;
}

static void test_playout(void) {
    // A sender 100 ppm fast for 72 s: the trim follows without a resync, the timing error settles.
    s5_begin(U_RP2350, 0);
    sc_reset(9000, 6000000u);
    sc.rate = 1.0 - 100e-6;
    for (int i = 0; i < sc.n; i++) sc.arr[i] = (uint32_t)((double)pkt_us(i) * sc.rate);
    stream_run();
    ov_check("playout clock", 1);
    printf("playout clock, sender +100 ppm for 72 s: trim %.1f ppm, last window error %d us, worst %d us\n",
           (double)P.ppm, P.st.err_us, ov.err_worst);
    CHECK(P.ppm > 60.0f && P.ppm < 140.0f && ov.err_worst < 10000, "playout clock: trim %.1f ppm, worst error %d us",
          (double)P.ppm, ov.err_worst);

    // A 45 ms flash write mid-stream: silence, then the stream again on its own timeline; nothing wrong.
    s5_begin(U_RP2350, 0);
    sc_reset(1000, 6000000u);
    sc.blackout_at = pkt_us(400);
    sc.blackout_us = 45000u;
    stream_run();
    ov_check("flash write", 2);
    CHECK(S5(AP_S_MISSED) <= 10 && ov.locks == 2, "flash write: %u packets missed, %u locks", S5(AP_S_MISSED), ov.locks);

    // The first packets came 15 ms slow, so the floor falls once they speed up after the sync: the playout
    // keeps its place (15 ms more depth) and the trim stays on the clock, with no resync.
    s5_begin(U_RP2350, 0);
    sc_reset(3000, 6000000u);
    for (int i = 0; i < 120; i++) sc.arr[i] += 15000u;
    stream_run();
    ov_check("timeline step", 1);
    CHECK(P.st.lag_us >= 14000u && P.st.lag_us <= 16000u && ov.err_worst < 2000 && P.ppm > -20.0f && P.ppm < 20.0f,
          "timeline step: %u us set aside, worst error %d us, trim %.1f ppm", P.st.lag_us, ov.err_worst, (double)P.ppm);

    // Jitter of 0 to 20 ms with the floor touched only every 200th packet: the floor rises between touches
    // and falls back at each. That sawtooth is not a timeline step: trim and error stay small.
    s5_begin(U_RP2350, 0);
    sc_reset(7500, 6000000u);
    for (int i = 0; i < sc.n; i++) sc.arr[i] += i % 200 ? 1000u + rnd32() % 19000u : 0u;
    stream_run();
    ov_check("sparse floor", 1);
    CHECK(ov.err_worst < 3000 && P.ppm > -20.0f && P.ppm < 20.0f && P.st.lag_us < 20000u,
          "sparse floor: worst error %d us, trim %.1f ppm, %u us set aside", ov.err_worst, (double)P.ppm, P.st.lag_us);

    // Slot 0 skipped frames before the stream (AirPlay selected, outputs dry): not owed, time from the timeline.
    s5_begin(U_RP2350, 0);
    sc_reset(1000, 6000000u);
    sc.stale_skip = 2000000u;
    stream_run();
    ov_check("stale skips", 1);
    CHECK(P.st.skips == 0, "stale skips: %u frames taken off the stage", P.st.skips);

    // The outputs ran 300 frames dry mid-stream: the stage gives them up and keeps time, nothing wrong.
    s5_begin(U_RP2350, 0);
    sc_reset(1000, 6000000u);
    sc.skip_at = pkt_us(400);
    sc.skip_n = 300u;
    stream_run();
    ov_check("outputs skipped", 1);
    CHECK(P.st.skips == 300u, "outputs skipped: %u frames given up (want 300)", P.st.skips);

    // Pause (FLUSH, nothing for 2 s) and resume with a new stream: silence, then a resync.
    s5_begin(U_RP2350, 0);
    sc_reset(1000, 6000000u);
    for (int i = 400; i < sc.n; i++) sc.arr[i] = pkt_us(i) + 2000000u;
    sc.flush_at = pkt_us(400);
    sc.flush_seq = (uint16_t)(sc.seq0 + 400);
    stream_run();
    ov_check("pause and resume", 2);
    CHECK(S5(AP_S_STARTS) == 2 && S5(AP_S_MISSED) == 0 && ov.locks == 1, "pause: starts %u missed %u locks %u",
          S5(AP_S_STARTS), S5(AP_S_MISSED), ov.locks);

    // A format the decoder does not take: ANNOUNCE refused, nothing locks.
    static const char *const bad[] = { "a=fmtp:96 352 0 24 40 10 14 2 255 0 0 44100\r\n",
                                       "a=fmtp:96 352 0 16 40 10 14 2 255 0 0 48000\r\n",
                                       "a=fmtp:96 4096 0 16 40 10 14 2 255 0 0 44100\r\n", "" };
    for (unsigned k = 0; k < 4; k++) {
        ucap = U_RP2350;
        setup();
        pport++;
        cs = 0;
        open_conn();
        fmtp = bad[k];
        make_announce(cs++, apv_key, apv_iv);
        CHECK(req(announce) && has("400") && A.info.err == AP_E_FORMAT && !A.alac_ok, "format %u refused (err %u)", k,
              A.info.err);
        fmtp = "a=fmtp:96 352 0 16 40 10 14 2 255 0 0 44100\r\n";
    }
}

static void fuzz_stream(long n) {
    long played = 0, missed = 0, resyncs = 0, dry = 0;
    for (long r = 0; r < n; r++) {
        uint16_t cap = rnd32() & 1 ? U_RP2350 : (uint16_t)((2400u + rnd32() % (U_RP2350 - 2400u)) & ~3u);
        uint16_t cap2 = rnd32() % 3 == 0 ? 0 : rnd32() & 1 ? U2_RP2350 : (uint16_t)(rnd32() % U2_RP2350);
        s5_begin2(cap, cap2, (uint16_t)(rnd32() % 3 ? 0 : 20 + rnd32() % 300));
        sc_reset(200 + (int)(rnd32() % 300), rnd32() % 2 ? 0 : 6000000u);
        sc.seq0 = (uint16_t)rnd32();
        sc.ts0 = rnd32();
        sc.sync = rnd32() & 1;
        sc.answer_us = rnd32() % 3 ? (rnd32() % 200u) * 1000u : 0;
        sc.garbage = rnd32() % 4 ? 0 : 50;
        unsigned loss = rnd32() % 60, reord = rnd32() % 60, dupo = rnd32() % 30;
        for (int i = 0; i < sc.n; i++) {
            uint32_t x = rnd32() % 1000u;
            if (x < loss) sc.arr[i] = LOST;
            else if (x < loss + reord) sc.arr[i] += rnd32() % 400000u;
            sc.dup[i] = rnd32() % 1000u < dupo;
        }
        if (rnd32() % 4 == 0) {
            int a = (int)(rnd32() % (uint32_t)sc.n), b = a + (int)(rnd32() % 200);
            for (int i = a; i < b && i < sc.n; i++)
                if (sc.arr[i] != LOST) sc.arr[i] = pkt_us(b);
        }
        if (rnd32() % 8 == 0) {
            sc.flush_at = pkt_us((int)(rnd32() % (uint32_t)sc.n));
            sc.flush_seq = (uint16_t)(sc.seq0 + rnd32() % (uint32_t)sc.n);
        }
        if (rnd32() % 16 == 0) sc.chal_at = pkt_us((int)(rnd32() % (uint32_t)sc.n));
        stream_run();
        CHECK(A.sess.max[AP_X_BYTES] <= (int32_t)A.st.cap, "fuzz stream %ld: ring within its size", r);
        // Junk datagrams to the audio port are packets the decoder may refuse; the sender's never are.
        CHECK(ov.wrong == 0 && (sc.garbage || P.st.bad == 0), "fuzz stream %ld: %u wrong samples, %u refused", r, ov.wrong,
              P.st.bad);
        resyncs += P.st.resyncs;
        dry += P.st.dry;
        played += S5(AP_S_PLAYED);
        missed += S5(AP_S_MISSED);
    }
    printf("fuzz: %ld streams, %ld packets played, %ld missed; playout %ld resyncs, %ld pulls dry\n", n, played, missed,
           resyncs, dry);
}

// ---- fuzz: an iPhone session with bytes changed, cut and resegmented ----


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
        bt_streaming = rnd32() % 4 == 0;   // a quarter of the conversations meet A2DP streaming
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
        CHECK(!bt_streaming || (A.info.unwrap_us == 0 && !A.key_ready), "fuzz %ld: no key work while A2DP streams", i);
        bt_streaming = false;
    }
    printf("fuzz: %ld conversations, %ld requests answered\n", n, replies);
}

// Real arrival times through the ring: what a ring of CAP bytes at LAT_MS (0 its default) would count.
static int replay(const char *path, uint16_t cap, uint16_t lat) {
    FILE *f = fopen(path, "r");
    if (!f) return 2;
    s5_begin(cap, lat);
    sc_reset(0, 6000000u);
    for (int i = 0; i < NP_MAX; i++) sc.arr[i] = LOST;
    unsigned long t, seq, ts, len;
    int first = 1;
    while (fscanf(f, "A %lu %lu %lu %lu\n", &t, &seq, &ts, &len) == 4) {
        if (first) {
            sc.seq0 = (uint16_t)seq;
            sc.ts0 = (uint32_t)ts;
            first = 0;
        }
        int i = (uint16_t)(seq - sc.seq0);
        if (i < NP_MAX && sc.arr[i] == LOST) sc.arr[i] = (uint32_t)t;
        if (i + 1 > sc.n && i < NP_MAX) sc.n = i + 1;
    }
    fclose(f);
    stream_run();
    printf("replay %s: ring %u B, latency %u ms: %u packets, %u played, %u missed in %u underruns (longest %d), "
           "%u late, %u overflow, %u decrypted late\n", path, A.st.cap, lat ? lat : ap_recv_default_ms(&A),
           S5(AP_S_ARRIVED), S5(AP_S_PLAYED), S5(AP_S_MISSED), S5(AP_S_UNDERRUNS), A.sess.max[AP_X_RUN] < 0 ? 0 : A.sess.max[AP_X_RUN], S5(AP_S_LATE),
           S5(AP_S_OVERFLOW), S5(AP_S_DEC_LATE));
    static const unsigned d[AP_HYP] = { 40, 60, 100, 150, 200, 250, 300 };
    for (unsigned k = 0; k < AP_HYP; k++)
        printf("  depth %3u ms: %5u packets missed in %4u events\n", d[k], S5(AP_S_HYP_MISS0 + k), S5(AP_S_HYP_EV0 + k));
    return 0;
}

int main(int argc, char **argv) {
    if (argc == 5 && strcmp(argv[1], "--replay") == 0)
        return replay(argv[2], (uint16_t)atoi(argv[3]), (uint16_t)atoi(argv[4]));
    long n = argc > 1 ? atol(argv[1]) : 3000;
    test_session();
    test_adopt();
    test_malformed();
    test_second_client_and_link();
    test_busy();
    test_alac_packets();
    test_stream_steady();
    test_stream_loss();
    test_stream_reorder_dup();
    test_restart_misses();
    test_stream_stall();
    test_stream_start_stall();
    test_stream_holdoff();
    test_stream_flush();
    test_no_click();
    test_stream_wrap_and_clock();
    test_stream_challenge_and_depths();
    test_playout();
    test_worst_packets();
    test_ring_seam();
    fuzz_stream(n / 10);
    fuzz(n);
    fake_free(&F);
    return test_summary("ap_recv_test");
}
