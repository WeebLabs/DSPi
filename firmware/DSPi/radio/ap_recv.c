/*
 * ap_recv.c: see ap_recv.h. Request bytes are parsed as they arrive inside the radio pass; all
 * crypto and reply building runs later in ap_recv_step(), one unit per step.
 */
#include "ap_recv.h"

#include <stddef.h>
#include <string.h>

enum { RQ_LINE = 0, RQ_HDR, RQ_BODY, RQ_REPLY };
enum { M_NONE = 0, M_OPTIONS, M_ANNOUNCE, M_SETUP, M_RECORD, M_PAUSE, M_FLUSH, M_TEARDOWN, M_GET_PARAMETER,
       M_SET_PARAMETER, M_POST, M_GET };
enum { RF_BAD = 0x01, RF_CLOSE = 0x02, RF_BODY_LINES = 0x04, RF_CHAL = 0x08, RF_LONG = 0x10, RF_BEGUN = 0x20,
       RF_SIGNED = 0x40, RF_WANT_VOL = 0x80 };
enum { RSA_NONE = 0, RSA_SIGN, RSA_UNWRAP };
#define AP_CSEQ_NONE   0xFFFFFFFFu
#define AP_LEN_MAX     100000000u   // a Content-Length past this is not a request we can frame
#define AP_PROOF_US    1000000u
#define AP_REPLY_MAX   640u         // tx room a reply needs before it is started

static const char *const k_methods[] = { "OPTIONS", "ANNOUNCE", "SETUP", "RECORD", "PAUSE", "FLUSH", "TEARDOWN",
                                         "GET_PARAMETER", "SET_PARAMETER", "POST", "GET" };
static const char k_b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

// ---- text helpers ----

static char lower(char c) { return c >= 'A' && c <= 'Z' ? (char)(c + 32) : c; }

// s starts with the header name p (lower case) and a colon: the value after it, spaces skipped.
static const char *header(const char *s, const char *p) {
    for (; *p; s++, p++)
        if (lower(*s) != *p) return NULL;
    if (*s++ != ':') return NULL;
    while (*s == ' ' || *s == '\t') s++;
    return s;
}

static bool prefix(const char *s, const char *p) {
    while (*p)
        if (*s++ != *p++) return false;
    return true;
}

// Decimal, at most max; false on anything else.
static bool parse_u32(const char *s, uint32_t max, uint32_t *v) {
    uint32_t x = 0;
    if (*s < '0' || *s > '9') return false;
    for (; *s >= '0' && *s <= '9'; s++) {
        x = x * 10u + (uint32_t)(*s - '0');
        if (x > max) return false;
    }
    while (*s == ' ' || *s == '\t') s++;
    *v = x;
    return *s == 0;
}

// Base64 with or without padding. Returns the byte count, or -1 on a bad character or overflow.
static int b64_dec(const char *s, uint16_t n, uint8_t *out, uint16_t cap) {
    uint32_t acc = 0;
    int bits = 0, k = 0;
    for (uint16_t i = 0; i < n && s[i] != '='; i++) {
        char c = s[i];
        int v = c >= 'A' && c <= 'Z' ? c - 'A' : c >= 'a' && c <= 'z' ? c - 'a' + 26 : c >= '0' && c <= '9' ? c - '0' + 52
              : c == '+' ? 62 : c == '/' ? 63 : -1;
        if (v < 0) return -1;
        acc = acc << 6 | (uint32_t)v;
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            if (k >= cap) return -1;
            out[k++] = (uint8_t)(acc >> bits);
        }
    }
    return k;
}

// ---- reply output: staged in a->line (free while a reply is owed), flushed to TCP ----

static void out_flush(ApRecv *a) {
    if (a->line_len && net_tcp_write(a->tcp, a->line, a->line_len) != a->line_len) a->info.err = AP_E_TX;
    a->line_len = 0;
}

static void out(ApRecv *a, const char *s, uint16_t n) {
    if (a->line_len + n > AP_LINE_MAX) out_flush(a);
    memcpy(a->line + a->line_len, s, n);
    a->line_len = (uint16_t)(a->line_len + n);
}

static void outs(ApRecv *a, const char *s) { out(a, s, (uint16_t)strlen(s)); }

static void outu(ApRecv *a, uint32_t v) {
    char b[10];
    int k = 0;
    do {
        b[k++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v);
    while (k) out(a, &b[--k], 1);
}

// Apple-Response: the signature in io, base64 without padding (342 characters).
static void out_b64(ApRecv *a, const uint8_t *p, uint16_t n) {
    char q[4];
    for (uint16_t i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)p[i] << 16 | (i + 1u < n ? (uint32_t)p[i + 1] << 8 : 0u) | (i + 2u < n ? p[i + 2] : 0u);
        q[0] = k_b64[v >> 18];
        q[1] = k_b64[(v >> 12) & 63u];
        q[2] = k_b64[(v >> 6) & 63u];
        q[3] = k_b64[v & 63u];
        out(a, q, (uint16_t)(i + 2u < n ? 4u : i + 1u < n ? 3u : 2u));
    }
}

// ---- session ----

static void rtp_anchor(ApRecv *a) {
    a->seq_valid = false;
    a->anchored = false;
    a->last_us = 0;
}

static void request_reset(ApRecv *a) {
    a->rq = RQ_LINE;
    a->method = M_NONE;
    a->rflags = 0;
    a->line_len = 0;
    a->body_left = 0;
    a->cseq = AP_CSEQ_NONE;
    a->chal_len = 0;
}

static void session_reset(ApRecv *a) {
    request_reset(a);
    a->rsa_op = RSA_NONE;
    a->have_key = a->have_iv = a->key_ready = a->proof_owed = false;
    a->conn_first = false;
    rtp_anchor(a);
}

static void request_done(ApRecv *a) {
    a->rq = RQ_REPLY;
    a->info.requests++;
    a->kick();
}

static void request_line(ApRecv *a, const char *s, bool cut) {
    if (!a->conn_first) {
        a->conn_first = true;
        a->t_first = a->now_us();
    }
    a->rq = RQ_HDR;
    for (uint8_t m = 0; m < sizeof k_methods / sizeof k_methods[0]; m++) {
        size_t k = strlen(k_methods[m]);
        if (strncmp(s, k_methods[m], k) == 0 && s[k] == ' ') {
            a->method = (uint8_t)(m + 1u);
            break;
        }
    }
    size_t n = strlen(s);
    // Without the version there is no telling where this request ends: answer, then close.
    if (cut || n < 9 || strcmp(s + n - 9, " RTSP/1.0") != 0) {
        a->rflags |= RF_BAD | RF_CLOSE;
        request_done(a);
        return;
    }
    if (a->method == M_ANNOUNCE) a->have_key = a->have_iv = a->key_ready = false;
}

static void header_line(ApRecv *a, const char *s) {
    const char *v;
    uint32_t x;
    if ((v = header(s, "cseq"))) {
        if (parse_u32(v, 0x7FFFFFFFu, &x)) a->cseq = x;
    } else if ((v = header(s, "content-length"))) {
        if (parse_u32(v, AP_LEN_MAX, &x)) {
            a->body_left = x;
        } else {
            a->rflags |= RF_BAD | RF_CLOSE;
            request_done(a);
        }
    } else if ((v = header(s, "content-type"))) {
        if (strcmp(v, "application/sdp") == 0 || strcmp(v, "text/parameters") == 0) a->rflags |= RF_BODY_LINES;
    } else if ((v = header(s, "apple-challenge"))) {
        uint16_t n = (uint16_t)strlen(v);
        if (n < AP_CHAL_B64_MAX) {
            memcpy(a->chal, v, n);
            a->chal_len = n;
            a->rflags |= RF_CHAL;
        }
    }
}

// Volume in 0.01 dB from "-20.000000": sign, whole dB, two decimals; the rest ignored.
static void volume(ApRecv *a, const char *v) {
    bool neg = *v == '-';
    if (neg || *v == '+') v++;
    int32_t x = 0;
    if (*v < '0' || *v > '9') return;
    for (; *v >= '0' && *v <= '9' && x < 100000; v++) x = x * 10 + (*v - '0');
    x *= 100;
    if (*v == '.') {
        v++;
        for (int d = 10; d && *v >= '0' && *v <= '9'; d /= 10, v++) x += (*v - '0') * d;
    }
    if (x > 14400) x = 14400;
    a->info.volume_cdb = (int16_t)(neg ? -x : x);
}

static void body_line(ApRecv *a, const char *s) {
    if (a->method == M_ANNOUNCE) {
        if (prefix(s, "a=rsaaeskey:")) {
            uint16_t n = (uint16_t)strlen(s + 12);
            if (n < AP_KEY_B64_MAX) {
                memcpy(a->keyb64, s + 12, n);
                a->key_len = n;
                a->have_key = true;
            }
        } else if (prefix(s, "a=aesiv:")) {
            a->have_iv = b64_dec(s + 8, (uint16_t)strlen(s + 8), a->iv, sizeof a->iv) == 16;
        }
    } else if (a->method == M_SET_PARAMETER) {
        const char *v = header(s, "volume");
        if (v) volume(a, v);
    } else if (a->method == M_GET_PARAMETER) {
        if (strcmp(s, "volume") == 0) a->rflags |= RF_WANT_VOL;
    }
}

// A complete line in a->line (CR stripped). Header phase or a line of an SDP or parameter body.
static void line_end(ApRecv *a) {
    uint16_t n = a->line_len;
    if (n && a->line[n - 1] == '\r') n--;
    a->line[n] = 0;
    bool cut = (a->rflags & RF_LONG) != 0;
    a->rflags &= (uint8_t)~RF_LONG;
    a->line_len = 0;
    if (a->rq == RQ_BODY) {
        if (!cut) body_line(a, a->line);
        return;
    }
    if (a->rq == RQ_LINE) {
        if (n) request_line(a, a->line, cut);   // blank lines between requests are allowed
        return;
    }
    if (n) {
        if (!cut) header_line(a, a->line);   // a cut header is one we do not use
        return;
    }
    if (a->body_left) a->rq = RQ_BODY;
    else request_done(a);
}

static void put(ApRecv *a, const uint8_t *d, uint16_t n) {
    uint16_t room = (uint16_t)(AP_LINE_MAX - 1u - a->line_len);
    if (n > room) {
        a->rflags |= RF_LONG;
        n = room;
    }
    memcpy(a->line + a->line_len, d, n);
    a->line_len = (uint16_t)(a->line_len + n);
}

// ---- TCP ----

static bool tcp_accept(void *ctx, uint32_t ip, uint16_t port) {
    (void)ctx, (void)ip, (void)port;
    return true;
}

static uint16_t tcp_recv(void *ctx, NetTcp *t, const uint8_t *d, uint16_t n) {
    ApRecv *a = ctx;
    (void)t;
    uint16_t i = 0;
    while (i < n && a->rq != RQ_REPLY) {
        if (a->rq == RQ_BODY) {
            uint32_t k = (uint32_t)(n - i) < a->body_left ? (uint32_t)(n - i) : a->body_left;
            if (a->rflags & RF_BODY_LINES) {
                for (uint32_t j = 0; j < k;) {
                    uint32_t e = j;
                    while (e < k && d[i + e] != '\n') e++;
                    put(a, d + i + j, (uint16_t)(e - j));
                    if (e < k) line_end(a);
                    j = e + 1u;
                }
            } else {
                a->info.discarded += k;
            }
            i = (uint16_t)(i + k);
            a->body_left -= k;
            if (!a->body_left) {
                if (a->line_len) line_end(a);   // a last line without its newline
                request_done(a);
            }
            continue;
        }
        uint16_t e = i;
        while (e < n && d[e] != '\n') e++;
        put(a, d + i, (uint16_t)(e - i));
        i = e;
        if (i < n) {
            i++;
            line_end(a);
        }
    }
    return i;
}

// A reply is owed: the window stays shut so nothing more arrives until it is written.
static uint16_t tcp_space(void *ctx) {
    const ApRecv *a = ctx;
    return a->rq == RQ_REPLY ? 0u : (uint16_t)NET_TCP_WND_MAX;
}

static void tcp_event(void *ctx, NetTcp *t, uint8_t ev, uint8_t why) {
    ApRecv *a = ctx;
    (void)why;
    if (ev == TCP_EV_OPEN) {
        session_reset(a);
        a->info.peer = t->pip;
        a->info.sessions++;
        a->info.state = AP_ST_CONNECTED;
    } else if (ev == TCP_EV_PEER_FIN) {
        if (a->rq == RQ_REPLY) a->rflags |= RF_CLOSE;   // after the reply owed
        else net_tcp_close(t);
    } else if (ev == TCP_EV_END) {
        session_reset(a);
        a->info.state = AP_ST_IDLE;
    }
}

static const NetTcpOps k_ops = { tcp_accept, tcp_recv, tcp_space, tcp_event };

// ---- background work ----

// Starts the RSA operation a request needs, if any.
static void begin(ApRecv *a) {
    a->rflags |= RF_BEGUN;
    if (a->rflags & RF_BAD) return;
    if (a->method == M_OPTIONS && (a->rflags & RF_CHAL)) {
        // Apple-Response: challenge, our IPv4 address, our MAC, zero padded to 32 bytes.
        uint8_t m[32];
        memset(m, 0, sizeof m);
        if (b64_dec(a->chal, a->chal_len, m, 16) != 16) {
            a->info.err = AP_E_CHALLENGE;
            a->rflags |= RF_BAD;
            return;
        }
        net_put32(m + 16, a->net->ip);
        memcpy(m + 20, a->net->mac, 6);
        if (ap_rsa_sign_begin(&a->rsa, m, sizeof m) == 0) {
            a->rsa_op = RSA_SIGN;
            a->t_rsa0 = a->now_us();
        }
    } else if (a->method == M_ANNOUNCE && a->have_key) {
        if (b64_dec(a->keyb64, a->key_len, ap_rsa_bytes(&a->rsa), AP_RSA_BYTES) != (int)AP_RSA_BYTES ||
            ap_rsa_oaep_begin(&a->rsa) != 0) {
            a->info.err = AP_E_KEY;
            a->rflags |= RF_BAD;
            return;
        }
        a->rsa_op = RSA_UNWRAP;
        a->t_rsa0 = a->now_us();
    }
}

static void rsa_done(ApRecv *a, int st) {
    uint32_t wall = a->now_us() - a->t_rsa0;
    if (a->rsa_op == RSA_SIGN) {
        a->info.sign_us = wall;
        if (st == AP_RSA_DONE) a->rflags |= RF_SIGNED;
    } else {
        a->info.unwrap_us = wall;
        if (st == AP_RSA_DONE && a->have_iv) {
            memcpy(a->aes_key, a->rsa.key_out, 16);
            ap_aes128_dec_key(&a->aes, a->aes_key);
            a->key_ready = true;
        } else {
            a->info.err = AP_E_UNWRAP;
            a->rflags |= RF_BAD;
        }
    }
    a->rsa_op = RSA_NONE;
}

static uint16_t status_of(ApRecv *a) {
    uint8_t m = a->method, st = a->info.state;
    if (a->rflags & RF_BAD) {
        if (!a->info.err || a->method == M_NONE) a->info.err = AP_E_REQUEST;
        a->info.bad++;
        return 400;
    }
    if (m == M_NONE || m == M_GET) {
        a->info.err = AP_E_METHOD;
        return 501;
    }
    if ((m == M_SETUP && st < AP_ST_ANNOUNCED) || (m == M_RECORD && st < AP_ST_SETUP) ||
        ((m == M_FLUSH || m == M_PAUSE) && st < AP_ST_SETUP)) {
        a->info.err = AP_E_STATE;
        return 455;
    }
    return 200;
}

// State changes a 200 reply makes.
static void apply(ApRecv *a) {
    uint32_t now = a->now_us();
    switch (a->method) {
    case M_ANNOUNCE:
        a->info.state = AP_ST_ANNOUNCED;
        break;
    case M_SETUP:
        a->info.state = AP_ST_SETUP;
        rtp_anchor(a);
        break;
    case M_RECORD:
        if (a->info.state != AP_ST_RECORD && a->conn_first) a->info.connect_us = now - a->t_first;
        a->info.state = AP_ST_RECORD;
        a->proof_due = now;
        break;
    case M_FLUSH:
    case M_PAUSE:
        a->info.flushes++;
        rtp_anchor(a);
        break;
    case M_TEARDOWN:
        a->info.state = AP_ST_IDLE;
        a->rflags |= RF_CLOSE;
        break;
    default:
        break;
    }
}

// "volume: -20.000000\r\n" into v. Returns its length.
static int volume_text(int x, char v[24]) {
    int k = 8;
    memcpy(v, "volume: ", 8);
    if (x < 0) {
        v[k++] = '-';
        x = -x;
    }
    char d[8];
    int dn = 0, w = x / 100;
    do {
        d[dn++] = (char)('0' + w % 10);
        w /= 10;
    } while (w);
    while (dn) v[k++] = d[--dn];
    v[k++] = '.';
    v[k++] = (char)('0' + x / 10 % 10);
    v[k++] = (char)('0' + x % 10);
    memcpy(v + k, "0000\r\n", 6);
    return k + 6;
}

// Writes the owed reply. False while the send buffer cannot take a whole one yet.
static bool reply(ApRecv *a) {
    uint16_t room = net_tcp_tx_free(a->tcp);
    if (!room && a->tcp->txl < AP_TX_BYTES) {
        request_reset(a);   // closing or closed: no reply can go out
        return true;
    }
    if (room < AP_REPLY_MAX) return false;
    uint16_t code = status_of(a);
    if (code == 200) apply(a);
    a->line_len = 0;
    outs(a, code == 200 ? "RTSP/1.0 200 OK\r\n" : code == 400 ? "RTSP/1.0 400 Bad Request\r\n"
            : code == 455 ? "RTSP/1.0 455 Method Not Valid in This State\r\n" : "RTSP/1.0 501 Not Implemented\r\n");
    if (a->cseq != AP_CSEQ_NONE) {
        outs(a, "CSeq: ");
        outu(a, a->cseq);
        outs(a, "\r\n");
    }
    outs(a, "Server: AirTunes/105.1\r\nAudio-Jack-Status: connected; type=analog\r\n");
    if (a->rflags & RF_CLOSE) outs(a, "Connection: close\r\n");
    char v[24];
    int vn = 0;
    if (code == 200 && a->method == M_OPTIONS) {
        if (a->rflags & RF_SIGNED) {
            outs(a, "Apple-Response: ");
            out_b64(a, ap_rsa_bytes(&a->rsa), AP_RSA_BYTES);
            outs(a, "\r\n");
        }
        outs(a, "Public: ANNOUNCE, SETUP, RECORD, PAUSE, FLUSH, TEARDOWN, OPTIONS, GET_PARAMETER, SET_PARAMETER, "
                "POST, GET\r\n");
    } else if (code == 200 && a->method == M_SETUP) {
        outs(a, "Transport: RTP/AVP/UDP;unicast;mode=record;server_port=6000;control_port=6001;timing_port=6002\r\n"
                "Session: 1\r\n");
    } else if (code == 200 && a->method == M_RECORD) {
        outs(a, "Audio-Latency: 11025\r\n");
    } else if (code == 200 && a->method == M_GET_PARAMETER && (a->rflags & RF_WANT_VOL)) {
        vn = volume_text(a->info.volume_cdb, v);
        outs(a, "Content-Type: text/parameters\r\nContent-Length: ");
        outu(a, (uint32_t)vn);
        outs(a, "\r\n");
    }
    outs(a, "\r\n");
    if (vn) out(a, v, (uint16_t)vn);
    out_flush(a);
    if (a->rflags & RF_CLOSE) {
        net_tcp_close(a->tcp);
        a->info.state = AP_ST_IDLE;
    }
    request_reset(a);
    return true;
}

static void proof(ApRecv *a) {
    uint8_t iv[16];
    memcpy(iv, a->iv, 16);
    ap_aes128_cbc_dec(&a->aes, iv, a->proof, 1);
    // ALAC frame header: stereo element tag (or mono), 12 unused bits zero.
    bool ok = (a->proof[0] == 0x20u || a->proof[0] == 0x00u) && a->proof[1] == 0 && (a->proof[2] & 0xE0u) == 0;
    if (ok) a->rtp.proofs_ok++;
    else a->rtp.proofs_bad++;
    a->proof_owed = false;
}

bool ap_recv_busy(const ApRecv *a) { return a->rsa_op != RSA_NONE || a->rq == RQ_REPLY || a->proof_owed; }

bool ap_recv_step(ApRecv *a, uint32_t deadline_us) {
    uint32_t t0 = a->now_us();
    if (a->rsa_op != RSA_NONE) {
        int st = ap_rsa_step(&a->rsa, deadline_us);
        if (st != AP_RSA_BUSY) rsa_done(a, st);
    } else if (a->rq == RQ_REPLY && !(a->rflags & RF_BEGUN)) {
        begin(a);
    } else if (a->rq == RQ_REPLY) {
        reply(a);
    } else if (a->proof_owed) {
        proof(a);
    }
    uint32_t el = a->now_us() - t0;
    if (el > a->info.job_worst_us) a->info.job_worst_us = (uint16_t)(el > 0xFFFFu ? 0xFFFFu : el);
    return !ap_recv_busy(a);
}

// ---- RTP ----

static const uint32_t k_bins_us[AP_GAP_BINS - 1] = { 10000u, 20000u, 50000u, 100000u, 200000u };

bool ap_recv_udp(ApRecv *a, const NetUdpRx *u) {
    if (u->dport < AP_PORT_AUDIO || u->dport > AP_PORT_TIMING) return false;
    ApRtpStats *r = &a->rtp;
    if (a->info.state < AP_ST_SETUP || u->src != a->info.peer) {
        r->foreign++;
        return true;
    }
    if (u->dport == AP_PORT_CONTROL) {
        r->control++;
        return true;
    }
    if (u->dport == AP_PORT_TIMING) {
        r->timing++;
        return true;
    }
    const uint8_t *d = u->data;
    if (u->len < 12u || (d[0] & 0xC0u) != 0x80u) {
        r->foreign++;
        return true;
    }
    uint32_t now = a->now_us();
    uint16_t seq = net_be16(d + 2);
    uint32_t ts = net_be32(d + 4);
    r->packets++;
    r->bytes += u->len;
    if (u->len > r->largest) r->largest = u->len;
    if (!a->seq_valid) {
        a->seq_valid = true;
        a->last_seq = seq;
    } else {
        int16_t ds = (int16_t)(seq - a->last_seq);
        if (ds > 0) {
            r->gaps += (uint32_t)(ds - 1);
            a->last_seq = seq;
        } else {
            r->reorder++;
        }
    }
    if (a->last_us) {
        uint32_t g = now - a->last_us;
        if (g > r->max_gap_us) r->max_gap_us = g;
        unsigned b = 0;
        while (b < AP_GAP_BINS - 1u && g >= k_bins_us[b]) b++;
        r->hist[b]++;
    }
    a->last_us = now ? now : 1u;
    // Lateness: arrival minus RTP time (44.1 kHz, about 22.676 us per sample) against its minimum.
    if (!a->anchored) {
        a->anchored = true;
        a->ts0 = ts;
        a->t_anchor = now;
        a->d_min = 0;
    } else {
        int64_t ts_us = ((int64_t)(int32_t)(ts - a->ts0) * 1486077) >> 16;
        int64_t dv = (int64_t)(int32_t)(now - a->t_anchor) - ts_us;
        if (dv < a->d_min) a->d_min = dv;
        uint64_t l64 = (uint64_t)(dv - a->d_min);
        uint32_t late = l64 > 0xFFFFFFFFu ? 0xFFFFFFFFu : (uint32_t)l64;
        if (late > r->worst_late_us) r->worst_late_us = late;
    }
    if (a->key_ready && !a->proof_owed && u->len >= 28u && (int32_t)(now - a->proof_due) >= 0) {
        memcpy(a->proof, d + 12, 16);
        a->proof_owed = true;
        a->proof_due = now + AP_PROOF_US;
        a->kick();
    }
    return true;
}

// ---- owner ----

void ap_recv_start(ApRecv *a) {
    NetTcp *t = a->tcp;
    const NetIf *n = a->net;
    const ApRsaKey *k = a->key;
    uint32_t (*now)(void) = a->now_us;
    void (*kick)(void) = a->kick;
    memset(a, 0, offsetof(ApRecv, tx));
    a->tcp = t;
    a->net = n;
    a->key = k;
    a->now_us = now;
    a->kick = kick;
    session_reset(a);
    ap_rsa_init(&a->rsa, k, &a->work, a->io, now);
    net_tcp_listen(t, 0, AP_PORT_RTSP, &k_ops, a, a->tx, AP_TX_BYTES);
}

void ap_recv_stop(ApRecv *a) {
    net_tcp_listen(a->tcp, 0, 0, NULL, NULL, NULL, 0);
    session_reset(a);
    a->info.state = AP_ST_IDLE;
}
