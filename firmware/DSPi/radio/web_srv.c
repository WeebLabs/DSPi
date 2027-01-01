/*
 * web_srv.c: HTTP and WebSocket for the web console (SDK-free). Every HTTP answer closes its
 * connection; only a WebSocket stays. Design: current_architecture.md "Web console server".
 */
#include "web_srv.h"
#include "ap_sha1.h"

#include <string.h>

enum { WEB_M_HEAD = 0, WEB_M_SEND, WEB_M_WS };
enum { WEB_R_NONE = 0, WEB_R_PAGE, WEB_R_HEADPHONES, WEB_R_DEVICES, WEB_R_WS, WEB_R_WELCOME, WEB_R_GO_ON, WEB_R_GO_APP };

#define WS_CLOSE 8u
#define WS_PING  9u
#define WS_PONG  10u

static bool later(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }
// Paced, and the time is still ahead. One further ahead than any pace is a leftover from before a rest: the clock wraps.
static bool held(const WebSrv *w, uint32_t now, uint32_t until) { return w->pace_us && until - now - 1u < WEB_PACE_MAX_US; }
static char lower(char c) { return c >= 'A' && c <= 'Z' ? (char)(c + 32) : c; }

// ---- text into the send buffer ----

static void put(WebConn *c, const char *s) { net_tcp_write(&c->t, s, (uint16_t)strlen(s)); }

static void put_num(WebConn *c, uint32_t v) {
    char b[11];
    unsigned i = sizeof b - 1u;
    b[i] = 0;
    do b[--i] = (char)('0' + v % 10u);
    while (v /= 10u);
    put(c, b + i);
}

static void put_ip(WebConn *c) {
    uint32_t ip = c->w->n->ip;
    for (int s = 24; s >= 0; s -= 8) {
        put_num(c, (ip >> s) & 0xFFu);
        if (s) put(c, ".");
    }
}

// A name in a JSON string: quotes, backslashes and control characters become spaces or are escaped.
static void put_json(WebConn *c, const uint8_t *s, unsigned max) {
    for (unsigned i = 0; i < max && s[i]; i++) {
        if (s[i] == '"' || s[i] == '\\') put(c, "\\");
        char one[2] = { (char)(s[i] < 0x20u ? ' ' : s[i]), 0 };
        put(c, one);
    }
}

// The gzip trailer (CRC-32 and length of the file) names the content: "<16 hex digits>".
static void etag(const WebFile *f, char out[19]) {
    static const char hex[] = "0123456789abcdef";
    out[0] = out[17] = '"';
    out[18] = 0;
    for (unsigned i = 0; i < 8; i++) {
        uint8_t b = f->data[f->len - 8u + i];
        out[1 + 2 * i] = hex[b >> 4];
        out[2 + 2 * i] = hex[b & 15];
    }
}

// ---- answers ----

static const char k_common[] =
    "Connection: close\r\nX-Content-Type-Options: nosniff\r\nReferrer-Policy: no-referrer\r\n";
static const char k_csp[] =
    "Content-Security-Policy: default-src 'self'; script-src 'self' 'unsafe-inline'; "
    "style-src 'self' 'unsafe-inline'; img-src 'self' data: blob:; "
    "connect-src 'self' https://raw.githubusercontent.com ws: wss:; frame-ancestors 'none'\r\n";

static void finish(WebConn *c) {
    c->mode = WEB_M_SEND;
    if (!c->left) net_tcp_close(&c->t);
}

static void answer_text(WebConn *c, const char *status, const char *text) {
    put(c, "HTTP/1.1 ");
    put(c, status);
    put(c, "\r\nContent-Type: text/plain\r\nCache-Control: no-store\r\nContent-Length: ");
    put_num(c, (uint32_t)strlen(text));
    put(c, "\r\n");
    put(c, k_common);
    put(c, "\r\n");
    put(c, text);
    c->left = 0;
    finish(c);
}

static void answer_file(WebConn *c, uint8_t id, const char *type) {
    WebSrv *w = c->w;
    WebFile f = w->ops->file(w->ctx, id);
    if (f.len < 18u) {   // no gzip member is shorter
        answer_text(c, "404 Not Found", "Not in this firmware");
        return;
    }
    char tag[19];
    etag(&f, tag);
    bool same = strcmp(c->u.h.inm, tag) == 0;
    put(c, same ? "HTTP/1.1 304 Not Modified\r\n" : "HTTP/1.1 200 OK\r\n");
    put(c, "ETag: ");
    put(c, tag);
    put(c, "\r\nCache-Control: no-cache\r\n");
    put(c, k_common);
    put(c, k_csp);
    if (!same) {
        put(c, "Content-Encoding: gzip\r\nContent-Type: ");
        put(c, type);
        put(c, "\r\nContent-Length: ");
        put_num(c, f.len);
        put(c, "\r\n");
        c->file = f.data;
        c->left = f.len;
        w->st.pages++;
    }
    put(c, "\r\n");
    finish(c);
}

// The bridge's list of devices, here with one entry. DISCOVER layout: ctrl_wire.h.
static void put_devices(WebConn *c, const uint8_t *d, bool held) {
    put(c, "[{\"here\":true,\"host\":\"");
    put_ip(c);
    put(c, "\",\"name\":\"");
    put_json(c, d + 16, 32);
    put(c, "\",\"firmware\":\"");
    for (unsigned i = 2; i < 5; i++) {
        put_num(c, d[i]);
        if (i < 4) put(c, ".");
    }
    if (d[5]) {
        put(c, " beta ");
        put_num(c, d[5]);
    }
    put(c, "\",\"serial\":\"");
    put_json(c, d + 48, 16);
    put(c, d[7] & 1u ? "\",\"needsKey\":true,\"heldBy\":\"" : "\",\"needsKey\":false,\"heldBy\":\"");
    if (held && !d[73]) put(c, "another console");
    else if (held) put_json(c, d + 73, CTRL_WIRE_NAME_LEN);
    put(c, "\"}]");
}

static void answer_devices(WebConn *c) {
    uint8_t d[CTRL_WIRE_DISCOVER_LEN];
    c->w->ops->about(c->w->ctx, d);
    put(c, "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-store\r\n");
    put(c, k_common);
    put(c, "\r\n");   // no length: the end of the connection ends it
    put_devices(c, d, (d[CTRL_WIRE_DISC_HOLDER] & 2u) != 0);
    finish(c);
}

// What each system expects from its own address when the way to the internet is open. Anything else opens its
// sign-in window, which is how the welcome page gets seen.
static const struct { const char *path, *status, *type, *text; } k_probe[] = {
    { "/generate_204",              "204 No Content", NULL,        "" },   // Android, Chrome
    { "/gen_204",                   "204 No Content", NULL,        "" },
    { "/hotspot-detect.html",       "200 OK", "text/html",
      "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>" },   // Apple
    { "/library/test/success.html", "200 OK", "text/html",
      "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>" },
    { "/connecttest.txt",           "200 OK", "text/plain", "Microsoft Connect Test" },
    { "/ncsi.txt",                  "200 OK", "text/plain", "Microsoft NCSI" },
    { "/canonical.html",            "200 OK", "text/html",
      "<meta http-equiv=\"refresh\" content=\"0;url=https://support.mozilla.org/kb/captive-portal\"/>" },   // Firefox
    { "/success.txt",               "200 OK", "text/plain", "success\n" },
};

// To a page of ours, by address.
static void go_to(WebConn *c, const char *path) {
    put(c, "302 Found\r\nLocation: http://");
    put_ip(c);
    put(c, path);
    put(c, "\r\nContent-Length: 0");
}
static void answer_empty(WebConn *c, const char *path) {
    put(c, "HTTP/1.1 ");
    if (path) go_to(c, path);
    else put(c, "204 No Content");
    put(c, "\r\nCache-Control: no-store\r\n");
    put(c, k_common);
    put(c, "\r\n");
    c->left = 0;
    finish(c);
}

// A foreign name in our own network, where every name leads here. Nothing of ours is served under it: the
// asker is sent to our address, or told that all is well once its user has gone on from the welcome page.
static void answer_guest(WebConn *c, bool met) {
    unsigned i = c->u.h.probe;
    c->w->st.guests++;
    put(c, "HTTP/1.1 ");
    if (met && i) {
        i--;
        put(c, k_probe[i].status);
        if (k_probe[i].type) {
            put(c, "\r\nContent-Type: ");
            put(c, k_probe[i].type);
            put(c, "\r\nContent-Length: ");
            put_num(c, (uint32_t)strlen(k_probe[i].text));
        }
    } else {
        go_to(c, "/welcome");
    }
    put(c, "\r\nCache-Control: no-store\r\n");
    put(c, k_common);
    put(c, "\r\n");
    if (met && c->u.h.probe) put(c, k_probe[i].text);
    c->left = 0;
    finish(c);
}

static void base64(const uint8_t *p, unsigned n, char *o) {
    static const char k[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for (unsigned i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)p[i] << 16 | (i + 1 < n ? (uint32_t)p[i + 1] << 8 : 0u) | (i + 2 < n ? p[i + 2] : 0u);
        *o++ = k[v >> 18];
        *o++ = k[(v >> 12) & 63];
        *o++ = i + 1 < n ? k[(v >> 6) & 63] : '=';
        *o++ = i + 2 < n ? k[v & 63] : '=';
    }
    *o = 0;
}

static bool ws_put(WebConn *c, uint8_t op, const uint8_t *d, uint16_t n);

static unsigned ws_count(const WebSrv *w) {
    unsigned n = 0;
    for (unsigned i = 0; i < WEB_CONNS; i++) n += w->c[i].mode == WEB_M_WS && w->c[i].t.state != TCP_CLOSED;
    return n;
}

static void answer_ws(WebConn *c) {
    WebSrv *w = c->w;
    if (!c->u.h.upgrade || !c->u.h.key[0]) {
        answer_text(c, "400 Bad Request", "WebSocket only");
        return;
    }
    if (ws_count(w) >= WEB_WS_MAX) {
        answer_text(c, "503 Service Unavailable", "Too many pages are open");
        return;
    }
    static const char guid[] = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    ApSha1 s;
    uint8_t d[AP_SHA1_LEN];
    char b[29];
    ap_sha1_init(&s);
    ap_sha1_update(&s, (const uint8_t *)c->u.h.key, (uint32_t)strlen(c->u.h.key));
    ap_sha1_update(&s, (const uint8_t *)guid, sizeof guid - 1u);
    ap_sha1_final(&s, d);
    base64(d, sizeof d, b);
    put(c, "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: ");
    put(c, b);
    put(c, "\r\n\r\n");
    if (!++w->gen) w->gen = 1;
    c->gen = w->gen;
    c->rxl = c->req_len = 0;
    c->mode = WEB_M_WS;
    w->st.upgrades++;
    // The page behind this greeting talks to the DSPi without UDP in between: it need not repeat requests.
    ws_put(c, 1, (const uint8_t *)"dspi", 4);
}

// ---- request head ----

static bool ends_with(const char *s, unsigned n, const char *tail) {
    unsigned t = (unsigned)strlen(tail);
    return n >= t && memcmp(s + n - t, tail, t) == 0;
}

// An address of numbers, a plain name or a .local name. Any other name could be a foreign web site's
// that points here (DNS rebinding).
static bool host_ours(const char *h) {
    unsigned n = 0, dots = 0;
    bool digits = true;
    for (; h[n] && h[n] != ':'; n++) {
        if (h[n] == '.') dots++;
        else if (h[n] < '0' || h[n] > '9') digits = false;
    }
    return !dots || (digits && dots == 3) || ends_with(h, n, ".local");
}

static bool same_site(const WebHead *h) {
    return !h->origin[0] || (memcmp(h->origin, "http://", 7) == 0 && strcmp(h->origin + 7, h->host) == 0);
}

static bool path_is(const char *p, const char *want) {
    unsigned n = (unsigned)strlen(want);
    return strncmp(p, want, n) == 0 && (p[n] == ' ' || p[n] == '?');
}

static void request_line(WebHead *h) {
    h->started = true;
    h->get = memcmp(h->line, "GET ", 4) == 0;
    const char *p = h->line + 4;
    if (!h->get) return;
    h->what = path_is(p, "/") || path_is(p, "/index.html") ? WEB_R_PAGE
            : path_is(p, "/api/autoeq")                    ? WEB_R_HEADPHONES
            : path_is(p, "/api/devices")                   ? WEB_R_DEVICES
            : path_is(p, "/ws")                            ? WEB_R_WS
            : strncmp(p, "/welcome?on", 11) == 0           ? WEB_R_GO_ON
            : strncmp(p, "/welcome?app", 12) == 0          ? WEB_R_GO_APP
            : path_is(p, "/welcome")                       ? WEB_R_WELCOME
                                                           : WEB_R_NONE;
    for (unsigned i = 0; i < sizeof k_probe / sizeof *k_probe; i++)
        if (path_is(p, k_probe[i].path)) h->probe = (uint8_t)(i + 1u);
}

// The value of the header called name (lower case, with its colon), or NULL.
static const char *header(const char *line, const char *name) {
    for (; *name; name++, line++)
        if (lower(*line) != *name) return NULL;
    while (*line == ' ' || *line == '\t') line++;
    return line;
}

// A value too long for its place becomes one that matches nothing.
static void keep(char *to, unsigned cap, const char *v, bool cut, bool low) {
    unsigned n = (unsigned)strlen(v);
    while (n && (v[n - 1] == ' ' || v[n - 1] == '\t')) n--;
    if (cut || n >= cap) {
        to[0] = '.';
        to[1] = 0;
        return;
    }
    for (unsigned i = 0; i < n; i++) to[i] = low ? lower(v[i]) : v[i];
    to[n] = 0;
}

static void header_line(WebHead *h) {
    const char *v;
    if ((v = header(h->line, "host:"))) keep(h->host, sizeof h->host, v, h->cut, true);
    else if ((v = header(h->line, "origin:"))) keep(h->origin, sizeof h->origin, v, h->cut, true);
    else if ((v = header(h->line, "sec-websocket-key:"))) keep(h->key, sizeof h->key, v, h->cut, false);
    else if ((v = header(h->line, "if-none-match:"))) keep(h->inm, sizeof h->inm, v, h->cut, false);
    else if ((v = header(h->line, "upgrade:"))) h->upgrade = header(v, "websocket") != NULL;
}

static void respond(WebConn *c) {
    WebHead *h = &c->u.h;
    WebSrv *w = c->w;
    w->st.requests++;
    bool ours = host_ours(h->host);
    uint8_t now = !ours || !same_site(h) ? 0u : h->what == WEB_R_GO_ON ? WEB_GUEST_ON : h->what == WEB_R_GO_APP ? WEB_GUEST_APP : 0u;
    uint8_t guest = w->ops->guest ? w->ops->guest(w->ctx, c->t.mac, now) : 0u;
    if (!ours && guest) {
        answer_guest(c, guest == WEB_GUEST_ON);
    } else if (!ours || !same_site(h)) {
        w->st.refused++;
        answer_text(c, "403 Forbidden", "Not from this address");
    } else if (!h->get) {
        answer_text(c, "405 Method Not Allowed", "Not allowed");
    } else if (h->what == WEB_R_PAGE) {
        answer_file(c, WEB_F_PAGE, "text/html; charset=utf-8");
    } else if (h->what == WEB_R_HEADPHONES) {
        answer_file(c, WEB_F_HEADPHONES, "application/octet-stream");
    } else if (h->what == WEB_R_DEVICES) {
        answer_devices(c);
    } else if (h->what == WEB_R_WS) {
        answer_ws(c);
    } else if (guest && h->what == WEB_R_GO_APP) {
        answer_empty(c, NULL);
    } else if (guest == WEB_GUEST_APP && h->what == WEB_R_WELCOME) {
        answer_empty(c, "/");
    } else if (guest && (h->what == WEB_R_WELCOME || h->what == WEB_R_GO_ON)) {
        answer_file(c, WEB_F_WELCOME, "text/html; charset=utf-8");
    } else {
        answer_text(c, "404 Not Found", "Nothing here");
    }
}

// Returns the bytes used; the head may end before the data does.
static uint16_t take_head(WebConn *c, const uint8_t *d, uint16_t n) {
    WebHead *h = &c->u.h;
    for (uint16_t i = 0; i < n; i++) {
        if (++h->total > WEB_HEAD_MAX) {
            c->w->st.bad++;
            net_tcp_abort(&c->t);
            c->mode = WEB_M_SEND;
            return n;
        }
        if (d[i] != '\n') {
            if (h->n < sizeof h->line - 1u) h->line[h->n++] = d[i] ? (char)d[i] : ' ';
            else h->cut = true;
            continue;
        }
        if (h->n && h->line[h->n - 1] == '\r') h->n--;
        memset(h->line + h->n, 0, sizeof h->line - h->n);
        if (h->n) {
            if (h->started) header_line(h);
            else request_line(h);
        } else if (h->started) {
            respond(c);
            return (uint16_t)(i + 1u);
        }
        h->n = 0;
        h->cut = false;
    }
    return n;
}

// ---- WebSocket ----

static bool ws_put(WebConn *c, uint8_t op, const uint8_t *d, uint16_t n) {
    uint8_t h[4] = { (uint8_t)(0x80u | op), (uint8_t)n, 0, 0 };
    uint16_t hl = 2;
    if (n >= 126u) {
        h[1] = 126;
        net_put16(h + 2, n);
        hl = 4;
    }
    if (net_tcp_tx_free(&c->t) < hl + n) return false;
    net_tcp_write(&c->t, h, hl);
    if (n) net_tcp_write(&c->t, d, n);
    return true;
}

static CtrlAddr addr_of(const WebConn *c) {
    CtrlAddr a = { c->i + 1u, c->gen, { 0 } };
    memcpy(a.mac, c->t.mac, 6);
    return a;
}

static void ws_gone(WebConn *c) {
    if (c->mode != WEB_M_WS) return;
    CtrlAddr a = addr_of(c);
    c->mode = WEB_M_SEND;
    c->left = 0;
    c->req_len = 0;
    c->w->ops->ws_closed(c->w->ctx, &a);
}

static void ws_end(WebConn *c) {
    ws_put(c, WS_CLOSE, NULL, 0);
    net_tcp_close(&c->t);
    ws_gone(c);
}

// Collects one frame in rx. A control request stays there until it is answered; until then nothing
// more is taken.
static uint16_t take_ws(WebConn *c, const uint8_t *d, uint16_t n) {
    uint16_t used = 0;
    while (used < n && c->mode == WEB_M_WS && !c->req_len) {
        uint8_t *r = c->u.rx;
        uint16_t head = 6, len = 0;
        if (c->rxl >= 2) {
            len = r[1] & 0x7Fu;
            if (len == 126u) {
                head = 8;
                len = c->rxl >= 4 ? net_be16(r + 2) : 0;
            }
        }
        uint16_t want = c->rxl < 2 ? 2 : c->rxl < head ? head : (uint16_t)(head + len);
        if (c->rxl < want) {
            uint16_t k = (uint16_t)(want - c->rxl);
            if (k > n - used) k = (uint16_t)(n - used);
            memcpy(r + c->rxl, d + used, k);
            c->rxl = (uint16_t)(c->rxl + k);
            used = (uint16_t)(used + k);
            if (c->rxl < want) break;
        }
        if (c->rxl == 2 && ((r[0] & 0xF0u) != 0x80u || !(r[1] & 0x80u) || (r[1] & 0x7Fu) == 127u)) {
            c->w->st.bad++;   // a fragment, an extension, no mask, or far too long
            ws_end(c);
            return n;
        }
        if (c->rxl < head) continue;
        if (c->rxl == head) {
            len = head == 8 ? net_be16(r + 2) : (uint16_t)(r[1] & 0x7Fu);
            if (len > WEB_MSG_MAX) {
                c->w->st.bad++;
                ws_end(c);
                return n;
            }
            if (len) continue;
        }
        const uint8_t *mask = r + head - 4;
        uint8_t *p = r + head, op = r[0] & 0x0Fu;
        for (uint16_t i = 0; i < len; i++) p[i] ^= mask[i & 3u];
        c->rxl = 0;
        if (op == WS_CLOSE) {
            ws_end(c);
            return n;
        }
        if (op == WS_PING && len <= 125u) ws_put(c, WS_PONG, p, len);
        if (op == 2u && len && p[0] == CTRL_WIRE_SYNC) {
            c->req_at = head;
            c->req_len = len;
        }
    }
    return c->mode == WEB_M_WS ? used : n;
}

// ---- TCP side ----

static bool on_accept(void *ctx, uint32_t ip, uint16_t port) { (void)ctx, (void)ip, (void)port; return true; }

static uint16_t on_recv(void *ctx, NetTcp *t, const uint8_t *d, uint16_t n) {
    WebConn *c = ctx;
    (void)t;
    uint16_t used = 0;
    if (c->mode == WEB_M_HEAD) used = take_head(c, d, n);
    if (c->mode == WEB_M_WS) return (uint16_t)(used + take_ws(c, d + used, (uint16_t)(n - used)));
    return n;   // whatever follows an answered request is of no interest
}

static uint16_t on_space(void *ctx) {
    const WebConn *c = ctx;
    if (c->mode != WEB_M_WS) return NET_TCP_WND_MAX;
    return c->req_len ? 0 : (uint16_t)(WEB_RX - c->rxl);
}

static void on_event(void *ctx, NetTcp *t, uint8_t ev, uint8_t why) {
    WebConn *c = ctx;
    (void)why;
    if (ev == TCP_EV_OPEN) {
        c->mode = WEB_M_HEAD;
        c->left = 0;
        c->rxl = c->req_len = 0;
        c->t_open = t->last_rx;
        memset(&c->u.h, 0, sizeof c->u.h);
    } else if (ev == TCP_EV_PEER_FIN) {
        ws_gone(c);
        if (!c->left) net_tcp_close(t);
    } else {
        ws_gone(c);
        c->left = 0;
    }
}

static const NetTcpOps k_ops = { on_accept, on_recv, on_space, on_event, NULL };

static bool asked_nothing(const WebConn *c) {
    return c->t.state == TCP_ESTABLISHED && c->mode == WEB_M_HEAD && !c->u.h.total;
}

// The connection a segment belongs to; for a SYN a free one, or one that is only closing down.
static WebConn *pick(WebSrv *w, uint32_t src, uint16_t sport, bool syn, uint32_t now) {
    WebConn *closing = NULL, *spare = NULL;
    for (unsigned i = 0; i < WEB_CONNS; i++) {
        WebConn *c = &w->c[i];
        if (c->t.state != TCP_CLOSED && c->t.pip == src && c->t.pport == sport) return c;
    }
    if (!syn) return &w->c[0];   // of no connection: answered with an RST
    for (unsigned i = 0; i < WEB_CONNS; i++) {
        WebConn *c = &w->c[i];
        uint8_t st = c->t.state;
        if (st == TCP_CLOSED) return c;
        if (st == TCP_TIME_WAIT || st == TCP_LAST_ACK || st == TCP_CLOSING || st == TCP_FIN_WAIT_2) closing = c;
        else if ((asked_nothing(c) && now - c->t_open >= WEB_SPARE_US) || net_tcp_quiet(&c->t, now)) spare = c;
    }
    if (closing) return closing;
    // Browsers open connections ahead of need. The reset frees one for this SYN's repeat.
    if (spare) net_tcp_abort(&spare->t);
    return NULL;
}

static bool web_rx(void *ctx, NetIf *n, struct RadioSvc *s, uint8_t *eth, uint16_t ihl, uint16_t tot, uint32_t src) {
    WebSrv *w = ctx;
    const uint8_t *h = eth + NET_ETH_HDR + ihl;
    if (!w->on || tot - ihl < (int)NET_TCP_HDR || net_be16(h + 2) != WEB_PORT)
        return w->next ? w->next(w->next_ctx, n, s, eth, ihl, tot, src) : false;
    WebConn *c = pick(w, src, net_be16(h), (h[13] & 0x12u) == 0x02u, radio_svc_now(s));
    if (!c) {
        w->st.full++;   // no answer: the browser asks again, where an RST would end the request
        return true;
    }
    return net_tcp_rx(&c->t, n, s, eth, ihl, tot, src);
}

void web_srv_init(WebSrv *w, NetIf *n, const WebOps *ops, void *ctx) {
    memset(w, 0, sizeof *w);
    w->n = n;
    w->ops = ops;
    w->ctx = ctx;
    w->next = n->on_tcp;
    w->next_ctx = n->tcp_ctx;
    for (unsigned i = 0; i < WEB_CONNS; i++) {
        WebConn *c = &w->c[i];
        c->w = w;
        c->i = (uint8_t)i;
        net_tcp_init(&c->t, n);
        c->t.seed = i * 0x9E3779B9u;
        net_tcp_listen(&c->t, 0, WEB_PORT, &k_ops, c, c->tx, sizeof c->tx);
    }
    n->on_tcp = web_rx;
    n->tcp_ctx = w;
}

void web_srv_config(WebSrv *w, bool on) {
    if (w->on && !on)
        for (unsigned i = 0; i < WEB_CONNS; i++) net_tcp_abort(&w->c[i].t);
    w->on = on;
}

void web_srv_drop(WebSrv *w) {
    for (unsigned i = 0; i < WEB_CONNS; i++) net_tcp_drop(&w->c[i].t);
}

void web_srv_pace(WebSrv *w, uint32_t us) { w->pace_us = us; }
void web_srv_hold(WebSrv *w, uint32_t until) {
    w->file_at = until;
    w->ask_at = until - w->asked_at < WEB_ASK_MAX_US ? until : w->asked_at + WEB_ASK_MAX_US;
}

bool web_srv_open(const WebSrv *w) {
    for (unsigned i = 0; i < WEB_CONNS; i++)
        if (w->c[i].t.state != TCP_CLOSED) return true;
    return false;
}

// More of the file goes into the send buffer once it makes a full segment; paced, once it makes two, so
// that the peer acknowledges them at once instead of waiting for a second.
static bool pump_ready(const WebConn *c) {
    if (!c->left) return false;
    uint16_t room = net_tcp_tx_free(&c->t);
    return room >= (c->w->pace_us ? 2u * NET_TCP_MSS : NET_TCP_MSS) || room >= c->left;
}
static bool pump_due(const WebConn *c, uint32_t now) {
    return pump_ready(c) && !held(c->w, now, c->w->file_at);
}

static void pump(WebConn *c, uint32_t now) {
    uint16_t n = net_tcp_tx_free(&c->t);
    if (c->w->pace_us && n > 2u * NET_TCP_MSS) n = 2u * NET_TCP_MSS;
    c->w->file_at = now + c->w->pace_us;
    if (n > c->left) n = (uint16_t)c->left;
    n = net_tcp_write(&c->t, c->file, n);
    c->file += n;
    c->left -= n;
    if (!c->left) net_tcp_close(&c->t);
}

static bool head_late(const WebConn *c, uint32_t now) {
    return c->t.state == TCP_ESTABLISHED && c->mode == WEB_M_HEAD && later(now, c->t_open + WEB_HEAD_US);
}

bool web_srv_poll(WebSrv *w, struct RadioSvc *s, uint32_t now) {
    for (unsigned k = 0; k < WEB_CONNS; k++) {
        WebConn *c = &w->c[(w->rr + k) % WEB_CONNS];
        if (c->t.state == TCP_CLOSED) continue;
        if (head_late(c, now)) {
            c->mode = WEB_M_SEND;
            net_tcp_abort(&c->t);
        }
        if (pump_due(c, now)) pump(c, now);
        uint16_t segs = c->t.st.segs_out;
        net_tcp_poll(&c->t, w->n, s, now);
        if (c->t.st.segs_out == segs) continue;
        w->rr = (uint8_t)((c->i + 1u) % WEB_CONNS);
        return true;
    }
    return false;
}

static bool can_answer(const WebConn *c) {
    return c->mode == WEB_M_WS && c->req_len && net_tcp_tx_free(&c->t) >= WEB_MSG_MAX + 4u;
}
static bool ask_due(const WebConn *c, uint32_t now) { return can_answer(c) && !held(c->w, now, c->w->ask_at); }

uint32_t web_srv_next_us(const WebSrv *w, uint32_t now) {
    uint32_t at = now + NET_TCP_IDLE_US;
    for (unsigned i = 0; i < WEB_CONNS; i++) {
        const WebConn *c = &w->c[i];
        if (c->t.state == TCP_CLOSED) continue;
        if (pump_due(c, now) || ask_due(c, now) || head_late(c, now)) return now;
        uint32_t t = net_tcp_next_us(&c->t, now);
        if ((int32_t)(t - at) < 0) at = t;
        if (pump_ready(c) && (int32_t)(w->file_at - at) < 0) at = w->file_at;
        if (can_answer(c) && (int32_t)(w->ask_at - at) < 0) at = w->ask_at;
        if (c->t.state == TCP_ESTABLISHED && c->mode == WEB_M_HEAD && (int32_t)(c->t_open + WEB_HEAD_US - at) < 0)
            at = c->t_open + WEB_HEAD_US;
    }
    return at;
}

// ---- control messages ----

static WebConn *conn_of(const WebSrv *w, const CtrlAddr *a) {
    if (!web_addr(a)) return NULL;
    const WebConn *c = &w->c[a->ip - 1u];
    return c->mode == WEB_M_WS && c->gen == a->port && c->t.state != TCP_CLOSED ? (WebConn *)(uintptr_t)c : NULL;
}

const uint8_t *web_srv_req(WebSrv *w, uint32_t now, CtrlAddr *from, uint16_t *len) {
    for (unsigned k = 0; k < WEB_CONNS; k++) {
        WebConn *c = &w->c[(w->rr + k) % WEB_CONNS];
        if (!ask_due(c, now)) continue;
        *from = addr_of(c);
        *len = c->req_len;
        return c->u.rx + c->req_at;
    }
    return NULL;
}

void web_srv_req_done(WebSrv *w, uint32_t now, const CtrlAddr *from) {
    w->asked_at = now;
    w->ask_at = now + w->pace_us;
    WebConn *c = conn_of(w, from);
    if (c) c->req_len = 0;
}

bool web_srv_live(const WebSrv *w, const CtrlAddr *to) { return conn_of(w, to) != NULL; }

bool web_srv_room(const WebSrv *w, const CtrlAddr *to) {
    const WebConn *c = conn_of(w, to);
    return c && net_tcp_tx_free(&c->t) >= WEB_MSG_MAX + 4u;
}

bool web_srv_send(WebSrv *w, const CtrlAddr *to, const uint8_t *msg, uint16_t len) {
    WebConn *c = conn_of(w, to);
    return c && ws_put(c, 2, msg, len);
}

bool web_srv_peer(const WebSrv *w, const CtrlAddr *a, uint32_t *ip, uint16_t *port) {
    const WebConn *c = conn_of(w, a);
    if (!c) return false;
    *ip = c->t.pip;
    *port = c->t.pport;
    return true;
}
