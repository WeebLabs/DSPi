/*
 * web_srv.h: the web console served by the DSPi itself: HTTP/1.1 and WebSocket over a few TCP
 * connections of its own (SDK-free, flash only). A WebSocket message is one control request or
 * reply of ctrl_wire.h, as a UDP datagram would carry it. Design: current_architecture.md
 * "Web console server".
 */
#ifndef WEB_SRV_H
#define WEB_SRV_H

#include "ctrl_wire.h"
#include "net_tcp.h"

#define WEB_PORT      80u
#define WEB_CONNS     5u
#define WEB_WS_MAX    3u          // the page in control, one being told so, and one reload in between
#define WEB_TX        1200u       // two segments in flight and the next bytes behind them
#define WEB_RX        560u        // a WebSocket frame of WEB_MSG_MAX bytes with its 8 B header
#define WEB_MSG_MAX   532u        // a request (20 + 512) in; out, with the 4 B header, one full segment
#define WEB_HEAD_MAX  8192u       // a longer request head is refused
#define WEB_HEAD_US   10000000u   // a request not complete in this long: the connection is reset
#define WEB_SPARE_US  1000000u    // a connection that asked nothing for this long gives way to a new one
#define WEB_ASK_MAX_US 200000u    // a hold keeps a request back no longer than this after the one before
#define WEB_PACE_MAX_US 1000000u  // the longest pace and hold: what is further ahead is from before a rest

// Files. Every body is gzip data in flash, sent with Content-Encoding: gzip.
enum { WEB_F_PAGE = 0, WEB_F_HEADPHONES, WEB_F_WELCOME, WEB_FILES };
// New: gets the welcome page. On: went on from it, its system is told that all is well. App: its sign-in window
// (Android) is about to open the browser at the welcome's address, which leads to the console from now on.
enum { WEB_GUEST_NEW = 1, WEB_GUEST_ON, WEB_GUEST_APP };
typedef struct {
    const uint8_t *data;
    uint32_t len;
} WebFile;

typedef struct {
    WebFile (*file)(void *ctx, uint8_t id);                         // len 0: not in this image
    void (*about)(void *ctx, uint8_t out[CTRL_WIRE_DISCOVER_LEN]);   // the DISCOVER reply payload
    void (*ws_closed)(void *ctx, const CtrlAddr *a);                 // its WebSocket is gone
    // In the DSPi's own network: WEB_GUEST_* of the device, which becomes now if that is not 0. 0 in any other network.
    uint8_t (*guest)(void *ctx, const uint8_t mac[6], uint8_t now);
} WebOps;

struct WebSrv;
// The parts of a request head that are looked at; a line is kept only until it ends.
typedef struct {
    char line[200], host[72], origin[84], key[32], inm[24];
    uint16_t n, total;          // bytes in line; bytes of the whole head
    uint8_t  what;              // WEB_R_* in web_srv.c
    uint8_t  probe;             // a system's question whether this is the internet: k_probe, from 1
    bool     started, upgrade, cut, get;
} WebHead;

typedef struct {
    NetTcp   t;
    struct WebSrv *w;
    uint8_t  mode;              // WEB_M_* in web_srv.c
    uint8_t  i;
    uint16_t gen;               // port of this WebSocket's CtrlAddr: new for each one, never 0
    uint16_t rxl, req_at, req_len;   // WebSocket: bytes in rx; a request waiting for web_srv_req()
    const uint8_t *file;        // the rest of the body
    uint32_t left;
    uint32_t t_open;
    union {
        WebHead h;
        uint8_t rx[WEB_RX];
    } u;
    uint8_t  tx[WEB_TX];
} WebConn;

typedef struct {
    uint16_t requests, pages, upgrades, refused;   // refused: foreign Host or Origin
    uint16_t guests;            // foreign names answered in the own network
    uint16_t full, bad;         // full: a SYN with no free connection; bad: heads and frames
} WebStats;

typedef struct WebSrv {
    NetIf   *n;
    const WebOps *ops;
    void    *ctx;
    NetTcpFn next;              // the TCP hook behind this one
    void    *next_ctx;
    bool     on;
    uint8_t  rr;                // the connection polled first
    uint16_t gen;
    uint32_t pace_us, file_at;  // file data: at most two segments per pace_us, the next ones at file_at
    uint32_t ask_at, asked_at;  // paced: the next request is offered then; when the last one was answered
    WebStats st;
    WebConn  c[WEB_CONNS];
} WebSrv;

// Installs itself in front of the TCP hook already on n. Off until web_srv_config().
void web_srv_init(WebSrv *w, NetIf *n, const WebOps *ops, void *ctx);
void web_srv_config(WebSrv *w, bool on);
// Leaves the radio to Bluetooth: files go out two segments per us, and requests are answered one per us
// (0: as fast as they come). What goes out unasked, notifications and telemetry, is never held back.
void web_srv_pace(WebSrv *w, uint32_t us);
// Paced only: no file data before then, and no request, that one at most WEB_ASK_MAX_US after the last.
void web_srv_hold(WebSrv *w, uint32_t until);
// Radio restart: every connection ends, nothing is sent.
void web_srv_drop(WebSrv *w);
bool web_srv_open(const WebSrv *w);     // any connection exists
// Timers, file data and at most one segment. True when it built one.
bool web_srv_poll(WebSrv *w, struct RadioSvc *s, uint32_t now);
// now when web_srv_poll() would act or a request waits that can be answered, else the first timer.
uint32_t web_srv_next_us(const WebSrv *w, uint32_t now);

// A WebSocket's address in ctrl_wire: 0.0.0.x, which no network peer can have, and its gen as the port.
static inline bool web_addr(const CtrlAddr *a) { return a->ip && a->ip <= WEB_CONNS; }
// A whole control request that can be answered now: its message and sender. NULL when none waits.
const uint8_t *web_srv_req(WebSrv *w, uint32_t now, CtrlAddr *from, uint16_t *len);
void web_srv_req_done(WebSrv *w, uint32_t now, const CtrlAddr *from);
bool web_srv_live(const WebSrv *w, const CtrlAddr *to);
bool web_srv_room(const WebSrv *w, const CtrlAddr *to);   // a message of WEB_MSG_MAX bytes fits
bool web_srv_send(WebSrv *w, const CtrlAddr *to, const uint8_t *msg, uint16_t len);
// The real address behind a web_addr(), for the holder readouts. False when it is gone.
bool web_srv_peer(const WebSrv *w, const CtrlAddr *a, uint32_t *ip, uint16_t *port);

#endif // WEB_SRV_H
