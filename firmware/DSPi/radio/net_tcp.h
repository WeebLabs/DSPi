/*
 * net_tcp.h: minimal TCP for server roles (RTSP first), one connection at a time (SDK-free).
 * Passive open only, in-order receive, no window scaling, SACK or timestamps.
 * Rules and limits: current_architecture.md "TCP (AirPlay stage 1)".
 */
#ifndef NET_TCP_H
#define NET_TCP_H

#include <stdbool.h>
#include <stdint.h>
#include "net_ip.h"

#define NET_TCP_HDR        20u
#define NET_TCP_MSS        536u     // offered: a full segment plus 32 B of options fits radio_pkt
#define NET_TCP_WND_MAX    1072u    // two segments; the peer then never needs to queue a third
#define NET_TCP_LISTENERS  2u
#define NET_TCP_RTO_US     250000u  // first retransmit; doubles per retry up to NET_TCP_RTO_MAX_US
#define NET_TCP_RTO_MAX_US 8000000u
#define NET_TCP_RETRIES    7u       // about 24 s without an ACK, then RST
#define NET_TCP_IDLE_US    120000000u   // nothing received this long: RST (RTSP sends OPTIONS every 2 s)
#define NET_TCP_QUIET_US   30000000u    // a new client may take the place: longer than a paused sender's keepalive
#define NET_TCP_TIME_WAIT_US 2000000u

// Values reach hosts (DIAG.RADIO_TCP_STATUS): append only.
typedef enum {
    TCP_CLOSED = 0, TCP_SYN_RCVD, TCP_ESTABLISHED, TCP_CLOSE_WAIT, TCP_LAST_ACK,
    TCP_FIN_WAIT_1, TCP_FIN_WAIT_2, TCP_CLOSING, TCP_TIME_WAIT,
} TcpState;

// Why a connection ended (NetTcpOps.event with TCP_EV_END).
enum { TCP_END_CLOSED = 0, TCP_END_RESET, TCP_END_TIMEOUT, TCP_END_ABORT, TCP_END_LINK };
enum { TCP_EV_OPEN = 1, TCP_EV_PEER_FIN, TCP_EV_END };

struct NetTcp;
typedef struct {
    // A SYN for the listener's port: true accepts. Nothing is owed to the app until TCP_EV_OPEN.
    bool     (*accept)(void *ctx, uint32_t ip, uint16_t port);
    // In-order payload, inside the radio pass that delivered it. Returns bytes taken; the rest is
    // not acknowledged and the peer resends it. data lives in radio_pkt: copy, never keep.
    uint16_t (*recv)(void *ctx, struct NetTcp *t, const uint8_t *data, uint16_t len);
    uint16_t (*space)(void *ctx);   // free receive space: the advertised window
    void     (*event)(void *ctx, struct NetTcp *t, uint8_t ev, uint8_t why);
    // A connection quiet for NET_TCP_QUIET_US still serves its peer: a new SYN is refused. NULL: always.
    bool     (*busy)(void *ctx);
} NetTcpOps;

typedef struct {
    const NetTcpOps *ops;   // NULL: slot unused
    void    *ctx;
    uint8_t *tx;            // send buffer owned by the app; holds unacknowledged and unsent bytes
    uint16_t port, tx_cap;
} NetTcpListen;

// Counters, wrapping u16.
typedef struct {
    uint16_t segs_in, segs_out, retransmits, bad;   // bad: checksum, length or header failures
    uint16_t accepted, refused, closed_port;        // refused: SYN while the connection is busy
    uint16_t rst_in, rst_out, ooo, timeouts;        // ooo: out-of-order segments dropped
    uint16_t pad;
} NetTcpStats;

typedef struct NetTcp {
    NetTcpListen lst[NET_TCP_LISTENERS];
    uint8_t  state;         // TcpState
    uint8_t  li;            // listener of the connection
    uint8_t  flags;         // TF_* in net_tcp.c
    uint8_t  retries;
    uint8_t  mac[6];        // peer MAC from its SYN: there is no ARP cache
    uint8_t  why;           // TCP_END_* reported once an owed RST has gone out
    uint8_t  rsv;
    uint16_t pport, lport;  // peer port, our port
    uint16_t swnd, mss;     // peer window, send MSS
    uint16_t txl, adv;      // bytes in the send buffer from una, window last advertised
    uint16_t rto_ms, rsv2;  // current retransmit timeout
    uint32_t pip;
    uint32_t iss, una, nxt, rcv;
    uint32_t due;           // retransmit, persist or TIME_WAIT deadline (us)
    uint32_t last_rx;
    uint32_t seed;
    NetTcpStats st;
} NetTcp;

// The connection's peer has sent nothing for NET_TCP_QUIET_US: it may be gone.
static inline bool net_tcp_quiet(const NetTcp *t, uint32_t now) {
    return t->state != TCP_CLOSED && now - t->last_rx >= NET_TCP_QUIET_US;
}

// Installs the receive hook on n.
void net_tcp_init(NetTcp *t, NetIf *n);
// Slot li listens on port; tx is the app's send buffer. ops NULL stops listening and aborts
// that listener's connection. The same port again hands its connection to the new ops (and to a new
// buffer while the old one holds nothing); otherwise the connection is aborted.
void net_tcp_listen(NetTcp *t, uint8_t li, uint16_t port, const NetTcpOps *ops, void *ctx,
                    uint8_t *tx, uint16_t tx_cap);
// While UP: once net_tcp_next_us() is reached, or at once on link or address loss. Queues at most
// one segment, sent by the radio service. Returns true while output is owed.
bool net_tcp_poll(NetTcp *t, NetIf *n, struct RadioSvc *s, uint32_t now);
// Output owed now (timers aside: net_tcp_next_us() has those).
bool net_tcp_owed(const NetTcp *t);
// now when net_tcp_poll() at now would act (link aside), else its first timer. An app write, close,
// abort or change of space() made outside a radio pass can move it to now: wake the poll then.
uint32_t net_tcp_next_us(const NetTcp *t, uint32_t now);
// Radio restart or link loss: the connection ends with TCP_END_LINK, nothing is sent.
void net_tcp_drop(NetTcp *t);

// App side. write copies into the send buffer and returns the bytes taken.
uint16_t net_tcp_write(NetTcp *t, const void *data, uint16_t len);
uint16_t net_tcp_tx_free(const NetTcp *t);
void net_tcp_close(NetTcp *t);   // FIN once the send buffer has gone out
void net_tcp_abort(NetTcp *t);   // RST at the next poll

// NetIf.on_tcp (ctx is the NetTcp): a complete IPv4 TCP segment to our address.
bool net_tcp_rx(void *ctx, NetIf *n, struct RadioSvc *s, uint8_t *eth, uint16_t ihl, uint16_t tot, uint32_t src);

#endif // NET_TCP_H
