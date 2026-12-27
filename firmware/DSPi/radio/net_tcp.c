/*
 * net_tcp.c: minimal TCP, one connection, passive open (SDK-free).
 * RFC 9293 with RFC 5961 challenge ACKs; simplifications: research_wifi.md 6 and
 * current_architecture.md "TCP (AirPlay stage 1)".
 */
#include "net_tcp.h"

#include <string.h>

#define IP_TCP   6u
#define TH_FIN   0x01u
#define TH_SYN   0x02u
#define TH_RST   0x04u
#define TH_PSH   0x08u
#define TH_ACK   0x10u

// Connection flags. QUIET: the app was already told the connection ended (RST still owed).
enum { TF_ACK = 0x01, TF_FINQ = 0x02, TF_FINSENT = 0x04, TF_RSTQ = 0x08, TF_TIMER = 0x10,
       TF_PROBE = 0x20, TF_QUIET = 0x40 };

#define SEQ_LT(a, b)  ((int32_t)((a) - (b)) < 0)
#define RTO_INIT_MS   ((uint16_t)(NET_TCP_RTO_US / 1000u))
#define RTO_MAX_MS    (NET_TCP_RTO_MAX_US / 1000u)

static bool after(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

static uint32_t pseudo(uint32_t src, uint32_t dst, uint16_t len) {
    return (src >> 16) + (src & 0xFFFFu) + (dst >> 16) + (dst & 0xFFFFu) + IP_TCP + len;
}

// RFC 1071 in flash: calling net_sum() would keep its RAM copy linked (current_architecture.md "RAM tiers").
static uint16_t csum(const uint8_t *p, uint32_t n, uint32_t acc) {
    for (; n >= 2; p += 2, n -= 2) acc += (uint32_t)((p[0] << 8) | p[1]);
    if (n) acc += (uint32_t)p[0] << 8;
    while (acc >> 16) acc = (acc & 0xFFFFu) + (acc >> 16);
    return (uint16_t)~acc;
}

void net_tcp_init(NetTcp *t, NetIf *n) {
    memset(t, 0, sizeof *t);
    n->on_tcp = net_tcp_rx;
    n->tcp_ctx = t;
}

static const NetTcpListen *lst(const NetTcp *t) { return &t->lst[t->li]; }

static void tell(NetTcp *t, uint8_t ev, uint8_t why) {
    const NetTcpListen *l = lst(t);
    if (l->ops) l->ops->event(l->ctx, t, ev, why);
}

// Ends the connection. The app is told unless it never heard of it (SYN_RCVD) or already was.
static void end(NetTcp *t, uint8_t why) {
    bool told = t->state != TCP_SYN_RCVD && t->state != TCP_TIME_WAIT && t->state != TCP_CLOSED &&
                !(t->flags & TF_QUIET);
    t->state = TCP_CLOSED;
    t->flags = 0;
    t->txl = 0;
    if (told) tell(t, TCP_EV_END, why);
}

// Our side is finished: the app hears the end now, TCP keeps a short guard.
static void time_wait(NetTcp *t, uint32_t now) {
    if (!(t->flags & TF_QUIET)) tell(t, TCP_EV_END, TCP_END_CLOSED);
    t->state = TCP_TIME_WAIT;
    t->flags &= (uint8_t)(TF_ACK);
    t->txl = 0;
    t->due = now + NET_TCP_TIME_WAIT_US;
}

static void rst_owed(NetTcp *t, uint8_t why) {
    t->flags |= TF_RSTQ;
    t->why = why;
}

void net_tcp_drop(NetTcp *t) {
    if (t->state != TCP_CLOSED) end(t, TCP_END_LINK);
}

void net_tcp_listen(NetTcp *t, uint8_t li, uint16_t port, const NetTcpOps *ops, void *ctx,
                    uint8_t *tx, uint16_t tx_cap) {
    if (li >= NET_TCP_LISTENERS) return;
    NetTcpListen *l = &t->lst[li];
    if (t->state != TCP_CLOSED && t->li == li) {
        // Same port refreshed: the connection stays, on a new send buffer only while the old holds nothing.
        if (ops && l->port == port && (l->tx == tx || !t->txl)) {
            l->ops = ops;
            l->ctx = ctx;
            l->tx = tx;
            l->tx_cap = tx_cap;
            return;
        }
        if (t->state == TCP_TIME_WAIT) {
            t->state = TCP_CLOSED;
            t->flags = 0;
        } else {
            end(t, TCP_END_ABORT);   // the app is told now; its buffer may go away
            if (t->lport) {
                t->state = TCP_SYN_RCVD;   // a state the app owns nothing in, until the RST leaves
                t->flags = TF_RSTQ | TF_QUIET;
            }
        }
    }
    l->ops = ops;
    l->ctx = ctx;
    l->tx = tx;
    l->tx_cap = tx_cap;
    l->port = ops ? port : 0;
}

static bool can_send_data(uint8_t st) { return st == TCP_ESTABLISHED || st == TCP_CLOSE_WAIT; }

uint16_t net_tcp_tx_free(const NetTcp *t) {
    if (!can_send_data(t->state) || (t->flags & (TF_FINQ | TF_RSTQ))) return 0;
    return (uint16_t)(lst(t)->tx_cap - t->txl);
}

uint16_t net_tcp_write(NetTcp *t, const void *data, uint16_t len) {
    uint16_t room = net_tcp_tx_free(t);
    if (len > room) len = room;
    if (len) memcpy(lst(t)->tx + t->txl, data, len);
    t->txl = (uint16_t)(t->txl + len);
    return len;
}

void net_tcp_close(NetTcp *t) {
    if (can_send_data(t->state)) t->flags |= TF_FINQ;
}

void net_tcp_abort(NetTcp *t) {
    if (t->state != TCP_CLOSED && t->state != TCP_TIME_WAIT) rst_owed(t, TCP_END_ABORT);
}

static uint16_t rx_window(const NetTcp *t) {
    const NetTcpListen *l = lst(t);
    uint16_t w = l->ops ? l->ops->space(l->ctx) : 0;
    return w > NET_TCP_WND_MAX ? (uint16_t)NET_TCP_WND_MAX : w;
}

// Builds a segment at eth + 34 (header, MSS option on a SYN, payload) and queues it.
static int send_seg(NetTcp *t, NetIf *n, RadioSvc *s, const uint8_t *dmac, uint32_t dst, uint16_t sport,
                    uint16_t dport, uint32_t seq, uint32_t ack, uint8_t fl, uint16_t wnd,
                    const uint8_t *data, uint16_t dlen) {
    uint8_t *eth = radio_eth_tx_buf(s);
    if (!eth) return RADIO_ERR_BUSY;
    uint8_t *h = eth + NET_ETH_HDR + NET_IP_HDR;
    uint16_t hl = (fl & TH_SYN) ? NET_TCP_HDR + 4u : NET_TCP_HDR;
    if (dlen) memcpy(h + hl, data, dlen);
    net_put16(h, sport);
    net_put16(h + 2, dport);
    net_put32(h + 4, seq);
    net_put32(h + 8, ack);
    h[12] = (uint8_t)((hl / 4u) << 4);
    h[13] = fl;
    net_put16(h + 14, wnd);
    h[16] = h[17] = h[18] = h[19] = 0;
    if (fl & TH_SYN) {
        h[20] = 2;
        h[21] = 4;
        net_put16(h + 22, NET_TCP_MSS);
    }
    uint16_t len = (uint16_t)(hl + dlen);
    net_put16(h + 16, csum(h, len, pseudo(n->ip, dst, len)));
    int r = net_ip_send(n, s, dmac, dst, IP_TCP, len);
    if (r == RADIO_OK) {
        t->st.segs_out++;
        if (fl & TH_RST) t->st.rst_out++;
    }
    return r;
}

static void arm(NetTcp *t, uint32_t now) {
    t->flags |= TF_TIMER;
    t->due = now + (uint32_t)t->rto_ms * 1000u;
}

// Data bytes sent and not yet acknowledged (the FIN, while in flight, is not data).
static uint32_t data_sent(const NetTcp *t) {
    uint32_t inflight = t->nxt - t->una;
    return ((t->flags & TF_FINSENT) && inflight) ? inflight - 1u : inflight;
}

static bool owed(const NetTcp *t) {
    if (t->state == TCP_CLOSED) return false;
    if (t->flags & (TF_ACK | TF_RSTQ | TF_PROBE)) return true;
    if (t->state == TCP_SYN_RCVD) return t->nxt == t->iss;
    if (!can_send_data(t->state) && t->state != TCP_FIN_WAIT_1 && t->state != TCP_CLOSING &&
        t->state != TCP_LAST_ACK)
        return false;
    if (t->flags & TF_FINSENT) return false;
    uint32_t sent = data_sent(t), inflight = t->nxt - t->una;
    if ((t->flags & TF_FINQ) && sent == t->txl) return true;
    uint32_t cwnd = t->swnd < 2u * t->mss ? t->swnd : 2u * t->mss;
    return t->txl > sent && cwnd > inflight;
}

bool net_tcp_owed(const NetTcp *t) { return owed(t); }

// Mirrors net_tcp_poll() branch by branch (link aside): a term missing here is a timer that never fires.
uint32_t net_tcp_next_us(const NetTcp *t, uint32_t now) {
    if (t->state == TCP_CLOSED) return now + NET_TCP_IDLE_US;
    if (owed(t)) return now;
    uint32_t at = t->due;
    if (t->state != TCP_TIME_WAIT) {
        if (t->state != TCP_SYN_RCVD &&
            ((t->swnd == 0 && t->txl > 0 && t->nxt == t->una && !(t->flags & TF_TIMER)) ||   // persist to arm
             (t->adv < NET_TCP_MSS && rx_window(t) >= NET_TCP_MSS)))                         // window update
            return now;
        uint32_t idle = t->last_rx + NET_TCP_IDLE_US;
        if (!(t->flags & TF_TIMER) || (int32_t)(idle - at) < 0) at = idle;
    }
    return after(now, at) ? now : at;
}

// One segment of whatever is owed. Returns true when something is still owed afterwards.
static bool output(NetTcp *t, NetIf *n, RadioSvc *s, uint32_t now) {
    uint16_t wnd = rx_window(t);
    if (t->flags & TF_RSTQ) {
        if (send_seg(t, n, s, t->mac, t->pip, t->lport, t->pport, t->nxt, t->rcv, TH_RST | TH_ACK, 0, NULL, 0) != RADIO_OK)
            return true;
        end(t, t->why);
        return false;
    }
    if (t->state == TCP_SYN_RCVD) {
        if (send_seg(t, n, s, t->mac, t->pip, t->lport, t->pport, t->iss, t->rcv, TH_SYN | TH_ACK, wnd, NULL, 0) != RADIO_OK)
            return true;
        t->flags &= (uint8_t)~TF_ACK;
        t->nxt = t->iss + 1u;
        t->adv = wnd;
        if (!(t->flags & TF_TIMER)) arm(t, now);
        return false;
    }
    bool fin_sent = (t->flags & TF_FINSENT) != 0;
    uint32_t inflight = t->nxt - t->una, sent = data_sent(t);
    uint16_t dlen = 0;
    if (!fin_sent && t->txl > sent && t->state != TCP_TIME_WAIT) {
        uint32_t cwnd = t->swnd < 2u * t->mss ? t->swnd : 2u * t->mss;
        uint32_t room = cwnd > inflight ? cwnd - inflight : 0, unsent = t->txl - sent;
        dlen = (uint16_t)(unsent < t->mss ? unsent : t->mss);
        if (dlen > room) dlen = (uint16_t)room;
        if (!dlen && (t->flags & TF_PROBE) && !inflight) dlen = 1;   // zero-window probe
    }
    bool fin = (t->flags & TF_FINQ) && !fin_sent && sent + dlen == t->txl;
    if (!dlen && !fin && !(t->flags & TF_ACK)) {
        t->flags &= (uint8_t)~TF_PROBE;
        return false;
    }
    uint8_t fl = TH_ACK | (dlen ? TH_PSH : 0) | (fin ? TH_FIN : 0);
    if (send_seg(t, n, s, t->mac, t->pip, t->lport, t->pport, t->nxt, t->rcv, fl, wnd,
                 lst(t)->tx + sent, dlen) != RADIO_OK)
        return true;
    t->adv = wnd;
    t->flags &= (uint8_t)~(TF_ACK | TF_PROBE);
    t->nxt += dlen + (fin ? 1u : 0u);
    if (fin) {
        t->flags |= TF_FINSENT;
        t->state = t->state == TCP_CLOSE_WAIT ? TCP_LAST_ACK : TCP_FIN_WAIT_1;
    }
    if ((dlen || fin) && !(t->flags & TF_TIMER)) arm(t, now);
    return owed(t);
}

bool net_tcp_poll(NetTcp *t, NetIf *n, RadioSvc *s, uint32_t now) {
    if (t->state == TCP_CLOSED) return false;
    if (!n->ip || !n->link) {
        net_tcp_drop(t);
        return false;
    }
    if (t->state == TCP_TIME_WAIT && after(now, t->due) && !(t->flags & TF_ACK)) {
        t->state = TCP_CLOSED;
        t->flags = 0;
        return false;
    }
    if (t->state != TCP_TIME_WAIT && !(t->flags & TF_RSTQ)) {
        if (after(now, t->last_rx + NET_TCP_IDLE_US)) {
            t->st.timeouts++;
            rst_owed(t, TCP_END_TIMEOUT);
        } else if ((t->flags & TF_TIMER) && after(now, t->due)) {
            t->flags &= (uint8_t)~TF_TIMER;
            if (++t->retries > NET_TCP_RETRIES) {
                t->st.timeouts++;
                rst_owed(t, TCP_END_TIMEOUT);
            } else {
                // Back to the oldest unacknowledged byte; a FIN in flight goes out again too.
                t->st.retransmits++;
                bool fin_lost = (t->flags & TF_FINSENT) && t->nxt != t->una;
                t->nxt = t->state == TCP_SYN_RCVD ? t->iss : t->una;
                if (fin_lost) {
                    t->flags &= (uint8_t)~TF_FINSENT;
                    if (t->state == TCP_FIN_WAIT_1) t->state = TCP_ESTABLISHED;
                    else t->state = TCP_CLOSE_WAIT;   // LAST_ACK, or CLOSING (the peer's FIN is in)
                }
                if (t->swnd == 0 && t->txl > 0) t->flags |= TF_PROBE;
                uint32_t r = (uint32_t)t->rto_ms * 2u;
                t->rto_ms = (uint16_t)(r > RTO_MAX_MS ? RTO_MAX_MS : r);
            }
        }
        // Persist: data waits on a zero window with nothing in flight.
        if (t->swnd == 0 && t->txl > 0 && t->nxt == t->una && !(t->flags & TF_TIMER) &&
            t->state != TCP_SYN_RCVD)
            arm(t, now);
        // Window update once the app has drained to at least one segment of space.
        if (t->state != TCP_SYN_RCVD && t->adv < NET_TCP_MSS && rx_window(t) >= NET_TCP_MSS) t->flags |= TF_ACK;
    }
    if (!owed(t)) return false;
    return output(t, n, s, now);
}

// ---- receive ----

// RST built in place over the received frame (RFC 9293 3.10.7.1). h is read before it is overwritten.
static void reply_rst(NetTcp *t, NetIf *n, RadioSvc *s, uint8_t *eth, uint32_t src, const uint8_t *h,
                      uint16_t seglen) {
    uint8_t fl = h[13];
    uint16_t sport = net_be16(h), dport = net_be16(h + 2);
    uint32_t seq = net_be32(h + 4), ack = net_be32(h + 8);
    if (fl & TH_ACK) send_seg(t, n, s, eth + 6, src, dport, sport, ack, 0, TH_RST, 0, NULL, 0);
    else send_seg(t, n, s, eth + 6, src, dport, sport, 0, seq + seglen, TH_RST | TH_ACK, 0, NULL, 0);
}

static uint16_t parse_mss(const uint8_t *h, uint16_t hl) {
    uint16_t mss = 536u;   // RFC 9293 default when the option is absent
    for (uint16_t i = NET_TCP_HDR; i < hl;) {
        uint8_t k = h[i];
        if (k == 0) break;
        if (k == 1) {
            i++;
            continue;
        }
        if (i + 1u >= hl || h[i + 1] < 2u || i + h[i + 1] > hl) break;
        if (k == 2 && h[i + 1] == 4u) mss = net_be16(h + i + 2);
        i = (uint16_t)(i + h[i + 1]);
    }
    if (mss > NET_TCP_MSS) mss = NET_TCP_MSS;   // what one packet buffer can carry
    if (mss < 64u) mss = 64u;
    return mss;
}

static uint32_t new_iss(NetTcp *t, uint32_t now) {
    t->seed = t->seed * 1664525u + 1013904223u + now;
    return (now << 6) ^ t->seed ^ (t->pip * 2654435761u) ^ ((uint32_t)t->pport << 16);
}

// A closing connection gives way to a new SYN, and so does one whose peer left without a word. A live
// one refuses it.
static bool replaceable(const NetTcp *t, uint32_t now) {
    if (net_tcp_quiet(t, now) && lst(t)->ops && lst(t)->ops->busy && !lst(t)->ops->busy(lst(t)->ctx)) return true;
    return t->state == TCP_CLOSED || t->state == TCP_TIME_WAIT || t->state == TCP_LAST_ACK ||
           t->state == TCP_CLOSING || t->state == TCP_FIN_WAIT_2;
}

static bool syn_new(NetTcp *t, NetIf *n, RadioSvc *s, uint8_t *eth, uint32_t src, const uint8_t *h,
                    uint16_t hl, uint16_t seglen, uint32_t now) {
    uint16_t sport = net_be16(h), dport = net_be16(h + 2);
    int li = -1;
    for (uint8_t i = 0; i < NET_TCP_LISTENERS; i++)
        if (t->lst[i].ops && t->lst[i].port == dport) li = i;
    if (li < 0) {
        t->st.closed_port++;
        reply_rst(t, n, s, eth, src, h, seglen);
        return true;
    }
    const NetTcpListen *l = &t->lst[li];
    if (!replaceable(t, now) || (t->flags & TF_RSTQ) || !l->ops->accept(l->ctx, src, sport)) {
        t->st.refused++;
        reply_rst(t, n, s, eth, src, h, seglen);
        return true;
    }
    end(t, TCP_END_ABORT);
    t->st.accepted++;
    t->li = (uint8_t)li;
    t->state = TCP_SYN_RCVD;
    t->retries = 0;
    memcpy(t->mac, eth + 6, 6);
    t->pip = src;
    t->pport = sport;
    t->lport = dport;
    t->swnd = net_be16(h + 14);
    t->mss = parse_mss(h, hl);
    t->rto_ms = RTO_INIT_MS;
    t->rcv = net_be32(h + 4) + 1u;
    t->iss = new_iss(t, now);
    t->una = t->nxt = t->iss;
    t->last_rx = now;
    return true;   // the SYN-ACK goes out from the next poll
}

// ACK field in a synchronised state. Returns false when the segment is done with.
static bool take_ack(NetTcp *t, uint32_t ack, uint16_t wnd, uint32_t now) {
    if (SEQ_LT(t->nxt, ack)) {   // acknowledges what was never sent
        t->flags |= TF_ACK;
        return false;
    }
    if (SEQ_LT(ack, t->una)) return true;   // old duplicate: its data may still be new
    t->swnd = wnd;
    t->retries = 0;
    uint32_t acked = ack - t->una;
    if (!acked) return true;
    bool fin_acked = (t->flags & TF_FINSENT) && ack == t->nxt;
    uint32_t data = acked - (fin_acked ? 1u : 0u);
    if (data > t->txl) data = t->txl;
    if (data) {
        memmove(lst(t)->tx, lst(t)->tx + data, t->txl - data);
        t->txl = (uint16_t)(t->txl - data);
    }
    t->una = ack;
    t->rto_ms = RTO_INIT_MS;
    t->flags &= (uint8_t)~TF_TIMER;
    if (t->nxt != t->una) arm(t, now);
    if (!fin_acked) return true;
    if (t->state == TCP_FIN_WAIT_1) {
        t->state = TCP_FIN_WAIT_2;
    } else if (t->state == TCP_CLOSING) {
        time_wait(t, now);
    } else if (t->state == TCP_LAST_ACK) {
        end(t, TCP_END_CLOSED);
        return false;
    }
    return true;
}

// Payload and FIN of a segment whose ACK is taken. seq, data and dlen may be trimmed here.
static void take_data(NetTcp *t, uint8_t fl, uint32_t seq, const uint8_t *data, uint16_t dlen, uint32_t now) {
    uint16_t seglen = (uint16_t)(dlen + ((fl & TH_FIN) ? 1u : 0u));
    if (SEQ_LT(seq, t->rcv)) {   // bytes already taken
        uint32_t old = t->rcv - seq;
        if (old >= seglen) {
            if (seglen) t->flags |= TF_ACK;
            return;
        }
        if (old > dlen) old = dlen;
        data += old;
        dlen = (uint16_t)(dlen - old);
        seq += old;
    }
    if (seq != t->rcv) {
        t->st.ooo++;
        t->flags |= TF_ACK;
        return;
    }
    bool open_rx = t->state == TCP_ESTABLISHED || t->state == TCP_FIN_WAIT_1 || t->state == TCP_FIN_WAIT_2;
    uint16_t took = 0;
    if (dlen && open_rx) {
        const NetTcpListen *l = lst(t);
        took = l->ops->recv(l->ctx, t, data, dlen);
        if (took > dlen) took = dlen;
        t->rcv += took;
    }
    if (dlen) t->flags |= TF_ACK;
    if (t->state == TCP_CLOSED || !(fl & TH_FIN) || took != dlen || !open_rx || (t->flags & TF_RSTQ)) return;
    t->rcv += 1u;
    t->flags |= TF_ACK;
    if (t->state == TCP_ESTABLISHED) {
        t->state = TCP_CLOSE_WAIT;
        tell(t, TCP_EV_PEER_FIN, 0);
    } else if (t->state == TCP_FIN_WAIT_1) {
        t->state = TCP_CLOSING;   // our FIN is not yet acknowledged
    } else {
        time_wait(t, now);
    }
}

static bool tcp_rx(void *ctx, NetIf *n, RadioSvc *s, uint8_t *eth, uint16_t ihl, uint16_t tot, uint32_t src);

bool net_tcp_rx(void *ctx, NetIf *n, RadioSvc *s, uint8_t *eth, uint16_t ihl, uint16_t tot, uint32_t src) {
#ifdef DSPI_RADIO_BENCH
    uint32_t t0 = radio_svc_now(s);
    bool r = tcp_rx(ctx, n, s, eth, ihl, tot, src);
    uint32_t us = radio_svc_now(s) - t0;
    NetBigProf *b = &net_big_prof;
    b->tag |= NET_TAG_TCP;
    if (us > b->tcp_worst) {
        b->tcp_worst = (uint16_t)(us > 0xFFFFu ? 0xFFFFu : us);
        b->tcp_len = tot;
    }
    return r;
#else
    return tcp_rx(ctx, n, s, eth, ihl, tot, src);
#endif
}

static bool tcp_rx(void *ctx, NetIf *n, RadioSvc *s, uint8_t *eth, uint16_t ihl, uint16_t tot, uint32_t src) {
    NetTcp *t = ctx;
    uint8_t *h = eth + NET_ETH_HDR + ihl;
    uint16_t tl = (uint16_t)(tot - ihl);
    uint32_t now = radio_svc_now(s);
    if (tl < NET_TCP_HDR || src == 0 || src >= 0xE0000000u) {
        t->st.bad++;
        return false;
    }
    uint16_t hl = (uint16_t)((h[12] >> 4) * 4u);
    if (hl < NET_TCP_HDR || hl > tl || csum(h, tl, pseudo(src, n->ip, tl)) != 0) {
        t->st.bad++;
        return false;
    }
    t->st.segs_in++;
    uint8_t fl = h[13];
    uint16_t sport = net_be16(h), dport = net_be16(h + 2), wnd = net_be16(h + 14);
    uint32_t seq = net_be32(h + 4), ack = net_be32(h + 8);
    uint16_t dlen = (uint16_t)(tl - hl);
    uint16_t seglen = (uint16_t)(dlen + ((fl & TH_SYN) ? 1u : 0u) + ((fl & TH_FIN) ? 1u : 0u));
    bool mine = t->state != TCP_CLOSED && t->pip == src && t->pport == sport && t->lport == dport;

    if (mine && t->state == TCP_TIME_WAIT && (fl & (TH_SYN | TH_ACK | TH_RST)) == TH_SYN) {
        t->state = TCP_CLOSED;   // a new incarnation of the same pair (RFC 6191)
        t->flags = 0;
        mine = false;
    }
    if (!mine) {
        if (fl & TH_RST) return true;
        if ((fl & (TH_SYN | TH_ACK)) == TH_SYN) return syn_new(t, n, s, eth, src, h, hl, seglen, now);
        t->st.closed_port++;
        reply_rst(t, n, s, eth, src, h, seglen);
        return true;
    }
    if (t->flags & TF_RSTQ) return true;   // being reset: nothing more is taken
    t->last_rx = now;
    if (t->state == TCP_TIME_WAIT) {
        if (fl & TH_RST) {
            t->state = TCP_CLOSED;
            t->flags = 0;
        } else if (fl & TH_FIN) {
            t->flags |= TF_ACK;
            t->due = now + NET_TCP_TIME_WAIT_US;
        }
        return true;
    }
    if (t->state == TCP_SYN_RCVD) {
        if (fl & TH_RST) {
            if (seq == t->rcv) {
                t->st.rst_in++;
                end(t, TCP_END_RESET);
            }
            return true;
        }
        if (fl & TH_SYN) {
            if (seq + 1u == t->rcv && !(fl & TH_ACK)) t->nxt = t->iss;   // repeated SYN: SYN-ACK again
            return true;
        }
        if (!(fl & TH_ACK)) return true;
        if (ack != t->iss + 1u) {
            reply_rst(t, n, s, eth, src, h, seglen);
            return true;
        }
        t->state = TCP_ESTABLISHED;
        t->una = t->nxt = ack;
        t->swnd = wnd;
        t->retries = 0;
        t->flags &= (uint8_t)~TF_TIMER;
        tell(t, TCP_EV_OPEN, 0);
        if (t->state != TCP_ESTABLISHED || (t->flags & TF_RSTQ)) return true;
    }
    // Synchronised states (RFC 9293 3.10.7.4), RST and SYN checked as RFC 5961 asks.
    if (fl & TH_RST) {
        if (seq == t->rcv) {
            t->st.rst_in++;
            end(t, TCP_END_RESET);
        } else if (SEQ_LT(t->rcv, seq) && SEQ_LT(seq, t->rcv + (t->adv ? t->adv : 1u))) {
            t->flags |= TF_ACK;   // challenge ACK
        }
        return true;
    }
    if (fl & TH_SYN) {
        t->flags |= TF_ACK;
        return true;
    }
    if (!(fl & TH_ACK)) return true;
    if (!take_ack(t, ack, wnd, now)) return true;
    if (t->state == TCP_CLOSED) return true;
    if (t->state == TCP_TIME_WAIT) {
        if (seglen) t->flags |= TF_ACK;
        return true;
    }
    take_data(t, fl, seq, h + hl, dlen, now);
    return true;
}
