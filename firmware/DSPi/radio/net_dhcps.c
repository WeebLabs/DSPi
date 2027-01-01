/*
 * net_dhcps.c: DHCP server and name server for the DSPi's own network (SDK-free). net_dhcps.h.
 * The request and the reply share the packet buffer: everything needed is read before anything is built.
 */
#include "net_dhcps.h"

#include <string.h>

#define PORT_DNS   53u
#define MSG_LEN    300u            // BOOTP minimum; the reply fits
#define FIXED      240u            // up to and including the magic
#define MAGIC      0x63825363u
#define Q_END_MAX  272u            // header, the longest name, type and class
#define DNS_A      1u

enum { T_DISCOVER = 1, T_OFFER, T_REQUEST, T_DECLINE, T_ACK, T_NAK, T_RELEASE, T_INFORM };

static bool expired(uint32_t sec, uint32_t until) { return (int32_t)(sec - until) >= 0; }

static int find(const NetDhcps *d, const uint8_t mac[6]) {
    for (unsigned i = 0; i < DHCPS_LEASES; i++)
        if (d->l[i].used && !memcmp(d->l[i].mac, mac, 6)) return (int)i;
    return -1;
}

static bool is_free(const NetDhcps *d, unsigned i, uint32_t sec) {
    return !d->l[i].used || expired(sec, d->l[i].until);
}

// The device's own slot, else the one it asks for, else one never given out, else the longest expired.
static int choose(const NetDhcps *d, const uint8_t mac[6], uint32_t want, uint32_t sec) {
    int i = find(d, mac);
    if (i >= 0) return i;
    uint32_t w = want - (DHCPS_IP + 1u);
    if (w < DHCPS_LEASES && is_free(d, w, sec)) return (int)w;
    int best = -1;
    uint32_t age = 0;
    for (unsigned k = 0; k < DHCPS_LEASES; k++) {
        if (!d->l[k].used) return (int)k;
        if (expired(sec, d->l[k].until) && (best < 0 || sec - d->l[k].until > age)) {
            best = (int)k;
            age = sec - d->l[k].until;
        }
    }
    return best;
}

static uint8_t *opt32(uint8_t *o, uint8_t code, uint32_t v) {
    o[0] = code;
    o[1] = 4;
    net_put32(o + 2, v);
    return o + 6;
}

// keep: xid to chaddr of the request. yi 0 with an ACK answers an INFORM: no address, no lease time.
static void reply(NetIf *n, RadioSvc *s, uint8_t type, const uint8_t keep[44], uint32_t yi) {
    uint8_t *eth = radio_eth_tx_buf(s);
    if (!eth) return;              // busy: the device asks again
    uint8_t *m = eth + NET_UDP_OFF;
    memset(m, 0, MSG_LEN);
    memcpy(m, keep, 44);
    m[0] = 2;
    m[3] = 0;
    uint32_t ci = net_be32(m + 12);
    if (type == T_NAK) net_put32(m + 12, 0);
    memset(m + 16, 0, 12);         // yiaddr, siaddr, giaddr
    net_put32(m + 16, yi);
    net_put32(m + 236, MAGIC);
    uint8_t *o = m + FIXED;
    *o++ = 53;
    *o++ = 1;
    *o++ = type;
    o = opt32(o, 54, DHCPS_IP);
    if (type != T_NAK) {
        if (yi) o = opt32(o, 51, DHCPS_LEASE_S);
        o = opt32(o, 1, DHCPS_MASK);
        // Android takes no network without a router and a name server, so the DSPi names itself.
        o = opt32(o, 3, DHCPS_IP);
        o = opt32(o, 6, DHCPS_IP);
    }
    *o = 255;
    uint8_t mac[6];
    memcpy(mac, m + 28, 6);
    bool uni = ci && type == T_ACK;   // renewing or informing: it can be reached
    net_udp_send(n, s, uni ? mac : NULL, DHCPS_IP, uni ? ci : 0xFFFFFFFFu, NET_PORT_DHCPS, NET_PORT_DHCPC, MSG_LEN);
}

static void dhcp_in(NetDhcps *d, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    const uint8_t *m = u->data;
    if (u->len < FIXED + 3u || m[0] != 1 || m[1] != 1 || m[2] != 6 || net_be32(m + 24) || net_be32(m + 236) != MAGIC) return;
    uint8_t type = 0;
    uint32_t want = 0, server = 0;
    for (const uint8_t *o = m + FIXED, *end = m + u->len; o < end && *o != 255;) {
        if (*o == 0) {
            o++;
            continue;
        }
        if (end - o < 2 || end - o - 2 < o[1]) return;
        if (o[0] == 53 && o[1] == 1) type = o[2];
        if (o[0] == 50 && o[1] == 4) want = net_be32(o + 2);
        if (o[0] == 54 && o[1] == 4) server = net_be32(o + 2);
        o += 2 + o[1];
    }
    uint8_t keep[44];
    memcpy(keep, m, sizeof keep);
    const uint8_t *mac = keep + 28;
    uint32_t ci = net_be32(keep + 12);
    int i;
    switch (type) {
    case T_DISCOVER:
        i = choose(d, mac, want, n->sec);
        if (i < 0) {
            d->full++;
            return;
        }
        d->offers++;               // nothing is held for an offer: the REQUEST takes it
        reply(n, s, T_OFFER, keep, DHCPS_IP + 1u + (uint32_t)i);
        return;
    case T_REQUEST: {
        if (server && server != DHCPS_IP) return;   // it took another server's offer
        uint32_t a = want ? want : ci, w = a - (DHCPS_IP + 1u);
        i = find(d, mac);
        // Its own address, or after our restart the one it still remembers, when nobody else has it.
        if (w >= DHCPS_LEASES || (i >= 0 ? (uint32_t)i != w && !is_free(d, w, n->sec) : !is_free(d, w, n->sec))) {
            d->naks++;
            reply(n, s, T_NAK, keep, 0);
            return;
        }
        // Without an address of its own yet it has just joined, and gets the welcome page again.
        uint8_t met = ci && i >= 0 ? d->l[i].met : 0u;
        if (i >= 0) d->l[i].used = false;
        memcpy(d->l[w].mac, mac, 6);
        d->l[w].met = met;
        d->l[w].used = true;
        d->l[w].until = n->sec + DHCPS_LEASE_S;
        d->acks++;
        reply(n, s, T_ACK, keep, a);
        return;
    }
    case T_RELEASE:
        i = find(d, mac);
        if (i >= 0) d->l[i].used = false;
        return;
    case T_DECLINE:                // somebody else uses it: nobody gets it for one lease time
        i = find(d, mac);
        if (i >= 0) memset(d->l[i].mac, 0, 6);
        return;
    case T_INFORM:
        if (ci) reply(n, s, T_ACK, keep, 0);
        return;
    default:
        return;
    }
}

// Every name is ours: an A query gets our address, kept by nobody (TTL 0), any other type "nothing of the
// kind", so that nobody waits. The address is all there is behind it: TCP ports but the page's are refused.
static void dns_in(NetDhcps *d, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    const uint8_t *q = u->data;
    if (u->len < 17u || (q[2] & 0xF8u) || net_be16(q + 4) != 1u) return;
    uint16_t at = 12;
    while (at < u->len && q[at]) {
        if (q[at] > 63u) return;
        at = (uint16_t)(at + 1u + q[at]);
    }
    at = (uint16_t)(at + 5u);
    if (at > u->len || at > Q_END_MAX) return;
    bool a = net_be16(q + at - 4u) == DNS_A;
    uint32_t src = u->src;
    uint16_t sport = u->sport;
    uint8_t mac[6];
    memcpy(mac, u->smac, 6);
    uint8_t *eth = radio_eth_tx_buf(s);
    if (!eth) return;
    uint8_t *m = eth + NET_UDP_OFF;
    memmove(m, q, at);
    m[2] = (uint8_t)(0x84u | (m[2] & 1u));   // an answer, ours to give
    m[3] = 0x80;
    memset(m + 6, 0, 6);
    if (a) {
        m[7] = 1;
        uint8_t *r = m + at;
        net_put16(r, 0xC00C);                // the name in the question
        net_put16(r + 2, DNS_A);
        net_put16(r + 4, 1);
        net_put32(r + 6, 0);
        net_put16(r + 10, 4);
        net_put32(r + 12, DHCPS_IP);
        at = (uint16_t)(at + 16u);
    }
    d->dns++;
    net_udp_send(n, s, mac, DHCPS_IP, src, PORT_DNS, sport, at);
}

static bool on_udp(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    NetDhcps *d = ctx;
    if (u->dport == NET_PORT_DHCPS && u->sport == NET_PORT_DHCPC) {
        dhcp_in(d, n, s, u);
        return true;
    }
    if (u->dport == PORT_DNS && !u->bcast) {
        dns_in(d, n, s, u);
        return true;
    }
    return d->next && d->next(d->next_ctx, n, s, u);
}

void dhcps_attach(NetDhcps *d, NetIf *n) {
    if (n->on_udp == on_udp) return;
    memset(d, 0, sizeof *d);
    d->next = n->on_udp;
    d->next_ctx = n->udp_ctx;
    n->on_udp = on_udp;
    n->udp_ctx = d;
}

void dhcps_detach(NetDhcps *d, NetIf *n) {
    if (n->on_udp != on_udp) return;
    n->on_udp = d->next;
    n->udp_ctx = d->next_ctx;
}

uint8_t dhcps_guest(NetDhcps *d, const uint8_t mac[6], uint8_t now) {
    int i = find(d, mac);
    if (i < 0) return 1;           // an address of its own choice: always new, the page is there for it all the same
    if (now) d->l[i].met = now;
    return d->l[i].met ? d->l[i].met : 1u;
}

// Not every device asks for its address again, so the radio's word counts too.
void dhcps_joined(NetDhcps *d, const uint8_t mac[6]) {
    int i = find(d, mac);
    if (i >= 0) d->l[i].met = 0;
}

unsigned dhcps_leases(const NetDhcps *d, uint32_t sec) {
    unsigned k = 0;
    for (unsigned i = 0; i < DHCPS_LEASES; i++) k += !is_free(d, i, sec);
    return k;
}
