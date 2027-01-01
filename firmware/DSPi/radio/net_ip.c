/*
 * net_ip.c: Ethernet, IPv4, ARP, ICMP echo and UDP for the station interface (SDK-free).
 * Rules: research_wifi.md 5.1 to 5.3. Replies are built in place over the received frame.
 */
#include "net_ip.h"
#include "radio_ram.h"

#include <string.h>
#ifdef DSPI_VBAN_PROBE
#include "vban_probe.h"
#endif

#define ETH_IPV4   0x0800u
#define ETH_ARP    0x0806u
#define IP_ICMP    1u
#define IP_UDP     17u
#define IP_TCP     6u
#define ARP_LEN    28u
#define IP_BCAST   0xFFFFFFFFu

static const uint8_t k_bcast[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

uint32_t RADIO_UDP_RAM(net_sum)(const uint8_t *p, uint32_t n, uint32_t acc) {
    while (n >= 2) {
        acc += (uint32_t)((p[0] << 8) | p[1]);
        p += 2;
        n -= 2;
    }
    if (n) acc += (uint32_t)p[0] << 8;
    return acc;
}

uint16_t RADIO_UDP_RAM(net_csum)(uint32_t acc) {
    while (acc >> 16) acc = (acc & 0xFFFFu) + (acc >> 16);
    return (uint16_t)~acc;
}

static uint32_t RADIO_UDP_RAM(pseudo_sum)(uint32_t src, uint32_t dst, uint8_t proto, uint16_t len) {
    return (src >> 16) + (src & 0xFFFFu) + (dst >> 16) + (dst & 0xFFFFu) + proto + len;
}

void net_init(NetIf *n, const uint8_t mac[6]) {
    memset(n, 0, sizeof *n);
    n->mac = mac;
}

void net_link_down(NetIf *n) {
    n->link = false;
    dhcp_stop(n);
}

void net_poll(NetIf *n, RadioSvc *s, bool link, uint32_t now) {
    uint32_t el = now - n->sec_us;
    if (el >= 1000000u) {
        uint32_t k = el / 1000000u;
        n->sec += k;
        n->sec_us += k * 1000000u;
    }
    if (link != n->link) {
        if (link) {
            n->link = true;
            if (n->host_ip) {
                n->ip = n->host_ip;
                n->dhcp.mask = 0xFFFFFF00u;
            } else {
                dhcp_start(n, now);
            }
        } else {
            net_link_down(n);
        }
    }
    if (n->link) dhcp_poll(n, s, now);
}

// net_poll() would act: the link changes, a second passes on the lease clock, or DHCP is due.
bool RADIO_HOT_RAM(net_due)(const NetIf *n, bool link, uint32_t now) {
    return link != n->link || now - n->sec_us >= 1000000u || (n->link && dhcp_due(n, now));
}

static bool RADIO_UDP_RAM(for_us)(const NetIf *n, const uint8_t *eth) {
    return memcmp(eth, k_bcast, 6) == 0 || memcmp(eth, n->mac, 6) == 0;
}

bool RADIO_UDP_RAM(net_eth_filter)(void *ctx, const uint8_t *eth, uint16_t avail, uint16_t len) {
    NetIf *n = ctx;
    (void)len;
    n->st.frames_in++;
    bool ok = n->link && n->mac;
    if (ok && avail >= NET_ETH_HDR) {
        uint16_t type = net_be16(eth + 12);
        ok = (type == ETH_IPV4 || type == ETH_ARP) && for_us(n, eth);
    }
    if (!ok) n->st.dropped++;
    return ok;
}

static void RADIO_UDP_RAM(ip_header)(NetIf *n, uint8_t *ip, uint32_t src, uint32_t dst, uint8_t proto, uint16_t tot) {
    ip[0] = 0x45;
    ip[1] = 0;
    net_put16(ip + 2, tot);
    net_put16(ip + 4, n->ip_id++);
    net_put16(ip + 6, 0x4000u);   // DF
    ip[8] = NET_TTL;
    ip[9] = proto;
    ip[10] = ip[11] = 0;
    net_put32(ip + 12, src);
    net_put32(ip + 16, dst);
    net_put16(ip + 10, net_csum(net_sum(ip, NET_IP_HDR, 0)));
}

static void RADIO_UDP_RAM(eth_header)(const NetIf *n, uint8_t *eth, const uint8_t *dmac, uint16_t type) {
    memmove(eth, dmac ? dmac : k_bcast, 6);
    memcpy(eth + 6, n->mac, 6);
    net_put16(eth + 12, type);
}

int RADIO_UDP_RAM(net_udp_send)(NetIf *n, RadioSvc *s, const uint8_t *dmac, uint32_t src, uint32_t dst,
                 uint16_t sport, uint16_t dport, uint16_t plen) {
    uint8_t *eth = radio_eth_tx_buf(s);
    if (!eth) return RADIO_ERR_BUSY;
    if ((uint32_t)NET_UDP_OFF + plen > RADIO_ETH_MAX) return RADIO_ERR_ARG;
    uint16_t ulen = (uint16_t)(NET_UDP_HDR + plen);
    uint8_t *u = eth + NET_ETH_HDR + NET_IP_HDR;
    net_put16(u, sport);
    net_put16(u + 2, dport);
    net_put16(u + 4, ulen);
    u[6] = u[7] = 0;
    uint16_t c = net_csum(net_sum(u, ulen, pseudo_sum(src, dst, IP_UDP, ulen)));
    net_put16(u + 6, c ? c : 0xFFFFu);
    ip_header(n, eth + NET_ETH_HDR, src, dst, IP_UDP, (uint16_t)(NET_IP_HDR + ulen));
    eth_header(n, eth, dmac, ETH_IPV4);
    return radio_eth_send(s, (uint16_t)(NET_UDP_OFF + plen));
}

int net_ip_send(NetIf *n, RadioSvc *s, const uint8_t dmac[6], uint32_t dst, uint8_t proto, uint16_t l4len) {
    uint8_t *eth = radio_eth_tx_buf(s);
    if (!eth) return RADIO_ERR_BUSY;
    if ((uint32_t)NET_ETH_HDR + NET_IP_HDR + l4len > RADIO_ETH_MAX) return RADIO_ERR_ARG;
    ip_header(n, eth + NET_ETH_HDR, n->ip, dst, proto, (uint16_t)(NET_IP_HDR + l4len));
    eth_header(n, eth, dmac, ETH_IPV4);
    return radio_eth_send(s, (uint16_t)(NET_ETH_HDR + NET_IP_HDR + l4len));
}

int net_arp_request(NetIf *n, RadioSvc *s, uint32_t spa, uint32_t tpa) {
    uint8_t *eth = radio_eth_tx_buf(s);
    if (!eth) return RADIO_ERR_BUSY;
    eth_header(n, eth, NULL, ETH_ARP);
    uint8_t *a = eth + NET_ETH_HDR;
    static const uint8_t hdr[8] = { 0, 1, 8, 0, 6, 4, 0, 1 };
    memcpy(a, hdr, 8);
    memcpy(a + 8, n->mac, 6);
    net_put32(a + 14, spa);
    memset(a + 18, 0, 6);
    net_put32(a + 24, tpa);
    return radio_eth_send(s, NET_ETH_HDR + ARP_LEN);
}

// ---- receive ----

static bool arp_rx(NetIf *n, RadioSvc *s, uint8_t *eth, uint16_t have) {
    if (have < NET_ETH_HDR + ARP_LEN) return false;
    uint8_t *a = eth + NET_ETH_HDR;
    if (net_be16(a) != 1 || net_be16(a + 2) != ETH_IPV4 || a[4] != 6 || a[5] != 4) return false;
    uint16_t op = net_be16(a + 6);
    uint32_t spa = net_be32(a + 14), tpa = net_be32(a + 24);
    if ((op != 1 && op != 2) || memcmp(a + 8, n->mac, 6) == 0) return false;
    if (n->dhcp.state == DHCP_PROBING) dhcp_arp_seen(n, spa, a + 8, tpa, radio_svc_now(s));
    // A request for our address, a probe included (RFC 5227 defence): answer the sender's MAC.
    if (op != 1 || !n->ip || tpa != n->ip) return n->dhcp.state == DHCP_PROBING;
    memcpy(eth, a + 8, 6);
    memcpy(eth + 6, n->mac, 6);
    a[7] = 2;
    memmove(a + 18, a + 8, 10);
    memcpy(a + 8, n->mac, 6);
    net_put32(a + 14, n->ip);
    if (radio_eth_send(s, NET_ETH_HDR + ARP_LEN) != RADIO_OK) return false;
    n->st.arp_replies++;
    return true;
}

static bool RADIO_UDP_RAM(bad_source)(const NetIf *n, uint32_t src) {
    return src == 0 || src >= 0xE0000000u || (n->dhcp.mask && (src | n->dhcp.mask) == IP_BCAST);
}

static bool icmp_rx(NetIf *n, RadioSvc *s, uint8_t *eth, uint16_t ihl, uint16_t tot, uint32_t src, uint32_t dst) {
    uint8_t *ic = eth + NET_ETH_HDR + ihl;
    uint16_t il = (uint16_t)(tot - ihl);
    // No echo to broadcasts or from them (RFC 1122 3.2.2.6).
    if (dst != n->ip || bad_source(n, src) || il < 8 || ic[0] != 8 || ic[1] != 0) return false;
    if (net_csum(net_sum(ic, il, 0)) != 0) return false;
    uint8_t *out = eth + NET_ETH_HDR + NET_IP_HDR;
    if (ihl != NET_IP_HDR) memmove(out, ic, il);
    out[0] = 0;
    out[2] = out[3] = 0;
    net_put16(out + 2, net_csum(net_sum(out, il, 0)));
    memmove(eth, eth + 6, 6);
    memcpy(eth + 6, n->mac, 6);
    ip_header(n, eth + NET_ETH_HDR, n->ip, src, IP_ICMP, (uint16_t)(NET_IP_HDR + il));
    if (radio_eth_send(s, (uint16_t)(NET_ETH_HDR + NET_IP_HDR + il)) != RADIO_OK) return false;
    n->st.echoes++;
    return true;
}

// cut: the datagram runs past the packet buffer. Only a DHCP reply is used cut.
static bool RADIO_UDP_RAM(udp_rx)(NetIf *n, RadioSvc *s, uint8_t *eth, uint16_t have, uint16_t ihl, uint16_t tot, bool cut,
                   uint32_t src, uint32_t dst) {
    uint16_t at = (uint16_t)(NET_ETH_HDR + ihl);
    if (tot - ihl < NET_UDP_HDR || have < at + NET_UDP_HDR) return false;
    const uint8_t *u = eth + at;
    uint16_t ulen = net_be16(u + 4);
    if (ulen < NET_UDP_HDR || ulen > tot - ihl) return false;
    if (!cut && net_be16(u + 6) != 0 &&
        net_csum(net_sum(u, ulen, pseudo_sum(src, dst, IP_UDP, ulen))) != 0)
        return false;
    if (net_be16(u + 2) == NET_PORT_DHCPC && net_be16(u) == NET_PORT_DHCPS) {
        uint16_t room = (uint16_t)(have - at - NET_UDP_HDR), plen = (uint16_t)(ulen - NET_UDP_HDR);
        dhcp_rx(n, eth, u + NET_UDP_HDR, plen < room ? plen : room, radio_svc_now(s));
        return true;
    }
    if (cut) {
        n->st.oversize++;
#ifdef DSPI_RADIO_VBAN
        return net_udp_cut(n, u);   // flash: VBAN's auto switch reads the header
#else
        return false;
#endif
    }
    if (!n->on_udp || !n->ip) return false;
    NetUdpRx r = { src, dst, net_be16(u), net_be16(u + 2), eth + 6, u + NET_UDP_HDR,
                   (uint16_t)(ulen - NET_UDP_HDR), dst != n->ip };
    return n->on_udp(n->udp_ctx, n, s, &r);
}

static bool RADIO_UDP_RAM(ip_rx)(NetIf *n, RadioSvc *s, uint8_t *eth, uint16_t have, uint16_t len) {
    if (have < NET_ETH_HDR + NET_IP_HDR) return false;
    uint8_t *ip = eth + NET_ETH_HDR;
    uint16_t ihl = (uint16_t)((ip[0] & 0x0Fu) * 4u), tot = net_be16(ip + 2);
    if ((ip[0] >> 4) != 4 || ihl < NET_IP_HDR || NET_ETH_HDR + ihl > have) return false;
    // Trust the IP length over the frame length: short frames arrive padded.
    if (tot < ihl || tot > len - NET_ETH_HDR) return false;
    if (net_csum(net_sum(ip, ihl, 0)) != 0) return false;
    if (net_be16(ip + 6) & 0x3FFFu) return false;   // fragment: no reassembly
    uint32_t src = net_be32(ip + 12), dst = net_be32(ip + 16);
    bool cut = tot > have - NET_ETH_HDR;
    if (n->ip && dst != n->ip && dst != IP_BCAST && dst != (n->ip | ~n->dhcp.mask)) return false;
    if (ip[9] == IP_UDP) return udp_rx(n, s, eth, have, ihl, tot, cut, src, dst);
    // Unconfigured, only a DHCP reply is wanted.
    if (cut) n->st.oversize++;
    else if (ip[9] == IP_ICMP && n->ip) return icmp_rx(n, s, eth, ihl, tot, src, dst);
    else if (ip[9] == IP_TCP && n->ip && dst == n->ip && n->on_tcp) return n->on_tcp(n->tcp_ctx, n, s, eth, ihl, tot, src);
    return false;
}

void RADIO_UDP_RAM(net_eth_rx)(void *ctx, RadioSvc *s, uint8_t *eth, uint16_t have, uint16_t len) {
    NetIf *n = ctx;
    bool used = false;
    if (n->link && have >= NET_ETH_HDR && have <= len && for_us(n, eth)) {
        uint16_t type = net_be16(eth + 12);
        if (type == ETH_ARP) used = arp_rx(n, s, eth, have);
        else if (type == ETH_IPV4) used = ip_rx(n, s, eth, have, len);
    }
    if (!used) n->st.dropped++;
}

#if !defined(__BYTE_ORDER__) || __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "big_csum sums little-endian words"
#endif
typedef uint32_t __attribute__((may_alias)) net_u32a;

#ifdef DSPI_RADIO_BENCH
NetBigProf net_big_prof;

static uint16_t big_csum_bytes(const uint8_t *p, uint32_t n, uint32_t acc) {
    for (; n >= 2; p += 2, n -= 2) acc += (uint32_t)((p[0] << 8) | p[1]);
    if (n) acc += (uint32_t)p[0] << 8;
    while (acc >> 16) acc = (acc & 0xFFFFu) + (acc >> 16);
    return (uint16_t)~acc;
}
#endif

// RFC 1071 in flash (net_sum() would keep its RAM copy linked: current_architecture.md "RAM tiers").
// Aligned words with carry, summed little-endian: from an even start the folded sum is byte-swapped.
static uint16_t big_csum(const uint8_t *p, uint32_t n, uint32_t acc) {
#ifdef DSPI_RADIO_BENCH
    if (net_big_prof.mode & NET_BIG_PROF_BYTES) return big_csum_bytes(p, n, acc);
#endif
    bool swap = !((uintptr_t)p & 1u);
    uint64_t s = 0;
    for (; n && ((uintptr_t)p & 3u); p++, n--) s += (uint32_t)*p << (8u * ((uintptr_t)p & 1u));
    const net_u32a *w = (const net_u32a *)(const void *)p;
    for (; n >= 16u; n -= 16u, w += 4) {
        s += w[0];
        s += w[1];
        s += w[2];
        s += w[3];
    }
    for (; n >= 4u; n -= 4u) s += *w++;
    for (p = (const uint8_t *)w; n; p++, n--) s += (uint32_t)*p << (8u * ((uintptr_t)p & 1u));
    s = (s & 0xFFFFFFFFu) + (s >> 32);
    s = (s & 0xFFFFFFFFu) + (s >> 32);
    uint32_t v = (uint32_t)s;
    v = (v & 0xFFFFu) + (v >> 16);
    v = (v & 0xFFFFu) + (v >> 16);
    if (swap) v = ((v & 0xFFu) << 8) | (v >> 8);
    acc += v;
    while (acc >> 16) acc = (acc & 0xFFFFu) + (acc >> 16);
    return (uint16_t)~acc;
}

#ifdef DSPI_RADIO_BENCH
static void prof_put(uint16_t *last, uint16_t *worst, uint32_t us) {
    *last = (uint16_t)(us > 0xFFFFu ? 0xFFFFu : us);
    if (*last > *worst) *worst = *last;
}
#endif

void net_eth_rx_big(NetIf *n, RadioSvc *s, const uint8_t *eth, uint16_t len) {
#ifdef DSPI_RADIO_BENCH
    uint32_t t0 = radio_svc_now(s), t1 = t0;
#endif
    const uint8_t *ip = eth + NET_ETH_HDR;
    bool used = false;
    if (n->link && n->ip && n->on_big_udp && len >= NET_ETH_HDR + NET_IP_HDR + NET_UDP_HDR &&
        memcmp(eth, n->mac, 6) == 0 && net_be16(eth + 12) == ETH_IPV4) {
        uint16_t ihl = (uint16_t)((ip[0] & 0x0Fu) * 4u), tot = net_be16(ip + 2);
        uint32_t src = net_be32(ip + 12), dst = net_be32(ip + 16);
        const uint8_t *u = ip + ihl;
        bool fits = tot <= len - NET_ETH_HDR && tot >= ihl + NET_UDP_HDR;
        uint16_t ulen = (uint16_t)(fits ? net_be16(u + 4) : 0);
        if (fits && (ip[0] >> 4) == 4 && ihl >= NET_IP_HDR && ip[9] == IP_UDP &&
            !(net_be16(ip + 6) & 0x3FFFu) && dst == n->ip && !bad_source(n, src) &&
            ulen >= NET_UDP_HDR && ulen <= tot - ihl && big_csum(ip, ihl, 0) == 0 &&
            (net_be16(u + 6) == 0 || big_csum(u, ulen, pseudo_sum(src, dst, IP_UDP, ulen)) == 0)) {
            NetUdpRx r = { src, dst, net_be16(u), net_be16(u + 2), eth + 6, u + NET_UDP_HDR,
                           (uint16_t)(ulen - NET_UDP_HDR), false };
#ifdef DSPI_RADIO_BENCH
            t1 = radio_svc_now(s);
#endif
            used = n->on_big_udp(n->big_ctx, n, s, &r);
        }
    }
    if (!used) n->st.dropped++;
#ifdef DSPI_VBAN_PROBE
    if (!used) vban_probe_big_drop(eth, len);
#endif
#ifdef DSPI_RADIO_BENCH
    uint32_t t2 = radio_svc_now(s);
    NetBigProf *b = &net_big_prof;
    b->tag |= NET_TAG_BIG;
    b->frames++;
    prof_put(&b->csum_us, &b->csum_worst, t1 - t0);
    prof_put(&b->cb_us, &b->cb_worst, t2 - t1);
    prof_put(&b->total_us, &b->total_worst, t2 - t0);
#endif
}
