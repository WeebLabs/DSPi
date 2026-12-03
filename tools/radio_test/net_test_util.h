/*
 * net_test_util.h: frame builders and checkers shared by the IP and DHCP host tests.
 * Independent of net_ip.c on purpose: checksums here are a second implementation.
 */
#ifndef NET_TEST_UTIL_H
#define NET_TEST_UTIL_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static const uint8_t T_BCAST[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

static inline void t_put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static inline void t_put32(uint8_t *p, uint32_t v) { t_put16(p, (uint16_t)(v >> 16)); t_put16(p + 2, (uint16_t)v); }
static inline uint16_t t_get16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static inline uint32_t t_get32(const uint8_t *p) { return (uint32_t)t_get16(p) << 16 | t_get16(p + 2); }
static inline uint32_t t_ip(int a, int b, int c, int d) { return (uint32_t)a << 24 | (uint32_t)b << 16 | (uint32_t)c << 8 | (uint32_t)d; }

// One's-complement sum, byte at a time, folded at the end (a different shape from net_sum).
static inline uint16_t t_csum(const uint8_t *p, size_t n, uint64_t acc) {
    for (size_t i = 0; i < n; i++) acc += (i & 1) ? p[i] : (uint64_t)p[i] << 8;
    while (acc >> 16) acc = (acc & 0xFFFF) + (acc >> 16);
    return (uint16_t)~acc;
}

static inline uint64_t t_pseudo(uint32_t src, uint32_t dst, uint8_t proto, uint16_t len) {
    return (uint64_t)(src >> 16) + (src & 0xFFFF) + (dst >> 16) + (dst & 0xFFFF) + proto + len;
}

static inline void t_eth(uint8_t *f, const uint8_t dst[6], const uint8_t src[6], uint16_t type) {
    memcpy(f, dst, 6);
    memcpy(f + 6, src, 6);
    t_put16(f + 12, type);
}

// IPv4 header at f + 14 (ihl words, options zero), total length tot, checksum filled.
static inline void t_ipv4(uint8_t *f, int ihl, uint16_t tot, uint8_t proto, uint32_t src, uint32_t dst, uint16_t frag) {
    uint8_t *ip = f + 14;
    memset(ip, 0, (size_t)ihl * 4u);
    ip[0] = (uint8_t)(0x40 | ihl);
    t_put16(ip + 2, tot);
    t_put16(ip + 4, 0x1234);
    t_put16(ip + 6, frag);
    ip[8] = 64;
    ip[9] = proto;
    t_put32(ip + 12, src);
    t_put32(ip + 16, dst);
    t_put16(ip + 10, t_csum(ip, (size_t)ihl * 4u, 0));
}

// UDP datagram with payload already at f + 14 + 20 + 8. Returns the frame length.
static inline uint16_t t_udp(uint8_t *f, const uint8_t dmac[6], const uint8_t smac[6], uint32_t src, uint32_t dst,
                      uint16_t sport, uint16_t dport, uint16_t plen) {
    t_eth(f, dmac, smac, 0x0800);
    uint8_t *u = f + 34;
    uint16_t ulen = (uint16_t)(8 + plen);
    t_put16(u, sport);
    t_put16(u + 2, dport);
    t_put16(u + 4, ulen);
    t_put16(u + 6, 0);
    uint16_t c = t_csum(u, ulen, t_pseudo(src, dst, 17, ulen));
    t_put16(u + 6, c ? c : 0xFFFF);
    t_ipv4(f, 5, (uint16_t)(20 + ulen), 17, src, dst, 0x4000);
    return (uint16_t)(42 + plen);
}

// ICMP echo request with plen payload bytes. Returns the frame length.
static inline uint16_t t_echo(uint8_t *f, const uint8_t dmac[6], const uint8_t smac[6], uint32_t src, uint32_t dst,
                       uint16_t id, uint16_t seq, uint16_t plen) {
    t_eth(f, dmac, smac, 0x0800);
    uint8_t *ic = f + 34;
    memset(ic, 0, 8);
    ic[0] = 8;
    t_put16(ic + 4, id);
    t_put16(ic + 6, seq);
    for (uint16_t i = 0; i < plen; i++) ic[8 + i] = (uint8_t)(i * 7 + seq);
    t_put16(ic + 2, t_csum(ic, 8u + plen, 0));
    t_ipv4(f, 5, (uint16_t)(28 + plen), 1, src, dst, 0);
    return (uint16_t)(42 + plen);
}

static inline uint16_t t_arp(uint8_t *f, const uint8_t edst[6], const uint8_t sha[6], uint16_t op, uint32_t spa,
                      const uint8_t tha[6], uint32_t tpa) {
    static const uint8_t zero[6] = { 0 };
    t_eth(f, edst, sha, 0x0806);
    uint8_t *a = f + 14;
    t_put16(a, 1);
    t_put16(a + 2, 0x0800);
    a[4] = 6;
    a[5] = 4;
    t_put16(a + 6, op);
    memcpy(a + 8, sha, 6);
    t_put32(a + 14, spa);
    memcpy(a + 18, tha ? tha : zero, 6);
    t_put32(a + 24, tpa);
    memset(f + 42, 0, 18);
    return 60;
}

// DHCP reply skeleton at msg (BOOTP fixed part and cookie). Returns the options offset (240).
static inline uint16_t t_dhcp_reply(uint8_t *msg, uint32_t xid, const uint8_t chaddr[6], uint32_t yiaddr) {
    memset(msg, 0, 240);
    msg[0] = 2;
    msg[1] = 1;
    msg[2] = 6;
    t_put32(msg + 4, xid);
    t_put32(msg + 16, yiaddr);
    memcpy(msg + 28, chaddr, 6);
    t_put32(msg + 236, 0x63825363u);
    return 240;
}

static inline uint16_t t_opt(uint8_t *msg, uint16_t o, uint8_t code, uint8_t len, uint32_t v) {
    msg[o] = code;
    msg[o + 1] = len;
    if (len == 1) msg[o + 2] = (uint8_t)v;
    else if (len == 4) t_put32(msg + o + 2, v);
    else memset(msg + o + 2, (int)v, len);
    return (uint16_t)(o + 2 + len);
}

// Finds DHCP option code in a message of n bytes; returns its value offset or -1.
static inline int t_find_opt(const uint8_t *m, uint16_t n, uint8_t code, uint8_t *len) {
    for (uint16_t i = 240; i < n;) {
        if (m[i] == 255) return -1;
        if (m[i] == 0) { i++; continue; }
        if (i + 2u > n) return -1;
        if (m[i] == code) { *len = m[i + 1]; return i + 2; }
        i = (uint16_t)(i + 2 + m[i + 1]);
    }
    return -1;
}

// IPv4 + UDP checks on a frame the device sent: header checksum, lengths, UDP checksum.
static inline bool t_udp_valid(const uint8_t *f, uint16_t n) {
    const uint8_t *ip = f + 14;
    if (n < 42 || ip[0] != 0x45 || ip[9] != 17 || t_csum(ip, 20, 0) != 0) return false;
    uint16_t tot = t_get16(ip + 2), ulen = t_get16(f + 38);
    if (tot + 14u > n || ulen != tot - 20u) return false;
    return t_csum(f + 34, ulen, t_pseudo(t_get32(ip + 12), t_get32(ip + 16), 17, ulen)) == 0;
}

#endif // NET_TEST_UTIL_H
