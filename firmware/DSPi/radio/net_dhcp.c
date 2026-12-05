/*
 * net_dhcp.c: DHCP client (SDK-free). research_wifi.md 5.4; probe and announce per RFC 5227.
 * Every send waits for a free packet buffer, so a busy pass only delays it.
 */
#include "net_dhcp.h"
#include "net_ip.h"
#include "radio_ram.h"

#include <string.h>

#define MSG_LEN        300u          // BOOTP minimum; every message we build fits
#define OPT_OFF        240u
#define MAGIC          0x63825363u
#define RENEW_MIN_US   4000000u
#define RENEW_MAX_US   60000000u
#define INFINITE       0xFFFFFFFFu
#define LEASE_CAP_S    0x7FFFFFFFu   // longer leases are treated as infinite

enum { T_DISCOVER = 1, T_OFFER = 2, T_REQUEST = 3, T_DECLINE = 4, T_ACK = 5, T_NAK = 6 };

static bool due(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }
static bool reached(const NetIf *n, uint32_t t) { return t != INFINITE && (int32_t)(n->sec - t) >= 0; }

static uint32_t mix(const NetIf *n, uint32_t now) {
    uint32_t x = now ^ ((uint32_t)n->mac[2] << 24 | (uint32_t)n->mac[3] << 16 | (uint32_t)n->mac[4] << 8 | n->mac[5]);
    x ^= x >> 16;
    x *= 0x7FEB352Du;
    x ^= x >> 15;
    x *= 0x846CA68Bu;
    return x ^ (x >> 16);
}

static void restart(NetIf *n, uint32_t now, uint32_t wait_us) {
    NetDhcp *d = &n->dhcp;
    n->ip = 0;
    d->state = DHCP_SELECTING;
    d->tries = 0;
    d->step = 0;
    d->xid = mix(n, now);
    d->addr = d->server = d->mask = d->router = 0;
    d->t1 = d->t2 = d->expire = INFINITE;
    d->t_us = now + wait_us;
}

void dhcp_start(NetIf *n, uint32_t now) { restart(n, now, 0); }

void dhcp_stop(NetIf *n) {
    NetDhcp *d = &n->dhcp;
    n->ip = 0;
    d->state = DHCP_OFF;
    d->addr = d->server = d->mask = d->router = 0;
}

void dhcp_force(NetIf *n, uint8_t what) {
    NetDhcp *d = &n->dhcp;
    if (d->state < DHCP_BOUND || d->state > DHCP_REBINDING || what < 1 || what > 3) return;
    d->t1 = n->sec;
    if (what >= 2) d->t2 = n->sec;
    if (what == 3) d->expire = n->sec;
}

static uint8_t *opt(uint8_t *o, uint8_t code, uint8_t len, const void *v) {
    o[0] = code;
    o[1] = len;
    memcpy(o + 2, v, len);
    return o + 2 + len;
}

uint16_t dhcp_build(const NetIf *n, uint8_t *m, uint8_t type, uint32_t ciaddr, bool req_opts) {
    const NetDhcp *d = &n->dhcp;
    memset(m, 0, MSG_LEN);
    m[0] = 1;
    m[1] = 1;
    m[2] = 6;
    net_put32(m + 4, d->xid);
    if (!ciaddr) net_put16(m + 10, 0x8000u);   // broadcast replies: we have no address yet
    net_put32(m + 12, ciaddr);
    memcpy(m + 28, n->mac, 6);
    net_put32(m + 236, MAGIC);
    uint8_t *o = m + OPT_OFF;
    o = opt(o, 53, 1, &type);
    uint8_t cid[7] = { 1 };
    memcpy(cid + 1, n->mac, 6);
    o = opt(o, 61, 7, cid);
    if (type != T_DECLINE) {
        static const char hex[] = "0123456789abcdef";
        char host[11] = { 'd', 's', 'p', 'i', '-' };
        for (int i = 0; i < 3; i++) {
            host[5 + 2 * i] = hex[n->mac[3 + i] >> 4];
            host[6 + 2 * i] = hex[n->mac[3 + i] & 15u];
        }
        o = opt(o, 12, sizeof host, host);
        static const uint8_t prl[5] = { 1, 3, 51, 58, 59 };
        o = opt(o, 55, sizeof prl, prl);
        static const uint8_t mms[2] = { DHCP_MAX_MSG >> 8, DHCP_MAX_MSG & 0xFFu };
        o = opt(o, 57, 2, mms);
    }
    if (req_opts) {
        uint8_t a[4];
        net_put32(a, d->addr);
        o = opt(o, 50, 4, a);
        net_put32(a, d->server);
        o = opt(o, 54, 4, a);
    }
    *o = 255;
    return MSG_LEN;
}

static bool host_addr(uint32_t a) {
    uint8_t top = (uint8_t)(a >> 24);
    return top != 0 && top != 127 && a < 0xE0000000u;
}

static void set_timers(NetIf *n, uint32_t lease, bool has1, uint32_t t1, bool has2, uint32_t t2) {
    NetDhcp *d = &n->dhcp;
    if (lease > LEASE_CAP_S) {
        d->t1 = d->t2 = d->expire = INFINITE;
        return;
    }
    if (lease < DHCP_LEASE_MIN_S) lease = DHCP_LEASE_MIN_S;
    if (!has2 || t2 >= lease) t2 = lease - lease / 8u;
    if (!has1 || t1 > t2) t1 = lease / 2u < t2 ? lease / 2u : t2;
    d->t1 = n->sec + t1;
    d->t2 = n->sec + t2;
    d->expire = n->sec + lease;
}

void dhcp_rx(NetIf *n, const uint8_t *eth, const uint8_t *m, uint16_t have, uint32_t now) {
    NetDhcp *d = &n->dhcp;
    if (have < OPT_OFF || m[0] != 2 || m[1] != 1 || m[2] != 6 || net_be32(m + 4) != d->xid ||
        memcmp(m + 28, n->mac, 6) != 0 || net_be32(m + 236) != MAGIC)
        return;
    uint8_t type = 0;
    bool has_lease = false, has_t1 = false, has_t2 = false, has_mask = false;
    uint32_t sid = 0, lease = 0, mask = 0, router = 0, t1 = 0, t2 = 0;
    // Options past the received bytes are ignored; the ones used come early in practice.
    for (uint32_t i = OPT_OFF; i < have;) {
        uint8_t code = m[i];
        if (code == 255) break;
        if (code == 0) {
            i++;
            continue;
        }
        if (i + 2u > have || i + 2u + m[i + 1] > have) break;
        uint8_t len = m[i + 1];
        const uint8_t *v = m + i + 2;
        if (code == 53 && len >= 1) type = v[0];
        else if (len >= 4) {
            uint32_t x = net_be32(v);
            switch (code) {
            case 54: sid = x; break;
            case 51: lease = x; has_lease = true; break;
            case 1:  mask = x; has_mask = true; break;
            case 3:  router = x; break;
            case 58: t1 = x; has_t1 = true; break;
            case 59: t2 = x; has_t2 = true; break;
            default: break;
            }
        }
        i += 2u + len;
    }
    uint32_t yi = net_be32(m + 16);
    bool asking = d->state == DHCP_REQUESTING || d->state == DHCP_RENEWING || d->state == DHCP_REBINDING;
    if (type == T_OFFER) {
        if (d->state != DHCP_SELECTING || !host_addr(yi)) return;
        d->addr = yi;
        d->server = sid ? sid : net_be32(eth + NET_ETH_HDR + 12);
        d->state = DHCP_REQUESTING;
        d->tries = 0;
        d->t_us = now;
    } else if (type == T_ACK) {
        if (!asking || !host_addr(yi)) return;
        if (d->state == DHCP_REQUESTING && (yi != d->addr || (sid && sid != d->server))) return;
        d->mask = has_mask && mask ? mask : 0xFFFFFF00u;
        d->router = router;
        if (sid) d->server = sid;
        memcpy(d->server_mac, eth + 6, 6);
        set_timers(n, has_lease ? lease : DHCP_LEASE_DEFAULT_S, has_t1, t1, has_t2, t2);
        d->tries = 0;
        if (d->state != DHCP_REQUESTING) d->renewals++;
        else d->leases++;
        if (d->state != DHCP_REQUESTING && yi == n->ip) {
            d->state = DHCP_BOUND;
            d->step = DHCP_ANNOUNCES;
            return;
        }
        // A new address is probed before use (RFC 2131 4.4.1, RFC 5227).
        n->ip = 0;
        d->addr = yi;
        d->state = DHCP_PROBING;
        d->step = 0;
        d->t_us = now;
    } else if (type == T_NAK) {
        if (!asking || (sid && d->server && sid != d->server)) return;
        if (d->naks < 0xFFu) d->naks++;
        restart(n, now, 0);
    }
}

void dhcp_arp_seen(NetIf *n, uint32_t spa, const uint8_t *sha, uint32_t tpa, uint32_t now) {
    NetDhcp *d = &n->dhcp;
    (void)sha;
    if (d->state != DHCP_PROBING || !(spa == d->addr || (spa == 0 && tpa == d->addr))) return;
    if (d->conflicts < 0xFFu) d->conflicts++;
    d->state = DHCP_DECLINED;
    d->tries = 0;
    d->t_us = now;
}

static uint32_t backoff(const NetIf *n, uint32_t now) {
    uint8_t k = n->dhcp.tries < 4 ? n->dhcp.tries : 4;
    return (DHCP_RETRY_MIN_US << (k ? k - 1u : 0u)) + (mix(n, now) & 0xFFFFFu);   // plus up to 1.05 s
}

// RENEWING and REBINDING: half the time left to the next stage, 4 s to 60 s.
static uint32_t renew_gap(const NetIf *n, uint32_t until) {
    uint32_t left = until - n->sec;
    if ((int32_t)left <= 0) return RENEW_MIN_US;
    uint32_t us = left > 120u ? RENEW_MAX_US : left * 500000u;
    return us < RENEW_MIN_US ? RENEW_MIN_US : us;
}

static int send_msg(NetIf *n, RadioSvc *s, uint8_t type) {
    NetDhcp *d = &n->dhcp;
    uint8_t *eth = radio_eth_tx_buf(s);
    if (!eth) return RADIO_ERR_BUSY;
    bool lease = d->state == DHCP_RENEWING || d->state == DHCP_REBINDING;
    uint32_t ci = lease ? n->ip : 0;
    uint16_t len = dhcp_build(n, eth + NET_UDP_OFF, type, ci, d->state == DHCP_REQUESTING || type == T_DECLINE);
    if (d->state == DHCP_RENEWING)
        return net_udp_send(n, s, d->server_mac, ci, d->server, NET_PORT_DHCPC, NET_PORT_DHCPS, len);
    return net_udp_send(n, s, NULL, ci, 0xFFFFFFFFu, NET_PORT_DHCPC, NET_PORT_DHCPS, len);
}

// True whenever dhcp_poll() could act now; net_poll() keeps n->sec current only once a second passes.
bool RADIO_HOT_RAM(dhcp_due)(const NetIf *n, uint32_t now) {
    const NetDhcp *d = &n->dhcp;
    switch (d->state) {
    case DHCP_BOUND:
        return d->step < DHCP_ANNOUNCES ? due(now, d->t_us) : reached(n, d->t1);
    case DHCP_RENEWING:
        return reached(n, d->t2) || reached(n, d->expire) || due(now, d->t_us);
    case DHCP_REBINDING:
        return reached(n, d->expire) || due(now, d->t_us);
    case DHCP_SELECTING:
    case DHCP_REQUESTING:
    case DHCP_PROBING:
    case DHCP_DECLINED:
        return due(now, d->t_us);
    default:
        return false;
    }
}

void dhcp_poll(NetIf *n, RadioSvc *s, uint32_t now) {
    NetDhcp *d = &n->dhcp;
    switch (d->state) {
    case DHCP_BOUND:
        if (d->step < DHCP_ANNOUNCES) {
            if (due(now, d->t_us) && net_arp_request(n, s, n->ip, n->ip) == RADIO_OK) {
                d->step++;
                d->t_us = now + DHCP_ANNOUNCE_US;
            }
            return;
        }
        if (!reached(n, d->t1)) return;
        d->state = DHCP_RENEWING;
        d->tries = 0;
        d->t_us = now;
        return;
    case DHCP_RENEWING:
    case DHCP_REBINDING:
        if (d->state == DHCP_RENEWING && reached(n, d->t2)) {
            d->state = DHCP_REBINDING;
            d->tries = 0;
            d->t_us = now;
        }
        if (d->state == DHCP_REBINDING && reached(n, d->expire)) {
            restart(n, now, 0);
            return;
        }
        if (!due(now, d->t_us) || send_msg(n, s, T_REQUEST) != RADIO_OK) return;
        if (d->tries < 0xFFu) d->tries++;
        d->t_us = now + renew_gap(n, d->state == DHCP_RENEWING ? d->t2 : d->expire);
        return;
    case DHCP_SELECTING:
    case DHCP_REQUESTING:
        if (!due(now, d->t_us)) return;
        if (d->state == DHCP_REQUESTING && d->tries >= DHCP_REQUEST_TRIES) {
            restart(n, now, 0);
            return;
        }
        if (send_msg(n, s, d->state == DHCP_SELECTING ? T_DISCOVER : T_REQUEST) != RADIO_OK) return;
        if (d->tries < 0xFFu) d->tries++;
        d->t_us = now + backoff(n, now);
        return;
    case DHCP_PROBING:
        if (!due(now, d->t_us)) return;
        if (d->step < DHCP_PROBES) {
            if (net_arp_request(n, s, 0, d->addr) != RADIO_OK) return;
            d->step++;
            d->t_us = now + DHCP_PROBE_US;
            return;
        }
        n->ip = d->addr;
        d->state = DHCP_BOUND;
        d->step = 0;
        d->t_us = now;
        return;
    case DHCP_DECLINED:
        if (!due(now, d->t_us)) return;
        if (d->tries == 0) {
            if (send_msg(n, s, T_DECLINE) != RADIO_OK) return;
            d->tries = 1;
            d->t_us = now + DHCP_DECLINE_WAIT_US;
            return;
        }
        restart(n, now, 0);
        return;
    default:
        return;
    }
}
