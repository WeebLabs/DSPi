/*
 * net_dhcp.h: DHCP client with an ARP probe of the leased address (SDK-free).
 * Rules: research_wifi.md 5.4 (RFC 2131, 2132, 5227). Design: current_architecture.md, Wireless.
 */
#ifndef NET_DHCP_H
#define NET_DHCP_H

#include <stdbool.h>
#include <stdint.h>

#define DHCP_MAX_MSG        576u       // option 57: what one packet-buffer frame can hold
#define DHCP_RETRY_MIN_US   2000000u   // DISCOVER and REQUEST retransmit 2, 4, 8, 16 s plus jitter
#define DHCP_REQUEST_TRIES  4u         // REQUESTING gives up and rediscovers after this many
#define DHCP_PROBES         3u         // ARP probes of the leased address, DHCP_PROBE_US apart
#define DHCP_PROBE_US       250000u
#define DHCP_ANNOUNCES      2u         // gratuitous announces once bound, DHCP_ANNOUNCE_US apart
#define DHCP_ANNOUNCE_US    1000000u
#define DHCP_DECLINE_WAIT_US 10000000u // RFC 2131 3.1.5: wait before rediscovering
#define DHCP_LEASE_MIN_S    10u
#define DHCP_LEASE_DEFAULT_S 3600u     // an ACK without option 51

// Values reach hosts (RADIO.NET_STATUS): append only.
enum { DHCP_OFF = 0, DHCP_SELECTING, DHCP_REQUESTING, DHCP_PROBING, DHCP_BOUND, DHCP_RENEWING,
       DHCP_REBINDING, DHCP_DECLINED, DHCP_STATE_COUNT };

// Addresses are held as big-endian integers (a.b.c.d is a << 24 | ... | d).
typedef struct {
    uint8_t  state;
    uint8_t  tries;            // sends of the current message
    uint8_t  step;             // PROBING: probes sent; BOUND: announces sent
    uint8_t  naks, conflicts;  // NAKs taken; addresses declined after a probe answered
    uint8_t  server_mac[6];    // source MAC of the ACK frame (normally the router)
    uint16_t leases, renewals; // ACKs that started or extended a lease
    uint32_t xid;
    uint32_t addr;             // offered, then leased
    uint32_t server, mask, router;
    uint32_t t1, t2, expire;   // NetIf seconds clock; 0xFFFFFFFF for an infinite lease
    uint32_t t_us;             // next send, probe or announce
} NetDhcp;

struct NetIf;
struct RadioSvc;

void dhcp_start(struct NetIf *n, uint32_t now_us);   // link up: DISCOVER from scratch
void dhcp_stop(struct NetIf *n);                     // link down: the address goes
// A DHCP reply (UDP 67 to 68). msg is the BOOTP message, have bytes present.
void dhcp_rx(struct NetIf *n, const uint8_t *eth, const uint8_t *msg, uint16_t have, uint32_t now_us);
// ARP seen while PROBING: sender IP and MAC, target IP. A clash declines the address.
void dhcp_arp_seen(struct NetIf *n, uint32_t spa, const uint8_t *sha, uint32_t tpa, uint32_t now_us);
// Timers and at most one frame sent per call.
void dhcp_poll(struct NetIf *n, struct RadioSvc *s, uint32_t now_us);
// dhcp_poll() could act now (a send, a timeout or a lease time reached). n->sec as net_poll() left it.
bool dhcp_due(const struct NetIf *n, uint32_t now_us);
// Bench: 1 renew now (T1), 2 rebind now (T2), 3 expire now.
void dhcp_force(struct NetIf *n, uint8_t what);
// Builds a DHCP message (BOOTP fixed part and options) at msg. Returns its length.
uint16_t dhcp_build(const struct NetIf *n, uint8_t *msg, uint8_t type, uint32_t ciaddr, bool req_opts);

#endif // NET_DHCP_H
