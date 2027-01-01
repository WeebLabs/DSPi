/*
 * net_ip.h: Ethernet, IPv4, ARP, ICMP echo and UDP for the station interface (SDK-free).
 * No ARP cache, no reassembly, no IPv6: research_wifi.md 5.1 to 5.3. Design: current_architecture.md.
 */
#ifndef NET_IP_H
#define NET_IP_H

#include <stdbool.h>
#include <stdint.h>
#include "net_dhcp.h"
#include "radio_svc.h"

#define NET_ETH_HDR     14u
#define NET_IP_HDR      20u
#define NET_UDP_HDR     8u
#define NET_UDP_OFF     (NET_ETH_HDR + NET_IP_HDR + NET_UDP_HDR)   // 42: UDP payload in a frame we build
#define NET_TTL         64u
#define NET_PORT_DHCPS  67u
#define NET_PORT_DHCPC  68u
#define NET_PORT_MDNS   5353u

typedef struct {
    uint32_t frames_in;      // data frames offered by the radio service
    uint32_t dropped;        // not for us, malformed, fragments, closed ports (oversize included)
    uint32_t oversize;       // cut by the packet buffer and not a DHCP reply
    uint32_t arp_replies;
    uint32_t echoes;
} NetStats;

struct NetIf;
// A datagram for an upper layer (Phase 4 control). data points into the packet buffer, which is
// also where any reply is built, so the receiver copies what it needs first.
typedef struct {
    uint32_t src, dst;          // host order
    uint16_t sport, dport;
    const uint8_t *smac;
    const uint8_t *data;
    uint16_t len;
    bool     bcast;             // sent to a broadcast address
} NetUdpRx;
// Returns true when the datagram was taken (otherwise it counts as dropped).
typedef bool (*NetUdpFn)(void *ctx, struct NetIf *n, struct RadioSvc *s, const NetUdpRx *u);
// A TCP segment to our address, complete in the buffer, header checksum already checked.
typedef bool (*NetTcpFn)(void *ctx, struct NetIf *n, struct RadioSvc *s, uint8_t *eth, uint16_t ihl,
                         uint16_t tot, uint32_t src);
// IPv4 multicast frames (destination MAC 01:00:5E), routed past net_eth_rx by radio_boot.c.
typedef void (*NetEthFn)(void *ctx, struct NetIf *n, struct RadioSvc *s, uint8_t *eth, uint16_t have, uint16_t len);

typedef struct NetIf {
    const uint8_t *mac;      // the radio's MAC, valid once it is UP
    uint32_t ip;             // 0 until a lease is probed and bound
    uint32_t host_ip;        // our own network's address: taken at link up instead of a lease; 0 otherwise
    uint16_t ip_id;
    bool     link;           // Wi-Fi JOINED as of the last net_poll()
    bool     mc_on;          // multicast frames go to on_mcast; set by discovery (net_mdns.c)
    uint32_t sec;            // seconds clock for lease timers (wraps after 136 years)
    uint32_t sec_us;         // time_us of the last whole second counted
    NetStats st;
    NetDhcp  dhcp;
    NetUdpFn on_udp;         // bound addresses only, never a cut datagram (VBAN images: net_udp_cut())
    void    *udp_ctx;
    NetEthFn on_mcast;       // Phase 5 discovery: mDNS and IGMP
    void    *mcast_ctx;
    NetTcpFn on_tcp;         // net_tcp.c; bound address only
    void    *tcp_ctx;
    NetUdpFn on_big_udp;     // datagrams in frames over the packet buffer (radio_svc_lend_big)
    void    *big_ctx;
} NetIf;
#ifdef DSPI_RADIO_VBAN
// A datagram cut at the packet buffer (vban.c): udp is its UDP header, followed by only the start of the data.
bool net_udp_cut(NetIf *n, const uint8_t *udp);
#endif

void net_init(NetIf *n, const uint8_t mac[6]);
// Link state from Wi-Fi each pass: every rise restarts DHCP, every fall drops the address.
void net_poll(NetIf *n, struct RadioSvc *s, bool link, uint32_t now_us);
// net_poll() with these arguments would act now (cheap; the radio pass skips it otherwise).
bool net_due(const NetIf *n, bool link, uint32_t now_us);
void net_link_down(NetIf *n);
// RadioSvc callbacks (ctx is the NetIf).
bool net_eth_filter(void *ctx, const uint8_t *eth, uint16_t avail, uint16_t len);
void net_eth_rx(void *ctx, struct RadioSvc *s, uint8_t *eth, uint16_t have, uint16_t len);
// A whole frame in the lent buffer: unicast IPv4 UDP to our address with a valid checksum goes to
// on_big_udp, everything else is dropped. Nothing is ever sent in reply.
void net_eth_rx_big(NetIf *n, struct RadioSvc *s, const uint8_t *eth, uint16_t len);

#ifdef DSPI_RADIO_BENCH
// Bench split of net_eth_rx_big() in bus-clock us (DIAG.RADIO_PATH_PROF): checks and checksums,
// then the hook. mode NET_BIG_PROF_BYTES brings back the byte-wise checksum for an A/B.
enum { NET_BIG_PROF_BYTES = 0x01, NET_BIG_PROF_SINK_BYTES = 0x02 };
// Handlers that ran in a pass (NetBigProf.tag); the worst pass's set is kept as worst_tag.
enum { NET_TAG_MDNS = 0x01, NET_TAG_TCP = 0x02, NET_TAG_AP_UDP = 0x04, NET_TAG_BIG = 0x08, NET_TAG_AP_TX = 0x10,
       NET_TAG_AP_PLAY = 0x20 };
typedef struct {
    uint32_t frames;
    uint16_t csum_us, csum_worst, cb_us, cb_worst, total_us, total_worst;
    uint8_t  mode, tag, worst_tag, pm_state;   // pm_state: 1 asked, 2 read, 3 failed
    uint16_t mdns_worst, mdns_len, tcp_worst, tcp_len, ap_udp_worst, ap_tx_worst;
    int32_t  pm;                                // WLC_GET_PM: 0 off, 1 PM1, 2 PM2
    uint16_t ap_play_worst, mdns_last;
    int32_t  btc;                               // btc_mode read back with pm (Bluetooth coexistence)
    int16_t  btc_set;                           // btc_mode to write before the reads, -1 none
} NetBigProf;
extern NetBigProf net_big_prof;
#endif

// RFC 1071. net_sum adds bytes to a running 32-bit sum; net_csum folds and complements it.
uint32_t net_sum(const uint8_t *p, uint32_t n, uint32_t acc);
uint16_t net_csum(uint32_t acc);
static inline uint32_t net_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static inline uint16_t net_be16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static inline void net_put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}
static inline void net_put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }

// Frame senders for net_dhcp.c, built in the radio_eth_tx_buf() frame.
// UDP: payload already at eth + NET_UDP_OFF. dmac NULL is broadcast.
int net_udp_send(NetIf *n, struct RadioSvc *s, const uint8_t *dmac, uint32_t src, uint32_t dst,
                 uint16_t sport, uint16_t dport, uint16_t plen);
// IPv4 to a unicast peer: the protocol header and payload (l4len bytes) are already at
// eth + 34. Fills the IP and Ethernet headers and queues the frame.
int net_ip_send(NetIf *n, struct RadioSvc *s, const uint8_t dmac[6], uint32_t dst, uint8_t proto, uint16_t l4len);
// ARP request from us: spa 0 is a probe, spa == tpa an announce. Broadcast.
int net_arp_request(NetIf *n, struct RadioSvc *s, uint32_t spa, uint32_t tpa);

#endif // NET_IP_H
