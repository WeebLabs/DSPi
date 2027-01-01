/*
 * net_dhcps.h: what the DSPi answers as the host of its own network (SDK-free): addresses for up to
 * DHCPS_LEASES devices (DHCP server), and its own address for every name, which leads a device's search
 * for the internet to the welcome page (web_srv.c).
 * RFC 2131, research_wifi.md 5.5. Design: current_architecture.md "The DSPi's own network".
 */
#ifndef NET_DHCPS_H
#define NET_DHCPS_H

#include "net_ip.h"

#define DHCPS_LEASES   8u
#define DHCPS_LEASE_S  600u             // short: phones come back with new random addresses
#define DHCPS_IP       0xC0A80401u      // 192.168.4.1; devices get .2 and up
#define DHCPS_MASK     0xFFFFFF00u

typedef struct {
    struct {
        uint8_t  mac[6];
        bool     used;
        uint8_t  met;                   // how it went on from the welcome page since it joined; 0 not yet
        uint32_t until;                 // NetIf seconds clock
    } l[DHCPS_LEASES];
    uint16_t offers, acks, naks, full, dns;
    NetUdpFn next;                      // the receiver in place before: gets everything else
    void    *next_ctx;
} NetDhcps;

// In front of n->on_udp while the network is up; leases start empty.
void dhcps_attach(NetDhcps *d, NetIf *n);
void dhcps_detach(NetDhcps *d, NetIf *n);
unsigned dhcps_leases(const NetDhcps *d, uint32_t sec);
// 1: a device that has only just come. Else how it went on from the welcome page (WEB_GUEST_*, web_srv.h);
// now, if not 0, sets that. Until it joins again.
uint8_t dhcps_guest(NetDhcps *d, const uint8_t mac[6], uint8_t now);
void dhcps_joined(NetDhcps *d, const uint8_t mac[6]);

#endif // NET_DHCPS_H
