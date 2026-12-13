/*
 * net_mdns.h: mDNS and DNS-SD responder and IGMPv2 membership for the station interface (SDK-free).
 * Records, naming, timing and limits: current_architecture.md "Discovery: mDNS and DNS-SD (Phase 5)".
 */
#ifndef NET_MDNS_H
#define NET_MDNS_H

#include <stdbool.h>
#include <stdint.h>
#include "net_ip.h"

#define MDNS_GROUP        0xE00000FBu   // 224.0.0.251
#define MDNS_TXT_MAX      160u          // encoded TXT bytes per service; keeps the largest response inside the buffer
#define MDNS_TXT_PAIR_MAX 232u          // both services' TXTs together: an announcement of every record must fit
#define MDNS_LABEL_MAX    16u           // "dspi-xxxx-NNN" and its NUL
#define MDNS_RLABEL_MAX   52u           // AirPlay instance "<12 hex MAC>@<name up to 32>-NNN" and its NUL

// Values reach hosts (RADIO.MDNS_STATUS): append only.
typedef enum {
    MDNS_OFF = 0,       // not advertising: control off, no address, or link down
    MDNS_JOIN,          // waiting for the radio's multicast list
    MDNS_PROBE,         // three probes 250 ms apart (RFC 6762 8.1)
    MDNS_ANNOUNCE,      // two announcements 1 s apart, answering queries
    MDNS_ON,            // answering queries
    MDNS_BYE,           // goodbye (TTL 0) owed, then OFF
} MdnsState;

// Record bits, also the order records are written in. MR_R* are the AirPlay (_raop._tcp) service.
enum { MR_A = 0x01, MR_HNSEC = 0x02, MR_PTR = 0x04, MR_SRV = 0x08, MR_TXT = 0x10, MR_INSEC = 0x20, MR_META = 0x40,
       MR_RPTR = 0x80, MR_RSRV = 0x100, MR_RTXT = 0x200, MR_RNSEC = 0x400, MR_RMETA = 0x800 };
#define MDNS_RECORDS 12u

// Counters for RADIO.MDNS_STATUS, wrapping u16.
typedef struct {
    uint16_t queries;      // queries received (not our own), before any check of their content
    uint16_t answered;     // queries that asked for at least one of our records
    uint16_t responses;    // multicast responses sent, announcements and goodbyes included
    uint16_t legacy;       // unicast replies to legacy (source port not 5353) queries
    uint16_t known;        // answers left out because the query listed them (known-answer rule)
    uint16_t limited;      // sends that held an owed answer back for the one-second limit (retried every 20 ms)
    uint16_t probes;       // probe queries sent
    uint16_t conflicts;    // names lost to another host (renamed) or defended records contradicted
    uint16_t malformed;    // DNS packets naming us, or IGMP, that failed a bounds, pointer or checksum check
    uint16_t igmp_queries; // IGMP queries for all groups or ours
    uint16_t igmp_reports; // IGMPv2 membership reports sent
    uint16_t tx_lost;      // sends that found no buffer or credit within the retry window
} MdnsStats;

// The AirPlay instance's name as advertised, NUL padded. commit: the unit name becomes the advertised
// one first. The caller holds the advertised copy, so a goodbye can still name the old instance.
typedef void (*MdnsNameFn)(char out[32], bool commit);

typedef struct NetMdns {
    // Configuration (net_mdns_config, net_mdns_raop).
    const char *txt;       // TXT items separated by '\n', in flash
    const char *txt_tail;  // appended to txt's last item (the serial, in RAM), or NULL
    const char *rtxt;      // the same for _raop._tcp
    MdnsNameFn rname;
    uint16_t port;         // SRV port: the UDP control port
    uint16_t rport;        // _raop._tcp SRV port (RTSP)
    bool     want;         // advertise _dspi._udp: UDP control is on
    bool     want_raop;    // advertise _raop._tcp: AirPlay is listening
    uint8_t  state;        // MdnsState
    uint8_t  count;        // probes or announcements sent in this state
    uint8_t  suffix;       // conflicts so far: 0 is "dspi-xxxx", n is "dspi-xxxx-(n+1)"
    uint8_t  igmp;         // membership reports owed
    uint8_t  mc;           // radio multicast list (MC_* in net_mdns.c)
    uint8_t  lg_qn;        // legacy question: name id
    uint8_t  renaming;     // the AirPlay name changes once the goodbye for the old instance is out
    uint16_t pend;         // multicast answers owed (MR_*)
    uint16_t lg_ans;       // legacy reply answers owed, 0 when none
    uint16_t recs;         // records probed or announced for the services wanted then
    uint16_t bye;          // records owed a goodbye after one service was switched off
    uint16_t lg_qt;        // legacy question: type
    uint16_t lg_port, lg_id;
    uint8_t  lg_mac[6];
    uint32_t lg_ip;
    uint32_t ip;           // address the records were probed with
    uint32_t due;          // next probe, announcement, response or list retry (us)
    uint32_t igmp_due;
    uint16_t sent[MDNS_RECORDS];   // last multicast of each record, in (now >> 10) units
    MdnsStats st;
} NetMdns;

// Installs the receive hook on n. txt: items "key=value" separated by '\n' (copied by reference).
// tail (or NULL) is read at each send and appended to txt, so a runtime value needs no TXT buffer.
void net_mdns_init(NetMdns *m, NetIf *n, const char *txt, const char *tail);
// want: UDP control is on. Turning it off sends goodbyes while an address is held.
void net_mdns_config(NetMdns *m, bool want, uint16_t port, uint32_t now);
#if defined(DSPI_MDNS_RAOP)   // the _raop._tcp service is built (DSPI_AIRPLAY)
// _raop._tcp, advertised while want; txt and name as for net_mdns_init. Either service alone
// keeps the host name; the last one off sends the goodbyes and leaves the group.
void net_mdns_raop(NetMdns *m, bool want, uint16_t port, const char *txt, MdnsNameFn name, uint32_t now);
// The unit name changed: an announced AirPlay instance gets a goodbye (TTL 0) under the advertised
// name, then the new name is committed, probed and announced. Repeated calls before that coalesce.
void net_mdns_raop_rename(NetMdns *m, uint32_t now);
#endif
// The radio restarted: its multicast list is empty and its ioctl engine was reset.
void net_mdns_radio_reset(NetMdns *m);
// Once per radio pass while UP. busy: this pass already did bus work, so sends wait (briefly).
void net_mdns_poll(NetMdns *m, NetIf *n, struct RadioSvc *s, uint32_t now, bool busy);
// True when net_mdns_poll() could act at now (timers, owed answers, list or state changes).
bool net_mdns_due(const NetMdns *m, const NetIf *n, uint32_t now);
// NetIf.on_mcast (ctx is the NetMdns): an IPv4 multicast frame, mDNS or IGMP.
void net_mdns_eth_rx(void *ctx, NetIf *n, struct RadioSvc *s, uint8_t *eth, uint16_t have, uint16_t len);
// The host label in use ("dspi-xxxx" or "dspi-xxxx-N"), NUL terminated. Returns its length.
uint8_t net_mdns_label(const NetMdns *m, const uint8_t mac[6], char out[MDNS_LABEL_MAX]);
#if defined(DSPI_MDNS_RAOP)
// The AirPlay instance label ("2CCF679FA7E8@DSPi"), NUL terminated. Returns its length.
uint8_t net_mdns_raop_label(const NetMdns *m, const uint8_t mac[6], char out[MDNS_RLABEL_MAX]);
#endif

#endif // NET_MDNS_H
