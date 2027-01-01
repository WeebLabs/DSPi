/*
 * bt_ctl.h: Bluetooth controller bring-up on the shared bus and its per-pass HCI service
 * (SDK-free). Runs only once Wi-Fi is UP. Sequence: research_bus.md 6.2 to 6.4.
 * Design: "Wireless (Radio) Subsystem" in Documentation/current_architecture.md.
 */
#ifndef BT_CTL_H
#define BT_CTL_H

#include <stdbool.h>
#include <stdint.h>
#include "bt_hci.h"
#include "bt_host.h"
#ifdef DSPI_BT_DUO
#include "bt_duo.h"
#endif
#include "bt_ring.h"
#include "radio_bus.h"
#include "radio_svc.h"

#define BT_HCI_TIMEOUT_US   1000000u

typedef enum {
    BT_STATE_OFF = 0,
    BT_STATE_BOOTING,
    BT_STATE_READY,
    BT_STATE_ERROR,
} BtState;

// Values reach hosts (RADIO.BT_STATUS): append only.
#define BT_STEP_LIST(X)      \
    X(BT_STEP_NONE)          \
    X(BT_STEP_CHECK)         \
    X(BT_STEP_IRQ)           \
    X(BT_STEP_WAKE)          \
    X(BT_STEP_PATCH)         \
    X(BT_STEP_FW_READY)      \
    X(BT_STEP_RING)          \
    X(BT_STEP_AWAKE)         \
    X(BT_STEP_HOST_READY)    \
    X(BT_STEP_HCI)           \
    X(BT_STEP_READY)

#define BT_ERROR_LIST(X)     \
    X(BT_E_NONE)             \
    X(BT_E_NO_PATCH)         \
    X(BT_E_PATCH_FORMAT)     \
    X(BT_E_BUS)              \
    X(BT_E_FW_TIMEOUT)       \
    X(BT_E_NO_RING)          \
    X(BT_E_AWAKE_TIMEOUT)    \
    X(BT_E_HCI_TIMEOUT)      \
    X(BT_E_HCI)              \
    X(BT_E_RING)

#define BT_ENUM_ENTRY(n) n,
typedef enum { BT_STEP_LIST(BT_ENUM_ENTRY) BT_STEP_COUNT } BtStep;
typedef enum { BT_ERROR_LIST(BT_ENUM_ENTRY) BT_ERROR_COUNT } BtError;
#undef BT_ENUM_ENTRY

// Timing diagnostics exist in bench builds only (RADIO.BT_STATUS reports zeros otherwise).
#ifdef DSPI_RADIO_BENCH
#define BT_DIAG(x) x
#else
#define BT_DIAG(x)
#endif

// Bench capture hook: dir 0 host to controller, 1 controller to host.
typedef void (*BtSnoopFn)(uint8_t dir, uint8_t type, const uint8_t *pkt, uint16_t n, uint32_t now_us);

// Link mode: a Bluetooth host in a lease takes over the READY controller (bt_audio.c).
#define BT_LINK_REC     1032u   // one ring record: header, ACL header and 1,021 B, rounded to 4
#ifdef DSPI_BT_SOURCE
#define BT_LINK_TX      1060u
#else
#define BT_LINK_TX      608u    // what the host sends: ring header, ACL header, acl_mtu (at most BT_ACLQ_BYTES / 2)
#endif
_Static_assert(BT_LINK_TX >= 4u + BT_ACL_HDR + BT_ACLQ_BYTES / 2u && BT_LINK_TX >= 4u + 3u + 255u, "host packets fit tx");
#define BT_LINK_CHUNK   128u    // ring bytes written per pass (two 64 B backplane transfers)
// A received record is read, then released to the controller, then handed to the host, each in a
// pass of its own; a send is checked for room, written, then published the same way. Received payload
// moves in leased 64 B reads, each started in one pass and collected in a later one (bt_ctl_collect()).
enum { LINK_RX_READ = 0, LINK_RX_SKIP, LINK_RX_DISPATCH, LINK_RX_HEAD };   // HEAD: the first read brings the header
enum { LINK_TX_ROOM = 0, LINK_TX_WRITE, LINK_TX_PUBLISH };

typedef struct {
    BtHost  *host;            // its ops carry over each restart after a controller READY
#ifdef DSPI_BT_DUO
    struct BtDuo *duo;        // the splitter and its two hosts stand in for host (bt_duo.h)
#endif
    uint8_t  scan;            // Write_Scan_Enable value the host runs with
    uint8_t  rx_type;
    uint16_t readies;         // BtCtl readies the host was started for
    uint32_t rx_len, rx_got;  // payload length of the record being read (0: none), record bytes read
    uint32_t tx_total, tx_done;   // record bytes staged in tx and written so far
    uint8_t  rx_stage, tx_stage;  // LINK_RX_*, LINK_TX_*: one bus step per pass
    uint32_t rx_recs, tx_recs, rx_drops, chunks;
    _Alignas(4) uint8_t rx[BT_LINK_REC];
    _Alignas(4) uint8_t tx[BT_LINK_TX];
} BtLink;

typedef struct {
    uint8_t  state;           // BtState
    uint8_t  step;            // BtStep in progress
    uint8_t  sub;
    uint8_t  error;           // BtError of the last failure, kept across restarts
    uint8_t  error_step;
    uint16_t error_detail;    // sub << 8 | -bus result, or HCI error << 8 | HCI status
    uint16_t boots, readies;
    uint16_t bus_errors;      // failed ring accesses once READY
    uint16_t polls;           // register polls in the current wait
    uint16_t patch_off;       // next patch record
    uint8_t  rec_done;        // bytes of that record already written
    bool     rx_pending;      // the ring may hold more than one record
    bool     rx_announced;    // the last record found was owed by an interrupt or the ring index
    uint16_t upper;           // address bits 31..16 from the last type 4 record
#ifdef DSPI_RADIO_BENCH
    uint16_t patch_ms, start_ms, start_ms_worst;
    uint16_t fw_ready_ms;     // patch end to the firmware-ready bit
    uint16_t hci_ms;          // the HCI init script
    uint16_t irq_wakes;       // ring checks started by the F1 interrupt
    uint32_t total_ms;        // radio power-on to READY
    uint32_t worst_us;        // longest bt_ctl_poll() call
    uint16_t slices;          // bt_ctl_poll() calls that got past the idle checks
#endif
    uint32_t t0_us;           // Wi-Fi UP, the start of this bring-up
    uint32_t t_step_us, deadline_us;
    uint32_t next_check_us;   // ring backstop poll
    const uint8_t *patch;
    uint32_t patch_len;
    BtSnoopFn snoop;
    BtLink  *link;            // NULL: Phase 1 draining only
    bool     rehci;           // the link went away: rerun the HCI script to drop its state
    BtRing   ring;
    BtHci    hci;
    // The leased payload read lands here, not in BtLink: the link's arena span sizes the playout ring.
    uint32_t xfer_n;          // payload bytes of the read, valid while the bus lease is RADIO_LEASE_BT
    uint32_t xfer[(RADIO_F1_PAD_BYTES + RADIO_F1_MAX + 4u) / 4u];   // its pad, data and status
} BtCtl;

void bt_ctl_init(BtCtl *c, const uint8_t *patch, uint32_t patch_len);
// Starts the bring-up, normally the moment Wi-Fi reaches UP.
void bt_ctl_start(BtCtl *c, uint32_t now_us);
// Back to OFF with nothing sent; counters and the last error survive.
void bt_ctl_stop(BtCtl *c);
// One slice: bring-up work or one received HCI packet. Does nothing unless the bus, the
// packet buffer and the service are all idle. mac is the Wi-Fi MAC; boot_ms its boot time.
void bt_ctl_poll(BtCtl *c, RadioSvc *svc, const uint8_t mac[6], uint32_t boot_ms);
// Every pass the bus is leased to Bluetooth, before the service: lands a finished payload read in the
// record, or drops the lease when link mode has gone. The read index never moved, so nothing is torn.
void bt_ctl_collect(BtCtl *c, RadioBus *b);
// Link mode on and off. The host starts (and restarts) at each READY; detaching resets the
// controller through the HCI script so no connection or scan outlives the lease.
void bt_ctl_attach(BtCtl *c, BtLink *l);
void bt_ctl_detach(BtCtl *c, RadioBus *b);
// Whether the link's host side has a packet to send: one host, or the splitter in front of two.
#ifdef DSPI_BT_DUO
#define BT_LINK_DUE(l) bt_duo_tx_due((l)->duo)
#else
#define BT_LINK_DUE(l) bt_host_tx_due((l)->host)
#endif

// Link work under way (a record half moved, or one waiting to go): the radio is not idle.
// Inline, as its one firmware caller is the RAM-resident poll gate.
static inline bool bt_ctl_busy(const BtCtl *c) {
    const BtLink *l = c->link;
    return c->rehci || (l && c->state == BT_STATE_READY &&
                        (l->rx_len || l->tx_total || l->readies != c->readies || BT_LINK_DUE(l)));
}

// Links of before may still be up in the controller: its reset has not gone out, or bring-up is not over.
static inline bool bt_ctl_resets(const BtCtl *c) { return c->rehci || (c->state == BT_STATE_BOOTING && c->step == BT_STEP_HCI); }

#endif // BT_CTL_H
