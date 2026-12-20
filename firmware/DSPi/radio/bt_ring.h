/*
 * bt_ring.h: HCI over the CYW43439 shared-bus rings (SDK-free, synchronous helpers).
 * Ring layout and record format: research_bus.md 6.4. Design: current_architecture.md, Wireless.
 */
#ifndef BT_RING_H
#define BT_RING_H

#include <stdbool.h>
#include <stdint.h>
#include "radio_bus.h"

#define BT_RING_SIZE        4096u
#define BT_RING_H2B         0x0000u   // host to Bluetooth ring, from the base
#define BT_RING_B2H         0x1000u
#define BT_RING_H2B_IN      0x2000u   // index words, from the base
#define BT_RING_H2B_OUT     0x2004u
#define BT_RING_B2H_IN      0x2008u
#define BT_RING_B2H_OUT     0x200Cu
#define BT_RING_REC_HDR     4u        // 24-bit length (type byte excluded) + type

// Backplane registers (research_bus.md 3.3, 6.3).
#define BT_REG_CTRL         0x18000C7Cu   // read: bit 24 firmware ready, bit 8 awake
#define BT_REG_RING_BASE    0x18000D68u
#define BT_REG_HOST_CTRL    0x18000D6Cu   // written from a shadow, never read
#define BT_REG_SDIO_INT     0x18002020u   // bit 5: the Bluetooth side wrote the ring
#define BT_REG_SDIO_INTMASK 0x18002024u   // host interrupt mask of the SDIO core
#define BT_CTRL_FW_READY    (1u << 24)
#define BT_CTRL_AWAKE       (1u << 8)
#define BT_HOST_DATA_VALID  (1u << 1)     // doorbell: every toggle is one event
#define BT_HOST_WAKE        (1u << 17)
#define BT_HOST_SW_READY    (1u << 24)
#define BT_SDIO_INT_FC      (1u << 5)

typedef struct {
    uint32_t base;        // ring base in chip RAM
    uint32_t host_ctrl;   // shadow of BT_REG_HOST_CTRL
    uint16_t h2b_in;      // host write index (the radio only reads it)
    uint16_t b2h_out;     // host read index
    uint16_t b2h_in;      // radio write index as last read: records known to be queued
    uint16_t faults;     // indexes or record lengths that made no sense
    uint16_t drops;       // received records too large for the caller's buffer
} BtRing;

// Free bytes in the host-to-Bluetooth ring; four bytes stay unused so full and empty differ.
static inline uint32_t bt_ring_space(uint32_t in, uint32_t out) {
    return (out - in - 4u) & (BT_RING_SIZE - 1u);
}
static inline uint32_t bt_ring_used(uint32_t in, uint32_t out) {
    return (in - out) & (BT_RING_SIZE - 1u);
}

// Zeroes the four index words for a ring at base. Shadow and counters restart.
int bt_ring_reset(BtRing *r, RadioBus *b, uint32_t base);
// Writes the host control shadow with set bits added and clear bits removed.
int bt_ring_host_ctrl(BtRing *r, RadioBus *b, uint32_t set, uint32_t clear);
int bt_ring_doorbell(BtRing *r, RadioBus *b);

// Sends one packet (pkt, n bytes) of the given type. buf is 4-byte aligned scratch of at
// least 4 + n + 3 bytes. RADIO_ERR_BUSY when the ring lacks room.
int bt_ring_send(BtRing *r, RadioBus *b, uint8_t type, const uint8_t *pkt, uint16_t n, uint8_t *buf);
// Receives one packet into buf (4-byte aligned, cap bytes): the record header lands at
// buf[0..3] and the packet at buf + 4. Returns 1 with *type and *n set, 0 when the ring is
// empty, or a negative error. A record over cap is skipped and counted in drops.
int bt_ring_recv(BtRing *r, RadioBus *b, uint8_t *buf, uint16_t cap, uint8_t *type, uint16_t *n);

// Chunked record I/O for records too long for one pass (bt_ctl.c link mode). The read index
// moves only in bt_ring_rx_skip() and the write index only in bt_ring_tx_publish(), so a record
// abandoned half way is simply read again, or overwritten, by whoever comes next.
// Reads the write index only: 1 when a record header's worth is published, 0 when empty.
int bt_ring_rx_avail(BtRing *r, RadioBus *b);
// Checks the payload length from the header read with the record against what is published: 1 when it
// fits, else the ring is resynchronised on the write index and RADIO_ERR_FRAME returned.
int bt_ring_rx_head(BtRing *r, RadioBus *b, uint32_t len);
// Record bytes from offset off of that record, header included (multiples of 4), started under the
// Bluetooth bus lease and left running, never past the ring end, into buf as radio_bus_lease_read() lays
// it out. Returns the bytes started (at most 64) or an error.
int bt_ring_rx_part_start(BtRing *r, RadioBus *b, uint32_t off, uint32_t *buf, uint32_t n);
int bt_ring_rx_skip(BtRing *r, RadioBus *b, uint32_t len);   // len: the payload length
// 1 when total record bytes fit the host-to-Bluetooth ring now, else 0.
int bt_ring_tx_room(BtRing *r, RadioBus *b, uint32_t total);
// n record bytes (header included, multiple of 4) at record offset off.
int bt_ring_tx_part(BtRing *r, RadioBus *b, uint32_t off, const uint8_t *src, uint32_t n);
int bt_ring_tx_publish(BtRing *r, RadioBus *b, uint32_t total);

#endif // BT_RING_H
