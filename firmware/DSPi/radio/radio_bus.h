/*
 * radio_bus.h: CYW43439 gSPI framing over RadioBusOps (SDK-free).
 * Protocol: Documentation/Features/wifi_bluetooth/research_bus.md sections 2 and 3.
 * Design: "Wireless (radio) subsystem" in Documentation/current_architecture.md.
 */
#ifndef RADIO_BUS_H
#define RADIO_BUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Result codes shared by every radio module. Negative is an error.
enum {
    RADIO_OK          = 0,
    RADIO_PENDING     = 1,     // started or still running; poll again
    RADIO_ERR_TIMEOUT = -1,
    RADIO_ERR_STATUS  = -2,    // status word flagged a command, data or FIFO error
    RADIO_ERR_ARG     = -3,
    RADIO_ERR_BUSY    = -4,    // another transaction owns the bus
    RADIO_ERR_FRAME   = -5,    // malformed SDPCM, CDC or event frame
    RADIO_ERR_IOCTL   = -6,    // the radio answered an ioctl with nonzero status
    RADIO_ERR_CREDIT  = -7,    // ioctl never sent: the radio kept delivering frames but gave no credit
};

// Command word (research_bus.md 2.1). A length of 2048 encodes as 0.
#define RADIO_FN_BUS   0u
#define RADIO_FN_BP    1u
#define RADIO_FN_WLAN  2u
static inline uint32_t radio_cmd(bool write, uint32_t fn, uint32_t addr, uint32_t len) {
    return (write ? 0x80000000u : 0u) | 0x40000000u | ((fn & 3u) << 28) |
           ((addr & 0x1FFFFu) << 11) | (len & 0x7FFu);
}

// F0 bus registers (research_bus.md 2.3).
#define RADIO_F0_BUS_CTRL      0x0000u
#define RADIO_F0_INT_STATUS    0x0004u   // 16-bit, write 1 to clear
#define RADIO_F0_INT_ENABLE    0x0006u   // 16-bit
#define RADIO_F0_INT_F1        0x2000u   // F1 (Bluetooth ring) interrupt, status and enable
#define RADIO_F0_STATUS        0x0008u
#define RADIO_F0_TEST_RO       0x0014u   // reads RADIO_TEST_PATTERN
#define RADIO_F0_TEST_RW       0x0018u
#define RADIO_F0_F1_DELAY      0x001Du
#define RADIO_TEST_PATTERN     0xFEEDBEADu

// F1 function registers and the backplane window (research_bus.md 3.1, 3.2).
#define RADIO_F1_WATERMARK     0x10008u
#define RADIO_F1_WIN_LOW       0x1000Au
#define RADIO_F1_FRAME_CTRL    0x1000Du
#define RADIO_F1_CLOCK_CSR     0x1000Eu
#define RADIO_F1_PULLUP        0x1000Fu
#define RADIO_F1_PAD_BYTES     16u       // F0 0x1D value; filler before F1 read data
#define RADIO_F1_MAX           64u
#define RADIO_F2_MAX           2048u
#define RADIO_WINDOW_SIZE      0x8000u
#define RADIO_WINDOW_UNKNOWN   0xFFFFFFFFu

// Status word bits (research_bus.md 2.5).
#define RADIO_ST_DATA_UNAVAIL  (1u << 0)
#define RADIO_ST_UNDERFLOW     (1u << 1)
#define RADIO_ST_OVERFLOW      (1u << 2)
#define RADIO_ST_F2_RX_READY   (1u << 5)
#define RADIO_ST_HOST_ERR      (1u << 7)
#define RADIO_ST_F2_PKT_AVAIL  (1u << 8)
#define RADIO_ST_F2_PKT_LEN(s) (((s) >> 9) & 0x7FFu)

// The only boundary between SDK-free code and hardware (radio_pio_bus.c, fake_radio.c).
// A transaction is begin(), then its tx segments, then its rx segments, one in flight at
// a time, then end(). Byte counts are multiples of 4 and pointers are 4-byte aligned.
typedef struct RadioBusOps {
    // on: WL_REG_ON high with the data pin still driven low. off: WL_REG_ON low, CS high,
    // data pin driven low, pins taken back from the PIO.
    void     (*power)(void *ctx, bool on);
    void     (*attach)(void *ctx);                    // hand data and clock pins to the PIO
    // CS low and the command word queued. tx_bytes excludes the command; rx_bytes counts
    // everything clocked in after the turnaround (F1 pad, data, status). rx_bytes >= 4.
    void     (*begin)(void *ctx, uint32_t cmd, uint32_t tx_bytes, uint32_t rx_bytes);
    void     (*tx)(void *ctx, const void *src, uint32_t bytes);
    void     (*rx)(void *ctx, void *dst, uint32_t bytes);   // dst NULL discards
    bool     (*busy)(void *ctx);                      // current segment still moving
    void     (*end)(void *ctx);                       // CS high; every segment finished
    void     (*abort)(void *ctx);                     // stop mid-transaction, CS high
    bool     (*irq_line)(void *ctx);                  // data pin level; valid only while idle
    uint32_t (*now_us)(void *ctx);
} RadioBusOps;

typedef enum {
    RADIO_BUS_IDLE = 0,
    RADIO_BUS_RUN,       // segments moving
    RADIO_BUS_HELD,      // stopped after a hold segment, CS low, PIO clock parked
    RADIO_BUS_DONE,      // finished, status word valid; radio_bus_finish() returns to IDLE
} RadioBusState;

#define RADIO_SEG_MAX 6
typedef struct {
    void    *ptr;        // tx source or rx destination (NULL rx discards)
    uint16_t len;
    uint8_t  rx;         // 0 tx, 1 rx
    uint8_t  hold;       // rx only: stop in RADIO_BUS_HELD after this segment
} RadioSeg;

typedef struct RadioBus {
    const RadioBusOps *ops;
    void     *ctx;
    uint32_t  window;        // cached backplane window base or RADIO_WINDOW_UNKNOWN
    uint32_t  status;        // status word of the last finished transaction
    uint32_t  status_buf;    // rx target of the status word
    bool      swap16;        // power-on 16-bit word mode, until the bus control write
    bool      status_on;     // a status word ends every transaction
    uint8_t   state;         // RadioBusState
    uint8_t   nseg, seg_i;
    uint8_t   lease;         // RADIO_LEASE_*: the holder of a transaction left running across passes
    uint16_t  rx_declared;   // rx bytes promised to begin(), status excluded
    uint16_t  rx_queued;
    uint16_t  wait_t0;       // low 16 bits of now_us when the wait below began (a lease's start)
    uint16_t  wait_us;       // no poll can act before this long after wait_t0; 0 none
    uint32_t  cmd;
    RadioSeg  seg[RADIO_SEG_MAX];
    uint32_t  transfers;     // transactions started
    uint32_t  status_errors; // status words with RADIO_ST_UNDERFLOW, OVERFLOW or HOST_ERR
} RadioBus;

// While a lease is held, every start (window writes included), finish and quiesce by anyone else
// returns RADIO_ERR_BUSY (current_architecture.md "Bluetooth payload reads without waiting").
enum { RADIO_LEASE_NONE = 0, RADIO_LEASE_BT };

void radio_bus_init(RadioBus *b, const RadioBusOps *ops, void *ctx);
// After a power cycle: 16-bit swapped mode, no status word, window unknown, no lease.
void radio_bus_reset_link(RadioBus *b);

// Asynchronous transaction. segs hold tx segments then rx segments; the status segment is
// appended when status_on. Returns RADIO_PENDING, or RADIO_ERR_BUSY unless IDLE.
int  radio_bus_start(RadioBus *b, uint32_t cmd, const RadioSeg *segs, uint8_t n);
// Rx bytes declared to begin() but not covered by segs may be supplied while HELD.
int  radio_bus_start_declared(RadioBus *b, uint32_t cmd, const RadioSeg *segs, uint8_t n,
                              uint16_t rx_declared);
RadioBusState radio_bus_poll(RadioBus *b);        // advances segments, never blocks
int  radio_bus_append_rx(RadioBus *b, void *dst, uint16_t len);   // only while HELD
void radio_bus_resume(RadioBus *b);               // discards any undeclared remainder
// Spins radio_bus_poll() until DONE or HELD; aborts and returns RADIO_ERR_TIMEOUT past timeout.
int  radio_bus_wait(RadioBus *b, uint32_t timeout_us);
// DONE to IDLE. Returns RADIO_ERR_STATUS when the status word flagged an error.
int  radio_bus_finish(RadioBus *b);
// Finishes whatever is in flight (a HELD transaction is resumed with a discard).
int  radio_bus_quiesce(RadioBus *b, uint32_t timeout_us);

// Leased backplane read at addr inside the cached window, left running: n bytes cut to 64 and to the
// window end. buf takes RADIO_F1_PAD_BYTES + 64 + 4 bytes; the DMA writes pad, data and status in one
// run, so nothing re-arms it. Returns the data bytes started or an error.
int  radio_bus_lease_read(RadioBus *b, uint8_t who, uint32_t addr, uint32_t *buf, uint32_t n);
// RADIO_PENDING while it moves. Otherwise the lease is returned with RADIO_OK, RADIO_ERR_STATUS, or
// RADIO_ERR_TIMEOUT when it was aborted or still ran timeout_us (at most 65535) after its start.
// A timeout of 0 drops it: aborted if still running, results discarded by the holder.
int  radio_bus_lease_collect(RadioBus *b, uint8_t who, uint32_t timeout_us);
// Flash-write bracket: runs the leased read to its end, or aborts it after timeout_us. The holder collects.
int  radio_bus_lease_settle(RadioBus *b, uint32_t timeout_us);

#define RADIO_LEASE_WAIT_US 38u   // command, F1 pad, 64 B and status at the 19.2 Mbit/s read clock
// The running transaction still has rx_bytes to clock in: sets the wait to that. The data pin carries
// data until then, so wireless_tick() ignores it as well ("Wi-Fi frame bodies without polling").
void radio_bus_expect(RadioBus *b, uint32_t rx_bytes);

// Synchronous helpers. Each spins at most one short transaction (about 25 us at 38.4 MHz).
// len 1, 2 or 4; F0 registers on RADIO_FN_BUS, F1 registers (0x1000x) on RADIO_FN_BP.
int  radio_reg_read(RadioBus *b, uint32_t fn, uint32_t addr, uint32_t len, uint32_t *val);
int  radio_reg_write(RadioBus *b, uint32_t fn, uint32_t addr, uint32_t len, uint32_t val);
// Backplane access through the window cache. Splits at 64 bytes and at window boundaries.
int  radio_bp_set_window(RadioBus *b, uint32_t addr);
int  radio_bp_read(RadioBus *b, uint32_t addr, void *dst, uint32_t len);
int  radio_bp_write(RadioBus *b, uint32_t addr, const void *src, uint32_t len);
int  radio_bp_read32(RadioBus *b, uint32_t addr, uint32_t *val);
int  radio_bp_write32(RadioBus *b, uint32_t addr, uint32_t val);

// F2 frames. A read peeks hdr_len bytes and holds; the caller appends the rest or resumes.
int  radio_f2_read_start(RadioBus *b, uint16_t frame_len, void *hdr, uint16_t hdr_len);
int  radio_f2_write_start(RadioBus *b, const void *hdr, uint16_t hdr_len,
                          const void *body, uint16_t body_len);

#endif // RADIO_BUS_H
