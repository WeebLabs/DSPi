/*
 * radio_svc.h: per-pass radio service once F2 is up (SDK-free). IRQ check, one F2 frame
 * per pass, the single ioctl in flight, and the bench bus-pause test.
 * Design: "Wireless (radio) subsystem" in Documentation/current_architecture.md.
 */
#ifndef RADIO_SVC_H
#define RADIO_SVC_H

#include <stdbool.h>
#include <stdint.h>
#include "radio_bus.h"
#include "radio_sdpcm.h"

// Shared radio packet buffer (implementation plan 2.1). One packet at a time, fully
// consumed before the next read; ioctl requests are built here too.
#define RADIO_PKT_BYTES      640u
#define RADIO_IOCTL_TIMEOUT_US 1000000u
#define RADIO_IRQ_BACKSTOP_US  10000u   // status register poll even with the line low
// Ethernet frames sit at a fixed offset in radio_pkt, after the TX data header, on RX and TX.
#define RADIO_ETH_OFF          SDPCM_DATA_HDR_LEN
#define RADIO_ETH_MAX          (RADIO_PKT_BYTES - RADIO_ETH_OFF)   // 622
#define RADIO_ETH_TX_TIMEOUT_US 20000u  // a queued frame still waiting for credit is dropped

typedef enum {
    RADIO_IOCTL_IDLE = 0,
    RADIO_IOCTL_QUEUED,     // built, waiting for credit and F2 RX ready
    RADIO_IOCTL_SENDING,    // F2 write in flight
    RADIO_IOCTL_WAIT,       // waiting for the response frame
    RADIO_IOCTL_DONE,       // response in the packet buffer
    RADIO_IOCTL_FAILED,     // timeout, bus error or nonzero CDC status
} RadioIoctlState;

typedef struct {
    uint32_t f2_rx;           // F2 frames read
    uint32_t f2_tx;           // F2 frames written
    uint32_t events;          // event frames parsed
    uint32_t rx_discards;     // frames or tails dropped: oversize, data, unknown, non-Broadcom event
    uint32_t frame_errors;    // SDPCM or CDC framing failures; zero in normal operation
    uint32_t credit_stalls;   // passes a queued frame waited on credit or F2 RX ready
    uint32_t ioctl_timeouts;
    uint32_t irq_polls;       // interrupt register reads
    uint32_t eth_drops;       // data frames lost to a busy packet buffer, queued TX frames preempted or timed out
} RadioSvcStats;

// Called for each Broadcom event parsed from the event channel, inside radio_svc_poll().
typedef void (*RadioEventFn)(void *ctx, const RadioEvent *ev);
struct RadioSvc;
// Data channel, both with ev_ctx. The filter sees the header peek (avail may be under 14
// bytes) and returns false to discard the frame without a copy. on_eth gets the frame at
// radio_pkt + RADIO_ETH_OFF: have bytes present of len (have < len when it was cut).
typedef bool (*RadioEthFilterFn)(void *ctx, const uint8_t *eth, uint16_t avail, uint16_t len);
typedef void (*RadioEthFn)(void *ctx, struct RadioSvc *s, uint8_t *eth, uint16_t have, uint16_t len);
// A frame over RADIO_PKT_BYTES read whole into the lent buffer: eth is len bytes there. Nothing may
// be sent from that buffer, and it is reused by the next large frame.
typedef void (*RadioBigFn)(void *ctx, struct RadioSvc *s, uint8_t *eth, uint16_t len);

// Bench bus-pause test (DIAG.RADIO_BUS_PAUSE). One run per request.
typedef enum { RADIO_PAUSE_IDLE = 0, RADIO_PAUSE_RUNNING, RADIO_PAUSE_DONE } RadioPauseState;
typedef struct {
    uint8_t  state;           // RadioPauseState
    uint8_t  fn;              // 1 F1 backplane read, 2 F2 ioctl response read
    uint16_t hold_ms;
    uint32_t runs;            // completed runs since boot
    uint32_t mismatches;      // runs whose paused read differed from the reference
    uint32_t pattern_fails;   // runs after which F0 0x14 did not read 0xFEEDBEAD
    uint32_t errors;          // runs that failed on a bus or ioctl error
    uint32_t last_held_us;    // measured hold of the last run
    uint32_t quiesced;        // runs cut short by a flash quiesce
} RadioPauseResult;

// rx_phase values: which transaction the service owns across passes.
typedef enum {
    RADIO_RX_IDLE = 0,
    RADIO_RX_HDR,           // F2 header peek held (only across passes during an F2 pause run)
    RADIO_RX_BODY,          // F2 frame body or tail moving
    RADIO_RX_TX,            // F2 ioctl write moving
    RADIO_RX_PAUSE,         // F1 pause-test read held
} RadioRxPhase;

typedef struct RadioSvc {
    RadioBus *bus;
    Sdpcm     sdpcm;
    uint8_t   ioctl_state;    // RadioIoctlState
    uint8_t   rx_phase;       // RadioRxPhase
    bool      quiesced;       // no new transaction until radio_svc_resume()
    bool      bt_irq;         // F0 showed the F1 interrupt; bt_ctl clears the source
    uint16_t  ioctl_len;      // response payload bytes at radio_pkt
    uint16_t  ioctl_resp_cap; // response bytes wanted
    int32_t   ioctl_status;   // CDC status of the last response
    uint8_t   ioctl_if;       // interface of the queued ioctl: 0 unless set right after its start
    uint32_t  ioctl_deadline;
    uint32_t  last_irq_check_us;
    uint16_t  rx_frame_len;
    uint32_t  rx_hdr[SDPCM_PEEK_LEN / 4];   // header peek, word aligned for DMA
    RadioSvcStats stats;
    RadioEventFn on_event;
    RadioEthFilterFn eth_filter;   // NULL: every data frame is discarded
    RadioEthFn on_eth;
    RadioBigFn on_big;             // frames read into the lent buffer (radio_svc_lend_big)
    void     *ev_ctx;
    uint8_t  *big_buf;             // lent large-frame buffer, NULL when none
    uint16_t  big_cap;
#ifdef DSPI_RADIO_BENCH
    RadioPauseResult pause;   // reference and paused reads share radio_pkt
    uint32_t  pause_until;    // hold deadline while a paused read is HELD
    uint32_t  pause_t0;
    uint8_t   pause_step;
    const char *ref_ver;      // boot's version string, compared by the F2 pause run
#endif
#ifdef DSPI_VBAN_PROBE
    uint8_t  *vp_resp;        // radio_ioctl_get_big(): whole response frame lands here, not in radio_pkt
    uint16_t  vp_cap;
    bool      vp_whole;       // the response being read goes to vp_resp
#endif
    // Internal: frame in flight and the queued request.
    uint8_t   rx_kind;        // what the frame being read becomes when it completes
    bool      rx_cdc_late;    // response CDC or data BDC header lies past the peek; checked on completion
    uint16_t  rx_off;         // payload (response) or BDC (event) offset in the frame
    uint16_t  rx_copy;        // response bytes copied into radio_pkt
    int8_t    ioctl_err;      // bus or timeout error behind RADIO_IOCTL_FAILED
    bool      ioctl_set;
    uint16_t  tx_head_len;    // payload bytes in radio_pkt after the 28-byte header
    uint16_t  tx_body_len;    // gather payload bytes streamed from tx_body
    uint32_t  ioctl_cmd;
    const uint8_t *tx_body;
    uint32_t  tx_tail;        // final partial word of a gather body, zero padded
    uint32_t  xfer_t0;        // last progress (segment issued) of the asynchronous transfer
    uint8_t   xfer_seg;       // bus segment cursor at xfer_t0
    bool      rx_held;        // a data frame read into radio_pkt, handed up on the next pass
    bool      tx_eth;         // the F2 write in flight is the queued Ethernet frame
    bool      ioctl_rx_seen;  // a frame was read while the request waited QUEUED
    bool      big_held;       // a large frame read into big_buf, handed up on the next pass
    uint8_t   handed;         // counts frames handed up (hook, event or response), media excepted; wraps
    bool      media;          // set by a receive hook: a running stream's audio, which owes no full pass
    uint16_t  tx_eth_len;     // queued data frame bytes from radio_pkt[0], 0 when none
    uint32_t  tx_eth_deadline;
} RadioSvc;

// The packet buffer itself (defined in radio_svc.c, 4-byte aligned).
extern uint8_t radio_pkt[RADIO_PKT_BYTES];

void radio_svc_init(RadioSvc *s, RadioBus *bus);
uint32_t radio_svc_now(const RadioSvc *s);   // the bus clock in microseconds
// One pass: finish or advance the in-flight transaction, send a queued ioctl, or read
// at most one F2 frame. Never blocks beyond one short register transaction.
void radio_svc_poll(RadioSvc *s);
// False only when radio_svc_poll() at now would make no transaction and change nothing, so the
// pass can skip it. Errs towards true.
bool radio_svc_due(const RadioSvc *s, uint32_t now);
// When the interrupt register poll runs with the line low (RADIO_IRQ_BACKSTOP_US after the last).
static inline uint32_t radio_svc_backstop_us(const RadioSvc *s) { return s->last_irq_check_us + RADIO_IRQ_BACKSTOP_US; }

// Ioctls. One in flight. The payload is copied into the packet buffer and padded.
// A GET reserves resp_len bytes after the name; the answer lands at radio_pkt[0].
int  radio_ioctl_start(RadioSvc *s, uint32_t cmd, bool set, const void *payload,
                       uint16_t len, uint16_t resp_len);
int  radio_iovar_set(RadioSvc *s, const char *name, const void *val, uint16_t len);
int  radio_iovar_get(RadioSvc *s, const char *name, uint16_t resp_len);
// SET whose payload tail streams from body (flash or RAM) without a copy. head is the
// name and any header, copied after the CDC header; head_len a multiple of 4, body
// 4-byte aligned (a partial final word is sent from a padded copy).
int  radio_ioctl_start_gather(RadioSvc *s, uint32_t cmd, const void *head, uint16_t head_len,
                              const void *body, uint16_t body_len);
// RADIO_PENDING, RADIO_OK (response at radio_pkt, *resp_len bytes), RADIO_ERR_IOCTL
// (nonzero status in *status), RADIO_ERR_CREDIT (never sent: radio busy, not gone),
// RADIO_ERR_TIMEOUT or another bus error. OK and errors return the engine to IDLE.
int  radio_ioctl_poll(RadioSvc *s, uint16_t *resp_len, int32_t *status);
bool radio_ioctl_idle(const RadioSvc *s);

// Flash-write bracket: finish the in-flight transaction and start nothing new. Aborts
// when no segment progresses for timeout_us.
int  radio_svc_quiesce(RadioSvc *s, uint32_t timeout_us);
void radio_svc_resume(RadioSvc *s);

// Ethernet TX. The frame is built at radio_pkt + RADIO_ETH_OFF while radio_pkt_free() and
// data credit allow, then queued; short frames are zero padded to 60 bytes. One at a time.
bool radio_pkt_free(const RadioSvc *s);
uint8_t *radio_eth_tx_buf(RadioSvc *s);          // NULL unless radio_pkt_free() and data credit
bool radio_svc_spare_credit(const RadioSvc *s);  // credit above the control reserve (optional ioctls)
int  radio_eth_send(RadioSvc *s, uint16_t len);  // RADIO_OK, RADIO_ERR_BUSY or RADIO_ERR_ARG

// Large frames (airplay_plan.md section 3, option B). While a 4-byte aligned buffer is lent,
// a filtered data frame over RADIO_PKT_BYTES is read whole into it and offered to on_big one
// pass later; without one such frames are cut and dropped as before. take stops any read
// into the buffer before returning, so the owner may reuse it at once.
void radio_svc_lend_big(RadioSvc *s, uint8_t *buf, uint16_t cap);
void radio_svc_take_big(RadioSvc *s);

// SET whose value is a, then b (may be flash), zero padded to vlen bytes. name NULL sends
// ioctl cmd; otherwise the iovar name on WLC_SET_VAR.
int  radio_ioctl_set_parts(RadioSvc *s, uint32_t cmd, const char *name, const void *a, uint16_t alen,
                           const void *b, uint16_t blen, uint16_t vlen);

#ifdef DSPI_VBAN_PROBE
// Probe-only GET whose buffer (zeroed, 4-byte aligned, cap bytes) goes out as the request body and
// takes the whole response frame back, so answers past radio_pkt fit. The caller clears s->vp_resp.
int  radio_ioctl_get_big(RadioSvc *s, uint32_t cmd, const void *head, uint16_t head_len, uint8_t *buf,
                         uint16_t body_len, uint16_t cap);
#endif

#ifdef DSPI_RADIO_BENCH
// Bench: fn 1 holds an F1 64-byte backplane read after its first 8 data bytes; fn 2 holds
// the response frame of a 'ver' GET after its header peek. Then F0 0x14 is checked.
int  radio_svc_pause_start(RadioSvc *s, uint8_t fn, uint16_t hold_ms);
static inline bool radio_svc_pause_running(const RadioSvc *s) { return s->pause.state == RADIO_PAUSE_RUNNING; }
#else
static inline bool radio_svc_pause_running(const RadioSvc *s) { (void)s; return false; }
#endif

#endif // RADIO_SVC_H
