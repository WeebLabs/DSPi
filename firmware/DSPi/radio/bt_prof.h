/*
 * bt_prof.h: Bluetooth core 0 time profiler, DSPI_BT_PROF bench builds only. Every macro is empty
 * otherwise. Buckets, nesting and overhead: current_architecture.md "Bluetooth core 0 time profiler".
 */
#ifndef BT_PROF_H
#define BT_PROF_H

#ifdef DSPI_BT_PROF
#include <stdbool.h>
#include <stdint.h>
#include "hardware/timer.h"

// Wire order of DIAG.BT_PROF: append only. The four BUS_* stay adjacent, in BTP_CTX_* order.
// METER is no bucket: bt_prof_read() fills it at read time with the radio share (calls) and the
// Bluetooth share (total us), both Q8 percent, and cpu0_load (worst).
#define BTP_LIST(X) \
    X(POLL) X(POLL_IDLE) X(SVC) X(BUS_OTHER) X(BUS_BT) X(BUS_IRQ) X(BUS_SVC) X(CTL) X(HOST_RX) X(STORE) \
    X(HOST_TX) X(SNOOP) X(EST) X(SERVO) X(DELIVER) X(INJECT) X(AHEAD) X(PULL) X(PIPE) X(DEC_BEGIN) \
    X(DEC_UNPACK) X(DEC_SYNTH) X(DEC_INLINE) X(P_BENCH) X(P_PRE) X(P_WIFI) X(P_BT) X(P_LED) X(P_CTRL) \
    X(P_AIRPLAY) X(P_BTAUDIO) X(P_MDNS) X(P_TAIL) X(POLL_DEC) X(IDLE_CTL) X(POLL_LIGHT) X(DLV_RAM) \
    X(RX_IRQ) X(RX_SAFE) X(RX_SAFE_HIT) X(XFER_START) X(XFER_CHECK) X(POLL_TIMER) X(SVC_SKIP) X(AV_RX) \
    X(FULL_HK) X(FULL_FOLLOW) X(FULL_AP) X(FULL_LED) X(FULL_IOCTL) X(FULL_COEX) X(FULL_BENCH) X(FULL_CTRL) \
    X(FULL_MDNS) X(FULL_BTA) X(BTA_TICK) X(BTA_WIN) X(BTA_START) X(BTA_LIVE) X(BTA_REACH) X(RX_IRQ_EMPTY) X(LED_PEND) X(LED_QUIET) X(LED_LATE) X(LED_HELD) X(LED_DEFER) X(METER)
#define BTP_ENUM(n) BTP_##n,
enum { BTP_LIST(BTP_ENUM) BTP_COUNT };
#undef BTP_ENUM
#define BTP_PAGE 24u   // buckets per DIAG.BT_PROF reply; wValue picks the first
enum { BTP_CTX_OTHER = 0, BTP_CTX_BT, BTP_CTX_IRQ, BTP_CTX_SVC };

typedef struct {
    uint32_t calls, us, worst;
} BtProfBucket;

typedef struct {
    BtProfBucket b[BTP_COUNT];
    uint32_t t0_us, passes;
    uint32_t dec_mark;     // sbc_dec.c: end of a block's unpack, read by BTP_DEC_BLOCK
    uint32_t poll_mark;    // end of the last P_* region in the current wireless_poll()
    uint32_t dec_seen;     // AHEAD + PULL calls when the last poll started (POLL_DEC)
    uint8_t  bus_ctx;      // BTP_CTX_*: which BUS_* bucket a synchronous transaction lands in
    bool     dec_inline;   // a decode step now runs inside the pull (DEC_INLINE)
    bool     light;        // this wireless_poll() skipped housekeeping (POLL_LIGHT)
    bool     dlv_slow;     // this delivery reached the pull or the injector (else DLV_RAM)
} BtProf;

extern BtProf bt_prof;

// Files the time since the previous mark under P_* bucket i. Out of line, so each site is a call.
void btp_mark(unsigned i);

static inline void btp_add(unsigned i, uint32_t dt) {
    BtProfBucket *k = &bt_prof.b[i];
    k->calls++;
    k->us += dt;
    if (dt > k->worst) k->worst = dt;
}

static inline void btp_block(uint32_t t0, uint32_t mid, uint32_t t1) {
    if (bt_prof.dec_inline) {
        btp_add(BTP_DEC_INLINE, t1 - t0);
    } else {
        btp_add(BTP_DEC_UNPACK, mid - t0);
        btp_add(BTP_DEC_SYNTH, t1 - mid);
    }
}

#define BTP(...) __VA_ARGS__
// Decoder calls keep their place in a condition; the value passes through unchanged.
#define BTP_DEC_BEGIN(call) ({ uint32_t t_ = time_us_32(); int r_ = (call); \
    btp_add(bt_prof.dec_inline ? BTP_DEC_INLINE : BTP_DEC_BEGIN, time_us_32() - t_); r_; })
#define BTP_DEC_BLOCK(call) ({ uint32_t t_ = time_us_32(); bt_prof.dec_mark = t_; bool r_ = (call); \
    btp_block(t_, bt_prof.dec_mark, time_us_32()); r_; })
#else
#define BTP(...)
#define BTP_DEC_BEGIN(call) (call)
#define BTP_DEC_BLOCK(call) (call)
#endif

#endif // BT_PROF_H
