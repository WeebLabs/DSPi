/*
 * radio_bus.c: CYW43439 gSPI framing over RadioBusOps (SDK-free).
 * Protocol: Documentation/Features/wifi_bluetooth/research_bus.md sections 2 and 3.
 */
#include "radio_bus.h"
#include "bt_prof.h"
#include "radio_ram.h"

#include <string.h>

#define SYNC_TIMEOUT_US 200u
#define ST_ERR_MASK     (RADIO_ST_UNDERFLOW | RADIO_ST_OVERFLOW | RADIO_ST_HOST_ERR)
#define BP_ACCESS_32    0x8000u   // F1 address bit selecting 32-bit backplane access

static uint32_t rot16(uint32_t v) { return (v << 16) | (v >> 16); }
static bool aligned4(const void *p) { return ((uintptr_t)p & 3u) == 0; }
static uint32_t now_us(const RadioBus *b) { return b->ops->now_us(b->ctx); }

void radio_bus_init(RadioBus *b, const RadioBusOps *ops, void *ctx) {
    memset(b, 0, sizeof *b);
    b->ops = ops;
    b->ctx = ctx;
    radio_bus_reset_link(b);
}

void radio_bus_reset_link(RadioBus *b) {
    b->window = RADIO_WINDOW_UNKNOWN;
    b->status = 0;
    b->status_buf = 0;
    b->swap16 = true;
    b->status_on = false;
    b->state = RADIO_BUS_IDLE;
    b->nseg = 0;
    b->seg_i = 0;
    b->rx_declared = 0;
    b->rx_queued = 0;
    b->lease = RADIO_LEASE_NONE;
    b->wait_us = 0;
}

static RADIO_COLD void bus_abort(RadioBus *b) {
    b->ops->abort(b->ctx);
    if (!b->lease) b->wait_us = 0;
    b->state = RADIO_BUS_IDLE;
    b->nseg = 0;
    b->seg_i = 0;
}

// raw: the one rx segment also takes the F1 pad and the status word (radio_bus_lease_read()).
static int RADIO_HOT_RAM(start_core)(RadioBus *b, uint32_t cmd, const RadioSeg *segs, uint8_t n,
                                     uint16_t rx_declared, bool raw) {
    bool write = (cmd & 0x80000000u) != 0;
    bool pad = !raw && !write && ((cmd >> 28) & 3u) == RADIO_FN_BP;
    if ((uint32_t)n + (pad ? 1u : 0u) > RADIO_SEG_MAX) return RADIO_ERR_ARG;

    uint32_t tx = 0, rx = 0;
    uint8_t k = 0;
    if (pad) {
        RadioSeg p = { NULL, RADIO_F1_PAD_BYTES, 1, 0 };
        b->seg[k++] = p;
        rx = RADIO_F1_PAD_BYTES;
    }
    for (uint8_t i = 0; i < n; i++) {
        const RadioSeg *s = &segs[i];
        if (s->len == 0 || (s->len & 3u) || (s->ptr && !aligned4(s->ptr))) return RADIO_ERR_ARG;
        if (s->rx) {
            if (write) return RADIO_ERR_ARG;
            rx += s->len;
        } else {
            if (!write || !s->ptr || s->hold || rx) return RADIO_ERR_ARG;
            tx += s->len;
        }
        b->seg[k++] = *s;
    }
    uint32_t decl = (uint32_t)rx_declared + (pad ? RADIO_F1_PAD_BYTES : 0u);
    if (decl < rx) decl = rx;
    // The PIO always clocks at least one word in; with no status that word is discarded.
    if (decl == 0 && !b->status_on) decl = 4;
    if ((decl & 3u) || decl > 0xFFFFu) return RADIO_ERR_ARG;

    b->nseg = k;
    b->seg_i = 0;
    b->rx_declared = (uint16_t)decl;
    b->rx_queued = (uint16_t)rx;
    b->cmd = cmd;
    b->state = RADIO_BUS_RUN;
    b->transfers++;
    b->ops->begin(b->ctx, b->swap16 ? rot16(cmd) : cmd, tx, decl + (b->status_on && !raw ? 4u : 0u));
    radio_bus_poll(b);
    return RADIO_PENDING;
}

int RADIO_HOT_RAM(radio_bus_start_declared)(RadioBus *b, uint32_t cmd, const RadioSeg *segs, uint8_t n,
                             uint16_t rx_declared) {
    if (b->state != RADIO_BUS_IDLE || b->lease) return RADIO_ERR_BUSY;
    return start_core(b, cmd, segs, n, rx_declared, false);
}

int radio_bus_start(RadioBus *b, uint32_t cmd, const RadioSeg *segs, uint8_t n) {
    return radio_bus_start_declared(b, cmd, segs, n, 0);
}

// Segment cursor: seg_i == nseg issues the undeclared remainder, nseg + 1 the status
// word, nseg + 2 ends the transaction.
RadioBusState RADIO_HOT_RAM(radio_bus_poll)(RadioBus *b) {
    if (b->state != RADIO_BUS_RUN) return (RadioBusState)b->state;
    const RadioBusOps *o = b->ops;
    for (;;) {
        if (o->busy(b->ctx)) return RADIO_BUS_RUN;
        uint8_t i = b->seg_i;
        if (i > 0 && i <= b->nseg && b->seg[i - 1].hold) {
            b->state = RADIO_BUS_HELD;
            return RADIO_BUS_HELD;
        }
        if (i < b->nseg) {
            RadioSeg *s = &b->seg[i];
            b->seg_i++;
            if (s->rx) o->rx(b->ctx, s->ptr, s->len);
            else o->tx(b->ctx, s->ptr, s->len);
        } else if (i == b->nseg) {
            b->seg_i++;
            uint16_t rem = (uint16_t)(b->rx_declared - b->rx_queued);
            if (rem) {
                b->rx_queued = b->rx_declared;
                o->rx(b->ctx, NULL, rem);
            }
        } else if (i == b->nseg + 1) {
            b->seg_i++;
            if (b->status_on && !b->lease) o->rx(b->ctx, &b->status_buf, 4);   // a leased read has it
        } else {
            o->end(b->ctx);
            if (b->status_on) b->status = b->status_buf;
            b->state = RADIO_BUS_DONE;
            if (!b->lease) b->wait_us = 0;   // a lease keeps its wait until collected
            return RADIO_BUS_DONE;
        }
    }
}

int radio_bus_append_rx(RadioBus *b, void *dst, uint16_t len) {
    if (b->state != RADIO_BUS_HELD || b->lease) return RADIO_ERR_BUSY;
    if (len == 0 || (len & 3u) || (dst && !aligned4(dst)) || b->nseg >= RADIO_SEG_MAX ||
        (uint32_t)b->rx_queued + len > b->rx_declared)
        return RADIO_ERR_ARG;
    RadioSeg s = { dst, len, 1, 0 };
    b->seg[b->nseg++] = s;
    b->rx_queued = (uint16_t)(b->rx_queued + len);
    return RADIO_OK;
}

void radio_bus_resume(RadioBus *b) {
    if (b->state != RADIO_BUS_HELD || b->lease) return;
    b->seg[b->seg_i - 1].hold = 0;
    b->state = RADIO_BUS_RUN;
    radio_bus_poll(b);
}

void radio_bus_expect(RadioBus *b, uint32_t rx_bytes) {
    if (b->state != RADIO_BUS_RUN || b->lease) return;
    b->wait_t0 = (uint16_t)now_us(b);
    b->wait_us = (uint16_t)(rx_bytes * 27u / 64u);   // 0.417 us a byte
}

int RADIO_HOT_RAM(radio_bus_wait)(RadioBus *b, uint32_t timeout_us) {
    uint32_t t0 = now_us(b);
    for (;;) {
        RadioBusState st = radio_bus_poll(b);
        if (st == RADIO_BUS_DONE || st == RADIO_BUS_HELD) return RADIO_OK;
        if (st == RADIO_BUS_IDLE) return RADIO_ERR_ARG;
        if (now_us(b) - t0 > timeout_us) {
            bus_abort(b);
            return RADIO_ERR_TIMEOUT;
        }
    }
}

int RADIO_HOT_RAM(radio_bus_finish)(RadioBus *b) {
    if (b->lease) return RADIO_ERR_BUSY;
    if (b->state != RADIO_BUS_DONE)
        return b->state == RADIO_BUS_IDLE ? RADIO_ERR_ARG : RADIO_ERR_BUSY;
    b->state = RADIO_BUS_IDLE;
    if (b->status_on && (b->status & ST_ERR_MASK)) {
        b->status_errors++;
        return RADIO_ERR_STATUS;
    }
    return RADIO_OK;
}

int radio_bus_quiesce(RadioBus *b, uint32_t timeout_us) {
    if (b->lease) return RADIO_ERR_BUSY;
    uint32_t t0 = now_us(b);
    for (;;) {
        RadioBusState st = radio_bus_poll(b);
        if (st == RADIO_BUS_IDLE || st == RADIO_BUS_DONE) return RADIO_OK;
        if (st == RADIO_BUS_HELD) {
            radio_bus_resume(b);
            continue;
        }
        if (now_us(b) - t0 > timeout_us) {
            bus_abort(b);
            return RADIO_ERR_TIMEOUT;
        }
    }
}

// Callers hold the configured bus (status word on, 32-bit mode), as every link step does.
int RADIO_HOT_RAM(radio_bus_lease_read)(RadioBus *b, uint8_t who, uint32_t addr, uint32_t *buf, uint32_t n) {
    uint32_t off = addr & (RADIO_WINDOW_SIZE - 1u);
    if (b->state != RADIO_BUS_IDLE || b->lease) return RADIO_ERR_BUSY;
    if (n > RADIO_WINDOW_SIZE - off) n = RADIO_WINDOW_SIZE - off;
    if (n > RADIO_F1_MAX) n = RADIO_F1_MAX;
    if (addr - off != b->window || !n || (addr & 3u)) return RADIO_ERR_ARG;
    RadioSeg s = { buf, (uint16_t)(RADIO_F1_PAD_BYTES + n + 4u), 1, 0 };
    b->lease = who;   // first: radio_bus_poll() then leaves the status word to the segment
    b->wait_t0 = (uint16_t)now_us(b);
    b->wait_us = RADIO_LEASE_WAIT_US;
    int r = start_core(b, radio_cmd(false, RADIO_FN_BP, off | BP_ACCESS_32, n), &s, 1, 0, true);
    if (r < 0) {
        b->lease = RADIO_LEASE_NONE;
        b->wait_us = 0;
        return r;
    }
    return (int)n;
}

int RADIO_HOT_RAM(radio_bus_lease_collect)(RadioBus *b, uint8_t who, uint32_t timeout_us) {
    if (b->lease != who) return RADIO_ERR_ARG;
    if (radio_bus_poll(b) == RADIO_BUS_RUN) {
        if ((uint16_t)(now_us(b) - b->wait_t0) < timeout_us) return RADIO_PENDING;
        bus_abort(b);
    }
    b->lease = RADIO_LEASE_NONE;
    b->wait_us = 0;
    if (b->state == RADIO_BUS_DONE) b->status = ((const uint32_t *)b->seg[0].ptr)[b->seg[0].len / 4u - 1u];
    int r = radio_bus_finish(b);   // IDLE here means aborted
    return r == RADIO_ERR_ARG ? RADIO_ERR_TIMEOUT : r;
}

int radio_bus_lease_settle(RadioBus *b, uint32_t timeout_us) {
    uint32_t t0 = now_us(b);
    while (b->lease && radio_bus_poll(b) == RADIO_BUS_RUN) {
        if (now_us(b) - t0 > timeout_us) {
            bus_abort(b);
            return RADIO_ERR_TIMEOUT;
        }
    }
    return RADIO_OK;
}

#ifdef DSPI_BT_PROF
// Every synchronous transaction is CPU-waited, so its whole time lands in one BUS_* bucket.
static int run_sync_body(RadioBus *b, uint32_t cmd, const RadioSeg *seg);
static int RADIO_HOT_RAM(run_sync)(RadioBus *b, uint32_t cmd, const RadioSeg *seg) {
    uint32_t t = time_us_32();
    int r = run_sync_body(b, cmd, seg);
    btp_add(BTP_BUS_OTHER + bt_prof.bus_ctx, time_us_32() - t);
    return r;
}
static int RADIO_HOT_RAM(run_sync_body)(RadioBus *b, uint32_t cmd, const RadioSeg *seg) {
#else
static int RADIO_HOT_RAM(run_sync)(RadioBus *b, uint32_t cmd, const RadioSeg *seg) {
#endif
    int r = radio_bus_start_declared(b, cmd, seg, 1, 0);
    if (r < 0) return r;
    r = radio_bus_wait(b, SYNC_TIMEOUT_US);
    if (r < 0) return r;
    return radio_bus_finish(b);
}

static uint32_t len_mask(uint32_t len) { return len >= 4 ? 0xFFFFFFFFu : (1u << (8u * len)) - 1u; }

int radio_reg_read(RadioBus *b, uint32_t fn, uint32_t addr, uint32_t len, uint32_t *val) {
    if (len != 1 && len != 2 && len != 4) return RADIO_ERR_ARG;
    uint32_t w = 0;
    RadioSeg s = { &w, 4, 1, 0 };
    int r = run_sync(b, radio_cmd(false, fn, addr, len), &s);
    if (b->swap16) w = rot16(w);
    *val = w & len_mask(len);
    return r;
}

int radio_reg_write(RadioBus *b, uint32_t fn, uint32_t addr, uint32_t len, uint32_t val) {
    if (len != 1 && len != 2 && len != 4) return RADIO_ERR_ARG;
    uint32_t w = val & len_mask(len);
    if (b->swap16) w = rot16(w);
    RadioSeg s = { &w, 4, 0, 0 };
    return run_sync(b, radio_cmd(true, fn, addr, len), &s);
}

int RADIO_HOT_RAM(radio_bp_set_window)(RadioBus *b, uint32_t addr) {
    uint32_t base = addr & ~(RADIO_WINDOW_SIZE - 1u);
    if (base == b->window) return RADIO_OK;
    for (uint32_t i = 0; i < 3; i++) {
        uint32_t shift = 8u + 8u * i;
        uint32_t nb = (base >> shift) & 0xFFu;
        if (b->window != RADIO_WINDOW_UNKNOWN && ((b->window >> shift) & 0xFFu) == nb) continue;
        int r = radio_reg_write(b, RADIO_FN_BP, RADIO_F1_WIN_LOW + i, 1, nb);
        if (r < 0) {
            b->window = RADIO_WINDOW_UNKNOWN;
            return r;
        }
    }
    b->window = base;
    return RADIO_OK;
}

static int RADIO_HOT_RAM(bp_xfer)(RadioBus *b, bool write, uint32_t addr, uint8_t *p, uint32_t len) {
    if (((addr | len) & 3u) || !aligned4(p)) return RADIO_ERR_ARG;
    while (len) {
        uint32_t room = RADIO_WINDOW_SIZE - (addr & (RADIO_WINDOW_SIZE - 1u));
        uint32_t n = len < RADIO_F1_MAX ? len : RADIO_F1_MAX;
        if (n > room) n = room;
        int r = radio_bp_set_window(b, addr);
        if (r < 0) return r;
        RadioSeg s = { p, (uint16_t)n, write ? 0u : 1u, 0 };
        uint32_t f1 = (addr & (RADIO_WINDOW_SIZE - 1u)) | BP_ACCESS_32;
        r = run_sync(b, radio_cmd(write, RADIO_FN_BP, f1, n), &s);
        if (r < 0) return r;
        addr += n;
        p += n;
        len -= n;
    }
    return RADIO_OK;
}

int RADIO_HOT_RAM(radio_bp_read)(RadioBus *b, uint32_t addr, void *dst, uint32_t len) {
    return bp_xfer(b, false, addr, dst, len);
}

int radio_bp_write(RadioBus *b, uint32_t addr, const void *src, uint32_t len) {
    return bp_xfer(b, true, addr, (uint8_t *)(uintptr_t)src, len);
}

int RADIO_HOT_RAM(radio_bp_read32)(RadioBus *b, uint32_t addr, uint32_t *val) {
    uint32_t w = 0;
    int r = bp_xfer(b, false, addr, (uint8_t *)&w, 4);
    *val = w;
    return r;
}

int RADIO_HOT_RAM(radio_bp_write32)(RadioBus *b, uint32_t addr, uint32_t val) {
    return bp_xfer(b, true, addr, (uint8_t *)&val, 4);
}

int radio_f2_read_start(RadioBus *b, uint16_t frame_len, void *hdr, uint16_t hdr_len) {
    uint32_t padded = ((uint32_t)frame_len + 3u) & ~3u;
    if (frame_len == 0 || padded > RADIO_F2_MAX || hdr_len == 0 || hdr_len > padded)
        return RADIO_ERR_ARG;
    RadioSeg s = { hdr, hdr_len, 1, 1 };
    // The command carries the exact length: a padded one takes the pad bytes from the next
    // frame when it is already queued, and every later frame is read out of step.
    return radio_bus_start_declared(b, radio_cmd(false, RADIO_FN_WLAN, 0, frame_len), &s, 1,
                                    (uint16_t)padded);
}

int radio_f2_write_start(RadioBus *b, const void *hdr, uint16_t hdr_len,
                         const void *body, uint16_t body_len) {
    uint32_t total = (uint32_t)hdr_len + body_len;
    if (total == 0 || total > RADIO_F2_MAX) return RADIO_ERR_ARG;
    RadioSeg s[2];
    uint8_t n = 0;
    if (hdr_len) {
        RadioSeg h = { (void *)(uintptr_t)hdr, hdr_len, 0, 0 };
        s[n++] = h;
    }
    if (body_len) {
        RadioSeg d = { (void *)(uintptr_t)body, body_len, 0, 0 };
        s[n++] = d;
    }
    return radio_bus_start(b, radio_cmd(true, RADIO_FN_WLAN, 0, total), s, n);
}
