/*
 * radio_boot.c: stepped, deadline-driven CYW43439 boot through WLC_UP (SDK-free).
 * Sequence: research_bus.md 1.3, 2.6, 3.4, 3.5, 4.1 to 4.4, then research_wifi.md 1.3.
 */
#include "radio_boot.h"
#include "../crc32.h"
#include "bt_prof.h"
#include "radio_ram.h"

#include <string.h>
#ifdef DSPI_VBAN_PROBE
#include "vban_probe.h"
#endif

#define WRAP_ARM          0x18103000u
#define WRAP_SRAM         0x18104000u
#define WRAP_IOCTRL       0x408u
#define WRAP_RESETCTRL    0x800u
#define CHIPCOMMON_ID     0x18000000u
#define SOCSRAM_BANKX     0x18004010u
#define SOCSRAM_BANKPDA   0x18004044u
#define SDIO_HOST_INTMASK 0x18002024u
#define RAM_TOP           0x80000u
#define NVRAM_TOKEN_ADDR  (RAM_TOP - 4u)

#define CSR_ALP_REQ       0x08u
#define CSR_HT_REQ        0x10u
#define CSR_ALP_AVAIL     0x40u
#define CSR_HT_AVAIL      0x80u
#define BUS_CTRL_VALUE    0x000304B1u   // 32-bit, high speed, IRQ high, wake; delay 4; status + IRQ
#define CLM_CHUNK         512u
#define SUB_ISSUED        0x80u          // ioctl phase: request submitted, awaiting the answer
#define CHECK_FAILED      (-16)          // bus_err: the access worked but the value was wrong
#define RADIO_BT_AFTER_SVC_US 40u

enum { U_MORE = 0, U_WAIT };

static uint32_t now_us(const RadioBoot *rb) { return rb->bus.ops->now_us(rb->bus.ctx); }
static bool after(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

static void go(RadioBoot *rb, uint8_t step) {
    rb->step = step;
    rb->sub = 0;
    rb->offset = 0;
}

static void bus_drop(RadioBoot *rb) {
    if (rb->bus.state != RADIO_BUS_IDLE) rb->bus.ops->abort(rb->bus.ctx);
    radio_bus_reset_link(&rb->bus);
}

static void fail(RadioBoot *rb, uint8_t err) {
    rb->error_detail = (uint16_t)((rb->sub << 8) | (uint8_t)-rb->bus_err);
    bus_drop(rb);
    rb->bus.ops->power(rb->bus.ctx, false);
    rb->error = err;
    rb->error_step = rb->step;
    rb->state = RADIO_STATE_ERROR;
}

// Poll pacing: the first check is immediate, later ones 1 ms apart.
static void poll_begin(RadioBoot *rb, uint32_t now, uint32_t timeout_us) {
    rb->deadline_us = now + timeout_us;
    rb->t_step_us = now - 1000u;
}
static bool poll_due(RadioBoot *rb, uint32_t now) {
    if (!after(now, rb->t_step_us + 1000u)) return false;
    rb->t_step_us = now;
    return true;
}

// ---- core disable and reset scripts (research_bus.md 3.5) ----

enum { OP_END = 0, OP_SKIP_IF_RESET, OP_WRITE, OP_WRITE_CHECK, OP_WAIT_MS, OP_CHECK_UP };
typedef struct { uint8_t op; uint8_t arg; uint32_t addr; uint32_t val; } CoreOp;

#define CORE_DISABLE(w)                                  \
    { OP_SKIP_IF_RESET, 4, (w), 0 },                     \
    { OP_WRITE_CHECK, 0, (w) + WRAP_IOCTRL, 0 },         \
    { OP_WAIT_MS, 1, 0, 0 },                             \
    { OP_WRITE, 0, (w) + WRAP_RESETCTRL, 1 },            \
    { OP_WAIT_MS, 1, 0, 0 }
#define CORE_RESET(w)                                    \
    CORE_DISABLE(w),                                     \
    { OP_WRITE_CHECK, 0, (w) + WRAP_IOCTRL, 3 },         \
    { OP_WRITE, 0, (w) + WRAP_RESETCTRL, 0 },            \
    { OP_WAIT_MS, 1, 0, 0 },                             \
    { OP_WRITE_CHECK, 0, (w) + WRAP_IOCTRL, 1 },         \
    { OP_WAIT_MS, 1, 0, 0 },                             \
    { OP_CHECK_UP, 0, (w), 0 }

static const CoreOp k_cores_down[] = {
    CORE_DISABLE(WRAP_ARM),
    CORE_DISABLE(WRAP_SRAM),
    CORE_RESET(WRAP_SRAM),
    { OP_WRITE, 0, SOCSRAM_BANKX, 3 },
    { OP_WRITE, 0, SOCSRAM_BANKPDA, 0 },
    { OP_END, 0, 0, 0 },
};
static const CoreOp k_core_up[] = {
    CORE_RESET(WRAP_ARM),
    { OP_END, 0, 0, 0 },
};

enum { S_MORE = 0, S_WAIT, S_DONE, S_FAIL };

// One script op per call; rb->offset flags a 1 ms wait in progress. A failure leaves the
// bus result, or CHECK_FAILED for a wrong value, in rb->bus_err.
static int script_unit(RadioBoot *rb, const CoreOp *script, uint32_t now) {
    const CoreOp *op = &script[rb->sub];
    uint32_t v = 0, v2 = 0;
    int r = RADIO_OK;
    switch (op->op) {
    case OP_END:
        return S_DONE;
    case OP_SKIP_IF_RESET:
        r = radio_bp_read32(&rb->bus, op->addr + WRAP_RESETCTRL, &v);
        if (r >= 0) r = radio_bp_read32(&rb->bus, op->addr + WRAP_RESETCTRL, &v2);
        if (r < 0) break;
        rb->sub = (uint8_t)(rb->sub + 1 + ((v2 & 1u) ? op->arg : 0));
        return S_MORE;
    case OP_WRITE:
        r = radio_bp_write32(&rb->bus, op->addr, op->val);
        break;
    case OP_WRITE_CHECK:
        r = radio_bp_write32(&rb->bus, op->addr, op->val);
        if (r >= 0) r = radio_bp_read32(&rb->bus, op->addr, &v);
        if (r >= 0 && v != op->val) r = CHECK_FAILED;
        break;
    case OP_WAIT_MS:
        if (!rb->offset) {
            rb->deadline_us = now + (uint32_t)op->arg * 1000u;
            rb->offset = 1;
            return S_WAIT;
        }
        if (!after(now, rb->deadline_us)) return S_WAIT;
        rb->offset = 0;
        break;
    case OP_CHECK_UP:
        r = radio_bp_read32(&rb->bus, op->addr + WRAP_IOCTRL, &v);
        if (r >= 0) r = radio_bp_read32(&rb->bus, op->addr + WRAP_RESETCTRL, &v2);
        if (r >= 0 && ((v & 3u) != 1u || (v2 & 1u))) r = CHECK_FAILED;
        break;
    default:
        r = RADIO_ERR_ARG;
    }
    if (r < 0) {
        rb->bus_err = (int8_t)r;
        return S_FAIL;
    }
    rb->sub++;
    return S_MORE;
}

// ---- blob upload and verify ----

static uint32_t pad4(uint32_t n) { return (n + 3u) & ~3u; }

// Writes the next chunk of src (zero padded to 4) to base + offset. Returns bytes left.
static int upload_unit(RadioBoot *rb, const uint8_t *src, uint32_t len, uint32_t base, uint32_t *left) {
    uint32_t off = rb->offset;
    uint32_t n = len - off < RADIO_F1_MAX ? len - off : RADIO_F1_MAX;
    uint32_t wn = pad4(n);
    const void *p = src + off;
    if (wn != n || ((uintptr_t)p & 3u)) {
        memset(radio_pkt, 0, wn);
        memcpy(radio_pkt, p, n);
        p = radio_pkt;
    }
    int r = radio_bp_write(&rb->bus, base + off, p, wn);
    rb->offset = off + n;
    *left = len - rb->offset;
    return r;
}

#ifdef DSPI_RADIO_BENCH
static void verify_unit(RadioBoot *rb, int *r) {
    static const uint8_t zeros[4] = { 0, 0, 0, 0 };
    RadioVerify *v = &rb->verify;
    uint32_t total = pad4(rb->blobs->fw_len), off = rb->offset;
    uint32_t n = total - off < RADIO_F1_MAX ? total - off : RADIO_F1_MAX;
    *r = radio_bp_read(&rb->bus, off, radio_pkt, n);
    if (*r < 0) return;
    uint32_t real = off < rb->blobs->fw_len ? rb->blobs->fw_len - off : 0;
    if (real > n) real = n;
    rb->crc = crc32_update(rb->crc, radio_pkt, n);
    v->crc_blob = crc32_update(v->crc_blob, rb->blobs->fw + off, real);
    v->crc_blob = crc32_update(v->crc_blob, zeros, n - real);
    if (v->first_mismatch == 0xFFFFFFFFu) {
        for (uint32_t i = 0; i < n; i++) {
            uint8_t want = i < real ? rb->blobs->fw[off + i] : 0;
            if (radio_pkt[i] != want) {
                v->first_mismatch = off + i;
                break;
            }
        }
    }
    rb->offset = off + n;
}
#endif

// ---- ioctl phase ----

enum { IO_CLM = 0, IO_GET_ZERO, IO_SETVAR, IO_SET, IO_WAIT_MS, IO_WAIT_SINCE_ON, IO_GET_MAC,
       IO_GET_VER, IO_UP, IO_COUNTRY, IO_GET_COUNTRY };
typedef struct {
    uint8_t step;
    uint8_t kind;
    uint8_t len;          // value or response bytes
    uint16_t num;         // ioctl number or milliseconds
    const char *name;
    const uint8_t *val;
} IoOp;

static const uint8_t k_u32_0[4] = { 0, 0, 0, 0 };
static const uint8_t k_u32_1[4] = { 1, 0, 0, 0 };
static const uint8_t k_u32_4[4] = { 4, 0, 0, 0 };
static const uint8_t k_u32_8[4] = { 8, 0, 0, 0 };
// bsscfg index 0, then the event mask of research_wifi.md 1.5 plus ESCAN_RESULT (69), which
// only an escan request produces.
static const uint8_t k_events[28] = { 0, 0, 0, 0, 0x49, 0x1D, 0x81, 0x00, 0x00, 0x40, 0x02, 0x00, 0x20 };
static const uint8_t k_gpioout[8] = { 3, 0, 0, 0, 3, 0, 0, 0 };   // GPIO 1 SMPS PWM, GPIO 0 LED

static const IoOp k_io[] = {
    { RADIO_STEP_CLM,        IO_CLM,           0, 0,              NULL, NULL },
    { RADIO_STEP_CLM_STATUS, IO_GET_ZERO,      4, 0,              "clmload_status", NULL },
    // apsta and ampdu_rx before country: once country is set the radio answers both with -5 (NOTDOWN).
    // ampdu_rx 0: current_architecture.md "A-MPDU receive off".
    { RADIO_STEP_TUNE,       IO_SETVAR,        4, 0,              "bus:txglom", k_u32_0 },
    { RADIO_STEP_TUNE,       IO_SETVAR,        4, 0,              "apsta", k_u32_1 },
    { RADIO_STEP_TUNE,       IO_SETVAR,        4, 0,              "ampdu_rx", k_u32_0 },
    { RADIO_STEP_COUNTRY,    IO_COUNTRY,      12, 0,              "country", NULL },
    { RADIO_STEP_COUNTRY,    IO_WAIT_MS,       0, 100,            NULL, NULL },
    { RADIO_STEP_COUNTRY,    IO_GET_COUNTRY,  12, 0,              "country", NULL },
    { RADIO_STEP_TUNE,       IO_SET,           4, WLC_SET_ANTDIV, NULL, k_u32_0 },
    { RADIO_STEP_TUNE,       IO_SETVAR,        4, 0,              "ampdu_ba_wsize", k_u32_8 },
    { RADIO_STEP_TUNE,       IO_SETVAR,        4, 0,              "ampdu_mpdu", k_u32_4 },
    { RADIO_STEP_TUNE,       IO_WAIT_SINCE_ON, 0, 150,            NULL, NULL },
    { RADIO_STEP_EVENTS,     IO_SETVAR,       28, 0,              "bsscfg:event_msgs", k_events },
    { RADIO_STEP_WLC_UP,     IO_WAIT_MS,       0, 50,             NULL, NULL },
    { RADIO_STEP_WLC_UP,     IO_SET,           0, WLC_UP,         NULL, NULL },
    { RADIO_STEP_WLC_UP,     IO_WAIT_MS,       0, 50,             NULL, NULL },
    { RADIO_STEP_WLC_UP,     IO_SET,           4, WLC_SET_GMODE,  NULL, k_u32_1 },
    { RADIO_STEP_WLC_UP,     IO_SET,           4, WLC_SET_BAND,   NULL, k_u32_0 },
    { RADIO_STEP_PM,         IO_SET,           4, WLC_SET_PM,     NULL, k_u32_0 },
    { RADIO_STEP_MAC,        IO_GET_MAC,       6, 0,              "cur_etheraddr", NULL },
    { RADIO_STEP_VERSION,    IO_GET_VER, RADIO_VER_LEN, 0,        "ver", NULL },
    { RADIO_STEP_GPIO,       IO_SETVAR,        8, 0,              "gpioout", k_gpioout },
    { RADIO_STEP_UP,         IO_UP,            0, 0,              NULL, NULL },
};

static int clm_submit(RadioBoot *rb) {
    uint32_t head[5];
    uint8_t *h = (uint8_t *)head;
    uint32_t left = rb->blobs->clm_len - rb->offset;
    uint32_t chunk = left < CLM_CHUNK ? left : CLM_CHUNK;
    uint16_t flag = (uint16_t)(0x1000u | (rb->offset == 0 ? 0x0002u : 0u) | (chunk == left ? 0x0004u : 0u));
    memcpy(h, "clmload", 8);
    h[8] = (uint8_t)flag;  h[9] = (uint8_t)(flag >> 8);
    h[10] = 2;             h[11] = 0;                    // type 2: CLM
    h[12] = (uint8_t)chunk; h[13] = (uint8_t)(chunk >> 8); h[14] = 0; h[15] = 0;
    memset(h + 16, 0, 4);                                 // CRC unused
    return radio_ioctl_start_gather(&rb->svc, WLC_SET_VAR, h, 20, rb->blobs->clm + rb->offset,
                                    (uint16_t)chunk);
}

#ifdef DSPI_RADIO_BENCH
#define COUNTRY_REV(rb) ((rb)->country_rev)
#else
#define COUNTRY_REV(rb) ((int32_t)RADIO_WIFI_COUNTRY_REV)
#endif

// country iovar: abbreviation (4), i32 revision, country code (4). The XX fallback asks for any revision.
static int country_submit(RadioBoot *rb) {
    int32_t rev = (rb->country_flags & RADIO_COUNTRY_FALLBACK) ? -1 : COUNTRY_REV(rb);
    uint8_t v[12] = { (uint8_t)rb->country_eff[0], (uint8_t)rb->country_eff[1], 0, 0, 0, 0, 0, 0,
                      (uint8_t)rb->country_eff[0], (uint8_t)rb->country_eff[1], 0, 0 };
    memcpy(v + 4, &rev, 4);
    return radio_iovar_set(&rb->svc, "country", v, sizeof v);
}

static void go_up(RadioBoot *rb, uint32_t now) {
    uint32_t ms = (now - rb->t_power_us) / 1000u;
    rb->state = RADIO_STATE_UP;
    rb->step = RADIO_STEP_UP;
    rb->ups++;
    rb->boot_ms = ms;
    if (ms > rb->boot_ms_worst) rb->boot_ms_worst = ms;
    if (rb->ups == 1 || ms < rb->boot_ms_best) rb->boot_ms_best = ms;
    rb->up_since_us = now;
#if !(defined(DSPI_VBAN_PROBE) && defined(DSPI_VBAN_PROBE_NO_BT))
    bt_ctl_start(&rb->bt, now);
#endif
}

static int ioctl_unit(RadioBoot *rb, uint32_t now) {
    uint8_t i = rb->sub & (uint8_t)~SUB_ISSUED;
    bool issued = (rb->sub & SUB_ISSUED) != 0;
    const IoOp *op = &k_io[i];
    rb->step = op->step;
    int r;
    switch (op->kind) {
    case IO_UP:
        go_up(rb, now);
        return U_WAIT;
    case IO_WAIT_MS:
        if (!issued) {
            rb->deadline_us = now + (uint32_t)op->num * 1000u;
            rb->sub |= SUB_ISSUED;
            return U_WAIT;
        }
        if (!after(now, rb->deadline_us)) return U_WAIT;
        rb->sub = (uint8_t)(i + 1);
        return U_MORE;
    case IO_WAIT_SINCE_ON:
        if (!after(now, rb->t_power_us + (uint32_t)op->num * 1000u)) return U_WAIT;
        rb->sub = (uint8_t)(i + 1);
        return U_MORE;
    default:
        break;
    }
    if (!issued) {
        switch (op->kind) {
        case IO_CLM:     r = clm_submit(rb); break;
        case IO_COUNTRY: r = country_submit(rb); break;
        case IO_SETVAR:  r = radio_iovar_set(&rb->svc, op->name, op->val, op->len); break;
        case IO_SET:     r = radio_ioctl_start(&rb->svc, op->num, true, op->val, op->len, 0); break;
        default:         r = radio_iovar_get(&rb->svc, op->name, op->len); break;
        }
        if (r == RADIO_ERR_BUSY) return U_WAIT;
        if (r < 0) {
            fail(rb, RADIO_E_BUS);
            return U_WAIT;
        }
        rb->sub |= SUB_ISSUED;
        return U_WAIT;
    }
    uint16_t n = 0;
    int32_t st = 0;
    r = radio_ioctl_poll(&rb->svc, &n, &st);
    if (r == RADIO_PENDING) return U_WAIT;
    if (r == RADIO_ERR_IOCTL && op->kind == IO_COUNTRY && !(rb->country_flags & RADIO_COUNTRY_FALLBACK)) {
        // Refused: join on worldwide rather than not at all, flagged with the radio's status for hosts.
        rb->country_status = (int8_t)(st < -128 ? -128 : st > 127 ? 127 : st);
        memcpy(rb->country_eff, "XX", 2);
        rb->country_flags |= RADIO_COUNTRY_FALLBACK;
        rb->sub = i;
        return U_MORE;
    }
    if (r == RADIO_ERR_IOCTL) {
        rb->ioctl_status = st;
        fail(rb, RADIO_E_IOCTL);
        return U_WAIT;
    }
    if (r < 0) {
        fail(rb, r == RADIO_ERR_TIMEOUT ? RADIO_E_IOCTL_TIMEOUT : RADIO_E_BUS);
        return U_WAIT;
    }
    switch (op->kind) {
    case IO_CLM: {
        uint32_t left = rb->blobs->clm_len - rb->offset;
        rb->offset += left < CLM_CHUNK ? left : CLM_CHUNK;
        if (rb->offset < rb->blobs->clm_len) {
            rb->sub = i;
            return U_MORE;
        }
        break;
    }
    case IO_GET_ZERO:
        if (n < 4 || (radio_pkt[0] | radio_pkt[1] | radio_pkt[2] | radio_pkt[3])) {
            fail(rb, RADIO_E_CLM);
            return U_WAIT;
        }
        break;
    case IO_GET_MAC:
        if (n < 6) {
            fail(rb, RADIO_E_IOCTL);
            return U_WAIT;
        }
        memcpy(rb->mac, radio_pkt, 6);
        break;
    case IO_GET_VER:
        memcpy(rb->ver, radio_pkt, n < RADIO_VER_LEN ? n : RADIO_VER_LEN);
        rb->ver[RADIO_VER_LEN - 1] = '\0';
#ifdef DSPI_RADIO_BENCH
        rb->svc.ref_ver = rb->ver;
#endif
        break;
    case IO_GET_COUNTRY:
        // The radio may map an unknown code to another one: report what it holds.
        if (n >= 10 && radio_pkt[8] >= 'A' && radio_pkt[8] <= 'Z' && radio_pkt[9] >= 'A' && radio_pkt[9] <= 'Z')
            memcpy(rb->country_eff, radio_pkt + 8, 2);
        break;
    default:
        break;
    }
    rb->sub = (uint8_t)(i + 1);
    return U_MORE;
}

// ---- bring-up steps ----

static int reg_rd(RadioBoot *rb, uint32_t fn, uint32_t addr, uint32_t len, uint32_t *v) {
    return radio_reg_read(&rb->bus, fn, addr, len, v);
}
static int reg_wr(RadioBoot *rb, uint32_t fn, uint32_t addr, uint32_t len, uint32_t v) {
    return radio_reg_write(&rb->bus, fn, addr, len, v);
}

// Fails the boot with err when r is a bus error. Returns true on failure.
static bool chk(RadioBoot *rb, int r, uint8_t err) {
    if (r >= 0) return false;
    rb->bus_err = (int8_t)r;
    fail(rb, err);
    return true;
}

// One unit of work: at most one short register access or one backplane access.
static int boot_unit(RadioBoot *rb, uint32_t now) {
    RadioBus *b = &rb->bus;
    uint32_t v = 0, left = 0;
    int r;
    switch (rb->step) {
    case RADIO_STEP_POWER_OFF:
        if (rb->sub == 0) {
            rb->bus.ops->power(b->ctx, false);
            rb->deadline_us = now + 20000u;
            rb->sub = 1;
            return U_WAIT;
        }
        if (!after(now, rb->deadline_us)) return U_WAIT;
        go(rb, RADIO_STEP_POWER_ON);
        return U_MORE;

    case RADIO_STEP_POWER_ON:
        if (rb->sub == 0) {
            rb->bus.ops->power(b->ctx, true);
            rb->t_power_us = now;
            rb->deadline_us = now + 50000u;
            rb->sub = 1;
            return U_WAIT;
        }
        if (!after(now, rb->deadline_us)) return U_WAIT;
        rb->bus.ops->attach(b->ctx);
        radio_bus_reset_link(b);
        go(rb, RADIO_STEP_TEST_POLL);
        poll_begin(rb, now, 500000u);
        return U_MORE;

    case RADIO_STEP_TEST_POLL:
        if (!poll_due(rb, now)) return U_WAIT;
        if (reg_rd(rb, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4, &v) >= 0 && v == RADIO_TEST_PATTERN) {
            go(rb, RADIO_STEP_TEST_RW);
            return U_MORE;
        }
        if (after(now, rb->deadline_us)) fail(rb, RADIO_E_NO_PATTERN);
        return U_WAIT;

    case RADIO_STEP_TEST_RW:
        if (rb->sub == 0) {
            if (chk(rb, reg_wr(rb, RADIO_FN_BUS, RADIO_F0_TEST_RW, 4, 0x12345678u), RADIO_E_TEST_RW))
                return U_WAIT;
            rb->sub = 1;
            return U_MORE;
        }
        r = reg_rd(rb, RADIO_FN_BUS, RADIO_F0_TEST_RW, 4, &v);
        if (r < 0 || v != 0x12345678u) {
            fail(rb, RADIO_E_TEST_RW);
            return U_WAIT;
        }
        go(rb, RADIO_STEP_BUS_CONFIG);
        return U_MORE;

    case RADIO_STEP_BUS_CONFIG:
        switch (rb->sub) {
        case 0:
            r = reg_wr(rb, RADIO_FN_BUS, RADIO_F0_BUS_CTRL, 4, BUS_CTRL_VALUE);
            b->swap16 = false;
            b->status_on = true;
            if (chk(rb, r, RADIO_E_BUS_CONFIG)) return U_WAIT;
            break;
        case 1:
            r = reg_rd(rb, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4, &v);
            if (r < 0 || v != RADIO_TEST_PATTERN) {
                fail(rb, RADIO_E_BUS_CONFIG);
                return U_WAIT;
            }
            break;
        case 2:
            if (chk(rb, reg_wr(rb, RADIO_FN_BUS, RADIO_F0_F1_DELAY, 1, RADIO_F1_PAD_BYTES), RADIO_E_BUS_CONFIG))
                return U_WAIT;
            break;
        case 3:
            if (chk(rb, reg_wr(rb, RADIO_FN_BUS, RADIO_F0_INT_STATUS, 2, 0x0099u), RADIO_E_BUS_CONFIG))
                return U_WAIT;
            break;
        default:
            if (chk(rb, reg_wr(rb, RADIO_FN_BUS, RADIO_F0_INT_ENABLE, 2, 0x00BEu), RADIO_E_BUS_CONFIG))
                return U_WAIT;
            go(rb, RADIO_STEP_ALP_REQ);
            return U_MORE;
        }
        rb->sub++;
        return U_MORE;

    case RADIO_STEP_ALP_REQ:
        if (rb->sub == 0) {
            if (chk(rb, reg_wr(rb, RADIO_FN_BP, RADIO_F1_CLOCK_CSR, 1, CSR_ALP_REQ), RADIO_E_F1_RW)) return U_WAIT;
        } else if (rb->sub == 1) {
            if (chk(rb, reg_wr(rb, RADIO_FN_BP, RADIO_F1_WATERMARK, 1, 0x10u), RADIO_E_F1_RW)) return U_WAIT;
        } else {
            r = reg_rd(rb, RADIO_FN_BP, RADIO_F1_WATERMARK, 1, &v);
            if (r < 0 || v != 0x10u) {
                fail(rb, RADIO_E_F1_RW);
                return U_WAIT;
            }
            go(rb, RADIO_STEP_ALP_WAIT);
            poll_begin(rb, now, 100000u);
            return U_MORE;
        }
        rb->sub++;
        return U_MORE;

    case RADIO_STEP_ALP_WAIT:
        if (rb->sub == 0) {
            if (!poll_due(rb, now)) return U_WAIT;
            if (reg_rd(rb, RADIO_FN_BP, RADIO_F1_CLOCK_CSR, 1, &v) >= 0 && (v & CSR_ALP_AVAIL)) {
                rb->sub = 1;
                return U_MORE;
            }
            if (after(now, rb->deadline_us)) fail(rb, RADIO_E_ALP_TIMEOUT);
            return U_WAIT;
        }
        if (chk(rb, reg_wr(rb, RADIO_FN_BP, RADIO_F1_CLOCK_CSR, 1, 0), RADIO_E_BUS)) return U_WAIT;
        go(rb, RADIO_STEP_CHIP_ID);
        return U_MORE;

    case RADIO_STEP_CHIP_ID:
        if (chk(rb, radio_bp_read32(b, CHIPCOMMON_ID, &v), RADIO_E_BUS)) return U_WAIT;
        rb->chip_id = v;
        if ((v & 0xFFFFu) != RADIO_CHIP_ID_43439) {
            fail(rb, RADIO_E_CHIP_ID);
            return U_WAIT;
        }
        go(rb, RADIO_STEP_CORES_DOWN);
        return U_MORE;

    case RADIO_STEP_CORES_DOWN:
        r = script_unit(rb, k_cores_down, now);
        if (r == S_FAIL) fail(rb, RADIO_E_CORE_RESET);
        if (r == S_DONE) go(rb, RADIO_STEP_UPLOAD_FW);
        return r == S_MORE || r == S_DONE ? U_MORE : U_WAIT;

    case RADIO_STEP_UPLOAD_FW:
        if (chk(rb, upload_unit(rb, rb->blobs->fw, rb->blobs->fw_len, 0, &left), RADIO_E_UPLOAD)) return U_WAIT;
        if (left == 0) {
            go(rb, RADIO_STEP_VERIFY_FW);
#ifdef DSPI_RADIO_BENCH
            if (rb->verify_armed) {
                memset(&rb->verify, 0, sizeof rb->verify);
                rb->verify.state = 1;
                rb->verify.first_mismatch = 0xFFFFFFFFu;
                rb->crc = 0;
            }
#endif
        }
        return U_MORE;

    case RADIO_STEP_VERIFY_FW:
#ifdef DSPI_RADIO_BENCH
        if (rb->verify_armed) {
            verify_unit(rb, &r);
            if (chk(rb, r, RADIO_E_BUS)) return U_WAIT;
            if (rb->offset < pad4(rb->blobs->fw_len)) return U_MORE;
            RadioVerify *vf = &rb->verify;
            vf->crc_read = rb->crc;
            vf->bytes = rb->offset;
            vf->match = (vf->crc_read == vf->crc_blob && vf->first_mismatch == 0xFFFFFFFFu);
            vf->state = 2;
            rb->verify_armed = false;
        }
#endif
        go(rb, RADIO_STEP_UPLOAD_NVRAM);
        return U_MORE;

    case RADIO_STEP_UPLOAD_NVRAM: {
        uint32_t padded = pad4(rb->blobs->nvram_len);
        if (rb->sub == 0) {
            r = upload_unit(rb, rb->blobs->nvram, rb->blobs->nvram_len, RAM_TOP - 4u - padded, &left);
            if (chk(rb, r, RADIO_E_UPLOAD)) return U_WAIT;
            if (left == 0) rb->sub = 1;
            return U_MORE;
        }
        uint32_t words = padded / 4u;
        if (chk(rb, radio_bp_write32(b, NVRAM_TOKEN_ADDR, words | ((~words & 0xFFFFu) << 16)), RADIO_E_UPLOAD))
            return U_WAIT;
        go(rb, RADIO_STEP_CORE_UP);
        return U_MORE;
    }

    case RADIO_STEP_CORE_UP:
        r = script_unit(rb, k_core_up, now);
        if (r == S_FAIL) fail(rb, RADIO_E_CORE_UP);
        if (r == S_DONE) {
            go(rb, RADIO_STEP_HT_WAIT);
            poll_begin(rb, now, 1000000u);
        }
        return r == S_MORE || r == S_DONE ? U_MORE : U_WAIT;

    case RADIO_STEP_HT_WAIT:
        if (!poll_due(rb, now)) return U_WAIT;
        if (reg_rd(rb, RADIO_FN_BP, RADIO_F1_CLOCK_CSR, 1, &v) >= 0 && (v & CSR_HT_AVAIL)) {
            go(rb, RADIO_STEP_F2_WAIT);
            return U_MORE;
        }
        if (after(now, rb->deadline_us)) fail(rb, RADIO_E_HT_TIMEOUT);
        return U_WAIT;

    case RADIO_STEP_F2_WAIT:
        switch (rb->sub) {
        case 0:
            r = radio_bp_write32(b, SDIO_HOST_INTMASK, 0xF0u);
            break;
        case 1:
            r = reg_wr(rb, RADIO_FN_BUS, RADIO_F0_INT_ENABLE, 2, 0x00BEu);
            break;
        case 2:
            r = reg_wr(rb, RADIO_FN_BP, RADIO_F1_WATERMARK, 1, 0x20u);
            poll_begin(rb, now, 1000000u);
            break;
        default:
            if (!poll_due(rb, now)) return U_WAIT;
            if (reg_rd(rb, RADIO_FN_BUS, RADIO_F0_STATUS, 4, &v) >= 0 && (v & RADIO_ST_F2_RX_READY)) {
                go(rb, RADIO_STEP_CLOCK_SETUP);
                return U_MORE;
            }
            if (after(now, rb->deadline_us)) fail(rb, RADIO_E_F2_TIMEOUT);
            return U_WAIT;
        }
        if (chk(rb, r, RADIO_E_BUS)) return U_WAIT;
        rb->sub++;
        return U_MORE;

    case RADIO_STEP_CLOCK_SETUP:
        switch (rb->sub) {
        case 0:
            r = reg_wr(rb, RADIO_FN_BP, RADIO_F1_PULLUP, 1, 0);
            break;
        case 1:
            r = reg_rd(rb, RADIO_FN_BP, RADIO_F1_PULLUP, 1, &v);
            break;
        case 2:
            r = reg_wr(rb, RADIO_FN_BP, RADIO_F1_CLOCK_CSR, 1, CSR_HT_REQ);
            poll_begin(rb, now, 1000000u);
            break;
        case 3:
            if (!poll_due(rb, now)) return U_WAIT;
            if (reg_rd(rb, RADIO_FN_BP, RADIO_F1_CLOCK_CSR, 1, &v) >= 0 && (v & CSR_HT_AVAIL)) {
                rb->sub = 4;
                return U_MORE;
            }
            if (after(now, rb->deadline_us)) fail(rb, RADIO_E_HT_TIMEOUT);
            return U_WAIT;
        case 4:
            r = reg_rd(rb, RADIO_FN_BUS, RADIO_F0_INT_STATUS, 2, &v);
            if (chk(rb, r, RADIO_E_BUS)) return U_WAIT;
            rb->sub = (v & 1u) ? 5 : 6;
            return U_MORE;
        case 5:
            r = reg_wr(rb, RADIO_FN_BUS, RADIO_F0_INT_STATUS, 2, 1u);
            break;
        default:
            rb->svc.last_irq_check_us = now;
            go(rb, RADIO_STEP_CLM);
            return U_MORE;
        }
        if (chk(rb, r, RADIO_E_BUS)) return U_WAIT;
        rb->sub++;
        return U_MORE;

    default:
        return ioctl_unit(rb, now);
    }
}

// ---- public entry points ----

static const RadioBlobs k_no_blobs;

static void on_event(void *ctx, const RadioEvent *ev) {
    RadioBoot *rb = ctx;
#ifdef DSPI_VBAN_PROBE
    vban_probe_event(ev);
#endif
    wifi_join_event(&rb->wifi, ev);
#ifdef DSPI_RADIO_AP
    if (wifi_ap_event(&rb->ap, ev)) dhcps_joined(&rb->dhcps, ev->addr);
#endif
    wifi_scan_event(&rb->scan, ev, now_us(rb));
}

// IPv4 multicast (01:00:5E) is taken only while discovery listens; the radio's list picks the groups.
static bool eth_filter(void *ctx, const uint8_t *eth, uint16_t avail, uint16_t len) {
    NetIf *n = &((RadioBoot *)ctx)->net;
    if (avail && eth[0] == 0x01u) {
        n->st.frames_in++;
        if (n->mc_on && n->on_mcast) return true;
        n->st.dropped++;
        return false;
    }
    return net_eth_filter(n, eth, avail, len);
}

static void RADIO_UDP_RAM(on_eth)(void *ctx, RadioSvc *s, uint8_t *eth, uint16_t have, uint16_t len) {
    NetIf *n = &((RadioBoot *)ctx)->net;
    if (eth[0] == 0x01u && n->on_mcast) n->on_mcast(n->mcast_ctx, n, s, eth, have, len);
    else net_eth_rx(n, s, eth, have, len);
}

static void on_big(void *ctx, RadioSvc *s, uint8_t *eth, uint16_t len) {
    net_eth_rx_big(&((RadioBoot *)ctx)->net, s, eth, len);
}

static void svc_fresh(RadioBoot *rb) {
    radio_svc_init(&rb->svc, &rb->bus);
    rb->svc.on_event = on_event;
    rb->svc.eth_filter = eth_filter;
    rb->svc.on_eth = on_eth;
    rb->svc.on_big = on_big;
    rb->svc.ev_ctx = rb;
}

void radio_boot_init(RadioBoot *rb, const RadioBusOps *ops, void *ctx, const RadioBlobs *blobs) {
    memset(rb, 0, sizeof *rb);
    radio_bus_init(&rb->bus, ops, ctx);
    svc_fresh(rb);
    rb->blobs = blobs ? blobs : &k_no_blobs;
    wifi_join_init(&rb->wifi);
    net_init(&rb->net, rb->mac);
    bt_ctl_init(&rb->bt, rb->blobs->btfw, rb->blobs->btfw_len);
    memcpy(rb->country, RADIO_WIFI_COUNTRY, 2);
#ifdef DSPI_RADIO_BENCH
    rb->country_rev = RADIO_WIFI_COUNTRY_REV;
#endif
    rb->state = RADIO_STATE_OFF;
}

// Back to a fresh link and service; statistics and bench pause results survive.
static void reset_runtime(RadioBoot *rb) {
    bt_ctl_stop(&rb->bt);
    bus_drop(rb);
    rb->bus.ops->power(rb->bus.ctx, false);
    RadioSvcStats stats = rb->svc.stats;
#ifdef DSPI_RADIO_BENCH
    RadioPauseResult pause = rb->svc.pause;
    if (pause.state == RADIO_PAUSE_RUNNING) pause.state = RADIO_PAUSE_IDLE;
#endif
    svc_fresh(rb);
    rb->svc.stats = stats;
#ifdef DSPI_RADIO_BENCH
    rb->svc.pause = pause;
#endif
    wifi_join_radio_reset(&rb->wifi, now_us(rb));
#ifdef DSPI_RADIO_AP
    wifi_ap_radio_reset(&rb->ap);
    dhcps_detach(&rb->dhcps, &rb->net);
#endif
    wifi_scan_radio_reset(&rb->scan);
    net_link_down(&rb->net);
}

void radio_boot_restart(RadioBoot *rb, bool verify) {
    reset_runtime(rb);
    rb->boots++;
    rb->state = RADIO_STATE_BOOTING;
#ifdef DSPI_RADIO_BENCH
    rb->verify_armed = verify;
    if (verify) {
        memset(&rb->verify, 0, sizeof rb->verify);
        rb->verify.state = 1;
    }
#else
    (void)verify;
#endif
    memcpy(rb->country_eff, rb->country, 2);
    rb->country_flags = 0;
    rb->country_status = 0;
    rb->chip_id = 0;
    rb->bus_err = 0;
    memset(rb->mac, 0, sizeof rb->mac);
    memset(rb->ver, 0, sizeof rb->ver);
    go(rb, RADIO_STEP_POWER_OFF);
    if (!rb->blobs->fw || !rb->blobs->fw_len) rb->step = RADIO_STEP_UPLOAD_FW;
    else if (!rb->blobs->nvram || !rb->blobs->nvram_len) rb->step = RADIO_STEP_UPLOAD_NVRAM;
    else if (!rb->blobs->clm || !rb->blobs->clm_len) rb->step = RADIO_STEP_CLM;
    else return;
    fail(rb, RADIO_E_NO_BLOB);
}

void radio_boot_stop(RadioBoot *rb) {
    reset_runtime(rb);
    rb->state = RADIO_STATE_OFF;
    rb->step = RADIO_STEP_NONE;
}

#ifdef DSPI_RADIO_AP
#define AP_UP(rb) ((rb)->ap.state == WIFI_AP_UP)
#else
#define AP_UP(rb) false
#endif
#define LINK_UP(rb) ((rb)->wifi.state == WIFI_ST_JOINED || AP_UP(rb))

// True when the Wi-Fi share of an UP pass could act: every input its pollers read is covered.
bool RADIO_HOT_RAM(radio_boot_wifi_due)(const RadioBoot *rb, uint32_t now) {
    return rb->svc.ioctl_state != RADIO_IOCTL_IDLE || rb->scan.out || wifi_scan_busy(&rb->scan) ||
           wifi_join_due(&rb->wifi, now) || net_due(&rb->net, LINK_UP(rb), now) ||
           (!rb->net.link && rb->svc.big_buf);
}

static RADIO_COLD void wifi_pass(RadioBoot *rb, uint32_t now) {
    // A scan waits out a join attempt; the join holds its next attempt while a scan runs.
    bool quiet = !rb->svc.quiesced && !radio_svc_pause_running(&rb->svc);
    bool may_scan = rb->wifi.state != WIFI_ST_JOINING;
#ifdef DSPI_RADIO_AP
    may_scan = may_scan && wifi_ap_scan_ok(&rb->ap);
#endif
    if (quiet) wifi_scan_poll(&rb->scan, &rb->svc, may_scan, now);
    wifi_join_poll(&rb->wifi, &rb->svc, now);
#ifdef DSPI_RADIO_AP
    wifi_ap_poll(&rb->ap, &rb->wifi, &rb->svc, rb->net.sec, rb->wifi.state == WIFI_ST_JOINED && rb->net.ip, now);
    bool own = AP_UP(rb);
    rb->net.host_ip = own ? DHCPS_IP : 0;
    rb->svc.sdpcm.iface = own ? 1u : 0u;
    if (own) dhcps_attach(&rb->dhcps, &rb->net);
    else dhcps_detach(&rb->dhcps, &rb->net);
#endif
    net_poll(&rb->net, &rb->svc, LINK_UP(rb), now);
    if (!rb->net.link && rb->svc.big_buf) radio_svc_take_big(&rb->svc);   // link loss withdraws the lend
}

bool RADIO_HOT_RAM(radio_boot_up_pass)(RadioBoot *rb, bool hk) {
    uint32_t t0 = now_us(rb);
    uint32_t xfers = rb->bus.transfers;
    uint8_t handed = rb->svc.handed;
    BTP(uint32_t btp_t = t0;)   // now_us() is time_us_32() on hardware
    if (rb->bus.lease) {   // the service finds the bus leased otherwise
        bt_ctl_collect(&rb->bt, &rb->bus);
        BTP(btp_t = time_us_32(); btp_add(BTP_XFER_CHECK, btp_t - t0);)
    }
    BTP(bt_prof.bus_ctx = BTP_CTX_SVC;)
    if (radio_svc_due(&rb->svc, now_us(rb))) {   // most passes leave the flash-resident service alone
        radio_svc_poll(&rb->svc);
        BTP(btp_add(BTP_SVC, time_us_32() - btp_t);)
    } else {
        BTP(bt_prof.b[BTP_SVC_SKIP].calls++;)
    }
    BTP(bt_prof.bus_ctx = BTP_CTX_OTHER;)
    uint32_t now = now_us(rb);
    bool rx = rb->svc.handed != handed;
    if (hk || radio_boot_wifi_due(rb, now)) wifi_pass(rb, now);
#ifdef DSPI_RADIO_BENCH
    uint32_t t_wifi = now_us(rb);
#endif
    // Wi-Fi work first: a pass that already spent this long, or (once READY) used the bus, leaves
    // a timed ring check for the next (current_architecture.md). An interrupt is served at once:
    // its line stays high until the ring is read, so deferring it would starve Bluetooth.
    bool bus_used = rb->bus.transfers != xfers && rb->bt.state == BT_STATE_READY && !rb->svc.bt_irq;
    BTP(btp_mark(BTP_P_WIFI);)
    if (now_us(rb) - t0 < RADIO_BT_AFTER_SVC_US && !bus_used)
        bt_ctl_poll(&rb->bt, &rb->svc, rb->mac, rb->boot_ms);
    BTP(btp_mark(BTP_P_BT);)
#ifdef DSPI_RADIO_BENCH
    rb->pass_us[0] = (uint16_t)(now - t0);
    rb->pass_us[1] = (uint16_t)(t_wifi - now);
    rb->pass_us[2] = (uint16_t)(now_us(rb) - t_wifi);
#endif
    return rx;
}

RadioState radio_boot_poll(RadioBoot *rb) {
    if (rb->state == RADIO_STATE_UP) {
        radio_boot_up_pass(rb, true);
        return RADIO_STATE_UP;
    }
    if (rb->state != RADIO_STATE_BOOTING || rb->svc.quiesced) return (RadioState)rb->state;
    uint32_t t0 = now_us(rb);
    for (;;) {
        int u = boot_unit(rb, now_us(rb));
        if (rb->state != RADIO_STATE_BOOTING || u == U_WAIT) break;
        if (now_us(rb) - t0 >= RADIO_BOOT_SLICE_US) break;
    }
    if (rb->state == RADIO_STATE_BOOTING && rb->step >= RADIO_STEP_CLM) radio_svc_poll(&rb->svc);
    uint32_t dt = now_us(rb) - t0;
    if (dt > rb->worst_step_us) rb->worst_step_us = dt;
    return (RadioState)rb->state;
}

// Inlined into the RAM-resident radio_boot_poll_due(), its only firmware caller.
static inline __attribute__((always_inline)) bool idle_of(const RadioBoot *rb) {
    const RadioSvc *s = &rb->svc;
    return rb->state == RADIO_STATE_UP && s->rx_phase == RADIO_RX_IDLE && !s->rx_held && !s->big_held && !s->tx_eth_len &&
           s->ioctl_state == RADIO_IOCTL_IDLE && !(rb->bus.status & RADIO_ST_F2_PKT_AVAIL) && !s->bt_irq &&
           !s->quiesced && !radio_svc_pause_running(s) && rb->bt.state != BT_STATE_BOOTING && !rb->bt.rx_pending && !bt_ctl_busy(&rb->bt) &&
           rb->wifi.state != WIFI_ST_JOINING && !wifi_scan_busy(&rb->scan);
}

bool radio_boot_idle(const RadioBoot *rb) { return idle_of(rb); }

// The interrupt backstop and, while READY, the Bluetooth ring check are the only radio timers an idle
// pass can owe; housekeeping is asked on every pass, so hk_us bounds how late its timers run.
uint32_t RADIO_HOT_RAM(radio_boot_poll_due)(const RadioBoot *rb, uint32_t now, uint32_t hk_us) {
    if (!idle_of(rb)) return now;
    uint32_t t = now + hk_us, b = radio_svc_backstop_us(&rb->svc);
    if ((int32_t)(b - t) < 0) t = b;
    if (rb->bt.state == BT_STATE_READY && (int32_t)(rb->bt.next_check_us - t) < 0) t = rb->bt.next_check_us;
    return t;
}

uint32_t radio_boot_uptime_ms(const RadioBoot *rb) {
    if (rb->state != RADIO_STATE_UP) return 0;
    return (now_us(rb) - rb->up_since_us) / 1000u;
}
