/*
 * fake_radio.c: software CYW43439 behind RadioBusOps for the host tests.
 * Models the registers of research_bus.md 2.3, 3.2 and 3.3, a 512 KB chip RAM, a
 * firmware that answers SDPCM/CDC ioctls and the Bluetooth side of 6.2 to 6.4.
 * Every contract breach is a recorded violation.
 */
#include "fake_radio.h"
#include "radio_sdpcm.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t rot16(uint32_t v) { return (v << 16) | (v >> 16); }
static uint32_t r4(uint32_t n) { return (n + 3u) & ~3u; }
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void wr16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32(uint8_t *p, uint32_t v) { wr16(p, v); wr16(p + 2, v >> 16); }
static void wb16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static void wb32(uint8_t *p, uint32_t v) { wb16(p, v >> 16); wb16(p + 2, v); }
static void escan_answer(FakeRadio *f, const uint8_t *v, uint32_t vlen);

static void violation(FakeRadio *f, const char *fmt, ...) {
    char msg[200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof msg, fmt, ap);
    va_end(ap);
    if (f->violations == 0) snprintf(f->first_violation, sizeof f->first_violation, "%s", msg);
    if (f->violations < 8 && !f->quiet) fprintf(stderr, "  [fake] violation at %.1f us: %s\n", f->now, msg);
    f->violations++;
}

// ---- frame queues ----

static void list_push(FakeFrame **pp, const uint8_t *d, uint16_t len, double ready) {
    FakeFrame *n = calloc(1, sizeof *n);
    n->data = malloc(len ? len : 1);
    memcpy(n->data, d, len);
    n->len = len;
    n->ready_us = ready;
    while (*pp) pp = &(*pp)->next;
    *pp = n;
}

static void list_pop(FakeFrame **pp) {
    FakeFrame *h = *pp;
    if (!h) return;
    *pp = h->next;
    free(h->data);
    free(h);
}

static void q_push(FakeRadio *f, const uint8_t *d, uint16_t len, double ready) { list_push(&f->q, d, len, ready); }

static FakeFrame *q_head_ready(const FakeRadio *f) {
    return (f->q && f->q->ready_us <= f->now) ? f->q : NULL;
}

static void q_pop(FakeRadio *f) { list_pop(&f->q); }

static void q_clear(FakeRadio *f) {
    while (f->q) list_pop(&f->q);
    while (f->bq) list_pop(&f->bq);
}

// ---- Bluetooth side (research_bus.md 6.2 to 6.4) ----

#define BT_WAKE_REG     0x19640894u
#define BT_CTRL_REG     0x18000C7Cu
#define BT_RING_REG     0x18000D68u
#define BT_HOST_REG     0x18000D6Cu
#define SDIO_INT_REG    0x18002020u
#define RING_MASK       4095u
#define HOST_SW_READY   (1u << 24)
#define HOST_WAKE       (1u << 17)
#define HOST_DATA_VALID (1u << 1)

static bool is_bt_mem(uint32_t a) { return a >= FAKE_BT_MEM && a < 0x1A000000u && a != BT_WAKE_REG; }

// Power-on content of Bluetooth memory, address dependent so a lost neighbour byte shows.
static uint8_t bt_fill(uint32_t a) { return (uint8_t)((a * 0x9Du) ^ (a >> 7) ^ 0x3Cu); }

static uint8_t *bt_page_of(const FakeRadio *f, uint32_t a) {
    for (int i = 0; i < f->bt_npages; i++)
        if (f->bt_page_base[i] == (a & ~0xFFFu)) return f->bt_page[i];
    return NULL;
}

static uint8_t bt_peek(const FakeRadio *f, uint32_t a) {
    const uint8_t *pg = bt_page_of(f, a);
    return pg ? pg[a & 0xFFFu] : bt_fill(a);
}

static uint8_t *bt_page_make(FakeRadio *f, uint32_t a) {
    uint8_t *pg = bt_page_of(f, a);
    if (pg) return pg;
    if (f->bt_npages == FAKE_BT_PAGES) return NULL;
    pg = malloc(4096);
    uint32_t base = a & ~0xFFFu;
    for (uint32_t i = 0; i < 4096; i++) pg[i] = bt_fill(base + i);
    f->bt_page_base[f->bt_npages] = base;
    f->bt_page[f->bt_npages++] = pg;
    return pg;
}

static void bt_mem_write(FakeRadio *f, uint32_t a, const uint8_t *s, uint32_t len) {
    if ((a | len) & 3u) violation(f, "Bluetooth memory write at 0x%08X of %u bytes not word aligned", a, len);
    if (!f->bt_woken) violation(f, "Bluetooth patch write at 0x%08X before the power-up wake", a);
    for (uint32_t i = 0; i < len; i++) {
        uint8_t *pg = bt_page_make(f, a + i);
        if (!pg) {
            violation(f, "Bluetooth memory model full at 0x%08X", a + i);
            return;
        }
        pg[(a + i) & 0xFFFu] = s[i];
    }
    f->bt_patch_writes++;
    f->bt_patch_seen = true;
    f->bt_ready_checked = false;
    f->bt_last_patch_t = f->now;
}

bool fake_bt_parse(const uint8_t *p, uint32_t n, FakeBtPatch *info,
                   void (*run)(void *ctx, uint32_t addr, const uint8_t *d, uint32_t len), void *ctx) {
    memset(info, 0, sizeof *info);
    if (!p || n < 2) return false;
    uint32_t vlen = p[0];
    if (vlen == 0 || vlen + 2u > n || p[vlen] != 0) return false;
    snprintf(info->ver, sizeof info->ver, "%s", (const char *)p + 1);
    info->declared = p[vlen + 1u];
    uint32_t off = vlen + 2u, upper = 0;
    for (;;) {
        if (off + 4u > n) return false;
        uint32_t cnt = p[off], addr = ((uint32_t)p[off + 1] << 8) | p[off + 2], type = p[off + 3];
        if (cnt == 0) {
            info->ok = true;
            return true;
        }
        if (off + 4u + cnt > n) return false;
        info->records++;
        if (type == 4) {
            if (cnt < 2) return false;
            upper = ((uint32_t)p[off + 4] << 8) | p[off + 5];
            info->type4++;
        } else if (type == 0) {
            info->type0++;
            info->data_bytes += cnt;
            if (run) run(ctx, FAKE_BT_MEM + (upper << 16) + addr, p + off + 4, cnt);
        } else {
            return false;
        }
        off += 4u + cnt;
    }
}

typedef struct {
    const FakeRadio *f;
    uint8_t *shadow[FAKE_BT_PAGES];   // page copies with the patch bytes put back to the fill
    uint32_t bad;
} PatchCmp;

static void cmp_run(void *ctx, uint32_t addr, const uint8_t *d, uint32_t len) {
    PatchCmp *c = ctx;
    for (uint32_t i = 0; i < len; i++) {
        uint32_t a = addr + i;
        if (bt_peek(c->f, a) != d[i]) c->bad++;
        for (int k = 0; k < c->f->bt_npages; k++)
            if (c->shadow[k] && c->f->bt_page_base[k] == (a & ~0xFFFu)) c->shadow[k][a & 0xFFFu] = bt_fill(a);
    }
}

void fake_bt_patch_check(const FakeRadio *f, uint32_t *bad_patch, uint32_t *bad_other) {
    PatchCmp c = { .f = f };
    for (int k = 0; k < f->bt_npages; k++) {
        c.shadow[k] = malloc(4096);
        memcpy(c.shadow[k], f->bt_page[k], 4096);
    }
    FakeBtPatch info;
    if (!fake_bt_parse(f->expect_btfw, f->expect_btfw_len, &info, cmp_run, &c)) c.bad++;
    uint32_t other = 0;
    for (int k = 0; k < f->bt_npages; k++) {
        for (uint32_t i = 0; i < 4096; i++)
            if (c.shadow[k][i] != bt_fill(f->bt_page_base[k] + i)) other++;
        free(c.shadow[k]);
    }
    *bad_patch = c.bad;
    *bad_other = other;
}

static bool bt_awake(const FakeRadio *f) { return f->bt_fw_ready && f->now - f->bt_ready_t >= f->bt_awake_us; }

static bool ring_live(const FakeRadio *f) {
    return f->bt_fw_ready && f->bt_ring_base && f->bt_ring_base + 0x2010u <= FAKE_RAM_SIZE;
}

static void bt_event(FakeRadio *f, double lat, const uint8_t *ev, uint16_t n) {
    uint8_t b[64];
    double ready = f->now + lat;
    for (const FakeFrame *t = f->bq; t; t = t->next)
        if (t->ready_us > ready) ready = t->ready_us;
    b[0] = 4;
    memcpy(b + 1, ev, n);
    list_push(&f->bq, b, (uint16_t)(n + 1u), ready);
}

static void bt_cmd(FakeRadio *f, const uint8_t *p, uint32_t n) {
    if (n < 3 || p[2] + 3u != n) {
        violation(f, "HCI command of %u bytes declares %u parameter bytes", n, n >= 3 ? p[2] : 0);
        return;
    }
    uint16_t op = rd16(p);
    f->bt_cmds++;
    if (f->bt_hw_error_at && f->bt_cmds == f->bt_hw_error_at) {
        static const uint8_t hw[3] = { 0x10, 0x01, 0x42 };
        bt_event(f, f->bt_resp_us / 2, hw, 3);
    }
    if (f->bt_mute_op && op == f->bt_mute_op) return;
    // Return parameters as the Pico W controller sent them (MAC 2c:cf:67:9f:a7:e8).
    static const uint8_t ver[8] = { 0x0b, 0x00, 0x00, 0x0b, 0x31, 0x01, 0x10, 0x23 };
    static const uint8_t feat[8] = { 0xbf, 0xfe, 0xcf, 0xfe, 0xdb, 0xff, 0x7b, 0x87 };
    static const uint8_t buf[7] = { 0xfd, 0x03, 0x40, 0x08, 0x00, 0x0a, 0x00 };
    static const uint8_t lebuf[3] = { 0xfb, 0x00, 0x08 };
    static const uint8_t lefeat[8] = { 0xff, 0x40, 0x01, 0x0c, 0x00, 0x00, 0x00, 0x00 };
    static const uint8_t otp[6] = { 0xac, 0x1f, 0x12, 0xa2, 0x43, 0x43 };
    uint8_t ev[24] = { 0x0E, 4, 1, p[0], p[1], 0 };
    const uint8_t *ret = NULL;
    uint8_t nret = 0;
    double lat = f->bt_resp_us;
    switch (op) {
    case 0x0C03: lat = f->bt_reset_resp_us; break;
    case 0x1001: ret = ver; nret = 8; break;
    case 0xFC01:
        if (p[2] == 6 && !f->bt_ignore_bdaddr) {
            memcpy(f->bt_bdaddr, p + 3, 6);
            f->bt_bdaddr_set = true;
        }
        break;
    case 0x1009: ret = f->bt_bdaddr_set ? f->bt_bdaddr : otp; nret = 6; break;
    case 0x1003: ret = feat; nret = 8; break;
    case 0x1005: ret = buf; nret = 7; break;
    case 0x2002: ret = lebuf; nret = 3; break;
    case 0x2003: ret = lefeat; nret = 8; break;
    case 0x0C1A: break;
    default: ev[5] = 0x01; break;
    }
    if (f->bt_fail_op && op == f->bt_fail_op) {
        ev[5] = f->bt_fail_status;
        nret = 0;
    }
    if (ev[5] == 0 && nret) memcpy(ev + 6, ret, nret);
    else nret = 0;
    ev[1] = (uint8_t)(4u + nret);
    bt_event(f, lat, ev, (uint16_t)(2u + ev[1]));
}

// A doorbell: the controller takes every complete record between H2B out and H2B in.
static void bt_h2b(FakeRadio *f) {
    if (!ring_live(f)) {
        violation(f, "doorbell before the ring is published");
        return;
    }
    uint8_t *rb = f->ram + f->bt_ring_base;
    uint32_t in = rd32(rb + 0x2000), out = rd32(rb + 0x2004);
    if (in > RING_MASK || (in & 3u)) {
        violation(f, "H2B in index %u", in);
        return;
    }
    if (in != out && (f->bt_host_ctrl & (HOST_SW_READY | HOST_WAKE)) != (HOST_SW_READY | HOST_WAKE))
        violation(f, "H2B record sent without host ready and wake (0x%08X)", f->bt_host_ctrl);
    while (out != in) {
        uint32_t used = (in - out) & RING_MASK;
        uint32_t len = rb[out] | ((uint32_t)rb[out + 1] << 8) | ((uint32_t)rb[out + 2] << 16);
        uint8_t type = rb[out + 3];
        uint32_t rec = 4u + r4(len);
        if (used < 4u || rec > used) {
            violation(f, "H2B record of %u bytes with %u published", rec, used);
            out = in;
            break;
        }
        uint8_t *pkt = malloc(len ? len : 1);
        for (uint32_t i = 0; i < len; i++) pkt[i] = rb[(out + 4u + i) & RING_MASK];
        FakeBtRec *e = &f->bt_h2b[f->bt_h2b_recs++ % FAKE_BT_LOG];
        e->type = type;
        e->len = (uint16_t)len;
        memcpy(e->data, pkt, len < FAKE_BT_KEEP ? len : FAKE_BT_KEEP);
        if (type == 1) bt_cmd(f, pkt, len);
        else if (type != 2 && type != 3) violation(f, "H2B packet type %u", type);
        free(pkt);
        out = (out + rec) & RING_MASK;
    }
    wr32(rb + 0x2004, out);
}

// Moves due events into the Bluetooth-to-host ring while it has room.
static void bt_deliver(FakeRadio *f) {
    while (f->bq && f->bq->ready_us <= f->now && ring_live(f) && !f->bt_b2h_dead) {
        uint8_t *rb = f->ram + f->bt_ring_base;
        uint32_t in = rd32(rb + 0x2008), out = rd32(rb + 0x200C);
        if (out > RING_MASK || (out & 3u) || in > RING_MASK || (in & 3u)) {
            violation(f, "B2H indexes in %u out %u", in, out);
            f->bt_b2h_dead = true;
            return;
        }
        const FakeFrame *h = f->bq;
        uint32_t plen = h->len - 1u, rec = 4u + r4(plen);
        if (rec > ((out - in - 4u) & RING_MASK)) return;
        uint8_t hdr[4] = { (uint8_t)plen, (uint8_t)(plen >> 8), (uint8_t)(plen >> 16), h->data[0] };
        for (uint32_t i = 0; i < rec; i++) {
            uint8_t v = i < 4u ? hdr[i] : (i - 4u < plen ? h->data[1 + i - 4u] : 0);
            rb[0x1000u + ((in + i) & RING_MASK)] = v;
        }
        in = (in + rec) & RING_MASK;
        wr32(rb + 0x2008, in);
        if (!f->bt_no_fc) f->sdio_int |= 0x20u;
        f->bt_events++;
        list_pop(&f->bq);
        if (f->bt_corrupt_b2h_at && f->bt_events == f->bt_corrupt_b2h_at) {
            wr32(rb + 0x2008, in | 2u);
            f->bt_b2h_dead = true;
        }
    }
}

static void bt_tick(FakeRadio *f) {
    if (f->bt_patch_seen && !f->bt_fw_ready && !f->bt_ready_checked &&
        f->now - f->bt_last_patch_t >= f->bt_ready_us) {
        uint32_t bad = 1, other = 0;
        f->bt_ready_checked = true;
        if (f->expect_btfw) fake_bt_patch_check(f, &bad, &other);
        if (bad == 0) {
            f->bt_fw_ready = true;
            f->bt_ready_t = f->bt_last_patch_t + f->bt_ready_us;
        }
    }
    bt_deliver(f);
}

static void bt_reset(FakeRadio *f) {
    for (int i = 0; i < f->bt_npages; i++) free(f->bt_page[i]);
    f->bt_npages = 0;
    f->bt_woken = f->bt_patch_seen = f->bt_ready_checked = f->bt_fw_ready = f->bt_b2h_dead = false;
    f->bt_host_ctrl = 0;
    f->bt_bdaddr_set = false;
    f->sdio_int = 0;
}

// Host writes into the published ring area; false when the write is not inside it.
static bool ring_write(FakeRadio *f, uint32_t a, uint32_t len) {
    uint32_t base = f->bt_ring_base;
    if (!ring_live(f) || a < base || a + len > base + 0x2010u) return false;
    uint32_t off = a - base;
    if (off < 0x1000u) {
        if (off + len > 0x1000u) violation(f, "host write runs from the H2B ring into the B2H ring");
    } else if (off < 0x2000u) {
        violation(f, "host write into the B2H ring at +0x%X", off);
    } else {
        for (uint32_t w = off; w < off + len; w += 4u)
            if ((w == 0x2004u || w == 0x2008u) && (f->bt_host_ctrl & HOST_SW_READY))
                violation(f, "host wrote the controller-owned index at +0x%X", w);
    }
    return true;
}

static void put_sdpcm(FakeRadio *f, uint8_t *p, uint16_t len, uint8_t chan, uint8_t hdr_len) {
    wr16(p, len);
    wr16(p + 2, (uint16_t)~len);
    p[4] = f->tx_seq++;
    p[5] = chan;
    p[6] = 0;
    p[7] = hdr_len;
    p[8] = 0;
    p[9] = f->credit;
    p[10] = p[11] = 0;
}

// ---- device state ----

static bool ht_avail(const FakeRadio *f) {
    return f->fw_running && !f->no_ht && f->now - f->fw_t0 >= f->ht_delay_us;
}

static bool f2_rx_ready(const FakeRadio *f) {
    if (f->credit_frozen && f->credit == f->expect_seq) return false;
    return f->fw_running && !f->no_f2 && f->watermark == 0x20 && f->now - f->fw_t0 >= f->f2_delay_us;
}

static void tick(FakeRadio *f) {
    bt_tick(f);
    if (f->alp_req && !f->alp_avail && !f->no_alp && f->now - f->alp_req_t >= f->alp_delay_us)
        f->alp_avail = true;
    if (f->stall_pending && f->now >= f->credit_stall_until && f->fw_running && !f->credit_frozen) {
        uint8_t fr[12];
        f->stall_pending = false;
        f->credit = (uint8_t)(f->expect_seq + f->credit_window);
        put_sdpcm(f, fr, 12, 0, 12);
        q_push(f, fr, 12, f->now);
    }
}

static void dev_reset(FakeRadio *f) {
    f->word32 = f->status_en = false;
    memset(f->f0, 0, sizeof f->f0);
    f->f0[0] = 0x30;                        // high speed, interrupt polarity high
    f->f0[2] = 0x01;                        // status enable (unused in 16-bit mode)
    f->f0[6] = 0xE7;
    f->f0[7] = 0xE0;
    f->f0[0x1D] = 4;
    f->int_status = 0;
    f->test_rw = 0;
    memset(f->win, 0, sizeof f->win);
    f->watermark = f->csr = f->pullup = 0;
    f->alp_req = f->alp_avail = false;
    f->wrap_io[0] = f->wrap_io[1] = 1;      // both cores running their ROM at power-on
    f->wrap_rst[0] = f->wrap_rst[1] = 0;
    f->sram_bankx = f->sram_pda = f->sdio_intmask = 0;
    f->sram_was_reset = false;
    memset(f->ram, 0xCC, FAKE_RAM_SIZE);
    f->fw_running = f->fw_image_ok = false;
    f->expect_seq = f->tx_seq = 0;
    f->credit = 1;
    f->stall_pending = false;
    f->zero_len_pending = false;
    q_clear(f);
    bt_reset(f);
}

static uint16_t int_bits(const FakeRadio *f) {
    // Bit 13 (F1 interrupt) follows the SDIO core source; writing it in F0 never clears it.
    uint16_t f1 = (f->sdio_int & f->sdio_intmask) ? 0x2000u : 0u;
    return (uint16_t)(f->int_status | f1 | (q_head_ready(f) ? 0x20u : 0u));
}

static uint32_t status_reg(const FakeRadio *f) {
    uint32_t s = 0;
    if (f2_rx_ready(f)) s |= 1u << 5;
    if (f->zero_len_pending) {
        s |= 1u << 8;
    } else {
        const FakeFrame *h = q_head_ready(f);
        if (h) s |= (1u << 8) | ((uint32_t)(h->len & 0x7FFu) << 9);
    }
    return s;
}

static uint32_t f0_read(FakeRadio *f, uint32_t a, uint32_t len) {
    if (!f->powered || !f->attached || f->now - f->power_t < f->bus_ready_us) return 0;
    uint32_t v = 0;
    switch (a) {
    case 0x04: v = int_bits(f); break;
    case 0x08: v = status_reg(f); break;
    case 0x14: v = f->no_pattern ? 0xDEADDEADu : 0xFEEDBEADu; break;
    case 0x18: v = f->test_rw; break;
    default:
        for (uint32_t i = 0; i < len && a + i < sizeof f->f0; i++) v |= (uint32_t)f->f0[a + i] << (8 * i);
    }
    return len >= 4 ? v : v & ((1u << (8 * len)) - 1u);
}

static void f0_write(FakeRadio *f, uint32_t a, uint32_t len, uint32_t v) {
    switch (a) {
    case 0x00:
        if (len != 4) violation(f, "bus control written with length %u", len);
        if (v & 0x2u) violation(f, "bus control selects big endian");
        for (int i = 0; i < 4; i++) f->f0[i] = (uint8_t)(v >> (8 * i));
        f->word32 = (v & 1u) != 0;
        f->status_en = ((v >> 16) & 1u) != 0;
        break;
    case 0x04: f->int_status &= (uint16_t)~v; break;
    case 0x18: f->test_rw = v; break;
    default:
        for (uint32_t i = 0; i < len && a + i < sizeof f->f0; i++) f->f0[a + i] = (uint8_t)(v >> (8 * i));
    }
}

static uint32_t f1_read(FakeRadio *f, uint32_t a) {
    switch (a) {
    case 0x10008: return f->watermark;
    case 0x1000A: case 0x1000B: case 0x1000C: return f->win[a - 0x1000A];
    case 0x1000E: return f->csr | (f->alp_avail ? 0x40u : 0u) | (ht_avail(f) ? 0x80u : 0u);
    case 0x1000F: return f->pullup;
    default: return 0;
    }
}

static void f1_write(FakeRadio *f, uint32_t a, uint8_t v) {
    switch (a) {
    case 0x10008: f->watermark = v; break;
    case 0x1000A: case 0x1000B: case 0x1000C: f->win[a - 0x1000A] = v; f->win_writes++; break;
    case 0x1000D: if (v & 1u) f->zero_len_pending = false; break;
    case 0x1000E:
        f->csr = v & 0x3Fu;
        if (v & 0x08u) { f->alp_req = true; f->alp_req_t = f->now; }
        break;
    case 0x1000F: f->pullup = v; break;
    default: break;
    }
}

// ---- backplane ----

static uint32_t bp_addr(const FakeRadio *f, uint32_t addr) {
    uint32_t base = ((uint32_t)f->win[2] << 24) | ((uint32_t)f->win[1] << 16) | ((uint32_t)(f->win[0] & 0x80u) << 8);
    return base | (addr & 0x7FFFu);
}

static uint32_t bp_reg_read(const FakeRadio *f, uint32_t a) {
    switch (a) {
    case 0x18000000: return 0x1545A9AFu;   // revision bits above 43439 (0xA9AF)
    case 0x18103408: return f->wrap_io[0];
    case 0x18103800: return f->wrap_rst[0];
    case 0x18104408: return f->wrap_io[1];
    case 0x18104800: return f->wrap_rst[1];
    case 0x18004010: return f->sram_bankx;
    case 0x18004044: return f->sram_pda;
    case 0x18002024: return f->sdio_intmask;
    case SDIO_INT_REG: return f->sdio_int;
    case BT_CTRL_REG: return (f->bt_fw_ready ? 1u << 24 : 0u) | (bt_awake(f) ? 1u << 8 : 0u);
    case BT_RING_REG: return f->bt_fw_ready ? f->bt_ring_base : 0u;
    case BT_HOST_REG: return f->bt_host_ctrl;
    default: return 0;
    }
}

static void core_start(FakeRadio *f) {
    uint32_t token = rd32(f->ram + 0x7FFFC);
    uint32_t words = token & 0xFFFFu;
    if (words == 0 || (token >> 16) != (~words & 0xFFFFu)) return;   // firmware never runs
    f->fw_image_ok = f->expect_fw && memcmp(f->ram, f->expect_fw, f->expect_fw_len) == 0;
    f->fw_running = true;
    f->fw_t0 = f->now;
    f->expect_seq = f->tx_seq = 0;
    f->credit = 1;
    f->country_set = f->wl_up = false;
    f->sdio_int |= 0x80u;   // a Wi-Fi mailbox bit the firmware raises and this driver never clears
    // The real firmware sends two 256-byte event-channel frames that are not Broadcom
    // events (BDC data offset past the frame) once F2 is up.
    for (int i = 0; f->startup_junk && i < 2; i++) {
        uint8_t j[256];
        for (int k = 0; k < 256; k++) j[k] = (uint8_t)(k * 37 + 0x1D);
        put_sdpcm(f, j, 256, 1, 12);
        j[9] = 0;
        j[12] = 0x32; j[13] = 0x1D; j[14] = 0x11; j[15] = 0xD1;
        q_push(f, j, 256, f->now + f->f2_delay_us + 1000.0 * (i + 1));
    }
}

static void bp_reg_write(FakeRadio *f, uint32_t a, uint32_t v) {
    bool was;
    switch (a) {
    case 0x18103408: f->wrap_io[0] = v; break;
    case 0x18103800:
        was = (f->wrap_rst[0] & 1u) != 0;
        f->wrap_rst[0] = v & 1u;
        if (was && !(v & 1u)) core_start(f);
        break;
    case 0x18104408: f->wrap_io[1] = v; break;
    case 0x18104800:
        was = (f->wrap_rst[1] & 1u) != 0;
        f->wrap_rst[1] = v & 1u;
        if (was && !(v & 1u)) f->sram_was_reset = true;
        break;
    case 0x18004010: f->sram_bankx = v; break;
    case 0x18004044: f->sram_pda = v; break;
    case 0x18002024: f->sdio_intmask = v; break;
    case SDIO_INT_REG: f->sdio_int &= ~v; break;
    case BT_WAKE_REG:
        if (v != 3u) violation(f, "Bluetooth wake register written 0x%X", v);
        f->bt_woken = true;
        break;
    case BT_HOST_REG: {
        uint32_t old = f->bt_host_ctrl;
        f->bt_host_ctrl = v;
        f->bt_host_ctrl_writes++;
        if ((old ^ v) & HOST_DATA_VALID) {
            f->bt_doorbells++;
            if (!f->bt_stall_h2b) bt_h2b(f);
        }
        break;
    }
    default: violation(f, "write to unmodelled backplane register 0x%08X", a);
    }
}

static void bp_read(FakeRadio *f, uint32_t a, uint8_t *d, uint32_t len) {
    if (a < FAKE_RAM_SIZE) {
        if (a + len > FAKE_RAM_SIZE) violation(f, "RAM read past the end");
        else memcpy(d, f->ram + a, len);
        if (ring_live(f) && a == f->bt_ring_base + 0x2008u) f->bt_b2h_in_reads++;
        return;
    }
    if (is_bt_mem(a)) {
        for (uint32_t i = 0; i < len; i++) d[i] = bt_peek(f, a + i);
        return;
    }
    for (uint32_t i = 0; i < len; i += 4) wr32(d + i, bp_reg_read(f, a + i));
}

static void bp_write(FakeRadio *f, uint32_t a, const uint8_t *s, uint32_t len) {
    if (a < FAKE_RAM_SIZE) {
        if (a + len > FAKE_RAM_SIZE) { violation(f, "RAM write past the end"); return; }
        if (!ring_write(f, a, len)) {
            if (!(f->wrap_rst[0] & 1u)) violation(f, "RAM write at 0x%X while the WLAN core runs", a);
            if (!f->sram_was_reset) violation(f, "RAM write before the SOCSRAM reset");
        }
        memcpy(f->ram + a, s, len);
        if (f->corrupt_ram_at >= a && f->corrupt_ram_at < a + len) f->ram[f->corrupt_ram_at] ^= 0x5Au;
        return;
    }
    if (is_bt_mem(a)) {
        bt_mem_write(f, a, s, len);
        return;
    }
    for (uint32_t i = 0; i < len; i += 4) bp_reg_write(f, a + i, rd32(s + i));
}

// ---- simulated firmware: control frames in, responses out ----

static void clm_absorb(FakeRadio *f, const uint8_t *v, uint32_t vlen) {
    if (vlen < 12) { violation(f, "clmload value too short"); return; }
    uint16_t flag = rd16(v), type = rd16(v + 2);
    uint32_t chunk = rd32(v + 4);
    if (type != 2) violation(f, "clmload type %u", type);
    if (chunk != vlen - 12) violation(f, "clmload chunk length %u, carried %u", chunk, vlen - 12);
    if (f->clm_chunks < FAKE_CLM_CHUNKS) {
        f->clm_flags[f->clm_chunks] = flag;
        f->clm_chunk[f->clm_chunks] = (uint16_t)chunk;
    }
    f->clm_chunks++;
    if (f->clm_len + chunk <= FAKE_CLM_MAX) {
        memcpy(f->clm + f->clm_len, v + 12, chunk);
        f->clm_len += chunk;
    }
}

// A host data frame: SDPCM header 14 (2 pad bytes), BDC 0x20 and the interface (0 station, 1 own network), Ethernet at 18.
static void eth_tx(FakeRadio *f, const uint8_t *p, uint16_t flen) {
    if (p[7] != 14 || flen < 18 + 14) { violation(f, "data frame header length %u, frame %u", p[7], flen); return; }
    if (p[14] != 0x20 || p[16] > 1 || p[17] != 0) violation(f, "data frame BDC %02x %02x %02x", p[14], p[16], p[17]);
    if (flen - 18u < 60u) violation(f, "Ethernet frame of %u bytes, under the 60-byte minimum", flen - 18u);
    f->eth_tx_frames++;
    f->eth_if = p[16];
    // Host policy check: data never spends the credits kept for ioctls.
    uint8_t room = (uint8_t)(f->credit - p[4]);
    if (room <= SDPCM_CTL_RESERVE) violation(f, "data frame seq %u sent into the control reserve (room %u)", p[4], room);
    // No answer carries the new credit, so a credit-only frame follows each data frame.
    if (!f->credit_frozen) f->credit = (uint8_t)(f->expect_seq + f->credit_window);
    uint8_t cr[12];
    put_sdpcm(f, cr, 12, 2, 12);
    q_push(f, cr, 12, f->now);
    uint16_t n = (uint16_t)(flen - 18u);
    f->eth_last_len = n < FAKE_ETH_MAX ? n : FAKE_ETH_MAX;
    memcpy(f->eth_last, p + 18, f->eth_last_len);
    if (f->on_eth_tx) f->on_eth_tx(f, p + 18, n);
}

static void fw_rx_frame(FakeRadio *f, const uint8_t *p, uint32_t n) {
    uint16_t flen = rd16(p);
    if ((uint16_t)(flen ^ rd16(p + 2)) != 0xFFFFu) { violation(f, "SDPCM length complement"); return; }
    if (flen > n || r4(flen) != n) violation(f, "F2 write of %u bytes for a %u-byte frame", n, flen);
    uint8_t seq = p[4];
    if (seq != f->expect_seq) violation(f, "SDPCM seq %u, expected %u", seq, f->expect_seq);
    uint8_t room = (uint8_t)(f->credit - seq);
    if (room == 0 || room >= 0x80) violation(f, "frame seq %u sent without credit (%u)", seq, f->credit);
    f->expect_seq = (uint8_t)(seq + 1);
    if ((p[5] & 0x0Fu) == 2) {
        eth_tx(f, p, flen);
        return;
    }
    if ((p[5] & 0x0Fu) != 0 || p[7] != 12) { violation(f, "unexpected TX channel or header length"); return; }

    const uint8_t *c = p + 12, *pl = c + 16;
    uint32_t cmd = rd32(c), clen = rd32(c + 4) & 0xFFFFu;
    uint16_t flags = rd16(c + 8), id = rd16(c + 10);
    if (28u + clen != flen) violation(f, "CDC length %u in a %u-byte frame", clen, flen);
    if (rd32(c + 12) != 0) violation(f, "CDC status nonzero in a request");
    bool set = (flags & 2u) != 0, var = (cmd == 262 || cmd == 263);

    FakeIoctl *e = f->nlog < FAKE_LOG_MAX ? &f->log[f->nlog++] : NULL;
    size_t nl = var ? strnlen((const char *)pl, clen) : 0;
    const uint8_t *val = var ? pl + nl + 1 : pl;
    uint32_t vlen = var ? (clen > nl ? clen - (uint32_t)nl - 1 : 0) : clen;
    if (e) {
        memset(e, 0, sizeof *e);
        e->cmd = cmd;
        e->set = set;
        e->iface = (uint8_t)(flags >> 12);
        if (var) snprintf(e->name, sizeof e->name, "%.*s", (int)nl, (const char *)pl);
        e->len = (uint16_t)vlen;
        memcpy(e->data, val, vlen < FAKE_LOG_DATA ? vlen : FAKE_LOG_DATA);
    }
    char name[40];
    snprintf(name, sizeof name, "%.*s", (int)nl, (const char *)pl);
    if (var && set && strcmp(name, "clmload") == 0) clm_absorb(f, val, vlen);

    int32_t status = 0;
    if (var && set && strcmp(name, "country") == 0) {
        if (f->bad_country && vlen >= 2 && memcmp(val, f->bad_country, 2) == 0) status = -2;
        else if (vlen >= 8) { f->country_set = true; memcpy(f->country, val, 2); memcpy(&f->country_rev, val + 4, 4); }
    }
    if (cmd == 23 && !set && f->unassociated) status = -17;
    if (cmd == 2) f->wl_up = true;
    // The real firmware refuses apsta once country is set: -5, BCME_NOTDOWN.
    if (var && set && strcmp(name, "apsta") == 0 && (f->country_set || f->wl_up)) status = -5;
    if (f->fail_cmd && cmd == f->fail_cmd) status = f->fail_status;
    if (f->fail_iovar && var && strcmp(name, f->fail_iovar) == 0) status = f->fail_status;
    if (f->no_resp) return;

    if (f->credit_frozen) {
        // no new credit while flooded
    } else if (f->now >= f->credit_stall_until) {
        f->credit = (uint8_t)(f->expect_seq + f->credit_window);
    } else {
        f->credit = f->expect_seq;
        f->stall_pending = true;
    }
    // Like the real firmware, a short response is padded to 256 bytes inside its SDPCM
    // header, so the CDC header can sit far past a 32-byte peek.
    uint32_t hl = 12u;
    if (f->pad_responses && 16u + clen < 244u) hl = r4(256u - 16u - clen);
    uint16_t rlen = (uint16_t)(hl + 16u + clen);
    uint8_t *r = calloc(1, rlen);
    put_sdpcm(f, r, rlen, 0, (uint8_t)hl);
    uint8_t *rc = r + hl;
    wr32(rc, cmd);
    wr32(rc + 4, clen);
    wr16(rc + 8, flags & ~2u);
    wr16(rc + 10, id);
    wr32(rc + 12, (uint32_t)status);
    memcpy(rc + 16, pl, clen);
    if (var && !set) {
        uint8_t *rp = rc + 16;
        memset(rp, 0, clen);
        if (strcmp(name, "ver") == 0) {
            size_t vl = strlen(f->ver) + 1;
            memcpy(rp, f->ver, vl < clen ? vl : clen);
        } else if (strcmp(name, "cur_etheraddr") == 0) {
            memcpy(rp, f->mac, clen < 6 ? clen : 6);
        } else if (strcmp(name, "clmload_status") == 0 && clen >= 4) {
            wr32(rp, f->clm_status);
        } else if (strcmp(name, "country") == 0 && clen >= 12) {
            memcpy(rp, f->country, 2);
            wr32(rp + 4, (uint32_t)f->country_rev);
            memcpy(rp + 8, f->country, 2);
        } else if (strcmp(name, "per_chan_info") == 0 && clen >= 4) {
            wr32(rp, f->chan_info);
        }
    } else if (!set) {
        uint8_t *rp = rc + 16;
        if (cmd == 23 && clen >= 6) memcpy(rp, f->bssid, 6);
        if (cmd == 29 && clen >= 4) wr32(rp, f->channel);
        if (cmd == 127 && clen >= 4) wr32(rp, (uint32_t)f->rssi);
        if (cmd == 159 && clen >= 4) wr32(rp, f->assoc);
    }
    q_push(f, r, rlen, f->now + f->resp_delay_us);
    free(r);
    if (var && set && status == 0 && strcmp(name, "escan") == 0) escan_answer(f, val, vlen);
}

// ---- RadioBusOps ----

static void build_rx(FakeRadio *f) {
    f->rx_built = true;
    f->status_pos = 0xFFFFFFFFu;
    memset(f->rxbuf, 0xEE, sizeof f->rxbuf);
    if (f->wr) {
        if (f->word32 && f->status_en) f->status_pos = 0;
        return;
    }
    uint32_t pad = (f->word32 && f->fn == 1) ? f->f0[0x1D] : 0, w = r4(f->len);
    if (pad + w + 4 > sizeof f->rxbuf) { violation(f, "read too long for the model"); return; }
    uint8_t *d = f->rxbuf + pad;
    memset(d, 0, w);
    if (f->fn == 0) {
        uint32_t v = f0_read(f, f->addr, f->len);
        wr32(d, f->word32 ? v : rot16(v));
    } else if (f->fn == 1) {
        if (f->addr >= 0x10000) wr32(d, f1_read(f, f->addr));
        else bp_read(f, bp_addr(f, f->addr), d, f->len);
    } else if (f->fn == 2) {
        f->f2_reads++;
        FakeFrame *h = q_head_ready(f);
        if (!h) {
            violation(f, "F2 read with no packet available");
            f->force_status |= 0x2u;
        } else {
            if (f->len < h->len || r4(f->len) != r4(h->len))
                violation(f, "F2 read of %u bytes for a %u-byte frame", f->len, h->len);
            memcpy(d, h->data, h->len < w ? h->len : w);
            // Like the radio, the credit field carries the credit at read time, not at queue time.
            if (h->len > 12 && w > 9 && (d[5] & 0x0Fu) < 3) d[9] = f->credit;
            uint32_t extra = f->len > h->len ? f->len - h->len : 0;
            q_pop(f);
            // Like the radio, a read longer than the frame takes the extra bytes from the
            // next frame when it is already queued.
            FakeFrame *nx = q_head_ready(f);
            if (extra && nx) {
                uint32_t k = extra < nx->len ? extra : nx->len;
                memmove(nx->data, nx->data + k, nx->len - k);
                nx->len = (uint16_t)(nx->len - k);
                f->f2_overreads++;
            }
        }
    }
    if (f->word32 && f->status_en) f->status_pos = pad + w;
}

static void process_write(FakeRadio *f) {
    uint32_t v = rd32(f->txbuf);
    if (f->fn == 0) {
        f0_write(f, f->addr, f->len, f->word32 ? v : rot16(v));
    } else if (f->fn == 1) {
        if (f->addr >= 0x10000) {
            if (f->len != 1) violation(f, "F1 register 0x%X written with length %u", f->addr, f->len);
            f1_write(f, f->addr, (uint8_t)v);
        } else {
            bp_write(f, bp_addr(f, f->addr), f->txbuf, f->len);
        }
    } else if (f->fn == 2) {
        f->f2_writes++;
        fw_rx_frame(f, f->txbuf, r4(f->len));
    }
}

static void op_power(void *ctx, bool on) {
    FakeRadio *f = ctx;
    if (f->in_txn) violation(f, "power change mid-transaction");
    if (!on) {
        dev_reset(f);
        f->powered = f->attached = false;
    } else if (!f->powered) {
        f->powered = true;
        f->power_t = f->now;
    }
    f->now += 1.0;
}

static void op_attach(void *ctx) {
    FakeRadio *f = ctx;
    if (!f->powered) violation(f, "attach while unpowered");
    f->attached = true;
    f->now += 1.0;
}

static void op_begin(void *ctx, uint32_t cmd, uint32_t tx, uint32_t rx) {
    FakeRadio *f = ctx;
    tick(f);
    if (!f->powered || !f->attached) violation(f, "begin while unpowered or detached");
    if (f->in_txn) violation(f, "begin inside a transaction");
    f->last_wire_cmd = cmd;
    if (!f->word32) cmd = rot16(cmd);
    if (!(cmd & 0x40000000u)) violation(f, "fixed address mode");
    f->wr = (cmd >> 31) != 0;
    f->fn = (cmd >> 28) & 3u;
    f->addr = (cmd >> 11) & 0x1FFFFu;
    f->len = cmd & 0x7FFu;
    if (f->len == 0) f->len = 2048;
    f->in_txn = true;
    f->tx_total = tx;
    f->rx_total = rx;
    f->tx_done = f->rx_done = 0;
    f->rx_built = f->status_filled = false;
    f->txns++;
    uint32_t w = r4(f->len);
    if ((tx | rx) & 3u) violation(f, "byte counts not multiples of 4 (%u, %u)", tx, rx);
    if (rx < 4) violation(f, "rx_bytes %u below 4", rx);
    if (f->wr) {
        if (tx != w) violation(f, "write tx_bytes %u for length %u", tx, f->len);
        if (rx != 4) violation(f, "write rx_bytes %u", rx);
    } else {
        uint32_t pad = (f->word32 && f->fn == 1) ? f->f0[0x1D] : 0;
        uint32_t want = pad + w + ((f->word32 && f->status_en) ? 4u : 0u);
        if (tx) violation(f, "read with tx bytes");
        if (rx != want) violation(f, "read fn %u len %u: rx_bytes %u, expected %u", f->fn, f->len, rx, want);
    }
    if (f->fn == 0 && f->len > 4) violation(f, "F0 access of %u bytes", f->len);
    if (f->fn == 1) {
        if (f->len > 64) violation(f, "F1 transfer of %u bytes", f->len);
        if (f->len > f->max_f1_len) f->max_f1_len = f->len;
        if (f->addr < 0x10000) {
            if (!(f->addr & 0x8000u)) violation(f, "backplane access without the 32-bit flag");
            if ((f->addr & 0x7FFFu) + f->len > 0x8000u) violation(f, "backplane access crosses a 32 KB window");
            if (f->addr & 3u) violation(f, "unaligned backplane address");
        }
    }
    if (f->fn == 2 && f->wr && !f2_rx_ready(f)) violation(f, "F2 write while F2 RX is not ready");
    if (f->fn == 3) violation(f, "F3 access");
    f->now += f->op_us;
    f->seg_end = f->now + 32.0 / f->sck_mhz;
    f->seg_issued = false;
}

static void seg_start(FakeRadio *f, const void *p, uint32_t bytes) {
    if (!f->in_txn) violation(f, "segment outside a transaction");
    // The command word is no DMA segment: the first segment may be armed while it shifts out.
    if (f->seg_issued && f->now < f->seg_end) violation(f, "segment issued while the previous one is moving");
    f->seg_issued = true;
    if ((uintptr_t)p & 3u) violation(f, "unaligned segment pointer");
    if (bytes == 0 || (bytes & 3u)) violation(f, "segment length %u", bytes);
    f->now += f->op_us;
    double t = bytes * 8.0 / f->sck_mhz + ((f->fn == 2 && bytes >= 64) ? f->f2_busy_us : 0.0);
    if (f->hang_next_seg) {
        t = 1e9;
        f->hang_next_seg = false;
    }
    f->seg_end = (f->seg_end > f->now ? f->seg_end : f->now) + t;
}

static void op_tx(void *ctx, const void *src, uint32_t bytes) {
    FakeRadio *f = ctx;
    seg_start(f, src, bytes);
    if (f->rx_done) violation(f, "tx segment after rx");
    if (f->tx_done + bytes > f->tx_total || f->tx_done + bytes > sizeof f->txbuf) {
        violation(f, "tx segments exceed begin() (%u + %u > %u)", f->tx_done, bytes, f->tx_total);
        return;
    }
    memcpy(f->txbuf + f->tx_done, src, bytes);
    f->tx_done += bytes;
    if (f->tx_done == f->tx_total) process_write(f);
}

static void op_rx(void *ctx, void *dst, uint32_t bytes) {
    FakeRadio *f = ctx;
    seg_start(f, dst, bytes);
    if (f->tx_done != f->tx_total) violation(f, "rx segment before tx complete");
    if (f->rx_done + bytes > f->rx_total || f->rx_done + bytes > sizeof f->rxbuf) {
        violation(f, "rx segments exceed begin() (%u + %u > %u)", f->rx_done, bytes, f->rx_total);
        return;
    }
    if (!f->rx_built) build_rx(f);
    if (!f->status_filled && f->status_pos != 0xFFFFFFFFu && f->rx_done + bytes > f->status_pos) {
        wr32(f->rxbuf + f->status_pos, status_reg(f) | f->force_status);
        f->force_status = 0;
        f->status_filled = true;
    }
    if (dst) memcpy(dst, f->rxbuf + f->rx_done, bytes);
    f->rx_done += bytes;
}

static bool op_busy(void *ctx) {
    FakeRadio *f = ctx;
    f->now += f->spin_us;
    return f->in_txn && f->seg_issued && f->now < f->seg_end;
}

static void op_end(void *ctx) {
    FakeRadio *f = ctx;
    if (!f->in_txn) violation(f, "end outside a transaction");
    if (f->now < f->seg_end) violation(f, "end while a segment is moving");
    if (f->tx_done != f->tx_total || f->rx_done != f->rx_total)
        violation(f, "segments (%u tx, %u rx) do not match begin() (%u, %u)",
                  f->tx_done, f->rx_done, f->tx_total, f->rx_total);
    f->in_txn = false;
    f->now += f->op_us;
    tick(f);
}

static void op_abort(void *ctx) {
    FakeRadio *f = ctx;
    if (f->in_txn) f->aborts++;
    f->in_txn = false;
    f->seg_end = f->now;
    f->now += f->op_us;
}

static bool op_irq_line(void *ctx) {
    FakeRadio *f = ctx;
    if (f->in_txn) violation(f, "irq_line sampled mid-transaction");
    f->now += 0.05;
    tick(f);
    return f->powered && f->word32 && (int_bits(f) & rd16(f->f0 + 6)) != 0;
}

static uint32_t op_now_us(void *ctx) {
    FakeRadio *f = ctx;
    return (uint32_t)f->now;
}

const RadioBusOps fake_ops = {
    .power = op_power, .attach = op_attach, .begin = op_begin, .tx = op_tx, .rx = op_rx,
    .busy = op_busy, .end = op_end, .abort = op_abort, .irq_line = op_irq_line, .now_us = op_now_us,
};

// ---- test helpers ----

void fake_init(FakeRadio *f) {
    memset(f, 0, sizeof *f);
    f->ram = malloc(FAKE_RAM_SIZE);
    f->now = 1000.0;
    f->sck_mhz = 38.4;
    f->op_us = 0.3;
    f->spin_us = 0.1;
    f->bus_ready_us = 8000;
    f->alp_delay_us = 1500;
    f->ht_delay_us = 29000;
    f->f2_delay_us = 35000;
    f->resp_delay_us = 300;
    f->credit_window = 8;
    f->fail_status = -23;
    f->pad_responses = true;
    f->pad_data = true;
    f->startup_junk = true;
    f->corrupt_ram_at = 0xFFFFFFFFu;
    f->bt_ready_us = 289000;
    f->bt_awake_us = 2000;
    f->bt_reset_resp_us = 4000;
    f->bt_resp_us = 500;
    f->bt_ring_base = 0x0006861Cu;
    static const uint8_t mac[6] = { 0x28, 0xCD, 0xC1, 0x0A, 0x1B, 0x2C };
    memcpy(f->mac, mac, 6);
    // As read from a Pico W: 72 characters with the newline, 73 bytes with the NUL.
    f->ver = "wl0: Jan 11 2023 10:28:13 version 7.95.61 (abcd531 CY) FWID 01-7afb0879\n";
    dev_reset(f);
}

void fake_free(FakeRadio *f) {
    q_clear(f);
    bt_reset(f);
    free(f->ram);
    f->ram = NULL;
}

void fake_advance(FakeRadio *f, double us) {
    f->now += us;
    tick(f);
}

void fake_bring_up(FakeRadio *f) {
    op_power(f, true);
    op_attach(f);
    fake_advance(f, f->bus_ready_us + 1.0);
}

void fake_queue_raw(FakeRadio *f, const uint8_t *frame, uint16_t len) { q_push(f, frame, len, f->now); }

static void queue_event_at(FakeRadio *f, uint32_t type, uint16_t datalen, uint32_t status, uint32_t reason,
                           uint16_t flags, const uint8_t *data, double ready) {
    uint16_t len = (uint16_t)(12u + 4u + 72u + datalen);
    uint8_t *b = calloc(1, len);
    put_sdpcm(f, b, len, 1, 12);
    uint8_t *bdc = b + 12, *e = b + 16;
    bdc[0] = 0x20;
    memset(e, 0xFF, 6);
    memcpy(e + 6, f->mac, 6);
    e[12] = 0x88; e[13] = 0x6C;
    wb16(e + 14, 0x8001);
    wb16(e + 16, 72u - 14u + datalen);
    e[19] = 0x00; e[20] = 0x10; e[21] = 0x18;
    wb16(e + 22, 1);
    wb16(e + 24, 2);
    wb16(e + 26, flags);
    wb32(e + 28, type);
    wb32(e + 32, status);
    wb32(e + 36, reason);
    wb32(e + 44, datalen);
    memcpy(e + 48, f->mac, 6);
    memcpy(e + 54, "wl0", 3);
    e[70] = e[71] = f->ev_if;
    if (memcmp(f->ev_addr, "\0\0\0\0\0", 6)) memcpy(e + 48, f->ev_addr, 6);
    for (uint16_t i = 0; i < datalen; i++) e[72 + i] = data ? data[i] : (uint8_t)i;
    q_push(f, b, len, ready);
    free(b);
    f->events_sent++;
}

static void queue_event(FakeRadio *f, uint32_t type, uint16_t datalen, uint32_t status, uint32_t reason,
                        uint16_t flags) {
    queue_event_at(f, type, datalen, status, reason, flags, NULL, f->now);
}

// One escan result (research_wifi.md 1.6): 12-byte escan header, 128-byte wl_bss_info, IEs.
static void queue_scan_result(FakeRadio *f, const FakeBss *b, uint16_t sync, double ready) {
    uint16_t n = (uint16_t)(12u + 128u + b->ie_len);
    uint8_t *d = calloc(1, n);
    wr32(d, n);
    wr32(d + 4, 109);
    wr16(d + 8, sync);
    wr16(d + 10, 1);
    uint8_t *x = d + 12;
    wr32(x, 109);
    wr32(x + 4, 128u + b->ie_len);
    memcpy(x + 8, b->bssid, 6);
    wr16(x + 14, 100);
    wr16(x + 16, b->cap);
    x[18] = b->ssid_len;
    memcpy(x + 19, b->ssid, b->ssid_len);
    wr16(x + 72, 0x1000u | b->chan);
    wr16(x + 78, (uint16_t)b->rssi);
    x[88] = b->chan;
    wr16(x + 116, 128);
    wr32(x + 120, b->ie_len);
    memcpy(x + 128, b->ies, b->ie_len);
    queue_event_at(f, 69, n, 8, 0, 0, d, ready);
    free(d);
}

// escan SET: every BSS twice (a beacon and a probe response), then the final event.
static void escan_answer(FakeRadio *f, const uint8_t *v, uint32_t vlen) {
    f->escans++;
    uint16_t sync = vlen >= 8 ? (uint16_t)rd16(v + 6) : 0;
    f->escan_ssid_len = vlen >= 12 ? rd32(v + 8) : 0;
    double t = f->now + f->resp_delay_us + 1000.0;
    for (int r = 0; r < 2; r++)
        for (int i = 0; i < f->nbss; i++, t += 200.0) {
            const FakeBss *b = &f->bss[i];
            if (f->escan_ssid_len && (b->ssid_len != f->escan_ssid_len || memcmp(b->ssid, v + 12, b->ssid_len)))
                continue;
            queue_scan_result(f, b, sync, t);
        }
    uint8_t fin[12] = { 0 };
    wr32(fin, 12);
    wr16(fin + 8, sync);
    if (!f->escan_no_final) queue_event_at(f, 69, 12, f->escan_final_status, 0, 0, fin, t + f->escan_ms * 1000.0);
}

void fake_scan_add(FakeRadio *f, const char *ssid, const uint8_t bssid[6], uint8_t chan, int16_t rssi,
                   uint16_t cap, const uint8_t *ies, uint16_t ie_len) {
    if (f->nbss >= FAKE_BSS_MAX || ie_len > FAKE_IE_MAX) return;
    FakeBss *b = &f->bss[f->nbss++];
    memset(b, 0, sizeof *b);
    b->ssid_len = (uint8_t)strlen(ssid);
    memcpy(b->ssid, ssid, b->ssid_len);
    memcpy(b->bssid, bssid, 6);
    b->chan = chan;
    b->rssi = rssi;
    b->cap = cap;
    memcpy(b->ies, ies, ie_len);
    b->ie_len = ie_len;
}

void fake_queue_event(FakeRadio *f, uint32_t type, uint16_t datalen) { queue_event(f, type, datalen, 0, 0, 1); }
void fake_queue_event_ex(FakeRadio *f, uint32_t type, uint32_t status, uint32_t reason, uint16_t flags) {
    queue_event(f, type, 0, status, reason, flags);
}

void fake_queue_data(FakeRadio *f, uint16_t payload) {
    uint16_t len = (uint16_t)(12u + 2u + 4u + payload);
    uint8_t *b = calloc(1, len);
    put_sdpcm(f, b, len, 2, 14);
    b[14] = 0x20;
    q_push(f, b, len, f->now);
    free(b);
}

void fake_queue_zero_len(FakeRadio *f) { f->zero_len_pending = true; }

void fake_queue_eth(FakeRadio *f, const uint8_t *eth, uint16_t n) {
    // Like the radio, a frame under 256 bytes arrives with its SDPCM header padded to 256.
    uint16_t hl = 14;
    if (f->pad_data && 18u + n < 256u) hl = (uint16_t)(256u - 4u - n);
    uint16_t len = (uint16_t)(hl + 4u + n);
    uint8_t *b = calloc(1, len);
    put_sdpcm(f, b, len, 2, (uint8_t)hl);
    b[hl] = 0x20;
    memcpy(b + hl + 4, eth, n);
    q_push(f, b, len, f->now);
    free(b);
}

int fake_queue_len(const FakeRadio *f) {
    int n = 0;
    for (const FakeFrame *q = f->q; q; q = q->next) n++;
    return n;
}

int fake_find_ioctl(const FakeRadio *f, uint32_t cmd, const char *name) {
    for (int i = 0; i < f->nlog; i++)
        if (f->log[i].cmd == cmd && (!name || strcmp(f->log[i].name, name) == 0)) return i;
    return -1;
}

void fake_bt_force_ready(FakeRadio *f) {
    f->bt_woken = f->bt_fw_ready = true;
    f->bt_ready_t = f->now - f->bt_awake_us;
}

void fake_bt_queue(FakeRadio *f, uint8_t type, const uint8_t *p, uint16_t n) {
    uint8_t *b = malloc((size_t)n + 1u);
    b[0] = type;
    memcpy(b + 1, p, n);
    list_push(&f->bq, b, (uint16_t)(n + 1u), f->now);
    free(b);
}

void fake_bt_kick(FakeRadio *f) { bt_h2b(f); }

const FakeBtRec *fake_bt_h2b(const FakeRadio *f, uint32_t i) { return &f->bt_h2b[i % FAKE_BT_LOG]; }
