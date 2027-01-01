/*
 * bt_ctl.c: Bluetooth controller bring-up and HCI service on the shared bus (SDK-free).
 * Sequence: research_bus.md 6.2 to 6.4; init script: bt_hci.c.
 */
#include "bt_ctl.h"
#include "bt_le.h"
#include "bt_prof.h"
#include "radio_ram.h"

#include <string.h>

#define SLICE_US          60u
#define PATCH_BASE        0x19000000u
#define BT_PWRUP_WAKE_REG 0x19640894u
#define BT_PWRUP_WAKE     3u
#define F0_INT_ENABLE_BT  (0x00BEu | RADIO_F0_INT_F1)
#define WAKE_WAIT_US      2000u
#define FW_SETTLE_US      150000u   // SDK settle before the first poll; ready came at 289 ms on hardware
#define FW_TIMEOUT_US     600000u   // from the end of the patch download
#define AWAKE_TIMEOUT_US  300000u
#define MIN_POLLS         10u         // a wait only times out after this many real polls
#define RX_POLL_US        500u        // ring check cadence while a command or credit is owed
#define RX_SAFETY_US      5000u       // link mode, connected: bounds a missed ring interrupt
#define RX_BACKSTOP_US    10000u      // ring check cadence otherwise, IRQ or not
#define RX_STREAM_US      20000u      // AVDTP streaming, records announced: bounds a missed ring interrupt
#define LEASE_TIMEOUT_US  2000u       // a leased read is one DMA run of about 36 us; past this it hung

enum { U_MORE = 0, U_WAIT };

static uint32_t now_of(const RadioBus *b) { return b->ops->now_us(b->ctx); }
static bool after(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

void bt_ctl_init(BtCtl *c, const uint8_t *patch, uint32_t patch_len) {
    memset(c, 0, sizeof *c);
    c->patch = patch;
    c->patch_len = patch_len;
}

static void go(BtCtl *c, uint8_t step, uint32_t now) {
    c->step = step;
    c->sub = 0;
    c->polls = 0;
    c->t_step_us = now;
}

static void fail(BtCtl *c, uint8_t err, uint16_t detail) {
    c->error = err;
    c->error_step = c->step;
    c->error_detail = detail;
    c->state = BT_STATE_ERROR;
}

static bool bus_fail(BtCtl *c, int r) {
    if (r >= 0) return false;
    fail(c, BT_E_BUS, (uint16_t)((c->sub << 8) | (uint8_t)-r));
    return true;
}

void bt_ctl_start(BtCtl *c, uint32_t now) {
    c->boots++;
    c->state = BT_STATE_BOOTING;
    c->t0_us = now;
    c->rx_pending = c->rx_announced = false;
    c->rehci = false;   // a full bring-up resets the controller anyway
    BT_DIAG(c->patch_ms = c->start_ms = c->fw_ready_ms = c->hci_ms = 0;)
    bt_hci_start(&c->hci, (const uint8_t[6]){ 0 });   // no stale controller facts while booting
    c->hci.state = BT_HCI_IDLE;
    BT_DIAG(c->total_ms = 0;)
    go(c, BT_STEP_CHECK, now);
}

void bt_ctl_stop(BtCtl *c) {
    c->state = BT_STATE_OFF;
    c->step = BT_STEP_NONE;
}

// ---- patch (research_bus.md 6.2) ----

static uint32_t rd_be16(const uint8_t *p) { return ((uint32_t)p[0] << 8) | p[1]; }

// Moves the cursor to the next data byte, taking type 4 records on the way.
// Returns 1 at data, 0 at the terminating record, -1 on a malformed patch.
static int patch_seek(BtCtl *c) {
    const uint8_t *pt = c->patch;
    for (;;) {
        uint32_t off = c->patch_off;
        if (off + 4u > c->patch_len) return -1;
        uint8_t cnt = pt[off], type = pt[off + 3];
        if (cnt == 0) return 0;
        if (off + 4u + cnt > c->patch_len) return -1;
        if (type == 4 && cnt >= 2) {
            c->upper = (uint16_t)rd_be16(pt + off + 4);
        } else if (type != 0) {
            return -1;
        } else if (c->rec_done < cnt) {
            return 1;
        }
        c->patch_off = (uint16_t)(off + 4u + cnt);
        c->rec_done = 0;
    }
}

static uint32_t patch_addr(const BtCtl *c) {
    const uint8_t *r = c->patch + c->patch_off;
    return PATCH_BASE + ((uint32_t)c->upper << 16) + rd_be16(r + 1) + c->rec_done;
}

// Validates the whole patch and leaves the cursor on the first record.
static bool patch_check(BtCtl *c) {
    if (!c->patch || c->patch_len < 3) return false;
    uint32_t vlen = c->patch[0];
    if (vlen == 0 || 1u + vlen + 1u > c->patch_len || c->patch[vlen] != 0) return false;
    uint16_t first = (uint16_t)(1u + vlen + 1u);
    c->patch_off = first;
    c->rec_done = 0;
    int r;
    while ((r = patch_seek(c)) == 1) c->rec_done = c->patch[c->patch_off];
    c->patch_off = first;
    c->rec_done = 0;
    c->upper = 0;
    return r == 0;
}

// One write of at most 64 bytes: a contiguous run of record bytes, 4-byte aligned in start
// and length by merging the neighbouring chip bytes (read-modify-write), never crossing 4 KB.
static int patch_unit(BtCtl *c, uint8_t *buf, RadioBus *b, bool *done) {
    int r = patch_seek(c);
    if (r <= 0) {
        *done = r == 0;
        return r == 0 ? RADIO_OK : RADIO_ERR_FRAME;
    }
    uint32_t a = patch_addr(c), base = a & ~3u, n = a & 3u;
    uint32_t lim = 0x1000u - (base & 0xFFFu);
    if (lim > RADIO_F1_MAX) lim = RADIO_F1_MAX;
    if (n) {
        r = radio_bp_read(b, base, buf, 4);
        if (r < 0) return r;
    }
    uint32_t expect = a;
    while (n < lim) {
        r = patch_seek(c);
        if (r < 0) return RADIO_ERR_FRAME;
        if (r == 0 || patch_addr(c) != expect) break;
        uint32_t cnt = c->patch[c->patch_off], take = cnt - c->rec_done;
        if (take > lim - n) take = lim - n;
        memcpy(buf + n, c->patch + c->patch_off + 4u + c->rec_done, take);
        n += take;
        expect += take;
        c->rec_done = (uint8_t)(c->rec_done + take);
    }
    if (n & 3u) {
        uint32_t w = 0;
        r = radio_bp_read32(b, base + (n & ~3u), &w);
        if (r < 0) return r;
        memcpy(buf + n, (const uint8_t *)&w + (n & 3u), 4u - (n & 3u));
        n = (n + 3u) & ~3u;
    }
    *done = false;
    return radio_bp_write(b, base, buf, n);
}

// ---- HCI over the ring ----

// Link keys never reach a capture: blanked in place, after the packet was sent or handled.
static void snoop(BtCtl *c, uint8_t dir, uint8_t type, uint8_t *p, uint16_t n, uint32_t now) {
    if (!c->snoop) return;
    if (type == BT_PKT_CMD && n >= 25 && p[0] == 0x0B && p[1] == 0x04) memset(p + 9, 0, 16);
    if (type == BT_PKT_EVT && n >= 24 && p[0] == 0x18) memset(p + 8, 0, 16);
    BTP(uint32_t btp_t = time_us_32();)
    c->snoop(dir, type, p, n, now);
    BTP(btp_add(BTP_SNOOP, time_us_32() - btp_t);)
}

// Receives and dispatches at most one packet. Returns a bus error or 0/1 packets.
static int rx_unit(BtCtl *c, RadioSvc *svc, uint32_t now) {
    RadioBus *b = svc->bus;
    int r;
    if (svc->bt_irq) {
        uint32_t v = 0;
        svc->bt_irq = false;
        BT_DIAG(c->irq_wakes++;)
        r = radio_bp_read32(b, BT_REG_SDIO_INT, &v);
        if (r >= 0 && (v & BT_SDIO_INT_FC)) r = radio_bp_write32(b, BT_REG_SDIO_INT, BT_SDIO_INT_FC);
        if (r < 0) return r;
    }
    uint8_t type = 0;
    uint16_t n = 0;
    r = bt_ring_recv(&c->ring, b, radio_pkt, RADIO_PKT_BYTES, &type, &n);
    c->rx_pending = r == 1;
    c->next_check_us = now + (c->hci.waiting ? RX_POLL_US : RX_BACKSTOP_US);
    if (r != 1) return r;
    uint8_t *p = radio_pkt + BT_RING_REC_HDR;
    snoop(c, 1, type, p, n, now);
    if (type == BT_PKT_EVT) bt_hci_event(&c->hci, p, n);
    return 1;
}

static int hci_unit(BtCtl *c, RadioSvc *svc, uint32_t now) {
    RadioBus *b = svc->bus;
    BtHci *h = &c->hci;
    uint16_t n = bt_hci_next(h, radio_pkt + BT_RING_REC_HDR);
    if (n) {
        int r = bt_ring_send(&c->ring, b, BT_PKT_CMD, radio_pkt + BT_RING_REC_HDR, n, radio_pkt);
        if (r == RADIO_ERR_BUSY) return U_WAIT;
        if (r < 0) {
            if (r == RADIO_ERR_FRAME) fail(c, BT_E_RING, c->ring.faults);
            else bus_fail(c, r);
            return U_WAIT;
        }
        snoop(c, 0, BT_PKT_CMD, radio_pkt + BT_RING_REC_HDR, n, now);
        bt_hci_sent(h);
        c->deadline_us = now + BT_HCI_TIMEOUT_US;
        c->polls = 0;
        c->next_check_us = now + RX_POLL_US / 4u;
        return U_MORE;
    }
    if (!h->waiting) return U_WAIT;
    if (!svc->bt_irq && !c->rx_pending && !after(now, c->next_check_us)) return U_WAIT;
    int r = rx_unit(c, svc, now);
    c->polls++;
    if (r < 0) {
        if (r == RADIO_ERR_FRAME) fail(c, BT_E_RING, c->ring.faults);
        else bus_fail(c, r);
        return U_WAIT;
    }
    if (h->waiting && after(now, c->deadline_us) && c->polls >= MIN_POLLS)
        fail(c, BT_E_HCI_TIMEOUT, h->opcode);
    return r == 1 ? U_MORE : U_WAIT;
}

// ---- link mode: chunked ring I/O for the host in the lease ----

static uint32_t round4(uint32_t n) { return (n + 3u) & ~3u; }

static int RADIO_HOT_RAM(ack_irq)(BtCtl *c, RadioSvc *svc) {
    if (!svc->bt_irq) return 0;
    svc->bt_irq = false;
    (void)c;
    BT_DIAG(c->irq_wakes++;)
    // No read first: bit 5 is write-1-to-clear and the other bits ignore the write (measured on the chip).
    int r = radio_bp_write32(svc->bus, BT_REG_SDIO_INT, BT_SDIO_INT_FC);
    BTP(bt_prof.b[BTP_RX_IRQ].calls++;)
    return r < 0 ? r : 1;
}

// Link mode ring check interval without an interrupt (current_architecture.md "Bluetooth ring
// interrupt gate"): short while the controller owes a reply, else the missed-interrupt bound.
static inline uint32_t rx_gap(const BtCtl *c, const BtLink *l) {
#ifdef DSPI_BT_DUO
    const BtDuo *d = l->duo;
    if (bt_duo_owes(d)) return RX_POLL_US;
    if (c->rx_announced && bt_duo_streaming(d)) return RX_STREAM_US;
    return bt_duo_linked(d) ? RX_SAFETY_US : RX_BACKSTOP_US;
#else
    const BtHost *h = l->host;
    if (h->waiting || !h->cmd_credits || (h->aclq_len && !h->acl_credits)) return RX_POLL_US;
    if (c->rx_announced && h->av.state == BT_AV_STREAMING) return RX_STREAM_US;
    return h->connected || h->le_conn ? RX_SAFETY_US : RX_BACKSTOP_US;
#endif
}

// The link's host side: one host, or with DSPI_BT_DUO the splitter in front of two (bt_duo.h).
#ifdef DSPI_BT_DUO
#define LINK_TX(l, out, cap, type)      bt_duo_tx((l)->duo, out, cap, type)
#define LINK_RX(l, type, p, n, now)     bt_duo_rx((l)->duo, type, p, n, now)
#else
#define LINK_TX(l, out, cap, type)      bt_host_tx((l)->host, out, cap, type)
#define LINK_RX(l, type, p, n, now)     bt_host_rx((l)->host, type, p, n, now)
#endif

// The host restarts after each controller READY.
static RADIO_COLD void link_restart(BtCtl *c, BtLink *l) {
#ifdef DSPI_BT_DUO
    bt_duo_start(l->duo, l->scan, c->hci.info.acl_len, c->hci.info.acl_num, c->hci.info.le_len, c->hci.info.le_num);
#else
    bt_host_init(l->host, &l->host->ops, l->scan, c->hci.info.acl_len, c->hci.info.acl_num);
    bt_le_init(l->host, c->hci.info.le_len, c->hci.info.le_num);
#endif
    l->readies = c->readies;
    l->rx_len = l->tx_total = 0;
    l->rx_stage = l->tx_stage = 0;
}

#define LINK_TX_PASS 2   // link_tx(): no send step this pass, so the receive side runs

// The send side of link_unit(): builds a host packet when one is due, then room, write, publish.
static RADIO_COLD int link_tx(BtCtl *c, RadioSvc *svc, uint32_t now, bool due) {
    BtLink *l = c->link;
    RadioBus *b = svc->bus;
    int r;
    if (!l->tx_total && due) {
        uint8_t type = 0;
        BTP(uint32_t btp_t = time_us_32();)
        uint16_t n = LINK_TX(l, l->tx + BT_RING_REC_HDR, BT_LINK_TX - BT_RING_REC_HDR, &type);
        BTP(btp_add(BTP_HOST_TX, time_us_32() - btp_t);)
        if (n) {
            l->tx[0] = (uint8_t)n;
            l->tx[1] = (uint8_t)(n >> 8);
            l->tx[2] = 0;
            l->tx[3] = type;
            memset(l->tx + BT_RING_REC_HDR + n, 0, round4(n) - n);
            l->tx_total = BT_RING_REC_HDR + round4(n);
            l->tx_done = 0;
            l->tx_stage = LINK_TX_ROOM;
        }
    }
    if (!l->tx_total) return LINK_TX_PASS;
    if (l->tx_stage == LINK_TX_ROOM) {
        r = bt_ring_tx_room(&c->ring, b, l->tx_total);
        if (r < 0) return r;
        if (r > 0) {
            l->tx_stage = LINK_TX_WRITE;
            return 1;
        }
        return LINK_TX_PASS;   // full: the controller drains it; receive meanwhile
    }
    if (l->tx_stage == LINK_TX_WRITE) {
        uint32_t k = l->tx_total - l->tx_done < BT_LINK_CHUNK ? l->tx_total - l->tx_done : BT_LINK_CHUNK;
        r = bt_ring_tx_part(&c->ring, b, l->tx_done, l->tx + l->tx_done, k);
        if (r < 0) return r;
        l->chunks++;
        l->tx_done += k;
        if (l->tx_done == l->tx_total) l->tx_stage = LINK_TX_PUBLISH;
        return 1;
    }
    r = bt_ring_tx_publish(&c->ring, b, l->tx_total);
    if (r < 0) return r;
    // A reply may follow: the next ring check comes within RX_POLL_US, interrupt or not.
    if ((int32_t)(c->next_check_us - (now + RX_POLL_US)) > 0) c->next_check_us = now + RX_POLL_US;
    l->tx_recs++;
    uint16_t n = (uint16_t)(l->tx[0] | (l->tx[1] << 8));
    snoop(c, 0, l->tx[3], l->tx + BT_RING_REC_HDR, n, now);
    l->tx_total = 0;
    l->tx_stage = LINK_TX_ROOM;
    return 1;
}

// A whole received record goes to the host (HCI, L2CAP, AVDTP, the media store).
static RADIO_COLD void link_dispatch(BtCtl *c, BtLink *l, uint32_t now) {
    uint16_t n = (uint16_t)l->rx_len;
    l->rx_len = 0;
    l->rx_stage = LINK_RX_READ;
    l->rx_recs++;
    BTP(uint32_t btp_t = time_us_32();)
    LINK_RX(l, l->rx_type, l->rx + BT_RING_REC_HDR, n, now);
    BTP(btp_add(BTP_HOST_RX, time_us_32() - btp_t);)
    snoop(c, 1, l->rx_type, l->rx + BT_RING_REC_HDR, n, now);
}

// The whole record is in: release it next. The first read can bring a short record whole.
static inline __attribute__((always_inline)) bool rx_done(BtLink *l) {
    if (l->rx_got < BT_RING_REC_HDR + round4(l->rx_len)) return false;
    l->rx_stage = LINK_RX_SKIP;
    l->chunks += (round4(l->rx_len) + BT_LINK_CHUNK - 1u) / BT_LINK_CHUNK;   // as many as 128 B steps once moved
    return true;
}

#define LINK_READ_ON 2   // link_head(): the record continues past the first read

// The header came with the first read: checked against what is published, then the record is read on or
// released. Once a record, so flash, as dispatch.
static RADIO_COLD int link_head(BtCtl *c, BtLink *l, RadioBus *b) {
    uint32_t len = (uint32_t)l->rx[0] | ((uint32_t)l->rx[1] << 8) | ((uint32_t)l->rx[2] << 16);
    l->rx_stage = LINK_RX_READ;
    int r = bt_ring_rx_head(&c->ring, b, len);
    if (r != 1) return r;
    if (BT_RING_REC_HDR + round4(len) > BT_LINK_REC || len == 0) {
        l->rx_drops++;
        return bt_ring_rx_skip(&c->ring, b, len);
    }
    l->rx_type = l->rx[3];
    l->rx_len = len;
    return rx_done(l) ? 1 : LINK_READ_ON;
}

// At most one chunk of bus work per call: a write, a read, or a look at the receive ring. The
// receive steps run from RAM; restart, send and dispatch are flash helpers.
static int RADIO_HOT_RAM(link_unit)(BtCtl *c, RadioSvc *svc, uint32_t now) {
    BtLink *l = c->link;
    RadioBus *b = svc->bus;
    int r;
    if (l->readies != c->readies) link_restart(c, l);
    if (l->tx_total || BT_LINK_DUE(l)) {
        r = link_tx(c, svc, now, !l->tx_total);
        if (r != LINK_TX_PASS) return r;
    }
    if (l->rx_len && l->rx_stage == LINK_RX_SKIP) {
        r = bt_ring_rx_skip(&c->ring, b, l->rx_len);
        if (r < 0) return r;
        l->rx_stage = LINK_RX_DISPATCH;
        // Records published after the last index read raise the ring interrupt, so no re-read.
        c->rx_pending = c->ring.b2h_in != c->ring.b2h_out;
        return 1;
    }
    if (l->rx_len && l->rx_stage == LINK_RX_DISPATCH) {
        link_dispatch(c, l, now);
        return 1;
    }
    if (!l->rx_len && l->rx_stage != LINK_RX_HEAD) {
        r = ack_irq(c, svc);
        if (r < 0) return r;
        if (!r && !c->rx_pending && (int32_t)(now - c->next_check_us) < 0) return 0;
        if (r > 0) {   // the interrupt acknowledged: the ring check is next pass's work
            c->rx_pending = true;
            return 1;
        }
        bool owed = c->rx_pending;
        BTP(uint32_t btp_t = time_us_32(); uint32_t btp_gap = rx_gap(c, l);)
        r = bt_ring_rx_avail(&c->ring, b);
        BTP(if (!owed) btp_add(BTP_RX_SAFE, time_us_32() - btp_t);)
        BTP(if (!owed && r == 1) bt_prof.b[BTP_RX_SAFE_HIT].calls++;)
        BTP(if (owed && r == 0) btp_add(BTP_RX_IRQ_EMPTY, now - c->next_check_us + btp_gap);)
        // A record the safety check found first drops the stream interval until an interrupt announces one.
        if (r == 1) c->rx_announced = owed;
        c->rx_pending = r == 1;
        c->next_check_us = now + rx_gap(c, l);
        if (r != 1) return r;
        l->rx_got = 0;
        l->rx_stage = LINK_RX_HEAD;
    } else if (!l->rx_len && l->rx_got) {
        r = link_head(c, l, b);
        if (r != LINK_READ_ON) return r;
    }
    uint32_t end = l->rx_len ? BT_RING_REC_HDR + round4(l->rx_len) : bt_ring_used(c->ring.b2h_in, c->ring.b2h_out);
    r = bt_ring_rx_part_start(&c->ring, b, l->rx_got, c->xfer, end - l->rx_got);
    if (r < 0) return r;
    BTP(bt_prof.b[BTP_XFER_START].calls++;)
    c->xfer_n = (uint32_t)r;
    return 1;
}

void RADIO_HOT_RAM(bt_ctl_collect)(BtCtl *c, RadioBus *b) {
    BtLink *l = c->link;
    // Only link mode leases the bus. A controller that left READY drops the read.
    bool live = l && c->state == BT_STATE_READY;
    int r = radio_bus_lease_collect(b, RADIO_LEASE_BT, live ? LEASE_TIMEOUT_US : 0u);
    if (r == RADIO_PENDING || !live) return;
    if (r < 0) {   // the next pass reads the same bytes again
        c->bus_errors++;
        return;
    }
    uint32_t n = c->xfer_n / 4u, got = l->rx_got;
    const uint32_t *src = c->xfer + RADIO_F1_PAD_BYTES / 4u;
    uint32_t *dst = (uint32_t *)(void *)(l->rx + got);
    for (uint32_t i = 0; i < n; i++) dst[i] = src[i];
    l->rx_got = got + 4u * n;
    if (l->rx_len) rx_done(l);
}

void bt_ctl_attach(BtCtl *c, BtLink *l) {
    l->readies = (uint16_t)(c->readies - 1u);   // the host starts at the next READY pass
    l->rx_len = l->tx_total = 0;
    l->rx_stage = l->tx_stage = 0;
    c->link = l;
}

// Drops a leased read first: the link's memory is reused as soon as this returns.
void bt_ctl_detach(BtCtl *c, RadioBus *b) {
    if (!c->link) return;
    if (b->lease == RADIO_LEASE_BT) radio_bus_lease_collect(b, RADIO_LEASE_BT, 0);
    c->link = NULL;
    if (c->state == BT_STATE_READY) c->rehci = true;
}

// ---- bring-up ----

static bool wait_poll(BtCtl *c, uint32_t now, uint32_t period_us) {
    if (!after(now, c->t_step_us + period_us)) return false;
    c->t_step_us = now;
    c->polls++;
    return true;
}

static void go_ready(BtCtl *c, uint32_t now, uint32_t boot_ms) {
    c->state = BT_STATE_READY;
    c->step = BT_STEP_READY;
    c->readies++;
#ifdef DSPI_RADIO_BENCH
    uint32_t ms = (now - c->t0_us) / 1000u;
    c->start_ms = (uint16_t)(ms > 0xFFFFu ? 0xFFFFu : ms);
    if (c->start_ms > c->start_ms_worst) c->start_ms_worst = c->start_ms;
    c->total_ms = boot_ms + ms;
#else
    (void)boot_ms;
#endif
    c->next_check_us = now;
}

static int boot_unit(BtCtl *c, RadioSvc *svc, const uint8_t mac[6], uint32_t boot_ms, uint32_t now) {
    RadioBus *b = svc->bus;
    uint32_t v = 0;
    bool done = false;
    int r;
    switch (c->step) {
    case BT_STEP_CHECK:
        if (!c->patch || !c->patch_len) {
            fail(c, BT_E_NO_PATCH, 0);
            return U_WAIT;
        }
        if (!patch_check(c)) {
            fail(c, BT_E_PATCH_FORMAT, 0);
            return U_WAIT;
        }
        go(c, BT_STEP_IRQ, now);
        return U_MORE;

    case BT_STEP_IRQ:
        // Host mask down to the Bluetooth bit alone: with the Wi-Fi mailbox bits (0xF0) left
        // in, the F1 interrupt stays asserted and the line never drops.
        if (c->sub == 0) r = radio_bp_write32(b, BT_REG_SDIO_INTMASK, BT_SDIO_INT_FC);
        else r = radio_reg_write(b, RADIO_FN_BUS, RADIO_F0_INT_ENABLE, 2, F0_INT_ENABLE_BT);
        if (bus_fail(c, r)) return U_WAIT;
        if (++c->sub < 2) return U_MORE;
        go(c, BT_STEP_WAKE, now);
        return U_MORE;

    case BT_STEP_WAKE:
        if (c->sub == 0) {
            if (bus_fail(c, radio_bp_write32(b, BT_PWRUP_WAKE_REG, BT_PWRUP_WAKE))) return U_WAIT;
            c->sub = 1;
            c->t_step_us = now;
            return U_WAIT;
        }
        if (!after(now, c->t_step_us + WAKE_WAIT_US)) return U_WAIT;
        go(c, BT_STEP_PATCH, now);
        return U_MORE;

    case BT_STEP_PATCH:
        r = patch_unit(c, radio_pkt, b, &done);
        if (r == RADIO_ERR_FRAME) {
            fail(c, BT_E_PATCH_FORMAT, c->patch_off);
            return U_WAIT;
        }
        if (bus_fail(c, r)) return U_WAIT;
        if (done) {
            BT_DIAG(uint32_t ms = (now - c->t_step_us) / 1000u;)
            BT_DIAG(c->patch_ms = (uint16_t)(ms > 0xFFFFu ? 0xFFFFu : ms);)
            go(c, BT_STEP_FW_READY, now);
            c->deadline_us = now + FW_TIMEOUT_US;
            c->t_step_us = now + FW_SETTLE_US - 1000u;
        }
        return U_MORE;

    case BT_STEP_FW_READY:
        if (!wait_poll(c, now, 1000u)) return U_WAIT;
        if (bus_fail(c, radio_bp_read32(b, BT_REG_CTRL, &v))) return U_WAIT;
        if (v & BT_CTRL_FW_READY) {
            BT_DIAG(c->fw_ready_ms = (uint16_t)((now - c->deadline_us + FW_TIMEOUT_US) / 1000u);)
            go(c, BT_STEP_RING, now);
            return U_MORE;
        }
        if (after(now, c->deadline_us) && c->polls >= MIN_POLLS) fail(c, BT_E_FW_TIMEOUT, (uint16_t)(v >> 16));
        return U_WAIT;

    case BT_STEP_RING:
        if (c->sub == 0) {
            if (bus_fail(c, radio_bp_read32(b, BT_REG_RING_BASE, &v))) return U_WAIT;
            if (v == 0 || (v & 3u)) {
                fail(c, BT_E_NO_RING, (uint16_t)v);
                return U_WAIT;
            }
            c->ring.base = v;
            c->sub = 1;
            return U_MORE;
        }
        if (bus_fail(c, bt_ring_reset(&c->ring, b, c->ring.base))) return U_WAIT;
        go(c, BT_STEP_AWAKE, now - 1000u);
        c->deadline_us = now + AWAKE_TIMEOUT_US;
        return U_MORE;

    case BT_STEP_AWAKE:
        if (!wait_poll(c, now, 1000u)) return U_WAIT;
        if (bus_fail(c, radio_bp_read32(b, BT_REG_CTRL, &v))) return U_WAIT;
        if (v & BT_CTRL_AWAKE) {
            go(c, BT_STEP_HOST_READY, now);
            return U_MORE;
        }
        if (after(now, c->deadline_us) && c->polls >= MIN_POLLS) fail(c, BT_E_AWAKE_TIMEOUT, (uint16_t)v);
        return U_WAIT;

    case BT_STEP_HOST_READY:
        // SDK order: software ready, one doorbell, then wake held for every later access.
        if (c->sub == 0) r = bt_ring_host_ctrl(&c->ring, b, BT_HOST_SW_READY, 0);
        else if (c->sub == 1) r = bt_ring_doorbell(&c->ring, b);
        else r = bt_ring_host_ctrl(&c->ring, b, BT_HOST_WAKE, 0);
        if (bus_fail(c, r)) return U_WAIT;
        if (++c->sub < 3) return U_MORE;
        go(c, BT_STEP_HCI, now);
        bt_hci_start(&c->hci, mac);
        return U_MORE;

    case BT_STEP_HCI:
        r = hci_unit(c, svc, now);
        if (c->state != BT_STATE_BOOTING) return U_WAIT;
        if (c->hci.state == BT_HCI_FAILED) {
            fail(c, BT_E_HCI, (uint16_t)((c->hci.error << 8) | c->hci.hci_status));
            return U_WAIT;
        }
        if (c->hci.state == BT_HCI_READY) {
            BT_DIAG(c->hci_ms = (uint16_t)((now - c->t_step_us) / 1000u);)
            go_ready(c, now, boot_ms);
            return U_WAIT;
        }
        return r;

    default:
        return U_WAIT;
    }
}

// Restart of the HCI engine, the Phase 1 receive drain and bring-up: everything but link mode.
// False when the drain had nothing to do (that call is not timed).
static RADIO_COLD bool poll_cold(BtCtl *c, RadioSvc *svc, const uint8_t mac[6], uint32_t boot_ms, uint32_t t0) {
    RadioBus *b = svc->bus;
    if (c->state == BT_STATE_READY && c->rehci) {
        c->rehci = false;
        c->state = BT_STATE_BOOTING;
        go(c, BT_STEP_HCI, t0);
        bt_hci_start(&c->hci, mac);
        c->next_check_us = t0;
    } else if (c->state == BT_STATE_READY) {
        // Steady state: drain what the controller sends. Nothing is sent in Phase 1.
        if (!svc->bt_irq && !c->rx_pending && !after(t0, c->next_check_us)) return false;
        BT_DIAG(c->slices++;)
        int r = rx_unit(c, svc, t0);
        if (r < 0 && r != RADIO_ERR_FRAME) c->bus_errors++;
    } else {
        BT_DIAG(c->slices++;)
        uint32_t t = t0, unit = 0;
        for (;;) {
            int u = boot_unit(c, svc, mac, boot_ms, t);
            uint32_t n = now_of(b);
            if (c->state != BT_STATE_BOOTING || u == U_WAIT) break;
            // The next unit must fit the slice, judged by the longest unit run in it so far.
            if (n - t > unit) unit = n - t;
            if (n - t0 + unit >= SLICE_US) break;
            t = n;
        }
    }
    return true;
}

// The gate and link mode run from RAM: they are on every radio pass while Bluetooth plays.
void RADIO_HOT_RAM(bt_ctl_poll)(BtCtl *c, RadioSvc *svc, const uint8_t mac[6], uint32_t boot_ms) {
    RadioBus *b = svc->bus;
    if (c->state != BT_STATE_BOOTING && c->state != BT_STATE_READY) return;
    if (svc->quiesced || svc->rx_phase != RADIO_RX_IDLE || b->state != RADIO_BUS_IDLE ||
        !radio_ioctl_idle(svc) || !radio_pkt_free(svc) || radio_svc_pause_running(svc))
        return;
    uint32_t t0 = now_of(b);
    if (c->state == BT_STATE_READY && !c->rehci && c->link) {
        BtLink *l = c->link;
        if (!l->tx_total && !l->rx_len && !svc->bt_irq && !c->rx_pending && !after(t0, c->next_check_us) &&
            (l->readies == c->readies && !BT_LINK_DUE(l)))
            return;
        BT_DIAG(c->slices++;)
        BTP(uint32_t btp_t = time_us_32(); bt_prof.bus_ctx = BTP_CTX_BT;)
        int r = link_unit(c, svc, t0);
        BTP(bt_prof.bus_ctx = BTP_CTX_OTHER; btp_add(BTP_CTL, time_us_32() - btp_t);)
        if (r < 0 && r != RADIO_ERR_FRAME) c->bus_errors++;
    } else if (!poll_cold(c, svc, mac, boot_ms, t0)) {
        return;
    }
#ifdef DSPI_RADIO_BENCH
    uint32_t dt = now_of(b) - t0;
    if (dt > c->worst_us) c->worst_us = dt;
#endif
}
