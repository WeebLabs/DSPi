/*
 * bt_ring_test.c: HCI ring transport (research_bus.md 6.4) against fake_radio's controller.
 */
#include <stdio.h>
#include <string.h>

#include "bt_hci.h"
#include "bt_ring.h"
#include "fake_radio.h"
#include "test_util.h"

#define BUS_CTRL 0x000304B1u
#define BASE     0x0006861Cu

static FakeRadio F;
static RadioBus B;
static BtRing R;
static uint32_t g_buf[(4u + 4096u + 4u) / 4u];   // word aligned scratch
static uint8_t *const buf = (uint8_t *)g_buf;

static uint32_t ram32(uint32_t off) {
    const uint8_t *p = F.ram + BASE + off;
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void set_ram32(uint32_t off, uint32_t v) {
    uint8_t *p = F.ram + BASE + off;
    for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i));
}

// Bus configured as the boot leaves it, controller ready, ring reset, host ready and awake.
static void fresh(void) {
    if (F.ram) fake_free(&F);
    fake_init(&F);
    radio_bus_init(&B, &fake_ops, &F);
    fake_bring_up(&F);
    radio_reg_write(&B, RADIO_FN_BUS, RADIO_F0_BUS_CTRL, 4, BUS_CTRL);
    B.swap16 = false;
    B.status_on = true;
    radio_reg_write(&B, RADIO_FN_BUS, RADIO_F0_F1_DELAY, 1, RADIO_F1_PAD_BYTES);
    radio_bp_write32(&B, 0x18103800, 1);
    radio_bp_write32(&B, 0x18104800, 1);
    radio_bp_write32(&B, 0x18104800, 0);
    fake_bt_force_ready(&F);
    CHECK(bt_ring_reset(&R, &B, BASE) == RADIO_OK, "ring reset");
    CHECK(ram32(0x2000) == 0 && ram32(0x2004) == 0 && ram32(0x2008) == 0 && ram32(0x200C) == 0,
          "four index words zeroed");
    CHECK(bt_ring_host_ctrl(&R, &B, BT_HOST_SW_READY | BT_HOST_WAKE, 0) == RADIO_OK, "host ready and wake");
}

// Host and controller agree on both H2B indexes at pos, and on both B2H indexes at bpos.
static void preset(uint32_t pos, uint32_t bpos) {
    R.h2b_in = (uint16_t)pos;
    R.b2h_out = (uint16_t)bpos;
    set_ram32(0x2000, pos);
    set_ram32(0x2004, pos);
    set_ram32(0x2008, bpos);
    set_ram32(0x200C, bpos);
}

static void fill(uint8_t *p, uint32_t n, uint32_t seed) {
    for (uint32_t i = 0; i < n; i++) p[i] = (uint8_t)(seed * 31u + i * 7u + 1u);
}

static void test_index_math(void) {
    CHECK(bt_ring_space(0, 0) == 4092 && bt_ring_used(0, 0) == 0, "empty: 4092 free (4-byte gap)");
    CHECK(bt_ring_space(4092, 0) == 0 && bt_ring_used(4092, 0) == 4092, "in one word behind out: full");
    CHECK(bt_ring_space(100, 104) == 0 && bt_ring_used(100, 104) == 4092, "full across the middle");
    CHECK(bt_ring_space(104, 100) == 4088 && bt_ring_used(104, 100) == 4, "one word used");
    CHECK(bt_ring_used(8, 4092) == 12 && bt_ring_space(8, 4092) == 4080, "used across the wrap");
    CHECK(bt_ring_space(4088, 8) == 12, "free across the wrap");
    for (uint32_t in = 0; in < 4096; in += 52)
        for (uint32_t out = 0; out < 4096; out += 36)
            CHECK(bt_ring_space(in, out) + bt_ring_used(in, out) == 4092 || in == out,
                  "space + used = 4092 at in %u out %u", in, out);
}

static void test_send_wrap(void) {
    fresh();
    uint8_t pkt[64];
    // Record of 64 bytes from 4064: 32 before the end, 32 from the start.
    preset(4064, 0);
    fill(pkt, 60, 1);
    uint32_t db = F.bt_doorbells, n0 = F.bt_h2b_recs;
    CHECK(bt_ring_send(&R, &B, BT_PKT_ACL, pkt, 60, buf) == RADIO_OK, "wrapping send");
    CHECK(F.bt_doorbells == db + 1, "one doorbell toggle per send");
    const FakeBtRec *e = fake_bt_h2b(&F, n0);
    CHECK(F.bt_h2b_recs == n0 + 1 && e->type == BT_PKT_ACL && e->len == 60 && memcmp(e->data, pkt, 60) == 0,
          "controller took the wrapped record intact");
    CHECK(R.h2b_in == 32 && ram32(0x2000) == 32 && ram32(0x2004) == 32, "indexes past the wrap (in %u)", R.h2b_in);

    // Header in the last word, payload from the start of the ring.
    preset(4092, 0);
    fill(pkt, 9, 2);
    CHECK(bt_ring_send(&R, &B, BT_PKT_ACL, pkt, 9, buf) == RADIO_OK, "header-at-end send");
    e = fake_bt_h2b(&F, n0 + 1);
    CHECK(e->len == 9 && memcmp(e->data, pkt, 9) == 0 && R.h2b_in == 12, "header at 4092, payload at 0");

    // Steady traffic of odd lengths wraps the ring many times.
    preset(0, 0);
    uint32_t sent = 0, bad = 0;
    for (uint32_t i = 0; i < 400; i++) {
        uint16_t n = (uint16_t)(1u + (i * 37u) % 64u);
        fill(pkt, n, i + 10);
        if (bt_ring_send(&R, &B, BT_PKT_ACL, pkt, n, buf) != RADIO_OK) bad++;
        e = fake_bt_h2b(&F, F.bt_h2b_recs - 1);
        if (e->len != n || memcmp(e->data, pkt, n) != 0) bad++;
        sent += 4u + ((n + 3u) & ~3u);
    }
    CHECK(bad == 0 && sent > 3 * 4096, "400 sends over %u bytes, %u bad", sent, bad);
    CHECK(R.h2b_in == sent % 4096 && ram32(0x2004) == R.h2b_in, "controller caught up (in %u)", R.h2b_in);
    CHECK(F.violations == 0, "send: no violations (%s)", F.first_violation);
}

static void test_full(void) {
    fresh();
    F.bt_stall_h2b = true;
    uint8_t pkt[100];
    fill(pkt, 100, 3);
    int n = 0;
    while (n < 100 && bt_ring_send(&R, &B, BT_PKT_ACL, pkt, 100, buf) == RADIO_OK) n++;
    CHECK(n == 39, "39 records of 104 bytes fit (%d)", n);
    CHECK(bt_ring_send(&R, &B, BT_PKT_ACL, pkt, 100, buf) == RADIO_ERR_BUSY, "full ring returns BUSY");
    CHECK(bt_ring_space(R.h2b_in, 0) == 36, "36 bytes left (%u)", bt_ring_space(R.h2b_in, 0));
    CHECK(bt_ring_send(&R, &B, BT_PKT_ACL, pkt, 32, buf) == RADIO_OK, "a record of exactly the free space fits");
    CHECK(bt_ring_send(&R, &B, BT_PKT_ACL, pkt, 0, buf) == RADIO_ERR_BUSY, "then even 4 bytes do not");
    CHECK(R.h2b_in == 4092 && F.bt_h2b_recs == 0, "in one word behind out, nothing consumed");
    F.bt_stall_h2b = false;
    fake_bt_kick(&F);
    CHECK(F.bt_h2b_recs == 40 && ram32(0x2004) == 4092, "controller drained 40 records");
    CHECK(fake_bt_h2b(&F, 39)->len == 32 && fake_bt_h2b(&F, 38)->len == 100, "last records intact");
    CHECK(bt_ring_send(&R, &B, BT_PKT_ACL, pkt, 100, buf) == RADIO_OK, "room again after the drain");

    // A bad H2B out index is a fault, not a send.
    set_ram32(0x2004, 4100);
    uint16_t f0 = R.faults, in0 = R.h2b_in;
    CHECK(bt_ring_send(&R, &B, BT_PKT_ACL, pkt, 4, buf) == RADIO_ERR_FRAME && R.faults == f0 + 1 && R.h2b_in == in0,
          "H2B out 4100 refused and counted");
    set_ram32(0x2004, 6);
    CHECK(bt_ring_send(&R, &B, BT_PKT_ACL, pkt, 4, buf) == RADIO_ERR_FRAME && R.faults == f0 + 2,
          "unaligned H2B out refused");
    CHECK(F.violations == 0, "full: no violations (%s)", F.first_violation);
}

static int recv(uint16_t cap, uint8_t *type, uint16_t *n) { return bt_ring_recv(&R, &B, buf, cap, type, n); }

static void test_recv(void) {
    fresh();
    uint8_t pkt[200], type = 0;
    uint16_t n = 0;
    uint32_t db = F.bt_doorbells;
    CHECK(recv(640, &type, &n) == 0 && F.bt_doorbells == db, "empty ring: nothing, no doorbell");

    // Header at 4088, payload over the end.
    preset(0, 4088);
    fill(pkt, 20, 4);
    fake_bt_queue(&F, BT_PKT_EVT, pkt, 20);
    CHECK(recv(640, &type, &n) == 1 && type == BT_PKT_EVT && n == 20 && memcmp(buf + 4, pkt, 20) == 0,
          "wrapped record received intact");
    CHECK(R.b2h_out == 16 && ram32(0x200C) == 16 && F.bt_doorbells == db + 1, "out published, one doorbell");

    // Header in the last word, payload from the start.
    preset(0, 4092);
    fill(pkt, 7, 5);
    fake_bt_queue(&F, BT_PKT_ACL, pkt, 7);
    CHECK(recv(640, &type, &n) == 1 && type == BT_PKT_ACL && n == 7 && memcmp(buf + 4, pkt, 7) == 0 &&
          R.b2h_out == 8, "header at 4092, payload at 0");

    // Long traffic through the ring.
    preset(0, 0);
    uint32_t bad = 0, got = 0;
    for (uint32_t i = 0; i < 200; i++) {
        uint16_t len = (uint16_t)(3u + (i * 53u) % 190u);
        fill(pkt, len, i + 100);
        fake_bt_queue(&F, BT_PKT_EVT, pkt, len);
        if (recv(640, &type, &n) != 1 || n != len || memcmp(buf + 4, pkt, len) != 0) bad++;
        got += 4u + ((len + 3u) & ~3u);
    }
    CHECK(bad == 0 && got > 4 * 4096 && R.b2h_out == got % 4096, "200 records over %u bytes, %u bad", got, bad);

    // Oversize record: skipped, counted, the next one still arrives.
    fill(pkt, 40, 6);
    fake_bt_queue(&F, BT_PKT_EVT, pkt, 40);
    fake_bt_queue(&F, BT_PKT_EVT, pkt, 8);
    db = F.bt_doorbells;
    uint16_t d0 = R.drops;
    CHECK(recv(32, &type, &n) == 0 && R.drops == d0 + 1 && F.bt_doorbells == db + 1, "oversize record dropped");
    CHECK(recv(32, &type, &n) == 1 && n == 8 && memcmp(buf + 4, pkt, 8) == 0, "next record received");
    CHECK(F.bt_doorbells == db + 2, "one doorbell per receive");

    // Bad B2H in: a fault, nothing consumed.
    uint32_t keep = ram32(0x2008), out0 = R.b2h_out;
    uint16_t f0 = R.faults;
    set_ram32(0x2008, 4096);
    CHECK(recv(640, &type, &n) == RADIO_ERR_FRAME && R.faults == f0 + 1 && R.b2h_out == out0, "B2H in 4096 refused");
    set_ram32(0x2008, keep + 2);
    CHECK(recv(640, &type, &n) == RADIO_ERR_FRAME && R.faults == f0 + 2, "unaligned B2H in refused");
    set_ram32(0x2008, keep);
    CHECK(recv(640, &type, &n) == 0, "sane again once the index is");

    // A header longer than what is published: counted, then resynchronised on B2H in.
    uint32_t at = R.b2h_out;
    uint8_t *rec = F.ram + BASE + 0x1000 + at;
    rec[0] = 100; rec[1] = 0; rec[2] = 0; rec[3] = BT_PKT_EVT;
    set_ram32(0x2008, (at + 8) % 4096);
    db = F.bt_doorbells;
    CHECK(recv(640, &type, &n) == RADIO_ERR_FRAME && R.faults == f0 + 3, "overlong header is a fault");
    CHECK(R.b2h_out == (at + 8) % 4096 && ram32(0x200C) == R.b2h_out && F.bt_doorbells == db + 1,
          "resynchronised on the published index");
    fill(pkt, 12, 7);
    fake_bt_queue(&F, BT_PKT_EVT, pkt, 12);
    CHECK(recv(640, &type, &n) == 1 && n == 12 && memcmp(buf + 4, pkt, 12) == 0, "traffic resumes after the resync");
    CHECK(F.violations == 0, "recv: no violations (%s)", F.first_violation);
}

static void test_ring_full_b2h(void) {
    // The controller holds events while the host has not consumed: the ring is the backpressure.
    fresh();
    uint8_t pkt[200], type;
    uint16_t n;
    fill(pkt, 200, 8);
    for (int i = 0; i < 30; i++) fake_bt_queue(&F, BT_PKT_EVT, pkt, 200);
    fake_advance(&F, 1.0);
    CHECK(F.bt_events == 20 && ram32(0x2008) == 20 * 204, "20 records of 204 bytes fill the ring (%u)",
          F.bt_events);
    int got = 0;
    while (recv(640, &type, &n) == 1) {
        if (n == 200 && memcmp(buf + 4, pkt, 200) == 0) got++;
        fake_advance(&F, 1.0);
    }
    CHECK(got == 30 && F.bt_events == 30 && F.bq == NULL, "all 30 delivered as space freed (%d)", got);
    CHECK(F.violations == 0, "backpressure: no violations (%s)", F.first_violation);
}

static void test_host_ctrl(void) {
    fresh();
    uint32_t w0 = F.bt_host_ctrl_writes, db = F.bt_doorbells;
    CHECK(F.bt_host_ctrl == (BT_HOST_SW_READY | BT_HOST_WAKE), "shadow written through");
    bt_ring_doorbell(&R, &B);
    CHECK((F.bt_host_ctrl & BT_HOST_DATA_VALID) && F.bt_doorbells == db + 1, "doorbell sets bit 1");
    bt_ring_doorbell(&R, &B);
    CHECK(!(F.bt_host_ctrl & BT_HOST_DATA_VALID) && F.bt_doorbells == db + 2, "and clears it: each toggle counts");
    CHECK((F.bt_host_ctrl & (BT_HOST_SW_READY | BT_HOST_WAKE)) == (BT_HOST_SW_READY | BT_HOST_WAKE),
          "other bits kept across doorbells");
    bt_ring_host_ctrl(&R, &B, 0, BT_HOST_WAKE);
    CHECK(F.bt_host_ctrl == BT_HOST_SW_READY && F.bt_host_ctrl_writes == w0 + 3, "clear bits removed");
    CHECK(F.violations == 0, "host control: no violations (%s)", F.first_violation);
}

static void test_contract(void) {
    // The fake flags a host that writes a controller-owned index once it declared ready.
    fresh();
    F.quiet = true;
    radio_bp_write32(&B, BASE + BT_RING_B2H_IN, 0);
    CHECK(F.violations == 1, "write to B2H in flagged");
    fresh();
    F.quiet = true;
    uint32_t z[4] = { 0 };
    radio_bp_write(&B, BASE + BT_RING_B2H, z, 16);
    CHECK(F.violations == 1, "write into the B2H ring flagged");
}

// Chunked I/O (bt_ctl.c link mode): a 1,021 B ACL record read in leased reads, header with the first,
// written 128 B at a time.
static void test_chunked(void) {
    fresh();
    static uint8_t pkt[1100], got[1100], rec[1100];
    CHECK(bt_ring_rx_avail(&R, &B) == 0, "chunked: empty");
    preset(0, 3500);   // the record wraps
    fill(pkt, 1021, 9);
    fake_bt_queue(&F, BT_PKT_ACL, pkt, 1021);
    CHECK(bt_ring_rx_avail(&R, &B) == 1, "a record published");
    uint32_t want = 4 + 1024, off = 0, xfer[(RADIO_F1_PAD_BYTES + RADIO_F1_MAX + 4u) / 4u], ends = 0;
    while (off < want) {
        int k = bt_ring_rx_part_start(&R, &B, off, xfer, want - off);
        CHECK(k > 0 && k <= 64, "part at %u started (%d bytes)", off, k);
        if (k <= 0) break;
        if ((3500 + off + (uint32_t)k) % 4096 == 0) ends++;
        while (radio_bus_lease_collect(&B, RADIO_LEASE_BT, 2000) == RADIO_PENDING) fake_advance(&F, 10);
        memcpy(got + off, (uint8_t *)xfer + RADIO_F1_PAD_BYTES, (uint32_t)k);
        CHECK(R.b2h_out == 3500, "read index unmoved until the skip");
        off += (uint32_t)k;
        if (off == (uint32_t)k)
            CHECK(got[3] == BT_PKT_ACL && (got[0] | got[1] << 8) == 1021 && bt_ring_rx_head(&R, &B, 1021) == 1,
                  "header with the first read");
    }
    CHECK(memcmp(got + 4, pkt, 1021) == 0 && ends == 1, "payload intact across the wrap, one read stopped at the ring end");
    CHECK(bt_ring_rx_skip(&R, &B, 1021) == RADIO_OK && R.b2h_out == (3500 + 4 + 1024) % 4096 &&
          ram32(0x200C) == R.b2h_out, "skip publishes the read index");
    CHECK(R.b2h_in == R.b2h_out, "the index read shows nothing queued behind the record");
    CHECK(bt_ring_rx_avail(&R, &B) == 0, "empty again");
    // Two records behind one index read: the write index it read still shows the second after the skip.
    fake_bt_queue(&F, BT_PKT_ACL, pkt, 100);
    fake_bt_queue(&F, BT_PKT_ACL, pkt, 100);
    fake_advance(&F, 1.0);
    CHECK(bt_ring_rx_avail(&R, &B) == 1 && bt_ring_rx_head(&R, &B, 100) == 1 &&
          bt_ring_rx_skip(&R, &B, 100) == RADIO_OK && R.b2h_in != R.b2h_out,
          "second record known queued without another index read");
    CHECK(bt_ring_rx_avail(&R, &B) == 1 && bt_ring_rx_skip(&R, &B, 100) == RADIO_OK && R.b2h_in == R.b2h_out,
          "both taken");
    // A header longer than what is published resynchronises on the write index.
    fake_bt_queue(&F, BT_PKT_ACL, pkt, 100);
    fake_advance(&F, 1.0);
    uint32_t faults = R.faults;
    CHECK(bt_ring_rx_avail(&R, &B) == 1 && bt_ring_rx_head(&R, &B, 200) == RADIO_ERR_FRAME &&
          R.faults == faults + 1 && R.b2h_out == R.b2h_in, "an overlong header resynchronises");
    // Transmit: header and 1,021 B staged, written in parts, then published.
    preset(3800, 0);
    rec[0] = (uint8_t)(1021 & 0xFF);
    rec[1] = (uint8_t)(1021 >> 8);
    rec[2] = 0;
    rec[3] = BT_PKT_ACL;
    fill(rec + 4, 1021, 11);
    memset(rec + 4 + 1021, 0, 3);
    uint32_t total = 4 + 1024;
    CHECK(bt_ring_tx_room(&R, &B, total) == 1, "room");
    for (off = 0; off < total; off += 128) {
        uint32_t k = total - off < 128 ? total - off : 128;
        CHECK(bt_ring_tx_part(&R, &B, off, rec + off, k) == RADIO_OK, "tx part");
        CHECK(ram32(0x2000) == 3800, "write index unmoved until publish");
    }
    CHECK(bt_ring_tx_publish(&R, &B, total) == RADIO_OK && R.h2b_in == (3800 + total) % 4096 &&
          ram32(0x2000) == R.h2b_in, "published");
    bool same = true;
    for (uint32_t i = 0; i < total; i++) same &= F.ram[BASE + BT_RING_H2B + (3800 + i) % 4096] == rec[i];
    CHECK(same, "record in the ring across the wrap");
    // Full: the controller has not read; a second record does not fit.
    set_ram32(0x2004, 3800);
    R.h2b_in = (uint16_t)((3800 + 3100) % 4096);
    CHECK(bt_ring_tx_room(&R, &B, total) == 0, "no room");
}

int main(void) {
    test_index_math();
    test_send_wrap();
    test_full();
    test_recv();
    test_ring_full_b2h();
    test_host_ctrl();
    test_contract();
    test_chunked();
    fake_free(&F);
    return test_summary("bt_ring_test");
}
