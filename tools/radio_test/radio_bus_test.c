/*
 * radio_bus_test.c: gSPI framing against research_bus.md 2 and 3, run on fake_radio.
 */
#include <stdio.h>
#include <string.h>

#include "fake_radio.h"
#include "radio_bus.h"
#include "test_util.h"

#define BUS_CTRL 0x000304B1u

static FakeRadio F;
static RadioBus B;

static void fresh(void) {
    if (F.ram) fake_free(&F);
    fake_init(&F);
    radio_bus_init(&B, &fake_ops, &F);
    fake_bring_up(&F);
}

// Bus configured as the boot leaves it: 32-bit, status on, F1 pad 16.
static void configured(void) {
    fresh();
    radio_reg_write(&B, RADIO_FN_BUS, RADIO_F0_BUS_CTRL, 4, BUS_CTRL);
    B.swap16 = false;
    B.status_on = true;
    radio_reg_write(&B, RADIO_FN_BUS, RADIO_F0_F1_DELAY, 1, RADIO_F1_PAD_BYTES);
    // RAM writes need the WLAN core held and SOCSRAM reset, as the boot does.
    radio_bp_write32(&B, 0x18103800, 1);
    radio_bp_write32(&B, 0x18104800, 1);
    radio_bp_write32(&B, 0x18104800, 0);
}

static void test_cmd_word(void) {
    uint32_t c = radio_cmd(true, RADIO_FN_BP, 0x1000A, 1);
    CHECK(c >> 31 == 1, "bit 31 write");
    CHECK(((c >> 30) & 1) == 1, "bit 30 incrementing address");
    CHECK(((c >> 28) & 3) == 1, "bits 29:28 function");
    CHECK(((c >> 11) & 0x1FFFF) == 0x1000A, "bits 27:11 address");
    CHECK((c & 0x7FF) == 1, "bits 10:0 length");
    CHECK(c == 0xD8005001u, "full word 0x%08X", c);
    CHECK(radio_cmd(false, RADIO_FN_WLAN, 0, 2048) == 0x60000000u, "F2 read of 2048 encodes length 0");
    CHECK(radio_cmd(false, RADIO_FN_BUS, 0x14, 4) == (0x40000000u | (0x14u << 11) | 4u), "F0 read 0x14");
    CHECK(((radio_cmd(false, 0, 0x3FFFF, 4) >> 11) & 0x1FFFF) == 0x1FFFF, "address masked to 17 bits");
    CHECK(((radio_cmd(false, 3, 0, 4) >> 28) & 3) == 3, "function field 2 bits");
}

static void test_swap_mode(void) {
    fresh();
    uint32_t v = 0;
    CHECK(B.swap16 && !B.status_on, "power-on link: swapped, no status");
    CHECK(radio_reg_read(&B, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4, &v) == RADIO_OK && v == RADIO_TEST_PATTERN,
          "swapped read of 0xFEEDBEAD");
    uint32_t logical = radio_cmd(false, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4);
    CHECK(F.last_wire_cmd == ((logical << 16) | (logical >> 16)), "command word rotated by 16 on the wire");
    radio_reg_write(&B, RADIO_FN_BUS, RADIO_F0_TEST_RW, 4, 0x12345678u);
    CHECK(F.test_rw == 0x12345678u, "swapped write decoded by the radio");
    radio_reg_read(&B, RADIO_FN_BUS, RADIO_F0_TEST_RW, 4, &v);
    CHECK(v == 0x12345678u, "swapped read back");
    radio_reg_write(&B, RADIO_FN_BUS, RADIO_F0_BUS_CTRL, 4, BUS_CTRL);
    CHECK(F.word32 && F.status_en, "bus control write switched the radio to 32-bit with status");
    B.swap16 = false;
    B.status_on = true;
    CHECK(radio_reg_read(&B, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4, &v) == RADIO_OK && v == RADIO_TEST_PATTERN,
          "normal-mode read of the pattern");
    CHECK(F.last_wire_cmd == radio_cmd(false, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4), "no rotation after config");
    radio_reg_write(&B, RADIO_FN_BUS, RADIO_F0_INT_ENABLE, 2, 0x00BE);
    radio_reg_read(&B, RADIO_FN_BUS, RADIO_F0_INT_ENABLE, 2, &v);
    CHECK(v == 0x00BE, "16-bit register in the low bytes");
    CHECK(F.violations == 0, "no contract violations (%s)", F.first_violation);
}

static void test_window_cache(void) {
    configured();
    uint32_t v;
    B.window = RADIO_WINDOW_UNKNOWN;
    uint32_t w0 = F.win_writes;
    radio_bp_read32(&B, 0x18000000, &v);
    CHECK(F.win_writes - w0 == 3 && (v & 0xFFFF) == 43439, "unknown window: all 3 bytes, chip id 43439");
    w0 = F.win_writes;
    radio_bp_read32(&B, 0x18000004, &v);
    radio_bp_read32(&B, 0x18004010, &v);
    CHECK(F.win_writes == w0, "same window: no writes");
    radio_bp_read32(&B, 0x18103800, &v);
    CHECK(F.win_writes - w0 == 1, "0x18100000: only bits 23:16 change");
    w0 = F.win_writes;
    radio_bp_read32(&B, 0x00008000, &v);
    CHECK(F.win_writes - w0 == 3, "0x00008000: all three bytes change");
    w0 = F.win_writes;
    radio_bp_read32(&B, 0x00010000, &v);
    CHECK(F.win_writes - w0 == 2, "0x00010000: bits 15:8 and 23:16 change");
    w0 = F.win_writes;
    radio_bp_read32(&B, 0x00017FFC, &v);
    CHECK(F.win_writes == w0 && B.window == 0x10000, "inside the window: none");
    CHECK(F.violations == 0, "no contract violations (%s)", F.first_violation);
}

static void test_split(void) {
    configured();
    uint8_t buf[256], back[256];
    for (int i = 0; i < 256; i++) buf[i] = (uint8_t)(i * 7 + 3);
    uint32_t t0 = F.txns;
    CHECK(radio_bp_write(&B, 0x7FC0, buf, 128) == RADIO_OK, "write across 0x8000");
    CHECK(memcmp(F.ram + 0x7FC0, buf, 128) == 0, "RAM content across the boundary");
    radio_bp_write(&B, 0x7FE0, buf, 96);
    CHECK(memcmp(F.ram + 0x7FE0, buf, 96) == 0, "short first chunk then 64");
    memset(back, 0, sizeof back);
    radio_bp_read(&B, 0x7FE0, back, 96);
    CHECK(memcmp(back, buf, 96) == 0, "read back across the boundary (F1 pad discarded)");
    radio_bp_read(&B, 0x100, back, 200);
    CHECK(memcmp(back, F.ram + 0x100, 200) == 0, "200-byte read in 64-byte pieces");
    CHECK(F.max_f1_len == 64, "no F1 transfer above 64 bytes");
    CHECK(F.txns > t0, "transactions ran");
    CHECK(radio_bp_read(&B, 0x101, back, 4) == RADIO_ERR_ARG, "unaligned address rejected");
    CHECK(radio_bp_read(&B, 0x100, back + 1, 4) == RADIO_ERR_ARG, "unaligned buffer rejected");
    CHECK(F.violations == 0, "no crossing or size violations (%s)", F.first_violation);
}

static void test_status(void) {
    configured();
    uint32_t v;
    uint32_t e0 = B.status_errors;
    F.force_status = RADIO_ST_UNDERFLOW;
    CHECK(radio_reg_read(&B, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4, &v) == RADIO_ERR_STATUS, "underflow flagged");
    CHECK(B.status_errors == e0 + 1 && (B.status & RADIO_ST_UNDERFLOW), "status captured and counted");
    F.force_status = RADIO_ST_HOST_ERR;
    radio_reg_write(&B, RADIO_FN_BUS, RADIO_F0_TEST_RW, 4, 1);
    CHECK(B.status_errors == e0 + 2, "status on a write is read and checked");
    F.force_status = RADIO_ST_F2_RX_READY;
    CHECK(radio_reg_read(&B, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4, &v) == RADIO_OK, "benign bits are not errors");
    CHECK(B.status_errors == e0 + 2, "not counted");
    CHECK(F.violations == 0, "no contract violations (%s)", F.first_violation);
}

static void queue_frame(uint16_t len, uint8_t seed) {
    uint8_t fr[RADIO_F2_MAX];
    for (int i = 0; i < len; i++) fr[i] = (uint8_t)(seed + i);
    fake_queue_raw(&F, fr, len);
}

static void test_held(void) {
    configured();
    _Alignas(4) uint8_t hdr[32], body[64];
    uint8_t want[100];
    for (int i = 0; i < 100; i++) want[i] = (uint8_t)(9 + i);

    queue_frame(100, 9);
    CHECK(radio_f2_read_start(&B, 100, hdr, 32) == RADIO_PENDING, "F2 read started");
    CHECK(radio_bus_wait(&B, 200) == RADIO_OK && B.state == RADIO_BUS_HELD, "held after the header peek");
    CHECK(memcmp(hdr, want, 32) == 0, "header bytes");
    for (int k = 0; k < 10; k++) fake_advance(&F, 1000);
    CHECK(B.state == RADIO_BUS_HELD && F.in_txn, "still held 10 ms later, CS low");
    CHECK(radio_bus_append_rx(&B, body, 40) == RADIO_OK, "append 40");
    CHECK(radio_bus_append_rx(&B, body + 40, 32) == RADIO_ERR_ARG, "append past the declared length rejected");
    radio_bus_resume(&B);
    CHECK(radio_bus_wait(&B, 200) == RADIO_OK && B.state == RADIO_BUS_DONE, "done after resume");
    CHECK(radio_bus_finish(&B) == RADIO_OK && B.state == RADIO_BUS_IDLE, "finish");
    CHECK(memcmp(body, want + 32, 40) == 0, "appended bytes continue the frame; tail discarded");

    queue_frame(64, 1);
    radio_f2_read_start(&B, 64, hdr, 16);
    radio_bus_wait(&B, 200);
    radio_bus_resume(&B);
    CHECK(radio_bus_wait(&B, 200) == RADIO_OK && B.state == RADIO_BUS_DONE, "resume with no append discards");
    radio_bus_finish(&B);

    queue_frame(2048, 5);
    radio_f2_read_start(&B, 2048, hdr, 32);
    radio_bus_wait(&B, 200);
    CHECK(B.state == RADIO_BUS_HELD, "2048-byte frame held");
    CHECK(radio_bus_quiesce(&B, 1000) == RADIO_OK && B.state == RADIO_BUS_DONE, "quiesce resumes and drains");
    radio_bus_finish(&B);
    CHECK(F.q == NULL, "all frames consumed");

    CHECK(radio_bus_append_rx(&B, body, 4) == RADIO_ERR_BUSY, "append only while held");
    _Alignas(4) uint8_t odd[8];
    CHECK(radio_f2_read_start(&B, 0, hdr, 4) == RADIO_ERR_ARG, "zero length rejected");
    CHECK(radio_f2_read_start(&B, 2049, hdr, 4) == RADIO_ERR_ARG, "over 2048 rejected");
    CHECK(radio_f2_read_start(&B, 64, odd + 1, 4) == RADIO_ERR_ARG, "unaligned header buffer rejected");
    CHECK(B.state == RADIO_BUS_IDLE, "rejected starts leave the bus idle");
    CHECK(F.violations == 0, "no contract violations (%s)", F.first_violation);
}

static void test_async_and_timeout(void) {
    configured();
    _Alignas(4) uint8_t hdr[32], body[1600];
    F.f2_busy_us = 300;
    queue_frame(1500, 3);
    radio_f2_read_start(&B, 1500, hdr, 32);
    radio_bus_wait(&B, 2000);
    radio_bus_append_rx(&B, body, 1468);
    radio_bus_resume(&B);
    CHECK(radio_bus_poll(&B) == RADIO_BUS_RUN, "body still moving after resume");
    int polls = 0;
    while (radio_bus_poll(&B) == RADIO_BUS_RUN && polls < 100) {
        fake_advance(&F, 80);
        polls++;
    }
    CHECK(B.state == RADIO_BUS_DONE && polls > 2, "async body completed over %d passes", polls);
    radio_bus_finish(&B);
    CHECK(body[0] == (uint8_t)(3 + 32) && body[1467] == (uint8_t)(3 + 1499), "body bytes");
    F.f2_busy_us = 0;

    uint32_t a0 = F.aborts, v;
    F.hang_next_seg = true;
    CHECK(radio_reg_read(&B, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4, &v) == RADIO_ERR_TIMEOUT, "hung segment times out");
    CHECK(F.aborts == a0 + 1 && B.state == RADIO_BUS_IDLE && !F.in_txn, "aborted, bus idle");
    CHECK(radio_reg_read(&B, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4, &v) == RADIO_OK && v == RADIO_TEST_PATTERN,
          "next transaction works");
    _Alignas(4) uint8_t junk[8];
    RadioSeg s = { junk, 8, 1, 0 };
    queue_frame(8, 0);
    radio_bus_start(&B, radio_cmd(false, RADIO_FN_WLAN, 0, 8), &s, 1);
    CHECK(radio_bus_start(&B, radio_cmd(false, RADIO_FN_BUS, 0x14, 4), &s, 1) == RADIO_ERR_BUSY,
          "second start while busy rejected");
    radio_bus_quiesce(&B, 200);
    radio_bus_finish(&B);
    CHECK(F.violations == 0, "no contract violations (%s)", F.first_violation);
}

// A leased read is one segment and runs across passes. While it is held nothing else may start,
// finish, quiesce or move the window, and every refusal leaves the read and the radio untouched.
static void test_lease(void) {
    configured();
    _Alignas(4) uint32_t buf[(RADIO_F1_PAD_BYTES + 64u + 4u) / 4u + 1u];
    uint32_t v = 0, a = 0x00068600u;
    for (int i = 0; i < 256; i++) F.ram[a + i] = (uint8_t)(i * 5 + 1);
    radio_bp_read32(&B, a, &v);   // window at the ring's
    CHECK(radio_bus_lease_read(&B, RADIO_LEASE_BT, 0x18000000u, buf, 64) == RADIO_ERR_ARG, "outside the window rejected");
    CHECK(radio_bus_lease_read(&B, RADIO_LEASE_BT, a, buf, 0) == RADIO_ERR_ARG, "empty read rejected");
    CHECK(radio_bus_lease_read(&B, RADIO_LEASE_BT, a + 2, buf, 8) == RADIO_ERR_ARG, "unaligned address rejected");
    CHECK(B.state == RADIO_BUS_IDLE && !B.lease && !F.in_txn, "rejected reads start nothing");

    radio_bp_read32(&B, 0x0006FFE0u, &v);
    CHECK(radio_bus_lease_read(&B, RADIO_LEASE_BT, 0x0006FFE0u, buf, 64) == 32, "clamped to the window end");
    while (radio_bus_lease_collect(&B, RADIO_LEASE_BT, 2000) == RADIO_PENDING) fake_advance(&F, 10);
    CHECK(memcmp((uint8_t *)buf + RADIO_F1_PAD_BYTES, F.ram + 0x0006FFE0u, 32) == 0, "clamped read's data");
    radio_bp_read32(&B, a, &v);
    uint32_t t0 = F.txns, segs = 0;
    CHECK(radio_bus_lease_read(&B, RADIO_LEASE_BT, a, buf, 68) == 64, "leased read started, clamped to 64 bytes");
    CHECK(B.lease == RADIO_LEASE_BT && B.state == RADIO_BUS_RUN && F.txns == t0 + 1 && B.nseg == 1, "one segment, leased");
    _Alignas(4) uint8_t junk[8];
    RadioSeg s = { junk, 8, 1, 0 };
    uint32_t t1 = F.txns;
    CHECK(radio_reg_read(&B, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4, &v) == RADIO_ERR_BUSY, "register read refused");
    CHECK(radio_reg_write(&B, RADIO_FN_BUS, RADIO_F0_TEST_RW, 4, 1) == RADIO_ERR_BUSY, "register write refused");
    CHECK(radio_bp_read32(&B, 0x18000000u, &v) == RADIO_ERR_BUSY && B.window != 0x18000000u, "window change refused");
    CHECK(radio_bus_start(&B, radio_cmd(false, RADIO_FN_BUS, 0x14, 4), &s, 1) == RADIO_ERR_BUSY, "start refused");
    CHECK(radio_f2_read_start(&B, 8, junk, 8) == RADIO_ERR_BUSY, "F2 read refused");
    CHECK(radio_bus_finish(&B) == RADIO_ERR_BUSY, "finish refused");
    CHECK(radio_bus_quiesce(&B, 10) == RADIO_ERR_BUSY, "bus quiesce refused");
    CHECK(radio_bus_lease_read(&B, RADIO_LEASE_BT, a, buf, 8) == RADIO_ERR_BUSY, "a second leased read refused");
    CHECK(F.txns == t1 && B.lease == RADIO_LEASE_BT && B.state == RADIO_BUS_RUN && F.aborts == 0, "the read untouched");
    for (; radio_bus_lease_collect(&B, RADIO_LEASE_BT, 2000) == RADIO_PENDING && segs < 100; segs++) fake_advance(&F, 10);
    CHECK(segs > 0 && B.lease == RADIO_LEASE_NONE && B.state == RADIO_BUS_IDLE, "collected after %u checks", segs);
    CHECK(memcmp((uint8_t *)buf + RADIO_F1_PAD_BYTES, F.ram + a, 64) == 0, "data after the pad");
    CHECK(B.status == buf[(RADIO_F1_PAD_BYTES + 64u) / 4u], "status word taken from the segment's end");
    CHECK(radio_bus_lease_collect(&B, RADIO_LEASE_BT, 2000) == RADIO_ERR_ARG, "nothing left to collect");
    CHECK(radio_reg_read(&B, RADIO_FN_BUS, RADIO_F0_TEST_RO, 4, &v) == RADIO_OK && v == RADIO_TEST_PATTERN, "bus free again");

    // A status error, a hung read that times out, a drop and a settle.
    radio_bp_read32(&B, a, &v);   // back to the ring's window, lost to the refused change
    uint32_t e0 = B.status_errors;
    F.force_status = RADIO_ST_HOST_ERR;
    radio_bp_read32(&B, a, &v);   // takes the forced bit: the window is right, the read is not leased
    CHECK(B.status_errors == e0 + 1, "status error counted on a plain read");
    radio_bus_lease_read(&B, RADIO_LEASE_BT, a, buf, 16);
    buf[(RADIO_F1_PAD_BYTES + 16u) / 4u] |= RADIO_ST_HOST_ERR;   // the status word as the DMA left it
    fake_advance(&F, 100);
    CHECK(radio_bus_lease_collect(&B, RADIO_LEASE_BT, 2000) == RADIO_ERR_STATUS && B.status_errors == e0 + 2 &&
          !B.lease, "status error returned and the lease given back");
    uint32_t ab = F.aborts;
    radio_bus_lease_read(&B, RADIO_LEASE_BT, a, buf, 64);
    F.seg_end = F.now + 1e9;   // the DMA never finishes
    fake_advance(&F, 1000);
    CHECK(radio_bus_lease_collect(&B, RADIO_LEASE_BT, 2000) == RADIO_PENDING, "still pending inside the timeout");
    fake_advance(&F, 1500);
    CHECK(radio_bus_lease_collect(&B, RADIO_LEASE_BT, 2000) == RADIO_ERR_TIMEOUT && F.aborts == ab + 1 && !B.lease &&
          B.state == RADIO_BUS_IDLE && !F.in_txn, "hung read aborted at the timeout");
    radio_bus_lease_read(&B, RADIO_LEASE_BT, a, buf, 64);
    CHECK(radio_bus_lease_collect(&B, RADIO_LEASE_BT, 0) == RADIO_ERR_TIMEOUT && !B.lease && B.state == RADIO_BUS_IDLE &&
          !F.in_txn && F.aborts == ab + 2, "a zero timeout drops a running read");
    radio_bus_lease_read(&B, RADIO_LEASE_BT, a, buf, 64);
    CHECK(radio_bus_lease_settle(&B, 1000) == RADIO_OK && B.state == RADIO_BUS_DONE && B.lease == RADIO_LEASE_BT &&
          !F.in_txn, "settle runs it to the end, CS high, lease kept");
    CHECK(radio_bus_lease_collect(&B, RADIO_LEASE_BT, 2000) == RADIO_OK, "collected after the settle");
    radio_bus_lease_read(&B, RADIO_LEASE_BT, a, buf, 64);
    F.seg_end = F.now + 1e9;
    CHECK(radio_bus_lease_settle(&B, 300) == RADIO_ERR_TIMEOUT && B.state == RADIO_BUS_IDLE && B.lease == RADIO_LEASE_BT,
          "settle aborts a hung read and keeps the lease");
    CHECK(radio_bus_lease_collect(&B, RADIO_LEASE_BT, 2000) == RADIO_ERR_TIMEOUT && !B.lease, "the holder sees the abort");
    radio_bus_lease_read(&B, RADIO_LEASE_BT, a, buf, 64);
    radio_bus_reset_link(&B);
    CHECK(!B.lease && B.state == RADIO_BUS_IDLE, "a link reset clears the lease");
    F.in_txn = false;   // the power cycle a reset stands for
    CHECK(F.violations == 0, "no contract violations (%s)", F.first_violation);
}

int main(void) {
    test_cmd_word();
    test_swap_mode();
    test_window_cache();
    test_split();
    test_status();
    test_held();
    test_async_and_timeout();
    test_lease();
    fake_free(&F);
    return test_summary("radio_bus_test");
}
