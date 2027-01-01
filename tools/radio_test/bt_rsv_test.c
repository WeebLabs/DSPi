/*
 * bt_rsv_test.c: the send reserve's packet FIFO (radio/bt_rsv.c) in lent memory: order, wrap-around, the two
 * limits (bytes and units), "shut until half empty", and random steps against a model. The lent block is
 * allocated at its exact size, so the memory checker sees any byte read or written outside it.
 */
#include <stdlib.h>
#include <string.h>

#include "bt_rsv.h"
#include "test_util.h"

static uint8_t pat(uint32_t id, uint32_t i) { return (uint8_t)(id * 31u + i * 7u + 3u); }
static void fill(uint8_t *d, uint32_t id, uint16_t n) {
    for (uint16_t i = 0; i < n; i++) d[i] = pat(id, i);
}
static bool same(const uint8_t *d, uint32_t id, uint16_t n) {
    for (uint16_t i = 0; i < n; i++)
        if (d[i] != pat(id, i)) return false;
    return true;
}

static void t_none(void) {
    BtRsv v;
    uint8_t d[16] = { 0 }, o[16];
    uint32_t ts = 7;
    uint16_t u = 7;
    bt_rsv_set(&v, NULL, 1000, 0);
    CHECK(!bt_rsv_put(&v, 1, 1, d, 16) && !bt_rsv_next(&v, &ts, &u) && !v.count && !v.shut, "no memory: nothing is taken, nothing is there");
    bt_rsv_get(&v, o);
    uint8_t *m = malloc(8);
    bt_rsv_set(&v, m, 0, 0);
    CHECK(!bt_rsv_put(&v, 1, 1, d, 1) && !v.mem, "0 bytes are no memory");
    bt_rsv_set(&v, m, 8, 0);
    CHECK(!bt_rsv_put(&v, 1, 1, d, 1) && !v.shut, "memory that holds no packet: refused, and not shut for it");
    free(m);
}

static void t_order(void) {
    BtRsv v;
    uint8_t *m = malloc(1100), d[1017], o[1017];
    bt_rsv_set(&v, m, 1100, 0);
    for (uint16_t n = 1; n <= 1017; n++) {   // every length; the offsets walk through the block as they go
        uint32_t ts = 0;
        uint16_t u = 0;
        fill(d, n, n);
        CHECK(bt_rsv_put(&v, 1000u + n, (uint16_t)(n * 3u), d, n), "a packet of %u is taken", n);
        CHECK(bt_rsv_next(&v, &ts, &u) == n && ts == 1000u + n && u == n * 3u && v.count == 1 && v.fill == BT_RSV_HDR + n && v.units == n * 3u,
              "it waits with its time and units (%u)", n);
        memset(o, 0, sizeof o);
        bt_rsv_get(&v, o);
        CHECK(same(o, n, n) && !v.count && !v.fill && !v.units && !bt_rsv_next(&v, &ts, &u), "and comes out whole (%u)", n);
    }
    free(m);
    // Every start offset in a small block, with several packets across the wrap.
    for (uint32_t cap = 40; cap <= 64; cap += 24) {
        m = malloc(cap);
        for (uint32_t at = 0; at < cap; at++) {
            bt_rsv_set(&v, m, cap, 0);
            v.r = v.w = at;
            uint32_t id = 0, out = 0;
            for (int round = 0; round < 6; round++) {
                uint32_t took = 0;   // a store that never refuses must fail this test, not keep it running
                while (took <= cap && bt_rsv_put(&v, id, 1, (fill(d, id, (uint16_t)(1u + id % 9u)), d), (uint16_t)(1u + id % 9u))) id++, took++;
                CHECK(took <= cap / 9u + 1u, "block of %u from offset %u: it is full after %u packets", cap, at, took);
                v.shut = false;   // the limit rule has its own test
                while (v.count > 1) {
                    uint32_t ts = 0;
                    uint16_t u = 0, n = bt_rsv_next(&v, &ts, &u);
                    bt_rsv_get(&v, o);
                    CHECK(n == 1u + out % 9u && ts == out && same(o, out, n), "block of %u from offset %u: packet %u comes out as it went in", cap, at, out);
                    out++;
                }
            }
        }
        free(m);
    }
}

static void t_limits(void) {
    BtRsv v;
    uint8_t *m = malloc(1000), d[92], o[92];
    fill(d, 1, 92);
    // By bytes: ten packets of 100 fill it.
    bt_rsv_set(&v, m, 1000, 0);
    int n = 0;
    while (n < 100 && bt_rsv_put(&v, (uint32_t)n, 10, d, 92)) n++;
    CHECK(n == 10 && v.fill == 1000 && v.shut, "ten packets of 100 bytes fill 1000; the eleventh is refused and shuts it (%d)", n);
    for (int i = 0; i < 4; i++) bt_rsv_get(&v, o);
    CHECK(v.shut && !bt_rsv_put(&v, 0, 10, d, 92) && v.count == 6, "four out, 600 bytes held: still shut, though there is room");
    bt_rsv_get(&v, o);
    CHECK(!v.shut && bt_rsv_put(&v, 0, 10, d, 92), "half empty: open again");
    // By units: 55 may wait.
    bt_rsv_set(&v, m, 1000, 55);
    n = 0;
    while (n < 100 && bt_rsv_put(&v, (uint32_t)n, 10, d, 20)) n++;
    CHECK(n == 5 && v.units == 50 && v.shut, "ten units a packet, 55 may wait: five are taken (%d)", n);
    bt_rsv_get(&v, o);
    bt_rsv_get(&v, o);
    CHECK(v.shut && v.units == 30, "30 of 55 units held: still shut");
    bt_rsv_get(&v, o);
    CHECK(!v.shut && v.units == 20, "20 held, under half: open again");
    // Emptied with whatever waited.
    CHECK(bt_rsv_put(&v, 5, 10, d, 20) && v.count == 3, "three wait");
    bt_rsv_set(&v, m, 1000, 55);
    CHECK(!v.count && !v.fill && !v.units && !v.shut && v.mem == m && v.limit == 55, "set again: empty");
    bt_rsv_set(&v, NULL, 0, 0);
    CHECK(!v.mem && !v.cap && !bt_rsv_put(&v, 5, 10, d, 20), "taken back: none");
    free(m);
}

// The ADAT output's ring is what is lent on the board: uint32_t[576 * 8] in adat_output.c, 18,432 bytes. At the
// largest stream (48 kHz, bitpool 53, 119 bytes a frame of 128 samples) every packet that the 400 ms limit
// admits must fit, for every packet size from 3 frames up; with 1 or 2 frames a packet the bytes decide a
// little earlier.
static void t_adat_ring(void) {
    const uint32_t cap = 576u * 8u * 4u, limit = 48000u * 400u / 1000u, flen = 119u, spf = 128u;
    for (uint32_t k = 1; k <= 8; k++) {
        uint32_t rec = BT_RSV_HDR + 1u + k * flen, by_time = limit / (k * spf), by_bytes = cap / rec;
        uint32_t ms = (by_time < by_bytes ? by_time : by_bytes) * k * spf / 48u;
        if (k >= 3) CHECK(by_bytes >= by_time, "%u frames a packet: the %u packets of 400 ms fit in the ring (%u do)", k, by_time, by_bytes);
        CHECK(ms >= 380u && ms <= 400u, "%u frames a packet: %u ms wait at most", k, ms);
    }
}

// Random puts and gets against a plain list.
static void t_fuzz(int steps) {
    enum { MAXQ = 4096 };
    static struct { uint32_t ts, id; uint16_t units, n; } q[MAXQ];
    static uint8_t d[1017], o[1017];
    uint32_t head = 0, tail = 0, id = 1, puts = 0, refusals = 0, wraps = 0;
    BtRsv v;
    uint8_t *m = NULL;
    uint32_t cap = 0, limit = 0, fill_b = 0, units = 0;
    bool shut = false;
    bt_rsv_set(&v, NULL, 0, 0);
    for (int i = 0; i < steps; i++) {
        int k = rand() % 100;
        if (k < 2 || !m) {   // lent anew, or taken back
            free(m);
            m = NULL;
            cap = limit = 0;
            if (rand() % 8) {
                cap = 9u + (uint32_t)(rand() % (rand() % 2 ? 300 : 20000));
                limit = rand() % 3 ? 0u : 100u + (uint32_t)(rand() % 20000);
                m = malloc(cap);
            }
            bt_rsv_set(&v, m, cap, limit);
            head = tail = 0;
            fill_b = units = 0;
            shut = false;
        } else if (k < 55) {
            uint16_t n = (uint16_t)(1 + rand() % (rand() % 4 ? 60 : 1017)), u = (uint16_t)(rand() % 2000);
            fill(d, id, n);
            uint32_t was_w = v.w;
            bool fits = m && BT_RSV_HDR + n <= cap - fill_b && (!limit || units + u <= limit) && tail - head < MAXQ;
            bool want = fits && !shut;
            if (tail - head >= MAXQ) continue;
            bool got = bt_rsv_put(&v, id * 5u, u, d, n);
            CHECK(got == want, "step %d: a packet of %u with %u units is %s (held %u of %u bytes, %u of %u units, shut %d)", i, n, u, want ? "taken" : "refused",
                  fill_b, cap, units, limit, shut);
            if (!got && m && !shut && !fits && tail != head) shut = true;
            if (got) {
                q[tail % MAXQ].ts = id * 5u, q[tail % MAXQ].id = id, q[tail % MAXQ].units = u, q[tail % MAXQ].n = n;
                tail++;
                fill_b += BT_RSV_HDR + n;
                units += u;
                puts++;
                wraps += v.w < was_w;
            } else {
                refusals++;
            }
            id++;
        } else {
            uint32_t ts = 0;
            uint16_t u = 0, n = bt_rsv_next(&v, &ts, &u);
            if (head == tail) {
                CHECK(n == 0, "step %d: nothing waits, and nothing is offered", i);
                bt_rsv_get(&v, o);
                continue;
            }
            CHECK(n == q[head % MAXQ].n && ts == q[head % MAXQ].ts && u == q[head % MAXQ].units, "step %d: the oldest is next (%u bytes)", i, n);
            bool read = rand() % 16;   // else dropped unread
            bt_rsv_get(&v, read ? o : NULL);
            if (read) CHECK(same(o, q[head % MAXQ].id, n), "step %d: it comes out as it went in", i);
            fill_b -= BT_RSV_HDR + n;
            units -= u;
            head++;
            if (shut && fill_b <= cap / 2u && (!limit || units <= limit / 2u)) shut = false;
        }
        CHECK(v.count == tail - head && v.fill == fill_b && v.units == units && v.shut == shut, "step %d: %u packets, %u bytes, %u units, shut %d (has %u, %u, %u, %d)", i,
              tail - head, fill_b, units, shut, v.count, v.fill, v.units, v.shut);
    }
    free(m);
    if (steps >= 100000) CHECK(puts > 20000 && refusals > 1000 && wraps > 1000, "the random steps took %u packets, refused %u and wrapped %u times", puts, refusals, wraps);
}

int main(int argc, char **argv) {
    t_none();
    t_order();
    t_limits();
    t_adat_ring();
    t_fuzz(argc > 1 ? atoi(argv[1]) : 20000);
    return test_summary("bt_rsv_test");
}
