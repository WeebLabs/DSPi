/*
 * vban_recv_test.c: the VBAN receiver core (firmware/DSPi/radio/vban_recv.c) on the host: header checks,
 * the sender lock, reorder, loss with its fade, the timeout and gap holdoff, the ring's two spans, start-up
 * depth under bench-shaped arrivals, end-of-stream statistics, the clock estimate, and the read-out held
 * bit-identical to a frame-at-a-time reference.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "test_util.h"
#include "vban_recv.h"

#define FS 48000u
static uint8_t  g_u[4 * 8192], g_u2[4 * 4744];
static uint32_t g_map[(8192 + 4744 + 31) / 32];
static uint8_t  g_pkt[VB_HDR + 4 * VB_SPP_MAX];

static int16_t sample_at(uint32_t pos) { return (int16_t)(pos & 0x3FFFu); }

// A 16-bit stereo VBAN audio packet; its frame f carries samples counted from frame 0's first.
static uint16_t pkt(uint32_t f, uint16_t spp, const char *name, uint8_t rate_idx) {
    memset(g_pkt, 0, VB_HDR);
    memcpy(g_pkt, "VBAN", 4);
    g_pkt[4] = rate_idx;
    g_pkt[5] = (uint8_t)(spp - 1u);
    g_pkt[6] = 1;
    g_pkt[7] = 1;
    strncpy((char *)g_pkt + 8, name, 16);
    memcpy(g_pkt + 24, &f, 4);
    int16_t *s = (int16_t *)(void *)(g_pkt + VB_HDR);
    for (uint32_t i = 0; i < spp; i++) {
        s[2 * i] = sample_at(f * spp + i);
        s[2 * i + 1] = (int16_t)-sample_at(f * spp + i);
    }
    return (uint16_t)(VB_HDR + 4u * spp);
}

static void send(VbRecv *v, uint32_t src, uint16_t len, uint32_t now) {
    NetUdpRx u = { src, 0x0A000002u, 6980, VB_PORT, NULL, g_pkt, len, false };
    vb_udp(v, &u, now);
}

static void setup(VbRecv *v, uint32_t uf, uint32_t u2f, uint16_t lat_ms) {
    memset(v, 0, sizeof *v);
    v->u = g_u;
    v->u_frames = uf;
    v->u2 = u2f ? g_u2 : NULL;
    v->u2_frames = u2f;
    v->map = g_map;
    v->lat_ms = lat_ms;
    vb_start(v, 0);
}

// ---- reference: the read-out as one frame at a time, to hold the copying fast path to bit-identical ----

static uint32_t g_ref_map[(8192 + 4744 + 31) / 32];
static struct { uint32_t pulls, fast, bad; } g_cmp;

static const int16_t *ref_frame(const VbRecv *v, uint32_t i) {
    return (const int16_t *)(const void *)(i < v->u_frames ? v->u + 4u * i : v->u2 + 4u * (i - v->u_frames));
}
static bool ref_held(const VbRecv *v, uint32_t i) { return (v->map[i >> 5] >> (i & 31u)) & 1u; }
static void ref_step(VbRecv *v) {
    v->map[v->ri >> 5] &= ~(1u << (v->ri & 31u));
    v->rd++;
    if (++v->ri == v->n) v->ri = 0;
}

// The pull of a running playout; false if any frame was not a full-gain copy short of a ramp-down.
static bool ref_pull(VbRecv *v, int16_t (*o)[2], uint32_t n) {
    bool fast = true;
    uint32_t k = 0, g = v->g;
    while (k < n) {
        uint32_t look = n - k + VB_FADE, d = 0;
        for (uint32_t i = v->ri; d < look && ref_held(v, i); d++) i = i + 1 == v->n ? 0 : i + 1;
        uint32_t r = d < n - k ? d : n - k, gap = d < look ? d : 0u;
        for (uint32_t j = 0; j < r; j++, k++) {
            fast = fast && g == VB_FADE && (!gap || gap - j - 1u >= VB_FADE);
            const int16_t *f = ref_frame(v, v->ri);
            if (g < VB_FADE) g++;
            if (gap && gap - j - 1u < g) g = gap - j - 1u;
            o[k][0] = (int16_t)(g < VB_FADE ? f[0] * (int32_t)g >> 6 : f[0]);
            o[k][1] = (int16_t)(g < VB_FADE ? f[1] * (int32_t)g >> 6 : f[1]);
            ref_step(v);
        }
        if (k == n) break;
        fast = false;
        o[k][0] = o[k][1] = 0;
        g = 0;
        ref_step(v);
        k++;
    }
    v->g = (uint8_t)g;
    return fast;
}

// vb_pull(), checked against the reference whenever it reads out a running playout.
static void pull(VbRecv *v, int16_t (*o)[2], uint32_t n, uint32_t now, uint32_t cover_us) {
    static VbRecv r;
    static int16_t ro[192][2];
    bool cmp = v->state == VB_PL_RUN;
    if (cmp) {
        r = *v;
        r.map = g_ref_map;
        memcpy(g_ref_map, v->map, ((v->n + 31u) / 32u) * 4u);
        g_cmp.fast += ref_pull(&r, ro, n);
    }
    vb_pull(v, o, n, now, cover_us);
    if (!cmp) return;
    g_cmp.pulls++;
    if (memcmp(o, ro, n * sizeof o[0]) != 0 || r.g != v->g || r.rd != v->rd || r.ri != v->ri ||
        memcmp(g_ref_map, v->map, ((v->n + 31u) / 32u) * 4u) != 0)
        g_cmp.bad++;
}

static void cmp_report(const char *what) {
    printf("  read-out vs reference, %s: %u pulls, %u differ, %u (%.1f %%) all copied\n", what, (unsigned)g_cmp.pulls,
           (unsigned)g_cmp.bad, (unsigned)g_cmp.fast, g_cmp.pulls ? 100.0 * g_cmp.fast / g_cmp.pulls : 0.0);
    CHECK(g_cmp.pulls > 0 && g_cmp.bad == 0, "read-out bit-identical to the reference: %s", what);
    memset(&g_cmp, 0, sizeof g_cmp);
}

static void test_header(void) {
    VbHdr h;
    uint16_t len = pkt(7, 64, "Stream1", 3);
    CHECK(vb_parse(g_pkt, len, &h) == VB_H_OK && h.rate == 48000 && h.spp == 64 && h.ch == 2 && h.frame == 7, "good packet");
    CHECK(vb_parse(g_pkt, VB_HDR - 1, &h) == VB_H_BAD, "short");
    CHECK(vb_parse(g_pkt, len - 4, &h) == VB_H_BAD, "length disagrees with the header");
    pkt(7, 64, "Stream1", 16);
    CHECK(vb_parse(g_pkt, len, &h) == VB_H_OK && h.rate == 44100, "44.1 kHz");
    pkt(7, 64, "Stream1", 4);
    CHECK(vb_parse(g_pkt, len, &h) == VB_H_FORMAT, "96 kHz refused");
    pkt(7, 64, "Stream1", 21);
    CHECK(vb_parse(g_pkt, len, &h) == VB_H_BAD, "rate index out of the table");
    pkt(7, 64, "Stream1", 3);
    g_pkt[0] = 'X';
    CHECK(vb_parse(g_pkt, len, &h) == VB_H_BAD, "magic");
    pkt(7, 64, "Stream1", 3 | 0x40);
    CHECK(vb_parse(g_pkt, len, &h) == VB_H_OTHER, "text sub-protocol");
    pkt(7, 64, "Stream1", 3);
    g_pkt[7] = 0x11;
    CHECK(vb_parse(g_pkt, len, &h) == VB_H_FORMAT, "a codec other than PCM");
    pkt(7, 64, "Stream1", 3);
    g_pkt[6] = 0;   // mono: half the length
    CHECK(vb_parse(g_pkt, VB_HDR + 2u * 64, &h) == VB_H_FORMAT, "mono refused");
    pkt(7, 64, "Stream1", 3);
    g_pkt[7] = 2;   // 24-bit
    CHECK(vb_parse(g_pkt, VB_HDR + 6u * 64, &h) == VB_H_FORMAT, "24-bit refused");
    uint8_t want[16] = "Stream1", other[16] = "Stream12", none[16] = { 0 };
    CHECK(vb_name_match(h.name, want) && !vb_name_match(h.name, other) && !vb_name_match(h.name, none), "names");
}

static void test_lock_reorder_loss(void) {
    static VbRecv v;
    setup(&v, 8192, 4744, 20);
    uint16_t spp = 64, len;
    uint32_t t = 1000, us = 64u * 1000000u / FS;   // 1333 us a packet
    for (uint32_t f = 0; f < 20; f++, t += us) {
        len = pkt(f, spp, "Stream1", 3);
        send(&v, 0x0A000001u, len, t);
    }
    CHECK(v.live && v.st.packets == 20 && v.st.streams == 1, "locked: %u packets", (unsigned)v.st.packets);
    len = pkt(20, spp, "Stream1", 3);
    send(&v, 0x0A000009u, len, t);
    len = pkt(20, spp, "Other", 3);
    send(&v, 0x0A000001u, len, t);
    CHECK(v.st.foreign == 2 && v.st.packets == 20, "another sender or name is foreign");
    len = pkt(20, spp, "Stream1", 4);
    send(&v, 0x0A000001u, len, t);
    CHECK(v.st.refused == 1, "refused format counted");

    // Play it, then a run with packet 23 before 22, a duplicate, and packet 30 lost.
    int16_t o[192][2];
    bool ok = true;
    pull(&v, o, 48, t, 4000);   // sync
    CHECK(v.state == VB_PL_RUN && v.st.resyncs == 1, "sync");
    uint32_t lost_at = 30 * 64u, bad = 0;
    uint32_t order[] = { 20, 21, 23, 22, 22, 24, 25, 26, 27, 28, 29, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44 };
    for (unsigned k = 0; k < sizeof order / sizeof order[0]; k++, t += us) {
        len = pkt(order[k], spp, "Stream1", 3);
        send(&v, 0x0A000001u, len, t);
    }
    CHECK(v.st.reorder == 1 && v.st.dup == 1 && v.st.lost == 1, "reorder %u dup %u lost %u", (unsigned)v.st.reorder,
          (unsigned)v.st.dup, (unsigned)v.st.lost);
    // Pull to the end of packet 40: everything full scale except the fade into and out of packet 30.
    uint32_t base = v.base - v.c0 * 64u, pulled = 0;   // ring position of frame 0's first sample
    while (v.rd - base < 41u * 64u) {
        uint32_t p0 = v.rd - base;
        pull(&v, o, 48, t, 4000);
        for (uint32_t i = 0; i < 48; i++) {
            uint32_t p = p0 + i;
            int32_t g = 64, want, want_r;
            if (p >= lost_at && p < lost_at + 64u) g = 0;
            else if (p < lost_at && lost_at - p <= 64u) g = (int32_t)(lost_at - p - 1u);
            else if (p >= lost_at + 64u && p - (lost_at + 64u) < 64u) g = (int32_t)(p - (lost_at + 64u) + 1u);
            want = sample_at(p) * g >> 6;
            want_r = -sample_at(p) * g >> 6;
            if (pulled++ < 64u) continue;   // the sync's own fade-in
            if (o[i][0] != want || o[i][1] != want_r) {
                if (bad++ < 4) printf("  pos %u: %d want %d\n", (unsigned)p, o[i][0], (int)want);
                ok = false;
            }
        }
    }
    CHECK(ok, "loss fades down to the gap and up after it, the rest unchanged");
    CHECK(v.st.underruns == 1 && v.st.silent == 64, "one underrun, %u silent frames", (unsigned)v.st.silent);
    cmp_report("loss with fades");

    // Timeout: 2 s without the stream ends it; another sender then takes it.
    CHECK(vb_live(&v, v.last_us + VB_TIMEOUT_US - 1000) && !vb_live(&v, v.last_us + VB_TIMEOUT_US + 1000), "timeout");
    t += VB_TIMEOUT_US + 2000;
    len = pkt(5, spp, "Stream2", 16);
    send(&v, 0x0A000009u, len, t);
    CHECK(v.live && v.src == 0x0A000009u && v.rate == 44100 && v.st.streams == 2, "new sender after the timeout");
    // A counter jump back past the reorder window is a new stream from the same sender.
    len = pkt(6, spp, "Stream2", 16);
    send(&v, 0x0A000009u, len, t + 1000);
    len = pkt(500, spp, "Stream2", 16);
    send(&v, 0x0A000009u, len, t + 2000);
    len = pkt(10, spp, "Stream2", 16);
    send(&v, 0x0A000009u, len, t + 3000);
    CHECK(v.st.streams == 4, "restart by counter jump: %u streams", (unsigned)v.st.streams);
}

static void test_holdoff(void) {
    static VbRecv v;
    setup(&v, 8192, 0, 20);
    uint32_t t = 0;
    uint16_t len;
    for (uint32_t f = 0; f < 10; f++) {
        len = pkt(f, 256, "S", 3);
        t += f == 5 ? 150000u : 5333u;   // a 150 ms gap inside the first 5 s
        send(&v, 1, len, t);
    }
    CHECK(v.st.max_gap_us == 0 && v.st.hist[4] == 0, "gaps held off for 5 s");
    for (uint32_t f = 10; t < VB_HOLD_US + 500000u; f++) {
        len = pkt(f, 256, "S", 3);
        t += f == 1000 ? 30000u : 5333u;   // a 30 ms gap after them
        send(&v, 1, len, t);
    }
    CHECK(v.st.max_gap_us == 30000 && v.st.hist[2] == 1 && v.st.hist[4] == 0 && v.st.hist[0] > 0, "recorded after: max %u",
          (unsigned)v.st.max_gap_us);
}

// Steady play through many wraps of a ring split over two spans, the second span's end mid-packet.
static void test_two_spans(void) {
    static VbRecv v;
    setup(&v, 1000, 700, 20);
    CHECK(vb_max_ms(&v, FS) == (1700u - VB_MARGIN) * 1000u / FS, "most depth");
    uint32_t t = 0, us_pkt = 64u * 1000000u / FS, next = 0, f = 0, bad = 0, played = 0;
    int16_t o[48][2];
    bool synced = false;
    for (uint32_t step = 0; step < 60000; step++, t += 1000) {
        while ((int32_t)(t - next) >= 0) {
            uint16_t len = pkt(f++, 64, "S", 3);
            send(&v, 1, len, next);
            next += us_pkt + (f % 3 == 0);   // 1333.33 us
        }
        uint32_t p0 = v.rd - v.base + v.c0 * 64u;
        pull(&v, o, 48, t, 4000);
        vb_skipped(&v, 0);
        if (!synced) {
            synced = v.state == VB_PL_RUN;
            continue;
        }
        p0 = v.rd - 48u - v.base + v.c0 * 64u;
        for (uint32_t i = 0; i < 48; i++, played++)   // from the stream's first frame and its fade-in on
            if ((int32_t)(p0 + i) >= 64 && o[i][0] != sample_at(p0 + i) && (bad++ < 4 || bad % 500000 == 0))
                printf("  pos %u: %d want %d\n", (unsigned)(p0 + i), o[i][0], sample_at(p0 + i));
    }
    CHECK(synced && bad == 0 && v.st.underruns == 0 && v.st.resyncs == 1, "%u frames over %u wraps, %u wrong",
          (unsigned)played, (unsigned)(played / 1700u), (unsigned)bad);
    cmp_report("two-span wrap");
}

// The sender pauses 30 ms and goes on with the next counter: every later packet is 30 ms shallower, which
// the next clock window sees past VB_RESYNC_US. The playout fades, moves to the target depth and plays on.
static void test_resync(void) {
    static VbRecv v;
    setup(&v, 8192, 4744, 60);
    uint32_t t = 0, next = 0, f = 0, resync_at = 0;
    int16_t o[48][2];
    for (uint32_t step = 0; step < 6000; step++, t += 1000) {
        while ((int32_t)(t - next) >= 0) {
            uint16_t len = pkt(f++, 64, "S", 3);
            send(&v, 1, len, next);
            next += 1333u + (f % 3 == 0) + (f == 1500 ? 30000u : 0u);
        }
        pull(&v, o, 48, t, 4000);
        vb_skipped(&v, 0);
        vb_tick(&v, t);
        if (!resync_at && v.st.resyncs == 2) resync_at = t;
    }
    CHECK(v.st.resyncs == 2 && resync_at > 2000000u && resync_at < 4000000u && v.state == VB_PL_RUN,
          "one resync after the pause: %u at %u ms", (unsigned)v.st.resyncs, (unsigned)(resync_at / 1000u));
    CHECK(abs(v.err_us) < 2000, "back at the target depth: %d us", (int)v.err_us);
    cmp_report("resync");
}

// The sender's clock 100 ppm fast, the output's trimmed by the estimate; packets arrive up to 3 ms late.
static void test_clock(void) {
    static VbRecv v;
    setup(&v, 8192, 4744, 60);
    const double src_fs = FS * (1.0 + 100e-6), spp = 256;
    double t_send = 1000.0, t_pull = 1000.0, fill = 200.0, last_arr = 0;
    uint32_t f = 0, windows = 0, resyncs_after = 0;
    srand(1);
    int16_t o[192][2];
    for (double now = 1000.0; now < 900e6;) {
        double arr = t_send + (rand() % 3000);
        if (arr < last_arr) arr = last_arr;
        if (arr <= t_pull) {
            uint16_t len = pkt(f++, (uint16_t)spp, "S", 3);
            send(&v, 1, len, (uint32_t)arr);
            last_arr = arr;
            t_send += spp / src_fs * 1e6;
            now = arr;
            continue;
        }
        now = t_pull;
        double out_fs = FS * (1.0 + v.ppm * 1e-6);
        fill -= out_fs * 1e-3;   // 1 ms since the last pull
        uint32_t n = fill < 192.0 ? (uint32_t)(192.0 - fill) : 0u;
        if (n) {
            pull(&v, o, n, (uint32_t)now, (uint32_t)(fill / out_fs * 1e6));
            vb_skipped(&v, 0);
            fill += n;
        }
        if (vb_tick(&v, (uint32_t)now)) windows++;
        if (now > 400e6 && v.st.resyncs > 1 && !resyncs_after) resyncs_after = v.st.resyncs;
        t_pull += 1000.0;
    }
    printf("  clock: trim %.1f ppm, depth error %d us, %u windows, %u resyncs, %u underruns\n", v.ppm, (int)v.err_us,
           (unsigned)windows, (unsigned)v.st.resyncs, (unsigned)v.st.underruns);
    CHECK(fabsf(v.ppm - 100.0f) < 10.0f, "trim converges on the sender's 100 ppm: %.1f", v.ppm);
    CHECK(abs(v.err_us) < 8000, "depth held near the target: %d us", (int)v.err_us);
    CHECK(v.st.resyncs == 1 && v.st.underruns == 0, "no resync after the first, no underrun");
    cmp_report("clean stream, 900 s");
}

// The playout runs past the newest frame: a sender that stops after 1 s is no dropout once the timeout
// ends the stream, while one that stalls 100 ms and goes on is one underrun of the frames it missed.
static void end_run(VbRecv *v, uint32_t stall_us, uint32_t *pend_seen) {
    setup(v, 8192, 4744, 20);
    uint32_t t = 0, next = 0, f = 0;
    int16_t o[48][2];
    *pend_seen = 0;
    for (; t < 4000000u; t += 1000) {
        while ((int32_t)(t - next) >= 0 && (stall_us || next < 1000000u)) {
            uint16_t len = pkt(f++, 64, "S", 3);
            send(v, 1, len, next);
            next += 1333u + (f % 3 == 0) + (f == 750 ? stall_us : 0u);
        }
        if (!vb_live(v, t)) continue;
        pull(v, o, 48, t, 4000);
        vb_skipped(v, 0);
        vb_tick(v, t);
        if (v->pend > *pend_seen) *pend_seen = v->pend;
    }
}

static void test_end_of_stream(void) {
    static VbRecv v;
    uint32_t most;
    end_run(&v, 0, &most);
    printf("  sender stops: %u frames held pending at most, then %u underruns, %u silent, live %d\n", (unsigned)most,
           (unsigned)v.st.underruns, (unsigned)v.st.silent, v.live);
    CHECK(most > 90000u && !v.live && v.pend == 0 && v.st.underruns == 0 && v.st.silent == 0,
          "a stream's end is no dropout: the pending tail is dropped at the timeout");
    end_run(&v, 100000u, &most);
    printf("  sender stalls 100 ms: %u frames held pending at most, then %u underruns, %u silent, %u resyncs, live %d\n",
           (unsigned)most, (unsigned)v.st.underruns, (unsigned)v.st.silent, (unsigned)v.st.resyncs, v.live);
    CHECK(most > 3000u && v.live && v.pend == 0 && v.st.underruns == 1 && v.st.silent >= most,
          "a stall the stream comes back from counts once it does");
    cmp_report("stream end and stall");
}

// ---- start-up against the bench's arrival pattern and main.c's pull and prefill handshake ----

typedef struct {
    int32_t first[4];   // the first good windows' depth error, us
    float most_ppm;     // the trim's largest swing
    uint32_t resyncs, underruns, silent;
} StartRes;

static double frand(double a, double b) { return a + (b - a) * (double)rand() / RAND_MAX; }

// One packet every 5.33 ms at the sender's clock, arriving 1.5 to 3 ms later, except about once a second
// a 20 to 49 ms stall released as a burst. late_us: the stream's first packets are held that long and
// then come 2 ms apart until caught up (a waking station, as on the bench). The input waits selected,
// its mute hold over, when the stream starts at 30 ms: the handshake runs at the first packet.
static StartRes startup_run(double src_ppm, double late_us, unsigned seed, double secs) {
    static VbRecv v;
    setup(&v, 8192, 4744, 250);
    srand(seed);
    StartRes r = { { 0 }, 0, 0, 0, 0 };
    const double T = 192.0, cap = 96.0, pkt_us = 256.0 / (FS * (1.0 + src_ppm * 1e-6)) * 1e6;
    double now = 0, fill = T, t_send = 30000.0, stall_end = 0, last_arr = 0, next_arr;
    bool loading = true, prefilling = false, running = true;
    uint32_t f = 0, good = 0;
    int16_t o[192][2];
    // Arrival of packet f.
#define ARRIVAL()                                                                        \
    do {                                                                                 \
        double a = t_send + frand(1500.0, 3000.0);                                       \
        if (t_send < 30000.0 + late_us) a = 30000.0 + late_us + 2000.0 * f;              \
        if (a < stall_end) a = stall_end + 150.0;                                        \
        else if (rand() % 190 == 0) stall_end = a = a + frand(20000.0, 49000.0);         \
        if (a < last_arr + 100.0) a = last_arr + 100.0;                                  \
        next_arr = a;                                                                    \
    } while (0)
    ARRIVAL();
    while (now < secs * 1e6) {
        double dt = frand(50.0, 400.0), t = now + dt;
        while (next_arr <= t) {
            if (running) fill -= FS * (1.0 + v.ppm * 1e-6) * (next_arr - now) * 1e-6;
            if (fill < 0) fill = 0;
            now = next_arr;
            uint16_t len = pkt(f++, 256, "S", 3);
            send(&v, 1, len, (uint32_t)now);
            last_arr = now;
            t_send += pkt_us;
            ARRIVAL();
        }
        if (running) fill -= FS * (1.0 + v.ppm * 1e-6) * (t - now) * 1e-6;
        if (fill < 0) fill = 0;
        now = t;
        bool locked = vb_live(&v, (uint32_t)now) && v.rate == FS;
        // vban_deliver
        if (locked && fill < T) {
            double n = running ? cap : T - fill;
            if (n > cap) n = cap;
            uint32_t k = (uint32_t)n;
            if (k) {
                pull(&v, o, k, (uint32_t)now, (uint32_t)(fill * 1e6 / FS));
                vb_skipped(&v, 0);
                fill += k;
            }
        }
        // main.c's wireless handshake, then its servo
        if (locked && loading && !prefilling) {
            vb_hold(&v);
            fill = 0;
            running = false;
            loading = false;
            prefilling = true;
        }
        if (prefilling && fill >= T) {
            vb_resync(&v);
            running = true;
            prefilling = false;
        }
        if (!loading && !prefilling && vb_tick(&v, (uint32_t)now)) {
            if (good < 4) r.first[good] = v.err_us;
            good++;
        }
        if (fabsf(v.ppm) > fabsf(r.most_ppm)) r.most_ppm = v.ppm;
    }
#undef ARRIVAL
    r.resyncs = v.st.resyncs;
    r.underruns = v.st.underruns;
    r.silent = v.st.silent;
    return r;
}

static void test_startup(void) {
    static const double ppm[] = { -30.0, 0.0, 30.0 };
    for (int h = 0; h < 2; h++)
        for (unsigned i = 0; i < 3; i++) {
            StartRes r = startup_run(ppm[i], h ? 15000.0 : 0.0, 7u + i, 60.0);
            printf("  start-up%s, sender %+.0f ppm: first windows %d %d %d %d us, trim peak %+.1f ppm, %u resyncs, "
                   "%u underruns, %u silent\n", h ? " with the first packets 15 ms late" : "", ppm[i], (int)r.first[0],
                   (int)r.first[1], (int)r.first[2], (int)r.first[3], r.most_ppm, (unsigned)r.resyncs,
                   (unsigned)r.underruns, (unsigned)r.silent);
            bool near = true;
            for (int k = 0; k < 4; k++) near = near && abs(r.first[k]) <= 2000;
            CHECK(near, "first windows within 2 ms of the target");
            CHECK(fabsf(r.most_ppm) <= 50.0f, "trim within 50 ppm: %+.1f", r.most_ppm);
            cmp_report("bench-shaped clean stream, 60 s");
        }
}

int main(void) {
    test_header();
    test_startup();
    test_lock_reorder_loss();
    test_holdoff();
    test_two_spans();
    test_resync();
    test_end_of_stream();
    test_clock();
    return test_summary("vban_recv_test");
}
