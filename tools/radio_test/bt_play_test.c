/*
 * bt_play_test.c: Bluetooth playout (radio/bt_play.c) against simulated phones: the frame ring,
 * start bursts, jitter, stalls, underruns, late frames, the clock estimate, rate change and stop,
 * and an iPhone's measured arrival pattern. Clean output repeats exactly every 3,072 samples.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "test_util.h"
#include "../../firmware/DSPi/radio/bt_play.c"
#include "../../firmware/DSPi/radio/sbc_tone_frames.h"

#define PERIOD   (SBC_TONE_FRAMES * 128)
#define TARGET   176u    // output ring target, samples (4 ms)
#define BLOCK    46u     // bt_audio_deliver() at 44.1 kHz: block cap 46, batch 45
#define BATCH    45u
#define STEP_US  250u
#define STEPS    6       // decode steps per simulated main-loop pass
#define MAX_STEP 2700    // the -6 dBFS 1004.88 Hz tone steps 2,343 at most, plus 256 a sample in a fade

static uint32_t g_rng = 12345u;
static uint32_t rnd(void) {
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}
static double urand(void) { return (rnd() & 0xFFFFFF) / 16777216.0; }

// iPhone pattern (sub-plan section 14): the link opens every 10 to 80 ms, one time in ten 115 to
// 140 ms; every packet made since goes out 3 ms apart. Matches the measured gap histogram.
static double phone_gap_us(void) { return rnd() % 10u ? 10000.0 + urand() * 70000.0 : 115000.0 + urand() * 25000.0; }

typedef struct {
    double phone_ppm, jitter_ms, dur_s;
    double burst_ms;            // audio the phone sends at once when it starts
    double stall_at_s, stall_ms;
    int    stall_backlog;       // 1: the stalled packets arrive late in a burst; 0: they are never sent
    uint32_t mem;
    uint32_t rate;
    double stop_at_s;           // stop (deselect) mid-stream, then start again a second later
    int    phone;               // 8-frame packets in the iPhone pattern instead of jitter
} Sim;

typedef struct {
    BtPlayStats st;
    double ppm_end, ppm_absmax, fill_end_ms, ref_ms;
    double ppm_avg;             // our clock over the last third of the run
    int max_step, mismatches, compared;
    uint32_t depth, inline_dec, waits;
    uint32_t misaligned;        // blocks sent down the slow path only because the stage was off a block boundary
    uint32_t takes, take_diff;  // pulls served by bt_play_take(), and those that differed from bt_play_pull()
} Res;

static uint8_t g_mem[40000];
static BtPlay g_play;
#define PLAY_INIT(p, len) bt_play_init(p, g_mem, (len) - (uint32_t)sizeof(BtPlay))
static int16_t g_hist[PERIOD];

static BtPlay g_twin;
static uint64_t g_takes, g_pulls;

static int32_t ref_mul_q28(int32_t a, int32_t b);

// The firmware's delivery (deliver_pull()): bt_play_take() and a copy straight from the stage when it
// covers the pull, else bt_play_pull(). Each take is checked against bt_play_pull() on a copy of the
// playout, followed by the delivery's old per-sample scale and peak: same input samples, same state.
static void deliver(BtPlay *p, int16_t *l, int16_t *r, uint32_t n, uint32_t now, Res *res) {
    memcpy(&g_twin, p, sizeof *p);
    g_pulls++;
    int32_t rd = bt_play_take(p, n);
    if (rd < 0) {
        if (memcmp(&g_twin, p, sizeof *p) != 0) res->take_diff++;
        bt_play_pull(p, l, r, n, now);
        return;
    }
    int16_t l2[BLOCK], r2[BLOCK];
    int32_t ql[BLOCK], qr[BLOCK];
    float fl[BLOCK], fr[BLOCK];
    bt_play_pull(&g_twin, l2, r2, n, now);
    const int32_t gq = (1 << 28) + (int32_t)(n * 4099u), pk0 = (int32_t)(n * 61u);
    const float gf = 0.5f + (float)n / 64.0f;
    int32_t pq = bt_play_copy_q28(p, rd, n, ql, qr, gq, gq - 77, pk0);
    int32_t pf = bt_play_copy_f32(p, rd, n, fl, fr, gf, gf * 0.75f, pk0);
    int16_t pk = (int16_t)pk0;
    bool same = memcmp(&g_twin, p, sizeof *p) == 0;
    for (uint32_t i = 0; i < n; i++) {
        l[i] = p->stg[((uint32_t)rd + i) & (BT_PLAY_STG - 1u)][0];
        r[i] = p->stg[((uint32_t)rd + i) & (BT_PLAY_STG - 1u)][1];
        int16_t a = l2[i] < 0 ? (int16_t)-(l2[i] + 1) : l2[i], b = r2[i] < 0 ? (int16_t)-(r2[i] + 1) : r2[i];
        if (a > pk) pk = a;
        if (b > pk) pk = b;
        same = same && l[i] == l2[i] && r[i] == r2[i] && ql[i] == ref_mul_q28(l2[i] * 16384, gq) &&
               qr[i] == ref_mul_q28(r2[i] * 16384, gq - 77) && fl[i] == (float)l2[i] * (1.0f / 32768.0f) * gf &&
               fr[i] == (float)r2[i] * (1.0f / 32768.0f) * (gf * 0.75f);
    }
    res->takes++;
    g_takes++;
    if (!same || pq != pk || pf != pk) res->take_diff++;
}

// fast_mul_q28() as dsp_pipeline.c has it (RP2040), the reference for bt_play_q28().
static int32_t ref_mul_q28(int32_t a, int32_t b) {
    int32_t ah = a >> 16;
    uint32_t al = a & 0xFFFF;
    int32_t bh = b >> 16;
    uint32_t bl = b & 0xFFFF;
    int32_t high = ah * bh;
    int32_t mid1 = ah * bl;
    int32_t mid2 = al * bh;
    return high * 16 + ((mid1 + mid2) >> 12);   // high << 4, spelled without the shift of a negative
}

static Res run(const Sim *s) {
    BtPlay *p = &g_play;
    Res res;
    memset(&res, 0, sizeof res);
    CHECK(PLAY_INIT(p, s->mem), "init with %u bytes", s->mem);
    uint32_t rate = s->rate ? s->rate : 44100u;
    const unsigned per = s->phone ? 8u : 7u;
    const double pkt_us = per * 128 * 1e6 / (rate * (1.0 + s->phone_ppm * 1e-6));
    double open_t = 0.0;
    uint64_t t = 0, last_arr = 0, servo_t = 0;
    uint32_t k = 0, frame_ix = 0;
    double our_ppm = 0.0, out_fill = 0.0, avg_sum = 0.0;
    uint64_t avg_n = 0;
    bool running = false, prefilled = false, stopped = false;
    uint64_t n_out = 0, last_event = 0;
    uint32_t ev_sig = 0;
    int16_t prev = 0;
    bt_play_start(p, rate, 128, 0);
    while (t < (uint64_t)(s->dur_s * 1e6)) {
        // Phone side: packet k's send time, start burst, jitter and a stall.
        for (;;) {
            double ideal = k * pkt_us - s->burst_ms * 1000.0;
            if (ideal < k * 500.0) ideal = k * 500.0;
            double st0 = s->stall_at_s * 1e6, st1 = st0 + s->stall_ms * 1000.0;
            bool in_stall = s->stall_ms > 0 && ideal >= st0 && ideal < st1;
            if (in_stall && !s->stall_backlog) {   // never sent
                k++;
                frame_ix += per;
                continue;
            }
            double arr;
            if (s->phone) {
                while (ideal > open_t) open_t += phone_gap_us();
                arr = open_t > (double)last_arr + 3000.0 ? open_t : (double)last_arr + 3000.0;
            } else {
                arr = ideal + urand() * s->jitter_ms * 1000.0;
            }
            if (in_stall) arr = st1 + (ideal - st0) * 0.05;
            if (arr < (double)last_arr) arr = (double)last_arr;
            if (arr > (double)t) break;
            last_arr = (uint64_t)arr;
            uint8_t pkt[8 * SBC_TONE_FRAME_LEN];
            for (unsigned i = 0; i < per; i++) memcpy(pkt + i * SBC_TONE_FRAME_LEN, k_sbc_tone[(frame_ix + i) % SBC_TONE_FRAMES], SBC_TONE_FRAME_LEN);
            frame_ix += per;
            k++;
            bt_play_push(p, pkt, SBC_TONE_FRAME_LEN, (uint8_t)per, (uint32_t)t);
        }
        if (s->stop_at_s > 0 && !stopped && t >= (uint64_t)(s->stop_at_s * 1e6)) {
            stopped = true;
            bt_play_stop(p);
            running = prefilled = false;
            out_fill = 0;
            prev = 0;   // the pipeline fades before a deselect; this cut is the test's own
            CHECK(p->state == BT_PLAY_IDLE && bt_play_fill_samples(p) == 0, "stop empties the playout");
            uint8_t junk[SBC_TONE_FRAME_LEN];
            memcpy(junk, k_sbc_tone[0], sizeof junk);
            bt_play_push(p, junk, sizeof junk, 1, (uint32_t)t);
            CHECK(p->frames == 0, "nothing queues after a stop");
        }
        if (stopped && p->state == BT_PLAY_IDLE && t >= (uint64_t)((s->stop_at_s + 1.0) * 1e6)) {
            bt_play_start(p, rate, 128, (uint32_t)t);
            last_event = n_out;
        }
        for (int i = 0; i < STEPS && bt_play_wants_decode(p); i++) {
            bool off = p->cur_busy && !p->skip && !p->fade_in && (p->swr & (p->sub - 1u));
            if (!bt_play_decode_step(p)) break;
            res.misaligned += off;
        }
        // Device side as bt_audio_deliver(): outputs start once the playout is ready, then pull to
        // keep the target, copying what the stage holds and waiting unless the outputs run low.
        if (!running && bt_play_ready(p)) running = true;
        if (running) {
            if (prefilled) out_fill -= rate * (1.0 + our_ppm * 1e-6) * STEP_US * 1e-6;
            while (out_fill < TARGET) {
                int16_t l[BLOCK], r[BLOCK];
                uint32_t n = bt_play_pullable(p, BLOCK);
                if (n < BATCH) {
                    if (out_fill >= BATCH) {
                        res.waits++;
                        break;
                    }
                    res.inline_dec++;
                    n = BLOCK;
                }
                deliver(p, l, r, n, (uint32_t)t, &res);
                uint32_t sig = p->st.under_events + p->st.late + p->st.overflow + p->st.trimmed + p->st.silence_samples;
                if (sig != ev_sig) {
                    if (getenv("BTDBG")) printf("    t %.3f s: under %u late %u over %u trim %u sil %u fill %u state %d\n", t * 1e-6,
                        p->st.under_events, p->st.late, p->st.overflow, p->st.trimmed, p->st.silence_samples, bt_play_fill_samples(p), p->state);
                    ev_sig = sig;
                    last_event = n_out + n;
                }
                for (unsigned i = 0; i < n; i++, n_out++) {
                    int d = abs(l[i] - prev);
                    if (d > MAX_STEP && getenv("BTDBG"))
                        printf("    step %d at t %.4f s, sample %u of the block: %d -> %d, state %d fade_in %u under %u late %u trim %u\n", d,
                               t * 1e-6, i, prev, l[i], p->state, p->fade_in, p->st.under_events, p->st.late, p->st.trimmed);
                    if (d > res.max_step) res.max_step = d;
                    prev = l[i];
                    CHECK(l[i] == r[i], "channels match");
                    if (n_out >= last_event + 2 * PERIOD) {
                        res.compared++;
                        if (g_hist[n_out % PERIOD] != l[i]) res.mismatches++;
                    }
                    g_hist[n_out % PERIOD] = l[i];
                }
                out_fill += n;
            }
            prefilled = true;
        }
        {   // the poll gate skips bt_audio_poll() unless bt_play_tick_due(): a skipped tick must be a no-op
            bool due = bt_play_tick_due(p, (uint32_t)t);
            uint32_t w0 = p->win_t;
            bt_play_tick(p, (uint32_t)t);
            if (due != (p->win_t != w0))
                CHECK(false, "bt_play_tick_due() matches a window close at %llu us", (unsigned long long)t);
        }
        if (t - servo_t >= 75000u) {   // input_servo.c slews 0.5 ppm a tick toward the command
            servo_t = t;
            double d = p->ppm - our_ppm;
            our_ppm += d > 0.5 ? 0.5 : d < -0.5 ? -0.5 : d;
        }
        if (fabs(p->ppm) > res.ppm_absmax) res.ppm_absmax = fabs(p->ppm);
        if (t * 3 >= (uint64_t)(s->dur_s * 2e6)) {
            avg_sum += our_ppm;
            avg_n++;
        }
        if (p->state == BT_PLAY_IDLE && !stopped) break;
        t += STEP_US;
    }
    res.st = p->st;
    res.ppm_end = our_ppm;
    res.ppm_avg = avg_n ? avg_sum / (double)avg_n : 0.0;
    res.fill_end_ms = p->fill_ms;
    res.ref_ms = p->ref_ms;
    res.depth = p->depth;
    CHECK(res.misaligned == 0, "stage back on a block boundary after cuts and skips (%u blocks off it)", res.misaligned);
    CHECK(res.take_diff == 0 && res.takes > 0, "take matches the pull sample for sample (%u of %u takes differ)",
          res.take_diff, res.takes);
    return res;
}

// The iPhone pattern for dur_s: underruns per 10 s, the estimate, and clean output between events.
static Res phone_run(uint32_t mem, double ppm, double dur_s, uint32_t seed) {
    g_rng = seed;
    Sim s = { .phone_ppm = ppm, .dur_s = dur_s, .burst_ms = 400, .mem = mem, .phone = 1 };
    return run(&s);
}

static void report(const char *name, const Sim *s, const Res *r) {
    printf("  %-34s ppm %+6.1f (phone %+5.1f, |max| %5.1f)  fill %6.1f ms ref %6.1f  depth %u  under %u (%u smp) "
           "late %u over %u trim %u  step %d  repeat %d/%d  windows %u/%u  inline %u waits %u  avg %+.1f\n",
           name, r->ppm_end, s->phone_ppm, r->ppm_absmax, r->fill_end_ms, r->ref_ms, r->depth, r->st.under_events,
           r->st.under_samples, r->st.late, r->st.overflow, r->st.trimmed, r->max_step, r->mismatches, r->compared,
           r->st.windows_used, r->st.windows, r->inline_dec, r->waits, r->ppm_avg);
}

// Records of random length through the ring, against a copy of what went in.
static void ring_fuzz(int rounds) {
    BtPlay *p = &g_play;
    CHECK(PLAY_INIT(p, 6000), "init");
    bt_play_start(p, 44100, 128, 0);
    static uint8_t want[64][BT_PLAY_FRAME_MAX];
    static uint16_t want_n[64];
    unsigned qh = 0, qt = 0;
    int bad = 0;
    for (int i = 0; i < rounds; i++) {
        if (rnd() % 3 && qt - qh < 64) {
            uint16_t n = (uint16_t)(1 + rnd() % BT_PLAY_FRAME_MAX);
            uint8_t f[BT_PLAY_FRAME_MAX];
            for (unsigned j = 0; j < n; j++) f[j] = (uint8_t)rnd();
            if (ring_put(p, f, n)) {
                memcpy(want[qt % 64], f, n);
                want_n[qt % 64] = n;
                qt++;
            } else {
                bad += p->cap - p->used >= 2u * (n + 2u) + BT_PLAY_FRAME_MAX + 2u;   // refused with room to spare
            }
        } else if (qh != qt) {
            uint16_t n = 0;
            const uint8_t *f = ring_peek(p, &n);
            CHECK(f && n == want_n[qh % 64] && !memcmp(f, want[qh % 64], n), "record %u comes back intact", qh);
            ring_pop(p, n);
            qh++;
        }
        CHECK(p->frames == qt - qh, "frame count");
        CHECK(p->used <= p->cap, "used within capacity");
    }
    CHECK(bad == 0, "ring refused %d records it had room for", bad);
}

// BtPlay plus the target's ring: RP2040 radio arena 16,384 B, ring 9,808 B (bt_audio.c BT_LEASE_OFF).
#define MEM_RP2040 (9808u + (uint32_t)sizeof(BtPlay))

int main(int argc, char **argv) {
    int rounds = argc > 1 ? atoi(argv[1]) : 200000;
    printf("BtPlay %zu bytes; RP2040 ring %u frames, RP2350 ring %u frames of 119 B\n", sizeof(BtPlay),
           (unsigned)((MEM_RP2040 - sizeof(BtPlay)) / 121u), (unsigned)((27000u - sizeof(BtPlay)) / 121u));
    ring_fuzz(rounds);

    const uint32_t mems[2] = { MEM_RP2040, 27000u };
    for (int m = 0; m < 2; m++) {
        printf("arena span %u bytes\n", mems[m]);
        for (int sgn = -1; sgn <= 1; sgn += 2) {   // clock tracking with jitter
            Sim s = { .phone_ppm = 50.0 * sgn, .jitter_ms = 15.0, .dur_s = 900, .burst_ms = 0, .mem = mems[m] };
            Res r = run(&s);
            report(sgn > 0 ? "+50 ppm, 15 ms jitter" : "-50 ppm, 15 ms jitter", &s, &r);
            CHECK(r.st.under_events == 0, "no underrun");
            CHECK(fabs(r.ppm_end - s.phone_ppm) < 3.0, "trim converges: %.1f against %.1f", r.ppm_end, s.phone_ppm);
            CHECK(fabs(r.fill_end_ms - r.ref_ms) < 2.0, "fill back at its reference");
            CHECK(r.ppm_absmax <= BT_PLAY_TRIM_MAX, "trim bounded");
            CHECK(r.max_step <= MAX_STEP, "no discontinuity (step %d)", r.max_step);
            CHECK(r.mismatches == 0 && r.compared > 1000000, "clean output repeats exactly (%d of %d)", r.mismatches, r.compared);
        }
        {   // iPhone start: 400 ms of audio at once
            Sim s = { .phone_ppm = 20, .jitter_ms = 8, .dur_s = 120, .burst_ms = 400, .mem = mems[m] };
            Res r = run(&s);
            report("start burst 400 ms", &s, &r);
            CHECK(r.st.trimmed > 0, "burst trimmed");
            CHECK(r.st.under_events == 0, "no underrun after a burst");
            CHECK(r.max_step <= MAX_STEP, "no discontinuity");
            CHECK(r.mismatches == 0, "clean output repeats exactly");
        }
        {   // stall that the phone makes up with a burst: silence, late frames dropped, latency restored
            Sim s = { .phone_ppm = -30, .jitter_ms = 8, .dur_s = 200, .stall_at_s = 60, .stall_ms = 250,
                      .stall_backlog = 1, .mem = mems[m] };
            Res r = run(&s);
            report("250 ms stall, backlog burst", &s, &r);
            CHECK(r.max_step <= MAX_STEP, "fades at the underrun and the resume (step %d)", r.max_step);
            CHECK(r.mismatches == 0, "clean output repeats exactly");
            CHECK(fabs(r.ppm_avg - s.phone_ppm) < 7.0, "trim holds through a stall: %.1f against %.1f", r.ppm_avg, s.phone_ppm);
            CHECK(r.st.under_events <= 1, "one underrun at most");
        }
        {   // stall with the audio lost: silence, a fresh fill, no drift in latency
            Sim s = { .phone_ppm = 40, .jitter_ms = 8, .dur_s = 200, .stall_at_s = 60, .stall_ms = 600,
                      .stall_backlog = 0, .mem = mems[m] };
            Res r = run(&s);
            report("600 ms stall, audio lost", &s, &r);
            CHECK(r.st.under_events == 1, "one underrun");
            CHECK(r.max_step <= MAX_STEP, "no discontinuity");
            CHECK(r.mismatches == 0, "clean output repeats exactly");
            CHECK(fabs(r.fill_end_ms - r.ref_ms) < 5.0, "latency back at its reference");
        }
        {   // 48 kHz stream, then a deselect and a fresh start
            Sim s = { .phone_ppm = 10, .jitter_ms = 5, .dur_s = 60, .rate = 48000, .stop_at_s = 20, .mem = mems[m] };
            Res r = run(&s);
            report("48 kHz, stop and restart", &s, &r);
            uint32_t capf = (uint32_t)((mems[m] - sizeof(BtPlay)) / 121u) - 1u;   // 7-frame packets, 2 frames of room
            CHECK(r.depth == (mems[m] > 20000 ? 9600u : (capf - BT_PLAY_TOP_ROOM - 7u) * 128u), "depth in 48 kHz samples (%u)", r.depth);
            CHECK(r.st.under_events == 0, "no underrun across a stop");
            CHECK(r.max_step <= MAX_STEP, "no discontinuity");
        }
    }
    {   // the measured iPhone pattern: the estimate engages, and the deeper the ring the fewer underruns
        const struct { uint32_t mem; double max_per_10s; } c[] = { { 7300u, 25.0 }, { 7300u + 18u * 121u, 1.0 } };
        for (unsigned m = 0; m < 2; m++) {
            for (int sgn = -1; sgn <= 1; sgn += 2) {
                Res r = phone_run(c[m].mem, 40.0 * sgn, 600, 777u + m);
                double per10 = r.st.under_events * 10.0 / 600.0;
                Sim s = { .phone_ppm = 40.0 * sgn };
                char name[64];
                snprintf(name, sizeof name, "iPhone pattern, depth %u ms, %.1f/10 s", r.depth * 1000u / 44100u, per10);
                report(name, &s, &r);
                CHECK(r.st.windows_used * 2u > r.st.windows, "estimator uses most windows (%u of %u)", r.st.windows_used, r.st.windows);
                CHECK(fabs(r.ppm_avg - s.phone_ppm) < 3.0, "trim follows the phone: %.1f against %.1f", r.ppm_avg, s.phone_ppm);
                CHECK(per10 <= c[m].max_per_10s, "underruns %.1f per 10 s", per10);
                CHECK(r.max_step <= MAX_STEP, "no discontinuity (step %d)", r.max_step);
                CHECK(r.mismatches == 0, "clean output repeats exactly");
                CHECK(r.st.trimmed < 200u, "start burst trimmed, little after (%u)", r.st.trimmed);
            }
        }
    }
    {   // the phone suspends: what is queued plays out with a fade, then IDLE
        BtPlay *p = &g_play;
        PLAY_INIT(p, 7300);
        bt_play_start(p, 44100, 128, 0);
        for (int i = 0; i < 6; i++) {   // 7-frame packets, as a phone sends them
            uint8_t pkt[7 * SBC_TONE_FRAME_LEN];
            for (int j = 0; j < 7; j++) memcpy(pkt + j * SBC_TONE_FRAME_LEN, k_sbc_tone[(7 * i + j) % SBC_TONE_FRAMES], SBC_TONE_FRAME_LEN);
            bt_play_push(p, pkt, SBC_TONE_FRAME_LEN, 7, 0);
        }
        CHECK(bt_play_ready(p), "ready once filled");
        int16_t l[BLOCK], r[BLOCK], prev = 0;
        bt_play_pull(p, l, r, BLOCK, 0);
        prev = l[BLOCK - 1];
        bt_play_end(p);
        int max_step = 0, blocks = 0;
        while (p->state != BT_PLAY_IDLE && blocks < 1000) {
            bt_play_pull(p, l, r, BLOCK, 0);
            for (unsigned i = 0; i < BLOCK; i++) {
                if (abs(l[i] - prev) > max_step) max_step = abs(l[i] - prev);
                prev = l[i];
            }
            blocks++;
        }
        CHECK(p->state == BT_PLAY_IDLE, "suspend drains to IDLE");
        CHECK(prev == 0 && max_step <= MAX_STEP, "drain ends in a fade (step %d)", max_step);
        CHECK(p->st.played >= 39, "queued audio played (%u)", p->st.played);
    }
    printf("deliveries: %llu of %llu pulls served by bt_play_take(), each checked against bt_play_pull()\n",
           (unsigned long long)g_takes, (unsigned long long)g_pulls);
    CHECK(g_takes * 2u > g_pulls, "most deliveries take straight from the stage");
    {   // bt_play_q28() is fast_mul_q28(s << 14, g) bit for bit: every PCM16 sample, gains -12 to +12 dB and edges
        const int32_t g[] = { 0, 1, -1, 0xFFFF, 0x10000, 1 << 28, (1 << 28) + 12345, 67372036, 536870912,
                              1065134144, 1073741823, -(1 << 28), 0x7FFF0000 / 64 };
        uint32_t bad = 0;
        for (unsigned i = 0; i < sizeof g / sizeof g[0]; i++)
            for (int32_t v = -32768; v <= 32767; v++)
                bad += bt_play_q28(v, g[i]) != ref_mul_q28(v * 16384, g[i]);
        CHECK(bad == 0, "bt_play_q28 matches fast_mul_q28 (%u differ)", bad);
    }
    {   // the share added into cpu0_load: Q8 percent (25.6 per permille, rounded), never past 100 %
        const uint16_t in[] = { 0, 1, 2, 5, 183, 999, 1000, 1500, 0xFFFF };
        const uint16_t want[] = { 0, 26, 51, 128, 4685, 25574, 25600, 25600, 25600 };
        for (unsigned i = 0; i < sizeof in / sizeof in[0]; i++)
            CHECK(bt_play_cpu_q8(in[i]) == want[i], "cpu q8 of %u permille is %u", in[i], bt_play_cpu_q8(in[i]));
    }
    return test_summary("bt_play_test");
}
