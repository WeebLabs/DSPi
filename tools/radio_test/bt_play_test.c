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
// BTP_SIZE: the SBC-only BtPlay size, so a DSPI_BT_AAC build runs the same rings and prints the same lines.
#ifndef BTP_SIZE
#define BTP_SIZE sizeof(BtPlay)
#endif
#define PLAY_INIT(p, len) bt_play_init(p, g_mem, (len) - (uint32_t)BTP_SIZE)
static int16_t g_hist[PERIOD];

static BtPlay g_twin;
static uint64_t g_takes, g_pulls;

// The twin is a copy; with DSPI_BT_AAC its stage pointer must point at its own stage, and compares ignore it.
static void twin_of(const BtPlay *p) {
    memcpy(&g_twin, p, sizeof *p);
#ifdef DSPI_BT_AAC
    g_twin.sp = g_twin.stg;
#endif
}
static void from_twin(BtPlay *p) {
    memcpy(p, &g_twin, sizeof *p);
#ifdef DSPI_BT_AAC
    p->sp = p->stg;
#endif
}
static bool twin_same(const BtPlay *p) {
#ifdef DSPI_BT_AAC
    g_twin.sp = p->sp;
    bool same = memcmp(&g_twin, p, sizeof *p) == 0;
    g_twin.sp = g_twin.stg;
    return same;
#else
    return memcmp(&g_twin, p, sizeof *p) == 0;
#endif
}

static int32_t ref_mul_q28(int32_t a, int32_t b);

// The firmware's delivery (deliver_pull()): bt_play_take() and a copy straight from the stage when it
// covers the pull, else bt_play_pull(). Each take is checked against bt_play_pull() on a copy of the
// playout, followed by the delivery's old per-sample scale and peak: same input samples, same state.
static void deliver(BtPlay *p, int16_t *l, int16_t *r, uint32_t n, uint32_t now, Res *res) {
    twin_of(p);
    g_pulls++;
    int32_t rd = bt_play_take(p, n);
    if (rd < 0) {
        if (!twin_same(p)) res->take_diff++;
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
    bool same = twin_same(p);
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
#define MEM_RP2040 (9808u + (uint32_t)BTP_SIZE)

static uint32_t hr_bin_ref(int64_t v) {
    int64_t b = v > 0 ? (v + 127) / 128 : 0;
    return b < (int64_t)BT_HR_BINS - 1 ? (uint32_t)b : BT_HR_BINS - 1u;
}

// Headroom meter: surges far past what the RP2040 ring holds, so it overflows, cuts and trims, while the
// test counts samples in and out itself. The meter's fill must equal that count after every step.
static void headroom_check(uint32_t seed) {
    g_rng = seed;
    BtPlay *p = &g_play;
    CHECK(PLAY_INIT(p, MEM_RP2040), "init");
    memset(&bt_headroom, 0, sizeof bt_headroom);
    bt_headroom_clear();
    bt_play_start(p, 44100, 128, 0);
    uint8_t pkt[8 * SBC_TONE_FRAME_LEN];
    uint32_t ix = 0, t = 0;
    while (!bt_play_ready(p)) {
        for (unsigned i = 0; i < 8; i++) memcpy(pkt + i * SBC_TONE_FRAME_LEN, k_sbc_tone[ix++ % SBC_TONE_FRAMES], SBC_TONE_FRAME_LEN);
        bt_play_push(p, pkt, SBC_TONE_FRAME_LEN, 8, t);
    }
    int16_t l[BLOCK], r[BLOCK];
    int64_t in = 0, out = 0, q0 = queued_smp(p);
    bt_play_pull(p, l, r, BLOCK, t);   // FILL to RUN
    out += BLOCK;
    CHECK(p->state == BT_PLAY_RUN && bt_headroom.lost == 0 && !bt_headroom.settled, "running from a fresh fill, not yet settled");
    bt_headroom.settled = true;   // as if the servo had its reference: the windows count from here
    int64_t max_hi = INT64_MIN, max_lo = INT64_MIN, win_hi = 0, win_lo = 0;
    bool win_any = false;
    uint16_t hist_hi[BT_HR_BINS] = {0}, hist_lo[BT_HR_BINS] = {0};
    uint32_t windows = 0, bad = 0, steps = 0;
    int64_t cut_r[BT_HR_BINS] = {0}, smp_r[BT_HR_BINS] = {0};
    uint32_t n_r[BT_HR_BINS] = {0};
    double credit = 0.0;
    int64_t pulled = 0;
    for (int ms = 0; ms < 30000; ms++, t += 1000u) {
        int cyc = ms % 2000;   // each 2 s: 200 to 400 ms of audio at once, then 60 ms late and caught up
        double rate = 1.0;
        if (cyc == 0) credit += 44.1 * (200 + 100 * (seed % 3u));
        if (cyc >= 1000 && cyc < 1060) rate = 0.0;
        else if (cyc >= 1060 && cyc < 1120) rate = 2.0;
        credit += 44.1 * rate;
        while (credit >= 128.0) {   // a packet of 1 to 8 frames once enough audio is made
            unsigned k = 1u + rnd() % 8u;
            if (credit < 128.0 * k) k = (unsigned)(credit / 128.0);
            credit -= 128.0 * k;
            int64_t lo = (int64_t)p->top - queued_smp(p);   // the real fill for the deepest point
            if (lo > max_lo) max_lo = lo;
            if (!win_any || lo > win_lo) win_lo = lo;
            for (unsigned i = 0; i < k; i++) memcpy(pkt + i * SBC_TONE_FRAME_LEN, k_sbc_tone[ix++ % SBC_TONE_FRAMES], SBC_TONE_FRAME_LEN);
            bt_play_push(p, pkt, SBC_TONE_FRAME_LEN, (uint8_t)k, t);
            in += 128 * k;
            int64_t v = q0 + in - out - (int64_t)p->top;
            for (unsigned rr = 0; rr < BT_HR_BINS; rr++) {   // a playout cut back to top only past rr frames
                int64_t e = v - cut_r[rr];
                if (e <= 128 * (int64_t)rr) continue;
                cut_r[rr] += e;
                n_r[rr]++;
                smp_r[rr] += e;
            }
            if (v > max_hi) max_hi = v;
            if (!win_any || v > win_hi) win_hi = v;
            win_any = true;
            bad += (int64_t)queued_smp(p) + bt_headroom.lost != q0 + in - out;
        }
        for (int i = 0; i < STEPS; i++)
            if (!bt_play_decode_step(p)) break;
        for (int64_t want = (int64_t)(ms + 1) * 44100 / 1000; pulled < want;) {   // 44.1 samples a ms
            uint32_t n = want - pulled < BLOCK ? (uint32_t)(want - pulled) : BLOCK;
            bt_play_pull(p, l, r, n, t);
            out += n;
            pulled += n;
        }
        if (ms == 14100) {   // a pull pause: what it drops counts as removed, so the identity holds across it
            uint32_t q = queued_smp(p), want = q / 2u < 2500u ? q / 2u : 2500u;
            bt_play_pause(p, want);
            CHECK(p->state == BT_PLAY_RUN && bt_headroom.pauses == 1 && bt_headroom.pause_smp == want &&
                  queued_smp(p) == q - want, "pause of %u removes exactly that (queued %u to %u)", want, q, queued_smp(p));
        }
        bad += (int64_t)queued_smp(p) + bt_headroom.lost != q0 + in - out;
        CHECK(p->state == BT_PLAY_RUN, "no underrun in the headroom run (ms %d)", ms);
        if (p->state != BT_PLAY_RUN) return;
        uint32_t w0 = p->win_t;
        bt_play_tick(p, t);
        if (p->win_t != w0 && win_any) {
            windows++;
            hist_hi[hr_bin_ref(win_hi)]++;
            hist_lo[hr_bin_ref(win_lo)]++;
            win_any = false;
        }
        steps++;
    }
    const BtHeadroom *h = &bt_headroom;
    uint16_t capf = bt_play_capacity_frames(p, SBC_TONE_FRAME_LEN);
    printf("  headroom seed %u: highest %+.1f ms above top (ring room %u frames), deepest %.1f ms below, drops %u cuts %u "
           "(%u smp) windows %u\n", seed, h->max_hi / 44.1, capf - p->top / 128u, h->max_lo / 44.1, h->drops, h->cuts,
           h->cut_smp, h->windows);
    CHECK(bad == 0, "virtual fill equals samples in less samples out at every step (%u differ of %u)", bad, steps);
    CHECK(h->max_hi == max_hi && h->max_lo == max_lo, "highest %d (want %lld), deepest %d (want %lld)", h->max_hi,
          (long long)max_hi, h->max_lo, (long long)max_lo);
    CHECK(h->max_hi > (int32_t)(capf * 128u - p->top) + 20 * 128, "the excursion passes the ring by 20 frames or more");
    CHECK(p->st.fill_max <= capf + 2u, "while the real ring stays within its capacity (%u)", p->st.fill_max);
    CHECK(h->drops > 0 && h->cuts > 0 && h->cut_smp > 0 && p->st.overflow == h->drops, "the ring overflowed and was cut");
    CHECK(h->windows == windows && !memcmp(h->hist_hi, hist_hi, sizeof hist_hi) && !memcmp(h->hist_lo, hist_lo, sizeof hist_lo),
          "window histograms match (%u windows, %u counted)", windows, h->windows);
    CHECK(h->unders == 0, "no underrun counted");
    unsigned bad_r = 0;
    for (unsigned rr = 0; rr < BT_HR_BINS; rr++) bad_r += h->cuts_r[rr] != n_r[rr] || h->cut_smp_r[rr] != (uint32_t)smp_r[rr];
    CHECK(bad_r == 0, "candidate rooms: cuts and samples match the model (%u differ)", bad_r);
    CHECK(n_r[BT_HR_BINS - 1] > 0 && n_r[0] >= n_r[BT_HR_BINS - 1], "every surge passes the largest room");
    printf("    room 2 frames: %u cuts (the real playout: %u cuts, %u drops); room 40: %u cuts\n", h->cuts_r[2], h->cuts,
           h->drops, h->cuts_r[BT_HR_BINS - 1]);
    // A clear keeps the fill accounting but restarts the statistics.
    int32_t lost = h->lost;
    bt_headroom_clear();
    CHECK(h->lost == lost && h->settled && h->max_hi == INT32_MIN && h->windows == 0 && h->drops == 0 && h->pauses == 0 &&
          h->pause_smp == 0, "clear keeps the accounting");
    // An underrun restarts the accounting: the queue is gone, so nothing removed before counts.
    while (p->state == BT_PLAY_RUN) bt_play_pull(p, l, r, BLOCK, t);
    CHECK(p->state == BT_PLAY_UNDER && h->unders == 1, "underrun counted");
    for (unsigned i = 0; i < 8; i++) memcpy(pkt + i * SBC_TONE_FRAME_LEN, k_sbc_tone[ix++ % SBC_TONE_FRAMES], SBC_TONE_FRAME_LEN);
    for (int i = 0; i < 400 && p->state != BT_PLAY_RUN; i++) {   // silence pays the credit, then frames resume
        if (i % 3 == 0) bt_play_push(p, pkt, SBC_TONE_FRAME_LEN, 8, t);
        bt_play_decode_step(p);
        if (p->state != BT_PLAY_RUN) bt_play_pull(p, l, r, BLOCK, t);
    }
    CHECK(p->state == BT_PLAY_RUN && h->lost == 0, "running again with the count restarted");
}

// One output stop as main.c runs it. A flash write: the settle pulls with the radio unpolled (settle_ms),
// the blackout stops both (stop_ms), then muted pulls with the radio back (mute_ms). A bulk SET: a
// handler stall, then the mute. Either ends in the lock handshake: outputs drained, prefilled to TARGET
// over prefill_us, enabled. The radio delivers in iPhone bursts (phone_gap_us()), a backlog at most one
// packet per catch_ms. A ring that runs dry recovers as output_rings_pre_give() does: the writer skips
// the deficit plus its fill before the last block, in silence, counted even with no content yet. The
// stream starts with the outputs running dry, pulls once ready, then its own handshake. fix: FIX_GAP the
// pull gap check only, FIX_HOOKS the handshake hooks too, FIX_TRUEUP also the outputs' skip settled
// (skip_trueup()), FIX_ARM all of it charged only after a handshake finished (bt_audio.c s_armed).
enum { FIX_GAP, FIX_HOOKS, FIX_TRUEUP, FIX_ARM };
typedef struct {
    uint32_t settle_ms, stop_ms, mute_ms, prefill_us, catch_ms, events, period_ms;
    uint8_t  fix;
    bool     bursts, restart;   // restart: the flash write restarts the playout (bt_audio_flash_restart())
} PauseEv;

typedef struct {
    uint32_t cuts, drops, gaps, pauses, unders, silence;   // gaps: heard runs of 8 or more zero samples
    float    ref_before, ref_after, err_after;   // ms; err: estimator fill less ref
    int32_t  q_end, k_end;                       // queued and packets in at the end, against a run without events
    uint32_t trimmed;                            // samples cuts removed (whole frames)
    uint32_t start_late, start_silence;          // frames dropped late and silence samples before the events
    uint32_t fill_min;                           // lowest fill in frames from the first event on
    float    ppm_before, ppm_after;
    int      max_step;
} PauseRes;

typedef struct {   // bt_audio.c BtSel's pull bookkeeping, and the outputs' skip count
    uint32_t pull_us, drain_us, gap_us, cover_us, skipped, seen;
    int32_t  ahead;
    bool     armed, gate;   // gate: FIX_ARM
} PullSim;

static void sim_gap(BtPlay *p, PullSim *g, uint32_t t) {   // pull_gap()
    if (!g->gap_us || t - g->pull_us < g->gap_us || (g->gate && !g->armed) || p->state != BT_PLAY_RUN || p->ending) return;
    uint32_t m = bt_play_missed(t - g->pull_us, g->cover_us, p->rate);
    if (!m) return;
    bt_play_pause(p, (int32_t)m);
    g->ahead += (int32_t)m;
    g->pull_us = t - g->cover_us;
}

static void sim_trueup(BtPlay *p, PullSim *g) {   // skip_trueup()
    if (g->skipped == g->seen) return;
    int32_t d = (int32_t)(g->skipped - g->seen) - g->ahead;
    g->seen = g->skipped;
    g->ahead = 0;
    if (g->gate && !g->armed) return;
    if (d && !p->ending && (p->state == BT_PLAY_RUN || p->state == BT_PLAY_UNDER)) bt_play_pause(p, d);
}

static PauseRes pause_run(const PauseEv *ev) {
    BtPlay *p = &g_play;
    PauseRes pr;
    memset(&pr, 0, sizeof pr);
    memset(&bt_headroom, 0, sizeof bt_headroom);
    g_rng = 7u;
    CHECK(PLAY_INIT(p, MEM_RP2040), "init");
    const uint32_t rate = 44100u;
    const double pkt_us = 7.0 * 128.0 * 1e6 / rate;
    PullSim g = { 0, 0, 0, (TARGET + BLOCK / 2u) * 1000000u / rate, 0, 0, 0, false, ev->fix == FIX_ARM };
    const bool hooks = ev->fix != FIX_GAP, trueup = ev->fix >= FIX_TRUEUP;
    double deficit = 0.0;               // frames the outputs played past the last block
    uint32_t prewrite = UINT32_MAX;     // fill before the last block (UINT32_MAX: none since a reset)
    g.gap_us = g.cover_us + BT_PLAY_PAUSE_MARGIN_US;
    const uint64_t t_first = 12000000u, t_last = t_first + (uint64_t)(ev->events ? ev->events - 1u : 0u) * ev->period_ms * 1000u;
    const uint64_t t_end = t_first + 80000000u;   // every run the same length, events or not
    bt_play_start(p, rate, 128, 0);
    uint64_t t = 0, next_burst = 0, next_catch = 0, hs_at = 0, hs_t = 0, settle_end = 0;
    uint32_t settle = 0, settle_depth = 0, rs_pushed = 0, rs_ovf = 0, rs_trim = 0;   // bt_audio.c s_settle, s_rs_*
    int32_t rs_q = 0;
    uint64_t rs_t = 0;
    uint32_t k = 0, ix = 0, cuts0 = 0, drops0 = 0, unders0 = 0, sil0 = 0;
    double out_fill = 0.0;
    bool running = false, enabled = true, prefill = false, heard = true, radio_was = true, catching = false;
    uint32_t zrun = 0;
    int16_t prev = 0;
    for (; t < t_end; t += STEP_US) {
        uint64_t e0 = t < t_first ? t_first : t_first + (t - t_first) / (ev->period_ms * 1000u) * ev->period_ms * 1000u;
        if (e0 > t_last) e0 = t_last;
        uint64_t rel = t - e0, a = ev->settle_ms * 1000u, b = a + ev->stop_ms * 1000u, c = b + ev->mute_ms * 1000u;
        bool in_ev = ev->events && t >= t_first && rel < c + ev->prefill_us + 5000u;
        bool pulling = !in_ev || rel < a || rel >= b, radio = !in_ev || rel >= b;
        if (in_ev && rel < c) heard = false;
        if (t == t_first) {
            pr.start_late = p->st.late;
            pr.start_silence = p->st.silence_samples;
            p->st.fill_min = 0xFFFFu;
            pr.ppm_before = p->ppm;
            cuts0 = p->st.trimmed;
            drops0 = p->st.overflow;
            unders0 = p->st.under_events;
            sil0 = p->st.silence_samples;
            pr.ref_before = p->ref_ms;
            pr.gaps = 0;
        }
        if (ev->restart && in_ev && rel == a) {   // bt_audio_flash_restart(), before the blackout
            g.armed = false;
            g.ahead = 0;
            g.gap_us = g.cover_us + BT_PLAY_PAUSE_MARGIN_US;
            prefill = false;
            if (!settle) {
                rs_t = t;
                rs_q = p->state == BT_PLAY_RUN ? (int32_t)(bt_play_fill_samples(p) + (uint32_t)out_fill) : 0;
                rs_pushed = p->st.pushed;
                rs_ovf = p->st.overflow;
                rs_trim = p->st.trimmed;
                settle_depth = p->depth;
            }
            bt_play_restart(p);
            p->depth = 0;
            settle = 1;
            running = false;
        }
        if (settle && settle != 3) {   // settle_poll()
            if (p->state != BT_PLAY_FILL) settle = 0;
            else {
                if (p->depth) {
                    settle_depth = p->depth;
                    p->depth = 0;
                }
                if (settle == 1 && p->frames) {
                    settle = 2;
                    settle_end = t + 400000u;
                } else if (settle == 2 && t >= settle_end) {
                    p->st.overflow = rs_ovf;
                    p->st.trimmed = rs_trim;
                    int64_t keep = (int64_t)rs_q + (int64_t)(p->st.pushed - rs_pushed) * p->spf - (int64_t)(t - rs_t) * rate / 1000000;
                    bt_play_settled(p, settle_depth, keep < 0 ? 0 : (int32_t)keep);
                    g.gap_us = 0;
                    g.drain_us = (uint32_t)t;
                    prefill = true;
                    settle = 3;
                }
            }
        }
        bool hs_start = hs_at && t >= hs_at;
        if (((in_ev && rel >= c && rel < c + STEP_US && running) || hs_start) && enabled && (!prefill || settle == 3)) {   // the handshake drains
            bool owed = !g.gate || g.armed;
            hs_at = 0;
            hs_t = t;
            if (trueup && g.gap_us) sim_trueup(p, &g);
            g.armed = false;
            if (settle != 3 && hooks && owed && (p->state == BT_PLAY_RUN || p->state == BT_PLAY_UNDER) && !p->ending) {   // before the drain
                g.drain_us = (uint32_t)t + (uint32_t)((uint32_t)out_fill * 1000000u / rate);
                g.gap_us = 0;
                if (g.gate) bt_play_hold(p);
                prefill = true;
            }
            enabled = false;
            out_fill = 0.0;
            deficit = 0.0;
            prewrite = UINT32_MAX;
            heard = true;   // what the prefill holds plays first, from the mute's silence
            prev = 0;
            zrun = 8;
        }
        if (!enabled && out_fill >= TARGET && t >= hs_t + ev->prefill_us) {   // enable_outputs_in_sync()
            g.seen = g.skipped;
            g.ahead = 0;
            g.armed = p->state == BT_PLAY_RUN || p->state == BT_PLAY_UNDER;
            if (prefill) {   // bt_audio_prefill_end(), before the outputs start
                int64_t d = (int64_t)(int32_t)((uint32_t)t - g.drain_us) * rate / 1000000 + (int64_t)out_fill;
                if (settle == 3) {
                    int64_t q = bt_play_fill_samples(p);
                    d = (int64_t)(t - rs_t) * rate / 1000000 - rs_q - (int64_t)(p->st.pushed - rs_pushed) * p->spf + q + (int64_t)out_fill;
                    if (d > q - (int64_t)p->pkt) d = q > (int64_t)p->pkt ? q - (int64_t)p->pkt : 0;
                    int64_t room = (int64_t)BT_PLAY_STG - bt_play_stage_count(p);
                    if (d < -room) d = -room;
                    settle = 0;
                }
                bt_play_pause(p, (int32_t)d);
                g.pull_us = (uint32_t)t;
                g.gap_us = g.cover_us + BT_PLAY_PAUSE_MARGIN_US;
                g.seen = g.skipped;
                g.ahead = 0;
                prefill = false;
            }
            enabled = true;
        }
        // The radio: packets the phone sent by now, at its bursts, a backlog no faster than catch_ms.
        if (radio && !radio_was) {
            next_catch = t;
            catching = true;
        }
        radio_was = radio;
        bool burst = catching || !ev->bursts || t >= next_burst;
        if (ev->bursts && t >= next_burst) next_burst = t + (uint64_t)phone_gap_us();
        while (radio && burst && k * pkt_us <= (double)t) {
            if (catching && (k + 1u) * pkt_us + 30000.0 >= (double)t) catching = false;
            if (catching && t < next_catch) break;
            if (catching) next_catch = t + ev->catch_ms * 1000u;
            if (!prefill) sim_gap(p, &g, (uint32_t)t);   // media()
            uint8_t pkt[7 * SBC_TONE_FRAME_LEN];
            for (unsigned i = 0; i < 7; i++) memcpy(pkt + i * SBC_TONE_FRAME_LEN, k_sbc_tone[ix++ % SBC_TONE_FRAMES], SBC_TONE_FRAME_LEN);
            bt_play_push(p, pkt, SBC_TONE_FRAME_LEN, 7, (uint32_t)t);
            k++;
        }
        for (int i = 0; i < STEPS && bt_play_wants_decode(p); i++) {
            if (!bt_play_decode_step(p)) break;
        }
        if (!running && bt_play_ready(p)) {   // pulls start; the handshake comes on a later pass
            running = true;
            hs_at = t + 2000u;
        }
        if (ev->fix == FIX_HOOKS && in_ev && rel == a && g.gap_us)   // the build before's bt_audio_pull_stop()
            g.pull_us = (uint32_t)t + (uint32_t)((uint32_t)out_fill * 1000000u / rate) - g.cover_us;
        if (enabled) out_fill -= rate * STEP_US * 1e-6;
        if (out_fill < 0.0) {   // played out: the reader runs on into erased silence
            deficit -= out_fill;
            out_fill = 0.0;
        }
        if (trueup && g.gap_us) sim_trueup(p, &g);   // play_poll(), each pass
        if (running && pulling) {
            while (out_fill < TARGET) {
                int16_t l[BLOCK], r[BLOCK];
                uint32_t n = enabled ? BLOCK : (uint32_t)(TARGET - out_fill + 0.999);   // producer_block_bounds()
                if (n > BLOCK) n = BLOCK;
                if (prefill) {   // pull_slow(): the prefill is silence
                    memset(l, 0, sizeof l);
                } else {
                    sim_gap(p, &g, (uint32_t)t);   // deliver_pull()
                    bt_play_pull(p, l, r, n, (uint32_t)t);
                }
                g.pull_us = (uint32_t)t;
                if (enabled && deficit >= 1.0) {   // output_rings_pre_give(): one skip, in silence
                    uint32_t ref = prewrite != UINT32_MAX ? prewrite : (TARGET > n ? TARGET - n : 0u);
                    g.skipped += (uint32_t)deficit + ref;   // underrun_frames counts a fresh skip too
                    out_fill = (double)ref + (deficit - (uint32_t)deficit);
                    deficit = 0.0;
                }
                prewrite = (uint32_t)out_fill;
                if (heard)
                    for (unsigned i = 0; i < n; i++) {
                        int d = abs(l[i] - prev);
                        if (d > pr.max_step) pr.max_step = d;
                        prev = l[i];
                        if (l[i]) pr.gaps += zrun >= 8u;
                        zrun = l[i] ? 0u : zrun + 1u;
                    }
                out_fill += n;
            }
        }
        bt_play_tick(p, (uint32_t)t);
    }
    pr.q_end = (int32_t)queued_smp(p);
    pr.k_end = (int32_t)k;
    pr.cuts = p->st.trimmed - cuts0;
    pr.trimmed = pr.cuts * p->spf;
    pr.drops = p->st.overflow - drops0;
    pr.unders = p->st.under_events - unders0;
    pr.silence = p->st.silence_samples - sil0;
    pr.ref_after = p->ref_ms;
    pr.err_after = p->fill_ms - p->ref_ms;
    pr.pauses = bt_headroom.pauses;
    pr.fill_min = p->st.fill_min;
    pr.ppm_after = p->ppm;
    return pr;
}

// The level shift the events left, ms: the same arrivals (bursts do not depend on the events) and
// the same pulls since, so queued differs only by what the events added or removed.
static float pause_shift(const PauseRes *r, const PauseRes *base) {
    return (float)(r->q_end - base->q_end + (base->k_end - r->k_end) * 7 * 128) / 44.1f;
}

static void pause_print(const char *what, const PauseRes *r, const PauseRes *base) {
    printf("  %s: %u pauses, cuts %u drops %u unders %u silence %u smp, %u gaps heard, level %+.2f ms, ref %.2f to %.2f, "
           "servo error %+.2f ms (%+.2f without events), step %d\n", what, r->pauses, r->cuts, r->drops, r->unders, r->silence,
           r->gaps, pause_shift(r, base), r->ref_before, r->ref_after, r->err_after, base->err_after, r->max_step);
}

static void pause_clean(const PauseRes *r, const PauseRes *base, uint32_t events) {
    CHECK(r->cuts == 0 && r->drops == 0, "no cut and no overflow drop (%u cuts, %u drops)", r->cuts, r->drops);
    CHECK(r->unders == 0 && r->silence == 0, "no underrun and no playout silence (%u, %u samples)", r->unders, r->silence);
    CHECK(r->gaps == events, "one gap heard an event (%u for %u)", r->gaps, events);
    CHECK(fabsf(pause_shift(r, base)) <= 128.0f / 44.1f, "level back within a frame (%+.2f ms)", pause_shift(r, base));
    CHECK(r->ref_before > 0.0f && r->ref_after == r->ref_before, "reference unchanged (%.3f to %.3f)", r->ref_before, r->ref_after);
    CHECK(fabsf(r->err_after - base->err_after) <= 128.0f / 44.1f, "nothing more for the servo to chase (%+.2f ms, %+.2f without)",
          r->err_after, base->err_after);
    CHECK(r->max_step <= MAX_STEP, "every resume fades in (step %d)", r->max_step);
}

static void pause_checks(void) {
    PauseEv none = { 0, 0, 0, 0, 12, 0, 1000, FIX_GAP, true, false };
    PauseRes base = pause_run(&none);
    static const char *const fix_name[4] = { "gap check only", "hooks, no skip settle", "hooks and skip settle (the build before)",
                                             "settled once a handshake finished" };
    // Phase C: a flash write (30 ms settle, 45 ms blackout, 40 ms of muted pulls, 1.5 ms prefill), bursts.
    // Phase B: 40 bulk SETs in 60 s, each a 6 ms handler stall (the ring runs dry) and the handshake.
    PauseEv ev[2] = { { 30, 45, 40, 1500, 12, 10, 6000, FIX_GAP, true, false }, { 0, 6, 20, 1500, 12, 40, 1500, FIX_GAP, true, false } };
    for (int e = 0; e < 2; e++) {
        float per[4];
        for (uint8_t f = FIX_GAP; f <= FIX_ARM; f++) {
            ev[e].fix = f;
            PauseRes r = pause_run(&ev[e]);
            char what[96];
            snprintf(what, sizeof what, "%u %s, %s", ev[e].events, e ? "bulk SETs" : "flash writes", fix_name[f]);
            pause_print(what, &r, &base);
            per[f] = (pause_shift(&r, &base) + (float)r.trimmed / 44.1f) / (float)ev[e].events;   // cuts added back
            printf("    stream start: %u frames dropped late, %u samples of silence\n", r.start_late, r.start_silence);
            if (f == FIX_TRUEUP)
                CHECK(r.start_silence > 44100u / 10u && r.start_late > 30u, "the start's dry spell charged: silence and late drops (%u, %u)",
                      r.start_silence, r.start_late);
            if (f == FIX_ARM) {
                CHECK(r.start_silence == 0 && r.start_late == 0, "nothing charged at the start (%u, %u)", r.start_silence, r.start_late);
                pause_clean(&r, &base, ev[e].events);
            }
        }
        printf("    per event, cuts added back: %+.2f, %+.2f, %+.2f, %+.2f ms\n", per[0], per[1], per[2], per[3]);
        CHECK(per[1] > 2.5f, "without the skip settled each event leaves its recovery skip in the queue (%+.2f ms)", per[1]);
    }
    for (uint32_t catch_ms = 12; catch_ms <= 18; catch_ms += 6) {   // flash writes as shipped: restarts, a backlog fast or slow
        PauseEv fl = { 30, 45, 40, 1500, catch_ms, 10, 6000, FIX_ARM, true, true };
        PauseRes r = pause_run(&fl);
        char what[64];
        snprintf(what, sizeof what, "10 flash writes, restart, backlog a packet per %u ms", catch_ms);
        pause_print(what, &r, &base);
        printf("    lowest fill %u frames (%u without events), trim %+.2f to %+.2f ppm (%+.2f to %+.2f without)\n", r.fill_min,
               base.fill_min, r.ppm_before, r.ppm_after, base.ppm_before, base.ppm_after);
        CHECK(r.cuts == 0 && r.drops == 0 && r.unders == 0 && r.silence == 0, "restart: no cut, drop or underrun (%u, %u, %u, %u)",
              r.cuts, r.drops, r.unders, r.silence);
        CHECK(fabsf(r.ref_after - r.ref_before) <= 128.0f / 44.1f, "restart: reference back where it was (%.2f to %.2f)",
              r.ref_before, r.ref_after);
        CHECK(fabsf(r.ppm_after) <= fabsf(base.ppm_after) + 5.0f,   // the phone runs exact: 0 is right
              "restart: trim within 5 ppm of the run without events (%+.2f, %+.2f)", r.ppm_after, base.ppm_after);
        CHECK(r.fill_min + 3u >= base.fill_min, "restart: lowest fill as without events (%u, %u)", r.fill_min, base.fill_min);
        CHECK(r.gaps == fl.events && r.max_step <= MAX_STEP, "restart: one faded gap an event (%u, step %d)", r.gaps, r.max_step);
    }
    // A stop past the queue but within the depth: silence until the slow backlog lands (an underrun on
    // the way), the level still exact.
    PauseEv big = { 30, 250, 40, 1500, 12, 1, 6000, FIX_ARM, true, false };
    PauseRes r = pause_run(&big);
    pause_print("one 250 ms stop", &r, &base);
    CHECK(r.cuts == 0 && r.drops == 0 && fabsf(pause_shift(&r, &base)) <= 128.0f / 44.1f,
          "past the queue, still exact (%+.2f ms)", pause_shift(&r, &base));
    {   // below the threshold: nothing
        BtPlay *p = &g_play;
        uint32_t cover = TARGET * 1000000u / 44100u;
        CHECK(bt_play_missed(cover + BT_PLAY_PAUSE_MARGIN_US, cover, 44100) == 0, "a gap at the threshold misses nothing");
        CHECK(bt_play_missed(cover + BT_PLAY_PAUSE_MARGIN_US + 1u, cover, 44100) > 0, "past it, something");
        CHECK(bt_play_missed(0xFFFFFFF0u, cover, 44100) > 0 && bt_play_missed(0, cover, 44100) == 0, "unsigned gaps");
        CHECK(p->state == BT_PLAY_RUN, "running");
        twin_of(p);
        uint32_t pz = bt_headroom.pauses;
        bt_play_pause(p, 0);
        CHECK(twin_same(p) && bt_headroom.pauses == pz, "a pause of nothing changes nothing");
        {   // a handshake's hold: the window it falls in and the next good one do not reach the servo
            uint32_t used = p->st.windows_used, t0 = p->win_t;
            float ppm = p->ppm;
            bt_play_hold(p);
            for (int w = 1; w <= 2; w++) {
                p->win_any = true;
                bt_play_tick(p, t0 + (uint32_t)w * 1000000u);
            }
            CHECK(p->st.windows_used == used && p->ppm == ppm, "a hold keeps two windows from the servo (%u used)", p->st.windows_used - used);
            from_twin(p);
        }
        p->state = BT_PLAY_FILL;
        bt_play_pause(p, 5000);
        p->state = BT_PLAY_RUN;
        CHECK(twin_same(p), "a filling playout does not pause");
        uint32_t q = queued_smp(p);   // every size of pause is exact: inside the stage, the frame, the ring
        uint32_t sizes[4] = { 1u, bt_play_stage_count(p) + 1u, 300u, 3000u };
        for (int i = 0; i < 4; i++) {
            twin_of(p);
            bt_play_pause(p, sizes[i]);
            CHECK(p->state == BT_PLAY_RUN && queued_smp(p) == q - sizes[i], "pause of %u leaves %u (has %u)", sizes[i],
                  q - sizes[i], queued_smp(p));
            from_twin(p);
        }
    }
}

int main(int argc, char **argv) {
    int rounds = argc > 1 ? atoi(argv[1]) : 200000;
    printf("BtPlay %zu bytes; RP2040 ring %u frames, RP2350 ring %u frames of 119 B\n", (size_t)BTP_SIZE,
           (unsigned)((MEM_RP2040 - BTP_SIZE) / 121u), (unsigned)((27000u - BTP_SIZE) / 121u));
    ring_fuzz(rounds);
    for (uint32_t seed = 1; seed <= 3; seed++) headroom_check(seed);
    pause_checks();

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
            uint32_t capf = (uint32_t)((mems[m] - BTP_SIZE) / 121u) - 1u;   // 7-frame packets, 2 frames of room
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
