/*
 * bt_sbc_loss_test.c: SBC packet loss end to end. Tone frames go as RTP media packets into AVDTP
 * (bt_av_rx()), through the payload check and the loss count into the playout, the output clock following
 * the trim. Lost frames must keep media time: no underrun, the trim near zero, the queue where a clean run
 * keeps it, and the output on the clean run's samples outside the concealed spans.
 * See current_architecture.md "Bluetooth loss concealment". -DSBC_LOSS_IGNORE: the playout ignores counts.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "test_util.h"
#include "bt_host.h"
#include "bt_play.h"
#include "sbc_ref.h"

#define STEP_US  250u
#define STEPS    6
#define BLOCK    46u
#define TARGET   176u
#define WARM_S   10.0
#define LAP      3072u     // the tone repeats every 3,072 samples in every configuration
#define MAXF     192u
#define SLACK    256u      // per concealed span: the faded tail before it, the fade-in and decoder warm-up after

typedef struct {
    const char *name;
    SbcRefCfg c;
    unsigned per;          // frames a packet
    uint32_t ring;         // playout ring bytes: the RP2040 or the RP2350 span
} Cfg;

static const int k_rate[4] = { 16000, 32000, 44100, 48000 };
static Cfg g_c;
static uint8_t g_fr[MAXF][256];
static uint16_t g_flen, g_spf, g_nf;
static uint32_t g_rate;

// Two laps of a 70-cycle tone through the reference encoder; the second, warm lap loops seamlessly.
static void make_frames(const Cfg *c) {
    g_c = *c;
    int chs = c->c.mode ? 2 : 1;
    g_spf = (uint16_t)(c->c.blocks * c->c.subbands);
    g_nf = (uint16_t)(LAP / g_spf);
    g_rate = (uint32_t)k_rate[c->c.freq];
    g_flen = (uint16_t)sbc_ref_frame_len(&c->c);
    static int16_t pcm[LAP * 2];
    for (unsigned i = 0; i < LAP; i++) {
        int16_t s = (int16_t)lround(0.5 * 32767.0 * sin(2 * M_PI * 70.0 * i / LAP));
        for (int ch = 0; ch < chs; ch++) pcm[i * chs + ch] = s;
    }
    SbcRefEnc e;
    sbc_ref_enc_init(&e, &c->c);
    for (int lap = 0; lap < 2; lap++)
        for (unsigned f = 0; f < g_nf; f++) sbc_ref_encode(&e, pcm + f * g_spf * chs, g_fr[f]);
}

static BtPlay g_p;
static uint8_t g_ring[26208];
static BtHost g_h;
static uint32_t g_lost_rep, g_unsure_rep, g_reports, g_frames_in;

static void on_media(void *ctx, const uint8_t *f, uint16_t flen, uint8_t cnt) {
    (void)ctx;
    if (!f) {   // a loss report: flen is the count of frames lost, with BT_LOST_UNSURE
#ifdef BT_LOST_UNSURE
        g_reports++;
        g_lost_rep += flen & (uint16_t)~BT_LOST_UNSURE;
        g_unsure_rep += (flen & BT_LOST_UNSURE) != 0;
#ifndef SBC_LOSS_IGNORE
        bt_play_lost(&g_p, flen);
#endif
#endif
        return;
    }
    g_frames_in += cnt;
    bt_play_push(&g_p, f, flen, cnt, 0);
}

static void start(void) {
    bt_play_init(&g_p, g_ring, g_c.ring);
    bt_play_start(&g_p, g_rate, g_spf, 0);
    memset(&g_h, 0, sizeof g_h);
    g_h.ops.media = on_media;
    g_h.av.state = BT_AV_STREAMING;
    g_h.av.media = 1;
    g_lost_rep = g_unsure_rep = g_reports = g_frames_in = 0;
#ifdef DSPI_RADIO_BENCH
    bt_headroom_clear();
#endif
}

enum { TS_SAMPLES = 0, TS_MS, TS_FIXED };   // RTP time: samples, milliseconds, or never moving

typedef struct {
    const char *name;
    double dur_s;
    uint8_t ts;              // TS_*
    unsigned drop;           // every drop-th packet lost
    unsigned burst;          // every 10 s from 10 s on, this many packets in a row lost
    unsigned stall_ms;       // every 10 s from 10 s on, packets held this long, then sent at once
    unsigned outage_at_s, outage_pkts;   // once: this many packets in a row lost
    unsigned frag_every;     // every frag_every-th packet's first frame goes as two fragments (refused)
} Case;

typedef struct {
    int16_t *out;
    uint32_t resume_us;
    uint32_t n_out, cap, under, smp_n, fill_min, fill_max, late, overflow, trimmed, lost_pkts, frames_lost, events;
    double fill_sum, ppm_max, rec_max_ms;
} Res;

static uint16_t g_seq;
static void packet(uint8_t hdr, const uint8_t *d, uint16_t n, uint32_t ts, uint32_t now) {
    static uint8_t q[13 + 15 * 256];
    uint16_t seq = g_seq++;
    q[0] = 0x80;
    q[1] = 0x60;
    q[2] = (uint8_t)(seq >> 8);
    q[3] = (uint8_t)seq;
    for (unsigned i = 0; i < 4; i++) q[4 + i] = (uint8_t)(ts >> (24 - 8 * i));
    memcpy(q + 8, "TEST", 4);
    q[12] = hdr;
    memcpy(q + 13, d, n);
    g_h.now_us = now;
    bt_av_rx(&g_h, 0, q, (uint16_t)(13u + n));
}

static uint32_t rtp(const Case *c, uint64_t smp) {
    return c->ts == TS_SAMPLES ? (uint32_t)smp : c->ts == TS_MS ? (uint32_t)(smp * 1000u / g_rate) : 77u;
}

static Res run(const Case *c) {
    Res r;
    memset(&r, 0, sizeof r);
    r.cap = (uint32_t)(c->dur_s * g_rate * 1.01) + 50000u;
    r.out = calloc(r.cap, sizeof(int16_t));
    r.fill_min = UINT32_MAX;
    start();
    g_seq = 4000;
    const double pkt_us = g_c.per * g_spf * 1e6 / g_rate;
    uint32_t k = 0, under0 = 0, rec_at = 0, burst_left = 0, burst_per = 0, out_left = 0;
    bool out_done = false;
    uint32_t tail = 0;   // frames lost since the last packet sent: no later packet reveals them
    double out_fill = 0;
    bool running = false, prefilled = false;
    static uint8_t pay[15 * 256];
    for (uint64_t t = 0; t < (uint64_t)(c->dur_s * 1e6); t += STEP_US) {
        for (;;) {   // the phone: packet k carries frames k * per onwards
            double due = k * pkt_us;
            unsigned in10 = (unsigned)(due / 1000.0) % 10000u;
            if (c->stall_ms && due >= 10e6 && in10 < c->stall_ms) due += (c->stall_ms - in10) * 1000.0;
            if (due > (double)t) break;
            uint64_t f0 = (uint64_t)k * g_c.per;
            bool lose = c->drop && (k + 1) % c->drop == 0;
            unsigned p10 = (unsigned)(k * pkt_us / 10e6);
            if (c->burst && p10 && p10 != burst_per) {
                burst_per = p10;
                burst_left = c->burst;
            }
            if (burst_left) {
                burst_left--;
                lose = true;
            }
            if (c->outage_pkts && k * pkt_us >= c->outage_at_s * 1e6) {
                if (!out_done) {
                    out_left = c->outage_pkts;
                    out_done = true;
                }
                if (out_left) {
                    out_left--;
                    lose = true;
                } else if (!r.resume_us) {
                    r.resume_us = (uint32_t)t | 1u;
                }
            }
            bool frag = !lose && c->frag_every && k > 100 && k % c->frag_every == 0;
            unsigned skip = 0;
            if (lose) {
                r.lost_pkts++;
                r.frames_lost += g_c.per;
                r.events += !tail;
                tail += g_c.per;
                g_seq++;
            } else if (frag) {   // first frame in two fragments (start, then last), the rest as a packet
                uint16_t h = (uint16_t)(g_flen / 2u);
                const uint8_t *fr = g_fr[f0 % g_nf];
                packet(0x80 | 0x40 | 1u, fr, h, rtp(c, f0 * g_spf), (uint32_t)t);
                packet(0x80 | 0x20 | 0u, fr + h, (uint16_t)(g_flen - h), rtp(c, f0 * g_spf), (uint32_t)t);
                r.frames_lost++;
                r.events++;
                skip = 1;
            }
            if (!lose) {
                tail = 0;
                unsigned n = g_c.per - skip;
                for (unsigned i = 0; i < n; i++) memcpy(pay + i * g_flen, g_fr[(f0 + skip + i) % g_nf], g_flen);
                packet((uint8_t)n, pay, (uint16_t)(n * g_flen), rtp(c, (f0 + skip) * g_spf), (uint32_t)t);
            }
            k++;
        }
        for (int s = 0; s < STEPS && bt_play_wants_decode(&g_p); s++)
            if (!bt_play_decode_step(&g_p)) break;
        if (!running && bt_play_ready(&g_p)) running = true;
        if (running) {   // the output clock follows the trim, as the servo moves the PLL
            if (prefilled) out_fill -= g_rate * (1.0 + g_p.ppm * 1e-6) * STEP_US * 1e-6;
            while (out_fill < TARGET) {
                int16_t l[BLOCK], rr[BLOCK];
                uint32_t sil0 = g_p.st.silence_samples;
                bt_play_pull(&g_p, l, rr, BLOCK, (uint32_t)t);
                bool sil = g_p.st.silence_samples != sil0;
                for (unsigned i = 0; i < BLOCK && r.n_out < r.cap; i++) r.out[r.n_out++] = sil ? -32768 : l[i];
                out_fill += BLOCK;
            }
            prefilled = true;
        }
        bt_play_tick(&g_p, (uint32_t)t);
        uint32_t q = bt_play_fill_samples(&g_p);
        if (g_p.st.under_events != under0) {
            under0 = g_p.st.under_events;
            if (!rec_at) rec_at = (uint32_t)t | 1u;
        }
        if (rec_at && g_p.state == BT_PLAY_RUN && q + g_spf >= g_p.depth) {
            uint32_t from = r.resume_us > rec_at ? r.resume_us : rec_at;
            double ms = ((uint32_t)t - from) / 1000.0;
            if (ms > r.rec_max_ms) r.rec_max_ms = ms;
            rec_at = 0;
        }
        if (t >= (uint64_t)(WARM_S * 1e6) && g_p.state == BT_PLAY_RUN) {
            r.smp_n++;
            r.fill_sum += q;
            if (q < r.fill_min) r.fill_min = q;
            if (q > r.fill_max) r.fill_max = q;
            double a = g_p.ppm < 0 ? -g_p.ppm : g_p.ppm;
            if (a > r.ppm_max) r.ppm_max = a;
        }
    }
    if (tail) {
        r.frames_lost -= tail;
        r.lost_pkts -= tail / g_c.per;
        r.events--;
    }
    r.under = g_p.st.under_events;
    r.late = g_p.st.late;
    r.overflow = g_p.st.overflow;
    r.trimmed = g_p.st.trimmed;
    return r;
}

#define NOWHERE INT64_MAX
// The shift that puts a run's last stretch on the clean run's samples, 0 first: 0 is media time held,
// NOWHERE off the tone. The tone repeats within the lap, so only shift 0 means anything exact.
static int64_t place(const Res *clean, const Res *r) {
    uint32_t from = r->n_out - 30000u, len = 3000u;
    for (int32_t k = 0; k <= 2 * (int32_t)LAP; k++) {
        int32_t sh = k & 1 ? (k + 1) / 2 : -(k / 2);
        uint32_t i = 0;
        if ((int64_t)from + sh < 0 || from + sh + len > clean->n_out) continue;
        while (i < len && r->out[from + i] == clean->out[(uint32_t)((int32_t)from + sh) + i]) i++;
        if (i == len) return sh;
    }
    return NOWHERE;
}

// Samples off the clean run, in runs merged across gaps under 32 (a silent span can match a zero crossing).
typedef struct {
    uint32_t off, runs, last_off;
} Cmp;
static Cmp compare(const Res *clean, const Res *r) {
    Cmp m = { 0, 0, 0 };
    uint32_t n = r->n_out < clean->n_out ? r->n_out : clean->n_out, last = 0;
    bool in = false;
    for (uint32_t i = 0; i <= n; i++) {
        if (i < n && r->out[i] != clean->out[i]) {
            m.off++;
            m.last_off = last = i;
            in = true;
        } else if (in && (i == n || i - last >= 32u)) {
            in = false;
            m.runs++;
        }
    }
    return m;
}

static void report(const Case *c, const Res *r, const Cmp *m, int64_t at) {
    uint32_t conc = 0;
#if defined(DSPI_RADIO_BENCH) && defined(BT_LOST_UNSURE)
    conc = bt_headroom.concealed;
#endif
    printf("  %-40s %4.0f s: packets lost %u (frames %u, events %u), reported %u in %u (unsure %u), concealed %u; under %u "
           "late %u overflow %u trimmed %u; queue %u / %.0f / %u; |trim| max %.2f ppm; recovery max %.0f ms; off %u in %u "
           "runs, last %.1f s; place %lld\n",
           c->name, c->dur_s, r->lost_pkts, r->frames_lost, r->events, g_lost_rep, g_reports, g_unsure_rep, conc, r->under,
           r->late, r->overflow, r->trimmed, r->fill_min, r->smp_n ? r->fill_sum / r->smp_n : 0.0, r->fill_max, r->ppm_max,
           r->rec_max_ms, m ? m->off : 0, m ? m->runs : 0, m ? m->last_off / (double)g_rate : 0.0, (long long)at);
}

static void loss_case(const Case *c, const Res *clean) {
    Res r = run(c);
    Cmp m = compare(clean, &r);
    int64_t at = place(clean, &r);
    report(c, &r, &m, at);
    double mean = r.smp_n ? r.fill_sum / r.smp_n : 0, mean0 = clean->smp_n ? clean->fill_sum / clean->smp_n : 0;
    double ms = g_rate / 1000.0;
    uint32_t conc = g_lost_rep;
#if defined(DSPI_RADIO_BENCH) && defined(BT_LOST_UNSURE)
    conc = bt_headroom.concealed;
#endif
    CHECK(r.frames_lost > 0 && g_lost_rep == r.frames_lost && !g_unsure_rep && conc == g_lost_rep, "%s/%s: every lost frame "
          "reported and queued as silence (%u lost, %u reported, %u unsure, %u queued)", g_c.name, c->name, r.frames_lost,
          g_lost_rep, g_unsure_rep, conc);
    CHECK(r.under == 0 && r.late == 0 && r.overflow == 0 && r.trimmed == 0, "%s/%s: no underrun, late frame, overflow or "
          "trim (%u %u %u %u)", g_c.name, c->name, r.under, r.late, r.overflow, r.trimmed);
    CHECK(r.ppm_max <= 2.0, "%s/%s: trim inside +-2 ppm (%.2f)", g_c.name, c->name, r.ppm_max);
    CHECK(mean > mean0 - 2 * ms && mean < mean0 + 2 * ms, "%s/%s: queue mean %.0f within 2 ms of the clean run's %.0f",
          g_c.name, c->name, mean, mean0);
    CHECK(m.runs <= r.events && m.off <= r.frames_lost * g_spf + r.events * SLACK,
          "%s/%s: output on the clean run's samples outside the concealed spans (%u off in %u runs for %u events, %u "
          "frames; place %lld)", g_c.name, c->name, m.off, m.runs, r.events, r.frames_lost, (long long)at);
    free(r.out);
}

static void config(const Cfg *cfg, double long_s) {
    make_frames(cfg);
    printf("%s: %u B frames, %u samples, %u a packet, %u Hz, ring %u B\n", cfg->name, g_flen, g_spf, cfg->per, g_rate, cfg->ring);
    static const Case clean = { .name = "clean", .dur_s = 60 };
    Case cl = clean;
    cl.dur_s = long_s > 60 ? long_s : 60;
    Res c0 = run(&cl);
    report(&cl, &c0, NULL, 0);
    CHECK(c0.under == 0 && c0.ppm_max < 1.0 && !g_reports && c0.overflow == 0 && c0.trimmed == 0 && place(&c0, &c0) == 0,
          "%s: clean run: no underrun or cut, trim near zero, no loss reported, periodic", cfg->name);
    Case cs[] = {
        { .name = "1 in 1000 packets", .dur_s = long_s, .drop = 1000 },
        { .name = "1 in 50 packets", .dur_s = long_s, .drop = 50 },
        { .name = "5 in a row every 10 s", .dur_s = 60, .burst = 5 },
        { .name = "1 in 50, RTP time in ms", .dur_s = 60, .drop = 50, .ts = TS_MS },
        { .name = "1 in 50, RTP time fixed", .dur_s = 60, .drop = 50, .ts = TS_FIXED },
        { .name = "a fragmented frame every 300 packets", .dur_s = 60, .frag_every = 300 },
    };
    for (unsigned i = 0; i < sizeof cs / sizeof cs[0]; i++) loss_case(&cs[i], &c0);

    Case st = { .name = "250 ms stall every 10 s", .dur_s = 60, .stall_ms = 250 };
    Res r = run(&st);
    Cmp m = compare(&c0, &r);
    int64_t at = place(&c0, &r);
    report(&st, &r, &m, at);
    CHECK(r.under == 5 && r.rec_max_ms > 0 && r.rec_max_ms <= 1000.0 && at == 0 && m.runs <= 5 && r.ppm_max <= 50.0 &&
          !g_reports, "%s: stall: one underrun a stall (%u), back within a frame of depth in %.0f ms, media time held (%u runs "
          "off), trim %.2f", cfg->name, r.under, r.rec_max_ms, m.runs, r.ppm_max);
    free(r.out);

    Case ou = { .name = "outage of 60 packets", .dur_s = 40, .outage_at_s = 20, .outage_pkts = 60 };
    r = run(&ou);
    at = place(&c0, &r);
    report(&ou, &r, NULL, at);
    CHECK(g_reports == 1 && g_unsure_rep == 1 && g_lost_rep == 0 && r.under == 1 && at != NOWHERE && r.rec_max_ms < 1000.0,
          "%s: outage: reported as unknown, no silence inserted for it, one underrun, refilled within a second and on the tone",
          cfg->name);
    free(r.out);
    free(c0.out);
}

int main(int argc, char **argv) {
    double long_s = argc > 1 ? atof(argv[1]) : 180;
    // The shipping tone (16 blocks, 8 subbands, joint stereo, bitpool 53: 119 B) in both rings and packet
    // sizes, then other configurations from the reference encoder.
    static const Cfg cfgs[] = {
        { "119 B, 8 a packet, RP2040 ring", { 2, 16, 3, 0, 8, 53 }, 8, 9824 },
        { "119 B, 7 a packet, RP2350 ring", { 2, 16, 3, 0, 8, 53 }, 7, 26192 },
        { "48 kHz stereo bitpool 35, 6 a packet", { 3, 16, 2, 0, 8, 35 }, 6, 9824 },
        { "dual channel, 12 blocks, SNR, 5 a packet", { 2, 12, 1, 1, 8, 32 }, 5, 9824 },
        { "mono, 4 subbands, 8 blocks, 15 a packet", { 2, 8, 0, 0, 4, 24 }, 15, 9824 },
    };
    for (unsigned i = 0; i < sizeof cfgs / sizeof cfgs[0]; i++) config(&cfgs[i], i < 2 ? long_s : 60);
    return test_summary("bt_sbc_loss_test");
}
