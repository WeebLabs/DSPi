/*
 * bt_aac_loss_test.c: AAC packet loss end to end. Apple's vectors go as RTP media packets into AVDTP
 * (bt_av_rx(), as the bench injector sends them), through element assembly and the loss count into
 * the playout with the real decoder, the output clock following the trim. Lost elements must keep
 * media time: no underrun, the trim near zero, the queue where a clean run keeps it and the output
 * on the same reference samples. See current_architecture.md "Bluetooth loss concealment".
 */
#include <stdlib.h>
#include <string.h>

#include "test_util.h"
#include "bt_host.h"
#include "bt_play.h"

#define MAXF     400
#define STEP_US  250u
#define STEPS    6
#define BLOCK    46u
#define TARGET   176u
#define FW_RING  12312u
#define WARM_S   10.0

static const uint8_t k_smc[9] = { 0x47, 0xFC, 0x00, 0x00, 0xB0, 0x90, 0x80, 0x03, 0x00 };
static const uint8_t k_cfg[6] = { 0x80, 0x01, 0x04, 0x83, 0xE8, 0x00 };   // the iPhone's AAC element

typedef struct {
    unsigned n;
    uint8_t *rec[MAXF];
    uint16_t len[MAXF];
    int16_t *loop;   // left channel of a second decode lap: what the output plays once warmed up
} Vec;
static Vec g_v;

// The CBR vector in the iPhone's LATM form, and its decode (second lap, so every frame has history).
static bool load(const char *dir) {
    char path[512];
    snprintf(path, sizeof path, "%s/bench_a44_st_256cbr.aac", dir);
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    static uint8_t buf[400000];
    size_t sz = fread(buf, 1, sizeof buf, f);
    fclose(f);
    for (size_t p = 0; p + 7 <= sz && g_v.n < MAXF;) {
        unsigned hdr = (buf[p + 1] & 1) ? 7u : 9u;
        unsigned fl = (unsigned)((buf[p + 3] & 3) << 11 | buf[p + 4] << 3 | buf[p + 5] >> 5), raw = fl - hdr, o = 9;
        uint8_t *r = malloc(raw + 16);
        memcpy(r, k_smc, 9);
        for (unsigned i = 0; i < raw / 255u; i++) r[o++] = 0xFF;
        r[o++] = (uint8_t)(raw % 255u);
        memcpy(r + o, buf + p + hdr, raw);
        g_v.rec[g_v.n] = r;
        g_v.len[g_v.n++] = (uint16_t)(o + raw);
        p += fl;
    }
    static AacDec d;
    static AacTables t;
    memcpy(&t, &aac_tables_rom, sizeof t);
    aac_dec_init(&d, &t, 4, 2);
    AacLatm l;
    aac_latm_init(&l, 4, 2);
    g_v.loop = calloc((size_t)g_v.n * AAC_FRAME, sizeof(int16_t));
    int16_t o[AAC_FRAME * 2];
    for (unsigned k = 0; k < 2u * g_v.n; k++) {
        AacBits b;
        unsigned i = k % g_v.n;
        aac_bits_init(&b, g_v.rec[i], g_v.len[i], 0, g_v.len[i]);
        int r = aac_latm_parse(&l, &b);
        if (r >= 0) r = aac_dec_begin(&d, &b);
        while (r >= 0 && (r = aac_dec_step(&d)) > 0) {
        }
        for (unsigned j = 0; j < AAC_FRAME; j += 64u) aac_dec_output(&d, o + j * 2u, 64);
        if (k >= g_v.n)
            for (unsigned j = 0; j < AAC_FRAME; j++) g_v.loop[(size_t)i * AAC_FRAME + j] = o[2 * j];
    }
    return g_v.n > 300;
}

// The playout as bt_audio.c lays out an AAC stream, fed by the host's media_aac.
static BtPlay g_p;
static AacDec g_dec;
static AacTables g_tab;
static int16_t g_stg[BT_PLAY_AAC_STG][2];
static BtAac g_a;
static uint8_t g_ring[FW_RING];
static uint8_t g_span[16 * (BT_PLAY_FRAME_MAX + 2u)];
static BtHost g_h;
static uint32_t g_lost_rep, g_unsure_rep, g_bad_order;

static void on_media_aac(void *ctx, const uint8_t *d, uint16_t n, uint16_t need, uint8_t flags) {
    (void)ctx;
    if ((flags & BT_AAC_LOST) && g_a.open) g_bad_order++;   // the host aborts first; a count never lands mid-element
    if (flags & BT_AAC_LOST) {
        g_lost_rep += need & 0x7FFFu;
        g_unsure_rep += (need & BT_AAC_UNSURE) != 0;
    }
    bt_play_push_aac(&g_p, d, n, need, flags, 0);
}

static void start(void) {
    bt_play_init(&g_p, g_span, sizeof g_span);
    bt_aac_setup(&g_a, &g_dec, g_stg, &g_tab, &aac_tables_rom, 4, 2, 256000);
    bt_play_codec(&g_p, &g_a, g_ring, FW_RING);
    bt_play_start(&g_p, 44100, AAC_FRAME, 0);
    memset(&g_h, 0, sizeof g_h);
    g_h.ops.media_aac = on_media_aac;
    g_h.av.state = BT_AV_STREAMING;
    g_h.av.media = 1;
    g_h.av.codec = BT_CODEC_AAC;
    memcpy(g_h.av.aac, k_cfg, sizeof k_cfg);
    aac_latm_init(&g_h.av.latm, 4, 2);
    g_h.av.smc_all = true;
    g_lost_rep = g_unsure_rep = g_bad_order = 0;
}

typedef struct {
    const char *name;
    double dur_s;
    unsigned parts;          // packets per element
    bool ts_samples;         // RTP time in samples, else the iPhone's milliseconds
    unsigned drop;           // every drop-th packet lost
    unsigned burst;          // every 10 s from 10 s on, this many packets in a row lost
    unsigned stall_ms;       // every 10 s from 10 s on, packets held this long, then sent at once
    unsigned outage_at_s, outage_pkts;   // once: this many packets in a row lost
    const unsigned *frag_drop;           // fragment indices to lose, one element each, at elements frag_at[i]
    const unsigned *frag_at;
} Case;

typedef struct {
    int16_t *out;
    uint32_t resume_us;      // when packets came back after a one-off outage, 0 none
    uint32_t n_out, cap, under, smp_n, fill_min, fill_max, late, overflow, trimmed, lost_pkts, elems_lost;
    double fill_sum, ppm_max, rec_max_ms;
    int64_t offset;          // reference sample minus output index at the end, -1 none
} Res;

static uint16_t g_seq;
static void packet(const uint8_t *d, uint16_t n, uint32_t ts, uint32_t now, bool lose) {
    static uint8_t q[1700];
    uint16_t seq = g_seq++;
    if (lose) return;
    q[0] = 0x80;
    q[1] = 0x60;
    q[2] = (uint8_t)(seq >> 8);
    q[3] = (uint8_t)seq;
    for (unsigned i = 0; i < 4; i++) q[4 + i] = (uint8_t)(ts >> (24 - 8 * i));
    memcpy(q + 8, "TEST", 4);
    memcpy(q + 12, d, n);
    g_h.now_us = now;
    bt_av_rx(&g_h, 0, q, (uint16_t)(12u + n));
}

static int64_t locate(const Res *r, uint32_t from, uint32_t len) {
    uint32_t lap = g_v.n * AAC_FRAME;
    for (uint32_t at = 0; at < lap; at++) {
        uint32_t i = 0;
        while (i < len && from + i < r->n_out && r->out[from + i] == g_v.loop[(at + i) % lap]) i++;
        if (i == len) return at;
    }
    return -1;
}

static Res run(const Case *c) {
    Res r;
    memset(&r, 0, sizeof r);
    r.cap = (uint32_t)(c->dur_s * 44100.0 * 1.01) + 50000u;
    r.out = calloc(r.cap, sizeof(int16_t));
    r.fill_min = UINT32_MAX;
    start();
    g_seq = 4000;
    const double frame_us = AAC_FRAME * 1e6 / 44100.0;
    uint32_t k = 0, pk = 0, fa = 0, under0 = 0, rec_at = 0;
    double out_fill = 0;
    bool running = false, prefilled = false;
    for (uint64_t t = 0; t < (uint64_t)(c->dur_s * 1e6); t += STEP_US) {
        for (;;) {   // the phone
            double due = k * frame_us;
            unsigned in10 = (unsigned)(due / 1000.0) % 10000u;
            if (c->stall_ms && due >= 10e6 && in10 < c->stall_ms) due += (c->stall_ms - in10) * 1000.0;
            if (due > (double)t) break;
            unsigned i = k % g_v.n, parts = c->parts ? c->parts : 1u;
            uint32_t ts = c->ts_samples ? k * AAC_FRAME : (uint32_t)((uint64_t)k * AAC_FRAME * 1000u / 44100u);
            bool frag_hit = c->frag_at && c->frag_at[fa] && k == c->frag_at[fa];
            bool any = false;
            for (unsigned j = 0; j < parts; j++) {
                uint16_t a = (uint16_t)(g_v.len[i] * j / parts), b = (uint16_t)(g_v.len[i] * (j + 1) / parts);
                bool lose = (c->drop && (pk + 1) % c->drop == 0) || (frag_hit && j == c->frag_drop[fa]);
                unsigned p10 = (unsigned)(k * frame_us / 10e6);
                static unsigned burst_left, burst_per;
                if (pk == 0) burst_left = burst_per = 0;
                if (c->burst && p10 != burst_per) {
                    burst_per = p10;
                    burst_left = c->burst;
                }
                if (c->burst && burst_left) {
                    burst_left--;
                    lose = true;
                }
                if (c->outage_pkts && k * frame_us >= c->outage_at_s * 1e6 && pk < 1000000u) {
                    static uint32_t out_left = 0, out_done = 0;
                    if (pk == 0) out_left = out_done = 0;
                    if (!out_done) {
                        out_left = c->outage_pkts;
                        out_done = 1;
                    }
                    if (out_left) {
                        out_left--;
                        lose = true;
                    } else if (!r.resume_us) {
                        r.resume_us = (uint32_t)t | 1u;
                    }
                }
                any = any || lose;
                r.lost_pkts += lose;
                packet(g_v.rec[i] + a, (uint16_t)(b - a), ts, (uint32_t)t, lose);
                pk++;
            }
            if (frag_hit) fa++;
            r.elems_lost += any;
            k++;
        }
        for (int s = 0; s < STEPS && bt_play_wants_decode(&g_p); s++)
            if (!bt_play_decode_step(&g_p)) break;
        if (!running && bt_play_ready(&g_p)) running = true;
        if (running) {   // the output clock follows the trim, as the servo moves the PLL
            if (prefilled) out_fill -= 44100.0 * (1.0 + g_p.ppm * 1e-6) * STEP_US * 1e-6;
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
        if (rec_at && g_p.state == BT_PLAY_RUN && q + AAC_FRAME >= g_p.depth) {
            uint32_t from = r.resume_us > rec_at ? r.resume_us : rec_at;   // an outage counts from its end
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
    r.under = g_p.st.under_events;
    r.late = g_p.st.late;
    r.overflow = g_p.st.overflow;
    r.trimmed = g_p.st.trimmed;
    // Placed on the reference by a loud window: a quiet one could match the vector's silent lead-in.
    uint32_t lap = g_v.n * AAC_FRAME;
    r.offset = -1;
    for (uint32_t from = r.n_out - 30000u; r.n_out > 200000u && from > r.n_out - 150000u && r.offset < 0; from -= 7000u) {
        int peak = 0;
        for (uint32_t i = 0; i < 3000u; i++) peak = abs(r.out[from + i]) > peak ? abs(r.out[from + i]) : peak;
        int64_t at = peak > 2000 && peak < 32768 ? locate(&r, from, 3000u) : -1;
        if (at >= 0) r.offset = (int64_t)((at + lap - from % lap) % lap);
    }
    return r;
}

static void report(const Case *c, const Res *r) {
    printf("  %-34s %5.0f s: packets lost %u (elements %u), reported %u (unsure %u), played as silence %u, refills %u; "
           "under %u late %u overflow %u trimmed %u; queue %u / %.0f / %u; |trim| max %.2f ppm; recovery max %.0f ms; "
           "offset %lld\n",
           c->name, c->dur_s, r->lost_pkts, r->elems_lost, g_lost_rep, g_unsure_rep, g_a.lost, g_a.restarts, r->under, r->late,
           r->overflow, r->trimmed, r->fill_min, r->smp_n ? r->fill_sum / r->smp_n : 0.0, r->fill_max, r->ppm_max, r->rec_max_ms,
           (long long)r->offset);
}

// A lossy run against the clean one: every lost element counted and played as silence, nothing else moved.
static void loss_case(const Case *c, const Res *clean) {
    Res r = run(c);
    report(c, &r);
    double mean = r.smp_n ? r.fill_sum / r.smp_n : 0, mean0 = clean->smp_n ? clean->fill_sum / clean->smp_n : 0;
    CHECK(r.elems_lost > 0 && g_lost_rep == r.elems_lost && g_a.lost == r.elems_lost && !g_unsure_rep && !g_bad_order,
          "%s: every lost element reported and played as silence (%u lost, %u reported, %u silent, %u unsure)", c->name,
          r.elems_lost, g_lost_rep, g_a.lost, g_unsure_rep);
    CHECK(r.under == 0 && r.late == 0 && r.overflow == 0 && r.trimmed == 0, "%s: no underrun, late frame, overflow or trim "
          "(%u %u %u %u)", c->name, r.under, r.late, r.overflow, r.trimmed);
    CHECK(r.ppm_max <= 50.0, "%s: trim inside +-50 ppm (%.2f)", c->name, r.ppm_max);
    CHECK(mean > mean0 - 44.1 * 3 && mean < mean0 + 44.1 * 3, "%s: queue mean %.0f within 3 ms of the clean run's %.0f", c->name,
          mean, mean0);
    CHECK(r.offset >= 0 && r.offset == clean->offset, "%s: output on the clean run's reference samples at the end (%lld, clean "
          "%lld): media time held", c->name, (long long)r.offset, (long long)clean->offset);
    free(r.out);
}

int main(int argc, char **argv) {
    const char *dir = argc > 1 ? argv[1] : "tools/aac_test/vectors";
    if (!load(dir)) {
        printf("FAIL: vectors not found in %s\n", dir);
        return 1;
    }
    static const Case clean = { .name = "clean, iPhone form", .dur_s = 60 };
    Res c0 = run(&clean);
    report(&clean, &c0);
    CHECK(c0.under == 0 && c0.offset >= 0 && c0.ppm_max < 1.0 && !g_lost_rep && !g_unsure_rep, "clean run: no underrun, exact, "
          "trim near zero, no loss reported");
    double long_s = argc > 2 ? atof(argv[2]) : 180;
    Case cs[] = {
        { .name = "1 in 1000 packets, iPhone form", .dur_s = long_s, .drop = 1000 },
        { .name = "1 in 50 packets, iPhone form", .dur_s = long_s, .drop = 50 },
        { .name = "5 in a row every 10 s, iPhone form", .dur_s = 60, .burst = 5 },
        { .name = "1 in 50 packets, RTP time in samples", .dur_s = 60, .drop = 50, .ts_samples = true },
        { .name = "1 in 37, two packets an element", .dur_s = 60, .drop = 37, .parts = 2 },
        { .name = "1 in 37, three packets, samples", .dur_s = 60, .drop = 37, .parts = 3, .ts_samples = true },
    };
    for (unsigned i = 0; i < sizeof cs / sizeof cs[0]; i++) loss_case(&cs[i], &c0);

    // Fragmented elements, one fragment lost at a time: the first, a middle and the last, then the last of
    // one element with the first of the next (two elements), each case in both RTP time units.
    static const unsigned at3[] = { 500, 900, 1300, 1700, 1701, 2100, 0 }, fr3[] = { 0, 1, 2, 2, 0, 1, 0 };
    for (int u = 0; u < 2; u++) {
        Case c = { .name = u ? "fragments of three, samples" : "fragments of three, iPhone ms", .dur_s = 60, .parts = 3,
                   .ts_samples = u != 0, .frag_drop = fr3, .frag_at = at3 };
        Res r = run(&c);
        report(&c, &r);
        CHECK(r.elems_lost == 6 && g_lost_rep == 6 && g_a.lost == 6 && !g_unsure_rep && r.under == 0 && r.offset == c0.offset,
              "%s: first, middle, last and a pair: 6 elements counted and silent, no underrun, media time held", c.name);
        free(r.out);
    }

    // A stall past the depth underruns once each time; the backlog must bring the queue back within a second.
    Case st = { .name = "250 ms stall every 10 s", .dur_s = 60, .stall_ms = 250 };
    Res r = run(&st);
    report(&st, &r);
    CHECK(r.under == 5 && r.rec_max_ms > 0 && r.rec_max_ms <= 1000.0 && r.offset == c0.offset, "stall: one underrun a stall "
          "(%u), back within a frame of depth in %.0f ms, media time held", r.under, r.rec_max_ms);
    CHECK(r.ppm_max <= 50.0, "stall: trim inside +-50 ppm (%.2f)", r.ppm_max);
    free(r.out);

    // A long outage is a restart: nothing inserted for it, a refill, then playing on time again.
    Case ou = { .name = "outage of 60 packets", .dur_s = 40, .outage_at_s = 20, .outage_pkts = 60 };
    r = run(&ou);
    report(&ou, &r);
    CHECK(g_unsure_rep == 1 && g_a.lost == 0 && g_a.restarts <= 1 && r.under == 1 && r.offset >= 0 && r.rec_max_ms < 1000.0,
          "outage: reported as unknown, no silence inserted for it, one underrun, refilled within a second and exact");
    free(r.out);
    free(c0.out);
    return test_summary("bt_aac_loss_test");
}
