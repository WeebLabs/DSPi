/*
 * bt_play_aac_test.c: AAC playout (radio/bt_play.c, DSPI_BT_AAC) with the real decoder on Apple's
 * vectors: clean play sample for sample, fragmented elements, sample-exact trims, an overfull ring,
 * failed frames, drops mid-decode and codec switches with SBC. Each vector's PCM checksum is its .sum.
 */
#include <stdlib.h>
#include <string.h>

#include "test_util.h"
#include "../../firmware/DSPi/radio/bt_play.c"
#include "../../firmware/DSPi/radio/sbc_tone_frames.h"

#define MAXF     400
#define STEP_US  250u
#define STEPS    6        // decode steps per simulated main-loop pass, as bt_play_test
#define BLOCK    46u
#define TARGET   176u
#define FW_RING  12312u   // ring bytes the RP2350 layout leaves an AAC stream (bt_audio.c BT_AAC_RING to BT_SEL_END)

static const uint8_t k_smc[9] = { 0x47, 0xFC, 0x00, 0x00, 0xB0, 0x90, 0x80, 0x03, 0x00 };   // iPhone, 44.1 kHz stereo

typedef struct {
    const char *name;
    unsigned n;
    uint8_t *rec[MAXF];
    uint16_t len[MAXF];
    int16_t *pcm;          // reference decode, stereo pairs, n * 1024
    int16_t *loop;         // the same frames decoded again after the last: what every later lap plays
} Vec;
static Vec g_v[2];

static uint32_t fnv(uint32_t h, const void *d, size_t n) {
    const uint8_t *p = d;
    for (size_t i = 0; i < n; i++) h = (h ^ p[i]) * 16777619u;
    return h;
}

// The vector's ADTS frames in the iPhone's LATM form (tools/aac_test/gen_bench_frames.py), and the
// reference PCM straight from the decoder, checked against its .sum.
static bool load(Vec *v, const char *dir, const char *name) {
    char path[512];
    snprintf(path, sizeof path, "%s/%s", dir, name);
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    static uint8_t buf[400000];
    size_t sz = fread(buf, 1, sizeof buf, f);
    fclose(f);
    v->name = name;
    v->n = 0;
    uint32_t rh = 2166136261u;
    for (size_t p = 0; p + 7 <= sz && v->n < MAXF;) {
        unsigned hdr = (buf[p + 1] & 1) ? 7u : 9u;
        unsigned fl = (unsigned)((buf[p + 3] & 3) << 11 | buf[p + 4] << 3 | buf[p + 5] >> 5);
        unsigned raw = fl - hdr, o = 9;
        uint8_t *r = malloc(raw + 16);
        memcpy(r, k_smc, 9);
        for (unsigned i = 0; i < raw / 255u; i++) r[o++] = 0xFF;
        r[o++] = (uint8_t)(raw % 255u);
        memcpy(r + o, buf + p + hdr, raw);
        v->rec[v->n] = r;
        v->len[v->n] = (uint16_t)(o + raw);
        rh = fnv(rh, r, o + raw);
        v->n++;
        p += fl;
    }
    snprintf(path, sizeof path, "%s/%s.sum", dir, name);
    f = fopen(path, "r");
    unsigned pcm_sum = 0, rec_sum = 0, frames = 0, bytes = 0;
    bool ok = f && fscanf(f, "%x %x %u %u", &pcm_sum, &rec_sum, &frames, &bytes) == 4;
    if (f) fclose(f);
    CHECK(ok && rec_sum == rh && frames == v->n, "%s: %u records, hash 0x%08x matches its .sum", name, v->n, rh);
    static AacDec d;
    static AacTables t;
    memcpy(&t, &aac_tables_rom, sizeof t);
    aac_dec_init(&d, &t, 4, 2);
    AacLatm l;
    aac_latm_init(&l, 4, 2);
    v->pcm = calloc((size_t)v->n * AAC_FRAME * 2u, sizeof(int16_t));
    v->loop = calloc((size_t)v->n * AAC_FRAME * 2u, sizeof(int16_t));
    uint32_t ph = 2166136261u, bad = 0;
    for (unsigned k = 0; k < 2u * v->n; k++) {
        AacBits b;
        unsigned f = k % v->n;
        aac_bits_init(&b, v->rec[f], v->len[f], 0, v->len[f]);
        int r = aac_latm_parse(&l, &b);
        if (r >= 0) r = aac_dec_begin(&d, &b);
        while (r >= 0 && (r = aac_dec_step(&d)) > 0) {
        }
        bad += r < 0;
        int16_t *o = (k < v->n ? v->pcm : v->loop) + (size_t)f * AAC_FRAME * 2u;
        for (unsigned i = 0; i < AAC_FRAME; i += 64u) aac_dec_output(&d, o + i * 2u, 64);
        if (k < v->n) ph = fnv(ph, o, AAC_FRAME * 4u);
    }
    CHECK(!bad && ph == pcm_sum, "%s: reference PCM 0x%08x matches its .sum (0x%08x)", name, ph, pcm_sum);
    return ok;
}

// The playout as bt_audio.c lays it out for an AAC stream; the ring at the firmware's size by default.
static BtPlay g_p;
static AacDec g_dec;
static AacTables g_tab;
static int16_t g_stg[BT_PLAY_AAC_STG][2];
static BtAac g_a;
static uint8_t g_ring[20000];
static uint8_t g_span[16 * (BT_PLAY_FRAME_MAX + 2u)];

static void aac_start(uint32_t ring) {
    bt_play_init(&g_p, g_span, sizeof g_span);
    bt_aac_setup(&g_a, &g_dec, g_stg, &g_tab, &aac_tables_rom, 4, 2, 256000);
    bt_play_codec(&g_p, &g_a, g_ring, ring);
    bt_play_start(&g_p, 44100, AAC_FRAME, 0);
}

// One element as the host hands it on: begin with the size, then pieces of at most piece bytes.
static void push_elem(const uint8_t *e, uint16_t n, uint16_t piece, uint8_t flags, uint32_t t) {
    for (uint16_t o = 0; o < n || !n;) {
        uint16_t k = (uint16_t)(n - o < piece ? n - o : piece);
        bt_play_push_aac(&g_p, e + o, k, n, o ? 0 : (uint8_t)(BT_PLAY_AAC_BEGIN | flags), t);
        o = (uint16_t)(o + k);
        if (!n) break;
    }
}

// Ring invariant: walking the records from head reaches tail with used bytes and frames records.
static bool ring_ok(const BtPlay *p) {
    uint32_t at = p->head, used = 0, recs = 0;
    bool held = p->aac && p->aac->phase == BT_AAC_PH_STEP;
    uint32_t want = (uint32_t)p->frames + held + (p->aac && p->aac->open);
    while (used < p->used) {
        uint32_t left = p->cap - at;
        uint32_t len = left >= 2u ? (uint32_t)(p->ring[at] | p->ring[at + 1] << 8) & 0x7FFFu : 0u;
        if (!len) {
            used += left;
            at = 0;
            continue;
        }
        used += len + 2u;
        at += len + 2u;
        if (at == p->cap) at = 0;
        recs++;
    }
    return used == p->used && at == p->tail && recs == want;
}

typedef struct {
    double ppm, jitter_ms, dur_s;
    uint16_t piece;          // host piece size (fragmentation), 0 whole
    int vec;
    uint32_t ring;
    double settle_at_s;      // bt_play_settled() with a keep off the frame grid
    int32_t keep;
    double stop_at_s;        // stop mid-stream (drop mid-decode), start again 0.3 s later
    int bad_frame;           // element index to corrupt (decoded as a faded gap), -1 none
    double burst_at_s;       // a burst of extra elements at once (overfull ring)
    int burst;
} Sim;

typedef struct {
    int16_t *out;            // left samples pulled, -32768 marks silence handed out on an underrun
    uint32_t n_out, cap;
    BtPlayStats st;
    uint32_t ring_bad, max_step_run, steps, max_frame_steps;
    uint32_t settle_out;     // output index where the settle happened, and the queue then
    uint32_t settle_pushed;
    uint32_t aborts;
} Res;

static Res run(const Sim *s) {
    Res r;
    memset(&r, 0, sizeof r);
    const Vec *v = &g_v[s->vec];
    r.cap = (uint32_t)(s->dur_s * 44100.0) + 50000u;
    r.out = calloc(r.cap, sizeof(int16_t));
    aac_start(s->ring ? s->ring : FW_RING);
    const double frame_us = AAC_FRAME * 1e6 / (44100.0 * (1.0 + s->ppm * 1e-6));
    uint32_t g_rng = 777u, k = 0, steps_frame = 0;
    double out_fill = 0;
    bool running = false, prefilled = false, stopped = false, settled = false, bursted = false;
    uint8_t bad_rec[2000];
    for (uint64_t t = 0; t < (uint64_t)(s->dur_s * 1e6); t += STEP_US) {
        for (;;) {   // phone side
            double due = k * frame_us + (double)(g_rng % 1000u) * s->jitter_ms;
            if (s->burst && !bursted && t >= (uint64_t)(s->burst_at_s * 1e6)) {
                bursted = true;   // elements beyond the timeline at once (repeats of what follows): the playout overfills
                for (int i = 0; i < s->burst; i++) push_elem(v->rec[(k + i) % v->n], v->len[(k + i) % v->n], 700, 0, (uint32_t)t);
            }
            if (due > (double)t) break;
            g_rng = g_rng * 1103515245u + 12345u;
            unsigned i = k % v->n;
            const uint8_t *e = v->rec[i];
            if ((int)k == s->bad_frame) {   // a frame the decoder refuses: its raw data turned to junk
                memcpy(bad_rec, e, v->len[i]);
                memset(bad_rec + 12, 0xFF, 40);
                e = bad_rec;
            }
            push_elem(e, v->len[i], s->piece ? s->piece : 2000, k == 0 ? BT_PLAY_AAC_GAP : 0, (uint32_t)t);
            k++;
        }
        if (s->stop_at_s > 0 && !stopped && t >= (uint64_t)(s->stop_at_s * 1e6)) {
            stopped = true;
            bt_play_stop(&g_p);
            running = prefilled = false;
            out_fill = 0;
            CHECK(g_p.used == 0 && g_a.phase == BT_AAC_PH_IDLE && !g_a.open, "stop mid-decode leaves nothing held");
        }
        if (stopped && g_p.state == BT_PLAY_IDLE && t >= (uint64_t)((s->stop_at_s + 0.3) * 1e6)) bt_play_start(&g_p, 44100, AAC_FRAME, (uint32_t)t);
        for (int i = 0; i < STEPS && bt_play_wants_decode(&g_p); i++) {
            uint16_t sw0 = g_p.swr;
            bool begin = !g_p.cur_busy;
            if (!bt_play_decode_step(&g_p)) break;
            r.steps++;
            uint16_t d = (uint16_t)(g_p.swr - sw0);
            if (d > r.max_step_run) r.max_step_run = d;
            steps_frame = begin ? 1u : steps_frame + 1u;
            if (steps_frame > r.max_frame_steps && g_a.tdone == g_a.tlen) r.max_frame_steps = steps_frame;
        }
        if (s->settle_at_s > 0 && !settled && g_p.state == BT_PLAY_FILL && bt_play_ready(&g_p) && t >= (uint64_t)(s->settle_at_s * 1e6)) {
            settled = true;   // as bt_audio.c's restart keep: queue exactly keep samples, then run
            bt_play_settled(&g_p, g_p.depth, s->keep);
            // bt_audio.c's handshake move reads bt_play_queued_samples(): the skip still owed must not count.
            CHECK(bt_play_queued_samples(&g_p) == (uint32_t)s->keep, "settle: exactly %d samples queued (%u, skip %u)", s->keep,
                  bt_play_queued_samples(&g_p), g_p.skip);
            r.settle_out = r.n_out;
            r.settle_pushed = k;
        }
        if (!running && bt_play_ready(&g_p) && (s->settle_at_s <= 0 || settled)) running = true;
        if (running) {
            if (prefilled) out_fill -= 44100.0 * STEP_US * 1e-6;
            while (out_fill < TARGET) {
                int16_t l[BLOCK], rr[BLOCK];
                uint32_t under0 = g_p.st.silence_samples;
                bt_play_pull(&g_p, l, rr, BLOCK, (uint32_t)t);
                bool sil = g_p.st.silence_samples != under0;
                for (unsigned i = 0; i < BLOCK && r.n_out < r.cap; i++) r.out[r.n_out++] = sil ? -32768 : l[i];
                out_fill += BLOCK;
            }
            prefilled = true;
        }
        bt_play_tick(&g_p, (uint32_t)t);
        if (!ring_ok(&g_p)) r.ring_bad++;
        if (g_p.state == BT_PLAY_IDLE && !stopped) break;
    }
    r.st = g_p.st;
    return r;
}

// The output from index from on, for len samples, equals the reference left channel from sample at on.
static bool matches(const Res *r, const Vec *v, uint32_t from, uint32_t at, uint32_t len) {
    uint32_t lap = v->n * AAC_FRAME;
    for (uint32_t i = 0; i < len; i++) {
        uint32_t j = at + i;
        int16_t want = j < lap ? v->pcm[j * 2u] : v->loop[(j % lap) * 2u];
        if (from + i >= r->n_out || r->out[from + i] != want) return false;
    }
    return true;
}
// Where in the (looping) reference the output at from sits, -1 when nowhere for len samples.
static int64_t locate(const Res *r, const Vec *v, uint32_t from, uint32_t len) {
    uint32_t lap = v->n * AAC_FRAME;
    for (uint32_t at = lap; at < 2u * lap; at++)
        if (r->out[from] == v->loop[(at - lap) * 2u] && matches(r, v, from, at, len)) return at;
    return -1;
}

static void clean_case(int vec, uint16_t piece, uint32_t ring, double ppm, double jit) {
    Sim s = { .ppm = ppm, .jitter_ms = jit, .dur_s = 30, .piece = piece, .vec = vec, .ring = ring, .bad_frame = -1 };
    Res r = run(&s);
    const Vec *v = &g_v[vec];
    // The start fades in over BT_PLAY_FADE samples; from there the output is the reference, sample for sample.
    bool ok = matches(&r, v, BT_PLAY_FADE, BT_PLAY_FADE, r.n_out - BT_PLAY_FADE - 1000u);
    printf("  %s, ring %u, pieces %u, %+.0f ppm, jitter %.0f ms: %u samples out, %u steps, longest run %u, frame steps %u, "
           "under %u, fill %u..%u frames\n", v->name, ring, piece, ppm, jit, r.n_out, r.steps, r.max_step_run, r.max_frame_steps,
           r.st.under_events, r.st.fill_min, r.st.fill_max);
    CHECK(ok, "%s pieces %u ring %u: output equals the reference decode after the fade-in", v->name, piece, ring);
    CHECK(r.st.under_events == 0 && r.st.bad == 0 && r.st.overflow == 0 && r.ring_bad == 0, "no underrun, bad frame, overflow or "
          "ring fault (%u %u %u %u)", r.st.under_events, r.st.bad, r.st.overflow, r.ring_bad);
    CHECK(r.max_step_run <= BT_PLAY_AAC_RUN, "no output step past %u samples (%u)", BT_PLAY_AAC_RUN, r.max_step_run);
    free(r.out);
}

// Apple's white-noise VBR vector peaks at 16,261 B over 12 frames, past the ring: whole frames drop through
// the faded cut, the ring stays consistent and no frame fails (bluetooth_aac_plan.md Phase 1 findings).
static void vbr_fw_ring(void) {
    Sim s = { .dur_s = 30, .vec = 0, .bad_frame = -1, .ring = FW_RING, .jitter_ms = 5 };
    Res r = run(&s);
    int64_t at = locate(&r, &g_v[0], r.n_out - 30000u, 4000u);
    printf("  harsh VBR on the firmware ring: overflow %u, trimmed %u, under %u, bad %u\n", r.st.overflow, r.st.trimmed,
           r.st.under_events, r.st.bad);
    CHECK(r.ring_bad == 0 && r.st.bad == 0 && r.st.under_events == 0 && at >= 0, "harsh VBR on %u B: ring intact, no failed "
          "frame or underrun, exact at the end", FW_RING);
    free(r.out);
}

static void settle_case(int32_t keep) {
    Sim s = { .dur_s = 8, .vec = 0, .bad_frame = -1, .settle_at_s = 0.6, .keep = keep, .jitter_ms = 0 };
    Res r = run(&s);
    const Vec *v = &g_v[0];
    // Pushed k frames; keep remain: the first sample after the settle is reference sample k*1024 - keep. The
    // frame it falls in decodes without history (the settle resets the decoder), so exactness counts from the next.
    uint32_t at = r.settle_pushed * AAC_FRAME - (uint32_t)keep, next = (at / AAC_FRAME + 1u) * AAC_FRAME;
    bool ok = matches(&r, v, r.settle_out + (next - at), next, 44100u);
    CHECK(ok, "settle keep %d: output resumes at reference sample %u exactly", keep, at);
    CHECK(r.st.under_events == 0 && r.ring_bad == 0, "settle keep %d: no underrun or ring fault", keep);
    free(r.out);
}

static void bad_frame_case(void) {
    Sim s = { .dur_s = 10, .vec = 1, .bad_frame = 100, .piece = 333 };
    Res r = run(&s);
    const Vec *v = &g_v[1];
    // Media time holds: frame 100 plays as 1,024 samples of silence, 101 starts from no history, 102 on is exact.
    uint32_t f100 = 100u * AAC_FRAME;
    bool before = matches(&r, v, BT_PLAY_FADE, BT_PLAY_FADE, f100 - BT_PLAY_FADE - BT_PLAY_FADE);
    bool sil = true;
    for (uint32_t i = 0; i < AAC_FRAME; i++) sil = sil && r.out[f100 + i] == 0;
    bool after = matches(&r, v, f100 + 2u * AAC_FRAME, f100 + 2u * AAC_FRAME, 100000u);
    CHECK(r.st.bad == 1 && before && sil && after, "failed frame: counted (%u), the frame before exact, a silent frame in its "
          "place, exact from the second frame after (%d %d %d)", r.st.bad, before, sil, after);
    CHECK(r.st.under_events == 0 && r.ring_bad == 0, "failed frame: no underrun, ring intact");
    free(r.out);
}

static void stop_case(void) {
    for (int c = 0; c < 20; c++) {   // stops at moments spread over a frame's steps
        Sim s = { .dur_s = 4, .vec = 0, .bad_frame = -1, .stop_at_s = 1.0 + c * 0.00117, .piece = 500 };
        Res r = run(&s);
        int64_t at = locate(&r, &g_v[0], r.n_out - 30000u, 4000u);
        CHECK(at >= 0 && r.ring_bad == 0 && r.st.bad == 0, "stop %d mid-stream: started again, exact (at %lld), ring intact", c,
              (long long)at);
        free(r.out);
    }
}

static void burst_case(uint32_t ring, int burst) {
    Sim s = { .dur_s = 12, .vec = 1, .bad_frame = -1, .burst_at_s = 4.0, .burst = burst, .ring = ring };
    Res r = run(&s);
    int64_t at = locate(&r, &g_v[1], r.n_out - 60000u, 20000u);
    printf("  burst of %d into a %u B ring: overflow %u, trimmed %u, late %u, under %u, top %u\n", burst, ring, r.st.overflow,
           r.st.trimmed, r.st.late, r.st.under_events, g_p.top);
    CHECK(r.ring_bad == 0 && r.st.bad == 0, "burst %d: ring intact throughout, no failed frame", burst);
    CHECK(at >= 0, "burst %d: playing exact again afterwards", burst);
    CHECK(r.st.overflow + r.st.trimmed > 0, "burst %d: the excess went (overflow %u, trimmed %u)", burst, r.st.overflow, r.st.trimmed);
    free(r.out);
}

// Elements far above nominal size: the ring fills before the level does, so frames drop for room.
static void overfull_case(void) {
    aac_start(FW_RING);
    const Vec *v = &g_v[1];
    uint8_t big[1600];
    uint32_t pushes = 0;
    for (int i = 0; i < 200; i++) {
        uint16_t n = v->len[i];
        memcpy(big, v->rec[i], n);
        memset(big + n, 0, sizeof big - n);   // padding after the element: an element with other data bytes
        // the record keeps the element's own length in its header; the host would pass need = the full element
        push_elem(big, 1500, 400, 0, 0);
        pushes++;
        for (int j = 0; j < (i % 3 ? 2 : 40); j++)
            if (!bt_play_decode_step(&g_p)) break;
        CHECK(ring_ok(&g_p), "overfull: ring consistent after push %d", i);
    }
    printf("  overfull: %u pushed, overflow %u, trimmed %u, frames %u, used %u of %u\n", pushes, g_p.st.overflow, g_p.st.trimmed,
           g_p.frames, g_p.used, g_p.cap);
    CHECK(g_p.st.overflow > 0 && g_p.frames > 0, "overfull: whole frames dropped for room (%u)", g_p.st.overflow);
    // Mid-element: an element open while the ring is full drops old frames, never its own bytes.
    uint16_t f0 = g_p.frames;
    bt_play_push_aac(&g_p, big, 700, 1500, BT_PLAY_AAC_BEGIN, 0);
    CHECK(g_a.open && ring_ok(&g_p), "overfull: an element opened (%u frames before, %u now)", f0, g_p.frames);
    bt_play_push_aac(&g_p, big, 0, 1500, BT_PLAY_AAC_ABORT, 0);
    CHECK(!g_a.open && g_a.disc && ring_ok(&g_p) && g_p.frames <= f0, "overfull: the abort rolls the record back");
    // An element larger than the ring could ever take is refused and counted, nothing torn.
    uint32_t od = g_a.open_drops;
    bt_play_push_aac(&g_p, big, 10, 1601, BT_PLAY_AAC_BEGIN, 0);
    CHECK(!g_a.open && ring_ok(&g_p) && g_a.open_drops == od, "an element over 1,600 B is refused at the door");
    // Drain: everything left decodes into the stage and plays, no failed frame.
    uint32_t bad0 = g_p.st.bad;
    int16_t l[BLOCK], r[BLOCK];
    for (int i = 0; i < 3000 && (g_p.frames || g_p.cur_busy); i++) {
        for (int j = 0; j < 8; j++)
            if (!bt_play_decode_step(&g_p)) break;
        bt_play_pull(&g_p, l, r, BLOCK, 0);
    }
    CHECK(g_p.st.bad == bad0 && ring_ok(&g_p), "overfull: the frames left decode cleanly (%u bad)", g_p.st.bad - bad0);
}

// SBC to AAC to SBC on one playout: each codec plays its own frames correctly after the switch.
static void switch_case(void) {
    static uint8_t sbc_ring[20000];
    int16_t l[64], r[64];
    for (int round = 0; round < 2; round++) {
        // SBC: the tone repeats every 3,072 samples once past the start.
        bt_play_init(&g_p, sbc_ring, sizeof sbc_ring);
        if (round) bt_play_codec(&g_p, NULL, sbc_ring, sizeof sbc_ring);
        bt_play_start(&g_p, 44100, 128, 0);
        static int16_t hist[3072], first[44100];
        uint32_t n = 0, mism = 0, cmp = 0;
        for (int i = 0; i < 600; i++) {
            uint8_t pkt[7 * SBC_TONE_FRAME_LEN];
            for (int j = 0; j < 7; j++) memcpy(pkt + j * SBC_TONE_FRAME_LEN, k_sbc_tone[(7 * i + j) % SBC_TONE_FRAMES], SBC_TONE_FRAME_LEN);
            bt_play_push(&g_p, pkt, SBC_TONE_FRAME_LEN, 7, 0);
            for (int k = 0; k < 40; k++)
                if (!bt_play_decode_step(&g_p)) break;
            if (!bt_play_ready(&g_p) && g_p.state == BT_PLAY_FILL) continue;
            for (int b = 0; b < 16; b++) {   // 896 samples, what the packet brought
                bt_play_pull(&g_p, l, r, 56, 0);
                for (unsigned q = 0; q < 56; q++, n++) {
                    if (n < 44100u) first[n] = l[q];
                    if (n >= 3u * 3072u) {
                        cmp++;
                        mism += hist[n % 3072u] != l[q];
                    }
                    hist[n % 3072u] = l[q];
                }
            }
        }
        CHECK(cmp > 100000 && mism == 0 && g_p.st.bad == 0, "%s SBC: tone repeats exactly (%u of %u differ)",
              round ? "after AAC," : "before AAC,", mism, cmp);
        // AAC on the same playout: the reference from the fade-in on.
        bt_aac_setup(&g_a, &g_dec, g_stg, &g_tab, &aac_tables_rom, 4, 2, 256000);
        bt_play_codec(&g_p, &g_a, g_ring, FW_RING);
        bt_play_start(&g_p, 44100, AAC_FRAME, 0);
        const Vec *v = &g_v[1];
        static int16_t out[200000];
        uint32_t no = 0;
        for (unsigned f = 0; f < 150; f++) {
            push_elem(v->rec[f], v->len[f], 600, f ? 0 : BT_PLAY_AAC_GAP, 0);
            for (int k = 0; k < 200; k++)
                if (!bt_play_decode_step(&g_p)) break;
            if (!bt_play_ready(&g_p) && g_p.state == BT_PLAY_FILL) continue;
            for (int b = 0; b < 16 && no + 64u <= sizeof out / sizeof out[0]; b++) {   // 1,024, what the element brought
                bt_play_pull(&g_p, l, r, 64, 0);
                for (unsigned q = 0; q < 64; q++) out[no++] = l[q];
            }
        }
        bool ok = no > 50000;
        uint32_t i = BT_PLAY_FADE;
        for (; i < no && ok; i++) ok = out[i] == v->pcm[i * 2u];
        if (!ok) printf("    first difference at %u: %d against %d; under %u trimmed %u over %u\n", i - 1, out[i - 1], v->pcm[(i - 1) * 2u],
                        g_p.st.under_events, g_p.st.trimmed, g_p.st.overflow);
        CHECK(ok && g_p.st.bad == 0, "round %d: AAC after SBC plays the reference exactly (%u samples)", round, no);
        bt_play_codec(&g_p, NULL, sbc_ring, sizeof sbc_ring);   // back to SBC for the next round
    }
}

int main(int argc, char **argv) {
    const char *dir = argc > 1 ? argv[1] : "tools/aac_test/vectors";
    printf("BtPlay %zu B, BtAac %zu B, AacDec %zu B\n", sizeof(BtPlay), sizeof(BtAac), sizeof(AacDec));
    if (!load(&g_v[0], dir, "bench_a44_st_256cvbr.aac") || !load(&g_v[1], dir, "bench_a44_st_256cbr.aac")) {
        printf("FAIL: vectors not found in %s\n", dir);
        return 1;
    }
    clean_case(1, 0, FW_RING, 0, 0);        // CBR on the firmware's ring: whole, then fragmented with jitter and drift
    clean_case(1, 97, FW_RING, 40, 15);
    clean_case(1, 300, FW_RING, -40, 10);
    clean_case(0, 0, 17000, 0, 0);          // the harsh VBR vector needs more ring than the layout has (below)
    clean_case(0, 300, 17000, 30, 8);
    vbr_fw_ring();
    for (int32_t keep = 3000; keep <= 9000; keep += 1777) settle_case(keep);
    bad_frame_case();
    stop_case();
    burst_case(FW_RING, 4);
    burst_case(FW_RING, 30);
    overfull_case();
    switch_case();
    return test_summary("bt_play_aac_test");
}
