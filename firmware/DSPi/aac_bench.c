/*
 * aac_bench.c: see aac_bench.h. Bench-only statics: the product keeps AacDec in the capture arena
 * (bluetooth_aac_plan.md 4.3), which USB owns while this bench runs on a plain Pico 2.
 */
#include "aac_bench.h"

#include <string.h>
#include "bg_job.h"
#include "codec_stream.h"   // CodecDecoder with its AAC table member, and the owner tag
#include "input_capture_arena.h"
#include "radio/aac_dec.h"
#include "radio/aac_prof.h"
#include "radio/codec_ovl.h"
#include "aac_bench_frames.h"
#include "hardware/clocks.h"
#include "hardware/structs/xip.h"
#include "hardware/sync.h"

#define STEP_US     100u    // plan 7, Phase 3: no slice over 100 us
#define TABLE_CHUNK 1024u   // bytes of tables copied per unit

_Static_assert(AAC_BENCH_VECTORS <= AAC_BENCH_MAX_VEC, "aac_bench.h holds two vectors");
_Static_assert(sizeof(AacBenchResult) == 152, "DIAG.AAC_BENCH is 152 bytes");
_Static_assert(AAC_FRAME % AAC_BENCH_OUT_RUN == 0, "output runs tile a frame");
// Plan 4.3, the arena while an AAC stream plays: the decoder's part of the 15,808 B fixed budget,
// and the ring left in the 27,808 B playout span. Phase 4 asserts the real layout in bt_audio.c.
_Static_assert(sizeof(((AacDec *)0)->spec) + sizeof(((AacDec *)0)->ovl) + AAC_SIDE_MAX == 13312u,
               "AAC buffers over their plan 4.3 share");
_Static_assert(1600u + 1536u + (AAC_SIDE_MAX - 920u) + 8192u + 4096u + 280u == 15808u &&
               27808u - 15808u >= 9710u, "plan 4.3 budget no longer adds up");

AacProf aac_prof;

static AacDec s_dec;
static AacLatm s_latm;
static CodecDecoder *s_cd;   // non-NULL while this bench holds codec_dec
static AacBenchResult s_res;
static BgJob s_job;          // filled at the first start, so it stays out of .data
static uint8_t s_rec[AAC_BENCH_RECORD_MAX + 4] __attribute__((aligned(4)));   // the ring stand-in
static int16_t s_pcm[AAC_FRAME * 2];
static uint32_t s_frame_min[AAC_BENCH_FRAME_TOTAL];
static uint64_t s_stage_cyc[AAC_PROF_STAGES];
static uint32_t s_stage_max[AAC_PROF_STAGES], s_stage_frames[AAC_PROF_STAGES];
static uint32_t s_t_start, s_load_off, s_rec_off, s_sum, s_fcyc, s_fxa, s_fxm;
static uint16_t s_frame, s_vec_first, s_out, s_fcalls, s_est;
static uint8_t s_vec, s_sub;   // s_sub: 0 record copy, 3 frame start, 1 stepping, 2 output

static void put16(uint16_t *w, uint32_t v) {
    if (v > *w) *w = v > 0xFFFFu ? 0xFFFFu : (uint16_t)v;
}

static uint32_t fnv1a(uint32_t h, const void *p, size_t n) {
    const uint8_t *b = p;
    for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 16777619u; }
    return h;
}

// One lap's cost, from 16 back to back in flash code like the decoder's own laps.
static __attribute__((noinline)) uint32_t lap_cost(void) {
    AAC_PROF_MARK();
    uint32_t t0 = aac_prof.mark;
    for (unsigned i = 0; i < 16; i++) AAC_PROF_LAP(AAC_PROF_LATM);
    return (aac_prof.mark - t0) / 16u;
}

// Times one decoder call; the caller has done the call between call_in() and call_out().
static uint32_t s_c0, s_xa0, s_xh0;
static inline void call_in(void) {
    s_xa0 = xip_ctrl_hw->ctr_acc;
    s_xh0 = xip_ctrl_hw->ctr_hit;
    s_c0 = aac_prof_now();
}

// Hits are read before accesses here, so a fetch between the two reads cannot make misses negative.
static void call_out(unsigned kind) {
    uint32_t c = aac_prof_now() - s_c0;
    uint32_t hit = xip_ctrl_hw->ctr_hit - s_xh0;
    uint32_t acc = xip_ctrl_hw->ctr_acc - s_xa0;
    s_fxa += acc;
    s_fxm += acc - hit;
    s_fcyc += c;
    s_fcalls++;
    s_res.calls++;
    if (c > s_res.worst_call[kind]) {
        uint32_t all = 0;
        for (unsigned k = 0; k < AAC_BENCH_CALLS; k++) all = s_res.worst_call[k] > all ? s_res.worst_call[k] : all;
        if (c > all) s_res.worst_frame = (uint16_t)(s_vec_first + s_frame);
        s_res.worst_call[kind] = c;
    }
}

static void vec_start(void) {
    aac_dec_init(&s_dec, CODEC_DEC_AAC_TABLES(s_cd), 4, 2);   // 44.1 kHz stereo: gen_bench_frames.py refuses others
    aac_latm_init(&s_latm, 4, 2);
    s_frame = 0;
    s_sub = 0;
    s_sum = 2166136261u;
}

static void finish(uint8_t state) {
    codec_dec_release(CODEC_OWNER_AAC);
    s_cd = NULL;
    for (unsigned v = 0, g = 0; v < s_res.vectors; v++) {
        s_res.vec[v].min_sum = 0;
        for (unsigned f = 0; f < aac_bench_vec_frames[v]; f++, g++)
            if (s_frame_min[g] != 0xFFFFFFFFu) s_res.vec[v].min_sum += s_frame_min[g];
    }
    s_res.laps = aac_prof.laps;
    s_res.wall_us = time_us_32() - s_t_start;
    s_res.state = state;
}

// XIP counters saturate, so each frame starts them from 0.
static void frame_start(void) {
    memset(aac_prof.cur, 0, sizeof aac_prof.cur);
    s_fcyc = s_fxa = s_fxm = 0;
    s_fcalls = 0;
    xip_ctrl_hw->ctr_acc = 0;
    xip_ctrl_hw->ctr_hit = 0;
}

static void frame_end(bool good) {
    AacBenchVec *v = &s_res.vec[s_vec];
    unsigned g = s_vec_first + s_frame;
    if (good) {
        for (unsigned i = 0; i < AAC_PROF_STAGES; i++) {
            s_stage_cyc[i] += aac_prof.cur[i];
            if (aac_prof.cur[i] > s_stage_max[i]) s_stage_max[i] = aac_prof.cur[i];
            if (aac_prof.cur[i]) s_stage_frames[i]++;
        }
        uint64_t cyc = ((uint64_t)v->cyc_hi << 32 | v->cyc_lo) + s_fcyc;
        v->cyc_lo = (uint32_t)cyc;
        v->cyc_hi = (uint32_t)(cyc >> 32);
        if (s_fcyc > v->frame_max) v->frame_max = s_fcyc;
        if (s_fcyc < v->frame_min) v->frame_min = s_fcyc;
        if (s_fcyc < s_frame_min[g]) s_frame_min[g] = s_fcyc;
        s_res.xip_acc_k += s_fxa >> 10;
        s_res.xip_miss += s_fxm;
        put16(&s_res.frame_calls_max, s_fcalls);
    } else {
        s_res.errors++;
        s_sum = 0;   // a failed frame can never match the host
    }
    s_rec_off += aac_bench_len[g];
    s_sub = 0;
    if (++s_frame < aac_bench_vec_frames[s_vec]) return;
    v->sum = s_sum;
    if (v->sum != v->expected) s_res.ok = 0;
    s_vec_first += aac_bench_vec_frames[s_vec];
    if (++s_vec < s_res.vectors) {
        vec_start();
        return;
    }
    s_vec = 0;
    s_vec_first = 0;
    s_rec_off = 0;
    s_res.passes_done++;
    if (s_res.passes_done < s_res.passes) vec_start();
}

// One unit: a code overlay or table chunk, a frame's LATM parse and begin, one decoder step or one output run.
static bool unit(void) {
    uint32_t t0 = time_us_32();
    if (s_res.state == AAC_BENCH_LOADING && !codec_ovl_ready(CODEC_OVL_AAC)) {
        codec_ovl_fetch(CODEC_OVL_AAC);   // the stream start's order: code, then tables
    } else if (s_res.state == AAC_BENCH_LOADING) {
        uint32_t n = sizeof(AacTables) - s_load_off;
        if (n > TABLE_CHUNK) n = TABLE_CHUNK;
        uint32_t c0 = aac_prof_now();
        memcpy((uint8_t *)CODEC_DEC_AAC_TABLES(s_cd) + s_load_off, (const uint8_t *)&aac_tables_rom + s_load_off, n);
        uint32_t c = aac_prof_now() - c0;
        s_res.table_cycles += c;
        if (c > s_res.table_chunk_worst) s_res.table_chunk_worst = c;
        s_load_off += n;
        if (s_load_off == sizeof(AacTables)) {
            s_res.state = AAC_BENCH_DECODING;
            vec_start();
        }
    } else if (s_sub == 0) {
        memcpy(s_rec, aac_bench_records + s_rec_off, aac_bench_len[s_vec_first + s_frame]);   // the product's ring
        s_sub = 3;
    } else if (s_sub == 3) {
        unsigned len = aac_bench_len[s_vec_first + s_frame];
        frame_start();
        AacBits b;
        call_in();
        AAC_PROF_MARK();
        aac_bits_init(&b, s_rec, len, 0, len);
        int r = aac_latm_parse(&s_latm, &b);
        if (r >= 0) r = aac_dec_begin(&s_dec, &b);
        AAC_PROF_LAP(AAC_PROF_LATM);
        call_out(AAC_BENCH_CALL_LATM);
        if (r < 0) frame_end(false);
        else s_sub = 1;
    } else if (s_sub == 1) {
        unsigned kind = s_dec.s.phase;
        call_in();
        int r = aac_dec_step(&s_dec);
        call_out(kind < AAC_BENCH_CALL_OUT ? kind : AAC_BENCH_CALL_ELEM);
        if (r < 0) frame_end(false);
        else if (r == 0) { s_sub = 2; s_out = 0; }
    } else {
        call_in();
        unsigned n = aac_dec_output(&s_dec, s_pcm + 2u * s_out, AAC_BENCH_OUT_RUN);
        call_out(AAC_BENCH_CALL_OUT);
        s_sum = fnv1a(s_sum, s_pcm + 2u * s_out, n * 4u);   // per run, so no unit hashes a whole frame
        s_out = (uint16_t)(s_out + n);
        if (n == 0 || s_out >= AAC_FRAME) frame_end(n != 0);
    }
    // The next unit may be longer than this one: the estimate decays from the longest seen.
    uint32_t el = time_us_32() - t0, dec = s_est == BG_UNIT_UNMEASURED ? 0 : s_est - s_est / 64u;
    if (el < dec) el = dec;
    s_est = el > 0xFFFFu ? 0xFFFFu : (uint16_t)el;
    return s_res.passes_done >= s_res.passes;
}

// With the code overlay, its room (the arena tail) is free only while USB holds the arena.
static bool room_lost(void) {
#if DSPI_CODEC_OVL
    return input_arena_get_owner() != INPUT_ARENA_USB;
#else
    return input_arena_get_owner() == INPUT_ARENA_SPDIF;
#endif
}

static bool step(void *ctx, uint32_t deadline_us) {
    (void)ctx;
    // A S/PDIF receiver may decode AC-3 or DTS into codec_dec next: give it back first.
    if (room_lost()) {
        finish(AAC_BENCH_ABORTED);
        return true;
    }
    uint32_t t0 = time_us_32(), dl = t0 + STEP_US;
    if ((int32_t)(deadline_us - dl) < 0) dl = deadline_us;
    bool done;
    do {
        done = unit();
    } while (!done && !bg_out_of_time(dl, s_est));
    put16(&s_res.step_worst_us, time_us_32() - t0);
    s_res.steps++;
    if (done) finish(AAC_BENCH_DONE);
    return done;
}

int aac_bench_start(uint8_t passes) {
    if (bg_job_active(&s_job)) return AAC_BENCH_BUSY;
    if (codec_dec_owner() != CODEC_OWNER_NONE || room_lost()) return AAC_BENCH_REFUSED;
    s_cd = codec_dec_claim(CODEC_OWNER_AAC);
    codec_ovl_drop();   // another input or owner may have written over the code
    s_job.id = BG_JOB_AAC_BENCH;
    s_job.step = step;
    bg_job_register(&s_job);

    memset(&s_res, 0, sizeof s_res);
    s_res.state = AAC_BENCH_LOADING;
    s_res.ok = 1;
    s_res.passes = passes ? passes : 1u;
    s_res.vectors = AAC_BENCH_VECTORS;
    s_res.stages = AAC_PROF_STAGES;
    s_res.out_run = AAC_BENCH_OUT_RUN;
    s_res.clk_sys_hz = clock_get_hz(clk_sys);
    s_res.table_bytes = sizeof(AacTables);
    s_res.record_max = AAC_BENCH_RECORD_MAX;
    for (unsigned v = 0; v < AAC_BENCH_VECTORS; v++) {
        s_res.vec[v].frames = aac_bench_vec_frames[v];
        s_res.vec[v].expected = aac_bench_vec_sum[v];
        s_res.vec[v].frame_min = 0xFFFFFFFFu;
    }
    memset(s_frame_min, 0xFF, sizeof s_frame_min);
    memset(s_stage_cyc, 0, sizeof s_stage_cyc);
    memset(s_stage_max, 0, sizeof s_stage_max);
    memset(s_stage_frames, 0, sizeof s_stage_frames);

    // DWT is per core and the bench runs on core 0.
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    memset(&aac_prof, 0, sizeof aac_prof);
    uint32_t save = save_and_disable_interrupts();
    lap_cost();   // warms the XIP cache
    s_res.lap_cyc = lap_cost();
    restore_interrupts(save);
    aac_prof.laps = 0;

    s_load_off = 0;
    s_rec_off = 0;
    s_vec = 0;
    s_vec_first = 0;
    s_est = BG_UNIT_UNMEASURED;
    s_t_start = time_us_32();
    bg_job_start(&s_job);
    return AAC_BENCH_OK;
}

const AacBenchResult *aac_bench_result(void) { return &s_res; }

bool aac_bench_stage(uint16_t s, uint8_t *out) {
    if (s >= AAC_PROF_STAGES) return false;
    uint32_t v[4] = { (uint32_t)s_stage_cyc[s], (uint32_t)(s_stage_cyc[s] >> 32), s_stage_max[s], s_stage_frames[s] };
    memcpy(out, v, sizeof v);
    return true;
}

bool aac_bench_frames(uint16_t chunk, uint8_t *out) {
    uint32_t first = (uint32_t)chunk * 64u;
    if (first >= AAC_BENCH_FRAME_TOTAL) return false;
    for (uint32_t i = 0; i < 64; i++) {
        uint32_t v = first + i < AAC_BENCH_FRAME_TOTAL ? s_frame_min[first + i] : 0xFFFFFFFFu;
        memcpy(out + 4 * i, &v, 4);
    }
    return true;
}
