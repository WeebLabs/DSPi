/*
 * sbc_bench.c: see sbc_bench.h. Bench-only statics; the production decoder state lives in the
 * Bluetooth lease (wifi_bluetooth/bluetooth_audio_subplan.md).
 */
#include "sbc_bench.h"

#include <string.h>
#include "bg_job.h"
#include "radio/sbc_dec.h"
#include "radio/sbc_bench_frames.h"

#define STEP_US 100u

static SbcDec s_dec;
static SbcBenchResult s_res;
static BgJob s_job;   // filled at the first start, so it stays out of .data
static uint32_t s_t_start, s_frame_us, s_sum;
static uint16_t s_est;
static uint8_t s_frame;
static bool s_in_frame;

static void put16(uint16_t *w, uint32_t us) {
    if (us > *w) *w = us > 0xFFFFu ? 0xFFFFu : (uint16_t)us;
}

// One unit: a frame's header and allocation, or one block of it.
static bool unit(void) {
    int32_t o0[SBC_MAX_SB], o1[SBC_MAX_SB];
    uint32_t t0 = time_us_32();
    bool more = true;
    if (!s_in_frame) {
        if (s_frame == 0) sbc_dec_reset(&s_dec);
        if (sbc_dec_begin(&s_dec, k_sbc_bench[s_frame], SBC_BENCH_FRAME_LEN) != SBC_BENCH_FRAME_LEN) return true;
        s_in_frame = true;
        s_frame_us = 0;
    } else if (s_frame & 1u) {   // odd frames through the PCM16 path (sbc_test --bench-header does the same)
        int16_t lr[2 * SBC_MAX_SB];
        more = sbc_dec_block16(&s_dec, lr);
        for (unsigned i = 0; more && i < SBC_MAX_SB; i++)
            s_sum += (uint32_t)(int32_t)lr[2 * i] * 3u + (uint32_t)(int32_t)lr[2 * i + 1];
    } else {
        more = sbc_dec_block(&s_dec, o0, o1);
        for (unsigned i = 0; more && i < SBC_MAX_SB; i++) s_sum += (uint32_t)o0[i] * 3u + (uint32_t)o1[i];
    }
    uint32_t el = time_us_32() - t0;
    s_res.cpu_us += el;
    s_frame_us += el;
    if (s_in_frame && more) put16(&s_res.block_worst_us, el);
    s_est = el > 0xFFFFu ? 0xFFFFu : (uint16_t)el;
    if (more) return false;
    s_in_frame = false;
    s_res.frames++;
    if (s_frame_us < s_res.frame_min_us) s_res.frame_min_us = (uint16_t)s_frame_us;
    put16(&s_res.frame_max_us, s_frame_us);
    if (++s_frame < SBC_BENCH_FRAMES) return false;
    s_frame = 0;
    s_res.sum = s_sum;
    s_res.ok = s_sum == SBC_BENCH_SUM && (s_res.passes_done == 0 || s_res.ok);
    s_sum = 0;
    return ++s_res.passes_done >= s_res.passes;
}

static bool step(void *ctx, uint32_t deadline_us) {
    (void)ctx;
    uint32_t t0 = time_us_32(), dl = t0 + STEP_US;
    if ((int32_t)(deadline_us - dl) < 0) dl = deadline_us;
    bool done = false;
    do {
        done = unit();
    } while (!done && !bg_out_of_time(dl, s_est));
    put16(&s_res.step_worst_us, time_us_32() - t0);
    s_res.steps++;
    if (done) {
        s_res.wall_us = time_us_32() - s_t_start;
        s_res.state = 2;
    }
    return done;
}

int sbc_bench_start(uint8_t passes) {
    if (bg_job_active(&s_job)) return -1;
    s_job.id = BG_JOB_SBC_BENCH;
    s_job.step = step;
    bg_job_register(&s_job);
    memset(&s_res, 0, sizeof s_res);
    s_res.passes = passes ? passes : 1u;
    s_res.frame_min_us = 0xFFFFu;
    s_res.state = 1;
    s_frame = 0;
    s_in_frame = false;
    s_sum = 0;
    s_est = BG_UNIT_UNMEASURED;
    s_t_start = time_us_32();
    bg_job_start(&s_job);
    return 0;
}

const SbcBenchResult *sbc_bench_result(void) { return &s_res; }
