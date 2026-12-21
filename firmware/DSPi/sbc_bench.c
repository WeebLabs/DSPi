/*
 * sbc_bench.c: see sbc_bench.h. Bench-only statics; the production decoder state lives in the
 * Bluetooth lease (wifi_bluetooth/bluetooth_audio_subplan.md).
 */
#include "sbc_bench.h"

#include <string.h>
#include "bg_job.h"
#include "bt_audio.h"
#include "input_capture_arena.h"
#include "radio/codec_ovl.h"
#include "radio/sbc_dec.h"
#include "radio/sbc_bench_frames.h"
#include "radio/sbc_prof.h"
#ifdef DSPI_SBC_PROF
#include "hardware/structs/xip.h"
#include "hardware/sync.h"
#endif

#define STEP_US 100u

static SbcDec s_dec;
static SbcBenchResult s_res;
static BgJob s_job;   // filled at the first start, so it stays out of .data
static uint32_t s_t_start, s_frame_us, s_sum;
static uint16_t s_est;
static uint8_t s_frame;
static bool s_in_frame;

#ifdef DSPI_SBC_PROF
SbcProf sbc_prof;
static uint32_t s_c0, s_xa0, s_xh0, s_fcyc, s_fxa, s_fxh;   // one call's start; the frame's sums

// Brackets each decoder call, so the bench's own bookkeeping between calls is not counted.
static inline void prof_in(void) {
    s_xa0 = xip_ctrl_hw->ctr_acc;
    s_xh0 = xip_ctrl_hw->ctr_hit;
    s_c0 = sbc_prof_now();
}

static inline void prof_out(void) {
    s_fcyc += sbc_prof_now() - s_c0;
    s_fxa += xip_ctrl_hw->ctr_acc - s_xa0;
    s_fxh += xip_ctrl_hw->ctr_hit - s_xh0;
}

// The XIP counters saturate, so each frame starts them from 0.
static void prof_frame_start(void) {
    memset(sbc_prof.cur, 0, sizeof sbc_prof.cur);
    s_fcyc = s_fxa = s_fxh = 0;
    xip_ctrl_hw->ctr_acc = 0;
    xip_ctrl_hw->ctr_hit = 0;
}

static void prof_frame_end(unsigned kind) {
    SbcProfKind *k = &sbc_prof.k[kind];
    for (unsigned i = 0; i < SBC_PROF_STAGES; i++) k->stage[i] += sbc_prof.cur[i];
    k->total += s_fcyc;
    k->frames++;
    if (s_fcyc < k->min) k->min = s_fcyc;
    if (s_fcyc > k->max) k->max = s_fcyc;
    k->xacc += s_fxa;
    k->xhit += s_fxh;
}

// One lap's cost, from 16 back to back, timed in flash code and in RAM code (placement may change it).
static inline __attribute__((always_inline)) uint32_t prof_laps(void) {
    SBC_PROF_MARK();
    uint32_t t0 = sbc_prof.mark;
    for (unsigned i = 0; i < 16; i++) SBC_PROF_LAP(SBC_PROF_BEGIN);
    return (sbc_prof.mark - t0) / 16u;
}
static __attribute__((noinline)) uint32_t prof_laps_flash(void) { return prof_laps(); }
static __attribute__((noinline)) uint32_t __not_in_flash_func(prof_laps_ram)(void) { return prof_laps(); }

// DWT is per core and the bench runs on core 0.
static void prof_reset(void) {
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    memset(&sbc_prof, 0, sizeof sbc_prof);
    for (unsigned i = 0; i < SBC_PROF_KINDS; i++) sbc_prof.k[i].min = 0xFFFFFFFFu;
    uint32_t save = save_and_disable_interrupts();
    prof_laps_flash();   // warms the XIP cache
    sbc_prof.lap_cyc = prof_laps_flash();
    sbc_prof.lap_ram_cyc = prof_laps_ram();
    restore_interrupts(save);
    sbc_prof.cur[SBC_PROF_BEGIN] = 0;
}
#else
#define prof_in() ((void)0)
#define prof_out() ((void)0)
#define prof_frame_start() ((void)0)
#define prof_frame_end(kind) ((void)0)
#define prof_reset() ((void)0)
#endif

static void put16(uint16_t *w, uint32_t us) {
    if (us > *w) *w = us > 0xFFFFu ? 0xFFFFu : (uint16_t)us;
}

#if DSPI_CODEC_OVL
_Static_assert(sizeof(((InputCaptureArena *)0)->usb_slots) <= sizeof(InputCaptureArena) - CODEC_OVL_TAIL,
               "USB's packet slots end before the code overlays' room");
#endif

// The SBC code overlay's room is free while USB holds the arena, or Bluetooth is the input on SBC.
static bool ovl_room(void) {
    return input_arena_get_owner() == INPUT_ARENA_USB || bt_audio_sbc_ovl_ok();
}

// One unit: the SBC code's load, a frame's header and allocation, or one block of it.
static bool unit(void) {
    int32_t o0[SBC_MAX_SB], o1[SBC_MAX_SB];
    if (!ovl_room()) {   // another input or codec took the room: the run ends
        s_res.ok = 0;
        return true;
    }
    if (!codec_ovl_ready(CODEC_OVL_SBC)) {
        codec_ovl_fetch(CODEC_OVL_SBC);
        return false;
    }
    uint32_t t0 = time_us_32();
    bool more = true;
    if (!s_in_frame) {
        if (s_frame == 0) sbc_dec_reset(&s_dec);
        prof_frame_start();
        prof_in();
        int len = sbc_dec_begin(&s_dec, k_sbc_bench[s_frame], SBC_BENCH_FRAME_LEN);
        prof_out();
        if (len != SBC_BENCH_FRAME_LEN) return true;
        s_in_frame = true;
        s_frame_us = 0;
    } else if (s_frame & 1u) {   // odd frames through the PCM16 path (sbc_test --bench-header does the same)
        int16_t lr[2 * SBC_MAX_SB];
        prof_in();
        more = sbc_dec_block16(&s_dec, lr);
        prof_out();
        for (unsigned i = 0; more && i < SBC_MAX_SB; i++)
            s_sum += (uint32_t)(int32_t)lr[2 * i] * 3u + (uint32_t)(int32_t)lr[2 * i + 1];
    } else {
        prof_in();
        more = sbc_dec_block(&s_dec, o0, o1);
        prof_out();
        for (unsigned i = 0; more && i < SBC_MAX_SB; i++) s_sum += (uint32_t)o0[i] * 3u + (uint32_t)o1[i];
    }
    uint32_t el = time_us_32() - t0;
    s_res.cpu_us += el;
    s_frame_us += el;
    if (s_in_frame && more) put16(&s_res.block_worst_us, el);
    s_est = el > 0xFFFFu ? 0xFFFFu : (uint16_t)el;
    if (more) return false;
    s_in_frame = false;
    prof_frame_end((s_frame & 1u) ? SBC_PROF_PCM16 : SBC_PROF_Q31);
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
    if (bg_job_active(&s_job) || !ovl_room()) return -1;
    if (input_arena_get_owner() == INPUT_ARENA_USB) codec_ovl_drop();   // another input may have written the room
    s_job.id = BG_JOB_SBC_BENCH;
    s_job.step = step;
    bg_job_register(&s_job);
    memset(&s_res, 0, sizeof s_res);
    s_res.passes = passes ? passes : 1u;
    s_res.frame_min_us = 0xFFFFu;
    s_res.state = 1;
    prof_reset();
    s_frame = 0;
    s_in_frame = false;
    s_sum = 0;
    s_est = BG_UNIT_UNMEASURED;
    s_t_start = time_us_32();
    bg_job_start(&s_job);
    return 0;
}

const SbcBenchResult *sbc_bench_result(void) { return &s_res; }
