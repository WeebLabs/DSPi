/*
 * aptx_bench.c: see aptx_bench.h. Runs every selected variant over every vector each pass, a unit of blocks
 * per step, so the main loop and USB keep running; each unit is timed with interrupts off.
 */
#include "aptx_bench.h"

#include <string.h>
#include "bg_job.h"
#include "aptx_bench_frames.h"
#include "radio/aptx_dec.h"
#include "hardware/clocks.h"
#include "hardware/structs/m33.h"
#include "hardware/sync.h"

#define STEP_US 100u

_Static_assert(sizeof(AptxBenchResult) == 76, "DIAG.APTX_BENCH is 76 bytes");
_Static_assert(sizeof(AptxBenchRun) == 40, "DIAG.APTX_BENCH_RUN starts with 40 bytes");
_Static_assert(APTX_BENCH_FRAME_VECTORS == APTX_BENCH_VECTORS, "aptx_bench_frames.h holds HD then plain");
_Static_assert(APTX_BENCH_VARIANTS <= 16, "DIAG.APTX_BENCH_RUN indexes 16 variants");

#define APTX_BENCH_PTR(v) &aptx_bench_v##v,
static const AptxBenchVar *const k_var[APTX_BENCH_VARIANTS] = { APTX_BENCH_VAR_LIST(APTX_BENCH_PTR) };
__attribute__((aligned(32))) uint8_t aptx_bench_code[APTX_BENCH_CODE_MAX + APTX_BENCH_PAD];
// In .data, so it lands in SRAM0 to 3 while the .bss buffers here sit in SRAM4 to 7 (checked in the result).
__attribute__((aligned(32), section(".data.aptx_code_alt"))) uint8_t aptx_bench_code_alt[APTX_BENCH_CODE_MAX + APTX_BENCH_PAD];
__attribute__((aligned(32))) uint8_t aptx_bench_tab[APTX_BENCH_TAB_MAX + APTX_BENCH_PAD];
__attribute__((aligned(32))) uint8_t aptx_bench_state[sizeof(AptxDec) + APTX_BENCH_PAD];
#if APTX_BENCH_ALT_DATA
__attribute__((aligned(32), section(".data.aptx_tab_alt"))) uint8_t aptx_bench_tab_alt[APTX_BENCH_TAB_MAX + APTX_BENCH_PAD];
__attribute__((aligned(32), section(".data.aptx_state_alt"))) uint8_t aptx_bench_state_alt[sizeof(AptxDec) + APTX_BENCH_PAD];
#endif
int32_t aptx_bench_lr[2 * 4 * APTX_BENCH_UNIT_MAX];
uint8_t aptx_bench_ring[6 * APTX_BENCH_UNIT_MAX];
AptxBenchCfg aptx_bench_cfg;
static AptxBenchAcc s_acc[APTX_BENCH_VARIANTS][APTX_BENCH_VECTORS];
static AptxBenchResult s_res;
static BgJob s_job;          // filled at the first start, so it stays out of .data
static uint32_t s_t_start, s_blk;
static uint16_t s_est;
static uint8_t s_v, s_k;

static bool selected(unsigned v) { return aptx_bench_cfg.mask >> v & 1u; }

static void run_start(void) {
    if (!k_var[s_v]->init(aptx_bench_vec_hd[s_k] != 0)) s_res.ok = 0;
    s_acc[s_v][s_k].r.sum = 2166136261u;
    s_blk = 0;
}

// One unit; true once every pass is done.
static bool unit(void) {
    uint32_t t0 = time_us_32();
    unsigned bs = aptx_bench_vec_hd[s_k] ? 6u : 4u, total = aptx_bench_vec_blocks[s_k];
    unsigned u = aptx_bench_cfg.unit, n = total - s_blk < u ? total - s_blk : u;
    k_var[s_v]->run(aptx_bench_vec_data[s_k] + s_blk * bs, n, s_blk, &s_acc[s_v][s_k]);
    s_blk += n;
    bool done = false;
    if (s_blk >= total) {
        if (s_acc[s_v][s_k].r.sum != aptx_bench_vec_sum[s_k] || s_acc[s_v][s_k].r.bad) s_res.ok = 0;
        if (++s_k == APTX_BENCH_VECTORS) {
            s_k = 0;
            do {
                if (++s_v == APTX_BENCH_VARIANTS) {
                    s_v = 0;
                    done = ++s_res.passes_done >= s_res.passes;
                }
            } while (!selected(s_v));
        }
        if (!done) run_start();
    }
    uint32_t el = time_us_32() - t0, dec = s_est == BG_UNIT_UNMEASURED ? 0 : s_est - s_est / 64u;
    if (el < dec) el = dec;
    s_est = el > 0xFFFFu ? 0xFFFFu : (uint16_t)el;
    return done;
}

static bool step(void *ctx, uint32_t deadline_us) {
    (void)ctx;
    uint32_t t0 = time_us_32(), dl = t0 + STEP_US;
    if ((int32_t)(deadline_us - dl) < 0) dl = deadline_us;
    bool done;
    do {
        done = unit();
    } while (!done && !bg_out_of_time(dl, s_est));
    uint32_t el = time_us_32() - t0;
    if (el > s_res.step_worst_us) s_res.step_worst_us = el;
    s_res.steps++;
    if (done) {
        s_res.wall_us = time_us_32() - s_t_start;
        s_res.state = APTX_BENCH_DONE;
    }
    return done;
}

static __attribute__((noinline)) uint32_t empty_region(void) {
    uint32_t save = save_and_disable_interrupts();
    __asm volatile ("" ::: "memory");
    uint32_t t0 = m33_hw->dwt_cyccnt;
    __asm volatile ("" ::: "memory");
    uint32_t c = m33_hw->dwt_cyccnt - t0;
    restore_interrupts(save);
    return c;
}

int aptx_bench_start(const uint8_t *in, unsigned len) {
    if (bg_job_active(&s_job)) return APTX_BENCH_BUSY;
    uint8_t a[10] = { 0 };
    memcpy(a, in, len < sizeof a ? len : sizeof a);
    uint32_t mask;
    memcpy(&mask, a + 6, 4);
    mask &= (1u << APTX_BENCH_VARIANTS) - 1u;
    if (!mask) mask = (1u << APTX_BENCH_VARIANTS) - 1u;
    unsigned unit = a[1] ? a[1] : 2u;
    if (unit > APTX_BENCH_UNIT_MAX || a[2] >= APTX_BENCH_PAD || (a[2] & 1u) || a[3] >= APTX_BENCH_PAD ||
        (a[3] & 3u) || a[4] >= APTX_BENCH_PAD || (a[4] & 3u) ||
        (!APTX_BENCH_ALT_DATA && (a[5] & (APTX_BENCH_ALT_TAB | APTX_BENCH_ALT_STATE))))
        return APTX_BENCH_BAD_ARG;
    aptx_bench_cfg = (AptxBenchCfg){ (uint8_t)unit, a[2], a[3], a[4], a[5], mask };

    s_job.id = BG_JOB_APTX_BENCH;
    s_job.step = step;
    bg_job_register(&s_job);

    memset(&s_res, 0, sizeof s_res);
    memset(s_acc, 0, sizeof s_acc);
    for (unsigned v = 0; v < APTX_BENCH_VARIANTS; v++)
        for (unsigned k = 0; k < APTX_BENCH_VECTORS; k++) s_acc[v][k].r.min = 0xFFFFFFFFu;
    s_res.state = APTX_BENCH_RUNNING;
    s_res.ok = 1;
    s_res.passes = a[0] ? a[0] : 1u;
    s_res.variants = APTX_BENCH_VARIANTS;
    s_res.vectors = APTX_BENCH_VECTORS;
    s_res.unit_blocks = (uint8_t)unit;
    s_res.clk_sys_hz = clock_get_hz(clk_sys);
    s_res.state_bytes = sizeof(AptxDec);
    s_res.code_off = a[2];
    s_res.state_off = a[3];
    s_res.tab_off = a[4];
    s_res.flags = a[5];
    s_res.variant_mask = mask;
    s_res.code_addr = (uint32_t)(uintptr_t)((a[5] & APTX_BENCH_ALT_CODE ? aptx_bench_code_alt : aptx_bench_code) + a[2]);
    s_res.state_addr = (uint32_t)(uintptr_t)((a[5] & APTX_BENCH_ALT_STATE ? aptx_bench_state_alt : aptx_bench_state) + a[3]);
    s_res.tab_addr = (uint32_t)(uintptr_t)((a[5] & APTX_BENCH_ALT_TAB ? aptx_bench_tab_alt : aptx_bench_tab) + a[4]);
    for (unsigned k = 0; k < APTX_BENCH_VECTORS; k++) {
        s_res.hd_mask |= (uint8_t)((aptx_bench_vec_hd[k] != 0) << k);
        s_res.vec_blocks[k] = aptx_bench_vec_blocks[k];
        s_res.vec_expected[k] = aptx_bench_vec_sum[k];
        unsigned code, tab;
        k_var[APTX_BENCH_VARIANTS - 1]->sizes(aptx_bench_vec_hd[k] != 0, &code, &tab);
        s_res.table_bytes[k] = tab;
    }
    // DWT is per core and the bench runs on core 0.
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    empty_region();
    s_res.dwt_overhead = empty_region();

    s_k = 0;
    for (s_v = 0; !selected(s_v); s_v++) {}
    run_start();
    s_est = BG_UNIT_UNMEASURED;
    s_t_start = time_us_32();
    bg_job_start(&s_job);
    return APTX_BENCH_OK;
}

const AptxBenchResult *aptx_bench_result(void) { return &s_res; }

bool aptx_bench_run(uint16_t i, uint8_t *out) {
    if (i >= APTX_BENCH_VARIANTS * APTX_BENCH_VECTORS) return false;
    memcpy(out, &s_acc[i / 2u][i % 2u].r, sizeof(AptxBenchRun));
    unsigned code, tab;
    k_var[i / 2u]->sizes(true, &code, &tab);
    memcpy(out + 40, &code, 4);
    memcpy(out + 44, k_var[i / 2u]->name, 12);
    return true;
}

bool aptx_bench_hist(uint16_t i, uint8_t *out) {
    if (i >= APTX_BENCH_VARIANTS * APTX_BENCH_VECTORS) return false;
    memcpy(out, s_acc[i / 2u][i % 2u].hist, sizeof s_acc[0][0].hist);
    return true;
}

// aptx_micro.S: the probes and their executed instructions per body.
extern void (*const aptx_micro_fn[])(uint32_t *buf);
extern const uint8_t aptx_micro_insns[];
extern const uint32_t aptx_micro_count;

static __attribute__((section(".time_critical.aptx_micro_run"), noinline)) uint32_t micro_once(unsigned t,
                                                                                               uint32_t *buf) {
    void (*f)(uint32_t *) = aptx_micro_fn[t];
    uint32_t save = save_and_disable_interrupts();
    __asm volatile ("" ::: "memory");
    uint32_t t0 = m33_hw->dwt_cyccnt;
    f(buf);
    uint32_t c = m33_hw->dwt_cyccnt - t0;
    restore_interrupts(save);
    return c;
}

bool aptx_bench_micro(uint16_t t, uint8_t *out) {
    static uint32_t buf[32];
    if (t >= aptx_micro_count) return false;
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    uint32_t best = 0xFFFFFFFFu;
    for (unsigned i = 0; i < 5; i++) {
        uint32_t c = micro_once(t, buf);
        if (c < best) best = c;
    }
    uint32_t r[4] = { best, 64u * 32u, aptx_micro_insns[t], aptx_micro_count };
    memcpy(out, r, sizeof r);
    return true;
}
