/*
 * aptx_bench_var.c: one build of radio/aptx_dec.c and its timed loop for aptx_bench.c. CMake compiles it once per
 * variant with APTX_VAR (index), APTX_VAR_KIND (APTX_KIND_*) and APTX_VAR_NAME, and assembles radio/aptx_dec_m33.S
 * under the matching name for the assembly kinds.
 */
#if APTX_VAR_KIND == 1
#define APTX_RAM_PLACE 1
#endif
#if APTX_VAR_KIND <= 1
#define APTX_C_ONLY 1
#endif
#define APTX_VAR_FLASH_KERN (APTX_VAR_KIND == 2 || APTX_VAR_KIND == 4)
#if APTX_VAR_KIND >= 1
#define APTX_STREAM_RAM 1
#endif

#define APTX_CAT2(a, b) a##b
#define APTX_CAT(a, b) APTX_CAT2(a, b)
// Each build gets its own public names; the tables are static, so each also gets its own copy.
#define aptx_dec_init   APTX_CAT(aptx_dec_init_v, APTX_VAR)
#define aptx_dec_reset  APTX_CAT(aptx_dec_reset_v, APTX_VAR)
#define aptx_dec_block  APTX_CAT(aptx_dec_block_v, APTX_VAR)
#define aptx_dec_stream APTX_CAT(aptx_dec_stream_v, APTX_VAR)
#define aptx_dec_place  APTX_CAT(aptx_dec_place_v, APTX_VAR)
#define aptx_dec_place_sizes APTX_CAT(aptx_dec_place_sizes_v, APTX_VAR)
#define aptx_dec_place_src APTX_CAT(aptx_dec_place_src_v, APTX_VAR)
#define aptx_dec_place_use APTX_CAT(aptx_dec_place_use_v, APTX_VAR)
#define aptx_dec_block_m33 APTX_CAT(aptx_dec_block_m33_v, APTX_VAR)
#define aptx_dec_block_m33_end APTX_CAT(APTX_CAT(aptx_dec_block_m33_v, APTX_VAR), _end)
#include "radio/aptx_dec.c"

#include "aptx_bench.h"
#include "hardware/structs/m33.h"
#include "hardware/structs/xip.h"
#include "hardware/sync.h"

#define s_dec (*(AptxDec *)((aptx_bench_cfg.flags & APTX_BENCH_ALT_STATE ? aptx_bench_state_alt : aptx_bench_state) + \
                            aptx_bench_cfg.state_off))
#define s_tab ((aptx_bench_cfg.flags & APTX_BENCH_ALT_TAB ? aptx_bench_tab_alt : aptx_bench_tab) + aptx_bench_cfg.tab_off)

static inline __attribute__((always_inline)) uint32_t cyc(void) {
    __asm volatile ("" ::: "memory");
    return m33_hw->dwt_cyccnt;
}

static bool init(bool hd) {
    aptx_dec_init(&s_dec, hd);
#if APTX_VAR_KIND == 3   // APTX_KIND_ASM_COPY (enums are not visible to #if)
    unsigned code, tab;
    aptx_dec_place_sizes(hd, &code, &tab);
    if (code > APTX_BENCH_CODE_MAX || tab > APTX_BENCH_TAB_MAX) return false;
    uint8_t *c = aptx_bench_cfg.flags & APTX_BENCH_ALT_CODE ? aptx_bench_code_alt : aptx_bench_code;
    aptx_dec_place(&s_dec, c + aptx_bench_cfg.code_off, s_tab);
#elif APTX_VAR_KIND == 4
    unsigned code, tab;
    aptx_dec_place_sizes(hd, &code, &tab);
    if (tab > APTX_BENCH_TAB_MAX) return false;
    uintptr_t kern = s_dec.kern;
    aptx_dec_place(&s_dec, aptx_bench_code, s_tab);
    s_dec.kern = kern;   // tables from the copy, code from flash
#endif
    return true;
}

// One unit of n blocks in one aptx_dec_stream() call, the way the product feeds a packet. In RAM, so the timed
// region of a copied kernel fetches nothing through XIP.
static __attribute__((section(".time_critical.aptx_run"), noinline)) void run(const uint8_t *in, unsigned n,
                                                                               unsigned first, AptxBenchAcc *acc) {
    AptxBenchRun *r = &acc->r;
    AptxDec *d = &s_dec;
    unsigned bs = d->bs, used;
    int32_t *lr = aptx_bench_lr;
    for (unsigned k = 0; k < n * bs; k++) aptx_bench_ring[k] = in[k];   // the product's input ring is in RAM
    uint32_t errs = d->st.sync_errors;
#if APTX_VAR_FLASH_KERN
    if (aptx_bench_cfg.flags & APTX_BENCH_WARM_XIP) {   // stands in for pinned cache lines
        unsigned code, tab;
        aptx_dec_place_sizes(d->hd, &code, &tab);
        const volatile uint32_t *p = (const volatile uint32_t *)(d->kern & ~1u);
        for (unsigned k = 0; k < code / 4u; k += 2) (void)p[k];
    }
#endif
    xip_ctrl_hw->ctr_acc = 0;   // they saturate, so every unit starts them from 0
    xip_ctrl_hw->ctr_hit = 0;
    uint32_t save = save_and_disable_interrupts();
    uint32_t xa = xip_ctrl_hw->ctr_acc, xh = xip_ctrl_hw->ctr_hit;
    uint32_t t0 = cyc();
    unsigned pairs = aptx_dec_stream(d, aptx_bench_ring, n * bs, lr, n * APTX_PAIRS, &used);
    uint32_t c = cyc() - t0;
    uint32_t hit = xip_ctrl_hw->ctr_hit - xh, acc_n = xip_ctrl_hw->ctr_acc - xa;
    restore_interrupts(save);
    r->xip_acc += acc_n;
    r->xip_miss += acc_n - hit;
    uint64_t tot = ((uint64_t)r->cyc_hi << 32 | r->cyc_lo) + c;
    r->cyc_lo = (uint32_t)tot;
    r->cyc_hi = (uint32_t)(tot >> 32);
    r->blocks += n;
    uint32_t per = c / n;
    if (per < r->min) r->min = per;
    if (per > r->max) { r->max = per; r->max_at = first; }
    acc->hist[per / APTX_BENCH_BIN_CYC < APTX_BENCH_BINS ? per / APTX_BENCH_BIN_CYC : APTX_BENCH_BINS - 1] += n;
    if (pairs != n * APTX_PAIRS || used != n * bs) r->bad++;
    r->bad += d->st.sync_errors - errs;
    const uint8_t *b = (const uint8_t *)lr;
    uint32_t h = r->sum;
    for (unsigned k = 0; k < pairs * 8u; k++) { h ^= b[k]; h *= 16777619u; }
    r->sum = h;
}

const AptxBenchVar APTX_CAT(aptx_bench_v, APTX_VAR) = { init, run, aptx_dec_place_sizes, APTX_VAR_NAME };
