/*
 * dts_prof.c: storage and reset for the DTS stage profiler (dts_prof.h).
 */

#include "dts_prof.h"

#if defined(DSPI_AC3_BENCH) && PICO_RP2350

#include <string.h>
#include "pico/platform.h"
#include "hardware/structs/scb.h"
#include "hardware/sync.h"

DtsProf dts_prof;
DtsProf dts_prof_bench;
DtsProfMark ac3_prof_m, ac3_prof_mi;
volatile uint32_t dts_prof_irq_total;

#define PROF_NVEC (16 + NUM_IRQS)
_Static_assert(PROF_NVEC == sizeof(dts_prof.vec_n) / sizeof(dts_prof.vec_n[0]), "vector count");

// VTOR needs the table aligned to its size rounded up to a power of two.
static uint32_t prof_vtable[128] __attribute__((aligned(512)));
static const uint32_t *prof_orig;
static uint32_t prof_depth;

// Calls the handler the original table names.  Every SDK handler, the shared
// chain included, returns through LR, so a plain call works.
static void __not_in_flash_func(prof_irq_tramp)(void) {
    uint32_t ipsr;
    __asm volatile ("mrs %0, ipsr" : "=r" (ipsr));
    ipsr &= 0x1FFu;
    uint32_t t0 = m33_hw->dwt_cyccnt;
    prof_depth++;
    ((void (*)(void))prof_orig[ipsr])();
    prof_depth--;
    uint32_t dt = m33_hw->dwt_cyccnt - t0;
    if (ipsr < PROF_NVEC) { dts_prof.vec_cyc[ipsr] += dt; dts_prof.vec_n[ipsr]++; }
    if (!prof_depth) {
        dts_prof_irq_total += dt;
        dts_prof.irq_cyc += dt;
        dts_prof.irq_n++;
    }
}

void __not_in_flash_func(dts_prof_irq_hook)(int on) {
    uint32_t cur = scb_hw->vtor;
    if (on) {
        if (cur == (uint32_t)prof_vtable) return;
        if (prof_orig != (const uint32_t *)cur) {
            // Faults and the reserved slots go straight to the original handlers.
            prof_orig = (const uint32_t *)cur;
            for (int i = 0; i < 14; i++) prof_vtable[i] = prof_orig[i];
            for (int i = 14; i < PROF_NVEC; i++) prof_vtable[i] = (uint32_t)prof_irq_tramp;
        }
        uint32_t save = save_and_disable_interrupts();
        scb_hw->vtor = (uint32_t)prof_vtable;
        __dsb(); __isb();
        restore_interrupts(save);
    } else if (cur == (uint32_t)prof_vtable) {
        uint32_t save = save_and_disable_interrupts();
        scb_hw->vtor = (uint32_t)prof_orig;
        __dsb(); __isb();
        restore_interrupts(save);
    }
}

void __not_in_flash_func(ac3_prof_mark)(DtsProfMark *m) {
    m->t = m33_hw->dwt_cyccnt;
    m->irq = dts_prof_irq_total;
    m->xa = xip_ctrl_hw->ctr_acc;
    m->xh = xip_ctrl_hw->ctr_hit;
}

void __not_in_flash_func(ac3_prof_lap)(DtsProfMark *m, int s, uint32_t n) {
    DtsProfMark x;
    ac3_prof_mark(&x);
    DtsProfStage *p = &dts_prof.st[s];
    uint32_t cyc = x.t - m->t;
    p->cycles += cyc;
    p->calls++;
    p->units += n;
    if (cyc < p->min) p->min = cyc;
    if (cyc > p->max) p->max = cyc;
    p->irq += x.irq - m->irq;
    p->xacc += x.xa - m->xa;
    p->xhit += x.xh - m->xh;
    *m = x;
}

void dts_prof_reset(void) {
    // DWT is per core; everything timed here runs on core 0.
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    memset(&dts_prof, 0, sizeof(dts_prof));
    for (int s = 0; s < DTS_PROF_STAGES; s++) dts_prof.st[s].min = 0xFFFFFFFFu;
}

__attribute__((constructor)) static void dts_prof_boot(void) {
    dts_prof_reset();
}

#endif
