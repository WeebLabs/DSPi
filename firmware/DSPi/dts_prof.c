/*
 * dts_prof.c: storage and reset for the DTS stage profiler (dts_prof.h).
 */

#include "dts_prof.h"

#if defined(DSPI_AC3_BENCH) && PICO_RP2350

#include <string.h>

DtsProf dts_prof;
DtsProf dts_prof_bench;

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
