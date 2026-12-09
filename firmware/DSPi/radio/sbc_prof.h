/*
 * sbc_prof.h: DWT cycle laps of the SBC decoder stages (DSPI_SBC_PROF bench builds, RP2350 only).
 * Every macro is empty otherwise. Stages, overhead and use: current_architecture.md "SBC stage profiler".
 */
#ifndef SBC_PROF_H
#define SBC_PROF_H

#include <stdint.h>

// Wire order of DIAG.RADIO_SBC_PROF: append only.
enum {
    SBC_PROF_BEGIN,    // sbc_dec_begin: header, CRC, joint flags, scale factors
    SBC_PROF_ALLOC,    // bit allocation
    SBC_PROF_UNPACK,   // sample read and dequantisation, wide samples included
    SBC_PROF_JOINT,    // joint stereo sums and differences
    SBC_PROF_MATRIX,   // matrixing (DCT) of both channels into the history
    SBC_PROF_WINDOW,   // window and output (Q31 or PCM16)
    SBC_PROF_STAGES
};
enum { SBC_PROF_Q31, SBC_PROF_PCM16, SBC_PROF_KINDS };   // DIAG.RADIO_SBC_PROF wValue

#if defined(DSPI_SBC_PROF) && defined(PICO_RP2350) && PICO_RP2350
#include "hardware/structs/m33.h"

typedef struct {
    uint64_t stage[SBC_PROF_STAGES];
    uint64_t total;               // the decoder calls themselves, timed by sbc_bench.c
    uint32_t frames, min, max;    // min and max of one frame's total
    uint32_t xacc, xhit;          // XIP cache accesses and hits inside the calls (both cores, DMA)
} SbcProfKind;

typedef struct {
    uint32_t mark;
    uint32_t cur[SBC_PROF_STAGES];   // the frame in progress; sbc_bench.c folds it into k
    SbcProfKind k[SBC_PROF_KINDS];
    uint32_t lap_cyc, lap_ram_cyc;   // one lap in flash code and in RAM code, at the bench start
} SbcProf;

extern SbcProf sbc_prof;

// The barrier keeps memory work on its side of a lap; register arithmetic may still cross it.
static inline __attribute__((always_inline)) uint32_t sbc_prof_now(void) {
    __asm volatile ("" ::: "memory");
    return m33_hw->dwt_cyccnt;
}
#define SBC_PROF_MARK()  (sbc_prof.mark = sbc_prof_now())
#define SBC_PROF_LAP(s)  do { uint32_t _t = sbc_prof_now(); sbc_prof.cur[s] += _t - sbc_prof.mark; \
                              sbc_prof.mark = _t; } while (0)
#else
#define SBC_PROF_MARK()  do { } while (0)
#define SBC_PROF_LAP(s)  do { } while (0)
#endif

#endif // SBC_PROF_H
