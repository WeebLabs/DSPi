/*
 * aac_prof.h: DWT cycle laps of the AAC decoder stages (DSPI_AAC_BENCH builds, RP2350 only).
 * Every macro is empty otherwise, so the host tests and other images build the same code.
 * Stages and how aac_bench.c folds them: current_architecture.md "AAC decode bench".
 */
#ifndef AAC_PROF_H
#define AAC_PROF_H

#include <stdint.h>

// Wire order of DIAG.AAC_BENCH_STAGE: append only.
enum {
    AAC_PROF_LATM,      // LATM header and aac_dec_begin (timed by aac_bench.c)
    AAC_PROF_ELEM,      // element headers, section data, scalefactors, pulse and TNS side info
    AAC_PROF_HUFF,      // spectral Huffman decode and inverse quantisation (read_band, aac_band_m33)
    AAC_PROF_SPEC,      // rest of the band loop: zero bands, PNS, intensity, M/S
    AAC_PROF_TNS,       // TNS filters
    AAC_PROF_PREROT,    // long windows: IMDCT pre-rotation with the first FFT stage
    AAC_PROF_FFT,       // long windows: the middle FFT stages; short windows: the whole IMDCT
    AAC_PROF_POSTROT,   // long windows: bit reversal with the IMDCT post-rotation
    AAC_PROF_WINDOW,    // windowing, overlap-add and PCM16 conversion (aac_dec_output)
    AAC_PROF_OVERLAP,   // saving the overlap, a block behind the output from sample 576 on
    AAC_PROF_STAGES
};

#if defined(DSPI_AAC_BENCH) && defined(PICO_RP2350) && PICO_RP2350
#include "hardware/structs/m33.h"

typedef struct {
    uint32_t mark;
    uint32_t cur[AAC_PROF_STAGES];   // the frame in progress; aac_bench.c folds and clears it
    uint32_t laps;                   // laps taken since the bench started, for the overhead estimate
} AacProf;

extern AacProf aac_prof;

// The barrier keeps memory work on its side of a lap; register arithmetic may still cross it.
static inline __attribute__((always_inline)) uint32_t aac_prof_now(void) {
    __asm volatile ("" ::: "memory");
    return m33_hw->dwt_cyccnt;
}
#define AAC_PROF_MARK()  (aac_prof.mark = aac_prof_now())
#define AAC_PROF_LAP(s)  do { uint32_t _t = aac_prof_now(); aac_prof.cur[s] += _t - aac_prof.mark; \
                              aac_prof.mark = _t; aac_prof.laps++; } while (0)
#else
#define AAC_PROF_MARK()  do { } while (0)
#define AAC_PROF_LAP(s)  do { } while (0)
#endif

#endif // AAC_PROF_H
