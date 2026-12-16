/*
 * ap_prof.h: DWT cycle laps of the AirPlay job (DSPI_AP_PROF bench builds, RP2350 only). Every macro
 * is empty otherwise. Buckets, laps and their use: current_architecture.md "AirPlay job profiler".
 */
#ifndef AP_PROF_H
#define AP_PROF_H

#include <stdint.h>

// Unit buckets, wire order of DIAG.AP_PROF: append only.
enum {
    AP_PROF_RICE,     // decoder step in the residual phase
    AP_PROF_PRED,     // decoder step in the predictor, integrator or escape phase
    AP_PROF_BEGIN,    // frame header (alac_dec_begin)
    AP_PROF_OUT,      // decoded frames staged (alac_dec_output and the stage copy)
    AP_PROF_ZERO,     // silence staged, conceal, a unit that found no work
    AP_PROF_TAKE,     // a packet copied out of the ring (ap_recv_take)
    AP_PROF_GIVEUP,   // a packet given up
    AP_PROF_AES,      // a decryption unit, cipher included (the cipher alone is aes_cyc)
    AP_PROF_INTAKE,   // a received record taken in
    AP_PROF_N
};

#if defined(DSPI_AP_PROF) && defined(PICO_RP2350) && PICO_RP2350
#include "hardware/structs/m33.h"

#define AP_PROF_STEP_BINS 8u   // step length: < 20, 40, 60, 100, 150, 200, 300 us, longer
#define AP_PROF_UNIT_BINS 6u   // units in a step: 0, 1, 2, 3, 4-7, 8 and more

typedef struct {
    uint64_t cyc[AP_PROF_N][2];       // [1]: the first unit of its step
    uint32_t n[AP_PROF_N][2], worst[AP_PROF_N][2];
    uint64_t aes_cyc;                 // inside ap_aes128_cbc_dec
    uint32_t aes_blocks;
    uint64_t step_cyc, wrap_cyc;      // ap_recv_step whole; job_step around it
    uint32_t last_step;               // cycles of the ap_recv_step in progress or last ended
    uint32_t steps, other_steps;      // all steps; those that ran RSA or a reply instead of units
    uint32_t step_worst, steps_100, steps_300;   // whole job_step, cycles; steps past 100 and 300 us
    uint32_t step_hist[AP_PROF_STEP_BINS], unit_hist[AP_PROF_UNIT_BINS];
    uint32_t t_clear;                 // time_us_32 at the last clear
    uint32_t cyc_100, cyc_300;        // thresholds in cycles at clk_sys
    uint8_t  bucket;                  // set by the playout unit that ran
} ApProf;

extern ApProf ap_prof;

static inline __attribute__((always_inline)) uint32_t ap_prof_now(void) {
    __asm volatile ("" ::: "memory");
    return m33_hw->dwt_cyccnt;
}
#define AP_PROF_ON 1
#define AP_PROF_BUCKET(b) (ap_prof.bucket = (uint8_t)(b))
#else
#define AP_PROF_ON 0
#define AP_PROF_BUCKET(b) do { } while (0)
#endif

#endif // AP_PROF_H
