/*
 * sbc_bench.h: DIAG.RADIO_SBC_BENCH (DSPI_RADIO_BENCH only). Decodes the 24 generated phone-config
 * frames (radio/sbc_bench_frames.h) as a background job, one SBC block per unit, and keeps timings.
 */
#ifndef SBC_BENCH_H
#define SBC_BENCH_H

#include <stdint.h>

typedef struct {
    uint8_t  state, ok, passes, passes_done;   // state 0 idle, 1 running, 2 done
    uint32_t frames, cpu_us, steps, wall_us;    // cpu_us: decode time inside units only
    uint16_t frame_min_us, frame_max_us;        // one frame: header, allocation and 16 blocks
    uint16_t block_worst_us, step_worst_us;
    uint32_t sum;                               // checksum of the last pass's PCM
} SbcBenchResult;

// 0, or -1 while a run is going or, in codec overlay builds, while the overlay's room is taken (sbc_bench.c).
int sbc_bench_start(uint8_t passes);
const SbcBenchResult *sbc_bench_result(void);

#endif // SBC_BENCH_H
