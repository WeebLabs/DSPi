/*
 * aac_bench.h: DIAG.AAC_BENCH_* (DSPI_AAC_BENCH, RP2350). Decodes the embedded Apple 256 kbit/s
 * frames (aac_bench_frames.h) as a background job, one decoder call per unit, with the tables in
 * codec_dec. Fields and use: current_architecture.md "AAC decode bench".
 */
#ifndef AAC_BENCH_H
#define AAC_BENCH_H

#include <stdbool.h>
#include <stdint.h>

#define AAC_BENCH_OUT_RUN 128u   // pairs per aac_dec_output() call; aac_test --bench-sum uses the same
#define AAC_BENCH_MAX_VEC 2u

// Kinds of timed call. 1 to 4 are aac_dec.c's PH_* phase values, read before each step.
enum { AAC_BENCH_CALL_LATM, AAC_BENCH_CALL_ELEM, AAC_BENCH_CALL_SPEC, AAC_BENCH_CALL_TNS,
       AAC_BENCH_CALL_IMDCT, AAC_BENCH_CALL_OUT, AAC_BENCH_CALLS };

enum { AAC_BENCH_IDLE, AAC_BENCH_LOADING, AAC_BENCH_DECODING, AAC_BENCH_DONE, AAC_BENCH_ABORTED };

typedef struct {
    uint32_t frames;              // per pass
    uint32_t sum, expected;       // PCM checksum of the last pass, and the host's
    uint32_t cyc_lo, cyc_hi;      // cycles inside decoder calls, all passes
    uint32_t frame_max, frame_min;
    uint32_t min_sum;             // sum over frames of each frame's fewest cycles across passes
} AacBenchVec;

// DIAG.AAC_BENCH reply, 152 B; cycles are DWT counts on core 0, interrupts included.
typedef struct {
    uint8_t  state, ok, passes, passes_done;   // ok: every pass of every vector matched
    uint8_t  vectors, stages;
    uint16_t out_run;
    uint32_t clk_sys_hz;
    uint32_t errors;              // frames that failed to decode
    uint32_t calls;               // decoder calls timed
    uint32_t steps;               // background job steps
    uint32_t wall_us;
    uint16_t step_worst_us;       // longest background step
    uint16_t frame_calls_max;     // most decoder calls in one frame
    uint32_t table_bytes, table_cycles, table_chunk_worst;   // flash to codec_dec copy
    uint32_t xip_acc_k, xip_miss; // XIP cache accesses / 1024 and misses inside decoder calls
    uint32_t laps, lap_cyc;       // profiler laps taken, and the cycles one costs in flash code
    uint16_t record_max;          // largest embedded record, bytes
    uint16_t worst_frame;         // global frame index of the longest call of all
    uint32_t worst_call[AAC_BENCH_CALLS];   // longest single call of each kind, cycles
    AacBenchVec vec[AAC_BENCH_MAX_VEC];
} AacBenchResult;

enum { AAC_BENCH_OK = 0, AAC_BENCH_BUSY = -1, AAC_BENCH_REFUSED = -2 };
// Starts a run of passes (0 means 1). REFUSED while S/PDIF owns codec_dec or the capture arena.
int aac_bench_start(uint8_t passes);
const AacBenchResult *aac_bench_result(void);
// DIAG.AAC_BENCH_STAGE: 16 B for stage s (aac_prof.h). False when s is out of range.
bool aac_bench_stage(uint16_t s, uint8_t *out);
// DIAG.AAC_BENCH_FRAMES: 64 u32 fewest-cycle counts from frame 64 * chunk (0xFFFFFFFF none).
bool aac_bench_frames(uint16_t chunk, uint8_t *out);

#endif // AAC_BENCH_H
