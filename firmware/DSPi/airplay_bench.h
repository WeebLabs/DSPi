/*
 * airplay_bench.h: DIAG.RADIO_RSA_BENCH (DSPI_RADIO_BENCH with the AirPlay key only). Runs one
 * RSA private operation or an AES-CBC pass as a background job and keeps its timings.
 */
#ifndef AIRPLAY_BENCH_H
#define AIRPLAY_BENCH_H

#include <stdint.h>

enum { AP_BENCH_SIGN = 1, AP_BENCH_UNWRAP, AP_BENCH_AES };

typedef struct {
    uint8_t  state, op, ok, err;     // state: AP_RSA_IDLE/BUSY/DONE/FAIL
    uint32_t wall_us, cpu_us, steps;
    uint16_t worst_step_us, worst_gap_us;   // gap: between the starts of consecutive steps
    uint32_t units, passes;
    uint32_t aes_bytes_per_s, aes_ns_per_1408, aes_check;
} ApBenchResult;

int airplay_bench_start(uint8_t op);   // 0, or -1 when busy or op is unknown
const ApBenchResult *airplay_bench_result(void);

#endif // AIRPLAY_BENCH_H
