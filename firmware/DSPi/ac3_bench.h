/*
 * ac3_bench.h; on-device AC-3 and DTS core decode bench (DSPI_AC3_BENCH
 * builds only).
 *
 * Decodes an embedded frame set in a loop on the main loop, times it with
 * time_us_32(), and checks the output checksum against the host harness
 * (tools/ac3_test, tools/dts_test).  See ac3_dts_decoding_plan.md.
 */

#ifndef AC3_BENCH_H
#define AC3_BENCH_H

#include <stdint.h>

// Codec selector, byte 0 of DIAG.AC3_BENCH_RUN.
#define AC3_BENCH_CODEC_AC3  0
#define AC3_BENCH_CODEC_DTS  1
#define AC3_BENCH_CODEC_AC3_LIVE 2   // the next live AC-3 frame, captured after its CRC

typedef struct __attribute__((packed)) {
    uint8_t  state;         // 0 idle, 1 requested, 2 done
    uint8_t  ram_hot;       // 0 XIP only, 1 kernels in RAM, 2 kernels + parsers (codec's level)
    uint8_t  frame_count;   // frames in the embedded set
    uint8_t  checksum_ok;   // 1 when the decode matched the host checksum
    uint32_t passes;        // passes over the set in the last run
    uint32_t total_us;      // wall time of the whole run
    uint32_t min_frame_us;  // fastest single frame (header + all blocks)
    uint32_t max_frame_us;  // slowest single frame
    uint32_t header_us;     // summed frame header and side info time
    uint32_t block_us;      // summed block decode time
    uint32_t sys_clk_hz;
    uint32_t checksum;      // FNV-1a of the decoded samples, last pass
    uint32_t expected;      // host checksum embedded with the frames
    uint32_t errors;        // frame or block decode failures
    // Appended for DTS; a 44-byte read still gets the AC-3 layout above.
    uint8_t  codec;         // AC3_BENCH_CODEC_*
    uint8_t  blocks_per_frame;
    uint16_t frame_samples; // 1536 AC-3, 512 DTS
} Ac3BenchResult;           // 48 bytes

// From DIAG.AC3_BENCH_RUN: schedule a run of `passes` passes (0 = 10).
void ac3_bench_request(uint32_t passes, uint8_t codec);
// Main loop: runs a requested bench to completion (blocks the loop).
void ac3_bench_service(void);
void ac3_bench_get(Ac3BenchResult *out);
// Stream layer hook: copies a CRC-checked live AC-3 frame when a live run waits for one.
void ac3_bench_grab(const uint8_t *buf, uint32_t len);

#endif // AC3_BENCH_H
