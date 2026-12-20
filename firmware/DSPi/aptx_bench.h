/*
 * aptx_bench.h: DIAG.APTX_BENCH_* (DSPI_APTX_BENCH, RP2350). Times radio/aptx_dec.c through
 * aptx_dec_stream() on the embedded aptX HD and aptX vectors in every build of the decoder CMake lists, as a
 * background job, plus the DIAG.APTX_MICRO timing probes. Fields and use: current_architecture.md "aptX decode bench".
 */
#ifndef APTX_BENCH_H
#define APTX_BENCH_H

#include <stdbool.h>
#include <stdint.h>
#include "aptx_bench_vars.h"   // generated: APTX_BENCH_VARIANTS, APTX_BENCH_VAR_LIST(X), APTX_BENCH_ALT_DATA

// Kinds of decoder build (aptx_bench_var.c): C with code and tables in flash or RAM, the assembly kernel run from
// flash (tables in flash, or copied to RAM), or copied to RAM at stream start as the product does. Every kind's stream wrapper and timed loop are in RAM
// except APTX_KIND_C_FLASH's wrapper.
enum { APTX_KIND_C_FLASH, APTX_KIND_C_RAM, APTX_KIND_ASM_FLASH, APTX_KIND_ASM_COPY, APTX_KIND_ASM_FLASH_TAB };
#define APTX_BENCH_CODE_MAX 4960u     // the input capture arena's free tail, where the product puts the kernel
#define APTX_BENCH_TAB_MAX  10496u    // the aptX HD tables block, rounded up
#define APTX_BENCH_PAD      32u       // room for the placement offsets
#define APTX_BENCH_VECTORS  2u        // 0 aptX HD, 1 aptX (CMakeLists.txt order)
#define APTX_BENCH_UNIT_MAX 110u      // blocks per call at most: one 660 B aptX HD packet
#define APTX_BENCH_BINS     64u       // block-time histogram: 64-cycle bins, the last holds the rest
#define APTX_BENCH_BIN_CYC  64u

enum { APTX_BENCH_IDLE, APTX_BENCH_RUNNING, APTX_BENCH_DONE };
// flags: kernel copies, tables or state in the second buffers (SRAM0 to 3; the first ones are in SRAM4 to 7); read a
// flash kernel through XIP before each unit.
enum { APTX_BENCH_ALT_CODE = 1, APTX_BENCH_WARM_XIP = 2, APTX_BENCH_ALT_TAB = 4, APTX_BENCH_ALT_STATE = 8 };

// One variant on one vector, all passes. Cycles are DWT counts on core 0 with interrupts off, per unit;
// min, max and the histogram hold the unit's cycles per block.
typedef struct {
    uint32_t cyc_lo, cyc_hi;      // summed block cycles
    uint32_t blocks;              // blocks timed
    uint32_t min, max, max_at;    // fastest and slowest unit per block, and the slowest one's first block
    uint32_t sum;                 // PCM digest of the last pass
    uint32_t bad;                 // parity failures (0 on a clean vector)
    uint32_t xip_acc, xip_miss;   // XIP cache accesses and misses inside the timed calls
} AptxBenchRun;

typedef struct {
    AptxBenchRun r;
    uint32_t hist[APTX_BENCH_BINS];
} AptxBenchAcc;

// The run's settings (DIAG.APTX_BENCH SET), read by the variants.
typedef struct {
    uint8_t  unit;                // blocks per timed call
    uint8_t  code_off, state_off, tab_off;   // bytes past a 32-byte boundary
    uint8_t  flags;
    uint32_t mask;                // variants to run
} AptxBenchCfg;
extern AptxBenchCfg aptx_bench_cfg;

// DIAG.APTX_BENCH reply, 76 B.
typedef struct {
    uint8_t  state, ok, passes, passes_done;   // ok: every run's digest matched and every copy fitted
    uint8_t  variants, vectors, hd_mask, unit_blocks;
    uint32_t clk_sys_hz;
    uint32_t wall_us, steps;
    uint32_t step_worst_us;
    uint32_t dwt_overhead;        // cycles of an empty timed region, included in every block time
    uint32_t state_bytes;         // sizeof(AptxDec)
    uint32_t vec_blocks[APTX_BENCH_VECTORS];
    uint32_t vec_expected[APTX_BENCH_VECTORS];
    uint32_t table_bytes[APTX_BENCH_VECTORS];
    uint8_t  code_off, state_off, tab_off, flags;
    uint32_t variant_mask;
    uint32_t code_addr, state_addr, tab_addr;   // where copies and the state went
} AptxBenchResult;

typedef struct {
    bool (*init)(bool hd);   // false if a copy does not fit its buffer
    void (*run)(const uint8_t *in, unsigned n, unsigned first, AptxBenchAcc *acc);
    void (*sizes)(bool hd, unsigned *code, unsigned *tables);
    char name[12];
} AptxBenchVar;
#define APTX_BENCH_DECL(v) extern const AptxBenchVar aptx_bench_v##v;
APTX_BENCH_VAR_LIST(APTX_BENCH_DECL)

// RAM the variants run from, shared since one variant runs at a time (aptx_bench.c).
extern uint8_t aptx_bench_code[APTX_BENCH_CODE_MAX + APTX_BENCH_PAD];
extern uint8_t aptx_bench_code_alt[APTX_BENCH_CODE_MAX + APTX_BENCH_PAD];
extern uint8_t aptx_bench_tab[APTX_BENCH_TAB_MAX + APTX_BENCH_PAD];
extern uint8_t aptx_bench_state[];
#if APTX_BENCH_ALT_DATA
extern uint8_t aptx_bench_tab_alt[APTX_BENCH_TAB_MAX + APTX_BENCH_PAD], aptx_bench_state_alt[];
#else
#define aptx_bench_tab_alt aptx_bench_tab           // images with C RAM variants have no second buffers (SET refuses 4, 8)
#define aptx_bench_state_alt aptx_bench_state
#endif
extern int32_t aptx_bench_lr[2 * 4 * APTX_BENCH_UNIT_MAX];
extern uint8_t aptx_bench_ring[6 * APTX_BENCH_UNIT_MAX];

enum { APTX_BENCH_OK = 0, APTX_BENCH_BUSY = -1, APTX_BENCH_BAD_ARG = -2 };
// DIAG.APTX_BENCH SET: u8 passes, u8 blocks per call (0 means 2), u8 code, state and table offsets, u8 flags,
// u32 variant mask (0 means all); missing trailing bytes are 0.
int aptx_bench_start(const uint8_t *in, unsigned len);
const AptxBenchResult *aptx_bench_result(void);
// DIAG.APTX_BENCH_RUN: run i = variant x 2 + vector: the 40 B AptxBenchRun, u32 kernel bytes, 12 B name.
bool aptx_bench_run(uint16_t i, uint8_t *out);
// DIAG.APTX_BENCH_HIST: the 256 B histogram of run i.
bool aptx_bench_hist(uint16_t i, uint8_t *out);
// DIAG.APTX_MICRO: probe t, timed from RAM with interrupts off (fewest of 5): u32 cycles, bodies, instructions
// per body, probe count. False out of range.
bool aptx_bench_micro(uint16_t t, uint8_t *out);

#endif // APTX_BENCH_H
