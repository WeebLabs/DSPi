#ifndef DSP_PIPELINE_H
#define DSP_PIPELINE_H

#include <string.h>
#include "config.h"

// Filter storage
extern Filter filters[NUM_CHANNELS][MAX_BANDS];
extern EqParamPacket filter_recipes[NUM_CHANNELS][MAX_BANDS];
// Linkwitz Transform target Q per PEQ band (Q*512, 0 = 0.707 default);
// parallel to filter_recipes, read only for FILTER_LINKWITZ_TRANSFORM bands.
extern uint16_t peq_qp_x512[NUM_CHANNELS][MAX_BANDS];
extern float channel_delays_ms[NUM_CHANNELS];
extern bool channel_bypassed[NUM_CHANNELS];  // true if all bands in channel are flat

// Delay lines: all output channels on both platforms. Each holds the final
// signed 24-bit integer (S24, or Q14 PDM for the sub), split into an int16
// high plane and a uint8 low plane so every access stays aligned on M0+.
#define NUM_DELAY_CHANNELS NUM_OUTPUT_CHANNELS
extern int16_t delay_hi[NUM_DELAY_CHANNELS][MAX_DELAY_SAMPLES];
extern uint8_t delay_lo[NUM_DELAY_CHANNELS][MAX_DELAY_SAMPLES];
extern uint32_t delay_write_idx;
extern int32_t channel_delay_samples[NUM_DELAY_CHANNELS];
extern bool any_delay_active;  // True if any channel has non-zero delay
extern bool delay_parked[NUM_DELAY_CHANNELS];

// may_alias: on RP2350 the delay also runs on float rows finalized in place.
typedef int32_t delay_s24_t __attribute__((may_alias));

static inline void delay_lines_clear(void) {
    memset(delay_hi, 0, sizeof(delay_hi));
    memset(delay_lo, 0, sizeof(delay_lo));
}

void delay24_apply(int out, delay_s24_t *dst, uint32_t stride, uint32_t widx, uint32_t n,
                   bool enabled);

// One packet of output delay on n 24-bit ints, stride 1 (row) or 2 (interleaved pair).
// The zero-delay test is inline so undelayed outputs cost no call.
static inline void delay24_run(int out, delay_s24_t *dst, uint32_t stride, uint32_t widx,
                               uint32_t n, bool enabled) {
    if (channel_delay_samples[out] > 0)
        delay24_apply(out, dst, stride, widx, n, enabled);
}

// API
void dsp_init_default_filters(void);
void dsp_compute_coefficients(EqParamPacket *p, Filter *f, float sample_rate);
void dsp_recalculate_all_filters(float sample_rate);
void dsp_update_delay_samples(float sample_rate);

// Optimized processing function
#if PICO_RP2350
void dsp_process_channel_block(Filter * __restrict filters, float * __restrict samples,
                               uint32_t count, uint8_t channel);
#else
int32_t dsp_process_channel(Filter * __restrict filters, int32_t input_32, uint8_t channel);
void dsp_process_channel_block(Filter * __restrict filters, int32_t * __restrict samples,
                               uint32_t count, uint8_t channel);
#endif

// Math helper
int32_t fast_mul_q28(int32_t a, int32_t b);

#endif // DSP_PIPELINE_H