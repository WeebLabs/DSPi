#pragma once

// ----------------------------------------------------------------------------
// Float -> S24 finalization of output blocks (RP2350).
//
// After the last float consumer (EQ/gain, loudness, limiter, RTA tap), each
// output row a slot or ADAT will read is converted IN PLACE to a clamped 24-bit
// sample held in an int32, then delayed in place. The slot ring writers and the
// ADAT encoder all read this integer form straight from the rows.
//
// The rows are declared float; every integer access to them must go through
// out_s24_t (may_alias) so GCC preserves cross-type access ordering.
// ----------------------------------------------------------------------------

#include <stdint.h>
#include <math.h>

typedef int32_t out_s24_t __attribute__((may_alias));

// Largest |x| in a block. Keep fmaxf: it compiles to VMAXNM, while an
// if (a > pk) compare pays a VMRS flag stall per sample. NaNs are ignored.
static inline float block_peak_abs(const float *buf, uint32_t n) {
    float pk = 0.0f;
    for (uint32_t i = 0; i < n; i++)
        pk = fmaxf(pk, fabsf(buf[i]));
    return pk;
}

// Returns the row's pre-clamp peak |x|, so metering needs no separate pass.
// Two samples per step, both loaded before either store: may_alias stops GCC
// from hoisting a load above the store, and one chain stalls on FPU latency.
static inline float output_block_to_s24_inplace(float *buf, uint32_t n) {
    out_s24_t *dst = (out_s24_t *)buf;
    float pk = 0.0f;
    uint32_t i = 0;
    for (; i + 1 < n; i += 2) {
        float v0 = buf[i], v1 = buf[i + 1];
        pk = fmaxf(pk, fabsf(v0));
        pk = fmaxf(pk, fabsf(v1));
        float x0 = fmaxf(-1.0f, fminf(1.0f, v0));
        float x1 = fmaxf(-1.0f, fminf(1.0f, v1));
        dst[i] = (int32_t)(x0 * 8388607.0f);
        dst[i + 1] = (int32_t)(x1 * 8388607.0f);
    }
    if (i < n) {
        float v = buf[i];
        pk = fmaxf(pk, fabsf(v));
        dst[i] = (int32_t)(fmaxf(-1.0f, fminf(1.0f, v)) * 8388607.0f);
    }
    return pk;
}
