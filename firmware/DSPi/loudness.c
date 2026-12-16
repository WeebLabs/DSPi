#include <math.h>
#include <string.h>
#include "loudness.h"
#include "bg_job.h"
#include "dsp_svf.h"

// Live pair plus spare: a compute writes the pair not published.  Why two are
// enough: current_architecture.md "Loudness Compensation".
static LoudnessCoeffs loudness_coeff_bufs[2][LOUDNESS_BIQUAD_COUNT];
const LoudnessCoeffs *volatile current_loudness_coeffs = NULL;

// Per-output filter state (BSS; each output touched by exactly one core)
LoudnessOutputState loudness_output_state[NUM_OUTPUT_CHANNELS];

// ----------------------------------------------------------------------------
// ISO 226:2003 Table 1 values at the two shelf anchor frequencies.  Lu is
// signed (negative away from 1 kHz).
// ----------------------------------------------------------------------------

// f = 31.5 Hz: af = 0.480, Lu = -23.0, Tf = 59.5
#define ISO_31_5_TF  59.5f
#define ISO_31_5_AF  0.480f
#define ISO_31_5_LU  (-23.0f)

// f = 12500 Hz: af = 0.301, Lu = -3.1, Tf = 12.3
#define ISO_12K5_TF  12.3f
#define ISO_12K5_AF  0.301f
#define ISO_12K5_LU  (-3.1f)

// A 120 Hz Q 0.4 shelf is about 87 % of its plateau at 31.5 Hz; this lands it on the ISO value there.
#define LOW_SHELF_ANCHOR_SCALE  1.15f

// Past about 18 dB the RP2040 Q28 b1 of the 10 kHz shelf overflows at 96 kHz.
#define HIGH_SHELF_MAX_DB  12.0f

// ----------------------------------------------------------------------------
// ISO 226:2003 SPL calculation (Equations 1-2 from the standard)
//
// Af = 4.47e-3 × (10^(0.025×Ln) - 1.15) + (0.4 × 10^((Tf+Lu)/10 - 9))^αf
// Lp = (10/αf) × log10(Af) - Lu + 94
// ----------------------------------------------------------------------------

static float iso226_spl(float Tf, float af, float Lu, float phon) {
    // Threshold term: (0.4 * 10^((Tf+Lu)/10 - 9))^af
    float B = 0.4f * powf(10.0f, (Tf + Lu) / 10.0f - 9.0f);
    float threshold = powf(B, af);

    // Af = phon-dependent term + threshold
    float Af = 4.47e-3f * (powf(10.0f, 0.025f * phon) - 1.15f) + threshold;

    // Clamp to avoid log of negative/zero
    if (Af < 1e-10f) Af = 1e-10f;

    // Lp = (10/αf) * log10(Af) - Lu + 94
    return (10.0f / af) * log10f(Af) - Lu + 94.0f;
}

// Compute loudness compensation gain at a given frequency for a volume step
// Returns the gain in dB that should be applied
static float loudness_compensation_db(float Tf, float af, float Lu,
                                       float ref_spl, float effective_phon,
                                       float intensity_pct) {
    // At reference level, no compensation
    if (effective_phon >= ref_spl) return 0.0f;

    // SPL at this frequency for the reference phon level
    float spl_ref = iso226_spl(Tf, af, Lu, ref_spl);

    // SPL at this frequency for the effective (reduced) phon level
    float spl_eff = iso226_spl(Tf, af, Lu, effective_phon);

    // The equal-loudness contour difference minus the actual volume change
    // compensation = [L(f, eff_phon) - L(f, ref_phon)] - (eff_phon - ref_phon)
    // This gives how much MORE (or less) the SPL drops at this frequency
    // compared to the flat attenuation at 1 kHz
    float flat_change = effective_phon - ref_spl;  // negative (volume reduced)
    float freq_change = spl_eff - spl_ref;         // how much SPL actually changes at this freq
    float compensation = freq_change - flat_change; // positive = need boost

    // Scale by intensity
    compensation *= (intensity_pct / 100.0f);

    return compensation;
}

// ----------------------------------------------------------------------------
// RBJ Shelf Biquad Coefficient Computation
// Same equations as dsp_compute_coefficients() in dsp_pipeline.c
// ----------------------------------------------------------------------------

static void compute_shelf_coeffs(float freq, float Q, float gain_db,
                                  int is_high_shelf, float sample_rate,
                                  LoudnessCoeffs *out) {
    // Identity if no gain
    if (fabsf(gain_db) < 0.01f) {
        out->bypass = true;
#if PICO_RP2350
        // Identity (y = x, state stays zero) so the RP2350 kernel can run it fused with its partner.
        out->sva1 = 0.0f; out->sva2 = 0.0f; out->g = 0.0f;
        out->svm0 = 1.0f; out->svm1 = 0.0f; out->svm2 = 0.0f;
#else
        out->b0 = 1 << FILTER_SHIFT; out->b1 = 0; out->b2 = 0;
        out->a1 = 0; out->a2 = 0;
#endif
        return;
    }

    out->bypass = false;

    float A = powf(10.0f, gain_db / 40.0f);

#if PICO_RP2350
    // SVF shelf coefficients (Simper, "SvfLinearTrapAllOutputs", Cytomic 2021)
    // k = 1/Q matches RBJ Audio-EQ-Cookbook shelf response exactly.
    float g = tanf(3.1415926535f * freq / sample_rate);
    float sqrtA = sqrtf(A);

    if (is_high_shelf) {
        g = g * sqrtA;
    } else {
        g = g / sqrtA;
    }
    float k = 1.0f / Q;

    out->sva1 = 1.0f / (1.0f + g * (g + k));
    out->sva2 = g * out->sva1;
    out->g = g;

    if (is_high_shelf) {
        out->svm0 = A * A;
        out->svm1 = k * (1.0f - A) * A;
        out->svm2 = 1.0f - A * A;
    } else {
        out->svm0 = 1.0f;
        out->svm1 = k * (A - 1.0f);
        out->svm2 = A * A - 1.0f;
    }
#else
    float omega = 2.0f * 3.1415926535f * freq / sample_rate;
    float sn = sinf(omega);
    float cs = cosf(omega);
    float alpha = sn / (2.0f * Q);
    float sqrtA = sqrtf(A);

    float a0_f, a1_f, a2_f, b0_f, b1_f, b2_f;

    if (is_high_shelf) {
        b0_f = A * ((A + 1) + (A - 1) * cs + 2 * sqrtA * alpha);
        b1_f = -2 * A * ((A - 1) + (A + 1) * cs);
        b2_f = A * ((A + 1) + (A - 1) * cs - 2 * sqrtA * alpha);
        a0_f = (A + 1) - (A - 1) * cs + 2 * sqrtA * alpha;
        a1_f = 2 * ((A - 1) - (A + 1) * cs);
        a2_f = (A + 1) - (A - 1) * cs - 2 * sqrtA * alpha;
    } else {
        b0_f = A * ((A + 1) - (A - 1) * cs + 2 * sqrtA * alpha);
        b1_f = 2 * A * ((A - 1) - (A + 1) * cs);
        b2_f = A * ((A + 1) - (A - 1) * cs - 2 * sqrtA * alpha);
        a0_f = (A + 1) + (A - 1) * cs + 2 * sqrtA * alpha;
        a1_f = -2 * ((A - 1) + (A + 1) * cs);
        a2_f = (A + 1) + (A - 1) * cs - 2 * sqrtA * alpha;
    }

    float scale = (float)(1LL << FILTER_SHIFT);
    out->b0 = (int32_t)((b0_f / a0_f) * scale);
    out->b1 = (int32_t)((b1_f / a0_f) * scale);
    out->b2 = (int32_t)((b2_f / a0_f) * scale);
    out->a1 = (int32_t)((a1_f / a0_f) * scale);
    out->a2 = (int32_t)((a2_f / a0_f) * scale);
#endif
}

// ----------------------------------------------------------------------------
// Coefficient computation (Core 0 main loop, not time-critical)
// ----------------------------------------------------------------------------

// One volume step's two shelves.
static void compute_vol_step(int vol_idx, float ref_spl, float intensity_pct, bool treble, float sample_rate,
                             LoudnessCoeffs out[LOUDNESS_BIQUAD_COUNT]) {
    // Fit to ISO 226 from 20 Hz to 12.5 kHz: current_architecture.md "Loudness Compensation".
    static const float shelf_freq[2] = { 120.0f, 10000.0f };
    static const float shelf_Q[2] = { 0.4f, 1.0f };

    // Volume in dB: index 0 = -60 dB (silent), index 60 = 0 dB
    float vol_db = (float)(vol_idx - 60);

    // Effective phon = ref_spl + vol_db, clamped to [20, ref_spl]
    float effective_phon = ref_spl + vol_db;
    if (effective_phon < 20.0f) effective_phon = 20.0f;
    if (effective_phon > ref_spl) effective_phon = ref_spl;

    float low_gain_db = LOW_SHELF_ANCHOR_SCALE * loudness_compensation_db(
        ISO_31_5_TF, ISO_31_5_AF, ISO_31_5_LU,
        ref_spl, effective_phon, intensity_pct);

    float high_gain_db = treble ? loudness_compensation_db(
        ISO_12K5_TF, ISO_12K5_AF, ISO_12K5_LU,
        ref_spl, effective_phon, intensity_pct) : 0.0f;
    if (high_gain_db > HIGH_SHELF_MAX_DB) high_gain_db = HIGH_SHELF_MAX_DB;

    compute_shelf_coeffs(shelf_freq[0], shelf_Q[0], low_gain_db, 0, sample_rate, &out[0]);
    compute_shelf_coeffs(shelf_freq[1], shelf_Q[1], high_gain_db, 1, sample_rate, &out[1]);
}

// State the next compute is for; a begin overwrites it, so bursts collapse.
static struct {
    uint8_t vol_index;
    bool    treble;
    float   ref_spl, intensity_pct, sample_rate;
} want;

static void compute_and_publish(void) {
    LoudnessCoeffs *dst = loudness_coeff_bufs[current_loudness_coeffs == loudness_coeff_bufs[0] ? 1 : 0];
    compute_vol_step(want.vol_index, want.ref_spl, want.intensity_pct, want.treble, want.sample_rate, dst);
    current_loudness_coeffs = dst;
}

// One volume step is one unit of unmeasured cost, so it gets a step of its own.
static bool update_job_step(void *ctx, uint32_t deadline_us) {
    (void)ctx; (void)deadline_us;
    compute_and_publish();
    return true;
}

static BgJob update_job = { BG_JOB_LOUDNESS, update_job_step, NULL, false };

// Returns false (and publishes NULL) when loudness is off.
static bool set_want(bool enabled, uint8_t vol_index, float ref_spl, float intensity_pct, bool treble,
                     float sample_rate) {
    if (!enabled) {
        bg_job_cancel(&update_job);
        current_loudness_coeffs = NULL;
        return false;
    }
    if (vol_index >= LOUDNESS_VOL_STEPS) vol_index = LOUDNESS_VOL_STEPS - 1;
    if (sample_rate < 1.0f) sample_rate = 48000.0f;
    // Bulk SET and preset load pass these raw; the negated tests also catch NaN.
    if (!(ref_spl >= LOUDNESS_REF_SPL_MIN)) ref_spl = LOUDNESS_REF_SPL_MIN;
    if (ref_spl > LOUDNESS_REF_SPL_MAX) ref_spl = LOUDNESS_REF_SPL_MAX;
    if (!(intensity_pct >= LOUDNESS_INTENSITY_MIN)) intensity_pct = LOUDNESS_INTENSITY_MIN;
    if (intensity_pct > LOUDNESS_INTENSITY_MAX) intensity_pct = LOUDNESS_INTENSITY_MAX;
    want.vol_index = vol_index;
    want.treble = treble;
    want.ref_spl = ref_spl;
    want.intensity_pct = intensity_pct;
    want.sample_rate = sample_rate;
    return true;
}

void loudness_update_begin(bool enabled, uint8_t vol_index, float ref_spl, float intensity_pct, bool treble,
                           float sample_rate) {
    if (!set_want(enabled, vol_index, ref_spl, intensity_pct, treble, sample_rate)) return;
    bg_job_register(&update_job);
    bg_job_start(&update_job);
}

void loudness_update_now(bool enabled, uint8_t vol_index, float ref_spl, float intensity_pct, bool treble,
                         float sample_rate) {
    if (!set_want(enabled, vol_index, ref_spl, intensity_pct, treble, sample_rate)) return;
    bg_job_cancel(&update_job);
    compute_and_publish();
}

#if PICO_RP2350
// Half-state SVF shelf arms from dsp_svf.h, both shelves fused per sample; state keeps its standard meaning.
#define LOUD_SECTION(lc, st, n) \
    const float A1_##n = (lc)->sva1 + (lc)->sva1, a2_##n = (lc)->sva2, g_##n = (lc)->g; \
    const float m0_##n = (lc)->svm0, m1_##n = (lc)->svm1, m2_##n = (lc)->svm2; \
    float h1_##n = 0.5f * (st)->ic1eq, ic2_##n = (st)->ic2eq; \
    float v1_##n, v2_##n, v3_##n, gv_##n
#define LOUD_STORE(st, n) (st)->ic1eq = h1_##n + h1_##n; (st)->ic2eq = ic2_##n

DSP_TIME_CRITICAL
void loudness_process_output_block(const LoudnessCoeffs * __restrict lc_arr,
                                   LoudnessOutputState * __restrict st_out,
                                   float * __restrict buf, uint32_t n) {
    _Static_assert(LOUDNESS_BIQUAD_COUNT == 2, "kernel fuses exactly two shelves");
    const LoudnessCoeffs *l0 = &lc_arr[0], *l1 = &lc_arr[1];
    LoudnessSvfState *s0 = &st_out->f[0], *s1 = &st_out->f[1];
    float x, y, z;
    if (l0->bypass) { s0->ic1eq = 0.0f; s0->ic2eq = 0.0f; }
    if (l1->bypass) { s1->ic1eq = 0.0f; s1->ic2eq = 0.0f; }
    if (l0->bypass && l1->bypass) return;
    // A bypassed shelf carries identity coefficients and zero state, so it passes x through exactly.
    LOUD_SECTION(l0, s0, 0); LOUD_SECTION(l1, s1, 1);
    // 2x unroll: 4x measured about 14 % faster but costs 456 B of .data the budget does not have.
    for (uint32_t i = 0; i + 2 <= n; i += 2) {
        SVF_S2(buf[i], SVF_SHELF, SVF_SHELF) SVF_S2(buf[i + 1], SVF_SHELF, SVF_SHELF)
    }
    if (n & 1) SVF_S2(buf[n - 1], SVF_SHELF, SVF_SHELF)
    LOUD_STORE(s0, 0); LOUD_STORE(s1, 1);
}
#endif
