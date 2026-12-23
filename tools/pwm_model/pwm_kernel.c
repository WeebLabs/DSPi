// Prototype of the proposed PWM modulator kernel, with the cheaper variants as build options.
// Built natively as the bit-exact reference for run_fixed.py and cross-compiled to count cycles.
// Design: Documentation/Features/pwm_output_plan.md.
#include <stdint.h>

#ifndef PWM_K
#define PWM_K 8            // pulses per input sample
#endif
#ifndef PWM_TOP
#define PWM_TOP 400        // phase-correct TOP: period is 2*TOP sys cycles
#endif
#ifndef PWM_INTERP
#define PWM_INTERP 3       // 3 cubic B-spline with prefilter, 1 linear, 0 hold
#endif
#ifndef PWM_CORRECT
#define PWM_CORRECT 1      // pulse-shape correction, cubic interpolation only
#endif
#ifndef PWM_ORDER
#define PWM_ORDER 3        // noise shaper order 1..3, or 0 for the per-sample pattern table
#endif
#ifndef PWM_MUL32
#define PWM_MUL32 0        // High's correction: 1 is the RP2350's 32x32 high-word form, 0 the 16-bit cubes
#endif

#define PRE_TAPS 9
#define PWM_HALF ((PWM_TOP / 2) << 20)   // idle compare value: the driver's hold word, floor(TOP/2)
#define PWM_SH (PWM_MUL32 && PWM_TOP > 511)   // TOP << 22 must fit int32
// Correction offset: an odd TOP idles half a count low; rounded to 2^(10 + SH) so silence stays exact.
#define PWM_D0 ((1 << 29) + ((PWM_TOP & 1) ? ((((1 << (19 - PWM_SH)) + PWM_TOP / 2) / PWM_TOP) << (10 + PWM_SH)) : 0))
#define PWM_CENTRE (PWM_HALF + (PWM_D0 >> 10) * PWM_TOP)
#if PWM_CORRECT && PWM_INTERP == 3 && (PWM_TOP < 16 || PWM_TOP > 1000)
#error "pulse-shape correction is proven overflow-free only for 16 <= TOP <= 1000"
#endif
#define PWM_GAIN (PWM_INTERP == 3 ? PWM_K * PWM_K * PWM_K : PWM_INTERP == 1 ? PWM_K : 1)

typedef struct {
    int32_t hist[PRE_TAPS];     // input history for the spline prefilter
    uint32_t z[4];              // comb delays (wrapping arithmetic is intended)
    uint32_t i1, i2, i3, i4;    // integrators; i4 is the AC part of the output
    int32_t e1, e2, e3;         // shaped quantiser error, Q20 counts
    int32_t c1, c2;             // High: cubes of the next and last pulse's low fraction, minus the idle cube
} pwm_ch_t;

// Cardinal cubic B-spline prefilter, sqrt(3) * (sqrt(3) - 2)^|k|, DC-normalised.
static const double pre_h[5] = {1.7255390, -0.4623569, 0.1238882, -0.0331957, 0.0088948};

// c[0..4] prefilter taps, c[5] right shift. The integrator output is Q30 duty when the
// correction is on and Q20 compare counts otherwise.
void pwm_coeffs(double mod, int32_t *c) {
    double full = PWM_CORRECT ? 1073741824.0 : (double)PWM_TOP * 1048576.0;
    double g = mod * 0.5 * full / 262144.0 / (double)PWM_GAIN;   // input arrives as S24 >> 5
    int sh = 0;
    while (g * (PWM_INTERP == 3 ? pre_h[0] : 1.0) * (double)(1 << sh) < 512.0) sh++;
    for (int i = 0; i < 5; i++) {
        double h = (PWM_INTERP == 3 ? pre_h[i] : (i == 0 ? 1.0 : 0.0)) * g * (double)(1 << sh);
        c[i] = (int32_t)(h + (h < 0 ? -0.5 : 0.5));
    }
    c[5] = sh;
}

// Cube of a Q30 low fraction: Q26 with PWM_MUL32 (clamped to [0, 1) only when TOP is halved), else Q30
// with the fraction clamped to [0, 1) on 15 bits. Either way any second difference of three of them fits int32.
static inline int32_t pwm_cube(int32_t d) {
#if PWM_MUL32
    if (PWM_SH) d = d < 0 ? 0 : d > 0x3FFFFFFF ? 0x3FFFFFFF : d;
    int32_t sq = (int32_t)(((int64_t)d * d) >> 32);
    return (int32_t)(((int64_t)sq * d) >> 32);
#else
    int32_t w = d >> 15;
    if (w < 0) w = 0;
    if (w > 32767) w = 32767;
    return (int32_t)((((uint32_t)w * (uint32_t)w) >> 15) * (uint32_t)w);
#endif
}

static inline int32_t pwm_prefilter(pwm_ch_t *s, const int32_t *c, int32_t x) {
    if (x > 8388607) x = 8388607;
    if (x < -8388607) x = -8388607;
    x >>= 5;                    // 19 bits keeps every product inside 32
#if PWM_INTERP == 3
    for (int i = PRE_TAPS - 1; i > 0; i--) s->hist[i] = s->hist[i - 1];
    s->hist[0] = x;
    int32_t acc = c[0] * s->hist[4];
    for (int i = 1; i <= 4; i++) acc += c[i] * (s->hist[4 - i] + s->hist[4 + i]);
    return acc >> c[5];
#else
    return (c[0] * x) >> c[5];
#endif
}

#if PWM_ORDER == 0
// Row r spreads r extra counts over the 8 pulses of one sample.
static const uint8_t pwm_pat[8] = {0x00, 0x01, 0x11, 0x25, 0x55, 0x5B, 0x77, 0x7F};
#endif

// One input sample of one channel in, PWM_K compare values out. All 32-bit.
static inline void pwm_pulses(pwm_ch_t *s, int32_t u, uint16_t *cc) {
    uint32_t t = (uint32_t)u, n;
#if PWM_INTERP == 3
    n = t - s->z[0]; s->z[0] = t; t = n;
    n = t - s->z[1]; s->z[1] = t; t = n;
#endif
#if PWM_INTERP >= 1
    n = t - s->z[2]; s->z[2] = t; t = n;
    n = t - s->z[3]; s->z[3] = t; t = n;
#endif
    uint32_t i1 = s->i1, i2 = s->i2, i3 = s->i3, i4 = s->i4;
    int32_t e1 = s->e1, e2 = s->e2, e3 = s->e3, c1 = s->c1, c2 = s->c2;
#if PWM_INTERP == 3
    i1 += t;
#elif PWM_INTERP == 1
    i3 += t;
#else
    i4 = t;
#endif
#if PWM_ORDER == 0
    // No per-pulse shaper: round the sample to 1/8 count, carry the remainder to the next sample.
    int32_t tot = (PWM_TOP << 19) + (int32_t)i4 + e1;   // pattern-table study only, centre not matched
    int32_t q8 = (tot + (1 << 16)) >> 17;
    e1 = tot - (q8 << 17);
    uint32_t base = (uint32_t)q8 >> 3, bits = pwm_pat[q8 & 7];
    for (int j = 0; j < PWM_K; j++) cc[j] = (uint16_t)(base + ((bits >> j) & 1));
#else
    for (int j = 0; j < PWM_K; j++) {
#if PWM_INTERP == 3
        // The integrators run one pulse ahead, so High has the next pulse's value for its correction.
        int32_t p = (int32_t)i4;
        i2 += i1; i3 += i2; i4 += i3;
#elif PWM_INTERP == 1
        int32_t p = (int32_t)i4;
        i4 += i3;
#else
        int32_t p = (int32_t)i4;
#endif
#if PWM_CORRECT && PWM_INTERP == 3
        // Phase-correct PWM centres the LOW part of the period, so the maths runs on the low fraction.
        int32_t d = PWM_D0 - p;                         // Q30
        // A centred pulse of low fraction u plays u + (u^3)''/24 per period, so subtract the second
        // difference of cubes times 1.0125/24. Derivation, tuning and bound in the plan doc.
        int32_t cn = pwm_cube(PWM_D0 - (int32_t)i4) - pwm_cube(PWM_D0);
        int32_t t2 = cn - 2 * c1 + c2;                  // exact: |t2| < 2^31
        c2 = c1; c1 = cn;
#if PWM_MUL32
        // d and t2 times TOP, each product rounded down on its own as SMMLS and SMMLA do.
        const int32_t kt = (int32_t)((uint32_t)PWM_TOP << (22 - PWM_SH));
        const int32_t kc = (int32_t)((PWM_TOP * 2831155u) >> PWM_SH);          // 1.0125/24 in Q26
        int32_t a = (int32_t)(-((int64_t)d * kt) >> 32) + (int32_t)(((int64_t)t2 * kc) >> 32);
        int32_t v = PWM_CENTRE + a * (1 << PWM_SH);     // compare value, Q20 counts
#else
        int32_t x = (d >> 10) - (((t2 >> 10) * 691) >> 14);                    // Q20
        int32_t v = PWM_CENTRE - x * PWM_TOP;           // compare value, Q20 counts
#endif
#else
        int32_t v = PWM_HALF + p;
#endif
#if PWM_ORDER == 3
        int32_t df = e1 - e2;
        v += 3 * df - (df >> 4) + e3;                   // zero pair near 15 kHz
#elif PWM_ORDER == 2
        v += 2 * e1 - (e1 >> 5) - e2;                   // zero pair near 11 kHz
#else
        v += e1;
#endif
        int32_t q = (v + (1 << 19)) >> 20;
        e3 = e2; e2 = e1; e1 = v - (q << 20);
        cc[j] = (uint16_t)q;
    }
#endif
    s->i1 = i1; s->i2 = i2; s->i3 = i3; s->i4 = i4;
    s->e1 = e1; s->e2 = e2; s->e3 = e3; s->c1 = c1; s->c2 = c2;
}

// Stereo block: n S24 frames in, n*PWM_K ring words out (A compare low half, B compare high half).
void pwm_block(pwm_ch_t *l, pwm_ch_t *r, const int32_t *c, const int32_t *in_l, const int32_t *in_r,
               uint32_t n, uint32_t *words) {
    for (uint32_t f = 0; f < n; f++) {
        uint16_t a[PWM_K], b[PWM_K];
        pwm_pulses(l, pwm_prefilter(l, c, in_l[f]), a);
        pwm_pulses(r, pwm_prefilter(r, c, in_r[f]), b);
        for (int j = 0; j < PWM_K; j++) *words++ = (uint32_t)a[j] | ((uint32_t)b[j] << 16);
    }
}
