/*
 * ORACLE, do not edit: pico_audio_pwm_multi/pwm_mod.c as of commit 7bacb7a, before the kernel speed-ups.
 * test_kernel_oracle.py checks the live kernel against it word for word and state for state.
 */
#include <string.h>
#include "pico/pwm_mod.h"

#if PICO_ON_DEVICE
#include "pico.h"
#define PWM_MOD_HOT(name) __not_in_flash_func(name)
#else
#define PWM_MOD_HOT(name) name
#endif

#define PWM_MOD_INLINE static inline __attribute__((always_inline))
#define PRE_IN_MAX 262143   // clamped S24 >> 5; every prefilter product must stay inside 32 bits

// The prototype is built with -fwrapv. These keep the same two's-complement wrap without UB.
PWM_MOD_INLINE int32_t wadd(int32_t a, int32_t b) { return (int32_t)((uint32_t)a + (uint32_t)b); }
PWM_MOD_INLINE int32_t wsub(int32_t a, int32_t b) { return (int32_t)((uint32_t)a - (uint32_t)b); }
PWM_MOD_INLINE int32_t wmul(int32_t a, int32_t b) { return (int32_t)((uint32_t)a * (uint32_t)b); }
PWM_MOD_INLINE int32_t wshl(int32_t a, unsigned s) { return (int32_t)((uint32_t)a << s); }

// Cardinal cubic B-spline prefilter, sqrt(3) * (sqrt(3) - 2)^|k|, DC-normalised.
static const double pre_h[5] = {1.7255390, -0.4623569, 0.1238882, -0.0331957, 0.0088948};

bool pwm_mod_config(pwm_mod_cfg_t *cfg, pwm_level_t level, uint32_t k, uint32_t top) {
    if (level > PWM_LEVEL_HIGH || k < 1 || k > PWM_MOD_K_MAX || top < 2 || top > PWM_MOD_TOP_MAX) return false;
    const bool cubic = level != PWM_LEVEL_LOW, correct = level == PWM_LEVEL_HIGH;
    if (correct && (k < PWM_MOD_HIGH_K_MIN || top < PWM_MOD_HIGH_TOP_MIN || top > PWM_MOD_HIGH_TOP_MAX))
        return false;
    const double gain = cubic ? (double)k * k * k : 1.0;
    const double full = correct ? 1073741824.0 : (double)top * 1048576.0;
    const double g = PWM_MOD_DEPTH * 0.5 * full / 262144.0 / gain;
    int sh = 0;
    while (g * (cubic ? pre_h[0] : 1.0) * (double)(1u << sh) < 512.0) {
        if (++sh > 30) return false;
    }
    double bound = 0.0;
    for (int i = 0; i < 5; i++) {
        double h = (cubic ? pre_h[i] : (i == 0 ? 1.0 : 0.0)) * g * (double)(1u << sh);
        cfg->c[i] = (int32_t)(h + (h < 0 ? -0.5 : 0.5));
        bound += (i ? 2.0 : 1.0) * (double)(cfg->c[i] < 0 ? -cfg->c[i] : cfg->c[i]);
    }
    if (bound * PRE_IN_MAX >= 2147483648.0) return false;
    cfg->c[5] = sh;
    cfg->k = k;
    cfg->top = top;
    cfg->level = (uint8_t)level;
    return true;
}

void pwm_mod_reset(pwm_mod_ch_t *ch) { memset(ch, 0, sizeof(*ch)); }

uint32_t pwm_mod_silence_word(uint32_t top) { return (top / 2) | ((top / 2) << 16); }

// Idle compare value floor(TOP/2) in Q20: digital silence plays exactly the silence word.
PWM_MOD_INLINE int32_t pwm_mod_half(uint32_t top) { return (int32_t)((top / 2) << 20); }

// Frame f plays from pulse f*K. Low: the hold centres K/2 pulses late. Medium and High: 4 frames of
// prefilter, plus a 4-box spline with the integrators one pulse ahead, total 6K - 1/2 pulses.
uint32_t pwm_mod_delay_frames(pwm_level_t level) { return level == PWM_LEVEL_LOW ? 0u : 5u; }

uint32_t pwm_mod_delay_residual_halfpulses(pwm_level_t level, uint32_t k) {
    return level == PWM_LEVEL_LOW ? k : 2u * k - 1u;
}

PWM_MOD_INLINE int32_t clamp_in(int32_t x) {
    if (x > 8388607) x = 8388607;
    if (x < -8388607) x = -8388607;
    return x >> 5;
}

PWM_MOD_INLINE int32_t pre_cubic(pwm_mod_ch_t *s, const int32_t *c, int32_t x) {
    // Straight-line shift: a loop here compiles to a memmove call, which lives in flash.
    int32_t *h = s->hist;
    int32_t h0 = clamp_in(x), h1 = h[0], h2 = h[1], h3 = h[2], h4 = h[3], h5 = h[4], h6 = h[5], h7 = h[6],
            h8 = h[7];
    h[0] = h0; h[1] = h1; h[2] = h2; h[3] = h3; h[4] = h4; h[5] = h5; h[6] = h6; h[7] = h7; h[8] = h8;
    int32_t acc = wmul(c[0], h4);
    acc = wadd(acc, wmul(c[1], wadd(h3, h5)));
    acc = wadd(acc, wmul(c[2], wadd(h2, h6)));
    acc = wadd(acc, wmul(c[3], wadd(h1, h7)));
    acc = wadd(acc, wmul(c[4], wadd(h0, h8)));
    return acc >> c[5];
}

// Four sample-rate combs; the pulse-rate integrators finish the cubic B-spline.
PWM_MOD_INLINE uint32_t combs(pwm_mod_ch_t *s, uint32_t t) {
    for (int i = 0; i < 4; i++) {
        uint32_t n = t - s->z[i];
        s->z[i] = t;
        t = n;
    }
    return t;
}

PWM_MOD_INLINE int32_t quant(int32_t v, int32_t *e1, int32_t *e2, int32_t *e3) {
    int32_t q = wadd(v, 1 << 19) >> 20;
    *e3 = *e2;
    *e2 = *e1;
    *e1 = wsub(v, wshl(q, 20));
    return q;
}

// 3rd-order shaper, zero pair near 15 kHz.
PWM_MOD_INLINE int32_t shape3(int32_t v, int32_t e1, int32_t e2, int32_t e3) {
    int32_t df = wsub(e1, e2);
    return wadd(v, wadd(wsub(wmul(3, df), df >> 4), e3));
}

// Where a channel's pulses go. The left pass parks them in cc; the right pass (pack) writes each
// pulse with cc[j] straight into the FIFO. pack is a constant per pass, so it folds after inlining.
typedef struct {
    bool pack;
    uint16_t *cc;
    uint32_t *fifo;
    uint32_t w;
    unsigned sh_a, sh_b;
    int32_t top;
} pwm_out_t;

// Intersample overshoot can push q outside 0..top, and a negative q would wrap to a full-high pulse.
// The shaper keeps the unclamped q. One rarely-taken unsigned compare beats a branchless clamp here.
PWM_MOD_INLINE int32_t clamp_cc(int32_t q, int32_t top) {
    if ((uint32_t)q > (uint32_t)top) q = q < 0 ? 0 : top;
    return q;
}

PWM_MOD_INLINE void emit(pwm_out_t o, uint32_t j, int32_t q) {
    q = clamp_cc(q, o.top);
    if (!o.pack)
        o.cc[j] = (uint16_t)q;
    else
        o.fifo[(o.w + j) & (PWM_FIFO_WORDS - 1)] = ((uint32_t)o.cc[j] << o.sh_a) | ((uint32_t)(uint16_t)q << o.sh_b);
}

PWM_MOD_INLINE void pulses_low(pwm_mod_ch_t *s, int32_t u, uint32_t k, int32_t half, pwm_out_t o) {
    int32_t e1 = s->e1, e2 = s->e2, e3 = s->e3;
    int32_t v0 = wadd(half, u);
    s->i4 = (uint32_t)u;
    for (uint32_t j = 0; j < k; j++) {
        // 2nd-order shaper, zero pair near 11 kHz.
        int32_t v = wsub(wadd(v0, wsub(wmul(2, e1), e1 >> 5)), e2);
        emit(o, j, quant(v, &e1, &e2, &e3));
    }
    s->e1 = e1; s->e2 = e2; s->e3 = e3;
}

PWM_MOD_INLINE void pulses_med(pwm_mod_ch_t *s, uint32_t t, uint32_t k, int32_t half, pwm_out_t o) {
    uint32_t i1 = s->i1 + combs(s, t), i2 = s->i2, i3 = s->i3, i4 = s->i4;
    int32_t e1 = s->e1, e2 = s->e2, e3 = s->e3;
    for (uint32_t j = 0; j < k; j++) {
        int32_t p = (int32_t)i4;   // integrators run one pulse ahead, as in High
        i2 += i1; i3 += i2; i4 += i3;
        emit(o, j, quant(shape3(wadd(half, p), e1, e2, e3), &e1, &e2, &e3));
    }
    s->i1 = i1; s->i2 = i2; s->i3 = i3; s->i4 = i4;
    s->e1 = e1; s->e2 = e2; s->e3 = e3;
}

PWM_MOD_INLINE void pulses_high(pwm_mod_ch_t *s, uint32_t t, uint32_t k, int32_t top, int32_t d0,
                                int32_t centre, pwm_out_t o) {
    uint32_t i1 = s->i1 + combs(s, t), i2 = s->i2, i3 = s->i3, i4 = s->i4;
    int32_t e1 = s->e1, e2 = s->e2, e3 = s->e3;
    for (uint32_t j = 0; j < k; j++) {
        // One pulse ahead, so slope and curvature are central differences.
        int32_t p = (int32_t)i4, s_prev = (int32_t)i3;
        i2 += i1; i3 += i2; i4 += i3;
        // Phase-correct centres the LOW part of the period: low fraction d (Q30) -= d*(d'^2/4 + d*d''/8).
        // No intermediate leaves int32 for any input inside the PWM_MOD_HIGH_* limits (test_overflow.py).
        int32_t d = wsub(d0, p);
        int32_t dq = d >> 15;
        int32_t a = (((int32_t)i3 >> 1) + (s_prev >> 1)) >> 14;
        int32_t sum = (wmul(a, a) >> 14) - (wmul(dq, (int32_t)i2 >> 14) >> 14);   // Q20
        int32_t x = wsub(d >> 10, wmul(dq >> 3, sum) >> 12);                         // Q20
        int32_t v = wsub(centre, wmul(x, top));
        emit(o, j, quant(shape3(v, e1, e2, e3), &e1, &e2, &e3));
    }
    s->i1 = i1; s->i2 = i2; s->i3 = i3; s->i4 = i4;
    s->e1 = e1; s->e2 = e2; s->e3 = e3;
}

#define PWM_RUN_ARGS const pwm_mod_cfg_t *cfg, pwm_mod_ch_t ch[2], const int32_t *ring, uint32_t mask, \
                     uint32_t frame, bool swap, uint32_t *fifo, uint32_t w, uint32_t n

static __attribute__((noinline)) void PWM_MOD_HOT(run_low)(PWM_RUN_ARGS) {
    const uint32_t k = cfg->k;
    const int32_t c0 = cfg->c[0], csh = cfg->c[5], half = pwm_mod_half(cfg->top);
    uint16_t a[PWM_MOD_K_MAX];
    const int32_t top = (int32_t)cfg->top;
    pwm_out_t left = {false, a, 0, 0, 0, 0, top}, right = {true, a, fifo, w, swap ? 16u : 0u, swap ? 0u : 16u, top};
    for (; n; n--, frame++, right.w += k) {
        const int32_t *s = ring + 2u * (frame & mask);
        pulses_low(&ch[0], wmul(c0, clamp_in(s[0])) >> csh, k, half, left);
        pulses_low(&ch[1], wmul(c0, clamp_in(s[1])) >> csh, k, half, right);
    }
}

static __attribute__((noinline)) void PWM_MOD_HOT(run_med)(PWM_RUN_ARGS) {
    const uint32_t k = cfg->k;
    const int32_t half = pwm_mod_half(cfg->top);
    uint16_t a[PWM_MOD_K_MAX];
    const int32_t top = (int32_t)cfg->top;
    pwm_out_t left = {false, a, 0, 0, 0, 0, top}, right = {true, a, fifo, w, swap ? 16u : 0u, swap ? 0u : 16u, top};
    for (; n; n--, frame++, right.w += k) {
        const int32_t *s = ring + 2u * (frame & mask);
        pulses_med(&ch[0], (uint32_t)pre_cubic(&ch[0], cfg->c, s[0]), k, half, left);
        pulses_med(&ch[1], (uint32_t)pre_cubic(&ch[1], cfg->c, s[1]), k, half, right);
    }
}

// High packs in a separate pass: fusing it into the right channel's loop runs out of registers.
static __attribute__((noinline)) void PWM_MOD_HOT(run_high)(PWM_RUN_ARGS) {
    const uint32_t k = cfg->k;
    // An odd TOP idles half a count low, so d0 adds that to the low fraction the correction sees,
    // rounded to 2^10 so that silence (p = 0) still lands exactly on floor(TOP/2).
    const int32_t top = (int32_t)cfg->top;
    const int32_t d0 = (1 << 29) + (int32_t)((top & 1) ? (((1u << 19) + cfg->top / 2u) / cfg->top) << 10 : 0u);
    const int32_t centre = pwm_mod_half(cfg->top) + (d0 >> 10) * top;
    const unsigned sh_a = swap ? 16u : 0u, sh_b = 16u - sh_a;
    uint16_t a[PWM_MOD_K_MAX], b[PWM_MOD_K_MAX];
    pwm_out_t left = {false, a, 0, 0, 0, 0, top}, right = {false, b, 0, 0, 0, 0, top};
    for (; n; n--, frame++, w += k) {
        const int32_t *s = ring + 2u * (frame & mask);
        pulses_high(&ch[0], (uint32_t)pre_cubic(&ch[0], cfg->c, s[0]), k, top, d0, centre, left);
        pulses_high(&ch[1], (uint32_t)pre_cubic(&ch[1], cfg->c, s[1]), k, top, d0, centre, right);
        for (uint32_t j = 0; j < k; j++)
            fifo[(w + j) & (PWM_FIFO_WORDS - 1)] = ((uint32_t)a[j] << sh_a) | ((uint32_t)b[j] << sh_b);
    }
}

void PWM_MOD_HOT(pwm_mod_run)(const pwm_mod_cfg_t *cfg, pwm_mod_ch_t ch[2], const int32_t *ring,
                              uint32_t ring_frame_mask, uint32_t ring_frame, bool swap, uint32_t *fifo,
                              uint32_t fifo_word, uint32_t n) {
    switch (cfg->level) {
    case PWM_LEVEL_LOW: run_low(cfg, ch, ring, ring_frame_mask, ring_frame, swap, fifo, fifo_word, n); break;
    case PWM_LEVEL_MEDIUM: run_med(cfg, ch, ring, ring_frame_mask, ring_frame, swap, fifo, fifo_word, n); break;
    default: run_high(cfg, ch, ring, ring_frame_mask, ring_frame, swap, fifo, fifo_word, n); break;
    }
}
