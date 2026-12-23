/*
 * PWM output modulator, bit-exact with tools/pwm_model/pwm_kernel.c at each quality level.
 * Design, the fast-path proofs and costs: Documentation/Features/pwm_output_plan.md.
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
#define E_BIAS (1 << 19)    // shaper errors are held as e + 2^19, in 0..2^20-1 (plan: "Kernel and pump speed pass")

// Each channel stores its own halfword of every FIFO word, so halfword 0 must be the low half.
_Static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "FIFO halves assume little-endian");
typedef uint16_t __attribute__((may_alias)) pwm_half_t;

// High on 32x32 high-word multiplies (SMMUL family) where the core has them; the M0+ uses 16-bit cubes.
// The two forms differ in the last bits, and pwm_kernel.c has both (PWM_MUL32).
#ifndef PWM_MOD_HIGH_MUL32
#if defined(__ARM_FEATURE_DSP)
#define PWM_MOD_HIGH_MUL32 1
#else
#define PWM_MOD_HIGH_MUL32 0
#endif
#endif

// The prototype is built with -fwrapv. These keep the same two's-complement wrap without UB.
PWM_MOD_INLINE int32_t wadd(int32_t a, int32_t b) { return (int32_t)((uint32_t)a + (uint32_t)b); }
PWM_MOD_INLINE int32_t wsub(int32_t a, int32_t b) { return (int32_t)((uint32_t)a - (uint32_t)b); }
PWM_MOD_INLINE int32_t wmul(int32_t a, int32_t b) { return (int32_t)((uint32_t)a * (uint32_t)b); }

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

// Clamping to -2^23 instead of -(2^23 - 1) is the same after >> 5, and is one SSAT on the M33.
PWM_MOD_INLINE int32_t clamp_in(int32_t x) {
#if defined(__ARM_FEATURE_SAT)
    x = __builtin_arm_ssat(x, 24);
#else
    if (x > 8388607) x = 8388607;
    if (x < -8388608) x = -8388608;
#endif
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
// Straight-line for the same reason as the prefilter shift: -O2 keeps a 4-trip loop rolled.
PWM_MOD_INLINE uint32_t combs(pwm_mod_ch_t *s, uint32_t t) {
    uint32_t *z = s->z, z0 = z[0], z1 = z[1], z2 = z[2], z3 = z[3];
    uint32_t t1 = t - z0, t2 = t1 - z1, t3 = t2 - z2;
    z[0] = t; z[1] = t1; z[2] = t2; z[3] = t3;
    return t3 - z3;
}

// Intersample overshoot can push q outside 0..top, and a negative q would wrap to a full-high pulse.
// The shaper keeps the unclamped q. One rarely-taken unsigned compare beats a branchless clamp here.
PWM_MOD_INLINE int32_t clamp_cc(int32_t q, int32_t top) {
    if ((uint32_t)q > (uint32_t)top) q = q < 0 ? 0 : top;
    return q;
}

// One channel's running state in registers. i4 holds d0 - i4 for High and i4 + half for Medium;
// e1..e3 carry E_BIAS, which folds the quantiser's rounding offset into the shaper.
typedef struct {
    uint32_t i1, i2, i3, i4;
    uint32_t e1, e2, e3;
    int32_t v0;       // Low: the held value plus 2^14. High: the next pulse's cube
    int32_t c2;       // High: the last pulse's cube (the stored state is offset by the idle cube)
} pwm_run_t;

// Per-call constants for one channel.
typedef struct {
    const int32_t *c;     // prefilter taps and shift
    int32_t top, half, d0, centre;
    uint32_t span;        // Low: q stays in 0..top unclamped when (uint32_t)(v0 - LOW_LO) <= span
    const int32_t *ring;  // this channel's word of ring frame 0
    uint32_t mask;
    pwm_half_t *h;        // this channel's half of FIFO word 0
#if PWM_MOD_HIGH_MUL32
    int32_t kt, kc;       // High: TOP and the pulse-shape correction times TOP, both halved sh times
    uint32_t sh;          // High: 1 when TOP is too big for kt to fit unhalved, else 0
#endif
} pwm_chan_t;

// Field by field: a struct assignment may become a memcpy call, which lives in flash.
PWM_MOD_INLINE void run_copy(pwm_run_t *d, const pwm_run_t *r) {
    d->i1 = r->i1; d->i2 = r->i2; d->i3 = r->i3; d->i4 = r->i4;
    d->e1 = r->e1; d->e2 = r->e2; d->e3 = r->e3; d->v0 = r->v0; d->c2 = r->c2;
}

PWM_MOD_INLINE void chan_copy(pwm_chan_t *d, const pwm_chan_t *c) {
    d->c = c->c; d->top = c->top; d->half = c->half; d->d0 = c->d0; d->centre = c->centre;
    d->span = c->span; d->ring = c->ring; d->mask = c->mask; d->h = c->h;
#if PWM_MOD_HIGH_MUL32
    d->kt = c->kt; d->kc = c->kc; d->sh = c->sh;
#endif
}

// Field by field for the same reason: a partial initializer becomes a memset call.
PWM_MOD_INLINE void chan_init(pwm_chan_t *c, const pwm_mod_cfg_t *cfg, int32_t half, int32_t d0, int32_t centre,
                              uint32_t span, uint32_t mask) {
    c->c = cfg->c; c->top = (int32_t)cfg->top; c->half = half; c->d0 = d0; c->centre = centre;
    c->span = span; c->ring = NULL; c->mask = mask; c->h = NULL;
#if PWM_MOD_HIGH_MUL32
    c->kt = 0; c->kc = 0; c->sh = 0;
#endif
}

#define LOW_LO 1048576   // Low fast-path bounds, derived in pwm_output_plan.md ("Kernel and pump speed pass")
#define LOW_SPAN(top) (((uint32_t)(top) + 1u) * 1048576u - 3112960u)

// Third-order shaper and quantiser on v + E_BIAS (zero pair near 15 kHz). Returns q.
PWM_MOD_INLINE int32_t quant3(pwm_run_t *r, int32_t v) {
    int32_t df = (int32_t)(r->e1 - r->e2);
    int32_t t = wadd(wadd(v, wsub(wmul(3, df), df >> 4)), (int32_t)r->e3);
    r->e3 = r->e2;
    r->e2 = r->e1;
    r->e1 = (uint32_t)t & 0xFFFFFu;
    return t >> 20;
}

// Second-order shaper (zero pair near 11 kHz) on the held value.
PWM_MOD_INLINE int32_t pulse_low(pwm_run_t *r) {
    int32_t t = wsub(wadd(r->v0, (int32_t)(2u * r->e1 - (r->e1 >> 5))), (int32_t)r->e2);
    r->e3 = r->e2;
    r->e2 = r->e1;
    r->e1 = (uint32_t)t & 0xFFFFFu;
    return t >> 20;
}

PWM_MOD_INLINE int32_t pulse_med(pwm_run_t *r) {
    int32_t p = (int32_t)r->i4;   // integrators run one pulse ahead, as in High
    r->i2 += r->i1; r->i3 += r->i2; r->i4 += r->i3;
    return quant3(r, p);
}

// High's pulse-shape correction is (u^3)''/24. The constants are 1.0125/24, tuned for the lowest
// distortion at 10 kHz in the edge model (plan: "Correction constant").
#if PWM_MOD_HIGH_MUL32
#define HIGH_CORR 2831155   // 1.0125/24 in Q26
#define HIGH_TOP_UNHALVED 511u

// smmla and smmls: a plus or minus the high word of b * c, rounded down.
#if defined(__ARM_FEATURE_DSP)
PWM_MOD_INLINE int32_t smmul(int32_t a, int32_t b) {
    int32_t r;
    __asm__("smmul %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}
PWM_MOD_INLINE int32_t smmla(int32_t a, int32_t b, int32_t c) {
    int32_t r;
    __asm__("smmla %0, %1, %2, %3" : "=r"(r) : "r"(b), "r"(c), "r"(a));
    return r;
}
PWM_MOD_INLINE int32_t smmls(int32_t a, int32_t b, int32_t c) {
    int32_t r;
    __asm__("smmls %0, %1, %2, %3" : "=r"(r) : "r"(b), "r"(c), "r"(a));
    return r;
}
// Q20 to a compare value, floored at 0 only: a compare value past TOP plays the same fully high pulse.
PWM_MOD_INLINE int32_t q20_cc(int32_t t) {
    int32_t r;
    __asm__("usat %0, #16, %1, asr #20" : "=r"(r) : "r"(t));
    return r;
}
#else
PWM_MOD_INLINE int32_t smmul(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 32); }
PWM_MOD_INLINE int32_t smmla(int32_t a, int32_t b, int32_t c) { return wadd(a, smmul(b, c)); }
PWM_MOD_INLINE int32_t smmls(int32_t a, int32_t b, int32_t c) {
    return wadd(a, (int32_t)(-((int64_t)b * c) >> 32));
}
PWM_MOD_INLINE int32_t q20_cc(int32_t t) { return t < 0 ? 0 : t >> 20; }
#endif

PWM_MOD_INLINE int32_t clamp_unit(int32_t d) {   // [0, 1) in Q30
#if defined(__ARM_FEATURE_SAT)
    return (int32_t)__builtin_arm_usat(d, 30);
#else
    return d < 0 ? 0 : d > 0x3FFFFFFF ? 0x3FFFFFFF : d;
#endif
}

// Cube of a Q30 low fraction, Q26. A fraction past either rail still fits, but at a TOP that needs
// halving the correction it makes could wrap the compare value, so pulse_high clamps there.
PWM_MOD_INLINE int32_t pwm_cube(int32_t d) { return smmul(smmul(d, d), d); }
#else
// Cube of a Q30 low fraction, Q30, with the fraction clamped to [0, 1) on 15 bits (one USAT on the
// M33). The cube stays below 2^30, so a second difference of three never wraps.
PWM_MOD_INLINE int32_t pwm_cube(int32_t d) {
#if defined(__ARM_FEATURE_SAT)
    uint32_t w = (uint32_t)__builtin_arm_usat(d >> 15, 15);
#else
    int32_t ws = d >> 15;
    uint32_t w = (uint32_t)ws > 32767u ? (ws < 0 ? 0u : 32767u) : (uint32_t)ws;
#endif
    return (int32_t)(((w * w) >> 15) * w);
}
#endif

// Returns a compare value. any_top false is only for channels whose sh is 0.
PWM_MOD_INLINE int32_t pulse_high(const bool any_top, pwm_run_t *r, const pwm_chan_t *c) {
    // Phase-correct centres the LOW part of the period, so d is the low fraction (Q30). The
    // integrators run one pulse ahead, so the next pulse's cube is at hand for the second difference.
    int32_t d = (int32_t)r->i4;
    r->i2 += r->i1; r->i3 += r->i2; r->i4 -= r->i3;
    int32_t dn = (int32_t)r->i4;
#if PWM_MOD_HIGH_MUL32
    if (any_top && c->sh) dn = clamp_unit(dn);
#endif
    int32_t cn = pwm_cube(dn);
    int32_t t2 = wadd(wsub(cn, wmul(2, r->v0)), r->c2);   // exact, |t2| < 2^31
    r->c2 = r->v0;
    r->v0 = cn;
#if PWM_MOD_HIGH_MUL32
    // quant3() with the compare value accumulated onto the shaper feedback, which saves the adds.
    int32_t df = (int32_t)(r->e1 - r->e2);
    int32_t t = wadd((int32_t)r->e3, wsub(wmul(3, df), df >> 4));
    if (any_top) t = wadd(t, (int32_t)((uint32_t)smmla(smmls(0, d, c->kt), t2, c->kc) << c->sh));
    else t = smmla(smmls(t, d, c->kt), t2, c->kc);
    t = wadd(t, c->centre);
    r->e3 = r->e2;
    r->e2 = r->e1;
    r->e1 = (uint32_t)t & 0xFFFFFu;
    return q20_cc(t);
#else
    (void)any_top;
    // 691 / 2^14 is 1.0125/24. Bound in pwm_output_plan.md, "Fixed-point bound".
    int32_t x = wsub(d >> 10, wmul(t2 >> 10, 691) >> 14);   // Q20
    return clamp_cc(quant3(r, wsub(c->centre, wmul(x, c->top))), c->top);
#endif
}

PWM_MOD_INLINE int32_t pulse(const int level, const bool any_top, pwm_run_t *r, const pwm_chan_t *c) {
    if (level == PWM_LEVEL_LOW) return pulse_low(r);
    if (level == PWM_LEVEL_MEDIUM) return clamp_cc(pulse_med(r), c->top);
    return pulse_high(any_top, r, c);
}

// The sample-rate half of a frame. Low: false when the held value is too near a rail to skip the clamp.
PWM_MOD_INLINE bool frame_head(const int level, pwm_run_t *r, pwm_mod_ch_t *s, const pwm_chan_t *c, int32_t x) {
    if (level == PWM_LEVEL_LOW) {
        int32_t u = wmul(c->c[0], clamp_in(x)) >> c->c[5];
        r->i4 = (uint32_t)u;
        r->v0 = wadd(u, c->half);
        return (uint32_t)(r->v0 - LOW_LO) <= c->span;
    }
    r->i1 += combs(s, (uint32_t)pre_cubic(s, c->c, x));
    return true;
}

// K pulses at FIFO word w, wrapped and clamped: the frame that straddles the FIFO end, and Low near a rail.
#define PWM_SLOW_PULSES(level)                                                                         \
    static __attribute__((noinline)) void PWM_MOD_HOT(slow_##level)(pwm_run_t *r, const pwm_chan_t *c, \
                                                                    uint32_t w, uint32_t k) {          \
        for (; k; k--, w++)                                                                            \
            c->h[2u * (w & (PWM_FIFO_WORDS - 1u))] = (uint16_t)clamp_cc(pulse(level, true, r, c), c->top); \
    }
PWM_SLOW_PULSES(0)
PWM_SLOW_PULSES(1)
PWM_SLOW_PULSES(2)

// K constant: the pulse loop unrolls and the e1..e3 rotation becomes register renaming.
#define PWM_PULSES(K, STMT)                                                                \
    do {                                                                                   \
        if (__builtin_constant_p(K)) {                                                     \
            _Pragma("GCC unroll 16") for (uint32_t j = 0; j < (K); j++) STMT;              \
        } else {                                                                           \
            _Pragma("GCC unroll 1") for (uint32_t j = 0; j < (K); j++) STMT;               \
        }                                                                                  \
    } while (0)

// All n >= 1 frames of one channel, written straight into the channel's FIFO half.
PWM_MOD_INLINE void chan_run(const int level, const uint32_t K, const pwm_chan_t *cm, pwm_mod_ch_t *s,
                             uint32_t frame, uint32_t w, uint32_t n) {
    // The fast loop reads a local copy, so its fields can live in registers; the slow calls get cm.
    pwm_chan_t cl;
    chan_copy(&cl, cm);
    const pwm_chan_t *const c = &cl;
    pwm_run_t r;
    r.i1 = s->i1; r.i2 = s->i2; r.i3 = s->i3;
    r.i4 = level == PWM_LEVEL_HIGH ? (uint32_t)c->d0 - s->i4 : s->i4 + (uint32_t)c->half;
    r.e1 = (uint32_t)s->e1 + E_BIAS; r.e2 = (uint32_t)s->e2 + E_BIAS; r.e3 = (uint32_t)s->e3 + E_BIAS;
    // High's stored cubes are offsets from the idle cube, so a zeroed state is an idle history.
    const int32_t cube0 = level == PWM_LEVEL_HIGH ? pwm_cube(c->d0) : 0;
    r.v0 = level == PWM_LEVEL_HIGH ? wadd(s->c1, cube0) : 0;
    r.c2 = level == PWM_LEVEL_HIGH ? wadd(s->c2, cube0) : 0;
    // An address, not a pointer: the high half's frame start can step one word past the array.
    const uintptr_t h = (uintptr_t)c->h, plim = h + 4u * (PWM_FIFO_WORDS - K);
    uintptr_t p = h + 4u * (w & (PWM_FIFO_WORDS - 1u));
    const uint32_t end = frame + n;
    const bool any_top = !__builtin_constant_p(K);   // run_high sends a big TOP to the rolled loop
    do {
        bool fast = frame_head(level, &r, s, c, c->ring[2u * (frame & c->mask)]);
        if (__builtin_expect(fast && p <= plim, 1)) {
            PWM_PULSES(K, ((pwm_half_t *)p)[2u * j] = (uint16_t)pulse(level, any_top, &r, c));
            p += 4u * K;
        } else {
            // A copy keeps r itself out of memory in the fast loop.
            uint32_t b = (uint32_t)(p - h) / 4u;
            pwm_run_t t;
            run_copy(&t, &r);
            if (level == PWM_LEVEL_LOW) slow_0(&t, cm, b, K);
            else if (level == PWM_LEVEL_MEDIUM) slow_1(&t, cm, b, K);
            else slow_2(&t, cm, b, K);
            run_copy(&r, &t);
            p = h + 4u * ((b + K) & (PWM_FIFO_WORDS - 1u));
        }
    } while (++frame != end);
    if (level != PWM_LEVEL_LOW) {
        s->i1 = r.i1; s->i2 = r.i2; s->i3 = r.i3;
        s->i4 = level == PWM_LEVEL_HIGH ? (uint32_t)c->d0 - r.i4 : r.i4 - (uint32_t)c->half;
        if (level == PWM_LEVEL_HIGH) {
            s->c1 = wsub(r.v0, cube0);
            s->c2 = wsub(r.c2, cube0);
        }
    } else {
        s->i4 = r.i4;
    }
    s->e1 = (int32_t)(r.e1 - E_BIAS); s->e2 = (int32_t)(r.e2 - E_BIAS); s->e3 = (int32_t)(r.e3 - E_BIAS);
}

// Both channels, each to its own FIFO half. GCC unrolls a constant 2-trip loop even under
// "unroll 1", doubling the RAM code, so the trip count is hidden from it.
PWM_MOD_INLINE void run_level(const int level, const uint32_t K, pwm_chan_t *c, pwm_mod_ch_t ch[2],
                              const int32_t *ring, uint32_t frame, bool swap, uint32_t *fifo, uint32_t w,
                              uint32_t n) {
    uint32_t nch = 2u;
    __asm__("" : "+r"(nch));
    for (uint32_t i = 0; i < nch; i++) {
        c->ring = ring + i;
        c->h = (pwm_half_t *)fifo + (i ^ (uint32_t)swap);
        chan_run(level, K, c, &ch[i], frame, w, n);
    }
}

// Low with both channels in one loop: each pulse pair is one word store. Their two shaper states
// fit the M33's registers; on the M0+ they would spill every pulse, so it runs one channel at a time.
#ifndef PWM_MOD_LOW_PAIRED
#if defined(__ARM_ARCH_6M__)
#define PWM_MOD_LOW_PAIRED 0
#else
#define PWM_MOD_LOW_PAIRED 1
#endif
#endif

#if PWM_MOD_LOW_PAIRED
PWM_MOD_INLINE void load_low(pwm_run_t *r, const pwm_mod_ch_t *s) {
    r->i1 = r->i2 = r->i3 = r->i4 = 0;
    r->c2 = 0;
    r->e1 = (uint32_t)s->e1 + E_BIAS; r->e2 = (uint32_t)s->e2 + E_BIAS; r->e3 = (uint32_t)s->e3 + E_BIAS;
    r->v0 = 0;
}

PWM_MOD_INLINE void store_low(const pwm_run_t *r, pwm_mod_ch_t *s) {
    s->i4 = r->i4;
    s->e1 = (int32_t)(r->e1 - E_BIAS); s->e2 = (int32_t)(r->e2 - E_BIAS); s->e3 = (int32_t)(r->e3 - E_BIAS);
}

// a and b are the low-half and high-half channels; a is ring word ia of each frame.
PWM_MOD_INLINE void low_pair_run(const uint32_t K, const pwm_chan_t *ca, const pwm_chan_t *cb, pwm_mod_ch_t *sa,
                                 pwm_mod_ch_t *sb, uint32_t ia, uint32_t frame, uint32_t w, uint32_t n) {
    pwm_chan_t cl;
    chan_copy(&cl, ca);
    const pwm_chan_t *const c = &cl;
    pwm_run_t ra, rb;
    load_low(&ra, sa);
    load_low(&rb, sb);
    uint32_t *const fifo = (uint32_t *)(void *)cl.h, *const plim = fifo + (PWM_FIFO_WORDS - K);
    uint32_t *p = fifo + (w & (PWM_FIFO_WORDS - 1u));
    const int32_t *const ring = cl.ring - ia;
    const uint32_t end = frame + n;
    do {
        const int32_t *f = ring + 2u * (frame & cl.mask);
        bool fa = frame_head(PWM_LEVEL_LOW, &ra, sa, c, f[ia]);
        bool fb = frame_head(PWM_LEVEL_LOW, &rb, sb, c, f[ia ^ 1u]);
        if (__builtin_expect(fa && fb && p <= plim, 1)) {
            PWM_PULSES(K, {
                uint32_t qa = (uint32_t)pulse_low(&ra);
                p[j] = qa | ((uint32_t)pulse_low(&rb) << 16);
            });
            p += K;
        } else {
            uint32_t b = (uint32_t)(p - fifo);
            pwm_run_t t;
            run_copy(&t, &ra);
            slow_0(&t, ca, b, K);
            run_copy(&ra, &t);
            run_copy(&t, &rb);
            slow_0(&t, cb, b, K);
            run_copy(&rb, &t);
            p = fifo + ((b + K) & (PWM_FIFO_WORDS - 1u));
        }
    } while (++frame != end);
    store_low(&ra, sa);
    store_low(&rb, sb);
}
#endif

#define PWM_RUN_ARGS const pwm_mod_cfg_t *cfg, pwm_mod_ch_t ch[2], const int32_t *ring, uint32_t mask, \
                     uint32_t frame, bool swap, uint32_t *fifo, uint32_t w, uint32_t n
#define PWM_RUN_PASS &c, ch, ring, frame, swap, fifo, w, n

// Specialised for the K of 44.1, 48 and 96 kHz at 307.2 MHz; any other K takes the rolled loop.
#define PWM_RUN_K(level, sel)                                                \
    switch (sel) {                                                           \
    case 8: run_level(level, 8, PWM_RUN_PASS); break;                       \
    case 9: run_level(level, 9, PWM_RUN_PASS); break;                       \
    case 4: run_level(level, 4, PWM_RUN_PASS); break;                       \
    default: run_level(level, cfg->k, PWM_RUN_PASS); break;                 \
    }

static __attribute__((noinline)) void PWM_MOD_HOT(run_low)(PWM_RUN_ARGS) {
    pwm_chan_t c;
    chan_init(&c, cfg, pwm_mod_half(cfg->top) + (1 << 14), 0, 0, LOW_SPAN(cfg->top), mask);
#if PWM_MOD_LOW_PAIRED
    const uint32_t a = swap ? 1u : 0u;
    pwm_chan_t cb;
    chan_copy(&cb, &c);
    c.ring = ring + a;
    c.h = (pwm_half_t *)fifo;
    cb.ring = ring + (a ^ 1u);
    cb.h = (pwm_half_t *)fifo + 1;
    switch (cfg->k) {
    case 8: low_pair_run(8, &c, &cb, &ch[a], &ch[a ^ 1u], a, frame, w, n); break;
    case 9: low_pair_run(9, &c, &cb, &ch[a], &ch[a ^ 1u], a, frame, w, n); break;
    case 4: low_pair_run(4, &c, &cb, &ch[a], &ch[a ^ 1u], a, frame, w, n); break;
    default: low_pair_run(cfg->k, &c, &cb, &ch[a], &ch[a ^ 1u], a, frame, w, n); break;
    }
#else
    PWM_RUN_K(PWM_LEVEL_LOW, cfg->k)
#endif
}

static __attribute__((noinline)) void PWM_MOD_HOT(run_med)(PWM_RUN_ARGS) {
    pwm_chan_t c;
    chan_init(&c, cfg, pwm_mod_half(cfg->top), 0, 0, 0, mask);
    PWM_RUN_K(PWM_LEVEL_MEDIUM, cfg->k)
}

static __attribute__((noinline)) void PWM_MOD_HOT(run_high)(PWM_RUN_ARGS) {
    // An odd TOP idles half a count low, so d0 adds that to the low fraction the correction sees,
    // rounded to 2^(10 + sh) so that silence (p = 0) still lands exactly on floor(TOP/2).
    const int32_t top = (int32_t)cfg->top;
#if PWM_MOD_HIGH_MUL32
    const uint32_t sh = cfg->top > HIGH_TOP_UNHALVED;
#else
    const uint32_t sh = 0;
#endif
    int32_t d0 = 1 << 29;
    if (top & 1)   // the divide is a call on M0+
        d0 += (int32_t)((((1u << (19 - sh)) + cfg->top / 2u) / cfg->top) << (10 + sh));
    pwm_chan_t c;
    chan_init(&c, cfg, 0, d0, pwm_mod_half(cfg->top) + (d0 >> 10) * top, 0, mask);
#if PWM_MOD_HIGH_MUL32
    c.kt = (int32_t)(cfg->top << (22 - sh));
    c.kc = (int32_t)((cfg->top * (uint32_t)HIGH_CORR) >> sh);
    c.sh = sh;
#endif
    PWM_RUN_K(PWM_LEVEL_HIGH, sh ? 0u : cfg->k)
}

void PWM_MOD_HOT(pwm_mod_run)(const pwm_mod_cfg_t *cfg, pwm_mod_ch_t ch[2], const int32_t *ring,
                              uint32_t ring_frame_mask, uint32_t ring_frame, bool swap, uint32_t *fifo,
                              uint32_t fifo_word, uint32_t n) {
    if (!n) return;   // the level loops assume at least one frame
    switch (cfg->level) {
    case PWM_LEVEL_LOW: run_low(cfg, ch, ring, ring_frame_mask, ring_frame, swap, fifo, fifo_word, n); break;
    case PWM_LEVEL_MEDIUM: run_med(cfg, ch, ring, ring_frame_mask, ring_frame, swap, fifo, fifo_word, n); break;
    default: run_high(cfg, ch, ring, ring_frame_mask, ring_frame, swap, fifo, fifo_word, n); break;
    }
}
