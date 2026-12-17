/*
 * alac_dec.c: see alac_dec.h. Arithmetic wraps as 32-bit two's complement wherever a stream could
 * overflow it, so a hostile packet decodes to noise and never to undefined behaviour.
 */
#include "alac_dec.h"
#include "radio_ram.h"

#include <stddef.h>
#include <string.h>

enum { P_RICE = 0, P_PRED31, P_PRED, P_ESC, P_DONE };
enum { TAG_SCE = 0, TAG_CPE = 1, TAG_LFE = 3 };
#define QB_SHIFT   9u
#define MAX_PREFIX 9u

static inline uint32_t clz32(uint32_t x) { return x ? (uint32_t)__builtin_clz(x) : 32u; }

// The 32 bits from bit pos on (the top 25 always valid). Reads stay inside the ALAC_PAD bytes.
static inline uint32_t peekp(const uint8_t *p, uint32_t pos) {
    uint32_t w;
    memcpy(&w, p + (pos >> 3), 4);   // one unaligned load on the M33
    return __builtin_bswap32(w) << (pos & 7u);
}
static inline uint32_t peek(const AlacDec *d) { return peekp(d->p, d->pos); }

// n bits, 1 to 25.
static inline uint32_t bits(AlacDec *d, unsigned n) {
    uint32_t v = peek(d) >> (32u - n);
    d->pos += n;
    return v;
}

static inline int32_t sext(uint32_t v, unsigned b) { return (int32_t)(v << (32u - b)) >> (32u - b); }

// Adaptive Golomb value at bit *at: up to MAX_PREFIX ones, then k bits folded with the prefix, or an
// escape of esc bits.
static inline uint32_t golomb_at(const uint8_t *p, uint32_t *at, uint32_t m, unsigned k, unsigned esc) {
    uint32_t pos = *at, w = peekp(p, pos), pre = clz32(~w);
    if (pre >= MAX_PREFIX) {
        pos += MAX_PREFIX;
        *at = pos + esc;
        return peekp(p, pos) >> (32u - esc);
    }
    pos += pre + 1u + k;
    uint32_t v = (w << (pre + 1u)) >> (32u - k);
    uint32_t r = pre * m + v - 1u;
    if (v < 2u) {
        r -= v - 1u;
        pos -= 1u;
    }
    *at = pos;
    return r;
}

// Residuals of the channel in progress, into buf from c up to ALAC_RICE_RUN past where the step began.
// State lives in locals: stores through o may alias the decoder, so fields would be reloaded each sample.
static int rice_step(AlacDec *d) {
    int32_t *o = d->buf[d->ch];
    const uint8_t *p = d->p;
    uint32_t pb = (uint32_t)d->cfg.pb * d->cp[d->ch].pbf / 4u, kb = d->cfg.kb, wb = (1u << kb) - 1u;
    uint32_t n = d->n, c = d->c, pos = d->pos, mb = d->mb, zmode = d->zmode, lim = d->len << 3, cb = d->chanbits;
    uint32_t end = c + ALAC_RICE_RUN < n ? c + ALAC_RICE_RUN : n;
    int ret = 0;
    while (c < end) {
        if (pos >= lim) {
            ret = ALAC_E_DATA;
            break;
        }
        uint32_t k = 31u - clz32((mb >> QB_SHIFT) + 3u);
        if (k > kb) k = kb;
        uint32_t v = golomb_at(p, &pos, (1u << k) - 1u, k, cb), nd = v + zmode;
        o[c++] = (nd & 1u) ? -(int32_t)((nd >> 1) + 1u) : (int32_t)(nd >> 1);
        mb = pb * nd + mb - ((pb * mb) >> QB_SHIFT);
        if (v > 0xFFFFu) mb = 0xFFFFu;
        zmode = 0;
        if ((mb << 2) < (1u << QB_SHIFT) && c < n) {   // a run of zeros follows
            zmode = 1;
            k = clz32(mb) - 24u + ((mb + 16u) >> 6);
            uint32_t z = golomb_at(p, &pos, ((1u << k) - 1u) & wb, k, 16u);
            if (z > n - c) {
                ret = ALAC_E_DATA;
                break;
            }
            memset(o + c, 0, z * sizeof *o);
            c += z;
            if (z >= 0xFFFFu) zmode = 0;
            mb = 0;
        }
    }
    d->c = (uint16_t)c;
    d->pos = pos;
    d->mb = mb;
    d->zmode = (uint8_t)zmode;
    return ret;
}

static inline int32_t sign_of(int32_t v) { return (v > 0) - (v < 0); }
static inline int32_t wrap16(int32_t v) { return (int16_t)(uint16_t)(uint32_t)v; }

// One coefficient's adaptation after an error of sign sg, split by that sign so s * dd needs no multiply:
// it is |dd| or -|dd|. Leaves the sample's adaptation (goto done) once the error has changed sign.
#define ADAPT_POS(C, H, M)                                                    \
    do {                                                                      \
        int32_t dd = top - (H);                                               \
        C = wrap16(C - sign_of(dd));                                          \
        del0 -= (M) * ((dd < 0 ? (int32_t)(0u - (uint32_t)dd) : dd) >> den);  \
        if (del0 <= 0) goto done;                                             \
    } while (0)
#define ADAPT_NEG(C, H, M)                                                    \
    do {                                                                      \
        int32_t dd = top - (H);                                               \
        C = wrap16(C + sign_of(dd));                                          \
        del0 -= (M) * ((dd < 0 ? dd : (int32_t)(0u - (uint32_t)dd)) >> den); \
        if (del0 >= 0) goto done;                                             \
    } while (0)

// Cortex-M33 runs order 4 from alac_dec_m33.S (in RAM on RP2350). This C is its reference and the
// host and M0+ path; ALAC_NO_ASM builds it on the M33 (tools/alac_test/m33_check.sh).
#if defined(__ARM_ARCH_8M_MAIN__) && !defined(ALAC_NO_ASM)
void alac_pred4_m33(int32_t *o, AlacChan *cp, unsigned cb, uint32_t j, uint32_t j1);
#define PRED4 alac_pred4_m33
#else
#define PRED4 pred4

// Order 4 from sample j (> 4): history and coefficients in registers, stored once at the end.
static void pred4(int32_t *o, AlacChan *cp, unsigned cb, uint32_t j, uint32_t j1) {
    unsigned den = cp->den;
    uint32_t half = den ? 1u << (den - 1u) : 0u;
    int32_t c0 = cp->coefs[0], c1 = cp->coefs[1], c2 = cp->coefs[2], c3 = cp->coefs[3];
    int32_t h1 = o[j - 1], h2 = o[j - 2], h3 = o[j - 3], h4 = o[j - 4], top = o[j - 5];
    for (; j < j1; j++) {
        uint32_t sum = (uint32_t)c0 * ((uint32_t)h1 - (uint32_t)top) + (uint32_t)c1 * ((uint32_t)h2 - (uint32_t)top) +
                       (uint32_t)c2 * ((uint32_t)h3 - (uint32_t)top) + (uint32_t)c3 * ((uint32_t)h4 - (uint32_t)top);
        int32_t del0 = o[j];
        int32_t y = sext((uint32_t)del0 + (uint32_t)top + (uint32_t)((int32_t)(sum + half) >> den), cb);
        o[j] = y;
        if (del0 > 0) {
            ADAPT_POS(c3, h4, 1); ADAPT_POS(c2, h3, 2); ADAPT_POS(c1, h2, 3); ADAPT_POS(c0, h1, 4);
        } else if (del0 < 0) {
            ADAPT_NEG(c3, h4, 1); ADAPT_NEG(c2, h3, 2); ADAPT_NEG(c1, h2, 3); ADAPT_NEG(c0, h1, 4);
        }
    done:
        top = h4; h4 = h3; h3 = h2; h2 = h1; h1 = y;
    }
    cp->coefs[0] = (int16_t)c0; cp->coefs[1] = (int16_t)c1; cp->coefs[2] = (int16_t)c2; cp->coefs[3] = (int16_t)c3;
}
#endif

// Order 8 from sample j (> 8): coefficients in registers, history read back from the buffer.
static void pred8(int32_t *o, AlacChan *cp, unsigned cb, uint32_t j, uint32_t j1) {
    unsigned den = cp->den;
    uint32_t half = den ? 1u << (den - 1u) : 0u;
    int32_t c0 = cp->coefs[0], c1 = cp->coefs[1], c2 = cp->coefs[2], c3 = cp->coefs[3];
    int32_t c4 = cp->coefs[4], c5 = cp->coefs[5], c6 = cp->coefs[6], c7 = cp->coefs[7];
    for (; j < j1; j++) {
        const int32_t *h = o + j - 1;
        int32_t top = h[-8];
        uint32_t t = (uint32_t)top;
        uint32_t sum = (uint32_t)c0 * ((uint32_t)h[0] - t) + (uint32_t)c1 * ((uint32_t)h[-1] - t) +
                       (uint32_t)c2 * ((uint32_t)h[-2] - t) + (uint32_t)c3 * ((uint32_t)h[-3] - t) +
                       (uint32_t)c4 * ((uint32_t)h[-4] - t) + (uint32_t)c5 * ((uint32_t)h[-5] - t) +
                       (uint32_t)c6 * ((uint32_t)h[-6] - t) + (uint32_t)c7 * ((uint32_t)h[-7] - t);
        int32_t del0 = o[j];
        o[j] = sext((uint32_t)del0 + t + (uint32_t)((int32_t)(sum + half) >> den), cb);
        if (del0 > 0) {
            ADAPT_POS(c7, h[-7], 1); ADAPT_POS(c6, h[-6], 2); ADAPT_POS(c5, h[-5], 3); ADAPT_POS(c4, h[-4], 4);
            ADAPT_POS(c3, h[-3], 5); ADAPT_POS(c2, h[-2], 6); ADAPT_POS(c1, h[-1], 7); ADAPT_POS(c0, h[0], 8);
        } else if (del0 < 0) {
            ADAPT_NEG(c7, h[-7], 1); ADAPT_NEG(c6, h[-6], 2); ADAPT_NEG(c5, h[-5], 3); ADAPT_NEG(c4, h[-4], 4);
            ADAPT_NEG(c3, h[-3], 5); ADAPT_NEG(c2, h[-2], 6); ADAPT_NEG(c1, h[-1], 7); ADAPT_NEG(c0, h[0], 8);
        }
    done:;
    }
    cp->coefs[0] = (int16_t)c0; cp->coefs[1] = (int16_t)c1; cp->coefs[2] = (int16_t)c2; cp->coefs[3] = (int16_t)c3;
    cp->coefs[4] = (int16_t)c4; cp->coefs[5] = (int16_t)c5; cp->coefs[6] = (int16_t)c6; cp->coefs[7] = (int16_t)c7;
}
#undef ADAPT_POS
#undef ADAPT_NEG

// The predictor over buf[ch] in place (each output reads only its own residual and earlier outputs).
// na 31 is the plain first-order integrator that a nonzero mode runs first.
static void pred_run(AlacDec *d, unsigned na, uint32_t j1) {
    int32_t *o = d->buf[d->ch];
    AlacChan *cp = &d->cp[d->ch];
    unsigned cb = d->chanbits, den = na == 31u ? 0u : cp->den;
    uint32_t half = den ? 1u << (den - 1u) : 0u;
    uint32_t j = d->c;
    if (j == 0) j = 1;   // the first sample is its own residual
    if (!na) j = j1;     // order 0: the residuals are the samples
    if (na == 4u || na == 8u) {
        for (; j < j1 && j <= na; j++) o[j] = sext((uint32_t)o[j] + (uint32_t)o[j - 1], cb);
        if (j < j1) (na == 4u ? PRED4 : pred8)(o, cp, cb, j, j1);
        d->c = (uint16_t)j1;
        return;
    }
    for (; j < j1; j++) {
        if (na == 31u || j <= na) {
            o[j] = sext((uint32_t)o[j] + (uint32_t)o[j - 1], cb);
            continue;
        }
        int32_t top = o[j - na - 1u];
        const int32_t *po = o + j - 1;
        uint32_t sum = 0;
        for (unsigned k = 0; k < na; k++) sum += (uint32_t)cp->coefs[k] * (uint32_t)(po[-(int)k] - top);
        int32_t del0 = o[j], sg = sign_of(del0);
        o[j] = sext((uint32_t)del0 + (uint32_t)top + (uint32_t)((int32_t)(sum + half) >> den), cb);
        if (!sg) continue;
        for (int k = (int)na - 1; k >= 0; k--) {
            int32_t dd = top - po[-k], s = sign_of(dd) * sg;
            cp->coefs[k] = (int16_t)(uint16_t)((uint32_t)(int32_t)cp->coefs[k] - (uint32_t)s);
            del0 -= ((int32_t)na - k) * ((s * dd) >> den);
            if (sg > 0 ? del0 <= 0 : del0 >= 0) break;
        }
    }
    d->c = (uint16_t)j1;
}

static int read_chan(AlacDec *d, AlacChan *cp) {
    uint32_t h = bits(d, 16);
    cp->mode = (uint8_t)(h >> 12);
    cp->den = (uint8_t)((h >> 8) & 15u);
    cp->pbf = (uint8_t)((h >> 5) & 7u);
    cp->num = (uint8_t)(h & 31u);
    for (unsigned i = 0; i < cp->num; i++) cp->coefs[i] = (int16_t)(uint16_t)bits(d, 16);
    return cp->num == 31u ? ALAC_E_UNSUPPORTED : 0;   // 31 is the integrator's own marker
}

bool alac_config_ok(const AlacConfig *c) {
    return c->bit_depth == 16u && c->frame_len && c->frame_len <= ALAC_MAX_FRAMES && c->kb >= 1u && c->kb <= 16u &&
           c->channels >= 1u && c->channels <= 2u;
}

int alac_dec_init(AlacDec *d, const AlacConfig *c, int32_t *u, int32_t *v) {
    memset(d, 0, sizeof *d);
    d->cfg = *c;
    d->buf[0] = u;
    d->buf[1] = v;
    d->phase = P_DONE;
    if (!alac_config_ok(c)) {
        d->cfg.frame_len = 0;
        return ALAC_E_CONFIG;
    }
    return 0;
}

AP_HOT_FLASH(18) int alac_dec_begin(AlacDec *d, const uint8_t *p, uint32_t len) {
    d->phase = P_DONE;
    d->n = 0;
    if (!d->cfg.frame_len) return ALAC_E_CONFIG;
    if (len < 3u || len > 0x0FFFFFFFu) return ALAC_E_DATA;
    d->p = p;
    d->len = len;
    d->pos = 0;
    uint32_t tag = bits(d, 3);
    if (tag != (d->cfg.channels == 2u ? (uint32_t)TAG_CPE : (uint32_t)TAG_SCE) && !(d->cfg.channels == 1u && tag == TAG_LFE))
        return ALAC_E_UNSUPPORTED;
    d->nch = d->cfg.channels;
    bits(d, 4);                                    // element instance
    if (bits(d, 12)) return ALAC_E_SYNTAX;         // unused, zero
    uint32_t h = bits(d, 4);
    if ((h >> 1) & 3u) return ALAC_E_UNSUPPORTED;  // shifted bytes: wider than 16 bits
    uint32_t n = d->cfg.frame_len;
    if (h & 8u) {
        n = bits(d, 16) << 16;
        n |= bits(d, 16);
        if (!n || n > d->cfg.frame_len) return ALAC_E_SYNTAX;
    }
    d->n = (uint16_t)n;
    d->c = d->out = 0;
    d->ch = 0;
    if (h & 1u) {   // uncompressed
        d->chanbits = 16;
        d->mixbits = 0;
        d->mixres = 0;
        if ((uint64_t)d->pos + 16u * d->nch * n > 8ull * len) return ALAC_E_DATA;
        d->phase = P_ESC;
        return 0;
    }
    d->chanbits = (uint8_t)(16u + d->nch - 1u);
    d->mixbits = (uint8_t)bits(d, 8);
    d->mixres = (int8_t)(uint8_t)bits(d, 8);
    if (d->mixres && d->mixbits > 31u) return ALAC_E_SYNTAX;
    for (unsigned c = 0; c < d->nch; c++) {
        int r = read_chan(d, &d->cp[c]);
        if (r) return r;
    }
    if ((d->pos >> 3) >= len) return ALAC_E_DATA;
    d->mb = d->cfg.mb;
    d->zmode = 0;
    d->phase = P_RICE;
    return 0;
}

static void chan_next(AlacDec *d) {
    d->c = 0;
    if (++d->ch < d->nch) {
        d->mb = d->cfg.mb;
        d->zmode = 0;
        d->phase = P_RICE;
    } else {
        d->phase = P_DONE;
    }
}

AP_HOT_FLASH(19) int alac_dec_step(AlacDec *d) {
    switch (d->phase) {
    case P_RICE: {
        int r = rice_step(d);
        if (r) {
            d->phase = P_DONE;
            return r;
        }
        if (d->c < d->n) return 1;
        d->c = 0;
        d->phase = d->cp[d->ch].mode ? P_PRED31 : P_PRED;
        return 1;
    }
    case P_PRED31:
        pred_run(d, 31u, d->n);   // one add a sample: the whole channel is one unit
        d->c = 0;
        d->phase = P_PRED;
        return 1;
    case P_PRED: {
        unsigned na = d->cp[d->ch].num;
        uint32_t run = ALAC_PRED_OPS / (na + 1u), j1 = d->c + run < d->n ? d->c + run : d->n;
        pred_run(d, na, j1);
        if (d->c >= d->n) chan_next(d);
        return d->phase == P_DONE ? 0 : 1;
    }
    case P_ESC: {
        uint32_t j1 = d->c + ALAC_ESC_RUN < d->n ? d->c + ALAC_ESC_RUN : d->n;
        for (uint32_t j = d->c; j < j1; j++)
            for (unsigned c = 0; c < d->nch; c++) d->buf[c][j] = sext(bits(d, 16), 16);
        d->c = (uint16_t)j1;
        if (d->c < d->n) return 1;
        d->phase = P_DONE;
        return 0;
    }
    default:
        return d->n ? 0 : ALAC_E_SYNTAX;
    }
}

static inline int16_t pcm16(int32_t v) { return (int16_t)(uint16_t)(uint32_t)v; }

AP_HOT_FLASH(20) void alac_dec_output(AlacDec *d, int16_t (*out)[2], uint32_t k) {
    const int32_t *u = d->buf[0] + d->out, *v = d->buf[d->nch - 1u] + d->out;
    if (k > (uint32_t)(d->n - d->out)) k = d->n - d->out;
    if (d->mixres) {
        int32_t res = d->mixres;
        unsigned sh = d->mixbits;
        for (uint32_t i = 0; i < k; i++) {
            int32_t l = (int32_t)((uint32_t)u[i] + (uint32_t)v[i] - (uint32_t)((res * v[i]) >> sh));
            out[i][0] = pcm16(l);
            out[i][1] = pcm16((int32_t)((uint32_t)l - (uint32_t)v[i]));
        }
    } else {
        for (uint32_t i = 0; i < k; i++) {
            out[i][0] = pcm16(u[i]);
            out[i][1] = pcm16(v[i]);
        }
    }
    d->out = (uint16_t)(d->out + k);
}
