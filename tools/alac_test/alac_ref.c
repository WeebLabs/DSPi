/*
 * alac_ref.c: the plain ALAC decoder as it was before the 2026-12-16 speed work, frozen as the oracle for
 * alac_test.c --diff (run.sh renames its entry points to ref_*). Never edit it to follow alac_dec.c.
 */
#include "alac_dec.h"

#include <stddef.h>
#include <string.h>

enum { P_RICE = 0, P_PRED31, P_PRED, P_ESC, P_DONE };
enum { TAG_SCE = 0, TAG_CPE = 1, TAG_LFE = 3 };
#define QB_SHIFT   9u
#define MAX_PREFIX 9u

static inline uint32_t clz32(uint32_t x) { return x ? (uint32_t)__builtin_clz(x) : 32u; }

// The 32 bits from bit pos on (the top 25 always valid). Reads stay inside the ALAC_PAD bytes.
static inline uint32_t peek(const AlacDec *d) {
    const uint8_t *q = d->p + (d->pos >> 3);
    uint32_t w = (uint32_t)q[0] << 24 | (uint32_t)q[1] << 16 | (uint32_t)q[2] << 8 | q[3];
    return w << (d->pos & 7u);
}

// n bits, 1 to 25.
static inline uint32_t bits(AlacDec *d, unsigned n) {
    uint32_t v = peek(d) >> (32u - n);
    d->pos += n;
    return v;
}

static inline int32_t sext(uint32_t v, unsigned b) { return (int32_t)(v << (32u - b)) >> (32u - b); }

// Adaptive Golomb value: up to MAX_PREFIX ones, then k bits folded with the prefix, or an escape of esc bits.
static inline uint32_t golomb(AlacDec *d, uint32_t m, unsigned k, unsigned esc) {
    uint32_t w = peek(d), pre = clz32(~w);
    if (pre >= MAX_PREFIX) {
        d->pos += MAX_PREFIX;
        return bits(d, esc);
    }
    d->pos += pre + 1u;
    uint32_t v = (w << (pre + 1u)) >> (32u - k);
    d->pos += k;
    uint32_t r = pre * m + v - 1u;
    if (v < 2u) {
        r -= v - 1u;
        d->pos -= 1u;
    }
    return r;
}

// Residuals of the channel in progress, into buf from c up to ALAC_RICE_RUN past where the step began.
static int rice_step(AlacDec *d) {
    int32_t *o = d->buf[d->ch];
    const AlacChan *cp = &d->cp[d->ch];
    uint32_t pb = (uint32_t)d->cfg.pb * cp->pbf / 4u, kb = d->cfg.kb, wb = (1u << kb) - 1u;
    uint32_t end = d->c + ALAC_RICE_RUN < d->n ? d->c + ALAC_RICE_RUN : d->n;
    while (d->c < end) {
        if ((d->pos >> 3) >= d->len) return ALAC_E_DATA;
        uint32_t k = 31u - clz32((d->mb >> QB_SHIFT) + 3u);
        if (k > kb) k = kb;
        uint32_t n = golomb(d, (1u << k) - 1u, k, d->chanbits), nd = n + d->zmode;
        o[d->c++] = (nd & 1u) ? -(int32_t)((nd >> 1) + 1u) : (int32_t)(nd >> 1);
        d->mb = pb * nd + d->mb - ((pb * d->mb) >> QB_SHIFT);
        if (n > 0xFFFFu) d->mb = 0xFFFFu;
        d->zmode = 0;
        if ((d->mb << 2) < (1u << QB_SHIFT) && d->c < d->n) {   // a run of zeros follows
            d->zmode = 1;
            k = clz32(d->mb) - 24u + ((d->mb + 16u) >> 6);
            uint32_t z = golomb(d, ((1u << k) - 1u) & wb, k, 16u);
            if (z > (uint32_t)(d->n - d->c)) return ALAC_E_DATA;
            memset(o + d->c, 0, z * sizeof *o);
            d->c = (uint16_t)(d->c + z);
            if (z >= 0xFFFFu) d->zmode = 0;
            d->mb = 0;
        }
    }
    return 0;
}

static inline int32_t sign_of(int32_t v) { return (v > 0) - (v < 0); }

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

int alac_dec_begin(AlacDec *d, const uint8_t *p, uint32_t len) {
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

int alac_dec_step(AlacDec *d) {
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

void alac_dec_output(AlacDec *d, int16_t (*out)[2], uint32_t k) {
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
