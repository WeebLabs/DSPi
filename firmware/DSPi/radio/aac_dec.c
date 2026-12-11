/*
 * aac_dec.c: see aac_dec.h. Memory layout, transform and table reuse: current_architecture.md
 * "AAC decoder (host-proven)". Every index or length taken from the bitstream is range-checked
 * before use; the bit reader itself never leaves the record.
 */
#define AAC_TABLES_IMPL
#include "aac_tables.h"
#include "aac_dec.h"
#include "aac_prof.h"

#include <math.h>
#include <string.h>

_Static_assert(sizeof(AacSide) <= AAC_SIDE_MAX, "AAC side information over its plan 4.3 cap");
_Static_assert(sizeof(((AacDec *)0)->spec) == 8192, "spectrum: 2 x 1,024 floats (plan 4.3)");
_Static_assert(sizeof(((AacDec *)0)->ovl) == 4096, "overlap: 2 x 512 floats (plan 4.3)");
_Static_assert(sizeof(AacTables) <= 18976, "AAC tables must fit codec_dec (plan 4.4)");
_Static_assert(AAC_HUFF_ENTRIES < 65536 && AAC_TNS_MAPS == 36, "table layout changed: regenerate");

enum { SEQ_LONG = 0, SEQ_START = 1, SEQ_SHORT = 2, SEQ_STOP = 3 };
enum { CB_ZERO = 0, CB_ESC = 11, CB_RESERVED = 12, CB_NOISE = 13, CB_IS2 = 14, CB_IS = 15 };
enum { PH_IDLE = 0, PH_ELEM, PH_SPEC, PH_TNS, PH_IMDCT, PH_OUT };
enum { EL_SCE = 0, EL_CPE = 1, EL_CCE = 2, EL_LFE = 3, EL_DSE = 4, EL_PCE = 5, EL_FIL = 6, EL_END = 7 };

// Coefficients decoded per step before it yields (at least one band); plan 6.3 sets the 60 us rule.
#define STEP_COEFS 256u

#ifdef AAC_DEC_TEST_HOOK
void (*aac_dec_test_hook)(const AacDec *d);
#endif

#ifdef AAC_DEC_STATS
#define STAT(x) (x)
#else
#define STAT(x) ((void)0)
#endif

static const float k_frac4[4] = { 1.0f, 1.18920712f, 1.41421356f, 1.68179283f };   // 2^(i/4)

// 2^(e4 / 4). The callers keep e4 within +-480, so the exponent stays normal.
static float pow2q(int e4)
{
    int q = e4 >= 0 ? e4 / 4 : -((3 - e4) / 4);
    uint32_t u = (uint32_t)(q + 127) << 23;
    float f;
    memcpy(&f, &u, sizeof f);
    return f * k_frac4[e4 - 4 * q];
}

static int clampi(int v, int lo, int hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

// |q|^(4/3). Above the table, Newton steps on f^3 = q^4 from a guess within 9 %.
static float pow43(const AacTables *t, uint32_t q)
{
    if (q < 128u)
        return t->pow43[q];
    unsigned s = 0;
    float f = 1.0f;
    while ((q >> s) >= 128u) {
        s += 3;
        f *= 16.0f;
    }
    f *= t->pow43[q >> s];
    float fq = (float)q;
    float q4 = fq * fq * fq * fq;
    for (int i = 0; i < 3; i++)
        f = (2.0f * f + q4 / (f * f)) * (1.0f / 3.0f);
    return f;
}

// One codeword through the multi-level table (layout: gen_tables.py build()).
static inline unsigned huff(AacBits *b, const uint16_t *tab, unsigned w)
{
    unsigned e = tab[aac_bits_peek(b, w)];
    while (e & 0x8000u) {
        aac_bits_skip(b, w);
        w = (e >> 11) & 15u;
        e = tab[(e & 0x7FFu) + aac_bits_peek(b, w)];
    }
    aac_bits_skip(b, (e >> 11) & 15u);
    return e;
}

static inline unsigned sf_diff(AacBits *b)
{
    return huff(b, aac_sf_huff, AAC_SF_W0) & 0x7FFu;
}

static unsigned band_lo(const AacIcs *ics, unsigned sfb)
{
    return ics->seq == SEQ_SHORT ? aac_swb_short[sfb] : aac_swb_long[sfb];
}

static bool ms_used(const AacSide *s, unsigned idx)
{
    return (s->ms[idx >> 3] >> (idx & 7)) & 1u;
}

static int parse_ics_info(AacSide *s, AacIcs *ics)
{
    AacBits *b = &s->br;
    if (aac_bits_get(b, 1))   // ics_reserved_bit
        return AAC_E_SYNTAX;
    ics->seq = (uint8_t)aac_bits_get(b, 2);
    ics->shape = (uint8_t)aac_bits_get(b, 1);
    if (ics->seq == SEQ_SHORT) {
        ics->max_sfb = (uint8_t)aac_bits_get(b, 4);
        unsigned grouping = aac_bits_get(b, 7);
        if (ics->max_sfb > 14)
            return AAC_E_SYNTAX;
        ics->groups = 1;
        ics->glen[0] = 1;
        for (int i = 6; i >= 0; i--) {
            if ((grouping >> i) & 1u) {
                ics->glen[ics->groups - 1]++;
            } else {
                ics->glen[ics->groups] = 1;
                ics->groups++;
            }
        }
    } else {
        ics->max_sfb = (uint8_t)aac_bits_get(b, 6);
        if (ics->max_sfb > 49)
            return AAC_E_SYNTAX;
        if (aac_bits_get(b, 1))   // predictor_data_present: Main and LTP only
            return AAC_E_UNSUPPORTED;
        ics->groups = 1;
        ics->glen[0] = 1;
    }
    return b->avail < 0 ? AAC_E_SHORT : 0;
}

static int parse_section(AacSide *s, AacIcs *ics, bool allow_is)
{
    AacBits *b = &s->br;
    unsigned bits = ics->seq == SEQ_SHORT ? 3u : 5u, esc = (1u << bits) - 1u, n = ics->max_sfb;
    for (unsigned g = 0; g < ics->groups; g++) {
        unsigned k = 0;
        while (k < n) {
            if (b->avail < 0)
                return AAC_E_SHORT;
            unsigned cb = aac_bits_get(b, 4), len = 0, inc;
            if (cb == CB_RESERVED || (cb >= CB_IS2 && !allow_is))
                return AAC_E_SYNTAX;
            do {
                inc = aac_bits_get(b, bits);
                len += inc;
                if (k + len > n)
                    return AAC_E_SYNTAX;
            } while (inc == esc);
            memset(&ics->cb[g * n + k], (int)cb, len);
            k += len;
        }
    }
    return b->avail < 0 ? AAC_E_SHORT : 0;
}

static int parse_sf(AacSide *s, AacIcs *ics, int gg)
{
    AacBits *b = &s->br;
    int sf = gg, is = 0, nrg = gg - 90;
    bool first_noise = true;
    unsigned n = (unsigned)ics->groups * ics->max_sfb;
    for (unsigned i = 0; i < n; i++) {
        switch (ics->cb[i]) {
        case CB_ZERO:
            s->sf[i] = 0;
            break;
        case CB_IS:
        case CB_IS2:
            is += (int)sf_diff(b) - 60;
            s->sf[i] = (int16_t)is;
            break;
        case CB_NOISE:
            if (first_noise) {
                nrg += (int)aac_bits_get(b, 9) - 256;
                first_noise = false;
            } else {
                nrg += (int)sf_diff(b) - 60;
            }
            s->sf[i] = (int16_t)nrg;
            break;
        default:
            sf += (int)sf_diff(b) - 60;
            if (sf < 0 || sf > 255)
                return AAC_E_SYNTAX;
            s->sf[i] = (int16_t)sf;
            break;
        }
    }
    return b->avail < 0 ? AAC_E_SHORT : 0;
}

static int parse_tns(AacSide *s, AacIcs *ics)
{
    AacBits *b = &s->br;
    bool sh = ics->seq == SEQ_SHORT;
    unsigned nwin = sh ? 8u : 1u, nswb = sh ? 14u : 49u, maxord = sh ? 7u : 12u, ncoef = 0;
    unsigned mmm = sh ? AAC_TNS_MAX_SHORT : aac_tns_max_long[s->sfi == 4];
    if (mmm > ics->max_sfb)
        mmm = ics->max_sfb;
    for (unsigned w = 0; w < nwin; w++) {
        unsigned nf = aac_bits_get(b, sh ? 1 : 2);
        if (!nf)
            continue;
        unsigned res = aac_bits_get(b, 1), top = nswb;
        for (unsigned f = 0; f < nf; f++) {
            unsigned len = aac_bits_get(b, sh ? 4 : 6), order = aac_bits_get(b, sh ? 3 : 5);
            unsigned bottom = top > len ? top - len : 0;
            if (order > maxord)
                return AAC_E_SYNTAX;
            if (order) {
                unsigned dir = aac_bits_get(b, 1), comp = aac_bits_get(b, 1), nb = res + 3 - comp;
                unsigned lo = band_lo(ics, bottom < mmm ? bottom : mmm), hi = band_lo(ics, top < mmm ? top : mmm);
                if (hi > lo) {
                    AacTnsFilt *t = &ics->tns[ics->tns_n++];
                    t->start = (uint16_t)(lo + w * 128);
                    t->end = (uint16_t)(hi + w * 128);
                    t->order = (uint8_t)order;
                    t->dir = (uint8_t)dir;
                    t->map = aac_tns_off[res * 2 + comp];
                    t->coef = (uint8_t)ncoef;
                    for (unsigned i = 0; i < order; i++)
                        ics->tns_raw[ncoef++] = (uint8_t)aac_bits_get(b, nb);
                } else {
                    aac_bits_skip_long(b, order * nb);
                }
            }
            top = bottom;
        }
    }
    return b->avail < 0 ? AAC_E_SHORT : 0;
}

// individual_channel_stream() up to its spectral data, which PH_SPEC reads.
static int parse_ics(AacDec *d, unsigned ch)
{
    AacSide *s = &d->s;
    AacBits *b = &s->br;
    AacIcs *ics = &s->ics[ch];
    int r;
    int gg = (int)aac_bits_get(b, 8);
    if (!s->common && (r = parse_ics_info(s, ics)) < 0)
        return r;
    ics->tns_n = 0;
    if ((r = parse_section(s, ics, ch == 1 && s->common)) < 0 || (r = parse_sf(s, ics, gg)) < 0)
        return r;
    s->pulse_n = 0;
    s->pulse_i = 0;
    if (aac_bits_get(b, 1)) {
        if (ics->seq == SEQ_SHORT)
            return AAC_E_SYNTAX;
        unsigned n = aac_bits_get(b, 2) + 1, start = aac_bits_get(b, 6);
        if (start >= 49)
            return AAC_E_SYNTAX;
        unsigned pos = aac_swb_long[start];
        for (unsigned i = 0; i < n; i++) {
            pos += aac_bits_get(b, 5);
            if (pos >= AAC_FRAME)
                return AAC_E_SYNTAX;
            s->pulse_pos[i] = (uint16_t)pos;
            s->pulse_amp[i] = (uint8_t)aac_bits_get(b, 4);
        }
        s->pulse_n = (uint8_t)n;
        STAT(d->st.pulse_frames++);
    }
    if (aac_bits_get(b, 1) && (r = parse_tns(s, ics)) < 0)
        return r;
    if (aac_bits_get(b, 1))   // gain_control_data_present: SSR only
        return AAC_E_UNSUPPORTED;
    s->g = 0;
    s->sfb = 0;
    s->win0 = 0;
    return b->avail < 0 ? AAC_E_SHORT : 0;
}

static int parse_cpe_head(AacSide *s)
{
    AacBits *b = &s->br;
    memset(s->ms, 0, sizeof s->ms);
    s->ms_present = 0;
    s->common = (uint8_t)aac_bits_get(b, 1);
    if (!s->common)
        return 0;
    AacIcs *i0 = &s->ics[0], *i1 = &s->ics[1];
    int r = parse_ics_info(s, i0);
    if (r < 0)
        return r;
    i1->seq = i0->seq;
    i1->shape = i0->shape;
    i1->max_sfb = i0->max_sfb;
    i1->groups = i0->groups;
    memcpy(i1->glen, i0->glen, sizeof i1->glen);
    s->ms_present = (uint8_t)aac_bits_get(b, 2);
    unsigned n = (unsigned)i0->groups * i0->max_sfb;
    if (s->ms_present == 3)
        return AAC_E_SYNTAX;
    for (unsigned i = 0; i < n; i++)
        if (s->ms_present == 2 || (s->ms_present == 1 && aac_bits_get(b, 1)))
            s->ms[i >> 3] |= (uint8_t)(1u << (i & 7));
    return b->avail < 0 ? AAC_E_SHORT : 0;
}

static unsigned escape(AacBits *b, bool *bad)
{
    unsigned nb = 4;
    while (aac_bits_get(b, 1)) {
        if (++nb > 12) {
            *bad = true;
            return 0;
        }
    }
    return (1u << nb) + aac_bits_get(b, nb);
}

// Huffman read and inverse quantisation of one band in every window of its group. k0 is the
// coefficient index of the band's start, for pulses (long windows only).
static int read_band(AacDec *d, unsigned cb, float gain, float *p, unsigned width, unsigned nwin, unsigned k0)
{
    AacSide *s = &d->s;
    AacBits *b = &s->br;
    const AacTables *t = s->t;
    const uint16_t *tab = t->huff + t->huff_base[cb - 1];
    unsigned w0 = t->huff_w0[cb - 1];
    bool sgn = cb == 1 || cb == 2 || cb == 5 || cb == 6, bad = false;
    for (unsigned w = 0; w < nwin; w++, p += 128) {
        for (unsigned k = 0; k < width;) {
            unsigned e = huff(b, tab, w0), dim;
            int v[4];
            if (cb <= 4) {
                dim = 4;
                v[0] = (int)((e >> 6) & 3u);
                v[1] = (int)((e >> 4) & 3u);
                v[2] = (int)((e >> 2) & 3u);
                v[3] = (int)(e & 3u);
                if (sgn)
                    for (int i = 0; i < 4; i++)
                        v[i] -= 1;
            } else {
                dim = 2;
                v[0] = (int)((e >> 5) & 31u);
                v[1] = (int)(e & 31u);
                if (sgn) {
                    v[0] -= 4;
                    v[1] -= 4;
                }
            }
            if (!sgn) {
                for (unsigned i = 0; i < dim; i++)
                    if (v[i] && aac_bits_get(b, 1))
                        v[i] = -v[i];
                if (cb == CB_ESC) {
                    for (unsigned i = 0; i < 2; i++) {
                        if (v[i] == 16 || v[i] == -16) {
                            int m = (int)escape(b, &bad);
                            v[i] = v[i] < 0 ? -m : m;
                            STAT(d->st.escapes++);
                        }
                    }
                }
            }
            for (unsigned i = 0; i < dim; i++) {
                int q = v[i];
                while (s->pulse_i < s->pulse_n && s->pulse_pos[s->pulse_i] == k0 + k + i) {
                    q = q > 0 ? q + s->pulse_amp[s->pulse_i] : q - s->pulse_amp[s->pulse_i];
                    s->pulse_i++;
                    STAT(d->st.pulses++);
                }
                float m = q ? pow43(t, (uint32_t)(q < 0 ? -q : q)) * gain : 0.0f;
                p[k + i] = q < 0 ? -m : m;
            }
            k += dim;
        }
        if (b->avail < 0 || bad)
            return bad ? AAC_E_SYNTAX : AAC_E_SHORT;
    }
    return 0;
}

static float band_energy(const float *p, unsigned n)
{
    float e = 0.0f;
    for (unsigned i = 0; i < n; i++)
        e += p[i] * p[i];
    return e;
}

// One band of the channel being read, in every window of its group, with stereo applied.
static int spec_band(AacDec *d)
{
    AacSide *s = &d->s;
    unsigned ch = s->ch, g = s->g, sfb = s->sfb;
    AacIcs *ics = &s->ics[ch];
    bool sh = ics->seq == SEQ_SHORT;
    unsigned idx = g * ics->max_sfb + sfb, cb = ics->cb[idx], nwin = ics->glen[g];
    unsigned lo = band_lo(ics, sfb), width = band_lo(ics, sfb + 1) - lo;
    unsigned off = s->win0 * 128u + lo;
    float *p = d->spec[ch] + off;
    const float *p0 = d->spec[0] + off;
    int fold = sh ? 28 : 40;   // the transform's 2/N, in quarter steps of the gain exponent
    STAT(d->st.cb[cb]++);
    if (!sh)
        while (s->pulse_i < s->pulse_n && s->pulse_pos[s->pulse_i] < lo)
            s->pulse_i++;   // pulses in bands that are not Huffman coded are ignored
    if (cb == CB_ZERO) {
        for (unsigned w = 0; w < nwin; w++)
            memset(p + w * 128, 0, width * sizeof *p);
    } else if (cb == CB_NOISE) {
        float gain = pow2q(clampi(s->sf[idx], -100, 155) - fold);
        bool corr = ch == 1 && s->ics[0].cb[idx] == CB_NOISE && ms_used(s, idx);
#ifdef AAC_DEC_TEST_HOOK
        corr = corr && !s->pns_indep;
#endif
        STAT(d->st.pns_bands++);
        for (unsigned w = 0; w < nwin; w++) {
            float *q = p + w * 128;
            if (corr) {
                // Same random vector as the left channel (14496-3 4.6.13.3), rescaled to this energy.
                float e = band_energy(p0 + w * 128, width), r = e > 0.0f ? gain / sqrtf(e) : 0.0f;
                for (unsigned i = 0; i < width; i++)
                    q[i] = p0[w * 128 + i] * r;
                STAT(d->st.pns_corr++);
                continue;
            }
            for (unsigned i = 0; i < width; i++) {
                s->rng = s->rng * 1664525u + 1013904223u;
                q[i] = (float)(int32_t)s->rng;
            }
            float e = band_energy(q, width), r = e > 0.0f ? gain / sqrtf(e) : 0.0f;
            for (unsigned i = 0; i < width; i++)
                q[i] *= r;
        }
    } else if (cb >= CB_IS2) {
        float c = pow2q(-clampi(s->sf[idx], -155, 100));
        if ((cb == CB_IS2) != (s->ms_present && ms_used(s, idx)))
            c = -c;
        STAT(d->st.is_bands[cb - CB_IS2]++);
        for (unsigned w = 0; w < nwin; w++)
            for (unsigned i = 0; i < width; i++)
                p[w * 128 + i] = p0[w * 128 + i] * c;
    } else {
        AAC_PROF_LAP(AAC_PROF_SPEC);
        int r = read_band(d, cb, pow2q(s->sf[idx] - 100 - fold), p, width, nwin, lo);
        AAC_PROF_LAP(AAC_PROF_HUFF);
        if (r < 0)
            return r;
    }
    if (ch == 1 && ms_used(s, idx) && s->ics[0].cb[idx] < CB_NOISE && cb < CB_NOISE) {
        float *l = d->spec[0] + off;
        STAT(d->st.ms_bands++);
        for (unsigned w = 0; w < nwin; w++) {
            for (unsigned i = 0; i < width; i++) {
                float m = l[w * 128 + i], sd = p[w * 128 + i];
                l[w * 128 + i] = m + sd;
                p[w * 128 + i] = m - sd;
            }
        }
    }
    return 0;
}

// Parcor to direct form (14496-3 4.6.9.3), then the all-pole filter over the range.
static void tns_apply(float *x, const AacTnsFilt *f, const uint8_t *raw)
{
    float a[13], tmp[13];
    unsigned order = f->order;
    for (unsigned m = 1; m <= order; m++) {
        float k = aac_tns_map[f->map + raw[f->coef + m - 1]];
        for (unsigned i = 1; i < m; i++)
            tmp[i] = a[i] + k * a[m - i];
        for (unsigned i = 1; i < m; i++)
            a[i] = tmp[i];
        a[m] = k;
    }
    int inc = f->dir ? -1 : 1;
    unsigned size = (unsigned)f->end - f->start;
    float *p = x + (f->dir ? f->end - 1u : f->start);
    for (unsigned m = 0; m < size; m++, p += inc) {
        unsigned lim = m < order ? m : order;
        float y = *p;
        for (unsigned i = 1; i <= lim; i++)
            y -= a[i] * p[-(int)i * inc];
        *p = y;
    }
}

/*
 * Transform: the IMDCT is a DCT-IV of the M coefficients, done as an M/2-point complex FFT
 * between a pre-rotation by exp(-j pi (4k + 1) / 4M), which reads the sine window, and a
 * post-rotation by exp(-j pi n / M), which reads the quarter-wave table. In place throughout.
 */
static void pre_rot(float *x, unsigned m, const float *win)
{
    for (unsigned k = 0; k < m / 4; k++) {
        unsigned kk = m / 2 - 1 - k;
        float a = x[2 * k], b = x[2 * k + 1], c = x[m - 2 - 2 * k], e = x[m - 1 - 2 * k];
        float s1 = win[2 * k], c1 = win[m - 1 - 2 * k], s2 = win[2 * kk], c2 = win[m - 1 - 2 * kk];
        x[2 * k] = a * c1 + e * s1;
        x[2 * k + 1] = e * c1 - a * s1;
        x[m - 2 - 2 * k] = c * c2 + b * s2;
        x[m - 1 - 2 * k] = b * c2 - c * s2;
    }
}

// One radix-2 decimation-in-frequency stage over l complex points, butterflies half apart.
static void fft_stage(float *z, unsigned l, unsigned half, const float *q)
{
    unsigned step = 1024u / half;
    for (unsigned j = 0; j < half; j++) {
        unsigned qi = j * step;
        float c = qi <= 512u ? q[512 - qi] : -q[qi - 512], sn = qi <= 512u ? q[qi] : q[1024 - qi];
        for (unsigned i = j; i < l; i += 2 * half) {
            float *a = z + 2 * i, *b = z + 2 * (i + half);
            float dr = a[0] - b[0], di = a[1] - b[1];
            a[0] += b[0];
            a[1] += b[1];
            b[0] = dr * c + di * sn;
            b[1] = di * c - dr * sn;
        }
    }
}

static void bitrev(float *z, unsigned l)
{
    for (unsigned i = 0, j = 0; i < l; i++) {
        if (i < j) {
            float r = z[2 * i], m = z[2 * i + 1];
            z[2 * i] = z[2 * j];
            z[2 * i + 1] = z[2 * j + 1];
            z[2 * j] = r;
            z[2 * j + 1] = m;
        }
        unsigned bit = l >> 1;
        while (j & bit) {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
    }
}

static void post_rot(float *x, unsigned m, const float *q, unsigned qs)
{
    for (unsigned n = 0; n < m / 4; n++) {
        unsigned nn = m / 2 - 1 - n;
        float r1 = x[2 * n], i1 = x[2 * n + 1], r2 = x[2 * nn], i2 = x[2 * nn + 1];
        float s1 = q[n * qs], c1 = q[512 - n * qs], s2 = q[nn * qs], c2 = q[512 - nn * qs];
        x[2 * n] = r1 * c1 + i1 * s1;
        x[m - 1 - 2 * n] = r1 * s1 - i1 * c1;
        x[m - 2 - 2 * n] = r2 * c2 + i2 * s2;
        x[2 * n + 1] = r2 * s2 - i2 * c2;
    }
}

static void short_imdct(float *x, const AacTables *t)
{
    pre_rot(x, 128, t->sin_short);
    AAC_PROF_LAP(AAC_PROF_PREROT);
    for (unsigned half = 32; half; half >>= 1)
        fft_stage(x, 64, half, t->quarter);
    bitrev(x, 64);
    AAC_PROF_LAP(AAC_PROF_FFT);
    post_rot(x, 128, t->quarter, 8);
    AAC_PROF_LAP(AAC_PROF_POSTROT);
}

/*
 * Overlap. A long frame keeps u[0..511], the distinct half of its unwindowed second half; the
 * falling window is applied when the next frame is output. An eight-short frame keeps 448
 * finished samples and the 64 distinct values of window 7. Both are exactly 512 floats.
 */
typedef struct {
    const float *src, *win;   // win NULL: weight 1
    int ss, ws;
    float sg;
} Term;

static const float *win_long(const AacTables *t, unsigned shape)
{
    return shape ? t->kbd_long : t->sin_long;
}

static const float *win_short(const AacTables *t, unsigned shape)
{
    return shape ? t->kbd_short : t->sin_short;
}

static Term term(const float *src, int ss, float sg, const float *win, int ws)
{
    Term r = { src, win, ss, ws, sg };
    return r;
}

// First (rise) and second (fall) half of short window w's output, for the 64 samples from j0.
static Term short_rise(const float *u, unsigned j0, const float *win)
{
    return j0 ? term(u + 127, -1, -1.0f, win + 64, 1) : term(u + 64, 1, 1.0f, win, 1);
}

static Term short_fall(const float *u, unsigned j0, const float *win)
{
    return j0 ? term(u, 1, -1.0f, win + 63, -1) : term(u + 63, -1, -1.0f, win + 127, -1);
}

// Short-window terms at offset t0 (a multiple of 64) from sample 448 of the frame.
static unsigned short_terms(const AacTables *t, const float *u, unsigned ps, unsigned cs, unsigned t0, Term *o)
{
    unsigned w = t0 >> 7, j0 = t0 & 127u, n = 0;
    if (w < 8)
        o[n++] = short_rise(u + 128 * w, j0, win_short(t, w ? cs : ps));
    if (w >= 1 && w <= 8)
        o[n++] = short_fall(u + 128 * (w - 1), j0, win_short(t, cs));
    return n;
}

// Every contribution to output samples n0..n0+63 of channel ch.
static unsigned out_terms(const AacDec *d, unsigned ch, unsigned n0, Term *o)
{
    const AacSide *s = &d->s;
    const AacTables *t = s->t;
    const float *u = d->spec[ch], *ov = d->ovl[ch];
    unsigned ps = s->prev_shape[ch], cs = s->ics[ch].shape, n = 0;
    // Previous frame's tail; y2 is the second half of its output.
    Term y2 = n0 < 512 ? term(ov + 511 - n0, -1, -1.0f, 0, 0) : term(ov + n0 - 512, 1, -1.0f, 0, 0);
    switch (s->prev_seq[ch]) {
    case SEQ_LONG:
    case SEQ_STOP:
        y2.win = win_long(t, ps) + 1023 - n0;
        y2.ws = -1;
        o[n++] = y2;
        break;
    case SEQ_START:
        if (n0 >= 448 && n0 < 576) {
            y2.win = win_short(t, ps) + 127 - (n0 - 448);
            y2.ws = -1;
        }
        if (n0 < 576)
            o[n++] = y2;
        break;
    default:
        if (n0 < 448)
            o[n++] = term(ov + n0, 1, 1.0f, 0, 0);
        else if (n0 < 576)
            o[n++] = short_fall(ov + 448, n0 - 448, win_short(t, ps));
        break;
    }
    // This frame's first half.
    Term y1 = n0 < 512 ? term(u + 512 + n0, 1, 1.0f, 0, 0) : term(u + 1535 - n0, -1, -1.0f, 0, 0);
    switch (s->ics[ch].seq) {
    case SEQ_LONG:
    case SEQ_START:
        y1.win = win_long(t, ps) + n0;
        y1.ws = 1;
        o[n++] = y1;
        break;
    case SEQ_STOP:
        if (n0 >= 448 && n0 < 576) {
            y1.win = win_short(t, ps) + (n0 - 448);
            y1.ws = 1;
        }
        if (n0 >= 448)
            o[n++] = y1;
        break;
    default:
        if (n0 >= 448)
            n += short_terms(t, u, ps, cs, n0 - 448, o + n);
        break;
    }
    return n;
}

static inline int16_t pcm16(float v)
{
    v += v >= 0.0f ? 0.5f : -0.5f;
    if (!(v > -32768.0f))
        return -32768;
    if (!(v < 32768.0f))
        return 32767;
    return (int16_t)(int32_t)v;
}

static float term_sum(const Term *o, unsigned n, unsigned i)
{
    float v = 0.0f;
    for (unsigned k = 0; k < n; k++) {
        float x = o[k].src[(int)i * o[k].ss] * o[k].sg;
        v += o[k].win ? x * o[k].win[(int)i * o[k].ws] : x;
    }
    return v;
}

static void render(const AacDec *d, unsigned ch, unsigned a, unsigned b, int16_t *out)
{
    Term o[3];
    while (a < b) {
        unsigned n0 = a & ~63u, e = n0 + 64 < b ? n0 + 64 : b;
        unsigned n = out_terms(d, ch, n0, o);
        for (unsigned i = a - n0; i < e - n0; i++, out += 2)
            *out = pcm16(term_sum(o, n, i));
        a = e;
    }
}

static void finish(AacDec *d)
{
    AacSide *s = &d->s;
    for (unsigned ch = 0; ch < s->chans; ch++) {
        const AacIcs *ics = &s->ics[ch];
        const float *u = d->spec[ch];
        float *ov = d->ovl[ch];
        if (ics->seq == SEQ_SHORT) {
            Term o[2];
            for (unsigned i0 = 0; i0 < 448; i0 += 64) {
                unsigned n = short_terms(s->t, u, s->prev_shape[ch], ics->shape, 576 + i0, o);
                for (unsigned i = 0; i < 64; i++)
                    ov[i0 + i] = term_sum(o, n, i);
            }
            memcpy(ov + 448, u + 7 * 128, 64 * sizeof *ov);
        } else {
            memcpy(ov, u, 512 * sizeof *ov);
        }
        s->prev_seq[ch] = ics->seq;
        s->prev_shape[ch] = ics->shape;
    }
    s->phase = PH_IDLE;
}

void aac_dec_reset(AacDec *d)
{
    memset(d->ovl, 0, sizeof d->ovl);
    for (unsigned ch = 0; ch < AAC_MAX_CH; ch++)
        d->s.prev_seq[ch] = SEQ_LONG;
    d->s.phase = PH_IDLE;
}

void aac_dec_init(AacDec *d, const AacTables *t, uint8_t sfi, uint8_t chans)
{
    memset(&d->s, 0, sizeof d->s);
#ifdef AAC_DEC_STATS
    memset(&d->st, 0, sizeof d->st);
#endif
    d->s.t = t;
    d->s.sfi = sfi;
    d->s.chans = chans >= 1 && chans <= AAC_MAX_CH ? chans : 0;
    d->s.rng = 0x2545F491u;
    aac_dec_reset(d);
}

int aac_dec_begin(AacDec *d, const AacBits *b)
{
    AacSide *s = &d->s;
    if (s->phase != PH_IDLE || !s->chans || !s->t || (s->sfi != 3 && s->sfi != 4))
        return AAC_E_STATE;
    s->br = *b;
    s->br.used = 0;
    s->elem = 0;
    s->phase = PH_ELEM;
    return 0;
}

static int fail(AacDec *d, int err)
{
    aac_dec_reset(d);
    return err;
}

#ifdef AAC_DEC_STATS
static void side_stats(AacDec *d)
{
    AacSide *s = &d->s;
    uint32_t spare = 0, most = 0;
    for (unsigned ch = 0; ch < s->chans; ch++) {
        const AacIcs *ics = &s->ics[ch];
        unsigned bands = (unsigned)ics->groups * ics->max_sfb, ncoef = 0;
        for (unsigned i = 0; i < ics->tns_n; i++)
            ncoef += ics->tns[i].order;
        spare += (AAC_MAX_BANDS - bands) + (56 - ncoef) + (8u - ics->tns_n) * (uint32_t)sizeof(AacTnsFilt);
        most = bands > most ? bands : most;
    }
    if (s->chans < AAC_MAX_CH)
        spare += (uint32_t)sizeof(AacIcs);
    spare += (AAC_MAX_BANDS - most) * 2u + (4u - s->pulse_n) * 3u;
    uint32_t used = (uint32_t)sizeof(AacSide) - spare;
    if (used > d->st.side_max)
        d->st.side_max = used;
    d->st.frames++;
    d->st.seq[s->ics[0].seq]++;
    d->st.shape[s->ics[0].shape]++;
    if (s->ics[0].seq == SEQ_SHORT && s->ics[0].groups < 8)
        d->st.grouped++;
    if (s->chans == 2 && !s->common)
        d->st.cpe_split++;
    for (unsigned ch = 0; ch < s->chans; ch++)
        *(s->ics[ch].seq == SEQ_SHORT ? &d->st.tns_short : &d->st.tns_long) += s->ics[ch].tns_n;
}
#endif

static int step_elem(AacDec *d)
{
    AacSide *s = &d->s;
    AacBits *b = &s->br;
    for (;;) {
        if (b->avail < 0)
            return AAC_E_SHORT;
        unsigned id = aac_bits_get(b, 3), cnt;
        int r;
        switch (id) {
        case EL_SCE:
        case EL_CPE:
            if (s->elem || (id == EL_SCE ? s->chans != 1 : s->chans != 2))
                return AAC_E_UNSUPPORTED;
            aac_bits_get(b, 4);
            s->elem = (uint8_t)(id + 1);
            s->common = 0;
            s->ms_present = 0;
            memset(s->ms, 0, sizeof s->ms);
            if ((id == EL_CPE && (r = parse_cpe_head(s)) < 0) || (r = parse_ics(d, 0)) < 0)
                return r;
            s->ch = 0;
            s->phase = PH_SPEC;
            return 1;
        case EL_DSE:
            aac_bits_get(b, 4);
            r = (int)aac_bits_get(b, 1);
            cnt = aac_bits_get(b, 8);
            if (cnt == 255)
                cnt += aac_bits_get(b, 8);
            if (r)
                aac_bits_skip_long(b, (8u - ((uint32_t)b->used & 7u)) & 7u);
            aac_bits_skip_long(b, cnt * 8u);
            STAT(d->st.dse++);
            break;
        case EL_FIL:
            cnt = aac_bits_get(b, 4);
            if (cnt == 15)
                cnt += aac_bits_get(b, 8) - 1;
            if (cnt) {
                unsigned ext = aac_bits_get(b, 4);
                if (ext == 13 || ext == 14)   // SBR payload: HE-AAC is out of scope
                    return AAC_E_UNSUPPORTED;
                aac_bits_skip_long(b, cnt * 8u - 4u);
            }
            STAT(d->st.fil++);
            break;
        case EL_END:
            if (!s->elem)
                return AAC_E_SYNTAX;
            if (b->avail < 0)
                return AAC_E_SHORT;
#ifdef AAC_DEC_STATS
            side_stats(d);
#endif
#ifdef AAC_DEC_TEST_HOOK
            if (aac_dec_test_hook)
                aac_dec_test_hook(d);
#endif
            s->phase = PH_TNS;
            s->ch = 0;
            s->sub = 0;
            return 1;
        default:   // CCE, LFE, PCE
            return AAC_E_UNSUPPORTED;
        }
    }
}

static int step_spec(AacDec *d)
{
    AacSide *s = &d->s;
    AacIcs *ics = &s->ics[s->ch];
    unsigned done = 0;
    while (done < STEP_COEFS && s->g < ics->groups) {
        unsigned nwin = ics->glen[s->g];
        if (s->sfb < ics->max_sfb) {
            int r = spec_band(d);
            if (r < 0)
                return r;
            done += (band_lo(ics, s->sfb + 1) - band_lo(ics, s->sfb)) * nwin;
            s->sfb++;
        } else {
            unsigned lo = band_lo(ics, ics->max_sfb), len = ics->seq == SEQ_SHORT ? 128u : AAC_FRAME;
            for (unsigned w = 0; w < nwin; w++)
                memset(d->spec[s->ch] + (s->win0 + w) * 128u + lo, 0, (len - lo) * sizeof(float));
            s->win0 = (uint8_t)(s->win0 + nwin);
            s->g++;
            s->sfb = 0;
        }
    }
    if (s->g < ics->groups)
        return 1;
    if (s->elem == EL_CPE + 1 && s->ch == 0) {
        s->ch = 1;
        AAC_PROF_LAP(AAC_PROF_SPEC);
        int r = parse_ics(d, 1);
        AAC_PROF_LAP(AAC_PROF_ELEM);
        return r < 0 ? r : 1;
    }
    s->phase = PH_ELEM;
    return 1;
}

static int step_tns(AacDec *d)
{
    AacSide *s = &d->s;
    while (s->ch < s->chans) {
        AacIcs *ics = &s->ics[s->ch];
        if (s->sub < ics->tns_n) {
            tns_apply(d->spec[s->ch], &ics->tns[s->sub], ics->tns_raw);
            s->sub++;
            return 1;
        }
        s->ch++;
        s->sub = 0;
    }
    s->phase = PH_IMDCT;
    s->ch = 0;
    s->sub = 0;
    return 1;
}

static int step_imdct(AacDec *d)
{
    AacSide *s = &d->s;
    const AacTables *t = s->t;
    float *x = d->spec[s->ch];
    if (s->ics[s->ch].seq == SEQ_SHORT) {
        short_imdct(x + 128u * s->sub, t);
        s->sub++;
        if (s->sub < 8)
            return 1;
    } else {
        if (s->sub == 0) {
            pre_rot(x, AAC_FRAME, t->sin_long);
            AAC_PROF_LAP(AAC_PROF_PREROT);
        } else if (s->sub <= 9) {
            fft_stage(x, 512, 512u >> s->sub, t->quarter);
        } else {
            bitrev(x, 512);
            AAC_PROF_LAP(AAC_PROF_FFT);
            post_rot(x, AAC_FRAME, t->quarter, 1);
            AAC_PROF_LAP(AAC_PROF_POSTROT);
        }
        if (++s->sub <= 10)
            return 1;
    }
    s->sub = 0;
    if (++s->ch < s->chans)
        return 1;
    s->phase = PH_OUT;
    s->out_pos = 0;
    return 0;
}

int aac_dec_step(AacDec *d)
{
    int r;
    AAC_PROF_MARK();
    switch (d->s.phase) {
    case PH_ELEM:
        r = step_elem(d);
        AAC_PROF_LAP(AAC_PROF_ELEM);
        break;
    case PH_SPEC:
        r = step_spec(d);
        AAC_PROF_LAP(AAC_PROF_SPEC);
        break;
    case PH_TNS:
        r = step_tns(d);
        AAC_PROF_LAP(AAC_PROF_TNS);
        break;
    case PH_IMDCT:
        r = step_imdct(d);
        AAC_PROF_LAP(AAC_PROF_FFT);
        break;
    case PH_OUT:
        return 0;
    default:
        return AAC_E_STATE;
    }
    return r < 0 ? fail(d, r) : r;
}

unsigned aac_dec_output(AacDec *d, int16_t *lr, unsigned n)
{
    AacSide *s = &d->s;
    if (s->phase != PH_OUT)
        return 0;
    unsigned a = s->out_pos, rem = AAC_FRAME - a;
    if (n > rem)
        n = rem;
    AAC_PROF_MARK();
    if (lr) {
        for (unsigned ch = 0; ch < s->chans; ch++)
            render(d, ch, a, a + n, lr + ch);
        if (s->chans == 1)
            for (unsigned i = 0; i < n; i++)
                lr[2 * i + 1] = lr[2 * i];
    }
    s->out_pos = (uint16_t)(a + n);
    AAC_PROF_LAP(AAC_PROF_WINDOW);
    if (s->out_pos == AAC_FRAME) {
        finish(d);
        AAC_PROF_LAP(AAC_PROF_OVERLAP);
    }
    return n;
}

int aac_dec_frame(AacDec *d, const AacBits *b, int16_t *lr)
{
    int r = aac_dec_begin(d, b);
    if (r < 0)
        return r;
    while ((r = aac_dec_step(d)) > 0) {
    }
    if (r < 0)
        return r;
    return (int)aac_dec_output(d, lr, AAC_FRAME);
}

#ifdef AAC_DEC_TEST_HOOK
unsigned aac_dec_test_huff(const AacDec *d, AacBits *b, unsigned cb)
{
    const AacTables *t = d->s.t;
    return huff(b, t->huff + t->huff_base[cb - 1], t->huff_w0[cb - 1]);
}

unsigned aac_dec_test_sf(AacBits *b)
{
    return sf_diff(b);
}
#endif
