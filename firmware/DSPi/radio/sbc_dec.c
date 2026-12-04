/*
 * sbc_dec.c: see sbc_dec.h. Numbers: subband values carry 10 fractional bits of a 16-bit PCM
 * step (at most 2^27 after joint stereo), so every product below fits 32 bits on an M0+.
 */
#include "sbc_dec.h"

#include <string.h>

#define FRAC 10   // fractional bits of subband and history values

#ifdef SBC_DEC_TEST_HOOK
void (*sbc_dec_test_hook)(uint8_t blk, uint8_t ch, uint8_t sb, uint16_t q, int32_t s);
#endif

// Loudness offsets per sampling frequency (A2DP spec 12.6.3).
static const int8_t k_off4[4][4] = { { -1, 0, 0, 0 }, { -2, 0, 0, 1 }, { -2, 0, 0, 1 }, { -2, 0, 0, 1 } };
static const int8_t k_off8[4][8] = { { -2, 0, 0, 0, 0, 0, 0, 1 }, { -3, 0, 0, 0, 0, 0, 1, 2 },
                                     { -4, 0, 0, 0, 0, 0, 1, 2 }, { -4, 0, 0, 0, 0, 0, 1, 2 } };

// round(2^(29+b) / (2^b - 1)): dequantising divides by the level count with one product.
#define RECIP(b) (uint32_t)(((1ull << (29 + (b))) + ((1ull << (b)) - 1) / 2) / ((1ull << (b)) - 1))
static const uint32_t k_recip[17] = {
    0, 0, RECIP(2), RECIP(3), RECIP(4), RECIP(5), RECIP(6), RECIP(7), RECIP(8), RECIP(9),
    RECIP(10), RECIP(11), RECIP(12), RECIP(13), RECIP(14), RECIP(15), RECIP(16),
};

// Matrixing rows cos((i + 0.5) m pi / M) in Q15, only the distinct rows m (sbc_dec_block()
// rebuilds the rest by symmetry) and only half of each row: even m are symmetric in i,
// odd m antisymmetric.
static const int16_t k_cos8[7][4] = {
    { 23170, -23170, -23170, 23170 },   // m 4
    { 18205, -32138, 6393, 27246 },     // m 5
    { 12540, -30274, 30274, -12540 },   // m 6
    { 6393, -18205, 27246, -32138 },    // m 7
    { -27246, 6393, 32138, 18205 },     // m 13
    { -30274, -12540, 12540, 30274 },   // m 14
    { -32138, -27246, -18205, -6393 },  // m 15
};
static const int16_t k_cos4[3][2] = {
    { 23170, -23170 },   // m 2
    { 12540, -30274 },   // m 3
    { -30274, -12540 },  // m 7
};

// Synthesis window D = -M x the spec prototype (tables 12.23 and 12.24), Q14, with the
// residual in Q29 (_lo tables); Q14 alone holds fixed vs float to about 87 dB.
static const int16_t k_win4[40] = {
         0,    -35,    -98,   -179,   -251,   -255,   -122,    201,
      -715,  -1339,  -1892,  -2110,  -1696,   -402,   1889,   5089,
     -8886, -12779, -16164, -18470, -19288, -18470, -16164, -12779,
      8886,   5089,   1889,   -402,  -1696,  -2110,  -1892,  -1339,
       715,    201,   -122,   -255,   -251,   -179,    -98,    -35,
};
static const int16_t k_win8[80] = {
         0,    -21,    -45,    -73,   -108,   -149,   -194,   -234,
      -264,   -276,   -261,   -212,   -118,     23,    216,    458,
      -742,  -1052,  -1371,  -1671,  -1921,  -2085,  -2126,  -2008,
     -1696,  -1161,   -383,    644,   1919,   3422,   5122,   6971,
     -8913, -10877, -12789, -14575, -16157, -17467, -18449, -19057,
    -19262, -19057, -18449, -17467, -16157, -14575, -12789, -10877,
      8913,   6971,   5122,   3422,   1919,    644,   -383,  -1161,
     -1696,  -2008,  -2126,  -2085,  -1921,  -1671,  -1371,  -1052,
       742,    458,    216,     23,   -118,   -212,   -261,   -276,
      -264,   -234,   -194,   -149,   -108,    -73,    -45,    -21,
};

static const int16_t k_win4_lo[40] = {
         0,  -5350,   7468,  -5123, -15560,  -2277,  -9115, -14804,
     -8005, -15011, -13122,   4544,   4564,   3396,  -4564, -12086,
     -7891,   9072,  13753,   3503,  -8179,   3503,  13753,   9072,
      7891, -12086,  -4564,   3396,   4564,   4544, -13122, -15011,
      8005, -14804,  -9115,  -2277, -15560,  -5123,   7468,  -5350,
};
static const int16_t k_win8_lo[80] = {
         0,  15642,    285,   9988,    237, -13509,  15895,   6705,
     10028,   8560, -14060,   3732,  -8100,  14299,   7653,  12506,
      6511, -14124,   6252,   6377,  15207,  11714,  -3240,   6071,
      9760,    651,  -8703,  10523,  -1720,   8964, -11256,  12000,
      7947,    715, -13165,   7457,  15374,  -7648,   5131,  15138,
     10005,  15138,   5131,  -7648,  15374,   7457, -13165,    715,
     -7947,  12000, -11256,   8964,  -1720,  10523,  -8703,    651,
      9760,   6071,  -3240,  11714,  15207,   6377,   6252, -14124,
     -6511,  12506,   7653,  14299,  -8100,   3732, -14060,   8560,
     10028,   6705,  15895, -13509,    237,   9988,    285,  15642,
};

// a * c >> 15 and a * c >> 14 for |a| < 2^30 without a 64-bit product (Cortex-M0+).
static inline int32_t mul15(int32_t a, int32_t c) { return (a >> 15) * c + (((a & 0x7FFF) * c) >> 15); }
static inline int32_t mul14(int32_t a, int32_t c) { return (a >> 14) * c + (((a & 0x3FFF) * c) >> 14); }

static uint8_t nch(uint8_t mode) { return mode == SBC_MODE_MONO ? 1u : 2u; }

int sbc_parse_header(const uint8_t *p, uint16_t n, SbcHdr *h) {
    if (n < 4) return SBC_E_SHORT;
    if (p[0] != SBC_SYNC) return SBC_E_SYNC;
    h->freq = (uint8_t)(p[1] >> 6);
    h->blocks = (uint8_t)(4u * (((p[1] >> 4) & 3u) + 1u));
    h->mode = (uint8_t)((p[1] >> 2) & 3u);
    h->alloc = (uint8_t)((p[1] >> 1) & 1u);
    h->subbands = (p[1] & 1u) ? 8u : 4u;
    h->bitpool = p[2];
    h->channels = nch(h->mode);
    // A larger bitpool cannot be spent and would leave the allocation loop without an end.
    uint32_t cap = (h->mode < SBC_MODE_STEREO ? 16u : 32u) * h->subbands;
    if (h->bitpool < 2 || h->bitpool > cap) return SBC_E_HEADER;
    uint32_t len = 4u + (4u * h->subbands * h->channels) / 8u;
    if (h->mode < SBC_MODE_STEREO) len += ((uint32_t)h->blocks * h->channels * h->bitpool + 7u) / 8u;
    else len += ((h->mode == SBC_MODE_JOINT ? h->subbands : 0u) + (uint32_t)h->blocks * h->bitpool + 7u) / 8u;
    h->len = (uint16_t)len;
    return len > n ? SBC_E_SHORT : (int)len;
}

// Reads n (at most 16) bits at *pos from a frame of len bytes, most significant first.
static uint32_t getbits(const uint8_t *p, uint16_t len, uint16_t *pos, uint8_t n) {
    uint32_t i = *pos >> 3, w;
    if (i + 2u < len) {
        w = ((uint32_t)p[i] << 16) | ((uint32_t)p[i + 1] << 8) | p[i + 2];
    } else {
        w = (uint32_t)p[i] << 16;
        if (i + 1u < len) w |= (uint32_t)p[i + 1] << 8;
    }
    uint32_t v = (w << (8u + (*pos & 7u))) >> (32u - n);
    *pos = (uint16_t)(*pos + n);
    return v;
}

static uint8_t crc8(uint8_t crc, uint32_t v, uint8_t nbits) {
    while (nbits--) {
        uint8_t in = (uint8_t)((v >> nbits) & 1u);
        uint8_t top = (uint8_t)(crc >> 7);
        crc = (uint8_t)(crc << 1);
        if (top ^ in) crc ^= 0x1Du;
    }
    return crc;
}

// Bit allocation (A2DP spec 12.6.3) for one channel, or for both together in stereo modes.
static void allocate(SbcDec *d, uint8_t ch0, uint8_t nchs) {
    const SbcHdr *h = &d->h;
    uint8_t sbs = h->subbands;
    int8_t need[2][8];
    int maxneed = 0;
    for (uint8_t k = 0; k < nchs; k++)
        for (uint8_t s = 0; s < sbs; s++) {
            int sf = d->sf[ch0 + k][s], b;
            if (h->alloc == SBC_ALLOC_SNR) {
                b = sf;
            } else if (sf == 0) {
                b = -5;
            } else {
                int l = sf - (sbs == 4 ? k_off4[h->freq][s] : k_off8[h->freq][s]);
                b = l > 0 ? l / 2 : l;
            }
            need[k][s] = (int8_t)b;
            if (b > maxneed) maxneed = b;
        }
    int bitcount = 0, slicecount = 0, bitslice = maxneed + 1;
    do {
        bitslice--;
        bitcount += slicecount;
        slicecount = 0;
        for (uint8_t k = 0; k < nchs; k++)
            for (uint8_t s = 0; s < sbs; s++) {
                int b = need[k][s];
                if (b > bitslice + 1 && b < bitslice + 16) slicecount++;
                else if (b == bitslice + 1) slicecount += 2;
            }
    } while (bitcount + slicecount < h->bitpool && bitslice > -32);
    if (bitcount + slicecount == h->bitpool) {
        bitcount += slicecount;
        bitslice--;
    }
    for (uint8_t k = 0; k < nchs; k++)
        for (uint8_t s = 0; s < sbs; s++) {
            int b = need[k][s] - bitslice;
            d->bits[ch0 + k][s] = need[k][s] < bitslice + 2 ? 0u : (uint8_t)(b < 16 ? b : 16);
        }
    // Leftover bits: first to subbands already coded, then one at a time in order.
    for (int pass = 0; pass < 2; pass++) {
        uint8_t k = 0, s = 0;
        while (bitcount < h->bitpool && s < sbs) {
            uint8_t *b = &d->bits[ch0 + k][s];
            if (pass == 0) {
                if (*b >= 2 && *b < 16) {
                    (*b)++;
                    bitcount++;
                } else if (need[k][s] == bitslice + 1 && h->bitpool > bitcount + 1) {
                    *b = 2;
                    bitcount += 2;
                }
            } else if (*b < 16) {
                (*b)++;
                bitcount++;
            }
            if (nchs == 2 && k == 0) {
                k = 1;
            } else {
                k = 0;
                s++;
            }
        }
    }
}

void sbc_dec_reset(SbcDec *d) {
    memset(d->v, 0, sizeof d->v);
    d->head = 0;
    d->block = 0;
    d->p = NULL;
}

int sbc_dec_begin(SbcDec *d, const uint8_t *p, uint16_t n) {
    d->p = NULL;
    int len = sbc_parse_header(p, n, &d->h);
    if (len < 0) return len;
    const SbcHdr *h = &d->h;
    uint16_t pos = 32, flen = h->len;
    uint8_t crc = crc8(0x0Fu, ((uint32_t)p[1] << 8) | p[2], 16);
    d->join = 0;
    if (h->mode == SBC_MODE_JOINT) {
        uint32_t j = getbits(p, flen, &pos, h->subbands);
        crc = crc8(crc, j, h->subbands);
        for (uint8_t s = 0; s + 1u < h->subbands; s++)
            if (j & (1u << (h->subbands - 1u - s))) d->join |= (uint8_t)(1u << s);
    }
    for (uint8_t ch = 0; ch < h->channels; ch++)
        for (uint8_t s = 0; s < h->subbands; s++) {
            uint8_t v = (uint8_t)getbits(p, flen, &pos, 4);
            d->sf[ch][s] = v;
            crc = crc8(crc, v, 4);
        }
    if (crc != p[3]) return SBC_E_CRC;
    if (h->mode < SBC_MODE_STEREO) {
        for (uint8_t ch = 0; ch < h->channels; ch++) allocate(d, ch, 1);
    } else {
        allocate(d, 0, 2);
    }
    d->p = p;
    d->pos = pos;
    d->block = 0;
    return len;
}

// Subband value of quantised sample q: 2^(sf+1) ((2q + 1) / (2^b - 1) - 1), FRAC fraction bits.
static int32_t dequant(uint32_t q, uint8_t b, uint8_t sf) {
    int32_t n = (int32_t)(2u * q + 1u) - (int32_t)((1u << b) - 1u);
    uint32_t r = k_recip[b];
    int32_t hi = n * (int32_t)(r >> 15), lo = n * (int32_t)(r & 0x7FFFu);
    int s = 28 - FRAC + b - sf;   // the product carries 2^(29+b); the result 2^(sf+1+FRAC)
    int32_t v = s >= 15 ? hi >> (s - 15) : hi * (1 << (15 - s));
    return s < 31 ? v + (lo >> s) : v;
}

static int32_t q31(int32_t x) {
    const int32_t lim = (1 << (15 + FRAC)) - 1;
    if (x > lim) x = lim;
    if (x < -lim - 1) x = -lim - 1;
    return x * (1 << (16 - FRAC));
}

// Matrixing into history slot v (2M values), then the 10-tap window into out (M samples).
static void synth(SbcDec *d, uint8_t ch, const int32_t *s, int32_t *out) {
    uint8_t M = d->h.subbands;
    int32_t *v = d->v[ch][d->head];
    if (M == 8) {
        int32_t pp[4], qq[4], r[8];
        for (int i = 0; i < 4; i++) {
            pp[i] = s[i] + s[7 - i];
            qq[i] = s[i] - s[7 - i];
        }
        for (int m = 0; m < 7; m++) {
            const int16_t *c = k_cos8[m];
            const int32_t *x = (m == 0 || m == 2 || m == 5) ? pp : qq;   // even m: 4, 6, 14
            r[m] = mul15(x[0], c[0]) + mul15(x[1], c[1]) + mul15(x[2], c[2]) + mul15(x[3], c[3]);
        }
        r[7] = -(pp[0] + pp[1] + pp[2] + pp[3]);   // m 16: every cosine is -1
        v[0] = r[0], v[1] = r[1], v[2] = r[2], v[3] = r[3], v[4] = 0;
        v[5] = -r[3], v[6] = -r[2], v[7] = -r[1], v[8] = -r[0];
        v[9] = r[4], v[10] = r[5], v[11] = r[6], v[12] = r[7], v[13] = r[6], v[14] = r[5], v[15] = r[4];
    } else {
        int32_t p0 = s[0] + s[3], p1 = s[1] + s[2], q0 = s[0] - s[3], q1 = s[1] - s[2];
        int32_t r2 = mul15(p0, k_cos4[0][0]) + mul15(p1, k_cos4[0][1]);
        int32_t r3 = mul15(q0, k_cos4[1][0]) + mul15(q1, k_cos4[1][1]);
        int32_t r7 = mul15(q0, k_cos4[2][0]) + mul15(q1, k_cos4[2][1]);
        v[0] = r2, v[1] = r3, v[2] = 0, v[3] = -r3, v[4] = -r2, v[5] = r7, v[6] = -(p0 + p1), v[7] = r7;
    }
    // x[j] = sum over the 10 newest blocks c of D[cM + j] * V_c[(c odd ? M : 0) + j].
    const int16_t *w = M == 8 ? k_win8 : k_win4, *wl = M == 8 ? k_win8_lo : k_win4_lo;
    uint32_t acc[SBC_MAX_SB] = { 0 }, lo[SBC_MAX_SB] = { 0 };
    uint8_t slot = d->head;
    for (uint8_t c = 0; c < 10; c++, w += M, wl += M) {
        const int32_t *h = d->v[ch][slot] + ((c & 1u) ? M : 0u);
        for (uint8_t j = 0; j < M; j++) {
            acc[j] += (uint32_t)mul14(h[j], w[j]);
            lo[j] += (uint32_t)mul15(h[j], wl[j]);
        }
        slot = slot == 9 ? 0 : (uint8_t)(slot + 1u);
    }
    for (uint8_t j = 0; j < M; j++) out[j] = q31((int32_t)acc[j] + ((int32_t)lo[j] >> 14));
}

bool sbc_dec_block(SbcDec *d, int32_t *out0, int32_t *out1) {
    const SbcHdr *h = &d->h;
    if (!d->p || d->block >= h->blocks) return false;
    int32_t s[SBC_MAX_CH][SBC_MAX_SB];
    for (uint8_t ch = 0; ch < h->channels; ch++)
        for (uint8_t sb = 0; sb < h->subbands; sb++) {
            uint8_t b = d->bits[ch][sb];
            uint32_t q = b ? getbits(d->p, h->len, &d->pos, b) : 0;
            s[ch][sb] = b ? dequant(q, b, d->sf[ch][sb]) : 0;
#ifdef SBC_DEC_TEST_HOOK
            if (sbc_dec_test_hook) sbc_dec_test_hook(d->block, ch, sb, (uint16_t)q, s[ch][sb]);
#endif
        }
    for (uint8_t sb = 0; d->join && sb < h->subbands; sb++)
        if (d->join & (1u << sb)) {
            int32_t a = s[0][sb], b = s[1][sb];
            s[0][sb] = a + b;
            s[1][sb] = a - b;
        }
    d->head = d->head ? (uint8_t)(d->head - 1u) : 9u;
    synth(d, 0, s[0], out0);
    if (h->channels == 2) synth(d, 1, s[1], out1);
    d->block++;
    return true;
}

int sbc_dec_frame(SbcDec *d, const uint8_t *p, uint16_t n, int32_t *out0, int32_t *out1) {
    int len = sbc_dec_begin(d, p, n);
    if (len < 0) return len;
    uint8_t M = d->h.subbands;
    for (uint8_t b = 0; sbc_dec_block(d, out0 + b * M, out1 ? out1 + b * M : NULL); b++) {
    }
    return d->h.blocks * M;
}
