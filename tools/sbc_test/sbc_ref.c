/*
 * sbc_ref.c: see sbc_ref.h. Direct-form double-precision SBC from the A2DP specification,
 * appendix B: analysis and synthesis filter banks, bit allocation, quantisation, CRC-8.
 */
#include "sbc_ref.h"

#include <math.h>
#include <string.h>

// Prototype filter coefficients C (A2DP spec tables 12.23 and 12.24), analysis form.
static const double k_proto4[40] = {
    0.00000000E+00, 5.36548976E-04, 1.49188357E-03, 2.73370904E-03,
    3.83720193E-03, 3.89205149E-03, 1.86581691E-03, -3.06012286E-03,
    1.09137620E-02, 2.04385087E-02, 2.88757392E-02, 3.21939290E-02,
    2.58767811E-02, 6.13245186E-03, -2.88217274E-02, -7.76463494E-02,
    1.35593274E-01, 1.94987841E-01, 2.46636662E-01, 2.81828203E-01,
    2.94315332E-01, 2.81828203E-01, 2.46636662E-01, 1.94987841E-01,
    -1.35593274E-01, -7.76463494E-02, -2.88217274E-02, 6.13245186E-03,
    2.58767811E-02, 3.21939290E-02, 2.88757392E-02, 2.04385087E-02,
    -1.09137620E-02, -3.06012286E-03, 1.86581691E-03, 3.89205149E-03,
    3.83720193E-03, 2.73370904E-03, 1.49188357E-03, 5.36548976E-04,
};
static const double k_proto8[80] = {
    0.00000000E+00, 1.56575398E-04, 3.43256425E-04, 5.54620202E-04,
    8.23919506E-04, 1.13992507E-03, 1.47640169E-03, 1.78371725E-03,
    2.01182542E-03, 2.10371989E-03, 1.99454554E-03, 1.61656283E-03,
    9.02154502E-04, -1.78805361E-04, -1.64973098E-03, -3.49717454E-03,
    5.65949473E-03, 8.02941163E-03, 1.04584443E-02, 1.27472335E-02,
    1.46525263E-02, 1.59045603E-02, 1.62208471E-02, 1.53184106E-02,
    1.29371806E-02, 8.85757540E-03, 2.92408442E-03, -4.91578024E-03,
    -1.46404076E-02, -2.61098752E-02, -3.90751381E-02, -5.31873032E-02,
    6.79989431E-02, 8.29847578E-02, 9.75753918E-02, 1.11196689E-01,
    1.23264548E-01, 1.33264415E-01, 1.40753505E-01, 1.45389847E-01,
    1.46955068E-01, 1.45389847E-01, 1.40753505E-01, 1.33264415E-01,
    1.23264548E-01, 1.11196689E-01, 9.75753918E-02, 8.29847578E-02,
    -6.79989431E-02, -5.31873032E-02, -3.90751381E-02, -2.61098752E-02,
    -1.46404076E-02, -4.91578024E-03, 2.92408442E-03, 8.85757540E-03,
    1.29371806E-02, 1.53184106E-02, 1.62208471E-02, 1.59045603E-02,
    1.46525263E-02, 1.27472335E-02, 1.04584443E-02, 8.02941163E-03,
    -5.65949473E-03, -3.49717454E-03, -1.64973098E-03, -1.78805361E-04,
    9.02154502E-04, 1.61656283E-03, 1.99454554E-03, 2.10371989E-03,
    2.01182542E-03, 1.78371725E-03, 1.47640169E-03, 1.13992507E-03,
    8.23919506E-04, 5.54620202E-04, 3.43256425E-04, 1.56575398E-04,
};
static const int k_off4[4][4] = { { -1, 0, 0, 0 }, { -2, 0, 0, 1 }, { -2, 0, 0, 1 }, { -2, 0, 0, 1 } };
static const int k_off8[4][8] = { { -2, 0, 0, 0, 0, 0, 0, 1 }, { -3, 0, 0, 0, 0, 0, 1, 2 },
                                  { -4, 0, 0, 0, 0, 0, 1, 2 }, { -4, 0, 0, 0, 0, 0, 1, 2 } };

// Synthesis window sign, fixed by the round trip in sbc_test.c (decoder D = SYNTH_SIGN * M * C).
#define SYNTH_SIGN (-1.0)

static int nch(int mode) { return mode == 0 ? 1 : 2; }

int sbc_ref_frame_len(const SbcRefCfg *c) {
    int ch = nch(c->mode), sb = c->subbands, n = 4 + (4 * sb * ch) / 8;
    if (c->mode < 2) return n + (c->blocks * ch * c->bitpool + 7) / 8;
    return n + ((c->mode == 3 ? sb : 0) + c->blocks * c->bitpool + 7) / 8;
}

// Spec bit allocation; both channels together in stereo and joint stereo.
static void allocate(const SbcRefCfg *c, const int sf[2][8], int bits[2][8]) {
    int sb = c->subbands, chs = nch(c->mode);
    int groups = c->mode < 2 ? chs : 1, per = c->mode < 2 ? 1 : 2;
    for (int g = 0; g < groups; g++) {
        int need[2][8], maxneed = 0;
        for (int k = 0; k < per; k++) {
            int ch = g + k;
            for (int s = 0; s < sb; s++) {
                int b;
                if (c->alloc == 1) {
                    b = sf[ch][s];
                } else if (sf[ch][s] == 0) {
                    b = -5;
                } else {
                    int l = sf[ch][s] - (sb == 4 ? k_off4[c->freq][s] : k_off8[c->freq][s]);
                    b = l > 0 ? l / 2 : l;
                }
                need[k][s] = b;
                if (b > maxneed) maxneed = b;
            }
        }
        int bitcount = 0, slicecount = 0, bitslice = maxneed + 1;
        do {
            bitslice--;
            bitcount += slicecount;
            slicecount = 0;
            for (int k = 0; k < per; k++)
                for (int s = 0; s < sb; s++) {
                    if (need[k][s] > bitslice + 1 && need[k][s] < bitslice + 16) slicecount++;
                    else if (need[k][s] == bitslice + 1) slicecount += 2;
                }
        } while (bitcount + slicecount < c->bitpool);
        if (bitcount + slicecount == c->bitpool) {
            bitcount += slicecount;
            bitslice--;
        }
        int b2[2][8];
        for (int k = 0; k < per; k++)
            for (int s = 0; s < sb; s++) {
                if (need[k][s] < bitslice + 2) b2[k][s] = 0;
                else b2[k][s] = need[k][s] - bitslice < 16 ? need[k][s] - bitslice : 16;
            }
        int k = 0, s = 0;
        while (bitcount < c->bitpool && s < sb) {
            if (b2[k][s] >= 2 && b2[k][s] < 16) {
                b2[k][s]++;
                bitcount++;
            } else if (need[k][s] == bitslice + 1 && c->bitpool > bitcount + 1) {
                b2[k][s] = 2;
                bitcount += 2;
            }
            if (per == 2 && k == 0) k = 1;
            else { k = 0; s++; }
        }
        k = 0, s = 0;
        while (bitcount < c->bitpool && s < sb) {
            if (b2[k][s] < 16) {
                b2[k][s]++;
                bitcount++;
            }
            if (per == 2 && k == 0) k = 1;
            else { k = 0; s++; }
        }
        for (int kk = 0; kk < per; kk++)
            for (int ss = 0; ss < sb; ss++) bits[g + kk][ss] = b2[kk][ss];
    }
}

static uint8_t crc8_bits(uint8_t crc, const uint8_t *p, int nbits) {
    for (int i = 0; i < nbits; i++) {
        int bit = (p[i >> 3] >> (7 - (i & 7))) & 1;
        int top = (crc >> 7) & 1;
        crc = (uint8_t)(crc << 1);
        if (top ^ bit) crc ^= 0x1D;
    }
    return crc;
}

typedef struct { uint8_t *p; int pos; } Wr;
static void put(Wr *w, uint32_t v, int n) {
    for (int i = n - 1; i >= 0; i--) {
        if ((v >> i) & 1) w->p[w->pos >> 3] |= (uint8_t)(0x80 >> (w->pos & 7));
        w->pos++;
    }
}
typedef struct { const uint8_t *p; int pos; } Rd;
static uint32_t get(Rd *r, int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; i++, r->pos++) v = (v << 1) | ((r->p[r->pos >> 3] >> (7 - (r->pos & 7))) & 1u);
    return v;
}

static int sf_of(double m) {
    int s = 0;
    while (s < 15 && m >= ldexp(1.0, s + 1)) s++;
    return s;
}

void sbc_ref_enc_init(SbcRefEnc *e, const SbcRefCfg *c) {
    memset(e, 0, sizeof *e);
    e->c = *c;
}

int sbc_ref_encode(SbcRefEnc *e, const int16_t *pcm, uint8_t *out) {
    const SbcRefCfg *c = &e->c;
    int M = c->subbands, B = c->blocks, chs = nch(c->mode);
    const double *C = M == 4 ? k_proto4 : k_proto8;
    double S[16][2][8];
    for (int blk = 0; blk < B; blk++)
        for (int ch = 0; ch < chs; ch++) {
            double *X = e->x[ch];
            memmove(X + M, X, sizeof(double) * (size_t)(10 * M - M));
            for (int i = M - 1, k = 0; i >= 0; i--, k++) X[i] = pcm[(blk * M + k) * chs + ch];
            double Y[16];
            for (int i = 0; i < 2 * M; i++) {
                Y[i] = 0;
                for (int k = 0; k < 5; k++) Y[i] += C[i + k * 2 * M] * X[i + k * 2 * M];
            }
            for (int i = 0; i < M; i++) {
                double s = 0;
                for (int k = 0; k < 2 * M; k++) s += cos((i + 0.5) * (k - M / 2.0) * M_PI / M) * Y[k];
                S[blk][ch][i] = s;
            }
        }
    int sf[2][8] = { { 0 } }, join[8] = { 0 };
    for (int ch = 0; ch < chs; ch++)
        for (int s = 0; s < M; s++) {
            double m = 0;
            for (int blk = 0; blk < B; blk++) m = fmax(m, fabs(S[blk][ch][s]));
            sf[ch][s] = sf_of(m);
        }
    if (c->mode == 3) {
        for (int s = 0; s < M - 1; s++) {
            double mm = 0, ms = 0;
            for (int blk = 0; blk < B; blk++) {
                mm = fmax(mm, fabs((S[blk][0][s] + S[blk][1][s]) / 2));
                ms = fmax(ms, fabs((S[blk][0][s] - S[blk][1][s]) / 2));
            }
            if (sf_of(mm) + sf_of(ms) < sf[0][s] + sf[1][s]) {
                join[s] = 1;
                sf[0][s] = sf_of(mm);
                sf[1][s] = sf_of(ms);
                for (int blk = 0; blk < B; blk++) {
                    double l = S[blk][0][s], r = S[blk][1][s];
                    S[blk][0][s] = (l + r) / 2;
                    S[blk][1][s] = (l - r) / 2;
                }
            }
        }
    }
    int bits[2][8];
    allocate(c, sf, bits);
    int len = sbc_ref_frame_len(c);
    memset(out, 0, (size_t)len);
    Wr w = { out, 0 };
    put(&w, 0x9C, 8);
    put(&w, (uint32_t)c->freq, 2);
    put(&w, (uint32_t)(B / 4 - 1), 2);
    put(&w, (uint32_t)c->mode, 2);
    put(&w, (uint32_t)c->alloc, 1);
    put(&w, M == 8 ? 1u : 0u, 1);
    put(&w, (uint32_t)c->bitpool, 8);
    put(&w, 0, 8);   // CRC, filled below
    if (c->mode == 3)
        for (int s = 0; s < M; s++) put(&w, (uint32_t)join[s], 1);
    for (int ch = 0; ch < chs; ch++)
        for (int s = 0; s < M; s++) put(&w, (uint32_t)sf[ch][s], 4);
    int crc_bits = w.pos - 32;
    uint8_t crc = crc8_bits(0x0F, out + 1, 16);
    crc = crc8_bits(crc, out + 4, crc_bits);
    out[3] = crc;
    for (int blk = 0; blk < B; blk++)
        for (int ch = 0; ch < chs; ch++)
            for (int s = 0; s < M; s++) {
                int b = bits[ch][s];
                if (!b) continue;
                double L = ldexp(1.0, b) - 1, scale = ldexp(1.0, sf[ch][s] + 1);
                double q = floor((S[blk][ch][s] / scale + 1.0) * L / 2.0);
                if (q < 0) q = 0;
                if (q > L - 1) q = L - 1;
                put(&w, (uint32_t)q, b);
            }
    return len;
}

void sbc_ref_dec_init(SbcRefDec *d) { memset(d, 0, sizeof *d); }

int sbc_ref_decode(SbcRefDec *d, const uint8_t *in, int n, double *out, int *channels) {
    if (n < 4 || in[0] != 0x9C) return -1;
    SbcRefCfg c;
    c.freq = in[1] >> 6;
    c.blocks = 4 * (((in[1] >> 4) & 3) + 1);
    c.mode = (in[1] >> 2) & 3;
    c.alloc = (in[1] >> 1) & 1;
    c.subbands = (in[1] & 1) ? 8 : 4;
    c.bitpool = in[2];
    int M = c.subbands, B = c.blocks, chs = nch(c.mode);
    if (c.bitpool < 2 || c.bitpool > (c.mode < 2 ? 16 : 32) * M || sbc_ref_frame_len(&c) > n) return -1;
    Rd r = { in, 32 };
    memset(d->join, 0, sizeof d->join);
    if (c.mode == 3)
        for (int s = 0; s < M; s++) d->join[s] = (int)get(&r, 1);
    for (int ch = 0; ch < chs; ch++)
        for (int s = 0; s < M; s++) d->sf[ch][s] = (int)get(&r, 4);
    uint8_t crc = crc8_bits(0x0F, in + 1, 16);
    crc = crc8_bits(crc, in + 4, r.pos - 32);
    if (crc != in[3]) return -2;
    allocate(&c, d->sf, d->bits);
    const double *C = M == 4 ? k_proto4 : k_proto8;
    *channels = chs;
    for (int blk = 0; blk < B; blk++) {
        double S[2][8];
        for (int ch = 0; ch < chs; ch++)
            for (int s = 0; s < M; s++) {
                int b = d->bits[ch][s];
                uint32_t q = b ? get(&r, b) : 0;
                d->q[blk][ch][s] = (uint16_t)q;
                S[ch][s] = b ? ldexp(1.0, d->sf[ch][s] + 1) * ((2.0 * q + 1.0) / (ldexp(1.0, b) - 1) - 1.0) : 0.0;
            }
        if (c.mode == 3)
            for (int s = 0; s < M; s++)
                if (d->join[s]) {
                    double a = S[0][s], b = S[1][s];
                    S[0][s] = a + b;
                    S[1][s] = a - b;
                }
        for (int ch = 0; ch < chs; ch++) {
            double *V = d->v[ch];
            memmove(V + 2 * M, V, sizeof(double) * (size_t)(20 * M - 2 * M));
            for (int k = 0; k < 2 * M; k++) {
                double v = 0;
                for (int i = 0; i < M; i++) v += cos((i + 0.5) * (k + M / 2.0) * M_PI / M) * S[ch][i];
                V[k] = v;
            }
            double U[80];
            for (int i = 0; i < 5; i++)
                for (int j = 0; j < M; j++) {
                    U[i * 2 * M + j] = V[i * 4 * M + j];
                    U[i * 2 * M + M + j] = V[i * 4 * M + 3 * M + j];
                }
            for (int j = 0; j < M; j++) {
                double x = 0;
                for (int i = 0; i < 10; i++) x += U[j + M * i] * C[j + M * i] * SYNTH_SIGN * M;
                out[(blk * M + j) * chs + ch] = x;
            }
        }
    }
    return B * M;
}
