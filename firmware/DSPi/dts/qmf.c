/*
 * qmf.c
 * Copyright (C) 2004 Gildas Bazin <gbazin@videolan.org>
 *
 * This file is part of libdca, a free DTS Coherent Acoustics stream decoder.
 * Modified for DSPi (2026-11-29): qmf_32_subbands and lfe_interpolation_fir
 * split out of parse.c; const generated cosine table, in-place synthesis
 * through the shared decode_scratch, rotating history instead of the
 * 480-value shift, history kept as the difference and sum forms the FIR
 * reads, dts_real_t arithmetic, cosine modulation by a fast DCT with the
 * output scale folded in (stock's matrix products under DTS_STOCK_COMPAT);
 * 2026-11-30: history in two parity rings laid out per output index, FIR
 * through a rotated, sign-folded coefficient table, straight-line 16-point
 * DCT-III.
 * See http://www.videolan.org/developers/libdca.html for updates.
 *
 * libdca is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * libdca is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the
 * Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
 */

#include <stdint.h>

#include "dca_internal.h"
#include "../decode_block.h"
#include "../dts_prof.h"

#define R(x) ((dts_real_t)(x))

#include "tables_fir.h"
#ifdef DTS_STOCK_COMPAT
#include "cosmod_tables.h"
#else
#include "qmf_tables.h"
#endif

/* QMF working arrays; the AC-3 IMDCT uses the same buffer (decode_block.h).
 * Weak, as in imdct.c, so either decoder links alone. */
__attribute__((weak)) DecodeScratch decode_scratch;
#ifdef DTS_REAL_DOUBLE
#define DTS_SCRATCH (decode_scratch.d)
#else
#define DTS_SCRATCH (decode_scratch.f)
#endif

#ifndef DTS_STOCK_COMPAT
/* Lee's DCT-III recursion unrolled for n = 4 and 8: every value is the same
 * expression of the same operands, so the result is bit-identical to the
 * recursive form (dts_test checks it).  tw[0..h-1] is this level's twiddles,
 * tw[h..] the levels below; constant indices let the arrays live in registers. */
#define DCT3_BFLY(X, n, E, O, tw, m) do { dts_real_t v_ = (O)[m] * (tw)[m]; \
        (X)[m] = (E)[m] + v_; (X)[(n) - 1 - (m)] = (E)[m] - v_; } while (0)

static inline __attribute__((always_inline))
void dct3_4 (dts_real_t * x, const dts_real_t * tw)
{
    dts_real_t e0 = x[0], e1 = x[2], o0 = x[1], o1 = x[3] + x[1], v;

    v = e1 * tw[2]; e1 = e0 - v; e0 = e0 + v;
    v = o1 * tw[2]; o1 = o0 - v; o0 = o0 + v;
    v = o0 * tw[0]; x[0] = e0 + v; x[3] = e0 - v;
    v = o1 * tw[1]; x[1] = e1 + v; x[2] = e1 - v;
}

static inline __attribute__((always_inline))
void dct3_8 (dts_real_t * x, const dts_real_t * tw)
{
    dts_real_t e[4] = { x[0], x[2], x[4], x[6] };
    dts_real_t o[4] = { x[1], x[3] + x[1], x[5] + x[3], x[7] + x[5] };

    dct3_4 (e, tw + 4);
    dct3_4 (o, tw + 4);
    DCT3_BFLY (x, 8, e, o, tw, 0); DCT3_BFLY (x, 8, e, o, tw, 1);
    DCT3_BFLY (x, 8, e, o, tw, 2); DCT3_BFLY (x, 8, e, o, tw, 3);
}

/* X[k] = sum x[j] cos(pi j (2k + 1) / 32) in place, by Lee's recursion with
 * the twiddles of dca_dct3_tw (16 multiplies at this level, 32 in all). */
DTS_HOT
void dca_dct3_16 (dts_real_t * x)
{
    const dts_real_t *tw = dca_dct3_tw;
    dts_real_t e[8] = { x[0], x[2], x[4], x[6], x[8], x[10], x[12], x[14] };
    dts_real_t o[8] = { x[1], x[3] + x[1], x[5] + x[3], x[7] + x[5],
                        x[9] + x[7], x[11] + x[9], x[13] + x[11], x[15] + x[13] };

    dct3_8 (e, tw + 8);
    dct3_8 (o, tw + 8);
    DCT3_BFLY (x, 16, e, o, tw, 0); DCT3_BFLY (x, 16, e, o, tw, 1);
    DCT3_BFLY (x, 16, e, o, tw, 2); DCT3_BFLY (x, 16, e, o, tw, 3);
    DCT3_BFLY (x, 16, e, o, tw, 4); DCT3_BFLY (x, 16, e, o, tw, 5);
    DCT3_BFLY (x, 16, e, o, tw, 6); DCT3_BFLY (x, 16, e, o, tw, 7);
}
#undef DCT3_BFLY

/* X[k] = sum x[j] cos(pi (2j + 1)(2k + 1) / 64) for 16 points: an 8-point
 * complex FFT between two rotations, so no gain grows any rounding error.
 * x and X may alias; re and im are 8 of scratch each. */
DTS_HOT
void dca_dct4_16 (const dts_real_t * x, dts_real_t * X, dts_real_t * re, dts_real_t * im)
{
    static const uint8_t bitrev[8] = { 0, 4, 2, 6, 1, 5, 3, 7 };
    const dts_real_t *pc = dca_dct4_pre, *ps = dca_dct4_pre + 8;
    const dts_real_t *qc = dca_dct4_post, *qs = dca_dct4_post + 8;
    const dts_real_t r = R(0.70710678118654752440);
    int j, g;

    for (j = 0; j < 8; j++)
    {
        dts_real_t a = x[2 * j], b = x[15 - 2 * j];
        re[j] = a * pc[j] + b * ps[j];
        im[j] = b * pc[j] - a * ps[j];
    }
    /* Radix-2 decimation in frequency; the output lands bit-reversed.  The
     * first stage's twiddles are 1, (1 - i) r, -i and (-1 - i) r. */
    for (j = 0; j < 4; j++)
    {
        dts_real_t dr = re[j] - re[j + 4], di = im[j] - im[j + 4];
        re[j] += re[j + 4];
        im[j] += im[j + 4];
        re[j + 4] = dr;
        im[j + 4] = di;
    }
    {
        dts_real_t dr = re[5], di = im[5];
        re[5] = (dr + di) * r;
        im[5] = (di - dr) * r;
        dr = re[6];
        re[6] = im[6];
        im[6] = -dr;
        dr = re[7];
        di = im[7];
        re[7] = (di - dr) * r;
        im[7] = -(dr + di) * r;
    }
    for (g = 0; g < 8; g += 4)
        for (j = 0; j < 2; j++)
        {
            dts_real_t dr = re[g + j] - re[g + j + 2], di = im[g + j] - im[g + j + 2];
            re[g + j] += re[g + j + 2];
            im[g + j] += im[g + j + 2];
            re[g + j + 2] = j ? di : dr;
            im[g + j + 2] = j ? -dr : di;
        }
    for (g = 0; g < 8; g += 2)
    {
        dts_real_t dr = re[g] - re[g + 1], di = im[g] - im[g + 1];
        re[g] += re[g + 1];
        im[g] += im[g + 1];
        re[g + 1] = dr;
        im[g + 1] = di;
    }
    for (j = 0; j < 8; j++)
    {
        dts_real_t tr = re[bitrev[j]], ti = im[bitrev[j]];
        X[2 * j] = tr * qc[j] + ti * qs[j];
        X[15 - 2 * j] = tr * qs[j] - ti * qc[j];
    }
}
#endif

#ifndef DTS_STOCK_COMPAT
/* The selected filter's rows, copied on a filter change: read from flash
 * they cost XIP misses and evict the LFE table ("DTS QMF Synthesis"). */
static dts_real_t qmf_fir_ram[16][16][4];
static int qmf_fir_loaded;           /* filter + 1, 0 none */
#endif

/* Synthesizes one channel's subsubframe in place: samples[m * 32 + i] holds
 * subband i of step m on entry and output sample m * 32 + i on return.
 * History holds d[k] = v[k] - v[31-k] and s[k] = -v[k] - v[31-k] of stock's
 * values v; layout: current_architecture.md, "DTS QMF Synthesis". */
DTS_HOT
void dca_qmf_32_subbands (dca_state_t * state, int chans, dts_real_t * samples)
{
    int i, k;
    dts_real_t *Apair = DTS_SCRATCH, *Bpair = Apair + 16;
    dts_real_t *A = Bpair + 16, *B = A + 16;
#ifdef DTS_STOCK_COMPAT
    static const dts_real_t scale = R(1.4142135623730951 /* sqrt(2) */ * 32768.0);
    const dts_real_t *cos_mod = dca_cos_mod;
    const dts_real_t *prCoeff;
    int j, t;
#else
    dts_real_t *tmp = B + 16;
    const dts_real_t *fir;
#endif

    dts_real_t *subband_fir_hist = state->subband_fir_hist[chans];
    dts_real_t *subband_fir_hist2 = state->subband_fir_noidea[chans];

    int nSubIndex;
    int activity = state->qmf_activity[chans];
    DTS_PROF_LOCAL;

    /* Select filter: non-perfect or perfect reconstruction */
#ifdef DTS_STOCK_COMPAT
    prCoeff = state->multirate_inter ? fir_32bands_perfect : fir_32bands_nonperfect;
#else
    k = state->multirate_inter ? 1 : 0;
    if (k + 1 != qmf_fir_loaded)
    {
        const uint32_t *src = (const uint32_t *) dca_qmf_fir[k];
        uint32_t *dst = (uint32_t *) qmf_fir_ram;
        for (i = 0; i < (int) (sizeof (qmf_fir_ram) / 4); i++)
            dst[i] = src[i];
        qmf_fir_loaded = k + 1;
    }
    fir = qmf_fir_ram[0][0];
#endif

    /* Reconstructed channel sample index */
    for (nSubIndex=0; nSubIndex<8; nSubIndex++)
    {
        dts_real_t *io = samples + nSubIndex * 32;
        dts_real_t *newest, *h;
        unsigned base = state->fir_base[chans];

        /* One sample from each subband, inactive subbands zero (stock's
         * raXin), combined in pairs as the cosine modulation uses them */
#define RAXIN(n) ((n) < activity ? io[n] : R(0.0))
        for (i=0;i<16;i++)
        {
            Apair[i] = RAXIN(2*i) + RAXIN(2*i+1);
            Bpair[i] = i > 0 ? RAXIN(2*i) + RAXIN(2*i-1) : RAXIN(0);
        }
#undef RAXIN
        DTS_PROF_LAP (DTS_PROF_QMF_PAIR, 1);

#ifdef DTS_STOCK_COMPAT
        /* Stock's 16 x 16 cosine products (host proof build only) */
        for (j=0,k=0;k<16;k++)
        {
            A[k] = R(0.0);
            for (i=0;i<16;i++)
                A[k]+=Apair[i]*cos_mod[j++];
        }
        for (k=0;k<16;k++)
        {
            B[k] = R(0.0);
            for (i=0;i<16;i++)
                B[k]+=Bpair[i]*cos_mod[j++];
        }
#else
        /* A is a 16-point DCT-IV of Apair, B a 16-point DCT-III of Bpair */
        dca_dct4_16 (Apair, A, tmp, tmp + 8);
        dca_dct3_16 (Bpair);
        B = Bpair;
#endif
        DTS_PROF_LAP (DTS_PROF_QMF_DCT, 1);

        /* Physical block base is ring base & 1, slot base >> 1; output index
         * k's 8 d then 8 s values of a ring are contiguous at 16 k. */
        h = subband_fir_hist + (base & 1) * 256;
        newest = h + (base >> 1);
        for (k=0;k<16;k++)
        {
            dts_real_t sum = A[k] + B[k], diff = A[k] - B[k], v0, v1;
#ifdef DTS_STOCK_COMPAT
            v0 = cos_mod[512+k] * sum;
            v1 = cos_mod[528+k] * diff;
#else
            v0 = dca_qmf_c1[k] * sum;
            v1 = dca_qmf_c2[k] * diff;
#endif
            newest[16*k] = v0 - v1;
            newest[16*k+8] = -v0 - v1;
        }
        DTS_PROF_LAP (DTS_PROF_QMF_HIST, 1);

        /* Tap t (stock's block 2 t of the history) is slot (base/2 + t) & 7 of
         * this step's ring.  Stock's upper half starts each step at 0 and
         * becomes the next step's lower half. */
        for (i=0;i<16;i++, h+=16)
        {
            dts_real_t lo = subband_fir_hist2[i], lo2 = subband_fir_hist2[31-i];
            dts_real_t hi = R(0.0), hi2 = R(0.0);
#ifdef DTS_STOCK_COMPAT
            /* Stock's tap order */
            for (t=0;t<8;t++)
            {
                const dts_real_t *c = prCoeff + 64 * t;
                unsigned slot = ((base >> 1) + t) & 7;
                dts_real_t d = h[slot], s = h[8+slot];
                lo += c[i] * d;
                lo2 -= c[31-i] * d;
                hi += c[32+i] * s;
                hi2 += c[63-i] * s;
            }
            io[i] = lo / scale;
            io[31-i] = lo2 / scale;
#else
            /* Slot order: the table row for i holds taps 0-7 twice, as
             * (c[i], -c[31-i], c[32+i], c[63-i]), read from tap -base/2. */
            const dts_real_t *c = fir + 64 * i + 4 * (8 - (base >> 1));
#define TAP(n) do { dts_real_t d = h[n], s = h[8+n]; \
                lo += c[4*n] * d; lo2 += c[4*n+1] * d; \
                hi += c[4*n+2] * s; hi2 += c[4*n+3] * s; } while (0)
            TAP(0); TAP(1); TAP(2); TAP(3); TAP(4); TAP(5); TAP(6); TAP(7);
#undef TAP
            /* The output scale is folded into dca_qmf_c1/c2 */
            io[i] = lo;
            io[31-i] = lo2;
#endif
            subband_fir_hist2[i] = hi;
            subband_fir_hist2[31-i] = hi2;
        }

        /* Shift the history one block */
        state->fir_base[chans] = (base + 15) & 15;
        DTS_PROF_LAP (DTS_PROF_QMF_FIR, 1);
    }
    DTS_PROF_FLUSH_ALL ();
}

DTS_HOT
void dca_lfe_interpolation_fir (int nDecimationSelect, int nNumDeciSample,
                                const dts_real_t * samples_in,
                                dts_real_t * samples_out)
{
    /* samples_in: An array holding decimated samples.
     *   Samples in current subframe starts from samples_in[0],
     *   while samples_in[-1], samples_in[-2], ..., stores samples
     *   from last subframe as history.
     *
     * samples_out: An array holding interpolated samples
     */

    /* Stock divides by 2^23; multiplying by 2^-23 gives the same result */
    static const dts_real_t scale = R(1.0 / 8388608.0);
    int nDeciFactor, k, J;
    const dts_real_t *prCoeff;

    int NumFIRCoef = 512; /* Number of FIR coefficients */
    int nInterpIndex = 0; /* Index to the interpolated samples */
    int nDeciIndex;

    /* Select decimation filter */
    if (nDecimationSelect==1)
    {
        /* 128 decimation */
        nDeciFactor = 128;
        /* Pointer to the FIR coefficients array */
        prCoeff = lfe_fir_128;
    } else {
        /* 64 decimation */
        nDeciFactor = 64;
        prCoeff = lfe_fir_64;
    }

    /* Interpolation */
    for (nDeciIndex=0; nDeciIndex<nNumDeciSample; nDeciIndex++)
    {
        /* One decimated sample generates nDeciFactor interpolated ones */
        for (k=0; k<nDeciFactor; k++)
        {
            /* Clear accumulation */
            dts_real_t rTmp = R(0.0);

            /* Accumulate */
            for (J=0; J<NumFIRCoef/nDeciFactor; J++)
                rTmp += samples_in[nDeciIndex-J]*prCoeff[k+J*nDeciFactor];

            /* Save interpolated samples (stock adds a zero bias here; the
             * sum starts at +0, so it can never be -0 and the add is a no-op) */
            samples_out[nInterpIndex++] = rTmp * scale;
        }
    }
}
