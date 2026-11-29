/*
 * qmf.c
 * Copyright (C) 2004 Gildas Bazin <gbazin@videolan.org>
 *
 * This file is part of libdca, a free DTS Coherent Acoustics stream decoder.
 * Modified for DSPi (2026-11-29): qmf_32_subbands and lfe_interpolation_fir
 * split out of parse.c; const generated cosine table, in-place synthesis
 * through the shared decode_scratch, rotating history instead of the
 * 480-value shift, dts_real_t arithmetic.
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

#define R(x) ((dts_real_t)(x))

#include "tables_fir.h"
#include "cosmod_tables.h"

/* QMF working arrays; the AC-3 IMDCT uses the same buffer (decode_block.h).
 * Weak, as in imdct.c, so either decoder links alone. */
__attribute__((weak)) DecodeScratch decode_scratch;
#ifdef DTS_REAL_DOUBLE
#define DTS_SCRATCH (decode_scratch.d)
#else
#define DTS_SCRATCH (decode_scratch.f)
#endif

/* Synthesizes one channel's subsubframe in place: samples[m * 32 + i] holds
 * subband i of step m on entry and output sample m * 32 + i on return. */
DTS_HOT
void dca_qmf_32_subbands (dca_state_t * state, int chans, dts_real_t * samples)
{
    static const dts_real_t scale = R(1.4142135623730951 /* sqrt(2) */ * 32768.0);
    const dts_real_t *prCoeff;
    const dts_real_t *cos_mod = dca_cos_mod;
    int i, j, k, t;
    /* Scratch: the subband pair sums stock forms inside its A and B loops
     * (formed once here, same values), A and B (then SUM and DIFF in place) */
    dts_real_t *Apair = DTS_SCRATCH, *Bpair = Apair + 16;
    dts_real_t *A = Bpair + 16, *B = A + 16;
    /* subband_fir_noidea[32..63] of stock: zero at every step start, so it
     * needs no state and lives in the scratch */
    dts_real_t *hist2_hi = B + 16;

    dts_real_t *subband_fir_hist = state->subband_fir_hist[chans];
    dts_real_t *subband_fir_hist2 = state->subband_fir_noidea[chans];

    int NumSubband = 32, nSubIndex;
    int activity = state->qmf_activity[chans];

    /* Select filter */
    if (!state->multirate_inter) /* Non-perfect reconstruction */
        prCoeff = fir_32bands_nonperfect;
    else /* Perfect reconstruction */
        prCoeff = fir_32bands_perfect;

    /* Reconstructed channel sample index */
    for (nSubIndex=0; nSubIndex<8; nSubIndex++)
    {
        dts_real_t *io = samples + nSubIndex * 32;
        const dts_real_t *blk[8];
        dts_real_t *newest;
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

        /* Multiply by cosine modulation coefficients and
         * create temporary arrays SUM and DIFF */
        for (j=0,k=0;k<16;k++)
        {
            A[k] = R(0.0);
            for (i=0;i<16;i++)
                A[k]+=Apair[i]*cos_mod[j++];
        }

        for (k=0;k<16;k++)
        {
            dts_real_t a, b;
            B[k] = R(0.0);
            for (i=0;i<16;i++)
                B[k]+=Bpair[i]*cos_mod[j++];
            a = A[k];
            b = B[k];
            A[k]=a+b;           /* SUM */
            B[k]=a-b;           /* DIFF */
        }

        for (i=0;i<NumSubband;i++)
            hist2_hi[i] = R(0.0);

        /* Store history: logical block 0 */
        newest = subband_fir_hist + base * 32;
        for (k=0;k<16;k++)
            newest[k]=cos_mod[j++]*A[k];
        for (k=0;k<16;k++)
            newest[32-k-1]=cos_mod[j++]*B[k];

        /* Logical index 64 t + n is block 2 t, offset n (n < 32) */
        for (t=0;t<8;t++)
            blk[t] = subband_fir_hist + ((base + 2 * t) & 15) * 32;

        /* Multiply by filter coefficients */
        for (k=31,i=0;i<32;i++,k--)
            for (t=0;t<8;t++)
                subband_fir_hist2[i] += prCoeff[i+64*t]*
                   (blk[t][i] - blk[t][k]);
        for (k=31,i=0;i<32;i++,k--)
            for (t=0;t<8;t++)
                hist2_hi[i] += prCoeff[32+i+64*t]*
                    (-blk[t][i] - blk[t][k]);

        /* Create 32 PCM output samples */
        for (i=0;i<32;i++)
            io[i] = subband_fir_hist2[i] / scale;

        /* Update working arrays: shift the history one block */
        state->fir_base[chans] = (base + 15) & 15;
        for (i=0;i<NumSubband;i++)
            subband_fir_hist2[i] = hist2_hi[i];
    }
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

    static const dts_real_t scale = R(8388608.0);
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
            samples_out[nInterpIndex++] = rTmp / scale;
        }
    }
}
