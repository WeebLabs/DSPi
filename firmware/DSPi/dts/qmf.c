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
 * DCT-III; 2026-12-01: QMF and LFE filters copied into the decoder state,
 * LFE taps stored per output phase, straight-line 16-point DCT-IV,
 * branch-free subband pairing.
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
 * Straight-line, so the twiddles fold to constants; x and X may alias. */
/* Pre-rotation of input pair j into bin j */
#define DCT4_PRE(j) do { dts_real_t a_ = x[2 * (j)], b_ = x[15 - 2 * (j)]; \
        re[j] = a_ * dca_dct4_pre[j] + b_ * dca_dct4_pre[8 + (j)]; \
        im[j] = b_ * dca_dct4_pre[j] - a_ * dca_dct4_pre[8 + (j)]; } while (0)
/* Radix-2 butterfly of p and q: sum to p, difference to q */
#define DCT4_BFLY(p, q) do { dts_real_t dr_ = re[p] - re[q], di_ = im[p] - im[q]; \
        re[p] += re[q]; im[p] += im[q]; re[q] = dr_; im[q] = di_; } while (0)
/* Post-rotation of bit-reversed bin b into output pair j */
#define DCT4_POST(j, b) do { dts_real_t tr_ = re[b], ti_ = im[b]; \
        X[2 * (j)] = tr_ * dca_dct4_post[j] + ti_ * dca_dct4_post[8 + (j)]; \
        X[15 - 2 * (j)] = tr_ * dca_dct4_post[8 + (j)] - ti_ * dca_dct4_post[j]; } while (0)

DTS_HOT
void dca_dct4_16 (const dts_real_t * x, dts_real_t * X)
{
    const dts_real_t r = R(0.70710678118654752440);
    dts_real_t re[8], im[8], t;

    DCT4_PRE (0); DCT4_PRE (1); DCT4_PRE (2); DCT4_PRE (3);
    DCT4_PRE (4); DCT4_PRE (5); DCT4_PRE (6); DCT4_PRE (7);
    /* Radix-2 decimation in frequency; the output lands bit-reversed.  The
     * first stage's twiddles are 1, (1 - i) r, -i and (-1 - i) r. */
    DCT4_BFLY (0, 4); DCT4_BFLY (1, 5); DCT4_BFLY (2, 6); DCT4_BFLY (3, 7);
    t = re[5]; re[5] = (t + im[5]) * r; im[5] = (im[5] - t) * r;
    t = re[6]; re[6] = im[6]; im[6] = -t;
    t = re[7]; re[7] = (im[7] - t) * r; im[7] = -(t + im[7]) * r;
    /* Second stage: twiddles 1 and -i */
    DCT4_BFLY (0, 2); DCT4_BFLY (4, 6);
    DCT4_BFLY (1, 3); DCT4_BFLY (5, 7);
    t = re[3]; re[3] = im[3]; im[3] = -t;
    t = re[7]; re[7] = im[7]; im[7] = -t;
    DCT4_BFLY (0, 1); DCT4_BFLY (2, 3); DCT4_BFLY (4, 5); DCT4_BFLY (6, 7);
    DCT4_POST (0, 0); DCT4_POST (1, 4); DCT4_POST (2, 2); DCT4_POST (3, 6);
    DCT4_POST (4, 1); DCT4_POST (5, 5); DCT4_POST (6, 3); DCT4_POST (7, 7);
}
#undef DCT4_PRE
#undef DCT4_BFLY
#undef DCT4_POST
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
    /* Rows read from flash cost XIP misses ("DTS QMF Synthesis") */
    k = state->multirate_inter ? 1 : 0;
    if (k + 1 != state->qmf_fir_loaded)
    {
        const uint32_t *src = (const uint32_t *) dca_qmf_fir[k];
        uint32_t *dst = (uint32_t *) state->qmf_fir_ram;
        for (i = 0; i < (int) (sizeof (state->qmf_fir_ram) / 4); i++)
            dst[i] = src[i];
        state->qmf_fir_loaded = k + 1;
    }
    fir = state->qmf_fir_ram[0][0];
#endif

    /* Reconstructed channel sample index */
    for (nSubIndex=0; nSubIndex<8; nSubIndex++)
    {
        dts_real_t *io = samples + nSubIndex * 32;
        dts_real_t *newest, *h;
        unsigned base = state->fir_base[chans];

        /* One sample from each subband, inactive subbands +0 (stock's
         * raXin), combined in pairs as the cosine modulation uses them.
         * Zeroing io in place is safe: nothing reads it before the FIR
         * overwrites all of it. */
        for (i=activity;i<32;i++)
            io[i] = R(0.0);
        {
            dts_real_t odd = io[1];
            Apair[0] = io[0] + odd;
            Bpair[0] = io[0];
            for (i=1;i<16;i++)
            {
                dts_real_t even = io[2*i];
                Bpair[i] = even + odd;
                odd = io[2*i+1];
                Apair[i] = even + odd;
            }
        }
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
        dca_dct4_16 (Apair, A);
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

/* Stock's coefficient k + J * factor stored at k * taps + J, so one output's
 * taps are contiguous.  Runs once per decoder start or filter change, so it
 * stays in flash. */
__attribute__((noinline))
static void lfe_fir_load (dca_state_t * state, int sel)
{
    const dts_real_t *src = sel == 1 ? lfe_fir_128 : lfe_fir_64;
    int taps = sel == 1 ? 4 : 8, factor = 512 / taps, j, k;

    for (j = 0; j < taps; j++)
        for (k = 0; k < factor; k++)
            state->lfe_fir_ram[k * taps + j] = *src++;
    state->lfe_fir_loaded = sel;
}

DTS_HOT
void dca_lfe_interpolation_fir (dca_state_t * state,
                                int nDecimationSelect, int nNumDeciSample,
                                const dts_real_t * samples_in,
                                dts_real_t * samples_out)
{
    /* samples_in[0] is the first decimated sample of this call and
     * samples_in[-1] back to [-7] the history before it; 1 selects 128x
     * interpolation, anything else 64x. */

    /* Stock divides by 2^23; multiplying by 2^-23 gives the same result */
    static const dts_real_t scale = R(1.0 / 8388608.0);
    int sel = nDecimationSelect == 1 ? 1 : 2;
    int n, k, j;

    if (state->lfe_fir_loaded != sel)
        lfe_fir_load (state, sel);

    /* Each sum keeps stock's tap order and its initial +0, which turns an
     * all -0 product sum into +0. */
    for (n = 0; n < nNumDeciSample; n++)
    {
        const dts_real_t *x = samples_in + n, *c = state->lfe_fir_ram;
        if (sel == 1)
        {
            /* 128x, 4 taps: rare, so kept compact */
            for (k = 0; k < 128; k++, c += 4)
            {
                dts_real_t t = R(0.0);
                for (j = 0; j < 4; j++)
                    t += x[-j] * c[j];
                *samples_out++ = t * scale;
            }
        }
        else
        {
            /* 64x, 8 taps: the inputs stay in registers for all 64 outputs */
            dts_real_t x0 = x[0], x1 = x[-1], x2 = x[-2], x3 = x[-3];
            dts_real_t x4 = x[-4], x5 = x[-5], x6 = x[-6], x7 = x[-7];
            for (k = 0; k < 64; k++, c += 8)
            {
                dts_real_t t = R(0.0) + x0 * c[0];
                t += x1 * c[1]; t += x2 * c[2]; t += x3 * c[3];
                t += x4 * c[4]; t += x5 * c[5]; t += x6 * c[6]; t += x7 * c[7];
                *samples_out++ = t * scale;
            }
        }
    }
}
#undef LFE_PHASES
