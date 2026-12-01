/*
 * parse.c
 * Copyright (C) 2004 Gildas Bazin <gbazin@videolan.org>
 *
 * This file is part of libdca, a free DTS Coherent Acoustics stream decoder.
 * Modified for DSPi (2026-11-29): static state, packed side info, errors
 * instead of prints (DSYNC, block code, bitalloc, out-of-range fields), only
 * 512-sample frames whose channel count matches amode, no downmix, Huffman
 * codes decoded by generated lookup tables (huff_lut.h), subband samples decoded
 * into the caller's block rows, QMF and LFE synthesis moved to qmf.c,
 * dts_real_t arithmetic, scale factor adjustment by code book, joint
 * intensity reconstructed (stock behaviour kept under DTS_STOCK_COMPAT);
 * 2026-11-30: inverse ADPCM on a rolling register history.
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
#include <string.h>

#include "dca_internal.h"
#include "bitstream.h"
#include "../dts_prof.h"

#include "tables.h"
#include "huff_lut.h"
#include "tables_quantization.h"
#include "tables_adpcm.h"
#include "tables_vq.h"

#define R(x) ((dts_real_t)(x))

static const float adj_table[] = { 1.0, 1.1250, 1.2500, 1.4375 };

/* One Huffman code by table lookup (huff_lut.h): a peek per level, deeper
 * levels only for long codes; equals stock's table search on every code. */
DTS_HOT
static inline __attribute__((always_inline))
int InverseQ (dca_state_t * state, const uint16_t * lut)
{
    unsigned nb = lut[0], e = lut[1 + bitstream_peek (state, nb)];

    while (e & 0x8000)
    {
        bitstream_get (state, nb);
        nb = (e >> 12) & 7;
        e = lut[1 + (e & 0x0FFF) + bitstream_peek (state, nb)];
    }
    bitstream_get (state, (e >> 8) & 15);
    return (int)(e & 0xFF) - DCA_HUFF_BIAS;
}

/* Very compact version of the block code decoder that does not use table
 * look-up but is slightly slower */
DTS_HOT
static int decode_blockcode (int code, int levels, dts_real_t *values)
{
    int i;
    int offset = (levels - 1) >> 1;

    for (i = 0; i < 4; i++)
    {
        values[i * DCA_SUBBANDS] = (code % levels) - offset;
        code /= levels;
    }

    return code == 0 ? 0 : -1;
}

int dca_sync_form (const uint8_t * buf)
{
    /* 14 bits and little endian bitstream */
    if (buf[0] == 0xff && buf[1] == 0x1f &&
        buf[2] == 0x00 && buf[3] == 0xe8 &&
        (buf[4] & 0xf0) == 0xf0 && buf[5] == 0x07)
        return DCA_SYNC_14LE;

    /* 14 bits and big endian bitstream */
    if (buf[0] == 0x1f && buf[1] == 0xff &&
        buf[2] == 0xe8 && buf[3] == 0x00 &&
        buf[4] == 0x07 && (buf[5] & 0xf0) == 0xf0)
        return DCA_SYNC_14BE;

    /* 16 bits and little endian bitstream */
    if (buf[0] == 0xfe && buf[1] == 0x7f &&
        buf[2] == 0x01 && buf[3] == 0x80)
        return DCA_SYNC_16LE;

    /* 16 bits and big endian bitstream */
    if (buf[0] == 0x7f && buf[1] == 0xfe &&
        buf[2] == 0x80 && buf[3] == 0x01)
        return DCA_SYNC_16BE;

    return -1;
}

/* Big-endian bit reader over the header bytes in any packing, so frame
 * info needs no decoder state and no alignment. */
typedef struct {
    const uint8_t * buf;
    uint64_t acc;
    int nbits, word, form;
} hdr_reader_t;

static uint32_t hdr_get (hdr_reader_t * r, int n)
{
    while (r->nbits < n)
    {
        const uint8_t * p = r->buf + 2 * r->word++;
        uint32_t w = (r->form & 1) ? (p[0] << 8) | p[1] : (p[1] << 8) | p[0];
        if (r->form >= DCA_SYNC_16LE) { r->acc = (r->acc << 16) | w; r->nbits += 16; }
        else { r->acc = (r->acc << 14) | (w & 0x3FFF); r->nbits += 14; }
    }
    r->nbits -= n;
    return (uint32_t)(r->acc >> r->nbits) & (uint32_t)((1ull << n) - 1);
}

/* Header fields without touching decoder state.  Returns the stored frame
 * length (14-bit frames rounded up to whole words), or 0 (stock checks). */
int dca_header_info (const uint8_t * buf, dca_header_t * h)
{
    hdr_reader_t r = { buf, 0, 0, 0, dca_sync_form (buf) };

    if (r.form < 0)
        return 0;
    h->form = r.form;
    hdr_get (&r, 32);                           /* sync */
    hdr_get (&r, 7);                            /* type, deficit, crc */
    h->sample_blocks = hdr_get (&r, 7) + 1;
    h->frame_size = hdr_get (&r, 14) + 1;
    h->amode = hdr_get (&r, 6);
    h->sample_rate = dca_sample_rates[hdr_get (&r, 4)];
    h->bit_rate = dca_bit_rates[hdr_get (&r, 5)];
    hdr_get (&r, 10);                           /* mix .. aspf */
    h->lfe = hdr_get (&r, 2);

    if (h->sample_blocks < 6 || h->frame_size < 96 || !h->sample_rate)
        return 0;
    if (r.form < DCA_SYNC_16LE)
        return (h->frame_size * 8 + 13) / 14 * 2;
    return h->frame_size;
}

DTS_HOT_BLOCK
int dca_frame (dca_state_t * state, const uint8_t * buf)
{
    int i, j;
    int form = dca_sync_form (buf);

    if (form < 0)
        return -1;
    /* Bounded by the largest frame until the header gives the real size */
    if (dca_bitstream_init (state, buf, 16384, form >= DCA_SYNC_16LE,
                            form & 1))
        return -1;

    /* Sync code */
    bitstream_get (state, 32);

    /* Frame header */
    bitstream_get (state, 1);                   /* frame type */
    bitstream_get (state, 5);                   /* samples deficit */
    state->crc_present = bitstream_get (state, 1);
    state->sample_blocks = bitstream_get (state, 7) + 1;
    state->frame_size = bitstream_get (state, 14) + 1;
    state->amode = bitstream_get (state, 6);
    state->sample_rate = bitstream_get (state, 4);
    state->bit_rate = bitstream_get (state, 5);

    state->downmix = bitstream_get (state, 1);
    state->dynrange = bitstream_get (state, 1);
    state->timestamp = bitstream_get (state, 1);
    state->aux_data = bitstream_get (state, 1);
    bitstream_get (state, 1);                   /* hdcd */
    bitstream_get (state, 3);                   /* ext descr */
    bitstream_get (state, 1);                   /* ext coding */
    state->aspf = bitstream_get (state, 1);
    state->lfe = bitstream_get (state, 2);
    state->predictor_history = bitstream_get (state, 1);

    /* TODO: check CRC */
    if (state->crc_present) bitstream_get (state, 16);

    state->multirate_inter = bitstream_get (state, 1);
    state->version = bitstream_get (state, 4);
    bitstream_get (state, 2);                   /* copy history */
    bitstream_get (state, 3);                   /* source pcm resolution */
    state->front_sum = bitstream_get (state, 1);
    state->surround_sum = bitstream_get (state, 1);
    state->dialog_norm = bitstream_get (state, 4);

    /* Only 512-sample frames, a known rate and a layout taken as coded */
    if (state->sample_blocks != 16 || state->frame_size < 96 ||
        state->amode > 9 || !dca_sample_rates[state->sample_rate] ||
        state->lfe == 3)
        return -1;
    {
        int bytes = state->frame_size;
        if (!state->word_mode) bytes = (bytes * 8 + 13) / 14 * 2;
        state->buffer_end = (const uint32_t *)
            (((uintptr_t)buf + (uintptr_t)bytes + 4) & ~(uintptr_t)3);
    }

    /* Primary audio coding header */
    state->subframes = bitstream_get (state, 4) + 1;
    state->prim_channels = bitstream_get (state, 3) + 1;

    if (state->prim_channels != dca_channels[state->amode])
        return -1;

    for (i = 0; i < state->prim_channels; i++)
    {
        state->subband_activity[i] = bitstream_get (state, 5) + 2;
        if (state->subband_activity[i] > DCA_SUBBANDS)
            state->subband_activity[i] = DCA_SUBBANDS;
    }
    for (i = 0; i < state->prim_channels; i++)
    {
        state->vq_start_subband[i] = bitstream_get (state, 5) + 1;
        if (state->vq_start_subband[i] > DCA_SUBBANDS)
            state->vq_start_subband[i] = DCA_SUBBANDS;
    }
    for (i = 0; i < state->prim_channels; i++)
    {
        state->joint_intensity[i] = bitstream_get (state, 3);
        /* The source channel must be a coded one */
        if (state->joint_intensity[i] > state->prim_channels)
            return -1;
    }
    for (i = 0; i < state->prim_channels; i++)
    {
        int active = state->subband_activity[i];
#ifndef DTS_STOCK_COMPAT
        int src = state->joint_intensity[i] - 1;
        if (src >= 0 && state->subband_activity[src] > active)
            active = state->subband_activity[src];
#endif
        state->qmf_activity[i] = active;
    }
    for (i = 0; i < state->prim_channels; i++)
        state->transient_huffman[i] = bitstream_get (state, 2);
    for (i = 0; i < state->prim_channels; i++)
        state->scalefactor_huffman[i] = bitstream_get (state, 3);
    for (i = 0; i < state->prim_channels; i++)
    {
        state->bitalloc_huffman[i] = bitstream_get (state, 3);
        /* There might be a way not to trash the whole frame, but for
         * now we must bail out or we will buffer overflow later. */
        if (state->bitalloc_huffman[i] == 7)
            return -1;
    }

    /* Get codebooks quantization indexes (0 from abits 11, not stored) */
    for (i = 0; i < state->prim_channels; i++)
    {
        state->quant_index_huffman[i][0] = 0; /* Not transmitted */
        state->quant_index_huffman[i][1] = bitstream_get (state, 1);
    }
    for (j = 2; j < 6; j++)
        for (i = 0; i < state->prim_channels; i++)
            state->quant_index_huffman[i][j] = bitstream_get (state, 2);
    for (j = 6; j < 11; j++)
        for (i = 0; i < state->prim_channels; i++)
            state->quant_index_huffman[i][j] = bitstream_get (state, 3);

    /* Get scale factor adjustment (adj_table[0] is stock's default 1) */
    for (j = 0; j < 11; j++)
    {
        for (i = 0; i < state->prim_channels; i++)
            state->scalefactor_adj[i][j] = 0;
    }
    for (i = 0; i < state->prim_channels; i++)
    {
        if (state->quant_index_huffman[i][1] == 0)
        {
            /* Transmitted only if quant_index_huffman=0 (Huffman code used) */
            state->scalefactor_adj[i][1] = bitstream_get (state, 2);
        }
    }
    for (j = 2; j < 6; j++)
        for (i = 0; i < state->prim_channels; i++)
            if (state->quant_index_huffman[i][j] < 3)
            {
                /* Transmitted only if quant_index_huffman < 3 */
                state->scalefactor_adj[i][j] = bitstream_get (state, 2);
            }
    for (j = 6; j < 11; j++)
        for (i = 0; i < state->prim_channels; i++)
            if (state->quant_index_huffman[i][j] < 7)
            {
                /* Transmitted only if quant_index_huffman < 7 */
                state->scalefactor_adj[i][j] = bitstream_get (state, 2);
            }

    if (state->crc_present)
    {
        /* Audio header CRC check */
        bitstream_get (state, 16);
    }

    state->current_subframe = 0;
    state->current_subsubframe = 0;
    state->subsubframes_seen = 0;

    return state->overrun ? -1 : 0;
}

/* One scale factor: a Huffman delta, a 6- or 7-bit index, or (codebook 7)
 * the running value unchanged, as stock reads them. */
DTS_HOT_BLOCK
static void read_scale (dca_state_t * state, int sel, int * scale_sum)
{
    if (sel < 5)
    {
        /* huffman encoded */
        *scale_sum += InverseQ (state, scales_129_t[sel]);
    }
    else if (sel == 5)
    {
        *scale_sum = bitstream_get (state, 6);
    }
    else if (sel == 6)
    {
        *scale_sum = bitstream_get (state, 7);
    }
}

DTS_HOT_BLOCK
static int dca_subframe_header (dca_state_t * state)
{
    /* Primary audio coding side information */
    int j, k, v;
    uint8_t joint_huff[DCA_PRIM_CHANNELS_MAX] = { 0 };

    /* Subsubframe count */
    state->subsubframes = bitstream_get (state, 2) + 1;
    state->subsubframes_seen += state->subsubframes;
    if (state->subsubframes_seen > state->sample_blocks / 8)
        return -1;

    /* Partial subsubframe sample count */
    bitstream_get (state, 3);

    /* Get prediction mode for each subband */
    for (j = 0; j < state->prim_channels; j++)
    {
        for (k = 0; k < state->subband_activity[j]; k++)
            state->prediction_vq[j][k] =
                bitstream_get (state, 1) ? DCA_PRED_ON : 0;
    }

    /* Get prediction codebook */
    for (j = 0; j < state->prim_channels; j++)
    {
        for (k = 0; k < state->subband_activity[j]; k++)
        {
            if (state->prediction_vq[j][k])
            {
                /* (Prediction coefficient VQ address) */
                state->prediction_vq[j][k] =
                    DCA_PRED_ON | bitstream_get (state, 12);
            }
        }
    }

    /* Bit allocation index */
    for (j = 0; j < state->prim_channels; j++)
    {
        for (k = 0; k < state->vq_start_subband[j]; k++)
        {
            if (state->bitalloc_huffman[j] == 6)
                v = bitstream_get (state, 5);
            else if (state->bitalloc_huffman[j] == 5)
                v = bitstream_get (state, 4);
            else
                v = InverseQ (state, bitalloc_12_t[state->bitalloc_huffman[j]]);

            if (v > 26)
                return -1;
            state->bitalloc[j][k] = v;
        }
    }

    /* Transition mode */
    for (j = 0; j < state->prim_channels; j++)
    {
        for (k = 0; k < state->subband_activity[j]; k++)
        {
            v = 0;
            if (state->subsubframes > 1 &&
                k < state->vq_start_subband[j] &&
                state->bitalloc[j][k] > 0)
            {
                /* tmode cannot overflow since transient_huffman[j] < 4 */
                v = InverseQ (state, tmode_t[state->transient_huffman[j]]);
            }
            state->transition_mode[j][k] = v;
        }
    }

    /* Scale factors */
    for (j = 0; j < state->prim_channels; j++)
    {
        int base, limit;
        int scale_sum;

        for (k = 0; k < state->subband_activity[j]; k++)
        {
            state->scale_factor[j][k][0] = 0;
            state->scale_factor[j][k][1] = 0;
        }

        if (state->scalefactor_huffman[j] == 6)
        {
            base = DCA_SF_QUANT7_BASE;
            limit = 128;
        }
        else
        {
            base = DCA_SF_QUANT6_BASE;
            limit = 64;
        }

        /* When huffman coded, only the difference is encoded */
        scale_sum = 0;

        for (k = 0; k < state->subband_activity[j]; k++)
        {
            if (k >= state->vq_start_subband[j] || state->bitalloc[j][k] > 0)
            {
                read_scale (state, state->scalefactor_huffman[j], &scale_sum);
                if (scale_sum < 0 || scale_sum >= limit)
                    return -1;
                state->scale_factor[j][k][0] = base + scale_sum;
            }

            if (k < state->vq_start_subband[j] && state->transition_mode[j][k])
            {
                /* Get second scale factor */
                read_scale (state, state->scalefactor_huffman[j], &scale_sum);
                if (scale_sum < 0 || scale_sum >= limit)
                    return -1;
                state->scale_factor[j][k][1] = base + scale_sum;
            }
        }
    }

    /* Joint subband scale factor codebook select */
    for (j = 0; j < state->prim_channels; j++)
    {
        /* Transmitted only if joint subband coding enabled */
        if (state->joint_intensity[j] > 0)
            joint_huff[j] = bitstream_get (state, 3);
    }

    /* Scale factors for joint subband coding (stock reads past them) */
    for (j = 0; j < state->prim_channels; j++)
    {
        if (state->joint_intensity[j] > 0)
        {
            int source_channel = state->joint_intensity[j] - 1;

            for (k = state->subband_activity[j];
                 k < state->subband_activity[source_channel]; k++)
            {
                int scale = 0;
                read_scale (state, joint_huff[j], &scale);
#ifndef DTS_STOCK_COMPAT
                /* Absolute index, biased by 64 (annex D.3 has 129 entries) */
                if (scale + 64 < 0 || scale + 64 > 128)
                    return -1;
                state->joint_scale[j][k] = scale + 64;
#endif
            }
        }
    }

    /* Stereo downmix coefficients */
    if (state->prim_channels > 2 && state->downmix)
    {
        for (j = 0; j < state->prim_channels; j++)
        {
            bitstream_get (state, 7);
            bitstream_get (state, 7);
        }
    }

    /* Dynamic range coefficient (libdca does not apply it) */
    if (state->dynrange) bitstream_get (state, 8);

    /* Side information CRC check word */
    if (state->crc_present)
    {
        bitstream_get (state, 16);
    }

    /*
     * Primary audio data arrays
     */

    /* VQ encoded high frequency subbands */
    for (j = 0; j < state->prim_channels; j++)
    {
        for (k = state->vq_start_subband[j];
             k < state->subband_activity[j]; k++)
        {
            /* 1 vector -> 32 samples */
            state->high_freq_vq[j][k] = bitstream_get (state, 10);
        }
    }

    /* Low frequency effect data */
    if (state->lfe)
    {
        /* LFE samples */
        int lfe_samples = 2 * state->lfe * state->subsubframes;
        dts_real_t lfe_scale;
        dts_real_t * cur = state->lfe_data + DCA_LFE_HIST;

        for (j = 0; j < lfe_samples; j++)
        {
            /* Signed 8 bits int */
            cur[j] = (signed int)(signed char)bitstream_get (state, 8);
        }

        /* Scale factor index */
        v = bitstream_get (state, 8);
        if (v >= 128)
            return -1;

        /* Quantization step size * scale factor */
        lfe_scale = R(0.035) *
            scale_factor_quant[DCA_SF_QUANT7_BASE + v];

        for (j = 0; j < lfe_samples; j++)
            cur[j] *= lfe_scale;
    }

    return 0;
}

/* Decodes one subsubframe into rows[channel][m * 32 + subband] (sample
 * major, so the QMF can synthesize each 32-sample step in place). */
DTS_HOT __attribute__((noinline))
static int dca_subsubframe (dca_state_t * state, dts_real_t (*rows)[256])
{
    int k, l;
    int subsubframe = state->current_subsubframe;

    const dts_real_t *quant_step_table;
    DTS_PROF_LOCAL;

    /*
     * Audio data
     */

    /* Select quantization step size table */
    if (state->bit_rate == 0x1f)
        quant_step_table = lossless_quant_d;
    else
        quant_step_table = lossy_quant_d;

    for (k = 0; k < state->prim_channels; k++)
    {
        dts_real_t * samples = rows[k];

        for (l = 0; l < state->vq_start_subband[k] ; l++)
        {
            int m;
            dts_real_t * s = samples + l;

            /* Select the mid-tread linear quantizer */
            int abits = state->bitalloc[k][l];

            dts_real_t quant_step_size = quant_step_table[abits];
            dts_real_t rscale;

            /*
             * Determine quantization index code book and its type
             */

            /* Select quantization index code book */
            int sel = abits < DCA_QIH_MAX ?
                state->quant_index_huffman[k][abits] : 0;

            /*
             * Extract bits from the bit stream
             */
            if (abits == 0)
            {
                /* No bits allocated */
                for (m=0; m<8; m++)
                    s[m * DCA_SUBBANDS] = 0;
                DTS_PROF_LAP (DTS_PROF_EXT_ZERO, 1);
            }
            else if (abits < 11 && bitalloc_select_t[abits][sel])
            {
                /* Huffman code */
                const uint16_t * huff = bitalloc_select_t[abits][sel];
                for (m=0; m<8; m++)
                    s[m * DCA_SUBBANDS] = InverseQ (state, huff);
                DTS_PROF_LAP (DTS_PROF_EXT_HUFF, 1);
            }
            else if (abits > 7)
            {
                /* No further encoding */
                for (m=0; m<8; m++)
                {
                    /* Extract (signed) quantization index */
                    int q_index = bitstream_get (state, abits - 3);
                    if( q_index & (1 << (abits - 4)) )
                    {
                        q_index = (1 << (abits - 3)) - q_index;
                        q_index = -q_index;
                    }
                    s[m * DCA_SUBBANDS] = q_index;
                }
                DTS_PROF_LAP (DTS_PROF_EXT_RAW, 1);
            }
            else
            {
                /* Block code */
                static const uint8_t bc_size[8] = { 0, 7, 10, 12, 13, 15, 17, 19 };
                static const uint8_t bc_levels[8] = { 0, 3, 5, 7, 9, 13, 17, 25 };
                int size = bc_size[abits], levels = bc_levels[abits];

                if (decode_blockcode (bitstream_get (state, size), levels, s) ||
                    decode_blockcode (bitstream_get (state, size), levels,
                                      s + 4 * DCA_SUBBANDS))
                    return -1;
                DTS_PROF_LAP (DTS_PROF_EXT_BLOCK, 1);
            }

            /*
             * Account for quantization step and scale factor
             */

            /* Deal with transients */
            if (state->transition_mode[k][l] &&
                subsubframe >= state->transition_mode[k][l])
                rscale = quant_step_size *
                    scale_factor_quant[state->scale_factor[k][l][1]];
            else
                rscale = quant_step_size *
                    scale_factor_quant[state->scale_factor[k][l][0]];

            /* Adjustment of the code book in use (ETSI TS 102 114 5.4.3 ADJ;
             * stock and the spec's pseudo-code index it by SEL instead) */
#ifdef DTS_STOCK_COMPAT
            rscale *= adj_table[state->scalefactor_adj[k][sel]];
#else
            rscale *= adj_table[abits < DCA_QIH_MAX ?
                                state->scalefactor_adj[k][abits] : 0];
#endif
            for (m=0; m<8; m++) s[m * DCA_SUBBANDS] *= rscale;
            DTS_PROF_LAP (DTS_PROF_DEQUANT, 1);

            /*
             * Inverse ADPCM if in prediction mode
             */
            if (state->prediction_vq[k][l] & DCA_PRED_ON)
            {
                /* Each term is (c * x) * 2^-13, which rounds exactly as stock's
                 * (c * x) / 8192.  Pre-scaling c would not once c * x overflows
                 * or the result is subnormal. */
                static const dts_real_t q13 = R(1.0 / 8192.0);
                const int16_t * vb =
                    adpcm_vb[state->prediction_vq[k][l] & 0x0FFF];
                const dts_real_t * hist = state->subband_samples_hist[k][l];
                dts_real_t c1 = vb[0], c2 = vb[1], c3 = vb[2], c4 = vb[3];
                dts_real_t x1, x2, x3, x4;          /* s[m-1] .. s[m-4] */

                if (state->predictor_history)
                {
                    x4 = hist[0]; x3 = hist[1]; x2 = hist[2]; x1 = hist[3];
                    m = 0;
                }
                else
                {
                    /* Taps before the block are skipped, as stock does:
                     * adding a zero term would turn a -0 sample into +0. */
                    x4 = s[0];
                    x3 = s[DCA_SUBBANDS] + c1 * x4 * q13;
                    x2 = s[2 * DCA_SUBBANDS] + c1 * x3 * q13 + c2 * x4 * q13;
                    x1 = s[3 * DCA_SUBBANDS] + c1 * x2 * q13 + c2 * x3 * q13
                         + c3 * x4 * q13;
                    s[DCA_SUBBANDS] = x3;
                    s[2 * DCA_SUBBANDS] = x2;
                    s[3 * DCA_SUBBANDS] = x1;
                    m = 4;
                }
                for (; m < 8; m++)
                {
                    dts_real_t v = s[m * DCA_SUBBANDS] + c1 * x1 * q13
                                   + c2 * x2 * q13 + c3 * x3 * q13 + c4 * x4 * q13;
                    s[m * DCA_SUBBANDS] = v;
                    x4 = x3; x3 = x2; x2 = x1; x1 = v;
                }
                DTS_PROF_LAP (DTS_PROF_ADPCM, 1);
            }
        }

        /*
         * Decode VQ encoded high frequencies
         */
        for (l = state->vq_start_subband[k];
             l < state->subband_activity[k]; l++)
        {
            /* 1 vector -> 32 samples but we only need the 8 samples
             * for this subsubframe. */
            int m;
            const int8_t * vq = high_freq_vq[state->high_freq_vq[k][l]] +
                subsubframe * 8;

            for (m=0; m<8; m++)
            {
                samples[m * DCA_SUBBANDS + l] =
                    vq[m] * (dts_real_t)scale_factor_quant[
                        state->scale_factor[k][l][0]] / R(16.0);
            }
        }
        DTS_PROF_LAP (DTS_PROF_VQ, state->subband_activity[k] > state->vq_start_subband[k] ?
                      state->subband_activity[k] - state->vq_start_subband[k] : 0);
    }

    /* Check for DSYNC after subsubframe */
    if (state->aspf || subsubframe == state->subsubframes - 1)
    {
        if (0xFFFF != bitstream_get (state, 16))
            return -1;
    }
    if (state->overrun)
        return -1;
    DTS_PROF_LAP (DTS_PROF_DSYNC, 0);

#ifndef DTS_STOCK_COMPAT
    /* Joint intensity (annex C.3.4): scaled copies of the source channel's
     * subbands, made while every row still holds subband samples */
    for (k = 0; k < state->prim_channels; k++)
    {
        int src = state->joint_intensity[k] - 1;

        for (l = state->subband_activity[k];
             src >= 0 && l < state->subband_activity[src]; l++)
        {
            dts_real_t js = joint_scale_table[state->joint_scale[k][l]];
            int m;
            for (m = 0; m < 8; m++)
                rows[k][m * DCA_SUBBANDS + l] = js * rows[src][m * DCA_SUBBANDS + l];
            DTS_PROF_LAP (DTS_PROF_JOINT, 1);
        }
    }
#endif
    DTS_PROF_LAP (DTS_PROF_JOINT, 0);

    /* Backup predictor history for adpcm */
    for (k = 0; k < state->prim_channels; k++)
    {
        for (l = 0; l < state->vq_start_subband[k] ; l++)
        {
            int m;
            for (m = 0; m < 4; m++)
                state->subband_samples_hist[k][l][m] =
                    rows[k][(4 + m) * DCA_SUBBANDS + l];
        }
    }
    DTS_PROF_LAP (DTS_PROF_PRED_HIST, 0);

    /* 32 subbands QMF (timed inside) */
    for (k = 0; k < state->prim_channels; k++)
        dca_qmf_32_subbands (state, k, rows[k]);
    DTS_PROF_MARK ();

    /* Generate LFE samples for this subsubframe FIXME!!! */
    if (state->lfe)
    {
        dca_lfe_interpolation_fir (state, state->lfe, 2 * state->lfe,
                                   state->lfe_data + DCA_LFE_HIST +
                                   2 * state->lfe * subsubframe,
                                   rows[state->prim_channels]);
        /* Outputs 20bits pcm samples */
        DTS_PROF_LAP (DTS_PROF_LFE, 1);
    }
    DTS_PROF_FLUSH_ALL ();

    return 0;
}

DTS_HOT_BLOCK
static int dca_subframe_footer (dca_state_t * state)
{
    int aux_data_count = 0, i;
    int lfe_samples;

    /*
     * Unpack optional information
     */

    /* Time code stamp */
    if (state->timestamp) bitstream_get (state, 32);

    /* Auxiliary data byte count */
    if (state->aux_data) aux_data_count = bitstream_get (state, 6);

    /* Auxiliary data bytes */
    for(i = 0; i < aux_data_count; i++)
        bitstream_get (state, 8);

    /* Optional CRC check bytes */
    if (state->crc_present && (state->downmix || state->dynrange))
        bitstream_get (state, 16);

    /* Backup LFE samples history: the newest DCA_LFE_HIST samples */
    lfe_samples = 2 * state->lfe * state->subsubframes;
    memmove (state->lfe_data, state->lfe_data + lfe_samples,
             DCA_LFE_HIST * sizeof (dts_real_t));

    return 0;
}

DTS_HOT_BLOCK
int dca_block (dca_state_t * state, dts_real_t (*rows)[256])
{
    /* Sanity check */
    if (state->current_subframe >= state->subframes)
        return -1;

    if (!state->current_subsubframe)
    {
        /* Read subframe header */
        DTS_PROF_T (t_hdr);
        if (dca_subframe_header (state)) return -1;
        DTS_PROF_ADD (DTS_PROF_SUBFRAME_HDR, t_hdr, 1);
    }

    /* Read subsubframe */
    if (dca_subsubframe (state, rows)) return -1;

    /* Update state */
    state->current_subsubframe++;
    if (state->current_subsubframe >= state->subsubframes)
    {
        state->current_subsubframe = 0;
        state->current_subframe++;
    }
    if (state->current_subframe >= state->subframes)
    {
        /* Read subframe footer */
        DTS_PROF_T (t_ftr);
        if (dca_subframe_footer (state)) return -1;
        DTS_PROF_ADD (DTS_PROF_SUBFRAME_FTR, t_ftr, 1);
    }

    return 0;
}
