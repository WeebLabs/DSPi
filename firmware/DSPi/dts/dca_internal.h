/*
 * dca_internal.h
 * Copyright (C) 2004 Gildas Bazin <gbazin@videolan.org>
 * Copyright (C) 2000-2003 Michel Lespinasse <walken@zoy.org>
 * Copyright (C) 1999-2000 Aaron Holtzman <aholtzma@ess.engr.uvic.ca>
 *
 * This file is part of libdca, a free DTS Coherent Acoustics stream decoder.
 * Modified for DSPi (2026-11-29): static state with side info packed to
 * bytes, dts_real_t (float, or double on the host) instead of double, QMF
 * history as a rotating block ring, ADPCM history behind a caller pointer,
 * bounded bit reader, DTS_HOT placement macros, no downmix or output level.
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

#ifndef DCA_INTERNAL_H
#define DCA_INTERNAL_H

#include <stdint.h>

/* Host builds may define DTS_REAL_DOUBLE to prove the port bit-exact against
 * stock libdca (which computes in double); the device builds float. */
#ifdef DTS_REAL_DOUBLE
typedef double dts_real_t;
#else
typedef float dts_real_t;
#endif

/* Hot-path placement.  DSPI_DTS_RAM_HOT >= 1 pins the kernels (bit reader,
 * Huffman decode, subband sample unpack, QMF and LFE synthesis) in RAM; >= 2
 * also pins the frame and subframe header parsers. */
#ifndef DTS_HOT
#if defined(DSPI_DTS_RAM_HOT) && DSPI_DTS_RAM_HOT >= 1
#define DTS_HOT __attribute__((section(".time_critical.dts")))
#else
#define DTS_HOT
#endif
#endif
#ifndef DTS_HOT_BLOCK
#if defined(DSPI_DTS_RAM_HOT) && DSPI_DTS_RAM_HOT >= 2
#define DTS_HOT_BLOCK __attribute__((section(".time_critical.dts")))
#else
#define DTS_HOT_BLOCK
#endif
#endif

#define DCA_SUBFRAMES_MAX (16)
#define DCA_PRIM_CHANNELS_MAX (5)
#define DCA_SUBBANDS (32)
#define DCA_QIH_MAX (11)            /* quant_index_huffman is 0 from abits 11 */
#define DCA_SUBSUBFRAMES_FRAME (2)  /* a 512-sample frame holds two */
#define DCA_LFE_HIST (8)            /* deepest LFE FIR look-back is 7 samples */
#define DCA_LFE_CUR (16)
#define DCA_PRED_ON 0x8000          /* prediction_vq flag: ADPCM in use */

#define DCA_SYNC_14LE 0
#define DCA_SYNC_14BE 1
#define DCA_SYNC_16LE 2
#define DCA_SYNC_16BE 3

typedef struct dca_state_s {
    /* Frame header (stock field names, packed) */
    uint8_t crc_present;
    uint8_t sample_blocks;
    uint8_t amode;
    uint8_t sample_rate;            /* table index */
    uint8_t bit_rate;               /* table index, 0x1f = lossless */
    uint8_t downmix;
    uint8_t dynrange;
    uint8_t timestamp;
    uint8_t aux_data;
    uint8_t aspf;
    uint8_t lfe;
    uint8_t predictor_history;
    uint8_t multirate_inter;
    uint8_t version;
    uint8_t dialog_norm;
    uint8_t front_sum;              /* SUMF */
    uint8_t surround_sum;           /* SUMS */
    uint16_t frame_size;            /* as coded (14-bit packing not applied) */

    /* Primary audio coding header */
    uint8_t subframes;
    uint8_t prim_channels;
    uint8_t subband_activity[DCA_PRIM_CHANNELS_MAX];
    uint8_t vq_start_subband[DCA_PRIM_CHANNELS_MAX];
    uint8_t joint_intensity[DCA_PRIM_CHANNELS_MAX];
    uint8_t transient_huffman[DCA_PRIM_CHANNELS_MAX];
    uint8_t scalefactor_huffman[DCA_PRIM_CHANNELS_MAX];
    uint8_t bitalloc_huffman[DCA_PRIM_CHANNELS_MAX];
    uint8_t quant_index_huffman[DCA_PRIM_CHANNELS_MAX][DCA_QIH_MAX];
    uint8_t scalefactor_adj[DCA_PRIM_CHANNELS_MAX][DCA_QIH_MAX]; /* adj_table index */

    /* Primary audio coding side information */
    uint8_t subsubframes;
    uint8_t subsubframes_seen;      /* this frame, bounded by sample_blocks */
    uint16_t prediction_vq[DCA_PRIM_CHANNELS_MAX][DCA_SUBBANDS]; /* | DCA_PRED_ON */
    uint8_t bitalloc[DCA_PRIM_CHANNELS_MAX][DCA_SUBBANDS];
    uint8_t transition_mode[DCA_PRIM_CHANNELS_MAX][DCA_SUBBANDS];
    uint8_t scale_factor[DCA_PRIM_CHANNELS_MAX][DCA_SUBBANDS][2]; /* scale_factor_quant index */
    uint16_t high_freq_vq[DCA_PRIM_CHANNELS_MAX][DCA_SUBBANDS];
    uint8_t joint_scale[DCA_PRIM_CHANNELS_MAX][DCA_SUBBANDS]; /* joint_scale_table index */
    uint8_t qmf_activity[DCA_PRIM_CHANNELS_MAX]; /* subbands synthesized, joint ones included */

    /* Current position in the frame */
    uint8_t current_subframe;
    uint8_t current_subsubframe;

    /* QMF history: 16 blocks of 32, logical block n at physical block
     * (fir_base + n) & 15, stored as two parity rings (qmf.c). */
    uint8_t fir_base[DCA_PRIM_CHANNELS_MAX];

    /* Bitstream handling */
    uint8_t word_mode;              /* 1 -> 16 bits, 0 -> 14 bits */
    uint8_t bigendian_mode;
    uint8_t overrun;                /* reader passed the end of the frame */
    uint32_t bits_left;
    uint32_t current_word;
    const uint32_t *buffer_start;
    const uint32_t *buffer_end;

    /* LFE samples: DCA_LFE_HIST of history, then the current subframe's */
    dts_real_t lfe_data[DCA_LFE_HIST + DCA_LFE_CUR];

    /* Subband samples history for ADPCM, caller-placed */
    dts_real_t (*subband_samples_hist)[DCA_SUBBANDS][4];

    dts_real_t subband_fir_hist[DCA_PRIM_CHANNELS_MAX][512];
    dts_real_t subband_fir_noidea[DCA_PRIM_CHANNELS_MAX][32];  /* stock's [64], low half */

#ifndef DTS_STOCK_COMPAT
    /* The selected QMF filter's rows, copied from flash on a filter change */
    dts_real_t qmf_fir_ram[16][16][4];
#endif
    /* The selected LFE filter as [output phase][tap], 8 or 4 taps per phase */
    dts_real_t lfe_fir_ram[512];

    /* Which filter each RAM table above holds, 0 none; init zeroes them so
     * the first use after a decoder start reloads (qmf.c).  Kept last: an
     * earlier field shifts the QMF history, and the FIR is layout-sensitive. */
    uint8_t qmf_fir_loaded;         /* QMF filter + 1 */
    uint8_t lfe_fir_loaded;         /* LFE decimation select, 1 or 2 */
} dca_state_t;

typedef struct {
    int form;                       /* DCA_SYNC_* */
    int sample_blocks;
    int frame_size;                 /* as coded */
    int amode;
    int sample_rate;                /* Hz */
    int bit_rate;                   /* bits per second, or 1-3 */
    int lfe;                        /* LFF field */
} dca_header_t;

/* parse.c */
int dca_sync_form (const uint8_t * buf);
int dca_header_info (const uint8_t * buf, dca_header_t * h);
int dca_frame (dca_state_t * state, const uint8_t * buf);
int dca_block (dca_state_t * state, dts_real_t (*rows)[256]);

/* qmf.c */
void dca_dct3_16 (dts_real_t * x);
void dca_dct4_16 (const dts_real_t * x, dts_real_t * X);
void dca_qmf_32_subbands (dca_state_t * state, int chans, dts_real_t * samples);
void dca_lfe_interpolation_fir (dca_state_t * state,
                                int nDecimationSelect, int nNumDeciSample,
                                const dts_real_t * samples_in,
                                dts_real_t * samples_out);

#endif /* DCA_INTERNAL_H */
