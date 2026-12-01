/*
 * a52_internal.h
 * Copyright (C) 2000-2003 Michel Lespinasse <walken@zoy.org>
 * Copyright (C) 1999-2000 Aaron Holtzman <aholtzma@ess.engr.uvic.ca>
 *
 * This file is part of a52dec, a free ATSC A-52 stream decoder.
 * Modified for DSPi (2026-10-22, 2026-11-29): float-only, no CPU state,
 * A52_HOT placement macros, overlap history separate from the block.
 * See http://liba52.sourceforge.net/ for updates.
 *
 * a52dec is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * a52dec is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 */

#include <stdint.h>

/* Hot-path placement.  DSPI_AC3_RAM_HOT >= 1 pins the kernels (bit reader,
 * mantissa unpack, coupling, 512-point IMDCT) in RAM (.time_critical); >= 2
 * also pins the per-block parser, bit allocation and the transient-only
 * 256-point IMDCT (A52_HOT_BLOCK).  Host builds and XIP-only leave both empty. */
#ifndef A52_HOT
#if defined(DSPI_AC3_RAM_HOT) && DSPI_AC3_RAM_HOT >= 1
#define A52_HOT __attribute__((section(".time_critical.ac3")))
#else
#define A52_HOT
#endif
#endif
#ifndef A52_HOT_BLOCK
#if defined(DSPI_AC3_RAM_HOT) && DSPI_AC3_RAM_HOT >= 2
#define A52_HOT_BLOCK __attribute__((section(".time_critical.ac3")))
#else
#define A52_HOT_BLOCK
#endif
#endif

typedef sample_t quantizer_t;

typedef struct complex_s {
    sample_t real;
    sample_t imag;
} complex_t;

/* RAM copies of the flash tables the per-block kernels read, filled by
 * a52_init_static() and reached through state->tab; same types and values as
 * the const originals.  Only the hthtab row of the current fscod is held. */
struct a52_tables_s {
    uint16_t dither_lut[256];	/* tables.h; offset 0 keeps dither_gen one load */
    uint16_t crc_lut[256];	/* crc.c */
    int hth[50];		/* bit_allocate.c */
    int bndtab[30];
    int floortab[8];
    int slowgain[4];
    int dbpbtab[4];
    int8_t baptab[305];
    int8_t latab[256];
    int8_t exp_1[128];		/* tables.h, exponents */
    int8_t exp_2[128];
    int8_t exp_3[128];
    uint8_t fftorder[128];	/* imdct.c */
    uint8_t hth_fscod;		/* fscod of the hth row held, 0xff none */
    quantizer_t q_1_0[32];	/* tables.h, mantissas */
    quantizer_t q_1_1[32];
    quantizer_t q_1_2[32];
    quantizer_t q_2_0[128];
    quantizer_t q_2_1[128];
    quantizer_t q_2_2[128];
    quantizer_t q_3[8];
    quantizer_t q_4_0[128];
    quantizer_t q_4_1[128];
    quantizer_t q_5[16];
    sample_t scale_factor[25];
    complex_t pre1[128];	/* imdct.c, 512-point transform */
    complex_t post1[64];
    sample_t window[256];
    sample_t roots32[7];
    sample_t roots64[15];
    sample_t roots128[31];
};

typedef struct {
    uint8_t bai;		/* fine SNR offset, fast gain */
    uint8_t deltbae;		/* delta bit allocation exists */
    int8_t deltba[50];		/* per-band delta bit allocation */
} ba_t;

typedef struct {
    uint8_t exp[256];		/* decoded channel exponents */
    int8_t bap[256];		/* derived channel bit allocation */
} expbap_t;

struct a52_state_s {
    uint8_t fscod;		/* sample rate */
    uint8_t halfrate;		/* halfrate factor */
    uint8_t acmod;		/* coded channels */
    uint8_t lfeon;		/* coded lfe channel */
    uint8_t dialnorm;		/* dialnorm of the first channel (DSPi: reported, not applied) */
    level_t clev;		/* centre channel mix level */
    level_t slev;		/* surround channels mix level */

    int output;			/* type of output */
    level_t level;		/* output level */
    sample_t bias;		/* output bias */

    int dynrnge;		/* apply dynamic range */
    level_t dynrng;		/* dynamic range */
    void * dynrngdata;		/* dynamic range callback funtion and data */
    level_t (* dynrngcall) (level_t range, void * dynrngdata);

    uint8_t chincpl;		/* channel coupled */
    uint8_t phsflginu;		/* phase flags in use (stereo only) */
    uint8_t cplstrtmant;	/* coupling channel start mantissa */
    uint8_t cplendmant;		/* coupling channel end mantissa */
    uint32_t cplbndstrc;	/* coupling band structure */
    level_t cplco[5][18];	/* coupling coordinates */

    /* derived information */
    uint8_t cplstrtbnd;		/* coupling start band (for bit allocation) */
    uint8_t ncplbnd;		/* number of coupling bands */

    uint8_t rematflg;		/* stereo rematrixing */

    uint8_t endmant[5];		/* channel end mantissa */

    uint16_t bai;		/* bit allocation information */

    uint32_t * buffer_start;
    uint16_t lfsr_state;	/* dither state */
    uint32_t bits_left;
    uint32_t current_word;

    uint8_t csnroffst;		/* coarse SNR offset */
    ba_t cplba;			/* coupling bit allocation parameters */
    ba_t ba[5];			/* channel bit allocation parameters */
    ba_t lfeba;			/* lfe bit allocation parameters */

    uint8_t cplfleak;		/* coupling fast leak init */
    uint8_t cplsleak;		/* coupling slow leak init */

    expbap_t cpl_expbap;
    expbap_t fbw_expbap[5];
    expbap_t lfe_expbap;

    sample_t * delay;		/* IMDCT overlap, 256 * 6 (DSPi: own buffer) */
    int downmixed;
    a52_tables_t * tab;		/* RAM tables (DSPi), see a52_tables_s */
};

#define LEVEL_PLUS6DB 2.0
#define LEVEL_PLUS3DB 1.4142135623730951
#define LEVEL_3DB 0.7071067811865476
#define LEVEL_45DB 0.5946035575013605
#define LEVEL_6DB 0.5

#define EXP_REUSE (0)
#define EXP_D15   (1)
#define EXP_D25   (2)
#define EXP_D45   (3)

#define DELTA_BIT_REUSE (0)
#define DELTA_BIT_NEW (1)
#define DELTA_BIT_NONE (2)
#define DELTA_BIT_RESERVED (3)

void a52_bit_allocate (a52_state_t * state, ba_t * ba, int bndstart,
		       int start, int end, int fastleak, int slowleak,
		       expbap_t * expbap);

int a52_downmix_init (int input, int flags, level_t * level,
		      level_t clev, level_t slev);
int a52_downmix_coeff (level_t * coeff, int acmod, int output, level_t level,
		       level_t clev, level_t slev);
void a52_downmix (sample_t * samples, int acmod, int output, sample_t bias,
		  level_t clev, level_t slev);
void a52_upmix (sample_t * samples, int acmod, int output);

void a52_imdct_256 (const a52_tables_t * tab, sample_t * data,
		    sample_t * delay, sample_t bias);
void a52_imdct_512 (const a52_tables_t * tab, sample_t * data,
		    sample_t * delay, sample_t bias);

uint16_t a52_crc16_block(const uint16_t *crc_lut, uint8_t *data, uint32_t num_bytes);

void a52_imdct_tables_load (a52_tables_t * tab);
void a52_bit_allocate_tables_load (a52_tables_t * tab);
void a52_bit_allocate_hth_load (a52_tables_t * tab, int fscod);
void a52_crc_tables_load (a52_tables_t * tab);

#define ROUND(x) ((int)((x) + ((x) > 0 ? 0.5 : -0.5)))

#define SAMPLE(x) (x)
#define LEVEL(x) (x)
#define MUL(a,b) ((a) * (b))
#define MUL_L(a,b) ((a) * (b))
#define MUL_C(a,b) ((a) * (b))
#define DIV(a,b) ((a) / (b))
#define BIAS(x) ((x) + bias)
