/*
 * tables_quantization.h
 * Copyright (C) 2004 Gildas Bazin <gbazin@videolan.org>
 *
 * This file is part of libdca, a free DTS Coherent Acoustics stream decoder.
 * Modified for DSPi (2026-11-29): both scale factor tables in one array
 * behind a zero entry (side info stores a byte index), step size tables
 * typed dts_real_t, step sizes from the spec's 20-bit codes (stock's
 * decimal tables kept under DTS_STOCK_COMPAT).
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

/* Index 0 is a zero scale factor, 1 to 64 scale_factor_quant6 and 65 to 192
 * scale_factor_quant7 (the stock tables, unchanged). */
#define DCA_SF_QUANT6_BASE 1
#define DCA_SF_QUANT7_BASE 65

static const int32_t scale_factor_quant[193] =
{
        0,       1,       2,       2,       3,       3,       4,       6,
        7,      10,      12,      16,      20,      26,      34,      44,
       56,      72,      93,     120,     155,     200,     257,     331,
      427,     550,     708,     912,    1175,    1514,    1950,    2512,
     3236,    4169,    5370,    6918,    8913,   11482,   14791,   19055,
    24547,   31623,   40738,   52481,   67608,   87096,  112202,  144544,
   186209,  239883,  309030,  398107,  512861,  660693,  851138, 1096478,
  1412538, 1819701, 2344229, 3019952, 3890451, 5011872, 6456542, 8317638,
        0,       1,       1,       2,       2,       2,       2,       3,
        3,       3,       4,       4,       5,       6,       7,       7,
        8,      10,      11,      12,      14,      16,      18,      20,
       23,      26,      30,      34,      38,      44,      50,      56,
       64,      72,      82,      93,     106,     120,     136,     155,
      176,     200,     226,     257,     292,     331,     376,     427,
      484,     550,     624,     708,     804,     912,    1035,    1175,
     1334,    1514,    1718,    1950,    2213,    2512,    2851,    3236,
     3673,    4169,    4732,    5370,    6095,    6918,    7852,    8913,
    10116,   11482,   13032,   14791,   16788,   19055,   21627,   24547,
    27861,   31623,   35892,   40738,   46238,   52481,   59566,   67608,
    76736,   87096,   98855,  112202,  127350,  144544,  164059,  186209,
   211349,  239883,  272270,  309030,  350752,  398107,  451856,  512861,
   582103,  660693,  749894,  851138,  966051, 1096478, 1244515, 1412538,
  1603245, 1819701, 2065380, 2344229, 2660725, 3019952, 3427678, 3890451,
  4415704, 5011872, 5688529, 6456542, 7328245, 8317638,       0,       0,
        0,
};

/* Step sizes: the 20-bit fractional codes of ETSI TS 102 114 annex D.2,
 * exact in float.  Stock's two-digit decimals only for the stock proof. */
#ifdef DTS_STOCK_COMPAT
static const dts_real_t lossy_quant_d[] =
{
          0,     1.6,      1.0,     0.8,    0.59,    0.50,    0.42,    0.34, 
       0.19,    0.11,     0.06,   0.035,   0.019,   0.011,  0.0065,  0.0040, 
     0.0025,  0.0014,   0.0008, 0.00045, 0.00030, 0.00017, 0.00008, 0.00004, 
    0.00002, 0.00001, 0.000005,       0,       0,       0,       0,       0
};

static const dts_real_t lossless_quant_d[] =
{
    0,             1.0,      0.5,     0.33,     0.25,    0.166,    0.125,
    0.083,      0.0625,  0.03125,   0.0156, 7.874E-3, 3.922E-3, 1.957E-3,
    9.775E-4, 4.885E-4, 2.442E-4, 1.221E-4, 6.104E-5, 3.052E-5, 1.526E-5,
    7.629E-6, 3.815E-6, 1.907E-6, 9.537E-7, 4.768E-7, 2.384E-7,        0,
           0,        0,        0,        0
};
#else
static const dts_real_t lossy_quant_d[] =
{
    0 / 4194304.0, 6710886 / 4194304.0, 4194304 / 4194304.0, 3355443 / 4194304.0, 2474639 / 4194304.0, 2097152 / 4194304.0, 1761608 / 4194304.0, 1426063 / 4194304.0,
    796918 / 4194304.0, 461373 / 4194304.0, 251658 / 4194304.0, 146801 / 4194304.0, 79692 / 4194304.0, 46137 / 4194304.0, 27263 / 4194304.0, 16777 / 4194304.0,
    10486 / 4194304.0, 5872 / 4194304.0, 3355 / 4194304.0, 1887 / 4194304.0, 1258 / 4194304.0, 713 / 4194304.0, 336 / 4194304.0, 168 / 4194304.0,
    84 / 4194304.0, 42 / 4194304.0, 21 / 4194304.0, 0 / 4194304.0, 0 / 4194304.0, 0 / 4194304.0, 0 / 4194304.0, 0 / 4194304.0,
};

static const dts_real_t lossless_quant_d[] =
{
    0 / 4194304.0, 4194304 / 4194304.0, 2097152 / 4194304.0, 1384120 / 4194304.0, 1048576 / 4194304.0, 696254 / 4194304.0, 524288 / 4194304.0, 348127 / 4194304.0,
    262144 / 4194304.0, 131072 / 4194304.0, 65431 / 4194304.0, 33026 / 4194304.0, 16450 / 4194304.0, 8208 / 4194304.0, 4100 / 4194304.0, 2049 / 4194304.0,
    1024 / 4194304.0, 512 / 4194304.0, 256 / 4194304.0, 128 / 4194304.0, 64 / 4194304.0, 32 / 4194304.0, 16 / 4194304.0, 8 / 4194304.0,
    4 / 4194304.0, 2 / 4194304.0, 1 / 4194304.0, 0 / 4194304.0, 0 / 4194304.0, 0 / 4194304.0, 0 / 4194304.0, 0 / 4194304.0,
};
#endif

/* Joint intensity scale factors, ETSI TS 102 114 annex D.3 (stock libdca
 * does not reconstruct joint intensity). */
#ifndef DTS_STOCK_COMPAT
static const dts_real_t joint_scale_table[129] =
{
    0.025088f, 0.026624f, 0.02816f, 0.029824f, 0.031616f, 0.033472f,
    0.035456f, 0.037568f, 0.039808f, 0.042176f, 0.044672f, 0.047296f,
    0.050112f, 0.05312f, 0.056256f, 0.059584f, 0.063104f, 0.066816f,
    0.070784f, 0.075008f, 0.079424f, 0.08416f, 0.089152f, 0.0944f,
    0.099968f, 0.10592f, 0.112192f, 0.118848f, 0.125888f, 0.133376f,
    0.141248f, 0.149632f, 0.158464f, 0.167872f, 0.177856f, 0.188352f,
    0.199552f, 0.211328f, 0.223872f, 0.23712f, 0.2512f, 0.266048f,
    0.281856f, 0.29856f, 0.316224f, 0.334976f, 0.354816f, 0.375808f,
    0.39808f, 0.421696f, 0.446656f, 0.473152f, 0.501184f, 0.53088f,
    0.562368f, 0.595648f, 0.630976f, 0.668352f, 0.707968f, 0.749888f,
    0.794304f, 0.841408f, 0.891264f, 0.944064f, 1.0f, 1.05926f,
    1.12205f, 1.18848f, 1.25894f, 1.3335f, 1.41254f, 1.49626f,
    1.5849f, 1.67878f, 1.7783f, 1.88365f, 1.99526f, 2.11347f,
    2.23872f, 2.37139f, 2.51187f, 2.66074f, 2.81837f, 2.98541f,
    3.1623f, 3.34963f, 3.54816f, 3.7584f, 3.98106f, 4.21696f,
    4.46682f, 4.73152f, 5.0119f, 5.30886f, 5.62342f, 5.95661f,
    6.30957f, 6.68346f, 7.07949f, 7.49894f, 7.9433f, 8.41395f,
    8.91251f, 9.44064f, 10.0f, 10.5925f, 11.2202f, 11.885f,
    12.5892f, 13.3352f, 14.1254f, 14.9624f, 15.849f, 16.788f,
    17.7828f, 18.8365f, 19.9526f, 21.1349f, 22.3872f, 23.7137f,
    25.1188f, 26.6072f, 28.1838f, 29.8538f, 31.6228f, 33.4965f,
    35.4813f, 37.5837f, 39.8107f,
};
#endif
