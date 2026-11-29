/*
 * decode_block.h; types shared by the AC-3 and DTS core decoders and the
 * S/PDIF stream layer.  SDK-free (host harnesses include it).  See
 * Documentation/Features/ac3_dts_decoding_plan.md sections 7 and 9.
 */

#ifndef DECODE_BLOCK_H
#define DECODE_BLOCK_H

#define DECODE_BLOCK_ROWS     6      // five full-bandwidth channels + LFE
#define DECODE_BLOCK_SAMPLES  256

// DSPi channel order of the decoded set (inputs 0 to 5).
enum {
    DECODE_CH_L = 0, DECODE_CH_R, DECODE_CH_C, DECODE_CH_LFE, DECODE_CH_LS, DECODE_CH_RS,
    DECODE_CH_COUNT
};

// One decoded 256-sample block, rows in the decoder's own order; each
// decoder maps DSPi channels to rows per frame.
typedef float DecodeBlock[DECODE_BLOCK_ROWS][DECODE_BLOCK_SAMPLES];

// 1 KB working buffer of the AC-3 IMDCT and the DTS QMF.  The two decoders
// never run together.  Defined weak in both decoders so either links alone.
typedef union {
    float  f[256];
    double d[128];
} DecodeScratch;
extern DecodeScratch decode_scratch;

#endif // DECODE_BLOCK_H
