/*
 * dts_decoder.c; DSPi wrapper around the ported libdca DTS core decoder.
 * GPLv2-or-later, as the library it wraps.
 */

#include "dts_decoder.h"
#include "../dts_prof.h"
#include <string.h>

// Gain from libdca's output to DSPi full scale: 1.0, it already is (measured
// against ffmpeg's float decoder, tools/dts_test/README.md).
#define DTS_OUTPUT_NORM 1.0f

// Dialogue normalisation gain 10^(-n / 20) for n = 0..31 dB.
static const float dng_gain[32] = { 1.000000000e+00f, 8.912509381e-01f, 7.943282347e-01f, 7.079457844e-01f, 6.309573445e-01f, 5.623413252e-01f, 5.011872336e-01f, 4.466835922e-01f, 3.981071706e-01f, 3.548133892e-01f, 3.162277660e-01f, 2.818382931e-01f, 2.511886432e-01f, 2.238721139e-01f, 1.995262315e-01f, 1.778279410e-01f, 1.584893192e-01f, 1.412537545e-01f, 1.258925412e-01f, 1.122018454e-01f, 1.000000000e-01f, 8.912509381e-02f, 7.943282347e-02f, 7.079457844e-02f, 6.309573445e-02f, 5.623413252e-02f, 5.011872336e-02f, 4.466835922e-02f, 3.981071706e-02f, 3.548133892e-02f, 3.162277660e-02f, 2.818382931e-02f };

// libdca keeps the primary channels in bitstream order (C first in the
// 3-front layouts), then the LFE.  Row of each DSPi channel per amode.
static const int8_t prim_row[10][DECODE_CH_COUNT] = {
    //          L   R   C  LFE  Ls  Rs
    /* 0 A    */ {-1, -1,  0, -1, -1, -1},
    /* 1 A+B  */ { 0,  1, -1, -1, -1, -1},
    /* 2 L+R  */ { 0,  1, -1, -1, -1, -1},
    /* 3 sum  */ { 0,  1, -1, -1, -1, -1},
    /* 4 Lt   */ { 0,  1, -1, -1, -1, -1},
    /* 5 3F   */ { 1,  2,  0, -1, -1, -1},
    /* 6 2F1R */ { 0,  1, -1, -1,  2,  2},
    /* 7 3F1R */ { 1,  2,  0, -1,  3,  3},
    /* 8 2F2R */ { 0,  1, -1, -1,  2,  3},
    /* 9 3F2R */ { 1,  2,  0, -1,  3,  4},
};

// a52 channel mode of each amode: CHANNEL 0, MONO 1, STEREO 2, 3F 3,
// 2F1R 4, 3F1R 5, 2F2R 6, 3F2R 7.
static const uint8_t amode_acmod[10] = { 1, 0, 2, 2, 2, 3, 4, 5, 6, 7 };

void dts_decoder_init(DtsDecoder *d, DtsAdpcmHistory *adpcm_hist) {
    memset(d, 0, sizeof(*d));
    memset(adpcm_hist, 0, sizeof(*adpcm_hist));
    d->state.subband_samples_hist = *adpcm_hist;
    d->out_gain = DTS_OUTPUT_NORM;
    d->dialnorm_apply = false;
    d->raw = false;
    for (int ch = 0; ch < DECODE_CH_COUNT; ch++) d->row_map[ch] = -1;
}

static uint8_t acmod_of(int amode, int lfe) {
    if (amode > 9) return 0;
    return amode_acmod[amode] | (lfe ? 0x10 : 0);
}

int dts_decoder_frame_info(const uint8_t *hdr, DtsFrameInfo *info) {
    dca_header_t h;
    int len = dca_header_info(hdr, &h);
    if (len == 0) return 0;
    info->frame_bytes = (uint16_t)len;
    info->sample_rate = (uint32_t)h.sample_rate;
    info->bit_rate = (uint32_t)h.bit_rate;
    info->amode = (uint8_t)h.amode;
    info->lfe = h.lfe != 0;
    info->word14 = h.form < DCA_SYNC_16LE;
    info->big_endian = h.form & 1;
    info->sample_blocks = (uint8_t)h.sample_blocks;
    info->acmod_flags = acmod_of(h.amode, h.lfe);
    return len;
}

// Sum/difference decoding (ETSI TS 102 114 C.3.5): L = L + R, R = L - R, and
// likewise Ls/Rs.  Only the layouts checked against ffmpeg (tools/dts_test).
static uint8_t sumdiff_of(const dca_state_t *s) {
#ifdef DTS_STOCK_COMPAT
    (void)s;
    return 0;   // stock ignores SUMF, SUMS and AMODE 3
#else
    static const uint16_t front_ok = 0x039E;   // amodes 1-4, 7-9 (not 3F, 2F1R)
    uint8_t m = 0;
    if ((s->front_sum || s->amode == 3) && (front_ok >> s->amode & 1)) m |= 1;
    if (s->surround_sum && (s->amode == 8 || s->amode == 9)) m |= 2;
    return m;
#endif
}

static void butterfly(dts_real_t *a, dts_real_t *b) {
    for (int i = 0; i < DTS_BLOCK_SAMPLES; i++) {
        dts_real_t x = a[i], y = b[i];
        a[i] = x + y;
        b[i] = x - y;
    }
}

int dts_decoder_frame_begin(DtsDecoder *d, const uint8_t *frame) {
    DTS_PROF_T(t_begin);
    DTS_PROF_XIP_T(DTS_PROF_XIP_BEGIN);
    dca_header_t h;
    int len = dca_header_info(frame, &h);
    if (len == 0 || dca_frame(&d->state, frame)) {
        // A half-parsed header must not be decoded: no subframes left.
        d->state.subframes = 0;
        return -1;
    }

    const dca_state_t *s = &d->state;
    for (int ch = 0; ch < DECODE_CH_COUNT; ch++) d->row_map[ch] = prim_row[s->amode][ch];
    d->row_map[DECODE_CH_LFE] = s->lfe ? (int8_t)s->prim_channels : -1;
    d->rows_used = (uint8_t)(s->prim_channels + (s->lfe ? 1 : 0));
    d->sumdiff = sumdiff_of(s);

    // ETSI TS 102 114 table 5-20: DIALNORM is a gain only for VERNUM 6 and 7.
    if (s->version == 6)      d->dng_db = (uint8_t)(16 + s->dialog_norm);
    else if (s->version == 7) d->dng_db = s->dialog_norm;
    else                      d->dng_db = 0;
    d->out_gain = DTS_OUTPUT_NORM * (d->dialnorm_apply ? dng_gain[d->dng_db] : 1.0f);

    d->sample_rate = (uint32_t)h.sample_rate;
    d->bit_rate = (uint32_t)h.bit_rate;
    d->frame_bytes = (uint16_t)len;
    d->acmod_flags = acmod_of(s->amode, s->lfe);
    DTS_PROF_XIP_ADD(DTS_PROF_XIP_BEGIN);
    DTS_PROF_ADD(DTS_PROF_FRAME_HEADER, t_begin, 1);
    return 0;
}

int dts_decoder_block(DtsDecoder *d, DtsBlock *blk) {
    DTS_PROF_T(t_block);
    DTS_PROF_XIP_T(DTS_PROF_XIP_BLOCK);
    if (dca_block(&d->state, *blk)) {
        d->state.subframes = 0;   // the rest of the frame fails too
        return -1;
    }
    DTS_PROF_T(t_sd);
    if (d->sumdiff & 1)
        butterfly((*blk)[d->row_map[DECODE_CH_L]], (*blk)[d->row_map[DECODE_CH_R]]);
    if (d->sumdiff & 2)
        butterfly((*blk)[d->row_map[DECODE_CH_LS]], (*blk)[d->row_map[DECODE_CH_RS]]);
    DTS_PROF_ADD(DTS_PROF_SUMDIFF, t_sd, d->sumdiff);
    DTS_PROF_T(t_out);
    int used = d->rows_used;
    for (int r = used; r < DTS_BLOCK_ROWS; r++)
        memset((*blk)[r], 0, sizeof((*blk)[r]));
    if (!d->raw && d->out_gain != 1.0f) {
        dts_real_t g = d->out_gain;
        for (int r = 0; r < used; r++)
            for (int i = 0; i < DTS_BLOCK_SAMPLES; i++) (*blk)[r][i] *= g;
    }
    DTS_PROF_ADD(DTS_PROF_OUTPUT, t_out, 1);
    DTS_PROF_XIP_ADD(DTS_PROF_XIP_BLOCK);
    DTS_PROF_ADD(DTS_PROF_BLOCK, t_block, 1);
    return 0;
}

int dts_decoder_channel_row(const DtsDecoder *d, int ch) {
    if (ch < 0 || ch >= DECODE_CH_COUNT) return -1;
    return d->row_map[ch];
}
