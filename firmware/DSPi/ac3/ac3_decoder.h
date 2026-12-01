/*
 * ac3_decoder.h; DSPi wrapper around the ported liba52 AC-3 decoder.
 *
 * Static-state float decoder: one Ac3Decoder holds the state, the IMDCT
 * overlap and RAM copies of the hot tables (about 19 KB), nothing is
 * allocated.  Each block decodes into a caller-owned Ac3Block of six
 * 256-sample rows, six blocks per frame, full scale = 1.0.
 * See Documentation/Features/ac3_dts_decoding_plan.md.
 */

#ifndef AC3_DECODER_H
#define AC3_DECODER_H

#include <stdint.h>
#include <stdbool.h>
#include "a52.h"
#include "a52_internal.h"

#define AC3_MAX_FRAME_BYTES    3840
#define AC3_HEADER_BYTES       7      // bytes a52_syncinfo() needs
#define AC3_BLOCKS_PER_FRAME   6
#define AC3_BLOCK_SAMPLES      256
#define AC3_FRAME_SAMPLES      (AC3_BLOCKS_PER_FRAME * AC3_BLOCK_SAMPLES)
#define AC3_BLOCK_ROWS         6      // LFE + five full-bandwidth channels

// DSPi channel order for the decoded set (matches the plan's inputs 0-5).
enum {
    AC3_CH_L = 0, AC3_CH_R, AC3_CH_C, AC3_CH_LFE, AC3_CH_LS, AC3_CH_RS,
    AC3_CH_COUNT
};

// One decoded block in liba52's layout: LFE row first when present, then
// the full-bandwidth channels.  ac3_decoder_channel_row() maps DSPi order.
typedef float Ac3Block[AC3_BLOCK_ROWS][AC3_BLOCK_SAMPLES];

typedef struct {
    a52_state_t state;
    float overlap[AC3_BLOCK_ROWS * AC3_BLOCK_SAMPLES] __attribute__((aligned(16)));
    int   flags;          // a52 output flags of the current frame
    int   sample_rate;
    int   bit_rate;
    int   frame_bytes;
    uint8_t drc_mode;     // 0 off, 1 as sent (default), 2 half the gain change in dB
    bool  dialnorm_apply; // scale by 10^((dialnorm - 31) / 20); default off here,
                          // the firmware sets it from ac3_config every frame
    a52_tables_t tables;  // filled by ac3_decoder_init(), read through state.tab
} Ac3Decoder;

void ac3_decoder_init(Ac3Decoder *d);

// Parse a sync frame header (AC3_HEADER_BYTES).  Returns the frame length in
// bytes, or 0 if the bytes are not a valid AC-3 sync frame.
int ac3_decoder_frame_info(const uint8_t *hdr, int *flags,
                           int *sample_rate, int *bit_rate);

// Start decoding a complete frame.  The buffer must stay valid until the
// last block is decoded and must have 4 bytes of readable slack after the
// frame (the bit reader fetches whole 32-bit words).  Returns 0 on success.
int ac3_decoder_frame_begin(Ac3Decoder *d, const uint8_t *frame);

// Decode the next block of the current frame into blk, overwriting all of
// it (no row is read from an earlier block).  Returns 0 on success.
int ac3_decoder_block(Ac3Decoder *d, Ac3Block *blk);

// Row of blk holding one DSPi channel for the current frame, or -1 when the
// frame does not carry it (a 2/0 stream has no C, LFE, Ls or Rs).  A single
// surround channel is the same row for both Ls and Rs.
int ac3_decoder_channel_row(const Ac3Decoder *d, int ch);

static inline const float *ac3_decoder_channel(const Ac3Decoder *d,
                                               const Ac3Block *blk, int ch) {
    int row = ac3_decoder_channel_row(d, ch);
    return row < 0 ? (const float *)0 : (*blk)[row];
}

#endif // AC3_DECODER_H
