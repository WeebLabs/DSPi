/*
 * dts_decoder.h; DSPi wrapper around the ported libdca DTS core decoder.
 * Static state, nothing allocated; 512-sample frames decode as two blocks into
 * caller-owned six-row blocks, full scale 1.0.  See ac3_dts_decoding_plan.md.
 */

#ifndef DTS_DECODER_H
#define DTS_DECODER_H

#include <stdint.h>
#include <stdbool.h>
#include "../decode_block.h"
#include "dca_internal.h"   // dts_real_t (double under DTS_REAL_DOUBLE), dca_state_t

#define DTS_MAX_FRAME_BYTES   2048   // DTS CD frame; a type I burst carries at most 2040
#define DTS_HEADER_BYTES      16     // bytes dts_decoder_frame_info() reads, either packing
#define DTS_BLOCKS_PER_FRAME  2
#define DTS_BLOCK_SAMPLES     DECODE_BLOCK_SAMPLES
#define DTS_FRAME_SAMPLES     (DTS_BLOCKS_PER_FRAME * DTS_BLOCK_SAMPLES)
#define DTS_BLOCK_ROWS        DECODE_BLOCK_ROWS

// Same shape as DecodeBlock; identical type on the device.
typedef dts_real_t DtsBlock[DTS_BLOCK_ROWS][DTS_BLOCK_SAMPLES];

// ADPCM history, 5 channels x 32 subbands x 4; caller-placed (arena).
typedef dts_real_t DtsAdpcmHistory[5][32][4];

typedef struct {
    uint16_t frame_bytes;   // bytes the frame occupies as stored (14-bit packing counted)
    uint32_t sample_rate;   // Hz
    uint32_t bit_rate;      // bits per second; 1, 2, 3 for open, variable, lossless
    uint8_t  amode;         // DTS channel arrangement (0-15)
    uint8_t  lfe;           // 1 when an LFE channel is present
    uint8_t  word14;        // 1 for 14-bit packing
    uint8_t  big_endian;    // 1 when the 16-bit words are big-endian
    uint8_t  sample_blocks; // 32-sample blocks per frame (16 for a 512-sample frame)
    uint8_t  acmod_flags;   // layout in the AC-3 encoding: a52 channel mode | 0x10 with LFE
                            // (0 when amode > 9, which the decoder rejects)
} DtsFrameInfo;

typedef struct DtsDecoder DtsDecoder;

struct DtsDecoder {
    dca_state_t state;
    float    out_gain;        // full-scale normalisation x dialnorm gain, this frame
    uint32_t sample_rate;     // Hz, current frame
    uint32_t bit_rate;
    uint16_t frame_bytes;     // as stored
    uint8_t  acmod_flags;     // current frame, AC-3 encoding (see DtsFrameInfo)
    uint8_t  dng_db;          // dialogue normalisation attenuation in dB, 0-31
    uint8_t  rows_used;       // primary channels plus LFE
    uint8_t  sumdiff;         // bit 0: undo front sum/difference, bit 1: surround
    int8_t   row_map[DECODE_CH_COUNT];
    bool     dialnorm_apply;  // scale by 10^(-dng_db / 20); the firmware sets it per frame
    bool     raw;             // host bit-exact mode: skip the output multiply
};

void dts_decoder_init(DtsDecoder *d, DtsAdpcmHistory *adpcm_hist);

// Parse a frame header (DTS_HEADER_BYTES, 16- or 14-bit, either byte order).
// Returns the frame length in bytes as stored, or 0 if not a DTS core frame.
int dts_decoder_frame_info(const uint8_t *hdr, DtsFrameInfo *info);

// Start decoding a complete frame.  The buffer must stay valid until the
// last block is decoded and needs 4 bytes of readable slack after the frame.
// Rejects frames that are not 512 samples or would need a downmix.  0 = ok.
int dts_decoder_frame_begin(DtsDecoder *d, const uint8_t *frame);

// Decode the next block into blk, overwriting all of it.  A failed subframe
// DSYNC check or a corrupt side-info field returns -1.  0 = ok.
int dts_decoder_block(DtsDecoder *d, DtsBlock *blk);

// Row of blk holding one DSPi channel (DECODE_CH_*) for the current frame,
// or -1 when absent.  A single surround is the same row for Ls and Rs.
int dts_decoder_channel_row(const DtsDecoder *d, int ch);

static inline uint8_t dts_decoder_acmod_flags(const DtsDecoder *d) {
    return d->acmod_flags;
}

#endif // DTS_DECODER_H
