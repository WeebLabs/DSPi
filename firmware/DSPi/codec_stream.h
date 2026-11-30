/*
 * codec_stream.h; AC-3 and DTS core over S/PDIF: deframer, two frame slots,
 * two decoded block buffers and the just-in-time scheduler, shared through a
 * per-codec descriptor.  SDK-free (host tests in tools/ac3_test, dts_test).
 * Scheduling: Documentation/Features/ac3_dts_decoding_plan.md section 6.
 */

#ifndef CODEC_STREAM_H
#define CODEC_STREAM_H

#include <stdint.h>
#include <stdbool.h>
#include "iec61937.h"
#include "decode_block.h"
#include "ac3/ac3_decoder.h"
#include "dts/dts_decoder.h"

#define CODEC_AC3_MAX_BYTES      2788u   // 640 kbps at 44.1 kHz; 32 kHz never locks
#define CODEC_DTS1_MAX_BYTES     2040u   // type I period less the preamble
#define CODEC_STREAM_FRAME_BYTES (CODEC_AC3_MAX_BYTES + 4u)   // bit readers fetch whole words
#define CODEC_STREAM_SLOTS       2
#define CODEC_STREAM_BLOCKS      2       // block k+1 is due once the drain is inside block k
#define CODEC_STREAM_LEAD        256u    // decode when due within this (one block)

enum { CODEC_NONE = 0, CODEC_AC3, CODEC_DTS, CODEC_COUNT };

// AC-3 and DTS never decode at the same time, so their states overlay.
typedef union {
    Ac3Decoder ac3;
    DtsDecoder dts;
} CodecDecoder;

typedef struct CodecStream CodecStream;

typedef struct {
    uint16_t delay;             // anchor to playback, carrier frames
    uint8_t  blocks_per_frame;  // of DECODE_BLOCK_SAMPLES each
    uint8_t  blocks_per_call;   // service budget
    void (*init)(CodecStream *s);
    // Check a captured frame against its burst and start decoding it; 0 = ok.
    int  (*frame_begin)(CodecStream *s, uint8_t *buf, uint16_t bytes, bool raw);
    int  (*block)(CodecStream *s, DecodeBlock *blk);
    int  (*channel_row)(const CodecStream *s, int ch);
} CodecDesc;

extern const CodecDesc codec_desc[CODEC_COUNT];

typedef struct {
    uint32_t anchor;   // carrier frame of the burst's Pa, or of DTS CD sync word 0
    uint16_t bytes;    // payload bytes captured
    uint8_t  ready;    // captured, waiting to decode
    uint8_t  held;     // raw DTS CD frame awaiting confirmation: 1 capturing, 2 captured
    uint8_t  codec;    // CODEC_*
    uint8_t  raw;      // raw DTS CD frame (no burst)
} CodecStreamSlot;

// A decoded block buffer: plays at carrier frames [start, start + len).
typedef struct {
    uint32_t start;
    uint16_t len;                    // 256, less once a later frame's window cuts it
    uint8_t  valid;                  // decoded and not yet passed by the drain
    uint8_t  codec;                  // CODEC_* that decoded it
    int8_t   row[DECODE_CH_COUNT];   // block row per DSPi channel, -1 = silent
} CodecStreamBlock;

struct CodecStream {
    uint8_t (*frames)[CODEC_STREAM_FRAME_BYTES];
    DecodeBlock *blocks;             // CODEC_STREAM_BLOCKS decode targets
    CodecDecoder *dec;
    DtsAdpcmHistory *dts_adpcm;
    CodecStreamSlot slot[CODEC_STREAM_SLOTS];
    CodecStreamBlock blk[CODEC_STREAM_BLOCKS];
    // Capture (hot path): payload words still to store, 0 = not capturing.
    uint16_t cap_left;
    uint16_t cap_pos;
    uint8_t  cap_slot;
    uint32_t pending_anchor;
    uint8_t  live;          // CODEC_* of the stream arriving now, NONE if undecodable
    // Decode (main-loop service).
    int8_t   dec_slot;      // slot being decoded, -1 = none
    uint8_t  next_block;
    uint8_t  dec_codec;     // codec the decoder state was initialised for
    uint8_t  dec_raw;       // and whether for raw DTS CD frames
    bool     active;        // a frame has been queued since reset
    uint32_t pos;           // carrier frames drained so far (read position)
    // Settings, applied as each frame begins.
    uint8_t  drc_mode;          // AC-3 only, AC3_DRC_* (default full)
    bool     dialnorm_apply;    // both codecs
    uint32_t carrier_hz;        // 0 = unknown; else a DTS frame's rate must match
    // Counters, saturating where a host shows them.
    uint32_t frames_decoded;
    uint32_t frames_dropped;   // no free slot, or stale before decode
    uint32_t blocks_late;      // decoded after the drain had reached their start
    uint32_t decode_errors;    // burst flagged bad, frame rejected, or block failure
};

void codec_stream_init(CodecStream *s, uint8_t (*frames)[CODEC_STREAM_FRAME_BYTES],
                       DecodeBlock *blocks, CodecDecoder *dec, DtsAdpcmHistory *dts_adpcm);
// Drop queued frames and decoded blocks; the decoder restarts with the next
// frame.  The carrier position carries on so a burst in flight still anchors.
void codec_stream_reset(CodecStream *s);

// Cold halves of the feed: a detector phase change (preamble, Pc, Pd, DTS
// CD sync) and the end of a payload capture.  RAM-placed in the firmware.
void codec_stream_capture_event(CodecStream *s, const Iec61937Detector *d,
                                uint8_t phase_before, uint32_t frame_pos);
void codec_stream_capture_done(CodecStream *s);

// Feed one receiver word through the detector and the capture.  frame_pos
// is the carrier frame index of this word.  Returns the detector's hold.
static inline bool codec_stream_feed(CodecStream *s, Iec61937Detector *d,
                                     uint32_t word, uint32_t frame_pos) {
    uint8_t before = d->phase;
    bool hold = iec61937_feed(d, word);
    if (s->cap_left) {
        // Payload words carry the first bitstream byte in the high half.
        uint16_t w = (uint16_t)(word >> 12);
        uint8_t *dst = s->frames[s->cap_slot] + s->cap_pos;
        dst[0] = (uint8_t)(w >> 8);
        dst[1] = (uint8_t)w;
        s->cap_pos += 2;
        if (--s->cap_left == 0) codec_stream_capture_done(s);
    } else if (__builtin_expect(before != d->phase, 0)) {
        codec_stream_capture_event(s, d, before, frame_pos);
    }
    return hold;
}

// Write n frames at the read position into six channel buffers (DSPi order):
// decoded samples scaled by gain where a valid block covers them, else zero.
// A frame that starts early cuts the previous frame's blocks at its start.
void codec_stream_drain(CodecStream *s, uint32_t n, float *const out[DECODE_CH_COUNT],
                        const float gain[DECODE_CH_COUNT]);
// Advance the read position without output (decode inactive).
static inline void codec_stream_skip(CodecStream *s, uint32_t n) { s->pos += n; }

// Decode up to the codec's blocks_per_call blocks due within the lead, each
// into a buffer the drain has finished with.  The drain reads those buffers,
// so this and codec_stream_drain() must never interrupt each other.  Returns
// blocks decoded.  Flash-resident.
int codec_stream_decode_due(CodecStream *s);

// Codec of the frame being decoded or last decoded, CODEC_NONE after a reset.
static inline uint8_t codec_stream_codec(const CodecStream *s) { return s->dec_codec; }

#endif // CODEC_STREAM_H
