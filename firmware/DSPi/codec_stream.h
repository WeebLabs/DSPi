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
#include <string.h>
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

#ifdef DSPI_CODEC_OWNER
#include "codec_owner.h"
#include "radio/aac_tables.h"
#include "radio/codec_ovl.h"
#endif

// AC-3 and DTS never decode at the same time, so their states overlay.
typedef union {
    Ac3Decoder ac3;
    DtsDecoder dts;
#ifdef DSPI_CODEC_OWNER
    AacTables  aac;   // the AAC decoder's RAM tables (bluetooth_aac_plan.md 4.4)
#endif
} CodecDecoder;

#ifdef DSPI_CODEC_OWNER
_Static_assert(sizeof(AacTables) <= sizeof(Ac3Decoder) || sizeof(AacTables) <= sizeof(DtsDecoder),
               "AAC tables must not grow codec_dec (bluetooth_aac_plan.md 4.4)");
// The AAC tables' place: behind the AAC code overlay where there is one (radio/codec_ovl.h).
#if DSPI_CODEC_OVL
#define CODEC_DEC_AAC_TABLES(cd) ((AacTables *)(void *)((uint8_t *)(cd) + CODEC_OVL_AAC_TAB))
_Static_assert(CODEC_OVL_AAC_TAB + sizeof(AacTables) <= sizeof(CodecDecoder) && !(CODEC_OVL_AAC_TAB & 31u),
               "AAC tables behind the AAC code overlay, at codec_dec's own alignment mod 32");
#else
#define CODEC_DEC_AAC_TABLES(cd) (&(cd)->aac)
#endif
// spdif_input.c holds the owner tag. A claim codec_owner_may_claim() refuses panics.
CodecDecoder *codec_dec_claim(uint8_t owner);
CodecDecoder *codec_dec_try_claim(uint8_t owner);   // NULL where codec_dec_claim() would panic
void codec_dec_release(uint8_t owner);
uint8_t codec_dec_owner(void);
#endif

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

// codec_stream_feed() over up to `pairs` stereo frames with the detector in
// SCAN, its state in registers.  Stops before a frame with a Pa/Pb or DTS CD
// sync match and leaves a capture's last word to codec_stream_feed(), so no
// event can fall inside.  Returns the frames fed.  RAM-placed in the firmware.
uint32_t codec_stream_feed_run(CodecStream *s, Iec61937Detector *d, const uint32_t *buf,
                               uint32_t pairs);

// The S/PDIF poll's receive loop over one FIFO read: n words (an odd last one
// is dropped), L/R written from frame idx, the next idx returned.  While
// decoding, the drain overwrites every frame this poll writes, so frames the
// run takes skip the PCM conversion.
static inline __attribute__((always_inline))
uint32_t codec_stream_rx(CodecStream *s, Iec61937Detector *d, const uint32_t *buf, uint32_t n,
                         uint32_t pos_base, uint32_t idx, float *buf_l, float *buf_r,
                         float preamp_l, float preamp_r, uint32_t na_mask, bool decoding) {
    const float inv_2147483648 = 1.0f / 2147483648.0f;
    // Folded into the phase test so -O3 cannot unswitch the loop on it.
    const uint32_t no_run = decoding ? 0u : 0xFFu;
    uint32_t i = 0;
    while (i + 1 < n) {
        if ((d->phase | no_run) == IEC61937_PHASE_SCAN) {
            uint32_t k = codec_stream_feed_run(s, d, buf + i, (n - i) / 2u);
            i += 2u * k;
            idx += k;
            if (i + 1 >= n) break;
        }
        bool was_holding = d->hold != 0;
        codec_stream_feed(s, d, buf[i], pos_base + idx);
        bool holding = codec_stream_feed(s, d, buf[i + 1], pos_base + idx);
        uint32_t keep = holding ? 0u : na_mask;
        // A preamble or DTS CD sync that straddles two frames leaves its
        // first word in the frame already converted; zero that one too.
        if (__builtin_expect(holding && !was_holding, 0) && idx > 0) {
            buf_l[idx - 1] = 0;
            buf_r[idx - 1] = 0;
        }
        // 24-bit audio in bits 27:4 (VUCP above), shifted to int32 full scale.
        int32_t raw_l = (int32_t)(((buf[i]     & 0x0FFFFFF0u) << 4) & keep);
        int32_t raw_r = (int32_t)(((buf[i + 1] & 0x0FFFFFF0u) << 4) & keep);
        buf_l[idx] = (float)raw_l * inv_2147483648 * preamp_l;
        buf_r[idx] = (float)raw_r * inv_2147483648 * preamp_r;
        idx++;
        i += 2;
    }
    return idx;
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

// Earliest-anchored ready slot, or -1.
static inline int codec_stream_earliest_ready(const CodecStream *s) {
    int best = -1;
    for (int i = 0; i < CODEC_STREAM_SLOTS; i++) {
        if (!s->slot[i].ready) continue;
        if (best < 0 || (int32_t)(s->slot[i].anchor - s->slot[best].anchor) < 0) best = i;
    }
    return best;
}

static inline uint32_t codec_stream_slot_start(const CodecStream *s, int i) {
    return s->slot[i].anchor + codec_desc[s->slot[i].codec].delay;
}

// The decoders share one state, so a frame of the other codec, queued, still
// arriving or awaiting DTS CD confirmation, that starts at or before sk ends
// the current frame there.  Waiting longer could keep both slots busy.
static inline bool codec_stream_other_codec_cuts(const CodecStream *s, uint8_t codec, uint32_t sk) {
    for (int i = 0; i < CODEC_STREAM_SLOTS; i++) {
        const CodecStreamSlot *c = &s->slot[i];
        if (i == s->dec_slot || c->codec == codec) continue;
        if (!(c->ready || c->held || (s->cap_left && i == s->cap_slot))) continue;
        if ((int32_t)(codec_stream_slot_start(s, i) - sk) <= 0) return true;
    }
    return false;
}

// True only when codec_stream_decode_due() would return 0 and change nothing
// (it mirrors that function's first tests), so the caller may skip the call.
static inline bool codec_stream_idle(const CodecStream *s) {
    const uint32_t due = s->pos + CODEC_STREAM_LEAD;
    if (s->dec_slot < 0) {
        int best = codec_stream_earliest_ready(s);
        if (best < 0) return true;
        uint32_t s0 = codec_stream_slot_start(s, best);
        uint32_t frame_samples =
            (uint32_t)codec_desc[s->slot[best].codec].blocks_per_frame * DECODE_BLOCK_SAMPLES;
        return (int32_t)(s0 + frame_samples - s->pos) > 0 && (int32_t)(s0 - due) > 0;
    }
    const CodecStreamSlot *sl = &s->slot[s->dec_slot];
    const CodecDesc *cd = &codec_desc[sl->codec];
    uint32_t sk = sl->anchor + cd->delay + (uint32_t)s->next_block * DECODE_BLOCK_SAMPLES;
    return !codec_stream_other_codec_cuts(s, sl->codec, sk) && (int32_t)(sk - due) > 0;
}

// Codec of the frame being decoded or last decoded, CODEC_NONE after a reset.
static inline uint8_t codec_stream_codec(const CodecStream *s) { return s->dec_codec; }

#endif // CODEC_STREAM_H
