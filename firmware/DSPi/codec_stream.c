/*
 * codec_stream.c; see codec_stream.h.
 */

#include "codec_stream.h"
#include "ac3_config.h"
#include "dts_prof.h"
#if defined(DSPI_AC3_BENCH) && PICO_RP2350
#include "ac3_bench.h"
#endif
#include <string.h>

#if PICO_RP2350
#include "config.h"
#include "input_capture_arena.h"
#define CODEC_STREAM_HOT DSP_TIME_CRITICAL
_Static_assert(INPUT_ARENA_CODEC_FRAME_BYTES == CODEC_STREAM_FRAME_BYTES, "arena frame size");
_Static_assert(INPUT_ARENA_CODEC_BLOCKS == CODEC_STREAM_BLOCKS, "arena block count");
_Static_assert(INPUT_ARENA_CODEC_BLOCK_ROWS == DECODE_BLOCK_ROWS, "arena block rows");
_Static_assert(INPUT_ARENA_CODEC_BLOCK_SAMPLES == DECODE_BLOCK_SAMPLES, "arena block length");
_Static_assert(sizeof(input_capture_arena.spdif.dts_adpcm) == sizeof(DtsAdpcmHistory),
               "arena DTS ADPCM history");
#else
#define CODEC_STREAM_HOT
#endif
// Inlined into the RAM-placed capture path, so never a flash call.
#define CODEC_STREAM_INLINE static inline __attribute__((always_inline))

_Static_assert(sizeof(Ac3Block) == sizeof(DecodeBlock), "AC-3 block shape");
_Static_assert(sizeof(DtsBlock) == sizeof(DecodeBlock), "DTS block shape (float build)");
_Static_assert(CODEC_DTS1_MAX_BYTES + 4u <= CODEC_STREAM_FRAME_BYTES &&
               DTSCD_FRAME_BYTES + 4u <= CODEC_STREAM_FRAME_BYTES, "DTS frame fits a slot");
_Static_assert(DTS_MAX_FRAME_BYTES == DTSCD_FRAME_BYTES, "DTS CD frame size");

#define DTSCD_PERIOD_FRAMES (DTSCD_PERIOD_WORDS / 2u)

// ---- AC-3 -------------------------------------------------------------------

static void ac3_init(CodecStream *s) { ac3_decoder_init(&s->dec->ac3); }

// Some sources send the AC-3 bytes swapped within each 16-bit word; the
// sync word tells which, and the decoder wants big-endian.
static void fix_byte_order(uint8_t *buf, uint32_t bytes) {
    if (buf[0] == 0x77 && buf[1] == 0x0B) {
        for (uint32_t i = 0; i + 1 < bytes; i += 2) {
            uint8_t t = buf[i]; buf[i] = buf[i + 1]; buf[i + 1] = t;
        }
    }
}

static int ac3_begin(CodecStream *s, uint8_t *buf, uint16_t bytes, bool raw) {
    (void)raw;
    AC3_PROF_VMARK(m);
    fix_byte_order(buf, bytes);
    // The sync check alone passes a frame mangled by a FIFO overrun, and
    // liba52 would then unpack it as full-scale noise: insist on the CRCs.
    int flags, sr, br;
    int len = ac3_decoder_frame_info(buf, &flags, &sr, &br);
    if (len == 0 || len > (int)bytes) return -1;
    AC3_PROF_VLAP(m, AC3_PROF_CHECK, 1);
    if (a52_crc(&s->dec->ac3.state, buf, len)) return -1;
    AC3_PROF_VLAP(m, AC3_PROF_CRC, 1);
#if defined(DSPI_AC3_BENCH) && PICO_RP2350
    ac3_bench_grab(buf, (uint32_t)len);
#endif
    s->dec->ac3.drc_mode = s->drc_mode;
    s->dec->ac3.dialnorm_apply = s->dialnorm_apply;
    AC3_PROF_VLAP(m, AC3_PROF_CHECK, 0);
    int r = ac3_decoder_frame_begin(&s->dec->ac3, buf);
    AC3_PROF_VLAP(m, AC3_PROF_FRAME, 1);
    return r;
}

static int ac3_block(CodecStream *s, DecodeBlock *blk) {
    AC3_PROF_VMARK(m);
    int r = ac3_decoder_block(&s->dec->ac3, (Ac3Block *)blk);
    AC3_PROF_VLAP(m, AC3_PROF_BLOCK, 1);
    return r;
}

static int ac3_row(const CodecStream *s, int ch) {
    return ac3_decoder_channel_row(&s->dec->ac3, ch);
}

// ---- DTS core ---------------------------------------------------------------

static void dts_init(CodecStream *s) { dts_decoder_init(&s->dec->dts, s->dts_adpcm); }

// DTS core has no mandatory CRC: the header must agree with the burst.
static int dts_begin(CodecStream *s, uint8_t *buf, uint16_t bytes, bool raw) {
    DTS_PROF_T(t_check);
    DtsFrameInfo fi;
    int len = dts_decoder_frame_info(buf, &fi);
    if (len == 0 || len > (int)bytes) return -1;
    if (raw && !fi.word14) return -1;
    if (fi.sample_blocks != DTS_FRAME_SAMPLES / 32) return -1;
    if (fi.sample_rate != 44100u && fi.sample_rate != 48000u) return -1;
    if (s->carrier_hz && fi.sample_rate != s->carrier_hz) return -1;
    DTS_PROF_ADD(DTS_PROF_STREAM_CHECK, t_check, 1);
    s->dec->dts.dialnorm_apply = s->dialnorm_apply;
    return dts_decoder_frame_begin(&s->dec->dts, buf);
}

static int dts_block(CodecStream *s, DecodeBlock *blk) {
    return dts_decoder_block(&s->dec->dts, (DtsBlock *)blk);
}

static int dts_row(const CodecStream *s, int ch) {
    return dts_decoder_channel_row(&s->dec->dts, ch);
}

// A DTS block costs about twice an AC-3 block, hence one per service call.
const CodecDesc codec_desc[CODEC_COUNT] = {
    [CODEC_AC3] = { AC3_FRAME_SAMPLES, AC3_BLOCKS_PER_FRAME, 2,
                    ac3_init, ac3_begin, ac3_block, ac3_row },
    [CODEC_DTS] = { DTS_FRAME_SAMPLES + CODEC_STREAM_LEAD, DTS_BLOCKS_PER_FRAME, 1,
                    dts_init, dts_begin, dts_block, dts_row },
};

// ---- Stream -----------------------------------------------------------------

void codec_stream_init(CodecStream *s, uint8_t (*frames)[CODEC_STREAM_FRAME_BYTES],
                       DecodeBlock *blocks, CodecDecoder *dec, DtsAdpcmHistory *dts_adpcm) {
    memset(s, 0, sizeof(*s));
    s->frames = frames;
    s->blocks = blocks;
    s->dec = dec;
    s->dts_adpcm = dts_adpcm;
    s->drc_mode = AC3_DRC_FULL;
    codec_stream_reset(s);
}

void codec_stream_reset(CodecStream *s) {
    memset(s->slot, 0, sizeof(s->slot));
    memset(s->blk, 0, sizeof(s->blk));
    s->cap_left = 0;
    s->cap_pos = 0;
    s->cap_slot = 0;
    s->live = CODEC_NONE;
    s->dec_slot = -1;
    s->next_block = 0;
    s->dec_codec = CODEC_NONE;   // the next frame initialises its decoder
    s->active = false;
    // pos and pending_anchor survive: a preamble straddling the reset must
    // still anchor its frame in the coordinates the poll keeps feeding.
}

CODEC_STREAM_INLINE int free_slot(const CodecStream *s) {
    for (int i = 0; i < CODEC_STREAM_SLOTS; i++)
        if (!s->slot[i].ready && !s->slot[i].held && i != s->dec_slot) return i;
    return -1;
}

CODEC_STREAM_INLINE void start_capture(CodecStream *s, int i, uint32_t anchor, uint32_t bytes,
                                       uint8_t codec, uint8_t raw, uint32_t words) {
    CodecStreamSlot *sl = &s->slot[i];
    s->cap_slot = (uint8_t)i;
    s->cap_pos = 0;
    s->cap_left = (uint16_t)words;
    sl->anchor = anchor;
    sl->bytes = (uint16_t)bytes;
    sl->codec = codec;
    sl->raw = raw;
}

// Raw DTS CD sync on its third word.  Only a sync one period after the last
// releases the frame it ends; the first frame of a stream waits for that.
CODEC_STREAM_INLINE void capture_dtscd(CodecStream *s, const Iec61937Detector *d,
                                       uint32_t frame_pos) {
    // pending_anchor is sync word 1's frame; word 0 is a frame earlier when
    // word 1 was a left subframe (then word 2 shares its frame).
    uint32_t anchor = frame_pos == s->pending_anchor ? frame_pos - 1u : s->pending_anchor;
    bool confirmed = d->cd == DTSCD_CONFIRMED;
    s->live = CODEC_DTS;
    for (int i = 0; i < CODEC_STREAM_SLOTS; i++) {
        CodecStreamSlot *sl = &s->slot[i];
        if (!sl->held) continue;
        if (confirmed && sl->held == 2 && anchor - sl->anchor == DTSCD_PERIOD_FRAMES) {
            sl->ready = 1;
            s->active = true;
        }
        sl->held = 0;
    }
    int i = free_slot(s);
    if (i < 0) { s->frames_dropped++; return; }
    start_capture(s, i, anchor, DTSCD_FRAME_BYTES, CODEC_DTS, 1, DTSCD_PERIOD_WORDS - 3u);
    s->slot[i].held = confirmed ? 0 : 1;
    // The three sync words were consumed before the match was known.
    uint8_t *dst = s->frames[i];
    uint16_t w2 = (uint16_t)d->prev;
    dst[0] = (uint8_t)(DTSCD_SYNC01 >> 24); dst[1] = (uint8_t)(DTSCD_SYNC01 >> 16);
    dst[2] = (uint8_t)(DTSCD_SYNC01 >> 8);  dst[3] = (uint8_t)DTSCD_SYNC01;
    dst[4] = (uint8_t)(w2 >> 8);            dst[5] = (uint8_t)w2;
    s->cap_pos = 6;
}

CODEC_STREAM_HOT
void codec_stream_capture_event(CodecStream *s, const Iec61937Detector *d,
                                uint8_t phase_before, uint32_t frame_pos) {
    uint8_t now = d->phase;
    if (phase_before == IEC61937_PHASE_SCAN &&
        (now == IEC61937_PHASE_PC || now == IEC61937_PHASE_SYNC2)) {
        // Pb, or DTS CD sync word 1, just matched: this frame holds it.
        s->pending_anchor = frame_pos;
        return;
    }
    if (phase_before == IEC61937_PHASE_SYNC2 && now == IEC61937_PHASE_CD) {
        capture_dtscd(s, d, frame_pos);
        return;
    }
    if (!(phase_before == IEC61937_PHASE_PD && now == IEC61937_PHASE_SCAN)) return;
    // Pd just captured.  A burst ends any raw DTS CD frame left unconfirmed.
    for (int i = 0; i < CODEC_STREAM_SLOTS; i++) s->slot[i].held = 0;
    uint8_t codec;
    uint32_t min_bytes, max_bytes;
    switch (d->data_type) {
    case IEC61937_TYPE_AC3:
        codec = CODEC_AC3; min_bytes = AC3_HEADER_BYTES; max_bytes = CODEC_AC3_MAX_BYTES;
        break;
    case IEC61937_TYPE_DTS1:
        codec = CODEC_DTS; min_bytes = DTS_HEADER_BYTES; max_bytes = CODEC_DTS1_MAX_BYTES;
        break;
    case IEC61937_TYPE_NULL:
    case IEC61937_TYPE_PAUSE:
        return;
    default:
        s->live = CODEC_NONE;   // DTS types II and III and the rest stay muted
        return;
    }
    s->live = codec;
    // Pc bit 7 means the source knows the payload is bad: leave it silent.
    if (d->pc_error) { s->decode_errors++; return; }
    uint32_t bytes = d->pd / 8u;   // Pd is in bits for AC-3 and DTS core alike
    if (bytes < min_bytes || bytes > max_bytes) { s->decode_errors++; return; }
    int i = free_slot(s);
    if (i < 0) { s->frames_dropped++; return; }
    start_capture(s, i, s->pending_anchor, bytes, codec, 0, (d->pd + 15u) / 16u);
}

// Kept out of line: one copy serves every FIFO read of the poll.
CODEC_STREAM_HOT
uint32_t codec_stream_feed_run(CodecStream *s, Iec61937Detector *d, const uint32_t *buf,
                               uint32_t pairs) {
    uint32_t left = s->cap_left;
    if (left && pairs > (left - 1u) / 2u) pairs = (left - 1u) / 2u;
    uint32_t sink;   // payload stores land here while nothing is captured
    uint8_t *dst = left ? s->frames[s->cap_slot] + s->cap_pos : (uint8_t *)&sink;
    const uint32_t step = left ? 4u : 0u;
    uint32_t prev = d->prev, k = 0;
    for (; k < pairs; k++) {
        uint32_t w0 = (buf[2 * k] >> 12) & 0xFFFFu, w1 = (buf[2 * k + 1] >> 12) & 0xFFFFu;
        uint32_t p0 = (prev << 16) | w0;
        if (p0 == IEC61937_PAPB || p0 == DTSCD_SYNC01) break;
        uint32_t p1 = (w0 << 16) | w1;
        if (p1 == IEC61937_PAPB || p1 == DTSCD_SYNC01) break;
        prev = p1;
        // Both payload words, first byte first: the pair stored big-endian.
        uint32_t be = __builtin_bswap32(p1);
        memcpy(dst, &be, 4);
        dst += step;
    }
    d->prev = prev;
    d->words += 2u * k;
    d->hold = d->hold > 2u * k ? d->hold - 2u * k : 0u;
    if (left) {
        s->cap_pos = (uint16_t)(s->cap_pos + 4u * k);
        s->cap_left = (uint16_t)(left - 2u * k);
    }
    return k;
}

CODEC_STREAM_HOT
void codec_stream_capture_done(CodecStream *s) {
    CodecStreamSlot *sl = &s->slot[s->cap_slot];
    if (sl->held) { sl->held = 2; return; }
    sl->ready = 1;
    s->active = true;
}

CODEC_STREAM_HOT
void codec_stream_drain(CodecStream *s, uint32_t n, float *const out[DECODE_CH_COUNT],
                        const float gain[DECODE_CH_COUNT]) {
    const uint32_t pos = s->pos;
    // A channel is zeroed first unless the playing blocks cover all n samples
    // with a row for it, the steady state, where every sample is written once.
    // Positions wrap: offsets are taken relative to pos and compared signed.
    int32_t cov_lo = (int32_t)n, cov_hi = 0;   // union of the playing blocks
    uint32_t covered = 0;                      // their samples, summed
    for (int b = 0; b < CODEC_STREAM_BLOCKS; b++) {
        const CodecStreamBlock *bk = &s->blk[b];
        int32_t d0 = (int32_t)(bk->start - pos);
        int32_t lo = d0 > 0 ? d0 : 0;
        int32_t hi = d0 + (int32_t)bk->len;
        if (hi > (int32_t)n) hi = (int32_t)n;
        if (!bk->valid || lo >= hi) continue;
        if (lo < cov_lo) cov_lo = lo;
        if (hi > cov_hi) cov_hi = hi;
        covered += (uint32_t)(hi - lo);
    }
    // Spans inside [0, n) summing to n with union [0, n) leave no gap.
    bool full = cov_lo == 0 && cov_hi == (int32_t)n && covered == n;
    for (int ch = 0; ch < DECODE_CH_COUNT; ch++) {
        bool zero = !full;
        for (int b = 0; b < CODEC_STREAM_BLOCKS; b++)
            if (s->blk[b].valid && s->blk[b].row[ch] < 0) zero = true;
        if (zero) memset(out[ch], 0, n * sizeof(float));
    }
    // Blocks never overlap (a frame's begin cuts an older frame's blocks at
    // its start), so the copy below writes each covered sample once.
    for (int b = 0; b < CODEC_STREAM_BLOCKS; b++) {
        const CodecStreamBlock *bk = &s->blk[b];
        if (!bk->valid) continue;
        int32_t d0 = (int32_t)(bk->start - pos);
        int32_t lo = d0 > 0 ? d0 : 0;
        int32_t hi = d0 + (int32_t)bk->len;
        if (hi > (int32_t)n) hi = (int32_t)n;
        if (lo >= hi) continue;
        for (int ch = 0; ch < DECODE_CH_COUNT; ch++) {
            int row = bk->row[ch];
            if (row < 0) continue;
            const float *src = s->blocks[b][row] + (lo - d0);
            const float g = gain[ch];
            float *dst = out[ch] + lo;
            for (int32_t k = 0; k < hi - lo; k++) dst[k] = src[k] * g;
        }
    }
    s->pos = pos + n;
    // Retire passed blocks so a stale start cannot alias once pos wraps.
    for (int b = 0; b < CODEC_STREAM_BLOCKS; b++)
        if (s->blk[b].valid && (int32_t)(s->blk[b].start + s->blk[b].len - s->pos) <= 0)
            s->blk[b].valid = 0;
}

// A block buffer the drain has finished with, or -1.
static int free_block(const CodecStream *s) {
    for (int b = 0; b < CODEC_STREAM_BLOCKS; b++) {
        const CodecStreamBlock *bk = &s->blk[b];
        if (!bk->valid || (int32_t)(bk->start + bk->len - s->pos) <= 0) return b;
    }
    return -1;
}

// At a codec switch the old frame's last block, cut short by the new frame,
// can hold the second buffer while the one before it still plays; the new
// frame takes that block's buffer rather than start late.
static int steal_block(const CodecStream *s, uint8_t codec) {
    int b = -1;
    for (int i = 0; i < CODEC_STREAM_BLOCKS; i++) {
        const CodecStreamBlock *bk = &s->blk[i];
        if (!bk->valid || bk->codec == codec) continue;
        if (b < 0 || (int32_t)(bk->start - s->blk[b].start) > 0) b = i;
    }
    return b;
}

int codec_stream_decode_due(CodecStream *s) {
    int done = 0;
    uint32_t pos = s->pos;

    // A second pass only follows a frame abandoned for a codec change.
    for (int pass = 0; pass < 2; pass++) {
        if (s->dec_slot < 0) {
            int best = codec_stream_earliest_ready(s);
            if (best < 0) return done;
            CodecStreamSlot *sl = &s->slot[best];
            const CodecDesc *cd = &codec_desc[sl->codec];
            uint32_t s0 = codec_stream_slot_start(s, best);
            uint32_t frame_samples = (uint32_t)cd->blocks_per_frame * DECODE_BLOCK_SAMPLES;
            if ((int32_t)(s0 + frame_samples - pos) <= 0) {
                // Whole frame already behind the drain (a long stall): drop it.
                sl->ready = 0;
                s->frames_dropped++;
                return done;
            }
            if ((int32_t)(s0 - (pos + CODEC_STREAM_LEAD)) > 0) return done;   // not due yet
            // Type I and raw DTS CD are different sources: no shared history.
            if (sl->codec != s->dec_codec || sl->raw != s->dec_raw) {
                cd->init(s);
                s->dec_codec = sl->codec;
                s->dec_raw = sl->raw;
            }
            if (cd->frame_begin(s, s->frames[best], sl->bytes, sl->raw != 0)) {
                sl->ready = 0;
                s->decode_errors++;
                return done;
            }
            s->dec_slot = (int8_t)best;
            s->next_block = 0;
            // This frame plays from s0, so blocks of an earlier frame stop there
            // (an early burst), and one wholly past s0 frees its buffer.
            for (int b = 0; b < CODEC_STREAM_BLOCKS; b++) {
                CodecStreamBlock *bk = &s->blk[b];
                if (!bk->valid) continue;
                uint32_t keep = s0 - bk->start;
                if ((int32_t)keep <= 0) bk->valid = 0;
                else if (keep < bk->len) bk->len = (uint16_t)keep;
            }
        }

        bool abandoned = false;
        CodecStreamSlot *sl = &s->slot[s->dec_slot];
        const CodecDesc *cd = &codec_desc[sl->codec];
        while (s->dec_slot >= 0 && done < cd->blocks_per_call) {
            uint32_t sk = sl->anchor + cd->delay + (uint32_t)s->next_block * DECODE_BLOCK_SAMPLES;
            if (codec_stream_other_codec_cuts(s, sl->codec, sk)) {
                sl->ready = 0;
                s->dec_slot = -1;
                s->frames_decoded++;
                abandoned = true;
                break;
            }
            if ((int32_t)(sk - (pos + CODEC_STREAM_LEAD)) > 0) break;   // not due yet
            // No free buffer: an early burst overlaps the previous frame's
            // last blocks (wait for the drain), or a codec switch (steal).
            int b = free_block(s);
            if (b < 0) b = steal_block(s, sl->codec);
            if (b < 0) break;
            CodecStreamBlock *bk = &s->blk[b];
            bk->valid = 0;
            if (cd->block(s, &s->blocks[b])) {
                // A failed block (AC-3 CRC-checked unpack, DTS DSYNC) and the
                // rest of its frame play as silence.
                s->decode_errors++;
                sl->ready = 0;
                s->dec_slot = -1;
                break;
            }
            done++;
            // The drain may already be inside this block after a stall; it plays
            // what is still ahead of it.  Either way the block counts as late.
            if ((int32_t)(pos - sk) > 0) s->blocks_late++;
            if ((int32_t)(sk + DECODE_BLOCK_SAMPLES - pos) > 0) {
                bk->start = sk;
                bk->len = DECODE_BLOCK_SAMPLES;
                bk->codec = sl->codec;
                AC3_PROF_VMARK(mr);
                for (int ch = 0; ch < DECODE_CH_COUNT; ch++)
                    bk->row[ch] = (int8_t)cd->channel_row(s, ch);
                AC3_PROF_VLAP(mr, AC3_PROF_ROWMAP, 1);
                bk->valid = 1;
            }
            if (++s->next_block == cd->blocks_per_frame) {
                sl->ready = 0;
                s->dec_slot = -1;
                s->frames_decoded++;
            }
        }
        if (!abandoned) return done;
    }
    return done;
}
