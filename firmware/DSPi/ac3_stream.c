/*
 * ac3_stream.c; see ac3_stream.h.
 */

#include "ac3_stream.h"
#include <string.h>

#if PICO_RP2350
#include "config.h"
#include "input_capture_arena.h"
#define AC3_STREAM_HOT DSP_TIME_CRITICAL
_Static_assert(INPUT_ARENA_AC3_FRAME_BYTES == AC3_STREAM_FRAME_BYTES, "arena frame size");
_Static_assert(INPUT_ARENA_AC3_BLOCKS == AC3_STREAM_BLOCKS, "arena block count");
_Static_assert(INPUT_ARENA_AC3_BLOCK_ROWS == AC3_BLOCK_ROWS, "arena block rows");
_Static_assert(INPUT_ARENA_AC3_BLOCK_SAMPLES == AC3_BLOCK_SAMPLES, "arena block length");
#else
#define AC3_STREAM_HOT
#endif

void ac3_stream_init(Ac3Stream *s, uint8_t (*frames)[AC3_STREAM_FRAME_BYTES],
                     Ac3Block *blocks, Ac3Decoder *dec) {
    memset(s, 0, sizeof(*s));
    s->frames = frames;
    s->blocks = blocks;
    s->dec = dec;
    ac3_stream_reset(s);
}

void ac3_stream_reset(Ac3Stream *s) {
    memset(s->slot, 0, sizeof(s->slot));
    memset(s->blk, 0, sizeof(s->blk));
    s->cap_left = 0;
    s->cap_pos = 0;
    s->cap_slot = 0;
    s->dec_slot = -1;
    s->next_block = 0;
    s->active = false;
    // pos and pending_anchor survive: a preamble straddling the reset must
    // still anchor its frame in the coordinates the poll keeps feeding.
    ac3_decoder_init(s->dec);
}

AC3_STREAM_HOT
void ac3_stream_capture_event(Ac3Stream *s, const Iec61937Detector *d,
                              uint8_t phase_before, uint32_t frame_pos) {
    if (phase_before == 0 && d->phase == 1) {
        // Pb just matched: this frame holds the preamble.
        s->pending_anchor = frame_pos;
        return;
    }
    if (!(phase_before == 2 && d->phase == 0)) return;
    // Pd just captured.  Only AC-3 bursts with a sane length are queued.
    if (d->data_type != IEC61937_TYPE_AC3) return;
    // Pc bit 7 means the source knows the payload is bad: leave it silent.
    if (d->pc_error) { s->decode_errors++; return; }
    uint32_t bytes = d->pd / 8u;
    if (bytes < AC3_HEADER_BYTES || bytes > AC3_MAX_FRAME_BYTES) return;
    int free_slot = -1;
    for (int i = 0; i < AC3_STREAM_SLOTS; i++)
        if (!s->slot[i].ready && i != s->dec_slot) { free_slot = i; break; }
    if (free_slot < 0) { s->frames_dropped++; return; }
    s->cap_slot = (uint8_t)free_slot;
    s->cap_pos = 0;
    s->cap_left = (uint16_t)((d->pd + 15u) / 16u);
    s->slot[free_slot].anchor = s->pending_anchor;
    s->slot[free_slot].bytes = (uint16_t)bytes;
}

AC3_STREAM_HOT
void ac3_stream_capture_done(Ac3Stream *s) {
    s->slot[s->cap_slot].ready = 1;
    s->active = true;
}

AC3_STREAM_HOT
void ac3_stream_drain(Ac3Stream *s, uint32_t n, float *const out[AC3_CH_COUNT],
                      const float gain[AC3_CH_COUNT]) {
    const uint32_t pos = s->pos;
    for (int ch = 0; ch < AC3_CH_COUNT; ch++)
        for (uint32_t k = 0; k < n; k++) out[ch][k] = 0.0f;
    // Blocks never overlap (frame_begin cuts an older frame's blocks at the
    // new frame's start), so each covered sample is written once more here.
    // Positions wrap: offsets are taken relative to pos and compared signed.
    for (int b = 0; b < AC3_STREAM_BLOCKS; b++) {
        const Ac3StreamBlock *bk = &s->blk[b];
        if (!bk->valid) continue;
        int32_t d0 = (int32_t)(bk->start - pos);
        int32_t lo = d0 > 0 ? d0 : 0;
        int32_t hi = d0 + (int32_t)bk->len;
        if (hi > (int32_t)n) hi = (int32_t)n;
        if (lo >= hi) continue;
        for (int ch = 0; ch < AC3_CH_COUNT; ch++) {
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
    for (int b = 0; b < AC3_STREAM_BLOCKS; b++)
        if (s->blk[b].valid && (int32_t)(s->blk[b].start + s->blk[b].len - s->pos) <= 0)
            s->blk[b].valid = 0;
}

// Some sources send the AC-3 bytes swapped within each 16-bit word; the
// sync word tells which, and the decoder wants big-endian.
static void fix_byte_order(uint8_t *buf, uint32_t bytes) {
    if (buf[0] == 0x77 && buf[1] == 0x0B) {
        for (uint32_t i = 0; i + 1 < bytes; i += 2) {
            uint8_t t = buf[i]; buf[i] = buf[i + 1]; buf[i + 1] = t;
        }
    }
}

// A block buffer the drain has finished with, or -1.
static int free_block(const Ac3Stream *s) {
    for (int b = 0; b < AC3_STREAM_BLOCKS; b++) {
        const Ac3StreamBlock *bk = &s->blk[b];
        if (!bk->valid || (int32_t)(bk->start + bk->len - s->pos) <= 0) return b;
    }
    return -1;
}

int ac3_stream_decode_due(Ac3Stream *s, int max_blocks) {
    int done = 0;
    uint32_t pos = s->pos;

    if (s->dec_slot < 0) {
        int best = -1;
        for (int i = 0; i < AC3_STREAM_SLOTS; i++) {
            if (!s->slot[i].ready) continue;
            if (best < 0 || (int32_t)(s->slot[i].anchor - s->slot[best].anchor) < 0) best = i;
        }
        if (best < 0) return 0;
        Ac3StreamSlot *sl = &s->slot[best];
        uint32_t s0 = sl->anchor + AC3_STREAM_DELAY;
        if ((int32_t)(s0 + AC3_FRAME_SAMPLES - pos) <= 0) {
            // Whole frame already behind the drain (a long stall): drop it.
            sl->ready = 0;
            s->frames_dropped++;
            return 0;
        }
        if ((int32_t)(s0 - (pos + AC3_STREAM_LEAD)) > 0) return 0;   // not due yet
        uint8_t *buf = s->frames[best];
        fix_byte_order(buf, sl->bytes);
        // The sync check alone passes a frame mangled by a FIFO overrun, and
        // liba52 would then unpack it as full-scale noise: insist on the CRCs.
        int flags, sr, br;
        int len = ac3_decoder_frame_info(buf, &flags, &sr, &br);
        if (len == 0 || len > (int)sl->bytes || a52_crc(buf, len) ||
            ac3_decoder_frame_begin(s->dec, buf)) {
            sl->ready = 0;
            s->decode_errors++;
            return 0;
        }
        s->dec_slot = (int8_t)best;
        s->next_block = 0;
        // This frame plays from s0, so blocks of an earlier frame stop there
        // (an early burst), and one wholly past s0 frees its buffer.
        for (int b = 0; b < AC3_STREAM_BLOCKS; b++) {
            Ac3StreamBlock *bk = &s->blk[b];
            if (!bk->valid) continue;
            uint32_t keep = s0 - bk->start;
            if ((int32_t)keep <= 0) bk->valid = 0;
            else if (keep < bk->len) bk->len = (uint16_t)keep;
        }
    }

    while (s->dec_slot >= 0 && done < max_blocks) {
        Ac3StreamSlot *sl = &s->slot[s->dec_slot];
        uint32_t sk = sl->anchor + AC3_STREAM_DELAY + (uint32_t)s->next_block * AC3_BLOCK_SAMPLES;
        if ((int32_t)(sk - (pos + AC3_STREAM_LEAD)) > 0) break;   // not due yet
        // No free buffer only happens when an early burst overlaps the
        // previous frame's last blocks: wait for the drain to free one.
        int b = free_block(s);
        if (b < 0) break;
        Ac3StreamBlock *bk = &s->blk[b];
        bk->valid = 0;
        if (ac3_decoder_block(s->dec, &s->blocks[b])) {
            s->decode_errors++;
            sl->ready = 0;
            s->dec_slot = -1;
            break;
        }
        done++;
        // The drain may already be inside this block after a stall; it plays
        // what is still ahead of it.  Either way the block counts as late.
        if ((int32_t)(pos - sk) > 0) s->blocks_late++;
        if ((int32_t)(sk + AC3_BLOCK_SAMPLES - pos) > 0) {
            bk->start = sk;
            bk->len = AC3_BLOCK_SAMPLES;
            for (int ch = 0; ch < AC3_CH_COUNT; ch++)
                bk->row[ch] = (int8_t)ac3_decoder_channel_row(s->dec, ch);
            bk->valid = 1;
        }
        if (++s->next_block == AC3_BLOCKS_PER_FRAME) {
            sl->ready = 0;
            s->dec_slot = -1;
            s->frames_decoded++;
        }
    }
    return done;
}
