/*
 * drain_test.c; codec_stream_drain() against a frozen copy of the zero-fill-
 * then-overwrite drain it replaced, bit for bit over every output word.
 * drain_test [iterations] [seed]
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../../firmware/DSPi/codec_stream.h"

static uint64_t rng_state;
static uint32_t rnd(void) {
    rng_state = rng_state * 6364136223846793005ull + 1442695040888963407ull;
    return (uint32_t)(rng_state >> 33);
}
static int32_t rnd_range(int32_t lo, int32_t hi) { return lo + (int32_t)(rnd() % (uint32_t)(hi - lo + 1)); }

// Reference: codec_stream_drain() as of eaed143.
static void drain_ref(CodecStream *s, uint32_t n, float *const out[DECODE_CH_COUNT],
                      const float gain[DECODE_CH_COUNT]) {
    const uint32_t pos = s->pos;
    for (int ch = 0; ch < DECODE_CH_COUNT; ch++)
        for (uint32_t k = 0; k < n; k++) out[ch][k] = 0.0f;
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
    for (int b = 0; b < CODEC_STREAM_BLOCKS; b++)
        if (s->blk[b].valid && (int32_t)(s->blk[b].start + s->blk[b].len - s->pos) <= 0)
            s->blk[b].valid = 0;
}

#define MAXN 1100
#define GUARD 8

int main(int argc, char **argv) {
    long iters = argc > 1 ? atol(argv[1]) : 2000000;
    rng_state = argc > 2 ? strtoull(argv[2], NULL, 0) : 1;
    static DecodeBlock blocks[CODEC_STREAM_BLOCKS];
    for (int b = 0; b < CODEC_STREAM_BLOCKS; b++)
        for (int r = 0; r < DECODE_BLOCK_ROWS; r++)
            for (int i = 0; i < DECODE_BLOCK_SAMPLES; i++) {
                // Signed values including -0.0, so a zero written in place of a sample shows.
                uint32_t u = rnd(); float f; memcpy(&f, &u, 4);
                blocks[b][r][i] = (i % 97 == 3) ? -0.0f : (f != f ? 1.0f : f);
            }
    long fails = 0, both = 0, partial = 0, missing_row = 0, overlap = 0, empty = 0, wrapped = 0;
    long samples = 0;
    for (long it = 0; it < iters; it++) {
        CodecStream a, b;
        memset(&a, 0, sizeof a);
        a.blocks = blocks;
        // Read positions around the 32-bit wrap as well as small ones.
        a.pos = (rnd() & 3) == 0 ? 0xFFFFFF00u + (rnd() & 0x1FF) : rnd();
        uint32_t n;
        switch (rnd() & 3) {
        case 0: n = rnd() % 8; break;
        case 1: n = (uint32_t)rnd_range(1, 300); break;
        case 2: n = (uint32_t)(48u * rnd_range(1, 8)); break;
        default: n = (uint32_t)rnd_range(0, MAXN); break;
        }
        int nvalid = 0;
        for (int k = 0; k < CODEC_STREAM_BLOCKS; k++) {
            CodecStreamBlock *bk = &a.blk[k];
            bk->valid = (rnd() % 5) != 0;
            nvalid += bk->valid;
            int32_t off;
            switch (rnd() % 4) {
            case 0: off = rnd_range(-300, 0); break;             // started before this call
            case 1: off = rnd_range(0, (int32_t)n + 10); break;  // starts inside
            case 2: off = k ? (int32_t)a.blk[0].start - (int32_t)a.pos + a.blk[0].len
                            : rnd_range(-256, (int32_t)n); break; // abutting block 0
            default: off = rnd_range(-600, (int32_t)n + 600); break;
            }
            bk->start = a.pos + (uint32_t)off;
            bk->len = (uint16_t)((rnd() & 1) ? DECODE_BLOCK_SAMPLES : rnd_range(1, DECODE_BLOCK_SAMPLES));
            bk->codec = (uint8_t)(1 + (rnd() & 1));
            for (int ch = 0; ch < DECODE_CH_COUNT; ch++) {
                bk->row[ch] = (int8_t)((rnd() % 6) == 0 ? -1 : rnd_range(0, DECODE_BLOCK_ROWS - 1));
                missing_row += bk->row[ch] < 0;
            }
        }
        // Classify the case for the coverage summary.
        int32_t lo[2], hi[2]; int act[2];
        for (int k = 0; k < 2; k++) {
            int32_t d0 = (int32_t)(a.blk[k].start - a.pos);
            lo[k] = d0 > 0 ? d0 : 0;
            hi[k] = d0 + a.blk[k].len; if (hi[k] > (int32_t)n) hi[k] = (int32_t)n;
            act[k] = a.blk[k].valid && lo[k] < hi[k];
            if (act[k] && (lo[k] > 0 || hi[k] < (int32_t)n)) partial++;
        }
        if (act[0] && act[1]) { both++; if (lo[0] < hi[1] && lo[1] < hi[0]) overlap++; }
        if (!act[0] && !act[1]) empty++;
        if (a.pos > 0xFFFFF000u) wrapped++;
        (void)nvalid;
        b = a;

        float gain[DECODE_CH_COUNT];
        for (int ch = 0; ch < DECODE_CH_COUNT; ch++) gain[ch] = (float)rnd_range(-4000, 4000) / 1024.0f;
        static float ba[DECODE_CH_COUNT][MAXN + GUARD], bb[DECODE_CH_COUNT][MAXN + GUARD];
        uint32_t fill = rnd() | 1u;
        for (int ch = 0; ch < DECODE_CH_COUNT; ch++)
            for (int i = 0; i < MAXN + GUARD; i++) { memcpy(&ba[ch][i], &fill, 4); memcpy(&bb[ch][i], &fill, 4); }
        float *oa[DECODE_CH_COUNT], *ob[DECODE_CH_COUNT];
        for (int ch = 0; ch < DECODE_CH_COUNT; ch++) { oa[ch] = ba[ch]; ob[ch] = bb[ch]; }
        drain_ref(&a, n, oa, gain);
        codec_stream_drain(&b, n, ob, gain);
        samples += n;
        if (memcmp(ba, bb, sizeof ba) || memcmp(&a, &b, sizeof a)) {
            if (fails++ < 5) printf("  FAIL iter %ld n=%u pos=%08x\n", it, n, a.pos);
        }
    }
    printf("drain: %ld calls, %ld frames, both blocks %ld, partial %ld, overlap %ld, "
           "none %ld, missing rows %ld, near wrap %ld, mismatches %ld\n",
           iters, samples, both, partial, overlap, empty, missing_row, wrapped, fails);
    printf(fails ? "FAIL\n" : "PASS\n");
    return fails ? 1 : 0;
}
