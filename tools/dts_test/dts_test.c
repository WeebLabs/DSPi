/*
 * dts_test.c; host harness for the ported DTS core decoder (firmware/DSPi/dts):
 * decode to float32 in DSPi order with a checksum, generated table checks and
 * host timing.  See README.md and run.sh.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <time.h>
#include "../../firmware/DSPi/dts/dts_decoder.h"

#ifndef M_PI
#define M_PI 3.1415926535897932384626433832795029
#endif

// FNV-1a over the float bit patterns of every output sample, in DSPi order.
static uint32_t fnv1a(uint32_t h, const void *p, size_t n) {
    const uint8_t *b = p;
    for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 16777619u; }
    return h;
}

static uint8_t *read_file(const char *path, size_t *len) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return NULL; }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    // 4 bytes of slack: the bit reader fetches whole words past the frame.
    uint8_t *buf = calloc(1, (size_t)n + 8);
    if (fread(buf, 1, (size_t)n, f) != (size_t)n) { perror(path); free(buf); fclose(f); return NULL; }
    fclose(f);
    *len = (size_t)n;
    return buf;
}

static DtsDecoder g_dec;
static DtsAdpcmHistory g_hist;
// Two alternating block buffers, NaN-filled before each decode with
// g_poison: any sample dts_decoder_block() leaves unwritten breaks the checksum.
static DtsBlock g_blk[2];
static int g_poison, g_raw, g_dialnorm, g_nohash;

static int decode_stream(const uint8_t *buf, size_t len, FILE *out, uint32_t *checksum,
                         int max_frames, int *errors) {
    DtsDecoder *dec = &g_dec;
    dts_decoder_init(dec, &g_hist);
    dec->raw = g_raw != 0;
    dec->dialnorm_apply = g_dialnorm != 0;
    size_t pos = 0;
    int frames = 0;
    uint32_t h = 2166136261u;
    *errors = 0;
    while (pos + DTS_HEADER_BYTES <= len && (max_frames <= 0 || frames < max_frames)) {
        DtsFrameInfo info;
        int n = dts_decoder_frame_info(buf + pos, &info);
        if (n == 0) { pos++; continue; }
        if (pos + (size_t)n > len) break;
        if (dts_decoder_frame_begin(dec, buf + pos)) { (*errors)++; pos += n; continue; }
        for (int b = 0; b < DTS_BLOCKS_PER_FRAME; b++) {
            DtsBlock *blk = &g_blk[b & 1];
            if (g_nohash) { if (dts_decoder_block(dec, blk)) (*errors)++; continue; }
            if (g_poison) {
                for (int r = 0; r < DTS_BLOCK_ROWS; r++)
                    for (int i = 0; i < DTS_BLOCK_SAMPLES; i++) (*blk)[r][i] = (dts_real_t)NAN;
            }
            if (dts_decoder_block(dec, blk)) { (*errors)++; break; }
            float inter[DTS_BLOCK_SAMPLES * DECODE_CH_COUNT];
            for (int ch = 0; ch < DECODE_CH_COUNT; ch++) {
                int row = dts_decoder_channel_row(dec, ch);
                for (int i = 0; i < DTS_BLOCK_SAMPLES; i++)
                    inter[i * DECODE_CH_COUNT + ch] = row < 0 ? 0.0f : (float)(*blk)[row][i];
            }
            // Rows past the frame's channels must be written (zero) too.
            for (int r = 0; r < DTS_BLOCK_ROWS; r++)
                for (int i = 0; i < DTS_BLOCK_SAMPLES; i++)
                    if ((*blk)[r][i] != (*blk)[r][i]) { (*errors)++; r = DTS_BLOCK_ROWS; break; }
            h = fnv1a(h, inter, sizeof(inter));
            if (out) fwrite(inter, sizeof(inter), 1, out);
        }
        frames++;
        pos += n;
    }
    *checksum = h;
    return frames;
}

static int cmd_decode(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "decode <in.dts> [out.f32] [--raw] [--dialnorm] [--frames N]\n"); return 2; }
    const char *outpath = NULL;
    int max_frames = 0;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--raw")) g_raw = 1;
        else if (!strcmp(argv[i], "--dialnorm")) g_dialnorm = 1;
        else if (!strcmp(argv[i], "--frames") && i + 1 < argc) max_frames = atoi(argv[++i]);
        else outpath = argv[i];
    }
    size_t len;
    uint8_t *buf = read_file(argv[1], &len);
    if (!buf) return 1;
    g_poison = 1;
    FILE *out = outpath ? fopen(outpath, "wb") : NULL;
    if (outpath && !out) { perror(outpath); return 1; }
    uint32_t sum; int errors;
    int frames = decode_stream(buf, len, out, &sum, max_frames, &errors);
    if (out) fclose(out);
    DtsFrameInfo info = {0};
    dts_decoder_frame_info(buf, &info);
    printf("frames=%d errors=%d sample_rate=%u bit_rate=%u amode=%u lfe=%u word14=%u be=%u "
           "frame_bytes=%u acmod=0x%02x dng_db=%u checksum=0x%08x\n",
           frames, errors, (unsigned)info.sample_rate, (unsigned)info.bit_rate, info.amode, info.lfe,
           info.word14, info.big_endian, info.frame_bytes, info.acmod_flags, g_dec.dng_db, sum);
    free(buf);
    return (errors || frames == 0) ? 1 : 0;
}

// C recomputation of the generated tables: libdca's pre_calc_cosmod(), and
// stock's InverseQ() search against the Huffman tries for every code.
#include "../../firmware/DSPi/dts/cosmod_tables.h"
#include "../../firmware/DSPi/dts/tables_huffman.h"
#include "../../firmware/DSPi/dts/huff_tries.h"

typedef struct { uint32_t bits; int len, pos; } BitSrc;   // MSB-first
static int bit_next(BitSrc *b) { return b->pos < b->len ? (b->bits >> (b->len - 1 - b->pos++)) & 1 : 0; }

static int stock_search(const huff_entry_t *huff, BitSrc *b) {
    int value = 0, length = 0, j;
    while (1) {
        length++;
        value = (value << 1) | bit_next(b);
        for (j = 0; huff[j].length != 0 && huff[j].length < length; j++);
        if (huff[j].length == 0) break;
        for (; huff[j].length == length; j++)
            if (huff[j].code == value) return huff[j].value;
    }
    return 0;   // stock's fall-through value
}

static int trie_decode(const int16_t *t, BitSrc *b) {
    int c = 0;
    while ((c = t[2 * c + bit_next(b)]) >= 0);
    return c + DCA_HUFF_LEAF;
}

// Every bit string one longer than the longest code: the trie must consume
// and return what stock's search does.  Each entry must also decode to itself
// (always true of the sorted tables the device build uses).
static int check_book(const huff_entry_t *h, const int16_t *t, int self) {
    int bad = 0, maxlen = 0;
    for (int e = 0; h[e].length; e++) if (h[e].length > maxlen) maxlen = h[e].length;
    for (uint32_t n = 0; n < (1u << (maxlen + 1)); n++) {
        BitSrc s1 = { n, maxlen + 1, 0 }, s2 = s1;
        if (stock_search(h, &s1) != trie_decode(t, &s2) || s1.pos != s2.pos) bad++;
    }
    for (int e = 0; self && h[e].length; e++) {
        BitSrc s = { (uint32_t)h[e].code, h[e].length, 0 };
        if (trie_decode(t, &s) != h[e].value || s.pos != h[e].length) bad++;
    }
    return bad;
}

#ifdef DTS_STOCK_COMPAT
// Stock's order of the two transient tables tables_huffman.h sorts.
static const huff_entry_t stock_b_4[] = { {2, 2, 0}, {3, 6, 1}, {3, 7, 2}, {1, 0, 3}, {0, 0, 0} };
static const huff_entry_t stock_c_4[] = { {3, 6, 0}, {3, 7, 1}, {1, 0, 2}, {2, 2, 3}, {0, 0, 0} };
static const huff_entry_t *const tmode_ref[] = { bitalloc_a_4, stock_b_4, stock_c_4, bitalloc_d_4 };
#define TMODE_SELF 0
#else
#define tmode_ref tmode
#define TMODE_SELF 1
#endif

static int cmd_tables(void) {
    double ref[544];
    int i, j, k, bad = 0, hbad = 0, books = 0;
    for (j = 0, k = 0; k < 16; k++)
        for (i = 0; i < 16; i++) ref[j++] = cos((2 * i + 1) * (2 * k + 1) * M_PI / 64);
    for (k = 0; k < 16; k++)
        for (i = 0; i < 16; i++) ref[j++] = cos((i) * (2 * k + 1) * M_PI / 32);
    for (k = 0; k < 16; k++) ref[j++] = 0.25 / (2 * cos((2 * k + 1) * M_PI / 128));
    for (k = 0; k < 16; k++) ref[j++] = -0.25 / (2.0 * sin((2 * k + 1) * M_PI / 128));
    for (i = 0; i < 544; i++) {
        // Both forms: the double literal exactly, and its float rounding.
        if ((double)dca_cos_mod[i] != (double)(dts_real_t)ref[i]) bad++;
        if ((float)dca_cos_mod[i] != (float)ref[i]) bad++;
    }
    printf("tables (%s): cosine modulation %d mismatching entries of 544\n",
           sizeof(dts_real_t) == 8 ? "double" : "float", bad);

    for (i = 0; i < 5; i++, books++) hbad += check_book(bitalloc_12[i], bitalloc_12_t[i], 1);
    for (i = 0; i < 5; i++, books++) hbad += check_book(scales_129[i], scales_129_t[i], 1);
    for (i = 0; i < 4; i++, books++) hbad += check_book(tmode_ref[i], tmode_t[i], TMODE_SELF);
    for (i = 0; i < 11; i++)
        for (j = 0; j < 8; j++) {
            if (!bitalloc_select[i][j] != !bitalloc_select_t[i][j]) hbad++;
            if (bitalloc_select[i][j]) { hbad += check_book(bitalloc_select[i][j], bitalloc_select_t[i][j], 1); books++; }
        }
    printf("tables: Huffman tries %d mismatches in %d codebooks%s\n", hbad, books,
#ifdef DTS_STOCK_COMPAT
           " (stock compat)"
#else
           ""
#endif
           );
    return (bad || hbad) ? 1 : 0;
}

static int cmd_bench(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "bench <in.dts> [passes]\n"); return 2; }
    int passes = argc > 2 ? atoi(argv[2]) : 20;
    size_t len;
    uint8_t *buf = read_file(argv[1], &len);
    if (!buf) return 1;
    // With the checksum and interleave, as ac3_test's bench does, then without.
    for (g_nohash = 0; g_nohash < 2; g_nohash++) {
        uint32_t sum; int errors, frames = 0;
        struct timespec t0, t1;
        clock_gettime(CLOCK_MONOTONIC, &t0);
        for (int p = 0; p < passes; p++) frames += decode_stream(buf, len, NULL, &sum, 0, &errors);
        clock_gettime(CLOCK_MONOTONIC, &t1);
        double us = (t1.tv_sec - t0.tv_sec) * 1e6 + (t1.tv_nsec - t0.tv_nsec) / 1e3;
        double audio_s = (double)frames * DTS_FRAME_SAMPLES / g_dec.sample_rate;
        printf("host%s: %d frames in %.0f us, %.1f us/frame, %.0f us per second of audio\n",
               g_nohash ? " (decode only)" : " (with checksum)", frames, us, us / frames, us / audio_s);
    }
    free(buf);
    return 0;
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: dts_test decode|tables|bench ...\n"); return 2; }
    if (!strcmp(argv[1], "decode")) return cmd_decode(argc - 1, argv + 1);
    if (!strcmp(argv[1], "tables")) return cmd_tables();
    if (!strcmp(argv[1], "bench")) return cmd_bench(argc - 1, argv + 1);
    fprintf(stderr, "unknown command %s\n", argv[1]);
    return 2;
}
