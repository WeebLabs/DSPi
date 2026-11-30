/*
 * asan_fuzz.c; damage fuzz of the shipped float DTS decoder, built with
 * AddressSanitizer and UBSan by run.sh.  Each damaged frame sits in an
 * allocation of exactly its length plus the 4-byte slack and is decoded as
 * codec_stream.c's dts_begin and dts_block do; every block must be finite.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include "../../firmware/DSPi/dts/dts_decoder.h"

static uint32_t g_rng;
static uint32_t rnd(void) { g_rng ^= g_rng << 13; g_rng ^= g_rng >> 17; g_rng ^= g_rng << 5; return g_rng; }

typedef struct { const uint8_t *p; int len; } Frame;

static DtsDecoder g_dec;
static DtsAdpcmHistory g_hist;
static DtsBlock g_blk;

int main(int argc, char **argv) {
    if (argc < 4) { fprintf(stderr, "asan_fuzz seed frames_per_vector vector.dts [...]\n"); return 2; }
    g_rng = (uint32_t)strtoul(argv[1], NULL, 0) | 1;
    int per = atoi(argv[2]);
    long tried = 0, begun = 0, ok_blocks = 0, bad_blocks = 0, nonfinite = 0;
    for (int v = 3; v < argc; v++) {
        FILE *f = fopen(argv[v], "rb");
        if (!f) { perror(argv[v]); return 1; }
        fseek(f, 0, SEEK_END);
        long n = ftell(f);
        fseek(f, 0, SEEK_SET);
        uint8_t *data = calloc(1, (size_t)n + 16);
        if (fread(data, 1, (size_t)n, f) != (size_t)n) return 1;
        fclose(f);
        Frame frames[512];
        int nf = 0;
        for (long pos = 0; pos + DTS_HEADER_BYTES <= n && nf < 512;) {
            DtsFrameInfo fi;
            int len = dts_decoder_frame_info(data + pos, &fi);
            if (!len || pos + len > n) { pos++; continue; }
            frames[nf++] = (Frame){ data + pos, len };
            pos += len;
        }
        dts_decoder_init(&g_dec, &g_hist);
        for (int it = 0; it < per && nf; it++) {
            const Frame *fr = &frames[rnd() % nf];
            uint8_t work[4096 + 8];
            memcpy(work, fr->p, (size_t)fr->len);
            for (int i = fr->len; i < (int)sizeof(work); i++) work[i] = (uint8_t)rnd();
            // Damage after the sync word (6 bytes covers the 14-bit form).
            int kind = (int)(rnd() % 4), hits = 1 + (int)(rnd() % 8);
            for (int h = 0; kind && h < hits; h++) {
                int at = 6 + (int)(rnd() % (uint32_t)(fr->len - 6));
                if (kind == 1) work[at] ^= (uint8_t)(1u << (rnd() % 8));
                else if (kind == 2) work[at] = (uint8_t)rnd();
                else for (int i = 0; i < 8 && at + i < fr->len; i++) work[at + i] = (uint8_t)rnd();
            }
            if ((rnd() & 63) == 0) dts_decoder_init(&g_dec, &g_hist);
            tried++;
            DtsFrameInfo fi;
            int len = dts_decoder_frame_info(work, &fi);
            if (len == 0 || len > fr->len || fi.sample_blocks != 16 ||
                (fi.sample_rate != 44100u && fi.sample_rate != 48000u))
                continue;
            uint8_t *buf = malloc((size_t)len + 4);
            memcpy(buf, work, (size_t)len + 4);
            if (dts_decoder_frame_begin(&g_dec, buf) == 0) {
                begun++;
                for (int b = 0; b < DTS_BLOCKS_PER_FRAME; b++) {
                    if (dts_decoder_block(&g_dec, &g_blk)) { bad_blocks++; break; }
                    ok_blocks++;
                    for (int r = 0; r < DTS_BLOCK_ROWS; r++)
                        for (int i = 0; i < DTS_BLOCK_SAMPLES; i++)
                            if (!isfinite(g_blk[r][i])) { nonfinite++; r = DTS_BLOCK_ROWS; break; }
                }
            }
            free(buf);
        }
        free(data);
    }
    printf("%s sanitizer fuzz: %ld damaged frames, %ld begun, %ld blocks decoded, %ld rejected, %ld non-finite\n",
           nonfinite ? "FAIL" : "PASS", tried, begun, ok_blocks, bad_blocks, nonfinite);
    return nonfinite ? 1 : 0;
}
