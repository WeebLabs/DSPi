/*
 * stock_test.c; decodes a .dts file with unmodified libdca into dts_test's
 * float32 layout (DSPi order), for the bit-exact check in run.sh.  Stock puts
 * the LFE after the channels of the output mode it picks.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include "dca.h"

static const int8_t prim_row[10][6] = {
    {-1, -1,  0, -1, -1, -1}, { 0,  1, -1, -1, -1, -1}, { 0,  1, -1, -1, -1, -1},
    { 0,  1, -1, -1, -1, -1}, { 0,  1, -1, -1, -1, -1}, { 1,  2,  0, -1, -1, -1},
    { 0,  1, -1, -1,  2,  2}, { 1,  2,  0, -1,  3,  3}, { 0,  1, -1, -1,  2,  3},
    { 1,  2,  0, -1,  3,  4},
};
static const uint8_t out_channels[] = { 1, 2, 2, 2, 2, 3, 3, 4, 4, 5 };

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "stock_test in.dts out.f32\n"); return 2; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 1; }
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    uint8_t *buf = calloc(1, n + 8);
    if (fread(buf, 1, n, f) != (size_t)n) return 1;
    fclose(f);
    FILE *out = fopen(argv[2], "wb");
    if (!out) { perror(argv[2]); return 1; }

    dca_state_t *st = dca_init(0);
    sample_t *samples = dca_samples(st);
    long pos = 0; int frames = 0;
    while (pos + 16 <= n) {
        int flags, sr, br, flen;
        int len = dca_syncinfo(st, buf + pos, &flags, &sr, &br, &flen);
        if (!len) { pos++; continue; }
        // A 14-bit frame whose length is not a whole number of words is
        // reported short; the scan below steps over the padding word.
        if (pos + len > n) break;
        int amode = flags & DCA_CHANNEL_MASK;
        flags = DCA_3F2R | DCA_LFE;
        level_t level = 1.0f;
        if (dca_frame(st, buf + pos, &flags, &level, 0.0f)) { fprintf(stderr, "frame error\n"); return 1; }
        int mode = flags & DCA_CHANNEL_MASK, lfe = (flags & DCA_LFE) != 0;
        for (int b = 0; b < dca_blocks_num(st); b++) {
            if (dca_block(st)) { fprintf(stderr, "block error\n"); return 1; }
            float inter[256 * 6];
            for (int ch = 0; ch < 6; ch++) {
                const float *src = NULL;
                if (ch == 3) src = lfe ? samples + 256 * out_channels[mode] : NULL;
                else if (prim_row[amode][ch] >= 0) src = samples + 256 * prim_row[amode][ch];
                for (int i = 0; i < 256; i++) inter[i * 6 + ch] = src ? src[i] : 0.0f;
            }
            fwrite(inter, sizeof(inter), 1, out);
        }
        frames++;
        pos += len;
    }
    fclose(out);
    printf("stock: frames=%d\n", frames);
    return 0;
}
