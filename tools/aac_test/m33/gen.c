// Host side of m33_check.sh. "gen in.bin fuzz file.aac...": the raw frames of each ADTS file as
// records, then fuzz frames with flipped bits. "gen -d in.bin exp.bin": decodes them on the C path.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void run_stream(const uint8_t *in, size_t n);

static FILE *g_out;
static uint8_t g_buf[1u << 24];
static size_t g_len;

void emit(const void *p, size_t n)
{
    fwrite(p, 1, n, g_out);
}

static void rec(unsigned sfi, unsigned chans, const uint8_t *p, unsigned len)
{
    uint8_t h[4] = { (uint8_t)sfi, (uint8_t)chans, (uint8_t)len, (uint8_t)(len >> 8) };
    fwrite(h, 1, 4, g_out);
    fwrite(p, 1, len, g_out);
}

// Writes one ADTS file's frames; with fuzz, writes that many damaged copies of its frames instead.
static int adts(const char *path, unsigned fuzz, uint32_t *seed)
{
    FILE *f = fopen(path, "rb");
    if (!f)
        return -1;
    g_len = fread(g_buf, 1, sizeof g_buf, f);
    fclose(f);
    size_t at = 0, frames = 0;
    unsigned sfi = 0, chans = 0;
    uint8_t tmp[8192];
    while (at + 9 <= g_len && g_buf[at] == 0xFF && (g_buf[at + 1] & 0xF6) == 0xF0) {
        const uint8_t *h = g_buf + at;
        unsigned hl = (h[1] & 1) ? 7 : 9, flen = ((h[3] & 3u) << 11) | (unsigned)h[4] << 3 | h[5] >> 5;
        if (flen < hl || at + flen > g_len)
            break;
        if (frames == 0) {
            sfi = (h[2] >> 2) & 15u;
            chans = ((h[2] & 1u) << 2) | h[3] >> 6;
            rec(sfi, chans, 0, 0);
        }
        unsigned len = flen - hl;
        if (!fuzz) {
            rec(sfi, chans, h + hl, len);
        } else if (frames < fuzz && len <= sizeof tmp) {
            memcpy(tmp, h + hl, len);
            *seed = *seed * 1664525u + 1013904223u;
            for (unsigned k = 0, nb = 1 + (*seed >> 28); k < nb; k++) {
                *seed = *seed * 1664525u + 1013904223u;
                unsigned bit = (*seed >> 8) % (len * 8u);
                tmp[bit >> 3] ^= (uint8_t)(0x80u >> (bit & 7u));
            }
            rec(sfi, chans, tmp, len);
        }
        frames++;
        at += flen;
    }
    return (int)frames;
}

int main(int argc, char **argv)
{
    if (argc == 4 && !strcmp(argv[1], "-d")) {
        FILE *f = fopen(argv[2], "rb");
        g_out = fopen(argv[3], "wb");
        if (!f || !g_out)
            return 1;
        g_len = fread(g_buf, 1, sizeof g_buf, f);
        fclose(f);
        run_stream(g_buf, g_len);
        fclose(g_out);
        return 0;
    }
    if (argc < 4)
        return 2;
    g_out = fopen(argv[1], "wb");
    unsigned fuzz = (unsigned)atoi(argv[2]);
    uint32_t seed = 7;
    for (int i = 3; i < argc; i++) {
        int n = adts(argv[i], 0, &seed);
        if (n <= 0) {
            fprintf(stderr, "gen: no ADTS frames in %s\n", argv[i]);
            return 1;
        }
        printf("gen: %s, %d frames\n", argv[i], n);
    }
    if (fuzz && adts(argv[3], fuzz, &seed) > 0)
        printf("gen: %u fuzz frames from %s\n", fuzz, argv[3]);
    fclose(g_out);
    return 0;
}
