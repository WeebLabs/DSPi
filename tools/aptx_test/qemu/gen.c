// Host side of m33_check.sh. gen [-full] in.bin <a.aptx|a.aptx_hd>... writes the records; gen -d in.bin
// exp.bin decodes them with the host decoder. Default: each vector cut to 3,000 blocks, whole and with
// bytes dropped. -full: whole vectors, run.sh's drop cases, a drop in every vector, then fuzz records.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

void run_stream(const uint8_t *in, size_t n);

static FILE *g_out;
void emit(const void *p, size_t n) { fwrite(p, 1, n, g_out); }

static void rec(FILE *f, unsigned hd, unsigned chunk, const uint8_t *b, size_t len) {
    uint8_t h[6] = { (uint8_t)hd, (uint8_t)chunk, (uint8_t)len, (uint8_t)(len >> 8), (uint8_t)(len >> 16),
                     (uint8_t)(len >> 24) };
    fwrite(h, 1, 6, f);
    fwrite(b, 1, len, f);
}

// The same bytes with k gone at byte at, in chunks of chunk bytes.
static void rec_drop(FILE *f, unsigned hd, unsigned chunk, const uint8_t *b, size_t len, size_t at, unsigned k) {
    static uint8_t cut[1u << 18];
    if (at + k >= len) return;
    memcpy(cut, b, at);
    memcpy(cut + at, b + at + k, len - at - k);
    rec(f, hd, chunk, cut, len - k);
}

static uint32_t rng_state = 1;
static uint32_t rng(void) {
    rng_state ^= rng_state << 13; rng_state ^= rng_state >> 17; rng_state ^= rng_state << 5;
    return rng_state;
}

// Garbage, half of it with a planted sync pattern, as aptx_test.c fuzz builds it.
static void fuzz(FILE *f, unsigned rounds) {
    static uint8_t buf[4096];
    for (unsigned r = 0; r < rounds; r++) {
        unsigned hd = rng() & 1;
        size_t n = 1 + rng() % sizeof buf;
        for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)rng();
        if (rng() & 1) {
            unsigned bs = hd ? 6 : 4, o = rng() % bs, sh = hd ? 3 : 5;
            for (unsigned k = 0; o + k * bs + bs <= n; k++) {
                unsigned want = (k % 8) == 7;
                buf[o + k * bs] = (uint8_t)((buf[o + k * bs] & ~(1u << sh)) |
                                            ((buf[o + k * bs + bs / 2] >> sh & 1u) ^ want) << sh);
            }
        }
        rec(f, hd, 1 + rng() % 251, buf, n);
    }
}

int main(int argc, char **argv) {
    if (argc == 4 && !strcmp(argv[1], "-d")) {
        FILE *f = fopen(argv[2], "rb");
        if (!f) return 2;
        fseek(f, 0, SEEK_END);
        long n = ftell(f);
        fseek(f, 0, SEEK_SET);
        uint8_t *in = malloc((size_t)n);
        if (!in || fread(in, 1, (size_t)n, f) != (size_t)n) return 2;
        g_out = fopen(argv[3], "wb");
        run_stream(in, (size_t)n);
        fclose(g_out);
        return 0;
    }
    int full = argc > 1 && !strcmp(argv[1], "-full");
    if (argc < 3 + full) return 2;
    FILE *o = fopen(argv[1 + full], "wb");
    for (int a = 2 + full; a < argc; a++) {
        unsigned hd = strstr(argv[a], "aptx_hd") != NULL, bs = hd ? 6 : 4;
        FILE *f = fopen(argv[a], "rb");
        if (!f) { perror(argv[a]); return 2; }
        static uint8_t buf[1u << 18];
        size_t len = fread(buf, 1, full ? sizeof buf : 3000u * bs, f);
        fclose(f);
        rec(o, hd, 0, buf, len);
        rec_drop(o, hd, 1 + (unsigned)(a * 37) % 251u, buf, len, 4001, 1 + (unsigned)a % 5u);
        if (full && (strstr(argv[a], "music_48000") || strstr(argv[a], "sweep_44100")))
            for (unsigned k = 1; k <= 5; k++) rec_drop(o, hd, 1, buf, len, 40000 + 1237 * k, k);
    }
    if (full) fuzz(o, 3000);
    fclose(o);
    return 0;
}
