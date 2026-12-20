// Host checks of firmware/DSPi/radio/aptx_dec.c, driven by run.sh. Modes: cmp (bit exact against ffmpeg's
// S32 output, block and stream API), drop (bytes removed, relock), cover (table indices never used),
// sum (FNV-1a digest for DIAG.APTX_BENCH) and fuzz (ASan and UBSan); arguments in main().
#include "aptx_dec.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint8_t *load(const char *path, size_t *n) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(2); }
    fseek(f, 0, SEEK_END);
    long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *p = malloc(len ? (size_t)len : 1u);
    if (!p || fread(p, 1, (size_t)len, f) != (size_t)len) { fprintf(stderr, "%s: read failed\n", path); exit(2); }
    fclose(f);
    *n = (size_t)len;
    return p;
}

static void save(const char *path, const void *p, size_t n) {
    FILE *f = fopen(path, "wb");
    if (!f || fwrite(p, 1, n, f) != n) { perror(path); exit(2); }
    fclose(f);
}

static uint32_t fnv(uint32_t h, const void *p, size_t n) {
    const uint8_t *b = p;
    for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 16777619u; }
    return h;
}

static uint32_t rng_state = 1;
static uint32_t rng(void) {
    rng_state ^= rng_state << 13; rng_state ^= rng_state >> 17; rng_state ^= rng_state << 5;
    return rng_state;
}

// Block API over whole blocks; returns pairs and counts parity failures.
static size_t decode_blocks(bool hd, const uint8_t *in, size_t n, int32_t *out, unsigned *bad) {
    static AptxDec d;
    aptx_dec_init(&d, hd);
    size_t bs = hd ? APTX_HD_BLOCK : APTX_BLOCK, pairs = 0;
    *bad = 0;
    for (size_t i = 0; i + bs <= n; i += bs, pairs += APTX_PAIRS)
        if (!aptx_dec_block(&d, in + i, out + 2 * pairs)) (*bad)++;
    return pairs;
}

// Stream API in chunks of 1 to maxchunk bytes, output room a random whole number of blocks.
static size_t decode_stream(AptxDec *d, bool hd, const uint8_t *in, size_t n, int32_t *out, unsigned maxchunk) {
    aptx_dec_init(d, hd);
    size_t i = 0, pairs = 0;
    while (i < n) {
        unsigned c = 1u + rng() % maxchunk;
        if (c > n - i) c = (unsigned)(n - i);
        unsigned off = 0;
        while (off < c) {
            unsigned used, room = APTX_PAIRS * (1u + rng() % 8u);
            pairs += aptx_dec_stream(d, in + i + off, c - off, out + 2 * pairs, room, &used);
            off += used;
        }
        i += c;
    }
    return pairs;
}

static int cmp_ref(const char *tag, const int32_t *ours, size_t pairs, const int32_t *ref, size_t ref_pairs) {
    if (pairs != ref_pairs) {
        printf("FAIL %s: %zu pairs, ffmpeg %zu\n", tag, pairs, ref_pairs);
        return 1;
    }
    size_t bad = 0, first = 0;
    for (size_t i = 0; i < 2 * pairs; i++)
        if ((uint32_t)ours[i] << 8 != (uint32_t)ref[i]) { if (!bad++) first = i; }
    if (bad) {
        printf("FAIL %s: %zu of %zu samples differ, first at pair %zu ch %zu (ours %d, ffmpeg %d)\n", tag, bad,
               2 * pairs, first / 2, first % 2, ours[first], ref[first] / 256);
        return 1;
    }
    return 0;
}

static int mode_cmp(bool hd, const char *in_path, const char *ref_path) {
    size_t n, rn;
    uint8_t *in = load(in_path, &n);
    int32_t *ref = (int32_t *)(void *)load(ref_path, &rn);
    size_t cap = (n / (hd ? 6 : 4) + 8) * APTX_PAIRS;
    int32_t *out = calloc(2 * cap, sizeof *out), *out2 = calloc(2 * cap, sizeof *out2);
    unsigned bad;
    size_t pairs = decode_blocks(hd, in, n, out, &bad);
    int fail = cmp_ref("block API", out, pairs, ref, rn / 8);
    if (bad) { printf("FAIL block API: %u parity failures on a clean stream\n", bad); fail = 1; }
    static AptxDec d;
    for (unsigned maxchunk = 1; maxchunk <= 997; maxchunk = maxchunk * 7 + 3) {
        size_t p2 = decode_stream(&d, hd, in, n, out2, maxchunk);
        if (p2 != pairs || memcmp(out, out2, pairs * 8) || d.st.sync_errors || d.st.relocks) {
            printf("FAIL stream API, chunks up to %u: %zu pairs, %u sync errors, %u relocks\n", maxchunk, p2,
                   d.st.sync_errors, d.st.relocks);
            fail = 1;
        }
    }
    int32_t peak = 0;
    for (size_t i = 0; i < 2 * pairs; i++) peak = abs(out[i]) > peak ? abs(out[i]) : peak;
    printf("%s %s: %zu pairs, peak %d, digest 0x%08x\n", fail ? "FAIL" : "ok  ", in_path, pairs, peak,
           fnv(2166136261u, out, pairs * 8));
    return fail;
}

// Drops n bytes at byte at, decodes the result one byte per call, and checks the loss, the relock and
// the audio before the drop. Writes the stream from the relock and our audio after it for ffmpeg.
static int mode_drop(bool hd, const char *in_path, const char *ref_path, size_t at, size_t n_drop,
                     const char *tail_path, const char *ours_path) {
    size_t n, rn;
    uint8_t *in = load(in_path, &n);
    int32_t *ref = (int32_t *)(void *)load(ref_path, &rn);
    size_t bs = hd ? 6 : 4, m = n - n_drop;
    uint8_t *cut = malloc(m);
    memcpy(cut, in, at);
    memcpy(cut + at, in + at + n_drop, n - at - n_drop);
    size_t cap = (m / bs + 8) * APTX_PAIRS;
    int32_t *out = calloc(2 * cap, sizeof *out);
    static AptxDec d;
    aptx_dec_init(&d, hd);
    size_t pairs = 0, lost_pair = 0;
    for (size_t i = 0; i < m; i++) {
        unsigned used, e0 = d.st.sync_errors;
        pairs += aptx_dec_stream(&d, cut + i, 1, out + 2 * pairs, (unsigned)(cap - pairs), &used);
        if (used != 1) { printf("FAIL drop: a 1-byte call used %u\n", used); return 1; }
        if (d.st.sync_errors != e0 && !lost_pair) lost_pair = pairs;
    }
    int fail = 0;
    size_t good = at / bs * APTX_PAIRS;   // whole blocks before the drop decode as in the clean stream
    if (cmp_ref("before the drop", out, good, ref, good)) fail = 1;
    if (d.st.relocks != 1 || d.st.sync_errors != 1) {
        printf("FAIL drop %zu at %zu: %u sync errors, %u relocks (expected 1 and 1)\n", n_drop, at,
               d.st.sync_errors, d.st.relocks);
        fail = 1;
    }
    size_t lock = d.st.lock_at, blocks_lost = lock > at ? (lock - at) / bs : 0;
    if (lock < at || blocks_lost > 64) {
        printf("FAIL drop %zu at %zu: relock at byte %zu\n", n_drop, at, lock);
        fail = 1;
    }
    // The audio after the relock is the stream from lock_at on, decoded from a fresh state.
    size_t tail = (m - lock) / bs * bs;
    save(tail_path, cut + lock, tail);
    // Every block from the relock on is good, so the audio after it is the last tail / bs blocks.
    size_t first_after = pairs - tail / bs * APTX_PAIRS;
    save(ours_path, out + 2 * first_after, (pairs - first_after) * 8);
    printf("%s drop %zu B at byte %zu: lost after %zu garbage pairs, relock at byte %zu (%zu blocks after "
           "the drop), %u B skipped\n", fail ? "FAIL" : "ok  ", n_drop, at, lost_pair - good, lock, blocks_lost,
           d.st.skipped);
    return fail;
}

static int mode_cover(bool hd, int argc, char **argv) {
    static const unsigned size[2][4] = { { 64, 8, 2, 4 }, { 256, 32, 8, 16 } };
    for (int a = 0; a < argc; a++) {
        size_t n;
        uint8_t *in = load(argv[a], &n);
        int32_t *out = calloc(2 * (n / 4 + 8) * APTX_PAIRS, sizeof *out);
        unsigned bad;
        decode_blocks(hd, in, n, out, &bad);
        free(in);
        free(out);
    }
    static const char *const names[4] = { "LF", "MLF", "MHF", "HF" };
    unsigned total = 0, missed = 0;
    for (unsigned b = 0; b < 4; b++) {
        char list[2048] = "";
        size_t len = 0;
        for (unsigned i = 0; i < size[hd][b]; i++) {
            total++;
            if (aptx_dec_cover[hd][b][i]) continue;
            missed++;
            if (len < sizeof list - 16) len += (size_t)snprintf(list + len, sizeof list - len, " %u", i);
        }
        if (len) printf("  %s %s: never used:%s\n", hd ? "HD" : "aptX", names[b], list);
    }
    printf("%s table coverage: %u of %u indices used\n", hd ? "aptX HD" : "aptX", total - missed, total);
    return 0;
}

static int mode_sum(bool hd, const char *in_path) {
    size_t n;
    uint8_t *in = load(in_path, &n);
    int32_t *out = calloc(2 * (n / 4 + 8) * APTX_PAIRS, sizeof *out);
    unsigned bad;
    size_t pairs = decode_blocks(hd, in, n, out, &bad);
    printf("%08x %zu %zu %u\n", fnv(2166136261u, out, pairs * 8), n / (hd ? 6 : 4), n, bad);
    return bad != 0;
}

static int mode_fuzz(uint32_t seed, unsigned rounds) {
    static AptxDec d;
    static uint8_t buf[4096];
    static int32_t out[2 * 4096];
    rng_state = seed ? seed : 1;
    unsigned relocks = 0;
    for (unsigned r = 0; r < rounds; r++) {
        bool hd = rng() & 1;
        size_t n = 1 + rng() % sizeof buf;
        for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)rng();
        if (rng() & 1) {
            // Plant a valid-looking sync pattern so the decoder relocks onto garbage now and then.
            unsigned bs = hd ? 6 : 4, o = rng() % bs, sh = hd ? 3 : 5;
            for (unsigned k = 0; o + k * bs + bs <= n; k++) {
                unsigned want = (k % 8) == 7;
                buf[o + k * bs] = (uint8_t)((buf[o + k * bs] & ~(1u << sh)) | ((buf[o + k * bs + bs / 2] >> sh & 1u) ^ want) << sh);
            }
        }
        aptx_dec_init(&d, hd);
        size_t i = 0;
        while (i < n) {
            unsigned c = 1 + rng() % 300, used;
            if (c > n - i) c = (unsigned)(n - i);
            unsigned off = 0;
            while (off < c) {
                unsigned room = APTX_PAIRS * (rng() % 64);
                aptx_dec_stream(&d, buf + i + off, c - off, out, room, &used);
                off += used;
                if (!used && room < APTX_PAIRS) {
                    // No room and nothing taken is allowed; give room next time.
                    aptx_dec_stream(&d, buf + i + off, c - off, out, 64 * APTX_PAIRS, &used);
                    off += used;
                }
            }
            i += c;
        }
        relocks += d.st.relocks;
        for (unsigned k = 0; k < 2 * 4096; k++)
            if (out[k] < -(1 << 23) || out[k] >= (1 << 23)) { printf("FAIL fuzz: sample out of 24 bits\n"); return 1; }
    }
    printf("ok   fuzz: %u rounds, %u relocks onto planted patterns, no fault\n", rounds, relocks);
    return 0;
}

int main(int argc, char **argv) {
    if (argc >= 5 && !strcmp(argv[1], "cmp")) return mode_cmp(atoi(argv[2]) != 0, argv[3], argv[4]);
    if (argc >= 9 && !strcmp(argv[1], "drop"))
        return mode_drop(atoi(argv[2]) != 0, argv[3], argv[4], strtoul(argv[5], 0, 0), strtoul(argv[6], 0, 0),
                         argv[7], argv[8]);
    if (argc >= 4 && !strcmp(argv[1], "cover")) return mode_cover(atoi(argv[2]) != 0, argc - 3, argv + 3);
    if (argc >= 4 && !strcmp(argv[1], "sum")) return mode_sum(atoi(argv[2]) != 0, argv[3]);
    if (argc >= 4 && !strcmp(argv[1], "fuzz")) return mode_fuzz(strtoul(argv[2], 0, 0), strtoul(argv[3], 0, 0));
    fprintf(stderr, "usage: see the head of aptx_test.c\n");
    return 2;
}
