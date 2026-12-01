/*
 * carrier.h; random S/PDIF receiver word streams for the equivalence tests:
 * AC-3 and DTS type I bursts, raw DTS CD, PCM, false syncs and damaged
 * bursts, built from the vectors tools/ac3_test and tools/dts_test generate.
 */

#ifndef CARRIER_H
#define CARRIER_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../../firmware/DSPi/codec_stream.h"

static uint64_t rng_state = 1;
static uint32_t rnd(void) {
    rng_state = rng_state * 6364136223846793005ull + 1442695040888963407ull;
    return (uint32_t)(rng_state >> 33);
}
static uint32_t rnd_below(uint32_t n) { return n ? rnd() % n : 0; }

typedef struct { uint8_t *data; int bytes; } CarFrame;
typedef struct { CarFrame *f; int n; int kind; } CarSource;   // kind: 0 AC-3, 1 DTS type I, 2 DTS CD

static CarSource car_src[16];
static int car_nsrc = 0;

static void car_load(const char *path, int kind) {
    FILE *fp = fopen(path, "rb");
    if (!fp) { perror(path); exit(2); }
    fseek(fp, 0, SEEK_END); long len = ftell(fp); fseek(fp, 0, SEEK_SET);
    uint8_t *buf = calloc(1, (size_t)len + 16);
    if (fread(buf, 1, (size_t)len, fp) != (size_t)len) exit(2);
    fclose(fp);
    CarSource *s = &car_src[car_nsrc++];
    s->kind = kind;
    s->f = calloc(4096, sizeof(CarFrame));
    long pos = 0;
    while (pos + 16 <= len && s->n < 4096) {
        int n;
        if (kind == 0) { int fl, sr, br; n = ac3_decoder_frame_info(buf + pos, &fl, &sr, &br); }
        else { DtsFrameInfo fi; n = dts_decoder_frame_info(buf + pos, &fi); }
        if (!n) { pos++; continue; }
        if (pos + n > len) break;
        CarFrame *f = &s->f[s->n++];
        f->bytes = n;
        f->data = calloc(1, (size_t)n + 2);
        // Carrier words are big-endian; a DTS CD file is little-endian 16-bit.
        for (int i = 0; i < n; i++) f->data[i] = buf[pos + (kind == 2 ? (i ^ 1) : i)];
        pos += n;
    }
    free(buf);
    if (s->n == 0) { fprintf(stderr, "%s: no frames\n", path); exit(2); }
}

// Payload words, grown on demand.
static uint16_t *car_w;
static size_t car_n, car_cap;
static void car_put(uint16_t w) {
    if (car_n == car_cap) { car_cap = car_cap ? car_cap * 2 : 1 << 20; car_w = realloc(car_w, car_cap * 2); }
    car_w[car_n++] = w;
}

static void car_pcm(uint32_t words) {
    for (uint32_t i = 0; i < words; i++) {
        uint32_t r = rnd();
        // Mostly noise, some near-silence, and now and then half a preamble or DTS CD sync.
        uint16_t w = (uint16_t)r;
        if ((r >> 16) % 7 == 0) w = (uint16_t)((r >> 20) & 0xF);
        if ((r >> 16) % 97 == 1) w = (r & 1) ? IEC61937_PA : 0x1FFF;
        if ((r >> 16) % 97 == 2) w = (r & 1) ? IEC61937_PB : 0xE800;
        car_put(w);
    }
}

// One burst of each frame from source s, starting at frame `first`.
static void car_bursts(const CarSource *s, int first, int count) {
    uint32_t period = s->kind == 0 ? 1536u : 512u;
    for (int k = 0; k < count; k++) {
        const CarFrame *f = &s->f[(first + k) % s->n];
        size_t w0 = car_n;
        uint32_t r = rnd();
        int type = s->kind == 0 ? IEC61937_TYPE_AC3 : IEC61937_TYPE_DTS1;
        if (r % 41 == 0) type = IEC61937_TYPE_NULL;
        if (r % 43 == 0) type = IEC61937_TYPE_DTS2;
        int pd = f->bytes * 8;
        if ((r >> 8) % 37 == 0) pd = (int)rnd_below(65536);   // bogus length
        car_put(IEC61937_PA); car_put(IEC61937_PB);
        car_put((uint16_t)(type | ((r >> 12) % 29 == 0 ? 0x80 : 0)));
        car_put((uint16_t)pd);
        int words = (f->bytes + 1) / 2;
        int cut = (r >> 16) % 31 == 0 ? (int)rnd_below((uint32_t)words) : words;   // burst ends early
        for (int i = 0; i < cut; i++) {
            uint16_t v = (uint16_t)((f->data[2 * i] << 8) | (2 * i + 1 < f->bytes ? f->data[2 * i + 1] : 0));
            if ((r >> 20) % 23 == 0 && i == words / 2) v = IEC61937_PA;    // false preamble inside payload
            if ((r >> 20) % 23 == 0 && i == words / 2 + 1) v = IEC61937_PB;
            if ((r >> 20) % 19 == 1 && i == words / 3) v = 0x1FFF;        // false DTS CD sync inside payload
            if ((r >> 20) % 19 == 1 && i == words / 3 + 1) v = 0xE800;
            if ((r >> 20) % 19 == 1 && i == words / 3 + 2) v = 0x07F3;
            car_put(v);
        }
        // Stuffing to the period, sometimes a little early or late.
        int32_t jitter = (r >> 24) % 13 == 0 ? (int32_t)rnd_below(301) - 150 : 0;
        size_t end = w0 + 2 * period + (size_t)(2 * (int64_t)jitter);
        while (car_n < end) car_put(0);
    }
}

static void car_cd(const CarSource *s, int first, int count) {
    for (int k = 0; k < count; k++) {
        const CarFrame *f = &s->f[(first + k) % s->n];
        int skip_sync = rnd_below(53) == 0;
        for (int i = 0; i < f->bytes; i += 2)
            car_put((uint16_t)(skip_sync && i == 0 ? 0x1234 : (f->data[i] << 8) | f->data[i + 1]));
    }
}

// A random program of segments, about `target` words long.
static void car_build(size_t target) {
    car_n = 0;
    car_pcm(rnd_below(4000));
    while (car_n < target) {
        if (rnd() & 1) car_put((uint16_t)rnd());   // shift the parity of what follows
        int si = (int)rnd_below((uint32_t)car_nsrc);
        const CarSource *s = &car_src[si];
        int first = (int)rnd_below((uint32_t)s->n);
        switch (rnd() % 5) {
        case 0: car_pcm(rnd_below(20000)); break;
        case 1: {   // false DTS CD sync in PCM
            car_pcm(rnd_below(3000));
            car_put(0x1FFF); car_put(0xE800); car_put((uint16_t)(0x07F0 | (rnd() & 0xF)));
            car_pcm(rnd_below(3000));
            break;
        }
        default:
            if (s->kind == 2) car_cd(s, first, 1 + (int)rnd_below(60));
            else car_bursts(s, first, 1 + (int)rnd_below(60));
            break;
        }
    }
    car_pcm(2 * 3072 + IEC61937_HOLD_WORDS + 64);
}

// Receiver word: payload at bits 27:12, the rest of the word random.
static uint32_t car_word(size_t i) {
    return ((uint32_t)car_w[i] << 12) | (rnd() & 0xF0000FFFu);
}

static void car_load_all(const char *ac3w, const char *dtsw) {
    char p[1024];
    const char *ac3[] = { "v51_640k.ac3", "v51_448k.ac3", "v20_192k_44k1.ac3", "layout.ac3" };
    for (int i = 0; i < 4; i++) { snprintf(p, sizeof p, "%s/%s", ac3w, ac3[i]); car_load(p, 0); }
    const char *dts[] = { "v51_1509a.dts", "v40_1024.dts", "v51_754a_14be.dts" };
    for (int i = 0; i < 3; i++) { snprintf(p, sizeof p, "%s/%s", dtsw, dts[i]); car_load(p, 1); }
    const char *cd[] = { "v20_cd_14le.dts", "t20_cd_14le.dts" };
    for (int i = 0; i < 2; i++) { snprintf(p, sizeof p, "%s/%s", dtsw, cd[i]); car_load(p, 2); }
    snprintf(p, sizeof p, "%s/sw_51.ac3", dtsw); car_load(p, 0);
}

#endif
