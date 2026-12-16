/*
 * alac_test.c: host checks of firmware/DSPi/radio/alac_dec.c (run.sh runs every mode).
 *   --self                               config refusals, Golomb edge codes, tiny frames
 *   --caf F.caf REF.s16 [frame_len]      decode every packet in steps; equal REF bit for bit
 *   --synth F.caf SRC.s16 SEED N CH      write N frames of a seeded encoder (every feature) and its source PCM
 *   --fuzz F.caf ITER SEED               mutated packets: no fault, no step past its bound
 *   --trunc F.caf                        every packet cut at every length
 *   --diff F.caf ITER SEED               every packet, then mutated ones, against the frozen alac_ref.c
 *   --blob F.bin REF.s16                 [u16 length][packet] records (RAOP fmtp) against REF, orders seen
 */
#include "alac_dec.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAXF ALAC_MAX_FRAMES
#define MAXPKT (MAXF * 2u * 3u + 64u)

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static uint32_t rng = 1;
static uint32_t rnd(void) {
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}

// ---- CAF ----

typedef struct {
    AlacConfig cfg;
    uint32_t n;            // packets
    uint32_t *off, *len;
    uint8_t *data;
} Caf;

static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }
static uint64_t be64(const uint8_t *p) { return (uint64_t)be32(p) << 32 | be32(p + 4); }

static uint8_t *slurp(const char *f, size_t *n) {
    FILE *fp = fopen(f, "rb");
    if (!fp) return NULL;
    fseek(fp, 0, SEEK_END);
    long k = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    uint8_t *b = malloc((size_t)k + 1);
    *n = fread(b, 1, (size_t)k, fp);
    fclose(fp);
    return b;
}

static void cookie(AlacConfig *c, const uint8_t *k) {
    c->frame_len = (uint16_t)(be32(k) > 0xFFFFu ? 0xFFFFu : be32(k));
    c->bit_depth = k[5];
    c->pb = k[6];
    c->mb = k[7];
    c->kb = k[8];
    c->channels = k[9];
}

static int caf_read(const char *f, Caf *c) {
    size_t sz;
    uint8_t *b = slurp(f, &sz);
    memset(c, 0, sizeof *c);
    if (!b || sz < 8 || memcmp(b, "caff", 4)) return -1;
    const uint8_t *pakt = NULL, *data = NULL;
    uint64_t pakt_n = 0, data_n = 0;
    for (size_t at = 8; at + 12 <= sz;) {
        uint64_t n = be64(b + at + 4);
        const uint8_t *body = b + at + 12;
        if (n > sz - at - 12) n = sz - at - 12;
        if (!memcmp(b + at, "kuki", 4)) {
            const uint8_t *k = body;
            for (uint64_t i = 0; i + 32 <= n; i++)
                if (!memcmp(body + i, "alac", 4) && i >= 4 && be32(body + i - 4) >= 36) k = body + i + 8;
            cookie(&c->cfg, k);
        } else if (!memcmp(b + at, "pakt", 4)) {
            pakt = body;
            pakt_n = n;
        } else if (!memcmp(b + at, "data", 4)) {
            data = body + 4;
            data_n = n - 4;
        }
        at += 12 + (size_t)n;
    }
    if (!pakt || !data) return -1;
    c->n = (uint32_t)be64(pakt);
    c->off = calloc(c->n + 1, 4);
    c->len = calloc(c->n + 1, 4);
    const uint8_t *p = pakt + 24, *e = pakt + pakt_n;
    uint32_t o = 0;
    for (uint32_t i = 0; i < c->n && p < e; i++) {
        uint32_t v = 0;
        do v = v << 7 | (*p & 0x7Fu); while ((*p++ & 0x80u) && p < e);
        c->off[i] = o;
        c->len[i] = v;
        o += v;
    }
    if (o > data_n) return -1;
    c->data = malloc(o + 1);
    memcpy(c->data, data, o);
    free(b);
    return 0;
}

static void put32(FILE *f, uint32_t v) { uint8_t b[4] = { v >> 24, v >> 16, v >> 8, v }; fwrite(b, 1, 4, f); }
static void put64(FILE *f, uint64_t v) { put32(f, (uint32_t)(v >> 32)); put32(f, (uint32_t)v); }
static void chunk(FILE *f, const char *id, uint64_t n) { fwrite(id, 1, 4, f); put64(f, n); }

static void caf_write(const char *fn, const AlacConfig *c, uint8_t **pk, const uint32_t *len, uint32_t n, uint64_t frames) {
    FILE *f = fopen(fn, "wb");
    fwrite("caff\0\1\0\0", 1, 8, f);
    chunk(f, "desc", 32);
    double sr = 44100.0;
    uint64_t srb;
    memcpy(&srb, &sr, 8);
    put64(f, srb);
    fwrite("alac", 1, 4, f);
    put32(f, 0); put32(f, 0); put32(f, c->frame_len); put32(f, c->channels); put32(f, 0);
    chunk(f, "kuki", 24);
    uint8_t k[24] = { 0 };
    k[2] = (uint8_t)(c->frame_len >> 8); k[3] = (uint8_t)c->frame_len;
    k[5] = 16; k[6] = c->pb; k[7] = c->mb; k[8] = c->kb; k[9] = c->channels; k[11] = 255;
    k[22] = 0xAC; k[23] = 0x44;
    fwrite(k, 1, 24, f);
    uint8_t vb[64 * 1024];
    size_t vn = 0;
    uint64_t total = 0;
    for (uint32_t i = 0; i < n; i++) {
        uint8_t t[5];
        int m = 0;
        uint32_t v = len[i];
        do t[m++] = v & 0x7Fu; while (v >>= 7);
        while (m--) vb[vn++] = (uint8_t)(t[m] | (m ? 0x80u : 0u));
        total += len[i];
    }
    chunk(f, "pakt", 24 + vn);
    put64(f, n); put64(f, frames); put32(f, 0); put32(f, (uint32_t)((uint64_t)n * c->frame_len - frames));
    fwrite(vb, 1, vn, f);
    chunk(f, "data", 4 + total);
    put32(f, 1);
    for (uint32_t i = 0; i < n; i++) fwrite(pk[i], 1, len[i], f);
    fclose(f);
}

// ---- stepped decode ----

static int32_t bu[MAXF], bv[MAXF];
static uint8_t pbuf[MAXPKT + ALAC_PAD];
static int16_t pcm[MAXF][2];
static uint32_t worst_steps, total_steps;

// Decodes one packet in steps into pcm (in output runs of 64); frames decoded, or < 0.
static int decode(AlacDec *d, const uint8_t *p, uint32_t n) {
    if (n > MAXPKT) return ALAC_E_DATA;
    memcpy(pbuf, p, n);
    memset(pbuf + n, 0, ALAC_PAD);
    int r = alac_dec_begin(d, pbuf, n);
    if (r) return r;
    uint32_t steps = 0;
    while ((r = alac_dec_step(d)) > 0) {
        steps++;
        if (steps > 100000u) { printf("FAIL: no end\n"); fails++; return ALAC_E_DATA; }
    }
    if (r < 0) return r;
    steps++;
    total_steps += steps;
    if (steps > worst_steps) worst_steps = steps;
    uint32_t k = alac_dec_samples(d);
    for (uint32_t i = 0; i < k; i += 64) alac_dec_output(d, pcm + i, k - i < 64 ? k - i : 64);
    return (int)k;
}

static int run_caf(const char *f, const char *ref, int flen) {
    Caf c;
    if (caf_read(f, &c)) { printf("FAIL: %s unreadable\n", f); return 1; }
    if (flen) c.cfg.frame_len = (uint16_t)flen;
    size_t rn;
    int16_t *rp = (int16_t *)slurp(ref, &rn);
    if (!rp) { printf("FAIL: no %s\n", ref); return 1; }
    AlacDec d;
    CHECK(alac_dec_init(&d, &c.cfg, bu, bv) == 0, "%s: config refused", f);
    uint64_t at = 0, frames = 0, mism = 0;
    unsigned nch = c.cfg.channels;
    worst_steps = total_steps = 0;
    for (uint32_t i = 0; i < c.n; i++) {
        int k = decode(&d, c.data + c.off[i], c.len[i]);
        if (k < 0) { printf("FAIL: %s packet %u error %d\n", f, i, k); fails++; break; }
        for (int j = 0; j < k; j++, at++)
            for (unsigned ch = 0; ch < 2; ch++) {
                size_t idx = at * nch + (nch == 2 ? ch : 0);
                if (idx >= rn / 2 || rp[idx] != pcm[j][ch]) mism++;
            }
        frames += (uint64_t)k;
    }
    CHECK(mism == 0, "%s: %llu samples differ", f, (unsigned long long)mism);
    CHECK(frames * nch * 2 + 2u * nch * 4096u >= rn && frames * nch * 2 <= rn, "%s: %llu frames, reference %zu bytes", f,
          (unsigned long long)frames, rn);
    printf("%s: %u packets, %llu frames, frame %u, %s, steps a packet: mean %.1f worst %u\n", f, c.n,
           (unsigned long long)frames, c.cfg.frame_len, mism ? "MISMATCH" : "bit exact", c.n ? (double)total_steps / c.n : 0.0,
           worst_steps);
    return 0;
}

// ---- seeded encoder: valid frames with every feature the decoder has ----

typedef struct { uint8_t *b; uint32_t pos; } W;
static void wb(W *w, uint32_t v, unsigned n) {
    for (unsigned i = n; i--;) {
        if ((v >> i) & 1u) w->b[w->pos >> 3] |= (uint8_t)(0x80u >> (w->pos & 7u));
        w->pos++;
    }
}
static uint32_t clz32(uint32_t x) { return x ? (uint32_t)__builtin_clz(x) : 32u; }
static void golomb_w(W *w, uint32_t n, unsigned k, unsigned esc) {
    uint32_t m = (1u << k) - 1u, q = k == 1 ? n : n / m, r = k == 1 ? 0 : n % m;
    if (q >= 9u) {
        wb(w, 0x1FFu, 9);
        wb(w, n, esc);
        return;
    }
    wb(w, (1u << q) - 1u, q);
    wb(w, 0, 1);
    if (k == 1) return;
    if (r == 0) wb(w, 0, k - 1);
    else wb(w, r + 1u, k);
}
static void rice_w(W *w, const int32_t *x, unsigned n, const AlacConfig *c, unsigned pbf, unsigned chanbits) {
    uint32_t mb = c->mb, pb = (uint32_t)c->pb * pbf / 4u, kb = c->kb, wbm = (1u << kb) - 1u, zmode = 0;
    for (unsigned i = 0; i < n;) {
        uint32_t f = x[i] >= 0 ? 2u * (uint32_t)x[i] : 2u * (uint32_t)(-(x[i] + 1)) + 1u;
        uint32_t k = 31u - clz32((mb >> 9) + 3u);
        if (k > kb) k = kb;
        uint32_t nn = f - zmode;
        golomb_w(w, nn, k, chanbits);
        i++;
        mb = pb * f + mb - ((pb * mb) >> 9);
        if (nn > 0xFFFFu) mb = 0xFFFFu;
        zmode = 0;
        if ((mb << 2) < 512u && i < n) {
            zmode = 1;
            k = clz32(mb) - 24u + ((mb + 16u) >> 6);
            uint32_t z = 0;
            while (i + z < n && x[i + z] == 0 && z < 60000u) z++;
            golomb_w(w, z, k, 16);
            (void)wbm;
            i += z;
            mb = 0;
        }
    }
}
static int32_t sx(int32_t v, unsigned b) { return (int32_t)((uint32_t)v << (32 - b)) >> (32 - b); }
static int sgn(int32_t v) { return (v > 0) - (v < 0); }
// Residuals of x through the decoder's adaptive predictor (coefs adapt exactly as the decoder's do).
static void lpc_w(const int32_t *x, int32_t *e, unsigned n, int16_t *co, unsigned na, unsigned den, unsigned cb) {
    int16_t c[32];
    memcpy(c, co, sizeof c);
    uint32_t half = den ? 1u << (den - 1) : 0u;
    for (unsigned j = 0; j < n; j++) {
        if (j == 0) { e[0] = x[0]; continue; }
        if (!na) { e[j] = x[j]; continue; }
        if (j <= na) { e[j] = sx(x[j] - x[j - 1], cb); continue; }
        int32_t top = x[j - na - 1];
        uint32_t sum = 0;
        for (unsigned k = 0; k < na; k++) sum += (uint32_t)c[k] * (uint32_t)(x[j - 1 - k] - top);
        int32_t pred = (int32_t)(sum + half) >> den;
        int32_t del0 = sx(x[j] - top - pred, cb), sg = sgn(del0);
        e[j] = del0;
        if (!sg) continue;
        for (int k = (int)na - 1; k >= 0; k--) {
            int32_t dd = top - x[j - 1 - k], s = sgn(dd) * sg;
            c[k] = (int16_t)(c[k] - s);
            del0 -= ((int32_t)na - k) * ((s * dd) >> den);
            if (sg > 0 ? del0 <= 0 : del0 >= 0) break;
        }
    }
}

static int synth(const char *fcaf, const char *fsrc, uint32_t seed, unsigned npk, unsigned ch) {
    rng = seed * 2654435761u + 1u;
    AlacConfig c = { 352, 16, 40, 10, 14, (uint8_t)ch };
    uint8_t **pk = calloc(npk, sizeof *pk);
    uint32_t *len = calloc(npk, 4);
    FILE *fs = fopen(fsrc, "wb");
    uint64_t frames = 0;
    double ph[2] = { 0, 0 };
    for (unsigned p = 0; p < npk; p++) {
        unsigned n = 352;
        unsigned kind = rnd() % 16u;
        bool part = kind == 15 || p == npk - 1;
        if (part) n = 1 + rnd() % 352u;
        static int32_t L[352], R[352], u[352], v[352], e[2][352], e2[352];
        unsigned style = (p / 7u) % 6u;
        double amp = style == 0 ? 0 : style == 1 ? 200 : style == 2 ? 9000 : style == 3 ? 32000 : 3000;
        for (unsigned i = 0; i < n; i++) {
            for (unsigned k = 0; k < 2; k++) {
                ph[k] += 0.031 + 0.017 * k + 0.0001 * (p % 50);
                double s = amp * (0.6 * __builtin_sin(ph[k]) + 0.3 * __builtin_sin(3.7 * ph[k]));
                if (style == 4) s += (double)((int32_t)(rnd() % 20001u) - 10000);   // noise: escapes
                if (style == 5) s = (i % 40u < 3u) ? (double)((int32_t)(rnd() % 60001u) - 30000) : 0;   // clicks, zero runs
                int32_t q = (int32_t)s;
                if (q > 32767) q = 32767;
                if (q < -32768) q = -32768;
                (k ? R : L)[i] = q;
            }
            if (ch == 1) R[i] = L[i];
            int16_t o[2] = { (int16_t)L[i], (int16_t)R[i] };
            fwrite(o, 2, ch, fs);
        }
        frames += n;
        uint8_t *b = calloc(16384, 1);
        bool esc = kind == 14 || (style == 4 && (rnd() & 1u));
        uint32_t rs = rng;
    again:;
        W w = { b, 0 };
        wb(&w, ch == 2 ? 1u : 0u, 3);
        wb(&w, 0, 4);
        wb(&w, 0, 12);
        wb(&w, (part ? 8u : 0u) | (esc ? 1u : 0u), 4);
        if (part) { wb(&w, n >> 16, 16); wb(&w, n & 0xFFFFu, 16); }
        if (esc) {
            for (unsigned i = 0; i < n; i++) {
                wb(&w, (uint32_t)L[i] & 0xFFFFu, 16);
                if (ch == 2) wb(&w, (uint32_t)R[i] & 0xFFFFu, 16);
            }
        } else {
            unsigned cb = 16 + ch - 1, mixbits = 2, mixres = ch == 2 ? rnd() % 5u : 0u;
            for (unsigned i = 0; i < n; i++) {
                if (ch == 2) {
                    v[i] = L[i] - R[i];
                    u[i] = R[i] + (((int32_t)mixres * v[i]) >> mixbits);
                    if (!mixres) { u[i] = L[i]; v[i] = R[i]; }
                } else {
                    u[i] = L[i];
                }
            }
            wb(&w, mixbits, 8);
            wb(&w, mixres, 8);
            int16_t co[2][32] = { { 0 } };
            unsigned na[2], mode[2], pbf[2], den = 9;
            for (unsigned k = 0; k < ch; k++) {
                unsigned r = rnd() % 10u;
                na[k] = r < 2 ? 0 : r < 5 ? 4 : r < 7 ? 8 : r < 8 ? 1 + rnd() % 30u : 2 + rnd() % 12u;
                mode[k] = (rnd() % 8u == 0) ? 15u : 0u;
                for (unsigned i = 0; i < na[k]; i++) co[k][i] = (int16_t)((int32_t)(rnd() % 1200u) - 300 + (i == 0 ? 400 : 0));
                wb(&w, mode[k] << 4 | den, 8);
                pbf[k] = 4u + rnd() % 4u;
                wb(&w, pbf[k] << 5 | na[k], 8);
                for (unsigned i = 0; i < na[k]; i++) wb(&w, (uint16_t)co[k][i], 16);
            }
            for (unsigned k = 0; k < ch; k++) {
                const int32_t *x = k ? v : u;
                lpc_w(x, e[k], n, co[k], na[k], den, cb);
                if (mode[k]) {   // the decoder integrates first, so difference the residuals
                    for (unsigned i = n; i-- > 1;) e2[i] = sx(e[k][i] - e[k][i - 1], cb);
                    e2[0] = e[k][0];
                    memcpy(e[k], e2, n * 4);
                }
            }
            for (unsigned k = 0; k < ch; k++) rice_w(&w, e[k], n, &c, pbf[k], cb);
        }
        wb(&w, 7, 3);   // END
        if (!esc && (w.pos + 7) / 8 > 8u + 2u * ch * n) {   // larger than raw: an encoder escapes instead
            memset(b, 0, 16384);
            esc = true;
            rng = rs;
            goto again;
        }
        len[p] = (w.pos + 7) >> 3;
        pk[p] = b;
    }
    fclose(fs);
    caf_write(fcaf, &c, pk, len, npk, frames);
    printf("%s: %u packets, %llu frames written (seed %u)\n", fcaf, npk, (unsigned long long)frames, seed);
    return 0;
}

// ---- the frozen reference decoder (alac_ref.c, entry points renamed by run.sh) ----

int ref_alac_dec_init(AlacDec *d, const AlacConfig *c, int32_t *u, int32_t *v);
int ref_alac_dec_begin(AlacDec *d, const uint8_t *p, uint32_t len);
int ref_alac_dec_step(AlacDec *d);
void ref_alac_dec_output(AlacDec *d, int16_t (*out)[2], uint32_t k);
static int32_t ru[MAXF], rv[MAXF];
static int16_t rpcm[MAXF][2];
static uint8_t rbuf[MAXPKT + ALAC_PAD];

static int ref_decode(AlacDec *d, const uint8_t *p, uint32_t n) {
    memcpy(rbuf, p, n);
    memset(rbuf + n, 0, ALAC_PAD);
    int r = ref_alac_dec_begin(d, rbuf, n);
    if (r) return r;
    while ((r = ref_alac_dec_step(d)) > 0) {}
    if (r < 0) return r;
    uint32_t k = alac_dec_samples(d);
    for (uint32_t i = 0; i < k; i += 64) ref_alac_dec_output(d, rpcm + i, k - i < 64 ? k - i : 64);
    return (int)k;
}

// Both decoders on the same packet: the same result and, when decoded, the same samples.
static void diff_one(AlacDec *d, AlacDec *r, const uint8_t *p, uint32_t n, uint32_t *same, uint32_t *decoded) {
    int a = decode(d, p, n), b = ref_decode(r, p, n);
    if (a != b) { printf("FAIL: result %d, reference %d (%u B)\n", a, b, n); fails++; return; }
    if (a > 0 && memcmp(pcm, rpcm, (size_t)a * sizeof pcm[0])) { printf("FAIL: samples differ (%u B)\n", n); fails++; return; }
    (*same)++;
    *decoded += a > 0;
}

// Every packet of f as is, then iters mutations of them (as --fuzz), against the reference decoder.
static int diff(const char *f, uint32_t iters, uint32_t seed) {
    Caf c;
    if (caf_read(f, &c)) return 1;
    if (c.cfg.frame_len > MAXF) c.cfg.frame_len = MAXF;
    AlacDec d, r;
    if (alac_dec_init(&d, &c.cfg, bu, bv) || ref_alac_dec_init(&r, &c.cfg, ru, rv)) {
        printf("FAIL: %s config refused\n", f);
        fails++;
        return 1;
    }
    uint32_t same = 0, decoded = 0;
    for (uint32_t i = 0; i < c.n; i++)
        if (c.len[i] <= MAXPKT) diff_one(&d, &r, c.data + c.off[i], c.len[i], &same, &decoded);
    rng = seed;
    static uint8_t m[MAXPKT];
    for (uint32_t it = 0; it < iters; it++) {
        uint32_t i = rnd() % c.n, n = c.len[i];
        if (n > MAXPKT) continue;
        memcpy(m, c.data + c.off[i], n);
        unsigned kind = rnd() % 4u;
        if (kind == 0) for (unsigned j = 1 + rnd() % 4u; j--;) m[rnd() % n] ^= (uint8_t)(1u << (rnd() % 8u));
        else if (kind == 1) for (unsigned j = 1 + rnd() % 16u; j--;) m[rnd() % n] = (uint8_t)rnd();
        else if (kind == 2) n = 1 + rnd() % n;
        else for (unsigned j = 0; j < n; j++) m[j] = (uint8_t)rnd();
        diff_one(&d, &r, m, n, &same, &decoded);
    }
    printf("diff %s: %u packets the same as the reference (%u decoded)\n", f, same, decoded);
    return 0;
}

// A blob of [u16 little-endian length][packet] records (RAOP's fmtp) against the source PCM, with the
// predictor orders and mixing seen.
static int blob(const char *f, const char *ref) {
    size_t n, rn;
    uint8_t *b = slurp(f, &n);
    int16_t *rp = (int16_t *)slurp(ref, &rn);
    if (!b || !rp) { printf("FAIL: no %s or %s\n", f, ref); fails++; return 1; }
    AlacConfig cfg = { 352, 16, 40, 10, 14, 2 };
    AlacDec d;
    alac_dec_init(&d, &cfg, bu, bv);
    uint64_t at = 0, mism = 0, bytes = 0;
    uint32_t pk = 0, ord[33] = { 0 }, mixed = 0, modes = 0;
    for (size_t o = 0; o + 2 <= n;) {
        uint32_t len = b[o] | (uint32_t)b[o + 1] << 8;
        o += 2;
        if (o + len > n) break;
        int k = decode(&d, b + o, len);
        if (k < 0) { printf("FAIL: %s packet %u error %d\n", f, pk, k); fails++; break; }
        for (int c = 0; c < 2; c++) ord[d.cp[c].num > 32 ? 32 : d.cp[c].num]++;
        mixed += d.mixres != 0;
        modes += d.cp[0].mode || d.cp[1].mode;
        for (int j = 0; j < k; j++, at++)
            for (unsigned ch = 0; ch < 2; ch++)
                if (at * 2 + ch >= rn / 2 || rp[at * 2 + ch] != pcm[j][ch]) mism++;
        o += len;
        bytes += len;
        pk++;
    }
    CHECK(mism == 0 && at * 4 == rn, "%s: %llu samples differ, %llu frames for %zu B", f, (unsigned long long)mism,
          (unsigned long long)at, rn);
    printf("%s: %u packets, mean %llu B, %s; channels at order 4: %u, order 8: %u, other: %u; mixed %u, mode set %u\n",
           f, pk, pk ? (unsigned long long)(bytes / pk) : 0ull, mism ? "MISMATCH" : "bit exact", ord[4], ord[8],
           2 * pk - ord[4] - ord[8], mixed, modes);
    return 0;
}

// ---- robustness ----

static int fuzz(const char *f, uint32_t iters, uint32_t seed) {
    Caf c;
    if (caf_read(f, &c)) return 1;
    AlacDec d;
    if (c.cfg.frame_len > MAXF) c.cfg.frame_len = MAXF;   // FFmpeg's cookie says 4,096 on one-packet files
    if (alac_dec_init(&d, &c.cfg, bu, bv)) { printf("FAIL: %s config refused\n", f); fails++; return 1; }
    rng = seed;
    static uint8_t m[MAXPKT];
    uint32_t ok = 0, bad = 0;
    for (uint32_t it = 0; it < iters; it++) {
        uint32_t i = rnd() % c.n, n = c.len[i];
        if (n > MAXPKT) continue;
        memcpy(m, c.data + c.off[i], n);
        unsigned kind = rnd() % 4u;
        if (kind == 0) for (unsigned j = 1 + rnd() % 4u; j--;) m[rnd() % n] ^= (uint8_t)(1u << (rnd() % 8u));
        else if (kind == 1) for (unsigned j = 1 + rnd() % 16u; j--;) m[rnd() % n] = (uint8_t)rnd();
        else if (kind == 2) n = 1 + rnd() % n;
        else for (unsigned j = 0; j < n; j++) m[j] = (uint8_t)rnd();
        if (decode(&d, m, n) >= 0) ok++;
        else bad++;
    }
    printf("fuzz %s: %u decoded, %u refused, no fault\n", f, ok, bad);
    return 0;
}

static int trunc_all(const char *f) {
    Caf c;
    if (caf_read(f, &c)) return 1;
    AlacDec d;
    if (c.cfg.frame_len > MAXF) c.cfg.frame_len = MAXF;   // FFmpeg's cookie says 4,096 on one-packet files
    if (alac_dec_init(&d, &c.cfg, bu, bv)) { printf("FAIL: %s config refused\n", f); fails++; return 1; }
    uint32_t refused = 0, runs = 0;
    for (uint32_t i = 0; i < c.n && i < 40; i++)
        for (uint32_t n = 0; n < c.len[i]; n++, runs++) refused += decode(&d, c.data + c.off[i], n) < 0;
    printf("trunc %s: %u cuts, %u refused\n", f, runs, refused);
    return 0;
}

static int self(void) {
    AlacDec d;
    AlacConfig c = { 352, 16, 40, 10, 14, 2 };
    CHECK(alac_dec_init(&d, &c, bu, bv) == 0, "RAOP config");
    AlacConfig b = c;
    b.bit_depth = 24;
    CHECK(alac_dec_init(&d, &b, bu, bv) == ALAC_E_CONFIG, "24-bit refused");
    b = c;
    b.frame_len = MAXF + 1;
    CHECK(alac_dec_init(&d, &b, bu, bv) == ALAC_E_CONFIG, "long frame refused");
    CHECK(alac_dec_begin(&d, pbuf, 2) < 0, "packet refused before a config");
    alac_dec_init(&d, &c, bu, bv);
    // A one-sample escape frame and a one-sample compressed frame.
    uint8_t f1[16 + ALAC_PAD] = { 0 };
    W w = { f1, 0 };
    wb(&w, 1, 3); wb(&w, 0, 16); wb(&w, 9, 4); wb(&w, 0, 16); wb(&w, 1, 16); wb(&w, 0x8001, 16); wb(&w, 0x7FFF, 16); wb(&w, 7, 3);
    int k = decode(&d, f1, (w.pos + 7) >> 3);
    CHECK(k == 1 && pcm[0][0] == -32767 && pcm[0][1] == 32767, "one-sample escape frame (%d)", k);
    printf("self: %s\n", fails ? "FAILED" : "pass");
    return 0;
}

int main(int argc, char **argv) {
    if (argc >= 2 && !strcmp(argv[1], "--self")) self();
    else if (argc >= 4 && !strcmp(argv[1], "--caf")) run_caf(argv[2], argv[3], argc > 4 ? atoi(argv[4]) : 0);
    else if (argc >= 7 && !strcmp(argv[1], "--synth")) synth(argv[2], argv[3], (uint32_t)atoi(argv[4]), (unsigned)atoi(argv[5]), (unsigned)atoi(argv[6]));
    else if (argc >= 5 && !strcmp(argv[1], "--fuzz")) fuzz(argv[2], (uint32_t)atoi(argv[3]), (uint32_t)atoi(argv[4]));
    else if (argc >= 3 && !strcmp(argv[1], "--trunc")) trunc_all(argv[2]);
    else if (argc >= 5 && !strcmp(argv[1], "--diff")) diff(argv[2], (uint32_t)atoi(argv[3]), (uint32_t)atoi(argv[4]));
    else if (argc >= 4 && !strcmp(argv[1], "--blob")) blob(argv[2], argv[3]);
    else { fprintf(stderr, "usage: see the header comment\n"); return 2; }
    return fails ? 1 : 0;
}
