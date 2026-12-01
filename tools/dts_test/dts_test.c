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

// C recomputation of the generated tables (libdca's pre_calc_cosmod() and
// the fast QMF's constants), stock's InverseQ() search against the Huffman
// lookup tables for every code, the fast DCT and the bit reader.
#include "../../firmware/DSPi/dts/cosmod_tables.h"
#include "../../firmware/DSPi/dts/qmf_tables.h"
#include "../../firmware/DSPi/dts/tables_fir.h"
#include "../../firmware/DSPi/dts/tables_huffman.h"
#include "../../firmware/DSPi/dts/huff_lut.h"
#include "../../firmware/DSPi/dts/bitstream.h"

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

// parse.c's InverseQ() on a BitSrc (zeros past its end).
static unsigned src_peek(const BitSrc *b, unsigned n) {
    unsigned w = 0;
    for (unsigned i = 0; i < n; i++) {
        int p = b->pos + (int)i;
        w = (w << 1) | (p < b->len ? (b->bits >> (b->len - 1 - p)) & 1 : 0);
    }
    return w;
}

static int lut_decode(const uint16_t *lut, BitSrc *b) {
    unsigned nb = lut[0], e = lut[1 + src_peek(b, nb)];
    while (e & 0x8000) {
        b->pos += nb;
        nb = (e >> 12) & 7;
        e = lut[1 + (e & 0x0FFF) + src_peek(b, nb)];
    }
    b->pos += (e >> 8) & 15;
    return (int)(e & 0xFF) - DCA_HUFF_BIAS;
}

// Every bit string one longer than the longest code: the table must consume
// and return what stock's search does.  Each entry must also decode to itself
// (always true of the sorted tables the device build uses).
static int check_book(const huff_entry_t *h, const uint16_t *t, int self) {
    int bad = 0, maxlen = 0;
    for (int e = 0; h[e].length; e++) if (h[e].length > maxlen) maxlen = h[e].length;
    for (uint32_t n = 0; n < (1u << (maxlen + 1)); n++) {
        BitSrc s1 = { n, maxlen + 1, 0 }, s2 = s1;
        if (stock_search(h, &s1) != lut_decode(t, &s2) || s1.pos != s2.pos) bad++;
    }
    for (int e = 0; self && h[e].length; e++) {
        BitSrc s = { (uint32_t)h[e].code, h[e].length, 0 };
        if (lut_decode(t, &s) != h[e].value || s.pos != h[e].length) bad++;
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

static uint32_t g_rng = 12345;
static uint32_t rnd(void) { g_rng = g_rng * 1664525u + 1013904223u; return g_rng >> 8; }

static int same_real(dts_real_t a, double ref) { return (double)a == (double)(dts_real_t)ref && (float)a == (float)ref; }

static int check_qmf_tables(void) {
    static const double scale = 1.4142135623730951 * 32768.0;
    int bad = 0, j = 0;
    for (int n = 16; n >= 2; n /= 2)
        for (int k = 0; k < n / 2; k++, j++)
            bad += !same_real(dca_dct3_tw[j], 1.0 / (2 * cos(M_PI * (2 * k + 1) / (2 * n))));
    for (int k = 0; k < 8; k++) {
        bad += !same_real(dca_dct4_pre[k], cos(M_PI * (4 * k + 1) / 64));
        bad += !same_real(dca_dct4_pre[8 + k], sin(M_PI * (4 * k + 1) / 64));
        bad += !same_real(dca_dct4_post[k], cos(M_PI * k / 16));
        bad += !same_real(dca_dct4_post[8 + k], sin(M_PI * k / 16));
    }
    for (int k = 0; k < 16; k++) {
        bad += !same_real(dca_qmf_c1[k], 0.25 / (2 * cos((2 * k + 1) * M_PI / 128)) / scale);
        bad += !same_real(dca_qmf_c2[k], -0.25 / (2.0 * sin((2 * k + 1) * M_PI / 128)) / scale);
    }
    // The FIR in qmf.c's read order: exact copies and negations of stock's.
    for (int f = 0; f < 2; f++) {
        const dts_real_t *c = f ? fir_32bands_perfect : fir_32bands_nonperfect;
        for (int i = 0; i < 16; i++)
            for (int slot = 0; slot < 16; slot++) {
                const dts_real_t *q = dca_qmf_fir[f][i][slot], *ct = c + 64 * (slot & 7);
                bad += (q[0] != ct[i]) + (q[1] != -ct[31 - i]) + (q[2] != ct[32 + i]) + (q[3] != ct[63 - i]);
            }
    }
    return bad;
}

#ifndef DTS_STOCK_COMPAT
// The fast modulation (qmf.c) and stock's matrix products in the same type,
// both against a long double matrix: the DCT-IV A[k] of a and the DCT-III
// B[k] of b.  Errors in units of epsilon times the inputs' sum of magnitudes.
// dca_dct3_16 must also equal the recursive Lee form below bit for bit.
static void dct3_lee(dts_real_t *x, dts_real_t *t, int n, const dts_real_t *tw) {
    int h = n >> 1;
    if (n == 2) { dts_real_t g = x[0], v = x[1] * tw[0]; x[0] = g + v; x[1] = g - v; return; }
    t[0] = x[0]; t[h] = x[1];
    for (int m = 1; m < h; m++) { t[m] = x[2 * m]; t[h + m] = x[2 * m + 1] + x[2 * m - 1]; }
    dct3_lee(t, x, h, tw + h);
    dct3_lee(t + h, x, h, tw + h);
    for (int m = 0; m < h; m++) { dts_real_t g = t[m], v = t[h + m] * tw[m]; x[m] = g + v; x[n - 1 - m] = g - v; }
}

// Reference for dca_dct4_16: the same arithmetic as loops over arrays; the
// straight-line kernel must match it bit for bit.
static void dct4_loops(const dts_real_t *x, dts_real_t *X) {
    static const uint8_t bitrev[8] = { 0, 4, 2, 6, 1, 5, 3, 7 };
    const dts_real_t *pc = dca_dct4_pre, *ps = dca_dct4_pre + 8;
    const dts_real_t *qc = dca_dct4_post, *qs = dca_dct4_post + 8;
    const dts_real_t r = (dts_real_t)0.70710678118654752440;
    dts_real_t re[8], im[8];
    int j, g;
    for (j = 0; j < 8; j++) {
        dts_real_t a = x[2 * j], b = x[15 - 2 * j];
        re[j] = a * pc[j] + b * ps[j];
        im[j] = b * pc[j] - a * ps[j];
    }
    for (j = 0; j < 4; j++) {
        dts_real_t dr = re[j] - re[j + 4], di = im[j] - im[j + 4];
        re[j] += re[j + 4]; im[j] += im[j + 4]; re[j + 4] = dr; im[j + 4] = di;
    }
    {
        dts_real_t dr = re[5], di = im[5];
        re[5] = (dr + di) * r; im[5] = (di - dr) * r;
        dr = re[6]; re[6] = im[6]; im[6] = -dr;
        dr = re[7]; di = im[7];
        re[7] = (di - dr) * r; im[7] = -(dr + di) * r;
    }
    for (g = 0; g < 8; g += 4)
        for (j = 0; j < 2; j++) {
            dts_real_t dr = re[g + j] - re[g + j + 2], di = im[g + j] - im[g + j + 2];
            re[g + j] += re[g + j + 2]; im[g + j] += im[g + j + 2];
            re[g + j + 2] = j ? di : dr; im[g + j + 2] = j ? -dr : di;
        }
    for (g = 0; g < 8; g += 2) {
        dts_real_t dr = re[g] - re[g + 1], di = im[g] - im[g + 1];
        re[g] += re[g + 1]; im[g] += im[g + 1]; re[g + 1] = dr; im[g + 1] = di;
    }
    for (j = 0; j < 8; j++) {
        dts_real_t tr = re[bitrev[j]], ti = im[bitrev[j]];
        X[2 * j] = tr * qc[j] + ti * qs[j];
        X[15 - 2 * j] = tr * qs[j] - ti * qc[j];
    }
}

static double check_dct(double *matrix_worst, int *lee_bad, int *dct4_bad) {
    double worst = 0, mworst = 0;
    *lee_bad = 0;
    *dct4_bad = 0;
    for (int trial = 0; trial < 2032; trial++) {
        dts_real_t a[16], b[16], t[16], A[16];
        long double l1a = 0, l1b = 0;
        for (int i = 0; i < 16; i++) {
            if (trial < 16) { a[i] = b[i] = (i == trial) ? 1 : 0; }            // impulses
            else if (trial < 32) { a[i] = b[i] = (i == trial - 16) ? -0.37 : 0; }
            else { a[i] = (dts_real_t)((rnd() & 0xFFFF) / 32768.0 - 1.0); b[i] = (dts_real_t)((rnd() & 0xFFFF) / 32768.0 - 1.0); }
            l1a += fabsl((long double)a[i]); l1b += fabsl((long double)b[i]);
        }
        dts_real_t B[16], L[16];
        for (int i = 0; i < 16; i++) B[i] = L[i] = b[i];
        dts_real_t A4[16], Aa[16];
        dca_dct4_16(a, A);
        dct4_loops(a, A4);
        *dct4_bad += memcmp(A, A4, sizeof A) != 0;
        // In place, as x and X may alias
        memcpy(Aa, a, sizeof Aa);
        dca_dct4_16(Aa, Aa);
        *dct4_bad += memcmp(Aa, A4, sizeof Aa) != 0;
        dca_dct3_16(B);
        dct3_lee(L, t, 16, dca_dct3_tw);
        *lee_bad += memcmp(B, L, sizeof B) != 0;
        for (int k = 0; k < 16; k++) {
            long double ra = 0, rb = 0;
            for (int i = 0; i < 16; i++) {
                // Arguments reduced exactly first: cos of a large multiple of a
                // rounded pi would be the reference's own largest error.
                ra += (long double)a[i] * cosl(((2 * i + 1) * (2 * k + 1) % 128) * (long double)M_PI / 64);
                rb += (long double)b[i] * cosl((i * (2 * k + 1) % 64) * (long double)M_PI / 32);
            }
            double eps = sizeof(dts_real_t) == 8 ? 2.220446049250313e-16 : 1.1920929e-07;
            double ea = (double)(fabsl(A[k] - ra) / l1a) / eps, eb = (double)(fabsl(B[k] - rb) / l1b) / eps;
            if (ea > worst) worst = ea;
            if (eb > worst) worst = eb;
            dts_real_t ma = 0, mb = 0;
            for (int i = 0; i < 16; i++) {
                ma += a[i] * dca_cos_mod[16 * k + i];
                mb += b[i] * dca_cos_mod[256 + 16 * k + i];
            }
            ea = (double)(fabsl(ma - ra) / l1a) / eps; eb = (double)(fabsl(mb - rb) / l1b) / eps;
            if (ea > mworst) mworst = ea;
            if (eb > mworst) mworst = eb;
        }
    }
    *matrix_worst = mworst;
    return worst;
}
#endif

// Reference for dca_lfe_interpolation_fir: stock's loop on the flash tables,
// matched bit for bit on both filters, zero runs included for signed zeros.
static void lfe_ref(int sel, int ndeci, const dts_real_t *in, dts_real_t *out) {
    int factor = sel == 1 ? 128 : 64, n = 0;
    const dts_real_t *c = sel == 1 ? lfe_fir_128 : lfe_fir_64;
    for (int d = 0; d < ndeci; d++)
        for (int k = 0; k < factor; k++) {
            dts_real_t t = 0.0;
            for (int j = 0; j < 512 / factor; j++) t += in[d - j] * c[k + j * factor];
            out[n++] = t * (dts_real_t)(1.0 / 8388608.0);
        }
}

static int check_lfe(int *outputs) {
    static dca_state_t st;
    int bad = 0;
    *outputs = 0;
    for (int trial = 0; trial < 600; trial++) {
        int sel = (trial % 3 == 0) ? 1 : 2, nd = 2 * sel;
        dts_real_t in[DCA_LFE_HIST + DCA_LFE_CUR], a[256], b[256];
        for (int i = 0; i < DCA_LFE_HIST + DCA_LFE_CUR; i++) {
            int r = (int)(rnd() % 256) - 128;
            if (trial % 5 == 1 || (trial % 5 == 2 && (rnd() & 1))) r = 0;
            in[i] = (dts_real_t)r * (dts_real_t)(0.035 * (1 + rnd() % 1000));
        }
        lfe_ref(sel, nd, in + DCA_LFE_HIST, a);
        dca_lfe_interpolation_fir(&st, sel, nd, in + DCA_LFE_HIST, b);
        bad += memcmp(a, b, sizeof a) != 0;
        *outputs += 256;
    }
    return bad;
}

// The bit reader in every packing against a reference bit list: random
// get/peek sequences, zeros past the readable words, overrun only there.
static int check_bitreader(void) {
    int bad = 0;
    static dca_state_t st;
    for (int trial = 0; trial < 400; trial++) {
        int form = trial & 3, word14 = form < 2, be = form & 1;
        int nbytes = 2 * (48 + (int)(rnd() % 400));
        uint8_t *buf = calloc(1, (size_t)nbytes + 4);
        uint8_t refbits[(1024 + 4) * 8];
        int nref = 0;
        for (int w = 0; w < (nbytes + 4) / 2; w++) {
            uint32_t v = rnd() & 0xFFFF;
            if (word14) v = (v & 0x2000) ? (v | 0xC000) : (v & 0x3FFF);   // sign-extended
            buf[2 * w + !be] = (uint8_t)(v >> 8);
            buf[2 * w + be] = (uint8_t)v;
        }
        int readable_words = (nbytes + 4) / 4;
        for (int w = 0; w < 2 * readable_words; w++) {
            uint32_t v = be ? (buf[2 * w] << 8 | buf[2 * w + 1]) : (buf[2 * w + 1] << 8 | buf[2 * w]);
            for (int i = word14 ? 13 : 15; i >= 0; i--) refbits[nref++] = (v >> i) & 1;
        }
        dca_bitstream_init(&st, buf, nbytes, !word14, be);
        int pos = 0;
        while (pos < nref + 40) {
            uint32_t want = 0;
            if (rnd() & 1) {
                int n = 1 + (int)(rnd() % 16);
                for (int i = 0; i < n; i++) want = want << 1 | (pos + i < nref ? refbits[pos + i] : 0);
                if (bitstream_peek(&st, (uint32_t)n) != want) bad++;
            } else {
                int n = 1 + (int)(rnd() % 24);
                for (int i = 0; i < n; i++) want = want << 1 | (pos + i < nref ? refbits[pos + i] : 0);
                if (bitstream_get(&st, (uint32_t)n) != want) bad++;
                pos += n;
                if ((pos >= nref) != (st.overrun != 0)) bad++;
            }
        }
        free(buf);
    }
    return bad;
}

static int cmd_tables(void) {
    double ref[544];
    int i, j, k, bad = 0, hbad = 0, qbad, rbad, books = 0;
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
    qbad = check_qmf_tables();
    printf("tables (%s): cosine modulation %d of 544, fast QMF constants %d of 2127 mismatching\n",
           sizeof(dts_real_t) == 8 ? "double" : "float", bad, qbad);

    for (i = 0; i < 5; i++, books++) hbad += check_book(bitalloc_12[i], bitalloc_12_t[i], 1);
    for (i = 0; i < 5; i++, books++) hbad += check_book(scales_129[i], scales_129_t[i], 1);
    for (i = 0; i < 4; i++, books++) hbad += check_book(tmode_ref[i], tmode_t[i], TMODE_SELF);
    for (i = 0; i < 11; i++)
        for (j = 0; j < 8; j++) {
            if (!bitalloc_select[i][j] != !bitalloc_select_t[i][j]) hbad++;
            if (bitalloc_select[i][j]) { hbad += check_book(bitalloc_select[i][j], bitalloc_select_t[i][j], 1); books++; }
        }
    printf("tables: Huffman lookup %d mismatches in %d code books%s\n", hbad, books,
#ifdef DTS_STOCK_COMPAT
           " (stock compat)"
#else
           ""
#endif
           );
    rbad = check_bitreader();
    printf("tables: bit reader %d mismatches (400 random streams, all packings)\n", rbad);
    int dbad = 0;
#ifndef DTS_STOCK_COMPAT
    int lbad, d4bad;
    double mw, w = check_dct(&mw, &lbad, &d4bad);
    dbad = w > 16.0 || lbad || d4bad;
    printf("tables: fast DCT worst error %.2f epsilon x input L1, stock's matrix %.2f "
           "(limit 16, 2032 inputs)\n", w, mw);
    printf("tables: DCT-III %d of 2032 outputs differ from the recursive form\n", lbad);
    printf("tables: DCT-IV %d of 4064 transforms (2032 inputs, out of place and in place) differ from the looped form\n", d4bad);
#endif
    int lfe_n, lfe_bad = check_lfe(&lfe_n);
    printf("tables: LFE interpolation %d of 600 calls differ from stock's loop (%d outputs, both filters)\n",
           lfe_bad, lfe_n);
    return (bad || hbad || qbad || rbad || dbad || lfe_bad) ? 1 : 0;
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
