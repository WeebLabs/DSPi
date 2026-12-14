/*
 * sbc_test.c: host tests of firmware/DSPi/radio/sbc_dec.c (run.sh builds it with ASan and UBSan).
 *
 *   sbc_test                      every configuration through the reference encoder and decoder
 *   sbc_test --ffmpeg F.sbc D.s16 O.s16 CH   ffmpeg-encoded F, ffmpeg's decode D, original O
 *   sbc_test --bench-header OUT   writes the bench frames header for DIAG.SBC_BENCH
 *   sbc_test --digest             only the matrix, then its output digest (run.sh compares builds)
 *
 * The firmware decoder must match the reference exactly on everything parsed (header, CRC,
 * scale factors, joint flags, bit allocation, every quantised sample) and within a PCM
 * tolerance after the filter bank, where fixed and floating point legitimately differ.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sbc_dec.h"
#include "sbc_ref.h"
#include "../radio_test/test_util.h"

#define MAX_FRAMES 400

static SbcDec g_dec, g_dec16;
static uint32_t g_digest = 2166136261u;   // FNV-1a over every matrix output: SBC_WIDE must match
static uint16_t g_q[16][2][8];
static int32_t g_s[16][2][8];
static void hook(uint8_t blk, uint8_t ch, uint8_t sb, uint16_t q, int32_t s) {
    g_q[blk][ch][sb] = q;
    g_s[blk][ch][sb] = s;
}

static uint32_t g_rng = 12345;
static uint32_t rnd(void) {
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}

static const int k_rates[4] = { 16000, 32000, 44100, 48000 };

// Chirp 30 Hz to 18 kHz at -3 dBFS, then white noise at -10 dBFS, independent per channel.
static void make_signal(int16_t *pcm, int n, int chs, int rate) {
    double ph[2] = { 0, 0.5 };
    for (int i = 0; i < n; i++)
        for (int ch = 0; ch < chs; ch++) {
            double v;
            if (i < n / 2) {
                double t = (double)i / (n / 2), f = 30.0 * pow(18000.0 / 30.0 * (rate > 30000 ? 1.0 : 0.4), t);
                ph[ch] += 2 * M_PI * f * (ch ? 1.01 : 1.0) / rate;
                v = 0.707 * sin(ph[ch]);
            } else {
                v = ((double)(rnd() & 0xFFFF) / 32768.0 - 1.0) * 0.316 * 1.7;
            }
            long s = lround(v * 32767.0);
            pcm[i * chs + ch] = (int16_t)(s > 32767 ? 32767 : s < -32768 ? -32768 : s);
        }
}

typedef struct { double sig, err, maxerr; } Acc;
static double snr(const Acc *a) { return a->err > 0 ? 10 * log10(a->sig / a->err) : 200.0; }

// One configuration: encode, decode both ways, compare. Returns the fixed-vs-float SNR.
static double run_cfg(const SbcRefCfg *c, int frames, double *codec_snr, double *maxerr) {
    int M = c->subbands, B = c->blocks, chs = c->mode ? 2 : 1, spf = M * B, n = spf * frames;
    int16_t *pcm = calloc((size_t)(n * chs), sizeof *pcm);
    double *ref = calloc((size_t)(n * chs), sizeof *ref);
    int32_t *o0 = calloc((size_t)n, sizeof *o0), *o1 = calloc((size_t)n, sizeof *o1);
    make_signal(pcm, n, chs, k_rates[c->freq]);
    SbcRefEnc e;
    SbcRefDec rd;
    sbc_ref_enc_init(&e, c);
    sbc_ref_dec_init(&rd);
    sbc_dec_reset(&g_dec);
    sbc_dec_reset(&g_dec16);
    int bad16 = 0;
    Acc fx = { 0, 0, 0 }, cd = { 0, 0, 0 };
    uint8_t fr[SBC_FRAME_MAX + 8];
    for (int f = 0; f < frames; f++) {
        int len = sbc_ref_encode(&e, pcm + f * spf * chs, fr);
        CHECK(len == sbc_ref_frame_len(c) && len <= (int)SBC_FRAME_MAX, "frame length %d", len);
        int rch = 0;
        int rn = sbc_ref_decode(&rd, fr, len, ref + f * spf * chs, &rch);
        CHECK(rn == spf && rch == chs, "reference decode %d", rn);
        memset(g_q, 0xFF, sizeof g_q);
        // Whole frames, and block by block for odd frames (both paths must agree).
        int got;
        if (f & 1) {
            got = sbc_dec_begin(&g_dec, fr, (uint16_t)len);
            for (int b = 0; got > 0 && sbc_dec_block(&g_dec, o0 + f * spf + b * M, o1 + f * spf + b * M); b++) {
            }
            got = got > 0 ? spf : got;
        } else {
            got = sbc_dec_frame(&g_dec, fr, (uint16_t)len, o0 + f * spf, chs == 2 ? o1 + f * spf : NULL);
        }
        CHECK(got == spf, "firmware decode %d (cfg f%d b%d m%d a%d s%d bp%d)", got, c->freq, B, c->mode,
              c->alloc, M, c->bitpool);
        const SbcHdr *h = &g_dec.h;
        CHECK(h->freq == c->freq && h->blocks == B && h->mode == c->mode && h->alloc == c->alloc &&
              h->subbands == M && h->bitpool == c->bitpool && h->len == len, "header");
        int bad = 0;
        for (int ch = 0; ch < chs; ch++)
            for (int s = 0; s < M; s++) {
                bad += g_dec.bits[ch][s] != rd.bits[ch][s];
                bad += g_dec.sf[ch][s] != rd.sf[ch][s];
            }
        for (int s = 0; s + 1 < M && c->mode == 3; s++) bad += ((g_dec.join >> s) & 1) != rd.join[s];
        for (int b = 0; b < B; b++)
            for (int ch = 0; ch < chs; ch++)
                for (int s = 0; s < M; s++) {
                    uint16_t want = rd.bits[ch][s] ? rd.q[b][ch][s] : 0;
                    bad += g_q[b][ch][s] != want;
                }
        CHECK(bad == 0, "parse mismatch %d in frame %d (cfg f%d b%d m%d a%d s%d bp%d)", bad, f, c->freq, B,
              c->mode, c->alloc, M, c->bitpool);
        // The PCM16 path is the Q31 one rounded half up and saturated, mono doubled.
        int16_t lr[2 * SBC_MAX_SB];
        CHECK(sbc_dec_begin(&g_dec16, fr, (uint16_t)len) == len, "PCM16 decoder begin");
        for (int b = 0; sbc_dec_block16(&g_dec16, lr); b++)
            for (int i = 0; i < M; i++) {
                const int32_t q[2] = { o0[f * spf + b * M + i], o1[f * spf + b * M + i] };
                for (int ch = 0; ch < 2; ch++) {
                    int32_t v = ((q[chs == 2 ? ch : 0] >> 15) + 1) >> 1;
                    bad16 += lr[2 * i + ch] != (v > 32767 ? 32767 : v < -32768 ? -32768 : v);
                }
            }
        for (int i = 0; i < spf; i++)
            for (int ch = 0; ch < chs; ch++) {
                uint32_t v = (uint32_t)(ch ? o1 : o0)[f * spf + i];
                for (int k = 0; k < 4; k++) g_digest = (g_digest ^ ((v >> (8 * k)) & 0xFFu)) * 16777619u;
            }
    }
    CHECK(bad16 == 0, "PCM16 path differs in %d samples (cfg f%d b%d m%d a%d s%d bp%d)", bad16, c->freq, B, c->mode,
          c->alloc, M, c->bitpool);
    // Fixed against float on the PCM16 scale, after the first frame (both start from silence).
    for (int i = spf; i < n; i++)
        for (int ch = 0; ch < chs; ch++) {
            double r = ref[i * chs + ch], x = (ch ? o1 : o0)[i] / 65536.0;
            if (r > 32767) r = 32767;
            if (r < -32768) r = -32768;
            fx.sig += r * r;
            fx.err += (x - r) * (x - r);
            if (fabs(x - r) > fx.maxerr) fx.maxerr = fabs(x - r);
        }
    // Codec SNR over the chirp half (white noise at bitpool 53 is legitimately near 15 dB): float
    // decode against the input, which the filter banks delay by 10M - M + 1.
    int delay = 9 * M + 1;
    for (int i = 2 * spf; i + delay < n / 2; i++)
        for (int ch = 0; ch < chs; ch++) {
            double a = pcm[i * chs + ch], b = ref[(i + delay) * chs + ch];
            cd.sig += a * a;
            cd.err += (a - b) * (a - b);
        }
    *codec_snr = snr(&cd);
    *maxerr = fx.maxerr;
    free(pcm);
    free(ref);
    free(o0);
    free(o1);
    return snr(&fx);
}

static void matrix(void) {
    static const int pools[] = { 2, 19, 35, 53, 0 };   // 0: the largest the mode allows
    int cfgs = 0;
    double worst_fx = 1e9, worst_max = 0, best_codec = 0;
    for (int freq = 0; freq < 4; freq++)
        for (int mode = 0; mode < 4; mode++)
            for (int M = 4; M <= 8; M += 4)
                for (int B = 4; B <= 16; B += 4)
                    for (int alloc = 0; alloc < 2; alloc++)
                        for (unsigned pi = 0; pi < sizeof pools / sizeof pools[0]; pi++) {
                            // 16 and 32 kHz: one block count and the common bitpools are enough.
                            if (freq < 2 && (B != 16 || pi == 0 || pi == 2)) continue;
                            int cap = (mode < 2 ? 16 : 32) * M, bp = pools[pi] ? pools[pi] : (cap > 250 ? 250 : cap);
                            if (bp > cap) continue;
                            SbcRefCfg c = { freq, B, mode, alloc, M, bp };
                            double cs = 0, mx = 0;
                            double s = run_cfg(&c, freq < 2 ? 60 : 120, &cs, &mx);
                            cfgs++;
                            if (s < worst_fx) worst_fx = s;
                            if (mx > worst_max) worst_max = mx;
                            if (cs > best_codec) best_codec = cs;
                            CHECK(s >= 95.0, "fixed vs float %.1f dB (cfg f%d b%d m%d a%d s%d bp%d)", s, freq, B, mode,
                                  alloc, M, bp);
                            CHECK(mx <= 1.5, "fixed vs float max error %.2f LSB", mx);
                            // A bitpool that spends 16 bits on every subband leaves only the filter bank.
                            if (pools[pi] == 0 && (mode == 2 || mode == 3) == 0 && M * 16 == bp)
                                CHECK(cs >= 60.0, "codec SNR at full bitpool %.1f dB", cs);
                            if (bp >= 53 && mode >= 2)
                                CHECK(cs >= 20.0, "codec SNR %.1f dB at bitpool %d", cs, bp);
                        }
    printf("matrix: %d configurations, worst fixed vs float %.1f dB, worst max error %.3f LSB16, best codec SNR %.1f dB\n",
           cfgs, worst_fx, worst_max, best_codec);
    printf("matrix digest 0x%08X (SBC_WIDE %d)\n", g_digest, SBC_WIDE);
}

// The common phone stream: 44.1 kHz joint stereo, 8 subbands, 16 blocks, loudness, bitpool 53.
static void phone_case(void) {
    SbcRefCfg c = { 2, 16, 3, 0, 8, 53 };
    double cs, mx, s = run_cfg(&c, 400, &cs, &mx);
    printf("phone config: frame %d B, fixed vs float %.1f dB (max %.3f LSB16), codec SNR %.1f dB\n",
           sbc_ref_frame_len(&c), s, mx, cs);
    CHECK(sbc_ref_frame_len(&c) == 119, "119 B frame at bitpool 53");
}

// sbc_bitrate() from header bytes against the reference frame length, every mode and size, and the usual phone rates.
static void bitrate_case(void) {
    static const uint32_t hz[4] = { 16000, 32000, 44100, 48000 };
    int bad = 0, n = 0;
    for (int freq = 0; freq < 4; freq++)
        for (int mode = 0; mode < 4; mode++)
            for (int M = 4; M <= 8; M += 4)
                for (int B = 4; B <= 16; B += 4)
                    for (int bp = 2; bp <= (mode < 2 ? 16 : 32) * M; bp += 7) {
                        SbcRefCfg c = { freq, B, mode, 0, M, bp };
                        uint8_t h[3] = { (uint8_t)(freq << 6 | (B / 4 - 1) << 4 | mode << 2 | (M == 8)), (uint8_t)bp, 0 };
                        uint32_t want = (uint32_t)sbc_ref_frame_len(&c) * 8u * hz[freq] / (uint32_t)(B * M);
                        bad += sbc_bitrate(h) != want;
                        n++;
                    }
    CHECK(bad == 0, "bitrate: %d of %d header configurations match the reference frame length", n - bad, n);
    CHECK(sbc_bitrate((const uint8_t[3]){ 0xBD, 53, 0 }) == 327993u, "44.1 kHz joint stereo bitpool 53: 328 kbit/s");
    CHECK(sbc_bitrate((const uint8_t[3]){ 0xFD, 51, 0 }) == 345000u, "48 kHz joint stereo bitpool 51: 345 kbit/s");
    CHECK(sbc_bitrate((const uint8_t[3]){ 0xBD, 35, 0 }) == 228768u, "a phone's lowered bitpool 35: 229 kbit/s");
    CHECK(sbc_bitrate((const uint8_t[3]){ 0, 0, 0 }) == 0u && sbc_bitrate((const uint8_t[3]){ 0xBD, 1, 0 }) == 0u,
          "no frame yet, or a bitpool under 2: 0");
}

static void errors_and_fuzz(int rounds) {
    SbcRefCfg c = { 2, 16, 3, 0, 8, 53 };
    SbcRefEnc e;
    sbc_ref_enc_init(&e, &c);
    int16_t pcm[256];
    make_signal(pcm, 128, 2, 44100);
    uint8_t fr[SBC_FRAME_MAX + 8], bad[SBC_FRAME_MAX + 8];
    int len = sbc_ref_encode(&e, pcm, fr);
    int32_t o0[128], o1[128];
    SbcHdr h;
    CHECK(sbc_parse_header(fr, 3, &h) == SBC_E_SHORT, "short header");
    CHECK(sbc_parse_header(fr, (uint16_t)(len - 1), &h) == SBC_E_SHORT, "truncated frame");
    memcpy(bad, fr, (size_t)len);
    bad[0] = 0x9D;
    CHECK(sbc_dec_frame(&g_dec, bad, (uint16_t)len, o0, o1) == SBC_E_SYNC, "sync");
    memcpy(bad, fr, (size_t)len);
    bad[2] = 1;
    CHECK(sbc_dec_frame(&g_dec, bad, (uint16_t)len, o0, o1) == SBC_E_HEADER, "bitpool 1");
    memcpy(bad, fr, (size_t)len);
    bad[3] ^= 0x40;
    CHECK(sbc_dec_frame(&g_dec, bad, (uint16_t)len, o0, o1) == SBC_E_CRC, "CRC byte");
    memcpy(bad, fr, (size_t)len);
    bad[6] ^= 0x10;   // a scale factor
    CHECK(sbc_dec_frame(&g_dec, bad, (uint16_t)len, o0, o1) == SBC_E_CRC, "CRC over scale factors");
    // Mono bitpool caps at 16 per subband; one above is refused before the allocation loop.
    uint8_t mono[4] = { 0x9C, 0x31, 129, 0 };
    CHECK(sbc_parse_header(mono, 4, &h) == SBC_E_HEADER, "mono bitpool 129");
    // Fuzz: mutated frames and random bytes with valid CRCs never read or write out of bounds.
    int decoded = 0;
    for (int r = 0; r < rounds; r++) {
        int n = (int)(rnd() % (SBC_FRAME_MAX + 4));
        if (r & 1) {
            memcpy(bad, fr, (size_t)len);
            n = len;
            for (int k = 0; k < 1 + (int)(rnd() % 6); k++) bad[rnd() % (unsigned)len] ^= (uint8_t)rnd();
        } else {
            for (int i = 0; i < n; i++) bad[i] = (uint8_t)rnd();
            bad[0] = SBC_SYNC;
        }
        // A frame that only fails its CRC is still decoded, with the CRC patched, to reach every path.
        uint8_t *buf = malloc((size_t)(n ? n : 1));
        memcpy(buf, bad, (size_t)n);
        int rr = sbc_dec_begin(&g_dec, buf, (uint16_t)n);
        if (rr == SBC_E_CRC) {
            SbcRefDec rd;
            sbc_ref_dec_init(&rd);
            for (int k = 0; k < 256 && rr == SBC_E_CRC; k++) {
                buf[3] = (uint8_t)k;
                rr = sbc_dec_begin(&g_dec, buf, (uint16_t)n);
            }
        }
        if (rr > 0) {
            int32_t a[128], b[128];
            for (int blk = 0; sbc_dec_block(&g_dec, a + (blk % 16) * 8, b + (blk % 16) * 8); blk++) {
            }
            decoded++;
        }
        free(buf);
    }
    printf("fuzz: %d inputs, %d decoded after CRC patching\n", rounds, decoded);
}

static int ffmpeg_case(const char *sbc, const char *dec, const char *orig, int chs) {
    FILE *f = fopen(sbc, "rb");
    if (!f) return 2;
    static uint8_t in[1 << 21];
    size_t n = fread(in, 1, sizeof in, f);
    fclose(f);
    static int16_t ff[1 << 21], og[1 << 21];
    f = fopen(dec, "rb");
    if (!f) return 2;
    size_t nff = fread(ff, 2, sizeof ff / 2, f);
    fclose(f);
    f = fopen(orig, "rb");
    if (!f) return 2;
    size_t nog = fread(og, 2, sizeof og / 2, f);
    fclose(f);
    sbc_dec_reset(&g_dec);
    static int32_t o0[1 << 20], o1[1 << 20];
    size_t pos = 0, samples = 0, frames = 0;
    SbcHdr first = { 0 };
    while (pos < n) {
        int r = sbc_dec_frame(&g_dec, in + pos, (uint16_t)(n - pos > 0xFFFF ? 0xFFFF : n - pos), o0 + samples, o1 + samples);
        if (r < 0) break;
        if (!frames) first = g_dec.h;
        pos += g_dec.h.len;
        samples += (size_t)r;
        frames++;
    }
    CHECK(pos == n && frames > 0, "every ffmpeg frame decoded (%zu of %zu bytes)", pos, n);
    CHECK(first.channels == chs, "channels");
    // ffmpeg's decoder output is aligned with ours; the input leads both by the filter-bank delay.
    Acc a = { 0, 0, 0 };
    size_t ns = samples < nff / (size_t)chs ? samples : nff / (size_t)chs;
    for (size_t i = 256; i < ns; i++)
        for (int ch = 0; ch < chs; ch++) {
            double x = (ch ? o1 : o0)[i] / 65536.0, y = ff[i * (size_t)chs + (size_t)ch];
            a.sig += y * y;
            a.err += (x - y) * (x - y);
            if (fabs(x - y) > a.maxerr) a.maxerr = fabs(x - y);
        }
    int best = 0;
    double best_snr = -1e9;
    for (int d = 0; d < 200; d++) {
        Acc t = { 0, 0, 0 };
        for (size_t i = 512; i + (size_t)d < ns && i < nog / (size_t)chs; i++)
            for (int ch = 0; ch < chs; ch++) {
                double x = (ch ? o1 : o0)[i + (size_t)d] / 65536.0, y = og[i * (size_t)chs + (size_t)ch];
                t.sig += y * y;
                t.err += (x - y) * (x - y);
            }
        if (snr(&t) > best_snr) best_snr = snr(&t), best = d;
    }
    printf("ffmpeg %s: %zu frames (%s, %u subbands, %u blocks, bitpool %u, %s): ours vs ffmpeg decoder %.1f dB "
           "(max %.1f LSB16), ours vs input %.1f dB at delay %d\n",
           sbc, frames, (const char *[]){ "mono", "dual", "stereo", "joint" }[first.mode], first.subbands,
           first.blocks, first.bitpool, first.alloc ? "SNR" : "loudness", snr(&a), a.maxerr, best_snr, best);
    CHECK(snr(&a) >= 70.0, "ours against ffmpeg's decoder %.1f dB", snr(&a));
    CHECK(best == 9 * first.subbands + 1, "filter-bank delay %d", best);
    CHECK(best_snr >= 20.0, "ours against the input %.1f dB", best_snr);
    return test_summary("sbc_test --ffmpeg");
}

// Bench frames: the common phone configuration, a chirp then noise, and the checksum of the
// firmware decode of all of them (DIAG.SBC_BENCH checks it on the target).
static int bench_header(const char *out) {
    enum { FRAMES = 24 };
    SbcRefCfg c = { 2, 16, 3, 0, 8, 53 };
    SbcRefEnc e;
    sbc_ref_enc_init(&e, &c);
    int16_t pcm[FRAMES * 128 * 2];
    make_signal(pcm, FRAMES * 128, 2, 44100);
    uint8_t fr[FRAMES][119];
    sbc_dec_reset(&g_dec);
    uint32_t sum = 0;
    for (int f = 0; f < FRAMES; f++) {   // odd frames through the PCM16 path, as sbc_bench.c does
        int len = sbc_ref_encode(&e, pcm + f * 256, fr[f]);
        if (len != 119) return 1;
        int32_t o0[128], o1[128];
        int16_t lr[16];
        if (!(f & 1)) {
            if (sbc_dec_frame(&g_dec, fr[f], 119, o0, o1) != 128) return 1;
            for (int i = 0; i < 128; i++) sum += (uint32_t)o0[i] * 3u + (uint32_t)o1[i];
            continue;
        }
        if (sbc_dec_begin(&g_dec, fr[f], 119) != 119) return 1;
        while (sbc_dec_block16(&g_dec, lr))
            for (int i = 0; i < 8; i++) sum += (uint32_t)(int32_t)lr[2 * i] * 3u + (uint32_t)(int32_t)lr[2 * i + 1];
    }
    FILE *f = fopen(out, "w");
    if (!f) return 1;
    fprintf(f, "// Generated by tools/sbc_test (sbc_test --bench-header): %d SBC frames, 44.1 kHz joint stereo,\n"
               "// 8 subbands, 16 blocks, loudness, bitpool 53, from the test reference encoder. Do not edit.\n"
               "#define SBC_BENCH_FRAMES %d\n#define SBC_BENCH_FRAME_LEN 119\n#define SBC_BENCH_SUM 0x%08Xu\n"
               "static const uint8_t k_sbc_bench[SBC_BENCH_FRAMES][SBC_BENCH_FRAME_LEN] = {\n",
            FRAMES, FRAMES, sum);
    for (int k = 0; k < FRAMES; k++) {
        fprintf(f, "    {");
        for (int i = 0; i < 119; i++) fprintf(f, "%s0x%02X", i ? (i % 16 ? ", " : ",\n     ") : "", fr[k][i]);
        fprintf(f, "},\n");
    }
    fprintf(f, "};\n");
    fclose(f);
    printf("bench header: %d frames, sum 0x%08X\n", FRAMES, sum);
    return 0;
}

// Bench tone (DIAG.BT_INJECT): 24 frames that loop seamlessly, 70 cycles in 3,072 samples (1004.88 Hz)
// at -6 dBFS on both channels. The encoder runs one lap first so the emitted lap starts warm.
static int tone_header(const char *out) {
    enum { FRAMES = 24, N = FRAMES * 128 };
    SbcRefCfg c = { 2, 16, 3, 0, 8, 53 };
    SbcRefEnc e;
    sbc_ref_enc_init(&e, &c);
    static int16_t pcm[N * 2];
    for (int i = 0; i < N; i++) {
        int16_t s = (int16_t)lround(0.5 * 32767.0 * sin(2 * M_PI * 70.0 * i / N));
        pcm[2 * i] = pcm[2 * i + 1] = s;
    }
    uint8_t fr[FRAMES][119];
    for (int lap = 0; lap < 2; lap++)
        for (int f = 0; f < FRAMES; f++)
            if (sbc_ref_encode(&e, pcm + f * 256, fr[f]) != 119) return 1;
    FILE *f = fopen(out, "w");
    if (!f) return 1;
    fprintf(f, "// Generated by tools/sbc_test (sbc_test --tone-header): %d SBC frames that loop seamlessly,\n"
               "// 70 cycles of 1004.88 Hz at -6 dBFS on both channels, 44.1 kHz joint stereo, bitpool 53. Do not edit.\n"
               "#define SBC_TONE_FRAMES %d\n#define SBC_TONE_FRAME_LEN 119\n"
               "static const uint8_t k_sbc_tone[SBC_TONE_FRAMES][SBC_TONE_FRAME_LEN] = {\n", FRAMES, FRAMES);
    for (int k = 0; k < FRAMES; k++) {
        fprintf(f, "    {");
        for (int i = 0; i < 119; i++) fprintf(f, "%s0x%02X", i ? (i % 16 ? ", " : ",\n     ") : "", fr[k][i]);
        fprintf(f, "},\n");
    }
    fprintf(f, "};\n");
    fclose(f);
    printf("tone header: %d frames\n", FRAMES);
    return 0;
}

int main(int argc, char **argv) {
    sbc_dec_test_hook = hook;
    if (argc == 3 && !strcmp(argv[1], "--tone-header")) return tone_header(argv[2]);
    if (argc == 6 && !strcmp(argv[1], "--ffmpeg")) return ffmpeg_case(argv[2], argv[3], argv[4], atoi(argv[5]));
    if (argc == 3 && !strcmp(argv[1], "--bench-header")) return bench_header(argv[2]);
    if (argc == 2 && !strcmp(argv[1], "--digest")) {
        matrix();
        return test_summary("sbc_test --digest");
    }
    matrix();
    phone_case();
    bitrate_case();
    errors_and_fuzz(argc > 1 ? atoi(argv[1]) : 20000);
    return test_summary("sbc_test");
}
