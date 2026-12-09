// Host side of m0_check.sh: writes in.bin (encoded frames of every configuration, then fuzz frames
// with a passing CRC) and exp.bin, the C path's decode of it.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sbc_dec.h"
#include "sbc_ref.h"

void run_stream(const uint8_t *in, size_t n);

static FILE *g_out;
void emit(const void *p, size_t n) { fwrite(p, 1, n, g_out); }

static uint8_t *g_buf;
static size_t g_n, g_cap;

static void put(uint8_t op, const uint8_t *fr, int len) {
    if (g_n + 3 + (size_t)len > g_cap) {
        g_cap = g_cap * 2 + 65536;
        g_buf = realloc(g_buf, g_cap);
        if (!g_buf) exit(1);
    }
    g_buf[g_n++] = op;
    g_buf[g_n++] = (uint8_t)len;
    g_buf[g_n++] = (uint8_t)(len >> 8);
    memcpy(g_buf + g_n, fr, (size_t)len);
    g_n += (size_t)len;
}

static uint32_t g_rng = 777;
static uint32_t rnd(void) {
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}

// kind 0: wobbling tones and noise, 1: full-scale random signs, 2: full-scale square, 3: near silence.
static void mksig(int16_t *pcm, int n, int chs, int kind, int rate) {
    static double ph[2];
    for (int i = 0; i < n; i++)
        for (int ch = 0; ch < chs; ch++) {
            double v;
            if (kind == 0) {
                ph[ch] += 2 * M_PI * ((50.0 + (rnd() % 15000)) * 0.02 + 997.0 * (ch ? 1.3 : 1.0)) / rate;
                v = 0.7 * sin(ph[ch]) + 0.2 * ((double)(rnd() & 0xFFFF) / 32768.0 - 1);
            } else if (kind == 1) {
                v = (rnd() & 1) ? 1.0 : -1.0;
            } else if (kind == 2) {
                v = ((i / (3 + ch)) & 1) ? 1.0 : -1.0;
            } else {
                v = ((double)(rnd() & 0xFFFF) / 32768.0 - 1) * 0.001;
            }
            long s = lround(v * 32767.0);
            pcm[i * chs + ch] = (int16_t)(s > 32767 ? 32767 : s < -32768 ? -32768 : s);
        }
}

// What the records exercise in the 8-subband two-channel path; the check scripts require each count.
static void coverage(void) {
    SbcDec d;
    memset(&d, 0, sizeof d);
    unsigned trunc = 0, f8 = 0, wide = 0, joint = 0, tight = 0, skip = 0;
    for (size_t pos = 0; pos + 3 <= g_n;) {
        uint8_t op = g_buf[pos];
        uint16_t len = (uint16_t)(g_buf[pos + 1] | (g_buf[pos + 2] << 8));
        const uint8_t *fr = g_buf + pos + 3;
        pos += 3u + len;
        int r = sbc_dec_begin(&d, fr, len);
        if (r == SBC_E_SHORT) trunc++;
        if (r < 0 || d.h.subbands != 8 || d.h.channels != 2) continue;
        f8++;
        unsigned w = 0;
        for (unsigned i = 0; i < 16; i++) w += d.bits[i >> 3][i & 7u] > 12;
        wide += w * d.h.blocks;
        joint += d.join != 0;
        tight += 8u * (unsigned)r - (d.pos + d.h.blocks * d.blkbits) < 8u;   // the last byte holds sample bits
        skip += (op & 4) != 0;
    }
    printf("coverage: truncated %u, 8-subband stereo frames %u, wide samples %u, joint frames %u, "
           "frames read to the last byte %u, first block skipped %u\n", trunc, f8, wide, joint, tight, skip);
}

int main(int argc, char **argv) {
    static const int rates[4] = { 16000, 32000, 44100, 48000 };
    int16_t pcm[16 * 8 * 2];
    uint8_t fr[SBC_FRAME_MAX + 8];
    int nfr = 0;
    for (int freq = 0; freq < 4; freq++)
        for (int mode = 0; mode < 4; mode++)
            for (int M = 4; M <= 8; M += 4)
                for (int B = 4; B <= 16; B += 4)
                    for (int alloc = 0; alloc < 2; alloc++) {
                        int cap = (mode < 2 ? 16 : 32) * M;
                        if (cap > 250) cap = 250;
                        int pools[6] = { 2, 19, 35, 53, cap, 2 + (int)(rnd() % (unsigned)(cap - 1)) };
                        for (int pi = 0; pi < 6; pi++) {
                            SbcRefCfg c = { freq, B, mode, alloc, M, pools[pi] };
                            SbcRefEnc e;
                            sbc_ref_enc_init(&e, &c);
                            int chs = mode ? 2 : 1, frames = M == 8 && mode >= 2 ? 24 : 6;
                            for (int f = 0; f < frames; f++) {
                                mksig(pcm, B * M, chs, (f / 3) % 4, rates[freq]);
                                int len = sbc_ref_encode(&e, pcm, fr);
                                put((uint8_t)((f == 0) | ((f & 1) ? 2 : 0) | ((rnd() & 4) ? 2 : 0) | (f % 5 == 2 ? 4 : 0)),
                                    fr, len);
                                nfr++;
                            }
                        }
                    }
    SbcDec d;
    memset(&d, 0, sizeof d);
    int fz = argc > 1 ? atoi(argv[1]) : 6000;
    for (int r = 0; r < fz; r++) {
        int n = 4 + (int)(rnd() % SBC_FRAME_MAX);
        for (int i = 0; i < n; i++) fr[i] = (uint8_t)rnd();
        fr[0] = SBC_SYNC;
        if (r & 1) fr[1] = (uint8_t)((fr[1] & 0xF2) | 0x0D);   // joint stereo, 8 subbands
        if (r % 3 == 0)
            for (int i = 4; i < 12; i++) fr[i] |= 0xCC;   // large scale factors
        int rr = sbc_dec_begin(&d, fr, (uint16_t)n);
        for (int k = 0; k < 256 && rr == SBC_E_CRC; k++) {
            fr[3] = (uint8_t)k;
            rr = sbc_dec_begin(&d, fr, (uint16_t)n);
        }
        put((uint8_t)(((r % 7) == 0) | ((r & 2) ? 2 : 0) | (r % 5 == 3 ? 4 : 0)), fr, n);
        nfr++;
    }
    coverage();
    FILE *f = fopen("in.bin", "wb");
    if (!f) return 1;
    fwrite(g_buf, 1, g_n, f);
    fclose(f);
    g_out = fopen("exp.bin", "wb");
    if (!g_out) return 1;
    run_stream(g_buf, g_n);
    fclose(g_out);
    printf("%d records, %zu bytes\n", nfr, g_n);
    return 0;
}
