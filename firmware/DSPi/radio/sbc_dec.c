/*
 * sbc_dec.c: see sbc_dec.h. Number formats, cycle budget and RAM set: current_architecture.md
 * "SBC decoder speed and RAM placement". Every bound below assumes the history clamp VMAX.
 */
#include "sbc_dec.h"
#include "radio_ram.h"
#include "bt_prof.h"
#include "sbc_prof.h"

#include <stddef.h>
#include <string.h>

#define FS 3                     // fractional bits of subband and history values (PCM16 LSB = 8)
#define VMAX ((1 << 20) - 1)     // history clamp: 2^12 x sum |D| over 10 taps stays under 2^31
#define OFRAC (FS + 9)           // window sums: Q17 window, less the 8 bits split off the history
// Cortex-M0+ firmware runs the matrixing and window from sbc_dec_m0.S (its shifts follow FS).
#if defined(__ARM_ARCH_6M__) && !SBC_WIDE && !defined(SBC_DEC_TEST_HOOK)
#define SBC_ASM 1
#else
#define SBC_ASM 0
#endif
// Cortex-M33 firmware runs the 8-subband stereo unpack and synthesis from sbc_dec_m33.S.
#if defined(__ARM_ARCH_8M_MAIN__) && SBC_WIDE && !defined(SBC_DEC_TEST_HOOK)
#define SBC_ASM33 1
#else
#define SBC_ASM33 0
#endif
// RADIO_SBC_RAM marks the measured RAM set; widening it needs the radio RAM budget raised too.
// SBC_COLD keeps a helper out of a RAM-placed caller, so paths phones do not use stay in flash.
#define SBC_COLD __attribute__((noinline))
// The Thumb-1 block path in RAM; on the C path its body would only call flash, so it stays there.
#if SBC_ASM
#define SBC_ASM_RAM(name) RADIO_SBC_RAM(name)
#else
#define SBC_ASM_RAM(name) name
#endif

#ifdef SBC_DEC_TEST_HOOK
void (*sbc_dec_test_hook)(uint8_t blk, uint8_t ch, uint8_t sb, uint16_t q, int32_t s);
#endif

// Loudness offsets per sampling frequency (A2DP spec 12.6.3).
static const int8_t k_off4[4][4] = { { -1, 0, 0, 0 }, { -2, 0, 0, 1 }, { -2, 0, 0, 1 }, { -2, 0, 0, 1 } };
static const int8_t RADIO_SBC_RAM(k_off8)[4][8] = { { -2, 0, 0, 0, 0, 0, 0, 1 }, { -3, 0, 0, 0, 0, 0, 1, 2 },
                                     { -4, 0, 0, 0, 0, 0, 1, 2 }, { -4, 0, 0, 0, 0, 0, 1, 2 } };

// CRC-8 (polynomial 0x1D) of one nibble shifted through, for four bits at a time.
static const uint8_t RADIO_SBC_RAM(k_crc4)[16] = { 0x00, 0x1D, 0x3A, 0x27, 0x74, 0x69, 0x4E, 0x53,
                                    0xE8, 0xF5, 0xD2, 0xCF, 0x9C, 0x81, 0xA6, 0xBB };

// round(2^(29+b) / (2^b - 1)) for the two-product path above 12 bits.
#define RECIP(b) (uint32_t)(((1ull << (29 + (b))) + ((1ull << (b)) - 1) / 2) / ((1ull << (b)) - 1))
static const uint32_t RADIO_SBC_RAM(k_recip)[4] = { RECIP(13), RECIP(14), RECIP(15), RECIP(16) };

// Q16 constants of the fast DCT: cos(pi/8), cos(3pi/8), 1/sqrt2, cos and sin of pi/16 and 3pi/16.
#define C8_1 60547u
#define C8_3 25080u
#define R2 46341u
#define C16_1 64277u
#define S16_1 12785u
#define C16_3 54491u
#define S16_3 36410u

// Synthesis window D = -M x the spec prototype (tables 12.23 and 12.24) in Q17, by output j and
// block age c (doubled, so a run of 10 from 10 - head never wraps), with the sign of the history
// value folded in. History keeps only the M distinct matrixing results; k_phys says where.
static const int32_t RADIO_HOT_RAM(k_win8)[8][20] = {   // outside the SBC overlay, which it would overfill
    { 0, 2110, -5934, 13566, -71302, 154094, 71302, 13566, 5934, 2110,
      0, 2110, -5934, 13566, -71302, 154094, 71302, 13566, 5934, 2110 },
    { -164, -2206, -8419, -9288, -87016, -152452, 55771, -16063, 3667, -1870,
      -164, -2206, -8419, -9288, -87016, -152452, 55771, -16063, 3667, -1870 },
    { -360, -2091, -10966, -3066, -102315, -147591, 40973, -17009, 1730, -1548,
      -360, -2091, -10966, -3066, -102315, -147591, 40973, -17009, 1730, -1548 },
    { -582, -1695, -13366, 5155, -116598, -139738, 27378, -16677, 187, -1195,
      -582, -1695, -13366, 5155, -116598, -139738, 27378, -16677, 187, -1195 },
    { 0, -946, 0, 15352, 0, -129252, 0, -15364, 0, -864,
      0, -946, 0, 15352, 0, -129252, 0, -15364, 0, -864 },
    { 1195, 187, 16677, 27378, 139738, -116598, -5155, -13366, 1695, -582,
      1195, 187, 16677, 27378, 139738, -116598, -5155, -13366, 1695, -582 },
    { 1548, 1730, 17009, 40973, 147591, -102315, 3066, -10966, 2091, -360,
      1548, 1730, 17009, 40973, 147591, -102315, 3066, -10966, 2091, -360 },
    { 1870, 3667, 16063, 55771, 152452, -87016, 9288, -8419, 2206, -164,
      1870, 3667, 16063, 55771, 152452, -87016, 9288, -8419, 2206, -164 },
};
static const int32_t k_win4[4][20] = {
    { 0, 2012, -5722, 13567, -71090, 154306, 71090, 13567, 5722, 2012,
      0, 2012, -5722, 13567, -71090, 154306, 71090, 13567, 5722, 2012 },
    { -281, -2041, -10716, -3215, -102230, -147759, 40709, -16879, 1604, -1433,
      -281, -2041, -10716, -3215, -102230, -147759, 40709, -16879, 1604, -1433 },
    { 0, -978, 0, 15111, 0, -129309, 0, -15139, 0, -782,
      0, -978, 0, 15111, 0, -129309, 0, -15139, 0, -782 },
    { 1433, 1604, 16879, 40709, 147759, -102230, 3215, -10716, 2041, -281,
      1433, 1604, 16879, 40709, 147759, -102230, 3215, -10716, 2041, -281 },
};
// History rows hold the M distinct matrixing values (logical rows, see matrix()). k_phys places
// logical row r by slot parity: partners 1-4, 2-5, 3-6 swap rows at odd slots, so each 8-subband
// output reads one physical row at every slot, both channels of a slot side by side for one ldm.
static const uint8_t k_phys[2][8] = { { 6, 0, 2, 4, 1, 3, 5, 7 }, { 6, 1, 3, 5, 0, 2, 4, 7 } };
// Logical rows output j reads: A at even block ages and B at odd ones (A | B << 4), or HALF: one row
// at odd ages only, the window taps of even ages being zero.
#define HALF 0x80u
static const uint8_t k_ab8[8] = { 0x00, 0x41, 0x52, 0x63, HALF | 7u, 0x63, 0x52, 0x41 };
static const uint8_t k_ab4[4] = { 0x00, 0x21, HALF | 3u, 0x21 };

#if SBC_WIDE
// a x c / 2^16 rounded, through a 64-bit product (M33 SMULL); bit-exact with the split form below.
static inline int32_t mul16(int32_t a, uint32_t c) { return (int32_t)(((int64_t)a * (int32_t)c + 0x8000) >> 16); }
#else
// a x c / 2^16 rounded, for |a| < 2^30 and c < 2^16, without a 64-bit product (Cortex-M0+).
static inline int32_t mul16(int32_t a, uint32_t c) {
    return (a >> 16) * (int32_t)c + (int32_t)((((uint32_t)a & 0xFFFFu) * c + 0x8000u) >> 16);
}
#endif

static uint8_t nch(uint8_t mode) { return mode == SBC_MODE_MONO ? 1u : 2u; }

SBC_COLD int sbc_parse_header(const uint8_t *p, uint16_t n, SbcHdr *h) {
    if (n < 4) return SBC_E_SHORT;
    if (p[0] != SBC_SYNC) return SBC_E_SYNC;
    h->freq = (uint8_t)(p[1] >> 6);
    h->blocks = (uint8_t)(4u * (((p[1] >> 4) & 3u) + 1u));
    h->mode = (uint8_t)((p[1] >> 2) & 3u);
    h->alloc = (uint8_t)((p[1] >> 1) & 1u);
    h->subbands = (p[1] & 1u) ? 8u : 4u;
    h->bitpool = p[2];
    h->channels = nch(h->mode);
    // A larger bitpool cannot be spent and would leave the allocation loop without an end.
    uint32_t cap = (h->mode < SBC_MODE_STEREO ? 16u : 32u) * h->subbands;
    if (h->bitpool < 2 || h->bitpool > cap) return SBC_E_HEADER;
    uint32_t len = 4u + (4u * h->subbands * h->channels) / 8u;
    if (h->mode < SBC_MODE_STEREO) len += ((uint32_t)h->blocks * h->channels * h->bitpool + 7u) / 8u;
    else len += ((h->mode == SBC_MODE_JOINT ? h->subbands : 0u) + (uint32_t)h->blocks * h->bitpool + 7u) / 8u;
    h->len = (uint16_t)len;
    return len > n ? SBC_E_SHORT : (int)len;
}

SBC_COLD uint32_t sbc_bitrate(const uint8_t hdr[3]) {
    static const uint16_t k_hz[4] = { 16000u, 32000u, 44100u, 48000u };
    const uint8_t f[4] = { SBC_SYNC, hdr[0], hdr[1], hdr[2] };
    SbcHdr h;
    int len = sbc_parse_header(f, SBC_FRAME_MAX, &h);
    return len > 0 ? (uint32_t)len * 8u * k_hz[h.freq] / ((uint32_t)h.blocks * h.subbands) : 0u;
}

// Bit allocation (A2DP spec 12.6.3) for one channel, or for both together in stereo modes. The
// slice count comes from a histogram of need values, updated as the slice moves down.
static void RADIO_SBC_RAM(allocate)(SbcDec *d, uint8_t ch0, uint8_t nchs) {
    const SbcHdr *h = &d->h;
    uint8_t sbs = h->subbands;
    int8_t need[2][8];
    uint32_t hw[6];   // cleared as words: an initialiser becomes a memset call
    hw[0] = hw[1] = hw[2] = hw[3] = hw[4] = hw[5] = 0;
    uint8_t *hist = (uint8_t *)hw;   // need -5 .. 15
    const int8_t *off = sbs == 4 ? k_off4[h->freq] : k_off8[h->freq];
    bool snr = h->alloc == SBC_ALLOC_SNR;
    int maxneed = 0;
    for (uint8_t k = 0; k < nchs; k++) {
        const uint8_t *sf = d->sf[ch0 + k];
        for (uint8_t s = 0; s < sbs; s++) {
            int v = sf[s], b = v;
            if (!snr) {
                int l = v - off[s];
                b = v == 0 ? -5 : l > 0 ? l >> 1 : l;
            }
            need[k][s] = (int8_t)b;
            hist[b + 5]++;
            if (b > maxneed) maxneed = b;
        }
    }
#define HIST(v) ((v) >= -5 && (v) <= 15 ? hist[(v) + 5] : 0)
    // in: needs in [bitslice + 2, bitslice + 15], each worth one bit of this slice.
    int bitcount = 0, slicecount = 0, bitslice = maxneed + 1, in = 0;
    do {
        bitslice--;
        bitcount += slicecount;
        in += HIST(bitslice + 2) - HIST(bitslice + 16);
        slicecount = in + 2 * HIST(bitslice + 1);
    } while (bitcount + slicecount < h->bitpool && bitslice > -32);
#undef HIST
    if (bitcount + slicecount == h->bitpool) {
        bitcount += slicecount;
        bitslice--;
    }
    for (uint8_t k = 0; k < nchs; k++)
        for (uint8_t s = 0; s < sbs; s++) {
            int b = need[k][s] - bitslice;
            d->bits[ch0 + k][s] = need[k][s] < bitslice + 2 ? 0u : (uint8_t)(b < 16 ? b : 16);
        }
    // Leftover bits: first to subbands already coded, then one at a time in order.
    for (int pass = 0; pass < 2; pass++) {
        uint8_t k = 0, s = 0;
        while (bitcount < h->bitpool && s < sbs) {
            uint8_t *b = &d->bits[ch0 + k][s];
            if (pass == 0) {
                if (*b >= 2 && *b < 16) {
                    (*b)++;
                    bitcount++;
                } else if (need[k][s] == bitslice + 1 && h->bitpool > bitcount + 1) {
                    *b = 2;
                    bitcount += 2;
                }
            } else if (*b < 16) {
                (*b)++;
                bitcount++;
            }
            if (nchs == 2 && k == 0) {
                k = 1;
            } else {
                k = 0;
                s++;
            }
        }
    }
}

void sbc_dec_reset(SbcDec *d) {
    memset(d->v, 0, sizeof d->v);
    d->head = 0;
    d->block = 0;
    d->p = NULL;
}

int RADIO_SBC_RAM(sbc_dec_begin)(SbcDec *d, const uint8_t *p, uint16_t n) {
    SBC_PROF_MARK();
    d->p = NULL;
    int len = sbc_parse_header(p, n, &d->h);
    if (len < 0) return len;
    const SbcHdr *h = &d->h;
    // Everything the CRC covers is whole nibbles: header bytes 1 and 2, joint flags, scale factors.
    uint8_t crc = 0x0Fu;
    for (unsigned i = 1; i <= 2; i++) {
        crc = (uint8_t)(crc << 4) ^ k_crc4[(crc >> 4) ^ (p[i] >> 4)];
        crc = (uint8_t)(crc << 4) ^ k_crc4[(crc >> 4) ^ (p[i] & 15u)];
    }
    unsigned M = h->subbands, jn = h->mode == SBC_MODE_JOINT ? M / 4u : 0u;   // nibbles of joint flags
    unsigned nibs = jn + h->channels * M;
    uint8_t *sf = d->sf[0], join = 0;
    for (unsigned i = 0; i < nibs; i++) {
        unsigned v = (i & 1u) ? p[4u + (i >> 1)] & 15u : p[4u + (i >> 1)] >> 4;
        crc = (uint8_t)(crc << 4) ^ k_crc4[(crc >> 4) ^ v];
        if (i < jn) {   // subband 4 i + b is bit 3 - b of nibble i
            for (unsigned b = 0; b < 4; b++)
                if (v & (8u >> b)) join |= (uint8_t)(1u << (4u * i + b));
        } else {
            unsigned k = i - jn;   // sf[k / M][k % M] in rows of 8
            sf[M == 8 ? k : k + (k & 4u)] = (uint8_t)v;
        }
    }
    d->join = join & (uint8_t)((1u << (M - 1u)) - 1u);   // the last subband is never joint
    if (crc != p[3]) return SBC_E_CRC;
    SBC_PROF_LAP(SBC_PROF_BEGIN);
    if (h->mode < SBC_MODE_STEREO) {
        for (uint8_t ch = 0; ch < h->channels; ch++) allocate(d, ch, 1);
    } else {
        allocate(d, 0, 2);
    }
    SBC_PROF_LAP(SBC_PROF_ALLOC);
    uint16_t bb = 0;
    for (uint8_t ch = 0; ch < h->channels; ch++)
        for (uint8_t s = 0; s < h->subbands; s++) bb = (uint16_t)(bb + d->bits[ch][s]);
    d->blkbits = bb;
    d->p = p;
    d->pos = (uint16_t)((8u + nibs) * 4u);   // header, CRC, flags and scale factors are 8 + nibs nibbles
    d->block = 0;
    SBC_PROF_LAP(SBC_PROF_BEGIN);
    return len;
}

// Bit reader for one block: acc holds nb bits, most significant first. Bytes past the frame read 0.
// sbc_unpack_m0() relies on this layout.
typedef struct {
    uint32_t acc;
    uint32_t nb;
    const uint8_t *p, *end;
} SbcBits;

static inline void bits_fill(SbcBits *r) {
    uint32_t w = 0, left = (uint32_t)(r->end - r->p);
    if (left >= 2u) w = ((uint32_t)r->p[0] << 8) | r->p[1];
    else if (left) w = (uint32_t)r->p[0] << 8;
    r->acc |= w << (16u - r->nb);
    r->nb += 16u;
    r->p += left < 2u ? left : 2u;
}

// { 2 F, (2 - 2^b) F } with F = round(2^30 / (2^b - 1)): 2^(sf+1) ((2q + 1) / (2^b - 1) - 1)
// is (q 2F + (2 - 2^b) F) / 2^(29 - sf - FS), the sum within 2^30 although q 2F may wrap.
#define LVL(b) (((1u << 30) + ((1u << (b)) - 1u) / 2u) / ((1u << (b)) - 1u))
#define DQ(b) { 2u * LVL(b), (uint32_t)(2 - (1 << (b))) * LVL(b) }
static const uint32_t RADIO_SBC_RAM(k_dq)[13][2] = { { 0, 0 }, { 0, 0 }, DQ(2), DQ(3), DQ(4), DQ(5), DQ(6),
                                                     DQ(7), DQ(8), DQ(9), DQ(10), DQ(11), DQ(12) };
_Static_assert(FS == 3, "sbc_dec_m0.S shifts by 25 - sf and saturates at 15 + OFRAC");
_Static_assert(offsetof(SbcDec, sf) == offsetof(SbcDec, bits) + 16, "sbc_unpack_m0() reads sf at bits + 16");
_Static_assert(sizeof(((SbcDec *)0)->v[0]) == 80, "sbc_dec_m0.S: history rows are 80 B, slots 8 B");
#if SBC_ASM || SBC_ASM33
_Static_assert(offsetof(SbcDec, h.len) == 10 && offsetof(SbcDec, join) == 12 && offsetof(SbcDec, bits) == 14 &&
               offsetof(SbcDec, p) == 48 && offsetof(SbcDec, pos) == 52 && offsetof(SbcDec, blkbits) == 54,
               "sbc_unpack8_m0() and sbc_unpack8_m33() field offsets");
#endif

#if SBC_ASM33
// Per-frame sample table of sbc_unpack8_m33() in pair order (channel 0 then 1 of each subband): the
// sample is (q m + a) >> s, a carrying the rounding. Layout: current_architecture.md "SBC M33 unpack kernel".
typedef struct { uint32_t xo, m, a, s; } SbcSmp;   // xo: 32 - b, bit offset in the block << 16
typedef struct {
    SbcSmp t[16];
    uint32_t wide;        // bit ch * 8 + sb: above 12 bits, t keeps q (m 1, a 0, s 0)
    const SbcDec *d;      // the decoder it was built for; NULL when stale
} SbcTab;
_Static_assert(offsetof(SbcTab, wide) == 256, "sbc_unpack8_m33() reads wide at 256");
static SbcTab s_tab;
void sbc_unpack8_m33(SbcDec *d, int32_t *s, const SbcTab *tab, const uint32_t *recip);

static SBC_COLD void prep8(const SbcDec *d) {
    uint32_t o = 0, wide = 0;
    for (unsigned i = 0; i < 16u; i++) {
        uint32_t b = d->bits[i >> 3][i & 7u], sf = d->sf[i >> 3][i & 7u];
        SbcSmp *e = &s_tab.t[2u * (i & 7u) + (i >> 3)];
        e->xo = (32u - b) | o << 16;
        o += b;
        e->m = 0, e->a = 0, e->s = 0;   // b 0 reads nothing (a shift of 32) and gives 0
        if (b > 12u) {
            e->m = 1;
            wide |= 1u << i;
        } else if (b) {
            e->m = k_dq[b][0];
            e->a = k_dq[b][1] + (1u << (28u - FS - sf));
            e->s = 29u - FS - sf;
        }
    }
    s_tab.wide = wide;
    s_tab.d = d;
}
#endif

#if SBC_ASM
void sbc_unpack8_m0(SbcDec *d, int32_t *s, const uint32_t *dq, const uint32_t *recip);
uint32_t sbc_unpack_m0(const uint8_t *bits, int32_t *s, unsigned n, SbcBits *br, const uint32_t *dq);
#define UNPACK(d, ch, s, n, r) sbc_unpack_m0((d)->bits[ch], (s), (n), (r), k_dq[0])
#else
#define UNPACK(d, ch, s, n, r) unpack((d), (ch), (s), (n), (r))
// n samples of channels ch onwards, dequantised up to 12 bits; above that s[i] keeps the raw
// sample and bit i of the result is set (sbc_unpack_m0() is the same, sample for sample).
static uint32_t unpack(const SbcDec *d, unsigned ch, int32_t *s, unsigned n, SbcBits *r) {
    const uint8_t *bits = d->bits[ch], *sf = d->sf[ch];
    uint32_t wide = 0;
    for (unsigned i = 0; i < n; i++) {
        uint32_t b = bits[i], q = 0, v = 0;
        if (b) {
            if (r->nb < b) bits_fill(r);
            q = r->acc >> (32u - b);
            r->acc <<= b;
            r->nb -= b;
            if (b <= 12u) {
                v = (uint32_t)((((int32_t)(q * k_dq[b][0] + k_dq[b][1]) >> (28u - FS - sf[i])) + 1) >> 1);
            } else {
                v = q;
                wide |= 1u << i;
            }
        }
        s[i] = (int32_t)v;
#ifdef SBC_DEC_TEST_HOOK
        if (sbc_dec_test_hook && b <= 12u)
            sbc_dec_test_hook(d->block, (uint8_t)(ch + i / d->h.subbands), (uint8_t)(i % d->h.subbands), (uint16_t)q, (int32_t)v);
#endif
    }
    return wide;
}
#endif

// Above 12 bits: n x r = hi 2^15 + lo carries 2^(29+b), rounded to 2^(sf+1+FS) by a shift of 16 or more.
static inline __attribute__((always_inline)) int32_t dequant_wide(uint32_t q, uint32_t b, uint32_t sf) {
    int32_t n = (int32_t)(2u * q + 1u) - (int32_t)((1u << b) - 1u);
    uint32_t r = k_recip[b - 13u], k = 28u - FS + b - sf;
    int32_t hi = n * (int32_t)(r >> 15), lo = n * (int32_t)(r & 0x7FFFu);
    return (hi + (lo >> 15) + (int32_t)(1u << (k - 16u))) >> (k - 15u);
}

#if SBC_ASM
void sbc_window_m0(const int32_t *hv, const int32_t *w, const uint16_t *rows, int32_t *out, unsigned m);
void sbc_synth8_m0(int32_t *v, const int32_t *s, void *out, unsigned hd, const int32_t *w);
#define SBC_SYNTH8 sbc_synth8_m0
#elif SBC_ASM33
void sbc_synth8_m33(int32_t *v, const int32_t *s, void *out, unsigned hd, const int32_t *w);
#define SBC_SYNTH8 sbc_synth8_m33
#if defined(DSPI_SBC_PROF) && defined(PICO_RP2350) && PICO_RP2350
_Static_assert(offsetof(SbcProf, cur) == 4 && SBC_PROF_MATRIX == 4, "sbc_dec_m33.S laps sbc_prof.cur[4] at 20");
#endif
#endif

// Q31 to PCM16, rounded half up and saturated (the playout's conversion).
static inline int16_t pcm16(int32_t x) {
    int32_t v = ((x >> 15) + 1) >> 1;
    return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

// [-2^20, 2^20): the range sbc_synth8_m0() tests with x ^ (x >> 31).
static inline int32_t vclamp(int32_t x) { return x > VMAX ? VMAX : x < -VMAX - 1 ? -VMAX - 1 : x; }

// Four-point DCT-II y[m] = sum s[i] cos((2i + 1) m pi / 8) from p = s0 + s3, s1 + s2 and q the
// differences.
static void dct4(int32_t p0, int32_t p1, int32_t q0, int32_t q1, int32_t *y) {
    y[0] = p0 + p1;
    y[2] = mul16(p0 - p1, R2);
    y[1] = mul16(q0, C8_1) + mul16(q1, C8_3);
    y[3] = mul16(q0, C8_3) - mul16(q1, C8_1);
}

#if !SBC_ASM   // the window's C form: sbc_window_m0() and sbc_synth8_m0() replace it
static int32_t q31(int32_t x) {
    const int32_t lim = (1 << (15 + OFRAC)) - 1;
    if (x > lim) x = lim;
    if (x < -lim - 1) x = -lim - 1;
    return x * (1 << (16 - OFRAC));
}

// One output: ten taps, slot k from row pa (k even) or pb (k odd); with pb NULL, five taps two
// slots apart from pa. Consecutive slots are SBC_MAX_CH words apart.
#if SBC_WIDE
static int32_t taps(const int32_t *pa, const int32_t *pb, const int32_t *w) {
    int64_t a = 0;
    for (unsigned k = 0; k < 10; k += 2) {
        a += (int64_t)pa[2 * k] * w[k];
        if (pb) a += (int64_t)pb[2 * k + 2] * w[k + 1];
    }
    return (int32_t)(a >> 8);
}
#else
// The history splits into x >> 8 and x & 255 so each product fits 32 bits; the sum is the same
// floor(sum x w / 256) the wide form computes.
static int32_t taps(const int32_t *pa, const int32_t *pb, const int32_t *w) {
    int32_t ah = 0, al = 0;
    for (unsigned k = 0; k < 10; k += 2) {
        int32_t x = pa[2 * k];
        ah += (x >> 8) * w[k];
        al += (x & 255) * w[k];
        if (pb) {
            int32_t y = pb[2 * k + 2];
            ah += (y >> 8) * w[k + 1];
            al += (y & 255) * w[k + 1];
        }
    }
    return ah + (al >> 8);
}
#endif
#endif

// Matrixing V = DCT-II of the subbands at m = M/2 .. 5M/2 - 1; V has M distinct values up to
// sign (the logical rows), which enter history slot head through k_phys.
static SBC_COLD void matrix(SbcDec *d, uint8_t ch, const int32_t *s) {
    uint8_t M = d->h.subbands, hd = d->head;
    const uint8_t *ph = k_phys[hd & 1u];
    int32_t y[4], r[SBC_MAX_SB];
    if (M == 8) {
        dct4(s[0] + s[7] + s[3] + s[4], s[1] + s[6] + s[2] + s[5], s[0] + s[7] - s[3] - s[4],
             s[1] + s[6] - s[2] - s[5], y);
        int32_t b0 = s[0] - s[7], b1 = s[1] - s[6], b2 = s[2] - s[5], b3 = s[3] - s[4];
        int32_t y4 = mul16(b3, C16_3) + mul16(b0, S16_3), y7 = mul16(b0, C16_3) - mul16(b3, S16_3);
        int32_t y5 = mul16(b2, C16_1) + mul16(b1, S16_1), y6 = mul16(b1, C16_1) - mul16(b2, S16_1);
        int32_t z4 = y4 + y6, z7 = y7 + y5;
        r[0] = y[2], r[1] = y4 - y6, r[2] = y[3], r[3] = mul16(z7 - z4, R2);
        r[4] = y5 - y7, r[5] = -y[1], r[6] = -mul16(z7 + z4, R2), r[7] = -y[0];
    } else {
        dct4(s[0] + s[3], s[1] + s[2], s[0] - s[3], s[1] - s[2], y);
        r[0] = y[2], r[1] = y[3], r[2] = -y[1], r[3] = -y[0];
    }
    for (uint8_t i = 0; i < M; i++) d->v[ph[i]][hd][ch] = vclamp(r[i]);
}

// The 10-tap window over one channel's history into out (M outputs).
static void window(const SbcDec *d, unsigned ch, const int32_t *w, int32_t *out, uint8_t M) {
    unsigned e = d->head & 1u;   // slot parity of the even block ages
    const uint8_t *ab = M == 8 ? k_ab8 : k_ab4;
#if SBC_ASM
    uint16_t rows[2 * SBC_MAX_SB];
#endif
    for (uint8_t j = 0; j < M; j++, w += 20) {
        unsigned c = ab[j], k0 = e ^ 1u, ra, rb = 0;   // ra, rb: physical row x 10 + first slot
        if (c & HALF) ra = k_phys[k0][c & 7u] * 10u + k0;
        else ra = k_phys[0][e ? c >> 4 : c & 15u] * 10u, rb = k_phys[1][e ? c & 15u : c >> 4] * 10u;
#if SBC_ASM
        rows[2 * j] = (uint16_t)(8u * ra);   // sbc_window_m0() takes byte offsets
        rows[2 * j + 1] = (uint16_t)(c & HALF ? 0x8000u | 4u * k0 : 8u * rb);
#else
        const int32_t *v = &d->v[0][0][ch];
        out[j] = q31(c & HALF ? taps(v + 2u * ra, NULL, w + k0) : taps(v + 2u * ra, v + 2u * rb, w));
#endif
    }
#if SBC_ASM
    sbc_window_m0(&d->v[0][0][ch], w - 20u * M, rows, out, M);
#endif
}

// Window and output for the paths sbc_synth8_m0() does not take (mono, 4 subbands, or no asm).
static SBC_COLD void synth(const SbcDec *d, const int32_t *w, int32_t *out0, int32_t *out1, int16_t *lr) {
    uint8_t M = d->h.subbands, chs = d->h.channels;
    int32_t o[SBC_MAX_CH][SBC_MAX_SB];
    if (!out0) out0 = o[0], out1 = o[1];
    window(d, 0, w, out0, M);
    if (chs == 2) window(d, 1, w, out1, M);
    for (uint8_t i = 0; lr && i < M; i++) {
        lr[2 * i] = pcm16(out0[i]);
        lr[2 * i + 1] = chs == 2 ? pcm16(out1[i]) : lr[2 * i];
    }
}

// One block's samples into s, joint pairs resolved; d->pos moves on to the next block.
static inline __attribute__((always_inline)) void unpack_block(SbcDec *d, int32_t (*s)[SBC_MAX_SB], uint8_t M,
                                                              uint8_t chs) {
    const SbcHdr *h = &d->h;
    SbcBits r = { 0, 0, d->p + (d->pos >> 3), d->p + h->len };
    bits_fill(&r);
    r.acc <<= d->pos & 7u;
    r.nb -= d->pos & 7u;
    uint32_t wide;   // bit ch * 8 + sb: a sample of more than 12 bits, dequantised below
    if (M == 8) {
        wide = UNPACK(d, 0, s[0], 8u * chs, &r);
    } else {
        wide = UNPACK(d, 0, s[0], 4u, &r);
        if (chs == 2) wide |= UNPACK(d, 1, s[1], 4u, &r) << 8;
    }
    for (unsigned i = 0; wide; i++, wide >>= 1)
        if (wide & 1u) {
            uint32_t ch = i >> 3, sb = i & 7u, q = (uint32_t)s[ch][sb];
            s[ch][sb] = dequant_wide(q, d->bits[ch][sb], d->sf[ch][sb]);
#ifdef SBC_DEC_TEST_HOOK
            if (sbc_dec_test_hook) sbc_dec_test_hook(d->block, (uint8_t)ch, (uint8_t)sb, (uint16_t)q, s[ch][sb]);
#endif
        }
    d->pos = (uint16_t)(d->pos + d->blkbits);
    SBC_PROF_LAP(SBC_PROF_UNPACK);
    for (uint32_t j = d->join, sb = 0; j; j >>= 1, sb++)
        if (j & 1u) {
            int32_t a = s[0][sb], b = s[1][sb];
            s[0][sb] = a + b;
            s[1][sb] = a - b;
        }
    SBC_PROF_LAP(SBC_PROF_JOINT);
}

// One block into out0 and out1 (Q31), or into lr (PCM16 pairs) when out0 is NULL. M and chs are
// the header's subbands and channels, passed in so the RAM copy can fix them as constants.
static inline __attribute__((always_inline)) bool dec_block_at(SbcDec *d, int32_t *out0, int32_t *out1, int16_t *lr,
                                                              uint8_t M, uint8_t chs) {
    if (!d->p || d->block >= d->h.blocks) return false;
    SBC_PROF_MARK();
    int32_t s[SBC_MAX_CH][SBC_MAX_SB];
#if SBC_ASM
    if (M == 8 && chs == 2) sbc_unpack8_m0(d, s[0], k_dq[0], k_recip);
    else
#elif SBC_ASM33
    if (M == 8 && chs == 2) {   // unpack and joint stereo in one kernel: one profiler stage
        if (d->block == 0 || s_tab.d != d) prep8(d);
        sbc_unpack8_m33(d, s[0], &s_tab, k_recip);
        SBC_PROF_LAP(SBC_PROF_UNPACK);
    } else
#endif
        unpack_block(d, s, M, chs);
    BTP(bt_prof.dec_mark = time_us_32();)   // unpack ends, synthesis starts (DEC_UNPACK / DEC_SYNTH)
    uint8_t hd = d->head = d->head ? (uint8_t)(d->head - 1u) : 9u;
    d->block++;
#ifdef SBC_SYNTH8
    // Matrixing and window of both channels, to PCM16 or (out | 1) Q31. The M33 kernel laps MATRIX itself.
    if (M == 8 && chs == 2) {
        if (!out0) {
            SBC_SYNTH8(&d->v[0][0][0], s[0], lr, hd, &k_win8[0][10u - hd]);
            SBC_PROF_LAP(SBC_PROF_WINDOW);
            return true;
        }
        int32_t o[SBC_MAX_CH][SBC_MAX_SB];
        SBC_SYNTH8(&d->v[0][0][0], s[0], (uint8_t *)o + 1, hd, &k_win8[0][10u - hd]);
        memcpy(out0, o[0], sizeof o[0]);
        memcpy(out1, o[1], sizeof o[1]);
        SBC_PROF_LAP(SBC_PROF_WINDOW);
        return true;
    }
#endif
    matrix(d, 0, s[0]);
    if (chs == 2) matrix(d, 1, s[1]);
    SBC_PROF_LAP(SBC_PROF_MATRIX);
    synth(d, M == 8 ? &k_win8[0][10u - hd] : &k_win4[0][10u - hd], out0, out1, lr);
    SBC_PROF_LAP(SBC_PROF_WINDOW);
    return true;
}

static SBC_COLD bool dec_block(SbcDec *d, int32_t *out0, int32_t *out1, int16_t *lr) {
    return dec_block_at(d, out0, out1, lr, d->h.subbands, d->h.channels);
}

bool sbc_dec_block(SbcDec *d, int32_t *out0, int32_t *out1) { return dec_block(d, out0, out1, NULL); }

// 8 subbands and two channels (the phone's stream) are a copy with both fixed, in RAM on Thumb-1
// builds; the host tests run the same copy on the C path. Other modes go to dec_block().
bool SBC_ASM_RAM(sbc_dec_block16)(SbcDec *d, int16_t *lr) {
    if (d->h.subbands == 8 && d->h.channels == 2) return dec_block_at(d, NULL, NULL, lr, 8, 2);
    return dec_block(d, NULL, NULL, lr);
}


bool sbc_dec_skip_block(SbcDec *d) {
    if (!d->p || d->block >= d->h.blocks) return false;
#if SBC_ASM33
    s_tab.d = NULL;   // prep8() runs at block 0, so a skipped block 0 would leave the last frame's table
#endif
    d->pos = (uint16_t)(d->pos + d->blkbits);
    d->block++;
    return true;
}

int sbc_dec_frame(SbcDec *d, const uint8_t *p, uint16_t n, int32_t *out0, int32_t *out1) {
    int len = sbc_dec_begin(d, p, n);
    if (len < 0) return len;
    uint8_t M = d->h.subbands;
    for (uint8_t b = 0; sbc_dec_block(d, out0 + b * M, out1 ? out1 + b * M : NULL); b++) {
    }
    return d->h.blocks * M;
}
