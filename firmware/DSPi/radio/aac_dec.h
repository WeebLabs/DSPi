/*
 * aac_dec.h: AAC-LC decoder (ISO/IEC 14496-3) and LATM parser for the Bluetooth sink. Float,
 * SDK-free, no heap. Plan and memory layout: wifi_bluetooth/bluetooth_aac_plan.md sections 4 and 6;
 * notes: current_architecture.md "AAC decoder (host-proven)".
 */
#ifndef AAC_DEC_H
#define AAC_DEC_H

#include <stdbool.h>
#include <stdint.h>

#include "aac_tables.h"

#define AAC_FRAME     1024u   // samples per channel per frame
#define AAC_MAX_CH    2u
#define AAC_SIDE_MAX  1024u   // bytes of AacSide (plan 4.3), static-asserted in aac_dec.c
#define AAC_MAX_BANDS 112u    // 8 groups x 14 short bands; a long window has 49

// Failures. A failed frame is abandoned and the overlap cleared. Values may reach hosts: append only.
enum { AAC_E_SHORT = -1, AAC_E_SYNTAX = -2, AAC_E_UNSUPPORTED = -3, AAC_E_CONFIG = -4, AAC_E_STATE = -5 };

// Device builds run the decoder steps whose worst call would pass 60 us on cold XIP code from RAM.
// Budgeted with the M33 kernels in scripts/check_ram_placement.py RADIO_DATA_EXTRA.
// With DSPI_CODEC_OVL they form the AAC code overlay instead (radio/codec_ovl.h).
#if defined(__ARM_ARCH_8M_MAIN__) && defined(__ARM_FP) && !defined(AAC_DEC_TEST_HOOK) && !defined(AAC_NO_ASM)
#if DSPI_CODEC_OVL
#define AAC_RAM(name) __attribute__((noinline, section(".ovl_aac." #name)))
#else
#define AAC_RAM(name) __attribute__((noinline, section(".time_critical.aac_" #name)))
#endif
#else
#define AAC_RAM(name)
#endif

// Bit reader over a ring of bytes. Bytes past the record read as zeros; avail turns negative
// once more bits are used than the current unit holds, which every parse loop checks.
typedef struct {
    const uint8_t *ring;
    uint32_t size;        // ring bytes; loads wrap here
    uint32_t pos;         // ring index of the next byte to load
    uint32_t left;        // record bytes not yet loaded
    uint32_t cache;       // next bits, MSB first
    int32_t  n;           // valid bits in cache
    int32_t  avail;       // bits the current unit may still use
    int32_t  used;        // bits used since init or aac_dec_begin(); byte alignment counts from there
} AacBits;

// A record of len bytes from ring[start], wrapping at size. A start or length outside the ring
// gives a reader that fails on first use.
static inline void aac_bits_init(AacBits *b, const uint8_t *ring, uint32_t size, uint32_t start, uint32_t len)
{
    b->ring = ring;
    b->size = size;
    b->cache = 0;
    b->n = 0;
    b->used = 0;
    if (ring == 0 || start >= size || len > size || len > 0x0FFFFFFFu) {
        b->pos = 0;
        b->left = 0;
        b->avail = -1;
        return;
    }
    b->pos = start;
    b->left = len;
    b->avail = (int32_t)(len * 8u);
}

// Next k bits without using them, 1 <= k <= 25.
static inline uint32_t aac_bits_peek(AacBits *b, unsigned k)
{
    while (b->n <= 24) {
        uint32_t v = 0;
        if (b->left) {
            v = b->ring[b->pos];
            b->left--;
            if (++b->pos == b->size)
                b->pos = 0;
        }
        b->cache |= v << (24 - b->n);
        b->n += 8;
    }
    return b->cache >> (32u - k);
}

// Uses k bits; k must not exceed the bits a preceding peek made valid (at least 25).
static inline void aac_bits_skip(AacBits *b, unsigned k)
{
    b->cache = k < 32u ? b->cache << k : 0u;
    b->n -= (int32_t)k;
    b->avail -= (int32_t)k;
    b->used += (int32_t)k;
}

static inline uint32_t aac_bits_get(AacBits *b, unsigned k)
{
    uint32_t v = aac_bits_peek(b, k);
    aac_bits_skip(b, k);
    return v;
}

// Uses any number of bits, stopping early once the unit is overrun.
static inline void aac_bits_skip_long(AacBits *b, uint32_t k)
{
    if (b->avail >= 0 && k >= (uint32_t)b->n + 64u && k <= (uint32_t)b->avail) {
        // Whole bytes inside the unit: drop the cache and step the ring index (fill elements).
        uint32_t bytes = (k - (uint32_t)b->n) >> 3, bits = (uint32_t)b->n + bytes * 8u;
        b->pos += bytes;
        if (b->pos >= b->size)
            b->pos -= b->size;
        b->left -= bytes;
        b->cache = 0;
        b->n = 0;
        b->avail -= (int32_t)bits;
        b->used += (int32_t)bits;
        k -= bits;
    }
    while (k && b->avail >= 0) {
        unsigned s = k > 24u ? 24u : (unsigned)k;
        aac_bits_peek(b, s);
        aac_bits_skip(b, s);
        k -= s;
    }
}

#define AAC_SMC_BITS 96u   // longest StreamMuxConfig aac_latm_parse() compares instead of parsing
// LATM state (plan 6.2). The negotiated configuration is fixed at aac_latm_init().
typedef struct {
    uint8_t sfi;          // sampling frequency index: 3 (48 kHz) or 4 (44.1 kHz)
    uint8_t chans;        // 1 or 2
    uint8_t have;         // a StreamMuxConfig was accepted (useSameStreamMux needs one)
    uint8_t version;      // its audioMuxVersion
    uint16_t other;       // its otherDataLenBits, saturated at 0xFFFF
    uint8_t  smc_n;       // bits of that StreamMuxConfig if at most AAC_SMC_BITS, else 0
    uint16_t smc[AAC_SMC_BITS / 16];   // those bits, 16 to a word, the last word right-aligned
} AacLatm;

void aac_latm_init(AacLatm *l, uint8_t sfi, uint8_t chans);
// Parses one AudioMuxElement(1) from b, which spans the record. On success b sits at the AAC
// payload, bounded to it, and the payload length in bytes is returned. Else an AAC_E_* value.
int aac_latm_parse(AacLatm *l, AacBits *b);
// Bytes of the whole element whose start b holds (header, payload, otherData, byte alignment),
// read from the header alone. AAC_E_SHORT while b ends inside the header; else as aac_latm_parse().
int aac_latm_size(AacLatm *l, AacBits *b);

typedef struct {
    uint16_t start, end;  // coefficient range, window offset included
    uint8_t  order;
    uint8_t  dir;         // 1: filter downwards
    uint8_t  map;         // offset into aac_tns_map for this coef_res and coef_compress
    uint8_t  coef;        // first raw coefficient in AacIcs.tns_raw
} AacTnsFilt;

typedef struct {
    uint8_t    seq, shape, max_sfb, groups;
    uint8_t    glen[8];
    uint8_t    cb[AAC_MAX_BANDS];     // book by group and band (group x max_sfb + band)
    uint8_t    tns_n;
    AacTnsFilt tns[8];
    uint8_t    tns_raw[56];           // 3 x order 12 long, 8 x order 7 short
} AacIcs;

// Everything but the spectrum and overlap; capped at AAC_SIDE_MAX.
typedef struct {
    AacIcs   ics[AAC_MAX_CH];
    int16_t  sf[AAC_MAX_BANDS];       // channel being read: scalefactor, IS position or noise energy
    uint8_t  ms[(AAC_MAX_BANDS + 7) / 8];
    uint8_t  ms_present;
    uint8_t  pulse_n, pulse_i;
    uint8_t  pulse_amp[4];
    uint16_t pulse_pos[4];
    AacBits  br;
    const AacTables *t;
    uint32_t rng;                     // PNS noise
    float    tns_a[24];               // TNS filter being run: a[i] at tns_a[11 + i], so aac_tns_m33()
                                      // loads twelve from tns_a[order]
    uint8_t  sfi, chans;
    uint8_t  prev_seq[AAC_MAX_CH], prev_shape[AAC_MAX_CH];
    uint8_t  phase, ch, g, sfb, win0, sub, elem, common;
    uint16_t out_pos;
    uint16_t tns_m;                   // samples of that filter done
    int16_t  gg;                      // global gain of the channel being parsed, then its running scalefactor
    int16_t  sf_is, sf_nrg;           // running IS position and noise energy
    uint8_t  sf_noise;                // the first noise band has been read
#ifdef AAC_DEC_TEST_HOOK
    uint8_t  pns_indep;               // test only: uncorrelated noise under ms_used, as FFmpeg does
#endif
} AacSide;

#ifdef AAC_DEC_STATS
// Host tests only: proof that each tool was exercised.
typedef struct {
    uint32_t frames, seq[4], shape[2], cb[16], ms_bands, is_bands[2], pns_bands, pns_corr;
    uint32_t tns_long, tns_short, pulse_frames, pulses, escapes, grouped, cpe_split, dse, fil;
    uint32_t side_max;                // most side-information bytes occupied by one frame
} AacStats;
#endif

typedef struct {
    float   spec[AAC_MAX_CH][AAC_FRAME];   // spectrum, transformed in place
    float   ovl[AAC_MAX_CH][AAC_FRAME / 2];   // half-length overlap (aac_dec.c "Overlap")
    AacSide s;
#ifdef AAC_DEC_STATS
    AacStats st;
#endif
} AacDec;

// sfi 3 or 4, chans 1 or 2; t is the table set (aac_tables_rom or a RAM copy). Clears history.
void aac_dec_init(AacDec *d, const AacTables *t, uint8_t sfi, uint8_t chans);
// Clears the overlap after a gap; the next frame fades in from silence.
void aac_dec_reset(AacDec *d);
// Starts a frame: b sits at a raw_data_block and is bounded to it. The bytes must stay in place
// until aac_dec_step() reports the frame ready. 0 or AAC_E_STATE while a frame is in progress.
int aac_dec_begin(AacDec *d, const AacBits *b);
// One bounded step (plan 6.3). 1: more steps, 0: ready for aac_dec_output(), < 0: frame failed.
int aac_dec_step(AacDec *d);
// Up to n of the frame's remaining stereo PCM16 pairs (mono doubled) into lr, or discards them if
// lr is NULL. Returns the pairs produced. The next frame may begin once all 1,024 are out.
unsigned aac_dec_output(AacDec *d, int16_t *lr, unsigned n);
// The whole frame: 1,024 pairs into lr. Returns 1024 or an AAC_E_* value.
int aac_dec_frame(AacDec *d, const AacBits *b, int16_t *lr);

#ifdef AAC_DEC_TEST_HOOK
// Host tests only: called once the spectra are final, before TNS and the transform.
extern void (*aac_dec_test_hook)(const AacDec *d);
// Host tests only: decodes one spectral codeword of book cb (1..11). Returns the raw table entry.
unsigned aac_dec_test_huff(const AacDec *d, AacBits *b, unsigned cb);
unsigned aac_dec_test_sf(AacBits *b);
#endif

#endif // AAC_DEC_H
