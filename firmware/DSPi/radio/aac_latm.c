/*
 * aac_latm.c: LATM AudioMuxElement(1) and StreamMuxConfig (14496-3 1.7.3), as A2DP carries them.
 * Accepts one program, one layer, one AAC-LC frame of 1,024 samples per element, in both
 * audioMuxVersion forms. Captured iPhone form: bluetooth_aac_plan.md section 7, Phase 0.
 */
#include "aac_dec.h"

static uint32_t latm_value(AacBits *b)
{
    unsigned n = aac_bits_get(b, 2) + 1;
    uint32_t v = 0;
    for (unsigned i = 0; i < n; i++)
        v = (v << 8) | aac_bits_get(b, 8);
    return v;
}

// AudioSpecificConfig. len is its length in bits with fill (audioMuxVersion 1), or -1 when
// the version 0 syntax gives none.
static __attribute__((noinline)) int parse_asc(const AacLatm *l, AacBits *b, int64_t len)
{
    int32_t start = b->avail;
    unsigned aot = aac_bits_get(b, 5);
    if (aot == 31)
        aot = 32 + aac_bits_get(b, 6);
    unsigned sfi = aac_bits_get(b, 4);
    if (sfi == 15)
        return AAC_E_UNSUPPORTED;   // explicit rate: never 44.1 or 48 kHz as negotiated
    unsigned chan = aac_bits_get(b, 4);
    if (aot != 2)                   // SBR (5), PS (29), Main, LTP and the rest are out of scope
        return AAC_E_UNSUPPORTED;
    if (aac_bits_get(b, 1))         // frameLengthFlag: 960-sample frames
        return AAC_E_UNSUPPORTED;
    if (aac_bits_get(b, 1))         // dependsOnCoreCoder
        aac_bits_get(b, 14);
    if (aac_bits_get(b, 1))         // extensionFlag: error-resilient object types only
        return AAC_E_UNSUPPORTED;
    if (chan == 0 || chan > 2)      // program config element, or more than two channels
        return AAC_E_UNSUPPORTED;
    if (b->avail < 0)
        return AAC_E_SHORT;
    if (len >= 0) {
        int64_t rem = len - (int64_t)(start - b->avail);
        if (rem < 0)
            return AAC_E_SYNTAX;
        if (rem >= 17 && aac_bits_peek(b, 11) == 0x2B7u) {   // backward-compatible SBR signal
            aac_bits_skip(b, 11);
            unsigned ext = aac_bits_get(b, 5);
            rem -= 16;
            if (ext == 5 && aac_bits_get(b, 1))
                return AAC_E_UNSUPPORTED;
            if (ext == 5)
                rem -= 1;
        }
        if (rem > b->avail)
            return AAC_E_SHORT;
        aac_bits_skip_long(b, (uint32_t)rem);
    }
    if (sfi != l->sfi || chan != l->chans)
        return AAC_E_CONFIG;
    return b->avail < 0 ? AAC_E_SHORT : 0;
}

static int parse_smc(AacLatm *l, AacBits *b)
{
    unsigned version = aac_bits_get(b, 1);
    if (version && aac_bits_get(b, 1))   // audioMuxVersionA
        return AAC_E_UNSUPPORTED;
    if (version)
        latm_value(b);                   // taraBufferFullness
    unsigned same = aac_bits_get(b, 1), subframes = aac_bits_get(b, 6);
    unsigned programs = aac_bits_get(b, 4), layers = aac_bits_get(b, 3);
    if (!same || subframes || programs || layers)
        return AAC_E_UNSUPPORTED;
    int r;
    if (version) {
        uint32_t len = latm_value(b);
        r = parse_asc(l, b, (int64_t)len);
    } else {
        r = parse_asc(l, b, -1);
    }
    if (r < 0)
        return r;
    if (aac_bits_get(b, 3))              // frameLengthType: only 0, a variable payload length
        return AAC_E_UNSUPPORTED;
    aac_bits_get(b, 8);                  // latmBufferFullness
    uint32_t other = 0;
    if (aac_bits_get(b, 1)) {            // otherDataPresent: the bits follow the payload
        if (version) {
            other = latm_value(b);
        } else {
            unsigned esc;
            do {
                esc = aac_bits_get(b, 1);
                other = (other << 8) + aac_bits_get(b, 8);
            } while (esc && b->avail >= 0 && other < 0x10000u);
        }
    }
    if (aac_bits_get(b, 1))              // crcCheckPresent
        aac_bits_get(b, 8);
    if (b->avail < 0)
        return AAC_E_SHORT;
    l->version = (uint8_t)version;
    l->other = (uint16_t)(other < 0xFFFFu ? other : 0xFFFFu);
    return 0;
}

// parse_smc() for the decoder, keeping the bits of a config it accepts for smc_same().
static __attribute__((noinline)) int smc_parse(AacLatm *l, AacBits *b)
{
    AacBits s = *b;
    int r = parse_smc(l, b);
    unsigned n = (unsigned)(b->used - s.used), i = 0;
    l->smc_n = 0;
    if (r < 0 || n > AAC_SMC_BITS)
        return r;
    for (unsigned k = n; k; i++) {
        unsigned w = k < 16u ? k : 16u;
        l->smc[i] = (uint16_t)aac_bits_get(&s, w);
        k -= w;
    }
    l->smc_n = (uint8_t)n;
    return r;
}

// Bits equal to the config last accepted would parse the same way, so the decoder only compares them.
// aac_latm_size() keeps the full parse. current_architecture.md "AAC output path in RAM".
static bool smc_same(const AacLatm *l, AacBits *b)
{
    AacBits t = *b;
    unsigned k = l->have ? l->smc_n : 0u, i = 0;
    if (!k)
        return false;
    for (; k; i++) {
        unsigned w = k < 16u ? k : 16u;
        if (aac_bits_get(&t, w) != l->smc[i])
            return false;
        k -= w;
    }
    if (t.avail < 0)
        return false;
    *b = t;
    return true;
}

void aac_latm_init(AacLatm *l, uint8_t sfi, uint8_t chans)
{
    l->smc_n = 0;
    l->sfi = sfi;
    l->chans = chans;
    l->have = 0;
    l->version = 0;
    l->other = 0;
}

AAC_RAM(latm_parse) int aac_latm_parse(AacLatm *l, AacBits *b)
{
    if (b->avail < 0)
        return AAC_E_SHORT;
    if (!aac_bits_get(b, 1)) {           // useSameStreamMux clear: a new StreamMuxConfig
        int r = smc_same(l, b) ? 0 : smc_parse(l, b);
        l->have = r == 0;
        if (r < 0)
            return r;
    } else if (!l->have) {
        return AAC_E_CONFIG;
    }
    uint32_t len = 0, tmp;
    do {                                 // PayloadLengthInfo
        tmp = aac_bits_get(b, 8);
        len += tmp;
    } while (tmp == 255 && b->avail >= 0);
    if (b->avail < 0 || len == 0)
        return b->avail < 0 ? AAC_E_SHORT : AAC_E_SYNTAX;
    if ((int64_t)len * 8 > b->avail)
        return AAC_E_SHORT;
    b->avail = (int32_t)(len * 8u);
    return (int)len;
}

// Flash: once per element, on the Bluetooth host's receive path. Same reads as aac_latm_parse().
int aac_latm_size(AacLatm *l, AacBits *b)
{
    int r = 0;
    if (b->avail < 0)
        return AAC_E_SHORT;
    if (!aac_bits_get(b, 1)) {
        r = parse_smc(l, b);
        l->have = r == 0;
    } else if (!l->have) {
        r = AAC_E_CONFIG;
    }
    uint32_t len = 0, tmp;
    while (r == 0) {
        tmp = aac_bits_get(b, 8);
        len += tmp;
        if (tmp != 255 || b->avail < 0)
            break;
    }
    if (b->avail < 0)                    // zeros past the end decide nothing: more bytes are needed
        return AAC_E_SHORT;
    if (r < 0)
        return r;
    if (len == 0)
        return AAC_E_SYNTAX;
    uint32_t bits = (uint32_t)b->used + len * 8u + l->other;
    return (int)((bits + 7u) / 8u);
}
