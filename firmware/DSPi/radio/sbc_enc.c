/*
 * sbc_enc.c: see sbc_enc.h.
 * Encoder: Bluedroid (Broadcom, Apache-2.0), built from pico-sdk/lib/btstack/3rd-party/bluedroid/encoder.
 */
#include "sbc_enc.h"
#include "sbc_encoder.h"

#include <string.h>

static SBC_ENC_PARAMS s_enc;

typedef struct { uint8_t freq, mode, blocks, sub, alloc, ch; } Cfg;

static uint8_t bit_at(uint8_t v) {   // index of the one bit set, 0xFF otherwise
    if (!v || (v & (v - 1u))) return 0xFF;
    uint8_t i = 0;
    while (!(v & 1u)) v >>= 1, i++;
    return i;
}

// The element's fields run from the highest bit to the lowest; the encoder's values from 0 up.
static bool parse(const uint8_t s[4], Cfg *c) {
    uint8_t f = bit_at(s[0] >> 4), m = bit_at(s[0] & 0x0Fu), b = bit_at(s[1] >> 4), n = bit_at((s[1] >> 2) & 3u), a = bit_at(s[1] & 3u);
    if (f > 3u || m > 3u || b > 3u || n > 1u || a > 1u) return false;
    c->freq = (uint8_t)(SBC_sf48000 - f);
    c->mode = (uint8_t)(SBC_JOINT_STEREO - m);
    c->blocks = (uint8_t)(16u - 4u * b);
    c->sub = n ? 4u : 8u;
    c->alloc = a ? SBC_SNR : SBC_LOUDNESS;
    c->ch = c->mode == SBC_MONO ? 1u : 2u;
    return true;
}

bool sbc_enc_init(const uint8_t sbc[4]) {
    Cfg c;
    if (!parse(sbc, &c)) return false;
    memset(&s_enc, 0, sizeof s_enc);
    s_enc.s16SamplingFreq = c.freq;
    s_enc.s16ChannelMode = c.mode;
    s_enc.s16NumOfSubBands = c.sub;
    s_enc.s16NumOfChannels = c.ch;
    s_enc.s16NumOfBlocks = c.blocks;
    s_enc.s16AllocationMethod = c.alloc;
    s_enc.s16BitPool = sbc[3];
    SBC_Encoder_Init(&s_enc);
    return true;
}

uint16_t sbc_enc_samples(const uint8_t sbc[4]) {
    Cfg c;
    return parse(sbc, &c) ? (uint16_t)(c.blocks * c.sub) : 0u;
}

uint16_t sbc_enc_frame_len(const uint8_t sbc[4]) {
    Cfg c;
    if (!parse(sbc, &c)) return 0;
    uint32_t bits = c.mode >= SBC_STEREO ? (c.mode == SBC_JOINT_STEREO ? c.sub : 0u) + (uint32_t)c.blocks * sbc[3]
                                         : (uint32_t)c.blocks * c.ch * sbc[3];
    return (uint16_t)(4u + (4u * c.sub * c.ch) / 8u + (bits + 7u) / 8u);
}

uint16_t sbc_enc_frame(int16_t *pcm, uint8_t *out) {
    if (s_enc.s16NumOfChannels == 1) {
        unsigned n = (unsigned)(s_enc.s16NumOfBlocks * s_enc.s16NumOfSubBands);
        for (unsigned i = 0; i < n; i++) pcm[i] = (int16_t)((pcm[2 * i] + pcm[2 * i + 1]) / 2);
    }
    s_enc.ps16PcmBuffer = pcm;
    s_enc.pu8Packet = out;
    SBC_Encoder(&s_enc);
    return s_enc.u16PacketLength;
}
