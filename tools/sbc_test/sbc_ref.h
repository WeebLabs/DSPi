/*
 * sbc_ref.h: test-side SBC reference, written from the A2DP specification (appendix B) for the
 * host tests only: a double-precision encoder and decoder in the spec's direct form. It shares
 * no code with firmware/DSPi/radio/sbc_dec.c.
 */
#ifndef SBC_REF_H
#define SBC_REF_H

#include <stdint.h>

typedef struct {
    int freq;       // 0 16 kHz, 1 32, 2 44.1, 3 48
    int blocks;     // 4, 8, 12, 16
    int mode;       // 0 mono, 1 dual, 2 stereo, 3 joint
    int alloc;      // 0 loudness, 1 SNR
    int subbands;   // 4 or 8
    int bitpool;
} SbcRefCfg;

typedef struct {
    SbcRefCfg c;
    double x[2][80];      // analysis input history, newest first
} SbcRefEnc;

typedef struct {
    double v[2][160];     // synthesis history V, newest first
    // Last frame parsed, for the exactness checks.
    int bits[2][8], sf[2][8], join[8];
    uint16_t q[16][2][8];
} SbcRefDec;

int  sbc_ref_frame_len(const SbcRefCfg *c);
void sbc_ref_enc_init(SbcRefEnc *e, const SbcRefCfg *c);
// Encodes blocks * subbands samples per channel (pcm interleaved by channel count). Returns bytes.
int  sbc_ref_encode(SbcRefEnc *e, const int16_t *pcm, uint8_t *out);
void sbc_ref_dec_init(SbcRefDec *d);
// Decodes one frame into out (interleaved doubles, PCM16 scale). Returns samples per channel,
// or -1 on a bad header, -2 on a CRC mismatch.
int  sbc_ref_decode(SbcRefDec *d, const uint8_t *in, int n, double *out, int *channels);

#endif
