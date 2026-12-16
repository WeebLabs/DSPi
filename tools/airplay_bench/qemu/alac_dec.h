/*
 * alac_dec.h: Apple Lossless decoder for the AirPlay receiver, 16-bit, one or two channels, in
 * steps. SDK-free, no heap, no tables. Written from the format; notes and step sizes:
 * current_architecture.md "ALAC decoder".
 */
#ifndef ALAC_DEC_H
#define ALAC_DEC_H

#include <stdbool.h>
#include <stdint.h>

#ifndef ALAC_MAX_FRAMES
#define ALAC_MAX_FRAMES 352u   // RAOP's frame length; host tests may raise it
#endif
#define ALAC_PAD        8u     // zero bytes the caller leaves after a packet (reads run 4 bytes ahead)
#define ALAC_RICE_RUN   64u    // samples a residual step decodes
#define ALAC_PRED_OPS   1024u  // predictor taps a step runs (samples = this over the order plus one)
#define ALAC_ESC_RUN    128u   // frames an uncompressed step reads

// Failures: the packet is abandoned. Values may reach hosts: append only.
enum { ALAC_E_DATA = -1, ALAC_E_SYNTAX = -2, ALAC_E_UNSUPPORTED = -3, ALAC_E_CONFIG = -4 };

typedef struct {
    uint16_t frame_len;           // samples per channel in a full frame
    uint8_t  bit_depth;           // 16 only
    uint8_t  pb, mb, kb;          // Rice history multiplier, initial history, limit
    uint8_t  channels;            // 1 or 2
} AlacConfig;

typedef struct {
    uint8_t mode, den, pbf, num;  // prediction mode, quantisation, Rice multiplier factor, order
    int16_t coefs[32];            // adapted while the channel decodes
} AlacChan;

typedef struct {
    AlacConfig cfg;
    int32_t   *buf[2];            // ALAC_MAX_FRAMES residuals, then samples, per channel (in place)
    const uint8_t *p;             // the packet, ALAC_PAD zero bytes past len
    uint32_t   len, pos;          // bytes, and bit position
    uint32_t   mb;                // Rice history of the channel in progress
    uint16_t   n;                 // samples per channel in this frame
    uint16_t   c;                 // progress of the phase in samples
    uint16_t   out;               // frames handed to alac_dec_output()
    uint8_t    phase, ch, nch, chanbits, zmode, mixbits;
    int8_t     mixres;
    AlacChan   cp[2];
} AlacDec;

// A configuration the decoder takes: 16-bit, one or two channels, up to ALAC_MAX_FRAMES.
bool alac_config_ok(const AlacConfig *c);
// The stream's configuration, from the RTSP fmtp line. ALAC_E_CONFIG when alac_config_ok() refuses it;
// the decoder then refuses every packet.
int alac_dec_init(AlacDec *d, const AlacConfig *c, int32_t *u, int32_t *v);
// A packet of len bytes at p (followed by ALAC_PAD zero bytes): parses the frame header. 0 or < 0.
int alac_dec_begin(AlacDec *d, const uint8_t *p, uint32_t len);
// One unit of the packet begun: > 0 more to do, 0 decoded, < 0 failed.
int alac_dec_step(AlacDec *d);
// Samples per channel in the packet decoded (valid once alac_dec_begin() succeeded).
static inline uint16_t alac_dec_samples(const AlacDec *d) { return d->n; }
// The next k frames of the decoded packet as interleaved stereo PCM16 (mono duplicated).
void alac_dec_output(AlacDec *d, int16_t (*out)[2], uint32_t k);
// Passes over the next k frames of the decoded packet.
static inline void alac_dec_skip(AlacDec *d, uint32_t k) {
    d->out = (uint16_t)(k < (uint32_t)(d->n - d->out) ? d->out + k : d->n);
}

#endif // ALAC_DEC_H
