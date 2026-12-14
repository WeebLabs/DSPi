/*
 * sbc_dec.h: SBC decoder (A2DP 1.3 appendix B), 32-bit fixed point. SBC_WIDE (RP2350) uses
 * 64-bit products with bit-identical output. SDK-free; decodes one block per call.
 * Design: current_architecture.md "Bluetooth audio"; plan: wifi_bluetooth/bluetooth_audio_subplan.md.
 */
#ifndef SBC_DEC_H
#define SBC_DEC_H

#include <stdbool.h>
#include <stdint.h>

#ifndef SBC_WIDE
#if defined(PICO_RP2350) && PICO_RP2350
#define SBC_WIDE 1
#else
#define SBC_WIDE 0
#endif
#endif

#define SBC_SYNC          0x9Cu
#define SBC_MAX_SB        8u
#define SBC_MAX_CH        2u
#define SBC_FRAME_MAX     524u    // dual channel, 8 subbands, 16 blocks, bitpool 128

enum { SBC_MODE_MONO = 0, SBC_MODE_DUAL, SBC_MODE_STEREO, SBC_MODE_JOINT };
enum { SBC_ALLOC_LOUDNESS = 0, SBC_ALLOC_SNR };
// sbc_dec_begin() failures. Values reach hosts (RADIO.BT_AUDIO_STATUS): append only.
enum { SBC_E_SYNC = -1, SBC_E_HEADER = -2, SBC_E_SHORT = -3, SBC_E_CRC = -4 };

typedef struct {
    uint8_t  freq;        // 0 16 kHz, 1 32 kHz, 2 44.1 kHz, 3 48 kHz
    uint8_t  blocks;      // 4, 8, 12 or 16
    uint8_t  mode;        // SBC_MODE_*
    uint8_t  alloc;       // SBC_ALLOC_*
    uint8_t  subbands;    // 4 or 8
    uint8_t  bitpool;
    uint8_t  channels;
    uint16_t len;         // frame bytes, padding included
} SbcHdr;

// Field order: sbc_dec_m0.S reads the fields before v at fixed offsets (asserted in sbc_dec.c).
typedef struct {
    uint8_t  head;        // history slot of the newest block
    SbcHdr   h;
    uint8_t  join;        // bit sb: subband sb is joint coded in this frame
    uint8_t  block;       // next block of the frame
    uint8_t  bits[SBC_MAX_CH][SBC_MAX_SB];
    uint8_t  sf[SBC_MAX_CH][SBC_MAX_SB];
    const uint8_t *p;     // frame being decoded; must stay valid until its last block
    uint16_t pos;         // bit position of the next audio sample
    uint16_t blkbits;     // audio bits per block in this frame
    int32_t  v[SBC_MAX_SB][10][SBC_MAX_CH];   // synthesis history by row, slot and channel (row order: sbc_dec.c)
} SbcDec;

// Parses and checks a frame header. Returns the frame length (bytes) or an SBC_E_* value.
int sbc_parse_header(const uint8_t *p, uint16_t n, SbcHdr *h);
// Bit rate of a stream of frames with header bytes 1 to 3 hdr (A2DP 12.9 frame length); 0 when they do not parse.
uint32_t sbc_bitrate(const uint8_t hdr[3]);
// Silence in the history; call when the stream (or its configuration) starts over.
void sbc_dec_reset(SbcDec *d);
// Parses header, CRC, scale factors and bit allocation of the frame at p (n bytes available).
// Returns the frame length or an SBC_E_* value; on error no block may be decoded.
int sbc_dec_begin(SbcDec *d, const uint8_t *p, uint16_t n);
// Decodes the next block: h.subbands samples per channel into out0 and out1 (out1 unused for
// mono), Q31 full scale. Returns false once every block of the frame is done.
bool sbc_dec_block(SbcDec *d, int32_t *out0, int32_t *out1);
// The same as M pairs (left, right) of PCM16, rounded half up and saturated; mono doubled.
bool sbc_dec_block16(SbcDec *d, int16_t *lr);
// Passes over the next block without synthesis (the history is left as it was). False at the end.
bool sbc_dec_skip_block(SbcDec *d);
// Whole frame. Returns samples per channel (blocks x subbands) or an SBC_E_* value.
int sbc_dec_frame(SbcDec *d, const uint8_t *p, uint16_t n, int32_t *out0, int32_t *out1);

#ifdef SBC_DEC_TEST_HOOK
// Host tests only: every quantised sample as read, and the dequantised subband value.
extern void (*sbc_dec_test_hook)(uint8_t blk, uint8_t ch, uint8_t sb, uint16_t q, int32_t s);
#endif

#endif // SBC_DEC_H
