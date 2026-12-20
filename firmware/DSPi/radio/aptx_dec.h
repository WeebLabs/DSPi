/*
 * aptx_dec.h: aptX and aptX HD decoder (four-band ADPCM and a two-stage QMF tree), stereo, integer
 * only and SDK-free. Output is 24-bit for both. Design, sync rules and numbers: current_architecture.md
 * "aptX decoder".
 */
#ifndef APTX_DEC_H
#define APTX_DEC_H

#include <stdbool.h>
#include <stdint.h>

#define APTX_PAIRS        4u     // stereo sample pairs per block
#define APTX_BLOCK        4u     // bytes per block, aptX
#define APTX_HD_BLOCK     6u     // bytes per block, aptX HD
#define APTX_HUNT_BLOCKS  16u    // blocks a candidate alignment must pass before audio resumes
#define APTX_HOLD         (APTX_HUNT_BLOCKS * APTX_HD_BLOCK + APTX_HD_BLOCK - 1u)

#define APTX_TAPS   54u          // prediction orders 24 + 12 + 6 + 12
// Histories are stored twice so no window wraps: 16 taps per synthesis filter, order + 1 differences per band.
#define APTX_QMF_LEN 32u
#define APTX_RD_LEN  116u

// Field order and widths are fixed by aptx_dec_m33.S (asserted in aptx_dec.c).
typedef struct {
    int32_t sw0, sw1;        // weights of the two-pole sign predictor
    int32_t recon;           // last reconstructed subband sample (the QMF input)
    int32_t pred;            // two-pole prediction; the predicted sample is clip24(pred + pdiff)
    int32_t pdiff;           // predicted difference
    int32_t qfac;            // quantisation step
    int16_t fsel;            // step selector, 0 to the band's maximum
    uint16_t head;           // ring slot of the newest difference
    int16_t psign1, psign0;  // signs of the last two reconstructed sums (newest first), never 0
} AptxBand;

typedef struct {
    AptxBand b[4];
    uint32_t hist;                  // codeword history that seeds the dither
    int32_t dw[APTX_TAPS];          // prediction weights, bands in order
    int32_t rd[APTX_RD_LEN];        // difference rings, newest first, bands in order
    int32_t qin[4][APTX_QMF_LEN];   // inner synthesis filters: bands 0+1 then 2+3, two each
    int32_t qout[2][APTX_QMF_LEN];  // outer synthesis filters
} AptxChan;

typedef struct {
    uint32_t blocks;         // blocks decoded with good sync (stream API)
    uint32_t sync_errors;    // parity failures while locked
    uint32_t relocks;        // alignments found after a loss
    uint32_t skipped;        // bytes discarded while hunting
    uint32_t lock_at;        // stream byte offset of the first block of the latest alignment
} AptxStats;

typedef struct {
    AptxChan ch[2];
    const void *tab;         // the variant's band tables
    uint8_t  hd, bs;         // HD flag and bytes per block
    uint8_t  pin, pout;      // inner and outer QMF ring positions, shared by every filter
    uint8_t  sync;           // block index mod 8: the eighth carries the odd parity
    uint8_t  locked;
    uint8_t  held;           // bytes in hold
    uint8_t  hold[APTX_HOLD];
    uint32_t in_total;       // stream bytes taken so far
    AptxStats st;
    uintptr_t kern;          // Cortex-M33 builds: address of the block kernel in use (aptx_dec_place)
} AptxDec;

// Starts a stream: silent state, sync index 0, locked (a stream is expected to start on a block).
void aptx_dec_init(AptxDec *d, bool hd);
// Silent signal state and sync index 0, keeping the variant, stream position and statistics.
void aptx_dec_reset(AptxDec *d);
// One block (4 or 6 B) into 4 pairs (left, right) of 24-bit samples. The state advances either way;
// false when the block's sync parity is wrong.
bool aptx_dec_block(AptxDec *d, const uint8_t *in, int32_t *lr);
// Any run of stream bytes, ending anywhere. Writes whole blocks of pairs, at most max_pairs, and sets
// *used to the bytes taken. Lost alignment is found again by parity alone; audio resumes on a fresh state.
unsigned aptx_dec_stream(AptxDec *d, const uint8_t *in, unsigned n, int32_t *lr, unsigned max_pairs,
                         unsigned *used);

// Cortex-M33 builds run from copies in RAM: copy aptx_dec_place_sizes() bytes of kernel code (0 in C builds,
// 4-byte aligned, executable) and tables (8-byte aligned) with aptx_dec_place() after aptx_dec_init().
void aptx_dec_place_sizes(bool hd, unsigned *code, unsigned *tables);
void aptx_dec_place(AptxDec *d, void *code, void *tables);
// The same copy in pieces: the caller copies those sizes from these sources, then points d at the copies.
void aptx_dec_place_src(bool hd, const void **code, const void **tables);
void aptx_dec_place_use(AptxDec *d, void *code, void *tables);

// Up to n >= 1 whole blocks of contiguous input into 4 pairs each, through the kernel in use, ending after
// the first block that fails sync (it is decoded too). Returns the blocks that passed.
typedef unsigned (*AptxKern)(AptxDec *d, const uint8_t *in, int32_t *lr, unsigned n);
static inline unsigned aptx_dec_run(AptxDec *d, const uint8_t *in, int32_t *lr, unsigned n) {
    return ((AptxKern)d->kern)(d, in, lr, n);
}

#ifdef APTX_DEC_TEST_HOOK
// Host tests only: uses of each table index, by variant, band and index (coverage of the tables).
extern uint32_t aptx_dec_cover[2][4][256];
#endif

#endif // APTX_DEC_H
