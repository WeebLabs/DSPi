/*
 * bt_tap.h: the Bluetooth source's tap on one output pair (DSPI_BT_SOURCE builds): finalized 24-bit
 * rows in, 16-bit stereo frames out through a ring. One writer (the audio pipeline, on whichever core
 * runs the pair), one reader (bt_src.c on the main loop). SDK-free.
 */
#ifndef BT_TAP_H
#define BT_TAP_H

#include <stdbool.h>
#include <stdint.h>

#define BT_TAP_FRAMES       4096u    // 85 ms at 48 kHz; a power of two
#define BT_TAP_FADE         480u     // samples of a full fade: start, stop, pair change
#define BT_TAP_PAIRS        4u

typedef struct {
    // Main loop, taken over at the next block.
    volatile bool     on;            // a stream at the pipeline's rate takes the audio
    volatile uint8_t  want;          // the pair to send, 0 to 3
    // The block under way. bt_tap_begin() sets it before core 1 gets the block, so exactly one pair writes.
    bool              put;           // this block goes into the ring
    bool              up;            // it fades in (or stays), else out
    bool              full;          // the reader fell behind: blocks are left out until the ring is half empty
    uint8_t           pair;
    uint32_t          gain;          // at the block's first sample, 65536 is unity
    volatile uint32_t w, r;          // frames written and read, free running
    volatile uint32_t skipped;       // frames left out, never cleared
    int16_t           pcm[2u * BT_TAP_FRAMES];
} BtTap;
extern BtTap bt_tap;

// Writer. begin: once per block of n frames, on core 0 before any pair is finalized; n 0 for a block no
// output takes. put: channel ch (0, then 1) of bt_tap.pair, only while bt_tap.put; row NULL is silence.
void bt_tap_begin(uint32_t n);
void bt_tap_put(unsigned ch, const int32_t *row, uint32_t n);

// Reader. get takes up to n frames, fills the rest with silence and returns what it took.
uint32_t bt_tap_fill(void);
uint32_t bt_tap_get(int16_t *out, uint32_t n);
void bt_tap_flush(void);

#endif // BT_TAP_H
