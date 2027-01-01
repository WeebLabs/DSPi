/*
 * bt_tap.c: see bt_tap.h. The writer runs inside the audio pipeline, so it lives in RAM.
 */
#include "bt_tap.h"
#include "radio_ram.h"

#include <string.h>

#define UNITY       65536u
#define STEP        (UNITY / BT_TAP_FADE + 1u)
#define MASK        (BT_TAP_FRAMES - 1u)
#define FENCE()     __atomic_thread_fence(__ATOMIC_SEQ_CST)   // DMB on the RP2350

typedef int32_t __attribute__((may_alias)) RowS24;   // the rows are declared float (output_s24.h)

BtTap bt_tap;

void RADIO_HOT_RAM(bt_tap_begin)(uint32_t n) {
    BtTap *t = &bt_tap;
    t->put = false;
    if (!n) return;
    bool on = t->on;
    uint8_t want = t->want;
    if (!t->gain) t->pair = want;   // changes only in silence
    uint32_t fill = t->w - t->r;
    if (!on) t->full = false;
    else if (fill + n > BT_TAP_FRAMES) t->full = true;
    else if (fill <= BT_TAP_FRAMES / 2u) t->full = false;
    if (t->full || fill + n > BT_TAP_FRAMES) {
        if (on) t->skipped += n;
        t->gain = 0;   // the gap ends in a fade in
        return;
    }
    t->up = on && t->pair == want;
    t->put = t->up || t->gain;
}

void RADIO_HOT_RAM(bt_tap_put)(unsigned ch, const int32_t *row, uint32_t n) {
    BtTap *t = &bt_tap;
    const RowS24 *x = (const RowS24 *)row;
    int16_t *o = t->pcm + ch;
    uint32_t w = t->w, g = t->gain;
    for (uint32_t i = 0; i < n; i++) {
        int32_t v = 0;
        if (t->up) {
            g += STEP;
            if (g > UNITY) g = UNITY;
        } else {
            g = g > STEP ? g - STEP : 0u;
        }
        if (x) {
            v = x[i];
            if (g != UNITY) v = (int32_t)(((int64_t)v * (int32_t)g) >> 16);
            v = (v + 128) >> 8;
            if (v > 32767) v = 32767;
            else if (v < -32768) v = -32768;
        }
        o[2u * ((w + i) & MASK)] = (int16_t)v;
    }
    if (ch == 0) return;
    t->gain = g;
    FENCE();
    t->w = w + n;
}

uint32_t bt_tap_fill(void) { return bt_tap.w - bt_tap.r; }

uint32_t bt_tap_get(int16_t *out, uint32_t n) {
    BtTap *t = &bt_tap;
    uint32_t r = t->r, k = t->w - r;
    FENCE();
    if (k > n) k = n;
    for (uint32_t i = 0; i < k; i++) {
        const int16_t *p = t->pcm + 2u * ((r + i) & MASK);
        out[2u * i] = p[0];
        out[2u * i + 1u] = p[1];
    }
    if (k < n) memset(out + 2u * k, 0, 4u * (n - k));
    FENCE();
    t->r = r + k;
    return k;
}

void bt_tap_flush(void) { bt_tap.r = bt_tap.w; }
