/*
 * rate_win.h: payload bit rate over whole-second windows, for the Bluetooth AAC and AirPlay streams.
 * SDK-free; the caller supplies the microsecond clock.
 */
#ifndef RATE_WIN_H
#define RATE_WIN_H

#include <stdint.h>

#define RATE_WIN_US     1000000u
#define RATE_WIN_STALE  2000000u   // no bytes this long: the rate reads 0 and the next window starts afresh

typedef struct {
    uint32_t bytes, t, bps;   // bytes this window, its start (0 none), the last whole window's mean bit/s
} RateWin;

static inline void rate_win_add(RateWin *w, uint32_t now, uint32_t n) {
    if (!now) now = 1u;
    uint32_t el = now - w->t;
    if (!w->t || el >= RATE_WIN_STALE) {
        w->bytes = w->bps = 0;
        w->t = now;
    } else if (el >= RATE_WIN_US) {
        w->bps = (uint32_t)((uint64_t)w->bytes * 8000000u / el);
        w->bytes = 0;
        w->t = now;
    }
    w->bytes += n;
}

static inline uint32_t rate_win_bps(const RateWin *w, uint32_t now) {
    return w->t && now - w->t < RATE_WIN_STALE ? w->bps : 0u;
}

#endif // RATE_WIN_H
