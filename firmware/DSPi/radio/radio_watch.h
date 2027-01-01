/*
 * radio_watch.h: notices a radio chip that has stopped answering and says when to restart it. Seen 2026-12-31: bus
 * errors by the thousand, commands timing out, no frame, while the driver still held the radio for up.
 * SDK-free, host-tested (bt_both_test.c); wireless.c asks it on every full pass.
 */
#ifndef RADIO_WATCH_H
#define RADIO_WATCH_H

#include <stdbool.h>
#include <stdint.h>

#define RADIO_WATCH_ERRS   200u   // bus errors in a second; a radio that works makes none
#define RADIO_WATCH_BAD    5u     // such seconds in a row without a frame
#define RADIO_WATCH_TMO    3u     // or commands without an answer since the last frame
#define RADIO_WATCH_HOLD   30u    // s to the next restart, doubled each time up to 480
#define RADIO_WATCH_FINE   600u   // s without a complaint: the next restart comes at once again

typedef enum { RADIO_WATCH_OFF = 0, RADIO_WATCH_BOOTING, RADIO_WATCH_UP, RADIO_WATCH_ERROR } RadioWatchState;

typedef struct {
    uint32_t at, rx, err, tmo;   // the last second's end and counters; tmo: when a frame last came
    uint16_t hold, fine;         // s
    uint8_t  bad, tries;
    bool     seen;
} RadioWatch;

// rx: frames taken from the radio, err: bus status errors, tmo: ioctl timeouts, all since power-on.
static inline bool radio_watch(RadioWatch *w, uint32_t now, RadioWatchState st, uint32_t rx, uint32_t err, uint32_t tmo) {
    if (w->seen && now - w->at < 1000000u) return false;
    bool first = !w->seen;
    uint32_t de = err - w->err;
    if (first || st != RADIO_WATCH_UP || rx != w->rx) w->tmo = tmo, w->bad = 0;
    else w->bad = de >= RADIO_WATCH_ERRS ? (uint8_t)(w->bad + (w->bad < 255u)) : 0u;
    w->seen = true;
    w->at = now;
    w->rx = rx;
    w->err = err;
    if (first) return false;
    if (w->hold) w->hold--;
    bool dead = st == RADIO_WATCH_ERROR ? w->tries != 0 : st == RADIO_WATCH_UP && (w->bad >= RADIO_WATCH_BAD || tmo - w->tmo >= RADIO_WATCH_TMO);
    if (!dead) {
        if (st == RADIO_WATCH_UP && !w->bad && ++w->fine >= RADIO_WATCH_FINE) w->fine = 0, w->tries = 0;
        return false;
    }
    w->fine = 0;
    if (w->hold) return false;
    w->hold = (uint16_t)(RADIO_WATCH_HOLD << (w->tries < 4u ? w->tries : 4u));
    if (w->tries < 5u) w->tries++;
    w->bad = 0;
    w->tmo = tmo;
    return true;
}

#endif // RADIO_WATCH_H
