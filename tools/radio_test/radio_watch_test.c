/*
 * radio_watch_test.c: when a radio chip that no longer answers is restarted (radio_watch.h).
 */
#include <stdio.h>
#include <string.h>
#include "radio_watch.h"
#include "test_util.h"

#define S 1000000u

// One second of a radio: frames taken in, bus errors, commands that timed out.
static bool sec(RadioWatch *w, uint32_t *t, uint32_t c[3], RadioWatchState st, uint32_t rx, uint32_t err, uint32_t tmo) {
    c[0] += rx, c[1] += err, c[2] += tmo;
    return radio_watch(w, *t += S, st, c[0], c[1], c[2]);
}
static void t_watch(void) {
    RadioWatch w = { 0 };
    uint32_t t = 0xFFFF0000u, c[3] = { 7, 1427, 2 };
    int n = 0;
    for (int i = 0; i < 100; i++) n += sec(&w, &t, c, RADIO_WATCH_UP, 0, 0, 0);
    CHECK(!n, "a quiet radio is not a dead one");
    for (int i = 0; i < 100; i++) n += sec(&w, &t, c, RADIO_WATCH_UP, 1, 9000, 1);
    CHECK(!n, "errors and late answers while frames arrive: it lives");
    for (int i = 0; i < 100; i++) n += sec(&w, &t, c, RADIO_WATCH_UP, 0, i % 5 ? 5000 : 0, 0);
    CHECK(!n, "bursts of errors that end");
    sec(&w, &t, c, RADIO_WATCH_UP, 1, 0, 0);
    for (int i = 0; i < 4; i++) n += sec(&w, &t, c, RADIO_WATCH_UP, 0, 5000, 0);
    CHECK(!n && !radio_watch(&w, t + 10, RADIO_WATCH_UP, c[0], c[1] + 9000, c[2]), "four seconds of errors and no frame: not yet");
    CHECK(sec(&w, &t, c, RADIO_WATCH_UP, 0, 5000, 0), "five: it is restarted");
    for (int i = 0; i < 3; i++) n += sec(&w, &t, c, RADIO_WATCH_BOOTING, 0, 0, 0);
    for (int i = 0; i < 26; i++) n += sec(&w, &t, c, RADIO_WATCH_UP, 0, 5000, 1);
    CHECK(!n, "dead again at once: not within 30 s");
    CHECK(sec(&w, &t, c, RADIO_WATCH_UP, 0, 5000, 1), "then once more");
    for (int i = 0; i < 59; i++) n += sec(&w, &t, c, RADIO_WATCH_ERROR, 0, 0, 0);
    CHECK(!n, "it does not come up: twice the wait");
    CHECK(sec(&w, &t, c, RADIO_WATCH_ERROR, 0, 0, 0), "tried again after a minute");
    for (int k = 0; k < 6; k++) {
        int i = 1;
        while (i < 3000 && !sec(&w, &t, c, RADIO_WATCH_ERROR, 0, 0, 0)) i++;
        CHECK(i == (k < 2 ? 120 << k : 480), "try %d after %d s: the wait doubles up to 8 minutes", k, i);
    }
    for (int i = 0; i < 700; i++) n += sec(&w, &t, c, RADIO_WATCH_UP, 3, 0, 0);
    for (int i = 0; i < 4; i++) n += sec(&w, &t, c, RADIO_WATCH_UP, 0, 900, 0);
    CHECK(!n && sec(&w, &t, c, RADIO_WATCH_UP, 0, 900, 0), "fine for ten minutes: the next one is handled at once");
    int again = 1;
    while (again < 3000 && !sec(&w, &t, c, RADIO_WATCH_ERROR, 0, 0, 0)) again++;
    CHECK(again == 30, "and what went before is forgotten: tried again after %d s, as the first time", again);

    memset(&w, 0, sizeof w);
    sec(&w, &t, c, RADIO_WATCH_UP, 1, 0, 0);
    CHECK(!sec(&w, &t, c, RADIO_WATCH_UP, 0, 0, 1) && !sec(&w, &t, c, RADIO_WATCH_UP, 0, 0, 0) && !sec(&w, &t, c, RADIO_WATCH_UP, 0, 0, 1), "two commands without an answer");
    CHECK(sec(&w, &t, c, RADIO_WATCH_UP, 0, 0, 1), "three in a row and not a frame since: dead");
    memset(&w, 0, sizeof w);
    for (int i = 0; i < 2000; i++) n += sec(&w, &t, c, RADIO_WATCH_ERROR, 0, 0, 0);
    CHECK(!n, "a radio that never came up is left alone, as before");
}

int main(void) {
    t_watch();
    return test_summary("radio_watch_test");
}
