/*
 * bt_resume.h: a phone that was playing when a switch started Bluetooth over is told to play again once it is back.
 * Most phones reconnect by themselves and stay paused. SDK-free, host-tested (bt_both_test.c); bt_audio.c steps it.
 */
#ifndef BT_RESUME_H
#define BT_RESUME_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "bt_host.h"

#define BT_RESUME_FOR_US  60000000u   // later the user has gone on to something else
#define BT_RESUME_WAIT_US 1500000u    // the phone's own chance to start

typedef struct {
    bool     on, ready;
    uint8_t  addr[6];
    uint32_t at, ready_at;
} BtResume;

static inline void bt_resume_arm(BtResume *r, const uint8_t addr[6], uint32_t now) {
    memcpy(r->addr, addr, 6);
    r->on = true;
    r->ready = false;
    r->at = now;
}
// Bluetooth starts over once more while the phone is still awaited.
static inline void bt_resume_again(BtResume *r, uint32_t now) { r->at = now; r->ready = false; }
static inline void bt_resume_done(BtResume *r) { r->on = false; }
// Bluetooth is about to start over. plays: this phone plays into Bluetooth, the input. by_user: a switch was used; the
// radio's own restarts may repeat for hours and do not make the minute longer.
static inline void bt_resume_note(BtResume *r, bool plays, const uint8_t peer[6], bool by_user, uint32_t now) {
    if (plays) bt_resume_arm(r, peer, now);
    else if (r->on && by_user) bt_resume_again(r, now);
}
// A transport command of the user's. sent: it reached the phone; else there is none yet, and a pause or stop still counts.
static inline void bt_resume_user(BtResume *r, uint8_t action, bool sent) {
    if (sent || action == BT_PT_PAUSE || action == BT_PT_STOP) r->on = false;
}

// peer: the connected phone. ready: it can be told, and its stream is set up, so the sound comes here. True: send play,
// then bt_resume_done().
static inline bool bt_resume_step(BtResume *r, bool connected, const uint8_t *peer, bool ready, bool streaming, uint32_t now) {
    if (!r->on) return false;
    if (now - r->at > BT_RESUME_FOR_US || streaming || (connected && memcmp(peer, r->addr, 6) != 0)) {
        r->on = false;
        return false;
    }
    if (!connected || !ready) r->ready = false;
    else if (!r->ready) r->ready = true, r->ready_at = now;
    return r->ready && now - r->ready_at >= BT_RESUME_WAIT_US;
}

#endif // BT_RESUME_H
