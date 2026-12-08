/*
 * bt_auto.h: the auto switch's return on disconnect and when the Bluetooth notify events are due, kept
 * SDK-free so the rules are host-tested (current_architecture.md "Bluetooth return on disconnect").
 */
#ifndef BT_AUTO_H
#define BT_AUTO_H

#include <stdbool.h>
#include <stdint.h>
#include "bt_host.h"

// The input to return to, stored plus one so zeroed .bss (a reboot) reads as none.
#define BT_AUTO_NONE 0u

// The auto switch queued the move from `active` to Bluetooth `bt`: remember where it came from.
// Bluetooth already playing (a pause and resume) keeps what an earlier move remembered.
static inline uint8_t bt_auto_arm(uint8_t ret, uint8_t active, uint8_t bt) {
    return active == bt ? ret : (uint8_t)(active + 1u);
}

// The link is gone for good: down with the controller up and no reconnect round or stale-link retry
// paging (a controller restart is followed by one), so a phone that comes straight back finds Bluetooth.
static inline bool bt_auto_link_gone(const BtHost *h, bool ctl_ready) {
    return ctl_ready && h->state == BT_HOST_READY && !h->connected && !h->ini && !(h->retry & BT_RETRY_ON);
}

// The input to request now (plus one), BT_AUTO_NONE when nothing is due. target: the input playing or
// queued. *ret is spent when the return fires, and dropped with auto switch off or Bluetooth no longer the target.
static inline uint8_t bt_auto_return(uint8_t *ret, bool auto_on, uint8_t target, uint8_t bt, bool gone) {
    uint8_t r = *ret;
    if (r == BT_AUTO_NONE || (auto_on && target == bt && !gone)) return BT_AUTO_NONE;
    *ret = BT_AUTO_NONE;
    return auto_on && target == bt ? r : BT_AUTO_NONE;
}

// NOTIFY_EVT_BT_STATE byte 4.
enum { BT_NOTE_F_CONNECTED = 0x01, BT_NOTE_F_STREAMING = 0x02, BT_NOTE_F_AVRCP = 0x04, BT_NOTE_F_ARMED = 0x08 };
// Byte 6: what moved the input since the last event (ORed until it is sent).
enum { BT_NOTE_M_AUTO = 0x01, BT_NOTE_M_RETURN = 0x02 };
// Play state (byte 5) as bt_audio_np_state() reports it: 0 no phone, 1 stopped, 2 paused, 3 playing.
static inline uint8_t bt_auto_play(const BtHost *h) {
    if (!h->connected) return 0u;
    if (bt_rc_toggle_pauses(h)) return 3u;
    // AVRCP 1.6 6.7.1: 0 stopped; paused, an error and no report at all read as paused.
    return (h->np.flags & BT_NP_PS_KNOWN) && h->np.ps == 0 ? 1u : 2u;
}
static inline uint8_t bt_auto_flags(const BtHost *h, uint8_t ret) {
    uint8_t f = ret != BT_AUTO_NONE ? (uint8_t)BT_NOTE_F_ARMED : 0u;
    if (!h) return f;
    return (uint8_t)(f | (h->connected ? BT_NOTE_F_CONNECTED : 0u) |
                     (h->av.state == BT_AV_STREAMING ? BT_NOTE_F_STREAMING : 0u) | (h->rc.ch ? BT_NOTE_F_AVRCP : 0u));
}

// What the last events carried. Ticking positions, seeks and re-anchors are not in it, so they send nothing.
typedef struct {
    uint8_t link, play, seq;
    uint8_t moved;   // BT_NOTE_M_* not yet sent
} BtNote;
enum { BT_NOTE_STATE = 1, BT_NOTE_TEXT = 2 };
// Which events are due (BT_NOTE_*), taking the new values as sent. *moved gets the moves to send.
static inline uint8_t bt_note_due(BtNote *n, uint8_t link, uint8_t play, uint8_t seq, uint8_t *moved) {
    uint8_t due = (n->moved || link != n->link || play != n->play ? BT_NOTE_STATE : 0u) |
                  (seq != n->seq ? BT_NOTE_TEXT : 0u);
    *moved = n->moved;
    n->link = link;
    n->play = play;
    n->seq = seq;
    n->moved = 0;
    return due;
}

#endif // BT_AUTO_H
