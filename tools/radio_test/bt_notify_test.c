/*
 * bt_notify_test.c: the Bluetooth notify events (0x13 state, 0x14 now playing, 0x15 AAC) and INPUT.SOURCES (0x16) through notify.c,
 * and when bt_audio.c's bt_note() finds them due (radio/bt_auto.h).
 */
#include <string.h>

#include "bulk_params.h"
#include "notify.h"
#include "bt_auto.h"
#include "test_util.h"

void bulk_params_collect(WireBulkParams *out) { memset(out, 0, sizeof *out); }

// The next packet for consumer c (0 when none), taken off its queue.
static uint16_t next(NotifyConsumer c, uint8_t *b) {
    uint16_t n = notify_peek_next_for(c, b, 64);
    if (n) notify_commit_pop_for(c);
    return n;
}
static bool pkt_is(const uint8_t *b, uint16_t n, uint8_t evt, const uint8_t want[4]) {
    return n == 8 && b[0] == NOTIFY_V2_VERSION && b[1] == evt && b[2] == 0 && !memcmp(b + 4, want, 4);
}

// bt_note() as bt_audio.c runs it, against a ring push.
static BtNote g_note;
static void note(uint8_t link, uint8_t play, uint8_t seq, uint8_t ret) {
    uint8_t moved, due = bt_note_due(&g_note, link, play, seq, &moved);
    if (due & BT_NOTE_STATE) notify_push_bt_state(link, play, moved, ret);
    if (due & BT_NOTE_TEXT) notify_push_bt_now_playing(seq);
}

int main(void) {
    uint8_t b[64];
    notify_init();
    notify_consumer_set_active(NOTIFY_CONSUMER_UART, true);

    // Formatting, on the USB and the UART consumers alike.
    notify_push_bt_state(BT_NOTE_F_CONNECTED | BT_NOTE_F_STREAMING | BT_NOTE_F_ARMED, 3, BT_NOTE_M_AUTO, 0);
    uint16_t n = next(NOTIFY_CONSUMER_USB, b);
    uint8_t seq0 = b[3];
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_STATE, (const uint8_t[]){ 0x0B, 3, 1, 0 }), "state: [2, 0x13, 0, seq, 0x0B, 3, 1, 0]");
    n = next(NOTIFY_CONSUMER_UART, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_STATE, (const uint8_t[]){ 0x0B, 3, 1, 0 }) && b[3] == seq0, "the UART gets the same");
    notify_push_bt_now_playing(42);
    n = next(NOTIFY_CONSUMER_USB, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_NOW_PLAYING, (const uint8_t[]){ 42, 0, 0, 0 }) && b[3] == (uint8_t)(seq0 + 1u),
          "now playing: [2, 0x14, 0, seq + 1, 42, 0, 0, 0]");
    next(NOTIFY_CONSUMER_UART, b);
    CHECK(notify_peek_next_for(NOTIFY_CONSUMER_USB, b, 7) == 0, "a buffer under 8 bytes gets nothing");
    CHECK(!next(NOTIFY_CONSUMER_USB, b) && !next(NOTIFY_CONSUMER_UART, b), "both drained");

    // Coalescing: a burst is one packet with the latest state, and every move of the burst ORed in.
    notify_push_bt_state(BT_NOTE_F_CONNECTED, 2, BT_NOTE_M_AUTO, 0);
    notify_push_bt_state(0, 0, BT_NOTE_M_RETURN, 0xFF);
    notify_push_bt_now_playing(1);
    notify_push_bt_now_playing(2);
    notify_push_bt_state(0, 0, 0, 0xFF);
    n = next(NOTIFY_CONSUMER_USB, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_STATE, (const uint8_t[]){ 0, 0, 3, 0xFF }), "burst: one state, latest, moves ORed");
    n = next(NOTIFY_CONSUMER_USB, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_NOW_PLAYING, (const uint8_t[]){ 2, 0, 0, 0 }), "burst: one now playing, latest count");
    CHECK(!next(NOTIFY_CONSUMER_USB, b), "two packets for the burst");
    // An entry one consumer already took is not rewritten: the next change is a new packet.
    notify_push_bt_state(BT_NOTE_F_CONNECTED, 1, 0, 0xFF);
    next(NOTIFY_CONSUMER_USB, b);
    notify_push_bt_state(BT_NOTE_F_CONNECTED, 2, 0, 0xFF);
    n = next(NOTIFY_CONSUMER_USB, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_STATE, (const uint8_t[]){ 1, 2, 0, 0xFF }), "after the USB took one: a fresh entry");
    while (next(NOTIFY_CONSUMER_UART, b)) {}

    // Due once per change: repeated polls with nothing new, a ticking position or a seek send nothing.
    note(BT_NOTE_F_CONNECTED, 3, 7, 0xFF);
    CHECK(next(NOTIFY_CONSUMER_USB, b) && b[1] == NOTIFY_EVT_BT_STATE, "first poll: the state");
    CHECK(next(NOTIFY_CONSUMER_USB, b) && b[1] == NOTIFY_EVT_BT_NOW_PLAYING && b[4] == 7, "and the text count");
    for (int i = 0; i < 1000; i++) note(BT_NOTE_F_CONNECTED, 3, 7, 0xFF);   // the heartbeat while a track plays
    CHECK(!next(NOTIFY_CONSUMER_USB, b), "a thousand polls with nothing new: nothing");
    note(BT_NOTE_F_CONNECTED, 2, 7, 0xFF);
    n = next(NOTIFY_CONSUMER_USB, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_STATE, (const uint8_t[]){ 1, 2, 0, 0xFF }) && !next(NOTIFY_CONSUMER_USB, b),
          "paused: one state event, no text event");
    note(BT_NOTE_F_CONNECTED, 2, 8, 0xFF);
    n = next(NOTIFY_CONSUMER_USB, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_NOW_PLAYING, (const uint8_t[]){ 8, 0, 0, 0 }) && !next(NOTIFY_CONSUMER_USB, b),
          "new text: one now playing event, no state event");

    // A move is sent even when the flags it changed are back by the next poll; then it is spent.
    g_note.moved |= BT_NOTE_M_AUTO;
    note(BT_NOTE_F_CONNECTED, 2, 8, 0xFF);
    n = next(NOTIFY_CONSUMER_USB, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_STATE, (const uint8_t[]){ 1, 2, BT_NOTE_M_AUTO, 0xFF }), "a move alone: sent");
    note(BT_NOTE_F_CONNECTED, 2, 8, 0xFF);
    CHECK(!next(NOTIFY_CONSUMER_USB, b), "the move is not sent twice");
    // The return: the arm goes and the link goes in one poll, one event.
    note(BT_NOTE_F_CONNECTED | BT_NOTE_F_ARMED, 3, 8, 2);
    next(NOTIFY_CONSUMER_USB, b);
    g_note.moved |= BT_NOTE_M_RETURN;
    note(0, 0, 8, 0xFF);
    n = next(NOTIFY_CONSUMER_USB, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_STATE, (const uint8_t[]){ 0, 0, BT_NOTE_M_RETURN, 0xFF }) && !next(NOTIFY_CONSUMER_USB, b),
          "link gone and returned: one event");
    while (next(NOTIFY_CONSUMER_UART, b)) {}

    // An inactive consumer sees none of it; the UDP holder from its registration on.
    notify_push_bt_state(1, 1, 0, 0xFF);
    CHECK(!notify_has_pending_for(NOTIFY_CONSUMER_UDP), "UDP not registered: nothing");
    next(NOTIFY_CONSUMER_USB, b);
    next(NOTIFY_CONSUMER_UART, b);
    notify_consumer_set_active(NOTIFY_CONSUMER_UDP, true);
    notify_push_bt_now_playing(9);
    n = next(NOTIFY_CONSUMER_UDP, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_NOW_PLAYING, (const uint8_t[]){ 9, 0, 0, 0 }), "UDP after registering: the event");
#ifdef DSPI_BT_AAC
    // The AAC setting (0x15): on/off and the configured codec, coalesced to the latest.
    while (next(NOTIFY_CONSUMER_USB, b)) {}
    while (next(NOTIFY_CONSUMER_UART, b)) {}
    while (next(NOTIFY_CONSUMER_UDP, b)) {}
    notify_push_bt_aac(true, 0xFF);
    notify_push_bt_aac(true, 1);
    n = next(NOTIFY_CONSUMER_USB, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_AAC, (const uint8_t[]){ 1, 1, 0, 0 }) && !next(NOTIFY_CONSUMER_USB, b),
          "AAC: [2, 0x15, 0, seq, 1, 1, 0, 0], one for the burst");
    n = next(NOTIFY_CONSUMER_UART, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_AAC, (const uint8_t[]){ 1, 1, 0, 0 }), "AAC: the UART gets it too");
    n = next(NOTIFY_CONSUMER_UDP, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_AAC, (const uint8_t[]){ 1, 1, 0, 0 }), "AAC: the UDP holder gets it too");
    notify_push_bt_aac(false, 0);
    n = next(NOTIFY_CONSUMER_UDP, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_BT_AAC, (const uint8_t[]){ 0, 0, 0, 0 }), "AAC off, SBC configured");
#endif
    // INPUT.SOURCES masks (0x16): every consumer formats it, a burst coalesces to the latest masks.
    while (next(NOTIFY_CONSUMER_USB, b)) {}
    while (next(NOTIFY_CONSUMER_UART, b)) {}
    while (next(NOTIFY_CONSUMER_UDP, b)) {}
    notify_push_input_sources(0x00FF, 0x0003);
    notify_push_input_sources(0x01FF, 0x0083);
    n = next(NOTIFY_CONSUMER_USB, b);
    uint8_t s0 = b[3];
    CHECK(pkt_is(b, n, NOTIFY_EVT_INPUT_SOURCES, (const uint8_t[]){ 0xFF, 0x01, 0x83, 0x00 }) && !next(NOTIFY_CONSUMER_USB, b),
          "sources: [2, 0x16, 0, seq, 0x01FF, 0x0083], one for the burst");
    n = next(NOTIFY_CONSUMER_UART, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_INPUT_SOURCES, (const uint8_t[]){ 0xFF, 0x01, 0x83, 0x00 }) && b[3] == s0, "sources: UART");
    n = next(NOTIFY_CONSUMER_UDP, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_INPUT_SOURCES, (const uint8_t[]){ 0xFF, 0x01, 0x83, 0x00 }), "sources: UDP holder");
    notify_push_input_sources(0x01FF, 0x0001);
    n = next(NOTIFY_CONSUMER_USB, b);
    CHECK(pkt_is(b, n, NOTIFY_EVT_INPUT_SOURCES, (const uint8_t[]){ 0xFF, 0x01, 0x01, 0x00 }) && b[3] == (uint8_t)(s0 + 1u),
          "sources: the next change has the next sequence number");
    return test_summary("bt_notify_test");
}
