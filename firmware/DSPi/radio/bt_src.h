/*
 * bt_src.h: A2DP source role of the Bluetooth host (DSPI_BT_SOURCE builds, BtHostOps.source): inquiry,
 * a user-directed connect with pairing, and SBC media from the output tap (bt_tap.h), paced by the audio
 * itself or, while none comes, by our own clock with silence. The stream follows the pipeline between
 * 44.1 and 48 kHz. SDK-free. The stream set-up itself is bt_avdtp.c's initiator.
 */
#ifndef BT_SRC_H
#define BT_SRC_H

#include <stdbool.h>
#include <stdint.h>
#ifdef DSPI_BT_DUO
#include "bt_rsv.h"
#endif

#define BT_SRC_FOUND        8u
#define BT_SRC_NAME         32u
#define BT_SRC_PKT_MAX      1017u    // RTP header, SBC header and frames: one 1021 B ACL packet with its L2CAP header
#define BT_SRC_SPF_MAX      128u
#define BT_SRC_FRAMES_MAX   15u      // the SBC payload header counts frames in four bits
#define BT_SRC_BACKLOG_MS   85u      // silence owed for longer than this is skipped; audio is bounded by the tap's ring
#define BT_SRC_QUIET_US     20000u   // no audio for this long: silence by our own clock keeps the headphones on
#define BT_SRC_STEP_US      3000000u // Suspend or Reconfigure unanswered this long: the audio channels start over
#define BT_SRC_IDLE_US      5000000u // connected without a stream, nothing under way: started or set up again
#define BT_SRC_TRIES        5u       // so often, then the headphones or the user must act
// No link and nothing under way: the headphones are called this long after the last call. A call (3.2 s) takes the air
// from Wi-Fi, so headphones that stay away are called less often. Most call us themselves once switched on.
#define BT_SRC_CALL_US      10000000u // the first BT_SRC_CALLS times
#define BT_SRC_CALL2_US     30000000u // up to BT_SRC_CALLS2
#define BT_SRC_CALL3_US     60000000u
#define BT_SRC_CALLS        6u
#define BT_SRC_CALLS2       20u
// Each call also costs a playing phone about half its packets for its 3.2 s (measured). So many unanswered ones, and the
// headphones are let be until the phone pauses.
#define BT_SRC_BESIDE       2u
#define BT_SRC_COMING_US    10000000u // a call taken that never becomes a link, nor is reported as failed
#define BT_SRC_KICK_US      1500000u // headphones that connect but open nothing: we drive after this

struct BtHost;

typedef struct {
    uint8_t addr[6];                 // least significant byte first
    uint8_t cod[3];
    int8_t  rssi;                    // 127 unknown
    char    name[BT_SRC_NAME];       // from the extended inquiry response, "" when it carried none
} BtSrcFound;

typedef struct {
    BtSrcFound found[BT_SRC_FOUND];
    uint8_t  n_found;
    uint8_t  scan_want;              // inquiry length to start, 1.28 s units; 0 none
    bool     scanning;
    bool     page_want;              // a user connect waits for the link to be idle
    bool     user;                   // the page or link under way is the user's: pairing allowed with target
    bool     repair;                 // ignore a stored key for target
    uint32_t coming_at;              // a device called us itself and was accepted then: its link is on its way, 0 none
    bool     want48;                 // the pipeline's rate, asked for first at a stream set-up
    bool     kicked;                 // this link: we already drove a silent peer
    uint8_t  target[6];
    bool     parked;                 // not called: the user disconnected them, or they refused our key
    uint32_t up_at;                  // tick time the link was first seen, 0 none
    uint8_t  calls;                  // unanswered calls since the last link or user action, up to BT_SRC_CALLS2
    uint8_t  missed;                 // calls that ran out unanswered since the last link or user connect, stops at 255
    bool     hold;                   // Wi-Fi joins a network or starts its own: no call now but the user's, by either host (bt_audio.c)
    uint32_t idle_at;                // tick time without a link or anything under way since, 0 none
    uint8_t  reopen;                 // the audio channels start over: 1 to close, 2 closed and to open
    uint32_t asked;                  // the rate last asked for by a reconfigure: once until the rates agree again
    uint8_t  step;                   // the set-up step and stream state last seen
    uint32_t step_at;                // when they last moved
    uint8_t  tries;                  // restarts since the stream last ran for BT_SRC_IDLE_US
    bool     claim;                  // a stream has run on this link and is kept up: Wi-Fi streams wait
    // Media out.
    bool     running;                // the encoder is set up for the current stream
    bool     refused;                // its configuration does not suit us: nothing is sent
    bool     full;                   // pkt is complete and waits for queue room
    uint8_t  cfg[4];
    uint8_t  fpp, in_pkt;            // frames a packet, frames in pkt now
    uint16_t spf, flen, seq;
    uint32_t rate, ts, ts_gap, last_us;   // ts_gap: time skipped behind the packet being built
    bool     quiet;                  // no audio comes: silence by our own clock
    uint64_t due;                    // silence owed, in 1/1,000,000 sample
    uint32_t tap_w, fed_us;          // the tap's write count last seen, and when it moved
    uint32_t tap_skipped;            // the tap's skip count already in ts
    // Statistics, cleared at each stream start.
    uint32_t packets, frames, skipped, waits;   // skipped: samples never sent; waits: passes with a full packet held
    uint32_t silent;                 // frames sent by our own clock
    uint16_t backlog_max_ms;
    uint16_t starts;                 // streams started, never cleared
    uint8_t  pkt[BT_SRC_PKT_MAX];
#ifdef DSPI_BT_DUO
    // The send reserve (bt_src_reserve()): finished packets that found no queue room wait here, in lent memory.
    BtRsv    rsv;
    uint32_t rsv_max;                // most samples that waited; cleared at each stream start, as the next
    uint32_t rsv_drops;              // packets left out: the reserve was full, or its memory was taken back
#endif
} BtSrc;

#ifdef DSPI_BT_DUO
bool bt_src_let_be(const struct BtHost *h);                   // the phone plays and the headphones stay away: no call but the user's
#endif

// User actions; each takes effect at the next bt_host_tick(). False when a link or action is in the way, or
// before the controller has come up: bt_host_init() would drop it.
bool bt_src_scan(struct BtHost *h, uint8_t len);              // 1 to 30, 1.28 s units
bool bt_src_connect(struct BtHost *h, const uint8_t addr[6], bool repair);
bool bt_src_calling(const struct BtHost *h);                  // a page is in the air: up to 3.2 s, Wi-Fi hears little
void bt_src_disconnect(struct BtHost *h);                     // and they are not called until connected again

// One main-loop pass at pipeline rate hz: encodes at most one SBC frame, or queues at most one packet. True
// when something was queued. A pipeline at neither 44.1 nor 48 kHz sends silence.
bool bt_src_run(struct BtHost *h, uint32_t now_us, uint32_t hz);

#ifdef DSPI_BT_DUO
// Lends the sender `bytes` at mem for the send reserve, or takes them back (NULL), at any time, from the
// context that calls bt_src_run(). While both Bluetooth directions run, the headphones' link gets no send
// slot for up to some hundred ms at a time; with a reserve the packets of that time wait, at most
// BT_SRC_RSV_MS of audio, instead of the audio being left out. Packets that wait at the call are left out
// (counted in skipped and rsv_drops). After the call nothing reads the memory lent before.
#define BT_SRC_RSV_MS       400u
void bt_src_reserve(struct BtHost *h, void *mem, uint32_t bytes);
#endif

// Internal, called by the host.
void bt_src_tick(struct BtHost *h, uint32_t now_us);
void bt_src_event(struct BtHost *h, uint8_t code, const uint8_t *q, uint8_t len);
void bt_src_reopen(struct BtHost *h);
void bt_src_start(struct BtHost *h);
void bt_src_scan_failed(struct BtHost *h);
bool bt_src_may_pair(const struct BtHost *h, const uint8_t addr[6]);   // the user is connecting this device
void bt_src_accepted(struct BtHost *h, const uint8_t addr[6]);         // its own call was taken
void bt_src_no_link(struct BtHost *h);                                 // and came to nothing

#endif // BT_SRC_H
