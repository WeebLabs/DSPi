/*
 * ap_play.h: AirPlay playout (SDK-free, flash only). Decodes the receiver's packets in bounded units
 * into a PCM stage indexed by RTP time, conceals what never came, and hands the outputs their frames
 * at the times the stream's timeline sets. Design: "AirPlay playout (stage 7)" in current_architecture.md.
 */
#ifndef AP_PLAY_H
#define AP_PLAY_H

#include <stdbool.h>
#include <stdint.h>
#include "alac_dec.h"
#include "ap_recv.h"

#define AP_STG_N      1024u     // staged frames, a power of two (RTP time mod this is the index)
#define AP_STG_LOW    544u      // the job decodes ahead while the stage holds less than this
#define AP_GIVEUP     192u      // a packet still missing when the stage holds less than this plays as silence
#define AP_FADE       64u       // frames at each edge of a silence or a resync
#define AP_RESYNC_US  20000     // a pull this far off the timeline moves to it at once
#define AP_PKT_MAX    1536u     // a packet copied out of the ring for decoding (ALAC_PAD included)
#define AP_WIN_US     1000000u  // clock estimate window

// Playout states (RADIO.AIRPLAY_STATUS). Append only.
enum {
    AP_PL_IDLE = 0,   // no session in RECORD: not locked, nothing pulled
    AP_PL_SYNC,       // the next pull takes its time from the timeline
    AP_PL_RUN,
    AP_PL_FADE,       // fading out before a resync
    AP_PL_HOLD,       // the lock handshake's prefill: silence, time not kept
};

// Kinds of playout unit, for their worst times (RADIO.AIRPLAY_STATUS). Append only.
enum { AP_UK_TAKE = 0, AP_UK_DEC, AP_UK_OUT, AP_UK_ZERO, AP_UK_GIVEUP, AP_UK_N };

typedef struct {
    uint32_t units, unit_us, unit_worst_us;    // decoder and stage units run by the job
    uint32_t pulls, pull_worst_us;
    uint32_t dry;                              // pulls the stage could not cover (the job fell behind)
    uint32_t resyncs, skips;                   // moves to the timeline; frames the outputs skipped
    uint32_t bad;                              // packets the decoder refused (played as silence)
    uint32_t late;                             // packets taken too late for their time
    int32_t  err_us;                           // last window's mean timing error (+: playing early)
    uint16_t fill_min;                         // lowest stage fill at a pull since the last clear, frames
    uint16_t windows;
    uint16_t kind_worst_us[AP_UK_N];           // worst unit of each kind (AP_UK_*)
    uint16_t lag_us;                           // timeline steps set aside since the sync (capped)
} ApPlayStats;

typedef struct ApPlay {
    uint8_t  state, phase;
    uint8_t  kind;                   // AP_UK_* of the last unit run
    uint16_t gen;                    // stream generation of the time in rts and wts
    uint32_t rts, wts;               // RTP time of the next frame pulled, and of the next one staged
    uint32_t pts, zto;               // packet in hand; silence owed up to zto
    uint16_t pkt_n;                  // bytes of the packet in hand
    uint32_t fell0;                  // the timeline's step falls at the sync: later ones are not clock error
    uint16_t fade_in;                // frames of the next audio staged still to ramp up
    uint16_t fade_out;               // FADE: frames of the pull still to ramp down
    uint16_t pfade;                  // frames of the pull still to ramp up after a silence
    bool     primed;                 // staged far enough ahead to play (false: pulls are silence)
    bool     fresh;                  // the last pull took its time from the timeline
    bool     cfg_ok;
    bool     ended;                  // FADE: the session is over, IDLE follows
    uint32_t win_t;
    int64_t  win_sum;
    uint32_t win_n;
    bool     win_bad;
    float    integ, ppm;             // radio/play_pi.h
    ApPlayStats st;
    AlacDec  dec;
    int32_t  u[ALAC_MAX_FRAMES], v[ALAC_MAX_FRAMES];
    _Alignas(4) uint8_t pkt[AP_PKT_MAX];
    int16_t  stg[AP_STG_N][2];
} ApPlay;

// At select: idle, the trim forgotten.
void ap_play_init(ApPlay *p, uint32_t now);
// Locked: a session is in RECORD with its key and a stream has started (or plays on after a FLUSH).
bool ap_play_locked(ApPlay *p, ApRecv *a);
// The job has playout work now.
bool ap_play_wants(const ApPlay *p, const ApRecv *a);
// One unit of playout work (bounded). False when there was none.
bool ap_play_unit(ApPlay *p, ApRecv *a);
// n frames for the outputs. now: board time; cover_us: when the first of them is heard, from now.
// Silence when not locked.
void ap_play_pull(ApPlay *p, ApRecv *a, int16_t (*o)[2], uint32_t n, uint32_t now, uint32_t cover_us);
// Frames the outputs skipped writing the last pull (a dry spell before it): later frames move on.
void ap_play_skipped(ApPlay *p, uint32_t frames);
void ap_play_hold(ApPlay *p);     // the handshake prefills: pulls are silence
void ap_play_resync(ApPlay *p);   // the next pull takes its time from the timeline
// Each pass: closes a window when due. True when the trim (ppm) moved.
bool ap_play_tick(ApPlay *p, uint32_t now);
// Frames staged ahead of the next pull.
static inline uint32_t ap_play_fill(const ApPlay *p) {
    int32_t f = (int32_t)(p->wts - p->rts);
    return p->state == AP_PL_RUN || p->state == AP_PL_FADE ? (f > 0 ? (uint32_t)f : 0u) : 0u;
}

#endif // AP_PLAY_H
