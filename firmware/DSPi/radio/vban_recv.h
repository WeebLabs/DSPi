/*
 * vban_recv.h: VBAN receiver and playout core (SDK-free, flash only). Checks VBAN audio datagrams, locks
 * to one sender, places PCM in a ring by frame counter and hands the outputs their frames at a depth the
 * clock trim holds by ring fill. Design: "VBAN as an input" in current_architecture.md.
 */
#ifndef VBAN_RECV_H
#define VBAN_RECV_H

#include <stdbool.h>
#include <stdint.h>
#include "net_ip.h"

#define VB_PORT        6980u
#define VB_HDR         28u
#define VB_NAME_LEN    16u
#define VB_TIMEOUT_US  2000000u   // no packet of the locked stream this long: the stream has ended
#define VB_HOLD_US     5000000u   // gap statistics go unrecorded this long after a stream start
#define VB_FADE        64u        // frames at each edge of a silence or a resync
#define VB_RESYNC_US   20000      // a closed window whose depth is this far off the target resyncs
#define VB_WIN_US      1000000u   // clock estimate window
#define VB_SPP_MAX     256u       // samples per packet the format allows
#define VB_MARGIN      (2u * VB_SPP_MAX)   // ring frames above the target depth a stream may not use
#define VB_REORDER     64u        // packets behind the newest still placed; further back is a new stream
#define VB_GAP_BINS    6u         // arrival gaps under 10, 20, 50, 100, 200 ms, and longer

// Header verdicts. FORMAT: valid VBAN audio this input does not play (not 16-bit stereo PCM at 44.1 or 48 kHz).
enum { VB_H_OK = 0, VB_H_BAD, VB_H_OTHER, VB_H_FORMAT };
// Playout states (RADIO.VBAN_STATUS), numbered as AirPlay's. Append only.
enum { VB_PL_IDLE = 0, VB_PL_SYNC, VB_PL_RUN, VB_PL_FADE, VB_PL_HOLD };

typedef struct {
    uint32_t rate, frame;
    uint16_t spp;
    uint8_t  ch, fmt;
    const uint8_t *name;          // 16 bytes in the datagram
} VbHdr;

typedef struct {
    uint32_t packets, bytes;
    uint32_t lost;                // frame counters never seen (taken back when one arrives late)
    uint32_t late;                // packets with frames already played
    uint32_t reorder, dup;
    uint32_t foreign;             // packets of another sender while a stream is locked
    uint32_t refused;             // VB_H_FORMAT packets
    uint32_t bad;                 // not VBAN, not audio, or a header that disagrees with its length
    uint32_t overflow;            // packets past the ring's end (each resyncs)
    uint32_t max_gap_us;
    uint16_t hist[VB_GAP_BINS];
    uint16_t windows, streams;    // clock windows closed; streams started (both saturate)
    uint32_t underruns, silent;   // runs of frames that never came, and those frames
    uint32_t resyncs, skips;      // moves to the target depth; frames the outputs skipped
} VbStats;

typedef struct {
    // Set by the owner before vb_start(): two spans of 4-byte frames (4-byte aligned; u2 may be NULL)
    // and their presence map, one bit a frame, (u_frames + u2_frames + 31) / 32 words.
    uint8_t  *u;
    uint32_t  u_frames;
    uint8_t  *u2;
    uint32_t  u2_frames;
    uint32_t *map;
    uint16_t  lat_ms;             // target depth of the next stream; clamped to vb_max_ms()
    // The locked stream
    bool     live, hold;
    uint8_t  state;
    uint8_t  hdr[4];              // header bytes 4 to 7: rate index, samples - 1, channels - 1, format
    uint8_t  name[VB_NAME_LEN];
    uint32_t src;
    uint16_t sport, spp;
    uint32_t rate, lat_us;
    uint32_t c0, c_high, base;    // first and newest frame counter; ring position of c0's first frame
    uint64_t seen;                // bit k: counter c_high - k arrived
    uint32_t first_us, last_us;
    // Ring positions (frames, wrapping): rd the next pulled, hi past the newest frame the stream reached
    uint32_t n, rd, ri, hi, hi_t; // n: ring frames; ri: rd's ring index; hi_t: when hi was set
    uint32_t hear_t, hear_pos;    // after the last pull, the time frame hear_pos is heard
    bool     hear_ok, fresh, was_have;
    uint8_t  g, fade_out;         // gain in 64ths; FADE frames still to ramp down
    uint8_t  pre;                 // pre-roll after a sync: 1 before its first depth sample, 2 after
    bool     pend_u;              // the pending frames began an underrun
    uint32_t pend;                // silent frames past hi, counted only if the stream goes on
    // Clock
    uint32_t win_t;
    int32_t  win_max;             // deepest arrival of the window, us (radio/play_pi.h runs on it)
    bool     win_any, win_bad;
    float    integ, ppm;
    int32_t  err_us;              // last window's depth minus the target
    VbStats  st;
} VbRecv;

uint8_t vb_parse(const uint8_t *p, uint32_t len, VbHdr *h);
// Stream names as VBAN carries them (NUL padded); an empty want matches nothing.
bool vb_name_match(const uint8_t got[VB_NAME_LEN], const uint8_t want[VB_NAME_LEN]);
// Everything but the owner's fields to zero: no stream, an empty ring, the trim forgotten.
void vb_start(VbRecv *v, uint32_t now);
// A datagram to VB_PORT: counted, and placed when it is the locked stream's or starts one.
void vb_udp(VbRecv *v, const NetUdpRx *u, uint32_t now);
// A stream is locked; one silent for VB_TIMEOUT_US ends here.
bool vb_live(VbRecv *v, uint32_t now);
// n frames for the outputs; cover_us: when the first is heard, from now. Silence without a stream.
void vb_pull(VbRecv *v, int16_t (*o)[2], uint32_t n, uint32_t now, uint32_t cover_us);
// Frames the outputs skipped writing the last pull: later frames move on.
void vb_skipped(VbRecv *v, uint32_t frames);
void vb_hold(VbRecv *v);     // pulls are silence, time not kept
void vb_resync(VbRecv *v);   // the next pull moves to the target depth
// Each pass: closes a window when due. True when the trim (ppm) moved.
bool vb_tick(VbRecv *v, uint32_t now);
// The most depth the ring holds at rate, ms.
uint16_t vb_max_ms(const VbRecv *v, uint32_t rate);
// Frames held ahead of the next pull.
uint32_t vb_fill(const VbRecv *v);
void vb_clear(VbRecv *v);    // counters to zero

#endif // VBAN_RECV_H
