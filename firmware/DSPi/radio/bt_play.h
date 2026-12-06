/*
 * bt_play.h: Bluetooth playout (SDK-free): a ring of SBC frames, decode ahead in short steps into a
 * small PCM stage, a pull that always returns the samples asked for (faded silence when starved), and
 * the clock estimate from ring fill. Lives in the input capture arena while Bluetooth is the input.
 * Design: current_architecture.md "Bluetooth audio"; bluetooth_audio_subplan.md section 12.
 */
#ifndef BT_PLAY_H
#define BT_PLAY_H

#include <stdbool.h>
#include <stdint.h>
#include "sbc_dec.h"

#define BT_PLAY_FRAME_MAX 224u   // dual channel, 8 subbands, 16 blocks, bitpool 53 (our caps)
#define BT_PLAY_STG       128u   // PCM stage, stereo frames; a power of two
#define BT_PLAY_FADE      64u    // fade length at an underrun and at each resume, samples
#define BT_PLAY_DEPTH_MS  200u   // playout depth ceiling (lateness absorbed); smaller rings use what they hold
#define BT_PLAY_TOP_ROOM  2u     // frames of ring kept free above the level a trim leaves
#define BT_PLAY_TRIM_MAX  300    // ppm either way

// Playout states. Values reach hosts (RADIO.BT_AUDIO_STATUS): append only.
enum { BT_PLAY_IDLE = 0, BT_PLAY_FILL, BT_PLAY_RUN, BT_PLAY_UNDER, BT_PLAY_REFILL };

typedef struct {
    uint32_t pushed, played;          // frames
    uint32_t under_events, under_samples;
    uint32_t late, overflow, trimmed, bad;
    uint32_t silence_samples;         // total silence handed out while running, underruns included
    uint16_t fill_min, fill_max;      // frames, since the stream (re)started running
    uint32_t windows, windows_used;   // estimator windows closed while playing, and those it used
} BtPlayStats;

typedef struct {
    uint8_t  state;
    bool     ending;                  // the phone suspended: play out what is queued, then IDLE
    bool     cut;                     // frames were or must be dropped while running: the next pull fades over it
    bool     win_bad;                 // this estimator window saw the playout level move (trim, overflow, refill)
    uint8_t  win_skip;                // windows still to skip after a start
    uint8_t  ref_n;                   // windows averaged into the reference so far
    uint8_t  sub;                     // subbands of the frame being decoded
    uint16_t spf;                     // samples per frame (stream configuration)
    uint16_t flen;                    // bytes per frame, from the first frame of the stream
    uint32_t rate;
    uint32_t depth;                   // playout depth, samples: the lateness a packet may have and still play
    uint32_t top;                     // fill a trim leaves: depth plus one packet
    uint32_t pkt;                     // samples per media packet, the largest seen
    // Frame ring: records of a 2-byte length then the frame; length 0 or under 2 bytes left wraps.
    uint8_t *ring;
    uint16_t cap, head, tail, used, frames;
    // Decode: the frame being decoded is copied out so the ring can drop anything at any time.
    uint8_t  cur[BT_PLAY_FRAME_MAX];
    bool     cur_busy;
    SbcDec   dec;
    int16_t  stg[BT_PLAY_STG][2];
    uint16_t srd, swr;                // stage read and write counts (wrapping)
    int32_t  debt;                    // silence played that queued frames still owe; below 0, audio cut at an underrun
    uint32_t skip;                    // decoded samples to discard (the part of the debt under a frame)
    uint16_t fade_in, fade_pos;
    // Clock estimate: the highest fill each second, filtered, against a reference taken at the start.
    uint32_t win_t;
    uint32_t win_max;                 // samples
    bool     win_any;
    float    fill_ms, ref_ms, integ, ppm;
    BtPlayStats st;
} BtPlay;

#ifdef DSPI_RADIO_BENCH
// Bench headroom meter: the fill with every overflow drop and cut added back, against top, so it is
// not capped by the ring. One instance, in .bss, outside BtPlay so the ring keeps its release size.
// Definitions and use: current_architecture.md "Bluetooth playout headroom meter (bench)".
#define BT_HR_BINS 41u   // frames: histogram bins 0 to 39 then 40 and over; candidate rooms 0 to 40
typedef struct {
    int32_t  lost;                 // samples removed while running, since it last started running
    int32_t  lost_r[BT_HR_BINS];   // the same for a playout cut back to top only past r frames above it
    bool     settled;              // the servo took its reference since the playout started on a fresh fill
    bool     win_any;
    int32_t  win_hi, win_lo;       // this window: highest (lost added back) above top, deepest (real) below
    int32_t  max_hi, max_lo;       // since the last clear, samples
    int32_t  max_hi_lost;          // lost at the highest
    int16_t  max_hi_ppm;           // trim at the highest, 0.01 ppm
    uint32_t secs, max_hi_at;      // windows closed since the last clear, and at the highest
    uint32_t windows, drops, cuts, cut_smp, unders;
    uint32_t pauses, pause_smp;    // pull pauses handed to bt_play_pause(), and the samples they removed
    uint16_t hist_hi[BT_HR_BINS], hist_lo[BT_HR_BINS];
    uint16_t cuts_r[BT_HR_BINS];   // cuts the room-r playout would have made, and the samples they took
    uint32_t cut_smp_r[BT_HR_BINS];
} BtHeadroom;
extern BtHeadroom bt_headroom;
void bt_headroom_clear(void);   // statistics only: the fill accounting carries on
#endif

// The frame ring is len bytes at ring. False when that is too small to be useful.
bool bt_play_init(BtPlay *p, uint8_t *ring, uint32_t len);
// The stream (re)starts with this configuration; anything queued is dropped. The trim survives.
void bt_play_start(BtPlay *p, uint32_t rate, uint16_t spf, uint32_t now_us);
// The phone suspended: what is queued still plays, then the state drops to IDLE.
void bt_play_end(BtPlay *p);
void bt_play_stop(BtPlay *p);     // now, nothing more plays
void bt_play_forget_trim(BtPlay *p);
// cnt frames of flen bytes each, as one media packet carried them.
void bt_play_push(BtPlay *p, const uint8_t *f, uint16_t flen, uint8_t cnt, uint32_t now_us);
// One decode step: a frame's header and allocation, or one block into the stage. False when there
// is nothing to decode or no room; a step that resumes after an underrun does that first.
bool bt_play_decode_step(BtPlay *p);
// The playout is off its time by d samples: > 0, audio whose time went by while the pull stopped (a
// flash write, a reset), dropped oldest first; < 0, silence owed first. Exact, with one fade-in; past
// the queue or the stage's room, the underrun rules (current_architecture.md "Bluetooth audio").
void bt_play_pause(BtPlay *p, int32_t d);
// Discards what is queued and fills again from the next packet, the stream's levels, reference and
// trim kept: a stop the playout should not ride through (a flash write).
void bt_play_restart(BtPlay *p);
// Ends a restart's fill: the depth back and the newest keep samples (what the queue would hold had it
// played on) running at once. keep at or below a frame fills to depth as a stream start does.
void bt_play_settled(BtPlay *p, uint32_t depth, int32_t keep);
// The level is about to move off its time (a handshake's held prefill): the servo skips this window and the next.
void bt_play_hold(BtPlay *p);
#define BT_PLAY_PAUSE_MARGIN_US 6000u   // a gap this far past the output ring's cover is a pause
// Samples a pull gap of gap_us missed when the output ring covered cover_us of it; 0 below the margin.
static inline uint32_t bt_play_missed(uint32_t gap_us, uint32_t cover_us, uint32_t rate) {
    if (gap_us <= cover_us + BT_PLAY_PAUSE_MARGIN_US) return 0;
    return (uint32_t)((uint64_t)(gap_us - cover_us) * rate / 1000000u);
}

// Exactly n stereo samples (PCM16) into l and r; silence and fades wherever the stream falls short.
// Decodes only what the stage lacks; bt_play_pullable() says how much needs no decoding.
void bt_play_pull(BtPlay *p, int16_t *l, int16_t *r, uint32_t n, uint32_t now_us);
uint32_t bt_play_pullable(const BtPlay *p, uint32_t n);
// The plain running pull when the stage already holds all n samples: the read count moves past them and
// the stage index of the first is returned, or -1 when bt_play_pull() must run. Same samples and state.
int32_t bt_play_take(BtPlay *p, uint32_t n);
// Once a pass: closes an estimator window when one is due. Returns true when the trim changed.
bool bt_play_tick(BtPlay *p, uint32_t now_us);
// True when bt_play_tick() at now_us would close a window.
bool bt_play_tick_due(const BtPlay *p, uint32_t now_us);

// Queued audio: frames ahead of the stage, plus the stage and the frame being decoded.
uint32_t bt_play_fill_samples(const BtPlay *p);
uint16_t bt_play_capacity_frames(const BtPlay *p, uint16_t flen);
static inline bool bt_play_ready(const BtPlay *p) {
    return p->state != BT_PLAY_IDLE && (p->state != BT_PLAY_FILL || (p->depth && bt_play_fill_samples(p) >= p->depth));
}
static inline uint16_t bt_play_stage_count(const BtPlay *p) { return (uint16_t)(p->swr - p->srd); }
// A decode step has work: a playing (or about to play) stream, a frame to decode, a block of room.
static inline bool bt_play_wants_decode(const BtPlay *p) {
    return p->state != BT_PLAY_IDLE && (p->cur_busy || p->frames) && BT_PLAY_STG - bt_play_stage_count(p) >= SBC_MAX_SB &&
           (p->state != BT_PLAY_FILL || bt_play_ready(p));
}
// PCM16 to the RP2040 input scale, bit for bit fast_mul_q28(s << 14, g) in dsp_pipeline.c, inlined
// so the pull pays no call per sample. Wrapping arithmetic, as that function compiles to.
static inline int32_t bt_play_q28(int32_t s, int32_t g) {
    int32_t a = (int32_t)((uint32_t)s << 14), ah = a >> 16, bh = g >> 16;
    uint32_t al = (uint32_t)a & 0xFFFFu, bl = (uint32_t)g & 0xFFFFu;
    uint32_t mid = (uint32_t)ah * bl + al * (uint32_t)bh;
    return (int32_t)(((uint32_t)ah * (uint32_t)bh << 4) + (uint32_t)((int32_t)mid >> 12));
}
// Copies the n samples a take returned from stage index rd into the input buffers at gain gl and gr,
// in at most two runs (the stage is a ring). Returns the peak magnitude, folded as the delivery's meter does.
#define BT_PLAY_COPY(name, T, G, CONV)                                                                     \
    static inline int32_t name(const BtPlay *p, int32_t rd, uint32_t n, T *dl, T *dr, G gl, G gr, int32_t pk) { \
        for (uint32_t i = 0, j = (uint32_t)rd & (BT_PLAY_STG - 1u); i < n; j = 0) {                       \
            uint32_t e = n - i < BT_PLAY_STG - j ? n : i + BT_PLAY_STG - j;                               \
            for (const int16_t *x = p->stg[j]; i < e; i++, x += 2) {                                      \
                int32_t a = x[0], b = x[1], pa = a < 0 ? -(a + 1) : a, pb = b < 0 ? -(b + 1) : b;         \
                if (pa > pk) pk = pa;                                                                     \
                if (pb > pk) pk = pb;                                                                     \
                dl[i] = CONV(a, gl);                                                                      \
                dr[i] = CONV(b, gr);                                                                      \
            }                                                                                             \
        }                                                                                                 \
        return pk;                                                                                        \
    }
#define BT_PLAY_F32(v, g) ((float)(v) * (1.0f / 32768.0f) * (g))
BT_PLAY_COPY(bt_play_copy_q28, int32_t, int32_t, bt_play_q28)   // RP2040: the S/PDIF Q28 scale
BT_PLAY_COPY(bt_play_copy_f32, float, float, BT_PLAY_F32)       // RP2350: float, as the S/PDIF poll scales
#undef BT_PLAY_COPY

// Bluetooth share permille as the Q8 percent added into cpu0_load (25600 = 100 %), rounded, at most 100 %.
static inline uint16_t bt_play_cpu_q8(uint16_t permille) {
    uint32_t q8 = ((uint32_t)permille * 128u + 2u) / 5u;
    return (uint16_t)(q8 > 25600u ? 25600u : q8);
}

#endif // BT_PLAY_H
