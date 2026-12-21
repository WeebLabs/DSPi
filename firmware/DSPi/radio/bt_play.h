/*
 * bt_play.h: Bluetooth playout (SDK-free): a ring of SBC frames, decode ahead in short steps into a
 * small PCM stage, a pull that always returns the samples asked for (faded silence when starved), and
 * the clock estimate from ring fill. Lives in the input capture arena while Bluetooth is the input.
 * Design: current_architecture.md "Bluetooth audio"; bluetooth_audio_subplan.md section 12.
 */
#ifndef BT_PLAY_H
#define BT_PLAY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "play_pi.h"
#include "sbc_dec.h"
#include "codec_ovl.h"
#ifdef DSPI_BT_AAC
#include "aac_dec.h"
#endif
#ifdef DSPI_BT_APTX
#include "aptx_dec.h"
#endif

#define BT_PLAY_FRAME_MAX 224u   // dual channel, 8 subbands, 16 blocks, bitpool 53 (our caps)
#define BT_PLAY_STG       128u   // PCM stage, stereo frames; a power of two
#define BT_PLAY_FADE      64u    // fade length at an underrun and at each resume, samples
#define BT_PLAY_DEPTH_MS  200u   // playout depth ceiling (lateness absorbed); smaller rings use what they hold
#define BT_PLAY_TOP_ROOM  2u     // frames of ring kept free above the level a trim leaves
#define BT_PLAY_TRIM_MAX  PLAY_PI_TRIM_MAX   // ppm either way
#define BT_PLAY_LOST_UNSURE 0x8000u   // bt_play_lost(): the count may be wrong (alone: unknown)

#ifdef DSPI_BT_AAC
// AAC streams (current_architecture.md "Bluetooth AAC stream"): a 512-sample stage, records of whole
// LATM AudioMuxElements decoded in place, and the decoder overlaid on the SBC state (bt_audio.c layout).
#define BT_PLAY_AAC_STG   512u
#define BT_PLAY_AAC_MAX   1600u   // largest element taken; Apple VBR peaks measured at 1,386 B
#define BT_PLAY_AAC_RUN   64u     // stereo samples per output step, as Phase 3 timed them
enum { BT_PLAY_AAC_BEGIN = 1, BT_PLAY_AAC_GAP = 2, BT_PLAY_AAC_ABORT = 4, BT_PLAY_AAC_LOST = 8 };   // bt_play_push_aac() flags
#define BT_PLAY_AAC_UNSURE BT_PLAY_LOST_UNSURE   // LOST: need is a bt_play_lost() count
enum { BT_AAC_PH_IDLE = 0, BT_AAC_PH_STEP, BT_AAC_PH_OUT };
typedef struct {
    AacDec  *dec;
    int16_t (*stg)[2];               // BT_PLAY_AAC_STG stereo samples
    AacLatm  latm;
    uint16_t lost;                   // elements played as silence for loss (saturates); in padding
    const uint8_t *tsrc;             // tables still to copy: tlen bytes from tsrc to tdst, tdone so far
    uint8_t *tdst;
    uint32_t tlen, tdone;
    uint16_t left;                   // samples of the current frame not yet staged, silence for a failed frame included
    uint16_t sil;                    // of those, silence standing in for a frame that failed
    uint16_t rec_n;                  // length of the record at head while its steps run
    uint16_t open_at, open_n, open_have;   // the record being received: header offset, length, bytes in
    uint16_t open_tail, open_used;   // tail before it, and what it added to used (wrap waste included)
    uint8_t  phase;                  // BT_AAC_PH_*
    bool     open, disc;             // disc: a gap goes in front of the next record
    uint16_t nom;                    // nominal element bytes at the negotiated bitrate
    uint16_t restarts;               // unknown losses that refilled from an underrun (saturates)
    uint32_t gaps, open_drops;       // discontinuities decoded across; elements dropped for want of ring
} BtAac;
#endif

#ifdef DSPI_BT_APTX
// aptX HD and plain aptX streams (current_architecture.md "Bluetooth aptX HD stream"): ring records of six blocks,
// each decoded whole in one step into a 24-bit stage; the decoder state and tables live in codec_dec.
// A plain aptX record is sized as an HD one and holds its 4-byte blocks at a 4-byte stride (dec->bs).
#define BT_PLAY_APTX_BLOCKS 6u      // blocks a record and a decode step hold (about 60 us)
#define BT_PLAY_APTX_SPF    (BT_PLAY_APTX_BLOCKS * APTX_PAIRS)
#define BT_PLAY_APTX_REC    (1u + BT_PLAY_APTX_BLOCKS * APTX_HD_BLOCK)   // lost mask and gap flag, then blocks
#define BT_PLAY_APTX_STG    256u    // stereo int32 samples; a power of two
#define BT_PLAY_APTX_ROOM   256u    // samples above top before a trim: SBC's two 128-sample frames
#define BT_PLAY_APTX_MUTE   384u    // blocks muted after a reset's hunt; then, as after a counted loss, a -60 to
#define BT_PLAY_APTX_RAMP   9600u   // 0 dB ramp over this many samples while the ADPCM state converges (measured, see the doc)
#define BT_PLAY_APTX_CHUNK  1024u   // kernel and table bytes copied a step
#ifndef BT_PLAY_APTX_HOLD
#define BT_PLAY_APTX_HOLD   64u     // newest staged samples no reader takes while blocks still follow: a parity
#endif                              // failure in those blocks fades them (current_architecture.md, aptX HD)
typedef struct {
    AptxDec *dec;
    int32_t (*stg)[2];               // BT_PLAY_APTX_STG stereo samples
    const uint8_t *src[3];           // kernel code, tables, then the hot pull and step: copied in steps before
    uint8_t *dst[3];                 // the first block (the third is empty in C builds)
    uint16_t len[3];
    uint16_t done;                   // bytes of all three copied so far
    // A delivery's pull and a decode step: the RAM copies of bt_aptx_m33.S once in place, else the flash
    // ones, which the copies also hand anything but the plain case (slow: k blocks passed, or -1 for all of it).
    // The pull takes n pairs to dl and dr at gains g and returns the peak, as bt_audio.c's pull_slow().
    int32_t (*pull)(void *p, uint32_t n, int32_t pk, uint32_t t0);
    bool (*step)(void *p);
    bool (*slow)(void *p, int32_t k);
    int32_t (*pull_slow)(void *p, uint32_t n, int32_t pk, uint32_t t0);
    float *dl, *dr;
    const volatile float *g;
    // fresh, hunt and kept, then mute and ramp: two words the RAM step tests whole (hn is outside the test)
    bool     fresh;                  // the next block decoded starts the decoder afresh
    bool     hunt;                   // the sync index is being found from the blocks' sync bits
    bool     kept;                   // blocks were lost with the decoder state kept: the next decoded block ramps up
    uint8_t  hn;                     // blocks the hunt has seen, at most 16
    uint16_t mute;                   // blocks still muted after a reset
    uint16_t ramp;                   // samples of the ramp up still to go
    uint8_t  rec[BT_PLAY_APTX_REC];  // the record being gathered from packets
    uint8_t  cn;                     // blocks in it
    bool     gap;                    // the next record begun follows a discontinuity
    uint8_t  bi;                     // blocks of the oldest record decoded so far (muted, or ramped, in steps)
    uint16_t hbits;                  // the hunt's sync bits, newest at bit 15
    uint8_t  sil;                    // blocks of silence owed to it: none of a part-done record is staged yet
    bool     faded;                  // the restart owed by fresh finds the tail already faded (a parity failure)
    uint32_t rg;                     // the ramp's gain, Q30
    uint16_t resets, relocks;        // decoder restarts, sync indexes found (saturate)
    uint32_t lost_blocks, parity;    // blocks played as silence for loss; parity failures while locked
} BtAptx;
#endif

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
#ifndef DSPI_BT_AAC
    // Decode: the frame being decoded is copied out so the ring can drop anything at any time.
    uint8_t  cur[BT_PLAY_FRAME_MAX];
    bool     cur_busy;
    SbcDec   dec;
    int16_t  stg[BT_PLAY_STG][2];
#else
    bool     cur_busy;
#endif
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
#ifdef DSPI_BT_AAC
    int16_t  (*sp)[2];                // the stage: stg, or the AAC stream's
    uint16_t smask;                   // its length less one
    BtAac    *aac;                    // NULL: SBC
#ifdef DSPI_BT_APTX
    BtAptx   *apt;                    // NULL: SBC or AAC
#endif
    // SBC state last, so an AAC stream overlays it (bt_audio.c arena layout).
    uint8_t  cur[BT_PLAY_FRAME_MAX];
    SbcDec   dec;
    int16_t  stg[BT_PLAY_STG][2];
#endif
} BtPlay;
#ifdef DSPI_BT_AAC
// An AAC stream overwrites BtPlay from cur on: nothing may follow cur, dec and stg (bt_audio.c layout).
typedef struct { uint8_t cur[BT_PLAY_FRAME_MAX]; SbcDec dec; int16_t stg[BT_PLAY_STG][2]; } BtPlaySbcTail;
_Static_assert(offsetof(BtPlay, dec) - offsetof(BtPlay, cur) == offsetof(BtPlaySbcTail, dec) &&
               offsetof(BtPlay, stg) - offsetof(BtPlay, cur) == offsetof(BtPlaySbcTail, stg) &&
               sizeof(BtPlay) - offsetof(BtPlay, cur) == sizeof(BtPlaySbcTail), "BtPlay must end with the SBC overlay");
#endif

#ifdef DSPI_BT_AAC
#define BT_STG_N(p)      ((uint32_t)(p)->smask + 1u)
#define BT_STG_ROW(p, j) ((p)->sp[j])
#define BT_STG(p, i)     ((p)->sp[(uint16_t)(i) & (p)->smask])
#ifdef DSPI_BT_APTX
#define BT_STG32(p, i)   ((p)->apt->stg[(uint16_t)(i) & (p)->smask])
#endif
#else
#define BT_STG_N(p)      BT_PLAY_STG
#define BT_STG_ROW(p, j) ((p)->stg[j])
#define BT_STG(p, i)     ((p)->stg[(uint16_t)(i) & (BT_PLAY_STG - 1u)])
#endif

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
    uint32_t cuts_all, pull_steps; // every cut, settled or not; decode steps run inside a pull
    uint32_t concealed;            // lost frames queued as silence (bt_play_lost())
} BtHeadroom;
extern BtHeadroom bt_headroom;
void bt_headroom_clear(void);   // statistics only: the fill accounting carries on
#ifdef DSPI_BT_AAC
// Bench: FNV-1a of the decoded PCM over each loop of the AAC injector's vector, judged only while no
// frame has been lost, skipped or failed since the stream start (frames then match loop positions).
typedef struct {
    bool     on, lost;
    uint16_t per_loop, n;          // frames in a loop, and into this one
    uint32_t h;                    // this loop so far
    uint32_t loops, first, ref;    // loops judged; the first (a fresh decoder) and the second, as decoded
    uint32_t match, mismatch;      // later loops against the second
} BtAacPcm;
extern BtAacPcm bt_aac_pcm;
#endif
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
// Frames lost before the next packet, each played as a frame of silence so media time holds: v is the count,
// or'd with BT_PLAY_LOST_UNSURE when it may be wrong (alone: unknown). current_architecture.md "Bluetooth loss concealment".
void bt_play_lost(BtPlay *p, uint16_t v);
#ifdef DSPI_BT_AAC
// An AAC stream's state over the caller's memory: decoder, stage, and tables copied in steps from src to
// dst before the first frame. bitrate 0 means unknown (taken as 256 kbit/s for the levels).
void bt_aac_setup(BtAac *a, AacDec *d, int16_t (*stg)[2], AacTables *dst, const AacTables *src, uint8_t sfi,
                  uint8_t chans, uint32_t bitrate);
// The codec of the next bt_play_start(): a for AAC, NULL for SBC, each on its own ring of len bytes.
void bt_play_codec(BtPlay *p, BtAac *a, uint8_t *ring, uint32_t len);
// A piece of an LATM AudioMuxElement, as the host reassembles them: BEGIN opens a record of need bytes
// (GAP: a discontinuity before it), later pieces fill it, and it queues once whole. ABORT drops an open one.
// LOST (no data): need is a bt_play_lost() count of elements.
void bt_play_push_aac(BtPlay *p, const uint8_t *d, uint16_t n, uint16_t need, uint8_t flags, uint32_t now_us);
#endif
#ifdef DSPI_BT_APTX
// An aptX HD (hd) or aptX stream's state over the caller's memory: decoder, stage, and the kernel code and tables
// copied in steps from code_src and tab_src (aptx_dec_place_src(), or an alias) to code and tab before the first block.
void bt_aptx_setup(BtAptx *a, AptxDec *d, bool hd, int32_t (*stg)[2], void *code, void *tab, const void *code_src,
                   const void *tab_src, void *hot, const void *hot_src, uint16_t hot_len);
// A delivery's pull for an aptX HD stream (the caller's pull_slow()), and where it puts n pairs at gains g.
void bt_aptx_pull_to(BtAptx *a, int32_t (*pull)(void *p, uint32_t n, int32_t pk, uint32_t t0), float *dl, float *dr,
                     const volatile float *g);
// The hot pull and step code (bt_aptx_m33.S): its bytes, and the offsets of the two entries; 0 in C builds.
uint16_t bt_aptx_hot_size(uint16_t *pull_off, uint16_t *step_off);
const void *bt_aptx_hot_src(void);
// The next bt_play_start() plays aptX HD on its own ring of len bytes (bt_play_codec() switches back).
void bt_play_codec_aptx(BtPlay *p, BtAptx *a, uint8_t *ring, uint32_t len);
// One packet's n bytes of whole blocks; d NULL: lost is a count of blocks lost before the next (BT_PLAY_LOST_UNSURE).
void bt_play_push_aptx(BtPlay *p, const uint8_t *d, uint16_t n, uint16_t lost, uint32_t now_us);
// bt_play_take() refuses an aptX HD stream (its copy is not the RAM one); this is it for one, in flash.
int32_t bt_play_take32(BtPlay *p, uint32_t n);
// bt_play_pull() for an aptX HD stream: 24-bit samples. At most *steps decode steps run inside it (each takes one);
// past them, what the stage cannot give beyond the hold is silence, skipped later so the timeline holds.
void bt_play_pull32(BtPlay *p, int32_t *l, int32_t *r, uint32_t n, uint32_t now_us, uint32_t *steps);
// bt_play_copy_f32() for an aptX HD stream's 24-bit stage; the peak is the PCM16 one of its top 16 bits.
int32_t bt_play_copy32_f32(const BtPlay *p, int32_t rd, uint32_t n, float *dl, float *dr, float gl, float gr, int32_t pk);
#endif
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
// An aptX HD stream returns BT_PLAY_TAKE_APTX: its own pull (BtAptx) takes and copies.
#define BT_PLAY_TAKE_APTX (-2)
int32_t bt_play_take(BtPlay *p, uint32_t n);
// Once a pass: closes an estimator window when one is due. Returns true when the trim changed.
bool bt_play_tick(BtPlay *p, uint32_t now_us);
// True when bt_play_tick() at now_us would close a window.
bool bt_play_tick_due(const BtPlay *p, uint32_t now_us);

// Queued audio: frames ahead of the stage, plus the stage and the frame being decoded.
uint32_t bt_play_fill_samples(const BtPlay *p);
uint16_t bt_play_capacity_frames(const BtPlay *p, uint16_t flen);
// What will still play: the fill less the samples owed to a skip (decoded and discarded, AAC settle).
static inline uint32_t bt_play_queued_samples(const BtPlay *p) {
    uint32_t f = bt_play_fill_samples(p);
    return f > p->skip ? f - p->skip : 0u;
}
static inline bool bt_play_ready(const BtPlay *p) {
    return p->state != BT_PLAY_IDLE && (p->state != BT_PLAY_FILL || (p->depth && bt_play_fill_samples(p) >= p->depth));
}
static inline uint16_t bt_play_stage_count(const BtPlay *p) { return (uint16_t)(p->swr - p->srd); }
// Stage room a decode slice is judged by; an AAC frame still in its steps needs none.
static inline uint32_t bt_play_room(const BtPlay *p) {
#ifdef DSPI_BT_AAC
    if (p->aac && p->aac->phase != BT_AAC_PH_OUT) return BT_STG_N(p);
#endif
    return BT_STG_N(p) - bt_play_stage_count(p);
}
// A decode step has work: a playing (or about to play) stream, a frame to decode, a block of room.
// AAC: table copy first, then frames as soon as they queue (a frame's steps need no room, its output does).
static inline bool bt_play_wants_decode(const BtPlay *p) {
#ifdef DSPI_BT_AAC
    if (p->aac) {
        const BtAac *a = p->aac;
        if (p->state == BT_PLAY_IDLE) return false;
        if (a->tdone < a->tlen) return true;
        return p->cur_busy ? a->phase != BT_AAC_PH_OUT || bt_play_stage_count(p) <= p->smask : p->frames != 0;
    }
#endif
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
        for (uint32_t i = 0, j = (uint32_t)rd & (BT_STG_N(p) - 1u); i < n; j = 0) {                       \
            uint32_t e = n - i < BT_STG_N(p) - j ? n : i + BT_STG_N(p) - j;                               \
            for (const int16_t *x = BT_STG_ROW(p, j); i < e; i++, x += 2) {                               \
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
