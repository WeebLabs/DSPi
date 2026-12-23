/*
 * Pulse FIFO index arithmetic and pump planning, SDK-free so tools/pwm_model/test_fifo_model.py runs
 * this exact code. Words count from the ring reset and wrap at 2^32; frame f, pulse j is at word
 * f*k + j - n. Compare positions only by signed difference. Design: pwm_output_plan.md.
 */
#ifndef _PICO_PWM_FIFO_MATH_H
#define _PICO_PWM_FIFO_MATH_H

#include <stdbool.h>
#include <stdint.h>
#include "pico/pwm_mod.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PWM_FIFO_MASK (PWM_FIFO_WORDS - 1u)

// Slice periods from the PIO start to FIFO word 0 on the pin: the slice is enabled one period after
// the PIO outputs, then (counted as if from 0 counting up) wrap 1 DMAs word 0 and wrap 2 latches it.
#define PWM_PIPELINE_PULSES 3u
// Every start preloads the counter at the top turning point (wrap register value, TOP - 1), where
// either count direction reaches the first wrap TOP cycles later: half a pulse early.
#define PWM_START_PRELOAD_CTR(top) ((top) - 1u)
// PIO start to slice enable, so a pulse centre lands on the S/PDIF frame start (and the I2S MSB): one
// slice period, the 1/128 frame S/PDIF takes to its first edge, less the code's own overhead measured
// on RP2350. Changing the start code needs a new measurement (tools/wirecap/pwm_restart_scan.py).
#define PWM_START_OVERHEAD_CYCLES 17u
#define PWM_START_DELAY_CYCLES(k, top) (2u * (top) + (k) * (top) / 64u - PWM_START_OVERHEAD_CYCLES)
// Time kept for freezing and preloading the slices at the end of that delay.
#define PWM_START_SETUP_CYCLES 160u

// Pump timer period, and the pass time box: no new segment starts once a pass has run
// PWM_PUMP_BUDGET_US, and the next pass starts at least PWM_PUMP_MIN_GAP_US after one ends.
#define PWM_PUMP_PERIOD_US  250u
#define PWM_PUMP_BUDGET_US  200u
#define PWM_PUMP_MIN_GAP_US 50u

// Pump targets: written frontier this many words past play (0.58 ms, 28 frames at 48 kHz). With
// the reader bound below it must keep pwm_fifo_reader_lead_frames() <= the sample ring erase-ahead.
#define PWM_PUMP_LEAD_WORDS 224u
// Most words one run segment modulates; each segment re-reads the play position first. A normal
// 250 us pass needs 96 to 100 words, so it is one segment (12 frames at K = 9, 13 at 8, 27 at 4).
#define PWM_PUMP_CHUNK_WORDS 108u
// Longest segment, play sample to its last write, at 307.2 MHz: one chunk at High, 96 kHz, estimated
// 47 us on RP2350 and 92 us on RP2040. RP2040 sits above half the budget so its two slots can still
// overload with in-bound segments. Cost model and derivation: tools/pwm_model/test_fifo_model.py.
#ifndef PWM_PUMP_SEG_MAX_US
#if PICO_RP2350
#define PWM_PUMP_SEG_MAX_US 75u
#else
#define PWM_PUMP_SEG_MAX_US 120u
#endif
#endif
// Fastest pulse rate any rate split may use (44.1 kHz: K = 9, TOP = 387 at 307.2 MHz).
#define PWM_PULSE_HZ_MAX 396900u
// A frontier closer to play than this is behind: the words DMA can fetch during one segment plus
// the word in flight, so no segment writes a word already fetched.
#ifndef PWM_PUMP_GUARD_WORDS
#define PWM_PUMP_GUARD_WORDS ((PWM_PULSE_HZ_MAX * PWM_PUMP_SEG_MAX_US + 999999u) / 1000000u + 1u)
#endif

// Smallest K whose TOP is at most this (carrier >= 384 kHz at 307.2 MHz) reproduces the plan table.
#define PWM_TOP_PREFERRED 400u

static inline uint32_t pwm_fifo_ceil_div(uint32_t a, uint32_t k) { return (a + k - 1u) / k; }

// K pulses per frame and TOP (period 2*TOP sys cycles) with K*2*TOP == div exactly and
// sample_freq * K <= PWM_PULSE_HZ_MAX. Smallest such K with TOP <= PWM_TOP_PREFERRED, else the
// largest such K. sample_freq 0 skips the pulse-rate limit. False: no valid split.
static inline bool pwm_fifo_derive_rate(uint32_t div, uint32_t sample_freq, uint32_t *k_out,
                                        uint32_t *top_out) {
    uint32_t best = 0;
    for (uint32_t k = 1; k <= PWM_MOD_K_MAX; k++) {
        uint32_t top = div / (2u * k);
        if (div % (2u * k) != 0 || top < 2u || top > PWM_MOD_TOP_MAX) continue;
        if (sample_freq && (uint64_t)sample_freq * k > PWM_PULSE_HZ_MAX) continue;
        best = k;
        if (top <= PWM_TOP_PREFERRED) break;
    }
    if (!best) return false;
    *k_out = best;
    *top_out = div / (2u * best);
    return true;
}

// Split without the pulse-rate limit; firmware paths use pwm_fifo_derive_rate.
static inline bool pwm_fifo_derive_k_top(uint32_t div, uint32_t *k_out, uint32_t *top_out) {
    return pwm_fifo_derive_rate(div, 0u, k_out, top_out);
}

// Modulator delay compensation for a level: read the ring d frames ahead and place frames n words
// early. With the half-pulse start preload this is exact for an odd residual; an even one (Low at
// 48 and 96 kHz) leaves the slot half a pulse early (pwm_fifo_offset_error_halfpulses).
typedef struct {
    uint32_t d;
    uint32_t n;
} pwm_fifo_offset_t;

static inline pwm_fifo_offset_t pwm_fifo_offset(pwm_level_t level, uint32_t k) {
    uint32_t hp = pwm_mod_delay_residual_halfpulses(level, k);
    pwm_fifo_offset_t o = {pwm_mod_delay_frames(level), (hp >> 1) + PWM_PIPELINE_PULSES};
    return o;
}

// Residual minus the compensation, in half pulses: 0, or -1 when the slot plays half a pulse early.
static inline int32_t pwm_fifo_offset_error_halfpulses(pwm_level_t level, uint32_t k) {
    pwm_fifo_offset_t o = pwm_fifo_offset(level, k);
    return (int32_t)pwm_mod_delay_residual_halfpulses(level, k) - (int32_t)(2u * (o.n - PWM_PIPELINE_PULSES) + 1u);
}

// Exclusive upper bound, in frames past the play frame, of the ring frames the pump has read.
static inline uint32_t pwm_fifo_reader_lead_frames(uint32_t k, uint32_t n, uint32_t d) {
    return pwm_fifo_ceil_div(PWM_PUMP_LEAD_WORDS + n, k) + d + 1u;
}

// Run segment size in frames: whole frames, at most PWM_PUMP_CHUNK_WORDS words.
static inline uint32_t pwm_fifo_chunk_frames(uint32_t k) {
    uint32_t f = PWM_PUMP_CHUNK_WORDS / k;
    return f ? f : 1u;
}

// Up to this many microseconds no pulse rate up to PWM_PULSE_HZ_MAX can reach the half-FIFO lap
// threshold, so the lap estimate is skipped (bound in pwm_output_plan.md, "Kernel and pump speed pass").
#define PWM_LAP_FREE_US 643u

// Whole FIFO laps elapsed time adds to the in-FIFO delta (same selector as the S/PDIF ring).
static inline uint32_t pwm_fifo_lap_words(uint32_t delta_words, uint64_t expected_words) {
    if (expected_words > delta_words) {
        uint64_t missing = expected_words - delta_words;
        delta_words += (uint32_t)((missing + PWM_FIFO_WORDS / 2u) / PWM_FIFO_WORDS) * PWM_FIFO_WORDS;
    }
    return delta_words;
}

// Play position as words plus frames and remainder (words == frames*k + rem mod 2^32), so frame
// counts stay coherent with the sample ring across the 2^32 word wrap.
typedef struct {
    uint32_t words;
    uint32_t frames;
    uint32_t rem;
} pwm_fifo_play_t;

// Reciprocal for pwm_fifo_play_advance: (t * kinv) >> 16 is floor(t / k) exactly for t < 4096, k <= 16.
static inline uint32_t pwm_fifo_kinv(uint32_t k) { return (65536u + k - 1u) / k; }

static inline void pwm_fifo_play_advance(pwm_fifo_play_t *p, uint32_t delta_words, uint32_t k, uint32_t kinv) {
    uint32_t t = p->rem + delta_words;
    uint32_t q = t < 4096u ? (t * kinv) >> 16 : t / k;
    p->words += delta_words;
    p->frames += q;
    p->rem = t - q * k;
}

// Pump state for one slot.
typedef struct {
    pwm_fifo_play_t play;
    uint32_t next_frame;    // next output frame to modulate (run mode)
    uint32_t wr_word;       // first word not yet written
    uint32_t erased_word;   // hold stamping is done through here
    uint32_t k, n;
    bool resync;            // re-place next_frame at the next run plan
} pwm_fifo_state_t;

// Anchor at a synchronized start: the whole FIFO already holds the hold word.
static inline void pwm_fifo_state_anchor(pwm_fifo_state_t *s, pwm_fifo_play_t play, uint32_t k, uint32_t n) {
    s->play = play;
    s->k = k;
    s->n = n;
    s->wr_word = play.words + PWM_PUMP_GUARD_WORDS;
    s->erased_word = play.words + PWM_FIFO_WORDS;
    s->next_frame = play.frames;
    s->resync = true;
}

// After a level change, flash resume or ramp end: next frame starts at or after the frontier.
static inline void pwm_fifo_state_set_n(pwm_fifo_state_t *s, uint32_t n) {
    s->n = n;
    s->resync = true;
}

// First frame whose first word is at or after x; x must not be behind play.
static inline uint32_t pwm_fifo_frame_at_or_after(const pwm_fifo_state_t *s, uint32_t x) {
    uint32_t ahead = (x - s->play.words) + s->play.rem + s->n;
    return s->play.frames + pwm_fifo_ceil_div(ahead, s->k);
}

typedef struct {
    bool reset_mod;          // zero the modulator state before running
    uint32_t gap_word, gap_count;      // fill with the hold word first (frontier moved forward)
    uint32_t frame, word, nframes;     // modulate nframes from frame into words from word
    uint32_t nwords;         // ramp mode: raw words to write from word
    uint32_t erase_word, erase_count;  // stamp the hold word here
    bool jumped;             // frontier was behind play (pump late or stalled)
} pwm_fifo_plan_t;

// Words floor: never write closer to play than the guard.
static inline uint32_t pwm_fifo_floor_word(const pwm_fifo_state_t *s) {
    return s->play.words + PWM_PUMP_GUARD_WORDS;
}

// Hold stamping from the frontier (never at or behind play) through one FIFO ahead of play.
static inline void pwm_fifo_plan_erase(pwm_fifo_state_t *s, pwm_fifo_plan_t *p) {
    uint32_t start = ((int32_t)(s->erased_word - s->wr_word) > 0) ? s->erased_word : s->wr_word;
    if ((int32_t)(start - s->play.words) <= 0) start = s->play.words + 1u;
    uint32_t end = s->play.words + PWM_FIFO_WORDS;
    int32_t cnt = (int32_t)(end - start);
    p->erase_word = start;
    p->erase_count = cnt > 0 ? (uint32_t)cnt : 0u;
    if (cnt > 0) s->erased_word = end;
}

// One run segment, right after a play sample: re-place the frontier if it is behind the guard or
// a resync is due (frame f stays at word f*k - n), then plan at most max_frames up to the lead.
static inline void pwm_fifo_plan_chunk(pwm_fifo_state_t *s, pwm_fifo_plan_t *p, uint32_t max_frames) {
    uint32_t floor_w = pwm_fifo_floor_word(s);
    bool behind = (int32_t)(s->wr_word - floor_w) < 0;
    p->reset_mod = false;
    p->jumped = behind;
    p->gap_word = s->wr_word;
    p->gap_count = 0;
    if (behind || s->resync) {
        uint32_t x = behind ? floor_w : s->wr_word;
        s->next_frame = pwm_fifo_frame_at_or_after(s, x);
        uint32_t w = s->next_frame * s->k - s->n;
        // Behind: the words up to the floor may hold stale pulses from a lap ago, so overwrite them too.
        uint32_t g = behind ? s->play.words + 1u : x;
        p->reset_mod = true;
        p->gap_word = g;
        p->gap_count = w - g;
        s->wr_word = w;
        s->resync = false;
    }
    int32_t room = (int32_t)(s->play.words + PWM_PUMP_LEAD_WORDS - s->wr_word);
    uint32_t nf = room >= (int32_t)s->k ? (uint32_t)room / s->k : 0u;
    if (nf > max_frames) nf = max_frames;
    p->frame = s->next_frame;
    p->word = s->wr_word;
    p->nframes = nf;
    s->next_frame += nf;
    s->wr_word += nf * s->k;
}

// Ramp mode (no samples), right after a play sample: plan raw words up to the lead.
static inline void pwm_fifo_plan_words(pwm_fifo_state_t *s, pwm_fifo_plan_t *p) {
    uint32_t floor_w = pwm_fifo_floor_word(s);
    p->jumped = (int32_t)(s->wr_word - floor_w) < 0;
    p->gap_word = s->play.words + 1u;
    p->gap_count = p->jumped ? floor_w - p->gap_word : 0u;
    if (p->jumped) s->wr_word = floor_w;
    s->resync = false;
    int32_t room = (int32_t)(s->play.words + PWM_PUMP_LEAD_WORDS - s->wr_word);
    p->word = s->wr_word;
    p->nwords = room > 0 ? (uint32_t)room : 0u;
}

#ifdef __cplusplus
}
#endif

#endif
