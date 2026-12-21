/*
 * bt_play.c: see bt_play.h. Timing rules: a frame is late while silence already played covers it, so
 * an underrun keeps the playout level; only a trim or a refill moves it (sub-plan section 14).
 */
#include "bt_play.h"
#include "play_pi.h"
#include "bt_prof.h"
#include "radio_ram.h"
#include "codec_ovl.h"

#include <stddef.h>
#include <string.h>

#define WIN_US      1000000u
#define SKIP_WINS   2u
#define REF_WINS    3u
#define FILL_ALPHA  0.125f
#define REC_GAP     0x8000u    // record length flag (AAC): a discontinuity goes before this element
#define REC_LOST    0x4000u    // record length flag: a lost frame or element, played as silence

static uint32_t ms_to_smp(const BtPlay *p, uint32_t ms) { return (uint32_t)((uint64_t)ms * p->rate / 1000u); }

#ifdef DSPI_BT_APTX
#define NOT_APTX(p) (!(p)->apt)
#define APT_FRESH(p) ((p)->apt->fresh = true, (p)->apt->bi = (p)->apt->sil = 0)   // the oldest record goes too
#define APT_PART(p) ((p)->apt && (p)->apt->bi ? BT_PLAY_APTX_SPF : 0u)   // stage past swr a part-done record needs
// Stage sample i scaled by g / d, or zeroed, at either width: an aptX HD stage holds 24-bit samples.
static void stg_scale(BtPlay *p, uint16_t i, int32_t g, int32_t d) {
    if (p->apt) {
        int32_t *s = BT_STG32(p, i);
        s[0] = s[0] * g / d;
        s[1] = s[1] * g / d;
        return;
    }
    int16_t *s = BT_STG(p, i);
    s[0] = (int16_t)(s[0] * g / d);
    s[1] = (int16_t)(s[1] * g / d);
}
static void stg_zero(BtPlay *p, uint16_t i) {
    if (p->apt) {
        int32_t *s = BT_STG32(p, i);
        s[0] = s[1] = 0;
        return;
    }
    int16_t *s = BT_STG(p, i);
    s[0] = s[1] = 0;
}
#define STG_SCALE(p, i, g, d) stg_scale(p, i, g, d)
// aptX records are 24 samples: two of them would cut on every early packet, so it gets SBC's room in time.
#define TOP_ROOM_SMP(p) ((p)->apt ? BT_PLAY_APTX_ROOM : BT_PLAY_TOP_ROOM * (p)->spf)
#define STG_ZERO(p, i) stg_zero(p, i)
#else
#define NOT_APTX(p) true
#define APT_PART(p) 0u
#define APT_FRESH(p) ((void)0)
#define TOP_ROOM_SMP(p) (BT_PLAY_TOP_ROOM * (p)->spf)
#define STG_SCALE(p, i, g, d)                     \
    do {                                          \
        int16_t *s_ = BT_STG(p, i);               \
        s_[0] = (int16_t)(s_[0] * (g) / (d));     \
        s_[1] = (int16_t)(s_[1] * (g) / (d));     \
    } while (0)
#define STG_ZERO(p, i)                            \
    do {                                          \
        int16_t *s_ = BT_STG(p, i);               \
        s_[0] = s_[1] = 0;                        \
    } while (0)
#endif

#ifdef DSPI_RADIO_BENCH
BtHeadroom bt_headroom;
#define HR(...) __VA_ARGS__

void bt_headroom_clear(void) {
    BtHeadroom *h = &bt_headroom;
    h->win_any = false;
    h->max_hi = h->max_lo = INT32_MIN;
    h->max_hi_lost = 0;
    h->max_hi_ppm = 0;
    h->secs = h->max_hi_at = h->windows = h->drops = h->cuts = h->cut_smp = h->unders = 0;
    h->pauses = h->pause_smp = 0;
    memset(h->hist_hi, 0, sizeof h->hist_hi);
    memset(h->hist_lo, 0, sizeof h->hist_lo);
    memset(h->cuts_r, 0, sizeof h->cuts_r);
    memset(h->cut_smp_r, 0, sizeof h->cut_smp_r);
    h->cuts_all = h->pull_steps = h->concealed = 0;
}

// Running again: the queue was emptied or refilled, so nothing removed before still counts.
// After a fill or refill (fresh) the windows wait until the servo has its reference again.
static void hr_run(bool fresh) {
    bt_headroom.lost = 0;
    memset(bt_headroom.lost_r, 0, sizeof bt_headroom.lost_r);
    if (fresh) bt_headroom.settled = false;
}

static void hr_removed(int32_t d) {
    bt_headroom.lost += d;
    for (unsigned r = 0; r < BT_HR_BINS; r++) bt_headroom.lost_r[r] += d;
}

// Whole frames of room beyond top that would have held v samples.
static uint32_t hr_bin(int32_t v, uint16_t spf) {
    uint32_t b = v > 0 ? ((uint32_t)v + spf - 1u) / spf : 0u;
    return b < BT_HR_BINS - 1u ? b : BT_HR_BINS - 1u;
}

static void hr_window(const BtPlay *p) {
    BtHeadroom *h = &bt_headroom;
    h->secs++;
    if (p->ref_n >= REF_WINS) h->settled = true;
    if (!h->win_any) return;
    h->windows++;
    h->hist_hi[hr_bin(h->win_hi, p->spf)]++;
    h->hist_lo[hr_bin(h->win_lo, p->spf)]++;
    h->win_any = false;
}
#else
#define HR(...)
#endif

#if defined(DSPI_RADIO_BENCH) && defined(DSPI_BT_AAC)
BtAacPcm bt_aac_pcm;
#define PCM_LOST(p) do { if ((p)->aac) bt_aac_pcm.lost = true; } while (0)

static void pcm_hash(const int16_t *o, uint32_t k) {
    const uint8_t *b = (const uint8_t *)o;
    uint32_t h = bt_aac_pcm.h;
    for (uint32_t i = 0; i < k * 4u; i++) {
        h ^= b[i];
        h *= 16777619u;
    }
    bt_aac_pcm.h = h;
}

static void pcm_frame_end(void) {
    BtAacPcm *c = &bt_aac_pcm;
    if (!c->on || ++c->n < c->per_loop) return;
    if (!c->lost) {
        if (!c->loops) c->first = c->h;
        else if (c->loops == 1) c->ref = c->h;
        else if (c->h == c->ref) c->match++;
        else c->mismatch++;
        c->loops++;
    }
    c->n = 0;
    c->h = 2166136261u;
}
#else
#define PCM_LOST(p) ((void)0)
#endif

bool bt_play_init(BtPlay *p, uint8_t *ring, uint32_t len) {
    if (len < 16u * (BT_PLAY_FRAME_MAX + 2u)) return false;
    memset(p, 0, sizeof *p);
    p->ring = ring;
    p->cap = (uint16_t)(len > 0xFFF0u ? 0xFFF0u : len);
#ifdef DSPI_BT_AAC
    p->sp = p->stg;
    p->smask = BT_PLAY_STG - 1u;
#endif
    return true;
}

#ifdef DSPI_BT_AAC
static void aac_ring_gone(BtPlay *p);
static void aac_frame_drop(BtPlay *p);

#ifdef DSPI_BT_APTX   // aptX's callers would otherwise pull it out of the RAM decode step
#define CLEAR_INLINE inline __attribute__((always_inline))
#else
#define CLEAR_INLINE
#endif
static CLEAR_INLINE void ring_clear(BtPlay *p) {
    if (p->frames) PCM_LOST(p);
    p->head = p->tail = p->used = p->frames = 0;
    if (p->aac) aac_ring_gone(p);
}

// An AAC record still being received, or decoded in place, keeps the ring from resetting.
static inline bool ring_held(const BtPlay *p) { return p->aac && (p->aac->open || p->aac->phase == BT_AAC_PH_STEP); }

static void stage_clear(BtPlay *p) {
    p->srd = p->swr = 0;
    p->fade_in = BT_PLAY_FADE;
    p->fade_pos = 0;
    if (p->aac) {
        aac_frame_drop(p);
    } else if (NOT_APTX(p)) {
        p->cur_busy = false;
        sbc_dec_reset(&p->dec);
    } else {
        APT_FRESH(p);   // every caller drops or restarts what is queued: the next record is no sequel
    }
}
#else
static void ring_clear(BtPlay *p) { p->head = p->tail = p->used = p->frames = 0; }

// The synthesis history goes too: frames after a gap would otherwise splice onto stale filter state.
static void stage_clear(BtPlay *p) {
    p->srd = p->swr = 0;
    p->cur_busy = false;
    p->fade_in = BT_PLAY_FADE;
    p->fade_pos = 0;
    sbc_dec_reset(&p->dec);
}
#endif

uint16_t bt_play_capacity_frames(const BtPlay *p, uint16_t flen) {
    uint32_t c = p->cap / (flen + 2u);
    return (uint16_t)(c ? c - 1u : 0u);   // one record lost to a wrap at worst
}

// Inlined so the RAM-resident take and pullable read it without a call into flash.
static inline __attribute__((always_inline)) uint32_t fill_smp(const BtPlay *p) {
#ifdef DSPI_BT_AAC
    uint32_t cur = !p->cur_busy ? 0u : p->aac ? p->aac->left : (uint32_t)(p->dec.h.blocks - p->dec.block) * p->sub;
#else
    uint32_t cur = p->cur_busy ? (uint32_t)(p->dec.h.blocks - p->dec.block) * p->sub : 0u;
#endif
    return (uint32_t)p->frames * p->spf + bt_play_stage_count(p) + cur;
}

uint32_t bt_play_fill_samples(const BtPlay *p) { return fill_smp(p); }

void bt_play_start(BtPlay *p, uint32_t rate, uint16_t spf, uint32_t now_us) {
    ring_clear(p);
    stage_clear(p);
    p->rate = rate ? rate : 44100u;
    p->spf = spf ? spf : 128u;
    p->depth = p->top = p->pkt = 0;   // set by the first packet
    p->flen = 0;
    p->debt = 0;
    p->skip = 0;
    p->ending = p->cut = false;
    p->state = BT_PLAY_FILL;
    p->win_t = now_us;
    p->win_max = 0;
    p->win_any = false;
    p->win_bad = false;
    p->win_skip = SKIP_WINS;
    p->ref_n = 0;
    p->st.fill_min = 0xFFFFu;
    p->st.fill_max = 0;
}

void bt_play_end(BtPlay *p) {
    if (p->state == BT_PLAY_FILL || p->state == BT_PLAY_REFILL || p->state == BT_PLAY_UNDER) bt_play_stop(p);
    else if (p->state != BT_PLAY_IDLE) p->ending = true;
}

void bt_play_stop(BtPlay *p) {
    ring_clear(p);
    stage_clear(p);
    p->state = BT_PLAY_IDLE;
    p->ending = p->cut = false;
}

void bt_play_forget_trim(BtPlay *p) { p->integ = p->ppm = 0.0f; }

// ---- frame ring ----

// The flash callers (AAC, loss concealment) would otherwise pull them out of the RAM decode step.
#define RING_INLINE inline __attribute__((always_inline))

// Room for an n-byte record at the tail: where its bytes go, length written, or NULL. The reader keys on
// frames, so the record stays unseen until ring_commit().
static uint8_t *ring_room(BtPlay *p, uint16_t n) {
    uint16_t need = (uint16_t)(n + 2u);
    if (!p->used) p->head = p->tail = 0;
    if (!p->used || p->tail > p->head) {
        if ((uint32_t)p->cap - p->tail < need) {
            uint16_t waste = (uint16_t)(p->cap - p->tail);
            if (p->head < need) return NULL;
            if (waste >= 2u) p->ring[p->tail] = p->ring[p->tail + 1u] = 0;
            p->used = (uint16_t)(p->used + waste);
            p->tail = 0;
        }
    } else if ((uint32_t)p->head - p->tail < need) {
        return NULL;
    }
    p->ring[p->tail] = (uint8_t)n;
    p->ring[p->tail + 1u] = (uint8_t)(n >> 8);
    return p->ring + p->tail + 2u;
}

static void ring_commit(BtPlay *p, uint16_t n) {
    uint16_t need = (uint16_t)(n + 2u);
    p->tail = (uint16_t)(p->tail + need);
    if (p->tail == p->cap) p->tail = 0;
    p->used = (uint16_t)(p->used + need);
    p->frames++;
}

static bool ring_put(BtPlay *p, const uint8_t *f, uint16_t n) {
    uint8_t *q = ring_room(p, n);
    if (!q) return false;
    memcpy(q, f, n);
    ring_commit(p, n);
    return true;
}

// The oldest record, or NULL. ring_pop() releases it.
static RING_INLINE const uint8_t *ring_peek(BtPlay *p, uint16_t *n) {
    if (!p->frames) return NULL;
    for (int i = 0; i < 2; i++) {
        uint16_t left = (uint16_t)(p->cap - p->head);
        uint16_t len = left >= 2u ? (uint16_t)(p->ring[p->head] | p->ring[p->head + 1u] << 8) : 0u;
        len &= 0x3FFFu;   // the top two bits flag a gap before the record (AAC) and a lost frame
        if (len) {
            *n = len;
            return p->ring + p->head + 2u;
        }
        p->used = (uint16_t)(p->used - left);
        p->head = 0;
    }
    return NULL;   // unreachable while the ring is consistent
}

static RING_INLINE void ring_pop(BtPlay *p, uint16_t n) {
    p->head = (uint16_t)(p->head + n + 2u);
    if (p->head == p->cap) p->head = 0;
    p->used = (uint16_t)(p->used - n - 2u);
    p->frames--;
#ifdef DSPI_BT_AAC
    if (!p->frames && !ring_held(p)) ring_clear(p);
#else
    if (!p->frames) ring_clear(p);
#endif
}

// AAC: a frame still in its steps is the oldest audio, and its record cannot leave from under the decoder.
static void drop_oldest(BtPlay *p) {
    PCM_LOST(p);
#ifdef DSPI_BT_APTX
    if (p->apt) APT_FRESH(p);
#endif
#ifdef DSPI_BT_AAC
    if (p->aac && p->aac->phase == BT_AAC_PH_STEP) {
        aac_frame_drop(p);
        return;
    }
#endif
    uint16_t n;
    if (ring_peek(p, &n)) ring_pop(p, n);
}

// The deepest playout the ring holds with BT_PLAY_TOP_ROOM frames to spare, at most
// BT_PLAY_DEPTH_MS of lateness. A packet on time lands at top; one later than depth underruns.
static void set_levels(BtPlay *p, uint16_t flen, uint8_t cnt) {
    p->flen = flen;
    p->pkt = (uint32_t)cnt * p->spf;
    uint32_t capf = bt_play_capacity_frames(p, flen);
    uint32_t top = capf > BT_PLAY_TOP_ROOM ? (capf - BT_PLAY_TOP_ROOM) * p->spf : p->spf;
    uint32_t ceil = ms_to_smp(p, BT_PLAY_DEPTH_MS) + p->pkt;
    p->top = top < ceil ? top : ceil;
    p->depth = p->top > 2u * p->pkt ? p->top - p->pkt : p->top / 2u;
}

static void rebase(BtPlay *p) {   // the playout level moved: measure the reference again, keep the trim
    p->win_skip = SKIP_WINS;
    p->ref_n = 0;
    p->win_bad = true;
}

void bt_play_restart(BtPlay *p) {
    if (p->state == BT_PLAY_IDLE || p->ending) return;
    ring_clear(p);
    stage_clear(p);
    p->debt = 0;
    p->skip = 0;
    p->cut = false;
    p->state = BT_PLAY_FILL;
    p->win_max = 0;
    p->win_any = false;
    bt_play_hold(p);   // the latency comes back (bt_audio.c restart_keep()), so the reference stays
}

void bt_play_settled(BtPlay *p, uint32_t depth, int32_t keep) {
    p->depth = depth;
    if (p->state != BT_PLAY_FILL || keep <= (int32_t)p->spf) return;
    stage_clear(p);
    uint32_t fill = fill_smp(p);
#ifdef DSPI_BT_AAC
    if (p->aac) {   // whole frames, then the rest decoded and discarded: exact to the sample
        while (p->frames > 1u && fill >= (uint32_t)keep + p->spf) {
            drop_oldest(p);
            fill -= p->spf;
        }
        p->skip = fill > (uint32_t)keep ? fill - (uint32_t)keep : 0u;
        p->state = BT_PLAY_RUN;
        return;
    }
#endif
    while (p->frames > 1u && fill >= (uint32_t)keep + p->spf / 2u) {
        drop_oldest(p);
        fill -= p->spf;
    }
    p->state = BT_PLAY_RUN;
}

// Frames whose time already went by in silence are late: the oldest go first. Running, the debt is
// zero except inside bt_play_pause().
static void pay_debt(BtPlay *p) {
    while ((p->state == BT_PLAY_UNDER || p->state == BT_PLAY_RUN) && p->debt >= (int32_t)p->spf && p->frames) {
        drop_oldest(p);
        p->debt -= (int32_t)p->spf;
        p->st.late++;
    }
}

static inline __attribute__((always_inline)) uint32_t queued_smp(const BtPlay *p) {
    uint32_t q = fill_smp(p);
    return q > p->skip ? q - p->skip : 0u;
}

// Trim to top while playing: the stage's next samples fade out in place, the rest of the stage and
// the oldest frames go, and what is decoded next fades in.
static RADIO_COLD void do_cut(BtPlay *p) {
    HR(uint32_t hr_q = queued_smp(p);)
    uint16_t m = bt_play_stage_count(p);
    if (m > BT_PLAY_FADE) m = BT_PLAY_FADE;
    for (uint16_t i = 0; i < m; i++) STG_SCALE(p, p->srd + i, (int32_t)(m - i - 1u), (int32_t)m);
    p->swr = (uint16_t)(p->srd + m);
    // Pulls leave srd anywhere. Silence after the faded tail puts swr back on a block boundary, or
    // every later block takes the slow flash path (decode_block_fast() needs whole blocks).
    while (p->sub && (p->swr & (p->sub - 1u))) {
        int16_t *s = BT_STG(p, p->swr++);
        s[0] = s[1] = 0;
    }
#ifdef DSPI_BT_AAC
    p->skip = 0;
    if (p->aac) aac_frame_drop(p);
    else if (NOT_APTX(p)) {
        p->cur_busy = false;
        sbc_dec_reset(&p->dec);
    }
    // AAC drops whole frames down to within one of top, then decodes and discards the rest.
    uint32_t keep = p->aac ? p->top + p->spf - 1u : p->top;
#ifdef DSPI_BT_APTX
    if (p->apt) keep = UINT32_MAX;   // a dropped record restarts the ADPCM state: aptX decodes and discards it all
#endif
    while (p->frames && bt_play_fill_samples(p) > keep) {
        drop_oldest(p);
        p->st.trimmed++;
    }
    if ((p->aac || !NOT_APTX(p)) && bt_play_fill_samples(p) > p->top) p->skip = bt_play_fill_samples(p) - p->top;
#else
    p->cur_busy = false;
    p->skip = 0;
    sbc_dec_reset(&p->dec);
    while (p->frames && bt_play_fill_samples(p) > p->top) {
        drop_oldest(p);
        p->st.trimmed++;
    }
#endif
    p->fade_in = BT_PLAY_FADE;
    p->fade_pos = 0;
    p->cut = false;
    rebase(p);
    HR(bt_headroom.cuts_all++;
       int32_t hr_d = (int32_t)(hr_q - queued_smp(p));   // the silence padding counts against it
       hr_removed(hr_d);
       if (bt_headroom.settled) {
           bt_headroom.cuts++;
           bt_headroom.cut_smp += (uint32_t)hr_d;
       })
}

#ifdef DSPI_RADIO_BENCH
// Before a push: the real fill's lowest point since the last, as only pulls and cuts move it in between.
static void hr_lo(const BtPlay *p) {
    BtHeadroom *h = &bt_headroom;
    int32_t lo = (int32_t)p->top - (int32_t)queued_smp(p);
    if (!h->win_any || lo > h->win_lo) h->win_lo = lo;
    if (lo > h->max_lo) h->max_lo = lo;
}

// After a push while running: the highest. A cut the push set is still pending, so the queue holds
// the excess. Each room-r playout cuts back to top when it passes r frames, as the real one does at 2.
static void hr_hi(const BtPlay *p) {
    BtHeadroom *h = &bt_headroom;
    int32_t q = (int32_t)queued_smp(p) - (int32_t)p->top;
    for (unsigned r = 0; r < BT_HR_BINS; r++) {
        int32_t v = q + h->lost_r[r];
        if (v <= (int32_t)(r * p->spf)) continue;
        h->lost_r[r] -= v;
        if (!h->settled) continue;
        h->cuts_r[r]++;
        h->cut_smp_r[r] += (uint32_t)v;
    }
    if (!h->settled) return;
    int32_t hi = q + h->lost;
    if (!h->win_any || hi > h->win_hi) h->win_hi = hi;
    h->win_any = true;
    if (hi > h->max_hi) {
        h->max_hi = hi;
        h->max_hi_lost = h->lost;
        h->max_hi_ppm = (int16_t)(p->ppm * 100.0f);
        h->max_hi_at = h->secs;
    }
}
#endif

static void pushed(BtPlay *p);

void bt_play_push(BtPlay *p, const uint8_t *f, uint16_t flen, uint8_t cnt, uint32_t now_us) {
    (void)now_us;
    if (p->state == BT_PLAY_IDLE || p->ending || !flen || flen > BT_PLAY_FRAME_MAX || !cnt) return;
#ifdef DSPI_BT_AAC
    // SBC's code overlay loads a chunk a packet, so it is in place before the fill ends.
    if (!p->aac && NOT_APTX(p) && !codec_ovl_ready(CODEC_OVL_SBC)) codec_ovl_fetch(CODEC_OVL_SBC);
#endif
    if (!p->flen || (uint32_t)cnt * p->spf > p->pkt) set_levels(p, flen, cnt);
    HR(bool hr_run_now = p->state == BT_PLAY_RUN;
       if (hr_run_now && bt_headroom.settled) hr_lo(p);)
    for (uint8_t i = 0; i < cnt; i++, f += flen) {
        p->st.pushed++;
        while (!ring_put(p, f, flen)) {
            if (!p->frames) return;
            if (p->state != BT_PLAY_RUN) stage_clear(p);   // nothing plays yet: no splice onto older audio
            drop_oldest(p);
            p->st.overflow++;
            HR(if (hr_run_now) {
                hr_removed(p->spf);
                bt_headroom.drops += bt_headroom.settled;
            })
            p->win_bad = true;
            if (p->state == BT_PLAY_RUN) p->cut = true;   // done at the next decode step or pull
        }
    }
    pushed(p);
}

// After frames queued (bt_play_lost() and bt_play_push_aac() share it): late ones go, a running playout
// past its room is cut, a fill keeps the newest top.
static void pushed(BtPlay *p) {
    pay_debt(p);
    uint32_t fill = bt_play_fill_samples(p);
    if (p->state == BT_PLAY_RUN && fill > p->top + TOP_ROOM_SMP(p)) p->cut = true;
    if (p->state == BT_PLAY_FILL && p->frames > 1u && fill - p->spf >= p->top) {   // keep the newest top's worth
        stage_clear(p);
        fill = bt_play_fill_samples(p);
        while (p->frames > 1u && fill - p->spf >= p->top) {
            drop_oldest(p);
            p->st.trimmed++;
            fill -= p->spf;
        }
    }
    if (p->state == BT_PLAY_RUN) {
        uint32_t q = queued_smp(p);
        if (q > p->win_max) p->win_max = q;
        p->win_any = true;
        uint16_t fr = (uint16_t)(q / p->spf);
        if (fr > p->st.fill_max) p->st.fill_max = fr;
        HR(hr_hi(p);)
    }
}

// Fades in the stage's samples from k on (the first k are silence, or none): in place, then decoding.
static void stage_fade_in(BtPlay *p, uint16_t k) {
    uint16_t m = (uint16_t)(bt_play_stage_count(p) - k);
    if (m > BT_PLAY_FADE) m = BT_PLAY_FADE;
    for (uint16_t i = 0; i < m; i++) STG_SCALE(p, p->srd + k + i, (int32_t)(i + 1u), (int32_t)BT_PLAY_FADE);
    p->fade_pos = m;
    p->fade_in = (uint16_t)(BT_PLAY_FADE - m);
}

void bt_play_hold(BtPlay *p) {
    p->win_bad = true;
    if (p->win_skip < SKIP_WINS) p->win_skip = SKIP_WINS;
}

void bt_play_pause(BtPlay *p, int32_t d) {
    if (p->ending || !d || (p->state != BT_PLAY_RUN && p->state != BT_PLAY_UNDER)) return;
    HR(int32_t hr_q = (int32_t)queued_smp(p);
       bt_headroom.pauses++;)
    uint16_t st = bt_play_stage_count(p);
    if (p->state == BT_PLAY_UNDER) {   // already owing: the pause is more of the same time
        p->debt += d;
        pay_debt(p);
    } else if (d < 0 && (uint32_t)-d + APT_PART(p) <= BT_STG_N(p) - st) {   // silence ahead of the stage
        p->srd = (uint16_t)(p->srd + (uint16_t)d);
        for (uint16_t i = 0; i < (uint16_t)-d; i++) STG_ZERO(p, p->srd + i);
        stage_fade_in(p, (uint16_t)-d);
    } else if (d < 0) {   // more silence than the stage has room for: owed, as after an underrun
        stage_clear(p);
        p->debt = d - (int32_t)(queued_smp(p) - (uint32_t)p->frames * p->spf);
        p->skip = 0;
        p->cut = false;
        p->state = BT_PLAY_UNDER;
    } else if ((uint32_t)d <= st) {   // inside the stage: the decoder runs on
        p->srd = (uint16_t)(p->srd + (uint16_t)d);
        stage_fade_in(p, 0);
    } else if ((uint32_t)d < queued_smp(p) - (uint32_t)p->frames * p->spf) {   // inside the frame being decoded
        p->skip += (uint32_t)d - st;
        p->srd = p->swr;
        p->fade_in = BT_PLAY_FADE;
        p->fade_pos = 0;
    } else {   // the stage and the frame being decoded go, then whole frames as late ones, then a skip
        p->debt = d - (int32_t)(queued_smp(p) - (uint32_t)p->frames * p->spf);
        stage_clear(p);
        p->skip = 0;
        p->cut = false;
        pay_debt(p);
        if (p->debt < (int32_t)p->spf) {
            p->skip = (uint32_t)p->debt;
            p->debt = 0;
        } else {   // audio the backlog has not brought yet: silence until it lands, as after an underrun
            p->state = BT_PLAY_UNDER;
        }
    }
    bt_play_hold(p);   // the servo keeps its reference and skips the windows the backlog lands in
    HR(int32_t hr_d = hr_q - (int32_t)queued_smp(p);
       if (p->state == BT_PLAY_RUN) hr_removed(hr_d);
       if (hr_d > 0) bt_headroom.pause_smp += (uint32_t)hr_d;)
}

// ---- decode and pull ----

static int16_t sat16(int32_t q31) {
    int32_t v = (q31 >> 15) + 1;   // round to PCM16
    v >>= 1;
    return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

// Out of UNDER or REFILL once the frames allow it; a fade-in follows.
static RADIO_COLD void try_resume(BtPlay *p) {
    uint8_t was = p->state;
    pay_debt(p);
    if (p->state == BT_PLAY_UNDER) {
        if (p->debt > (int32_t)p->depth) {   // the phone is not catching up: start a fresh fill
            p->debt = 0;
            p->state = BT_PLAY_REFILL;
            rebase(p);
        } else if (p->frames && p->debt >= 0 && p->debt < (int32_t)p->spf) {   // below 0 resumes too early
            p->skip = (uint32_t)p->debt;
            p->debt = 0;
            p->state = BT_PLAY_RUN;
            HR(hr_run(false);)
        }
    }
    if (p->state == BT_PLAY_REFILL && bt_play_fill_samples(p) >= p->depth) {
        p->state = BT_PLAY_RUN;
        rebase(p);
        HR(hr_run(true);)
    }
    if (p->state == BT_PLAY_RUN && was != BT_PLAY_RUN) {
        p->fade_in = BT_PLAY_FADE;
        p->fade_pos = 0;
    }
}

// The newest staged samples fade to zero: what follows starts from silence (a gap, a lost or failed frame).
static void fade_tail(BtPlay *p) {
    uint16_t m = bt_play_stage_count(p);
    if (m > BT_PLAY_FADE) m = BT_PLAY_FADE;
    for (uint16_t i = 0; i < m; i++) STG_SCALE(p, p->swr - m + i, (int32_t)(m - i - 1u), (int32_t)m);
}

// SBC: a lost frame's record begins as a frame with no data (sbc_conceal()), so the decoder refuses each
// block and this stages sub samples of silence instead, skipped while a skip is owed. The next frame fades in.
static RADIO_COLD bool sil_block(BtPlay *p) {
    if (p->dec.p || p->dec.block >= p->dec.h.blocks) {   // not a lost frame: ended, as before
        p->cur_busy = false;
        return true;
    }
    uint8_t i = 0;
    if (p->skip && p->srd == p->swr) {   // as decode_block_slow(): swr stays block aligned
        i = (uint8_t)(p->skip < p->sub ? p->skip : p->sub);
        p->skip -= i;
        p->srd = p->swr = (uint16_t)(p->swr + i);
    }
    for (; i < p->sub; i++) {
        if (p->skip) {
            p->skip--;
            continue;
        }
        int16_t *s = BT_STG(p, p->swr++);
        s[0] = s[1] = 0;
    }
    if (++p->dec.block >= p->dec.h.blocks) {
        p->cur_busy = false;
        p->fade_in = BT_PLAY_FADE;   // after a decoder reset
        p->fade_pos = 0;
    }
    return true;
}

// SBC: the record of a lost frame (bt_play_lost()) at the head. The staged tail fades, the synthesis history
// goes, and the frame's blocks play as silence (sil_block()), counted in the fill as a decoded frame's are.
static RADIO_COLD bool sbc_conceal(BtPlay *p, uint16_t n) {
    ring_pop(p, n);
    fade_tail(p);
    sbc_dec_reset(&p->dec);
    if (!p->sub) p->sub = 8u;   // no frame decoded yet: spf is a multiple of 16, so 8 divides it
    p->dec.h.blocks = (uint8_t)(p->spf / p->sub);
    p->cur_busy = p->dec.h.blocks != 0;
    return true;
}

// A block with a skip or fade pending, or one that does not start a stage slot: through Q31.
static bool decode_block_slow(BtPlay *p) {
    int32_t o0[SBC_MAX_SB], o1[SBC_MAX_SB];
    if (!BTP_DEC_BLOCK(sbc_dec_block(&p->dec, o0, o1))) return sil_block(p);
    bool mono = p->dec.h.channels == 1;
    uint8_t i = 0;
    if (p->skip && p->srd == p->swr) {   // empty stage: skip by moving both ends, so swr stays block aligned
        i = (uint8_t)(p->skip < p->sub ? p->skip : p->sub);
        p->skip -= i;
        p->srd = p->swr = (uint16_t)(p->swr + i);
    }
    for (; i < p->sub; i++) {
        if (p->skip) {
            p->skip--;
            continue;
        }
        int32_t a = sat16(o0[i]), b = mono ? a : sat16(o1[i]);
        if (p->fade_in) {
            int32_t g = (int32_t)p->fade_pos + 1;
            a = a * g / (int32_t)BT_PLAY_FADE;
            b = b * g / (int32_t)BT_PLAY_FADE;
            p->fade_pos++;
            p->fade_in--;
        }
        int16_t *s = p->stg[p->swr & (BT_PLAY_STG - 1u)];
        s[0] = (int16_t)a;
        s[1] = (int16_t)b;
        p->swr++;
    }
    if (p->dec.block >= p->dec.h.blocks) p->cur_busy = false;
    return true;
}

// Nothing to skip or fade: the block goes straight into the stage (a whole block never wraps).
static inline bool decode_block_fast(BtPlay *p) {
    if (!BTP_DEC_BLOCK(sbc_dec_block16(&p->dec, p->stg[p->swr & (BT_PLAY_STG - 1u)]))) return sil_block(p);
    p->swr = (uint16_t)(p->swr + p->sub);
    if (p->dec.block >= p->dec.h.blocks) p->cur_busy = false;
    return true;
}

static inline bool block_needs_slow(const BtPlay *p) { return p->skip || p->fade_in || (p->swr & (p->sub - 1u)); }

// Entered whenever a skip is pending (skip >= sub implies skip), so the skip loop lives here too.
static RADIO_COLD bool decode_block_cold(BtPlay *p) {
    // Skipped samples follow an underrun, after which the history starts from silence anyway.
    while (p->skip >= p->sub && sbc_dec_skip_block(&p->dec)) p->skip -= p->sub;
    return block_needs_slow(p) ? decode_block_slow(p) : decode_block_fast(p);
}

#ifdef DSPI_BT_AAC
// ---- AAC: records decoded in place, steps under the slice rule (current_architecture.md "Bluetooth AAC stream") ----

#define AAC_TABLE_CHUNK 1024u     // table bytes copied per step

void bt_aac_setup(BtAac *a, AacDec *d, int16_t (*stg)[2], AacTables *dst, const AacTables *src, uint8_t sfi,
                  uint8_t chans, uint32_t bitrate) {
    memset(a, 0, sizeof *a);
    a->dec = d;
    a->stg = stg;
    a->tsrc = (const uint8_t *)src;
    a->tdst = (uint8_t *)dst;
    a->tlen = sizeof *src;
    aac_dec_init(d, dst, sfi, chans);   // keeps the table pointer; nothing reads the tables before a frame
    aac_latm_init(&a->latm, sfi, chans);
    uint32_t br = bitrate ? bitrate : 256000u, rate = sfi == 3u ? 48000u : 44100u;
    a->nom = (uint16_t)((br / 8u * AAC_FRAME + rate - 1u) / rate);
}

void bt_play_codec(BtPlay *p, BtAac *a, uint8_t *ring, uint32_t len) {
    p->aac = a;
#ifdef DSPI_BT_APTX
    p->apt = NULL;
#endif
    p->ring = ring;
    p->cap = (uint16_t)(len > 0xFFF0u ? 0xFFF0u : len);
    p->head = p->tail = p->used = p->frames = 0;
    p->sp = a ? a->stg : p->stg;
    p->smask = (uint16_t)((a ? BT_PLAY_AAC_STG : BT_PLAY_STG) - 1u);
    p->srd = p->swr = 0;
    p->sub = 0;
    p->cur_busy = false;
    if (!a) sbc_dec_reset(&p->dec);   // an AAC stream's decoder lay over it
}

// The record at head, decoded in place, is done with. The caller has moved the phase on.
static void rec_release(BtPlay *p) {
    uint16_t n = p->aac->rec_n;
    p->head = (uint16_t)(p->head + n + 2u);
    if (p->head == p->cap) p->head = 0;
    p->used = (uint16_t)(p->used - n - 2u);
    if (!p->frames && !ring_held(p)) ring_clear(p);
}

// The ring was emptied under the decoder: nothing of its records is left to release.
static void aac_ring_gone(BtPlay *p) {
    BtAac *a = p->aac;
    a->open = false;
    if (a->phase != BT_AAC_PH_STEP) return;
    PCM_LOST(p);
    a->phase = BT_AAC_PH_IDLE;
    p->cur_busy = false;
    a->left = a->sil = 0;
    aac_dec_reset(a->dec);
}

// The current frame goes, decoded or not, and the overlap with it.
static void aac_frame_drop(BtPlay *p) {
    BtAac *a = p->aac;
    bool held = a->phase == BT_AAC_PH_STEP;
    if (a->phase != BT_AAC_PH_IDLE) PCM_LOST(p);
    a->phase = BT_AAC_PH_IDLE;
    if (held) rec_release(p);
    p->cur_busy = false;
    a->left = a->sil = 0;
    aac_dec_reset(a->dec);
}

// The current frame plays as silence of its own length after the staged tail fades, overlap cleared.
static void aac_silence(BtPlay *p) {
    BtAac *a = p->aac;
    bool held = a->phase == BT_AAC_PH_STEP;
    a->phase = BT_AAC_PH_OUT;
    if (held) rec_release(p);
    a->sil = a->left;
    fade_tail(p);
    aac_dec_reset(a->dec);
    PCM_LOST(p);
}

// A frame that failed plays as a faded gap of its own length, so media time holds.
static RADIO_COLD void aac_bad(BtPlay *p) {
    aac_silence(p);
    p->st.bad++;
}

// A record standing for a lost element (bt_play_lost()) begins as a frame and plays as silence.
static RADIO_COLD bool aac_conceal(BtPlay *p, uint16_t n) {
    BtAac *a = p->aac;
    p->frames--;
    p->cur_busy = true;
    a->left = AAC_FRAME;
    a->rec_n = n;
    a->phase = BT_AAC_PH_STEP;
    aac_silence(p);
    return true;
}

// A record flagged as following a gap: the staged tail fades and the decoder starts clean. Rare, so flash.
static RADIO_COLD void aac_gap(BtPlay *p) {
    fade_tail(p);
    aac_dec_reset(p->aac->dec);
    p->aac->gaps++;
    if (p->st.played) PCM_LOST(p);   // a stream's first element is always flagged, onto a fresh decoder
}

static bool aac_begin(BtPlay *p) {
    BtAac *a = p->aac;
    uint16_t n;
    const uint8_t *f = ring_peek(p, &n);
    if (!f) return false;
    if (p->ring[p->head + 1u] & (REC_LOST >> 8)) return aac_conceal(p, n);
    if (p->ring[p->head + 1u] & (REC_GAP >> 8)) aac_gap(p);   // ring_peek left head on the record
    AacBits b;
    aac_bits_init(&b, p->ring, p->cap, (uint32_t)(f - p->ring), n);
    int r = aac_latm_parse(&a->latm, &b);
    if (r >= 0) r = aac_dec_begin(a->dec, &b);
    p->frames--;
    p->cur_busy = true;
    p->st.played++;
    a->left = AAC_FRAME;
    a->sil = 0;
    a->rec_n = n;
    a->phase = BT_AAC_PH_STEP;
    if (r < 0) aac_bad(p);
    return true;
}

// The first samples after a gap or a start fade in: rare, so flash.
static RADIO_COLD void aac_fade_in(BtPlay *p, int16_t *o, uint32_t k) {
    for (uint32_t i = 0; i < k && p->fade_in; i++, o += 2) {
        int32_t g = (int32_t)p->fade_pos + 1;
        o[0] = (int16_t)(o[0] * g / (int32_t)BT_PLAY_FADE);
        o[1] = (int16_t)(o[1] * g / (int32_t)BT_PLAY_FADE);
        p->fade_pos++;
        p->fade_in--;
    }
}

// Up to k samples of the frame decoded and dropped while a skip is owed (settles and cuts): flash.
static RADIO_COLD uint32_t aac_skip(BtPlay *p, uint32_t k) {
    BtAac *a = p->aac;
    if (k > p->skip) k = p->skip;
    if (a->sil) a->sil = (uint16_t)(a->sil - k);
    else aac_dec_output(a->dec, NULL, (unsigned)k);
    p->skip -= k;
    PCM_LOST(p);
    return k;
}

// One run of the frame into the stage (or discarded while a skip is owed), at most BT_PLAY_AAC_RUN.
static bool aac_out(BtPlay *p) {
    BtAac *a = p->aac;
    uint32_t k = a->left < BT_PLAY_AAC_RUN ? a->left : BT_PLAY_AAC_RUN;
    if (p->skip) {
        k = aac_skip(p, k);
    } else {
        uint32_t w = p->swr & p->smask, room = BT_STG_N(p) - bt_play_stage_count(p);
        if (k > room) k = room;
        if (k > BT_STG_N(p) - w) k = BT_STG_N(p) - w;   // one contiguous run
        if (!k) return false;
        int16_t *o = p->sp[w];
        if (a->sil) {
            memset(o, 0, k * 2u * sizeof *o);
            a->sil = (uint16_t)(a->sil - k);
        } else {
            aac_dec_output(a->dec, o, (unsigned)k);
#if defined(DSPI_RADIO_BENCH)
            if (bt_aac_pcm.on) pcm_hash(o, k);   // before any fade: the decoder's own output
#endif
        }
        if (p->fade_in) aac_fade_in(p, o, k);
        p->swr = (uint16_t)(p->swr + k);
    }
    a->left = (uint16_t)(a->left - k);
    if (!a->left) {
        p->cur_busy = false;
        a->phase = BT_AAC_PH_IDLE;
#if defined(DSPI_RADIO_BENCH)
        pcm_frame_end();
#endif
    }
    return true;
}

// One chunk of the stream start's copy: the code overlay, then the tables (bt_aac_setup() clears tdone).
static RADIO_COLD bool aac_copy(BtAac *a) {
    if (!codec_ovl_ready(CODEC_OVL_AAC)) return codec_ovl_fetch(CODEC_OVL_AAC);
    uint32_t n = a->tlen - a->tdone < AAC_TABLE_CHUNK ? a->tlen - a->tdone : AAC_TABLE_CHUNK;
    memcpy(a->tdst + a->tdone, a->tsrc + a->tdone, n);
    a->tdone += n;
    return true;
}

// One unit: a copy chunk, a frame's LATM parse and begin, one decoder step, or one output run.
// In RAM: from flash it starts each slice cold, +1 % of core 0 and steps past 60 us (bench, 2026-12-11).
static bool RADIO_HOT_RAM(aac_decode_step)(BtPlay *p) {
    BtAac *a = p->aac;
    if (a->tdone < a->tlen) return aac_copy(a);
    if (!p->cur_busy) return aac_begin(p);
    if (a->phase == BT_AAC_PH_STEP) {
        int r = aac_dec_step(a->dec);
        if (r < 0) {
            aac_bad(p);
        } else if (r == 0) {
            a->phase = BT_AAC_PH_OUT;
            rec_release(p);
        }
        return true;
    }
    return aac_out(p);
}

// Room for a record of n bytes at the tail, opened and not yet counted: as ring_put(), without the data.
static bool aac_reserve(BtPlay *p, uint16_t n) {
    BtAac *a = p->aac;
    uint16_t need = (uint16_t)(n + 2u);
    if (!p->used) p->head = p->tail = 0;
    uint16_t used0 = p->used, tail0 = p->tail;
    if (!p->used || p->tail > p->head) {
        if ((uint32_t)p->cap - p->tail < need) {
            uint16_t waste = (uint16_t)(p->cap - p->tail);
            if (p->head < need) return false;
            if (waste >= 2u) p->ring[p->tail] = p->ring[p->tail + 1u] = 0;
            p->used = (uint16_t)(p->used + waste);
            p->tail = 0;
        }
    } else if ((uint32_t)p->head - p->tail < need) {
        return false;
    }
    uint16_t len = (uint16_t)(n | (a->disc ? REC_GAP : 0u));
    a->disc = false;
    p->ring[p->tail] = (uint8_t)len;
    p->ring[p->tail + 1u] = (uint8_t)(len >> 8);
    a->open_at = p->tail;
    p->tail = (uint16_t)(p->tail + need);
    if (p->tail == p->cap) p->tail = 0;
    p->used = (uint16_t)(p->used + need);
    a->open_tail = tail0;
    a->open_used = (uint16_t)(p->used - used0);
    a->open_n = n;
    a->open_have = 0;
    a->open = true;
    return true;
}

// The open record goes as if never reserved; only the head has moved since, so tail and used roll back.
static void aac_abort(BtPlay *p) {
    BtAac *a = p->aac;
    a->open = false;
    a->disc = true;
    p->tail = a->open_tail;
    p->used = (uint16_t)(p->used - a->open_used);
}

void bt_play_push_aac(BtPlay *p, const uint8_t *d, uint16_t n, uint16_t need, uint8_t flags, uint32_t now_us) {
    (void)now_us;
    BtAac *a = p->aac;
    if (!a) return;
    if (flags & BT_PLAY_AAC_LOST) {
        bt_play_lost(p, need);
        return;
    }
    if (a->open && (flags & (BT_PLAY_AAC_BEGIN | BT_PLAY_AAC_ABORT))) aac_abort(p);
    if (flags & (BT_PLAY_AAC_GAP | BT_PLAY_AAC_ABORT)) a->disc = true;
    if (flags & BT_PLAY_AAC_ABORT) return;
    if (p->state == BT_PLAY_IDLE || p->ending) {
        if (a->open) aac_abort(p);
        return;
    }
    if (flags & BT_PLAY_AAC_BEGIN) {
        if (!need || need > BT_PLAY_AAC_MAX) {
            a->disc = true;
            return;
        }
        if (!p->flen) set_levels(p, (uint16_t)(a->nom + 16u), 1);
        HR(bool hr_run_now = p->state == BT_PLAY_RUN;
           if (hr_run_now && bt_headroom.settled) hr_lo(p);)
        p->st.pushed++;
        while (!aac_reserve(p, need)) {   // whole frames go, oldest first, as SBC frames do
            if (!p->frames && a->phase != BT_AAC_PH_STEP) {   // nothing to drop: unreachable while need < cap
                a->open_drops++;
                a->disc = true;
                return;
            }
            if (p->state != BT_PLAY_RUN) stage_clear(p);
            drop_oldest(p);
            p->st.overflow++;
            HR(if (hr_run_now) {
                hr_removed(p->spf);
                bt_headroom.drops += bt_headroom.settled;
            })
            p->win_bad = true;
            if (p->state == BT_PLAY_RUN) p->cut = true;
        }
    }
    if (!a->open) return;   // the rest of an element already dropped
    uint16_t k = (uint16_t)(a->open_n - a->open_have);
    if (n < k) k = n;
    memcpy(p->ring + a->open_at + 2u + a->open_have, d, k);
    a->open_have = (uint16_t)(a->open_have + k);
    if (a->open_have < a->open_n) return;
    a->open = false;
    p->frames++;
    pushed(p);
}
#endif

// Lost frames keep their media time: each is a 1-byte record flagged REC_LOST that plays as a frame of silence,
// so queue depth and the clock estimate do not see the loss. An unsure count re-takes the reference; an
// unknown one also refills from an underrun, as a start would (current_architecture.md "Bluetooth loss concealment").
RADIO_COLD void bt_play_lost(BtPlay *p, uint16_t v) {
    static const uint8_t z = 0;
#ifdef DSPI_BT_AAC
    BtAac *a = p->aac;
    if (a && a->open) aac_abort(p);
    if (a) a->disc = true;
#endif
    if ((p->state != BT_PLAY_RUN && p->state != BT_PLAY_UNDER) || p->ending) return;
    uint16_t k = (uint16_t)(v & ~BT_PLAY_LOST_UNSURE);
    if (v & BT_PLAY_LOST_UNSURE) {
        rebase(p);
        if (!k && p->state == BT_PLAY_UNDER) {
            p->debt = 0;
            p->state = BT_PLAY_REFILL;
#ifdef DSPI_BT_AAC
            if (a) a->restarts += a->restarts < 0xFFFFu;
#endif
        }
    }
    for (; k; k--) {
        while (!ring_put(p, &z, 1)) {   // whole frames go for room, as for a frame that arrived
#ifdef DSPI_BT_AAC
            if (!p->frames && !(a && a->phase == BT_AAC_PH_STEP)) return;
#else
            if (!p->frames) return;
#endif
            drop_oldest(p);
            p->st.overflow++;
            p->win_bad = true;
            if (p->state == BT_PLAY_RUN) p->cut = true;
        }
        p->ring[(p->tail ? p->tail : p->cap) - 2u] |= (uint8_t)(REC_LOST >> 8);
#ifdef DSPI_BT_AAC
        if (a) a->lost += a->lost < 0xFFFFu;
#endif
        HR(bt_headroom.concealed++;)
    }
    pushed(p);
}

#ifdef DSPI_BT_APTX
// ---- aptX HD: six-block records, one decoded a step (current_architecture.md "Bluetooth aptX HD stream") ----

#define APT_GAP 0x40u   // record flag beside the lost-block mask (bits 0 to 5)
#define APT_RAMP_G0 1073742u      // -60 dB in Q30
#define APT_RAMP_K  1074514721u   // 2^30 x 10^(3 / BT_PLAY_APTX_RAMP): -60 dB to 0 dB over the ramp
_Static_assert(BT_PLAY_APTX_RAMP == 9600u, "APT_RAMP_K is computed for this ramp length");

// The hot pull and step (bt_aptx_m33.S) run from a copy on Cortex-M33 builds; other builds keep the C.
#if defined(__ARM_ARCH_8M_MAIN__) && defined(__ARM_FP) && !defined(BT_APTX_C_ONLY)
#define APT_HOT 1
extern const uint8_t bt_aptx_m33[], bt_aptx_m33_pull[], bt_aptx_m33_step[], bt_aptx_m33_end[];
_Static_assert(offsetof(BtPlay, state) == 0 && offsetof(BtPlay, cut) == 2 && offsetof(BtPlay, spf) == 8 &&
               offsetof(BtPlay, ring) == 28 && offsetof(BtPlay, cap) == 32 && offsetof(BtPlay, head) == 34 &&
               offsetof(BtPlay, used) == 38 && offsetof(BtPlay, frames) == 40 && offsetof(BtPlay, cur_busy) == 42 &&
               offsetof(BtPlay, srd) == 44 && offsetof(BtPlay, swr) == 46 && offsetof(BtPlay, skip) == 52 &&
               offsetof(BtPlay, fade_in) == 56 && offsetof(BtPlay, st.played) == 92 &&
               offsetof(BtPlay, st.fill_min) == 124 && offsetof(BtPlay, smask) == 140 && offsetof(BtPlay, apt) == 148 &&
               offsetof(BtAptx, dec) == 0 && offsetof(BtAptx, stg) == 4 && offsetof(BtAptx, slow) == 48 &&
               offsetof(BtAptx, pull_slow) == 52 && offsetof(BtAptx, dl) == 56 && offsetof(BtAptx, dr) == 60 &&
               offsetof(BtAptx, g) == 64 && offsetof(BtAptx, fresh) == 68 && offsetof(BtAptx, hunt) == 69 &&
               offsetof(BtAptx, kept) == 70 && offsetof(BtAptx, hn) == 71 && offsetof(BtAptx, mute) == 72 &&
               offsetof(BtAptx, ramp) == 74 && offsetof(AptxDec, kern) == 3296 && offsetof(AptxDec, bs) == 3165 &&
               BT_PLAY_RUN == 2 &&
               BT_PLAY_APTX_HOLD == 64u && BT_PLAY_FADE == 64u && BT_PLAY_APTX_REC == 37u && BT_PLAY_APTX_BLOCKS == 6u,
               "bt_aptx_m33.S layout");
#else
#define APT_HOT 0
#endif

uint16_t bt_aptx_hot_size(uint16_t *pull_off, uint16_t *step_off) {
#if APT_HOT
    *pull_off = (uint16_t)(bt_aptx_m33_pull - bt_aptx_m33);
    *step_off = (uint16_t)(bt_aptx_m33_step - bt_aptx_m33);
    return (uint16_t)(bt_aptx_m33_end - bt_aptx_m33);
#else
    *pull_off = *step_off = 0;
    return 0;
#endif
}

const void *bt_aptx_hot_src(void) {
#if APT_HOT
    return bt_aptx_m33;
#else
    return NULL;
#endif
}

static bool apt_step_entry(void *p);
static bool apt_step_k(void *p, int32_t k);

void bt_aptx_pull_to(BtAptx *a, int32_t (*pull)(void *p, uint32_t n, int32_t pk, uint32_t t0), float *dl, float *dr,
                     const volatile float *g) {
    a->pull = a->pull_slow = pull;
    a->dl = dl;
    a->dr = dr;
    a->g = g;
}

void bt_aptx_setup(BtAptx *a, AptxDec *d, bool hd, int32_t (*stg)[2], void *code, void *tab, const void *code_src,
                   const void *tab_src, void *hot, const void *hot_src, uint16_t hot_len) {
    unsigned nc, nt;
    memset(a, 0, sizeof *a);
    a->dec = d;
    a->stg = stg;
    aptx_dec_init(d, hd);
    aptx_dec_place_sizes(hd, &nc, &nt);
    a->src[0] = code_src;
    a->src[1] = tab_src;
    a->src[2] = hot_src;
    a->dst[0] = code;
    a->dst[1] = tab;
    a->dst[2] = hot;
    a->len[0] = (uint16_t)nc;
    a->len[1] = (uint16_t)nt;
    a->len[2] = hot_src ? hot_len : 0u;
    a->step = apt_step_entry;
    a->slow = apt_step_k;
    a->fresh = true;   // the phone's encoder state is unknown at a start: it converges muted, as after a loss
}

// One chunk of the kernel, the tables, then the hot code; false once all are in place. Packets and decode
// steps both run it, so the copy is mostly done while the stream fills.
static bool apt_copy(BtAptx *a) {
    uint32_t t = (uint32_t)a->len[0] + a->len[1] + a->len[2];
    if (a->done >= t) return false;
    unsigned i = 0;
    uint32_t off = a->done;
    while (off >= a->len[i]) off -= a->len[i++];
    uint32_t k = a->len[i] - off;
    if (k > BT_PLAY_APTX_CHUNK) k = BT_PLAY_APTX_CHUNK;
    memcpy(a->dst[i] + off, a->src[i] + off, k);
    a->done = (uint16_t)(a->done + k);
    if (a->done == t) {
        aptx_dec_place_use(a->dec, a->dst[0], a->dst[1]);   // its barrier covers the hot code too
        if (a->len[2]) {   // the pull only once its flash fallback and destination are known
            uint16_t po, so;
            bt_aptx_hot_size(&po, &so);
            if (a->pull_slow) a->pull = (int32_t (*)(void *, uint32_t, int32_t, uint32_t))((uintptr_t)a->dst[2] + po + 1u);
            a->step = (bool (*)(void *))((uintptr_t)a->dst[2] + so + 1u);
        }
    }
    return true;
}

void bt_play_codec_aptx(BtPlay *p, BtAptx *a, uint8_t *ring, uint32_t len) {
    bt_play_codec(p, NULL, ring, len);
    p->apt = a;
    p->sp = NULL;
    p->smask = BT_PLAY_APTX_STG - 1u;
}

// Room for one record; whole records go for room, oldest first, as bt_play_push() frames do.
static uint8_t *apt_room(BtPlay *p) {
    uint8_t *q;
    p->st.pushed++;
    while (!(q = ring_room(p, BT_PLAY_APTX_REC))) {
        if (!p->frames) return NULL;   // unreachable: the ring holds hundreds
        if (p->state != BT_PLAY_RUN) stage_clear(p);
        drop_oldest(p);
        p->st.overflow++;
        p->win_bad = true;
        if (p->state == BT_PLAY_RUN) p->cut = true;
    }
    return q;
}

// The gathered record goes in.
static void apt_put(BtPlay *p) {
    BtAptx *a = p->apt;
    a->cn = 0;
    uint8_t *q = apt_room(p);
    if (!q) return;
    memcpy(q, a->rec, BT_PLAY_APTX_REC);
    ring_commit(p, BT_PLAY_APTX_REC);
}

static void apt_begin(BtAptx *a) {
    if (a->cn) return;
    a->rec[0] = a->gap ? APT_GAP : 0u;
    a->gap = false;
}

// k blocks lost (v as bt_play_lost()): the record being gathered ends in silence, whole records follow as
// lost ones, and the next record begins with the rest. A count of 0 is unknown: only the gap is marked.
static RADIO_COLD void apt_lost(BtPlay *p, uint16_t v) {
    BtAptx *a = p->apt;
    uint16_t k = (uint16_t)(v & ~BT_PLAY_LOST_UNSURE);
    bool unknown = !k;
    // Only a sure count keeps the decoder: bt_play_lost() adds no records outside RUN and UNDER.
    a->gap = unknown || (v & BT_PLAY_LOST_UNSURE) || (p->state != BT_PLAY_RUN && p->state != BT_PLAY_UNDER);
    if (a->cn) {   // unknown: the record ends masked anyway, its length is what is known
        uint16_t m = k ? k : (uint16_t)(BT_PLAY_APTX_BLOCKS - a->cn);
        for (; m && a->cn < BT_PLAY_APTX_BLOCKS; m--, k = k ? (uint16_t)(k - 1u) : 0u) a->rec[0] |= (uint8_t)(1u << a->cn++);
        if (a->cn == BT_PLAY_APTX_BLOCKS) apt_put(p);
    }
    uint16_t w = (uint16_t)(k / BT_PLAY_APTX_BLOCKS);
    if (w || unknown) bt_play_lost(p, (uint16_t)(w | (v & BT_PLAY_LOST_UNSURE)));
    else if (v & BT_PLAY_LOST_UNSURE) rebase(p);
    for (k = (uint16_t)(k - w * BT_PLAY_APTX_BLOCKS); k; k--) {
        apt_begin(a);
        a->rec[0] |= (uint8_t)(1u << a->cn++);
    }
    pushed(p);
}

void bt_play_push_aptx(BtPlay *p, const uint8_t *d, uint16_t n, uint16_t lost, uint32_t now_us) {
    (void)now_us;
    BtAptx *a = p->apt;
    if (!a) return;
    if (p->state == BT_PLAY_IDLE || p->ending) {
        a->cn = 0;
        a->gap = true;
        return;
    }
    if (!d) {
        apt_lost(p, lost);
        return;
    }
    apt_copy(a);
    uint32_t bs = a->dec->bs, blocks = n / bs;
    if (!blocks) return;
    uint32_t cnt = (blocks + BT_PLAY_APTX_BLOCKS - 1u) / BT_PLAY_APTX_BLOCKS;
    if (cnt > 255u) cnt = 255u;
    if (!p->flen || cnt * p->spf > p->pkt) set_levels(p, BT_PLAY_APTX_REC, (uint8_t)cnt);
    while (blocks) {
        apt_begin(a);
        uint32_t k = BT_PLAY_APTX_BLOCKS - a->cn;
        if (k > blocks) k = blocks;
        if (k == BT_PLAY_APTX_BLOCKS) {   // a whole record in the packet goes straight to the ring
            uint8_t *q = apt_room(p);
            if (q) {
                q[0] = a->rec[0];
                memcpy(q + 1u, d, BT_PLAY_APTX_BLOCKS * bs);
                ring_commit(p, BT_PLAY_APTX_REC);
            }
        } else {
            memcpy(a->rec + 1u + a->cn * bs, d, k * bs);
            a->cn = (uint8_t)(a->cn + k);
            if (a->cn == BT_PLAY_APTX_BLOCKS) apt_put(p);
        }
        d += k * bs;
        blocks -= k;
    }
    pushed(p);
}

// The ramp after a reset (exponential, a fixed Q30 step a pair), then the start fade, on one pair.
static inline void apt_gain(BtPlay *p, int32_t *l, int32_t *r) {
    BtAptx *a = p->apt;
    if (a->ramp) {
        *l = (int32_t)(((int64_t)*l * a->rg) >> 30);
        *r = (int32_t)(((int64_t)*r * a->rg) >> 30);
        a->rg = (uint32_t)(((uint64_t)a->rg * APT_RAMP_K) >> 30);
        a->ramp--;
    }
    if (p->fade_in) {
        int32_t g = (int32_t)p->fade_pos + 1;
        *l = *l * g / (int32_t)BT_PLAY_FADE;
        *r = *r * g / (int32_t)BT_PLAY_FADE;
        p->fade_pos++;
        p->fade_in--;
    }
}

// A sample pair into the stage; the start fade and the ramp after a reset apply. A skip owed drops the oldest
// staged pair instead, so swr stays block aligned: a misaligned swr sends every record at the stage wrap to flash.
static void apt_out(BtPlay *p, int32_t l, int32_t r) {
    apt_gain(p, &l, &r);
    int32_t *o = BT_STG32(p, p->swr++);
    o[0] = l;
    o[1] = r;
    if (p->skip) {
        p->skip--;
        p->srd++;
    }
}

static void apt_silence(BtPlay *p, uint32_t n) {
    while (n--) apt_out(p, 0, 0);
}

static void apt_ramp(BtAptx *a) {
    a->ramp = BT_PLAY_APTX_RAMP;
    a->rg = APT_RAMP_G0;
}

// The decoder starts over (a gap, an unsure count, a parity failure): the staged tail fades, the next 16
// blocks find the sync index, and the output stays muted, then ramps, while the restarted ADPCM converges.
// Always a decode step of its own: no block is decoded in the step that resets.
static RADIO_COLD void apt_restart(BtPlay *p) {
    BtAptx *a = p->apt;
    if (!a->faded) fade_tail(p);
    aptx_dec_reset(a->dec);
    a->fresh = a->faded = false;
    a->hunt = true;
    a->hn = 0;
    a->hbits = 0;
    a->mute = BT_PLAY_APTX_MUTE;
    a->ramp = 0;
    a->kept = false;
    a->resets += a->resets < 0xFFFFu;
}

// The silence owed to the record so far goes in, before anything else touches the stage.
static void apt_flush(BtPlay *p) {
    BtAptx *a = p->apt;
    apt_silence(p, (uint32_t)a->sil * APTX_PAIRS);
    a->sil = 0;
}

// A block failed parity: the tail before it fades now, it and the left blocks of the record play as
// silence, and the restart is the next step.
static RADIO_COLD void apt_fail(BtPlay *p, uint32_t left) {
    BtAptx *a = p->apt;
    a->parity++;
    apt_flush(p);
    fade_tail(p);
    apt_silence(p, left * APTX_PAIRS);
    a->fresh = a->faded = true;
}

// One block the slow way: the hunt, the mute and the ramp. 1: staged, 0: silence owed (sil), -1: parity failed.
static RADIO_COLD int apt_block(BtPlay *p, const uint8_t *b) {
    BtAptx *a = p->apt;
    int32_t lr[2u * APTX_PAIRS];
    bool ok = aptx_dec_run(a->dec, b, lr, 1u) == 1u;
    if (a->hunt) {
        unsigned h = a->dec->bs >> 1, sh = a->dec->hd ? 3u : 5u;   // each channel's HF LSB (aptx_dec.c sync_bit())
        a->hbits = (uint16_t)(a->hbits >> 1 | (unsigned)(((b[0] ^ b[h]) >> sh) & 1u) << 15);
        if (a->hn < APTX_HUNT_BLOCKS) a->hn++;
        for (unsigned r = 0; a->hn == APTX_HUNT_BLOCKS && r < 8u; r++) {
            if (a->hbits != (uint16_t)(0x0101u << r)) continue;
            a->dec->sync = (uint8_t)((7u - r) & 7u);   // the marker is index 7; this block was (6 - r)
            a->hunt = false;
            a->relocks += a->relocks < 0xFFFFu;
        }
    } else if (!ok) {
        return -1;
    }
    if (a->hunt) {   // muted until the index is found, however long that takes
        a->sil++;
        return 0;
    }
    if (a->mute) {
        if (!--a->mute) apt_ramp(a);
        a->sil++;
        return 0;
    }
    if (a->kept) {
        a->kept = false;
        apt_ramp(a);
    }
    apt_flush(p);
    for (unsigned i = 0; i < APTX_PAIRS; i++) apt_out(p, lr[2u * i], lr[2u * i + 1u]);
    return 1;
}

#define APT_QUIET_BLOCKS 2u   // blocks a step decodes while hunting or muted: the first after a restart runs cold in flash

// A record with anything to handle: lost blocks or the decoder not in its plain run. False: it stopped part-way,
// with nothing of it staged, before a restart, after APT_QUIET_BLOCKS muted blocks or where the mute ended; bi says where.
static RADIO_COLD bool apt_record_slow(BtPlay *p, const uint8_t *f, uint16_t n, bool lost) {
    BtAptx *a = p->apt;
    uint8_t m = lost || n != BT_PLAY_APTX_REC ? 0x3Fu : f[0];
    unsigned did = 0;
    bool staged = false;   // once any of the record is staged it ends in this step: fill counts it whole till then
    for (unsigned i = a->bi; i < BT_PLAY_APTX_BLOCKS; i++) {
        if (m & (1u << i)) {   // counted: the state and index carry over the silence (parity checks the count)
            if (!a->fresh && !a->kept && !a->hunt && !a->mute) {   // muted output has no tail to fade
                staged = staged || a->sil;
                apt_flush(p);
                fade_tail(p);
            }
            if (a->fresh || a->hunt) {
                a->fresh = true;
            } else {
                a->kept = !a->mute;
                a->dec->sync = (uint8_t)((a->dec->sync + 1u) & 7u);
            }
            a->lost_blocks++;
            a->sil++;
            continue;
        }
        if (!staged && (a->fresh || (did >= APT_QUIET_BLOCKS && (a->hunt || a->mute)))) {
            a->bi = (uint8_t)i;
            return false;
        }
        did++;
        if (a->fresh) apt_restart(p);   // unreachable: fresh arises mid-record only while hunting, with nothing staged
        int r = apt_block(p, f + 1u + i * a->dec->bs);
        if (r < 0) {
            apt_fail(p, BT_PLAY_APTX_BLOCKS - i);
            break;
        }
        if (!r && !staged && !a->mute && !a->hunt && i + 1u < BT_PLAY_APTX_BLOCKS) {   // the mute ended: apt_step() goes on
            a->bi = (uint8_t)(i + 1u);
            return false;
        }
        staged = staged || r;
    }
    apt_flush(p);
    a->bi = 0;
    return true;
}

#define APT_HALF 3u   // blocks in the first step of a ramp record

// Blocks i to j of a record into the stage from swr + 4 i, split where the stage wraps: the blocks that passed.
static uint32_t apt_run(BtPlay *p, const uint8_t *f, uint32_t i, uint32_t j) {
    BtAptx *a = p->apt;
    uint32_t w = (p->swr + i * APTX_PAIRS) & p->smask, m = (BT_STG_N(p) - w) / APTX_PAIRS;
    if (m > j - i) m = j - i;
    uint32_t bs = a->dec->bs, k = aptx_dec_run(a->dec, f + 1u + i * bs, a->stg[w], m);
    if (k == m && i + m < j) k += aptx_dec_run(a->dec, f + 1u + (i + m) * bs, a->stg[0], j - i - m);
    return k;
}

// One step: a restart, a muted part of a record, or a record. A plain or ramp-only record runs the kernel straight
// into the stage, split where the stage wraps. k >= 0: the RAM step (bt_aptx_m33.S) ran the plain case and k blocks passed.
static RADIO_COLD bool apt_step(BtPlay *p, int32_t k) {
    BtAptx *a = p->apt;
    if (k < 0) {
        if (apt_copy(a)) return true;
        if (BT_STG_N(p) - bt_play_stage_count(p) < BT_PLAY_APTX_SPF) return false;
        uint16_t n;
        const uint8_t *f = ring_peek(p, &n);
        if (!f) return false;
        bool lost = p->ring[p->head + 1u] & (REC_LOST >> 8);
        if (!lost && n == BT_PLAY_APTX_REC && (f[0] & APT_GAP)) {   // cleared, so the record is not a gap again
            fade_tail(p);
            a->fresh = true;
            *(uint8_t *)(uintptr_t)f &= (uint8_t)~APT_GAP;
        }
        if (a->fresh) {
            apt_restart(p);
            return true;
        }
        if (!a->bi) p->st.played += !lost;
        uint32_t w = p->swr & p->smask, m = (BT_STG_N(p) - w) / APTX_PAIRS;
        bool half = a->bi && !a->hunt && !a->mute;   // its first blocks are decoded past swr, or owed as silence
        if (lost || f[0] || a->hunt || a->mute || (a->bi && !half) || (!half && (p->skip || p->fade_in)) ||
            (m < BT_PLAY_APTX_BLOCKS && (w & (APTX_PAIRS - 1u)))) {
            if (apt_record_slow(p, f, n, lost)) ring_pop(p, n);
            return true;
        }
        // A ramp record costs a plain one and more, and the first is cold: two steps, the first half held past swr
        // till the second. The RAM step refuses the second (the ramp runs); bt_play_pause() keeps silence off it.
        uint32_t i = a->bi, j = !i && (a->kept || a->ramp) ? APT_HALF : BT_PLAY_APTX_BLOCKS;
        uint32_t q = (i - a->sil) * APTX_PAIRS;   // silence still owed (the mute ended part-way) goes first
        for (uint32_t z = q; z < i * APTX_PAIRS; z++) BT_STG32(p, p->swr + z)[0] = BT_STG32(p, p->swr + z)[1] = 0;
        a->sil = 0;
        k = (int32_t)(i + apt_run(p, f, i, j));
        if (k > (int32_t)i && a->kept) {   // the first block decoded after a loss starts the ramp, as apt_block() would
            a->kept = false;
            apt_ramp(a);
        }
        for (; q < (uint32_t)k * APTX_PAIRS && (a->ramp || p->fade_in); q++) {
            int32_t *o = BT_STG32(p, p->swr + q);
            apt_gain(p, &o[0], &o[1]);
        }
        if (k == (int32_t)j && j < BT_PLAY_APTX_BLOCKS) {
            a->bi = (uint8_t)j;
            return true;
        }
        a->bi = 0;
        uint32_t d = (uint32_t)k * APTX_PAIRS;
        p->swr = (uint16_t)(p->swr + d);
        if (d > p->skip) d = p->skip;   // a skip owed drops the oldest staged pairs, as apt_out() does
        p->skip -= d;
        p->srd = (uint16_t)(p->srd + d);
        ring_pop(p, n);
    }
    if (k < (int32_t)BT_PLAY_APTX_BLOCKS) apt_fail(p, BT_PLAY_APTX_BLOCKS - (uint32_t)k);
    return true;
}

static bool apt_step_entry(void *p) { return apt_step(p, -1); }
static bool apt_step_k(void *p, int32_t k) { return apt_step(p, k); }
#endif

// The frame begin and the plain block run from RAM: each decode slice would start cold in flash.
bool RADIO_HOT_RAM(bt_play_decode_step)(BtPlay *p) {
    if (p->state == BT_PLAY_UNDER || p->state == BT_PLAY_REFILL) try_resume(p);
    if (p->state != BT_PLAY_RUN && p->state != BT_PLAY_FILL) return false;   // stale audio would play ahead of the debt
    if (p->cut && (bt_play_stage_count(p) >= BT_PLAY_FADE || (!p->cur_busy && !p->frames))) do_cut(p);
    if (!bt_play_wants_decode(p)) return false;
#ifdef DSPI_BT_AAC
    if (p->aac) return aac_decode_step(p);
#endif
#ifdef DSPI_BT_APTX
    if (p->apt) return p->apt->step(p);
#endif
    if (!p->cur_busy) {   // the header, CRC and allocation are a step of their own
        uint16_t n;
        const uint8_t *f = ring_peek(p, &n);
        if (!f) return false;
        if (p->ring[p->head + 1u] & (REC_LOST >> 8)) return sbc_conceal(p, n);
        // Blocks only follow a begin, and the playout's codec changes only with cur_busy cleared.
        if (!codec_ovl_ready(CODEC_OVL_SBC)) return codec_ovl_fetch(CODEC_OVL_SBC);
        memcpy(p->cur, f, n);
        ring_pop(p, n);
        if (BTP_DEC_BEGIN(sbc_dec_begin(&p->dec, p->cur, n)) < 0) {
            p->st.bad++;
            return true;
        }
        p->cur_busy = true;
        p->sub = p->dec.h.subbands;
        p->st.played++;
        return true;
    }
    return block_needs_slow(p) ? decode_block_cold(p) : decode_block_fast(p);
}

// The lowest fill in frames; f / spf < fill_min exactly when f < fill_min * spf, so most calls skip the divide.
static inline __attribute__((always_inline)) void note_fill_at(BtPlay *p, uint32_t f) {
    if (f < (uint32_t)p->st.fill_min * p->spf) p->st.fill_min = (uint16_t)(f / p->spf);
}


// Takes samples from the stage (decoding only if it runs dry), fading to zero from fade_from on.
static uint32_t play(BtPlay *p, int16_t *l, int16_t *r, uint32_t take, uint32_t fade_from) {
    uint32_t out = 0;
    while (out < take) {
        if (!bt_play_stage_count(p)) {
            if (!bt_play_decode_step(p)) break;
            HR(bt_headroom.pull_steps++;)
            continue;
        }
        int16_t *s = BT_STG(p, p->srd++);
        int32_t a = s[0], b = s[1];
        if (out >= fade_from) {
            int32_t g = (int32_t)(take - out - 1u), d = (int32_t)(take - fade_from);
            a = a * g / d;
            b = b * g / d;
        }
        l[out] = (int16_t)a;
        r[out] = (int16_t)b;
        out++;
    }
    return out;
}

static RADIO_COLD uint32_t pullable_cold(const BtPlay *p, uint32_t n) {
    if (p->state == BT_PLAY_UNDER)   // silence while it is owed; a resume waits for a decode step
        return p->debt < 0 || (uint32_t)p->frames * p->spf <= (uint32_t)p->debt ? n : 0u;
    if (p->state == BT_PLAY_REFILL) return fill_smp(p) >= p->depth ? 0u : n;
    return n;
}

uint32_t RADIO_HOT_RAM(bt_play_pullable)(const BtPlay *p, uint32_t n) {
    if (p->state != BT_PLAY_RUN && p->state != BT_PLAY_FILL) return pullable_cold(p, n);
    if (queued_smp(p) < n + BT_PLAY_FADE) return n;   // an underrun: the little left plays out faded
    uint32_t st = bt_play_stage_count(p);
#ifdef DSPI_BT_APTX
    if (p->apt) st = st > BT_PLAY_APTX_HOLD ? st - BT_PLAY_APTX_HOLD : 0u;
#endif
    return st < n ? st : n;
}

// The tail of a pull that came up short: an underrun (owed silence) when under, then the silence.
static void pull_end(BtPlay *p, int16_t *l, int16_t *r, uint32_t n, uint32_t out, bool under) {
    if (under) {   // underrun (or the end of a suspended stream): owe the silence
        uint32_t cut = queued_smp(p);   // what the fade-out passed over still counts as played
        ring_clear(p);
        stage_clear(p);
        p->skip = 0;
        p->debt = -(int32_t)cut;
        if (!p->ending) p->st.under_events++;
        HR(bt_headroom.unders += !p->ending && bt_headroom.settled;)
        p->state = p->ending ? BT_PLAY_IDLE : BT_PLAY_UNDER;
        p->ending = false;
    }
    uint32_t sil = n - out;
    if (sil) {
        memset(l + out, 0, sil * sizeof *l);
        memset(r + out, 0, sil * sizeof *r);
        if (p->state == BT_PLAY_UNDER) p->debt += (int32_t)sil;
        if (p->state != BT_PLAY_IDLE) p->st.under_samples += sil;
        p->st.silence_samples += sil;
    }
}

void bt_play_pull(BtPlay *p, int16_t *l, int16_t *r, uint32_t n, uint32_t now_us) {
    uint32_t out = 0;
    bool under = false;
    if (p->state == BT_PLAY_FILL) {
        p->state = BT_PLAY_RUN;
        p->win_t = now_us;
        p->win_max = 0;
        p->win_any = false;
        HR(hr_run(true);)
    }
    if (p->state == BT_PLAY_UNDER || p->state == BT_PLAY_REFILL) {
        if (p->ending) bt_play_stop(p);
        else try_resume(p);
    }
    if (p->state == BT_PLAY_RUN && p->cut) do_cut(p);
    if (p->state == BT_PLAY_RUN) {
        uint32_t avail = queued_smp(p);
        uint32_t take = n, fade_from = UINT32_MAX;
        bool starved = avail < n + BT_PLAY_FADE;
        if (starved) {   // what is left plays with a fade-out over its tail
            take = avail < n ? avail : n;
            fade_from = take > BT_PLAY_FADE ? take - BT_PLAY_FADE : 0u;
        }
        out = play(p, l, r, take, fade_from);
        note_fill_at(p, fill_smp(p));
        under = starved || out < n;
    }
    pull_end(p, l, r, n, out, under);
}

// RAM: bt_play_pull()'s plain case when no decode step is needed, which is what a delivery copies.
int32_t RADIO_HOT_RAM(bt_play_take)(BtPlay *p, uint32_t n) {
#ifdef DSPI_BT_APTX
    if (p->apt) return BT_PLAY_TAKE_APTX;
#endif
    if (p->state != BT_PLAY_RUN || p->cut || bt_play_stage_count(p) < n) return -1;
    uint32_t f = fill_smp(p);
    if ((f > p->skip ? f - p->skip : 0u) < n + BT_PLAY_FADE) return -1;   // queued_smp() below the pull and a fade
    uint16_t rd = p->srd;
    p->srd = (uint16_t)(rd + n);
    note_fill_at(p, f - n);   // the stage gave up n, nothing else moved
    return rd;
}

#ifdef DSPI_BT_APTX
// bt_play_pull() over the 24-bit stage: the same states, cut and underrun rules. *held: it stopped at the hold
// with records still queued, its decode steps spent.
static uint32_t play32(BtPlay *p, int32_t *l, int32_t *r, uint32_t take, uint32_t fade_from, uint32_t *steps, bool *held) {
    uint32_t out = 0;
    while (out < take) {
        if (bt_play_stage_count(p) <= BT_PLAY_APTX_HOLD) {
            if (*steps && bt_play_decode_step(p)) {
                --*steps;
                continue;
            }
            if (!*steps && p->frames) {
                *held = true;
                break;
            }
        }
        if (!bt_play_stage_count(p)) break;   // the held samples go once nothing follows them
        int32_t *s = BT_STG32(p, p->srd++);
        int32_t a = s[0], b = s[1];
        if (out >= fade_from) {
            int32_t g = (int32_t)(take - out - 1u), d = (int32_t)(take - fade_from);
            a = a * g / d;
            b = b * g / d;
        }
        l[out] = a;
        r[out] = b;
        out++;
    }
    return out;
}

int32_t bt_play_take32(BtPlay *p, uint32_t n) {
    if (p->state != BT_PLAY_RUN || p->cut || bt_play_stage_count(p) < n + BT_PLAY_APTX_HOLD) return -1;
    uint32_t f = fill_smp(p);
    if ((f > p->skip ? f - p->skip : 0u) < n + BT_PLAY_FADE) return -1;
    uint16_t rd = p->srd;
    p->srd = (uint16_t)(rd + n);
    note_fill_at(p, f - n);
    return rd;
}

void bt_play_pull32(BtPlay *p, int32_t *l, int32_t *r, uint32_t n, uint32_t now_us, uint32_t *steps) {
    uint32_t out = 0;
    bool under = false, held = false;
    if (p->state == BT_PLAY_FILL) {
        p->state = BT_PLAY_RUN;
        p->win_t = now_us;
        p->win_max = 0;
        p->win_any = false;
    }
    if (p->state == BT_PLAY_UNDER || p->state == BT_PLAY_REFILL) {
        if (p->ending) bt_play_stop(p);
        else try_resume(p);
    }
    if (p->state == BT_PLAY_RUN && p->cut) do_cut(p);
    if (p->state == BT_PLAY_RUN) {
        uint32_t avail = queued_smp(p);
        uint32_t take = n, fade_from = UINT32_MAX;
        bool starved = avail < n + BT_PLAY_FADE;
        if (starved) {
            take = avail < n ? avail : n;
            fade_from = take > BT_PLAY_FADE ? take - BT_PLAY_FADE : 0u;
        }
        out = play32(p, l, r, take, fade_from, steps, &held);
        note_fill_at(p, fill_smp(p));
        under = starved || (out < n && !held);
    }
    pull_end(p, NULL, NULL, out, out, under);   // the underrun's bookkeeping; its silence follows at this width
    uint32_t sil = n - out;
    if (sil) {
        memset(l + out, 0, sil * sizeof *l);
        memset(r + out, 0, sil * sizeof *r);
        if (p->state == BT_PLAY_UNDER) p->debt += (int32_t)sil;
        if (held) p->skip += sil;   // played late: as many samples go later, so the timeline and fill hold
        else if (p->state != BT_PLAY_IDLE) p->st.under_samples += sil;
        p->st.silence_samples += sil;
    }
}

int32_t bt_play_copy32_f32(const BtPlay *p, int32_t rd, uint32_t n, float *dl, float *dr, float gl, float gr, int32_t pk) {
    for (uint32_t i = 0, j = (uint32_t)rd & p->smask; i < n; i++, j = (j + 1u) & p->smask) {
        int32_t a = p->apt->stg[j][0], b = p->apt->stg[j][1];
        int32_t pa = (a < 0 ? -(a + 1) : a) >> 8, pb = (b < 0 ? -(b + 1) : b) >> 8;
        if (pa > pk) pk = pa;
        if (pb > pk) pk = pb;
        dl[i] = (float)a * (1.0f / 8388608.0f) * gl;
        dr[i] = (float)b * (1.0f / 8388608.0f) * gr;
    }
    return pk;
}
#endif

// ---- clock estimate ----

bool RADIO_HOT_RAM(bt_play_tick_due)(const BtPlay *p, uint32_t now_us) { return now_us - p->win_t >= WIN_US; }

// An underrun leaves the level where it was, so its window still counts; a trim or refill does not.
bool bt_play_tick(BtPlay *p, uint32_t now_us) {
    if (now_us - p->win_t < WIN_US) return false;
    p->win_t = now_us;
    HR(hr_window(p);)
    bool playing = (p->state == BT_PLAY_RUN || p->state == BT_PLAY_UNDER) && !p->ending;
    bool ok = playing && p->win_any && !p->win_bad;
    float f = ok ? (float)p->win_max * 1000.0f / (float)p->rate : 0.0f;
    p->win_max = 0;
    p->win_any = false;
    p->win_bad = false;
    if (playing) p->st.windows++;
    if (!ok) return false;
    if (p->win_skip) {
        p->win_skip--;
        return false;
    }
    p->st.windows_used++;
    if (p->ref_n < REF_WINS) {   // the level this stream settled at is the one to hold
        p->ref_ms = p->ref_n ? p->ref_ms + (f - p->ref_ms) / (float)(p->ref_n + 1u) : f;
        p->fill_ms = p->ref_ms;
        p->ref_n++;
        return false;
    }
    p->fill_ms += FILL_ALPHA * (f - p->fill_ms);
    play_pi_step(&p->integ, &p->ppm, p->fill_ms - p->ref_ms);
    return true;
}
