/*
 * ap_play.c: see ap_play.h. The stage holds RTP times [rts, wts) at index time mod AP_STG_N, so a
 * gap, a late packet or a resync is arithmetic on two times; frames behind rts are never staged.
 */
#include "ap_play.h"
#include "ap_prof.h"
#include "play_pi.h"
#include "radio_ram.h"

#include <stddef.h>
#include <string.h>

enum { PH_NONE = 0, PH_DEC, PH_GAP, PH_OUT, PH_BEGIN, PH_HIDE };   // BEGIN: a packet in hand; HIDE: one given up
#define STG_MASK  (AP_STG_N - 1u)
#define ZERO_RUN  256u    // silence frames a unit stages
#define OUT_RUN   64u     // decoded frames a unit stages
_Static_assert((AP_STG_N & STG_MASK) == 0 && AP_STG_LOW + AP_FRAMES <= AP_STG_N && AP_GIVEUP < AP_STG_LOW,
               "stage geometry");
_Static_assert(AP_FADE == 64u, "fades shift by 6");

static inline int32_t ahead(uint32_t a, uint32_t b) { return (int32_t)(a - b); }

static bool session(const ApRecv *a) { return a->key_ready && a->alac_ok && a->info.state == AP_ST_RECORD; }

void ap_play_init(ApPlay *p, uint32_t now) {
    memset(p, 0, offsetof(ApPlay, dec));
    p->st.fill_min = 0xFFFFu;
    p->win_t = now;
}

static void to_fade(ApPlay *p) {
    p->state = AP_PL_FADE;
    p->ended = false;
    p->fade_out = AP_FADE;
    p->win_bad = true;
}

// Session and stream changes the receiver made since the last look.
static AP_HOT_FLASH(13) void refresh(ApPlay *p, ApRecv *a) {
    if (!session(a)) {
        // Without a FLUSH before it, a TEARDOWN finds audio staged: that ramps down first.
        if (p->state == AP_PL_RUN && p->primed) {
            to_fade(p);
            p->ended = true;
        } else if (!(p->state == AP_PL_FADE && p->ended)) {
            p->state = AP_PL_IDLE;
        }
        p->phase = PH_NONE;
        return;
    }
    if (p->state == AP_PL_IDLE) {
        if (!a->st.playing) return;
        p->cfg_ok = alac_dec_init(&p->dec, &a->alac, p->u, p->v) == 0;
        p->state = AP_PL_SYNC;
        p->phase = PH_NONE;
    }
    if (p->state == AP_PL_RUN && a->st.playing && p->gen != a->st.gen) to_fade(p);
}

bool RADIO_HOT_RAM(ap_play_locked)(ApPlay *p, ApRecv *a) {
    refresh(p, a);
    return p->state != AP_PL_IDLE;
}

void ap_play_hold(ApPlay *p) {
    if (p->state != AP_PL_IDLE) p->state = AP_PL_HOLD;
}

void ap_play_resync(ApPlay *p) {
    if (p->state != AP_PL_IDLE) p->state = AP_PL_SYNC;
}

// Silence staged from wts towards to, one run, within the stage.
static void stage_zero(ApPlay *p, uint32_t to) {
    uint32_t lim = p->rts + AP_STG_N;
    if (ahead(to, lim) > 0) to = lim;
    int32_t k = ahead(to, p->wts);
    if (k <= 0) return;
    if (k > (int32_t)ZERO_RUN) k = (int32_t)ZERO_RUN;
    for (int32_t i = 0; i < k; i++) {
        int16_t *f = p->stg[(p->wts + (uint32_t)i) & STG_MASK];
        f[0] = f[1] = 0;
    }
    p->wts += (uint32_t)k;
}

// The audio staged last ramps down before a silence; the next audio ramps up.
static void tail_fade(ApPlay *p) {
    uint32_t t = ahead(p->wts - AP_FADE, p->rts) > 0 ? p->wts - AP_FADE : p->rts;
    for (; ahead(p->wts, t) > 0; t++) {
        int16_t *f = p->stg[t & STG_MASK];
        int32_t g = ahead(p->wts, t);
        f[0] = (int16_t)(f[0] * g >> 6);
        f[1] = (int16_t)(f[1] * g >> 6);
    }
    p->fade_in = AP_FADE;
}

static void conceal(ApPlay *p, uint32_t to) {
    tail_fade(p);
    p->zto = to;
    p->phase = PH_GAP;
}

static AP_HOT_FLASH(17) bool out_unit(ApPlay *p) {
    if (ahead(p->pts, p->wts) > 0) {   // the time before this packet is silence
        p->kind = AP_UK_ZERO;
        stage_zero(p, p->pts);
        return true;
    }
    AlacDec *d = &p->dec;
    int32_t behind = ahead(p->wts, p->pts + d->out);
    if (behind > 0) alac_dec_skip(d, (uint32_t)behind);
    uint32_t run = (uint32_t)(d->n - d->out);
    if (run > OUT_RUN) run = OUT_RUN;
    int16_t tmp[OUT_RUN][2];
    alac_dec_output(d, tmp, run);
    for (uint32_t i = 0; i < run; i++) {
        int16_t *f = p->stg[(p->wts + i) & STG_MASK];
        int32_t l = tmp[i][0], r = tmp[i][1];
        if (p->fade_in) {
            int32_t g = (int32_t)(AP_FADE - p->fade_in--);
            l = l * g >> 6;
            r = r * g >> 6;
        }
        f[0] = (int16_t)l;
        f[1] = (int16_t)r;
    }
    p->wts += run;
    if (d->out >= d->n) p->phase = PH_NONE;
    return true;
}

bool RADIO_HOT_RAM(ap_play_wants)(const ApPlay *p, const ApRecv *a) {
    if (p->state != AP_PL_RUN || !session(a)) return false;
    if (a->st.playing && p->gen != a->st.gen) return false;
    int32_t fill = ahead(p->wts, p->rts);
    if (fill >= (int32_t)AP_STG_LOW) return false;
    return p->phase != PH_NONE || !a->st.playing || fill < (int32_t)AP_GIVEUP || ap_recv_ready(a);
}

AP_HOT_FLASH(12) bool ap_play_unit(ApPlay *p, ApRecv *a) {
    refresh(p, a);
    if (!ap_play_wants(p, a)) return false;
    if (ahead(p->wts, p->rts) < 0) p->wts = p->rts;   // the outputs ran past what was staged
    uint16_t flen = a->alac.frame_len;
    switch (p->phase) {
    case PH_DEC: {
        p->kind = AP_UK_DEC;
        AP_PROF_BUCKET(p->dec.phase == 0u ? AP_PROF_RICE : AP_PROF_PRED);   // 0: alac_dec.c P_RICE
        int r = alac_dec_step(&p->dec);
        if (r < 0) {
            p->st.bad++;
            conceal(p, p->pts + flen);
        } else if (r == 0) {
            p->phase = PH_OUT;
        }
        return true;
    }
    case PH_GAP:
        p->kind = AP_UK_ZERO;
        stage_zero(p, p->zto);
        if (ahead(p->zto, p->wts) <= 0) p->phase = PH_NONE;
        return true;
    case PH_OUT:
        p->kind = AP_UK_OUT;
        return out_unit(p);
    case PH_BEGIN:
        p->kind = AP_UK_DEC;
        AP_PROF_BUCKET(AP_PROF_BEGIN);
        if (!p->cfg_ok || alac_dec_begin(&p->dec, p->pkt, p->pkt_n) != 0) {
            p->st.bad++;
            conceal(p, p->pts + flen);
        } else {
            p->phase = PH_DEC;
        }
        return true;
    case PH_HIDE:
        p->kind = AP_UK_ZERO;
        conceal(p, p->zto);
        return true;
    default:
        break;
    }
    if (!a->st.playing) {   // no stream (after a FLUSH): silence keeps the outputs fed
        p->kind = AP_UK_ZERO;
        if (p->fade_in != AP_FADE) tail_fade(p);
        stage_zero(p, p->rts + AP_STG_LOW);
        return true;
    }
    uint32_t ts;
    p->kind = AP_UK_TAKE;
    int n = ap_recv_take(a, p->pkt, AP_PKT_MAX, p->wts, &ts);
    if (n < 0) {
        p->st.late++;
        return true;
    }
    if (n > 0) {   // the decoder starts on it in the next unit
        p->pts = ts;
        p->pkt_n = (uint16_t)n;
        p->phase = PH_BEGIN;
        return true;
    }
    // The packet due next has not come (or not been decrypted): silence for it, once the stage runs low.
    p->kind = AP_UK_GIVEUP;
    ts = ap_recv_next_ts(a);
    ap_recv_giveup(a);
    p->zto = ts + flen;   // its silence is staged from the next unit
    p->phase = PH_HIDE;
    return true;
}

static void sync(ApPlay *p, ApRecv *a, uint32_t now, uint32_t cover_us) {
    p->state = AP_PL_RUN;
    p->win_bad = true;
    if (!a->st.playing) return;   // no timeline: silence until a stream starts
    if (p->gen != a->st.gen) p->phase = PH_NONE;   // a packet in hand from the stream before
    p->gen = a->st.gen;
    p->rts = p->wts = ap_recv_ts_at(a, now + cover_us);
    p->fade_in = AP_FADE;
    p->fell0 = a->st.fell_us;
    p->primed = false;
    p->st.resyncs++;
}

static void note_time(ApPlay *p, ApRecv *a, uint32_t now, uint32_t cover_us) {
    if (p->state != AP_PL_RUN || !a->st.playing || p->gen != a->st.gen) return;
    // Earlier arrivals found while the timeline settles step it back after the sync: the playout stays
    // where it is (more depth), so the servo sees clock only. Steps past the resync bound move it.
    uint32_t lag = a->st.fell_us - p->fell0;
    p->st.lag_us = (uint16_t)(lag > 0xFFFFu ? 0xFFFFu : lag);
    int32_t e = (int32_t)(ap_recv_due_of(a, p->rts) + lag - (now + cover_us));
    if (e > AP_RESYNC_US || e < -AP_RESYNC_US || lag > (uint32_t)AP_RESYNC_US) {
        to_fade(p);
        return;
    }
    p->win_sum += e;
    p->win_n++;
}

// A dry spell before a timed pull put its frames late: the stage gives the time up. Before a pull that
// took its time from the timeline (or outside RUN) nothing was timed, so nothing is owed.
void ap_play_skipped(ApPlay *p, uint32_t frames) {
    if (frames && p->state == AP_PL_RUN && !p->fresh) {
        p->rts += frames;
        p->st.skips += frames;
        p->win_bad = true;
    }
    p->fresh = false;
}

AP_HOT_FLASH(41) void ap_play_pull(ApPlay *p, ApRecv *a, int16_t (*o)[2], uint32_t n, uint32_t now, uint32_t cover_us) {
    uint32_t t0 = a->now_us();
    refresh(p, a);
    p->st.pulls++;
    uint32_t i = 0;
    p->fresh = p->state != AP_PL_RUN;
    if (p->state == AP_PL_SYNC) sync(p, a, now, cover_us);
    note_time(p, a, now, cover_us);
    int32_t fill = ahead(p->wts, p->rts);
    if (fill < 0) fill = 0;
    if (p->state == AP_PL_FADE) {
        for (; i < n && p->fade_out; i++, p->rts++) {
            const int16_t *f = p->stg[p->rts & STG_MASK];
            bool have = p->primed && ahead(p->wts, p->rts) > 0;
            int32_t g = (int32_t)--p->fade_out;
            o[i][0] = have ? (int16_t)(f[0] * g >> 6) : 0;
            o[i][1] = have ? (int16_t)(f[1] * g >> 6) : 0;
        }
        if (!p->fade_out) {
            p->state = p->ended ? AP_PL_IDLE : AP_PL_SYNC;
            p->phase = PH_NONE;
        }
    } else if (p->state == AP_PL_RUN) {
        if (!p->primed && fill >= (int32_t)AP_GIVEUP) {   // staged far enough ahead: the audio fades in
            p->primed = true;
            p->pfade = AP_FADE;
        }
        uint32_t take = 0, fade_from = n;
        if (p->primed) {
            if ((uint32_t)fill < p->st.fill_min) p->st.fill_min = (uint16_t)fill;
            take = n;
            if ((uint32_t)fill < n + AP_FADE) {   // the job fell behind: what is staged plays out faded
                take = (uint32_t)fill < n ? (uint32_t)fill : n;
                fade_from = take > AP_FADE ? take - AP_FADE : 0u;
                p->primed = false;
                p->st.dry++;
            }
        }
        for (; i < take; i++, p->rts++) {
            const int16_t *f = p->stg[p->rts & STG_MASK];
            int32_t l = f[0], r = f[1];
            if (p->pfade) {
                int32_t g = (int32_t)(AP_FADE - p->pfade--);
                l = l * g >> 6;
                r = r * g >> 6;
            }
            if (i >= fade_from) {
                int32_t g = (int32_t)(take - i - 1u) * 64 / (int32_t)(take - fade_from);
                l = l * g >> 6;
                r = r * g >> 6;
            }
            o[i][0] = (int16_t)l;
            o[i][1] = (int16_t)r;
        }
        p->rts += n - take;   // silence for the rest keeps the time
    }
    if (i < n) memset(o + i, 0, (n - i) * sizeof o[0]);
    uint32_t el = a->now_us() - t0;
    if (el > p->st.pull_worst_us) p->st.pull_worst_us = el;
}

AP_HOT_FLASH(42) bool ap_play_tick(ApPlay *p, uint32_t now) {
    if (now - p->win_t < AP_WIN_US) return false;
    p->win_t = now;
    bool ok = p->state == AP_PL_RUN && p->win_n && !p->win_bad;
    int32_t mean = p->win_n ? (int32_t)(p->win_sum / (int64_t)p->win_n) : 0;
    p->win_sum = 0;
    p->win_n = 0;
    p->win_bad = false;
    if (!ok) return false;
    p->st.err_us = mean;
    if (p->st.windows != 0xFFFFu) p->st.windows++;   // saturates for the status
    play_pi_step(&p->integ, &p->ppm, -(float)mean * 0.001f);
    return true;
}
