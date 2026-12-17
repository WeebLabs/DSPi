/*
 * vban_recv.c: see vban_recv.h. Ring positions are stream frames counted from the first stream's first
 * frame (wrapping); a frame at position p sits at ring index p mod n, held when its map bit is set.
 */
#include "vban_recv.h"
#include "play_pi.h"

#include <stddef.h>
#include <string.h>

static const uint32_t k_rates[21] = { 6000, 12000, 24000, 48000, 96000, 192000, 384000, 8000, 16000, 32000,
                                      64000, 128000, 256000, 512000, 11025, 22050, 44100, 88200, 176400,
                                      352800, 705600 };
static const uint8_t k_fmt_bytes[8] = { 1, 2, 3, 4, 4, 8, 0, 0 };
static const uint32_t k_bins_us[VB_GAP_BINS - 1] = { 10000u, 20000u, 50000u, 100000u, 200000u };
_Static_assert(VB_FADE == 64u, "gains are 64ths");

static inline int32_t ahead(uint32_t a, uint32_t b) { return (int32_t)(a - b); }
static inline uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
static inline void inc16(uint16_t *c) { if (*c != 0xFFFFu) (*c)++; }

uint8_t vb_parse(const uint8_t *p, uint32_t len, VbHdr *h) {
    if (len < VB_HDR || memcmp(p, "VBAN", 4) != 0) return VB_H_BAD;
    if (p[4] & 0xE0u) return VB_H_OTHER;   // serial, text or service sub-protocol
    uint8_t ri = p[4] & 0x1Fu, ty = p[7] & 7u;
    h->rate = ri < 21u ? k_rates[ri] : 0u;
    h->spp = (uint16_t)(p[5] + 1u);
    h->ch = (uint8_t)(p[6] + 1u);
    h->fmt = p[7];
    h->name = p + 8;
    h->frame = rd32(p + 24);
    if (p[7] & 0xF0u) return VB_H_FORMAT;   // a codec other than PCM: its length follows no rule here
    if (!h->rate || !k_fmt_bytes[ty] || len != VB_HDR + (uint32_t)h->spp * h->ch * k_fmt_bytes[ty]) return VB_H_BAD;
    if (ty != 1u || h->ch != 2u || (h->rate != 44100u && h->rate != 48000u)) return VB_H_FORMAT;
    return VB_H_OK;
}

bool vb_name_match(const uint8_t got[VB_NAME_LEN], const uint8_t want[VB_NAME_LEN]) {
    if (!want[0]) return false;
    for (unsigned i = 0; i < VB_NAME_LEN; i++) {
        if (got[i] != want[i]) return false;
        if (!got[i]) return true;
    }
    return true;
}

// ---- ring: frame index i in [0, n) is span u below u_frames, else span u2 ----

static inline int16_t *frame_at(const VbRecv *v, uint32_t i) {
    return (int16_t *)(void *)(i < v->u_frames ? v->u + 4u * i : v->u2 + 4u * (i - v->u_frames));
}
static inline uint32_t span_end(const VbRecv *v, uint32_t i) { return i < v->u_frames ? v->u_frames : v->n; }

// Map bits [i, i + len) set or cleared, wrapping at n.
static void map_put(VbRecv *v, uint32_t i, uint32_t len, bool set) {
    while (len) {
        uint32_t b = i & 31u, k = 32u - b;
        if (k > len) k = len;
        if (k > v->n - i) k = v->n - i;
        uint32_t m = (k == 32u ? 0xFFFFFFFFu : ((1u << k) - 1u)) << b;
        if (set) v->map[i >> 5] |= m;
        else v->map[i >> 5] &= ~m;
        len -= k;
        i += k;
        if (i == v->n) i = 0;
    }
}

// Held frames in a row from index i, looking at most len frames.
static uint32_t held_run(const VbRecv *v, uint32_t i, uint32_t len) {
    uint32_t got = 0;
    while (got < len) {
        uint32_t b = i & 31u, k = 32u - b;
        if (k > len - got) k = len - got;
        if (k > v->n - i) k = v->n - i;
        uint32_t m = k == 32u ? 0xFFFFFFFFu : ((1u << k) - 1u);
        uint32_t miss = ~(v->map[i >> 5] >> b) & m;
        if (miss) return got + (uint32_t)__builtin_ctz(miss);
        got += k;
        i += k;
        if (i == v->n) i = 0;
    }
    return got;
}

static inline bool held(const VbRecv *v, uint32_t i) { return (v->map[i >> 5] >> (i & 31u)) & 1u; }

// Ring index of position p, from the reader's: n need not divide 2^32, so never p mod n.
static uint32_t index_of(const VbRecv *v, uint32_t p) {
    int64_t i = ((int64_t)v->ri + ahead(p, v->rd)) % (int64_t)v->n;
    return (uint32_t)(i < 0 ? i + v->n : i);
}

// The reader moves on to position to, forgetting what it passes.
static void advance(VbRecv *v, uint32_t to) {
    uint32_t k = to - v->rd;
    if (k >= v->n) memset(v->map, 0, ((v->n + 31u) / 32u) * 4u);
    else map_put(v, v->ri, k, false);
    v->ri = index_of(v, to);
    v->rd = to;
}

// The reader moves to position to, either way. Behind it nothing is held: its frames were cleared as read.
static void seek(VbRecv *v, uint32_t to) {
    if (ahead(to, v->rd) > 0) advance(v, to);
    v->ri = index_of(v, to);
    v->rd = to;
}

static uint32_t us_to_frames(const VbRecv *v, int64_t us) { return (uint32_t)(int32_t)(us * (int64_t)v->rate / 1000000); }

// ---- receive ----

static void to_fade(VbRecv *v) {
    v->state = VB_PL_FADE;
    v->fade_out = VB_FADE;
    v->win_bad = true;
}

uint16_t vb_max_ms(const VbRecv *v, uint32_t rate) {
    uint32_t n = v->u_frames + v->u2_frames;
    return n > VB_MARGIN && rate ? (uint16_t)((uint64_t)(n - VB_MARGIN) * 1000u / rate) : 0u;
}

void vb_start(VbRecv *v, uint32_t now) {
    memset(&v->live, 0, sizeof *v - offsetof(VbRecv, live));
    v->n = v->u_frames + v->u2_frames;
    memset(v->map, 0, ((v->n + 31u) / 32u) * 4u);
    v->win_t = now;
}

void vb_clear(VbRecv *v) { memset(&v->st, 0, sizeof v->st); }

static void stream_start(VbRecv *v, const NetUdpRx *u, const VbHdr *h, uint32_t now) {
    bool run = v->live && v->state == VB_PL_RUN && v->hear_ok && h->rate == v->rate;
    memcpy(v->hdr, u->data + 4, 4);
    memcpy(v->name, h->name, VB_NAME_LEN);
    v->src = u->src;
    v->sport = u->sport;
    v->spp = h->spp;
    v->rate = h->rate;
    uint32_t ms = v->lat_ms, most = vb_max_ms(v, h->rate);
    v->lat_us = (ms < most ? ms : most) * 1000u;
    v->c0 = v->c_high = h->frame;
    v->seen = 1;
    v->first_us = now;
    v->hold = true;
    inc16(&v->st.streams);
    v->pre = 0;
    v->pend = 0;   // the old stream's tail was its end, not a dropout
    v->pend_u = false;
    // Playing on: the new stream goes where its first packet is heard the target depth from now, never
    // over what is held. Otherwise the ring starts empty at the new stream.
    uint32_t base = v->hi;
    if (run) {
        uint32_t at = v->hear_pos + us_to_frames(v, (int64_t)ahead(now + v->lat_us, v->hear_t)) - h->spp;
        if (ahead(at, base) > 0) base = at;
    } else {
        memset(v->map, 0, ((v->n + 31u) / 32u) * 4u);
        v->rd = base;   // the map is empty: any index serves
        v->hear_ok = false;
        if (v->state != VB_PL_HOLD) v->state = VB_PL_SYNC;
    }
    v->base = v->hi = base;
    v->hi_t = now;
    v->live = true;
    v->win_bad = true;
}

// Arrival statistics of a packet of the locked stream. False: a duplicate, not placed.
static bool arrival(VbRecv *v, uint32_t frame, uint32_t now) {
    if (v->hold && now - v->first_us >= VB_HOLD_US) v->hold = false;
    uint32_t g = now - v->last_us;
    if (!v->hold) {
        if (g > v->st.max_gap_us) v->st.max_gap_us = g;
        unsigned b = 0;
        while (b < VB_GAP_BINS - 1u && g >= k_bins_us[b]) b++;
        inc16(&v->st.hist[b]);
    }
    int32_t dc = ahead(frame, v->c_high);
    if (dc > 0) {
        v->st.lost += (uint32_t)dc - 1u;
        v->seen = dc >= 64 ? 1u : (v->seen << dc) | 1u;
        v->c_high = frame;
        return true;
    }
    uint64_t bit = 1ull << (uint32_t)-dc;
    if (v->seen & bit) {
        v->st.dup++;
        return false;
    }
    v->seen |= bit;
    v->st.reorder++;
    if (v->st.lost) v->st.lost--;
    return true;
}

// Before the stream's first frame the reader plays silence and may move. It takes the earliest arrival
// since the sync as the target depth, the measure the windows hold it to. Returns d after the move.
static int32_t pre_roll(VbRecv *v, int32_t d) {
    int32_t room = ahead(v->base, v->rd), deep = (int32_t)(v->n - VB_MARGIN) - ahead(v->hi, v->rd);
    if (room <= 0) {
        v->pre = 0;
        return d;
    }
    if (v->pre == 2 && d <= (int32_t)v->lat_us) return d;
    v->pre = 2;
    int32_t k = (int32_t)us_to_frames(v, (int64_t)d - (int64_t)v->lat_us);
    if (k > room) k = room;
    if (k < -deep) k = deep > 0 ? -deep : 0;   // deeper only as far as the ring holds
    seek(v, v->rd + (uint32_t)k);
    v->hear_pos += (uint32_t)k;
    return d - (int32_t)((int64_t)k * 1000000 / (int64_t)v->rate);
}

// The packet's frames into the ring at their position; what is already played or past the ring is not.
static void place(VbRecv *v, uint32_t frame, const uint8_t *pcm, uint32_t now) {
    uint32_t spp = v->spp, p = v->base + (uint32_t)(ahead(frame, v->c0) * (int32_t)spp), e = p + spp;
    if (v->state != VB_PL_RUN && v->state != VB_PL_FADE) {   // no reader: the ring keeps the newest target depth
        uint32_t keep = us_to_frames(v, v->lat_us);
        if (ahead(e, v->rd) > (int32_t)keep) advance(v, e - keep);
    }
    // Depth: how long this packet's end waits before it is heard. The deepest of a window is the earliest
    // arrival; late packets count too, so a stream that fell behind the reader for good reads negative.
    if (v->state == VB_PL_RUN && v->hear_ok) {
        int32_t d = ahead(v->hear_t, now) + (int32_t)((int64_t)ahead(e, v->hear_pos) * 1000000 / (int64_t)v->rate);
        if (v->pre) d = pre_roll(v, d);
        if (!v->win_any || d > v->win_max) v->win_max = d;
        v->win_any = true;
    }
    if (ahead(e, v->hi) > 0) {   // late or past the ring too: the stream has reached e
        v->hi = e;
        v->hi_t = now;
    }
    uint32_t skip = 0;
    if (ahead(v->rd, p) > 0) {
        v->st.late++;
        skip = v->rd - p;
        if (skip >= spp) return;
    }
    if (ahead(e, v->rd + v->n) > 0) {   // the resync moves the reader to it
        v->st.overflow++;
        if (v->state == VB_PL_RUN) to_fade(v);
        return;
    }
    uint32_t i = index_of(v, p + skip), left = spp - skip;
    map_put(v, i, left, true);
    pcm += 4u * skip;
    while (left) {
        uint32_t k = span_end(v, i) - i;
        if (k > left) k = left;
        memcpy(frame_at(v, i), pcm, 4u * k);
        pcm += 4u * k;
        left -= k;
        i += k;
        if (i == v->n) i = 0;
    }
}

bool vb_live(VbRecv *v, uint32_t now) {
    if (v->live && now - v->last_us >= VB_TIMEOUT_US) {
        v->live = false;
        v->pend = 0;   // the stream ended: its tail was no dropout
        v->pend_u = false;
        v->state = VB_PL_IDLE;
        v->hear_ok = false;
    }
    return v->live;
}

void vb_udp(VbRecv *v, const NetUdpRx *u, uint32_t now) {
    VbHdr h;
    uint8_t k = vb_parse(u->data, u->len, &h);
    if (k == VB_H_FORMAT) v->st.refused++;
    if (k != VB_H_OK) {
        if (k != VB_H_FORMAT) v->st.bad++;
        return;
    }
    vb_live(v, now);
    if (v->live && (u->src != v->src || u->sport != v->sport || memcmp(h.name, v->name, VB_NAME_LEN) != 0)) {
        v->st.foreign++;
        return;
    }
    v->st.packets++;
    v->st.bytes += u->len;
    int32_t dc = ahead(h.frame, v->c_high);
    // A changed format, or a counter that jumps back past the reorder window or ahead past the ring, is a
    // new stream (a sender restart).
    bool fresh = !v->live || memcmp(v->hdr, u->data + 4, 4) != 0 || dc <= -(int32_t)VB_REORDER ||
                 (dc > 0 && (uint32_t)dc > v->n / v->spp);
    if (fresh) stream_start(v, u, &h, now);
    else if (!arrival(v, h.frame, now)) return;
    else if (v->pend || v->pend_u) {   // the stream went on: the silence before this packet was a dropout
        v->st.underruns += v->pend_u;
        v->st.silent += v->pend;
        v->pend = 0;
        v->pend_u = false;
    }
    v->last_us = now;
    place(v, h.frame, u->data + VB_HDR, now);
}

// ---- playout ----

void vb_hold(VbRecv *v) {
    if (v->state != VB_PL_IDLE) v->state = VB_PL_HOLD;
}

void vb_resync(VbRecv *v) {
    if (v->state != VB_PL_IDLE) v->state = VB_PL_SYNC;
}

// The reader goes where the newest frame is heard the target depth after it arrived. A single arrival
// may be late: pre_roll() corrects the depth while the reader is short of the stream's first frame.
static void sync(VbRecv *v, uint32_t now, uint32_t cover_us) {
    int64_t us = (int64_t)ahead(v->hi_t, now + cover_us) + v->lat_us;
    seek(v, v->hi - us_to_frames(v, us));
    v->pre = ahead(v->base, v->rd) > 0 ? 1u : 0u;
    v->state = VB_PL_RUN;
    v->g = 0;
    v->was_have = false;
    v->win_bad = true;
    v->st.resyncs++;
}

static inline void step(VbRecv *v, uint32_t k) {
    v->rd += k;
    v->ri += k;
    if (v->ri >= v->n) v->ri -= v->n;
}

// k held frames out from the reader. gap: frames from the first to the next one not held, or 0 for none
// in sight; the gain ramps down to reach 0 at it, and up by a 64th a frame after a silence. Frames at
// full gain short of the ramp-down are copied whole; the loop does every ramp frame.
static void out_run(VbRecv *v, int16_t (*o)[2], uint32_t k, uint32_t gap) {
    map_put(v, v->ri, k, false);
    uint32_t j = 0, g = v->g, full = gap ? (gap > VB_FADE ? gap - VB_FADE : 0u) : k;
    while (j < k) {
        uint32_t i = v->ri, c = span_end(v, i) - i, x = 0;
        if (c > k - j) c = k - j;
        const int16_t *f = frame_at(v, i);
        if (g == VB_FADE && j < full) {
            x = full - j < c ? full - j : c;
            memcpy(o + j, f, 4u * x);
            j += x;
        } else {
            for (; x < c && !(g == VB_FADE && j < full); x++, j++, f += 2) {
                if (g < VB_FADE) g++;
                if (gap && gap - j - 1u < g) g = gap - j - 1u;
                int32_t l = f[0], r = f[1];
                if (g < VB_FADE) {
                    l = l * (int32_t)g >> 6;
                    r = r * (int32_t)g >> 6;
                }
                o[j][0] = (int16_t)l;
                o[j][1] = (int16_t)r;
            }
        }
        step(v, x);
    }
    v->g = (uint8_t)g;
    if (k) v->was_have = true;
}

static void run_pull(VbRecv *v, int16_t (*o)[2], uint32_t n) {
    uint32_t k = 0;
    while (k < n) {
        uint32_t look = n - k + VB_FADE, d = held_run(v, v->ri, look), r = d < n - k ? d : n - k;
        out_run(v, o + k, r, d < look ? d : 0u);
        k += r;
        if (k == n) break;
        // Not held: never came, or came too late. Before the stream's first frame it is the pre-roll. Past
        // the newest frame the stream reached it is pending: the stream may have ended (vb_udp() and
        // vb_live() settle it).
        o[k][0] = o[k][1] = 0;
        if (ahead(v->rd, v->hi) >= 0) {
            v->pend_u |= v->was_have;
            v->pend++;
        } else if (ahead(v->rd, v->base) >= 0) {
            v->st.underruns += v->was_have;
            v->st.silent++;
        }
        v->was_have = false;
        v->g = 0;
        v->win_bad = true;
        step(v, 1);
        k++;
    }
}

void vb_pull(VbRecv *v, int16_t (*o)[2], uint32_t n, uint32_t now, uint32_t cover_us) {
    uint32_t i = 0;
    v->fresh = v->state != VB_PL_RUN;
    if (v->state == VB_PL_SYNC && v->live) sync(v, now, cover_us);
    if (v->state == VB_PL_FADE) {
        for (; i < n && v->fade_out; i++) {
            uint32_t g = --v->fade_out;
            if (g > v->g) g = v->g;
            const int16_t *f = frame_at(v, v->ri);
            bool h = held(v, v->ri);
            o[i][0] = h ? (int16_t)(f[0] * (int32_t)g >> 6) : 0;
            o[i][1] = h ? (int16_t)(f[1] * (int32_t)g >> 6) : 0;
            map_put(v, v->ri, 1, false);
            step(v, 1);
        }
        if (!v->fade_out) v->state = VB_PL_SYNC;
    } else if (v->state == VB_PL_RUN) {
        run_pull(v, o, n);
        i = n;
    }
    if (i < n) memset(o + i, 0, (n - i) * sizeof o[0]);
    v->hear_ok = v->state == VB_PL_RUN;
    if (v->hear_ok) {
        v->hear_t = now + cover_us + (uint32_t)((uint64_t)n * 1000000u / v->rate);
        v->hear_pos = v->rd;
    }
}

// A dry spell before a timed pull put its frames late: the reader gives the time up. Before a pull that
// took its place from the stream (or outside RUN) nothing was timed, so nothing is owed.
void vb_skipped(VbRecv *v, uint32_t frames) {
    if (frames && v->state == VB_PL_RUN && !v->fresh) {
        advance(v, v->rd + frames);
        v->st.skips += frames;
        v->win_bad = true;
        v->hear_pos += frames;
    }
    v->fresh = false;
}

bool vb_tick(VbRecv *v, uint32_t now) {
    if (now - v->win_t < VB_WIN_US) return false;
    v->win_t = now;
    bool any = v->win_any, ok = any && !v->win_bad;
    int32_t e = v->win_max - (int32_t)v->lat_us;
    v->win_any = false;
    v->win_bad = false;
    if (v->state != VB_PL_RUN || !any) return false;
    if (e > VB_RESYNC_US || e < -VB_RESYNC_US) {
        to_fade(v);
        return false;
    }
    if (!ok) return false;
    v->err_us = e;
    if (v->st.windows != 0xFFFFu) v->st.windows++;
    play_pi_step(&v->integ, &v->ppm, (float)e * 0.001f);
    return true;
}

uint32_t vb_fill(const VbRecv *v) {
    int32_t f = ahead(v->hi, v->rd);
    return v->live && f > 0 ? (uint32_t)f : 0u;
}
