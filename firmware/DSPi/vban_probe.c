/*
 * vban_probe.c: bench-only VBAN arrival probe (DSPI_VBAN_PROBE). Measurement only: nothing here
 * touches the audio path. Design: "VBAN arrival probe (bench)" in current_architecture.md.
 */
#include "vban_probe.h"
#include "wireless.h"

#include "hardware/timer.h"
#include <stddef.h>
#include <string.h>

#define VBAN_HDR        28u
#define DEPTHS          7u
#define GAP_BINS        64u
#define LATE_BINS       64u
#define WORST_N         20u
#if PICO_RP2350
#define LOG_N           2048u
#else
#define LOG_N           512u
#endif
#define STREAM_WIN_MIN  50u     // packets in a 1 s window for it to count as streaming

static const uint32_t k_rates[21] = { 6000, 12000, 24000, 48000, 96000, 192000, 384000, 8000, 16000, 32000,
                                      64000, 128000, 256000, 512000, 11025, 22050, 44100, 88200, 176400,
                                      352800, 705600 };
static const uint8_t k_fmt_bytes[8] = { 1, 2, 3, 4, 4, 8, 0, 0 };
static const uint16_t k_depth_ms[DEPTHS] = { 20, 30, 50, 80, 100, 150, 200 };

typedef struct { uint32_t gap_us, t_ms, frame; } WorstGap;
typedef struct { uint32_t frame, t_us; } LogRec;

static struct {
    bool     live;
    uint8_t  hdr[4];            // rate byte, samples - 1, channels - 1, format byte of the timeline
    char     name[16];
    uint32_t rate, src;
    uint16_t sport, len;
    uint64_t t_first, t_last, floor_t;
    int64_t  floor_us;          // lower envelope of arrival minus media time
    uint32_t c_first, c_high;
    uint64_t seen;              // bit k: frame c_high - k arrived
    uint32_t pkts, bytes, bad, other, lost, reorder, dup, stale, starts;
    uint32_t gap_max_us, gap_max_frame, gap_max_t_ms, late_max_us;
    uint32_t gap_hist[GAP_BINS], late_hist[LATE_BINS];
    uint32_t miss[DEPTHS], events[DEPTHS];
    uint8_t  prev_miss;         // bit d: the previous frame missed at depth d
    WorstGap worst[WORST_N];
    uint32_t win_stream, win_idle, q8_stream_sum, q8_idle_sum, passes_stream, passes_idle;
    uint16_t q8_stream_max, q8_now;
    uint32_t win_pkts0, win_passes0;
    uint32_t hook_us_sum, hook_us_max;
    uint32_t log_w;
    LogRec   log[LOG_N];
} s_vp;

// Witness log and drop counters: kept across DIAG.VBAN_PROBE clears, so a run reads them as deltas.
#if PICO_RP2350
#define RLOG_N 512u
#else
#define RLOG_N 64u
#endif
typedef struct { uint32_t t_us; uint16_t kind, a; uint32_t b; } RadioRec;
static struct {
    uint32_t w;
    RadioRec rec[RLOG_N];
    uint32_t drops[VP_DROP_N];
    uint32_t seq_frames, seq_gaps, seq_gap_events, flow_on, flow_off, events, tx;
    uint8_t  flow;
    bool     seq_seen;
} s_rl;

// Knob: op 1 ioctl GET, 2 ioctl SET, 3 iovar GET, 4 iovar SET, 5 iovar GET with a buffer past radio_pkt.
// state 0 idle, 1 asked, 2 out, 3 done.
#define KNOB_NAME 24u
#define KNOB_VAL  32u
static struct {
    uint8_t  state, op, vlen;
    uint16_t resp_len, got;
    uint32_t cmd;
    char     name[KNOB_NAME + 1];
    uint8_t  val[KNOB_VAL];
    int32_t  r, status;
    uint32_t t_done;
    _Alignas(4) uint8_t resp[RADIO_F2_MAX];
} s_kn;

static NetUdpFn s_prev_udp;
static void    *s_prev_ctx;

static bool small_udp(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    (void)ctx;
    if (vban_probe_udp(u)) return true;
    return s_prev_udp ? s_prev_udp(s_prev_ctx, n, s, u) : false;
}

void vban_probe_init(NetIf *n) {
    s_prev_udp = n->on_udp;
    s_prev_ctx = n->udp_ctx;
    n->on_udp = small_udp;
    n->udp_ctx = NULL;
    vban_probe_clear();
}

void vban_probe_clear(void) {
    memset(&s_vp, 0, sizeof s_vp);
    s_vp.win_passes0 = wireless_passes;
    s_vp.win_pkts0 = UINT32_MAX;   // the window open at the clear is partial: neither kind
}

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void stream_start(const NetUdpRx *u, uint32_t c, uint64_t t) {
    const uint8_t *p = u->data;
    memcpy(s_vp.hdr, p + 4, 4);
    memcpy(s_vp.name, p + 8, 16);
    s_vp.rate = k_rates[p[4] & 0x1Fu];
    s_vp.src = u->src;
    s_vp.sport = u->sport;
    s_vp.t_first = s_vp.t_last = s_vp.floor_t = t;
    s_vp.floor_us = 0;
    s_vp.c_first = s_vp.c_high = c;
    s_vp.seen = 1;
    s_vp.prev_miss = 0;
    s_vp.live = true;
    s_vp.starts++;
}

// Misses k frames at every depth: frames that never arrived.
static void miss_all(uint32_t k) {
    for (unsigned d = 0; d < DEPTHS; d++) {
        if (!(s_vp.prev_miss & (1u << d))) s_vp.events[d]++;
        s_vp.miss[d] += k;
    }
    s_vp.prev_miss = (uint8_t)((1u << DEPTHS) - 1u);
}

static void judge(uint32_t late_us) {
    for (unsigned d = 0; d < DEPTHS; d++) {
        bool m = late_us > (uint32_t)k_depth_ms[d] * 1000u;
        if (m) {
            if (!(s_vp.prev_miss & (1u << d))) s_vp.events[d]++;
            s_vp.miss[d]++;
            s_vp.prev_miss |= (uint8_t)(1u << d);
        } else {
            s_vp.prev_miss &= (uint8_t)~(1u << d);
        }
    }
}

static void worst_put(uint32_t gap, uint32_t t_ms, uint32_t frame) {
    unsigned lo = 0;
    for (unsigned i = 1; i < WORST_N; i++)
        if (s_vp.worst[i].gap_us < s_vp.worst[lo].gap_us) lo = i;
    if (gap > s_vp.worst[lo].gap_us) s_vp.worst[lo] = (WorstGap){ gap, t_ms, frame };
}

static void arrival(const NetUdpRx *u, uint32_t c, uint64_t t) {
    const uint8_t *p = u->data;
    bool fresh = !s_vp.live || memcmp(s_vp.hdr, p + 4, 4) != 0 || u->src != s_vp.src || u->sport != s_vp.sport;
    // A sender restart shows as its counter jumping back past the reorder window or far ahead.
    if (!fresh && (int32_t)(c - s_vp.c_high) < -64) fresh = true;
    if (!fresh && c - s_vp.c_high > 100000u && (int32_t)(c - s_vp.c_high) > 0) fresh = true;
    if (fresh) {
        stream_start(u, c, t);
        s_vp.log[s_vp.log_w % LOG_N] = (LogRec){ c, (uint32_t)t };
        s_vp.log_w++;
        return;
    }
    uint32_t gap = (uint32_t)(t - s_vp.t_last);
    s_vp.t_last = t;
    uint32_t g_ms = gap / 1000u;
    s_vp.gap_hist[g_ms < 48u ? g_ms : g_ms < 288u ? 48u + (g_ms - 48u) / 16u : GAP_BINS - 1u]++;
    uint32_t t_ms = (uint32_t)((t - s_vp.t_first) / 1000u);
    if (gap > s_vp.gap_max_us) {
        s_vp.gap_max_us = gap;
        s_vp.gap_max_frame = c;
        s_vp.gap_max_t_ms = t_ms;
    }
    worst_put(gap, t_ms, c);
    s_vp.log[s_vp.log_w % LOG_N] = (LogRec){ c, (uint32_t)t };
    s_vp.log_w++;

    // Lateness against the arrival floor: it falls to any earlier arrival and rises at most 200 ppm.
    uint32_t spp = (uint32_t)s_vp.hdr[1] + 1u;
    int64_t media = (int64_t)((uint64_t)(c - s_vp.c_first) * spp * 1000000u / s_vp.rate);
    int64_t x = (int64_t)(t - s_vp.t_first) - media;
    int64_t up = s_vp.floor_us + (int64_t)((t - s_vp.floor_t) / 5000u);
    s_vp.floor_us = x < up ? x : up;
    s_vp.floor_t = t;
    uint32_t late = (uint32_t)(x - s_vp.floor_us);
    if (late > s_vp.late_max_us) s_vp.late_max_us = late;
    uint32_t l4 = late / 4000u;
    s_vp.late_hist[l4 < LATE_BINS ? l4 : LATE_BINS - 1u]++;

    int32_t ahead = (int32_t)(c - s_vp.c_high);
    if (ahead > 0) {
        if (ahead > 1) {
            s_vp.lost += (uint32_t)ahead - 1u;
            miss_all((uint32_t)ahead - 1u);
        }
        s_vp.seen = ahead >= 64 ? 1u : (s_vp.seen << ahead) | 1u;
        s_vp.c_high = c;
        judge(late);
    } else if ((uint32_t)-ahead >= 64u) {
        s_vp.stale++;
    } else if (s_vp.seen & (1ull << -ahead)) {
        s_vp.dup++;
    } else {
        // Counted lost when the gap opened; at depths it now meets, one miss is taken back.
        s_vp.seen |= 1ull << -ahead;
        s_vp.reorder++;
        s_vp.lost--;
        for (unsigned d = 0; d < DEPTHS; d++)
            if (late <= (uint32_t)k_depth_ms[d] * 1000u && s_vp.miss[d]) s_vp.miss[d]--;
    }
}

bool vban_probe_udp(const NetUdpRx *u) {
    if (u->dport != VBAN_PROBE_PORT) return false;
    uint32_t t0 = time_us_32();
    uint64_t t = time_us_64();
    const uint8_t *p = u->data;
    if (u->len < VBAN_HDR || memcmp(p, "VBAN", 4) != 0) {
        s_vp.bad++;
    } else if ((p[4] & 0xE0u) != 0 || (p[4] & 0x1Fu) >= 21u || (p[7] & 0xF0u) != 0 || !k_fmt_bytes[p[7] & 7u] ||
               u->len != VBAN_HDR + ((uint32_t)p[5] + 1u) * ((uint32_t)p[6] + 1u) * k_fmt_bytes[p[7] & 7u]) {
        s_vp.other++;   // not PCM audio, or the length disagrees with the header
    } else {
        s_vp.pkts++;
        s_vp.bytes += u->len;
        s_vp.len = u->len;
        arrival(u, rd32(p + 24), t);
    }
    uint32_t dt = time_us_32() - t0;
    s_vp.hook_us_sum += dt;
    if (dt > s_vp.hook_us_max) s_vp.hook_us_max = dt;
    return true;
}

void vban_probe_window(uint16_t cpu_q8, uint32_t passes) {
    bool partial = s_vp.win_pkts0 == UINT32_MAX;
    uint32_t n = s_vp.pkts - s_vp.win_pkts0, dp = passes - s_vp.win_passes0;
    s_vp.win_pkts0 = s_vp.pkts;
    s_vp.win_passes0 = passes;
    s_vp.q8_now = cpu_q8;
    if (!partial && n >= STREAM_WIN_MIN) {
        s_vp.win_stream++;
        s_vp.q8_stream_sum += cpu_q8;
        s_vp.passes_stream += dp;
        if (cpu_q8 > s_vp.q8_stream_max) s_vp.q8_stream_max = cpu_q8;
    } else if (!partial && n == 0) {
        s_vp.win_idle++;
        s_vp.q8_idle_sum += cpu_q8;
        s_vp.passes_idle += dp;
    }
}

static void put32(uint8_t *o, unsigned at, uint32_t v) {
    o[at] = (uint8_t)v;
    o[at + 1] = (uint8_t)(v >> 8);
    o[at + 2] = (uint8_t)(v >> 16);
    o[at + 3] = (uint8_t)(v >> 24);
}
static void put16(uint8_t *o, unsigned at, uint16_t v) {
    o[at] = (uint8_t)v;
    o[at + 1] = (uint8_t)(v >> 8);
}

bool vban_probe_get(uint8_t *o, uint16_t page) {
    memset(o, 0, VBAN_PROBE_REPLY);
    switch (page) {
    case 0: {
        const uint32_t a[17] = { s_vp.pkts, s_vp.bytes, s_vp.bad, s_vp.other, s_vp.lost, s_vp.reorder, s_vp.dup,
                                 s_vp.stale, s_vp.starts, s_vp.c_first, s_vp.c_high, s_vp.gap_max_us,
                                 s_vp.gap_max_frame, s_vp.late_max_us, (uint32_t)(int32_t)s_vp.floor_us,
                                 (uint32_t)((s_vp.t_last - s_vp.t_first) / 1000u), s_vp.rate };
        for (unsigned i = 0; i < 17; i++) put32(o, 4u * i, a[i]);
        memcpy(o + 68, s_vp.hdr, 4);
        put32(o, 72, s_vp.src);
        put16(o, 76, s_vp.sport);
        put16(o, 78, s_vp.len);
        memcpy(o + 80, s_vp.name, 16);
        for (unsigned d = 0; d < DEPTHS; d++) {
            put16(o, 96u + 2u * d, k_depth_ms[d]);
            put32(o, 112u + 4u * d, s_vp.miss[d]);
            put32(o, 140u + 4u * d, s_vp.events[d]);
        }
        const uint32_t b[6] = { s_vp.win_stream, s_vp.win_idle, s_vp.q8_stream_sum, s_vp.q8_idle_sum,
                                s_vp.passes_stream, s_vp.passes_idle };
        for (unsigned i = 0; i < 6; i++) put32(o, 168u + 4u * i, b[i]);
        put16(o, 192, s_vp.q8_stream_max);
        put16(o, 194, s_vp.q8_now);
        const uint32_t c[7] = { s_vp.hook_us_sum, s_vp.hook_us_max, s_vp.log_w, LOG_N, time_us_32(),
                                wireless_passes, s_vp.gap_max_t_ms };
        for (unsigned i = 0; i < 7; i++) put32(o, 196u + 4u * i, c[i]);
        put32(o, 224, (uint32_t)s_vp.t_first);
        o[228] = s_vp.live;
        return true;
    }
    case 1:
        for (unsigned i = 0; i < GAP_BINS; i++) put32(o, 4u * i, s_vp.gap_hist[i]);
        return true;
    case 2:
        for (unsigned i = 0; i < LATE_BINS; i++) put32(o, 4u * i, s_vp.late_hist[i]);
        return true;
    case 3:
        put32(o, 0, WORST_N);
        for (unsigned i = 0; i < WORST_N; i++) {
            put32(o, 4u + 12u * i, s_vp.worst[i].gap_us);
            put32(o, 8u + 12u * i, s_vp.worst[i].t_ms);
            put32(o, 12u + 12u * i, s_vp.worst[i].frame);
        }
        return true;
    case 4: {
        for (unsigned i = 0; i < VP_DROP_N; i++) put32(o, 4u * i, s_rl.drops[i]);
        const uint32_t a[9] = { s_rl.seq_frames, s_rl.seq_gaps, s_rl.seq_gap_events, s_rl.flow_on, s_rl.flow_off,
                                s_rl.events, s_rl.tx, s_rl.w, RLOG_N };
        for (unsigned i = 0; i < 9; i++) put32(o, 64u + 4u * i, a[i]);
        return true;
    }
    default:
        return false;
    }
}

// Reply: u32 records written, index of the first returned, u16 count, capacity; then count x (frame, us).
void vban_probe_log(uint8_t *o, uint16_t lo16) {
    enum { MAX_RECS = (VBAN_PROBE_REPLY - 12u) / 8u };
    memset(o, 0, VBAN_PROBE_REPLY);
    uint32_t w = s_vp.log_w;
    uint32_t start = w - (uint16_t)((uint16_t)w - lo16);
    if (w - start > LOG_N) start = w - LOG_N;
    uint32_t n = w - start;
    if (n > MAX_RECS) n = MAX_RECS;
    put32(o, 0, w);
    put32(o, 4, start);
    put16(o, 8, (uint16_t)n);
    put16(o, 10, (uint16_t)LOG_N);
    for (uint32_t i = 0; i < n; i++) {
        const LogRec *r = &s_vp.log[(start + i) % LOG_N];
        put32(o, 12u + 8u * i, r->frame);
        put32(o, 16u + 8u * i, r->t_us);
    }
}

// ---- Radio witness log, drop counters and the ioctl knob ----

void vban_probe_note(uint8_t kind, uint16_t a, uint32_t b) {
    s_rl.rec[s_rl.w % RLOG_N] = (RadioRec){ time_us_32(), kind, a, b };
    s_rl.w++;
}

void vban_probe_drop(uint8_t why, uint16_t len) {
    if (why >= VP_DROP_N) return;
    s_rl.drops[why]++;
    vban_probe_note(VP_EV_DROP, why, len);
}

void vban_probe_rx_seq(uint8_t prev, uint8_t seq, uint8_t flow) {
    s_rl.seq_frames++;
    if (s_rl.seq_seen && seq != (uint8_t)(prev + 1u)) {
        s_rl.seq_gaps += (uint8_t)(seq - prev - 1u);
        s_rl.seq_gap_events++;
        vban_probe_note(VP_EV_SEQ, prev, seq);
    }
    s_rl.seq_seen = true;
    if (flow != s_rl.flow) {
        if (flow) s_rl.flow_on++;
        else s_rl.flow_off++;
        s_rl.flow = flow;
        vban_probe_note(VP_EV_FLOW, flow, 0);
    }
}

void vban_probe_event(const RadioEvent *ev) {
    s_rl.events++;
    vban_probe_note(VP_EV_CHIP, (uint16_t)ev->type, (ev->status << 16) | (ev->reason & 0xFFFFu));
}

void vban_probe_big_drop(const uint8_t *eth, uint16_t len) {
    if (len < 42u || eth[12] != 0x08u || eth[13] != 0x00u) return;
    const uint8_t *ip = eth + 14;
    uint16_t ihl = (uint16_t)((ip[0] & 0x0Fu) * 4u);
    if (ip[9] != 17u || 14u + ihl + 4u > len) return;
    if ((uint16_t)((ip[ihl + 2] << 8) | ip[ihl + 3]) != VBAN_PROBE_PORT) return;
    s_rl.drops[VP_DROP_BIG_UDP]++;
    vban_probe_note(VP_EV_DROP, VP_DROP_BIG_UDP, (uint32_t)len << 16 | (uint32_t)((ip[2] << 8) | ip[3]));
}

void vban_probe_tx(const uint8_t *eth, uint16_t len) {
    s_rl.tx++;
    uint16_t type = (uint16_t)((eth[12] << 8) | eth[13]);
    uint32_t b = 0;
    if (type == 0x0800u && len >= 38u) {
        const uint8_t *ip = eth + 14;
        uint16_t ihl = (uint16_t)((ip[0] & 0x0Fu) * 4u);
        b = (uint32_t)ip[9] << 16;
        if (14u + ihl + 4u <= len) b |= (uint32_t)((ip[ihl + 2] << 8) | ip[ihl + 3]);
    }
    vban_probe_note(VP_EV_TX, type, b);
}

// Reply: u32 records written, index of the first returned, u16 count, capacity; then count x
// (u32 time_us_32, u16 kind, u16 a, u32 b).
void vban_probe_radio_log(uint8_t *o, uint16_t lo16) {
    enum { MAX_RECS = (VBAN_PROBE_REPLY - 12u) / 12u };
    memset(o, 0, VBAN_PROBE_REPLY);
    uint32_t w = s_rl.w;
    uint32_t start = w - (uint16_t)((uint16_t)w - lo16);
    if (w - start > RLOG_N) start = w - RLOG_N;
    uint32_t n = w - start;
    if (n > MAX_RECS) n = MAX_RECS;
    put32(o, 0, w);
    put32(o, 4, start);
    put16(o, 8, (uint16_t)n);
    put16(o, 10, (uint16_t)RLOG_N);
    for (uint32_t i = 0; i < n; i++) {
        const RadioRec *r = &s_rl.rec[(start + i) % RLOG_N];
        put32(o, 12u + 12u * i, r->t_us);
        put16(o, 16u + 12u * i, r->kind);
        put16(o, 18u + 12u * i, r->a);
        put32(o, 20u + 12u * i, r->b);
    }
}

// SET: u8 op (1 ioctl GET, 2 ioctl SET, 3 iovar GET, 4 iovar SET), u8 value bytes, u16 response
// bytes, u32 ioctl number, char name[24], then the value (a GET's input after the name).
bool vban_probe_knob_set(const uint8_t *in, uint16_t len) {
    if (len < 32u || s_kn.state == 1 || s_kn.state == 2) return false;
    uint8_t op = in[0], vlen = in[1];
    if (op < 1 || op > 5 || vlen > KNOB_VAL || len < 32u + vlen) return false;
    memset(&s_kn, 0, offsetof(__typeof__(s_kn), resp));
    s_kn.op = op;
    s_kn.vlen = vlen;
    s_kn.resp_len = (uint16_t)(in[2] | in[3] << 8);
    s_kn.cmd = rd32(in + 4);
    memcpy(s_kn.name, in + 8, KNOB_NAME);
    memcpy(s_kn.val, in + 32, vlen);
    size_t n = strlen(s_kn.name) + 1u;
    if (op >= 3 && n < 2u) return false;
    uint32_t room = op == 5 ? (RADIO_F2_MAX - SDPCM_CTL_HDR_LEN - ((n + vlen + 3u) & ~3u)) & ~3u
                            : RADIO_PKT_BYTES - SDPCM_CTL_HDR_LEN - (op == 3 ? n + vlen : vlen);
    if (s_kn.resp_len > room) s_kn.resp_len = (uint16_t)room;
    if (op == 5) s_kn.resp_len &= (uint16_t)~3u;
    s_kn.state = 1;
    return true;
}

bool vban_probe_knob_due(void) { return s_kn.state == 1 || s_kn.state == 2; }

void vban_probe_knob_poll(RadioSvc *s) {
    if (s_kn.state == 1) {
        if (!radio_ioctl_idle(s) || radio_svc_pause_running(s)) return;
        int r;
        if (s_kn.op == 1) {
            r = radio_ioctl_start(s, s_kn.cmd, false, s_kn.val, s_kn.vlen, s_kn.resp_len);
        } else if (s_kn.op == 2) {
            r = radio_ioctl_start(s, s_kn.cmd, true, s_kn.val, s_kn.vlen, 0);
        } else if (s_kn.op == 3) {
            uint8_t q[KNOB_NAME + 1 + KNOB_VAL];
            size_t n = strlen(s_kn.name) + 1u;
            memcpy(q, s_kn.name, n);
            memcpy(q + n, s_kn.val, s_kn.vlen);
            r = radio_ioctl_start(s, WLC_GET_VAR, false, q, (uint16_t)(n + s_kn.vlen), s_kn.resp_len);
        } else if (s_kn.op == 4) {
            r = radio_iovar_set(s, s_kn.name, s_kn.val, s_kn.vlen);
        } else {
            _Alignas(4) uint8_t h[KNOB_NAME + 4 + KNOB_VAL] = { 0 };
            size_t n = strlen(s_kn.name) + 1u;
            memcpy(h, s_kn.name, n);
            memcpy(h + n, s_kn.val, s_kn.vlen);
            n += s_kn.vlen;
            memset(s_kn.resp, 0, sizeof s_kn.resp);
            r = radio_ioctl_get_big(s, WLC_GET_VAR, h, (uint16_t)((n + 3u) & ~3u), s_kn.resp, s_kn.resp_len,
                                    (uint16_t)sizeof s_kn.resp);
        }
        if (r == RADIO_ERR_BUSY) return;
        if (r != RADIO_OK) {
            s_kn.r = r;
            s_kn.state = 3;
            s->vp_resp = NULL;
            return;
        }
        s_kn.state = 2;
        vban_probe_note(VP_EV_KNOB, s_kn.op, s_kn.op == 3 || s_kn.op == 4 ? rd32((const uint8_t *)s_kn.name) : s_kn.cmd);
        return;
    }
    if (s_kn.state != 2) return;
    uint16_t n = 0;
    int32_t st = 0;
    int r = radio_ioctl_poll(s, &n, &st);
    if (r == RADIO_PENDING) return;
    s_kn.r = r;
    s_kn.status = st;
    s_kn.got = r == RADIO_OK ? (n < sizeof s_kn.resp ? n : (uint16_t)sizeof s_kn.resp) : 0;
    if (s_kn.op == 5) s->vp_resp = NULL;
    else memcpy(s_kn.resp, radio_pkt, s_kn.got);
    s_kn.t_done = time_us_32();
    s_kn.state = 3;
}

// Reply: u8 state, op; u16 bytes; i32 result, CDC status; u32 ioctl; then 240 response bytes from chunk x 240.
void vban_probe_knob_get(uint8_t *o, uint16_t chunk) {
    memset(o, 0, VBAN_PROBE_REPLY);
    o[0] = s_kn.state;
    o[1] = s_kn.op;
    put16(o, 2, s_kn.got);
    put32(o, 4, (uint32_t)s_kn.r);
    put32(o, 8, (uint32_t)s_kn.status);
    put32(o, 12, s_kn.cmd);
    uint32_t at = (uint32_t)chunk * 240u;
    if (at < s_kn.got) memcpy(o + 16, s_kn.resp + at, s_kn.got - at < 240u ? s_kn.got - at : 240u);
}
