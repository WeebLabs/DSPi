/*
 * ap_recv.c: see ap_recv.h. Request bytes are parsed and audio is stored as it arrives inside the
 * radio pass; crypto, replies, resend requests and the playout's units run later in ap_recv_step().
 */
#include "ap_recv.h"
#include "ap_play.h"
#include "ap_prof.h"
#include "radio_ram.h"

#include <stddef.h>
#include <string.h>

enum { RQ_LINE = 0, RQ_HDR, RQ_BODY, RQ_REPLY };
enum { M_NONE = 0, M_OPTIONS, M_ANNOUNCE, M_SETUP, M_RECORD, M_PAUSE, M_FLUSH, M_TEARDOWN, M_GET_PARAMETER,
       M_SET_PARAMETER, M_POST, M_GET };
enum { RF_BAD = 0x01, RF_CLOSE = 0x02, RF_BODY_LINES = 0x04, RF_CHAL = 0x08, RF_LONG = 0x10, RF_BEGUN = 0x20,
       RF_SIGNED = 0x40, RF_WANT_VOL = 0x80 };
enum { RSA_NONE = 0, RSA_SIGN, RSA_UNWRAP };
#define AP_CSEQ_NONE   0xFFFFFFFFu
#define AP_LEN_MAX     100000000u   // a Content-Length past this is not a request we can frame
#define AP_PROOF_US    1000000u
#define AP_REPLY_MAX   640u         // tx room a reply needs before it is started
#define AP_SIG_PART    87u          // signature bytes base64-encoded per reply step (116 characters)
#define AP_REC_HDR     12u
#define AP_REC_FREE    0x8000u      // ApRec.len flags: freed, not yet taken in, a resend reply, a sync
#define AP_REC_NEW     0x4000u
#define AP_REC_RS      0x2000u
#define AP_REC_SYNC    0x1000u
#define AP_REC_LEN     0x0FFFu
#define AP_LOCK_US     1000000u     // audio before the timeline counts as settled
#define AP_LEAK_US     5000u        // the floor rises 1 us per this long: follows a sender up to 200 ppm slow
#define AP_SYNC_SANE_US 2000000     // a packet or sync this far from the arrival line is not on it
#define AP_PPM_REF_US  10000000u
#define AP_PPM_SPAN_US 1800000000u   // the clock figure's longest span, 30 min
#define AP_IDLE_US     5000000u     // no packet for this long: the stream has ended
#define AP_HOLD_US     5000000u     // arrival gaps, lateness and depths go unrecorded this long after a stream start
#define AP_RESEND_US   30000u
#define AP_HYP_KEEP    48u          // packets a slot waits for a late copy before it is judged (383 ms)
#define AP_REANCHOR    441000u      // ten seconds of frames
#define AP_LAT_MAX_MS  2000u
#define AP_WORST_REC   (AP_REC_HDR + ((AP_WORST_PAY + 3u) & ~3u))   // the largest record a 16-bit stereo packet makes
#define AP_RING_PAD    8u           // a ring end too short for a header is skipped: at most 8 B
#define AP_SLICE_US    150u         // units start while their last cost fits this; single units reach about 110 us
#define AP_AES_RUN     16u          // blocks a decryption unit runs (33 us typical, 50 us worst, measured from RAM)

typedef struct {
    uint32_t t;                     // arrival
    uint32_t ts;
    uint16_t seq, len;
} ApRec;
_Static_assert(sizeof(ApRec) == AP_REC_HDR, "record header");
_Static_assert(AP_SPAN_MIN == AP_REC_HDR + ((AP_REC_LEN + 3u) & ~3u), "a span holds the largest record");

static const char *const k_methods[] = { "OPTIONS", "ANNOUNCE", "SETUP", "RECORD", "PAUSE", "FLUSH", "TEARDOWN",
                                         "GET_PARAMETER", "SET_PARAMETER", "POST", "GET" };
static const char k_b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
static const uint16_t k_hyp_ms[AP_HYP] = { 40u, 60u, 100u, 150u, 200u, 250u, 300u };

static ApRsaScratch *scratch(ApRecv *a) { return (ApRsaScratch *)(void *)a->u; }

// ---- text helpers ----

static char lower(char c) { return c >= 'A' && c <= 'Z' ? (char)(c + 32) : c; }

// s starts with the header name p (lower case) and a colon: the value after it, spaces skipped.
static const char *header(const char *s, const char *p) {
    for (; *p; s++, p++)
        if (lower(*s) != *p) return NULL;
    if (*s++ != ':') return NULL;
    while (*s == ' ' || *s == '\t') s++;
    return s;
}

static bool prefix(const char *s, const char *p) {
    while (*p)
        if (*s++ != *p++) return false;
    return true;
}

// Decimal, at most max; false on anything else.
static bool parse_u32(const char *s, uint32_t max, uint32_t *v) {
    uint32_t x = 0;
    if (*s < '0' || *s > '9') return false;
    for (; *s >= '0' && *s <= '9'; s++) {
        x = x * 10u + (uint32_t)(*s - '0');
        if (x > max) return false;
    }
    while (*s == ' ' || *s == '\t') s++;
    *v = x;
    return *s == 0;
}

// The decimal after "key=" in a ';'-separated list (RTP-Info, Transport). False when absent or bad.
static bool param_u32(const char *s, const char *key, uint32_t *v) {
    size_t k = strlen(key);
    while (*s) {
        if (strncmp(s, key, k) == 0 && s[k] == '=') {
            uint32_t x = 0;
            const char *p = s + k + 1;
            if (*p < '0' || *p > '9') return false;
            for (; *p >= '0' && *p <= '9'; p++) x = x * 10u + (uint32_t)(*p - '0');
            *v = x;
            return true;
        }
        while (*s && *s != ';') s++;
        while (*s == ';' || *s == ' ') s++;
    }
    return false;
}

// Base64 with or without padding. Returns the byte count, or -1 on a bad character or overflow.
static int b64_dec(const char *s, uint16_t n, uint8_t *out, uint16_t cap) {
    uint32_t acc = 0;
    int bits = 0, k = 0;
    for (uint16_t i = 0; i < n && s[i] != '='; i++) {
        char c = s[i];
        int v = c >= 'A' && c <= 'Z' ? c - 'A' : c >= 'a' && c <= 'z' ? c - 'a' + 26 : c >= '0' && c <= '9' ? c - '0' + 52
              : c == '+' ? 62 : c == '/' ? 63 : -1;
        if (v < 0) return -1;
        acc = acc << 6 | (uint32_t)v;
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            if (k >= cap) return -1;
            out[k++] = (uint8_t)(acc >> bits);
        }
    }
    return k;
}

// ---- reply output: staged in a->line (free while a reply is owed), flushed to TCP ----

static void out_flush(ApRecv *a) {
    if (a->line_len && net_tcp_write(a->tcp, a->line, a->line_len) != a->line_len) a->info.err = AP_E_TX;
    a->line_len = 0;
}

static void out(ApRecv *a, const char *s, uint16_t n) {
    if (a->line_len + n > AP_LINE_MAX) out_flush(a);
    memcpy(a->line + a->line_len, s, n);
    a->line_len = (uint16_t)(a->line_len + n);
}

static void outs(ApRecv *a, const char *s) { out(a, s, (uint16_t)strlen(s)); }

static void outu(ApRecv *a, uint32_t v) {
    char b[10];
    int k = 0;
    do {
        b[k++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v);
    while (k) out(a, &b[--k], 1);
}

// Base64 without padding, written as one run of characters.
static void out_b64(ApRecv *a, const uint8_t *p, uint16_t n) {
    char q[4 * (AP_SIG_PART / 3u)];
    uint16_t k = 0;
    for (uint16_t i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)p[i] << 16 | (i + 1u < n ? (uint32_t)p[i + 1] << 8 : 0u) | (i + 2u < n ? p[i + 2] : 0u);
        q[k++] = k_b64[v >> 18];
        q[k++] = k_b64[(v >> 12) & 63u];
        if (i + 1u < n) q[k++] = k_b64[(v >> 6) & 63u];
        if (i + 2u < n) q[k++] = k_b64[v & 63u];
    }
    out(a, q, k);
}

// ---- time ----

// RTP frames at 44.1 kHz to us (22.6757 us a frame, 0.3 ppm low).
static int32_t ts_us(int32_t frames) { return (int32_t)(((int64_t)frames * 1486077) >> 16); }
static bool reached(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

// ---- statistics ----

static void stats_fresh(ApStreamStats *x) {
    memset(x, 0, sizeof *x);
    for (unsigned i = 0; i < AP_X_COUNT; i++) {
        x->max[i] = INT32_MIN;
        x->min[i] = INT32_MAX;
    }
}

static void stats_merge(ApStreamStats *to, const ApStreamStats *x) {
    for (unsigned i = 0; i < AP_S_COUNT; i++) to->n[i] += x->n[i];
    for (unsigned i = 0; i < AP_X_COUNT; i++) {
        if (x->max[i] > to->max[i]) to->max[i] = x->max[i];
        if (x->min[i] < to->min[i]) to->min[i] = x->min[i];
    }
    if (x->n[AP_S_ARRIVED]) to->ppm_x100 = x->ppm_x100;
}

static void extreme(ApRecv *a, unsigned i, int32_t v) {
    if (v > a->sess.max[i]) a->sess.max[i] = v;
    if (v < a->sess.min[i]) a->sess.min[i] = v;
}

static void count(ApRecv *a, unsigned i) { a->sess.n[i]++; }
// The 16-bit status counters saturate: a wrapped count reads as a small one.
static void inc16(uint16_t *c) { if (*c != 0xFFFFu) (*c)++; }

// ---- jitter ring ----

// Ring accessors stay inline on the per-packet path. AP_COLD keeps rare work out of the hot flash
// run ("AirPlay hot flash run" in current_architecture.md).
#define AP_RING_INLINE static inline __attribute__((always_inline))
#define AP_COLD __attribute__((noinline, cold))

// Ring offset x as an address: the span at u up to the seam, then the span at u2.
AP_RING_INLINE uint8_t *ring_p(const ApRecv *a, uint32_t x) {
    return x < a->st.seam ? a->u + x : a->u2 + (x - a->st.seam);
}
AP_RING_INLINE ApRec *rec_at(ApRecv *a, uint16_t off) { return (ApRec *)(void *)ring_p(a, off); }
static uint16_t rec_size(uint16_t len) { return (uint16_t)(AP_REC_HDR + ((len + 3u) & ~3u)); }
// No variable 64-bit shift, ctzll or popcountll: on M0+ those call helpers the SDK places in RAM.
static unsigned ctz64(uint64_t m) {
    uint32_t lo = (uint32_t)m;
    return lo ? (unsigned)__builtin_ctz(lo) : 32u + (unsigned)__builtin_ctz((uint32_t)(m >> 32));
}
static uint64_t bit(uint16_t seq) {
    unsigned k = seq & (AP_IDX - 1u);
    uint32_t b = 1u << (k & 31u);
    return k < 32u ? b : (uint64_t)b << 32;
}

// Ring offset of the record in seq's slot (valid while held() finds it).
AP_RING_INLINE uint16_t slot_off(const ApStream *s, uint16_t seq) { return s->idx[seq & (AP_IDX - 1u)]; }

// The record of seq, or NULL.
AP_RING_INLINE ApRec *held(ApRecv *a, uint16_t seq) {
    ApStream *s = &a->st;
    if (!(s->have & bit(seq))) return NULL;
    ApRec *r = rec_at(a, slot_off(s, seq));
    return r->seq == seq ? r : NULL;
}

// Offset x of the ring, wrapped once.
AP_RING_INLINE uint16_t wrap(const ApStream *s, uint32_t x) { return (uint16_t)(x >= s->cap ? x - s->cap : x); }
// Bytes from offset x to the end of its span (the seam or the ring's end).
AP_RING_INLINE uint16_t ring_run(const ApStream *s, uint16_t x) {
    return (uint16_t)(x < s->seam ? s->seam - x : s->cap - x);
}
// Payload byte offset of the record at ring offset off, plus k.
AP_RING_INLINE uint16_t pay_at(const ApRecv *a, uint16_t off, uint32_t k) {
    return wrap(&a->st, (uint32_t)off + AP_REC_HDR + k);
}

// n bytes at offset x across a span end, in two pieces (a record crosses at most one end).
static AP_COLD void ring_get_split(const ApRecv *a, uint8_t *dst, uint16_t x, uint16_t n) {
    uint16_t first = ring_run(&a->st, x);
    memcpy(dst, ring_p(a, x), first);
    memcpy(dst + first, ring_p(a, wrap(&a->st, (uint32_t)x + first)), (size_t)(n - first));
}
static AP_COLD void ring_put_split(ApRecv *a, uint16_t x, const uint8_t *src, uint16_t n) {
    uint16_t first = ring_run(&a->st, x);
    memcpy(ring_p(a, x), src, first);
    memcpy(ring_p(a, wrap(&a->st, (uint32_t)x + first)), src + first, (size_t)(n - first));
}
AP_RING_INLINE void ring_get(const ApRecv *a, uint8_t *dst, uint16_t x, uint16_t n) {
    if (__builtin_expect(ring_run(&a->st, x) < n, 0)) ring_get_split(a, dst, x, n);
    else memcpy(dst, ring_p(a, x), n);
}
AP_RING_INLINE void ring_put(ApRecv *a, uint16_t x, const uint8_t *src, uint16_t n) {
    if (__builtin_expect(ring_run(&a->st, x) < n, 0)) ring_put_split(a, x, src, n);
    else memcpy(ring_p(a, x), src, n);
}

// Room for a record of n payload bytes at the head. The header never crosses a span end (a span's
// last 4 or 8 bytes are skipped); the payload may run on into the next span.
static AP_HOT_FLASH(33) ApRec *ring_alloc(ApRecv *a, uint16_t n, uint16_t *off) {
    ApStream *s = &a->st;
    if (s->used == 0) s->head = s->tail = s->proc = 0;
    uint16_t run = ring_run(s, s->head);
    uint16_t pad = (uint16_t)(run < AP_REC_HDR ? run : 0u);
    uint16_t need = rec_size(n);
    if ((uint32_t)s->used + pad + need > s->cap) return NULL;
    uint16_t at = wrap(s, (uint32_t)s->head + pad);
    s->head = wrap(s, (uint32_t)at + need);
    s->used = (uint16_t)(s->used + pad + need);
    *off = at;
    return rec_at(a, at);
}

// Frees one record; the tail moves past every freed record (and skipped end) in front of it.
static AP_HOT_FLASH(09) void ring_free(ApRecv *a, ApRec *r) {
    ApStream *s = &a->st;
    r->len |= AP_REC_FREE;
    while (s->used) {
        uint16_t end = ring_run(s, s->tail);
        uint16_t sz;
        if (end < AP_REC_HDR) {
            sz = end;
        } else {
            ApRec *t = rec_at(a, s->tail);
            if (!(t->len & AP_REC_FREE)) break;
            sz = rec_size(t->len & AP_REC_LEN);
        }
        s->used = (uint16_t)(s->used - sz);
        s->tail = wrap(s, (uint32_t)s->tail + sz);
    }
}

static AP_HOT_FLASH(10) void slot_drop(ApRecv *a, uint16_t seq) {
    ApStream *s = &a->st;
    ApRec *r = held(a, seq);
    if (r) ring_free(a, r);
    s->have &= ~bit(seq);
    s->dec &= ~bit(seq);
    if (s->dec_busy && s->dec_seq == seq) s->dec_busy = false;
}

uint16_t ap_recv_ring_pkts(const ApRecv *a) {
    return (uint16_t)(__builtin_popcount((uint32_t)a->st.have) + __builtin_popcount((uint32_t)(a->st.have >> 32)));
}

// Bytes of the span at u2 the ring uses: none unless both spans hold the largest record.
static uint32_t span2(const ApRecv *a) {
    uint32_t c0 = a->u_cap & ~3u, c1 = a->u2 ? a->u2_cap & ~3u : 0u;
    if (c0 + c1 > 0xFFFCu) c1 = 0xFFFCu - c0;
    return c0 < AP_SPAN_MIN || c1 < AP_SPAN_MIN ? 0u : c1;
}

uint16_t ap_recv_ring_bytes(const ApRecv *a) { return (uint16_t)((a->u_cap & ~3u) + span2(a)); }

// A latency of L holds at most ceil(L / 7.98 ms) + 1 packets: the ring takes that many worst records
// (less a skipped end per span), so no stream can overflow it.
uint16_t ap_recv_max_ms(const ApRecv *a) {
    uint32_t c1 = span2(a), cap = (a->u_cap & ~3u) + c1, pad = c1 ? 2u * AP_RING_PAD : AP_RING_PAD;
    uint32_t n = cap > pad ? (cap - pad) / AP_WORST_REC : 0u;
    if (n < 2u) return 0;
    uint32_t ms = (n - 1u) * AP_FRAMES * 1000u / 44100u;
    return (uint16_t)(ms > AP_LAT_MAX_MS ? AP_LAT_MAX_MS : ms);
}

uint16_t ap_recv_default_ms(const ApRecv *a) {
    uint16_t top = ap_recv_max_ms(a);
    return top < AP_LAT_DEFAULT_MS ? top : (uint16_t)AP_LAT_DEFAULT_MS;
}

// ---- hypothetical depths: each packet judged once, from its best arrival against the envelope ----

static AP_HOT_FLASH(08) void hyp_judge(ApRecv *a, bool missing, uint8_t v) {
    ApStream *s = &a->st;
    if (s->hold) return;   // judged 383 ms after arrival, so the holdoff ends that much early for depths
    for (unsigned i = 0; i < AP_HYP; i++) {
        uint8_t b = (uint8_t)(1u << i);
        if (missing || (uint32_t)v * 2u > k_hyp_ms[i]) {
            a->sess.n[AP_S_HYP_MISS0 + i]++;
            if (!(s->hyp_miss_prev & b)) a->sess.n[AP_S_HYP_EV0 + i]++;
            s->hyp_miss_prev |= b;
        } else {
            s->hyp_miss_prev &= (uint8_t)~b;
        }
    }
}

static void hyp_retire_to(ApRecv *a, uint16_t end) {
    ApStream *s = &a->st;
    while ((int16_t)(end - s->hyp_seq) > 0) {
        uint8_t *v = &s->hyp[s->hyp_seq & (AP_IDX - 1u)];
        hyp_judge(a, *v == 0xFFu, *v);
        *v = 0xFFu;
        s->hyp_seq++;
    }
}

static AP_COLD void hyp_end(ApRecv *a) {
    ApStream *s = &a->st;
    if (s->newest_ok) hyp_retire_to(a, (uint16_t)(s->newest + 1u));
}

static void hyp_note(ApRecv *a, uint16_t seq, int32_t late_us) {
    ApStream *s = &a->st;
    int16_t d = (int16_t)(seq - s->hyp_seq);
    if (d < 0) return;
    if (d >= (int16_t)(AP_IDX + AP_HYP_KEEP)) {
        // A jump past the window: what was held is judged, then the skipped packets count as missing.
        uint16_t skipped = s->newest_ok ? (uint16_t)(seq - s->newest - 1u) : 0u;
        hyp_end(a);
        if (skipped < 1250u)
            for (uint16_t i = 0; i < skipped; i++) hyp_judge(a, true, 0);
        s->hyp_seq = seq;
    } else if (d >= (int16_t)AP_HYP_KEEP) {
        hyp_retire_to(a, (uint16_t)(seq - AP_HYP_KEEP + 1u));
    }
    uint32_t v = late_us <= 0 ? 0u : (uint32_t)late_us / 2000u;
    if (v > 254u) v = 254u;
    uint8_t *h = &s->hyp[seq & (AP_IDX - 1u)];
    if (*h == 0xFFu || v < *h) *h = (uint8_t)v;
}

// ---- stream ----

static int32_t clamp32(int64_t v) { return v > INT32_MAX ? INT32_MAX : v < -INT32_MAX ? -INT32_MAX : (int32_t)v; }
static int32_t off_of(const ApStream *s, uint32_t now, uint32_t ts) {
    return clamp32((int64_t)(int32_t)(now - s->map_t) - ts_us((int32_t)(ts - s->map_ts)));
}

// Board time at which RTP time ts is due: the timeline (the arrival floor) plus the fixed latency.
static uint32_t due_of(const ApStream *s, uint32_t ts) {
    return s->map_t + (uint32_t)s->base + (uint32_t)ts_us((int32_t)(ts - s->map_ts)) + s->lat_us;
}

// Frees every taken-in record and stops the consumer; records not yet taken in and the statistics stay.
static void stream_stop(ApRecv *a) {
    ApStream *s = &a->st;
    if (s->playing) hyp_end(a);
    if (s->run_on) extreme(a, AP_X_RUN, s->run);
    for (uint64_t m = s->have; m; m &= m - 1u) ring_free(a, rec_at(a, s->idx[ctz64(m)]));
    s->playing = s->locked = s->run_on = s->dec_busy = s->newest_ok = false;
    s->hold = true;   // after hyp_end(): until the next start's holdoff ends, nothing is recorded
    s->have = s->dec = 0;
    memset(s->rs, 0, sizeof s->rs);
    memset(s->hyp, 0xFF, sizeof s->hyp);
}

// The ring is given up (to the RSA scratch): everything in it goes.
static void stream_off(ApRecv *a) {
    ApStream *s = &a->st;
    stream_stop(a);
    s->head = s->tail = s->used = s->proc = s->raw = 0;
    s->on = false;
    s->flush_ok = false;
}

static void stream_on(ApRecv *a) {
    ApStream *s = &a->st;
    stream_off(a);
    s->seam = (uint16_t)(a->u_cap & ~3u);
    s->cap = (uint16_t)(s->seam + span2(a));
    s->on = true;
}

static AP_COLD void stream_start(ApRecv *a, uint16_t seq, uint32_t ts, uint32_t now) {
    ApStream *s = &a->st;
    stream_stop(a);
    uint32_t top = ap_recv_max_ms(a);
    uint32_t ms = !a->lat_ms ? ap_recv_default_ms(a) : a->lat_ms < top ? a->lat_ms : top;
    s->lat_us = ms * 1000u;
    s->playing = true;
    s->play_seq = s->hyp_seq = s->newest = seq;
    s->newest_ok = true;
    s->play_ts = ts;
    s->map_t = s->start_t = s->last_rx = s->base_t = now;
    s->map_ts = ts;
    s->base = 0;
    s->fell_us = 0;
    s->ppm_ref = false;
    s->hyp_miss_prev = 0;
    s->proof_due = now;
    s->gen++;
    a->anchored = false;   // a new timeline: the lateness line restarts at the next packet
    count(a, AP_S_STARTS);
}

static AP_COLD void resend_add(ApRecv *a, uint16_t first, uint16_t n) {
    ApStream *s = &a->st;
    int16_t behind = (int16_t)(s->play_seq - first);
    if (behind > 0) {
        if (behind >= (int16_t)n) return;
        first = s->play_seq;
        n = (uint16_t)(n - (uint16_t)behind);
    }
    if (n > AP_IDX || !a->ctl_port) return;
    unsigned k = 0;
    for (unsigned i = 0; i < AP_RESENDS; i++) {
        if (!s->rs[i].count) {
            k = i;
            break;
        }
        if (s->rs[i].tries > s->rs[k].tries) k = i;   // otherwise replace one already sent
    }
    ApResend *r = &s->rs[k];
    r->first = first;
    r->count = n;
    r->tries = 0;
}

// The timeline is the arrival floor: it falls to any earlier arrival and rises at most 200 ppm, so it
// follows the sender's clock but not the network's delay (and its slope gives the ppm figure).
static void floor_note(ApStream *s, int32_t off, uint32_t now) {
    uint32_t up = (now - s->base_t) / AP_LEAK_US;
    s->base_t += up * AP_LEAK_US;
    s->base = clamp32((int64_t)s->base + up);
    if (off < s->base) {
        if (!s->locked) s->fell_us += (uint32_t)(s->base - off);   // settling: the first arrivals' jitter
        s->base = off;
    }
    s->locked = s->locked || now - s->start_t >= AP_LOCK_US;   // latched: the elapsed time wraps in 71.6 min
    if (now - s->start_t >= AP_HOLD_US) s->hold = false;        // only clears, so the wrap cannot set it
    s->warm = s->warm || s->locked;
}

// Takes in an audio record (stored at arrival, at ring offset at) or frees it; one not stored (the ring
// was full) only counts. now is its arrival time.
static void audio_in(ApRecv *a, ApRec *r, uint16_t at, bool resent, bool stored) {
    ApStream *s = &a->st;
    uint16_t seq = r->seq;
    uint32_t ts = r->ts, now = r->t;
    if (s->flush_ok && (int16_t)(seq - s->flush_seq) < 0) {
        count(a, AP_S_STALE);
        if (stored) ring_free(a, r);
        return;
    }
    if (!s->playing) {
        if (resent) {
            count(a, AP_S_STALE);
            if (stored) ring_free(a, r);
            return;
        }
        stream_start(a, seq, ts, now);
    }
    int32_t off = off_of(s, now, ts);
    int32_t dev = clamp32((int64_t)off - s->base);
    if (dev > AP_SYNC_SANE_US || dev < -AP_SYNC_SANE_US) {
        // Seconds off the arrival line: a new timeline if it is ahead, else a straggler.
        if (resent || (int16_t)(seq - s->newest) <= 0) {
            count(a, AP_S_STALE);
            if (stored) ring_free(a, r);
            return;
        }
        stream_start(a, seq, ts, now);
        off = 0;
    }
    s->flush_ok = false;
    s->last_rx = now;
    floor_note(s, off, now);
    hyp_note(a, seq, off - s->base);
    int16_t dn = (int16_t)(seq - s->newest);
    if (dn > 0) {
        if (dn > 1) resend_add(a, (uint16_t)(s->newest + 1u), (uint16_t)(dn - 1));
        s->newest = seq;
    }
    int16_t dp = (int16_t)(seq - s->play_seq);
    unsigned why = dp < 0 ? AP_S_LATE : held(a, seq) ? AP_S_DUP : dp >= (int16_t)AP_IDX ? AP_S_OVERFLOW : AP_S_COUNT;
    if (why == AP_S_COUNT && !stored) why = AP_S_OVERFLOW;
    if (why != AP_S_COUNT) {
        count(a, why);
        if (stored) ring_free(a, r);
        return;
    }
    if (s->have & bit(seq)) slot_drop(a, (uint16_t)(seq - AP_IDX));   // never expected: a slot left behind
    r->len &= (uint16_t)AP_REC_LEN;
    s->idx[seq & (AP_IDX - 1u)] = at;
    s->have |= bit(seq);
    s->dec &= ~bit(seq);
    count(a, AP_S_STORED);
    if (resent) count(a, AP_S_RS_USEFUL);
}

static AP_COLD void sync_in(ApRecv *a, uint32_t less, uint32_t rtp, uint32_t now) {
    ApStream *s = &a->st;
    count(a, AP_S_SYNC);
    extreme(a, AP_X_SLAT, (int32_t)(rtp - less));
    if (!s->playing) return;
    int32_t lead = clamp32((int64_t)off_of(s, now, rtp) - s->base);
    if (lead <= AP_SYNC_SANE_US && lead >= -AP_SYNC_SANE_US) extreme(a, AP_X_LEAD, lead);
}

// ---- RTP: stored as it arrives, taken in later by the job ----

static const uint32_t k_bins_us[AP_GAP_BINS - 1] = { 10000u, 20000u, 50000u, 100000u, 200000u };

// The stage 4 arrival statistics of one audio packet. Gaps and lateness wait out the holdoff (ApStream.hold).
static void rtp_stats(ApRecv *a, uint16_t seq, uint32_t ts, uint16_t len, uint32_t now) {
    ApRtpStats *r = &a->rtp;
    bool rec = !a->st.hold;
    if (len > r->largest) r->largest = len;
    if (!a->seq_valid) {
        a->seq_valid = true;
        a->last_seq = seq;
    } else {
        int16_t ds = (int16_t)(seq - a->last_seq);
        if (ds > 0) {
            r->gaps += (uint32_t)(ds - 1);
            a->last_seq = seq;
        } else {
            inc16(&r->reorder);
        }
    }
    if (a->last_us && rec) {
        uint32_t g = now - a->last_us;
        if (g > r->max_gap_us) r->max_gap_us = g;
        unsigned b = 0;
        while (b < AP_GAP_BINS - 1u && g >= k_bins_us[b]) b++;
        inc16(&r->hist[b]);
    }
    a->last_us = now ? now : 1u;
    // Lateness: arrival minus RTP time (44.1 kHz, about 22.676 us per sample) against its minimum.
    if (!a->anchored) {
        a->anchored = true;
        a->ts0 = ts;
        a->t_anchor = now;
        a->d_min = 0;
    } else {
        int64_t ts_v = ((int64_t)(int32_t)(ts - a->ts0) * 1486077) >> 16;
        int64_t dv = (int64_t)(int32_t)(now - a->t_anchor) - ts_v;
        if (dv < a->d_min) a->d_min = dv;
        uint64_t l64 = (uint64_t)(dv - a->d_min);
        uint32_t late = l64 > 0xFFFFFFFFu ? 0xFFFFFFFFu : (uint32_t)l64;
        if (rec && late > r->worst_late_us) r->worst_late_us = late;
    }
}

// One datagram taken in, in arrival order: from the ring at offset at, or (stored false) a header alone.
static AP_HOT_FLASH(07) void take_in(ApRecv *a, ApRec *r, uint16_t at, const uint8_t *p, bool stored) {
    ApStream *s = &a->st;
    uint16_t len = r->len & AP_REC_LEN;
    if (r->len & AP_REC_SYNC) {
        sync_in(a, net_be32(p), r->ts, r->t);
        if (stored) ring_free(a, r);
        return;
    }
    bool resent = (r->len & AP_REC_RS) != 0;
    count(a, resent ? AP_S_RS_GOT : AP_S_ARRIVED);
    if (!resent) rtp_stats(a, r->seq, r->ts, (uint16_t)(len + 12u), r->t);
    audio_in(a, r, at, resent, stored);
    extreme(a, AP_X_BYTES, s->used);
}

static AP_HOT_FLASH(06) void intake_one(ApRecv *a) {
    ApStream *s = &a->st;
    uint16_t at = s->proc, run = ring_run(s, at);
    if (__builtin_expect(run < AP_REC_HDR, 0)) at = wrap(s, (uint32_t)at + run);   // a skipped span end
    ApRec *r = rec_at(a, at);
    s->proc = wrap(s, (uint32_t)at + rec_size(r->len & AP_REC_LEN));
    s->raw--;
    take_in(a, r, at, ring_p(a, pay_at(a, at, 0)), true);
}

// Inside the radio pass: copy the datagram into the ring with its arrival time, nothing more. With
// the ring full, what waits is taken in first (it may free room); failing that, this one only counts.
static AP_HOT_FLASH(32) void capture(ApRecv *a, const uint8_t *d, uint16_t n, uint32_t ts, uint16_t seq, uint16_t kind) {
    ApStream *s = &a->st;
    if (!s->on) {
        count(a, kind & AP_REC_SYNC ? AP_S_SYNC : kind & AP_REC_RS ? AP_S_RS_GOT : AP_S_ARRIVED);
        return;
    }
    uint16_t at = 0;
    ApRec *r = n <= AP_REC_LEN ? ring_alloc(a, n, &at) : NULL;
    while (!r && s->raw && n <= AP_REC_LEN) {
        intake_one(a);
        r = ring_alloc(a, n, &at);
    }
    if (!r) {
        ApRec h = { a->now_us(), ts, seq, (uint16_t)((n & AP_REC_LEN) | kind) };
        take_in(a, &h, 0, d, false);
        return;
    }
    r->t = a->now_us();
    r->ts = ts;
    r->seq = seq;
    r->len = (uint16_t)(n | kind | AP_REC_NEW);
    ring_put(a, pay_at(a, at, 0), d, n);
    s->raw++;
    a->kick();
}

// ---- session ----

static void rtp_anchor(ApRecv *a) {
    a->seq_valid = false;
    a->anchored = false;
    a->last_us = 0;
}

static void request_reset(ApRecv *a) {
    a->rq = RQ_LINE;
    a->method = M_NONE;
    a->rflags = 0;
    a->rpart = 0;
    a->flush_rq = 0;
    a->line_len = 0;
    a->body_left = 0;
    a->cseq = AP_CSEQ_NONE;
    a->chal_len = 0;
    a->refuse = false;
    a->vol_new = false;
}

static void session_reset(ApRecv *a) {
    request_reset(a);
    if (a->rsa_op != RSA_NONE) a->rsa.state = AP_RSA_IDLE;
    a->rsa_op = RSA_NONE;
    a->have_key = a->have_iv = a->key_ready = false;
    a->conn_first = false;
    a->ctl_port = 0;
    stream_off(a);
    a->st.warm = false;
    rtp_anchor(a);
}

static void request_done(ApRecv *a) {
    a->rq = RQ_REPLY;
    inc16(&a->info.requests);
    a->kick();
}

static void request_line(ApRecv *a, const char *s, bool cut) {
    if (!a->conn_first) {
        a->conn_first = true;
        a->t_first = a->now_us();
    }
    a->rq = RQ_HDR;
    for (uint8_t m = 0; m < sizeof k_methods / sizeof k_methods[0]; m++) {
        size_t k = strlen(k_methods[m]);
        if (strncmp(s, k_methods[m], k) == 0 && s[k] == ' ') {
            a->method = (uint8_t)(m + 1u);
            break;
        }
    }
    size_t n = strlen(s);
    // Without the version there is no telling where this request ends: answer, then close.
    if (cut || n < 9 || strcmp(s + n - 9, " RTSP/1.0") != 0) {
        a->rflags |= RF_BAD | RF_CLOSE;
        request_done(a);
        return;
    }
    if (a->method == M_ANNOUNCE) {
        a->have_key = a->have_iv = a->key_ready = a->alac_ok = false;
        stream_off(a);   // the key text goes where the ring was
    }
}

static void header_line(ApRecv *a, const char *s) {
    const char *v;
    uint32_t x;
    if ((v = header(s, "cseq"))) {
        if (parse_u32(v, 0x7FFFFFFFu, &x)) a->cseq = x;
    } else if ((v = header(s, "content-length"))) {
        if (parse_u32(v, AP_LEN_MAX, &x)) {
            a->body_left = x;
        } else {
            a->rflags |= RF_BAD | RF_CLOSE;
            request_done(a);
        }
    } else if ((v = header(s, "content-type"))) {
        if (strcmp(v, "application/sdp") == 0 || strcmp(v, "text/parameters") == 0) a->rflags |= RF_BODY_LINES;
    } else if ((v = header(s, "apple-challenge"))) {
        uint16_t n = (uint16_t)strlen(v);
        if (n < AP_CHAL_B64_MAX) {
            memcpy(a->chal, v, n);
            a->chal_len = n;
            a->rflags |= RF_CHAL;
        }
    } else if ((v = header(s, "transport"))) {
        if (a->method == M_SETUP && param_u32(v, "control_port", &x) && x && x < 65536u) a->ctl_port = (uint16_t)x;
    } else if ((v = header(s, "rtp-info"))) {
        if (a->method == M_FLUSH && param_u32(v, "seq", &x)) a->flush_rq = x | 0x80000000u;
    }
}

// Volume in 0.01 dB from "-20.000000": sign, whole dB, two decimals; the rest ignored.
static void volume(ApRecv *a, const char *v) {
    bool neg = *v == '-';
    if (neg || *v == '+') v++;
    int32_t x = 0;
    if (*v < '0' || *v > '9') return;
    for (; *v >= '0' && *v <= '9' && x < 100000; v++) x = x * 10 + (*v - '0');
    x *= 100;
    if (*v == '.') {
        v++;
        for (int d = 10; d && *v >= '0' && *v <= '9'; d /= 10, v++) x += (*v - '0') * d;
    }
    if (x > 14400) x = 14400;
    a->info.volume_cdb = (int16_t)(neg ? -x : x);
    a->vol_new = true;
}

// "96 352 0 16 40 10 14 2 255 0 0 44100": payload type, frame length, version, bit depth, pb, mb, kb,
// channels, max run, max frame bytes, bit rate, sample rate. Taken only if the decoder takes it at 44.1 kHz.
static void fmtp(ApRecv *a, const char *s) {
    uint32_t v[12];
    unsigned k = 0;
    while (k < 12) {
        while (*s == ' ') s++;
        if (*s < '0' || *s > '9') break;
        uint32_t x = 0;
        for (; *s >= '0' && *s <= '9' && x < 100000000u; s++) x = x * 10u + (uint32_t)(*s - '0');
        v[k++] = x;
    }
    AlacConfig c = { (uint16_t)(v[1] > 0xFFFFu ? 0u : v[1]), (uint8_t)v[3], (uint8_t)v[4], (uint8_t)v[5], (uint8_t)v[6],
                     (uint8_t)v[7] };
    if (k < 12 || v[11] != 44100u || v[3] != 16u || v[4] > 255u || v[5] > 255u || v[6] > 255u || v[7] > 255u) return;
    if (!alac_config_ok(&c)) return;
    a->alac = c;
    a->alac_ok = true;
}

static void body_line(ApRecv *a, const char *s) {
    if (a->method == M_ANNOUNCE) {
        if (prefix(s, "a=rsaaeskey:")) {
            uint16_t n = (uint16_t)strlen(s + 12);
            if (n < AP_KEY_B64_MAX) {
                memcpy(scratch(a)->keyb64, s + 12, n);
                a->key_len = n;
                a->have_key = true;
            }
        } else if (prefix(s, "a=aesiv:")) {
            a->have_iv = b64_dec(s + 8, (uint16_t)strlen(s + 8), a->iv, sizeof a->iv) == 16;
        } else if (prefix(s, "a=fmtp:")) {
            fmtp(a, s + 7);
        }
    } else if (a->method == M_SET_PARAMETER) {
        const char *v = header(s, "volume");
        if (v) volume(a, v);
    } else if (a->method == M_GET_PARAMETER) {
        if (strcmp(s, "volume") == 0) a->rflags |= RF_WANT_VOL;
    }
}

// A complete line in a->line (CR stripped). Header phase or a line of an SDP or parameter body.
static void line_end(ApRecv *a) {
    uint16_t n = a->line_len;
    if (n && a->line[n - 1] == '\r') n--;
    a->line[n] = 0;
    bool cut = (a->rflags & RF_LONG) != 0;
    a->rflags &= (uint8_t)~RF_LONG;
    a->line_len = 0;
    if (a->rq == RQ_BODY) {
        if (!cut) body_line(a, a->line);
        return;
    }
    if (a->rq == RQ_LINE) {
        if (n) request_line(a, a->line, cut);   // blank lines between requests are allowed
        return;
    }
    if (n) {
        if (!cut) header_line(a, a->line);   // a cut header is one we do not use
        return;
    }
    if (a->body_left) a->rq = RQ_BODY;
    else request_done(a);
}

static void put(ApRecv *a, const uint8_t *d, uint16_t n) {
    uint16_t room = (uint16_t)(AP_LINE_MAX - 1u - a->line_len);
    if (n > room) {
        a->rflags |= RF_LONG;
        n = room;
    }
    memcpy(a->line + a->line_len, d, n);
    a->line_len = (uint16_t)(a->line_len + n);
}

// ---- TCP ----

static bool tcp_accept(void *ctx, uint32_t ip, uint16_t port) {
    (void)ctx, (void)ip, (void)port;
    return true;
}

static uint16_t tcp_recv(void *ctx, NetTcp *t, const uint8_t *d, uint16_t n) {
    ApRecv *a = ctx;
    (void)t;
    uint16_t i = 0;
    while (i < n && a->rq != RQ_REPLY) {
        if (a->rq == RQ_BODY) {
            uint32_t k = (uint32_t)(n - i) < a->body_left ? (uint32_t)(n - i) : a->body_left;
            if (a->rflags & RF_BODY_LINES) {
                for (uint32_t j = 0; j < k;) {
                    uint32_t e = j;
                    while (e < k && d[i + e] != '\n') e++;
                    put(a, d + i + j, (uint16_t)(e - j));
                    if (e < k) line_end(a);
                    j = e + 1u;
                }
            } else {
                a->info.discarded += k;
            }
            i = (uint16_t)(i + k);
            a->body_left -= k;
            if (!a->body_left) {
                if (a->line_len) line_end(a);   // a last line without its newline
                request_done(a);
            }
            continue;
        }
        uint16_t e = i;
        while (e < n && d[e] != '\n') e++;
        put(a, d + i, (uint16_t)(e - i));
        i = e;
        if (i < n) {
            i++;
            line_end(a);
        }
    }
    return i;
}

// A reply is owed: the window stays shut so nothing more arrives until it is written.
static uint16_t tcp_space(void *ctx) {
    const ApRecv *a = ctx;
    return a->rq == RQ_REPLY ? 0u : (uint16_t)NET_TCP_WND_MAX;
}

static void session_end(ApRecv *a) {
    if (a->sess_live) stats_merge(&a->cum, &a->sess);
    a->sess_live = false;
    session_reset(a);
    a->info.state = AP_ST_IDLE;
}

static void tcp_event(void *ctx, NetTcp *t, uint8_t ev, uint8_t why) {
    ApRecv *a = ctx;
    (void)why;
    if (ev == TCP_EV_OPEN) {
        session_reset(a);
        stats_fresh(&a->sess);
        a->sess_live = true;
        a->info.peer = t->pip;
        memcpy(a->peer_mac, t->mac, 6);
        inc16(&a->info.sessions);
        a->info.state = AP_ST_CONNECTED;
    } else if (ev == TCP_EV_PEER_FIN) {
        if (a->rq == RQ_REPLY) a->rflags |= RF_CLOSE;   // after the reply owed
        else net_tcp_close(t);
    } else if (ev == TCP_EV_END) {
        session_end(a);
    }
}

// Some senders say nothing on this connection while they play.
static bool tcp_busy(void *ctx) { return ((const ApRecv *)ctx)->st.playing; }

static const NetTcpOps k_ops = { tcp_accept, tcp_recv, tcp_space, tcp_event, tcp_busy };

// ---- background work: RTSP ----

// Starts the RSA operation a request needs, if any. The ANNOUNCE key is decoded in one step and
// the unwrap begun in the next (rpart 1 marks the decode as done; the reply starts it again at 0).
static AP_COLD void begin(ApRecv *a) {
    if (a->rflags & RF_BAD) {
        a->rflags |= RF_BEGUN;
        return;
    }
    if ((a->method == M_ANNOUNCE || a->method == M_SETUP || a->method == M_RECORD) && !a->rpart && ap_recv_source_busy()) {
        a->refuse = true;   // no unwrap: the reply is 453 whatever the key
        a->rflags |= RF_BEGUN;
        return;
    }
    if (a->method == M_OPTIONS && (a->rflags & RF_CHAL)) {
        a->rflags |= RF_BEGUN;
        // Apple-Response: challenge, our IPv4 address, our MAC, zero padded to 32 bytes.
        uint8_t m[32];
        memset(m, 0, sizeof m);
        if (b64_dec(a->chal, a->chal_len, m, 16) != 16) {
            a->info.err = AP_E_CHALLENGE;
            a->rflags |= RF_BAD;
            return;
        }
        net_put32(m + 16, a->net->ip);
        memcpy(m + 20, a->net->mac, 6);
        stream_off(a);   // the RSA scratch takes the ring
        if (ap_rsa_sign_begin(&a->rsa, m, sizeof m) == 0) {
            a->rsa_op = RSA_SIGN;
            a->t_rsa0 = a->now_us();
        }
    } else if (a->method == M_ANNOUNCE && a->have_key) {
        ApRsaScratch *x = scratch(a);
        if (!a->rpart) {
            stream_off(a);
            a->t_rsa0 = a->now_us();
            if (b64_dec(x->keyb64, a->key_len, (uint8_t *)x->io, AP_RSA_BYTES) != (int)AP_RSA_BYTES) {
                a->info.err = AP_E_KEY;
                a->rflags |= RF_BAD | RF_BEGUN;
                return;
            }
            a->rpart = 1;
            return;
        }
        a->rflags |= RF_BEGUN;
        a->rpart = 0;
        if (ap_rsa_oaep_begin(&a->rsa) != 0) {
            a->info.err = AP_E_KEY;
            a->rflags |= RF_BAD;
            return;
        }
        a->rsa_op = RSA_UNWRAP;
    } else {
        a->rflags |= RF_BEGUN;
    }
}

static AP_COLD void rsa_done(ApRecv *a, int st) {
    uint32_t wall = a->now_us() - a->t_rsa0;
    if (a->rsa_op == RSA_SIGN) {
        a->info.sign_us = wall;
        if (st == AP_RSA_DONE) a->rflags |= RF_SIGNED;
    } else {
        a->info.unwrap_us = wall;
        if (st == AP_RSA_DONE && a->have_iv) {
            memcpy(a->aes_key, a->rsa.key_out, 16);
            ap_aes128_dec_key(&a->aes, a->aes_key);
            a->key_ready = true;
        } else {
            a->info.err = AP_E_UNWRAP;
            a->rflags |= RF_BAD;
        }
    }
    a->rsa_op = RSA_NONE;
}

static uint16_t status_of(ApRecv *a) {
    uint8_t m = a->method, st = a->info.state;
    if (a->rflags & RF_BAD) {
        if (!a->info.err || a->method == M_NONE) a->info.err = AP_E_REQUEST;
        inc16(&a->info.bad);
        return 400;
    }
    if (m == M_NONE || m == M_GET) {
        a->info.err = AP_E_METHOD;
        return 501;
    }
    if (a->refuse) {
        a->info.err = AP_E_BUSY;
        if (a->refused < 0xFFu) a->refused++;
        return 453;
    }
    if (m == M_ANNOUNCE && !a->alac_ok) {
        a->info.err = AP_E_FORMAT;
        inc16(&a->info.bad);
        return 400;
    }
    if ((m == M_SETUP && st < AP_ST_ANNOUNCED) || (m == M_RECORD && st < AP_ST_SETUP) ||
        ((m == M_FLUSH || m == M_PAUSE) && st < AP_ST_SETUP)) {
        a->info.err = AP_E_STATE;
        return 455;
    }
    return 200;
}

// Slots past the newest packet are the stream's end (or a pause), not an underrun. Slots of packets that
// did arrive, however late, stay counted.
static void stream_ended(ApRecv *a) {
    ApStream *s = &a->st;
    int16_t tail = (int16_t)(s->play_seq - s->newest - 1u);
    if (s->run_on && s->newest_ok && tail > 0) {
        uint16_t k = (uint16_t)tail < s->run ? (uint16_t)tail : s->run;
        a->sess.n[AP_S_MISSED] -= k;
        a->sess.n[AP_S_FILL0] -= k < a->sess.n[AP_S_FILL0] ? k : a->sess.n[AP_S_FILL0];
        s->run = (uint16_t)(s->run - k);
        if (!s->run) {
            a->sess.n[AP_S_UNDERRUNS]--;
            s->run_on = false;
        }
    }
    stream_stop(a);
}

// State changes a 200 reply makes.
static void apply(ApRecv *a) {
    uint32_t now = a->now_us();
    switch (a->method) {
    case M_ANNOUNCE:
        a->info.state = AP_ST_ANNOUNCED;
        break;
    case M_SETUP:
        a->info.state = AP_ST_SETUP;
        rtp_anchor(a);
        stream_on(a);
        a->st.warm = false;
        break;
    case M_RECORD:
        if (a->info.state != AP_ST_RECORD && a->conn_first) a->info.connect_us = now - a->t_first;
        a->info.state = AP_ST_RECORD;
        break;
    case M_FLUSH:
    case M_PAUSE:
        inc16(&a->info.flushes);
        rtp_anchor(a);
        if (a->st.on) {
            stream_ended(a);
            a->st.flush_ok = (a->flush_rq & 0x80000000u) != 0;
            a->st.flush_seq = (uint16_t)a->flush_rq;
        }
        break;
    case M_SET_PARAMETER:
        if (a->vol_new) ap_recv_volume(a->info.volume_cdb);
        break;
    case M_TEARDOWN:
        a->info.state = AP_ST_IDLE;
        a->rflags |= RF_CLOSE;
        break;
    default:
        break;
    }
}

// "volume: -20.000000\r\n" into v. Returns its length.
static int volume_text(int x, char v[24]) {
    int k = 8;
    memcpy(v, "volume: ", 8);
    if (x < 0) {
        v[k++] = '-';
        x = -x;
    }
    char d[8];
    int dn = 0, w = x / 100;
    do {
        d[dn++] = (char)('0' + w % 10);
        w /= 10;
    } while (w);
    while (dn) v[k++] = d[--dn];
    v[k++] = '.';
    v[k++] = (char)('0' + x / 10 % 10);
    v[k++] = (char)('0' + x % 10);
    memcpy(v + k, "0000\r\n", 6);
    return k + 6;
}

// The reply after its head (and signature): method lines when it is a 200, the blank line, any body.
static void reply_tail(ApRecv *a, bool ok) {
    char v[24];
    int vn = 0;
    if (ok && a->method == M_OPTIONS) {
        outs(a, "Public: ANNOUNCE, SETUP, RECORD, PAUSE, FLUSH, TEARDOWN, OPTIONS, GET_PARAMETER, SET_PARAMETER, "
                "POST, GET\r\n");
    } else if (ok && a->method == M_SETUP) {
        outs(a, "Transport: RTP/AVP/UDP;unicast;mode=record;server_port=6000;control_port=6001;timing_port=6002\r\n"
                "Session: 1\r\n");
    } else if (ok && a->method == M_RECORD) {
        outs(a, "Audio-Latency: 11025\r\n");
    } else if (ok && a->method == M_GET_PARAMETER && (a->rflags & RF_WANT_VOL)) {
        vn = volume_text(a->info.volume_cdb, v);
        outs(a, "Content-Type: text/parameters\r\nContent-Length: ");
        outu(a, (uint32_t)vn);
        outs(a, "\r\n");
    }
    outs(a, "\r\n");
    if (vn) out(a, v, (uint16_t)vn);
    out_flush(a);
    // A signature mid-session borrowed the ring for its scratch; the stream comes back once it is sent.
    if (a->info.state >= AP_ST_SETUP && !a->st.on) stream_on(a);
    if (a->rflags & RF_CLOSE) {
        net_tcp_close(a->tcp);
        a->info.state = AP_ST_IDLE;
    }
    request_reset(a);
}

// Writes the owed reply, one part per step: the head, the Apple-Response of a signed OPTIONS in
// pieces of AP_SIG_PART bytes, then the tail. False while the send buffer cannot take a whole reply.
static AP_COLD bool reply(ApRecv *a) {
    if (a->rpart == 0) {
        uint16_t room = net_tcp_tx_free(a->tcp);
        if (!room && a->tcp->txl < AP_TX_BYTES) {
            request_reset(a);   // closing or closed: no reply can go out
            return true;
        }
        if (room < AP_REPLY_MAX) return false;
        uint16_t code = status_of(a);
        if (code == 200) apply(a);
        a->line_len = 0;
        outs(a, code == 200 ? "RTSP/1.0 200 OK\r\n" : code == 400 ? "RTSP/1.0 400 Bad Request\r\n"
                : code == 455 ? "RTSP/1.0 455 Method Not Valid in This State\r\n"
                : code == 453 ? "RTSP/1.0 453 Not Enough Bandwidth\r\n" : "RTSP/1.0 501 Not Implemented\r\n");
        if (a->cseq != AP_CSEQ_NONE) {
            outs(a, "CSeq: ");
            outu(a, a->cseq);
            outs(a, "\r\n");
        }
        outs(a, "Server: AirTunes/105.1\r\nAudio-Jack-Status: connected; type=analog\r\n");
        if (a->rflags & RF_CLOSE) outs(a, "Connection: close\r\n");
        if (code == 200 && a->method == M_OPTIONS && (a->rflags & RF_SIGNED)) {
            outs(a, "Apple-Response: ");
            out_flush(a);
            a->rpart = 1;
            return true;
        }
        reply_tail(a, code == 200);
        return true;
    }
    uint16_t at = (uint16_t)((a->rpart - 1u) * AP_SIG_PART);
    uint16_t n = (uint16_t)(AP_RSA_BYTES - at < AP_SIG_PART ? AP_RSA_BYTES - at : AP_SIG_PART);
    out_b64(a, ap_rsa_bytes(&a->rsa) + at, n);
    if (at + n < AP_RSA_BYTES) {
        out_flush(a);
        a->rpart++;
        return true;
    }
    outs(a, "\r\n");
    reply_tail(a, true);
    return true;
}

// ---- background work: the stream ----

static bool resend_due(const ApResend *r, uint32_t now) {
    return r->count && (r->tries == 0 || (r->tries == 1 && now - r->sent_us >= AP_RESEND_US));
}

// One resend request owed now, if any, for what is still missing: at once, then once more after AP_RESEND_US.
static void resend_poll(ApRecv *a, uint32_t now) {
    ApStream *s = &a->st;
    for (unsigned i = 0; i < AP_RESENDS; i++) {
        ApResend *r = &s->rs[i];
        if (!resend_due(r, now)) continue;
        uint16_t lo = 0, hi = 0;
        bool any = false;
        for (uint16_t k = 0; k < r->count; k++) {
            uint16_t q = (uint16_t)(r->first + k);
            int16_t dp = (int16_t)(q - s->play_seq);
            if (dp < 0 || dp >= (int16_t)AP_IDX || held(a, q)) continue;
            if (!any) lo = q;
            hi = q;
            any = true;
        }
        if (!any) {
            r->count = 0;
            continue;
        }
        uint16_t first = lo, n = (uint16_t)(hi - lo + 1u);
        uint8_t p[8] = { 0x80, 0xD5, (uint8_t)(s->rs_seq >> 8), (uint8_t)s->rs_seq, (uint8_t)(first >> 8), (uint8_t)first,
                         (uint8_t)(n >> 8), (uint8_t)n };
        if (!a->send_ctl || !a->send_ctl(p, sizeof p, a->info.peer, a->ctl_port, a->peer_mac)) return;
        s->rs_seq++;
        count(a, AP_S_RS_REQ);
        a->sess.n[AP_S_RS_ASKED] += n;
        r->sent_us = now;
        if (++r->tries >= 2) r->count = 0;
        return;
    }
}

static void fill_note(ApRecv *a) {
    ApStream *s = &a->st;
    uint16_t k = ap_recv_ring_pkts(a);
    unsigned b = k == 0 ? 0u : k == 1 ? 1u : k == 2 ? 2u : k <= 4 ? 3u : k <= 8 ? 4u : k <= 16 ? 5u : k <= 32 ? 6u : 7u;
    count(a, AP_S_FILL0 + b);
    extreme(a, AP_X_PKTS, k);
    extreme(a, AP_X_BYTES, s->used);
}

static void ppm_note(ApRecv *a, uint32_t now) {
    ApStream *s = &a->st;
    if (!s->ppm_ref && now - s->start_t < AP_PPM_REF_US) return;
    if (!s->ppm_ref) {
        s->ppm_ref = true;
        s->ref_base = s->base;
        s->ref_t = now;
        return;
    }
    uint32_t dt = now - s->ref_t;
    if (dt >= AP_PPM_REF_US) a->sess.ppm_x100 = (int32_t)(-(int64_t)(s->base - s->ref_base) * 100000000 / (int64_t)dt);
    // dt is a 32-bit us span: move the reference long before it wraps (71.6 min).
    if (dt >= AP_PPM_SPAN_US) {
        s->ref_base = s->base;
        s->ref_t = now;
    }
}

static uint32_t flen(const ApRecv *a) { return a->alac_ok ? a->alac.frame_len : AP_FRAMES; }

// The packet due next leaves the ring: played (handed to the playout) or missed.
static AP_HOT_FLASH(16) void consumed(ApRecv *a, bool played, uint32_t ts) {
    ApStream *s = &a->st;
    uint16_t seq = s->play_seq;
    fill_note(a);   // the ring as the packet falls due, that packet included
    slot_drop(a, seq);
    if (played) {
        count(a, AP_S_PLAYED);
        if (s->run_on) extreme(a, AP_X_RUN, s->run);
        s->run_on = false;
    } else if (s->locked || s->warm) {   // only the session's first settling is exempt, not a restart
        count(a, AP_S_MISSED);
        if (!s->run_on) {
            count(a, AP_S_UNDERRUNS);
            s->run_on = true;
            s->run = 0;
        }
        s->run++;
    }
    s->play_seq++;
    s->play_ts = ts + flen(a);
    if ((int32_t)(s->play_ts - s->map_ts) > (int32_t)(2u * AP_REANCHOR)) {
        // Keeps board-time offsets inside 32 bits: the anchor moves by ten seconds on both clocks.
        s->map_ts += AP_REANCHOR;
        s->map_t += (uint32_t)ts_us(AP_REANCHOR);
    }
    uint32_t now = a->now_us();
    if ((s->play_seq & 127u) == 0 && now - s->last_rx < 100000u) ppm_note(a, now);
}

bool RADIO_HOT_RAM(ap_recv_ready)(const ApRecv *a) {
    const ApStream *s = &a->st;
    uint16_t seq = s->play_seq;
    if (!s->playing || !(s->have & s->dec & bit(seq))) return false;
    return ((const ApRec *)(const void *)ring_p(a, slot_off(s, seq)))->seq == seq;
}

AP_HOT_FLASH(15) int ap_recv_take(ApRecv *a, uint8_t *dst, uint16_t cap, uint32_t min_ts, uint32_t *ts) {
    ApStream *s = &a->st;
    if (!ap_recv_ready(a)) return 0;
    ApRec *r = held(a, s->play_seq);
    uint16_t n = r->len & AP_REC_LEN;
    uint32_t t = r->ts;
    if ((int32_t)(t + flen(a) - min_ts) <= 0 || n + ALAC_PAD > cap) {
        consumed(a, false, t);
        return -1;
    }
    ring_get(a, dst, pay_at(a, slot_off(s, s->play_seq), 0), n);
    memset(dst + n, 0, ALAC_PAD);
    consumed(a, true, t);
    *ts = t;
    return n;
}

void ap_recv_giveup(ApRecv *a) {
    ApStream *s = &a->st;
    if (!s->playing) return;
    if (held(a, s->play_seq)) count(a, AP_S_DEC_LATE);
    consumed(a, false, s->play_ts);
}

uint32_t ap_recv_due_of(const ApRecv *a, uint32_t ts) { return due_of(&a->st, ts); }

uint32_t ap_recv_ts_at(const ApRecv *a, uint32_t t) {
    const ApStream *s = &a->st;
    int32_t us = (int32_t)(t - s->map_t - (uint32_t)s->base - s->lat_us);
    return s->map_ts + (uint32_t)(int32_t)((int64_t)us * 44100 / 1000000);
}

// No audio for AP_IDLE_US: the stream has ended (anything still held is long past its time).
static void idle_check(ApRecv *a, uint32_t now) {
    ApStream *s = &a->st;
    if (s->playing && now - s->last_rx >= AP_IDLE_US) stream_ended(a);
}

static void proof_check(ApRecv *a, const uint8_t *p, uint32_t now) {
    if (!reached(now, a->st.proof_due)) return;
    a->st.proof_due = now + AP_PROOF_US;
    // ALAC frame header: stereo element tag (or mono), 12 unused bits zero.
    bool ok = (p[0] == 0x20u || p[0] == 0x00u) && p[1] == 0 && (p[2] & 0xE0u) == 0;
    inc16(ok ? &a->rtp.proofs_ok : &a->rtp.proofs_bad);
}

// The next packet to decrypt: the earliest held and not yet decrypted, from the one due next.
static bool dec_pick(ApRecv *a) {
    ApStream *s = &a->st;
    uint64_t m = s->have & ~s->dec;
    if (!m) return false;
    unsigned r = s->play_seq & (AP_IDX - 1u);
    uint64_t ahead = m & ~(bit(s->play_seq) - 1u);   // slots from the one due next to the index end
    unsigned k = ctz64(ahead ? ahead : m);
    s->dec_seq = (uint16_t)(s->play_seq + ((k - r) & (AP_IDX - 1u)));
    s->dec_blk = 0;
    memcpy(s->dec_iv, a->iv, 16);
    s->dec_busy = true;
    return true;
}

// One unit: up to AP_AES_RUN blocks of the packet in progress (whole blocks only; the tail stays plain).
static void dec_unit(ApRecv *a, uint32_t now) {
    ApStream *s = &a->st;
    ApRec *r = held(a, s->dec_seq);
    if (!r) {
        s->dec_busy = false;
        return;
    }
    uint16_t blocks = (uint16_t)((r->len & AP_REC_LEN) / 16u), off = slot_off(s, s->dec_seq);
    uint32_t n = blocks - s->dec_blk < AP_AES_RUN ? blocks - s->dec_blk : AP_AES_RUN;
    if (n) {
        uint16_t at = pay_at(a, off, 16u * s->dec_blk), run = ring_run(s, at);
#if AP_PROF_ON
        uint32_t c0 = ap_prof_now();
#endif
        if (run >= 16u) {   // the blocks up to the end of the span, in one call
            uint32_t fit = run / 16u;
            if (n > fit) n = fit;
            ap_aes128_cbc_dec(&a->aes, s->dec_iv, ring_p(a, at), n);
        } else {   // a block across a span end
            uint8_t b[16];
            n = 1;
            ring_get_split(a, b, at, 16u);
            ap_aes128_cbc_dec(&a->aes, s->dec_iv, b, 1);
            ring_put_split(a, at, b, 16u);
        }
#if AP_PROF_ON
        ap_prof.aes_cyc += ap_prof_now() - c0;
        ap_prof.aes_blocks += n;
#endif
        s->dec_blk = (uint16_t)(s->dec_blk + n);
    }
    if (s->dec_blk >= blocks) {
        s->dec |= bit(s->dec_seq);
        s->dec_busy = false;
        count(a, AP_S_DECRYPTED);
        if ((r->len & AP_REC_LEN) >= 3u) proof_check(a, ring_p(a, pay_at(a, off, 0)), now);   // 4-aligned: never split
    }
}

static bool dec_owed(const ApRecv *a) { return a->key_ready && a->st.playing && (a->st.have & ~a->st.dec) != 0; }

AP_HOT_FLASH(05) bool ap_recv_due(const ApRecv *a, uint32_t now) {
    const ApStream *s = &a->st;
    if (s->raw) return true;
    if (s->playing && reached(now, s->last_rx + AP_IDLE_US)) return true;
    for (unsigned i = 0; i < AP_RESENDS; i++)
        if (resend_due(&s->rs[i], now)) return true;
    return false;
}

// Mirrors ap_recv_due() term by term; with no timer it looks again in AP_RESEND_US.
uint32_t ap_recv_next_us(const ApRecv *a, uint32_t now) {
    const ApStream *s = &a->st;
    if (s->raw) return now;
    uint32_t at = now + AP_RESEND_US;
    if (s->playing && (int32_t)(s->last_rx + AP_IDLE_US - at) < 0) at = s->last_rx + AP_IDLE_US;
    for (unsigned i = 0; i < AP_RESENDS; i++) {
        const ApResend *r = &s->rs[i];
        if (!r->count) continue;
        uint32_t t = r->tries == 0 ? now : r->sent_us + AP_RESEND_US;
        if ((int32_t)(t - at) < 0) at = t;
    }
    return reached(now, at) ? now : at;
}

bool ap_recv_playing(const ApRecv *a) { return a->st.playing; }

AP_HOT_FLASH(04) bool ap_recv_busy(const ApRecv *a) {
    return a->rsa_op != RSA_NONE || a->rq == RQ_REPLY || dec_owed(a) || ap_recv_due(a, a->now_us()) ||
           (a->play && ap_play_wants(a->play, a));
}

#if AP_PROF_ON
static void prof_unit(unsigned b, bool first, uint32_t cyc) {
    ap_prof.cyc[b][first] += cyc;
    ap_prof.n[b][first]++;
    if (cyc > ap_prof.worst[b][first]) ap_prof.worst[b][first] = cyc;
}
#endif

static void unit_note(ApRecv *a, unsigned kind, uint32_t us) {
    uint16_t v = (uint16_t)(us > 0xFFFFu ? 0xFFFFu : us);
    if (v > a->unit_worst[kind]) a->unit_worst[kind] = v;
}

AP_HOT_FLASH(03) bool ap_recv_step(ApRecv *a, uint32_t deadline_us) {
#if AP_PROF_ON
    uint32_t pc0 = ap_prof_now(), pun = 0;
    bool punits = false;
#endif
    uint32_t t0 = a->now_us();
    unsigned kind = AP_U_PLAY;
    bool played = false, aes = false;
    if (a->rsa_op != RSA_NONE) {
        kind = AP_U_RSA;
        int st = ap_rsa_step(&a->rsa, deadline_us);
        if (st != AP_RSA_BUSY) rsa_done(a, st);
    } else if (a->rq == RQ_REPLY && !(a->rflags & RF_BEGUN)) {
        kind = AP_U_BEGIN;
        begin(a);
    } else if (a->rq == RQ_REPLY && reply(a)) {
        kind = AP_U_REPLY;
    } else {
        idle_check(a, t0);
        resend_poll(a, t0);
        // Units by priority (intake, playout, one decryption block), each judged by the last cost of its
        // kind (bg_job.h) against the slice: a step ends within AP_SLICE_US plus one unit's excess.
        uint32_t end = t0 + AP_SLICE_US;
        if ((int32_t)(deadline_us - end) < 0) end = deadline_us;
        bool first = a->now_us() - t0 < 10u;
#if AP_PROF_ON
        punits = true;
#endif
        for (;;) {
            unsigned u = a->st.raw ? AP_UNIT_INTAKE
                       : a->play && ap_play_wants(a->play, a) ? AP_UNIT_PLAY
                       : a->key_ready && (a->st.dec_busy || dec_pick(a)) ? AP_UNIT_DEC : AP_UNIT_N;
            if (u == AP_UNIT_N) break;
            uint32_t u0 = a->now_us();
            if (!first && (int32_t)(u0 + a->est_us[u] - end) > 0) break;
#if AP_PROF_ON
            bool pf = pun == 0;
            uint32_t uc0 = ap_prof_now();
#endif
            first = false;
            bool ran = true;
            if (u == AP_UNIT_INTAKE) intake_one(a);
            else if (u == AP_UNIT_PLAY) ran = ap_play_unit(a->play, a);
            else dec_unit(a, u0);
#if AP_PROF_ON
            {
                static const uint8_t k_kind[AP_UK_N] = { AP_PROF_TAKE, AP_PROF_RICE, AP_PROF_OUT, AP_PROF_ZERO,
                                                         AP_PROF_GIVEUP };
                unsigned pb = u == AP_UNIT_INTAKE ? AP_PROF_INTAKE : u == AP_UNIT_DEC ? AP_PROF_AES
                            : !ran ? AP_PROF_ZERO : a->play->kind == AP_UK_DEC ? ap_prof.bucket : k_kind[a->play->kind];
                prof_unit(pb, pf, ap_prof_now() - uc0);
                pun++;
            }
#endif
            uint32_t d = a->now_us() - u0;
            if (!ran) break;
            if (u == AP_UNIT_PLAY) {
                ApPlayStats *ps = &a->play->st;
                ps->units++;
                ps->unit_us += d;
                if (d > ps->unit_worst_us) ps->unit_worst_us = d;
                uint16_t dk = (uint16_t)(d > 0xFFFFu ? 0xFFFFu : d);
                if (dk > ps->kind_worst_us[a->play->kind]) ps->kind_worst_us[a->play->kind] = dk;
            }
            a->est_us[u] = (uint16_t)(d > 0xFFFFu ? 0xFFFFu : d);
            played |= u == AP_UNIT_PLAY;
            aes |= u == AP_UNIT_DEC;
        }
        if (aes && !played) kind = AP_U_AES;
    }
    uint32_t el = a->now_us() - t0;
#if AP_PROF_ON
    ap_prof.last_step = ap_prof_now() - pc0;
    ap_prof.step_cyc += ap_prof.last_step;
    if (!punits) ap_prof.other_steps++;
    else ap_prof.unit_hist[pun < 4u ? pun : pun < 8u ? 4u : 5u]++;
#endif
    unit_note(a, kind, el);
    a->job_us += el;
    a->steps++;
    if (el > AP_STEP_OVER_US) a->steps_over++;
    if (el > a->info.job_worst_us) a->info.job_worst_us = (uint16_t)(el > 0xFFFFu ? 0xFFFFu : el);
    return !ap_recv_busy(a);
}

// ---- radio pass ----

AP_HOT_FLASH(31) bool ap_recv_udp(ApRecv *a, const NetUdpRx *u) {
    if (u->dport < AP_PORT_AUDIO || u->dport > AP_PORT_TIMING) return false;
    ApRtpStats *r = &a->rtp;
    if (a->info.state < AP_ST_SETUP || u->src != a->info.peer) {
        inc16(&r->foreign);
        return true;
    }
    const uint8_t *d = u->data;
    if (u->dport == AP_PORT_CONTROL) {
        inc16(&r->control);
        uint8_t pt = u->len >= 4u ? (uint8_t)(d[1] & 0x7Fu) : 0u;
        if (pt == 0x54u && u->len >= 20u)
            capture(a, d + 4, 4, net_be32(d + 16), 0, AP_REC_SYNC);
        else if (pt == 0x56u && u->len >= 16u && (d[4] & 0xC0u) == 0x80u)
            capture(a, d + 16, (uint16_t)(u->len - 16u), net_be32(d + 8), net_be16(d + 6), AP_REC_RS);
        return true;
    }
    if (u->dport == AP_PORT_TIMING) {
        inc16(&r->timing);
        return true;
    }
    if (u->len < 12u || (d[0] & 0xC0u) != 0x80u) {
        inc16(&r->foreign);
        return true;
    }
    r->packets++;
    r->bytes += u->len;
    rate_win_add(&a->rate, a->now_us(), u->len - 12u);
    capture(a, d + 12, (uint16_t)(u->len - 12u), net_be32(d + 4), net_be16(d + 2), 0);
    return true;
}

// ---- owner ----

void ap_recv_clear(ApRecv *a) {
    memset(&a->rtp, 0, sizeof a->rtp);
    ApInfo *i = &a->info;
    i->sign_us = i->unwrap_us = i->connect_us = i->discarded = 0;
    i->requests = i->bad = i->sessions = i->flushes = i->job_worst_us = 0;
    memset(a->unit_worst, 0, sizeof a->unit_worst);
    a->job_us = a->steps = a->steps_over = 0;
    a->refused = 0;
    stats_fresh(&a->sess);
    stats_fresh(&a->cum);
}

void ap_recv_stats(const ApRecv *a, bool cum, ApStreamStats *out) {
    if (!cum) {
        *out = a->sess;
        return;
    }
    *out = a->cum;
    if (a->sess_live) stats_merge(out, &a->sess);
}

void ap_recv_start(ApRecv *a) {
    NetTcp *t = a->tcp;
    const NetIf *n = a->net;
    const ApRsaKey *k = a->key;
    uint32_t (*now)(void) = a->now_us;
    void (*kick)(void) = a->kick;
    bool (*send)(const uint8_t *, uint16_t, uint32_t, uint16_t, const uint8_t *) = a->send_ctl;
    uint8_t *u = a->u, *u2 = a->u2;
    uint16_t cap = a->u_cap, cap2 = a->u2_cap, lat = a->lat_ms;
    struct ApPlay *play = a->play;
    memset(a, 0, offsetof(ApRecv, tx));
    for (unsigned u = 0; u < AP_UNIT_N; u++) a->est_us[u] = AP_SLICE_US;   // unmeasured: a slice of its own
    a->tcp = t;
    a->net = n;
    a->key = k;
    a->now_us = now;
    a->kick = kick;
    a->send_ctl = send;
    a->u = u;
    a->u_cap = cap;
    a->u2 = u2;
    a->u2_cap = cap2;
    a->lat_ms = lat;
    a->play = play;
    stats_fresh(&a->sess);
    stats_fresh(&a->cum);
    session_reset(a);
    ApRsaScratch *x = scratch(a);
    ap_rsa_init(&a->rsa, k, &x->work, x->io, now);
    net_tcp_listen(t, 0, AP_PORT_RTSP, &k_ops, a, a->tx, AP_TX_BYTES);
}

void ap_recv_adopt(ApRecv *a, const uint8_t *head, uint16_t n) {
    NetTcp *t = a->tcp;
    if (t->state != TCP_ESTABLISHED || t->li != 0 || t->lport != AP_PORT_RTSP) return;
    tcp_event(a, t, TCP_EV_OPEN, 0);
    if (n) tcp_recv(a, t, head, n);
}

void ap_recv_stop(ApRecv *a) {
    net_tcp_listen(a->tcp, 0, 0, NULL, NULL, NULL, 0);
    session_end(a);
}
