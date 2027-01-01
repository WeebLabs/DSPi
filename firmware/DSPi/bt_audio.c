/*
 * bt_audio.c: see bt_audio.h. The host's working memory is its own .bss, held behind every input;
 * while Bluetooth is the input, the playout holds the input capture arena
 * ("Bluetooth audio" in current_architecture.md).
 */
#include "bt_audio.h"

#include <string.h>
#include "config.h"
#include "control_surfaces_display.h"
#include "control_surfaces_text.h"
#include "audio_input.h"
#include "input_capture_arena.h"
#include "audio_pipeline.h"
#include "dsp_pipeline.h"
#include "input_servo.h"
#include "input_source_names.h"
#include "limiter.h"
#include "notify.h"
#include "output_latency.h"
#include "usb_audio.h"
#include "usb_descriptors.h"
#include "wireless.h"
#ifdef DSPI_BT_SOURCE
#include "adat_output.h"
#include "radio/bt_both.h"
#include "radio/bt_resume.h"
#include "radio/bt_duo.h"
#include "radio/bt_tap.h"
#ifndef DSPI_BT_DUO
#error "DSPI_BT_SOURCE builds hold two hosts: DSPI_BT_DUO goes with it"
#endif
#endif
#include "radio/bt_auto.h"
#include "radio/bt_le.h"
#include "radio/ctrl_radio.h"
#include "radio/bt_play.h"
#include "radio/bt_prof.h"
#include "radio/codec_ovl.h"
#include "radio/radio_boot.h"
#include "radio/radio_ram.h"
#include "radio/sbc_dec.h"
#include "radio/wl_share.h"
#if defined(DSPI_RADIO_AIRPLAY)
#include "airplay.h"
#endif
#if defined(DSPI_RADIO_VBAN)
#include "vban.h"
#endif
#ifdef DSPI_BT_PROF
#include "hardware/clocks.h"
#endif
#ifdef DSPI_BT_AAC
#include <stddef.h>
#include "codec_stream.h"
#endif
#ifdef DSPI_RADIO_BENCH
#include "pico/time.h"
#include "radio/sbc_tone_frames.h"
#endif
#if defined(DSPI_RADIO_BENCH) && defined(DSPI_BT_AAC)
#include "aac_bench_frames.h"
#endif
#if defined(DSPI_RADIO_BENCH) && defined(DSPI_BT_APTX)
#include "aptx_inj_frames.h"   // tools/aptx_test bench_music48.aptx_hd and .aptx, the aptX injector's vectors
#endif

#ifdef DSPI_BT_SOURCE
// What a host's callbacks get as ctx: which host asks, and its pairing not yet written.
typedef struct {
    bool     hp;             // the headphone host's
    bool     bond_pending;
    uint8_t  bond[RADIO_STORE_BOND_LEN];
} BtSide;
#endif
typedef struct {
    BtLink   link;
    BtHost   host;           // the phone's: the input, and with it the controller's set-up and BLE control
#ifdef DSPI_BT_SOURCE
    BtHost   hp;             // the headphones': the output. Runs while duo.hp is set
    BtDuo    duo;
    BtSide   in, out;
#else
    bool     bond_pending;
    uint8_t  bond[RADIO_STORE_BOND_LEN];
#endif
} BtLease;
static BtLease s_lease;

// The playout span ends 4,960 B short of the arena: depth and headroom were tuned on this span,
// and a longer ring raises the RP2040 depth at 48 kHz. The tail stays unused.
#define BT_SEL_END ((uint32_t)sizeof(InputCaptureArena) - 4960u)

#ifdef DSPI_RADIO_BENCH
typedef struct {
    uint8_t  mode;                 // 0 off, 1 44.1 kHz, 2 48 kHz; 3 and 4 the same with the phone pattern
    uint8_t  jitter_ms;
    int16_t  ppm;
    uint16_t stall_ms;             // every 10 s, packets held this long then sent at once
    uint16_t ix;                   // next tone frame
    uint32_t dur_ns, rng, sent;
    uint64_t t0_us, ideal_ns, release_us;
} BtInject;
// Bench .bss, not the arena span, so bench builds keep the release ring size.
static BtInject s_inj;
static struct {
    uint32_t slices, steps, long_slices;   // long: past 100 us
    uint16_t worst_step;
    uint16_t worst_kind[4];                // AAC: table chunk, frame begin, decoder step, output run
    uint16_t over_kind[4];                 // of those, steps past 60 us
    uint32_t n_kind[4], us_kind[4];
    uint32_t worst_at[4];                  // frames begun when each worst came
    uint16_t over_first, over_all;         // steps past 60 us that opened their slice, and all of them
    uint32_t us;                           // all decode-ahead slices
    uint32_t worst_tag;                    // decoder state before the worst decoder step (DIAG.BT_AAC_INJECT page 1)
} s_dec;
#endif

#if defined(DSPI_RADIO_BENCH) && defined(DSPI_BT_AAC)
#define BT_INJ_AAC 5u        // s_inj.mode while the AAC injector runs (DIAG.BT_AAC_INJECT)
#define BT_INJ_APTX 6u       // ...and while the aptX injector runs (DIAG.BT_APTX_INJECT)
#define AINJ_RTP   12u
#define AINJ_MTU   1000u     // our L2CAP media MTU: a longer element takes two packets, as a phone must send it
enum { AINJ_FRAG = 1, AINJ_PHONE = 2, AINJ_PCM = 4, AINJ_NOIRQ = 8, AINJ_RUN = 16, AINJ_TSMP = 32, AINJ_SBC = 64,
       AINJ_APTX_LO = 128 };   // 8, 16: A/B options; 128: the aptX injector sends plain aptX
#define AINJ_REC_US  1000000u   // an underrun's recovery is judged against this; the lowest fill is then
#define AINJ_POST_US 5000000u   // watched for this long, from AINJ_REC_US after the recovery
typedef struct {
    uint8_t  vec, flags;
    uint16_t drop;                    // every drop-th packet is lost, 0 none
    uint8_t  burst, burst_left;       // every 10 s, burst consecutive packets lost; still to lose
    uint32_t burst_per;               // the 10 s period of the last burst
    uint32_t rec_seen, rec_at;        // underruns seen; when the one being recovered from began, 0 none
    uint32_t rec_n, post_from, post_min;   // recoveries, the next post-recovery watch start and its lowest fill
    uint16_t rec_max_ms, rec_late;    // longest recovery; recoveries past AINJ_REC_US
    uint16_t seq, first, frames;      // RTP sequence; the vector's first record and its frame count
    uint32_t ts, off, beg;            // RTP time; next record's byte offset, and the vector's first
    uint32_t pkts, lost, elems, frags, bytes;
    uint32_t t0_us;
    uint32_t smp_n;                   // fill samples taken while running, one per delivery point
    uint64_t used_sum, fill_sum;
    uint32_t fill_min, fill_max;
    uint16_t used_min, used_max;
    uint32_t inl_n, inl_us, inl_steps;   // pulls that ran decode steps, their time and steps
    uint16_t inl_max_us, pad;
    uint8_t  pkt[AINJ_MTU];
} BtAacInj;
static BtAacInj s_ainj;
#endif

// The playout's arena span while Bluetooth is the input (INPUT_ARENA_WIRELESS).
typedef struct {
#ifndef DSPI_BT_AAC
    BtPlay   play;
#endif
    uint32_t win_us, cpu_us;       // decode, delivery and servo tick time in the current second
    uint16_t waits, inline_dec;    // deliveries that waited for decode, and those that had to decode
    uint16_t cpu_permille, worst_dec_us, worst_deliver_us;
    int16_t  peak, peak_shown;     // output peak (PCM16) this second and the last
    uint16_t gap_us;               // a pull gap past this goes to pull_gap(); 0 while the lock handshake prefills
    uint32_t pull_us;              // the last pull
    uint32_t drain_us;             // when the audio the handshake's drain discarded would have played out
#ifdef DSPI_BT_AAC
    BtPlay   play;                 // last: an AAC stream's span starts at its SBC tail
#endif
} BtSel;
#define BT_SEL_RING_OFF ((sizeof(BtSel) + 7u) & ~7u)
// The ring size is what the headroom runs measured; a field that grows the span costs a frame on RP2040.
_Static_assert(BT_SEL_RING_OFF == ((sizeof(BtPlay) + 32u + 7u) & ~7u), "BtSel grew past its padding");
_Static_assert(BT_SEL_RING_OFF + 16u * (BT_PLAY_FRAME_MAX + 2u) <= BT_SEL_END && !(BT_SEL_END & 7u),
               "Bluetooth playout fits the arena");
#if DSPI_CODEC_OVL
_Static_assert(BT_SEL_END == sizeof(InputCaptureArena) - CODEC_OVL_TAIL, "the code overlays link at the span's end");
#endif
_Static_assert(BT_PLAY_LOST_UNSURE == BT_LOST_UNSURE, "loss reports pass straight through");

#ifdef DSPI_BT_AAC
// An AAC stream's span (bluetooth_aac_plan.md 4.3): decoder, stage and state over the playout's SBC
// tail and SBC ring, then its own ring to BT_SEL_END. Layout table: current_architecture.md "Memory Layout".
#define BT_AAC_DEC   ((offsetof(BtSel, play) + offsetof(BtPlay, cur) + 7u) & ~7u)
#define BT_AAC_STG   (BT_AAC_DEC + ((sizeof(AacDec) + 7u) & ~7u))
#define BT_AAC_STATE (BT_AAC_STG + BT_PLAY_AAC_STG * 4u)
#define BT_AAC_RING  ((BT_AAC_STATE + sizeof(BtAac) + 7u) & ~7u)
_Static_assert(offsetof(BtSel, play) + sizeof(BtPlay) == sizeof(BtSel), "play must be BtSel's last member");
_Static_assert(sizeof(AacDec) == 13200u, "AAC decoder state over its plan 4.3 share");
_Static_assert(BT_AAC_RING <= 15808u && BT_SEL_END - BT_AAC_RING >= 12000u, "AAC fixed part and ring (plan 4.3)");
_Static_assert(BT_SEL_END - BT_AAC_RING >= 6u * (BT_PLAY_AAC_MAX + 2u) && BT_SEL_END - BT_AAC_RING <= 0xFFF0u,
               "AAC ring holds several of the largest elements");
_Static_assert(BT_PLAY_AAC_BEGIN == BT_AAC_BEGIN && BT_PLAY_AAC_GAP == BT_AAC_GAP && BT_PLAY_AAC_ABORT == BT_AAC_ABORT &&
               BT_PLAY_AAC_LOST == BT_AAC_LOST && BT_PLAY_AAC_UNSURE == BT_AAC_UNSURE, "media_aac flags pass straight through");
#endif

#ifdef DSPI_BT_APTX
// An aptX or aptX HD stream's span: stage, state and ring over the same SBC tail; its kernel copy in the arena's
// tail past BT_SEL_END, its decoder and tables in codec_dec. Layout: current_architecture.md "Memory Layout".
#define BT_APTX_STG   BT_AAC_DEC
#define BT_APTX_STATE (BT_APTX_STG + BT_PLAY_APTX_STG * 8u)
#define BT_APTX_RING  ((BT_APTX_STATE + sizeof(BtAptx) + 7u) & ~7u)
#define BT_APTX_SYN   47u   // decoder delay, samples: half of each QMF stage's 32-tap prototype, 15.5 + 2 x 15.5
_Static_assert(BT_APTX_RING <= 4096u && BT_SEL_END - BT_APTX_RING <= 0xFFF0u &&
               BT_SEL_END - BT_APTX_RING >= 400u * (BT_PLAY_APTX_REC + 2u), "aptX HD ring");
#endif

#define DECODE_SLICE_US 60u        // no further step past this, judged by the last: keeps slices under 100 us
#define DECODE_START    32u        // stage room (samples) that starts a slice: fewer, longer slices
#ifdef DSPI_BT_AAC
// AAC steps differ by kind: a 9 us output run can precede a 60 us frame begin, so the last step is no
// guide. No AAC step starts past this, which holds a slice to it plus the longest step.
#define DECODE_OPEN_US  40u
#define SLICE_SHUT(p, el) ((p)->aac && (el) > DECODE_OPEN_US)
#else
#define SLICE_SHUT(p, el) false
#endif
#define BT_PREFILL_MAX_US 500000u   // a handshake prefill still open past this ends anyway
#define BT_SETTLE_US      400000u   // a flash restart fills past the phone's catch-up (~200 ms) and a long gap

enum { B_ADDR = RADIO_BOND_ADDR, B_KEY = RADIO_BOND_KEY, B_TYPE = RADIO_BOND_TYPE, B_SEQ = RADIO_BOND_SEQ };

static BtLease   *s_bt;       // &s_lease while the host is held, NULL when none
static BtSel     *s_sel;      // the playout, NULL unless Bluetooth is the input
static RadioBoot *s_rb;
static uint8_t    s_cfg;
static bool       s_le_on;    // BLE control (RADIO.CTRL_CONFIG): holds the lease without the sink
static uint16_t   s_starts;   // stream starts already followed
static uint16_t   s_auto_seen;   // stream starts auto_switch() already saw
static uint32_t   s_skip_seen;   // slot 0's skipped frames as skip_trueup() last saw them
static int32_t    s_ahead;       // samples pull_gap() dropped that no skip has matched yet
static bool       s_armed;       // a lock handshake finished on this stream: only then is a stop or skip owed
static uint8_t    s_settle;      // after bt_audio_flash_restart(): 1 waits for a packet, 2 times the settle, 3 settled
static uint32_t   s_settle_us, s_settle_depth;   // when the settle ends (or ended), and the depth it withholds
static uint32_t   s_rs_us, s_rs_pushed, s_rs_ovf, s_rs_trim;   // at the restart: time, frames in, drop counts
static int32_t    s_rs_q;        // samples queued at the restart and in slot 0's ring
static uint16_t   s_dr_play;     // the playout's share of the sink delay when last measured, 0.1 ms; 0 none yet
static uint8_t    s_rc_last, s_rc_sent;   // RADIO.BT_REMOTE: the last action asked, and presses sent
static uint8_t    s_ret;         // the input the auto switch left, plus one (BT_AUTO_NONE): RAM only
static BtNote     s_note;
#ifdef DSPI_BT_SOURCE
static bool       s_send;        // the output is on (RADIO.BT_SOURCE)
static bool       s_lent;        // the ADAT output's ring is the headphone host's send reserve
static uint8_t    s_hp[6];       // the headphones to send to, zeros none
#define OUT_ON() s_send
#define PHONE_PLAYS(h) ((h) && PLAYING(h))
#define PLAYING(h) ((h)->av.state == BT_AV_STREAMING || ((h)->ops.source && (h)->connected && (h)->src.claim))   // a rate change too
#else
#define OUT_ON() false
#define PHONE_PLAYS(h) bt_audio_streaming()
#define PLAYING(h) ((h)->av.state == BT_AV_STREAMING)
#endif
#ifdef DSPI_BT_AAC
static bool       s_aac_on = true;   // RADIO.BT_AAC_CONFIG as stored
#ifdef DSPI_BT_APTX
static bool       s_aptx_on = true;  // RADIO.BT_APTX_CONFIG as stored
#ifdef DSPI_BT_SOURCE
#define APTX_OFFERED() bt_both_aptx(s_aptx_on, OUT_ON())
#else
#define APTX_OFFERED() s_aptx_on
#endif
static uint8_t    s_aptx_refused;    // aptX streams codec_dec or the kernel's room refused (saturates)
#endif
static uint8_t    s_aac_note = 0xFFu;   // the last NOTIFY_EVT_BT_AAC sent: enable, then codec in the high nibble
#endif

#ifdef DSPI_RADIO_BENCH
// DIAG.BT_HEADROOM wValue 2: the last BT_TRACE_N playout moves (layout in pages/diag.def).
#define BT_TRACE_N 8u
typedef struct {
    uint8_t  path, seq;      // 1 pull gap at a pull, 2 at a push, 3 handshake, 4 outputs' skip settled, 5 flash restart
    uint16_t fill_a, fill_b; // gap: cover us; handshake: fill before the drain, prefilled; skip: skipped, estimated;
                             // restart: queued and ring at the restart, ring prefilled
    uint16_t pad;
    uint32_t us;             // gap length, or drain to start
    int32_t  moved;          // samples moved (> 0 dropped)
} BtTraceEv;
static BtTraceEv s_trace[BT_TRACE_N];
static uint32_t  s_trace_n;
static uint16_t  s_drain_fill;
static void bt_trace(uint8_t path, uint32_t us, uint32_t a, uint32_t b, int32_t moved) {
    BtTraceEv *e = &s_trace[s_trace_n % BT_TRACE_N];
    e->path = path;
    e->seq = (uint8_t)s_trace_n++;
    e->fill_a = (uint16_t)(a > 0xFFFFu ? 0xFFFFu : a);
    e->fill_b = (uint16_t)(b > 0xFFFFu ? 0xFFFFu : b);
    e->pad = 0;
    e->us = us;
    e->moved = moved;
}
#define BT_TRACE(...) bt_trace(__VA_ARGS__)
#define BT_HR(x) x
#else
#define BT_TRACE(...) ((void)0)
#define BT_HR(x)
#endif
volatile bool     bt_audio_live;
volatile bool     bt_audio_on_input;
volatile uint16_t bt_audio_cpu_q8;
#ifdef DSPI_BT_SOURCE
volatile uint16_t bt_src_cpu_q8;
#endif

static BtSel *sel_mem(void) { return (BtSel *)(void *)&input_capture_arena; }

// A Wi-Fi stream (AirPlay or VBAN) refuses AVDTP Start (BT_AF_AIRPLAY_PLAYING); idle, they run side by side.
static inline bool airplay_plays(void) {
#if defined(DSPI_RADIO_VBAN)
    return airplay_playing() || vban_playing();
#elif defined(DSPI_RADIO_AIRPLAY)
    return airplay_playing();
#else
    return false;
#endif
}

// Inlined for the RAM poll gate. A lease held for BLE control alone (sink off) is never reachable for audio.
static inline __attribute__((always_inline)) bool reachable(void) {
    return wl_share_bt_reachable((s_cfg & BT_CFG_ON) != 0, (s_cfg & BT_CFG_AUTO_SWITCH) != 0,
                                 active_input_source == INPUT_SOURCE_BLUETOOTH ||
                                     (input_source_change_pending && pending_input_source == INPUT_SOURCE_BLUETOOTH));
}

#ifdef WL_SHARE_WIFI_STREAMS
static WlHold s_wifi;   // classic scans held off around a Wi-Fi audio stream (wl_share.h)
#ifdef DSPI_BT_SOURCE
static WlHold s_wifi_hp;   // the same, for the headphones' link
#endif
#endif
// Inlined for the RAM poll gate.
static inline __attribute__((always_inline)) bool wifi_hold(uint32_t now) {
#ifdef WL_SHARE_WIFI_STREAMS
    return wl_share_hold_on(&s_wifi, now);
#else
    (void)now;
    return false;
#endif
}

bool bt_audio_wifi_hold(void) { return wifi_hold(time_us_32()); }

static inline __attribute__((always_inline)) bool lease_wanted(void) {
#ifdef DSPI_BT_SOURCE
    return bt_both_lease((s_cfg & BT_CFG_ON) != 0, s_send, s_le_on);
#else
    return wl_share_bt_lease((s_cfg & BT_CFG_ON) != 0, s_le_on);
#endif
}

_Static_assert(BT_CFG_DISCOVERABLE == BT_SCAN_INQUIRY << 1 && BT_CFG_CONNECTABLE == BT_SCAN_PAGE << 1,
               "bt_cfg scan bits sit one above Write_Scan_Enable's");
static inline __attribute__((always_inline)) uint8_t scan_want(bool reach) {
    return reach ? (uint8_t)((s_cfg >> 1) & (BT_SCAN_INQUIRY | BT_SCAN_PAGE)) : 0u;
}

#ifdef DSPI_BT_SOURCE
static BtResume s_resume;         // the phone to tell to play again after Bluetooth started over
static volatile bool s_chosen;    // an input was chosen by hand since the last look
static uint8_t s_last_phone[6];   // connected last since power-on: the first to be called

// The pairings as both hosts see them (radio/bt_both.h).
static BtBonds bonds(void) {
    const RadioStoreRec *r = wireless_store();
    return (BtBonds){ .bonds = r ? r->bonds : NULL, .hp = s_hp, .last = s_last_phone,
                      .pend_in = s_lease.in.bond_pending ? s_lease.in.bond : NULL,
                      .pend_out = s_lease.out.bond_pending ? s_lease.out.bond : NULL };
}

static bool bond_find(void *ctx, const uint8_t addr[6], uint8_t key[16]) {
    (void)ctx;
    BtBonds s = bonds();
    const uint8_t *b = bt_bonds_find(&s, addr);
    if (b) memcpy(key, b + B_KEY, 16);
    return b != NULL;
}

static bool is_hp(void *ctx, const uint8_t addr[6]) {
    (void)ctx;
    BtBonds s = bonds();
    return bt_bonds_is_hp(&s, addr);
}

static bool peer_ok(void *ctx, const uint8_t addr[6]) {
    BtBonds s = bonds();
    return ((const BtSide *)ctx)->hp ? bt_bonds_hp_ok(&s, addr) : bt_bonds_phone_ok(&s, (s_cfg & BT_CFG_ON) != 0, addr);
}

static bool bond_at(void *ctx, uint8_t i, uint8_t addr[6]) {
    BtBonds s = bonds();
    return ((const BtSide *)ctx)->hp ? bt_bonds_hp_at(&s, i, addr) : bt_bonds_phone_at(&s, (s_cfg & BT_CFG_ON) != 0, i, addr);
}

static void src_choose(const uint8_t addr[6]);

static void bond_new(void *ctx, const uint8_t addr[6], const uint8_t key[16], uint8_t type) {
    BtSide *d = ctx;
    memset(d->bond, 0, sizeof d->bond);
    memcpy(d->bond + B_ADDR, addr, 6);
    memcpy(d->bond + B_KEY, key, 16);
    d->bond[B_TYPE] = (uint8_t)(type | (d->hp ? RADIO_BOND_IS_HP : 0u));
    d->bond_pending = wireless_bt_bond_queue() == 0;
    if (d->hp) src_choose(addr);   // pairing happens only with the headphones the user connects; in the same write
}
#else
static uint16_t seq_of(const uint8_t *b) { return (uint16_t)(b[B_SEQ] | (b[B_SEQ + 1] << 8)); }

static bool bond_find(void *ctx, const uint8_t addr[6], uint8_t key[16]) {
    BtLease *l = ctx;
    if (l->bond_pending && memcmp(l->bond + B_ADDR, addr, 6) == 0) {
        memcpy(key, l->bond + B_KEY, 16);
        return true;
    }
    const RadioStoreRec *r = wireless_store();
    for (unsigned i = 0; r && i < RADIO_STORE_BONDS; i++) {
        const uint8_t *b = r->bonds[i];
        if (seq_of(b) && memcmp(b + B_ADDR, addr, 6) == 0) {
            memcpy(key, b + B_KEY, 16);
            return true;
        }
    }
    return false;
}

static void bond_new(void *ctx, const uint8_t addr[6], const uint8_t key[16], uint8_t type) {
    BtLease *l = ctx;
    memset(l->bond, 0, sizeof l->bond);
    memcpy(l->bond + B_ADDR, addr, 6);
    memcpy(l->bond + B_KEY, key, 16);
    l->bond[B_TYPE] = type;
    l->bond_pending = wireless_bt_bond_queue() == 0;
}

// Reconnect paging order: a bond not yet written (the newest), then the stored ones by sequence, newest first.
static bool bond_at(void *ctx, uint8_t i, uint8_t addr[6]) {
    const BtLease *l = ctx;
    const uint8_t *pend = l->bond_pending ? l->bond + B_ADDR : NULL;
    if (pend && i-- == 0) {
        memcpy(addr, pend, 6);
        return true;
    }
    const RadioStoreRec *r = wireless_store();
    for (uint32_t below = 0x10000u; r;) {
        const uint8_t *best = NULL;
        uint16_t top = 0;
        for (unsigned k = 0; k < RADIO_STORE_BONDS; k++) {
            const uint8_t *b = r->bonds[k];
            uint16_t s = seq_of(b);
            if (s > top && s < below && !(pend && memcmp(b + B_ADDR, pend, 6) == 0)) best = b, top = s;
        }
        if (!best) break;
        if (i-- == 0) {
            memcpy(addr, best + B_ADDR, 6);
            return true;
        }
        below = top;
    }
    return false;
}
#endif

static void name_fn(char out[32]) { device_name_get(out); }

// Asked by bt_avdtp.c at each AVDTP Start, never per pass. AirPlay counts from its auto switch's request.
static bool start_ok(void *ctx) {
    (void)ctx;
#if defined(DSPI_RADIO_VBAN)
    return wl_share_bt_start_ok(airplay_started() || vban_started());
#elif defined(DSPI_RADIO_AIRPLAY)
    return wl_share_bt_start_ok(airplay_started());
#else
    return wl_share_bt_start_ok(false);
#endif
}

// Each host's question. With the output on a stream in either direction also waits until the radio holds its
// btc_mode: the mode written while one runs can leave Wi-Fi deaf (wl_share_btc_mode()). bt_src.c asks again while
// the link idles; a phone refused starts again by itself or by its user.
static bool start_gate(void *ctx) { return start_ok(ctx) && (!OUT_ON() || wireless_coex_settled()); }

static bool le_addr(void *ctx, uint8_t addr[6]) {
    (void)ctx;
    const RadioStoreRec *r = wireless_store();
    static const uint8_t zero[6];
    if (!r || !memcmp(r->ble_addr, zero, 6)) return false;
    memcpy(addr, r->ble_addr, 6);
    return true;
}
static void le_link(void *ctx, bool up) {
    (void)ctx;
    ctrl_radio_ble_link(up);
}
static void le_msg(void *ctx, uint8_t *msg, uint16_t n) {
    (void)ctx;
    (void)msg;
    (void)n;
    ctrl_radio_ble_req();
}

// AVRCP absolute volume drives the user volume only (never mute or the master ceiling): level 0 silent
// to CENTER_VOLUME_INDEX at 0 dB, 1 dB a level. Called inside bt_host_rx() and bt_host_tick(), main loop.
static uint8_t user_level(void) {
    int32_t v = (int32_t)audio_state.volume + (int32_t)CENTER_VOLUME_INDEX * 256;
    if (v < 0) v = 0;
    if (v > (int32_t)CENTER_VOLUME_INDEX * 256) v = (int32_t)CENTER_VOLUME_INDEX * 256;
    return (uint8_t)(v >> 8);
}

static uint8_t vol_get(void *ctx, uint8_t known) {
    (void)ctx;
    uint8_t lvl = user_level();
    return known <= 127u && bt_rc_level(known, CENTER_VOLUME_INDEX) == lvl ? known : bt_rc_vol(lvl, CENTER_VOLUME_INDEX);
}

static uint8_t vol_set(void *ctx, uint8_t v) {
    uint8_t lvl = bt_rc_level(v, CENTER_VOLUME_INDEX);
    // A phone idling behind another input must not move what is playing: its slider snaps back instead.
    if (active_input_source != INPUT_SOURCE_BLUETOOTH) return vol_get(ctx, 0xFFu);
    if (lvl != user_level()) {
        update_user_volume((float)lvl - (float)CENTER_VOLUME_INDEX);
        cs_display_note_remote(CS_NOUN_USER_VOLUME, 0, 0);
    }
    return vol_get(ctx, v);
}

static uint32_t rate_of(const uint8_t sbc[4]) { return sbc[0] & 0x10u ? 48000u : 44100u; }
static uint16_t spf_of(const uint8_t sbc[4]) {
    uint8_t b = sbc[1] & 0x80u ? 4u : sbc[1] & 0x40u ? 8u : sbc[1] & 0x20u ? 12u : 16u;
    return (uint16_t)(b * (sbc[1] & 0x08u ? 4u : 8u));
}

#ifdef DSPI_BT_AAC
static uint32_t stream_rate(const BtHost *h) {
#ifdef DSPI_BT_APTX
    if (BT_CODEC_IS_APTX(h->av.codec)) return (h->av.aptx & 0x10u) ? 48000u : 44100u;
#endif
    return h->av.codec == BT_CODEC_AAC ? ((h->av.aac[2] & 0x80u) ? 48000u : 44100u) : rate_of(h->av.sbc);
}

// The playout's codec for the stream starting: AAC takes codec_dec for its tables and lays out its span;
// SBC gives codec_dec back and plays on the ring it always had.
#ifdef DSPI_BT_APTX
static uint16_t stream_spf(const BtHost *h) {
    return h->av.codec == BT_CODEC_AAC ? AAC_FRAME : BT_CODEC_IS_APTX(h->av.codec) ? BT_PLAY_APTX_SPF : spf_of(h->av.sbc);
}

// The decoder state goes just past the tables, at 8 mod 16 from the kernel: 23 cycles a block faster (measured).
static AptxDec *aptx_dec_at(CodecDecoder *cd, unsigned tables, const uint8_t *kern) {
    uintptr_t a = ((uintptr_t)cd + tables + 7u) & ~(uintptr_t)7u;
    while (((a - (uintptr_t)kern) & 15u) != 8u) a += 8u;
    return a + sizeof(AptxDec) <= (uintptr_t)(cd + 1) ? (AptxDec *)a : NULL;
}

static int32_t pull_apt_play(void *p, uint32_t n, int32_t pk, uint32_t t0);

// aptX (HD or plain) takes codec_dec for its decoder and tables and the arena tail for its kernel, copied in steps.
// Refused (unreachable while Bluetooth is the input): SBC's playout, which never sees an aptX packet, so silence.
static void aptx_setup(BtSel *s, bool hd) {
    uint8_t *m = (uint8_t *)s, *kern = m + BT_SEL_END;
    unsigned nc, nt;
    const void *sc, *st;
    codec_dec_release(CODEC_OWNER_AAC);
    aptx_dec_place_sizes(hd, &nc, &nt);
    aptx_dec_place_src(hd, &sc, &st);
    CodecDecoder *cd = nc <= sizeof(InputCaptureArena) - BT_SEL_END ? codec_dec_try_claim(CODEC_OWNER_APTX) : NULL;
    AptxDec *d = cd ? aptx_dec_at(cd, nt, kern) : NULL;
    if (!d) {
        if (cd) codec_dec_release(CODEC_OWNER_APTX);
        s_aptx_refused += s_aptx_refused < 0xFFu;
        bt_play_codec(&s->play, NULL, m + BT_SEL_RING_OFF, BT_SEL_END - BT_SEL_RING_OFF);
        return;
    }
    // Through the uncached alias, as the AAC tables: the copy would otherwise evict the hot set.
    BtAptx *a = (BtAptx *)(void *)(m + BT_APTX_STATE);
    uint16_t po, so, hn = bt_aptx_hot_size(&po, &so);
    const void *hs = bt_aptx_hot_src();
    uint32_t ho = (nc + 3u) & ~3u;   // the hot pull and step go just past the kernel, in what the tail has left
    if (ho + hn > sizeof(InputCaptureArena) - BT_SEL_END) hs = NULL;
    bt_aptx_setup(a, d, hd, (int32_t(*)[2])(void *)(m + BT_APTX_STG), kern, cd,
                  sc ? (const void *)((uintptr_t)sc - XIP_BASE + XIP_NOCACHE_NOALLOC_BASE) : NULL,
                  (const void *)((uintptr_t)st - XIP_BASE + XIP_NOCACHE_NOALLOC_BASE), kern + ho,
                  hs ? (const void *)((uintptr_t)hs - XIP_BASE + XIP_NOCACHE_NOALLOC_BASE) : NULL, hn);
    bt_aptx_pull_to(a, pull_apt_play, buf_l, buf_r, global_preamp_linear);
    bt_play_codec_aptx(&s->play, a, m + BT_APTX_RING, BT_SEL_END - BT_APTX_RING);
}
#endif

static void codec_setup(BtSel *s, const BtHost *h) {
    uint8_t *m = (uint8_t *)s;
    // Each stream start copies its code again: aptX, or codec_dec's next owner, may have written over it.
    codec_ovl_drop();
#ifdef DSPI_BT_APTX
    if (BT_CODEC_IS_APTX(h->av.codec)) {
        aptx_setup(s, h->av.codec == BT_CODEC_APTX_HD);
        return;
    }
    codec_dec_release(CODEC_OWNER_APTX);
#endif
    if (h->av.codec == BT_CODEC_AAC) {
        const uint8_t *c = h->av.aac;
        CodecDecoder *cd = codec_dec_claim(CODEC_OWNER_AAC);
        BtAac *a = (BtAac *)(void *)(m + BT_AAC_STATE);
        uint32_t br = (uint32_t)(c[3] & 0x7Fu) << 16 | (uint32_t)c[4] << 8 | c[5];
        // Read through the uncached alias: 16.9 KB through the 16 KB XIP cache would leave the first frame cold.
        const AacTables *rom = (const AacTables *)((uintptr_t)&aac_tables_rom - XIP_BASE + XIP_NOCACHE_NOALLOC_BASE);
        bt_aac_setup(a, (AacDec *)(void *)(m + BT_AAC_DEC), (int16_t(*)[2])(void *)(m + BT_AAC_STG), CODEC_DEC_AAC_TABLES(cd), rom,
                     (c[2] & 0x80u) ? 3u : 4u, (c[2] & 0x04u) ? 2u : 1u, br);
        bt_play_codec(&s->play, a, m + BT_AAC_RING, BT_SEL_END - BT_AAC_RING);
    } else {
        codec_dec_release(CODEC_OWNER_AAC);
        bt_play_codec(&s->play, NULL, m + BT_SEL_RING_OFF, BT_SEL_END - BT_SEL_RING_OFF);
    }
}
#endif

static inline bool injecting(const BtSel *s) {
#ifdef DSPI_RADIO_BENCH
    (void)s;
    return s_inj.mode != 0;
#else
    (void)s;
    return false;
#endif
}

// Lock loss and deselect can leave no packet to republish cpu0_load without the share.
static inline void cpu_share_clear(void) {
    if (bt_audio_cpu_q8) global_status.cpu0_load = 0;
    bt_audio_cpu_q8 = 0;
}

static inline void live_set(bool live) {
    bt_audio_live = live;
    if (!live) cpu_share_clear();
}

// Inlined so the RAM-resident pull does not call into flash for it.
static inline __attribute__((always_inline)) void refresh_live(void) { live_set(s_sel && bt_play_ready(&s_sel->play)); }

// Follows the phone's stream: a new start (re)starts the playout, a suspend or loss lets it drain.
static void sync_stream(BtSel *s) {
    if (injecting(s)) return;
    BtPlay *p = &s->play;
    const BtHost *h = s_bt ? &s_bt->host : NULL;
    if (h && h->av.state == BT_AV_STREAMING) {
        if (h->ms.starts != s_starts) {
            s_starts = h->ms.starts;
            s_armed = false;
            s_settle = 0;
#ifdef DSPI_BT_AAC
            codec_setup(s, h);
#ifdef DSPI_BT_APTX
            bt_play_start(p, stream_rate(h), stream_spf(h), time_us_32());
#else
            bt_play_start(p, stream_rate(h), h->av.codec == BT_CODEC_AAC ? AAC_FRAME : spf_of(h->av.sbc), time_us_32());
#endif
#else
            bt_play_start(p, rate_of(h->av.sbc), spf_of(h->av.sbc), time_us_32());
#endif
        }
    } else if (p->state != BT_PLAY_IDLE && !p->ending) {
        s_armed = false;
        bt_play_end(p);
    }
}

// What the output ring held at the last pull, on average: its target and half a block, the part of a
// pull gap the outputs still played.
static uint32_t ring_cover_us(void) {
    uint32_t fs = audio_state.freq ? audio_state.freq : 48000u;
    return (uint32_t)((uint64_t)(output_ring_target_frames + output_ring_block_cap / 2u) * 1000000u / fs);
}

// Sink delay for AVDTP delay reporting, 0.1 ms: playout queue (depth plus half a packet, the average
// fill), SBC synthesis (5 x subbands samples), output ring cover and the limiter's lookahead when engaged.
// AAC: half a one-frame packet, and one frame for the codec. aptX HD: half a 108-block packet (aptX 168), and BT_APTX_SYN.
static uint16_t delay_get(void *ctx) {
    (void)ctx;
    const BtHost *h = s_bt ? &s_bt->host : NULL;
    const BtPlay *p = s_sel ? &s_sel->play : NULL;
#ifdef DSPI_BT_AAC
    bool aac = h && h->av.codec == BT_CODEC_AAC;
    uint32_t rate = h ? stream_rate(h) : 44100u, fs = audio_state.freq ? audio_state.freq : 48000u;
    if (p && p->depth && p->pkt && p->rate)
        s_dr_play = (uint16_t)((p->depth + p->pkt / 2u) * 10000u / p->rate);
    uint32_t half = aac ? AAC_FRAME / 2u : h ? 4u * spf_of(h->av.sbc) : 512u;
#ifdef DSPI_BT_APTX
    bool apt = h && BT_CODEC_IS_APTX(h->av.codec);
    if (apt) half = (h->av.codec == BT_CODEC_APTX ? 84u : 54u) * APTX_PAIRS;   // half of AOSP's packet
#endif
    uint32_t us = s_dr_play ? s_dr_play * 100u : BT_PLAY_DEPTH_MS * 1000u + half * 1000000u / rate;
    uint32_t codec = aac ? AAC_FRAME : 5u * (h && (h->av.sbc[1] & 0x08u) ? 4u : 8u);
#ifdef DSPI_BT_APTX
    if (apt) codec = BT_APTX_SYN;
#endif
    us += codec * 1000000u / rate + ring_cover_us() + limiter_latency_samples() * 1000000u / fs;
    us /= 100u;
    return (uint16_t)(us > 0xFFFFu ? 0xFFFFu : us);
#else
    uint32_t rate = h ? rate_of(h->av.sbc) : 44100u, fs = audio_state.freq ? audio_state.freq : 48000u;
    // 32-bit products: depth plus half a packet stays far under the 429,000 samples that would overflow.
    if (p && p->depth && p->pkt && p->rate)   // a flash restart's settle holds depth at 0: the last stands
        s_dr_play = (uint16_t)((p->depth + p->pkt / 2u) * 10000u / p->rate);
    uint32_t us = s_dr_play ? s_dr_play * 100u : BT_PLAY_DEPTH_MS * 1000u + (h ? 4u * spf_of(h->av.sbc) : 512u) * 1000000u / rate;
    uint32_t sub = h && (h->av.sbc[1] & 0x08u) ? 4u : 8u;
    us += 5u * sub * 1000000u / rate + ring_cover_us() + limiter_latency_samples() * 1000000u / fs;
    us /= 100u;
    return (uint16_t)(us > 0xFFFFu ? 0xFFFFu : us);
#endif
}

static void gap_limit(BtSel *s) { s->gap_us = (uint16_t)(ring_cover_us() + BT_PLAY_PAUSE_MARGIN_US); }

// The pull stopped (flash write, reset) while the stream ran: what the outputs could not cover is time
// the playout missed. Only a running playout has a pull time to measure from (FILL to RUN is a pull).
static RADIO_COLD void pull_gap(BtSel *s, uint32_t now, bool at_push) {
    BtPlay *p = &s->play;
    (void)at_push;
    if (!s->gap_us) return;   // the handshake's prefill: bt_audio_prefill_end() settles it
    gap_limit(s);
    if (!s_armed || p->state != BT_PLAY_RUN || p->ending) return;
    uint32_t cover = ring_cover_us(), missed = bt_play_missed(now - s->pull_us, cover, p->rate);
    if (!missed) return;
    bt_play_pause(p, (int32_t)missed);
    s_ahead += (int32_t)missed;   // an estimate: skip_trueup() settles it against the outputs' skip
    BT_TRACE(at_push ? 2u : 1u, now - s->pull_us, cover, 0u, (int32_t)missed);
    s->pull_us = now - cover;   // a backlog push applied it: the pull that follows owes only the rest
}

static void media(void *ctx, const uint8_t *f, uint16_t flen, uint8_t cnt) {
    (void)ctx;
    BtSel *s = s_sel;
#ifdef DSPI_RADIO_BENCH
    if (!s || (injecting(s) && ctx != (void *)&s_inj)) return;   // the AAC injector's SBC option passes
#else
    if (!s || injecting(s)) return;
#endif
    sync_stream(s);
    if (!f) {   // frames lost before the next packet (flen is the report)
        bt_play_lost(&s->play, flen);
        refresh_live();
        return;
    }
    BTP(uint32_t btp_t = time_us_32();)
    uint32_t now = time_us_32();
    if (now - s->pull_us >= s->gap_us) pull_gap(s, now, true);   // the backlog of a pause can land before its first pull
    bt_play_push(&s->play, f, flen, cnt, now);
    BTP(btp_add(BTP_STORE, time_us_32() - btp_t);)
    refresh_live();
}

#ifdef DSPI_BT_AAC
static void media_aac(void *ctx, const uint8_t *d, uint16_t n, uint16_t need, uint8_t flags) {
    (void)ctx;
    BtSel *s = s_sel;
#ifdef DSPI_RADIO_BENCH
    if (!s || (injecting(s) && ctx != (void *)&s_inj)) return;   // the AAC injector's own host passes
#else
    if (!s || injecting(s)) return;
#endif
    sync_stream(s);
    uint32_t now = time_us_32();
    if ((flags & BT_AAC_BEGIN) && now - s->pull_us >= s->gap_us) pull_gap(s, now, true);
    BTP(uint32_t btp_t = time_us_32();)
    bt_play_push_aac(&s->play, d, n, need, flags, now);
    BTP(btp_add(BTP_STORE, time_us_32() - btp_t);)
    refresh_live();
}
#endif

#ifdef DSPI_BT_APTX
static void media_aptx(void *ctx, const uint8_t *d, uint16_t n, uint16_t lost) {
    (void)ctx;
    BtSel *s = s_sel;
#ifdef DSPI_RADIO_BENCH
    if (!s || (injecting(s) && ctx != (void *)&s_inj)) return;   // the aptX injector's own host passes
#else
    if (!s || injecting(s)) return;
#endif
    sync_stream(s);
    uint32_t now = time_us_32();
    if (d && now - s->pull_us >= s->gap_us) pull_gap(s, now, true);
    BTP(uint32_t btp_t = time_us_32();)
    bt_play_push_aptx(&s->play, d, n, lost, now);
    BTP(btp_add(BTP_STORE, time_us_32() - btp_t);)
    refresh_live();
}
#endif

static uint32_t slot0_fill(void) {
    uint32_t f;
    return get_slot_consumer_fill_frames(0, &f) ? f : output_ring_target_frames;
}

static uint32_t frames_us(uint32_t frames) {
    uint32_t fs = audio_state.freq ? audio_state.freq : 48000u;
    return (uint32_t)((uint64_t)frames * 1000000u / fs);
}

// The outputs' underrun recovery skipped every slot past the time they played without audio
// (audio_pipeline.c output_rings_pre_give()). That time is the playout's to drop, less what pull_gap()
// dropped on its estimate, which waits for the skip; the difference moves the playout, either way.
static void skip_trueup(BtSel *s) {
    uint32_t c = slot_skipped_frames(0);
    if (c == s_skip_seen) return;
    int32_t skip = (int32_t)(c - s_skip_seen), ahead = s_ahead, d = skip - ahead;
    s_skip_seen = c;
    s_ahead = 0;
    BtPlay *p = &s->play;
    // The first pull of a stream skips the dry spell before it (counted even fresh): nothing played yet.
    if (!s_armed || skip < 0 || !d || p->ending || (p->state != BT_PLAY_RUN && p->state != BT_PLAY_UNDER)) return;
    bt_play_pause(p, d);
    BT_TRACE(4u, 0u, (uint32_t)skip, ahead > 0 ? (uint32_t)ahead : 0u, d);
}

// What the queue and slot 0's ring would hold at t had the playout played on through the restart.
static int32_t restart_keep(const BtPlay *p, uint32_t t) {
    int64_t k = (int64_t)s_rs_q + (int64_t)(p->st.pushed - s_rs_pushed) * p->spf - (int64_t)(uint32_t)(t - s_rs_us) * p->rate / 1000000;
    return k < 0 ? 0 : k > INT32_MAX / 2 ? INT32_MAX / 2 : (int32_t)k;
}

// Before the lock handshake drains the outputs: the audio in slot 0's ring is about to go, and the
// prefill after it is silence. drain_us is when that audio would have finished playing.
void bt_audio_prefill_begin(void) {
    BtSel *s = s_sel;
    if (!s || !s->gap_us) return;
    skip_trueup(s);
    bool owed = s_armed;
    s_armed = false;
    if (!owed || (s->play.state != BT_PLAY_RUN && s->play.state != BT_PLAY_UNDER) || s->play.ending) return;
    bt_play_hold(&s->play);   // the queue grows while the prefill holds it, before prefill_end() moves it
    uint32_t f = slot0_fill();
    s->drain_us = time_us_32() + frames_us(f);
    s->gap_us = 0;
    BT_HR(s_drain_fill = (uint16_t)f;)
}

// Prefilled, before the outputs start: the audio resumes after the prefill's silence where the time
// says, so the playout moves by the difference (exact, one fade-in). A second drain keeps the first's.
void bt_audio_prefill_end(void) {
    BtSel *s = s_sel;
    if (!s) return;
    s_skip_seen = slot_skipped_frames(0);   // the outputs were stopped: nothing skipped is owed
    s_ahead = 0;
    s_armed = s->play.state == BT_PLAY_RUN || s->play.state == BT_PLAY_UNDER;
    if (s->gap_us) return;
    BtPlay *p = &s->play;
    uint32_t now = time_us_32();
    uint32_t f = slot0_fill();
    int64_t d = (int64_t)(int32_t)(now - s->drain_us) * (int64_t)p->rate / 1000000 + (int64_t)f;
    if (s_settle == 3) {   // after a flash restart: the latency before it, from what came in since
        int64_t q = bt_play_queued_samples(p);
        d = q + f - restart_keep(p, now);
        if (d > q - (int64_t)p->pkt) d = q > (int64_t)p->pkt ? q - (int64_t)p->pkt : 0;   // the phone lost some: keep a packet
        int64_t room = (int64_t)BT_STG_N(p) - bt_play_stage_count(p);
        if (d < -room) d = -room;   // more than the stage takes in silence: a shorter latency instead
        s_settle = 0;
        BT_TRACE(5u, now - s_rs_us, (uint32_t)s_rs_q, f, (int32_t)d);
    } else {
        if (d > INT32_MAX / 2) d = INT32_MAX / 2;
        BT_TRACE(3u, now - s->drain_us, s_drain_fill, f, (int32_t)d);
    }
    bt_play_pause(p, (int32_t)d);
    s->pull_us = now;
    gap_limit(s);
}

// Before a flash write's blackout: audio is not expected across it, so the playout drops what it holds
// and fills again as at a stream start, after the phone's backlog has landed (play_poll()).
void bt_audio_flash_restart(void) {
    BtSel *s = s_sel;
    if (!s) return;
    BtPlay *p = &s->play;
    s_armed = false;
    s_ahead = 0;
    gap_limit(s);   // a handshake cut short by the flash write leaves nothing to settle
    if (p->state == BT_PLAY_IDLE || p->ending) return;
    if (!s_settle) {   // a second write inside the settle keeps the first's anchor
        s_rs_us = time_us_32();
        s_rs_q = p->state == BT_PLAY_RUN ? (int32_t)(bt_play_queued_samples(p) + slot0_fill()) : 0;
        s_rs_pushed = p->st.pushed;
        s_rs_ovf = p->st.overflow;
        s_rs_trim = p->st.trimmed;
        s_settle_depth = p->depth;
    }
    bt_play_restart(p);
    p->depth = 0;   // not ready until the settle gives it back
    s_settle = 1;
    refresh_live();
}

// The settle: BT_SETTLE_US of arrivals from the first packet after the restart, then the queue playing
// on would hold, held until the handshake's bt_audio_prefill_end() settles the rest. What the fill
// dropped meanwhile was the restart's to discard.
static void settle_poll(BtSel *s, uint32_t t) {
    BtPlay *p = &s->play;
    if (s_settle == 3) return;   // bt_audio_prefill_end() finishes it
    if (p->state != BT_PLAY_FILL) {
        s_settle = 0;
        return;
    }
    if (p->depth) {   // a larger packet set the levels again: withhold the new depth instead
        s_settle_depth = p->depth;
        p->depth = 0;
    }
    if (s_settle == 1 && p->frames) {
        s_settle = 2;
        s_settle_us = t + BT_SETTLE_US;
    } else if (s_settle == 2 && (int32_t)(t - s_settle_us) >= 0) {
        p->st.overflow = s_rs_ovf;
        p->st.trimmed = s_rs_trim;
        bt_play_settled(p, s_settle_depth, restart_keep(p, t));
        s->gap_us = 0;   // held, as in a handshake's prefill: the pulls before the handshake take silence
        s->drain_us = t;
        s_settle = 3;
    }
}

static void lease_take(void) {
    BtLease *l = &s_lease;
    memset(&l->link, 0, sizeof l->link);
    l->link.host = &l->host;
    l->link.scan = scan_want(reachable());
    memset(&l->host, 0, sizeof l->host);
#ifdef DSPI_BT_SOURCE
    memset(&l->hp, 0, sizeof l->hp);
    memset(&l->duo, 0, sizeof l->duo);
    memset(&l->in, 0, sizeof l->in);
    memset(&l->out, 0, sizeof l->out);
    l->out.hp = true;
#endif
    BtHostOps *o = &l->host.ops;   // kept by every bt_host_init() the link runs
    o->bond_find = bond_find;
    o->bond_new = bond_new;
    o->name = name_fn;
    o->media = media;
    o->ctx = l;
    o->did_product = USB_PRODUCT_ID;
    o->did_version = FW_VERSION_PACKED;
    o->bond_at = bond_at;
    o->vol_get = vol_get;
    o->vol_set = vol_set;
    o->delay_get = delay_get;
#ifdef DSPI_BT_AAC
    o->media_aac = media_aac;
    o->aac_off = !s_aac_on;
#endif
#ifdef DSPI_BT_APTX
    o->media_aptx = media_aptx;
    o->aptx_off = !APTX_OFFERED();
#endif
    o->le_addr = le_addr;
    o->le_link = le_link;
    o->le_msg = le_msg;
    o->le_on = s_le_on;
    o->start_ok = start_gate;
#ifdef DSPI_BT_SOURCE
    o->ctx = &l->in;
    o->peer_ok = peer_ok;
    o->id_src = bt_both_id_src((s_cfg & BT_CFG_ON) != 0, s_send);
    o->lead = s_send;
    o = &l->hp.ops;
    o->bond_find = bond_find;
    o->bond_new = bond_new;
    o->bond_at = bond_at;
    o->name = name_fn;
    o->ctx = &l->out;
    o->did_product = USB_PRODUCT_ID;
    o->did_version = FW_VERSION_PACKED;
    o->start_ok = start_gate;
    o->peer_ok = peer_ok;
    o->source = true;
    o->lead = true;
#ifdef DSPI_BT_AAC
    o->aac_off = true;   // one source endpoint: SBC
#endif
#ifdef DSPI_BT_APTX
    o->aptx_off = true;
#endif
    l->duo.phone = &l->host;
    l->duo.hp = s_send ? &l->hp : NULL;
    l->duo.hp_scan = bt_both_scan_out(s_send);
    l->duo.ops.is_hp = is_hp;
    l->link.duo = &l->duo;
#else
    l->bond_pending = false;
#endif
    // A fresh host counts streams from 0: a playout still selected must not miss its first.
    s_starts = s_auto_seen = 0;
    s_dr_play = 0;
    s_bt = l;
    bt_ctl_attach(&s_rb->bt, &l->link);
}

// Nothing of the lease is touched after this returns. An unwritten bond is lost (re-pair).
static void lease_end(void) {
    if (s_bt && s_bt->host.le_conn) ctrl_radio_ble_link(false);
    bt_ctl_detach(&s_rb->bt, &s_rb->bus);
#ifdef DSPI_BT_SOURCE
    memset(&s_lease.in, 0, sizeof s_lease.in);
    memset(&s_lease.out, 0, sizeof s_lease.out);
    s_bt = NULL;
    bt_tap.on = false;
    s_lent = false;   // the ring's owner may take it back at any time: nothing uses it any more
    bt_src_cpu_q8 = 0;
#else
    if (s_bt) memset(s_bt->bond, 0, sizeof s_bt->bond);
    s_bt = NULL;
#endif
}

#ifdef DSPI_BT_SOURCE
// The ADAT output starts and needs its ring: what waits in it is left out.
static void reserve_back(void) {
    s_lent = false;
    if (s_bt) bt_src_reserve(&s_bt->hp, NULL, 0);
}
static void reserve_lend(void) {
    uint32_t n;
    void *m = s_send && !s_lent ? adat_output_lend(&n, reserve_back) : NULL;
    if (!m) return;
    bt_src_reserve(&s_bt->hp, m, n);
    s_lent = true;
}
#endif

void bt_audio_init(RadioBoot *rb) { s_rb = rb; }

// Unreachable keeps the lease (and a bond not yet written): scan 0 and the link dropped.
// link.scan is what a controller restart starts the host with.
static void reach_sync(BtLease *l) {
    bool r = reachable();
    uint8_t scan = scan_want(r);
    if (l->link.scan != scan) {
        l->link.scan = scan;
        bt_host_set_scan(&l->host, scan);
    }
#ifdef WL_SHARE_WIFI_STREAMS
    uint32_t now = time_us_32();
    bt_host_scan_hold(&l->host, wifi_hold(now));
    const BtHost *h = &l->host;
    if (wl_share_bt_drop(&s_wifi, h->connected, PLAYING(h), h->disc_sent, now))
        bt_host_disconnect(&l->host);   // reason 0x13: the phone keeps the bond
#ifdef DSPI_BT_SOURCE
    if (l->duo.hp) {
        bt_host_scan_hold(&l->hp, wifi_hold(now));
        if (wl_share_bt_drop(&s_wifi_hp, l->hp.connected, PLAYING(&l->hp), l->hp.disc_sent, now)) bt_host_disconnect(&l->hp);
    }
#endif
#endif
    if (!r) bt_host_disconnect(&l->host);
}

static inline __attribute__((always_inline)) bool reach_due(const BtLease *l, uint32_t now) {
    bool r = reachable();
#ifdef WL_SHARE_WIFI_STREAMS
    if (bt_host_scan_held(&l->host) != wifi_hold(now)) return true;   // a link drop under the hold waits for a full pass
#else
    (void)now;
#endif
    return l->link.scan != scan_want(r) || (!r && l->host.connected && !l->host.disc_sent);
}

// The notify events: Bluetooth state on any change of it or a move, now playing when its count moves.
static void bt_note(void) {
    const BtHost *h = s_bt ? &s_bt->host : NULL;
    uint8_t moved, link = bt_auto_flags(h, s_ret), play = h ? bt_auto_play(h) : 0u;
    uint8_t due = bt_note_due(&s_note, link, play, bt_audio_np_seq(), &moved);
    if (due & BT_NOTE_STATE) notify_push_bt_state(link, play, moved, s_ret != BT_AUTO_NONE ? (uint8_t)(s_ret - 1u) : 0xFFu);
    if (due & BT_NOTE_TEXT) notify_push_bt_now_playing(s_note.seq);
#ifdef DSPI_BT_AAC
    uint8_t codec = h && h->av.state != BT_AV_IDLE ? h->av.codec : 0x0Fu;
    uint8_t v = (uint8_t)((s_aac_on ? 1u : 0u) | codec << 4);
    if (v != s_aac_note) {
        s_aac_note = v;
        notify_push_bt_aac(s_aac_on, codec == 0x0Fu ? 0xFFu : codec);
    }
#endif
}

// A stream start while another input plays: the switch a host would request, unless one is already
// pending (the host's choice wins). The input it leaves is remembered for the return.
static void auto_switch(const BtHost *h) {
    if (h->ms.starts == s_auto_seen) return;
    s_auto_seen = h->ms.starts;   // a start already stopped again switches nothing
    if (h->av.state != BT_AV_STREAMING || !(s_cfg & BT_CFG_AUTO_SWITCH) || input_source_change_pending) return;
    uint8_t active = active_input_source, from = active;
#ifdef DSPI_AIRPLAY_INPUT
    from = wl_share_auto_from(active, INPUT_SOURCE_AIRPLAY, airplay_auto_ret());
#endif
#ifdef DSPI_VBAN_INPUT
    from = wl_share_auto_from(from, INPUT_SOURCE_VBAN, vban_auto_ret());
#endif
    if (!input_source_request(INPUT_SOURCE_BLUETOOTH, INPUT_REQ_BT_AUTO)) return;
    s_ret = bt_auto_arm(s_ret, from, INPUT_SOURCE_BLUETOOTH);
    if (active != INPUT_SOURCE_BLUETOOTH) s_note.moved |= BT_NOTE_M_AUTO;
}

// The phone's link is gone for good after an auto switch: back through the same deferred switch.
// An input no longer selectable keeps Bluetooth.
static void auto_return(const BtHost *h) {
    uint8_t target = input_source_change_pending ? pending_input_source : active_input_source;
    bool gone = bt_auto_link_gone(h, s_rb->bt.state == BT_STATE_READY);
    uint8_t r = bt_auto_return(&s_ret, (s_cfg & BT_CFG_AUTO_SWITCH) != 0, target, INPUT_SOURCE_BLUETOOTH, gone);
    if (r != BT_AUTO_NONE && input_source_request((uint8_t)(r - 1u), INPUT_REQ_BT_AUTO)) s_note.moved |= BT_NOTE_M_RETURN;
}

void bt_audio_input_chosen(void) {
    s_ret = BT_AUTO_NONE;   // any context: the next poll's bt_note() reports the dropped arm
#ifdef DSPI_BT_SOURCE
    s_chosen = true;
#endif
}

uint8_t bt_audio_auto_ret(void) { return s_ret; }

uint8_t bt_audio_wl_live(void) {
    const BtHost *h = s_bt ? &s_bt->host : NULL;
    return (uint8_t)((active_input_source == INPUT_SOURCE_BLUETOOTH ? 1u : 0u) |
                     (h && bt_host_scan_out(h) ? 2u : 0u) | (PHONE_PLAYS(h) ? 4u : 0u) |
                     (s_ret != BT_AUTO_NONE ? 8u : 0u));
}

#ifdef DSPI_BT_SOURCE
// Bluetooth is about to start over: the phone that plays now is told to play again when it is back (bt_resume.h).
static bool input_is_ours(void) {
    return (input_source_change_pending ? pending_input_source : active_input_source) == INPUT_SOURCE_BLUETOOTH;
}

// The user chose another input meanwhile: a play would bring Bluetooth back by the auto switch.
static void resume_chosen(void) {
    if (!s_chosen) return;
    s_chosen = false;
    if (!input_is_ours()) bt_resume_done(&s_resume);
}

// After a restart of the radio the host says what it said before, until the controller is up and the link starts it anew.
static bool host_current(void) { return s_rb->bt.state == BT_STATE_READY && s_bt->link.readies == s_rb->bt.readies; }

static void resume_note(bool by_user) {
    const BtHost *h = s_bt && host_current() ? &s_bt->host : NULL;
    resume_chosen();
    bt_resume_note(&s_resume, h && h->connected && PLAYING(h) && bt_rc_toggle_pauses(h) && input_is_ours(), h ? h->peer : NULL, by_user, time_us_32());
}

static void resume_poll(void) {
    BtHost *h = &s_bt->host;
    resume_chosen();
    if (!host_current()) return;
    if (!bt_resume_step(&s_resume, h->connected, h->peer, h->rc.ch && h->av.state >= BT_AV_OPEN, PLAYING(h), time_us_32())) return;
    if (bt_rc_pass(h, BT_PT_PLAY) > 0) bt_resume_done(&s_resume);   // the queue is full otherwise: the next poll
}
#endif

// The radio chip is restarted under a running host.
void bt_audio_radio_lost(void) {
#ifdef DSPI_BT_SOURCE
    resume_note(false);
#endif
}

void bt_audio_config(uint8_t cfg) {
#ifdef DSPI_BT_SOURCE
    // Beside the output the input decides what the DSPi says it is: another answer needs a new start.
    if (s_bt && bt_both_restart((s_cfg & BT_CFG_ON) != 0, s_send, s_le_on, (cfg & BT_CFG_ON) != 0, s_send, s_le_on)) lease_end();
#endif
    s_cfg = cfg & BT_CFG_MASK;
#ifdef DSPI_BT_SOURCE
    if (!(s_cfg & BT_CFG_ON)) bt_resume_done(&s_resume);
#endif
    // The return belongs to the auto switch, and turning Bluetooth off is a hand choice like any other.
    if ((s_cfg & (BT_CFG_ON | BT_CFG_AUTO_SWITCH)) != (BT_CFG_ON | BT_CFG_AUTO_SWITCH)) s_ret = BT_AUTO_NONE;
    if (!lease_wanted() && s_bt) lease_end();
    if (s_bt) reach_sync(s_bt);
    wireless_wake();   // a lease to take or end, or a scan command to send
}

// BLE control alone keeps the lease with scan 0: no phone reaches the sink.
void bt_audio_le_config(bool on) {
    s_le_on = on;
    if (s_bt) {
        bt_le_enable(&s_bt->host, on);
        if (!lease_wanted()) lease_end();
    }
    wireless_wake();
}

BtHost *bt_audio_le_host(void) { return s_bt && s_bt->host.le_conn ? &s_bt->host : NULL; }

bool bt_audio_connected(void) { return s_bt && s_bt->host.connected; }
#ifdef DSPI_BT_SOURCE
bool bt_audio_streaming(void) { return s_bt && (PLAYING(&s_bt->host) || (s_bt->duo.hp && PLAYING(&s_bt->hp))); }
#else
bool bt_audio_streaming(void) { return s_bt && PLAYING(&s_bt->host); }
#endif
bool bt_audio_send_on(void) { return OUT_ON(); }

bool bt_audio_calling(void) {
#ifdef DSPI_BT_SOURCE
    return s_bt && s_bt->duo.hp && (bt_src_calling(&s_bt->hp) || bt_src_calling(&s_bt->host));
#else
    return false;
#endif
}

#ifdef DSPI_RADIO_BENCH
static uint32_t inj_rand(BtInject *j) {
    j->rng ^= j->rng << 13;
    j->rng ^= j->rng >> 17;
    j->rng ^= j->rng << 5;
    return j->rng;
}

// Phone pattern: the link opens every 10 to 80 ms (one time in ten, 115 to 140 ms) and every
// packet made since goes out at once; fitted to an iPhone's arrivals (sub-plan section 14).
static uint32_t inj_open_gap_us(BtInject *j) {
    uint32_t r = inj_rand(j);
    return r % 10u ? 10000u + (r >> 8) % 70001u : 115000u + (r >> 8) % 25001u;
}

#ifdef DSPI_BT_AAC
// One RTP media packet, its payload already at pkt + AINJ_RTP, into AVDTP where L2CAP hands media over;
// every drop-th packet is lost instead.
static void ainj_send(BtHost *h, uint16_t n, uint32_t now) {
    BtAacInj *a = &s_ainj;
    uint16_t seq = a->seq++;
    a->pkts++;
    uint32_t per = (uint32_t)(s_inj.ideal_ns / 10000000000ull);
    if (a->burst && per != a->burst_per) {   // the first packet of each 10 s period starts a burst
        a->burst_per = per;
        a->burst_left = a->burst;
    }
    if ((a->drop && a->pkts % a->drop == 0) || a->burst_left) {
        a->burst_left -= a->burst_left != 0;
        a->lost++;
        return;
    }
#ifdef DSPI_BT_APTX
    if (s_inj.mode == BT_INJ_APTX && (a->flags & AINJ_APTX_LO)) {   // plain aptX: codewords only, no RTP header
        h->now_us = now;
        bt_av_rx(h, 0, a->pkt + AINJ_RTP, n);
        return;
    }
#endif
    uint8_t *q = a->pkt;
    q[0] = 0x80;   // RTP version 2; payload type 96 and the marker never set, as the iPhone sends
    q[1] = 0x60;
    q[2] = (uint8_t)(seq >> 8);
    q[3] = (uint8_t)seq;
    for (unsigned i = 0; i < 4; i++) q[4 + i] = (uint8_t)(a->ts >> (24 - 8 * i));
    memcpy(q + 8, "DSPi", 4);   // SSRC
    h->now_us = now;
    bt_av_rx(h, 0, q, (uint16_t)(AINJ_RTP + n));
}

static void ainj_packet(BtHost *h, const uint8_t *d, uint16_t n, uint32_t now) {
    memcpy(s_ainj.pkt + AINJ_RTP, d, n);
    ainj_send(h, n, now);
}

// SBC option: 8 tone frames a packet (1,024 samples, an element's time), as an iPhone sends SBC.
static void ainj_sbc(uint32_t now) {
    BtAacInj *a = &s_ainj;
    uint8_t *q = a->pkt + AINJ_RTP;
    q[0] = 8;
    for (unsigned i = 0; i < 8u; i++, s_inj.ix = (uint16_t)((s_inj.ix + 1u) % SBC_TONE_FRAMES))
        memcpy(q + 1 + i * SBC_TONE_FRAME_LEN, k_sbc_tone[s_inj.ix], SBC_TONE_FRAME_LEN);
    ainj_send(&s_lease.host, 1u + 8u * SBC_TONE_FRAME_LEN, now);
    a->elems++;
    a->bytes += 8u * SBC_TONE_FRAME_LEN;
    a->ts = (a->flags & AINJ_TSMP) ? a->ts + AAC_FRAME : (uint32_t)((uint64_t)a->elems * AAC_FRAME * 1000u / 44100u);
}
_Static_assert(AINJ_RTP + 1u + 8u * SBC_TONE_FRAME_LEN <= AINJ_MTU, "an SBC packet fits the injector's buffer");

// The next element of the vector, looping: one packet, or two halves when fragmenting or past the MTU.
static void ainj_element(uint32_t now) {
    BtAacInj *a = &s_ainj;
    uint16_t ix = s_inj.ix, n = aac_bench_len[a->first + ix];
    const uint8_t *d = aac_bench_records + a->off;
    bool two = (a->flags & AINJ_FRAG) || n > AINJ_MTU - AINJ_RTP;
    uint16_t k = two ? (uint16_t)(n / 2u) : n;
    ainj_packet(&s_lease.host, d, k, now);
    if (two) {
        ainj_packet(&s_lease.host, d + k, (uint16_t)(n - k), now);
        a->frags++;
    }
    a->elems++;
    a->bytes += n;
    // The iPhone's RTP time is milliseconds, 23 or 24 a frame (plan 7, Phase 0); flag 32 sends samples.
    a->ts = (a->flags & AINJ_TSMP) ? a->ts + AAC_FRAME : (uint32_t)((uint64_t)a->elems * AAC_FRAME * 1000u / 44100u);
    a->off += n;
    if (++ix == a->frames) {
        ix = 0;
        a->off = a->beg;
    }
    s_inj.ix = ix;
}

#ifdef DSPI_BT_APTX
// One packet of the vector, looping, at AOSP's sizes. aptX HD: 108 blocks at 48 kHz; at 44.1 kHz 99, with 108 and
// three of 102 in each 80 (a2dp_vendor_aptx_hd_encoder.cc). aptX: 168 at 48 kHz; at 44.1 kHz 165, with 168 one in 8.
static void ainj_aptx(uint32_t now) {
    BtAacInj *a = &s_ainj;
    bool lo = a->flags & AINJ_APTX_LO;
    uint32_t i = a->elems % 80u, blocks = a->vec || !i ? 108u : i % 20u ? 99u : 102u, bs = lo ? APTX_BLOCK : APTX_HD_BLOCK;
    const uint8_t *v = lo ? aptx_bench_vec1 : aptx_bench_vec0;
    uint32_t vn = lo ? sizeof aptx_bench_vec1 : sizeof aptx_bench_vec0;
    if (lo) blocks = a->vec || a->elems % 8u == 7u ? 168u : 165u;
    uint8_t *q = a->pkt + AINJ_RTP;
    for (uint32_t b = 0; b < blocks; b++, q += bs) {
        memcpy(q, v + a->off, bs);
        a->off += bs;
        if (a->off >= vn) a->off = 0;
    }
    ainj_send(&s_lease.host, (uint16_t)(blocks * bs), now);
    a->elems++;
    a->bytes += blocks * bs;
    a->ts += blocks * APTX_PAIRS;
    s_inj.dur_ns = (uint32_t)((double)blocks * APTX_PAIRS * 1e9 / ((a->vec ? 48000.0 : 44100.0) * (1.0 + s_inj.ppm * 1e-6)));
}
_Static_assert(AINJ_RTP + 108u * APTX_HD_BLOCK <= AINJ_MTU && AINJ_RTP + 168u * APTX_BLOCK <= AINJ_MTU,
               "an aptX packet fits the injector's buffer");
#endif

// One element per 1,024 samples at the sender's clock, with jitter and stalls, or in the phone pattern.
static void ainj_step(void) {
    BtInject *j = &s_inj;
#ifdef DSPI_BT_APTX
    bool apt = j->mode == BT_INJ_APTX;
#else
    const bool apt = false;
#endif
    bool phone = (s_ainj.flags & AINJ_PHONE) != 0 && !apt;
    uint64_t now = time_us_64();
    for (int n = 0; n < 4 && now >= j->release_us; n++) {
        if (phone && j->t0_us + j->ideal_ns / 1000u > j->release_us) {   // nothing made yet: next opening
            j->release_us += inj_open_gap_us(j);
            continue;
        }
#ifdef DSPI_BT_APTX
        if (apt) ainj_aptx((uint32_t)now);
        else
#endif
        if (s_ainj.flags & AINJ_SBC) ainj_sbc((uint32_t)now);
        else ainj_element((uint32_t)now);
        j->sent++;
        j->ideal_ns += j->dur_ns;
        if (phone) continue;
        uint64_t rel = j->t0_us + j->ideal_ns / 1000u;
        // aptX phone pattern: each packet on AOSP's 9 ms tick, and 1 in 16 held 30 to 90 ms behind a radio stall.
        if (apt && (s_ainj.flags & AINJ_PHONE) && inj_rand(j) % 16u == 0u) rel += 30000u + inj_rand(j) % 60001u;
        if (j->jitter_ms) rel += inj_rand(j) % (j->jitter_ms * 1000u);
        uint32_t in10 = (uint32_t)((j->ideal_ns / 1000000u) % 10000u);
        if (j->stall_ms && in10 < j->stall_ms) rel += (uint64_t)(j->stall_ms - in10) * 1000u;
        if (rel > j->release_us) j->release_us = rel;
    }
}

// Ring fill at each delivery point while running, in bytes held and in samples queued. After each
// underrun: the time until the queue is back within a frame of depth, then its lowest point for a while.
static void ainj_sample(const BtPlay *p) {
    BtAacInj *a = &s_ainj;
    uint32_t now = time_us_32(), f = bt_play_fill_samples(p);
    if (p->st.under_events != a->rec_seen) {
        a->rec_seen = p->st.under_events;
        if (!a->rec_at) a->rec_at = now ? now : 1u;
        a->post_from = 0;
    }
    if (a->rec_at && p->state == BT_PLAY_RUN && f + p->spf >= p->depth) {
        uint32_t ms = (now - a->rec_at) / 1000u;
        if (ms > a->rec_max_ms) a->rec_max_ms = (uint16_t)(ms > 0xFFFFu ? 0xFFFFu : ms);
        a->rec_late += ms * 1000u > AINJ_REC_US;
        a->rec_n++;
        a->rec_at = 0;
        a->post_from = (now + AINJ_REC_US) | 1u;
    }
    if (a->post_from && (int32_t)(now - a->post_from) >= 0) {
        if ((int32_t)(now - a->post_from) >= (int32_t)AINJ_POST_US) a->post_from = 0;
        else if (p->state == BT_PLAY_RUN && f < a->post_min) a->post_min = f;
    }
    if (p->state != BT_PLAY_RUN) return;
    a->smp_n++;
    a->used_sum += p->used;
    a->fill_sum += f;
    if (p->used < a->used_min) a->used_min = p->used;
    if (p->used > a->used_max) a->used_max = p->used;
    if (f < a->fill_min) a->fill_min = f;
    if (f > a->fill_max) a->fill_max = f;
}

static uint8_t step_kind(const BtPlay *p) {
#ifdef DSPI_BT_APTX
    if (p->apt) return p->apt->done < p->apt->len[0] + p->apt->len[1] ? 0u : 1u;   // a copy chunk, or a record
#endif
    const BtAac *a = p->aac;
    if (!a) return !p->cur_busy ? 1u : 3u;   // SBC: a frame begin, or a block (counted as an output run)
    return a->tdone < a->tlen ? 0u : !p->cur_busy ? 1u : a->phase == BT_AAC_PH_STEP ? 2u : 3u;
}
#endif

// Packets of tone frames at the phone's pace: 7 frames with jitter and periodic stalls as asked,
// or 8 frames in the phone pattern.
static void inject_step(BtSel *s) {
    BtInject *j = &s_inj;
#ifdef DSPI_BT_AAC
    if (j->mode == BT_INJ_AAC || j->mode == BT_INJ_APTX) {
        ainj_step();
        ainj_sample(&s->play);
        return;
    }
#endif
    bool phone = j->mode >= 3;
    uint64_t now = time_us_64();
    for (int n = 0; n < 4 && now >= j->release_us; n++) {
        if (phone && j->t0_us + j->ideal_ns / 1000u > j->release_us) {   // nothing made yet: next opening
            j->release_us += inj_open_gap_us(j);
            continue;
        }
        uint8_t left = phone ? 8u : 7u;
        while (left) {
            uint8_t k = (uint8_t)(SBC_TONE_FRAMES - j->ix < left ? SBC_TONE_FRAMES - j->ix : left);
            bt_play_push(&s->play, k_sbc_tone[j->ix], SBC_TONE_FRAME_LEN, k, (uint32_t)now);
            j->ix = (uint16_t)((j->ix + k) % SBC_TONE_FRAMES);
            left = (uint8_t)(left - k);
        }
        j->sent++;
        j->ideal_ns += j->dur_ns;
        if (phone) continue;
        uint64_t rel = j->t0_us + j->ideal_ns / 1000u;
        if (j->jitter_ms) rel += inj_rand(j) % (j->jitter_ms * 1000u);
        uint32_t in10 = (uint32_t)((j->ideal_ns / 1000000u) % 10000u);
        if (j->stall_ms && in10 < j->stall_ms) rel += (uint64_t)(j->stall_ms - in10) * 1000u;
        if (rel > j->release_us) j->release_us = rel;
    }
}
#endif

// Stream following and the estimator window; decode (and the bench injector) run at the delivery points.
static void play_poll(BtSel *s) {
    BtPlay *p = &s->play;
    sync_stream(s);
    uint32_t t = time_us_32();
    if (s_settle) settle_poll(s, t);
    if (s->gap_us) {   // before the window closes: a skip the outputs made belongs to the window that saw it
        gap_limit(s);   // the output latency can change under a running stream
        skip_trueup(s);
    }
    else if ((int32_t)(t - s->drain_us) > (int32_t)BT_PREFILL_MAX_US) bt_audio_prefill_end();   // a handshake that never finished
    bt_play_tick(p, t);
    if (t - s->win_us >= 1000000u) {
        s->cpu_permille = (uint16_t)(s->cpu_us / ((t - s->win_us) / 1000u));
        bt_audio_cpu_q8 = bt_audio_live ? bt_play_cpu_q8(s->cpu_permille) : 0u;
        s->cpu_us = 0;
        s->win_us = t;
        s->peak_shown = s->peak;
        s->peak = 0;
    }
    BTP(btp_add(BTP_EST, time_us_32() - t);)
    refresh_live();
}

// play_poll() could act at now. Inlined so the RAM poll gate keeps it in its own body.
static inline __attribute__((always_inline)) bool play_due(const BtSel *s, uint32_t now) {
    const BtPlay *p = &s->play;
    if (bt_play_tick_due(p, now) || now - s->win_us >= 1000000u) return true;
    const BtHost *h = s_bt ? &s_bt->host : NULL;
    if (!injecting(s) && (h && h->av.state == BT_AV_STREAMING ? h->ms.starts != s_starts
                                                                : p->state != BT_PLAY_IDLE && !p->ending))
        return true;
    bool live = bt_play_ready(p);
    return live != bt_audio_live || (!live && bt_audio_cpu_q8);
}

// Errs towards true: a false must mean bt_audio_poll() would change nothing, save the work that rides the
// LED heartbeat's 0.5 s full pass: window clock, pause threshold, bt_host_tick() (retry, AVRCP and delay
// report follows), the auto switch's return and the Bluetooth notify events. With the output on also
// bt_duo_tick() (whose turn it is to call), the headphones' hold for a Wi-Fi join and lending the ADAT ring.
bool RADIO_HOT_RAM(bt_audio_poll_due)(uint32_t now) {
    if (!lease_wanted()) return false;
    const BtSel *s = s_sel;
    if (s && play_due(s, now)) return true;
    const BtLease *l = s_bt;
    if (l) return l->host.ms.starts != s_auto_seen || reach_due(l, now);
    return true;   // the lease to take
}

#ifdef DSPI_BT_PROF
// Counts which bt_audio_poll_due() terms hold, for the full-pass reason buckets (bench).
void bt_audio_poll_why(uint32_t now) {
    const BtSel *s = s_sel;
    if (s) {
        const BtPlay *p = &s->play;
        if (bt_play_tick_due(p, now)) bt_prof.b[BTP_BTA_TICK].calls++;
        if (now - s->win_us >= 1000000u) bt_prof.b[BTP_BTA_WIN].calls++;
        const BtHost *h = s_bt ? &s_bt->host : NULL;
        if (!injecting(s) && (h && h->av.state == BT_AV_STREAMING ? h->ms.starts != s_starts
                                                                    : p->state != BT_PLAY_IDLE && !p->ending))
            bt_prof.b[BTP_BTA_START].calls++;
        bool live = bt_play_ready(p);
        if (live != bt_audio_live || (!live && bt_audio_cpu_q8)) bt_prof.b[BTP_BTA_LIVE].calls++;
    }
    const BtLease *l = s_bt;
    if (!l || l->host.ms.starts != s_auto_seen || reach_due(l, now)) bt_prof.b[BTP_BTA_REACH].calls++;
}
#endif

void bt_audio_poll(bool busy) {
    (void)busy;
#ifdef WL_SHARE_WIFI_STREAMS
    // A new Wi-Fi source ORs its own terms in here. A stream's start waits for this full pass.
#if defined(DSPI_RADIO_VBAN)
    wl_share_hold_pass(&s_wifi, airplay_plays(), airplay_sel() || vban_sel(), time_us_32());
#else
    wl_share_hold_pass(&s_wifi, airplay_plays(), airplay_sel(), time_us_32());
#endif
#ifdef DSPI_BT_SOURCE
    s_wifi_hp.on = s_wifi.on;   // one hold, and a link drop of its own
    s_wifi_hp.until = s_wifi.until;
    if (!s_wifi.on) s_wifi_hp.dropped = false;
#endif
#endif
    if (!lease_wanted()) {
        bt_note();   // the lease ended with the sink: one event says the phone is gone
        return;
    }
    if (s_sel) play_poll(s_sel);
    if (!s_bt) lease_take();
    reach_sync(s_bt);
#ifdef DSPI_BT_SOURCE
    // A call now would drown the access point's handshake; one after another, as a round makes them, would let no attempt begin.
    s_bt->hp.src.hold = s_rb->wifi.state == WIFI_ST_JOINING || wifi_join_owed(&s_rb->wifi, time_us_32());
    reserve_lend();
    bt_duo_tick(&s_bt->duo, time_us_32());
    if (s_bt->duo.hp) bt_host_rssi_kick(&s_bt->hp, time_us_32());
#else
    bt_host_tick(&s_bt->host, time_us_32());
#endif
    bt_host_rssi_kick(&s_bt->host, time_us_32());
#ifdef DSPI_BT_SOURCE
    if (s_bt->host.connected && s_bt->host.encrypted) memcpy(s_last_phone, s_bt->host.peer, 6);
    resume_poll();
#endif
    auto_switch(&s_bt->host);
    auto_return(&s_bt->host);
    bt_note();
}

#ifdef DSPI_RADIO_BENCH
void bt_audio_bench_poll(void) {
    BTP(bt_prof.passes++;)
    BtSel *s = s_sel;
    if (s && play_due(s, time_us_32())) play_poll(s);
}
#endif

void bt_audio_stream_facts(CsStream *o) {
    const BtHost *h = s_bt ? &s_bt->host : NULL;
    memset(o, 0, sizeof *o);
    o->state = !(s_cfg & BT_CFG_ON) ? CS_STREAM_OFF : !h || !h->connected ? CS_STREAM_IDLE
             : h->av.state != BT_AV_STREAMING ? CS_STREAM_CONNECTED : CS_STREAM_ON;
    if (o->state != CS_STREAM_ON) return;
#ifdef DSPI_BT_AAC
    if (h->av.codec == BT_CODEC_AAC) {
        o->codec = "AAC";
        o->hz = stream_rate(h);
        o->bps = rate_win_bps(&h->ms.aac_rate, time_us_32());
        return;
    }
#endif
#ifdef DSPI_BT_APTX
    if (BT_CODEC_IS_APTX(h->av.codec)) {
        o->codec = h->av.codec == BT_CODEC_APTX_HD ? "aptX HD" : "aptX";
        o->hz = stream_rate(h);
        o->bps = rate_win_bps(&h->ms.aac_rate, time_us_32());   // the payload window aptX shares with AAC
        return;
    }
#endif
    o->codec = "SBC";
    o->hz = rate_of(h->av.sbc);
    o->bps = sbc_bitrate(h->ms.last_hdr);   // the newest frame's bitpool: phones move it below the maximum
}

int8_t bt_audio_signal(void) { return s_bt && s_bt->host.connected ? s_bt->host.rssi : (int8_t)BT_RSSI_NONE; }

uint16_t bt_audio_buffer_ms(void) {
    const BtSel *s = s_sel;
    if (!s || !bt_audio_live) return 0u;
    const BtPlay *p = &s->play;
    float ms = p->ref_n ? p->fill_ms : (float)bt_play_fill_samples(p) * 1000.0f / (float)(p->rate ? p->rate : 44100u);
    return ms < 1.0f ? 1u : ms > 60000.0f ? 60000u : (uint16_t)(ms + 0.5f);
}

int bt_audio_remote(uint8_t action) {
    int r = s_bt ? bt_rc_pass(&s_bt->host, action) : -1;
#ifdef DSPI_BT_SOURCE
    bt_resume_user(&s_resume, action, r > 0);
#endif
    if (r > 0) {
        s_rc_last = action;
        s_rc_sent++;
    }
    return r;
}

void bt_audio_remote_status(uint8_t out[BT_REMOTE_STATUS_LEN]) {
    memset(out, 0, BT_REMOTE_STATUS_LEN);
    out[1] = s_rc_last;
    out[3] = s_rc_sent;
    if (!s_bt) return;
    const BtHost *h = &s_bt->host;
    uint16_t now = delay_get(NULL);
    out[0] = (uint8_t)((h->rc.ch ? 0x01u : 0u) | (bt_rc_toggle_pauses(h) ? 0x02u : 0u) | (h->av.dr & 0x0Fu) << 2);
    out[2] = h->rc.pt >> 4;
    out[4] = (uint8_t)h->av.dr_sent;
    out[5] = (uint8_t)(h->av.dr_sent >> 8);
    out[6] = (uint8_t)now;
    out[7] = (uint8_t)(now >> 8);
}

static void put32(uint8_t *p, uint32_t v);

void bt_audio_now_playing(uint8_t out[BT_NOW_PLAYING_LEN]) {
    memset(out, 0, BT_NOW_PLAYING_LEN);
    uint32_t pos, len;
    bt_audio_np_progress(&pos, &len);
    put32(out + 164, len);
    put32(out + 168, pos);
    if (!s_bt) return;
    const BtHost *h = &s_bt->host;
    const BtNowPlaying *np = &h->np;
    _Static_assert(4u + sizeof np->title + sizeof np->artist + sizeof np->album + 8u == BT_NOW_PLAYING_LEN, "layout");
    uint16_t f = np->flags;
    uint8_t pf = h->rc.ch ? np->pf : 0u;
    out[3] = (uint8_t)((pf & BT_NP_RUN ? 0x01u : 0u) | (pf & BT_NP_LEN_ATTR ? 0x02u : 0u) |
                       (pf & BT_NP_POS_OUT ? 0x04u : 0u) | (pf & BT_NP_NOSUP ? 0x08u : 0u) |
                       (f & BT_NP_EV(2, BT_NP_HELD) ? 0x10u : 0u) | (f & BT_NP_EV(2, BT_NP_OFF) ? 0x20u : 0u));
    out[0] = (uint8_t)((h->rc.ch ? 0x01u : 0u) | (f & BT_NP_EV(0, BT_NP_HELD) ? 0x02u : 0u) |
                       (f & BT_NP_EV(1, BT_NP_HELD) ? 0x04u : 0u) | (f & BT_NP_EV(0, BT_NP_OFF) ? 0x08u : 0u) |
                       (f & BT_NP_EV(1, BT_NP_OFF) ? 0x10u : 0u) | (f & BT_NP_PS_KNOWN ? 0x20u : 0u) |
                       (bt_rc_toggle_pauses(h) ? 0x40u : 0u) | (f & BT_NP_ATTR_OUT ? 0x80u : 0u));
    out[1] = f & BT_NP_PS_KNOWN ? np->ps : 0xFFu;
    out[2] = np->seq;
    memcpy(out + 4, np->title, sizeof np->title);
    memcpy(out + 4 + sizeof np->title, np->artist, sizeof np->artist);
    memcpy(out + 4 + sizeof np->title + sizeof np->artist, np->album, sizeof np->album);
}

_Static_assert(BT_AUDIO_NP_TEXT_MAX == BT_NP_TITLE && BT_NP_TITLE >= BT_NP_ARTIST && BT_NP_TITLE >= BT_NP_ALBUM,
               "the longest now playing field");
_Static_assert(BT_AUDIO_NP_LINE_MAX == BT_NP_TITLE + 3u + BT_NP_ARTIST - 1u && BT_NP_ARTIST >= BT_NP_ALBUM,
               "the longest joined line");
const char *bt_audio_np_text(uint8_t field) {
    if (!s_bt || field > 2) return "";
    const BtNowPlaying *np = &s_bt->host.np;
    return field == 0 ? np->title : field == 1 ? np->artist : np->album;
}

uint8_t bt_audio_np_seq(void) { return s_bt ? s_bt->host.np.seq : 0u; }

_Static_assert(BT_AUDIO_NP_UNKNOWN == BT_NP_UNKNOWN, "one sentinel");
void bt_audio_np_progress(uint32_t *pos_ms, uint32_t *len_ms) {
    const BtHost *h = s_bt ? &s_bt->host : NULL;
    bool on = h && h->rc.ch && h->np.len_ms;   // a host not yet through bt_rc_reset() holds zeros
    *len_ms = on ? h->np.len_ms : BT_NP_UNKNOWN;
    *pos_ms = h ? bt_rc_np_pos(h, time_us_32()) : BT_NP_UNKNOWN;
}

_Static_assert(BT_AUDIO_NP_STOPPED == 1 && BT_AUDIO_NP_PAUSED == 2 && BT_AUDIO_NP_PLAYING == 3, "bt_auto_play()");
uint8_t bt_audio_np_state(void) { return s_bt ? bt_auto_play(&s_bt->host) : (uint8_t)BT_AUDIO_NP_NONE; }

// A host not yet configured reads the name in its own script, so only a live one needs telling.
void bt_audio_rename(void) {
    if (s_bt) bt_host_rename(&s_bt->host);
}

// ---- Bluetooth as the input source ----

bool bt_audio_selectable(void) {
#ifdef DSPI_RADIO_BENCH
    if (wireless_absent) return true;   // the injector's playout on a plain Pico: no host, no lease
#endif
    return (s_cfg & BT_CFG_ON) != 0;
}

#ifdef DSPI_BT_SOURCE
// ---- Bluetooth as a source (radio/bt_src.h) ----

enum { SRC_CFG = 1, SRC_ADDR = 2, SRC_FORGET = 4 };
static struct {                  // settings queued for the next write
    uint8_t what, cfg, addr[6], gone[6];
} s_src_q;
static uint32_t s_src_win, s_src_us;
static uint16_t s_src_last, s_src_worst, s_src_permille;

static bool src_queue(uint8_t what) {
    if (wireless_bt_src_queue() != 0) return false;
    s_src_q.what |= what;
    return true;
}

// The headphones the user connected or paired: the ones to call from now on.
static void src_choose(const uint8_t addr[6]) {
    memcpy(s_hp, addr, 6);
    memcpy(s_src_q.addr, addr, 6);
    src_queue(SRC_ADDR);
}

void bt_audio_src_apply(RadioStoreRec *n) {
    if (n) {
        if (s_src_q.what & SRC_CFG) n->bt_src = s_src_q.cfg;
        if (s_src_q.what & SRC_FORGET) radio_store_src_forget(n, s_src_q.gone);
        if (s_src_q.what & SRC_ADDR) radio_store_src_choose(n, s_src_q.addr);
    }
    s_src_q.what = 0;
}

void bt_audio_src_config(const RadioStoreRec *r) {
    uint8_t v = r ? r->bt_src : 0u;
    bool send = (v & RADIO_BT_SRC_SEND) != 0;
    if (r) memcpy(s_hp, r->bt_src_addr, 6);
    else memset(s_hp, 0, 6);
    bt_tap.want = (uint8_t)RADIO_BT_SRC_PAIR(v);
    if (send == s_send) return;
    resume_note(true);
    if (s_bt) lease_end();   // the next poll starts Bluetooth with one host more or less
    s_send = send;
    wireless_wake();
}

// At most one SBC frame encoded or one packet queued.
void bt_audio_src_poll(void) {
    BtLease *l = s_bt;
    if (!l || !l->duo.hp) return;
    BtHost *h = &l->hp;
    uint32_t t = time_us_32();
    if (bt_src_run(h, t, audio_state.freq)) wireless_wake();
    uint32_t dt = time_us_32() - t;
    if (h->src.running) {
        s_src_us += dt;
        if (dt > 20u) s_src_last = (uint16_t)dt;
        if (dt > s_src_worst) s_src_worst = (uint16_t)(dt > 0xFFFFu ? 0xFFFFu : dt);
    }
    if (t - s_src_win >= 1000000u) {
        s_src_permille = (uint16_t)(s_src_us / ((t - s_src_win) / 1000u));
        bt_src_cpu_q8 = (uint16_t)(s_src_permille * 2560u / 100u);   // permille to percent in Q8
        s_src_us = 0;
        s_src_win = t;
    }
    if (h->src.user && h->encrypted && !memcmp(h->peer, h->src.target, 6) && !wireless_bt_src_pending()) {   // bonded before, perhaps as a phone
        BtBonds s = bonds();
        const uint8_t *b = bt_bonds_find(&s, h->src.target);
        if (b && (!(b[B_TYPE] & RADIO_BOND_IS_HP) || memcmp(h->src.target, s_hp, 6) != 0)) src_choose(h->src.target);
    }
}

static void addr_msb(uint8_t *o, const uint8_t *a) {
    for (unsigned i = 0; i < 6u; i++) o[i] = a[5u - i];
}

// Little-endian fields; layout in pages/radio.def (BT_SOURCE).
void bt_audio_src_get(uint8_t o[BT_SRC_STATUS_LEN], uint16_t index) {
    memset(o, 0, BT_SRC_STATUS_LEN);
    const BtHost *h = s_bt && s_bt->duo.hp ? &s_bt->hp : NULL;
    if (index == BT_SRC_GET_CONFIG) {
        BtBonds s = bonds();
        o[0] = s_send;
        o[1] = bt_tap.want;
        o[2] = (uint8_t)((wireless_bt_src_pending() ? 1u : 0u) | (bt_bonds_hp_ok(&s, s_hp) ? 2u : 0u) |
                         (lease_wanted() ? 4u : 0u));   // Bluetooth runs
        addr_msb(o + 4, s_hp);
        return;
    }
    if (!h) return;
    const BtSrc *s = &h->src;
    if (index == BT_SRC_GET_BOTH) {
        const BtHost *ph = &s_bt->host;
        o[0] = (uint8_t)((ph->connected ? 1u : 0u) | (h->connected ? 2u : 0u));
        o[1] = ph->lead & 0x0Fu;
        o[2] = h->lead & 0x0Fu;
        memcpy(o + 4, &ph->call_waits, 2);
        memcpy(o + 6, &h->call_waits, 2);
        memcpy(o + 8, &s->rsv.units, 4);
        memcpy(o + 12, &s->rsv_max, 4);
        memcpy(o + 16, &s->skipped, 4);
        memcpy(o + 20, &s->rsv_drops, 4);
        memcpy(o + 24, &s->rsv.cap, 4);
        memcpy(o + 28, &s_bt->duo.lost, 2);
        return;
    }
    if (index) {   // one inquiry result
        if (index > s->n_found) return;
        const BtSrcFound *f = &s->found[index - 1u];
        o[0] = 1;
        o[1] = (uint8_t)f->rssi;
        addr_msb(o + 2, f->addr);
        for (unsigned i = 0; i < 3u; i++) o[8 + i] = f->cod[2u - i];
        memcpy(o + 12, f->name, sizeof f->name);
        return;
    }
    o[0] = (uint8_t)(1u | (h->state == BT_HOST_READY ? 2u : 0u) | (h->connected ? 4u : 0u) | (h->encrypted ? 8u : 0u) |
                     (h->av.state == BT_AV_STREAMING ? 16u : 0u) | (s->scanning || s->scan_want ? 32u : 0u) |
                     (s->user || s->page_want ? 64u : 0u) | (s->running && !s->quiet && bt_tap.on ? 128u : 0u));
    o[1] = BT_INI_PH(h->ini);
    o[2] = h->av.state;
    o[3] = h->err;
    o[4] = h->err_status;
    o[5] = h->disc_reason;
    memcpy(o + 6, &h->err_op, 2);
    addr_msb(o + 8, h->peer);
    o[14] = s->n_found;
    o[15] = s->fpp;
    memcpy(o + 16, h->av.sbc, 4);
    memcpy(o + 20, &s->flen, 2);
    if (h->av.media) memcpy(o + 22, &h->ch[h->av.media - 1u].rmtu, 2);
    memcpy(o + 24, &s->packets, 4);
    memcpy(o + 28, &s->frames, 4);
    memcpy(o + 32, &s->skipped, 4);
    memcpy(o + 36, &s->silent, 4);
    memcpy(o + 40, &s->backlog_max_ms, 2);
    memcpy(o + 42, &s_src_last, 2);
    memcpy(o + 44, &s_src_worst, 2);
    memcpy(o + 46, &s_src_permille, 2);
    o[48] = bt_tap.pair;
    o[49] = (uint8_t)h->rssi;
    memcpy(o + 50, &h->acl_mtu, 2);
    memcpy(o + 52, &s->rate, 4);
    memcpy(o + 56, &s->starts, 2);
    memcpy(o + 58, &h->n[BT_N_QUEUE_FULL], 2);
    memcpy(o + 60, &h->n[BT_N_CMD_FAILS], 2);
}

int bt_audio_src_set(const uint8_t *in, uint16_t n) {
    static const uint8_t zero[6];
    switch (in[0]) {   // settings, whatever the direction
    case BT_SRC_OP_CONFIG:   // u8 send, u8 pair
        if (n != 3 || in[1] > 1u || in[2] >= BT_TAP_PAIRS) return -2;
        s_src_q.cfg = (uint8_t)((in[1] ? RADIO_BT_SRC_SEND : 0u) | in[2] << 1);
        return src_queue(SRC_CFG) ? 0 : -1;
    case BT_SRC_OP_FORGET:
        if (n != 1) return -2;
        if (!memcmp(s_hp, zero, 6)) return 0;
        if ((s_src_q.what & SRC_FORGET) || !src_queue(SRC_FORGET)) return -1;   // one at a time
        if (s_bt && s_bt->duo.hp) {   // the phone's link stays
            bt_host_disconnect(&s_bt->hp);
            if (s_bt->out.bond_pending && !memcmp(s_bt->out.bond + B_ADDR, s_hp, 6)) {
                memset(s_bt->out.bond, 0, sizeof s_bt->out.bond);
                s_bt->out.bond_pending = false;
            }
        }
        s_src_q.what &= (uint8_t)~SRC_ADDR;
        memcpy(s_src_q.gone, s_hp, 6);
        memset(s_hp, 0, 6);   // from now on they may not connect
        return 0;
    default: break;
    }
    if (!s_bt || !s_bt->duo.hp) return -1;
    BtHost *h = &s_bt->hp;
    bool ok = true;
    switch (in[0]) {
    case BT_SRC_OP_SCAN:   // u8 length, 1.28 s units
        if (n != 2) return -2;
        ok = !bt_audio_wifi_hold() && bt_src_scan(h, in[1]);
        break;
    case BT_SRC_OP_CONNECT: {   // address MSB first (zeros: the chosen headphones), u8 1 pair afresh
        if (n != 8) return -2;
        uint8_t a[6];
        addr_msb(a, in + 1);
        if (!memcmp(a, zero, 6)) memcpy(a, s_hp, 6);
        if (!memcmp(a, zero, 6)) return -1;
        if (s_bt->host.connected && !memcmp(a, s_bt->host.peer, 6)) return -1;   // it is here as a phone
        ok = !bt_audio_wifi_hold() && bt_src_connect(h, a, in[7] != 0);
        break;
    }
    case BT_SRC_OP_DISCONNECT: bt_src_disconnect(h); break;
    case BT_SRC_OP_CLEAR:
        s_src_worst = 0;
        h->src.waits = 0;
        h->src.backlog_max_ms = 0;
        break;
    default: return -2;
    }
    wireless_wake();
    return ok ? 0 : -1;
}
#endif

void bt_audio_select(void) {
    if (s_sel) return;
    input_arena_claim(INPUT_ARENA_WIRELESS);
    codec_ovl_drop();   // a bench may have loaded the tail under USB before another input wrote it
    BtSel *s = sel_mem();
    memset(s, 0, sizeof *s);
#ifdef DSPI_RADIO_BENCH
    memset(&s_inj, 0, sizeof s_inj);
    memset(&s_dec, 0, sizeof s_dec);
    memset(&bt_headroom, 0, sizeof bt_headroom);
    bt_headroom_clear();
#endif
    bt_play_init(&s->play, (uint8_t *)s + BT_SEL_RING_OFF, BT_SEL_END - BT_SEL_RING_OFF);
    s->win_us = time_us_32();
    gap_limit(s);
    s_skip_seen = slot_skipped_frames(0);
    s_ahead = 0;
    s_armed = false;
    s_settle = 0;
    s_sel = s;
    bt_audio_on_input = true;
    s_starts = s_bt ? (uint16_t)(s_bt->host.ms.starts - 1u) : 0u;   // a stream already running starts now
    sync_stream(s);
    refresh_live();
    wireless_wake();   // reachable now: the stored scan bits apply again
}

void bt_audio_deselect(void) {
    if (!s_sel) return;
    s_sel = NULL;
    codec_ovl_drop();   // the arena's tail and codec_dec go to the next input
#ifdef DSPI_BT_AAC
    codec_dec_release(CODEC_OWNER_AAC);   // the tables go with the arena
#endif
#ifdef DSPI_BT_APTX
    codec_dec_release(CODEC_OWNER_APTX);
#endif
    bt_audio_live = bt_audio_on_input = false;
    cpu_share_clear();
    input_arena_release(INPUT_ARENA_WIRELESS);
    input_servo_reset();   // park the VCXO; no longer tracking
    wireless_wake();   // without AUTO_SWITCH: scan 0 and the link dropped
}

bool bt_audio_locked(void) {
    refresh_live();
    return bt_audio_live;
}

uint32_t bt_audio_rate(void) { return s_sel && s_sel->play.state != BT_PLAY_IDLE ? s_sel->play.rate : 0u; }

// Steps while the stage has room. A slice's first step finds the decoder out of the XIP cache and
// costs about twice a later one, so the next step is judged by the last, not the worst.
static void RADIO_HOT_RAM(decode_ahead)(BtSel *s) {
    BtPlay *p = &s->play;
#if defined(DSPI_RADIO_BENCH) && defined(DSPI_BT_AAC)
    // The product loop below with step figures by kind, and two A/B options: steps timed with IRQs
    // masked (slices then count step time only), and output runs started only with room for a whole run.
    uint32_t start = p->aac && (s_ainj.flags & AINJ_RUN) ? BT_PLAY_AAC_RUN : DECODE_START;
    if (!bt_play_wants_decode(p) || (p->state == BT_PLAY_RUN && bt_play_room(p) < start)) return;
    bool noirq = (s_ainj.flags & AINJ_NOIRQ) && s_inj.mode == BT_INJ_AAC;
    uint32_t t0 = time_us_32(), t = t0, unit = 0, busy = 0;
    uint8_t kind = step_kind(p);
    for (;;) {
        uint32_t irq = noirq ? save_and_disable_interrupts() : 0u;
        uint32_t ts = noirq ? time_us_32() : t;
        const AacSide *dg = kind == 2 ? &p->aac->dec->s : NULL;
        uint32_t tag = dg ? (uint32_t)dg->phase | (uint32_t)dg->ch << 4 | (uint32_t)dg->sub << 8 | (uint32_t)dg->g << 16 |
                                (uint32_t)dg->sfb << 24
                          : 0u;
        bool did = bt_play_decode_step(p);
        uint32_t t1 = time_us_32();
        if (noirq) restore_interrupts(irq);
        if (!did) break;
        unit = t1 - ts;
        busy += unit;
        s_dec.steps++;
        if (unit > s_dec.worst_step) s_dec.worst_step = (uint16_t)(unit > 0xFFFFu ? 0xFFFFu : unit);
        if (unit > s_dec.worst_kind[kind]) {
            s_dec.worst_kind[kind] = (uint16_t)(unit > 0xFFFFu ? 0xFFFFu : unit);
            s_dec.worst_at[kind] = p->st.played;
            if (kind == 2) s_dec.worst_tag = tag;
        }
        s_dec.n_kind[kind]++;
        s_dec.us_kind[kind] += unit;
        s_dec.over_kind[kind] += unit > 60u;
        if (unit > 60u) {
            s_dec.over_all++;
            s_dec.over_first += busy == unit;
        }
        kind = step_kind(p);
        t = t1;
        uint32_t el = noirq ? busy : t - t0;
        if (el + unit > DECODE_SLICE_US || SLICE_SHUT(p, el) || !bt_play_wants_decode(p)) break;
    }
    if (noirq) t = t0 + busy;
#else
    if (!bt_play_wants_decode(p) || (p->state == BT_PLAY_RUN && bt_play_room(p) < DECODE_START)) return;
    uint32_t t0 = time_us_32(), t = t0, unit = 0;
    while (bt_play_decode_step(p)) {
        uint32_t t1 = time_us_32();
        unit = t1 - t;
#ifdef DSPI_RADIO_BENCH
        s_dec.steps++;
        if (t1 - t > s_dec.worst_step) s_dec.worst_step = (uint16_t)(t1 - t > 0xFFFFu ? 0xFFFFu : t1 - t);
#endif
        t = t1;
        if (t - t0 + unit > DECODE_SLICE_US || SLICE_SHUT(p, t - t0) || !bt_play_wants_decode(p)) break;
    }
#endif
#ifdef DSPI_RADIO_BENCH
    s_dec.slices++;
    s_dec.long_slices += t - t0 > 100u;
    s_dec.us += t - t0;
#endif
    BTP(btp_add(BTP_AHEAD, t - t0);)
    s->cpu_us += t - t0;
    if (t - t0 > s->worst_dec_us) s->worst_dec_us = (uint16_t)(t - t0 > 0xFFFFu ? 0xFFFFu : t - t0);
}

#ifdef DSPI_BT_APTX
// pull_slow() for an aptX HD stream, whose take bt_play_take() refuses: its 24-bit stage scales to float.
static RADIO_COLD int16_t pull_apt(BtSel *s, uint32_t n, uint32_t t0, int16_t pk) {
    int32_t rd = t0 - s->pull_us >= s->gap_us ? -1 : bt_play_take32(&s->play, n);
    if (rd >= 0)
        return (int16_t)bt_play_copy32_f32(&s->play, rd, n, buf_l, buf_r, global_preamp_linear[0], global_preamp_linear[1], pk);
    int32_t l[48], r[48];
    if (!s->gap_us) {
        memset(buf_l, 0, n * sizeof buf_l[0]);
        memset(buf_r, 0, n * sizeof buf_r[0]);
        return pk;
    }
    if (t0 - s->pull_us > s->gap_us) pull_gap(s, t0, false);
    uint32_t steps = 1;   // one decode step at most in a delivery: decode-ahead does the rest
    for (uint32_t done = 0; done < n;) {
        uint32_t k = n - done < 48u ? n - done : 48u;
        bt_play_pull32(&s->play, l, r, k, t0, &steps);
        for (uint32_t i = 0; i < k; i++) {
            int32_t a = (l[i] < 0 ? -(l[i] + 1) : l[i]) >> 8, b = (r[i] < 0 ? -(r[i] + 1) : r[i]) >> 8;
            if (a > pk) pk = (int16_t)a;
            if (b > pk) pk = (int16_t)b;
            buf_l[done + i] = (float)l[i] * (1.0f / 8388608.0f) * global_preamp_linear[0];
            buf_r[done + i] = (float)r[i] * (1.0f / 8388608.0f) * global_preamp_linear[1];
        }
        done += k;
    }
    return pk;
}

// BtAptx's pull until its RAM copy is in place, and that copy's fallback.
static int32_t pull_apt_play(void *p, uint32_t n, int32_t pk, uint32_t t0) {
    return pull_apt((BtSel *)(void *)((uint8_t *)p - offsetof(BtSel, play)), n, t0, (int16_t)pk);
}
#endif

// Any pull bt_play_take() declines: underrun, fade, cut, state change or inline decode (flash).
static RADIO_COLD int16_t pull_slow(BtSel *s, uint32_t n, uint32_t t0, int16_t pk) {
#ifdef DSPI_BT_APTX
    if (s->play.apt) return pull_apt(s, n, t0, pk);
#endif
    int16_t l[48], r[48];
    if (!s->gap_us) {   // the handshake's prefill is silence: the audio resumes at its own time after it
        memset(buf_l, 0, n * sizeof buf_l[0]);
        memset(buf_r, 0, n * sizeof buf_r[0]);
        return pk;
    }
    if (t0 - s->pull_us > s->gap_us) pull_gap(s, t0, false);
    BTP(bt_prof.dec_inline = true;)
#if defined(DSPI_RADIO_BENCH) && defined(DSPI_BT_AAC)
    uint32_t inl_t = time_us_32(), inl_steps = bt_headroom.pull_steps;
#endif
    for (uint32_t done = 0; done < n;) {
        uint32_t k = n - done < 48u ? n - done : 48u;
        bt_play_pull(&s->play, l, r, k, t0);
        for (uint32_t i = 0; i < k; i++) {
            int16_t a = l[i] < 0 ? (int16_t)-(l[i] + 1) : l[i], b = r[i] < 0 ? (int16_t)-(r[i] + 1) : r[i];
            if (a > pk) pk = a;
            if (b > pk) pk = b;
#if PICO_RP2350
            buf_l[done + i] = (float)l[i] * (1.0f / 32768.0f) * global_preamp_linear[0];
            buf_r[done + i] = (float)r[i] * (1.0f / 32768.0f) * global_preamp_linear[1];
#else
            buf_l[done + i] = fast_mul_q28((int32_t)l[i] << 14, global_preamp_mul[0]);   // the S/PDIF scale
            buf_r[done + i] = fast_mul_q28((int32_t)r[i] << 14, global_preamp_mul[1]);
#endif
        }
        done += k;
    }
#if defined(DSPI_RADIO_BENCH) && defined(DSPI_BT_AAC)
    if (bt_headroom.pull_steps != inl_steps) {   // the stage ran dry inside the pull: decoded inline
        uint32_t dt = time_us_32() - inl_t;
        s_ainj.inl_n++;
        s_ainj.inl_us += dt;
        s_ainj.inl_steps += bt_headroom.pull_steps - inl_steps;
        if (dt > s_ainj.inl_max_us) s_ainj.inl_max_us = (uint16_t)(dt > 0xFFFFu ? 0xFFFFu : dt);
    }
#endif
    BTP(bt_prof.dec_inline = false;)
    return pk;
}

// Pull model: the playout hands out what slot 0 needs, silence included, so the outputs never
// starve while the input is locked (siggen_pump() paces the same way). Decode runs ahead in slices,
// so a delivery copies; one the stage cannot cover waits unless slot 0 is about to run dry.
// RAM like its caller: a stage that covers the pull goes straight to the input buffers in one pass.
static void RADIO_HOT_RAM(deliver_pull)(BtSel *s) {
    BTP(bt_prof.dlv_slow = true;)
    uint32_t min_frames, n = producer_block_bounds(&min_frames);
    if (!n) return;
    uint32_t k = bt_play_pullable(&s->play, n);
    if (k < min_frames) {
        uint32_t fill;
        if (!output_rings_any_enabled() || (get_slot_consumer_fill_frames(0, &fill) && fill >= min_frames)) {
            s->waits++;
            return;
        }
        s->inline_dec++;
    } else {
        n = k;
    }
    uint32_t t0 = time_us_32();
    int16_t pk = s->peak;
    // A gap past the output ring's cover takes the slow path, which hands the pause to the playout.
    int32_t rd = t0 - s->pull_us >= s->gap_us ? -1 : bt_play_take(&s->play, n);
    if (rd < 0) {
#ifdef DSPI_BT_APTX
        if (rd == BT_PLAY_TAKE_APTX) pk = (int16_t)s->play.apt->pull(&s->play, n, pk, t0);   // RAM once in place
        else
#endif
        pk = pull_slow(s, n, t0, pk);
    } else {   // the preamp is read once a pull, as the S/PDIF poll does
#if PICO_RP2350
        pk = (int16_t)bt_play_copy_f32(&s->play, rd, n, buf_l, buf_r, global_preamp_linear[0], global_preamp_linear[1], pk);
#else
        pk = (int16_t)bt_play_copy_q28(&s->play, rd, n, buf_l, buf_r, global_preamp_mul[0], global_preamp_mul[1], pk);
#endif
    }
    s->peak = pk;
    s->pull_us = t0;
    uint32_t dt = time_us_32() - t0;
    BTP(btp_add(BTP_PULL, dt);)
    s->cpu_us += dt;
    if (dt > s->worst_deliver_us) s->worst_deliver_us = (uint16_t)(dt > 0xFFFFu ? 0xFFFFu : dt);
    BTP(uint32_t btp_t = time_us_32();)
    process_input_block(n);
    BTP(btp_add(BTP_PIPE, time_us_32() - btp_t);)
    refresh_live();
}

#ifdef DSPI_RADIO_BENCH
static RADIO_COLD void inject_run(BtSel *s) {
    BTP(uint32_t btp_i = time_us_32(); bt_prof.dlv_slow = true;)
    inject_step(s);
    BTP(btp_add(BTP_INJECT, time_us_32() - btp_i);)
}
#endif

static inline __attribute__((always_inline)) void deliver_core(void) {
    BtSel *s = s_sel;
    if (!s) return;
#ifdef DSPI_RADIO_BENCH
    if (s_inj.mode) inject_run(s);
#endif
    decode_ahead(s);
    bool live = bt_play_ready(&s->play);
    live_set(live);
    if (!live || output_type_switch_in_progress || slot_fill_at_target(0)) return;
    deliver_pull(s);
}

#ifdef DSPI_BT_PROF
// DLV_RAM: the calls that returned without entering flash (no pull, no injector).
void RADIO_HOT_RAM(bt_audio_deliver)(void) {
    uint32_t t = time_us_32();
    bt_prof.dlv_slow = false;
    deliver_core();
    uint32_t dt = time_us_32() - t;
    btp_add(BTP_DELIVER, dt);
    if (!bt_prof.dlv_slow) btp_add(BTP_DLV_RAM, dt);
}
#else
void RADIO_HOT_RAM(bt_audio_deliver)(void) { deliver_core(); }
#endif

static float play_hz(const BtSel *s) { return (float)s->play.rate * (1.0f + s->play.ppm * 1e-6f); }

void bt_audio_seed_servo(void) {
    if (s_sel && s_sel->play.rate) input_servo_seed(play_hz(s_sel), s_sel->play.rate);
}

void bt_audio_servo(void) {
    static uint32_t last_us;
    if (!s_sel || !bt_audio_live || s_sel->play.rate != audio_state.freq) return;
    BTP(uint32_t btp_t = time_us_32();)
    if (input_servo_tick_due(&last_us)) {
        uint32_t t = time_us_32();   // the share counts ticks, not the checks that find none due
        input_servo_apply(play_hz(s_sel), -1);
        s_sel->cpu_us += time_us_32() - t;
    }
    BTP(btp_add(BTP_SERVO, time_us_32() - btp_t);)
}

#ifdef DSPI_RADIO_BENCH
bool bt_audio_sbc_ovl_ok(void) {
#if DSPI_CODEC_OVL && defined(DSPI_BT_APTX)
    return s_sel && !s_sel->play.aac && !s_sel->play.apt;
#elif DSPI_CODEC_OVL
    return s_sel && !s_sel->play.aac;
#else
    return true;
#endif
}

int bt_audio_inject_set(uint8_t mode, int16_t ppm, uint8_t jitter_ms, uint16_t stall_ms) {
    BtSel *s = s_sel;
    if (!s || mode > 4) return -1;
    BtInject *j = &s_inj;
    if (!mode) {
        if (j->mode) bt_play_end(&s->play);
        j->mode = 0;
        return 0;
    }
    memset(j, 0, sizeof *j);
    memset(&s_dec, 0, sizeof s_dec);   // a run's worst figures are its own
    s->worst_dec_us = s->worst_deliver_us = 0;
    s->waits = s->inline_dec = 0;
#ifdef DSPI_BT_AAC
#ifdef DSPI_BT_APTX
    codec_dec_release(CODEC_OWNER_APTX);
    if (s->play.apt) bt_play_codec(&s->play, NULL, (uint8_t *)s + BT_SEL_RING_OFF, BT_SEL_END - BT_SEL_RING_OFF);
#endif
    if (s->play.aac) {   // an AAC injector ran before: SBC gets its own ring back
        codec_dec_release(CODEC_OWNER_AAC);
        bt_play_codec(&s->play, NULL, (uint8_t *)s + BT_SEL_RING_OFF, BT_SEL_END - BT_SEL_RING_OFF);
    }
#endif
    j->mode = mode;
    j->ppm = ppm;
    j->jitter_ms = jitter_ms;
    j->stall_ms = stall_ms > 5000u ? 5000u : stall_ms;
    uint32_t rate = mode == 2 || mode == 4 ? 48000u : 44100u;
    j->dur_ns = (uint32_t)((mode >= 3 ? 8.0 : 7.0) * 128.0 * 1e9 / ((double)rate * (1.0 + ppm * 1e-6)));
    j->rng = 0x9E3779B9u;
    j->t0_us = j->release_us = time_us_64();
    bt_play_start(&s->play, rate, 128, (uint32_t)j->t0_us);
    return 0;
}

void bt_audio_inject_get(uint8_t out[16]) {
    memset(out, 0, 16);
    const BtSel *s = s_sel;
    if (!s) return;
    const BtInject *j = &s_inj;
    out[0] = j->mode;
    out[1] = j->jitter_ms;
    memcpy(out + 2, &j->ppm, 2);
    memcpy(out + 4, &j->stall_ms, 2);
    memcpy(out + 8, &j->sent, 4);
    memcpy(out + 12, &j->dur_ns, 4);
}

#ifdef DSPI_BT_AAC
// The host the AAC injector feeds: s_lease.host, free with no radio fitted, in the state Set
// Configuration and Start leave on SEID 2 with the iPhone's configuration.
static BtHost *ainj_host(void) {
    static const uint8_t k_cfg[6] = { 0x80, 0x01, 0x04, 0x83, 0xE8, 0x00 };   // plan 7, Phase 0
    BtHost *h = &s_lease.host;
    memset(h, 0, sizeof *h);
    h->ops.media_aac = media_aac;
    h->ops.ctx = &s_inj;
    h->av.state = BT_AV_STREAMING;
    h->av.media = 1;   // channel 0 carries the media
    h->av.codec = BT_CODEC_AAC;
    memcpy(h->av.aac, k_cfg, sizeof k_cfg);
    aac_latm_init(&h->av.latm, 4, 2);
    h->av.smc_all = true;
    if (s_ainj.flags & AINJ_SBC) {   // SEID 1 instead: the tone's 44.1 kHz joint stereo, 16 blocks, 8 subbands
        static const uint8_t k_sbc[4] = { 0x21, 0x15, 2, BT_SBC_MAX_BITPOOL };
        h->ops.media = media;
        h->av.codec = BT_CODEC_SBC;
        memcpy(h->av.sbc, k_sbc, sizeof k_sbc);
    }
    return h;
}

// Layout in pages/diag.def (BT_AAC_INJECT).
int bt_audio_aac_inject_set(const uint8_t *in, uint16_t len) {
    BtSel *s = s_sel;
    BtInject *j = &s_inj;
    if (!s || in[0] > 1 || in[1] >= AAC_BENCH_VECTORS) return -1;
    if (!in[0]) {
        if (j->mode == BT_INJ_AAC) {
            bt_play_end(&s->play);
            j->mode = 0;
        }
        return 0;
    }
    if (!wireless_absent || s_bt) return -1;   // the host is borrowed from the lease no radio uses
    BtAacInj *a = &s_ainj;
    int16_t ppm = (int16_t)(in[2] | in[3] << 8);
    memset(j, 0, sizeof *j);
    memset(a, 0, offsetof(BtAacInj, pkt));
    memset(&s_dec, 0, sizeof s_dec);
    s->worst_dec_us = s->worst_deliver_us = 0;
    s->waits = s->inline_dec = 0;
    a->vec = in[1];
    j->jitter_ms = in[4];
    a->flags = in[5];
    a->drop = (uint16_t)(in[6] | in[7] << 8);
    j->stall_ms = (uint16_t)(in[8] | in[9] << 8);
    if (j->stall_ms > 5000u) j->stall_ms = 5000u;
    a->burst = len > 10u ? in[10] : 0u;
    a->post_min = UINT32_MAX;
    for (unsigned v = 0; v < a->vec; v++) a->first = (uint16_t)(a->first + aac_bench_vec_frames[v]);
    for (unsigned f = 0; f < a->first; f++) a->beg += aac_bench_len[f];
    a->frames = aac_bench_vec_frames[a->vec];
    a->off = a->beg;
    a->used_min = 0xFFFFu;
    a->fill_min = UINT32_MAX;
    j->mode = BT_INJ_AAC;
    j->ppm = ppm;
    j->dur_ns = (uint32_t)((double)AAC_FRAME * 1e9 / (44100.0 * (1.0 + ppm * 1e-6)));
    j->rng = 0x9E3779B9u;
    j->t0_us = j->release_us = time_us_64();
    a->t0_us = (uint32_t)j->t0_us;
    BtHost *h = ainj_host();
    memset(&bt_aac_pcm, 0, sizeof bt_aac_pcm);
    bt_aac_pcm.on = (a->flags & (AINJ_PCM | AINJ_SBC)) == AINJ_PCM;
    bt_aac_pcm.per_loop = a->frames;
    bt_aac_pcm.h = 2166136261u;
    bt_headroom_clear();
    BtPlay *p = &s->play;
    memset(&p->st, 0, sizeof p->st);
    bt_play_forget_trim(p);   // each run settles from zero
    codec_setup(s, h);
    bt_play_start(p, 44100u, (a->flags & AINJ_SBC) ? 128u : AAC_FRAME, a->t0_us);
    return 0;
}

#ifdef DSPI_BT_APTX
// Layout in pages/diag.def (BT_APTX_INJECT): the AAC injector's, with the rate in place of the vector.
int bt_audio_aptx_inject_set(const uint8_t *in, uint16_t len) {
    BtSel *s = s_sel;
    BtInject *j = &s_inj;
    if (!s || in[0] > 1 || in[1] > 1) return -1;
    if (!in[0]) {
        if (j->mode == BT_INJ_APTX) {
            bt_play_end(&s->play);
            j->mode = 0;
        }
        return 0;
    }
    if (!wireless_absent || s_bt) return -1;   // the host is borrowed from the lease no radio uses
    BtAacInj *a = &s_ainj;
    memset(j, 0, sizeof *j);
    memset(a, 0, offsetof(BtAacInj, pkt));
    memset(&s_dec, 0, sizeof s_dec);
    s->worst_dec_us = s->worst_deliver_us = 0;
    s->waits = s->inline_dec = 0;
    a->vec = in[1];
    j->ppm = (int16_t)(in[2] | in[3] << 8);
    j->jitter_ms = in[4];
    a->flags = (uint8_t)(in[5] & (AINJ_PHONE | AINJ_APTX_LO));
    a->drop = (uint16_t)(in[6] | in[7] << 8);
    j->stall_ms = (uint16_t)(in[8] | in[9] << 8);
    if (j->stall_ms > 5000u) j->stall_ms = 5000u;
    a->burst = len > 10u ? in[10] : 0u;
    a->post_min = UINT32_MAX;
    a->used_min = 0xFFFFu;
    a->fill_min = UINT32_MAX;
    j->mode = BT_INJ_APTX;
    j->rng = 0x9E3779B9u;
    j->t0_us = j->release_us = time_us_64();
    a->t0_us = (uint32_t)j->t0_us;
    BtHost *h = &s_lease.host;   // in the state Set Configuration and Start leave on SEID 3 (aptX: 4)
    memset(h, 0, sizeof *h);
    h->ops.media_aptx = media_aptx;
    h->ops.ctx = &s_inj;
    h->av.state = BT_AV_STREAMING;
    h->av.media = 1;
    h->av.codec = (a->flags & AINJ_APTX_LO) ? BT_CODEC_APTX : BT_CODEC_APTX_HD;
    h->av.aptx = a->vec ? 0x12u : 0x22u;
    memset(&bt_aac_pcm, 0, sizeof bt_aac_pcm);
    bt_headroom_clear();
    BtPlay *p = &s->play;
    memset(&p->st, 0, sizeof p->st);
    bt_play_forget_trim(p);
    codec_setup(s, h);
    bt_play_start(p, stream_rate(h), BT_PLAY_APTX_SPF, a->t0_us);
    return 0;
}
#endif

static void put16(uint8_t *p, uint16_t v);
static void put32(uint8_t *p, uint32_t v);

// Page 1: loss concealment and underrun recovery, and the decoder state before the worst decoder step.
static void aac_inject_page1(uint8_t *out, const BtSel *s) {
    const BtAacInj *a = &s_ainj;
    const BtPlay *p = &s->play;
    const BtMediaStats *m = &s_lease.host.ms;
    uint32_t now = time_us_32();
    bool late = a->rec_at && now - a->rec_at > AINJ_REC_US;   // an underrun not yet recovered from
    put32(out, m->lost);
    put32(out + 4, m->lost_unsure);
    put16(out + 8, p->aac ? p->aac->lost : (uint16_t)(bt_headroom.concealed < 0xFFFFu ? bt_headroom.concealed : 0xFFFFu));
    put16(out + 10, p->aac ? p->aac->restarts : 0u);
#ifdef DSPI_BT_APTX
    if (p->apt) {   // blocks played as silence for loss, and decoder restarts
        put16(out + 8, (uint16_t)(p->apt->lost_blocks < 0xFFFFu ? p->apt->lost_blocks : 0xFFFFu));
        put16(out + 10, p->apt->resets);
    }
#endif
    put32(out + 12, bt_play_fill_samples(p));
    put16(out + 16, late && (now - a->rec_at) / 1000u > a->rec_max_ms ? (uint16_t)((now - a->rec_at) / 1000u) : a->rec_max_ms);
    put16(out + 18, (uint16_t)(a->rec_late + late));
    put32(out + 20, a->post_min);
    put32(out + 24, a->rec_n);
    put32(out + 28, s_dec.worst_tag);
    out[32] = a->burst;
}

void bt_audio_aac_inject_get(uint8_t out[BT_AAC_INJ_LEN], uint16_t page) {
    memset(out, 0, BT_AAC_INJ_LEN);
    const BtSel *s = s_sel;
    if (!s) return;
    if (page) {
        aac_inject_page1(out, s);
        return;
    }
    const BtInject *j = &s_inj;
    const BtAacInj *a = &s_ainj;
    const BtPlay *p = &s->play;
    const BtPlayStats *st = &p->st;
    const BtHost *h = &s_lease.host;
    const BtAacPcm *c = &bt_aac_pcm;
    bool run = j->mode == BT_INJ_AAC || j->mode == BT_INJ_APTX;
    out[0] = run;
    out[1] = a->vec;
    out[2] = a->flags;
    out[3] = j->jitter_ms;
    put16(out + 4, (uint16_t)j->ppm);
    put16(out + 6, a->drop);
    put16(out + 8, j->stall_ms);
    out[10] = p->state;
    out[11] = (uint8_t)((c->on ? 1u : 0u) | (c->lost ? 2u : 0u) | (p->aac ? 4u : 0u) | (bt_audio_live ? 8u : 0u));
#ifdef DSPI_BT_APTX
    out[11] |= p->apt ? 16u : 0u;
#endif
    put32(out + 12, (time_us_32() - a->t0_us) / 1000u);
    const uint32_t inj[5] = { a->pkts, a->lost, a->elems, a->frags, a->bytes };
    for (unsigned i = 0; i < 5; i++) put32(out + 16 + 4 * i, inj[i]);
    const uint32_t dec[4] = { s_dec.slices, s_dec.steps, s_dec.us, s_dec.long_slices };
    for (unsigned i = 0; i < 4; i++) put32(out + 36 + 4 * i, dec[i]);
    put16(out + 52, s->worst_dec_us);
    put16(out + 54, s_dec.worst_step);
    for (unsigned i = 0; i < 4; i++) put16(out + 56 + 2 * i, s_dec.worst_kind[i]);
    put16(out + 64, s->waits);
    put16(out + 66, s->inline_dec);
    put32(out + 68, a->inl_n);
    put32(out + 72, a->inl_us);
    put32(out + 76, a->inl_steps);
    put16(out + 80, a->inl_max_us);
    put16(out + 82, s->worst_deliver_us);
    const BtAac *aa = p->aac;
    const uint32_t pl[10] = { st->under_events, (uint32_t)((uint64_t)st->under_samples * 1000u / 44100u), st->late,
                              st->overflow, st->trimmed, bt_headroom.cuts_all, st->bad, aa ? aa->gaps : 0u,
                              aa ? aa->open_drops : 0u, st->pushed };
    for (unsigned i = 0; i < 10; i++) put32(out + 84 + 4 * i, pl[i]);
    put32(out + 124, st->played);
    put16(out + 128, a->smp_n ? a->used_min : 0u);
    put16(out + 130, a->used_max);
    put16(out + 132, a->smp_n ? (uint16_t)(a->used_sum / a->smp_n) : 0u);
    put16(out + 134, p->cap);
    put32(out + 136, a->smp_n ? a->fill_min : 0u);
    put32(out + 140, a->fill_max);
    put32(out + 144, a->smp_n ? (uint32_t)(a->fill_sum / a->smp_n) : 0u);
    put32(out + 148, (uint32_t)(int32_t)(p->ppm * 100.0f));
    put16(out + 152, s->cpu_permille);
    put16(out + 154, (uint16_t)(p->depth));
    const BtMediaStats *m = &h->ms;
    const uint32_t hs[5] = { m->aac_elems, m->aac_hdr_errs, m->aac_skipped, m->frame_errs, m->gaps };
    for (unsigned i = 0; i < 5; i++) put32(out + 156 + 4 * i, hs[i]);
    const uint32_t pc[6] = { c->loops, c->first, (uint32_t)s_dec.over_first | (uint32_t)s_dec.over_all << 16, c->ref, c->match,
                             c->mismatch };
    for (unsigned i = 0; i < 6; i++) put32(out + 176 + 4 * i, pc[i]);
    put16(out + 200, (uint16_t)st->windows);
    put16(out + 202, (uint16_t)st->windows_used);
    put16(out + 204, (uint16_t)(int16_t)(p->ref_ms * 10.0f));
    put16(out + 206, (uint16_t)(int16_t)(p->fill_ms * 10.0f));
    put32(out + 208, bt_headroom.pauses);
    for (unsigned i = 0; i < 4; i++) {
        put32(out + 212 + 4 * i, s_dec.n_kind[i]);
        put32(out + 228 + 4 * i, s_dec.us_kind[i]);
        out[244 + i] = (uint8_t)(s_dec.over_kind[i] > 255u ? 255u : s_dec.over_kind[i]);
        put16(out + 248 + 2 * i, (uint16_t)s_dec.worst_at[i]);
    }
}
_Static_assert(256u == BT_AAC_INJ_LEN, "DIAG.BT_AAC_INJECT layout");
#endif

// Little-endian; layout in pages/diag.def (BT_HEADROOM). Levels are read live, the rest since the clear.
void bt_audio_headroom_get(uint8_t out[BT_HEADROOM_LEN], uint16_t page) {
    memset(out, 0, BT_HEADROOM_LEN);
    const BtHeadroom *h = &bt_headroom;
    const BtSel *s = s_sel;
    const BtPlay *p = s ? &s->play : NULL;
    uint16_t spf = p && p->spf ? p->spf : 128u;
    uint32_t rate = p && p->rate ? p->rate : 44100u;
    out[0] = (uint8_t)((p ? 1u : 0u) | (p && p->state == BT_PLAY_RUN ? 2u : 0u) | (h->settled ? 4u : 0u) |
                       (p && p->ref_n >= 3u ? 8u : 0u));
    out[1] = BT_HR_BINS;
    memcpy(out + 2, &spf, 2);
    memcpy(out + 4, &rate, 4);
    if (page == 2) {   // the last playout moves, oldest first
        uint32_t n = s_trace_n < BT_TRACE_N ? s_trace_n : BT_TRACE_N;
        memcpy(out + 8, &s_trace_n, 4);
        for (uint32_t i = 0; i < n; i++) memcpy(out + 16 + 16 * i, &s_trace[(s_trace_n - n + i) % BT_TRACE_N], 16);
        return;
    }
    if (page) {   // the candidate rooms
        memcpy(out + 8, h->cuts_r, sizeof h->cuts_r);
        memcpy(out + 92, h->cut_smp_r, sizeof h->cut_smp_r);
        return;
    }
    int16_t ppm = p ? (int16_t)(p->ppm * 100.0f) : 0;
    int32_t ref = p && p->ref_n >= 3u ? (int32_t)(p->ref_ms * (float)rate / 1000.0f) - (int32_t)p->top : INT32_MIN;
    int32_t now = p ? (int32_t)bt_play_queued_samples(p) - (int32_t)p->top : 0;
    const uint32_t a[16] = {
        h->secs, h->windows, (uint32_t)h->max_hi, h->max_hi == INT32_MIN ? 0xFFFFFFFFu : h->secs - h->max_hi_at,
        (uint32_t)(uint16_t)h->max_hi_ppm | (uint32_t)(uint16_t)ppm << 16, (uint32_t)h->max_hi_lost, (uint32_t)h->max_lo,
        h->drops, h->cuts, h->cut_smp, h->unders, p ? p->top : 0u, p ? p->top + BT_PLAY_TOP_ROOM * spf : 0u,
        p ? bt_play_capacity_frames(p, p->flen ? p->flen : 119u) : 0u, (uint32_t)ref, (uint32_t)h->lost
    };
    memcpy(out + 8, a, sizeof a);
    for (unsigned i = 0; i < BT_HR_BINS; i++) {
        memcpy(out + 72 + 2 * i, &h->hist_hi[i], 2);
        memcpy(out + 154 + 2 * i, &h->hist_lo[i], 2);
    }
    memcpy(out + 236, &now, 4);
    memcpy(out + 240, &h->pauses, 4);
    memcpy(out + 244, &h->pause_smp, 4);
}
_Static_assert(sizeof(BtTraceEv) == 16u && 16u + 16u * BT_TRACE_N <= BT_HEADROOM_LEN, "DIAG.BT_HEADROOM trace page");
_Static_assert(72 + 4 * BT_HR_BINS + 12 <= BT_HEADROOM_LEN && 92 + 4 * BT_HR_BINS == BT_HEADROOM_LEN, "DIAG.BT_HEADROOM layout");

void bt_audio_headroom_clear(void) {
    bt_headroom_clear();
    memset(s_trace, 0, sizeof s_trace);
    s_trace_n = 0;
}
#endif

#ifdef DSPI_BT_PROF
BtProf bt_prof;

void bt_prof_reset(void) {
    memset(bt_prof.b, 0, sizeof bt_prof.b);
    bt_prof.passes = 0;
    bt_prof.dec_seen = 0;
    bt_prof.t0_us = time_us_32();
}

void __attribute__((noinline)) btp_mark(unsigned i) {
    uint32_t t = time_us_32();
    btp_add(i, t - bt_prof.poll_mark);
    bt_prof.poll_mark = t;
}

// Layout in pages/diag.def (BT_PROF): 16 B header, then 10 B per bucket from bucket `first`.
void bt_prof_read(uint8_t out[BT_PROF_LEN], uint16_t first) {
    memset(out, 0, BT_PROF_LEN);
    uint32_t h[3] = { time_us_32() - bt_prof.t0_us, bt_prof.passes, clock_get_hz(clk_sys) };
    memcpy(out, h, sizeof h);
    out[12] = BTP_COUNT;
    out[13] = 10;
#ifdef DSPI_RADIO_BENCH
    out[14] = (uint8_t)(1u | (s_inj.mode ? 4u : 0u));
#endif
    out[14] |= bt_audio_live ? 2u : 0u;
    out[15] = (uint8_t)(first < BTP_COUNT ? first : BTP_COUNT);
    bt_prof.b[BTP_METER] = (BtProfBucket){ wireless_cpu_q8, bt_audio_cpu_q8, global_status.cpu0_load };
    for (unsigned i = out[15], j = 0; i < BTP_COUNT && j < BTP_PAGE; i++, j++) {
        const BtProfBucket *k = &bt_prof.b[i];
        uint16_t w = (uint16_t)(k->worst > 0xFFFFu ? 0xFFFFu : k->worst);
        uint8_t *e = out + 16 + 10 * j;
        memcpy(e, &k->calls, 4);
        memcpy(e + 4, &k->us, 4);
        memcpy(e + 8, &w, 2);
    }
}
_Static_assert(16 + 10 * BTP_PAGE <= BT_PROF_LEN && BTP_COUNT <= 3 * BTP_PAGE, "three DIAG.BT_PROF reads hold every bucket");
#endif

void bt_audio_bond_apply(RadioStoreRec *n) {
#ifdef DSPI_BT_SOURCE
    for (unsigned i = 0; i < 2u; i++) {   // headphones last: picked from the phones, they are headphones
        BtSide *d = i ? &s_lease.out : &s_lease.in;
        if (!d->bond_pending) continue;
        radio_store_bond_put(n, d->bond);
        memset(d->bond, 0, sizeof d->bond);
        d->bond_pending = false;
    }
#else
    if (!s_bt || !s_bt->bond_pending) return;
    radio_store_bond_put(n, s_bt->bond);
    memset(s_bt->bond, 0, sizeof s_bt->bond);
    s_bt->bond_pending = false;
#endif
}

// Ending the lease resets the controller (rehci), which drops the link and any key it held; the
// next bt_audio_poll() leases again with a fresh host.
// With the output on only the phone goes: the headphones, and what plays on them, are not the input's.
void bt_audio_unpair(void) {
#ifdef DSPI_BT_SOURCE
    if (s_bt && s_bt->duo.hp) {
        bt_host_round_stop(&s_bt->host);
        bt_host_disconnect(&s_bt->host);
        return;
    }
#endif
    if (s_bt) lease_end();
}

static void put16(uint8_t *p, uint16_t v) { memcpy(p, &v, 2); }
static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }

#ifdef DSPI_BT_AAC
// A phone already configured keeps its codec; the next configuration sees the change.
void bt_audio_aac_config(bool on) {
    s_aac_on = on;
    if (s_bt) s_bt->host.ops.aac_off = !on;
    wireless_wake();   // the notify event goes out from the next poll
}

bool bt_audio_aac_on(void) { return s_aac_on; }

// Little-endian fields; layout in pages/radio.def (BT_AAC_STATUS).
void bt_audio_aac_status(uint8_t out[BT_AAC_STATUS_LEN]) {
    memset(out, 0, BT_AAC_STATUS_LEN);
    const BtHost *h = s_bt ? &s_bt->host : NULL;
    const BtPlay *p = s_sel ? &s_sel->play : NULL;
    const BtAac *a = p ? p->aac : NULL;
    out[0] = (uint8_t)((s_aac_on ? 1u : 0u) | ((wireless_bt_aac_pending() & 0x100u) ? 2u : 0u) |
                       (a && a->tdone == a->tlen ? 4u : 0u) | (codec_dec_owner() == CODEC_OWNER_AAC ? 8u : 0u));
    out[1] = h && h->av.state != BT_AV_IDLE ? h->av.codec : 0xFFu;
    if (h) {
        const BtMediaStats *m = &h->ms;
        if (h->av.state != BT_AV_IDLE && h->av.codec == BT_CODEC_AAC) memcpy(out + 2, h->av.aac, 6);
#ifdef DSPI_BT_APTX
        if (h->av.state == BT_AV_IDLE || !BT_CODEC_IS_APTX(h->av.codec))   // aptX's payload: BT_APTX_STATUS
            put32(out + 8, rate_win_bps(&m->aac_rate, time_us_32()));
#else
        put32(out + 8, rate_win_bps(&m->aac_rate, time_us_32()));
#endif
        put32(out + 12, m->aac_elems);
        put32(out + 16, m->aac_hdr_errs);
        put32(out + 20, m->aac_skipped);
        put32(out + 24, m->aac_mark_mis);
    }
    if (!a) return;
    put32(out + 28, a->gaps);
    put32(out + 32, a->open_drops);
    put16(out + 36, p->cap);
    put16(out + 38, p->used);
    put16(out + 40, bt_play_stage_count(p));
    put16(out + 42, p->cur_busy ? a->left : 0u);
    put16(out + 44, (uint16_t)a->tdone);
    put16(out + 46, (uint16_t)a->tlen);
}
_Static_assert(sizeof(AacTables) <= 0xFFFFu, "BT_AAC_STATUS table counts are u16");
#endif

#ifdef DSPI_BT_APTX
// As bt_audio_aac_config(): a phone already configured keeps its codec.
void bt_audio_aptx_config(bool on) {
    s_aptx_on = on;
    if (s_bt) s_bt->host.ops.aptx_off = !APTX_OFFERED();
}

// Little-endian fields; layout in pages/radio.def (BT_APTX_STATUS).
void bt_audio_aptx_status(uint8_t out[BT_APTX_STATUS_LEN]) {
    memset(out, 0, BT_APTX_STATUS_LEN);
    const BtHost *h = s_bt ? &s_bt->host : NULL;
    const BtPlay *p = s_sel ? &s_sel->play : NULL;
    const BtAptx *a = p ? p->apt : NULL;
    bool apt = h && h->av.state != BT_AV_IDLE && BT_CODEC_IS_APTX(h->av.codec);
    const uint32_t len = a ? (uint32_t)a->len[0] + a->len[1] + a->len[2] : 0u;
    bool loaded = a && a->done == len;
    out[0] = (uint8_t)((APTX_OFFERED() ? 1u : 0u) | ((wireless_bt_aptx_pending() & 0x100u) ? 2u : 0u) | (loaded ? 4u : 0u) |
                       (codec_dec_owner() == CODEC_OWNER_APTX ? 8u : 0u) | (a && a->hunt ? 16u : 0u) |
                       (a && (a->mute || a->ramp) ? 32u : 0u));
    out[1] = h && h->av.state != BT_AV_IDLE ? h->av.codec : 0xFFu;
    out[2] = apt ? h->av.aptx : 0u;
    out[3] = s_aptx_refused;
    if (apt) put32(out + 4, rate_win_bps(&h->ms.aac_rate, time_us_32()));
    if (!a) return;
    put16(out + 8, a->resets);
    put16(out + 10, a->relocks);
    put32(out + 12, a->lost_blocks);
    put32(out + 16, a->parity);
    put16(out + 20, p->cap);
    put16(out + 22, p->used);
    put16(out + 24, bt_play_stage_count(p));
    put16(out + 26, a->mute);
    put16(out + 28, a->done);
    put16(out + 30, (uint16_t)len);
}
#endif

_Static_assert(124u + 2u * BT_N_COUNT <= 164u, "BT_AUDIO_STATUS: counters reach the sequence fields at 164");
_Static_assert(BT_L2_CHANS < 16u, "BT_AUDIO_STATUS byte 17: the channel count stays in its low nibble");

// Little-endian fields; layout in pages/radio.def (BLE_STATUS).
void bt_audio_ble_status(uint8_t out[BT_BLE_STATUS_LEN]) {
    memset(out, 0, BT_BLE_STATUS_LEN);
    uint8_t a[6];
    uint8_t f = le_addr(NULL, a) ? 32u : 0u;
    if (f)
        for (unsigned i = 0; i < 6; i++) out[4 + i] = a[5 - i];
    put16(out + 24, BT_LE_N_COUNT);
    if (s_bt) {
        const BtHost *h = &s_bt->host;
        const BtLe *l = &h->le;
        f |= 2u;
        if (l->adv & BT_LE_A_ON) f |= 4u;
        if (h->le_conn) f |= 8u;
        if (h->le_conn && (l->att.cccd & BT_GATT_CCCD_NOTIFY)) f |= 16u;
        if (l->adv & BT_LE_A_FAIL) f |= 128u;
        out[1] = (uint8_t)(l->adv & 0x3Fu);
        out[2] = l->mst;
        out[3] = h->le_credits;
        for (unsigned i = 0; i < 6; i++) out[10 + i] = l->peer[6 - i];
        out[16] = l->peer[0];
        out[17] = l->credits_max;
        put16(out + 18, l->att.mtu);
        put16(out + 20, l->dl_tx);
        put16(out + 22, l->tx_max);
        _Static_assert(26 + 2 * BT_LE_N_COUNT == BT_BLE_STATUS_LEN, "BLE_STATUS ends with the counters");
        memcpy(out + 26, l->n, sizeof l->n);
    }
    out[0] = f;
}

// Little-endian fields; layout in pages/radio.def (BT_AUDIO_STATUS).
void bt_audio_status(uint8_t out[BT_AUDIO_STATUS_LEN]) {
    memset(out, 0, BT_AUDIO_STATUS_LEN);
    uint8_t f = s_cfg & BT_CFG_ON ? BT_AF_ON : 0u;
    if ((s_cfg & BT_CFG_ON) && !start_ok(NULL)) f |= BT_AF_AIRPLAY_PLAYING;
#ifdef DSPI_RADIO_BENCH
    if (s_rb && s_rb->bt.state == BT_STATE_READY) f |= BT_AF_READY;   // no radio: bt_audio_init() never ran
#else
    if (s_rb->bt.state == BT_STATE_READY) f |= BT_AF_READY;
#endif
    if (wireless_bt_pending() & 0x200u) f |= BT_AF_BOND_QUEUED;
    const RadioStoreRec *r = wireless_store();
    out[25] = r ? (uint8_t)radio_store_bond_count(r) : 0u;
    out[167] = (uint8_t)bt_audio_signal();   // i8 dBm, written on every path (BT_RSSI_NONE none)
    if (s_bt) {
        const BtHost *h = &s_bt->host;
        const BtMediaStats *m = &h->ms;
        const BtLink *l = &s_bt->link;
        f |= BT_AF_LEASED;
        if (h->connected) f |= BT_AF_CONNECTED;
        if (h->encrypted) f |= BT_AF_ENCRYPTED;
        if (h->av.state == BT_AV_STREAMING) f |= BT_AF_STREAMING;
        out[1] = h->state;
        out[2] = h->err;
        out[3] = h->err_status;
        put16(out + 4, h->err_op);
#ifdef WL_SHARE_WIFI_STREAMS
        out[6] = h->scan & (BT_SCAN_INQUIRY | BT_SCAN_PAGE);   // the wanted scan; out[7] shows the hold
#else
        out[6] = h->scan;
#endif
#ifdef DSPI_BT_SOURCE
        out[7] = s_bt->duo.hp ? s_bt->duo.scan_set : h->scan_set;   // for two hosts the splitter writes it
#else
        out[7] = h->scan_set;
#endif
        for (unsigned i = 0; i < 6; i++) out[8 + i] = h->peer[5 - i];
        out[14] = h->disc_reason;
        out[15] = h->key_size;
        out[16] = (uint8_t)(h->av.state | (h->av.dr & 0x0Fu) << 4);   // high nibble: delay reporting (pages/radio.def)
        for (unsigned i = 0; i < BT_L2_CHANS; i++) out[17] += h->ch[i].state == BT_CH_OPEN;
        const BtAvrcp *rc = &h->rc;   // the high bits of the channel count byte: AVRCP (pages/radio.def)
        out[17] |= (uint8_t)((rc->ch ? 0x10u : 0u) | (rc->reg & BT_RC_REG ? 0x20u : 0u) | (rc->flags & BT_RC_SET ? 0x40u : 0u) |
                             (rc->acc || (rc->flags & BT_RC_INTERIM) ? 0x80u : 0u));
        memcpy(out + 18, h->av.sbc, 4);
        memcpy(out + 22, m->last_hdr, 3);
        const uint32_t a[7] = { m->packets, m->bytes, m->gaps, m->frames, m->frame_errs, m->max_gap_us, m->worst_late_us };
        for (unsigned i = 0; i < 7; i++) put32(out + 32 + 4 * i, a[i]);
        put16(out + 60, m->reorder);
        put16(out + 62, m->smallest);
        put16(out + 64, m->largest);
        put16(out + 66, m->starts);
        for (unsigned i = 0; i < BT_GAP_BINS; i++) put16(out + 68 + 2 * i, m->hist[i]);
        for (unsigned i = 0; i < BT_HYP; i++) {
            put16(out + 80 + 2 * i, m->hyp_miss[i]);
            put16(out + 94 + 2 * i, m->hyp_ev[i]);
        }
        put32(out + 108, l->rx_recs);
        put32(out + 112, l->tx_recs);
        put32(out + 116, l->chunks);
        put16(out + 120, (uint16_t)l->rx_drops);
        put16(out + 122, BT_N_COUNT);
        for (unsigned i = 0; i < BT_N_COUNT; i++) put16(out + 124 + 2 * i, h->n[i]);
        put16(out + 164, m->seq_drops);
        _Static_assert(sizeof m->resyncs == 1, "byte 167 is the signal: resyncs must stay u8");
        out[166] = m->resyncs;
    }
    out[0] = f;
    const BtSel *s = s_sel;
    if (!s) return;
    const BtPlay *p = &s->play;
    const BtPlayStats *st = &p->st;
    uint32_t rate = p->rate ? p->rate : 44100u, spf = p->spf ? p->spf : 128u, fill = bt_play_fill_samples(p);
    put16(out + 26, (uint16_t)st->played);
    put16(out + 28, (uint16_t)st->bad);
    put16(out + 30, (uint16_t)s->peak_shown);
    out[168] = p->state;
    out[169] = (uint8_t)(BT_AF2_SELECTED | (bt_audio_live ? BT_AF2_LOCKED : 0u) | (injecting(s) ? BT_AF2_INJECTING : 0u) |
                         (p->ending ? BT_AF2_ENDING : 0u));
    put16(out + 170, (uint16_t)(fill / spf));
    put16(out + 172, st->fill_min == 0xFFFFu ? 0u : st->fill_min);
    put16(out + 174, st->fill_max);
    put16(out + 176, bt_play_capacity_frames(p, p->flen ? p->flen : 119u));
    put16(out + 178, (uint16_t)(p->depth * 1000u / rate));
    put16(out + 180, (uint16_t)((uint64_t)fill * 10000u / rate));
    put16(out + 182, (uint16_t)(p->ref_ms * 10.0f));
    const uint32_t a[8] = { st->under_events, (uint32_t)((uint64_t)st->under_samples * 1000u / rate), st->late,
                            st->overflow, st->trimmed, st->pushed, st->played, st->bad };
    for (unsigned i = 0; i < 8; i++) put32(out + 184 + 4 * i, a[i]);
    put32(out + 216, (uint32_t)(int32_t)(p->ppm * 100.0f));
    put16(out + 220, s->cpu_permille);
    put16(out + 222, s->worst_dec_us);
    put16(out + 224, s->worst_deliver_us);
    put16(out + 226, (uint16_t)(p->fill_ms * 10.0f));
    put32(out + 228, p->rate);
    put32(out + 232, (uint32_t)((uint64_t)st->silence_samples * 1000u / rate));
    put16(out + 236, (uint16_t)st->windows);
    put16(out + 238, (uint16_t)st->windows_used);
    put16(out + 240, (uint16_t)s->waits);
    put16(out + 242, (uint16_t)s->inline_dec);
#ifdef DSPI_RADIO_BENCH
    put32(out + 244, s_dec.slices);
    put32(out + 248, s_dec.steps);
    put16(out + 252, (uint16_t)s_dec.long_slices);
    put16(out + 254, s_dec.worst_step);
#endif
}
