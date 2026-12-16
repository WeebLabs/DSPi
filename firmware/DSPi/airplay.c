/*
 * airplay.c: see airplay.h. The receiver and the playout live in the input capture arena, which
 * AirPlay owns only while it is the selected input; only then is it advertised and reachable
 * ("AirPlay as an input (stage 7)" in current_architecture.md).
 */
#include "airplay.h"

#include <string.h>
#include "bg_job.h"
#include "input_source_names.h"
#include "radio/ap_recv.h"
#include "radio/net_mdns.h"
#include "radio/radio_boot.h"
#include "radio/radio_ram.h"
#include "radio/wl_share.h"
#include "radio/ap_play.h"
#include "radio/ap_prof.h"
#include "airplay_key.h"
#include "audio_input.h"
#include "audio_pipeline.h"
#include "bt_audio.h"
#include "control_surfaces_display.h"
#include "control_surfaces.h"
#include "control_surfaces_text.h"
#include "dsp_pipeline.h"
#include "input_servo.h"
#include "output_latency.h"
#include "usb_audio.h"
#include "wireless.h"


typedef struct {
    ApRecv   core;
    NetUdpFn prev_udp;   // the hooks AirPlay chains in front of, restored when the lease ends
    void    *prev_udp_ctx;
    NetUdpFn prev_big;
    void    *prev_big_ctx;
    char     name[32];   // the instance name mDNS advertises, until it commits a rename
} ApLease;
// Arena: the lease, then the ring, whose base and size are set when the lease is taken. On RP2350 the
// playout has its own .bss block so the ring fits the worst packets at about 143 ms (airplay_plan.md A3).
#if PICO_RP2350
static ApPlay s_play;
#define AP_PLAY_OFF 0xFFFFu   // not in the arena
#define AP_U_OFF    ((sizeof(ApLease) + 7u) & ~(size_t)7u)
#else
#define AP_PLAY_OFF ((sizeof(ApLease) + 7u) & ~(size_t)7u)
#define AP_U_OFF    ((AP_PLAY_OFF + sizeof(ApPlay) + 3u) & ~(size_t)3u)
#endif
#define AP_U_CAP    (sizeof(InputCaptureArena) - AP_U_OFF)
_Static_assert(AP_U_OFF + sizeof(ApRsaScratch) <= sizeof(InputCaptureArena), "AirPlay lease, playout and RSA scratch fit the arena");
_Static_assert(AP_U_CAP <= 0xFFFFu, "ring offsets are 16 bits");

// The public half of the AirPlay service record. md=0: no metadata wanted.
static const char k_raop_txt[] = "txtvers=1\nch=2\ncn=0,1\net=0,1\nek=1\nmd=0\npw=false\nsm=false\nsr=44100\nss=16\n"
                                 "sv=false\ntp=UDP\nvn=65537\nvs=105.1\nda=true\nsf=0x4\nfv=76400.10\nam=DSPi1,1";
_Static_assert(sizeof k_raop_txt <= MDNS_TXT_MAX && sizeof k_raop_txt + 72u <= MDNS_TXT_PAIR_MAX,
               "AirPlay TXT leaves 72 B of the pair for the DSPi TXT (wireless.c)");

static ApRecv    *s_ap;       // the lease, NULL when none
static BgJob      s_job;
static RadioBoot *s_rb;
static NetTcp    *s_tcp;
static NetMdns   *s_mdns;
static bool       s_enabled;
static bool       s_sel;          // the selected input: the arena is AirPlay's
static uint16_t   s_latency_ms;   // fixed latency of the next stream, 0 for the ring's default
static uint32_t   s_skip_seen;    // slot 0's skipped frames after the last write
volatile bool     airplay_live;

static ApLease *lease(void) { return (ApLease *)(void *)&input_capture_arena; }
#if PICO_RP2350
static ApPlay *play(void) { return &s_play; }
#else
static ApPlay *play(void) { return (ApPlay *)(void *)((uint8_t *)&input_capture_arena + AP_PLAY_OFF); }
#endif

const ApRsaKey *airplay_key(void) { return &ap_airplay_key; }

static uint32_t now_us(void) { return time_us_32(); }
static void kick(void) { bg_job_start(&s_job); }
// The lease holds the advertised name; with no lease (goodbye after it ended) the unit name stands in.
static void name_fn(char out[32], bool commit) {
    if (!s_ap) {
        device_name_get(out);
        return;
    }
    if (commit) device_name_get(lease()->name);
    memcpy(out, lease()->name, 32);
}

// The job runs outside the radio poll: TCP output it leaves (reply bytes, a FIN, the window that reopens
// as a request finishes) is polled for at once, and a finished job's next stream timer pulls the poll in.
static void step_after(const ApRecv *a, uint16_t txl, uint8_t flags, uint8_t rq, bool done) {
    if (s_tcp->txl != txl || s_tcp->flags != flags || a->rq != rq) wireless_wake();
    else if (done && ap_recv_timed(a)) wireless_due_by(ap_recv_next_us(a, time_us_32()));
}

#if AP_PROF_ON
#include "hardware/clocks.h"
ApProf ap_prof;

void airplay_prof_clear(void) {
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    memset(&ap_prof, 0, sizeof ap_prof);
    uint32_t hz = clock_get_hz(clk_sys);
    ap_prof.cyc_100 = hz / 10000u;
    ap_prof.cyc_300 = hz / 10000u * 3u;
    ap_prof.t_clear = time_us_32();
}

static void pp32(uint8_t *o, uint32_t v) { memcpy(o, &v, 4); }
static void pp64(uint8_t *o, uint64_t v) { memcpy(o, &v, 8); }

bool airplay_prof_read(uint8_t *o, uint16_t idx) {
    const ApProf *p = &ap_prof;
    memset(o, 0, 64);
    if (idx < AP_PROF_N) {
        for (unsigned f = 0; f < 2u; f++) {   // later units, then first units of their step
            pp32(o + 4u * f, p->n[idx][f]);
            pp64(o + 8u + 8u * f, p->cyc[idx][f]);
            pp32(o + 24u + 4u * f, p->worst[idx][f]);
        }
    } else if (idx == 0x80u) {
        pp32(o, clock_get_hz(clk_sys));
        pp32(o + 4, time_us_32() - p->t_clear);
        o[8] = AP_PROF_N;
        o[9] = AP_PROF_STEP_BINS;
        o[10] = AP_PROF_UNIT_BINS;
        pp64(o + 12, p->aes_cyc);
        pp32(o + 20, p->aes_blocks);
        pp64(o + 24, p->step_cyc);
        pp64(o + 32, p->wrap_cyc);
        pp32(o + 40, p->steps);
        pp32(o + 44, p->other_steps);
        pp32(o + 48, p->step_worst);
        pp32(o + 52, p->steps_100);
        pp32(o + 56, p->steps_300);
    } else if (idx == 0x81u) {
        for (unsigned i = 0; i < AP_PROF_STEP_BINS; i++) pp32(o + 4u * i, p->step_hist[i]);
        for (unsigned i = 0; i < AP_PROF_UNIT_BINS; i++) pp32(o + 32u + 4u * i, p->unit_hist[i]);
    } else {
        return false;
    }
    return true;
}

// The whole job step, wrapper included; the bins are in us at clk_sys.
static void prof_step(uint32_t cyc) {
    static const uint16_t k_us[AP_PROF_STEP_BINS - 1u] = { 20u, 40u, 60u, 100u, 150u, 200u, 300u };
    ApProf *p = &ap_prof;
    p->wrap_cyc += cyc - p->last_step;
    p->steps++;
    if (cyc > p->step_worst) p->step_worst = cyc;
    if (cyc > p->cyc_100) p->steps_100++;
    if (cyc > p->cyc_300) p->steps_300++;
    uint32_t us = cyc / (p->cyc_100 / 100u ? p->cyc_100 / 100u : 1u), b = 0;
    while (b < AP_PROF_STEP_BINS - 1u && us >= k_us[b]) b++;
    p->step_hist[b]++;
}
#endif

static bool job_step(void *ctx, uint32_t deadline_us) {
#if AP_PROF_ON
    uint32_t pc0 = ap_prof_now();
    ap_prof.last_step = 0;
#endif
    uint32_t dl = time_us_32() + AP_STEP_CAP_US;
    if ((int32_t)(deadline_us - dl) < 0) dl = deadline_us;
    const ApRecv *a = ctx;
    uint16_t txl = s_tcp->txl;
    uint8_t flags = s_tcp->flags, rq = a->rq;
#ifdef DSPI_RADIO_BENCH
    uint32_t t0 = time_us_32();
    bool done = ap_recv_step(ctx, dl);
    uint32_t el = time_us_32() - t0;
    uint16_t *w = a->st.playing ? &net_big_prof.ap_play_worst : &net_big_prof.ap_tx_worst;
    if (el > *w) *w = (uint16_t)(el > 0xFFFFu ? 0xFFFFu : el);
#else
    bool done = ap_recv_step(ctx, dl);
#endif
    step_after(a, txl, flags, rq, done);
#if AP_PROF_ON
    prof_step(ap_prof_now() - pc0);
#endif
    return done;
}

static bool send_ctl(const uint8_t *p, uint16_t len, uint32_t ip, uint16_t port, const uint8_t mac[6]) {
    RadioSvc *s = &s_rb->svc;
    NetIf *n = &s_rb->net;
    uint8_t *e = radio_eth_tx_buf(s);
    if (!e || len > RADIO_ETH_MAX - NET_UDP_OFF) return false;
    memcpy(e + NET_UDP_OFF, p, len);
    return net_udp_send(n, s, mac, n->ip, ip, AP_PORT_CONTROL, port, len) == RADIO_OK;
}

static bool on_udp(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    ApLease *l = ctx;
#ifdef DSPI_RADIO_BENCH
    uint32_t t0 = time_us_32();
    bool mine = ap_recv_udp(&l->core, u);
    uint32_t el = time_us_32() - t0;
    if (mine) {
        net_big_prof.tag |= NET_TAG_AP_UDP;
        if (el > net_big_prof.ap_udp_worst) net_big_prof.ap_udp_worst = (uint16_t)(el > 0xFFFFu ? 0xFFFFu : el);
        return true;
    }
#else
    if (ap_recv_udp(&l->core, u)) return true;
#endif
    return l->prev_udp ? l->prev_udp(l->prev_udp_ctx, n, s, u) : false;
}

static bool on_big(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    ApLease *l = ctx;
    if (ap_recv_udp(&l->core, u)) return true;
    return l->prev_big ? l->prev_big(l->prev_big_ctx, n, s, u) : false;
}

static void lease_take(void) {
    ApLease *l = lease();
    ApRecv *a = &l->core;
    NetIf *n = &s_rb->net;
    a->tcp = s_tcp;
    a->net = n;
    a->key = &ap_airplay_key;
    a->now_us = now_us;
    a->kick = kick;
    a->send_ctl = send_ctl;
    a->u = (uint8_t *)&input_capture_arena + AP_U_OFF;
    a->u_cap = (uint16_t)AP_U_CAP;
    a->lat_ms = s_latency_ms;
    a->play = play();
    ap_recv_start(a);
    l->prev_udp = n->on_udp;
    l->prev_udp_ctx = n->udp_ctx;
    l->prev_big = n->on_big_udp;
    l->prev_big_ctx = n->big_ctx;
    n->on_udp = on_udp;
    n->udp_ctx = l;
    n->on_big_udp = on_big;
    n->big_ctx = l;
    s_job.id = BG_JOB_AIRPLAY;
    s_job.step = job_step;
    s_job.ctx = a;
    bg_job_register(&s_job);
    s_ap = a;
    net_mdns_raop(s_mdns, true, AP_PORT_RTSP, k_raop_txt, name_fn, time_us_32());
}

// Nothing of the lease is touched after this returns.
static void lease_end(void) {
    ApLease *l = lease();
    NetIf *n = &s_rb->net;
    RadioSvc *s = &s_rb->svc;
    if (s->big_buf == l->core.big) radio_svc_take_big(s);
    bg_job_cancel(&s_job);
    ap_recv_stop(&l->core);
    n->on_udp = l->prev_udp;
    n->udp_ctx = l->prev_udp_ctx;
    n->on_big_udp = l->prev_big;
    n->big_ctx = l->prev_big_ctx;
    s_ap = NULL;
    airplay_live = false;
    net_mdns_raop(s_mdns, false, AP_PORT_RTSP, k_raop_txt, name_fn, time_us_32());
    wireless_wake();   // the stopped listener owes its connection an RST
}

void airplay_init(RadioBoot *rb, NetTcp *t, NetMdns *m) {
#if AP_PROF_ON
    airplay_prof_clear();
#endif
    s_rb = rb;
    s_tcp = t;
    s_mdns = m;
}

void airplay_config(bool enabled) {
    s_enabled = enabled;
    if (!enabled && s_ap) lease_end();
}

void airplay_poll(void) {
    if (!s_ap) {
        if (!wl_share_ap_lease(s_enabled, s_sel)) return;
        lease_take();
    }
    // The bench sink's buffer, if lent, gives way to the lease's.
    RadioSvc *s = &s_rb->svc;
    if (s_rb->net.link && s->big_buf != s_ap->big) radio_svc_lend_big(s, s_ap->big, AP_BIG_BYTES);
    if (ap_recv_due(s_ap, time_us_32())) bg_job_start(&s_job);
}

bool airplay_playing(void) { return s_ap && ap_recv_playing(s_ap); }

// Asked by ap_recv.c at a stream's ANNOUNCE, SETUP and RECORD, never per pass.
bool ap_recv_source_busy(void) { return !wl_share_ap_start_ok(bt_audio_streaming()); }

// An idle lease waits on nothing: RTSP and audio arrive as frames, which bring a full pass on their
// own ("Wireless poll gate"). Stream timers are flash, asked only while a stream has them.
uint32_t RADIO_HOT_RAM(airplay_next_us)(uint32_t now) {
    if (!s_ap) return wl_share_ap_lease(s_enabled, s_sel) ? now : now + AIRPLAY_IDLE_US;
    if (s_rb->net.link && s_rb->svc.big_buf != s_ap->big) return now;
    return ap_recv_timed(s_ap) ? ap_recv_next_us(s_ap, now) : now + AIRPLAY_IDLE_US;
}

void airplay_rename(void) {
    if (!s_ap) return;
    char now[32];
    device_name_get(now);
    if (memcmp(now, lease()->name, sizeof now) != 0) net_mdns_raop_rename(s_mdns, time_us_32());
}

// ---- AirPlay as the input source (main.c) ----

bool airplay_selectable(void) {
#if PICO_RP2350
    return s_enabled;
#else
    return false;   // the arena leaves a 3.4 KB ring: current_architecture.md "AirPlay as an input (stage 7)"
#endif
}

void airplay_select(void) {
    if (s_sel) return;
    input_arena_claim(INPUT_ARENA_WIRELESS);
    ap_play_init(play(), time_us_32());
    s_sel = true;
    s_skip_seen = slot_skipped_frames(0);
    wireless_wake();   // the lease and the advertisement follow on the next pass
}

void airplay_deselect(void) {
    if (!s_sel) return;
    s_sel = false;
    if (s_ap) lease_end();
    airplay_live = false;
    input_arena_release(INPUT_ARENA_WIRELESS);
    input_servo_reset();   // park the VCXO; no longer tracking
}

bool airplay_sel(void) { return s_sel; }

bool airplay_locked(void) {
    airplay_live = s_ap && ap_play_locked(play(), s_ap);
    return airplay_live;
}

uint32_t airplay_rate(void) { return airplay_live ? 44100u : 0u; }

void airplay_prefill_begin(void) {
    if (s_ap) ap_play_hold(play());
}

void airplay_prefill_end(void) {
    s_skip_seen = slot_skipped_frames(0);   // the outputs were stopped: nothing skipped is owed
    if (s_ap) ap_play_resync(play());
}

// Audio is not carried across the blackout: pulls are silence until the handshake after it resyncs.
void airplay_flash_restart(void) {
    if (s_ap) ap_play_hold(play());
}

// Pull model, as Bluetooth's: what slot 0 needs, silence included, with the time its first frame is
// heard. Decoding runs in the job; a delivery only copies, and kicks the job when the stage runs low.
void airplay_deliver(void) {
    ApRecv *a = s_ap;
    if (!a) return;
    ApPlay *p = play();
    bool live = airplay_locked();
    if (ap_play_wants(p, a)) bg_job_start(&s_job);
    if (!live || output_type_switch_in_progress || slot_fill_at_target(0)) return;
    uint32_t min_frames, n = producer_block_bounds(&min_frames);
    if (!n) return;
    if (n > 192u) n = 192u;
    uint32_t now = time_us_32(), fill, fs = audio_state.freq ? audio_state.freq : 44100u;
    if (!get_slot_consumer_fill_frames(0, &fill)) fill = output_ring_target_frames;
    int16_t pcm[192][2];
    ap_play_pull(p, a, pcm, n, now, (uint32_t)((uint64_t)fill * 1000000u / fs));
    for (uint32_t i = 0; i < n; i++) {   // the preamp is read once a pull, as the S/PDIF poll does
#if PICO_RP2350
        buf_l[i] = (float)pcm[i][0] * (1.0f / 32768.0f) * global_preamp_linear[0];
        buf_r[i] = (float)pcm[i][1] * (1.0f / 32768.0f) * global_preamp_linear[1];
#else
        buf_l[i] = fast_mul_q28((int32_t)pcm[i][0] << 14, global_preamp_mul[0]);
        buf_r[i] = fast_mul_q28((int32_t)pcm[i][1] << 14, global_preamp_mul[1]);
#endif
    }
    process_input_block(n);
    // Re-anchors since the last write (the idle pump's and this write's) put this pull's frames late by
    // the dry spell before them. A restart that reset the count is no skip.
    uint32_t sk = slot_skipped_frames(0);
    int32_t dsk = (int32_t)(sk - s_skip_seen);
    s_skip_seen = sk;
    ap_play_skipped(p, dsk > 0 ? (uint32_t)dsk : 0u);
    if (ap_play_wants(p, a)) bg_job_start(&s_job);
}

static float play_hz(void) { return 44100.0f * (1.0f + play()->ppm * 1e-6f); }

void airplay_seed_servo(void) {
    if (airplay_live) input_servo_seed(play_hz(), 44100u);
}

void airplay_servo(void) {
    static uint32_t last_us;
    if (!s_ap || !airplay_live || audio_state.freq != 44100u) return;
    ap_play_tick(play(), time_us_32());
    if (input_servo_tick_due(&last_us)) input_servo_apply(play_hz(), -1);
}

// The sender's volume moves the user volume (not the mute flag or the master ceiling): -30 to 0 dB as
// sent; -144, its mute, is the bottom of the range, which is silence (db_to_vol[0] is 0).
void ap_recv_volume(int16_t cdb) {
    if (active_input_source != INPUT_SOURCE_AIRPLAY) return;
    float db = cdb <= -14400 ? -(float)CENTER_VOLUME_INDEX : (float)cdb * 0.01f;
    if (cdb > -14400 && db < -30.0f) db = -30.0f;
    if (db > 0.0f) db = 0.0f;
    update_user_volume(db);
    cs_display_note_remote(CS_NOUN_USER_VOLUME, 0, 0);
}

static void put16(uint8_t *p, uint16_t v) { memcpy(p, &v, 2); }
static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }

// Little-endian fields; layout in pages/radio.def (AIRPLAY_STATUS).
void airplay_status(uint8_t out[AIRPLAY_STATUS_LEN]) {
    memset(out, 0, AIRPLAY_STATUS_LEN);
    const ApRecv *a = s_ap;
    uint8_t f = s_enabled ? AIRPLAY_F_ENABLED : 0u;
    if (s_enabled && !a && !s_sel) f |= AIRPLAY_F_NO_ARENA;
    if (s_enabled && ap_recv_source_busy()) f |= AIRPLAY_F_BT_STREAMING;
    if (s_mdns->want_raop && s_mdns->state == MDNS_ON) f |= AIRPLAY_F_ADVERTISED;
    put16(out + 82, s_tcp->st.refused);
    if (a) {
        f |= AIRPLAY_F_LEASED;
        if (s_rb->svc.big_buf == a->big) f |= AIRPLAY_F_LENT;
        if (a->key_ready) f |= AIRPLAY_F_KEY;
        const ApInfo *i = &a->info;
        const ApRtpStats *r = &a->rtp;
        out[1] = i->state;
        out[2] = i->err;
        out[3] = a->refused;
        net_put32(out + 4, i->peer);
        put32(out + 8, r->packets);
        put32(out + 12, r->bytes);
        put32(out + 16, r->gaps);
        put16(out + 20, r->reorder);
        put16(out + 22, r->largest);
        put32(out + 24, r->max_gap_us);
        memcpy(out + 28, r->hist, sizeof r->hist);
        put32(out + 40, r->worst_late_us);
        put32(out + 44, i->sign_us);
        put32(out + 48, i->unwrap_us);
        put32(out + 52, i->connect_us);
        put16(out + 56, r->proofs_ok);
        put16(out + 58, r->proofs_bad);
        put16(out + 60, i->requests);
        put16(out + 62, i->bad);
        put16(out + 64, i->sessions);
        put16(out + 66, i->flushes);
        put16(out + 68, r->control);
        put16(out + 70, r->timing);
        put16(out + 72, r->foreign);
        put16(out + 74, (uint16_t)i->volume_cdb);
        put32(out + 76, i->discarded);
        put16(out + 80, i->job_worst_us);
        put32(out + 88, a->last_us ? (time_us_32() - a->last_us) / 1000u : 0xFFFFFFFFu);
    }
    out[0] = f;
    put16(out + 84, (uint16_t)sizeof(InputCaptureArena));
    put16(out + 86, 0);
    out[92] = (uint8_t)((s_sel ? 1u : 0u) | (airplay_live ? 2u : 0u) | (a && a->st.playing ? 4u : 0u) |
                        (a && a->alac_ok ? 8u : 0u) | (airplay_selectable() ? 16u : 0u));
    put16(out + 140, (uint16_t)AP_STG_N);
    put16(out + 142, (uint16_t)AP_PLAY_OFF);
    if (!a) return;
    const ApPlay *p = play();
    const ApPlayStats *ps = &p->st;
    out[93] = p->state;
    put16(out + 94, (uint16_t)ap_play_fill(p));
    put32(out + 96, (uint32_t)(int32_t)(p->ppm * 100.0f));
    put32(out + 100, (uint32_t)ps->err_us);
    put32(out + 104, ps->resyncs);
    put32(out + 108, ps->dry);
    put32(out + 112, ps->skips);
    put32(out + 116, ps->bad);
    put32(out + 120, ps->late);
    put32(out + 124, ps->units);
    put32(out + 128, ps->unit_us);
    put16(out + 132, (uint16_t)(ps->unit_worst_us > 0xFFFFu ? 0xFFFFu : ps->unit_worst_us));
    put16(out + 134, (uint16_t)(ps->pull_worst_us > 0xFFFFu ? 0xFFFFu : ps->pull_worst_us));
    put16(out + 136, ps->fill_min);
    put16(out + 138, ps->windows);
    for (unsigned k = 0; k < AP_UK_N; k++) put16(out + 144 + 2 * k, ps->kind_worst_us[k]);
    put16(out + 154, ps->lag_us);
}

void airplay_stream_facts(CsStream *o) {
    const ApRecv *a = s_ap;
    uint8_t st = a ? a->info.state : AP_ST_IDLE;
    memset(o, 0, sizeof *o);
    o->state = !s_enabled ? CS_STREAM_OFF : st == AP_ST_IDLE ? CS_STREAM_IDLE
             : st == AP_ST_RECORD ? CS_STREAM_ON : CS_STREAM_CONNECTED;
    if (o->state != CS_STREAM_ON) return;
    o->codec = "ALAC";
    o->hz = 44100u;   // the one rate the service record offers (sr=44100)
    o->bps = rate_win_bps(&a->rate, time_us_32());
}

// Layout in pages/radio.def (AIRPLAY_STREAM). which: 0 this session, 1 every session.
void airplay_stream(uint8_t out[AIRPLAY_STREAM_LEN], uint8_t which) {
    memset(out, 0, AIRPLAY_STREAM_LEN);
    const ApRecv *a = s_ap;
    out[1] = which;
    put16(out + 2, AP_S_COUNT);
    put16(out + 4, (uint16_t)AP_U_CAP);
    put16(out + 8, s_latency_ms);
    if (!a) return;
    const ApStream *st = &a->st;
    out[0] = (uint8_t)(1u | (st->on ? 2u : 0u) | (st->playing ? 4u : 0u) | (st->locked ? 8u : 0u) |
                       (a->key_ready ? 16u : 0u));
    put16(out + 6, (uint16_t)(st->playing ? st->lat_us / 1000u : 0u));
    put16(out + 10, ap_recv_default_ms(a));
    put16(out + 12, st->used);
    put16(out + 14, ap_recv_ring_pkts(a));
    _Static_assert(AP_U_COUNT == 5 && AP_X_COUNT == 5, "AIRPLAY_STREAM layout");
    memcpy(out + 16, a->unit_worst, sizeof a->unit_worst);
    ApStreamStats x;
    ap_recv_stats(a, which != 0, &x);
    put32(out + 28, (uint32_t)x.ppm_x100);
    memcpy(out + 32, x.max, sizeof x.max);
    memcpy(out + 52, x.min, sizeof x.min);
    _Static_assert(72u + 4u * AP_S_COUNT + 12u == AIRPLAY_STREAM_LEN, "AIRPLAY_STREAM length");
    memcpy(out + 72, x.n, sizeof x.n);
    put32(out + 228, a->job_us);
    put32(out + 232, a->steps);
    put16(out + 236, a->steps_over);
}

void airplay_stream_clear(bool set_latency, uint16_t ms) {
    if (set_latency) {
        s_latency_ms = ms;
        if (s_ap) s_ap->lat_ms = ms;
    }
    if (s_ap) {
        ap_recv_clear(s_ap);
        ApPlayStats *ps = &play()->st;
        memset(ps, 0, sizeof *ps);
        ps->fill_min = 0xFFFFu;
    }
}
