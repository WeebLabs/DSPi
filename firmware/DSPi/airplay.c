/*
 * airplay.c: see airplay.h. The receiver and the playout live in the input capture arena, which AirPlay
 * owns only while it is the selected input. With auto switch on, a doorman holds a sender's first request
 * while the input switch hands the arena over (wireless_sources_spec.md section 6).
 */
#include "airplay.h"

#include <string.h>
#include "bg_job.h"
#include "input_source_names.h"
#include "radio/ap_door.h"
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
#if PICO_RP2350 && defined(DSPI_CODEC_OWNER)
#include "codec_stream.h"
#define AP_LOAN 1   // codec_dec is lent to the ring while AirPlay is the input
#else
#define AP_LOAN 0
#endif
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
} ApLease;
// Arena: the lease, then the ring, whose base and size are set when the lease is taken. On RP2350 the
// playout has its own .bss block and the ring runs on into codec_dec ("AirPlay ring loan", current_architecture.md).
#if PICO_RP2350
// AirPlay's playout, or VBAN's state while VBAN is the input (only the input's holder touches it).
#ifdef DSPI_RADIO_VBAN
#include "vban.h"
static union { ApPlay ap; VbanBlock vb; } s_play;
_Static_assert(sizeof(VbanBlock) <= sizeof(ApPlay), "VBAN's block takes no RAM beyond AirPlay's playout");
VbanBlock *vban_block(void) { return &s_play.vb; }
#define AP_PLAY_BLOCK (&s_play.ap)
#else
static ApPlay s_play;
#define AP_PLAY_BLOCK (&s_play)
#endif
#define AP_PLAY_OFF 0xFFFFu   // not in the arena
#define AP_U_OFF    ((sizeof(ApLease) + 7u) & ~(size_t)7u)
#else
#define AP_PLAY_OFF ((sizeof(ApLease) + 7u) & ~(size_t)7u)
#define AP_U_OFF    ((AP_PLAY_OFF + sizeof(ApPlay) + 3u) & ~(size_t)3u)
#endif
#define AP_U_CAP    (sizeof(InputCaptureArena) - AP_U_OFF)
_Static_assert(AP_U_OFF + sizeof(ApRsaScratch) <= sizeof(InputCaptureArena), "AirPlay lease, playout and RSA scratch fit the arena");
_Static_assert(AP_U_CAP <= 0xFFFFu, "ring offsets are 16 bits");
#if AP_LOAN
_Static_assert(AP_U_CAP + sizeof(CodecDecoder) <= 0xFFFCu && _Alignof(CodecDecoder) >= 4,
               "the ring's two spans fit 16-bit offsets, the lent one 4-byte aligned");
#define AP_LENT_BYTES(p) ((p) ? (uint16_t)sizeof(CodecDecoder) : 0u)
#else
#define AP_LENT_BYTES(p) 0u
#endif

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
static bool       s_auto;         // stored auto switch: the doorman listens while AirPlay is not leased
static bool       s_sel;          // the selected input: the arena is AirPlay's
static bool       s_claim;        // the doorman requested the switch; ends when the session plays or ends
static uint8_t    s_ret;          // the input the auto switch left, plus one (WL_AUTO_NONE): RAM only
static uint32_t   s_live_us;      // last full pass that saw a session: the return waits WL_SHARE_HOLD_US after it
static ApDoor     s_door;
static char       s_name[32];     // the instance name mDNS advertises, until it commits a rename
static uint16_t   s_latency_ms;   // fixed latency of the next stream, 0 for the ring's default
static uint32_t   s_skip_seen;    // slot 0's skipped frames after the last write
static uint8_t   *s_lent;         // codec_dec, held from select to deselect; NULL: the arena-only ring
volatile bool     wifi_input_live;

static ApLease *lease(void) { return (ApLease *)(void *)&input_capture_arena; }
#if PICO_RP2350
static ApPlay *play(void) { return AP_PLAY_BLOCK; }
#else
static ApPlay *play(void) { return (ApPlay *)(void *)((uint8_t *)&input_capture_arena + AP_PLAY_OFF); }
#endif

const ApRsaKey *airplay_key(void) { return &ap_airplay_key; }

static AP_HOT_FLASH(01) uint32_t now_us(void) { return time_us_32(); }
static AP_HOT_FLASH(02) void kick(void) { bg_job_start(&s_job); }
static void name_fn(char out[32], bool commit) {
    if (commit) device_name_get(s_name);
    memcpy(out, s_name, 32);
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

static AP_HOT_FLASH(00) bool job_step(void *ctx, uint32_t deadline_us) {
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

// A datagram the stream took: running media, once the Wi-Fi stream hold is on (RadioSvc.media).
static RADIO_COLD bool took(RadioSvc *s) {
    s->media = bt_audio_wifi_hold();
    return true;
}

static bool on_udp(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    ApLease *l = ctx;
#ifdef DSPI_RADIO_BENCH
    uint32_t t0 = time_us_32();
    bool mine = ap_recv_udp(&l->core, u);
    uint32_t el = time_us_32() - t0;
    if (mine) {
        took(s);
        net_big_prof.tag |= NET_TAG_AP_UDP;
        if (el > net_big_prof.ap_udp_worst) net_big_prof.ap_udp_worst = (uint16_t)(el > 0xFFFFu ? 0xFFFFu : el);
        return true;
    }
#else
    if (ap_recv_udp(&l->core, u)) return took(s);
#endif
    return l->prev_udp ? l->prev_udp(l->prev_udp_ctx, n, s, u) : false;
}

static AP_HOT_FLASH(30) bool on_big(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    ApLease *l = ctx;
    if (ap_recv_udp(&l->core, u)) return took(s);
    return l->prev_big ? l->prev_big(l->prev_big_ctx, n, s, u) : false;
}

// ---- the doorman (radio/ap_door.h), from the TCP callbacks inside radio passes and from airplay_poll() ----

static bool door_accept(void *ctx, uint32_t ip, uint16_t port) {
    (void)ctx, (void)ip, (void)port;
    return s_door.st == AP_DOOR_IDLE;
}

static uint16_t door_space(void *ctx) {
    (void)ctx;
    uint8_t st = s_door.st;
    return st == AP_DOOR_IDLE || st == AP_DOOR_PEEK ? (uint16_t)(AP_DOOR_PEEK_N - s_door.n)
         : st == AP_DOOR_WAIT ? 0u : (uint16_t)NET_TCP_WND_MAX;
}

static void door_reply(NetTcp *t) {
    net_tcp_write(t, s_door.buf, ap_door_reply(&s_door));
    net_tcp_close(t);
    s_door.st = AP_DOOR_SHUT;
}

static void door_refuse(NetTcp *t) {
    if (ap_door_refuse(&s_door)) door_reply(t);
    wireless_wake();   // the window opens
}

static bool target_is(uint8_t src) {
    return (input_source_change_pending ? pending_input_source : active_input_source) == src;
}

// The first request's opening bytes are in: the arbiter decides (wl_share.h wl_share_ap_auto()).
static void door_decide(NetTcp *t) {
    if (!ap_door_peek_ok(&s_door)) {
        net_tcp_abort(t);
        s_door.st = AP_DOOR_SHUT;
        return;
    }
#ifdef DSPI_RADIO_VBAN
    bool other = bt_audio_streaming() || vban_playing();   // VBAN's stream counts as Bluetooth's does
    uint8_t from = wl_share_auto_from(wl_share_auto_from(active_input_source, INPUT_SOURCE_BLUETOOTH, bt_audio_auto_ret()),
                                      INPUT_SOURCE_VBAN, vban_auto_ret());
#else
    bool other = bt_audio_streaming();
    uint8_t from = wl_share_auto_from(active_input_source, INPUT_SOURCE_BLUETOOTH, bt_audio_auto_ret());
#endif
    uint8_t v = wl_share_ap_auto(s_enabled, s_auto, airplay_selectable(), other, input_source_change_pending,
                                 pending_input_source == INPUT_SOURCE_AIRPLAY);
    if (v == WL_AP_TAKE && !input_source_request(INPUT_SOURCE_AIRPLAY, INPUT_REQ_AP_AUTO)) v = WL_AP_REFUSE;
    if (v == WL_AP_REFUSE) {
        door_refuse(t);
        return;
    }
    if (v == WL_AP_TAKE) {
        s_ret = wl_share_auto_arm(s_ret, from, INPUT_SOURCE_AIRPLAY);
        s_claim = true;
        s_live_us = time_us_32();
    }
    s_door.st = AP_DOOR_WAIT;
    s_door.until = time_us_32() + AP_DOOR_WAIT_US;
    wireless_wake();
}

static uint16_t door_recv(void *ctx, NetTcp *t, const uint8_t *d, uint16_t n) {
    (void)ctx;
    if (s_door.st == AP_DOOR_PEEK) {
        uint16_t k = ap_door_peek(&s_door, d, n);
        if (s_door.n == AP_DOOR_PEEK_N) door_decide(t);
        return k;
    }
    if (s_door.st == AP_DOOR_REFUSE && ap_door_scan(&s_door, d, n)) door_reply(t);
    return s_door.st == AP_DOOR_WAIT ? 0u : n;   // a waiting window is shut
}

static void door_event(void *ctx, NetTcp *t, uint8_t ev, uint8_t why) {
    (void)ctx, (void)why;
    if (ev == TCP_EV_OPEN) {
        s_door.st = AP_DOOR_PEEK;
        s_door.n = 0;
        s_door.until = time_us_32() + AP_DOOR_PEEK_US;
    } else if (ev == TCP_EV_PEER_FIN) {
        net_tcp_close(t);
        if (s_door.st != AP_DOOR_REFUSE) s_door.st = AP_DOOR_SHUT;
    } else if (ev == TCP_EV_END && s_door.st != AP_DOOR_OFF) {
        s_door.st = AP_DOOR_IDLE;
        s_door.n = 0;
    }
}

static const NetTcpOps k_door_ops = { door_accept, door_recv, door_space, door_event, NULL };

// Listening follows the settings; a peek or a wait past its deadline (or a switch gone elsewhere) ends.
static void door_sync(uint32_t now) {
    bool want = wl_share_ap_door(airplay_selectable(), s_auto, s_ap != NULL);   // selectable: enabled, RP2350
    if (want && s_door.st == AP_DOOR_OFF) {
        memset(&s_door, 0, sizeof s_door);
        s_door.st = AP_DOOR_IDLE;
        net_tcp_listen(s_tcp, 0, AP_PORT_RTSP, &k_door_ops, NULL, s_door.buf, AP_DOOR_BUF);
    } else if (!want && s_door.st != AP_DOOR_OFF && !s_ap) {
        s_door.st = AP_DOOR_OFF;
        net_tcp_listen(s_tcp, 0, 0, NULL, NULL, NULL, 0);
        wireless_wake();   // the connection, if any, owes an RST
    }
    bool late = (int32_t)(now - s_door.until) >= 0;
    if (s_door.st == AP_DOOR_PEEK && late) {
        net_tcp_abort(s_tcp);
        s_door.st = AP_DOOR_SHUT;
        wireless_wake();
    } else if (s_door.st == AP_DOOR_WAIT && (late || !target_is(INPUT_SOURCE_AIRPLAY))) {
        door_refuse(s_tcp);
    }
}

static void adv_sync(void) {
    bool want = s_ap || s_door.st != AP_DOOR_OFF;
    if (want != s_mdns->want_raop) net_mdns_raop(s_mdns, want, AP_PORT_RTSP, k_raop_txt, name_fn, time_us_32());
}

// The session's end, then the return once no session has followed for WL_SHARE_HOLD_US (spec section 7).
static void auto_poll(uint32_t now) {
    // A paused sender keeps its session with a request every few seconds; one that left does not.
    bool live = s_door.st == AP_DOOR_WAIT ||
                (s_ap && (ap_recv_playing(s_ap) || (s_ap->info.state != AP_ST_IDLE && !net_tcp_quiet(s_tcp, now))));
    if (s_claim && s_door.st != AP_DOOR_WAIT && !(s_ap && s_ap->info.state != AP_ST_IDLE && !ap_recv_playing(s_ap)))
        s_claim = false;
    if (live) s_live_us = now;
    bool gone = !live && now - s_live_us >= WL_SHARE_HOLD_US;
    uint8_t target = input_source_change_pending ? pending_input_source : active_input_source;
    uint8_t r = wl_share_auto_return(&s_ret, s_enabled && s_auto, target, INPUT_SOURCE_AIRPLAY, gone);
    if (r != WL_AUTO_NONE) input_source_request((uint8_t)(r - 1u), INPUT_REQ_AP_AUTO);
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
    a->u2 = s_lent;
    a->u2_cap = AP_LENT_BYTES(s_lent);
    a->lat_ms = s_latency_ms;
    a->play = play();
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
    // A connection the doorman holds becomes the session; one it is refusing is reset first.
    uint8_t ds = s_door.st;
    if (ds == AP_DOOR_REFUSE || ds == AP_DOOR_SHUT) net_tcp_listen(s_tcp, 0, 0, NULL, NULL, NULL, 0);
    s_door.st = AP_DOOR_OFF;
    ap_recv_start(a);
    if (ds == AP_DOOR_PEEK || ds == AP_DOOR_WAIT) ap_recv_adopt(a, s_door.buf, s_door.n);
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
    wifi_input_live = false;
    wireless_wake();   // the stopped listener owes its connection an RST; the doorman and mDNS follow
}

void airplay_init(RadioBoot *rb, NetTcp *t, NetMdns *m) {
#if AP_PROF_ON
    airplay_prof_clear();
#endif
    s_rb = rb;
    s_tcp = t;
    s_mdns = m;
}

void airplay_config(bool enabled, bool auto_sw) {
    s_enabled = enabled;
    s_auto = auto_sw;
    if (!(enabled && auto_sw)) s_ret = WL_AUTO_NONE;   // the return belongs to the auto switch
    if (!enabled && s_ap) lease_end();
    wireless_wake();   // the doorman and the advertisement follow
}

AP_HOT_FLASH(44) void airplay_poll(void) {
    uint32_t now = time_us_32();
    door_sync(now);
    if (!s_ap && wl_share_ap_lease(s_enabled, s_sel)) lease_take();
    auto_poll(now);
    adv_sync();
    if (!s_ap) return;
    // The bench sink's buffer, if lent, gives way to the lease's.
    RadioSvc *s = &s_rb->svc;
    if (s_rb->net.link && s->big_buf != s_ap->big) radio_svc_lend_big(s, s_ap->big, AP_BIG_BYTES);
    if (ap_recv_due(s_ap, time_us_32())) bg_job_start(&s_job);
}

bool airplay_playing(void) { return s_ap && ap_recv_playing(s_ap); }
bool airplay_started(void) { return s_claim || airplay_playing(); }
uint8_t airplay_auto_ret(void) { return s_ret; }
#ifdef DSPI_RADIO_VBAN
uint16_t airplay_latency_ms(void) { return s_latency_ms ? s_latency_ms : (uint16_t)AP_LAT_DEFAULT_MS; }
#endif
void airplay_input_chosen(void) { s_ret = WL_AUTO_NONE; }

uint8_t airplay_wl_live(void) {
    return (uint8_t)((active_input_source == INPUT_SOURCE_AIRPLAY ? 1u : 0u) |
                     (s_mdns && s_mdns->want_raop && s_mdns->state == MDNS_ON ? 2u : 0u) | (airplay_playing() ? 4u : 0u) |
                     (s_ret != WL_AUTO_NONE ? 8u : 0u) | (s_door.st == AP_DOOR_WAIT ? 16u : 0u));
}

// Asked by ap_recv.c at a stream's ANNOUNCE, SETUP and RECORD, never per pass.
bool ap_recv_source_busy(void) { return !wl_share_ap_start_ok(bt_audio_streaming()); }

// An idle lease waits on nothing: RTSP and audio arrive as frames, which bring a full pass on their
// own ("Wireless poll gate"). Stream timers are flash, asked only while a stream has them.
uint32_t RADIO_HOT_RAM(airplay_next_us)(uint32_t now) {
    if (!s_ap) return wl_share_ap_lease(s_enabled, s_sel) ? now : now + AIRPLAY_IDLE_US;
    if (s_rb->net.link && s_rb->svc.big_buf != s_ap->big) return now;
    // A running job owns the stream's timers: a poll could only start it again, and its end pulls one in.
    return ap_recv_timed(s_ap) && !bg_job_active(&s_job) ? ap_recv_next_us(s_ap, now) : now + AIRPLAY_IDLE_US;
}

void airplay_rename(void) {
    if (!s_mdns->want_raop) return;
    char now[32];
    device_name_get(now);
    if (memcmp(now, s_name, sizeof now) != 0) net_mdns_raop_rename(s_mdns, time_us_32());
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
#if AP_LOAN
    s_lent = (uint8_t *)codec_dec_try_claim(CODEC_OWNER_AIRPLAY);   // NULL only while the AAC bench runs
#endif
    ap_play_init(play(), time_us_32());
    s_sel = true;
    s_skip_seen = slot_skipped_frames(0);
    wireless_wake();   // the lease and the advertisement follow on the next pass
}

void airplay_deselect(void) {
    if (!s_sel) return;
    s_sel = false;
    if (s_ap) lease_end();
    wifi_input_live = false;
#if AP_LOAN
    codec_dec_release(CODEC_OWNER_AIRPLAY);
#endif
    s_lent = NULL;
    input_arena_release(INPUT_ARENA_WIRELESS);
    input_servo_reset();   // park the VCXO; no longer tracking
}

bool airplay_sel(void) { return s_sel; }

bool airplay_locked(void) {
    wifi_input_live = s_ap && ap_play_locked(play(), s_ap);
    return wifi_input_live;
}

uint32_t airplay_rate(void) { return wifi_input_live ? 44100u : 0u; }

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
// RAM up to the target check, callees included: "AirPlay delivery path in RAM".
void RADIO_HOT_RAM(airplay_deliver)(void) {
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
    if (wifi_input_live) input_servo_seed(play_hz(), 44100u);
}

AP_HOT_FLASH(43) void airplay_servo(void) {
    static uint32_t last_us;
    if (!s_ap || !wifi_input_live || audio_state.freq != 44100u) return;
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
    put16(out + 86, AP_LENT_BYTES(s_lent));
    out[92] = (uint8_t)((s_sel ? 1u : 0u) | (s_sel && wifi_input_live ? 2u : 0u) | (a && a->st.playing ? 4u : 0u) |
                        (a && a->alac_ok ? 8u : 0u) | (airplay_selectable() ? 16u : 0u) |
                        (a && a->st.playing && a->st.hold ? 32u : 0u));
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
    put16(out + 4, a ? ap_recv_ring_bytes(a) : (uint16_t)(AP_U_CAP + AP_LENT_BYTES(s_lent)));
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
    put32(out + 236, a->steps_over);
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
