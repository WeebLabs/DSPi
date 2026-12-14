/*
 * airplay.c: see airplay.h. The receiver's working memory is a lease on the tail of the input
 * capture arena, held only while AirPlay is on and the input that owns the arena leaves that
 * tail unused ("AirPlay receiver (stage 4)" in current_architecture.md). Bluetooth plays no part
 * in the lease; only a stream refuses the other's ("AirPlay and Bluetooth side by side").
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
#include "airplay_key.h"
#include "bt_audio.h"
#include "control_surfaces_text.h"
#include "wireless.h"


// The lease starts past every member of the inputs it coexists with.
#if PICO_RP2350
#define AP_LEASE_OFF 8192u
_Static_assert(sizeof(((InputCaptureArena *)0)->adat_ring) <= AP_LEASE_OFF, "ADAT ring reaches the AirPlay lease");
#else
#define AP_LEASE_OFF 4096u
_Static_assert(sizeof(((InputCaptureArena *)0)->i2s_ring) <= AP_LEASE_OFF, "I2S ring reaches the AirPlay lease");
#endif
_Static_assert(sizeof(((InputCaptureArena *)0)->usb_slots) <= AP_LEASE_OFF, "USB slots reach the AirPlay lease");

typedef struct {
    ApRecv   core;
    NetUdpFn prev_udp;   // the hooks AirPlay chains in front of, restored when the lease ends
    void    *prev_udp_ctx;
    NetUdpFn prev_big;
    void    *prev_big_ctx;
    char     name[32];   // the instance name mDNS advertises, until it commits a rename
} ApLease;
// The rest of the arena is the shared region: RSA scratch until RECORD, then the jitter ring.
#define AP_U_OFF ((AP_LEASE_OFF + sizeof(ApLease) + 3u) & ~(size_t)3u)
#define AP_U_CAP (sizeof(InputCaptureArena) - AP_U_OFF)
_Static_assert(AP_U_OFF + sizeof(ApRsaScratch) <= sizeof(InputCaptureArena), "AirPlay lease and RSA scratch fit the arena");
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
static uint16_t   s_latency_ms;   // fixed latency of the next stream, 0 for the ring's default

static ApLease *lease(void) { return (ApLease *)(void *)((uint8_t *)&input_capture_arena + AP_LEASE_OFF); }

static inline bool fits(InputArenaOwner o) {
#if PICO_RP2350
    return o == INPUT_ARENA_USB || o == INPUT_ARENA_ADAT;
#else
    return o == INPUT_ARENA_USB || o == INPUT_ARENA_I2S;
#endif
}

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

static bool job_step(void *ctx, uint32_t deadline_us) {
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
    net_mdns_raop(s_mdns, false, AP_PORT_RTSP, k_raop_txt, name_fn, time_us_32());
    wireless_wake();   // the stopped listener owes its connection an RST
}

void airplay_init(RadioBoot *rb, NetTcp *t, NetMdns *m) {
    s_rb = rb;
    s_tcp = t;
    s_mdns = m;
}

void airplay_config(bool enabled) {
    s_enabled = enabled;
    if (!enabled && s_ap) lease_end();
}

void airplay_poll(void) {
    if (!s_enabled) return;
    if (!s_ap) {
        if (!wl_share_ap_lease(s_enabled, fits(input_arena_get_owner()))) return;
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
    if (!s_ap) return wl_share_ap_lease(s_enabled, fits(input_arena_get_owner())) ? now : now + AIRPLAY_IDLE_US;
    if (s_rb->net.link && s_rb->svc.big_buf != s_ap->big) return now;
    return ap_recv_timed(s_ap) ? ap_recv_next_us(s_ap, now) : now + AIRPLAY_IDLE_US;
}

void airplay_rename(void) {
    if (!s_ap) return;
    char now[32];
    device_name_get(now);
    if (memcmp(now, lease()->name, sizeof now) != 0) net_mdns_raop_rename(s_mdns, time_us_32());
}

void airplay_arena_claim(InputArenaOwner owner) {
    if (s_ap && !fits(owner)) lease_end();
}

static void put16(uint8_t *p, uint16_t v) { memcpy(p, &v, 2); }
static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }

// Little-endian fields; layout in pages/radio.def (AIRPLAY_STATUS).
void airplay_status(uint8_t out[AIRPLAY_STATUS_LEN]) {
    memset(out, 0, AIRPLAY_STATUS_LEN);
    const ApRecv *a = s_ap;
    uint8_t f = s_enabled ? AIRPLAY_F_ENABLED : 0u;
    if (s_enabled && !a && !fits(input_arena_get_owner())) f |= AIRPLAY_F_NO_ARENA;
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
    put16(out + 84, (uint16_t)(sizeof(InputCaptureArena) - AP_LEASE_OFF));
    put16(out + 86, (uint16_t)AP_LEASE_OFF);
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
    if (s_ap) ap_recv_clear(s_ap);
}
