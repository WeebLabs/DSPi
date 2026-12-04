/*
 * airplay.c: see airplay.h. The receiver's working memory is a lease on the tail of the input
 * capture arena, held only while AirPlay is on and the input that owns the arena leaves that
 * tail unused ("AirPlay receiver (stage 4)" in current_architecture.md).
 */
#include "airplay.h"

#include <string.h>
#include "bg_job.h"
#include "input_source_names.h"
#include "radio/ap_recv.h"
#include "radio/net_mdns.h"
#include "radio/radio_boot.h"
#include "airplay_key.h"

#define AP_STEP_US 100u   // airplay_plan.md: no crypto step past about 100 us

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
} ApLease;
_Static_assert(AP_LEASE_OFF + sizeof(ApLease) <= sizeof(InputCaptureArena), "AirPlay lease fits the arena");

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

static ApLease *lease(void) { return (ApLease *)(void *)((uint8_t *)&input_capture_arena + AP_LEASE_OFF); }

static bool fits(InputArenaOwner o) {
#if PICO_RP2350
    return o == INPUT_ARENA_USB || o == INPUT_ARENA_ADAT;
#else
    return o == INPUT_ARENA_USB || o == INPUT_ARENA_I2S;
#endif
}

const ApRsaKey *airplay_key(void) { return &ap_airplay_key; }

static uint32_t now_us(void) { return time_us_32(); }
static void kick(void) { bg_job_start(&s_job); }
static void name_fn(char out[32]) { device_name_get(out); }

static bool job_step(void *ctx, uint32_t deadline_us) {
    uint32_t dl = time_us_32() + AP_STEP_US;
    if ((int32_t)(deadline_us - dl) < 0) dl = deadline_us;
    return ap_recv_step(ctx, dl);
}

static bool on_udp(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    ApLease *l = ctx;
    if (ap_recv_udp(&l->core, u)) return true;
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
        if (!fits(input_arena_get_owner())) return;
        lease_take();
    }
    // The bench sink's buffer, if lent, gives way to the lease's.
    RadioSvc *s = &s_rb->svc;
    if (s_rb->net.link && s->big_buf != s_ap->big) radio_svc_lend_big(s, s_ap->big, AP_BIG_BYTES);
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
    put16(out + 84, (uint16_t)sizeof(ApLease));
    put16(out + 86, (uint16_t)AP_LEASE_OFF);
}
