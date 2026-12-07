/*
 * ctrl_radio.c: UDP control glue (CTRL_SOURCE_UDP). The request is dispatched inside the
 * radio service pass that delivered it, and the reply is built in the same packet buffer.
 */
#include "ctrl_radio.h"
#include "config.h"
#include "input_source_names.h"
#include "notify.h"
#include "rta.h"
#include "usb_descriptors.h"
#include "vendor/vc_core.h"
#include "vendor/vc_internal.h"
#include "wireless.h"

#include "hardware/timer.h"

#include <string.h>

typedef struct {
    NetIf    *n;
    RadioSvc *s;
} Ctx;

static CtrlWire s_cw;

static uint8_t RADIO_UDP_RAM(op_get)(uint8_t bReq, uint16_t wValue, uint16_t wIndex, uint16_t wLength,
                      const uint8_t **resp, uint16_t *len) {
    return ctrl_dispatch_get(CTRL_SOURCE_UDP, bReq, wValue, wIndex, wLength, resp, len);
}
static uint8_t RADIO_UDP_RAM(op_set)(uint8_t bReq, uint16_t wValue, uint16_t wIndex, const uint8_t *p, uint16_t n) {
    return ctrl_dispatch_set(CTRL_SOURCE_UDP, bReq, wValue, wIndex, p, n);
}
static void RADIO_UDP_RAM(op_get_done)(void) { ctrl_chunk_reply_done(CTRL_SOURCE_UDP); }

// Layout: current_architecture.md "UDP control transport (Phase 4)", DISCOVER reply.
static void op_discover(uint8_t out[CTRL_WIRE_DISCOVER_LEN]) {
    memset(out, 0, CTRL_WIRE_DISCOVER_LEN);
#if PICO_RP2350
    out[1] = PLATFORM_RP2350;
#else
    out[1] = PLATFORM_RP2040;
#endif
    out[2] = FW_VERSION_MAJOR;
    out[3] = FW_VERSION_MINOR;
    out[4] = FW_VERSION_PATCH;
    out[5] = FW_VERSION_BETA;
    out[6] = VC_PROTOCOL_MAJOR;
    memcpy(out + 8, wireless_radio()->mac, 6);
    _Static_assert(DEVICE_NAME_LEN == 32, "DISCOVER carries a 32-byte name");
    device_name_get((char *)out + 16);
    _Static_assert(sizeof usb_descriptor_str_serial == 17 && CTRL_WIRE_DISC_HOLDER == 64,
                   "the 16-character USB serial string ends where ctrl_wire's holder fields start");
    memcpy(out + 48, usb_descriptor_str_serial, 16);
}

static void op_peer_active(bool on) { notify_consumer_set_active(NOTIFY_CONSUMER_UDP, on); }
static uint16_t op_notify_peek(uint8_t *out, uint16_t max) {
    return notify_peek_next_for(NOTIFY_CONSUMER_UDP, out, max);
}
static void op_notify_commit(void) { notify_commit_pop_for(NOTIFY_CONSUMER_UDP); }
static void op_session_reset(void) { ctrl_chunk_abort(CTRL_SOURCE_UDP); }

static uint8_t *RADIO_UDP_RAM(op_tx_buf)(void *ctx, uint16_t *cap) {
    uint8_t *e = radio_eth_tx_buf(((Ctx *)ctx)->s);
    *cap = (uint16_t)(RADIO_ETH_MAX - NET_UDP_OFF);
    return e ? e + NET_UDP_OFF : NULL;
}

static bool RADIO_UDP_RAM(op_tx_send)(void *ctx, const CtrlAddr *to, uint16_t len) {
    Ctx *c = ctx;
    return net_udp_send(c->n, c->s, to->mac, c->n->ip, to->ip, s_cw.port, to->port, len) == RADIO_OK;
}

static uint32_t op_now(void *ctx) { (void)ctx; return time_us_32(); }

// vc_dispatch() without vc_record(): the same checks, handler and reply buffer as the holder's GET,
// leaving SYS.LAST_RESULT to the holder's own requests.
static uint8_t op_peek(uint16_t id, uint16_t wValue, const uint8_t **resp, uint16_t *len) {
    *resp = NULL;
    *len = 0;
    if (vendor_usb_busy()) return CTRL_STATUS_BUSY;
    const VcCmd *e = NULL;
    VcResult r = vc_check(CTRL_SOURCE_UDP, true, (uint8_t)(id >> 8), (uint8_t)id, wValue, 0, &e);
    if (r == VC_OK)
        r = vc_run(CTRL_SOURCE_UDP, true, e, id, wValue, NULL, 0, vc_reply_buf(), VC_REPLY_MAX, resp, len);
    return (uint8_t)r;
}

// RTA_BANDS reads are keepalives that re-arm an idle analyser, so a push reads them only while it runs.
// Main loop only, like every analyser state change, so the state cannot drop to idle before the read.
static bool op_telem_live(uint8_t section) {
    if (section != CW_TS_RTA_BANDS) return true;
    RtaStatus st;
    rta_get_status(&st);
    return st.state != RTA_STATE_IDLE;
}

_Static_assert(CW_TS_CMD_LEVELS == VC_MEAS_LEVELS && CW_TS_CMD_RTA_BANDS == VC_MEAS_RTA_BANDS &&
               CW_TS_CMD_RTA_STATUS == VC_MEAS_RTA_STATUS && CW_TS_CMD_LIMITER == VC_DYN_LIMITER_METERS &&
               CW_TS_CMD_SUBHARM == VC_FX_SUBHARM_METER && CW_TS_CMD_SYSTEM == VC_SYS_SYSTEM_STATUS &&
               CW_TS_CMD_SIGGEN == VC_MEAS_SIGGEN_STATUS, "telemetry sections carry these GETs");
#if PICO_RP2350
_Static_assert(CW_TS_CMD_UPMIX == VC_FX_UPMIX_STATUS, "telemetry section 6 carries FX.UPMIX_STATUS");
#endif

static const CtrlWireOps k_ops = {
    op_get, op_set, op_get_done, op_discover, op_peer_active, op_notify_peek, op_notify_commit,
    op_session_reset, op_tx_buf, op_tx_send, op_now, op_peek, op_telem_live,
};

static bool RADIO_UDP_RAM(on_udp)(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    (void)ctx;
    if (u->dport != s_cw.port) return false;
    Ctx c = { n, s };
    CtrlAddr from = { u->src, u->sport, { 0 } };
    memcpy(from.mac, u->smac, 6);
    ctrl_wire_rx(&s_cw, &k_ops, &c, &from, u->bcast, u->data, u->len);
    return true;
}

void ctrl_radio_init(RadioBoot *rb) {
    ctrl_wire_init(&s_cw);
    rb->net.on_udp = on_udp;
    rb->net.udp_ctx = NULL;
}

void ctrl_radio_config(const RadioStoreRec *r) {
    static const uint8_t zero[CTRL_WIRE_TOKEN_LEN];
    const uint8_t *tok = r && memcmp(r->token, zero, sizeof zero) != 0 ? r->token : NULL;
    ctrl_wire_config(&s_cw, &k_ops, r && (r->ctrl_enable & RADIO_CTRL_UDP), r && (r->ctrl_enable & RADIO_CTRL_OPEN),
                     r ? r->ctrl_port : 0, tok);
}

// A new token (the record keeps its flash address, so ctrl_wire_config() cannot see one) or a radio restart.
void ctrl_radio_drop_holder(uint8_t why) { ctrl_wire_drop_peer(&s_cw, &k_ops, why); }

// Sections whose GET this build lacks are dropped from the mask; RADIO.TELEMETRY GET shows what is left.
VcResult ctrl_radio_telem_set(const uint8_t *p, uint16_t n) {
    if (n != CTRL_WIRE_TELEM_SUB_LEN) return VC_ERR_LENGTH;
    uint8_t q[CTRL_WIRE_TELEM_SUB_LEN];
    memcpy(q, p, sizeof q);
    uint16_t mask = (uint16_t)(q[2] | (q[3] << 8));
    for (uint8_t sec = 1; sec <= CW_TS_LAST; sec++) {
        uint16_t id = ctrl_wire_telem_cmd(sec);
        const VcCmd *e = vc_find_cmd(vc_find_page((uint8_t)(id >> 8)), (uint8_t)id);
        if (!e || !e->get) mask = (uint16_t)(mask & ~(1u << sec));
    }
    q[2] = (uint8_t)mask;
    q[3] = (uint8_t)(mask >> 8);
    return (VcResult)ctrl_wire_telem_set(&s_cw, time_us_32(), q, n);
}

void ctrl_radio_telem_get(uint8_t out[CTRL_WIRE_TELEM_GET_LEN]) { ctrl_wire_telem_get(&s_cw, out); }

void ctrl_radio_poll(RadioBoot *rb) {
    if (!rb->net.ip) {
        if (s_cw.has_peer || s_cw.taken_owed) ctrl_wire_drop_peer(&s_cw, &k_ops, CW_TE_LINK);
        return;
    }
    Ctx c = { &rb->net, &rb->svc };
    ctrl_wire_poll(&s_cw, &k_ops, &c);
}

bool RADIO_HOT_RAM(ctrl_radio_due)(const RadioBoot *rb, uint32_t now) {
    if (!s_cw.has_peer) return s_cw.taken_owed;
    return s_cw.taken_owed || !rb->net.ip || (int32_t)(now - s_cw.wake_at) >= 0 || notify_has_pending_for(NOTIFY_CONSUMER_UDP);
}

const CtrlWire *ctrl_radio_state(void) { return &s_cw; }

#ifdef DSPI_RADIO_BENCH
void ctrl_radio_worst_clear(void) { s_cw.st.worst_us = 0; s_cw.st.worst_id = 0; }
#endif
