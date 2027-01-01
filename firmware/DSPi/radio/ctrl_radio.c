/*
 * ctrl_radio.c: UDP and BLE control glue (CTRL_SOURCE_UDP, CTRL_SOURCE_BLE). A UDP request is dispatched
 * inside the radio service pass that delivered it, its reply built in the same packet buffer; a BLE
 * request waits in the host's msg for the next poll, and its reply is built there.
 */
#include "ctrl_radio.h"
#include "bt_le.h"
#include "bt_audio.h"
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
static bool s_ble_req;   // a whole BLE request waits in the host's msg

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
static void op_session_reset(void) {
    ctrl_chunk_abort(CTRL_SOURCE_UDP);
    ctrl_chunk_abort(CTRL_SOURCE_BLE);
}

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
static uint8_t peek(CtrlSource src, uint16_t id, uint16_t wValue, const uint8_t **resp, uint16_t *len) {
    *resp = NULL;
    *len = 0;
    if (vendor_usb_busy()) return CTRL_STATUS_BUSY;
    const VcCmd *e = NULL;
    VcResult r = vc_check(src, true, (uint8_t)(id >> 8), (uint8_t)id, wValue, 0, &e);
    if (r == VC_OK)
        r = vc_run(src, true, e, id, wValue, NULL, 0, vc_reply_buf(), VC_REPLY_MAX, resp, len);
    return (uint8_t)r;
}
static uint8_t op_peek(uint16_t id, uint16_t wValue, const uint8_t **resp, uint16_t *len) {
    return peek(CTRL_SOURCE_UDP, id, wValue, resp, len);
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
    op_session_reset, op_tx_buf, op_tx_send, op_now, op_peek, op_telem_live, NULL,   // UDP: sent is delivered
};

// ---- BLE: the same framing; the reply goes back as notifications (bt_le.c) ----

// A reply is one message: a longer wLength (a STORE.ALL_PARAMS_CHUNK read) is cut to what fits.
static uint8_t op_ble_get(uint8_t bReq, uint16_t wValue, uint16_t wIndex, uint16_t wLength,
                          const uint8_t **resp, uint16_t *len) {
    if (wLength > CTRL_WIRE_BLE_MSG - CTRL_WIRE_REPLY_HDR) wLength = CTRL_WIRE_BLE_MSG - CTRL_WIRE_REPLY_HDR;
    return ctrl_dispatch_get(CTRL_SOURCE_BLE, bReq, wValue, wIndex, wLength, resp, len);
}
static uint8_t op_ble_set(uint8_t bReq, uint16_t wValue, uint16_t wIndex, const uint8_t *p, uint16_t n) {
    return ctrl_dispatch_set(CTRL_SOURCE_BLE, bReq, wValue, wIndex, p, n);
}
static void op_ble_get_done(void) { ctrl_chunk_reply_done(CTRL_SOURCE_BLE); }
static uint8_t op_ble_peek(uint16_t id, uint16_t wValue, const uint8_t **resp, uint16_t *len) {
    return peek(CTRL_SOURCE_BLE, id, wValue, resp, len);
}

// The host is looked up on every call: a request's own handler may end the lease.
static uint8_t *op_ble_tx_buf(void *ctx, uint16_t *cap) {
    (void)ctx;
    BtHost *h = bt_audio_le_host();
    return h ? bt_le_msg_buf(h, cap) : NULL;
}
static bool op_ble_tx_send(void *ctx, const CtrlAddr *to, uint16_t len) {
    (void)ctx;
    (void)to;   // one central: the address is always its own
    BtHost *h = bt_audio_le_host();
    return h && bt_le_msg_send(h, len);
}
static uint8_t op_ble_tx_track(void *ctx, bool mark) {
    (void)ctx;
    BtHost *h = bt_audio_le_host();
    return h ? bt_le_msg_track(h, mark) : CW_TX_LOST;
}
_Static_assert(BT_LE_T_BUSY == CW_TX_BUSY && BT_LE_T_SENT == CW_TX_SENT && BT_LE_T_NONE == CW_TX_LOST,
               "bt_le_msg_track() answers in ctrl_wire's terms");

_Static_assert(CTRL_WIRE_BLE_MSG == BT_LE_MSG_MAX, "ctrl_wire sizes BLE GET replies to the host's msg");

static const CtrlWireOps k_ble_ops = {
    op_ble_get, op_ble_set, op_ble_get_done, op_discover, op_peer_active, op_notify_peek, op_notify_commit,
    op_session_reset, op_ble_tx_buf, op_ble_tx_send, op_now, op_ble_peek, op_telem_live, op_ble_tx_track,
};

void ctrl_radio_ble_req(void) {
    s_ble_req = true;
    wireless_wake();
}

// A BLE holder goes with its link; the 10 s lapse covers a central that stays silent.
void ctrl_radio_ble_link(bool up) {
    if (!up) ctrl_wire_drop_xport(&s_cw, &k_ble_ops, true, CW_TE_LINK);
}

static RADIO_COLD void ble_dispatch(void) {
    s_ble_req = false;
    BtHost *h = bt_audio_le_host();
    uint16_t n;
    const uint8_t *m = h ? bt_le_req(h, &n) : NULL;
    if (!m) return;
    CtrlAddr from = { 0, 0, { 0 } };
    memcpy(from.mac, h->le.peer + 1, 6);
    ctrl_wire_rx(&s_cw, &k_ble_ops, NULL, &from, false, m, n);
    h = bt_audio_le_host();
    if (h) bt_le_req_done(h);
}

// The dispatch is a poll of its own, so it never adds to a radio service or link step ("BLE control transport").
bool RADIO_HOT_RAM(ctrl_radio_ble_step)(void) {
    if (!s_ble_req) return false;
    ble_dispatch();
    return true;
}

bool RADIO_UDP_RAM(ctrl_radio_udp)(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    (void)ctx;
    // Source address 0, port 0 is how ctrl_wire tells the BLE central apart, and 0.0.0.x a WebSocket.
    if (u->dport != s_cw.port || !u->sport || !(u->src >> 8)) return false;
    Ctx c = { n, s };
    CtrlAddr from = { u->src, u->sport, { 0 } };
    memcpy(from.mac, u->smac, 6);
    ctrl_wire_rx(&s_cw, &k_ops, &c, &from, u->bcast, u->data, u->len);
    return true;
}

#if defined(DSPI_RADIO_WEB)
// ---- the web console's WebSockets (web_srv.h): UDP's dispatch, with each reply built in the packet
// buffer and copied into the connection's send buffer ----

typedef struct {
    Ctx      c;
    CtrlAddr to;
    bool     full;   // the last tx_buf() found no room for a message
} WebCtx;

static WebSrv s_web;

static uint8_t *op_web_tx_buf(void *ctx, uint16_t *cap) {
    WebCtx *c = ctx;
    *cap = WEB_MSG_MAX;
    c->full = web_srv_live(&s_web, &c->to) && !web_srv_room(&s_web, &c->to);
    uint8_t *e = c->full ? NULL : radio_eth_tx_buf(c->c.s);
    return e ? e + NET_UDP_OFF : NULL;
}
static bool op_web_tx_send(void *ctx, const CtrlAddr *to, uint16_t len) {
    WebCtx *c = ctx;
    if (!web_srv_live(&s_web, to)) return true;   // gone: nobody is owed it
    const uint8_t *e = radio_eth_tx_buf(c->c.s);
    return e && web_srv_send(&s_web, to, e + NET_UDP_OFF, len);
}

static const CtrlWireOps k_web_ops = {
    op_get, op_set, op_get_done, op_discover, op_peer_active, op_notify_peek, op_notify_commit,
    op_session_reset, op_web_tx_buf, op_web_tx_send, op_now, op_peek, op_telem_live, NULL,
};

extern const uint8_t web_page[], web_page_end[], web_list[], web_list_end[], web_hello[], web_hello_end[];   // web_blob.S

static WebFile web_file(void *ctx, uint8_t id) {
    (void)ctx;
    WebFile f = { web_page, (uint32_t)(web_page_end - web_page) };
    if (id == WEB_F_HEADPHONES) f = (WebFile){ web_list, (uint32_t)(web_list_end - web_list) };
    if (id == WEB_F_WELCOME) f = (WebFile){ web_hello, (uint32_t)(web_hello_end - web_hello) };
    return f;
}
static void web_about(void *ctx, uint8_t out[CTRL_WIRE_DISCOVER_LEN]) {
    (void)ctx;
    ctrl_wire_discover(&s_cw, &k_ops, NULL, out);
}
static void web_closed(void *ctx, const CtrlAddr *a) {
    (void)ctx;
    ctrl_wire_drop_addr(&s_cw, &k_ops, a, CW_TE_LINK);
}
#if defined(DSPI_RADIO_AP)
static uint8_t web_guest(void *ctx, const uint8_t mac[6], uint8_t now) {
    RadioBoot *rb = ctx;
    return rb->ap.state == WIFI_AP_UP ? dhcps_guest(&rb->dhcps, mac, now) : 0u;
}
#else
#define web_guest NULL
#endif
static const WebOps k_web = { web_file, web_about, web_closed, web_guest };

WebSrv *ctrl_radio_web(void) { return &s_web; }
void ctrl_radio_web_init(RadioBoot *rb) {
    web_srv_init(&s_web, &rb->net, &k_web, rb);
    web_srv_config(&s_web, s_cw.enabled);
}

bool ctrl_radio_web_step(RadioBoot *rb, uint32_t now) {
    WebCtx c = { { &rb->net, &rb->svc }, { 0, 0, { 0 } }, false };
    uint16_t n;
    if (!radio_eth_tx_buf(&rb->svc)) return false;   // the reply is built there
    const uint8_t *m = web_srv_req(&s_web, now, &c.to, &n);
    if (!m) return false;
    CtrlAddr from = c.to;
    ctrl_wire_rx(&s_cw, &k_web_ops, &c, &from, false, m, n);
    web_srv_req_done(&s_web, now, &from);
    return true;
}

// The control-taken notice, notification or telemetry of a WebSocket. With no room in its send buffer the
// poll waits CTRL_WIRE_OUT_RETRY_US, as for BLE, instead of asking every pass.
static RADIO_COLD void web_poll(RadioBoot *rb, const CtrlAddr *to, const CtrlWireOps *ble) {
    WebCtx c = { { &rb->net, &rb->svc }, *to, false };
    ctrl_wire_poll2(&s_cw, &k_web_ops, &c, ble, NULL);
    if (!c.full || (!s_cw.has_peer && !s_cw.taken_owed) || s_cw.out_wait) return;
    s_cw.out_wait = CW_OW_BLOCKED;
    s_cw.wake_at = time_us_32() + CTRL_WIRE_OUT_RETRY_US;
}
#endif

void ctrl_radio_peer(uint32_t *ip, uint16_t *port) {
#if defined(DSPI_RADIO_WEB)
    if (web_srv_peer(&s_web, &s_cw.peer, ip, port)) return;
#endif
    *ip = s_cw.peer.ip;
    *port = s_cw.peer.port;
}

void ctrl_radio_init(RadioBoot *rb) {
    ctrl_wire_init(&s_cw);
    rb->net.on_udp = ctrl_radio_udp;
    rb->net.udp_ctx = NULL;
}

void ctrl_radio_config(const RadioStoreRec *r, bool own) {
    static const uint8_t zero[CTRL_WIRE_TOKEN_LEN];
    const uint8_t *tok = r && memcmp(r->token, zero, sizeof zero) != 0 ? r->token : NULL;
    ctrl_wire_config(&s_cw, &k_ops, own || (r && (r->ctrl_enable & RADIO_CTRL_UDP)), !r || (r->ctrl_enable & RADIO_CTRL_OPEN),
                     r ? r->ctrl_port : 0, tok);
    ctrl_wire_config_ble(&s_cw, &k_ble_ops, r && (r->ctrl_enable & RADIO_CTRL_BLE));
#if defined(DSPI_RADIO_WEB)
    web_srv_config(&s_web, s_cw.enabled);
#endif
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

// The request first: until it is dispatched it occupies the buffer a BLE notification would use.
bool ctrl_radio_poll(RadioBoot *rb) {
    if (s_ble_req) return true;
    if (!rb->net.ip) ctrl_wire_drop_xport(&s_cw, &k_ops, false, CW_TE_LINK);
#if defined(DSPI_RADIO_WEB)
    const CtrlAddr *to = s_cw.taken_owed ? &s_cw.taken_to : &s_cw.peer;
    if (rb->net.ip && web_addr(to) && (s_cw.has_peer || s_cw.taken_owed)) {
        web_poll(rb, to, bt_audio_le_host() ? &k_ble_ops : NULL);
        return false;
    }
#endif
    Ctx c = { &rb->net, &rb->svc };
    ctrl_wire_poll2(&s_cw, rb->net.ip ? &k_ops : NULL, &c, bt_audio_le_host() ? &k_ble_ops : NULL, NULL);
    return false;
}

// A UDP holder or notice without an address is dropped at once; a BLE holder has its own link.
bool RADIO_HOT_RAM(ctrl_radio_due)(const RadioBoot *rb, uint32_t now) {
    if (s_ble_req) return true;
    if (!rb->net.ip && ((s_cw.has_peer && s_cw.peer.ip) || (s_cw.taken_owed && s_cw.taken_to.ip))) return true;
    if (s_cw.out_wait) return (int32_t)(now - s_cw.wake_at) >= 0;   // BLE output blocked or in flight
    if (!s_cw.has_peer) return s_cw.taken_owed;
    return s_cw.taken_owed || (int32_t)(now - s_cw.wake_at) >= 0 || notify_has_pending_for(NOTIFY_CONSUMER_UDP);
}

const CtrlWire *ctrl_radio_state(void) { return &s_cw; }

#ifdef DSPI_RADIO_BENCH
void ctrl_radio_worst_clear(void) { s_cw.st.worst_us = 0; s_cw.st.worst_id = 0; }
#endif
