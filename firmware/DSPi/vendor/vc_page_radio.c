/*
 * vc_page_radio.c: RADIO page (0x0D), built only with DSPI_RADIO. Layouts: pages/radio.def.
 */
#include "vc_core.h"
#include "wireless.h"
#include "notify.h"
#include "radio/ctrl_radio.h"
#include "radio/net_mdns.h"
#include "bt_audio.h"
#include "audio_input.h"
#if defined(DSPI_RADIO_AIRPLAY)
#include "airplay.h"
_Static_assert(AIRPLAY_STATUS_LEN == 156u, "RADIO.AIRPLAY_STATUS length");
#endif
#if defined(DSPI_RADIO_VBAN)
#include "vban.h"
_Static_assert(VBAN_STATUS_LEN == 134u && VBAN_NAME_LEN == 34u, "RADIO.VBAN_STATUS and VBAN_NAME lengths");
#endif
#include "hardware/timer.h"

// No radio fitted (wireless_probe()): every SET refuses before it reaches state wireless_init() never
// set up, and GETs that would read through its pointers reply with zeros.
#define RADIO_SET_NEEDS_RADIO() do { if (!wireless_present()) return VC_ERR_UNSUPPORTED; } while (0)

static VcResult radio_status_get(VcCtx *c) {
    const RadioBoot *rb = wireless_radio();
    vc_out_u8(c, 0, rb->state);
    vc_out_u8(c, 1, rb->error);
    vc_out_u8(c, 2, rb->error_step);
    vc_out_u8(c, 3, rb->step);
    vc_out_u32(c, 4, rb->boot_ms);
    vc_out_u16(c, 8, (uint16_t)rb->chip_id);
    vc_out_u8(c, 10, (uint8_t)((rb->chip_id >> 16) & 0xFu));
    uint8_t flags = wireless_led_on() ? 2u : 0u;
#ifdef DSPI_RADIO_BENCH
    flags |= 1u;
#endif
    vc_out_u8(c, 11, flags);
    memcpy(c->out + 12, rb->mac, 6);
    vc_out_u16(c, 18, rb->boots);
    vc_out_u16(c, 20, rb->ups);
    vc_out_u16(c, 22, rb->error_detail);
    vc_out_u32(c, 24, (uint32_t)rb->ioctl_status);
    vc_out_u32(c, 28, wireless_radio_uptime_ms());
    return VC_OK;
}

// Layout: pages/radio.def; method and rule: current_architecture.md "Radio presence probe".
static VcResult radio_presence_get(VcCtx *c) {
    vc_out_u8(c, 0, wireless_absent ? 1u : 0u);
    vc_out_u8(c, 1, wireless_probe_id);
    vc_out_u16(c, 2, wireless_probe_adc[0]);
    vc_out_u16(c, 4, wireless_probe_adc[1]);
    vc_out_u16(c, 6, WIRELESS_PROBE_PLAIN_MIN);
    return VC_OK;
}

static VcResult radio_fw_version_get(VcCtx *c) {
    const RadioBoot *rb = wireless_radio();
    memcpy(c->out, rb->ver, RADIO_VER_LEN);
    c->out[RADIO_VER_LEN - 1] = 0;
    return VC_OK;
}

static VcResult radio_bus_stats_get(VcCtx *c) {
    const RadioBoot *rb = wireless_radio();
    const RadioSvcStats *s = &rb->svc.stats;
    const uint32_t v[13] = {
        rb->bus.transfers, s->f2_rx, s->f2_tx, rb->bus.status_errors, s->credit_stalls,
        wireless_poll_worst_us(), rb->worst_step_us, s->rx_discards, s->ioctl_timeouts,
        rb->boot_ms_worst, rb->boot_ms_best, s->events, s->frame_errors,
    };
    memcpy(c->out, v, sizeof v);
    return VC_OK;
}

static VcResult radio_bt_status_get(VcCtx *c) {
    const BtCtl *bt = &wireless_radio()->bt;
    const BtInfo *in = &bt->hci.info;
    vc_out_u8(c, 0, bt->state);
    vc_out_u8(c, 1, bt->error);
    vc_out_u8(c, 2, bt->error_step);
    vc_out_u8(c, 3, bt->step);
    for (int i = 0; i < 6; i++) c->out[4 + i] = in->bd_addr[5 - i];
    vc_out_u8(c, 10, in->hci_ver);
    vc_out_u8(c, 11, in->lmp_ver);
    const uint16_t a[6] = { in->hci_rev, in->manufacturer, in->lmp_subver, in->acl_len, in->acl_num,
                            in->le_len };
    memcpy(c->out + 12, a, sizeof a);
    vc_out_u8(c, 24, in->le_num);
    vc_out_u8(c, 25, in->sco_len);
    vc_out_u16(c, 26, in->sco_num);
    memcpy(c->out + 28, in->features, 8);
    memcpy(c->out + 36, in->le_features, 8);
#ifdef DSPI_RADIO_BENCH
    vc_out_u16(c, 44, bt->patch_ms);
    vc_out_u16(c, 46, bt->start_ms);
    vc_out_u32(c, 48, bt->total_ms);
#endif
    const uint16_t b[6] = { bt->hci.hw_errors, bt->ring.faults, bt->boots, bt->readies, bt->error_detail,
                            bt->hci.opcode };
    memcpy(c->out + 52, b, sizeof b);
    vc_out_u32(c, 64, bt->hci.events);
    vc_out_u32(c, 68, bt->hci.cmds);
    vc_out_u32(c, 72, bt->ring.base);
    vc_out_u16(c, 78, bt->ring.drops);
#ifdef DSPI_RADIO_BENCH
    vc_out_u16(c, 76, bt->start_ms_worst);
    vc_out_u32(c, 80, bt->worst_us);
    const uint16_t t[3] = { bt->fw_ready_ms, bt->hci_ms, bt->irq_wakes };
    memcpy(c->out + 84, t, sizeof t);
#endif
    vc_out_u16(c, 90, bt->bus_errors);
    return VC_OK;
}

static VcResult radio_wifi_ssid_get(VcCtx *c) {
    const RadioStoreRec *r = wireless_store();
    if (r && r->wifi.ssid_len <= WIFI_SSID_MAX) {
        vc_out_u8(c, 0, r->wifi.ssid_len);
        memcpy(c->out + 1, r->wifi.ssid, r->wifi.ssid_len);
    }
    return VC_OK;
}

static VcResult radio_wifi_ssid_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    return (VcResult)wireless_wifi_ssid_set(c->in, (uint8_t)c->in_len);
}

static VcResult radio_wifi_key_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    if (c->addr > 1) return VC_ERR_ADDRESS;
    return (VcResult)wireless_wifi_key_set((uint8_t)c->addr, c->in, (uint8_t)c->in_len);
}

static VcResult radio_wifi_country_get(VcCtx *c) {
    const RadioBoot *rb = wireless_radio();
    memcpy(c->out, rb->country, 2);
    memcpy(c->out + 2, rb->country_eff, 2);
    vc_out_u8(c, 4, (uint8_t)((rb->country_flags & RADIO_COUNTRY_FALLBACK) | (wireless_store_write_pending() ? 2u : 0u)));
    return VC_OK;
}

static VcResult radio_wifi_commit_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    return (VcResult)wireless_wifi_commit(c->in[0]);
}

static VcResult radio_wifi_forget_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    return (VcResult)wireless_wifi_forget(c->in[0]);   // scope above 2: VC_ERR_VALUE
}

static VcResult radio_wifi_status_get(VcCtx *c) {
    const RadioBoot *rb = wireless_radio();
    const WifiJoin *w = &rb->wifi;
    const RadioStoreRec *r = wireless_store();
    uint32_t now = time_us_32();
    uint8_t flags = (r && r->wifi.ssid_len ? 1u : 0u) | (w->enabled ? 2u : 0u) |
                    (wireless_store_write_pending() ? 4u : 0u) | (wireless_stage_flags() ? 8u : 0u) |
                    (r && r->wifi.key_kind != WIFI_KEY_NONE ? 0x10u : 0u) | (w->hold ? 0x20u : 0u);
    vc_out_u8(c, 0, w->state);
    vc_out_u8(c, 1, w->reason);
    vc_out_u8(c, 2, r ? r->wifi.security : 0);
    vc_out_u8(c, 3, flags);
    vc_out_u8(c, 4, (uint8_t)w->rssi);
    vc_out_u8(c, 5, w->channel);
    memcpy(c->out + 6, w->bssid, 6);
    vc_out_u16(c, 12, w->attempts);
    vc_out_u16(c, 14, w->joins);
    vc_out_u16(c, 16, w->losses);
    vc_out_u8(c, 18, w->auth_fails);
    vc_out_u8(c, 19, w->step);
    vc_out_u32(c, 20, w->join_ms);
    vc_out_u32(c, 24, (uint32_t)w->last_status);
    vc_out_u32(c, 28, (now - w->state_us) / 1000u);
    int32_t left = (int32_t)(w->t_us - now);
    vc_out_u32(c, 32, w->state == WIFI_ST_RETRY_WAIT && left > 0 ? (uint32_t)left / 1000u : 0);
    vc_out_u8(c, 36, w->ev_type);
    vc_out_u8(c, 37, w->ev_status);
    vc_out_u16(c, 38, w->ev_reason);
    return VC_OK;
}

static VcResult radio_wifi_enable_get(VcCtx *c) {
    const RadioStoreRec *r = wireless_store();
    vc_out_u8(c, 0, r ? r->wifi_enable : 1);
    return VC_OK;
}

static VcResult radio_wifi_enable_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    if (c->in[0] > 1) return VC_ERR_VALUE;
    return (VcResult)wireless_wifi_enable_set(c->in[0] != 0);
}

static VcResult radio_wifi_scan_get(VcCtx *c) {
    const WifiScan *s = &wireless_radio()->scan;
    const WifiScanEntry *t = wireless_scan_table();
    uint32_t ms = s->state == WIFI_SCAN_RUNNING ? (time_us_32() - s->t0_us) / 1000u : s->ms;
    vc_out_u8(c, 0, s->state);
    vc_out_u8(c, 1, t ? s->n : 0);
    vc_out_u8(c, 2, s->cap);
    vc_out_u8(c, 3, (uint8_t)((t ? 1u : 0u) | (t && s->ssid && s->ssid[0] ? 2u : 0u)));
    vc_out_u16(c, 4, s->heard);
    vc_out_u16(c, 6, s->dropped);
    vc_out_u32(c, 8, ms);
    vc_out_u32(c, 12, (uint32_t)s->status);
    return VC_OK;
}

static VcResult radio_wifi_scan_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    return (VcResult)wireless_wifi_scan(c->in[0], c->in + 1, (uint8_t)(c->in_len - 1));
}

// wValue: first entry. Up to 5 entries per reply, after a 4-byte header.
static VcResult radio_wifi_scan_results_get(VcCtx *c) {
    const WifiScan *s = &wireless_radio()->scan;
    const WifiScanEntry *t = wireless_scan_table();
    uint8_t total = t ? s->n : 0;
    uint8_t first = c->addr < total ? (uint8_t)c->addr : total;
    uint8_t n = (uint8_t)(total - first < 5 ? total - first : 5);
    vc_out_u8(c, 0, total);
    vc_out_u8(c, 1, first);
    vc_out_u8(c, 2, n);
    vc_out_u8(c, 3, (uint8_t)sizeof(WifiScanEntry));
    if (n) memcpy(c->out + 4, t + first, (size_t)n * sizeof(WifiScanEntry));
    c->out_len = (uint16_t)(4u + n * sizeof(WifiScanEntry));
    return VC_OK;
}

static VcResult radio_net_status_get(VcCtx *c) {
    const RadioBoot *rb = wireless_radio();
    const NetIf *n = &rb->net;
    const NetDhcp *d = &n->dhcp;
    uint32_t now = time_us_32();
    bool lease = d->state >= DHCP_PROBING && d->state <= DHCP_REBINDING;
    vc_out_u8(c, 0, d->state);
    vc_out_u8(c, 1, (uint8_t)((n->link ? 1u : 0u) | (n->ip ? 2u : 0u)));
    vc_out_u8(c, 2, d->naks);
    vc_out_u8(c, 3, d->conflicts);
    const uint32_t a[4] = { n->ip ? n->ip : d->addr, d->mask, d->router, d->server };
    for (int i = 0; i < 4; i++) net_put32(c->out + 4 + 4 * i, a[i]);
    uint32_t left = 0, t1 = 0;
    if (lease && d->expire == 0xFFFFFFFFu) left = t1 = 0xFFFFFFFFu;
    else if (lease) {
        left = (int32_t)(d->expire - n->sec) > 0 ? d->expire - n->sec : 0;
        t1 = (int32_t)(d->t1 - n->sec) > 0 ? d->t1 - n->sec : 0;
    }
    vc_out_u32(c, 20, left);
    vc_out_u32(c, 24, t1);
    const uint32_t st[5] = { n->st.frames_in, n->st.dropped, n->st.oversize, n->st.arp_replies, n->st.echoes };
    memcpy(c->out + 28, st, sizeof st);
    vc_out_u16(c, 48, d->leases);
    vc_out_u16(c, 50, d->renewals);
    memcpy(c->out + 52, d->server_mac, 6);
    vc_out_u8(c, 58, d->tries);
    vc_out_u32(c, 60, rb->svc.stats.eth_drops);
    // Bound and announced, the next step is renewal, carried in seconds above.
    bool timed = d->state != DHCP_OFF && (d->state != DHCP_BOUND || d->step < DHCP_ANNOUNCES);
    int32_t next = (int32_t)(d->t_us - now);
    vc_out_u32(c, 64, timed && next > 0 ? (uint32_t)next / 1000u : 0);
    return VC_OK;
}

static VcResult radio_mdns_status_get(VcCtx *c) {
    const NetMdns *m = wireless_mdns();
    const NetIf *n = &wireless_radio()->net;
    vc_out_u8(c, 0, m->state);
    vc_out_u8(c, 1, (uint8_t)((m->want ? 1u : 0u) | (n->mc_on ? 2u : 0u) | ((m->mc & 0x04u) ? 4u : 0u) |
                              (n->ip ? 8u : 0u)));
    vc_out_u8(c, 2, m->suffix);
    vc_out_u8(c, 3, m->igmp);
    memset(c->out + 4, 0, MDNS_LABEL_MAX);
    net_mdns_label(m, n->mac, (char *)c->out + 4);
    vc_out_u16(c, 20, m->port);
    vc_out_u8(c, 22, (uint8_t)(m->pend & 0x7Fu));   // host and _dspi records only, as before AirPlay
    vc_out_u8(c, 23, (uint8_t)(m->lg_ans & 0x7Fu));
    net_put32(c->out + 24, m->state >= MDNS_PROBE ? m->ip : 0);
    int32_t next = (int32_t)(m->due - time_us_32());
    bool timed = m->state == MDNS_PROBE || m->state == MDNS_ANNOUNCE || m->pend;
    vc_out_u32(c, 28, timed && next > 0 ? (uint32_t)next / 1000u : 0);
    _Static_assert(sizeof(MdnsStats) == 24, "MDNS_STATUS carries 12 counters");
    memcpy(c->out + 32, &m->st, sizeof m->st);
    return VC_OK;
}

static VcResult radio_ctrl_config_get(VcCtx *c) {
    const RadioStoreRec *r = wireless_store();
    const CtrlWire *w = ctrl_radio_state();
    uint16_t q = wireless_ctrl_pending();
    vc_out_u8(c, 0, r ? r->ctrl_enable : 0);
    vc_out_u8(c, 1, (uint8_t)((w->token ? 1u : 0u) | (q ? 2u : 0u) | (w->enabled ? 4u : 0u) |
                              ((w->enabled || w->ble_on) && w->open ? 8u : 0u) | (w->ble_on ? 16u : 0u)));
    vc_out_u16(c, 2, r ? r->ctrl_port : 0);
    vc_out_u16(c, 4, w->port);
    vc_out_u8(c, 6, (uint8_t)q);
    return VC_OK;
}

static VcResult radio_ctrl_config_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    if (c->in[1]) return VC_ERR_VALUE;
    return (VcResult)wireless_ctrl_config_set(c->in[0], vc_in_u16(c, 2));
}

static VcResult radio_ctrl_token_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    return (VcResult)wireless_ctrl_token_set(c->in);
}

static VcResult radio_ctrl_status_get(VcCtx *c) {
    const CtrlWire *w = ctrl_radio_state();
    uint32_t left = w->has_peer ? (w->peer_until - time_us_32()) / 1000u : 0;
    vc_out_u8(c, 0, (uint8_t)((w->enabled ? 1u : 0u) | (w->token ? 2u : 0u) | (w->has_peer ? 4u : 0u) |
                              (wireless_radio()->net.ip ? 8u : 0u)));
    vc_out_u8(c, 1, CTRL_WIRE_VERSION);
    vc_out_u16(c, 2, w->port);
    if (w->has_peer) {
        uint32_t ip;
        uint16_t port;
        ctrl_radio_peer(&ip, &port);
        net_put32(c->out + 4, ip);
        vc_out_u16(c, 8, port);
        vc_out_u16(c, 10, (uint16_t)(left > 0xFFFFu ? 0xFFFFu : left));
    }
    _Static_assert(sizeof(CtrlWireStats) == 26, "CTRL_STATUS carries 13 counters");
    memcpy(c->out + 12, &w->st, sizeof w->st);
    vc_out_u16(c, 38, (uint16_t)notify_consumer_drops[NOTIFY_CONSUMER_UDP]);
    return VC_OK;
}

// Who holds UDP control. Layout: pages/radio.def; meaning: current_architecture.md "One network controller".
static VcResult radio_ctrl_holder_get(VcCtx *c) {
    const CtrlWire *w = ctrl_radio_state();
    uint8_t any = 0;
    for (unsigned i = 0; i < CTRL_WIRE_ID_LEN; i++) any |= w->holder_id[i];
    vc_out_u8(c, 0, (uint8_t)((w->has_peer ? 1u : 0u) | ((w->enabled || w->ble_on) && w->open ? 2u : 0u) |
                              (w->has_peer && !any ? 4u : 0u) | (w->taken_owed ? 8u : 0u) |
                              (w->has_peer && ctrl_wire_addr_ble(&w->peer) ? 16u : 0u)));
    if (w->has_peer) {
        int32_t left = (int32_t)(w->peer_until - time_us_32());
        vc_out_u16(c, 2, (uint16_t)(left > 0 ? ((uint32_t)left / 1000u > 0xFFFFu ? 0xFFFFu : (uint32_t)left / 1000u) : 0u));
        uint32_t ip;
        uint16_t port;
        ctrl_radio_peer(&ip, &port);
        net_put32(c->out + 4, ip);
        vc_out_u16(c, 8, port);
        memcpy(c->out + 10, w->holder_id, CTRL_WIRE_ID_LEN);
        memcpy(c->out + 18, w->holder_name, CTRL_WIRE_NAME_LEN);
    }
    _Static_assert(sizeof(CtrlHolderStats) == 14, "CTRL_HOLDER carries 7 counters");
    memcpy(c->out + 42, &w->hst, sizeof w->hst);
    return VC_OK;
}

// Pushes go to the holder's socket or link, so only the holder may subscribe; reads are open to any transport.
static VcResult radio_telemetry_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    if (!ctrl_source_wireless(c->src)) return VC_ERR_BLOCKED;
    return ctrl_radio_telem_set(c->in, c->in_len);
}

static VcResult radio_telemetry_get(VcCtx *c) {
    _Static_assert(CTRL_WIRE_TELEM_GET_LEN == 24u, "RADIO.TELEMETRY GET length is in pages/radio.def");
    ctrl_radio_telem_get(c->out);
    return VC_OK;
}

// BLE control link. Layout: pages/radio.def; meaning: current_architecture.md "BLE control transport (Phase 8)".
static VcResult radio_ble_status_get(VcCtx *c) {
    _Static_assert(BT_BLE_STATUS_LEN == 52u, "RADIO.BLE_STATUS length is in pages/radio.def");
    if (!wireless_present()) return VC_OK;   // bt_audio_init() never ran
    bt_audio_ble_status(c->out);
    const CtrlWire *w = ctrl_radio_state();
    if (w->ble_on) c->out[0] |= 1u;
    if (w->has_peer && ctrl_wire_addr_ble(&w->peer)) c->out[0] |= 64u;
    return VC_OK;
}

#if defined(DSPI_RADIO_AIRPLAY)
// As Bluetooth's: the input leaves AirPlay before the receiver goes off.
static bool ap_input_now(void) {
#ifdef DSPI_AIRPLAY_INPUT
    return active_input_source == INPUT_SOURCE_AIRPLAY ||
           (input_source_change_pending && pending_input_source == INPUT_SOURCE_AIRPLAY);
#else
    return false;
#endif
}

static VcResult radio_airplay_status_get(VcCtx *c) {
    if (!wireless_present()) return VC_OK;   // airplay_init() never ran
    airplay_status(c->out);
    return VC_OK;
}

static VcResult radio_airplay_stream_get(VcCtx *c) {
    if (c->addr > 1) return VC_ERR_ADDRESS;
    airplay_stream(c->out, (uint8_t)c->addr);
    return VC_OK;
}

static VcResult radio_airplay_stream_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    uint8_t f = c->in[0];
    uint16_t ms = c->in_len >= 3 ? (uint16_t)(c->in[1] | c->in[2] << 8) : 0u;
    if (f & ~3u || ((f & 2u) && (c->in_len < 3 || (ms && (ms < 20u || ms > 2000u))))) return VC_ERR_VALUE;
    airplay_stream_clear((f & 2u) != 0, ms);
    return VC_OK;
}
#endif

static VcResult radio_restart_set(VcCtx *c) {
    (void)c;
    RADIO_SET_NEEDS_RADIO();
    wireless_restart(false);
    return VC_OK;
}

static VcResult radio_bt_audio_status_get(VcCtx *c) {
#ifndef DSPI_RADIO_BENCH
    if (!wireless_present()) return VC_OK;   // bt_audio_init() never ran
#endif   // bench: bt_audio_status() copes, and reports the injector's playout
    bt_audio_status(c->out);
    return VC_OK;
}

static VcResult bt_cfg_set(uint8_t v) {
    if (v & (uint8_t)~BT_CFG_MASK) return VC_ERR_VALUE;
    // The input must leave Bluetooth before the sink goes off (the playout would lose its host).
    if (!(v & BT_CFG_ON) && (active_input_source == INPUT_SOURCE_BLUETOOTH ||
                             (input_source_change_pending && pending_input_source == INPUT_SOURCE_BLUETOOTH)))
        return VC_ERR_STATE;
    return (VcResult)wireless_bt_set(v);
}

// Wireless audio sources, one row each over the stored bt_cfg, airplay and wl_auto bytes.
// Layout: pages/radio.def; design: wireless_sources_spec.md section 4.
enum { WL_SRC_BT = 0, WL_SRC_AIRPLAY, WL_SRC_VBAN, WL_SRC_N };
enum { WL_F_ON = 0x01, WL_F_DISC = 0x02, WL_F_CONN = 0x04, WL_F_AUTO = 0x08 };
enum { WL_C_BUILT = 0x01, WL_C_AUTO = 0x02, WL_C_SCAN = 0x04, WL_C_INPUT = 0x08 };
_Static_assert(WL_F_ON == BT_CFG_ON && WL_F_DISC == BT_CFG_DISCOVERABLE && WL_F_CONN == BT_CFG_CONNECTABLE &&
               WL_F_AUTO == BT_CFG_AUTO_SWITCH, "the Bluetooth row is bt_cfg");

static void wl_row(VcCtx *c, uint8_t src, uint8_t eff, uint8_t stored, uint8_t caps, uint8_t live) {
    vc_out_u8(c, 4u + 4u * src, eff);
    vc_out_u8(c, 5u + 4u * src, stored);
    vc_out_u8(c, 6u + 4u * src, caps);
    vc_out_u8(c, 7u + 4u * src, live);
}

static VcResult radio_wl_sources_get(VcCtx *c) {
    const RadioStoreRec *r = wireless_store();
    bool radio = wireless_present();
    vc_out_u8(c, 0, WL_SRC_N);
    vc_out_u8(c, 1, 4);
    vc_out_u8(c, 2, wireless_store_write_pending() ? 1u : 0u);
    uint16_t q = wireless_bt_pending();
    uint8_t queued = (q & 0x100u) ? 1u << WL_SRC_BT : 0u;
    uint8_t bt = r ? r->bt_cfg : 0u;
    wl_row(c, WL_SRC_BT, (q & 0x100u) ? (uint8_t)q : bt, bt, WL_C_BUILT | WL_C_AUTO | WL_C_SCAN | WL_C_INPUT,
           radio ? bt_audio_wl_live() : 0u);
#if defined(DSPI_RADIO_AIRPLAY)
    uint16_t qe = wireless_airplay_pending(), qa = wireless_ap_auto_pending();
    uint8_t on = r && r->airplay ? WL_F_ON : 0u, au = r && (r->wl_auto & RADIO_WL_AUTO_AIRPLAY) ? WL_F_AUTO : 0u;
    uint8_t eff = (uint8_t)((qe ? ((qe & 1u) ? WL_F_ON : 0u) : on) | (qa ? ((qa & 1u) ? WL_F_AUTO : 0u) : au));
    if (qe | qa) queued |= 1u << WL_SRC_AIRPLAY;
#ifdef DSPI_AIRPLAY_INPUT
    uint8_t caps = WL_C_BUILT | WL_C_AUTO | WL_C_INPUT;
#else
    uint8_t caps = WL_C_BUILT | WL_C_AUTO;
#endif
    wl_row(c, WL_SRC_AIRPLAY, eff, (uint8_t)(on | au), caps, radio ? airplay_wl_live() : 0u);
#endif
#if defined(DSPI_RADIO_VBAN)
    uint16_t qv = wireless_vban_pending();
    uint8_t von = r && r->vban ? WL_F_ON : 0u, vau = r && (r->wl_auto & RADIO_WL_AUTO_VBAN) ? WL_F_AUTO : 0u;
    uint8_t veff = qv ? (uint8_t)(((qv & 1u) ? WL_F_ON : 0u) | ((qv & 2u) ? WL_F_AUTO : 0u)) : (uint8_t)(von | vau);
    if (qv) queued |= 1u << WL_SRC_VBAN;
    wl_row(c, WL_SRC_VBAN, veff, (uint8_t)(von | vau), WL_C_BUILT | WL_C_AUTO | WL_C_INPUT, radio ? vban_wl_live() : 0u);
#endif
    vc_out_u8(c, 3, queued);
    return VC_OK;
}

static VcResult radio_wl_sources_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    uint8_t src = c->in[0], v = c->in[1];
    if (src >= WL_SRC_N) return VC_ERR_VALUE;
    if (src == WL_SRC_BT) return bt_cfg_set(v);
#if defined(DSPI_RADIO_AIRPLAY)
    if (src == WL_SRC_AIRPLAY) {
        if (v & (uint8_t)~(WL_F_ON | WL_F_AUTO)) return VC_ERR_VALUE;
        if (!(v & WL_F_ON) && ap_input_now()) return VC_ERR_STATE;
        VcResult e = (VcResult)wireless_airplay_set((v & WL_F_ON) != 0);
        return e != VC_OK ? e : (VcResult)wireless_ap_auto_set((v & WL_F_AUTO) != 0);
    }
#endif
#if defined(DSPI_RADIO_VBAN)
    if (src == WL_SRC_VBAN) {
        if (v & (uint8_t)~(WL_F_ON | WL_F_AUTO)) return VC_ERR_VALUE;
        if (!(v & WL_F_ON) && (active_input_source == INPUT_SOURCE_VBAN ||
                               (input_source_change_pending && pending_input_source == INPUT_SOURCE_VBAN)))
            return VC_ERR_STATE;
        return (VcResult)wireless_vban_set((v & WL_F_ON) != 0, (v & WL_F_AUTO) != 0);
    }
#endif
    return VC_ERR_UNSUPPORTED;   // not built in this image
}

#if defined(DSPI_RADIO_VBAN)
static VcResult radio_vban_status_get(VcCtx *c) {
    if (!wireless_present()) return VC_OK;   // vban_init() never ran
    vban_status(c->out);
    return VC_OK;
}

static VcResult radio_vban_status_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    if (c->in[0] != 1u) return VC_ERR_VALUE;
    vban_status_clear();
    return VC_OK;
}

static VcResult radio_vban_name_get(VcCtx *c) {
    const RadioStoreRec *r = wireless_store();
    const uint8_t *q = wireless_vban_name_pending();
    vc_out_u8(c, 0, q ? 1u : 0u);
    if (r) memcpy(c->out + 18, r->vban_name, 16);
    if (q) memcpy(c->out + 2, q, 16);
    else if (r) memcpy(c->out + 2, r->vban_name, 16);
    return VC_OK;
}

static VcResult radio_vban_name_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    return (VcResult)wireless_vban_name_set(c->in, c->in_len);
}
#endif

static VcResult radio_bt_remote_get(VcCtx *c) {
    if (!wireless_present()) return VC_OK;
    bt_audio_remote_status(c->out);
    return VC_OK;
}

static VcResult radio_bt_now_playing_get(VcCtx *c) {
    if (!wireless_present()) return VC_OK;
    bt_audio_now_playing(c->out);
    return VC_OK;
}

#ifdef DSPI_BT_AAC
static VcResult radio_bt_aac_status_get(VcCtx *c) {
    if (!wireless_present()) return VC_OK;
    bt_audio_aac_status(c->out);
    return VC_OK;
}

static VcResult radio_bt_aac_config_get(VcCtx *c) {
    const RadioStoreRec *r = wireless_store();
    uint16_t q = wireless_bt_aac_pending();
    vc_out_u8(c, 0, r && r->bt_aac_off ? 0u : 1u);
    vc_out_u8(c, 1, q ? 1u : 0u);
    vc_out_u8(c, 2, (uint8_t)q);
    return VC_OK;
}

static VcResult radio_bt_aac_config_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    if (c->in[0] > 1) return VC_ERR_VALUE;
    return (VcResult)wireless_bt_aac_set(c->in[0] != 0);
}
#endif

#ifdef DSPI_BT_APTX
static VcResult radio_bt_aptx_status_get(VcCtx *c) {
    if (!wireless_present()) return VC_OK;
    bt_audio_aptx_status(c->out);
    return VC_OK;
}

static VcResult radio_bt_aptx_config_get(VcCtx *c) {
    const RadioStoreRec *r = wireless_store();
    uint16_t q = wireless_bt_aptx_pending();
    vc_out_u8(c, 0, r && r->bt_aptx_off ? 0u : 1u);
    vc_out_u8(c, 1, q ? 1u : 0u);
    vc_out_u8(c, 2, (uint8_t)q);
    return VC_OK;
}

static VcResult radio_bt_aptx_config_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    if (c->in[0] > 1) return VC_ERR_VALUE;
    return (VcResult)wireless_bt_aptx_set(c->in[0] != 0);
}
#endif

static VcResult radio_bt_remote_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    if (c->in[0] == 0 || c->in[0] > 6) return VC_ERR_VALUE;
    int r = bt_audio_remote(c->in[0]);
    return r > 0 ? VC_OK : r == 0 ? VC_ERR_BUSY : VC_ERR_STATE;
}

#if defined(DSPI_RADIO_AP)
static VcResult radio_ap_config_get(VcCtx *c) {
    if (c->addr) return VC_ERR_ADDRESS;
    wireless_ap_config_get(c->out, ctrl_source_wireless(c->src));
    return VC_OK;
}

static VcResult radio_ap_config_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    if (c->addr > 1) return VC_ERR_ADDRESS;
    return (VcResult)wireless_ap_set((uint8_t)c->addr, c->in, (uint8_t)c->in_len);
}

static VcResult radio_ap_mode_get(VcCtx *c) {
    const RadioBoot *rb = wireless_radio();
    const WifiAp *a = &rb->ap;
    vc_out_u8(c, 0, a->state);
    vc_out_u8(c, 1, (uint8_t)((a->session ? 1u : 0u) | (a->by_itself ? 2u : 0u) | (a->fault ? 4u : 0u) | (a->ask ? 8u : 0u)));
    vc_out_u8(c, 2, a->clients);
    vc_out_u8(c, 3, a->channel);
    net_put32(c->out + 4, DHCPS_IP);
    vc_out_u16(c, 8, a->starts);
    vc_out_u16(c, 10, rb->dhcps.acks);
    vc_out_u32(c, 12, (uint32_t)a->last_status);
    vc_out_u32(c, 16, rb->net.sec - a->since_s);
    vc_out_u8(c, 20, (uint8_t)dhcps_leases(&rb->dhcps, rb->net.sec));
    return VC_OK;
}

static VcResult radio_ap_mode_set(VcCtx *c) {
    RADIO_SET_NEEDS_RADIO();
    return (VcResult)wireless_ap_mode(c->in[0]);
}
#endif

#define VC_PAGE_DEF "pages/radio.def"
#include "vc_page_table.inc"
