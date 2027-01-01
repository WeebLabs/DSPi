/*
 * wireless.c: top level of the radio build variant. Owns the radio instance, steps the
 * boot and service from the Core 0 main loop, and drives the LED through radio GPIO 0.
 * Design: "Wireless (radio) subsystem" in Documentation/current_architecture.md.
 */
#include "wireless.h"
#include "status_led.h"
#include "audio_pipeline.h"
#include "bt_audio.h"
#include "radio/radio_id.h"
#include "radio/radio_pio_bus.h"
#include "radio/radio_port.h"
#include "radio/radio_store.h"
#include "radio/ctrl_radio.h"
#include "radio/net_mdns.h"
#include "radio/net_tcp.h"
#include "radio/radio_ram.h"
#include "config.h"
#include "crc32.h"
#include "flash_write.h"
#include "input_source_names.h"
#include "notify.h"
#include "transient_region.h"
#include "usb_descriptors.h"
#include "vendor/vc_ctrl.h"
#include "vendor/vc_core.h"
#ifdef DSPI_RADIO_BENCH
#include "radio/bt_snoop.h"
#include "radio/cc_probe.h"
#include "usb_health.h"
#endif
#if defined(DSPI_RADIO_AIRPLAY)
#include "airplay.h"
#endif
#if defined(DSPI_RADIO_VBAN)
#include "vban.h"
#endif
#ifdef DSPI_VBAN_PROBE
#include "vban_probe.h"
#endif

#if defined(DSPI_RADIO_AP)
#include "pico/rand.h"
#endif
#include "hardware/adc.h"
#include "hardware/resets.h"
#include "hardware/structs/io_bank0.h"
#include "hardware/structs/pads_bank0.h"
#include "hardware/structs/sio.h"
#include "hardware/timer.h"

#include <stdio.h>
#include <string.h>

#define LED_HALF_PERIOD_US  500000u   // 1 Hz heartbeat once UP
#define LED_FLASH_US        100000u   // bench double blink: USB not mounted or suspended
#define LED_GAP_SHORT_US    150000u
#define LED_GAP_LONG_US     650000u
#define QUIESCE_TIMEOUT_US  1500u     // longest F2 read (2 KB at the 19.2 MHz read clock) is about 860 us
#define STAGE_TIMEOUT_US    10000000u // an uncommitted settings stage is wiped after this
#define SCAN_HOLD_US        10000000u // finished scan results are dropped this long after the scan ends
#define IDLE_HK_US          5000u     // idle radio: housekeeping timers are served this late at most
#define TCP_TICK_LATE_US    10000u    // past this a busy pass serves TCP timers too
#define LED_AFTER_US        40u       // a pass that has run this long leaves a blink for a later one
#define LED_DEFER_MAX_US    100000u   // ...but never for longer than this
#define WEB_PACE_US         10000u    // web files while a phone plays to us: two segments this often, a page in about 3 s; requests: one
#define COEX_RETRY_US       1000000u  // a failed btc_mode write is tried again this much later

// Settings writes waiting for the main loop (wireless_store_take / _write).
enum { OP_COMMIT = 0x01, OP_FORGET = 0x02, OP_FORGET_ALL = 0x04, OP_ENABLE = 0x10,
       OP_AP = 0x20, OP_CTRL = 0x40, OP_AIRPLAY = 0x80, OP_BT = 0x100, OP_BOND = 0x200, OP_FORGET_BT = 0x400 };
#ifdef DSPI_BT_AAC
#define OP_BT_AAC 0x800u
#else
#define OP_BT_AAC 0u
#endif
#if defined(DSPI_RADIO_AIRPLAY)
#define OP_AP_AUTO 0x1000u
#else
#define OP_AP_AUTO 0u
#endif
#if defined(DSPI_RADIO_VBAN)
#define OP_VBAN    0x2000u   // enable and auto switch, s_op_vban
#define OP_VB_NAME 0x4000u
#else
#define OP_VBAN    0u
#define OP_VB_NAME 0u
#endif
#ifdef DSPI_BT_APTX
#define OP_BT_APTX 0x8000u
#else
#define OP_BT_APTX 0u
#endif
// Stage session: settings collected at the transient region head between host SETs.
enum { STAGE_OPEN = 0x01, STAGE_KEY = 0x02, STAGE_COMMITTED = 0x04 };

static RadioBoot s_radio;
const RadioBus *const wireless_bus = &s_radio.bus;   // wireless_tick() reads the wait
static NetMdns   s_mdns;
#if defined(DSPI_RADIO_TCP)
static NetTcp    s_tcp;
static uint32_t  s_tcp_tick;
#define TCP_OPEN()   (s_tcp.state != TCP_CLOSED)
#define TCP_TICK(t)  (s_tcp_tick = (t))
#else
#define TCP_OPEN()   false   // no TCP user built: never open, due or owed
#define TCP_TICK(t)  ((void)0)
#endif
#if defined(DSPI_RADIO_WEB)
static bool      s_web_open;          // a web console connection may exist: its timers and output are asked for
#else
#define s_web_open false
#endif
static bool      s_rx_follow;         // a frame other than running media was handed up last pass: run the full path
uint32_t         wireless_due_us;
#ifdef DSPI_RADIO_BENCH
uint32_t         wireless_passes;
#endif
volatile uint16_t wireless_cpu_q8;
uint32_t         wireless_cpu_win_us;
static uint32_t  s_cpu_us;            // wireless_poll() time in the open window
static bool      s_inited;            // flash writes at boot precede wireless_init()
static bool      s_led_on;
static bool      s_led_pending;       // our gpioout ioctl is in flight
static uint32_t  s_led_next_us;
// Coexistence switch (coex_poll): the btc_mode the radio holds, 1 or 4, and its COEX_* state.
enum { COEX_PENDING = 0x01, COEX_OWED = 0x02, COEX_BACKOFF = 0x04, COEX_PIN = 0x08 };
static uint8_t   s_coex_btc;
static uint8_t   s_coex;
static uint32_t  s_coex_retry_us;
static uint64_t  s_up_since_us;       // 64-bit: radio_boot_uptime_ms() wraps at 71.6 min
static uint32_t  s_poll_worst_us;
static uint16_t  s_ops;               // OP_*
static uint8_t   s_stage;             // STAGE_*
static uint8_t   s_op_enable;
static uint16_t  s_note;              // last NOTIFY_EVT_RADIO sent: state << 8 | reason, plus 1
static uint32_t  s_stage_until;
static bool      s_scan_hold;         // the scan table holds the region (with or without a stage)
static uint32_t  s_scan_until;
static uint8_t   s_op_ctrl;
static uint16_t  s_op_port;
#if defined(DSPI_RADIO_AIRPLAY)
static uint8_t   s_op_airplay;
static bool      s_op_ap_auto;
#endif
#if defined(DSPI_RADIO_VBAN)
static uint8_t   s_op_vban;           // 1 on, 2 auto switch
static uint8_t   s_op_vb_name[16];
#endif
static uint8_t   s_op_bt;
#ifdef DSPI_BT_AAC
static bool      s_op_bt_aac;
#endif
#ifdef DSPI_BT_APTX
static bool      s_op_bt_aptx;
#endif
static uint8_t   s_name_gen;          // device_name_generation() the radio names last followed
#ifdef DSPI_RADIO_BENCH
static bool      s_led_gap_long;      // double blink: the next off period is the long one
static CcProbe   s_cc;                // DIAG.RADIO_COUNTRY readout
#endif

#define STAGE_REC ((RadioStoreRec *)(void *)transient_region.bytes)
#define STAGE_AP  ((RadioApRec *)(void *)(transient_region.bytes + RADIO_AP_OFF))
#define SCAN_SSID (transient_region.bytes + TRANSIENT_RADIO_SCAN_SSID)
#define SCAN_TAB  ((WifiScanEntry *)(void *)(transient_region.bytes + TRANSIENT_RADIO_SCAN_TAB))
_Static_assert(sizeof(RadioStoreRec) + sizeof(RadioApRec) <= TRANSIENT_RADIO_STAGE_BYTES, "the records fit the radio stage");
_Static_assert(TRANSIENT_RADIO_SCAN_TAB - TRANSIENT_RADIO_SCAN_SSID >= 33u &&
               TRANSIENT_RADIO_SCAN_MAX * sizeof(WifiScanEntry) == TRANSIENT_RADIO_BYTES - TRANSIENT_RADIO_SCAN_TAB,
               "scan request and table fit the radio extent");

// mDNS TXT record, public by design: no token, no SSID. Keys: current_architecture.md "Discovery (Phase 5)".
#define MDNS_STR_(x) #x
#define MDNS_STR(x)  MDNS_STR_(x)
#if FW_VERSION_BETA
#define MDNS_BETA "-beta" MDNS_STR(FW_VERSION_BETA)
#else
#define MDNS_BETA ""
#endif
#if PICO_RP2350
#define MDNS_PLAT "rp2350"
#else
#define MDNS_PLAT "rp2040"
#endif
_Static_assert(CTRL_WIRE_VERSION == 1u, "TXT wire= follows CTRL_WIRE_VERSION");
static const char k_mdns_txt[] = "txtvers=1\nwire=1\nvc=" MDNS_STR(VC_PROTOCOL_MAJOR) "\nplat=" MDNS_PLAT
    "\nfw=" MDNS_STR(FW_VERSION_MAJOR) "." MDNS_STR(FW_VERSION_MINOR) "." MDNS_STR(FW_VERSION_PATCH) MDNS_BETA
    "\nsn=";   // net_mdns appends the USB serial string here
_Static_assert(sizeof k_mdns_txt + sizeof usb_descriptor_str_serial - 1u <= 72u,
               "the DSPi TXT shares MDNS_TXT_PAIR_MAX with AirPlay's (airplay.c)");

// Advertise exactly while UDP control is on, on the port it listens on.
static void mdns_config(void) {
    const CtrlWire *w = ctrl_radio_state();
    net_mdns_config(&s_mdns, w->enabled, w->port, time_us_32());
}

// ---- Presence probe ("Radio presence probe" in current_architecture.md) ----
#define PROBE_REG_ON_PIN 23u   // WL_REG_ON on a W board; regulator mode select on a plain Pico
#define PROBE_DATA_PIN   24u   // gSPI data on a W board; VBUS sense on a plain Pico
#define PROBE_CS_PIN     25u   // radio CS on a W board, where only its high level connects the VSYS divider
#define PROBE_SENSE_PIN  29u   // VSYS/3 on a plain Pico; radio clock on a W board
#define PROBE_SAMPLES    8u
#define PROBE_SETTLE_US  1000u
_Static_assert(PROBE_REG_ON_PIN == RADIO_PIN_REG_ON && PROBE_DATA_PIN == RADIO_PIN_DATA &&
               PROBE_CS_PIN == RADIO_PIN_CS && PROBE_SENSE_PIN == RADIO_PIN_CLK, "probe pins are the radio pins");

bool     wireless_absent;
uint16_t wireless_probe_adc[2];
uint8_t  wireless_probe_id;

static uint16_t probe_mean(void) {
    uint32_t sum = 0;
    for (unsigned i = 0; i < PROBE_SAMPLES; i++) sum += adc_read();
    return (uint16_t)(sum / PROBE_SAMPLES);
}

static void id_reg_on(void *c, bool high) { (void)c; gpio_put(PROBE_REG_ON_PIN, high); }
static void id_cs(void *c, bool high) { (void)c; gpio_put(PROBE_CS_PIN, high); }
static void id_clk(void *c, bool high) { (void)c; gpio_put(PROBE_SENSE_PIN, high); }
static void id_data_out(void *c, bool high) {
    (void)c;
    gpio_put(PROBE_DATA_PIN, high);
    gpio_set_dir(PROBE_DATA_PIN, GPIO_OUT);
}
static void id_data_release(void *c) { (void)c; gpio_set_dir(PROBE_DATA_PIN, GPIO_IN); }
static bool id_data_in(void *c) { (void)c; return gpio_get(PROBE_DATA_PIN); }
static void id_wait_us(void *c, uint32_t us) { (void)c; busy_wait_us(us); }
static const RadioIdPins k_id_pins = {
    .reg_on = id_reg_on, .cs = id_cs, .clk = id_clk, .data_out = id_data_out,
    .data_release = id_data_release, .data_in = id_data_in, .wait_us = id_wait_us,
};

// The ADC saw the plain-board divider: ask the radio itself over SIO (the PIO bus is not set up yet).
static bool probe_ask_radio(void) {
    gpio_init(PROBE_REG_ON_PIN);   // output latch 0: low as it turns output, so the radio stays off
    gpio_set_dir(PROBE_REG_ON_PIN, GPIO_OUT);
    gpio_put(PROBE_CS_PIN, 1);
    gpio_init(PROBE_DATA_PIN);
    gpio_set_dir(PROBE_DATA_PIN, GPIO_OUT);
    gpio_set_pulls(PROBE_DATA_PIN, false, true);   // as radio_pio_bus.c op_attach()
    gpio_set_input_hysteresis_enabled(PROBE_DATA_PIN, true);
    gpio_init(PROBE_SENSE_PIN);
    gpio_disable_pulls(PROBE_SENSE_PIN);
    gpio_set_dir(PROBE_SENSE_PIN, GPIO_OUT);
    return radio_id_check(&k_id_pins, NULL);
}

void wireless_probe(void) {
    static const uint8_t pins[4] = { PROBE_REG_ON_PIN, PROBE_DATA_PIN, PROBE_CS_PIN, PROBE_SENSE_PIN };
    const uint32_t bits = (1u << PROBE_REG_ON_PIN) | (1u << PROBE_DATA_PIN) | (1u << PROBE_CS_PIN) |
                          (1u << PROBE_SENSE_PIN);
    uint32_t pad[4], ctrl[4];
    for (unsigned i = 0; i < 4; i++) {
        pad[i] = pads_bank0_hw->io[pins[i]];
        ctrl[i] = io_bank0_hw->io[pins[i]].ctrl;
    }
    uint32_t oe = sio_hw->gpio_oe & bits, out = sio_hw->gpio_out & bits;

    gpio_init(PROBE_CS_PIN);   // output latch 0, so the pin goes low as it turns output
    gpio_set_dir(PROBE_CS_PIN, GPIO_OUT);
    adc_init();
    adc_gpio_init(PROBE_SENSE_PIN);   // input buffer off: no RP2350-E9 latch on the pull-down
    adc_select_input(PROBE_SENSE_PIN - ADC_BASE_PIN);
    gpio_pull_down(PROBE_SENSE_PIN);
    busy_wait_us(PROBE_SETTLE_US);
    wireless_probe_adc[0] = probe_mean();
    gpio_pull_up(PROBE_SENSE_PIN);
    busy_wait_us(PROBE_SETTLE_US);
    wireless_probe_adc[1] = probe_mean();
    wireless_absent = wireless_probe_adc[0] > WIRELESS_PROBE_PLAIN_MIN;
    if (wireless_absent) {
        wireless_probe_id = WIRELESS_PROBE_ID_RAN;
        if (probe_ask_radio()) {
            wireless_probe_id |= WIRELESS_PROBE_ID_ANSWERED;
            wireless_absent = false;
        }
    }

    // Back to the state the runtime left. Function first, so RP2350 pad isolation latches an undriven pin.
    for (unsigned i = 0; i < 4; i++) io_bank0_hw->io[pins[i]].ctrl = ctrl[i];
    sio_hw->gpio_clr = bits & ~out;
    sio_hw->gpio_set = out;
    sio_hw->gpio_oe_clr = bits & ~oe;
    sio_hw->gpio_oe_set = oe;
    for (unsigned i = 0; i < 4; i++) pads_bank0_hw->io[pins[i]] = pad[i];
    reset_unreset_block_num_wait_blocking(RESET_ADC);   // the runtime leaves the ADC out of reset at reset values
    if (wireless_absent) s_radio.error = RADIO_E_NO_RADIO;
}

void wireless_claim_pio(void) { radio_pio_bus_claim_pio(); }
void wireless_claim_dma(void) { radio_pio_bus_claim_dma(); }

#ifdef DSPI_RADIO_BENCH
static BtSnoop s_snoop;
static void snoop_hook(uint8_t dir, uint8_t type, const uint8_t *p, uint16_t n, uint32_t now_us) {
    bt_snoop_add(&s_snoop, dir, type, p, n, now_us);
}
const BtSnoop *wireless_bt_snoop(void) { return &s_snoop; }

static WirelessPollPeaks s_peaks;
const WirelessPollPeaks *wireless_poll_peaks(void) { return &s_peaks; }
void wireless_poll_peaks_clear(void) {
    memset(&s_peaks, 0, sizeof s_peaks);
    wireless_passes = 0;
    ctrl_radio_worst_clear();
}

typedef struct {
    RadioSvcStats st;
    uint8_t phase, join_step, ioctl, led_pending, bt_step;
    uint16_t bt_slices;
} PollSnap;

static RADIO_COLD void poll_snap(PollSnap *p) {
    const RadioBoot *rb = &s_radio;
    uint8_t w = rb->wifi.state;
    p->st = rb->svc.stats;
    p->join_step = rb->wifi.step;
    p->ioctl = rb->svc.ioctl_state;
    p->led_pending = s_led_pending;
    p->bt_slices = rb->bt.slices;
    p->bt_step = rb->bt.step;
    if (wifi_scan_busy(&rb->scan)) p->phase = WPHASE_SCAN;
    else if (rb->bt.state == BT_STATE_BOOTING) p->phase = WPHASE_BT_BRINGUP;
    else if (w == WIFI_ST_JOINED) p->phase = WPHASE_JOINED;
    else if (w == WIFI_ST_JOINING || w == WIFI_ST_RETRY_WAIT) p->phase = WPHASE_CONNECTING;
    else p->phase = WPHASE_WIFI_IDLE;
}

// The snapshot at entry is compared with the state on exit to name the cause of a new worst.
static void poll_peak(const PollSnap *a, uint32_t t0, uint32_t dt) {
    WirelessPollPeaks *k = &s_peaks;
    uint16_t d = (uint16_t)(dt > 0xFFFFu ? 0xFFFFu : dt);
    k->calls[a->phase]++;
    if (d > k->peak_us[a->phase]) k->peak_us[a->phase] = d;
    if (d <= k->worst_us) return;
    const RadioBoot *rb = &s_radio;
    const RadioSvcStats *b = &rb->svc.stats;
    uint8_t f = 0;
    if (b->f2_rx != a->st.f2_rx) f |= WPF_F2_RX;
    if (b->f2_tx != a->st.f2_tx) f |= WPF_F2_TX;
    if (b->events != a->st.events) f |= WPF_EVENT;
    if (b->irq_polls != a->st.irq_polls) f |= WPF_IRQ_POLL;
    if (a->ioctl == RADIO_IOCTL_IDLE && rb->svc.ioctl_state != RADIO_IOCTL_IDLE) f |= WPF_IOCTL_START;
    if (a->ioctl != RADIO_IOCTL_IDLE && rb->svc.ioctl_state == RADIO_IOCTL_IDLE) f |= WPF_IOCTL_END;
    if (!a->led_pending && s_led_pending) f |= WPF_LED;
    if (rb->bt.slices != a->bt_slices) f |= WPF_BT;
    uint32_t used = (uint32_t)rb->pass_us[0] + rb->pass_us[1] + rb->pass_us[2];
    net_big_prof.worst_tag = net_big_prof.tag;
    k->worst_us = d;
    memcpy(k->seg_us, rb->pass_us, sizeof rb->pass_us);
    k->seg_us[3] = (uint16_t)(d > used ? d - used : 0);
    k->worst_at_us = t0;
    k->phase = a->phase;
    k->wifi_state = rb->wifi.state;
    k->join_step0 = a->join_step;
    k->join_step1 = rb->wifi.step;
    k->flags = f;
    k->ioctl0 = a->ioctl;
    k->ioctl1 = rb->svc.ioctl_state;
    k->bt_state = rb->bt.state;
    k->bt_step0 = a->bt_step;
    k->bt_step1 = rb->bt.step;
}
#endif

const RadioStoreRec *wireless_store(void) {
    return radio_store_view(radio_sector_xip(), sizeof(RadioStoreRec));
}

static void stage_load(void) {
    radio_store_load(STAGE_REC, radio_sector_xip(), sizeof(RadioStoreRec));
    radio_ap_load(STAGE_AP, radio_sector_xip());
}

#if defined(DSPI_RADIO_AP)
// ---- The DSPi's own network (current_architecture.md) ----
enum { AP_NAME = 0x01, AP_KEY = 0x02, AP_NEW_KEY = 0x04, AP_AUTO_ON = 0x08, AP_AUTO_OFF = 0x10, AP_THEN_ON = 0x20 };
static RadioApRec s_ap_set;           // name and password on their way to flash
static uint8_t    s_ap_ops;           // AP_*
static uint8_t    s_ap_name[16];      // the name it has by itself: "DSPi-1a2b", as in dspi-1a2b.local
static bool       s_ap_was;           // control follows the session, so it is there when the network is

static const RadioApRec *ap_stored(void) {
    static RadioApRec none;           // stays zero
    const RadioApRec *r = (const RadioApRec *)((const uint8_t *)radio_sector_xip() + RADIO_AP_OFF);
    RadioApRec c;
    radio_ap_load(&c, radio_sector_xip());
    return c.key_len || c.name_len || c.flags ? r : &none;
}

static uint8_t ap_name(const RadioApRec *r, const uint8_t **p) {
    *p = r->name_len ? r->name : s_ap_name;
    return r->name_len ? r->name_len : (uint8_t)strlen((const char *)s_ap_name);
}

static void ap_config(bool changed) {
    const RadioApRec *r = ap_stored();
    if (s_radio.state == RADIO_STATE_UP)   // the radio's address is known from then on
        snprintf((char *)s_ap_name, sizeof s_ap_name, "DSPi-%02x%02x", s_radio.mac[4], s_radio.mac[5]);
    WifiApCfg c = { 0, r->key_len, NULL, r->key };
    c.name_len = ap_name(r, &c.name);
    wifi_ap_config(&s_radio.ap, r->key_len && c.name_len ? &c : NULL, (r->flags & RADIO_AP_AUTO) != 0, changed);
}

static void ap_apply(RadioApRec *n) {   // into the staged record
    if (s_ap_ops & AP_NAME) {
        n->name_len = s_ap_set.name_len;
        memcpy(n->name, s_ap_set.name, sizeof n->name);
    }
    if (s_ap_ops & AP_KEY) {
        n->key_len = s_ap_set.key_len;
        memcpy(n->key, s_ap_set.key, sizeof n->key);
        n->flags |= RADIO_AP_OWN_KEY;
    }
    if (s_ap_ops & AP_AUTO_ON) n->flags |= RADIO_AP_AUTO;
    if (s_ap_ops & AP_AUTO_OFF) n->flags &= (uint8_t)~RADIO_AP_AUTO;
    if ((s_ap_ops & AP_NEW_KEY) || !n->key_len) {
        rng_128_t x;
        get_rand_128(&x);
        radio_ap_random_key(n, (const uint8_t *)&x);
        memset(&x, 0, sizeof x);
    }
}

static void ap_follow(void) {
    if (!s_ap_name[0] && s_radio.state == RADIO_STATE_UP) ap_config(false);
    bool on = s_radio.ap.session;
    if (on == s_ap_was) return;
    s_ap_was = on;
    ctrl_radio_config(wireless_store(), on);
    mdns_config();
}
#define AP_SESSION() s_radio.ap.session
#else
#define AP_SESSION() false
#endif

// The join reads the stored network straight from flash; nothing stored means nothing to join.
static void join_apply(const RadioStoreRec *r, uint32_t now) {
    const WifiCreds *c = r && r->wifi.ssid_len ? &r->wifi : NULL;
    wifi_join_set(&s_radio.wifi, c, r ? r->wifi_enable != 0 : true, now);
}

#ifdef DSPI_RADIO_BENCH
// Bench TCP echo on port 7 (tools/radio/tcp_echo_check.py): proves net_tcp.c on hardware.
#define TCP_ECHO_PORT 7u
static uint8_t s_echo_tx[1024];
static bool echo_accept(void *ctx, uint32_t ip, uint16_t port) { (void)ctx, (void)ip, (void)port; return true; }
static uint16_t echo_recv(void *ctx, NetTcp *t, const uint8_t *d, uint16_t n) { (void)ctx; return net_tcp_write(t, d, n); }
static uint16_t echo_space(void *ctx) { (void)ctx; return net_tcp_tx_free(&s_tcp); }
static void echo_event(void *ctx, NetTcp *t, uint8_t ev, uint8_t why) {
    (void)ctx, (void)why;
    if (ev == TCP_EV_PEER_FIN) net_tcp_close(t);
}
static const NetTcpOps k_echo_ops = { echo_accept, echo_recv, echo_space, echo_event, NULL };
static void tcp_echo_listen(void) {
    net_tcp_listen(&s_tcp, 1, TCP_ECHO_PORT, &k_echo_ops, NULL, s_echo_tx, sizeof s_echo_tx);
}
const NetTcp *wireless_tcp(void) { return &s_tcp; }

// Bench large-frame sink: the stage 2 receive path proven before the AirPlay source owns the arena.
#define BIG_SINK_PORT 9u
static _Alignas(4) uint8_t s_big_buf[1536];
static WirelessBigSink s_big;   // wireless_init() turns it on

typedef uint32_t __attribute__((may_alias)) sink_u32a;

// Sum of the payload as little-endian u32 words from its start, read as aligned words. The last
// aligned word may extend past the payload, never past the lent buffer.
static uint32_t sink_sum(const uint8_t *p, uint16_t n) {
    uint32_t sum = 0, i = 0;
    unsigned k = (uintptr_t)p & 3u;
    if (!k) {
        for (const sink_u32a *w = (const sink_u32a *)(const void *)p; i + 4u <= n; i += 4u) sum += *w++;
    } else {
        const sink_u32a *w = (const sink_u32a *)(const void *)(p - k);
        unsigned sh = 8u * k;
        uint32_t lo = *w++;
        for (; i + 4u <= n; i += 4u) {
            uint32_t hi = *w++;
            sum += (lo >> sh) | (hi << (32u - sh));
            lo = hi;
        }
    }
    for (; i < n; i++) sum += (uint32_t)p[i] << (8u * (i & 3u));
    return sum;
}

bool wireless_big_sink_udp(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u) {
    (void)ctx, (void)n, (void)s;
    WirelessBigSink *k = &s_big;
#ifdef DSPI_VBAN_PROBE
    if (vban_probe_udp(u)) return true;
#endif
    if (u->dport != BIG_SINK_PORT) {
        k->other_port++;
        return false;
    }
    if (k->peer && u->src != k->peer) {
        k->wrong_src++;
        return true;
    }
    const uint8_t *p = u->data;
    uint32_t sum = 0, seq = u->len >= 4 ? net_be32(p) : 0;
    if (net_big_prof.mode & NET_BIG_PROF_SINK_BYTES) {
        for (uint16_t i = 0; i < u->len; i++) sum += (uint32_t)p[i] << (8u * (i & 3u));
    } else {
        sum = sink_sum(p, u->len);
    }
    if (k->dgrams && seq != k->last_seq + 1u) {
        if ((int32_t)(seq - k->last_seq) > 0) k->gaps += seq - k->last_seq - 1u;
        else k->reorder++;
    }
    if (!k->dgrams || (int32_t)(seq - k->last_seq) > 0) k->last_seq = seq;
    k->dgrams++;
    k->bytes += u->len;
    k->sum += sum;
    if (u->len < k->min_len) k->min_len = u->len;
    if (u->len > k->max_len) k->max_len = u->len;
    return true;
}

static void big_sink_poll(void) {
    RadioSvc *s = &s_radio.svc;
    if (s_big.on && s_radio.net.link && !s->big_buf) radio_svc_lend_big(s, s_big_buf, sizeof s_big_buf);
    else if (!s_big.on && s->big_buf == s_big_buf) radio_svc_take_big(s);
}

const WirelessBigSink *wireless_big_sink(void) { return &s_big; }
void wireless_big_sink_config(bool on, uint32_t peer) {
    memset(&s_big, 0, sizeof s_big);
    s_big.on = on;
    s_big.peer = peer;
    s_big.min_len = 0xFFFFu;
}
#endif

// The boot preset's queued input is judged by input_source_selectable(), so the sink enable it
// reads must be set first. Nothing here touches the radio.
void wireless_boot_config(void) {
    const RadioStoreRec *r = wireless_store();
    bt_audio_config(r ? r->bt_cfg : 0);
#if defined(DSPI_RADIO_AIRPLAY)
    airplay_config(r && r->airplay, r && (r->wl_auto & RADIO_WL_AUTO_AIRPLAY));   // before the boot preset asks whether AirPlay is selectable
#endif
#if defined(DSPI_RADIO_VBAN)
    vban_config(r && r->vban, r && (r->wl_auto & RADIO_WL_AUTO_VBAN));
#endif
}

void wireless_init(void) {
    radio_boot_init(&s_radio, &radio_pio_ops, NULL, radio_port_blobs());
#ifdef DSPI_RADIO_BENCH
    s_radio.bt.snoop = snoop_hook;
#endif
    s_inited = true;
#ifdef DSPI_RADIO_BENCH
    usb_health_init();
    wireless_big_sink_config(true, 0);
#endif
    const RadioStoreRec *r = wireless_store();
    join_apply(r, time_us_32());
    ctrl_radio_init(&s_radio);
    ctrl_radio_config(r, false);
#if defined(DSPI_RADIO_AP)
    ap_config(false);
#endif
#ifdef DSPI_VBAN_PROBE
    vban_probe_init(&s_radio.net);
#endif
    net_mdns_init(&s_mdns, &s_radio.net, k_mdns_txt, usb_descriptor_str_serial);
    mdns_config();
#if defined(DSPI_RADIO_TCP)
    net_tcp_init(&s_tcp, &s_radio.net);
#endif
#if defined(DSPI_RADIO_WEB)
    ctrl_radio_web_init(&s_radio);
#endif
#ifdef DSPI_RADIO_BENCH
    tcp_echo_listen();
    s_radio.net.on_big_udp = wireless_big_sink_udp;
#endif
#if defined(DSPI_RADIO_VBAN)
    vban_init(&s_radio.net);   // calls the control and bench hooks it replaces
#endif
#if defined(DSPI_RADIO_AIRPLAY)
    airplay_init(&s_radio, &s_tcp, &s_mdns);   // after the hooks it chains in front of
    airplay_config(r && r->airplay, r && (r->wl_auto & RADIO_WL_AUTO_AIRPLAY));
#endif
    bt_audio_init(&s_radio);
#ifdef DSPI_BT_AAC
    bt_audio_aac_config(!(r && r->bt_aac_off));
#endif
#ifdef DSPI_BT_APTX
    bt_audio_aptx_config(!(r && r->bt_aptx_off));
#endif
    bt_audio_le_config(r && (r->ctrl_enable & RADIO_CTRL_BLE));
    radio_boot_restart(&s_radio, false);   // the sink enable is already set by wireless_boot_config()
}

#ifdef DSPI_RADIO_BENCH
// The tried code holds until the next try or reset; a restart applies it exactly as a boot would.
uint8_t wireless_country_try(uint8_t op, const char cc[2], int32_t rev, const char extra[24]) {
    if (!s_inited) return VC_ERR_UNSUPPORTED;
    if (op == 1) {
        bool fixed = !cc[0] && !cc[1];
        if (!fixed && (cc[0] < '0' || cc[0] > 'Z' || cc[1] < '0' || cc[1] > 'Z')) return VC_ERR_VALUE;
        memcpy(s_radio.country, fixed ? RADIO_WIFI_COUNTRY : cc, 2);
        s_radio.country_rev = fixed ? RADIO_WIFI_COUNTRY_REV : rev;
    } else if (op != 2) {
        return VC_ERR_VALUE;
    }
    cc_probe_arm(&s_cc, extra);
    if (op == 1) wireless_restart(false);
    else wireless_wake();
    return VC_OK;
}

void wireless_country_reply(uint8_t *o) { cc_probe_reply(&s_cc, &s_radio, o); }
#endif

void wireless_restart(bool verify) {
    s_led_pending = false;
    s_led_on = false;
#ifdef DSPI_RADIO_BENCH
    bt_snoop_clear(&s_snoop);
#endif
    net_mdns_radio_reset(&s_mdns);
#if defined(DSPI_RADIO_TCP)
    net_tcp_drop(&s_tcp);
#endif
#if defined(DSPI_RADIO_WEB)
    web_srv_drop(ctrl_radio_web());
#endif
    ctrl_radio_drop_holder(CW_TE_RESTART);
    radio_boot_restart(&s_radio, verify);
    wireless_wake();
}

// One gpioout per change (research_bus.md 1.2); solid and off send none once settled, but the
// deadline advances in every mode because it also paces full passes. Skipped while a bench pause
// run owns the ioctl engine, so its response is never taken here. busy: this pass did other work.
static void led_heartbeat(uint32_t now, bool busy) {
    RadioSvc *s = &s_radio.svc;
    if (s_led_pending) {
        uint16_t len;
        int32_t st;
        if (radio_ioctl_poll(s, &len, &st) != RADIO_PENDING) s_led_pending = false;
        return;
    }
    // The blink waits while credit is down to the control reserve, which the link queries need.
    if ((int32_t)(now - s_led_next_us) < 0) return;
    if (!radio_ioctl_idle(s) || radio_svc_pause_running(s) || !radio_svc_spare_credit(s)) {
        BTP(bt_prof.b[BTP_LED_HELD].calls++;)
        return;
    }
    // A blink waits for a pass with nothing else in it, unless that has not come for LED_DEFER_MAX_US.
    if (busy && now - s_led_next_us < LED_DEFER_MAX_US) {
        BTP(bt_prof.b[BTP_LED_DEFER].calls++;)
        return;
    }
    uint8_t mode = status_led_mode();
    bool want = mode == STATUS_LED_SOLID ? true : mode == STATUS_LED_OFF ? false : !s_led_on;
    if (want != s_led_on) {
        uint32_t v[2] = { 1u << 0, want ? 1u << 0 : 0u };
        if (radio_iovar_set(s, "gpioout", v, sizeof v) >= 0) {
            s_led_on = want;
            s_led_pending = true;
        }
    }
    uint32_t hold = LED_HALF_PERIOD_US;
#ifdef DSPI_RADIO_BENCH
    if (mode == STATUS_LED_BLINK && usb_health_bus_bad()) {
        if (s_led_on) {
            hold = LED_FLASH_US;
        } else {
            hold = s_led_gap_long ? LED_GAP_LONG_US : LED_GAP_SHORT_US;
            s_led_gap_long = !s_led_gap_long;
        }
    }
#endif
    s_led_next_us = now + hold;
}

// The stage and the scan table share the RADIO hold; the last user gives it back.
static void radio_region_release(void) {
    if (!s_stage && !s_scan_hold) transient_region_radio_release();
}

static void stage_drop(void) {
    memset(transient_region.bytes, 0, TRANSIENT_RADIO_STAGE_BYTES);
    s_stage = 0;
    radio_region_release();
}

static void scan_drop(void) {
    wifi_scan_stop(&s_radio.scan);
    if (!s_scan_hold) return;
    s_scan_hold = false;
    radio_region_release();
}

static void store_notify(void) {
    const WifiJoin *w = &s_radio.wifi;
    uint16_t n = (uint16_t)(((w->state << 8) | w->reason) + 1u);
    if (n == s_note) return;
    s_note = n;
    notify_push_radio(0, w->state, w->reason);
}

#if defined(DSPI_RADIO_TCP)
// When net_tcp_poll() next has work; link or address loss drops the connection at once. Flash, so
// the RAM gate asks tcp_due() only while a connection exists.
static RADIO_COLD uint32_t tcp_next(uint32_t now) {
    if (!s_radio.net.ip || !s_radio.net.link) return now;
    return net_tcp_next_us(&s_tcp, now);
}
static RADIO_COLD bool tcp_due(uint32_t now) { return tcp_next(now) == now; }

// TCP timers, window updates and link loss, once due, in a pass with little else in it (or any pass
// once TCP_TICK_LATE_US late). s_tcp_tick is the last pass that found nothing due.
static void tcp_timers(uint32_t t0, bool busy) {
    if (s_tcp.state == TCP_CLOSED || !tcp_due(t0)) {
        s_tcp_tick = t0;
        return;
    }
    if (busy && (int32_t)(t0 - s_tcp_tick) < (int32_t)TCP_TICK_LATE_US) return;
    net_tcp_poll(&s_tcp, &s_radio.net, &s_radio.svc, time_us_32());
}
#else
static inline uint32_t tcp_next(uint32_t now) { return now; }   // only behind TCP_OPEN()
static inline bool tcp_due(uint32_t now) { (void)now; return false; }
#define tcp_timers(t0, busy) ((void)0)
#endif

#if defined(DSPI_RADIO_WEB)
// When the web console's connections next need a pass ("Web console server"); link or address loss ends them at once.
static RADIO_COLD uint32_t web_next(uint32_t now) {
    if (!s_radio.net.ip || !s_radio.net.link) return now;
    return web_srv_next_us(ctrl_radio_web(), now);
}
static RADIO_COLD bool web_due(uint32_t now) { return web_next(now) == now; }
// One control request or one segment. True when it did either, which ends the pass.
static RADIO_COLD bool web_pass(uint32_t t0) {
    // Music first: at full speed a page load takes all the air Bluetooth needs.
    web_srv_pace(ctrl_radio_web(), bt_audio_streaming() ? WEB_PACE_US : 0u);
    bool did = ctrl_radio_web_step(&s_radio, t0) || web_srv_poll(ctrl_radio_web(), &s_radio.svc, t0);
    s_web_open = web_srv_open(ctrl_radio_web());
    return did;
}
#else
static inline uint32_t web_next(uint32_t now) { return now; }   // only behind s_web_open
static inline bool web_due(uint32_t now) { (void)now; return false; }
#endif

#ifdef DSPI_RADIO_BENCH
#define WLC_GET_PM 85u

// DIAG.RADIO_PATH_PROF mode 0x10 reads the radio's power-save mode, then btc_mode (Bluetooth
// coexistence), once; a btc_mode to write goes first. States: 1 asked, 6 writing, 4 and 5 reading.
static void pm_query(void) {
    NetBigProf *b = &net_big_prof;
    RadioSvc *s = &s_radio.svc;
    if (b->pm_state == 1 && !s_led_pending && radio_ioctl_idle(s)) {
        if (b->btc_set >= 0) {
            uint32_t v = (uint32_t)b->btc_set;
            if (radio_iovar_set(s, "btc_mode", &v, 4) == RADIO_OK) {
                b->pm_state = 6;
                s_coex |= COEX_PIN;   // coex_poll() leaves a bench mode alone until the radio restarts
            }
        } else if (radio_ioctl_start(s, WLC_GET_PM, false, NULL, 0, 4) == RADIO_OK) {
            b->pm_state = 4;
        }
        return;
    }
    if (b->pm_state != 4 && b->pm_state != 5 && b->pm_state != 6) return;
    uint16_t n = 0;
    int32_t st = 0;
    int r = radio_ioctl_poll(s, &n, &st);
    if (r == RADIO_PENDING) return;
    if (b->pm_state == 6) {
        b->btc_set = -1;
        b->pm_state = r == RADIO_OK ? 1 : 3;
        if (r != RADIO_OK) b->btc = r;
    } else if (b->pm_state == 4) {
        if (r == RADIO_OK && n >= 4) memcpy(&b->pm, radio_pkt, 4);
        else b->pm = r;
        b->pm_state = r == RADIO_OK && n >= 4 && radio_iovar_get(s, "btc_mode", 4) == RADIO_OK ? 5 : 3;
    } else {
        if (r == RADIO_OK && n >= 4) memcpy(&b->btc, radio_pkt, 4);
        else b->btc = r;
        b->pm_state = r == RADIO_OK && n >= 4 ? 2 : 3;
    }
}

#define PASS_SNAP &snap
typedef PollSnap PassSnap;
static RADIO_COLD void pass_end(uint32_t t0, uint32_t dt, const PollSnap *snap) {
    if (dt > s_poll_worst_us) s_poll_worst_us = dt;
    poll_peak(snap, t0, dt);
}
#else
#define PASS_SNAP NULL
typedef void PassSnap;
static void pass_end(uint32_t t0, uint32_t dt, const void *snap) {
    (void)t0, (void)snap;
    if (dt > s_poll_worst_us) s_poll_worst_us = dt;
}
#endif

// The poll gate ("Wireless poll gate" in current_architecture.md): each *_due() must be true
// whenever its part could act, so a pass that skips housekeeping changes nothing it would have.
static bool RADIO_HOT_RAM(pre_due)(uint32_t t0) {
    const WifiJoin *w = &s_radio.wifi;
    bool scan = wifi_scan_busy(&s_radio.scan);
    return ((s_stage & (STAGE_OPEN | STAGE_COMMITTED)) == STAGE_OPEN && (int32_t)(t0 - s_stage_until) >= 0) ||
           (s_scan_hold && (scan || (int32_t)(t0 - s_scan_until) >= 0)) || w->hold != (s_ops != 0 || scan) ||
           (uint16_t)(((w->state << 8) | w->reason) + 1u) != s_note;
}

// busy: this pass already moved bus data or ran LED_AFTER_US, so a due blink would defer (led_heartbeat()).
// Which tail parts could act: TAIL_* bits, TAIL_ALL for every part, 0 for none.
enum { TAIL_ALL = 0x01, TAIL_CTRL = 0x02, TAIL_AP = 0x04, TAIL_BT = 0x08, TAIL_MDNS = 0x10 };
static uint8_t RADIO_HOT_RAM(tail_due)(uint32_t now, bool busy) {
    const RadioSvc *s = &s_radio.svc;
    int32_t led = (int32_t)(now - s_led_next_us);
    if (s_led_pending || (led >= 0 && (!busy || (uint32_t)led >= LED_DEFER_MAX_US)) || s->ioctl_state != RADIO_IOCTL_IDLE ||
        (s_coex & COEX_OWED))
        return TAIL_ALL;
#ifdef DSPI_RADIO_BENCH
    uint8_t pm = net_big_prof.pm_state;
    if (pm == 1 || pm == 4 || pm == 5 || pm == 6) return TAIL_ALL;
    if ((s_big.on && s_radio.net.link && !s->big_buf) || (!s_big.on && s->big_buf == s_big_buf)) return TAIL_ALL;
#endif
#ifdef DSPI_VBAN_PROBE
    if (vban_probe_knob_due()) return TAIL_ALL;
#endif
#ifdef DSPI_RADIO_BENCH
    if (cc_probe_due(&s_cc)) return TAIL_ALL;
#endif
    return (uint8_t)((ctrl_radio_due(&s_radio, now) ? TAIL_CTRL : 0u) | (bt_audio_poll_due(now) ? TAIL_BT : 0u) |
                     (net_mdns_due(&s_mdns, &s_radio.net, now) ? TAIL_MDNS : 0u));
}

#ifdef DSPI_BT_PROF
// Bench: counts every reason a full pass holds (several can), mirroring tail_due() term by term.
static RADIO_COLD void full_why(uint32_t now, bool hk, bool follow, bool ap, bool busy) {
    const RadioSvc *s = &s_radio.svc;
    BtProfBucket *b = bt_prof.b;
    b[BTP_FULL_HK].calls += hk;
    b[BTP_FULL_FOLLOW].calls += follow;
    b[BTP_FULL_AP].calls += ap;
    int32_t led = (int32_t)(now - s_led_next_us);
    b[BTP_FULL_LED].calls += s_led_pending || (led >= 0 && (!busy || (uint32_t)led >= LED_DEFER_MAX_US));
    b[BTP_LED_PEND].calls += s_led_pending;
    b[BTP_LED_QUIET].calls += led >= 0 && !busy;
    b[BTP_LED_LATE].calls += led >= 0 && (uint32_t)led >= LED_DEFER_MAX_US;
    b[BTP_FULL_IOCTL].calls += s->ioctl_state != RADIO_IOCTL_IDLE;
    b[BTP_FULL_COEX].calls += (s_coex & COEX_OWED) != 0;
#ifdef DSPI_RADIO_BENCH
    uint8_t pm = net_big_prof.pm_state;
    b[BTP_FULL_BENCH].calls += pm == 1 || pm == 4 || pm == 5 || pm == 6 ||
                               (s_big.on && s_radio.net.link && !s->big_buf) || (!s_big.on && s->big_buf == s_big_buf) ||
                               cc_probe_due(&s_cc);
#endif
    b[BTP_FULL_CTRL].calls += ctrl_radio_due(&s_radio, now);
    b[BTP_FULL_MDNS].calls += net_mdns_due(&s_mdns, &s_radio.net, now);
    if (bt_audio_poll_due(now)) {
        b[BTP_FULL_BTA].calls++;
        bt_audio_poll_why(now);
    }
}
#endif

// Returns true when it built a TCP segment, which ends the pass.
static RADIO_COLD bool pre_pass(uint32_t t0) {
    if ((s_stage & (STAGE_OPEN | STAGE_COMMITTED)) == STAGE_OPEN && (int32_t)(t0 - s_stage_until) >= 0)
        stage_drop();
    if (s_scan_hold) {
        if (wifi_scan_busy(&s_radio.scan)) s_scan_until = t0 + SCAN_HOLD_US;
        else if ((int32_t)(t0 - s_scan_until) >= 0) scan_drop();
    }
    s_radio.wifi.hold = s_ops != 0 || wifi_scan_busy(&s_radio.scan);
    store_notify();
#if defined(DSPI_RADIO_TCP)
    if (s_radio.state == RADIO_STATE_UP && s_tcp.state != TCP_CLOSED && net_tcp_owed(&s_tcp)) {
        // A segment built here goes out next pass: building and sending in one pass would add
        // their worst cases (current_architecture.md "TCP (AirPlay stage 1)").
        uint16_t segs = s_tcp.st.segs_out;
        net_tcp_poll(&s_tcp, &s_radio.net, &s_radio.svc, t0);
        if (s_tcp.st.segs_out != segs) return true;
    }
#endif
#if defined(DSPI_RADIO_WEB)
    if (s_radio.state == RADIO_STATE_UP && s_web_open && web_due(t0)) return web_pass(t0);
#endif
    return false;
}

static RADIO_COLD void boot_pass(uint32_t t0) {
    if (radio_boot_poll(&s_radio) != RADIO_STATE_UP) return;
    s_up_since_us = time_us_64();
    s_led_on = true;              // the boot's last gpioout lit it
    s_coex_btc = 1;               // a radio reset is back at the NVRAM btc_mode, any reply and bench pin gone
    s_coex = 0;
    // Solid and off correct it on the next pass instead of after a half period.
    s_led_next_us = status_led_mode() == STATUS_LED_BLINK ? t0 + LED_HALF_PERIOD_US : t0;
}

// When airplay_poll() next has work; never, without AirPlay.
static inline uint32_t ap_next(uint32_t now) {
#if defined(DSPI_RADIO_AIRPLAY)
    return airplay_next_us(now);
#else
    return now + IDLE_HK_US;
#endif
}

// After a full pass: the radio's first timer, or TCP's or AirPlay's when sooner ("Wireless poll deadline").
static inline void next_due(void) {
    uint32_t now = time_us_32(), d = radio_boot_poll_due(&s_radio, now, IDLE_HK_US);
    if (TCP_OPEN()) {
        uint32_t t = tcp_next(now);
        if ((int32_t)(t - d) < 0) d = t;
    }
    if (s_web_open) {
        uint32_t t = web_next(now);
        if ((int32_t)(t - d) < 0) d = t;
    }
    // An AirPlay timer already due is the job's, which pulls the poll in when it finishes.
    uint32_t a = ap_next(now);
    wireless_due_us = (int32_t)(a - now) > 0 && (int32_t)(a - d) < 0 ? a : d;
}

// Served from full passes, which the LED heartbeat brings at least every LED_HALF_PERIOD_US.
static void name_follow(void) {
    uint8_t g = device_name_generation();
    if (g == s_name_gen) return;
    s_name_gen = g;
    bt_audio_rename();
#if defined(DSPI_RADIO_AIRPLAY)
    airplay_rename();
#endif
}

// btc_mode 4 while A2DP streams, else 1 ("Bluetooth coexistence switch" in current_architecture.md).
// Only one ioctl is in flight: this starts on an idle engine and takes back only its own reply.
static RADIO_COLD void coex_poll(uint32_t now) {
    RadioSvc *s = &s_radio.svc;
    if (s_coex & COEX_PENDING) {
        int r = radio_ioctl_poll(s, NULL, NULL);
        if (r == RADIO_PENDING) return;
        if (r == RADIO_OK) {
            s_coex_btc = s_coex_btc == 1u ? 4u : 1u;   // the write sent the other mode
        } else {
            s_coex |= COEX_BACKOFF;
            s_coex_retry_us = now + COEX_RETRY_US;
        }
        s_coex &= (uint8_t)~COEX_PENDING;
    }
    if ((s_coex & COEX_BACKOFF) && (int32_t)(now - s_coex_retry_us) >= 0) s_coex &= (uint8_t)~COEX_BACKOFF;
    uint8_t want = bt_audio_streaming() ? 4u : 1u;
    // Owed keeps tail_due() true, so a write held off by another user's ioctl goes on the next pass.
    s_coex &= (uint8_t)~COEX_OWED;
    if (want == s_coex_btc || (s_coex & (COEX_BACKOFF | COEX_PIN))) return;
    s_coex |= COEX_OWED;
    if (!radio_ioctl_idle(s) || radio_svc_pause_running(s) || !radio_svc_spare_credit(s)) return;
    uint32_t v = want;
    if (radio_iovar_set(s, "btc_mode", &v, 4) == RADIO_OK) s_coex = (uint8_t)((s_coex & ~COEX_OWED) | COEX_PENDING);
}

// what: TAIL_*. The parts not named have nothing to do, and the LED brings TAIL_ALL every LED_HALF_PERIOD_US.
static RADIO_COLD void tail_pass(uint32_t t0, uint32_t xfers, uint8_t what, const PassSnap *snap) {
    bool all = (what & TAIL_ALL) != 0, again = false;
    if (all) {
        led_heartbeat(t0, s_radio.bus.transfers != xfers || time_us_32() - t0 >= LED_AFTER_US);
        coex_poll(t0);
        BTP(btp_mark(BTP_P_LED);)
#ifdef DSPI_RADIO_BENCH
        big_sink_poll();
        pm_query();
        if (s_radio.state == RADIO_STATE_UP && !s_led_pending) cc_probe_poll(&s_cc, &s_radio.svc);
#endif
#ifdef DSPI_VBAN_PROBE
        if (!s_led_pending) vban_probe_knob_poll(&s_radio.svc);
#endif
        BTP(btp_mark(BTP_P_BENCH);)
        name_follow();
#if defined(DSPI_RADIO_AP)
        ap_follow();
#endif
#if defined(DSPI_RADIO_WEB)
        s_web_open = web_srv_open(ctrl_radio_web());   // a frame just taken brings a full pass
#endif
    }
    if (all || (what & TAIL_CTRL)) {
        again = ctrl_radio_poll(&s_radio);
        BTP(btp_mark(BTP_P_CTRL);)
    }
#if defined(DSPI_RADIO_AIRPLAY)
    if (all || (what & TAIL_AP)) {
        airplay_poll();
        BTP(btp_mark(BTP_P_AIRPLAY);)
    }
#endif
#if defined(DSPI_RADIO_VBAN)
    if (all) vban_poll(&s_radio.svc, s_radio.net.link);
#endif
    if (all || (what & TAIL_BT)) {
        bt_audio_poll(s_radio.bus.transfers != xfers || time_us_32() - t0 >= LED_AFTER_US);
        BTP(btp_mark(BTP_P_BTAUDIO);)
    }
    if (all || (what & TAIL_MDNS)) {
        net_mdns_poll(&s_mdns, &s_radio.net, &s_radio.svc, time_us_32(),
                      s_radio.bus.transfers != xfers || time_us_32() - t0 >= LED_AFTER_US);
        BTP(btp_mark(BTP_P_MDNS);)
    }
    if (all) tcp_timers(t0, s_radio.bus.transfers != xfers || time_us_32() - t0 >= LED_AFTER_US);
    else TCP_TICK(t0);   // a due TCP makes the pass TAIL_ALL
    next_due();
    if (again) wireless_due_us = t0;   // a BLE request waits for its own pass
    BTP(btp_mark(BTP_P_TAIL);)
    pass_end(t0, time_us_32() - t0, snap);
}

// Closes the radio share's window; from wireless_tick(), so it runs whether or not anything polls.
RADIO_COLD void wireless_cpu_window(void) {
    uint32_t now = time_us_32();
    uint32_t q8 = (uint32_t)((uint64_t)s_cpu_us * 25600u / (now - wireless_cpu_win_us));
    wireless_cpu_q8 = (uint16_t)(q8 > 25600u ? 25600u : q8);
    s_cpu_us = 0;
    wireless_cpu_win_us = now;
#ifdef DSPI_VBAN_PROBE
    vban_probe_window(wireless_cpu_q8, wireless_passes);
#endif
    cpu0_load_idle_publish();
}

static void poll_body(void);
#ifdef DSPI_BT_PROF
// POLL_IDLE: a call that started no bus transaction, so the cost of polling more often shows.
// POLL_DEC: a call with a decode slice or pull since the last one, to tell XIP eviction from work.
// POLL_TIMER: a call with no lease and the IRQ line low, so woken by wireless_due_us alone.
void RADIO_HOT_RAM(wireless_poll)(void) {
    BtProfBucket *ctl = &bt_prof.b[BTP_CTL];
    bool timer = !s_radio.bus.lease && !gpio_get(RADIO_PIN_DATA);
    uint32_t t = time_us_32(), x = s_radio.bus.transfers, ctl_n = ctl->calls, ctl_us = ctl->us;
    uint32_t dec = bt_prof.b[BTP_AHEAD].calls + bt_prof.b[BTP_PULL].calls;
    bool after_dec = dec != bt_prof.dec_seen;
    bt_prof.dec_seen = dec;
    bt_prof.poll_mark = t;
    bt_prof.light = false;
    poll_body();
    btp_mark(BTP_P_BENCH);   // pass_end()
    uint32_t dt = time_us_32() - t;
    s_cpu_us += dt;          // the meter takes the POLL interval
    btp_add(BTP_POLL, dt);
    if (after_dec) btp_add(BTP_POLL_DEC, dt);
    if (bt_prof.light) btp_add(BTP_POLL_LIGHT, dt);
    if (timer) btp_add(BTP_POLL_TIMER, dt);
    if (s_radio.bus.transfers != x) return;
    btp_add(BTP_POLL_IDLE, dt);
    if (ctl->calls != ctl_n) btp_add(BTP_IDLE_CTL, ctl->us - ctl_us);
}
#else
void RADIO_HOT_RAM(wireless_poll)(void) {
    uint32_t t = time_us_32();
    poll_body();
    s_cpu_us += time_us_32() - t;
}
#endif
static void RADIO_HOT_RAM(poll_body)(void) {
#ifdef DSPI_RADIO_BENCH
    PollSnap snap;
    poll_snap(&snap);   // before t0, so the bench bookkeeping stays out of the measured time
    net_big_prof.tag = 0;
#endif
    uint32_t t0 = time_us_32();
    uint32_t xfers = s_radio.bus.transfers;
    wireless_due_us = t0;   // poll again next pass unless the radio turns out idle
#ifdef DSPI_RADIO_BENCH
    usb_health_poll(t0);
#endif
    BTP(btp_mark(BTP_P_BENCH);)
    bool up = s_radio.state == RADIO_STATE_UP;
    // TCP due: owed output goes out in pre_pass(), timers and link loss in the tail.
    bool hk = !up || pre_due(t0) || (TCP_OPEN() && tcp_due(t0)) || (s_web_open && web_due(t0));
    if (hk && pre_pass(t0)) {
        BTP(btp_mark(BTP_P_PRE);)
        pass_end(t0, time_us_32() - t0, PASS_SNAP);
        return;
    }
    BTP(btp_mark(BTP_P_PRE);)
    if (!up) {
        boot_pass(t0);
        return;
    }
    if (ctrl_radio_ble_step()) {   // alone in its pass; wireless_due_us is still t0, so the rest runs next
        BTP(btp_mark(BTP_P_CTRL);)
        pass_end(t0, time_us_32() - t0, PASS_SNAP);
        return;
    }
    // A frame handed up (media excepted) gets the full path in the next pass, never stacked on its delivery.
    bool follow = s_rx_follow;
    s_rx_follow = radio_boot_up_pass(&s_radio, hk || follow);
    uint32_t now = time_us_32(), ap = ap_next(now);
    bool busy = s_radio.bus.transfers != xfers || now - t0 >= LED_AFTER_US;
    uint8_t what = hk || follow ? TAIL_ALL : tail_due(now, busy);
    if ((int32_t)(ap - now) <= 0) what |= TAIL_AP;
    if (what) {
        BTP(full_why(now, hk, follow, (int32_t)(ap - now) <= 0, busy);)
        tail_pass(t0, xfers, what, PASS_SNAP);
        if (s_rx_follow) wireless_due_us = t0;
        return;
    }
    // Light pass: tcp_timers() with nothing due, and the next deadline. TCP's timers are 250 ms and
    // up, so a light pass leaves them to the IDLE_HK_US backstop.
    TCP_TICK(t0);
    uint32_t d = radio_boot_poll_due(&s_radio, now, IDLE_HK_US);
    wireless_due_us = s_rx_follow ? t0 : (int32_t)(ap - d) < 0 ? ap : d;
    BTP(bt_prof.light = true; btp_mark(BTP_P_TAIL);)
    pass_end(t0, time_us_32() - t0, PASS_SNAP);
}

void wireless_flash_quiesce(void) {
    if (s_inited) radio_svc_quiesce(&s_radio.svc, QUIESCE_TIMEOUT_US);
}
void wireless_flash_resume(void) {
    if (s_inited) radio_svc_resume(&s_radio.svc);
}

// ---- Wi-Fi settings: host SETs stage, the main loop writes (main.c LP_FLASH_SETS) ----

// Opens or refreshes the stage. A new stage starts from the stored record.
static VcResult stage_open(void) {
    if (!s_inited) return VC_ERR_UNSUPPORTED;
    if (s_stage & STAGE_COMMITTED) return VC_ERR_BUSY;
    if (!(s_stage & STAGE_OPEN)) {
        // Queued writes go first, so they never land on top of half-entered settings.
        if (s_ops || (!s_scan_hold && !transient_region_radio_acquire())) return VC_ERR_BUSY;
        stage_load();
        s_stage = STAGE_OPEN;
    }
    s_stage_until = time_us_32() + STAGE_TIMEOUT_US;
    return VC_OK;
}

uint8_t wireless_wifi_ssid_set(const uint8_t *p, uint8_t n) {
    if (n == 0 || n > WIFI_SSID_MAX) return VC_ERR_LENGTH;
    VcResult r = stage_open();
    if (r != VC_OK) return r;
    WifiCreds *c = &STAGE_REC->wifi;
    memset(c->ssid, 0, sizeof c->ssid);
    memcpy(c->ssid, p, n);
    c->ssid_len = n;
    return VC_OK;
}

uint8_t wireless_wifi_key_set(uint8_t half, const uint8_t *p, uint8_t n) {
    VcResult r = stage_open();
    if (r != VC_OK) return r;
    if (!radio_store_key_part(STAGE_REC, half, p, n)) return VC_ERR_VALUE;
    s_stage |= STAGE_KEY;
    return VC_OK;
}

uint8_t wireless_wifi_commit(uint8_t security) {
    if (!(s_stage & STAGE_OPEN) || (s_stage & STAGE_COMMITTED)) return VC_ERR_STATE;
    if (radio_store_finish(STAGE_REC, security, (s_stage & STAGE_KEY) != 0) != WIFI_R_NONE) {
        stage_drop();
        return VC_ERR_VALUE;
    }
    s_stage |= STAGE_COMMITTED;
    s_ops |= OP_COMMIT;
    return VC_OK;
}

static uint8_t queue_op(uint16_t op) {
    if (!s_inited) return VC_ERR_UNSUPPORTED;
    s_ops |= op;
    return VC_OK;
}

uint8_t wireless_wifi_forget(uint8_t scope) {
    if (scope > 2) return VC_ERR_VALUE;
    if (scope == 2) {
        if (!s_inited) return VC_ERR_UNSUPPORTED;
        const RadioStoreRec *r = wireless_store();
        if (!(s_ops & OP_BOND) && !(r && radio_store_bond_count(r))) return VC_OK;   // nothing to forget: no write
        s_ops &= (uint16_t)~OP_BOND;
        return queue_op(OP_FORGET_BT);
    }
    // Forgetting everything supersedes the settings queued before it.
    if (scope == 1 && s_inited)
        s_ops &= (uint16_t)~(OP_AP | OP_ENABLE | OP_CTRL | OP_AIRPLAY | OP_BT | OP_BOND | OP_FORGET_BT | OP_BT_AAC |
                             OP_AP_AUTO | OP_VBAN | OP_VB_NAME | OP_BT_APTX);
    return queue_op(scope == 1 ? OP_FORGET_ALL : OP_FORGET);
}

uint8_t wireless_wifi_enable_set(bool on) {
    s_op_enable = on;
    return queue_op(OP_ENABLE);
}

uint16_t wireless_wifi_enable_pending(void) { return (uint16_t)((s_ops & OP_ENABLE) ? 0x100u | s_op_enable : 0u); }

bool wireless_store_write_pending(void) { return s_ops != 0; }
uint8_t wireless_stage_flags(void) { return s_stage; }

static bool is_wireless(uint8_t src) {
    return src == INPUT_SOURCE_BLUETOOTH || src == INPUT_SOURCE_AIRPLAY || src == INPUT_SOURCE_VBAN;
}

bool wireless_store_take(void) {
    if (s_ops & OP_FORGET_ALL) {   // switches every wireless source off, so the input leaves them first
        const bool on = is_wireless(active_input_source);
        const uint8_t to = on ? (uint8_t)INPUT_SOURCE_USB : active_input_source;
        if (input_source_change_pending ? is_wireless(pending_input_source) : on) input_source_queue(to, INPUT_REQ_HAND);
        if (on) return false;
    }
    if (s_ops & OP_COMMIT) {
        scan_drop();   // the flash owner takes the whole region
        return transient_region_radio_to_flash();
    }
    if (s_stage) return false;   // the open stage holds the region; its commit or timeout frees it
    if (!transient_region_flash_acquire()) return false;
    stage_load();
    return true;
}

// A random static address (Core Vol 6 Part B 1.3.2.1): top two bits set, the rest neither all 0 nor all 1.
static RADIO_COLD void ble_addr_make(uint8_t a[6]) {
    uint64_t t = time_us_64();
    uint32_t x = crc32_update(0, usb_descriptor_str_serial, 16);
    x = crc32_update(x, &t, sizeof t);
    uint32_t y = crc32_update(~x, s_radio.mac, 6);
    memcpy(a, &x, 4);
    memcpy(a + 4, &y, 2);
    a[5] |= 0xC0u;
    if ((a[0] & a[1] & a[2] & a[3] & a[4] & (a[5] | 0xC0u)) == 0xFFu || !(a[0] | a[1] | a[2] | a[3] | a[4] | (a[5] & 0x3Fu)))
        a[0] ^= 0x5Au;
}

void wireless_store_write(void) {
    RadioStoreRec *n = STAGE_REC;
    uint16_t ops = s_ops;
    if (ops & OP_FORGET_ALL) {
        radio_store_forget(n, true);
        memset(STAGE_AP, 0, sizeof *STAGE_AP);
    }
    if (ops & OP_FORGET) radio_store_forget(n, false);
    if (ops & OP_ENABLE) n->wifi_enable = s_op_enable;
    if (ops & OP_CTRL) {
        n->ctrl_enable = s_op_ctrl;
        n->ctrl_port = s_op_port;
    }
#if defined(DSPI_RADIO_AIRPLAY)
    if (ops & OP_AIRPLAY) n->airplay = s_op_airplay;
    if (ops & OP_AP_AUTO)
        n->wl_auto = (uint8_t)((n->wl_auto & ~RADIO_WL_AUTO_AIRPLAY) | (s_op_ap_auto ? RADIO_WL_AUTO_AIRPLAY : 0u));
#endif
#if defined(DSPI_RADIO_VBAN)
    if (ops & OP_VBAN) {
        n->vban = s_op_vban & 1u;
        n->wl_auto = (uint8_t)((n->wl_auto & ~RADIO_WL_AUTO_VBAN) | ((s_op_vban & 2u) ? RADIO_WL_AUTO_VBAN : 0u));
    }
    if (ops & OP_VB_NAME) memcpy(n->vban_name, s_op_vb_name, sizeof n->vban_name);
#endif
    if (ops & OP_BT) n->bt_cfg = s_op_bt;
#ifdef DSPI_BT_AAC
    if (ops & OP_BT_AAC) n->bt_aac_off = s_op_bt_aac ? 0u : 1u;
#endif
#ifdef DSPI_BT_APTX
    if (ops & OP_BT_APTX) n->bt_aptx_off = s_op_bt_aptx ? 0u : 1u;
#endif
    // A bond queued before the write, even one paired after the forget, goes with the rest.
    if (ops & OP_FORGET_BT) radio_store_forget_bonds(n);
    else if (ops & OP_BOND) bt_audio_bond_apply(n);
    static const uint8_t zero6[6];
    if ((n->ctrl_enable & RADIO_CTRL_BLE) && !memcmp(n->ble_addr, zero6, 6)) ble_addr_make(n->ble_addr);   // kept from then on
    radio_store_seal(n);
#if defined(DSPI_RADIO_AP)
    if (ops & OP_AP) ap_apply(STAGE_AP);
    const RadioApRec *ap_old = ap_stored();
    bool ap_changed = memcmp(ap_old->name, STAGE_AP->name, sizeof ap_old->name) != 0 ||
                      memcmp(ap_old->key, STAGE_AP->key, sizeof ap_old->key) != 0;
#endif
    radio_ap_seal(STAGE_AP);
    const RadioStoreRec *o = wireless_store();
    bool join_changed = !o || memcmp(&o->wifi, &n->wifi, sizeof n->wifi) != 0 || o->wifi_enable != n->wifi_enable;
    bool token_changed = !o || memcmp(o->token, n->token, sizeof n->token) != 0;
    int err = radio_sector_program(sizeof *n + sizeof *STAGE_AP);
    memset(transient_region.bytes, 0, TRANSIENT_RADIO_STAGE_BYTES);
    s_stage = 0;
    s_ops = 0;
    transient_region_flash_release();
    uint32_t now = time_us_32();
    const RadioStoreRec *r = wireless_store();
    if (err) printf("radio: settings write failed\n");
#if defined(DSPI_RADIO_AP)
    ap_config(ap_changed);
    if ((ops & OP_AP) && (s_ap_ops & AP_THEN_ON) && !err) wifi_ap_ask(&s_radio.ap, true, s_radio.net.sec);
    memset(&s_ap_set, 0, sizeof s_ap_set);
    if (ops & (OP_AP | OP_FORGET_ALL)) s_ap_ops = 0;
#endif
    ctrl_radio_config(r, AP_SESSION());
    if (token_changed) ctrl_radio_drop_holder(CW_TE_TOKEN);
    mdns_config();
#if defined(DSPI_RADIO_AIRPLAY)
    airplay_config(r && r->airplay, r && (r->wl_auto & RADIO_WL_AUTO_AIRPLAY));
#endif
#if defined(DSPI_RADIO_VBAN)
    vban_config(r && r->vban, r && (r->wl_auto & RADIO_WL_AUTO_VBAN));
#endif
    if (ops & OP_FORGET_BT) bt_audio_unpair();
#ifdef DSPI_BT_AAC
    bt_audio_aac_config(!(r && r->bt_aac_off));
#endif
#ifdef DSPI_BT_APTX
    bt_audio_aptx_config(!(r && r->bt_aptx_off));
#endif
    bt_audio_le_config(r && (r->ctrl_enable & RADIO_CTRL_BLE));
    bt_audio_config(r ? r->bt_cfg : 0);
    if (join_changed || err) join_apply(r, now);
    s_radio.wifi.hold = false;
    wireless_wake();
}

// action 1 starts a scan (SSID optional, for a hidden network), 0 drops the results.
uint8_t wireless_wifi_scan(uint8_t action, const uint8_t *ssid, uint8_t n) {
    if (!s_inited) return VC_ERR_UNSUPPORTED;
    if (action == 0 && n == 0) {
        scan_drop();
        return VC_OK;
    }
    if (action != 1 || n > WIFI_SSID_MAX) return VC_ERR_VALUE;
    if (s_radio.state != RADIO_STATE_UP) return VC_ERR_STATE;
    // Queued settings writes need the region the table would hold.
    if (wifi_scan_busy(&s_radio.scan) || s_ops || (s_stage & STAGE_COMMITTED)) return VC_ERR_BUSY;
    if (!s_scan_hold && !s_stage && !transient_region_radio_acquire()) return VC_ERR_BUSY;
    s_scan_hold = true;
    SCAN_SSID[0] = n;
    memcpy(SCAN_SSID + 1, ssid, n);
    wifi_scan_start(&s_radio.scan, SCAN_TAB, TRANSIENT_RADIO_SCAN_MAX, SCAN_SSID);
    s_scan_until = time_us_32() + SCAN_HOLD_US;
    wireless_wake();
    return VC_OK;
}

const WifiScanEntry *wireless_scan_table(void) { return s_scan_hold ? SCAN_TAB : NULL; }

const RadioBoot *wireless_radio(void) { return &s_radio; }

uint32_t wireless_radio_uptime_ms(void) {
    if (s_radio.state != RADIO_STATE_UP) return 0;
    uint64_t ms = (time_us_64() - s_up_since_us) / 1000u;
    return ms > 0xFFFFFFFFu ? 0xFFFFFFFFu : (uint32_t)ms;
}
const NetMdns *wireless_mdns(void) { return &s_mdns; }
bool wireless_led_on(void) { return s_radio.state == RADIO_STATE_UP && s_led_on; }
uint32_t wireless_poll_worst_us(void) { return s_poll_worst_us; }

uint8_t wireless_ctrl_config_set(uint8_t bits, uint16_t port) {
    if (bits & (uint16_t)~(RADIO_CTRL_UDP | RADIO_CTRL_BLE | RADIO_CTRL_OPEN)) return VC_ERR_VALUE;
    if (port && port < 1024u) return VC_ERR_VALUE;
    s_op_ctrl = bits;
    s_op_port = port;
    return queue_op(OP_CTRL);
}

// The token rides the settings stage, so it is written with the commit path and wiped after.
uint8_t wireless_ctrl_token_set(const uint8_t tok[8]) {
    if (s_stage & STAGE_OPEN) return VC_ERR_BUSY;   // never mixed into half-entered credentials
    VcResult r = stage_open();
    if (r != VC_OK) return r;
    memcpy(STAGE_REC->token, tok, sizeof STAGE_REC->token);
    s_stage |= STAGE_COMMITTED;
    s_ops |= OP_COMMIT;
    return VC_OK;
}

uint16_t wireless_ctrl_pending(void) { return (uint16_t)((s_ops & OP_CTRL) ? 0x100u | s_op_ctrl : 0u); }

#if defined(DSPI_RADIO_AIRPLAY)
uint8_t wireless_airplay_set(bool on) {
    s_op_airplay = on;
    return queue_op(OP_AIRPLAY);
}

uint16_t wireless_airplay_pending(void) { return (uint16_t)((s_ops & OP_AIRPLAY) ? 0x100u | s_op_airplay : 0u); }

uint8_t wireless_ap_auto_set(bool on) {
    s_op_ap_auto = on;
    return queue_op(OP_AP_AUTO);
}

uint16_t wireless_ap_auto_pending(void) { return (uint16_t)((s_ops & OP_AP_AUTO) ? 0x100u | s_op_ap_auto : 0u); }
#endif

#if defined(DSPI_RADIO_VBAN)
uint8_t wireless_vban_set(bool on, bool auto_sw) {
    s_op_vban = (uint8_t)((on ? 1u : 0u) | (auto_sw ? 2u : 0u));
    return queue_op(OP_VBAN);
}

uint16_t wireless_vban_pending(void) { return (uint16_t)((s_ops & OP_VBAN) ? 0x100u | s_op_vban : 0u); }

uint8_t wireless_vban_name_set(const uint8_t *p, uint8_t n) {
    if (!n || n > sizeof s_op_vb_name) return VC_ERR_VALUE;
    memset(s_op_vb_name, 0, sizeof s_op_vb_name);
    for (uint8_t i = 0; i < n && p[i]; i++) s_op_vb_name[i] = p[i];   // nothing past a NUL
    return queue_op(OP_VB_NAME);
}

const uint8_t *wireless_vban_name_pending(void) { return (s_ops & OP_VB_NAME) ? s_op_vb_name : NULL; }
#endif

#if defined(DSPI_RADIO_AP)
// what: 0 the name, 1 the password; one 0 byte is the DSPi's own name, or a new random password.
uint8_t wireless_ap_set(uint8_t what, const uint8_t *p, uint8_t n) {
    if (what == 0) {
        if (!radio_ap_name(&s_ap_set, p, n)) return VC_ERR_VALUE;
        s_ap_ops |= AP_NAME;
    } else if (n == 1 && !p[0]) {
        s_ap_ops = (uint8_t)((s_ap_ops & ~AP_KEY) | AP_NEW_KEY);
    } else {
        if (!radio_ap_key(&s_ap_set, p, n)) return VC_ERR_VALUE;
        s_ap_ops = (uint8_t)((s_ap_ops & ~AP_NEW_KEY) | AP_KEY);
    }
    return queue_op(OP_AP);
}

// op: 0 off, 1 on, 2 no automatic start, 3 automatic start. The first use makes the password, which needs a write.
uint8_t wireless_ap_mode(uint8_t op) {
    if (op > 3) return VC_ERR_VALUE;
    if (!s_inited) return VC_ERR_UNSUPPORTED;
    if (op == 0) {
        s_ap_ops &= (uint8_t)~AP_THEN_ON;
        wifi_ap_ask(&s_radio.ap, false, s_radio.net.sec);
        return VC_OK;
    }
    if (op == 1) {
        if (!(s_ops & (OP_AP | OP_FORGET_ALL)) && wifi_ap_ask(&s_radio.ap, true, s_radio.net.sec)) return VC_OK;
        s_ap_ops |= AP_THEN_ON;
    } else {
        s_ap_ops = (uint8_t)((s_ap_ops & ~(AP_AUTO_ON | AP_AUTO_OFF)) | (op == 3 ? AP_AUTO_ON : AP_AUTO_OFF));
    }
    return queue_op(OP_AP);
}

// GET bytes: pages/radio.def AP_CONFIG. air: asked over Wi-Fi or Bluetooth.
void wireless_ap_config_get(uint8_t *o, bool air) {
    const RadioApRec *r = ap_stored();
    const uint8_t *name;
    uint8_t n = ap_name(r, &name);
    bool hide = air && (r->flags & RADIO_AP_OWN_KEY);
    o[0] = (uint8_t)((r->key_len ? 1u : 0u) | ((r->flags & RADIO_AP_AUTO) ? 2u : 0u) |
                     ((r->flags & RADIO_AP_OWN_KEY) ? 4u : 0u) | (hide ? 8u : 0u) | ((s_ops & OP_AP) ? 16u : 0u) |
                     (r->name_len ? 32u : 0u));
    o[1] = n;
    o[2] = hide ? 0u : r->key_len;
    memcpy(o + 4, name, n);
    if (!hide) memcpy(o + 36, r->key, r->key_len);
}
#endif

void wireless_big_return(const uint8_t *buf) {
    if (s_inited && s_radio.svc.big_buf == buf) radio_svc_take_big(&s_radio.svc);
}

uint8_t wireless_bt_set(uint8_t cfg) {
    if (cfg & (uint8_t)~BT_CFG_MASK) return VC_ERR_VALUE;
    s_op_bt = cfg;
    return queue_op(OP_BT);
}

uint16_t wireless_bt_pending(void) {
    return (uint16_t)(((s_ops & OP_BT) ? 0x100u | s_op_bt : 0u) | ((s_ops & OP_BOND) ? 0x200u : 0u));
}

#ifdef DSPI_BT_AAC
uint8_t wireless_bt_aac_set(bool on) {
    s_op_bt_aac = on;
    return queue_op(OP_BT_AAC);
}

uint16_t wireless_bt_aac_pending(void) { return (uint16_t)((s_ops & OP_BT_AAC) ? 0x100u | s_op_bt_aac : 0u); }
#endif

#ifdef DSPI_BT_APTX
uint8_t wireless_bt_aptx_set(bool on) {
    s_op_bt_aptx = on;
    return queue_op(OP_BT_APTX);
}

uint16_t wireless_bt_aptx_pending(void) { return (uint16_t)((s_ops & OP_BT_APTX) ? 0x100u | s_op_bt_aptx : 0u); }
#endif

// A bond from pairing: bt_audio.c keeps it in its lease until the write takes it.
uint8_t wireless_bt_bond_queue(void) { return queue_op(OP_BOND); }

#ifdef DSPI_RADIO_BENCH
uint8_t wireless_ctrl_enable_set(uint8_t bits) {
    const RadioStoreRec *r = wireless_store();
    return wireless_ctrl_config_set(bits, r ? r->ctrl_port : 0);
}

void wireless_net_force(uint8_t what) { dhcp_force(&s_radio.net, what); }

int wireless_pause_start(uint8_t fn, uint16_t hold_ms) {
    if (s_radio.state != RADIO_STATE_UP || s_led_pending) return RADIO_ERR_BUSY;
    wireless_wake();
    return radio_svc_pause_start(&s_radio.svc, fn, hold_ms);
}
#endif
