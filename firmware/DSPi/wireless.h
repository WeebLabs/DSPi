/*
 * wireless.h: top level of the radio build variant (DSPI_RADIO). Main loop only.
 * Design: "Wireless (radio) subsystem" in Documentation/current_architecture.md.
 */
#ifndef WIRELESS_H
#define WIRELESS_H

#include <stdbool.h>
#include <stdint.h>
#include "hardware/gpio.h"
#include "hardware/timer.h"
#include "radio/radio_boot.h"
#include "radio/radio_port.h"
#include "radio/radio_store.h"
#include "radio/bt_prof.h"

// Radio presence ("Radio presence probe" in current_architecture.md). wireless_probe() runs first in
// main() and sets wireless_absent only when the ADC sees a plain Pico and the radio does not answer.
void wireless_probe(void);
extern bool wireless_absent;
static inline bool wireless_present(void) { return !wireless_absent; }
// Probe ADC means in counts: [0] GPIO 29 pulled down, [1] pulled up (RADIO.PRESENCE).
extern uint16_t wireless_probe_adc[2];
#define WIRELESS_PROBE_PLAIN_MIN 310u   // 0.25 V at the 3.3 V reference: above this the divider is there
// ID check (radio/radio_id.c), run only when the ADC saw the divider: a radio that answers overrules it.
extern uint8_t wireless_probe_id;
#define WIRELESS_PROBE_ID_RAN       0x01u
#define WIRELESS_PROBE_ID_ANSWERED  0x02u

void wireless_claim_pio(void);       // first in core0_init(): before any PIO1 program loads
void wireless_claim_dma(void);       // right after usb_sound_card_init()
void wireless_boot_config(void);     // before preset_boot_load(): which wireless inputs are selectable
void wireless_init(void);            // end of core0_init(): starts the stepped boot
void wireless_poll(void);            // through wireless_tick() only

// Next time wireless_poll() must run even with the radio IRQ line low (set by the poll itself).
extern uint32_t wireless_due_us;
extern const RadioBus *const wireless_bus;
// Polls at the next pass, for a change made outside wireless_poll() that an idle radio would
// otherwise see only at its next timer (up to 5 ms out).
static inline void wireless_wake(void) { wireless_due_us = time_us_32(); }
bool wireless_coex_settled(void);    // the radio holds the btc_mode it should: see wl_share_btc_mode()
// Polls no later than t, for a timer moved earlier outside wireless_poll().
static inline void wireless_due_by(uint32_t t) {
    if ((int32_t)(t - wireless_due_us) < 0) wireless_due_us = t;
}
#ifdef DSPI_RADIO_BENCH
extern uint32_t wireless_passes;     // main-loop passes, for DIAG.RADIO_POLL_PEAKS
#endif

// Radio share of core 0: wireless_poll() time over the last 1 s window, Q8 percent (25600 = 100 %),
// added into cpu0_load. The window closes in wireless_tick(), so it reaches 0 when nothing polls.
extern volatile uint16_t wireless_cpu_q8;
extern uint32_t wireless_cpu_win_us;   // start of the open window
void wireless_cpu_window(void);

// Once per main-loop pass. Inline so an idle radio costs a few instructions in main()'s own
// cache lines, not a call into flash-resident code that evicts the loop's XIP lines.
static inline void wireless_tick(void) {
#ifdef DSPI_RADIO_BENCH
    wireless_passes++;
#endif
    BTP(bt_prof.passes++;)
    uint32_t now = time_us_32();
    // The data pin is the radio's IRQ line while no transfer runs; idle means none does. No poll can act
    // before a payload read left running ends (RadioBus.wait_us), and the pin carries its data.
    const RadioBus *b = wireless_bus;
    if (b->wait_us ? (uint16_t)(now - b->wait_t0) >= b->wait_us
                   : (int32_t)(now - wireless_due_us) >= 0 || gpio_get(RADIO_PIN_DATA))
        wireless_poll();
    if (now - wireless_cpu_win_us >= 1000000u) wireless_cpu_window();
}

// flash_write_begin() and flash_write_end() call these around every erase and program.
void wireless_flash_quiesce(void);
void wireless_flash_resume(void);

void wireless_restart(bool verify);
const RadioBoot *wireless_radio(void);
uint32_t wireless_radio_uptime_ms(void);   // since the radio last came UP, 0 while not UP
const struct NetMdns *wireless_mdns(void);   // discovery state (radio/net_mdns.h)
bool wireless_led_on(void);
uint32_t wireless_poll_worst_us(void);   // worst wireless_poll() while UP

// Wi-Fi settings, from vc_page_radio.c. Each returns a VcResult. SSID and key go to a stage
// in the transient region; commit queues the write. The key is never readable back.
uint8_t wireless_wifi_ssid_set(const uint8_t *p, uint8_t n);
uint8_t wireless_wifi_key_set(uint8_t half, const uint8_t *p, uint8_t n);
uint8_t wireless_wifi_commit(uint8_t security);
uint8_t wireless_wifi_forget(uint8_t scope);   // 0 the network, 1 every radio setting, 2 the Bluetooth bonds
uint8_t wireless_wifi_enable_set(bool on);
uint16_t wireless_wifi_enable_pending(void);   // 0x100 | enable while that write is queued
const RadioStoreRec *wireless_store(void);
// The large-frame buffer back from the radio service if buf is the one lent; nothing writes it after.
void wireless_big_return(const uint8_t *buf);
// RADIO.WL_SOURCES Bluetooth row: queue a bt_cfg write (BT_CFG_* bits); pending: 0x100 | queued value, plus
// 0x200 while a bond from pairing waits for its write.
uint8_t wireless_bt_set(uint8_t cfg);
uint16_t wireless_bt_pending(void);
#ifdef DSPI_BT_AAC
uint8_t wireless_bt_aac_set(bool on);       // queues the stored AAC endpoint enable (VcResult)
uint16_t wireless_bt_aac_pending(void);     // 0x100 | enable while that write is queued
#endif
#ifdef DSPI_BT_APTX
uint8_t wireless_bt_aptx_set(bool on);      // queues the stored aptX HD endpoint enable (VcResult)
uint16_t wireless_bt_aptx_pending(void);    // 0x100 | enable while that write is queued
#endif
uint8_t wireless_bt_bond_queue(void);   // the stored record in flash, NULL when none
#ifdef DSPI_BT_SOURCE
uint8_t wireless_bt_src_queue(void);    // queues a write of what bt_audio_src_apply() holds (VcResult)
bool wireless_bt_src_pending(void);
#endif
uint8_t wireless_stage_flags(void);          // nonzero while a settings stage is open
uint8_t wireless_wifi_scan(uint8_t action, const uint8_t *ssid, uint8_t n);
// Wireless control (Phase 4). Both queue a settings write and return a VcResult. The token is
// write-only: nothing reads it back.
uint8_t wireless_ctrl_config_set(uint8_t bits, uint16_t port);
uint8_t wireless_ctrl_token_set(const uint8_t tok[8]);
uint16_t wireless_ctrl_pending(void);   // 0x100 | bits while a config write is queued
#if defined(DSPI_RADIO_AIRPLAY)
uint8_t wireless_airplay_set(bool on);       // queues the stored AirPlay enable (VcResult)
uint16_t wireless_airplay_pending(void);     // 0x100 | enable while that write is queued
uint8_t wireless_ap_auto_set(bool on);       // queues AirPlay's auto switch (wl_auto bit, VcResult)
uint16_t wireless_ap_auto_pending(void);     // 0x100 | auto switch while that write is queued
uint8_t wireless_vban_set(bool on, bool auto_sw);   // queues VBAN's enable and auto switch (VcResult)
uint16_t wireless_vban_pending(void);       // 0x100 | 1 on | 2 auto switch while that write is queued
uint8_t wireless_vban_name_set(const uint8_t *p, uint8_t n);   // 1 to 16 bytes, NUL padded (VcResult)
const uint8_t *wireless_vban_name_pending(void);   // the queued name (16 bytes), NULL when none is
#endif
const WifiScanEntry *wireless_scan_table(void);   // NULL unless scan results are held

// main.c LP_FLASH_SETS: take (as FLASH owner), prepare, write (releases), complete.
bool wireless_store_write_pending(void);
bool wireless_store_take(void);
void wireless_store_write(void);

#ifdef DSPI_RADIO_BENCH
#include "radio/bt_snoop.h"
int wireless_pause_start(uint8_t fn, uint16_t hold_ms);
// DIAG.RADIO_COUNTRY: op 1 boots the radio on cc and rev (cc 0, 0: the fixed code), op 2 reads again;
// both arm the readout, extra an optional iovar GET. VcResult.
uint8_t wireless_country_try(uint8_t op, const char cc[2], int32_t rev, const char extra[24]);
void wireless_country_reply(uint8_t *o);   // CC_PROBE_REPLY bytes
uint8_t wireless_ctrl_enable_set(uint8_t bits);   // queues a ctrl_enable write (VcResult)
void wireless_net_force(uint8_t what);           // dhcp_force(): 1 renew, 2 rebind, 3 expire
const BtSnoop *wireless_bt_snoop(void);   // HCI capture since the last radio restart
struct NetTcp;
const struct NetTcp *wireless_tcp(void);   // the bench echo connection (DIAG.RADIO_TCP_STATUS)
// Bench large-frame sink (DIAG.RADIO_BIG_STATUS): UDP port 9 datagrams read whole into a lent
// buffer, counted and summed. Payload starts with a big-endian sequence number.
typedef struct {
    uint32_t dgrams, bytes, sum, gaps, reorder, wrong_src, other_port, last_seq, peer;
    uint16_t min_len, max_len;
    bool     on;
} WirelessBigSink;
const WirelessBigSink *wireless_big_sink(void);
void wireless_big_sink_config(bool on, uint32_t peer);   // clears the counters; peer 0 takes any source
bool wireless_big_sink_udp(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u);   // large-frame hook (vban.c calls it)

// wireless_poll() peaks by the phase in force at the call's start (DIAG.RADIO_POLL_PEAKS).
enum { WPHASE_BT_BRINGUP = 0, WPHASE_WIFI_IDLE, WPHASE_CONNECTING, WPHASE_JOINED, WPHASE_SCAN, WPHASE_COUNT };
// What happened inside the worst call (WirelessPollPeaks.flags).
enum { WPF_F2_RX = 0x01, WPF_F2_TX = 0x02, WPF_EVENT = 0x04, WPF_IRQ_POLL = 0x08,
       WPF_IOCTL_START = 0x10, WPF_IOCTL_END = 0x20, WPF_LED = 0x40, WPF_BT = 0x80 };
typedef struct {
    uint32_t calls[WPHASE_COUNT];
    uint16_t peak_us[WPHASE_COUNT];
    uint16_t worst_us;
    uint16_t seg_us[4];        // worst call: service, Wi-Fi scan and join, Bluetooth, the rest
    uint32_t worst_at_us;      // time_us_32() of the worst call
    uint8_t  phase, wifi_state, join_step0, join_step1;   // join step at the call's start and end
    uint8_t  flags, ioctl0, ioctl1, bt_state;             // ioctl engine state at start and end
    uint8_t  bt_step0, bt_step1;                          // BtStep at the call's start and end
} WirelessPollPeaks;
const WirelessPollPeaks *wireless_poll_peaks(void);
void wireless_poll_peaks_clear(void);
#endif

#endif // WIRELESS_H
