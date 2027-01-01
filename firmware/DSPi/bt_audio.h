/*
 * bt_audio.h: Bluetooth audio sink glue (DSPI_RADIO builds): the host (radio/bt_host.h) in its
 * own .bss, bonds in the radio record, and Bluetooth as an input source (playout in
 * radio/bt_play.h, wired like S/PDIF). Main loop only.
 * Design: "Bluetooth audio" in Documentation/current_architecture.md.
 */
#ifndef BT_AUDIO_H
#define BT_AUDIO_H

#include <stdbool.h>
#include <stdint.h>
#include "radio/bt_host.h"
#include "radio/radio_store.h"

struct RadioBoot;

// RADIO.WL_SOURCES Bluetooth row bits, stored in the radio record (bt_cfg).
#define BT_CFG_ON           0x01u   // the audio sink host runs behind every input
#define BT_CFG_DISCOVERABLE 0x02u
#define BT_CFG_CONNECTABLE  0x04u
// Clear: reachable only while Bluetooth is the input. Set: always, and a stream start switches the input.
#define BT_CFG_AUTO_SWITCH  0x08u
#define BT_CFG_MASK         0x0Fu

// RADIO.BT_AUDIO_STATUS flags.
enum { BT_AF_ON = 0x01, BT_AF_LEASED = 0x02, BT_AF_READY = 0x04, BT_AF_CONNECTED = 0x08, BT_AF_ENCRYPTED = 0x10,
       BT_AF_STREAMING = 0x20, BT_AF_AIRPLAY_PLAYING = 0x40 /* on, AVDTP Start refused */, BT_AF_BOND_QUEUED = 0x80 };
// Second flags byte (offset 169).
enum { BT_AF2_SELECTED = 0x01, BT_AF2_LOCKED = 0x02, BT_AF2_INJECTING = 0x04, BT_AF2_ENDING = 0x08 };
#define BT_AUDIO_STATUS_LEN 256u

void bt_audio_init(struct RadioBoot *rb);
void bt_audio_config(uint8_t cfg);   // the stored bt_cfg, at init and after each settings write
void bt_audio_radio_lost(void);   // before the radio is restarted: a phone that plays now is told to play again
void bt_audio_poll(bool busy);       // each wireless pass while the radio is UP; busy: it already did work
bool bt_audio_poll_due(uint32_t now);
bool bt_audio_wifi_hold(void);      // a Wi-Fi stream's hold is on, so its next packets need no full pass to arm it
#ifdef DSPI_BT_PROF
void bt_audio_poll_why(uint32_t now);   // bench: which of its terms hold, into DIAG.BT_PROF
#endif // false: bt_audio_poll() would change nothing at now
void bt_audio_rename(void);          // the unit name changed: the controller's name and EIR follow
// RADIO.CTRL_CONFIG BLE bit, at init and after each settings write: the lease is held for it too.
void bt_audio_le_config(bool on);
BtHost *bt_audio_le_host(void);       // the host while an LE central is connected, else NULL
bool bt_audio_connected(void);       // a phone holds the ACL link
bool bt_audio_streaming(void);       // A2DP runs in either direction, whether or not playout is ready: a Wi-Fi stream waits
bool bt_audio_calling(void);         // the output is on, and the headphones are being called: a Wi-Fi join waits for the end
bool bt_audio_send_on(void);         // the Bluetooth output is on (RADIO.BT_SOURCE): headphones may connect
// The input the auto switch would return to, plus one (BT_AUTO_NONE), and RADIO.WL_SOURCES live flags.
uint8_t bt_audio_auto_ret(void);
uint8_t bt_audio_wl_live(void);
// Settings write (wireless.c): moves a bond paired since the last write into the record.
void bt_audio_bond_apply(RadioStoreRec *n);
// Bonds forgotten (wireless.c, after the write): drops the link and the unwritten bond.
void bt_audio_unpair(void);
void bt_audio_status(uint8_t out[BT_AUDIO_STATUS_LEN]);
#define BT_BLE_STATUS_LEN 52u
void bt_audio_ble_status(uint8_t out[BT_BLE_STATUS_LEN]);   // RADIO.BLE_STATUS, bits 1 and 64 of byte 0 the caller's
// RADIO.BT_REMOTE: an AVRCP pass-through press (BT_PT_*); 1 sent, 0 queue full, -1 no AVRCP channel.
int bt_audio_remote(uint8_t action);
#define BT_REMOTE_STATUS_LEN 8u
void bt_audio_remote_status(uint8_t out[BT_REMOTE_STATUS_LEN]);   // layout in pages/radio.def
#define BT_NOW_PLAYING_LEN 172u
void bt_audio_now_playing(uint8_t out[BT_NOW_PLAYING_LEN]);       // RADIO.BT_NOW_PLAYING, layout in pages/radio.def

// Now playing for the control surfaces. Text: 0 title, 1 artist, 2 album, UTF-8, "" when there is none.
// The pointer stays valid; the text behind it changes when bt_audio_np_seq() moves.
#define BT_AUDIO_NP_TEXT_MAX 64u   // the longest field with its NUL
#define BT_AUDIO_NP_LINE_MAX 114u  // two fields joined by " - " (the title and the longer other), with the NUL
enum { BT_AUDIO_NP_NONE = 0, BT_AUDIO_NP_STOPPED, BT_AUDIO_NP_PAUSED, BT_AUDIO_NP_PLAYING };
const char *bt_audio_np_text(uint8_t field);
uint8_t bt_audio_np_seq(void);
uint8_t bt_audio_np_state(void);   // BT_AUDIO_NP_*: NONE without a phone; the phone's report, else the toggle's guess
// Live track position and length in ms, each BT_AUDIO_NP_UNKNOWN when the phone has given none.
#define BT_AUDIO_NP_UNKNOWN 0xFFFFFFFFu
void bt_audio_np_progress(uint32_t *pos_ms, uint32_t *len_ms);

// Stream pages (control surfaces): plain reads of state already held. Main loop only.
struct CsStream;
void bt_audio_stream_facts(struct CsStream *o);   // control_surfaces_text.h CS_STREAM_*, codec, bit/s, rate
int8_t bt_audio_signal(void);        // the phone's link signal in dBm (vendor raw RSSI), BT_RSSI_NONE none
uint16_t bt_audio_buffer_ms(void);   // the playout fill, filtered once it has settled; 0 unless playing

// Bluetooth as the input source (main.c). Select claims INPUT_ARENA_WIRELESS for the playout;
// deselect stops it, releases the arena and parks the clock trim.
void bt_audio_select(void);
void bt_audio_deselect(void);
bool bt_audio_locked(void);          // playout ready or running: the S/PDIF "locked" of this input
extern volatile bool bt_audio_live;  // the same, for RAM callers (siggen pump, producer check)
extern volatile bool bt_audio_on_input;   // selected: the playout holds the arena
// Decode, delivery and servo share of core 0 (1 s window), Q8 percent, added into cpu0_load; 0 unless live.
extern volatile uint16_t bt_audio_cpu_q8;
#ifdef DSPI_BT_SOURCE
extern volatile uint16_t bt_src_cpu_q8;   // the same for encoding to headphones
#endif
uint32_t bt_audio_rate(void);        // the stream's rate, 0 when none
void bt_audio_deliver(void);         // a delivery point: decodes ahead, then pulls up to slot 0's target
void bt_audio_seed_servo(void);      // at lock, outputs stopped: the trim the estimate holds
void bt_audio_prefill_begin(void);   // the lock handshake drains the outputs next: its prefill is silence
void bt_audio_prefill_end(void);     // prefilled, outputs not yet started: the audio resumes on time
void bt_audio_flash_restart(void);   // a flash write is next: the playout starts again after it
void bt_audio_servo(void);           // each pass while playing; ticks on INPUT_SERVO_TICK_US

#ifdef DSPI_BT_AAC
// RADIO.BT_AAC_CONFIG as stored (radio record bt_aac_off), at init and after each settings write.
void bt_audio_aac_config(bool on);
bool bt_audio_aac_on(void);
#define BT_AAC_STATUS_LEN 48u
void bt_audio_aac_status(uint8_t out[BT_AAC_STATUS_LEN]);   // RADIO.BT_AAC_STATUS, layout in pages/radio.def
#endif
#ifdef DSPI_BT_APTX
// RADIO.BT_APTX_CONFIG as stored (radio record bt_aptx_off), at init and after each settings write.
void bt_audio_aptx_config(bool on);
#define BT_APTX_STATUS_LEN 32u
void bt_audio_aptx_status(uint8_t out[BT_APTX_STATUS_LEN]);   // RADIO.BT_APTX_STATUS, layout in pages/radio.def
#endif

#ifdef DSPI_RADIO_BENCH
// DIAG.BT_INJECT: stored tone frames played as a phone would send them.
int bt_audio_inject_set(uint8_t mode, int16_t ppm, uint8_t jitter_ms, uint16_t stall_ms);
void bt_audio_inject_get(uint8_t out[16]);
// DIAG.BT_HEADROOM: the playout headroom meter (radio/bt_play.h BtHeadroom), layout in pages/diag.def.
#define BT_HEADROOM_LEN 256u
#define BT_HEADROOM_PAGES 3u   // wValue 0 meter, 1 candidate rooms, 2 move trace; radio_status.py reads them all
void bt_audio_headroom_get(uint8_t out[BT_HEADROOM_LEN], uint16_t page);
void bt_audio_headroom_clear(void);
// Each main-loop pass with no radio fitted: the playout's share of bt_audio_poll(), under the same gate.
// With no radio, Bluetooth is selectable for the injector only ("Bluetooth injector without a radio").
void bt_audio_bench_poll(void);
// DIAG.RADIO_SBC_BENCH may load the SBC code overlay: Bluetooth is the input and its playout is SBC's.
bool bt_audio_sbc_ovl_ok(void);
#endif

#if defined(DSPI_RADIO_BENCH) && defined(DSPI_BT_AAC)
// DIAG.BT_AAC_INJECT: Apple frames sent as RTP media packets into AVDTP with no radio fitted; the
// layouts (SET of 10 or 11 B, GET pages 0 and 1) in pages/diag.def. Returns 0, or -1 when refused.
#define BT_AAC_INJ_SET_LEN 11u
#define BT_AAC_INJ_LEN     256u
#define BT_AAC_INJ_PAGES   2u
int bt_audio_aac_inject_set(const uint8_t *in, uint16_t len);
void bt_audio_aac_inject_get(uint8_t out[BT_AAC_INJ_LEN], uint16_t page);
#endif
#if defined(DSPI_RADIO_BENCH) && defined(DSPI_BT_APTX)
// DIAG.BT_APTX_INJECT: the same, sending aptX HD packets at AOSP's sizes; GET is DIAG.BT_AAC_INJECT's.
int bt_audio_aptx_inject_set(const uint8_t *in, uint16_t len);
#endif

#ifdef DSPI_BT_SOURCE
// Bluetooth as a source (radio/bt_src.h): RADIO.BT_SOURCE. GET 0 status, 1 to 8 inquiry results, 9 the
// settings, 10 both links; layouts in pages/radio.def.
#define BT_SRC_STATUS_LEN 64u
#define BT_SRC_GET_CONFIG 9u
#define BT_SRC_GET_BOTH   10u   // both links and the send reserve
enum { BT_SRC_OP_CONFIG = 1, BT_SRC_OP_SCAN, BT_SRC_OP_CONNECT, BT_SRC_OP_DISCONNECT, BT_SRC_OP_FORGET, BT_SRC_OP_CLEAR };
void bt_audio_src_poll(void);        // every main-loop pass
void bt_audio_src_get(uint8_t out[BT_SRC_STATUS_LEN], uint16_t index);
int bt_audio_src_set(const uint8_t *in, uint16_t n);   // 0, -1 not now, -2 bad value
// Settings write (wireless.c). apply: moves what is queued into
// the record, or drops it (NULL). config: the stored record (NULL none), before bt_audio_config().
void bt_audio_src_apply(RadioStoreRec *n);
void bt_audio_src_config(const RadioStoreRec *r);
#endif

#ifdef DSPI_BT_PROF
// DIAG.BT_PROF: core 0 time per bucket since the last reset (radio/bt_prof.h), BTP_PAGE
// buckets per read from bucket `first` (wValue).
#define BT_PROF_LEN 256u
void bt_prof_reset(void);
void bt_prof_read(uint8_t out[BT_PROF_LEN], uint16_t first);
#endif

#endif // BT_AUDIO_H
