/*
 * airplay.h: AirPlay receiver glue (DSPI_RADIO_AIRPLAY builds): the arena lease, the background
 * job, the radio hooks and discovery around radio/ap_recv.c, the doorman and auto switch while AirPlay is
 * not the input (radio/ap_door.h), and AirPlay as an input source around
 * radio/ap_play.c. Main loop only. Design: "AirPlay as an input (stage 7)" in current_architecture.md.
 */
#ifndef AIRPLAY_H
#define AIRPLAY_H

#include <stdbool.h>
#include <stdint.h>
#include "input_capture_arena.h"
#include "radio/ap_rsa.h"

struct RadioBoot;
struct NetTcp;
struct NetMdns;

// RADIO.AIRPLAY_STATUS flags.
enum { AIRPLAY_F_ENABLED = 0x01, AIRPLAY_F_LEASED = 0x02, AIRPLAY_F_LENT = 0x04, AIRPLAY_F_KEY = 0x08,
       AIRPLAY_F_ADVERTISED = 0x10, AIRPLAY_F_NO_ARENA = 0x20, AIRPLAY_F_BT_STREAMING = 0x40 };
#define AIRPLAY_STATUS_LEN 156u
#define AIRPLAY_STREAM_LEN 240u

void airplay_init(struct RadioBoot *rb, struct NetTcp *t, struct NetMdns *m);
// The stored enable and auto switch, at init and after each settings write.
void airplay_config(bool enabled, bool auto_sw);
void airplay_poll(void);             // each wireless pass while the radio is UP
// When airplay_poll() next has work: now (lease to take, buffer to lend, a stream timer due), the
// stream's next timer, or AIRPLAY_IDLE_US out when nothing waits.
uint32_t airplay_next_us(uint32_t now);
#define AIRPLAY_IDLE_US 1000000u
void airplay_rename(void);           // the unit name changed: the advertised instance follows
bool airplay_playing(void);  // a stream is arriving (the scan pause)
bool airplay_started(void);  // playing, or its auto switch requested and not yet ended: Bluetooth refuses AVDTP Start
// Auto switch (wireless_sources_spec.md): the input it would return to plus one (WL_AUTO_NONE), the hand
// choice that forgets it (any context), and RADIO.WL_SOURCES live flags.
uint8_t airplay_auto_ret(void);
void airplay_input_chosen(void);
uint8_t airplay_wl_live(void);

// AirPlay as the input source (main.c), the Bluetooth hooks' counterparts. Select claims
// INPUT_ARENA_WIRELESS (the lease and the advertisement follow); deselect ends both and parks the trim.
bool airplay_selectable(void);       // stored enable, RP2350 only
void airplay_select(void);
void airplay_deselect(void);
bool airplay_sel(void);              // selected: AirPlay holds the arena
bool airplay_locked(void);           // a session records and its stream started (or plays on after a FLUSH)
extern volatile bool wifi_input_live;   // the Wi-Fi input (AirPlay or VBAN) is locked, for RAM callers
uint32_t airplay_rate(void);         // 44100 while locked, else 0
void airplay_deliver(void);          // a delivery point: pulls up to slot 0's target, kicks the decoder
void airplay_seed_servo(void);       // at lock, outputs stopped
void airplay_prefill_begin(void);    // the lock handshake prefills: silence
void airplay_prefill_end(void);      // prefilled: the next pull takes its time from the stream
void airplay_flash_restart(void);    // a flash write is next: silence until the handshake after it
void airplay_servo(void);            // each pass while playing
void airplay_status(uint8_t out[AIRPLAY_STATUS_LEN]);
// Jitter ring and stream statistics (RADIO.AIRPLAY_STREAM): which 0 this session, 1 every session.
void airplay_stream(uint8_t out[AIRPLAY_STREAM_LEN], uint8_t which);
uint16_t airplay_latency_ms(void);   // AIRPLAY_STREAM's set latency, else AP_LAT_DEFAULT_MS (VBAN uses it too)
// Zeroes the AirPlay counters; with set_latency, ms (0 the default) applies from the next stream.
void airplay_stream_clear(bool set_latency, uint16_t ms);
// Stream page reads (control surfaces): control_surfaces_text.h CS_STREAM_*, codec, bit/s, rate. Main loop only.
struct CsStream;
void airplay_stream_facts(struct CsStream *o);
// The RSA key, shared with the bench so the key tables are linked once.
const ApRsaKey *airplay_key(void);
#ifdef DSPI_AP_PROF
// DIAG.AP_PROF (radio/ap_prof.h): page idx into out (64 B); false for an unknown page. Clear restarts.
bool airplay_prof_read(uint8_t *out, uint16_t idx);
void airplay_prof_clear(void);
#endif

#endif // AIRPLAY_H
