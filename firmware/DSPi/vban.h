/*
 * vban.h: VBAN as a Wi-Fi audio input (DSPI_RADIO_VBAN: RP2350 AirPlay images). While VBAN is the input
 * it holds what AirPlay holds as the input (the arena, the lent codec_dec block, the playout block) and
 * runs radio/vban_recv.c on it. Main loop only. Design: "VBAN as an input" in current_architecture.md.
 */
#ifndef VBAN_H
#define VBAN_H

#include <stdbool.h>
#include <stdint.h>
#include "codec_stream.h"
#include "input_capture_arena.h"
#include "radio/ap_recv.h"
#include "radio/net_ip.h"
#include "radio/radio_svc.h"
#include "radio/vban_recv.h"

#define VBAN_RING_FRAMES ((sizeof(InputCaptureArena) + sizeof(CodecDecoder)) / 4u)
// VBAN's share of the playout block (airplay.c), used only while VBAN holds INPUT_ARENA_WIRELESS.
typedef struct {
    VbRecv   core;
    uint32_t skip_seen;               // slot 0's skipped frames after the last write
    uint32_t servo_us;                // input_servo_tick_due()'s clock
    uint32_t map[(VBAN_RING_FRAMES + 31u) / 32u];
    _Alignas(4) uint8_t big[AP_BIG_BYTES];   // large-frame buffer lent to the radio service
} VbanBlock;
VbanBlock *vban_block(void);          // airplay.c: the block AirPlay's playout uses while it is the input

#define VBAN_STATUS_LEN 134u
#define VBAN_NAME_LEN   34u

// The stored enable and auto switch, at boot and after each settings write. The stream name is read from
// the stored record.
void vban_config(bool enabled, bool auto_sw);
void vban_init(NetIf *n);             // in front of ctrl_radio's datagram hook, after ctrl_radio_init()
void vban_poll(RadioSvc *s, bool link);   // each full wireless pass while the radio is UP
bool vban_playing(void);              // the input, a stream locked (the scan pause)
bool vban_started(void);              // playing, or its auto switch requested and not yet ended
uint8_t vban_auto_ret(void);
void vban_input_chosen(void);
uint8_t vban_wl_live(void);           // RADIO.WL_SOURCES row 2 live flags

// VBAN as the input source (main.c), AirPlay's hooks' counterparts.
bool vban_selectable(void);
void vban_select(void);
void vban_deselect(void);
bool vban_sel(void);
bool vban_locked(void);               // a stream is locked at the pipeline's rate (or a reset is open)
uint32_t vban_rate(void);             // the stream's rate while locked, else 0
void vban_deliver(void);
void vban_seed_servo(void);
void vban_prefill_begin(void);
void vban_prefill_end(void);
void vban_flash_restart(void);
void vban_servo(void);
void vban_status(uint8_t out[VBAN_STATUS_LEN]);
void vban_status_clear(void);

#endif // VBAN_H
