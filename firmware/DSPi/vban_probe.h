/*
 * vban_probe.h: bench-only VBAN arrival probe (DSPI_VBAN_PROBE). Validates VBAN audio datagrams on
 * UDP 6980, discards the audio and keeps arrival statistics for DIAG.VBAN_PROBE. No audio path.
 * Design: "VBAN arrival probe (bench)" in Documentation/current_architecture.md.
 */
#ifndef VBAN_PROBE_H
#define VBAN_PROBE_H

#include <stdbool.h>
#include <stdint.h>
#include "radio/net_ip.h"
#include "radio/radio_svc.h"

#define VBAN_PROBE_PORT   6980u
#define VBAN_PROBE_REPLY  256u
#define VBAN_PROBE_PAGES  5u     // 0 summary, 1 gap histogram, 2 lateness histogram, 3 worst gaps, 4 drops

// Radio witness log kinds and receive drop reasons ("VBAN arrival probe (bench)", loss and stall study).
enum { VP_EV_CHIP = 1, VP_EV_IOCTL, VP_EV_TX, VP_EV_DROP, VP_EV_SEQ, VP_EV_FLOW, VP_EV_KNOB };
enum { VP_DROP_FILTER = 0, VP_DROP_HDR, VP_DROP_BUSY, VP_DROP_CUT, VP_DROP_BUS, VP_DROP_EVENT, VP_DROP_ABORT,
       VP_DROP_TAKE, VP_DROP_CHAN, VP_DROP_BIG_UDP, VP_DROP_FRAME, VP_DROP_N };
void vban_probe_note(uint8_t kind, uint16_t a, uint32_t b);
void vban_probe_drop(uint8_t why, uint16_t len);
// Each F2 frame header parsed: the SDPCM sequence before and of this frame, and the flow byte.
void vban_probe_rx_seq(uint8_t prev, uint8_t seq, uint8_t flow);
void vban_probe_event(const RadioEvent *ev);
// A large frame net_eth_rx_big() did not deliver: logged when it is UDP to the probe port.
void vban_probe_big_drop(const uint8_t *eth, uint16_t len);
// An Ethernet frame queued for transmit (radio_eth_send).
void vban_probe_tx(const uint8_t *eth, uint16_t len);
// Bench ioctl knob (DIAG.RADIO_KNOB): one GET or SET at a time, run from the wireless tail pass.
bool vban_probe_knob_set(const uint8_t *in, uint16_t len);
bool vban_probe_knob_due(void);
void vban_probe_knob_poll(RadioSvc *s);
void vban_probe_knob_get(uint8_t *out, uint16_t chunk);
// DIAG.VBAN_PROBE_RADIO_LOG: witness records from the one whose index has low 16 bits lo16.
void vban_probe_radio_log(uint8_t *out, uint16_t lo16);

// Installs the probe in front of the small-datagram hook; call after ctrl_radio_init().
void vban_probe_init(NetIf *n);
// A datagram from either receive path; true when it was for the probe port.
bool vban_probe_udp(const NetUdpRx *u);
// Each closed 1 s radio-share window: the radio's Q8 share of core 0 and the bench pass count.
void vban_probe_window(uint16_t cpu_q8, uint32_t passes);
void vban_probe_clear(void);
// DIAG.VBAN_PROBE page (VBAN_PROBE_REPLY bytes); false for an unknown page.
bool vban_probe_get(uint8_t *out, uint16_t page);
// DIAG.VBAN_PROBE_LOG: arrival records from the one whose index has low 16 bits lo16.
void vban_probe_log(uint8_t *out, uint16_t lo16);

#endif // VBAN_PROBE_H
