/*
 * ctrl_radio.h: glue from ctrl_wire (UDP control framing) to the vendor dispatcher, the
 * notification ring and the IP layer. Main loop only. Design: current_architecture.md
 * "UDP control transport (Phase 4)".
 */
#ifndef CTRL_RADIO_H
#define CTRL_RADIO_H

#include "ctrl_wire.h"
#include "radio_boot.h"
#include "radio_store.h"
#include "vendor/vc_ctrl.h"

void ctrl_radio_init(RadioBoot *rb);
#if defined(DSPI_RADIO_WEB)
#include "web_srv.h"
// The web console: its WebSockets are clients like UDP's, on while UDP control is on ("Web console server").
WebSrv *ctrl_radio_web(void);
void ctrl_radio_web_init(RadioBoot *rb);   // after the TCP hook it stands in front of
// Answers one waiting WebSocket request; true when it did, which ends the pass.
bool ctrl_radio_web_step(RadioBoot *rb, uint32_t now);
#endif
// The holder's address for the readouts; a WebSocket's real one.
void ctrl_radio_peer(uint32_t *ip, uint16_t *port);
// The control port's datagram hook, which ctrl_radio_init() installs (hooks in front of it call it).
bool ctrl_radio_udp(void *ctx, NetIf *n, RadioSvc *s, const NetUdpRx *u);
// From the stored record (NULL: defaults, control off). Called at boot and after every write.
// own: the DSPi's own network is on, whose only use is control: on whatever the setting says.
void ctrl_radio_config(const RadioStoreRec *r, bool own);
// The holder, any owed control-taken notice, telemetry and the saved SET are dropped. why: CW_TE_TOKEN or CW_TE_RESTART.
void ctrl_radio_drop_holder(uint8_t why);
// RADIO.TELEMETRY. The SET runs only for the holder, UDP or BLE (vc_page_radio.c checks the source).
VcResult ctrl_radio_telem_set(const uint8_t *p, uint16_t n);
void ctrl_radio_telem_get(uint8_t out[CTRL_WIRE_TELEM_GET_LEN]);
// Each UP pass: holder lapse and one datagram (control-taken notice, notification or telemetry).
// True while a BLE request waits: the next pass must poll at once to run ctrl_radio_ble_step().
bool ctrl_radio_poll(RadioBoot *rb);
// Start of an UP poll: dispatches a waiting BLE request; true when it did, which ends the pass.
bool ctrl_radio_ble_step(void);
// True when ctrl_radio_poll() could act at now: a holder to lapse or drop, a notice, notification or telemetry owed.
bool ctrl_radio_due(const RadioBoot *rb, uint32_t now);
const CtrlWire *ctrl_radio_state(void);
// From the Bluetooth host's callbacks: a whole BLE request is in, and the LE link came up or went.
void ctrl_radio_ble_req(void);
void ctrl_radio_ble_link(bool up);
#ifdef DSPI_RADIO_BENCH
void ctrl_radio_worst_clear(void);   // with the poll peaks (DIAG.RADIO_POLL_PEAKS SET)
#endif

#endif // CTRL_RADIO_H
