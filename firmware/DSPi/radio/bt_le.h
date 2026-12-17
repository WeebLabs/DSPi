/*
 * bt_le.h: the LE half of the Bluetooth host (SDK-free): advertising, one LE central, L2CAP fixed
 * channels (ATT, LE signalling, SMP refused) and the control message layer over two characteristics.
 * State lives in BtHost.le. Design: current_architecture.md "BLE control transport (Phase 8)".
 */
#ifndef BT_LE_H
#define BT_LE_H

#include "bt_host.h"

#define BT_LE_CREDITS_MAX   4u        // LE ACL packets in flight, of the controller's eight
#define BT_LE_ADV_FAST      244u      // 152.5 ms, in 0.625 ms units
#define BT_LE_ADV_SLOW      1636u     // 1022.5 ms while A2DP streams
#define BT_LE_RX_TIMEOUT_US 2000000u  // a half-gathered request with no fragment for this long is dropped
// A central that hands no request to dispatch for this long is disconnected (3x the 10 s holder lapse).
#define BT_LE_IDLE_US       30000000u

// After bt_host_init(): the LE buffers LE_Read_Buffer_Size reported (num 0: none, so no LE traffic).
void bt_le_init(BtHost *h, uint16_t len, uint8_t num);
// Both timeouts, from bt_host_tick() while a central is connected; its 0.5 s cadence is their jitter.
void bt_le_tick(BtHost *h, uint32_t now_us);
// ops.le_on changed: advertising follows; switching off drops the central.
void bt_le_enable(BtHost *h, bool on);
void bt_le_rename(BtHost *h);   // the scan response carries the name: written again
#ifdef WL_SHARE_WIFI_STREAMS
// The Wi-Fi stream hold: advertising off and new centrals refused while on; ops.le_on is untouched, so
// advertising returns as configured. bt_le_hold_drop(): one Disconnect (0x13) for the central, if any.
void bt_le_hold(BtHost *h, bool on);
void bt_le_hold_drop(BtHost *h);
#endif

// The control message layer, for the ctrl_wire glue. A whole request, or NULL when none waits. One
// that waits while reply notifications are off is dropped here, unrun, so no request runs unanswered.
const uint8_t *bt_le_req(BtHost *h, uint16_t *n);
void bt_le_req_done(BtHost *h);                      // dispatched; frees msg if no reply took it
uint8_t *bt_le_msg_buf(BtHost *h, uint16_t *cap);    // NULL while a message is gathered or sent
bool bt_le_msg_send(BtHost *h, uint16_t n);          // n bytes of msg as reply notifications
uint8_t bt_le_msg_track(BtHost *h, bool mark);      // BT_LE_T_*; mark tracks the message just sent

// Internal, from bt_host.c.
uint16_t bt_le_cmd(BtHost *h, uint8_t *out, uint16_t cap);   // the next advertising command, 0 none
void bt_le_cmd_done(BtHost *h, uint16_t op, uint8_t status);
void bt_le_meta(BtHost *h, const uint8_t *q, uint8_t len);   // LE Meta event parameters
void bt_le_down(BtHost *h);                                  // the LE link's Disconnection Complete
void bt_le_acl(BtHost *h, const uint8_t *p, uint16_t n);     // one ACL packet on the LE handle
uint16_t bt_le_acl_tx(BtHost *h, uint8_t *out, uint16_t cap);
void bt_le_sync(BtHost *h);                                  // refreshes h->le_owed

#endif // BT_LE_H
