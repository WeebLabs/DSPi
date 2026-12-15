/*
 * wl_share.h: AirPlay and the Bluetooth sink side by side. AirPlay is reachable only as the selected
 * input; a stream refuses the other's start. SDK-free so the rules are host-tested
 * (current_architecture.md "AirPlay and Bluetooth side by side").
 */
#ifndef WL_SHARE_H
#define WL_SHARE_H

#include <stdbool.h>

#define WL_SHARE_INLINE static inline __attribute__((always_inline))   // the RAM poll gates call these

// AirPlay's arena lease (and its advertisement): on, and the selected input. Bluetooth is no term.
WL_SHARE_INLINE bool wl_share_ap_lease(bool enabled, bool selected) { return enabled && selected; }

// The Bluetooth host: the sink on, or BLE control on. AirPlay is no term.
WL_SHARE_INLINE bool wl_share_bt_lease(bool sink_on, bool le_on) { return sink_on || le_on; }

// Reachable for audio: the sink on, and auto switch set or Bluetooth the input (or a pending switch's target).
WL_SHARE_INLINE bool wl_share_bt_reachable(bool sink_on, bool auto_switch, bool bt_target) {
    return sink_on && (auto_switch || bt_target);
}

// A new AirPlay stream (ANNOUNCE, SETUP, RECORD) waits out A2DP streaming; AVDTP Start waits out an AirPlay stream.
WL_SHARE_INLINE bool wl_share_ap_start_ok(bool bt_streaming) { return !bt_streaming; }
WL_SHARE_INLINE bool wl_share_bt_start_ok(bool ap_playing) { return !ap_playing; }

#endif // WL_SHARE_H
