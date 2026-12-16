/*
 * wl_share.h: AirPlay and the Bluetooth sink side by side. AirPlay is reachable only as the selected
 * input; a stream refuses the other's start. SDK-free so the rules are host-tested
 * (current_architecture.md "AirPlay and Bluetooth side by side").
 */
#ifndef WL_SHARE_H
#define WL_SHARE_H

#include <stdbool.h>
#include <stdint.h>

#define WL_SHARE_INLINE static inline __attribute__((always_inline))   // the RAM poll gates call these

// Wi-Fi audio stream sources built in: each new one ORs its build flag in here and a term into the
// wl_share_hold_pass() call in bt_audio.c. Without one the scan pause compiles out.
#if defined(DSPI_RADIO_AIRPLAY)
#define WL_SHARE_WIFI_STREAMS 1
#endif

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

// Classic page and inquiry scans are written 0 while a Wi-Fi audio stream plays and for WL_SHARE_HOLD_US
// after it stops, unless its source is deselected. The link, the reconnect round and BLE are untouched.
#define WL_SHARE_HOLD_US 5000000u
typedef struct {
    uint32_t until;   // the hold's end
    bool     on;
} WlHold;

// Held: armed, with its end at most WL_SHARE_HOLD_US ahead (an end left behind by a time wrap is over).
WL_SHARE_INLINE bool wl_share_hold_on(const WlHold *h, uint32_t now) {
    return h->on && h->until - now - 1u < WL_SHARE_HOLD_US;
}

// Each full Bluetooth poll: playing is any source's stream playing, selected any such source the input.
WL_SHARE_INLINE void wl_share_hold_pass(WlHold *h, bool playing, bool selected, uint32_t now) {
    if (playing && selected) {
        h->until = now + WL_SHARE_HOLD_US;
        h->on = true;
    } else if (!selected || !wl_share_hold_on(h, now)) {
        h->on = false;
    }
}

// Write_Scan_Enable as sent: the wanted scan, or 0 under the hold.
WL_SHARE_INLINE uint8_t wl_share_bt_scan_out(uint8_t want, bool held) { return held ? 0u : want; }

#endif // WL_SHARE_H
