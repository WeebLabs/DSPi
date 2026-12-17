/*
 * wl_share.h: the wireless audio sources side by side: leases, reachability, who may start and take the
 * input, and the return. SDK-free so the rules are host-tested (current_architecture.md "AirPlay and
 * Bluetooth side by side", Documentation/Features/wifi_bluetooth/wireless_sources_spec.md).
 */
#ifndef WL_SHARE_H
#define WL_SHARE_H

#include <stdbool.h>
#include <stdint.h>

#define WL_SHARE_INLINE static inline __attribute__((always_inline))   // the RAM poll gates call these

// Wi-Fi audio stream sources built in: each new one ORs its build flag in here and a term into the
// wl_share_hold_pass() call in bt_audio.c. Without one the scan pause compiles out.
#if defined(DSPI_RADIO_AIRPLAY) || defined(DSPI_RADIO_VBAN)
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

// A new AirPlay stream (ANNOUNCE, SETUP, RECORD) waits out A2DP streaming; AVDTP Start waits out an AirPlay
// stream, which counts from its auto switch's request (wl_share_ap_auto() TAKE) until it plays or ends.
WL_SHARE_INLINE bool wl_share_ap_start_ok(bool bt_streaming) { return !bt_streaming; }
WL_SHARE_INLINE bool wl_share_bt_start_ok(bool ap_playing) { return !ap_playing; }

// AirPlay's doorman (airplay.c) listens and the service is advertised while AirPlay is not leased.
WL_SHARE_INLINE bool wl_share_ap_door(bool enabled, bool auto_sw, bool leased) { return enabled && auto_sw && !leased; }

// The doorman's first request while AirPlay is not the input: request the switch, wait for one already
// pending to AirPlay, or refuse (RTSP 453). Table: wireless_sources_spec.md section 5.
enum { WL_AP_REFUSE = 0, WL_AP_TAKE, WL_AP_WAIT };
WL_SHARE_INLINE uint8_t wl_share_ap_auto(bool enabled, bool auto_sw, bool selectable, bool bt_streaming, bool pending,
                                         bool pending_ap) {
    if (!enabled || !auto_sw || bt_streaming) return WL_AP_REFUSE;
    if (pending) return pending_ap ? WL_AP_WAIT : WL_AP_REFUSE;
    return selectable ? WL_AP_TAKE : WL_AP_REFUSE;
}

// Auto switch arm and return for every wireless source (bt_auto.h wraps them for Bluetooth). The input
// to return to is stored plus one, so zeroed .bss (a reboot) reads as none.
#define WL_AUTO_NONE 0u
// The move from `active` to `src` was queued. src already the input (a pause and resume) keeps the arm.
WL_SHARE_INLINE uint8_t wl_share_auto_arm(uint8_t ret, uint8_t active, uint8_t src) {
    return active == src ? ret : (uint8_t)(active + 1u);
}
// The input to request now (plus one), WL_AUTO_NONE when nothing is due. target: the input playing or
// queued. *ret is spent when the return fires, and dropped with auto switch off or src no longer the target.
WL_SHARE_INLINE uint8_t wl_share_auto_return(uint8_t *ret, bool auto_on, uint8_t target, uint8_t src, bool gone) {
    uint8_t r = *ret;
    if (r == WL_AUTO_NONE || (auto_on && target == src && !gone)) return WL_AUTO_NONE;
    *ret = WL_AUTO_NONE;
    return auto_on && target == src ? r : WL_AUTO_NONE;
}
// The input an auto switch leaves: another wireless source that its own auto switch put there hands on the
// input it remembered, so the return skips the idle wireless source.
WL_SHARE_INLINE uint8_t wl_share_auto_from(uint8_t active, uint8_t other, uint8_t other_ret) {
    return active == other && other_ret != WL_AUTO_NONE ? (uint8_t)(other_ret - 1u) : active;
}

// Classic page and inquiry scans are written 0 while a Wi-Fi audio stream plays and for WL_SHARE_HOLD_US
// after it stops, unless its source is deselected. The classic link, reconnect round and BLE control go too.
#define WL_SHARE_HOLD_US 5000000u
#define WL_SHARE_DROP_TICKS 2u   // 2^20 us ticks: a Disconnect that failed is sent again 1 to 2 s later
enum { WL_DROP_BT = 0, WL_DROP_LE, WL_DROP_N };   // the links the hold drops: classic ACL, BLE control
typedef struct {
    uint32_t until;                  // the hold's end
    bool     on;
    uint8_t  dropped;                // bit n: a Disconnect went for link n (WL_DROP_*) up now, at drop_at[n]
    uint8_t  drop_at[WL_DROP_N];     // 2^20 us ticks (wraps)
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
        h->dropped = 0;
    }
}

// Write_Scan_Enable as sent: the wanted scan, or 0 under the hold.
WL_SHARE_INLINE uint8_t wl_share_bt_scan_out(uint8_t want, bool held) { return held ? 0u : want; }

// Each full Bluetooth poll (the 0.5 s heartbeat at least): true when link (WL_DROP_*) under the hold gets its
// Disconnect now. None while one is out or keep is set; a retry on the same link waits WL_SHARE_DROP_TICKS.
WL_SHARE_INLINE bool wl_share_drop(WlHold *h, uint8_t link, bool linked, bool keep, bool disc_out, uint32_t now) {
    uint8_t t = (uint8_t)(now >> 20), bit = (uint8_t)(1u << link);
    if (!linked) h->dropped = (uint8_t)(h->dropped & ~bit);
    if (!wl_share_hold_on(h, now) || !linked || keep || disc_out ||
        ((h->dropped & bit) && (uint8_t)(t - h->drop_at[link]) < WL_SHARE_DROP_TICKS))
        return false;
    h->dropped = (uint8_t)(h->dropped | bit);
    h->drop_at[link] = t;
    return true;
}

// The classic link. A playing A2DP stream keeps it: AirPlay is refused while it plays (wl_share_ap_start_ok()).
WL_SHARE_INLINE bool wl_share_bt_drop(WlHold *h, bool linked, bool streaming, bool disc_out, uint32_t now) {
    return wl_share_drop(h, WL_DROP_BT, linked, streaming, disc_out, now);
}

// BLE control (advertising off, the central dropped) follows the hold only while Wi-Fi control is on:
// without it BLE would be the only wireless control left during the stream.
WL_SHARE_INLINE bool wl_share_le_held(bool held, bool wifi_ctrl) { return held && wifi_ctrl; }
WL_SHARE_INLINE bool wl_share_le_drop(WlHold *h, bool linked, bool wifi_ctrl, bool disc_out, uint32_t now) {
    return wl_share_drop(h, WL_DROP_LE, linked, !wifi_ctrl, disc_out, now);
}

#endif // WL_SHARE_H
