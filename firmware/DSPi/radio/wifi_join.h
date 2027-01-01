/*
 * wifi_join.h: station join, outcome rules, reconnect and back-off (SDK-free).
 * Sequence and rules: research_wifi.md 1.6 to 1.9. Design: current_architecture.md, Wireless.
 */
#ifndef WIFI_JOIN_H
#define WIFI_JOIN_H

#include <stdbool.h>
#include <stdint.h>
#include "radio_sdpcm.h"
#include "radio_svc.h"

#define WIFI_SSID_MAX        32u
#define WIFI_KEY_MAX         64u
#define WIFI_PASS_MIN        8u
#define WIFI_PASS_MAX        63u
#define WIFI_PMK_LEN         32u
#define WIFI_AUTH_FAIL_LIMIT 3u          // consecutive handshake or auth failures before giving up
#define WIFI_ATTEMPT_US      15000000u   // no outcome this long ends the attempt
#define WIFI_RETRY_MAX_S     30u
#define WIFI_LINK_POLL_US    2500000u    // JOINED: one RSSI or BSSID query this often

// Values reach hosts (RADIO.WIFI_STATUS): append only.
enum { WIFI_SEC_AUTO = 0, WIFI_SEC_OPEN, WIFI_SEC_WPA2, WIFI_SEC_WPA3, WIFI_SEC_WPA2_WPA3, WIFI_SEC_COUNT };
enum { WIFI_KEY_NONE = 0, WIFI_KEY_PASSPHRASE, WIFI_KEY_PMK };

// One stored network. Lives in flash (radio_store.h); the join reads the key from there.
typedef struct {
    uint8_t ssid_len;
    uint8_t key_len;          // passphrase bytes, or WIFI_PMK_LEN
    uint8_t key_kind;         // WIFI_KEY_*
    uint8_t security;         // WIFI_SEC_*, never AUTO once stored
    uint8_t ssid[WIFI_SSID_MAX];
    uint8_t key[WIFI_KEY_MAX];   // zero padded
} WifiCreds;

// States and reasons. Values reach hosts (RADIO.WIFI_STATUS, NOTIFY_EVT_RADIO): append only.
#define WIFI_STATE_LIST(X)  \
    X(WIFI_ST_OFF)          /* disabled, or no network stored */ \
    X(WIFI_ST_WAIT_RADIO)   /* enabled, radio not up yet */ \
    X(WIFI_ST_JOINING)      \
    X(WIFI_ST_JOINED)       \
    X(WIFI_ST_RETRY_WAIT)   /* back-off before the next attempt */ \
    X(WIFI_ST_FAILED)       /* stopped retrying: passphrase likely wrong, or bad settings */

#define WIFI_REASON_LIST(X) \
    X(WIFI_R_NONE)          \
    X(WIFI_R_NOT_FOUND)     /* SET_SSID status 3: no network of that name heard */ \
    X(WIFI_R_AUTH_FAILED)   /* WIFI_AUTH_FAIL_LIMIT failures in a row; retries stopped */ \
    X(WIFI_R_HANDSHAKE)     /* one handshake timeout, auth failure or reason-2 deauth */ \
    X(WIFI_R_JOIN_FAILED)   /* SET_SSID with another nonzero status */ \
    X(WIFI_R_TIMEOUT)       /* no outcome within WIFI_ATTEMPT_US */ \
    X(WIFI_R_LINK_LOST)     \
    X(WIFI_R_IOCTL)         /* the radio refused a join ioctl */ \
    X(WIFI_R_BAD_CONFIG)    /* stored settings unusable */ \
    X(WIFI_R_RADIO)         /* the radio restarted */

#define WIFI_ENUM_ENTRY(n) n,
typedef enum { WIFI_STATE_LIST(WIFI_ENUM_ENTRY) WIFI_ST_COUNT } WifiState;
typedef enum { WIFI_REASON_LIST(WIFI_ENUM_ENTRY) WIFI_R_COUNT } WifiReason;
#undef WIFI_ENUM_ENTRY

typedef struct {
    const WifiCreds *creds;   // NULL: nothing to join
    uint8_t  state, reason;
    uint8_t  step;            // join script position; WJ_OUT set while its ioctl is out
    uint8_t  ev;              // success events seen in this attempt (WJ_EV_* in wifi_join.c)
    uint8_t  outcome;         // first failure seen in this attempt, a WifiReason
    uint8_t  auth_fails;      // consecutive handshake or authentication failures
    uint8_t  retry_n;         // back-off exponent
    uint8_t  poll_i;          // JOINED: next link query
    bool     enabled, hold, configured;
    bool     parked;          // the DSPi's own network is on (wifi_ap.c): joins nothing, settings kept
    bool     orphan;          // an ioctl from a dropped attempt is still out: collect, discard
    bool     leave;           // the chip may hold an association no longer wanted: disassociate
    int8_t   rssi;
    uint8_t  channel;
    uint8_t  last_channel;    // of the last network joined, 0 none since boot
    uint8_t  link_errs;       // JOINED: failed link queries in a row
    uint8_t  bssid[6];
    uint8_t  ev_type, ev_status;   // last event seen
    uint16_t ev_reason;
    uint16_t attempts, joins, losses;
    int32_t  last_status;     // status of the last failed ioctl or failing event
    uint32_t t_us;            // attempt deadline, retry time, script wait or next link query
    uint32_t t0_us;           // attempt start
    uint32_t state_us;        // state entry
    uint32_t join_ms;         // last attempt start to joined
} WifiJoin;

void wifi_join_init(WifiJoin *w);
// New settings, or Wi-Fi switched on or off: leaves any network, the next attempt is a full join.
void wifi_join_set(WifiJoin *w, const WifiCreds *c, bool enabled, uint32_t now_us);
// Leaves the network and joins none until parked is taken back; then a full join. parked(): all done.
void wifi_join_park(WifiJoin *w, bool parked, uint32_t now_us);
bool wifi_join_parked(const WifiJoin *w);
// The radio powered off or restarted: everything set in the chip is gone.
void wifi_join_radio_reset(WifiJoin *w, uint32_t now_us);
// RadioEventFn for RadioSvc.on_event; ctx is the WifiJoin.
void wifi_join_event(void *ctx, const RadioEvent *ev);
// One step: issue or collect at most one ioctl. Does nothing while the engine is busy.
void wifi_join_poll(WifiJoin *w, RadioSvc *s, uint32_t now_us);
bool wifi_join_due(const WifiJoin *w, uint32_t now_us);   // wifi_join_poll() could act now
// Checks a credential set as a host supplied it. Returns WIFI_R_NONE or WIFI_R_BAD_CONFIG.
uint8_t wifi_creds_check(const WifiCreds *c);

#endif // WIFI_JOIN_H
