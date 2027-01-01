/*
 * wifi_ap.h: the DSPi's own network, a WPA2 access point (SDK-free): when it is on, and the ioctls that
 * start and stop it. Station and access point never run together: the station is parked meanwhile.
 * Recipe: research_wifi.md 2.2. Design: current_architecture.md "The DSPi's own network".
 */
#ifndef WIFI_AP_H
#define WIFI_AP_H

#include "net_dhcps.h"
#include "wifi_join.h"

#define WIFI_AP_NAME_MAX   32u
#define WIFI_AP_AWAY_S     90u    // home network out of reach this long: the automatic start
#define WIFI_AP_NONE_S     10u    // ...with no home network stored
#define WIFI_AP_IDLE_S     600u   // nobody in our network this long: is home back?
#define WIFI_AP_HOME_S     60u    // so long it looks for home then, before our network returns
#define WIFI_AP_ASK_S      2u     // a switch waits this long, so the answer to it still gets out
#define WIFI_AP_FAILS      3u

// The settings (radio_store.h RadioApRec keeps them).
typedef struct {
    uint8_t name_len, key_len;    // key 8 to 63 printable characters, name 1 to 32 bytes
    const uint8_t *name, *key;
} WifiApCfg;

// Values reach hosts (RADIO.AP_MODE): append only.
enum { WIFI_AP_OFF = 0,
       WIFI_AP_LEAVING,           // the station lets go of the home network
       WIFI_AP_STARTING,
       WIFI_AP_UP,
       WIFI_AP_STOPPING,
       WIFI_AP_HOME };            // nobody was here: looking for the home network, then back

typedef struct {
    WifiApCfg cfg;                // key_len 0: not set up, never starts
    bool     automatic;           // the setting: start when home is out of reach
    bool     session;             // on, or looking for home between two times on
    bool     by_itself;           // started by the setting, not by the user
    bool     out;                 // an ioctl of ours is in the engine
    bool     link;                // the radio reported the network up
    bool     again;               // new settings: stop, then start
    bool     fault;               // the last session ended because the radio refused
    uint8_t  state, step;
    uint8_t  ask;                 // 1 on, 2 off, waiting since ask_s
    uint8_t  fails;
    uint8_t  channel;
    uint8_t  clients;             // devices in the network, as the radio counts them
    uint16_t starts;
    int32_t  last_status;         // status of the last refused ioctl
    uint32_t ask_s, since_s;      // since_s: home last in reach, a device last here, or the search begun
    uint32_t t_us;
} WifiAp;

// c NULL: none stored. changed: name or password differ, so a network that is on starts over with them.
void wifi_ap_config(WifiAp *a, const WifiApCfg *c, bool automatic, bool changed);
bool wifi_ap_ask(WifiAp *a, bool on, uint32_t sec);                   // false: not set up
void wifi_ap_radio_reset(WifiAp *a);
bool wifi_ap_event(WifiAp *a, const RadioEvent *ev);   // true: ev->addr has just joined
// One step. home: the station has an address. Runs at least once a second while the radio is up.
void wifi_ap_poll(WifiAp *a, WifiJoin *w, RadioSvc *s, uint32_t sec, bool home, uint32_t now_us);
static inline bool wifi_ap_scan_ok(const WifiAp *a) {
    return a->state == WIFI_AP_OFF || a->state == WIFI_AP_UP || a->state == WIFI_AP_HOME;
}

#endif // WIFI_AP_H
