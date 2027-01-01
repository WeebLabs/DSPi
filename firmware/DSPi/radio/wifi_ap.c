/*
 * wifi_ap.c: the DSPi's own WPA2 network (SDK-free). wifi_ap.h; ioctl recipe research_wifi.md 2.2.
 */
#include "wifi_ap.h"

#include <string.h>

#define WLC_SET_CHANNEL    30u
#define WLC_SET_DTIMPRD    78u
#define WLC_GET_ASSOCLIST  159u
#define WLC_SET_WSEC_PMK   268u
#define EV_ASSOC_IND       8u
#define EV_REASSOC_IND     10u
#define EV_LINK            16u

#define IF_AP              1u
#define PMK_WAIT_US        3000u
#define UP_TIMEOUT_US      5000000u
#define COUNT_US           3000000u
#define COUNT_MAX          8u

enum { A_BA = 0, A_SSID, A_CHANNEL, A_WSEC, A_MFP, A_AUTH, A_PMK, A_GMODE, A_MRATE, A_DTIM, A_UP, A_WAIT };
enum { Z_DOWN = 0, Z_BA, Z_DONE };

static bool after(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }
static void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static bool set_up(const WifiAp *a) { return a->cfg.key_len != 0; }
static bool has_home(const WifiJoin *w) { return w->enabled && wifi_creds_check(w->creds) == WIFI_R_NONE; }

void wifi_ap_config(WifiAp *a, const WifiApCfg *c, bool automatic, bool changed) {
    static const WifiApCfg none;
    a->cfg = c ? *c : none;
    a->automatic = automatic;
    if (changed && (a->state == WIFI_AP_LEAVING || a->state == WIFI_AP_STARTING || a->state == WIFI_AP_UP)) a->again = true;
}

bool wifi_ap_ask(WifiAp *a, bool on, uint32_t sec) {
    if (on && !set_up(a)) return false;
    a->ask = on ? 1u : 2u;
    a->ask_s = sec;
    return true;
}

void wifi_ap_radio_reset(WifiAp *a) {
    a->out = a->link = a->again = false;
    a->clients = 0;
    a->step = 0;
    if (a->state == WIFI_AP_STARTING || a->state == WIFI_AP_UP) a->state = WIFI_AP_LEAVING;
    if (a->state == WIFI_AP_STOPPING) a->step = Z_DONE;   // nothing left to stop
}

bool wifi_ap_event(WifiAp *a, const RadioEvent *ev) {
    if (ev->ifidx != IF_AP) return false;
    if (ev->type == EV_LINK) a->link = (ev->flags & 1u) != 0;
    return ev->type == EV_ASSOC_IND || ev->type == EV_REASSOC_IND;
}

static void go(WifiAp *a, uint8_t state) {
    a->state = state;
    a->step = 0;
}

static void leave_home(WifiAp *a, WifiJoin *w, uint32_t now) {
    wifi_join_park(w, true, now);
    a->link = a->again = false;
    a->clients = 0;
    go(a, WIFI_AP_LEAVING);
}

static void finish(WifiAp *a, WifiJoin *w, uint32_t sec, uint32_t now) {
    wifi_join_park(w, false, now);
    a->session = a->by_itself = false;
    a->since_s = sec;
    go(a, WIFI_AP_OFF);
}

// One of the three channels that do not overlap, away from the home network's.
static uint8_t pick_channel(const WifiJoin *w) {
    uint8_t c = w->last_channel;
    return c == 0 ? 6u : c <= 5u ? 11u : 1u;
}

static int issue(WifiAp *a, RadioSvc *s) {
    const WifiApCfg *c = &a->cfg;
    uint8_t v[8];
    int r;
    put32(v, IF_AP);                       // the bsscfg index of the bsscfg: and bss iovars
    put32(v + 4, 0);
    switch (a->step) {
    case A_BA:      put32(v, 2); return radio_iovar_set(s, "ampdu_ba_wsize", v, 4);
    case A_SSID:
        put32(v + 4, c->name_len);
        return radio_ioctl_set_parts(s, 0, "bsscfg:ssid", v, 8, c->name, c->name_len, 8 + WIFI_AP_NAME_MAX);
    case A_CHANNEL: put32(v, a->channel); return radio_ioctl_start(s, WLC_SET_CHANNEL, true, v, 4, 0);
    case A_WSEC:    put32(v + 4, 4); return radio_iovar_set(s, "bsscfg:wsec", v, 8);          // AES only
    case A_MFP:     put32(v, 0); r = radio_iovar_set(s, "mfp", v, 4); break;
    case A_AUTH:    put32(v + 4, 0x80); return radio_iovar_set(s, "bsscfg:wpa_auth", v, 8);   // WPA2-PSK only
    case A_PMK: {
        uint8_t h[4] = { c->key_len, 0, 1, 0 };
        r = radio_ioctl_set_parts(s, WLC_SET_WSEC_PMK, NULL, h, 4, c->key, c->key_len, 4 + WIFI_KEY_MAX);
        break;
    }
    case A_GMODE:   put32(v, 1); r = radio_ioctl_start(s, WLC_SET_GMODE, true, v, 4, 0); break;
    case A_MRATE:   put32(v, 22); r = radio_iovar_set(s, "2g_mrate", v, 4); break;            // broadcasts at 11 Mbit/s
    case A_DTIM:    put32(v, 1); r = radio_ioctl_start(s, WLC_SET_DTIMPRD, true, v, 4, 0); break;
    default:        put32(v + 4, 1); return radio_iovar_set(s, "bss", v, 8);
    }
    if (r == RADIO_OK) s->ioctl_if = IF_AP;
    return r;
}

// RADIO_PENDING while ours is out, else its result.
static int collect(WifiAp *a, RadioSvc *s) {
    uint16_t n = 0;
    int32_t st = 0;
    int r = radio_ioctl_poll(s, &n, &st);
    if (r == RADIO_PENDING) return r;
    a->out = false;
    if (r < 0) a->last_status = r == RADIO_ERR_IOCTL ? st : r;
    if (a->state == WIFI_AP_UP && r == RADIO_OK && n >= 4) a->clients = radio_pkt[0];
    return r;
}

static void failed(WifiAp *a) {
    a->fault = ++a->fails >= WIFI_AP_FAILS;
    if (a->fault) a->session = false;
    else a->again = true;
    go(a, WIFI_AP_STOPPING);
}

static void starting(WifiAp *a, RadioSvc *s, uint32_t sec, uint32_t now, int done) {
    if (done < 0) {
        failed(a);
        return;
    }
    if (done) {
        a->step++;
        if (a->step == A_PMK) a->t_us = now + PMK_WAIT_US;   // the radio needs a pause before it takes the key
        if (a->step == A_WAIT) a->t_us = now + UP_TIMEOUT_US;
    }
    if (!a->session || a->again) {
        go(a, WIFI_AP_STOPPING);
        return;
    }
    if (a->step == A_WAIT) {
        if (a->link) {
            a->starts++;
            a->fails = 0;
            a->fault = false;
            a->since_s = sec;
            a->t_us = now;
            go(a, WIFI_AP_UP);
        } else if (after(now, a->t_us)) {
            failed(a);
        }
        return;
    }
    if ((a->step == A_PMK && !after(now, a->t_us)) || !radio_ioctl_idle(s)) return;
    int r = issue(a, s);
    if (r == RADIO_OK) a->out = true;
    else if (r != RADIO_ERR_BUSY) failed(a);
}

static void up(WifiAp *a, WifiJoin *w, RadioSvc *s, uint32_t sec, uint32_t now) {
    if (a->clients) a->since_s = sec;
    if (!a->link) a->again = true;                           // the radio took it down
    if (!a->session || a->again || (has_home(w) && sec - a->since_s >= WIFI_AP_IDLE_S)) {
        go(a, WIFI_AP_STOPPING);
        return;
    }
    if (!after(now, a->t_us) || !radio_ioctl_idle(s)) return;
    uint8_t v[4];
    put32(v, COUNT_MAX);
    if (radio_ioctl_start(s, WLC_GET_ASSOCLIST, false, v, 4, 6u * COUNT_MAX) != RADIO_OK) return;
    s->ioctl_if = IF_AP;
    a->out = true;
    a->t_us = now + COUNT_US;
}

static void stopping(WifiAp *a, WifiJoin *w, RadioSvc *s, uint32_t sec, uint32_t now, int done) {
    if (done) a->step++;                                     // refused or not: it is off then
    if (a->step >= Z_DONE) {
        a->link = false;
        a->clients = 0;
        if (!a->session) {
            finish(a, w, sec, now);
        } else if (a->again) {
            leave_home(a, w, now);
        } else {
            wifi_join_park(w, false, now);
            a->since_s = sec;
            go(a, WIFI_AP_HOME);
        }
        return;
    }
    if (!radio_ioctl_idle(s)) return;
    uint8_t v[8];
    put32(v, a->step == Z_DOWN ? IF_AP : 8u);
    put32(v + 4, 0);
    int r = a->step == Z_DOWN ? radio_iovar_set(s, "bss", v, 8) : radio_iovar_set(s, "ampdu_ba_wsize", v, 4);
    if (r == RADIO_OK) a->out = true;
}

void wifi_ap_poll(WifiAp *a, WifiJoin *w, RadioSvc *s, uint32_t sec, bool home, uint32_t now) {
    if (s->quiesced || radio_svc_pause_running(s)) return;
    int done = 0;                                            // 0 nothing came back, 1 fine, below 0 refused
    if (a->out) {
        done = collect(a, s);
        if (done == RADIO_PENDING) return;
        if (done == RADIO_OK) done = 1;
        else if (done == RADIO_ERR_CREDIT) done = 0;         // never sent: the same step again
    }
    if (a->ask && sec - a->ask_s >= WIFI_AP_ASK_S) {
        bool on = a->ask == 1u;
        a->ask = 0;
        a->fails = 0;
        if (on && (a->state == WIFI_AP_OFF || a->state == WIFI_AP_HOME) && set_up(a)) {
            a->session = true;
            leave_home(a, w, now);
        } else if (on) {
            a->session = set_up(a);
            if (a->state == WIFI_AP_STOPPING) a->again = true;
        } else {
            a->session = false;
        }
        a->by_itself = false;
    }
    if (!set_up(a)) a->session = false;
    switch (a->state) {
    case WIFI_AP_OFF:
        // Only a home network that is wanted can be missed. With none stored our network is the only way in.
        if (home || !a->automatic || !w->enabled || !set_up(a)) a->since_s = sec;
        else if (sec - a->since_s >= (has_home(w) ? WIFI_AP_AWAY_S : WIFI_AP_NONE_S)) {
            a->session = a->by_itself = true;
            a->fails = 0;
            leave_home(a, w, now);
        }
        return;
    case WIFI_AP_LEAVING:
        if (!a->session) {
            finish(a, w, sec, now);
        } else if (wifi_join_parked(w)) {
            a->again = false;
            a->channel = pick_channel(w);
            go(a, WIFI_AP_STARTING);
        }
        return;
    case WIFI_AP_STARTING:
        starting(a, s, sec, now, done);
        return;
    case WIFI_AP_UP:
        up(a, w, s, sec, now);
        return;
    case WIFI_AP_STOPPING:
        stopping(a, w, s, sec, now, done);
        return;
    default:   // WIFI_AP_HOME
        if (home || !a->session) finish(a, w, sec, now);
        else if (sec - a->since_s >= WIFI_AP_HOME_S) leave_home(a, w, now);
        return;
    }
}
