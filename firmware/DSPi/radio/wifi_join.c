/*
 * wifi_join.c: station join, outcome rules, reconnect and back-off (SDK-free).
 * Sequence: research_wifi.md 1.6; outcomes 1.8; reconnect 1.9.
 */
#include "wifi_join.h"
#include "radio_ram.h"

#include <string.h>

#define WLC_SET_INFRA     20u
#define WLC_SET_AUTH      22u
#define WLC_GET_BSSID     23u
#define WLC_SET_SSID      26u
#define WLC_GET_CHANNEL   29u
#define WLC_DISASSOC      52u
#define WLC_GET_RSSI      127u
#define WLC_SET_WSEC      134u
#define WLC_SET_WPA_AUTH  165u
#define WLC_SET_WSEC_PMK  268u

#define EV_SET_SSID       0u
#define EV_AUTH           3u
#define EV_DEAUTH_IND     6u
#define EV_DISASSOC_IND   12u
#define EV_LINK           16u
#define EV_PSK_SUP        46u

#define WJ_EV_SSID_OK     0x01u
#define WJ_EV_AUTH_OK     0x02u
#define WJ_EV_LINK_UP     0x04u
#define WJ_EV_KEYED       0x08u

#define WJ_OUT            0x80u    // step flag: its ioctl is out
#define PMK_WAIT_US       3000u    // the radio needs a pause before it takes the key
#define SUP_WPA_TMO_MS    2500u
#define LINK_ERR_LIMIT    2u

// Join script. Every step is one ioctl; skipped steps cost nothing.
enum { J_DISASSOC = 0, J_WSEC, J_SUP_WPA, J_EAPVER, J_TMO, J_PMK, J_SAE, J_INFRA, J_AUTH, J_MFP,
       J_WPA_AUTH, J_SSID, J_WAIT };
// Link queries while JOINED.
enum { Q_BSSID = 0, Q_CHANNEL, Q_RSSI };

static bool after(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

static void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

uint8_t wifi_creds_check(const WifiCreds *c) {
    if (!c || c->ssid_len == 0 || c->ssid_len > WIFI_SSID_MAX || c->security == WIFI_SEC_AUTO ||
        c->security >= WIFI_SEC_COUNT)
        return WIFI_R_BAD_CONFIG;
    if (c->security == WIFI_SEC_OPEN) return c->key_kind == WIFI_KEY_NONE ? WIFI_R_NONE : WIFI_R_BAD_CONFIG;
    if (c->key_kind == WIFI_KEY_PASSPHRASE) {
        if (c->key_len < WIFI_PASS_MIN || c->key_len > WIFI_PASS_MAX) return WIFI_R_BAD_CONFIG;
        for (uint8_t i = 0; i < c->key_len; i++)
            if (c->key[i] < 0x20 || c->key[i] > 0x7E) return WIFI_R_BAD_CONFIG;
        return WIFI_R_NONE;
    }
    // SAE derives its keys from the password, so WPA3 needs the passphrase itself.
    if (c->key_kind == WIFI_KEY_PMK && c->key_len == WIFI_PMK_LEN && c->security == WIFI_SEC_WPA2)
        return WIFI_R_NONE;
    return WIFI_R_BAD_CONFIG;
}

static void enter(WifiJoin *w, uint8_t state, uint32_t now) {
    w->state = state;
    w->state_us = now;
}

static bool can_run(const WifiJoin *w) {
    return w->enabled && w->creds && wifi_creds_check(w->creds) == WIFI_R_NONE;
}

// Idle state for the current settings: OFF, FAILED on bad settings, or waiting for the radio.
static void settle(WifiJoin *w, uint32_t now) {
    w->step = 0;
    if (!w->enabled || !w->creds) {
        enter(w, WIFI_ST_OFF, now);
    } else if (wifi_creds_check(w->creds) != WIFI_R_NONE) {
        w->reason = WIFI_R_BAD_CONFIG;
        enter(w, WIFI_ST_FAILED, now);
    } else {
        enter(w, WIFI_ST_WAIT_RADIO, now);
    }
}

void wifi_join_init(WifiJoin *w) {
    memset(w, 0, sizeof *w);
}

void wifi_join_set(WifiJoin *w, const WifiCreds *c, bool enabled, uint32_t now) {
    if (w->step & WJ_OUT) w->orphan = true;
    if (w->configured || w->state == WIFI_ST_JOINING || w->state == WIFI_ST_JOINED) w->leave = true;
    w->configured = false;
    w->creds = c;
    w->enabled = enabled;
    w->auth_fails = 0;
    w->retry_n = 0;
    w->attempts = 0;
    w->reason = WIFI_R_NONE;
    w->rssi = 0;
    w->channel = 0;
    memset(w->bssid, 0, sizeof w->bssid);
    settle(w, now);
}

void wifi_join_radio_reset(WifiJoin *w, uint32_t now) {
    bool was_joined = w->state == WIFI_ST_JOINED;
    w->configured = false;
    w->orphan = false;        // the service was reset with the radio
    w->leave = false;
    w->rssi = 0;
    if (was_joined) {
        w->losses++;
        w->reason = WIFI_R_RADIO;
    }
    if (w->state != WIFI_ST_FAILED) settle(w, now);
    w->step = 0;
}

static void note_fail(WifiJoin *w, uint8_t reason, int32_t status) {
    if (w->outcome == WIFI_R_NONE) {
        w->outcome = reason;
        w->last_status = status;
    }
}

void wifi_join_event(void *ctx, const RadioEvent *ev) {
    WifiJoin *w = ctx;
    if (ev->ifidx != 0) return;
    w->ev_type = (uint8_t)ev->type;
    w->ev_status = (uint8_t)ev->status;
    w->ev_reason = (uint16_t)ev->reason;
    bool joining = w->state == WIFI_ST_JOINING && (w->step & ~WJ_OUT) >= J_SSID;
    bool joined = w->state == WIFI_ST_JOINED;
    if (!joining && !joined) return;
    int32_t st = (int32_t)ev->status;
    switch (ev->type) {
    case EV_SET_SSID:
        if (!joining) break;
        if (ev->status == 0) w->ev |= WJ_EV_SSID_OK;
        else note_fail(w, ev->status == 3 ? WIFI_R_NOT_FOUND : WIFI_R_JOIN_FAILED, st);
        break;
    case EV_AUTH:
        // Status 2 and 5 are no answer from the AP (it restarts, or is at the edge of its range), so
        // no key was checked. Which status a wrong WPA3 password gives has not been measured.
        if (ev->status == 0) w->ev |= WJ_EV_AUTH_OK;
        else if (ev->status != 6 && joining)
            note_fail(w, ev->status == 2 || ev->status == 5 ? WIFI_R_JOIN_FAILED : WIFI_R_HANDSHAKE, st);
        break;
    case EV_LINK:
        if ((ev->flags & 1u) && ev->status == 0) w->ev |= WJ_EV_LINK_UP;
        else if (joined) note_fail(w, WIFI_R_LINK_LOST, st);
        else w->ev &= (uint8_t)~WJ_EV_LINK_UP;
        break;
    case EV_PSK_SUP:
        // Status 4 is no first handshake message from the AP (busy air, edge of cell): a key
        // never checked, so it must not count towards AUTH_FAILED.
        if (ev->status == 6) w->ev |= WJ_EV_KEYED;
        else if (joining && ev->status == 4) note_fail(w, WIFI_R_JOIN_FAILED, st);
        else if (joining && (ev->status == 8 || ev->status == 10 || ev->status == 7))
            note_fail(w, WIFI_R_HANDSHAKE, st);
        break;
    case EV_DEAUTH_IND:
    case EV_DISASSOC_IND:
        // Reason 2 right after the handshake is the usual sign of a wrong passphrase.
        if (joined) note_fail(w, ev->reason == 2 ? WIFI_R_HANDSHAKE : WIFI_R_LINK_LOST, (int32_t)ev->reason);
        else if (joining) note_fail(w, ev->reason == 2 ? WIFI_R_HANDSHAKE : WIFI_R_JOIN_FAILED,
                                    (int32_t)ev->reason);
        break;
    default:
        break;
    }
}

static void begin_attempt(WifiJoin *w, uint32_t now) {
    w->ev = 0;
    w->outcome = WIFI_R_NONE;
    w->attempts++;
    w->t0_us = now;
    w->t_us = now;
    w->step = w->configured ? J_SSID : J_DISASSOC;
    enter(w, WIFI_ST_JOINING, now);
}

static void retry_later(WifiJoin *w, uint8_t reason, uint32_t now) {
    w->reason = reason;
    w->step = 0;
    if (reason != WIFI_R_HANDSHAKE) {
        w->auth_fails = 0;
    } else if (w->auth_fails + 1u >= WIFI_AUTH_FAIL_LIMIT) {
        w->auth_fails = WIFI_AUTH_FAIL_LIMIT;
        w->reason = WIFI_R_AUTH_FAILED;
        w->configured = false;
        w->t_us = now + WIFI_FAILED_RETRY_US;
        enter(w, WIFI_ST_FAILED, now);
        return;
    } else {
        w->auth_fails++;
    }
    uint32_t s = 1u << (w->retry_n < 5 ? w->retry_n : 5);
    if (s > WIFI_RETRY_MAX_S) s = WIFI_RETRY_MAX_S;
    if (w->retry_n < 8) w->retry_n++;
    w->t_us = now + s * 1000000u;
    // A timed-out attempt may still run in the chip: start the next one from scratch.
    if (reason == WIFI_R_TIMEOUT || reason == WIFI_R_IOCTL || reason == WIFI_R_JOIN_FAILED) w->configured = false;
    enter(w, WIFI_ST_RETRY_WAIT, now);
}

static bool secured(const WifiCreds *c) { return c->security != WIFI_SEC_OPEN; }
static bool uses_pmk(const WifiCreds *c) { return c->security == WIFI_SEC_WPA2 || c->security == WIFI_SEC_WPA2_WPA3; }
static bool uses_sae(const WifiCreds *c) { return c->security == WIFI_SEC_WPA3 || c->security == WIFI_SEC_WPA2_WPA3; }

static bool step_needed(const WifiJoin *w, uint8_t step) {
    const WifiCreds *c = w->creds;
    switch (step) {
    case J_DISASSOC: return w->attempts > 1 || w->joins || w->losses;
    case J_EAPVER:
    case J_TMO:      return secured(c);
    case J_PMK:      return uses_pmk(c);
    case J_SAE:      return uses_sae(c);
    default:         return true;
    }
}

// Issues the ioctl of the current step. Returns a RADIO_* result.
static int issue(WifiJoin *w, RadioSvc *s) {
    const WifiCreds *c = w->creds;
    uint8_t v[8];
    put32(v, 0);
    uint32_t x;
    switch (w->step) {
    case J_DISASSOC:
        return radio_ioctl_start(s, WLC_DISASSOC, true, NULL, 0, 0);
    case J_WSEC:
        put32(v, secured(c) ? 4u : 0u);   // AES
        return radio_ioctl_start(s, WLC_SET_WSEC, true, v, 4, 0);
    case J_SUP_WPA:
        put32(v + 4, secured(c) ? 1u : 0u);
        return radio_iovar_set(s, "bsscfg:sup_wpa", v, 8);
    case J_EAPVER:
        put32(v + 4, 0xFFFFFFFFu);
        return radio_iovar_set(s, "bsscfg:sup_wpa2_eapver", v, 8);
    case J_TMO:
        put32(v + 4, SUP_WPA_TMO_MS);
        return radio_iovar_set(s, "bsscfg:sup_wpa_tmo", v, 8);
    case J_PMK: {
        // wsec_pmk: u16 key length, u16 flags (1: passphrase the radio hashes), 64 key bytes.
        uint8_t h[4] = { c->key_len, 0, c->key_kind == WIFI_KEY_PASSPHRASE ? 1u : 0u, 0 };
        return radio_ioctl_set_parts(s, WLC_SET_WSEC_PMK, NULL, h, 4, c->key, WIFI_KEY_MAX, 4 + WIFI_KEY_MAX);
    }
    case J_SAE: {
        uint8_t h[2] = { c->key_len, 0 };
        return radio_ioctl_set_parts(s, 0, "sae_password", h, 2, c->key, c->key_len, 130);
    }
    case J_INFRA:
        put32(v, 1);
        return radio_ioctl_start(s, WLC_SET_INFRA, true, v, 4, 0);
    case J_AUTH:
        put32(v, uses_sae(c) ? 3u : 0u);
        return radio_ioctl_start(s, WLC_SET_AUTH, true, v, 4, 0);
    case J_MFP:
        x = c->security == WIFI_SEC_WPA3 ? 2u : secured(c) ? 1u : 0u;
        put32(v, x);
        return radio_iovar_set(s, "mfp", v, 4);
    case J_WPA_AUTH:
        x = uses_sae(c) ? 0x40000u : c->security == WIFI_SEC_WPA2 ? 0x80u : 0u;
        put32(v, x);
        return radio_ioctl_start(s, WLC_SET_WPA_AUTH, true, v, 4, 0);
    case J_SSID:
        put32(v, c->ssid_len);
        return radio_ioctl_set_parts(s, WLC_SET_SSID, NULL, v, 4, c->ssid, c->ssid_len, 4 + WIFI_SSID_MAX);
    default:
        return RADIO_ERR_ARG;
    }
}

static void joined(WifiJoin *w, uint32_t now) {
    w->state_us = now;
    w->join_ms = (now - w->t0_us) / 1000u;
    w->joins++;
    w->auth_fails = 0;
    w->retry_n = 0;
    w->reason = WIFI_R_NONE;
    w->outcome = WIFI_R_NONE;
    w->link_errs = 0;
    w->poll_i = Q_BSSID;
    w->t_us = now;
    w->step = 0;
    w->state = WIFI_ST_JOINED;
}

// JOINING: run the script, then wait for the outcome.
static void poll_joining(WifiJoin *w, RadioSvc *s, uint32_t now) {
    if (w->step & WJ_OUT) {
        uint16_t n;
        int32_t st = 0;
        int r = radio_ioctl_poll(s, &n, &st);
        if (r == RADIO_PENDING) return;
        uint8_t step = (uint8_t)(w->step & ~WJ_OUT);
        // Disassociating while not associated is refused; that is fine.
        if (r < 0 && step != J_DISASSOC) {
            w->last_status = r == RADIO_ERR_IOCTL ? st : r;
            retry_later(w, WIFI_R_IOCTL, now);
            return;
        }
        w->step = (uint8_t)(step + 1);
        if (w->step == J_PMK || w->step == J_SAE) w->t_us = now + PMK_WAIT_US;
        if (w->step == J_WAIT) {
            w->configured = true;
            w->t_us = now + WIFI_ATTEMPT_US;
        }
        return;
    }
    if (w->step < J_WAIT) {
        while (w->step < J_WAIT && !step_needed(w, w->step)) w->step++;
        if (w->step == J_WAIT) return;
        if (!after(now, w->t_us) || !radio_ioctl_idle(s)) return;
        int r = issue(w, s);
        if (r == RADIO_ERR_BUSY) return;
        if (r < 0) {
            w->last_status = r;
            retry_later(w, WIFI_R_IOCTL, now);
            return;
        }
        w->step |= WJ_OUT;
        return;
    }
    if (w->outcome != WIFI_R_NONE) {
        retry_later(w, w->outcome, now);
        return;
    }
    uint8_t need = WJ_EV_LINK_UP | (secured(w->creds) ? WJ_EV_KEYED : WJ_EV_SSID_OK);
    if ((w->ev & need) == need) {
        joined(w, now);
        return;
    }
    if (after(now, w->t_us)) retry_later(w, WIFI_R_TIMEOUT, now);
}

// JOINED: one link query at a time; a lost link goes back to joining.
static void poll_joined(WifiJoin *w, RadioSvc *s, uint32_t now) {
    if (w->step & WJ_OUT) {
        uint16_t n = 0;
        int32_t st = 0;
        int r = radio_ioctl_poll(s, &n, &st);
        if (r == RADIO_PENDING) return;
        uint8_t q = (uint8_t)(w->step & ~WJ_OUT);
        w->step = 0;
        if (r == RADIO_ERR_CREDIT) {
            // Not sent: a flood held the radio's credit. Says nothing about the link.
        } else if (r < 0) {
            // A BSSID query refused twice means the radio left the network and the event was missed.
            if (q == Q_BSSID && ++w->link_errs >= LINK_ERR_LIMIT && w->outcome == WIFI_R_NONE) {
                w->outcome = WIFI_R_LINK_LOST;
                w->last_status = r == RADIO_ERR_IOCTL ? st : r;
                w->configured = false;
            }
        } else if (q == Q_BSSID && n >= 6) {
            memcpy(w->bssid, radio_pkt, 6);
            w->link_errs = 0;
        } else if (q == Q_CHANNEL && n >= 4) {
            w->channel = (uint8_t)get32(radio_pkt);
        } else if (q == Q_RSSI && n >= 4) {
            w->rssi = (int8_t)(int32_t)get32(radio_pkt);
        }
    }
    if (w->outcome != WIFI_R_NONE) {
        w->losses++;
        w->retry_n = 0;
        w->rssi = 0;
        uint8_t why = w->outcome == WIFI_R_HANDSHAKE ? WIFI_R_LINK_LOST : w->outcome;
        w->outcome = WIFI_R_NONE;
        retry_later(w, why, now);
        return;
    }
    if (!after(now, w->t_us) || !radio_ioctl_idle(s)) return;
    uint8_t q = w->poll_i;
    static const uint8_t cmd[3] = { WLC_GET_BSSID, WLC_GET_CHANNEL, WLC_GET_RSSI };
    static const uint8_t len[3] = { 6, 12, 4 };
    if (radio_ioctl_start(s, cmd[q], false, NULL, 0, len[q]) != RADIO_OK) return;
    w->step = (uint8_t)(q | WJ_OUT);
    // After joining: BSSID, channel and RSSI back to back, then BSSID and RSSI in turn.
    if (q == Q_RSSI) {
        w->poll_i = Q_BSSID;
        w->t_us = now + WIFI_LINK_POLL_US;
    } else if (q == Q_BSSID && w->channel) {
        w->poll_i = Q_RSSI;
        w->t_us = now + WIFI_LINK_POLL_US;
    } else {
        w->poll_i = (uint8_t)(q + 1);
        w->t_us = now;
    }
}

// Clean-up before any new work: the orphaned answer first, then the disassociation.
static bool poll_cleanup(WifiJoin *w, RadioSvc *s) {
    if (w->orphan || (w->leave && (w->step & WJ_OUT))) {
        if (radio_ioctl_poll(s, NULL, NULL) == RADIO_PENDING) return true;
        if (!w->orphan) w->leave = false;
        w->orphan = false;
        w->step = 0;
        return true;
    }
    if (!w->leave) return false;
    if (radio_ioctl_idle(s) && radio_ioctl_start(s, WLC_DISASSOC, true, NULL, 0, 0) == RADIO_OK)
        w->step = J_DISASSOC | WJ_OUT;
    return true;
}

// wifi_join_poll() could act now. JOINING and WAIT_RADIO are short and always polled.
bool RADIO_HOT_RAM(wifi_join_due)(const WifiJoin *w, uint32_t now) {
    if (w->orphan || w->leave) return true;
    switch (w->state) {
    case WIFI_ST_WAIT_RADIO:
    case WIFI_ST_JOINING:
        return true;
    case WIFI_ST_RETRY_WAIT:
        return after(now, w->t_us);
    case WIFI_ST_FAILED:
        return w->reason == WIFI_R_AUTH_FAILED && after(now, w->t_us);
    case WIFI_ST_JOINED:
        return (w->step & WJ_OUT) || w->outcome != WIFI_R_NONE || after(now, w->t_us);
    default:
        return false;
    }
}

bool wifi_join_owed(const WifiJoin *w, uint32_t now) {
    return (w->state == WIFI_ST_WAIT_RADIO && can_run(w)) ||
           ((w->state == WIFI_ST_RETRY_WAIT || (w->state == WIFI_ST_FAILED && w->reason == WIFI_R_AUTH_FAILED)) && after(now, w->t_us));
}

void wifi_join_poll(WifiJoin *w, RadioSvc *s, uint32_t now) {
    // A bench pause run or a flash quiesce owns the ioctl engine.
    if (s->quiesced || radio_svc_pause_running(s)) return;
    if (poll_cleanup(w, s)) return;
    switch (w->state) {
    case WIFI_ST_WAIT_RADIO:
        if (!w->hold && can_run(w)) begin_attempt(w, now);
        return;
    case WIFI_ST_FAILED:
        if (w->reason != WIFI_R_AUTH_FAILED) return;   // bad settings
        // fall through
    case WIFI_ST_RETRY_WAIT:
        if (!w->hold && after(now, w->t_us)) begin_attempt(w, now);
        return;
    case WIFI_ST_JOINING:
        poll_joining(w, s, now);
        return;
    case WIFI_ST_JOINED:
        poll_joined(w, s, now);
        return;
    default:
        return;
    }
}
