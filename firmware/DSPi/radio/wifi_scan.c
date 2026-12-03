/*
 * wifi_scan.c: one stepped escan with results kept in a caller-owned table (SDK-free).
 * Request and result layout: research_wifi.md 1.6; design: current_architecture.md, Wi-Fi scan.
 */
#include "wifi_scan.h"

#include <string.h>

#define EV_ESCAN_RESULT   69u
#define ESCAN_PARTIAL     8u       // one result; 0 is the final event, anything else an abort
#define ESCAN_PARAMS_LEN  76u
#define ESCAN_HDR         12u      // buflen, version, sync id, BSS count
#define BSS_MIN           128u     // wl_bss_info fixed part
#define IE_RSN            48u
#define IE_VENDOR         221u

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

void wifi_scan_start(WifiScan *s, WifiScanEntry *tab, uint8_t cap, const uint8_t *ssid) {
    bool out = s->out;
    uint16_t id = s->sync_id;
    memset(s, 0, sizeof *s);
    s->out = out;
    s->sync_id = id;
    s->tab = tab;
    s->cap = tab ? cap : 0;
    s->ssid = ssid;
    s->state = WIFI_SCAN_WAITING;
}

void wifi_scan_stop(WifiScan *s) {
    s->tab = NULL;
    s->ssid = NULL;
    s->cap = 0;
    s->n = 0;
    s->state = WIFI_SCAN_IDLE;
}

void wifi_scan_radio_reset(WifiScan *s) {
    s->out = false;
    if (wifi_scan_busy(s)) {
        s->state = WIFI_SCAN_FAILED;
        s->status = RADIO_ERR_TIMEOUT;
    }
}

// escan parameters: version 1, action 1 (start), sync id, SSID object, broadcast BSSID,
// BSS type 2 (any), active scan, then -1 for every probe and dwell time (firmware defaults).
static int send_escan(WifiScan *s, RadioSvc *svc) {
    uint8_t p[ESCAN_PARAMS_LEN];
    memset(p, 0, sizeof p);
    wr32(p, 1);
    p[4] = 1;
    p[6] = (uint8_t)s->sync_id;
    p[7] = (uint8_t)(s->sync_id >> 8);
    if (s->ssid && s->ssid[0] && s->ssid[0] <= 32) {
        wr32(p + 8, s->ssid[0]);
        memcpy(p + 12, s->ssid + 1, s->ssid[0]);
    }
    memset(p + 44, 0xFF, 6);
    p[50] = 2;
    for (int i = 0; i < 4; i++) wr32(p + 52 + 4 * i, 0xFFFFFFFFu);
    return radio_iovar_set(svc, "escan", p, sizeof p);
}

void wifi_scan_poll(WifiScan *s, RadioSvc *svc, bool go, uint32_t now) {
    if (s->out) {
        int32_t st = 0;
        int r = radio_ioctl_poll(svc, NULL, &st);
        if (r == RADIO_PENDING) return;
        s->out = false;
        if (r < 0 && s->state == WIFI_SCAN_RUNNING) {
            s->status = r == RADIO_ERR_IOCTL ? st : r;
            s->state = WIFI_SCAN_FAILED;
        }
        return;
    }
    if (s->state == WIFI_SCAN_RUNNING && (int32_t)(now - s->t0_us) >= (int32_t)WIFI_SCAN_RUN_US) {
        s->status = RADIO_ERR_TIMEOUT;
        s->ms = (now - s->t0_us) / 1000u;
        s->state = WIFI_SCAN_FAILED;
        return;
    }
    if (s->state != WIFI_SCAN_WAITING || !go || !radio_ioctl_idle(svc)) return;
    s->sync_id++;
    int r = send_escan(s, svc);
    if (r == RADIO_ERR_BUSY) return;
    if (r < 0) {
        s->status = r;
        s->state = WIFI_SCAN_FAILED;
        return;
    }
    s->out = true;
    s->t0_us = now;
    s->state = WIFI_SCAN_RUNNING;
}

// Merges cipher suite 00-0F-AC (RSN) or 00-50-F2 (WPA) type t into the flags.
static uint8_t cipher_bits(const uint8_t *suite, const uint8_t *oui, bool group) {
    if (memcmp(suite, oui, 3) != 0) return 0;
    if (suite[3] == 2) return group ? WIFI_SCAN_G_TKIP : WIFI_SCAN_P_TKIP;
    if (suite[3] == 4) return group ? WIFI_SCAN_G_AES : WIFI_SCAN_P_AES;
    return 0;
}

// RSN body (after the version) or WPA body (after OUI, type and version): group, pairwise, AKMs.
static void parse_suites(const uint8_t *p, uint32_t n, const uint8_t *oui, bool rsn, WifiScanEntry *e) {
    if (n < 4) return;
    e->cipher |= cipher_bits(p, oui, true);
    p += 4; n -= 4;
    if (n < 2) return;
    uint32_t pc = rd16(p);
    p += 2; n -= 2;
    for (; pc && n >= 4; pc--, p += 4, n -= 4) e->cipher |= cipher_bits(p, oui, false);
    if (pc || n < 2) return;
    uint32_t ac = rd16(p);
    p += 2; n -= 2;
    for (; ac && n >= 4; ac--, p += 4, n -= 4) {
        if (memcmp(p, oui, 3) != 0) continue;
        uint8_t t = p[3];
        // AKM types: 1, 3, 5 are 802.1X; 2, 4, 6 PSK; 8, 9, 24, 25 SAE.
        if (t == 1 || t == 3 || t == 5) e->sec |= WIFI_SCAN_ENTERPRISE;
        else if (t == 2 || t == 4 || t == 6) e->sec |= rsn ? WIFI_SCAN_WPA2 : WIFI_SCAN_WPA;
        else if (rsn && (t == 8 || t == 9 || t == 24 || t == 25)) e->sec |= WIFI_SCAN_WPA3;
    }
}

bool wifi_scan_parse(const uint8_t *d, uint16_t n, uint32_t datalen, WifiScanEntry *e) {
    static const uint8_t k_rsn_oui[3] = { 0x00, 0x0F, 0xAC };
    static const uint8_t k_wpa_oui[4] = { 0x00, 0x50, 0xF2, 0x01 };
    if (n < ESCAN_HDR + BSS_MIN || rd16(d + 10) == 0) return false;
    const uint8_t *b = d + ESCAN_HDR;
    uint32_t have = (uint32_t)n - ESCAN_HDR;
    uint32_t len = rd32(b + 4), ie_off = rd16(b + 116), ie_len = rd32(b + 120);
    if (len < BSS_MIN || ie_off < BSS_MIN || ie_off + ie_len > len || b[18] > 32) return false;
    memset(e, 0, sizeof *e);
    e->ssid_len = b[18];
    memcpy(e->ssid, b + 19, e->ssid_len);
    memcpy(e->bssid, b + 8, 6);
    e->channel = b[88] ? b[88] : (uint8_t)rd16(b + 72);
    int16_t rssi = (int16_t)rd16(b + 78);
    e->rssi = (int8_t)(rssi < -128 ? -128 : rssi > 0 ? 0 : rssi);
    e->seen = 1;
    if (rd16(b + 16) & 0x0010u) e->sec |= WIFI_SCAN_PRIVACY;
    uint32_t end = ie_off + ie_len;
    if (end > have || ESCAN_HDR + len > datalen) {
        e->sec |= WIFI_SCAN_CUT;
        if (end > have) end = have;
    }
    for (uint32_t i = ie_off; i + 2 <= end;) {
        uint8_t id = b[i], l = b[i + 1];
        if (i + 2 + l > end) {
            e->sec |= WIFI_SCAN_CUT;
            break;
        }
        const uint8_t *v = b + i + 2;
        if (id == IE_RSN && l >= 2)
            parse_suites(v + 2, (uint32_t)l - 2, k_rsn_oui, true, e);
        else if (id == IE_VENDOR && l >= 6 && memcmp(v, k_wpa_oui, 4) == 0)
            parse_suites(v + 6, (uint32_t)l - 6, k_wpa_oui, false, e);
        i += 2u + l;
    }
    return true;
}

// Same BSSID: merge. Table full: replace the weakest entry when the new one is stronger.
static void keep(WifiScan *s, const WifiScanEntry *e) {
    uint8_t weakest = 0;
    for (uint8_t i = 0; i < s->n; i++) {
        WifiScanEntry *t = &s->tab[i];
        if (memcmp(t->bssid, e->bssid, 6) == 0) {
            if (e->rssi > t->rssi) t->rssi = e->rssi;
            // A complete parse wins over a cut one.
            if ((t->sec & WIFI_SCAN_CUT) && !(e->sec & WIFI_SCAN_CUT)) {
                t->sec = e->sec;
                t->cipher = e->cipher;
            } else if ((t->sec & WIFI_SCAN_CUT) || !(e->sec & WIFI_SCAN_CUT)) {
                t->sec |= e->sec & (uint8_t)~WIFI_SCAN_CUT;
                t->cipher |= e->cipher;
            }
            if (!t->ssid_len && e->ssid_len) {
                t->ssid_len = e->ssid_len;
                memcpy(t->ssid, e->ssid, e->ssid_len);
            }
            if (t->seen < 255) t->seen++;
            return;
        }
        if (t->rssi < s->tab[weakest].rssi) weakest = i;
    }
    if (s->n < s->cap) {
        s->tab[s->n++] = *e;
        return;
    }
    s->dropped++;
    if (s->n && e->rssi > s->tab[weakest].rssi) s->tab[weakest] = *e;
}

void wifi_scan_event(WifiScan *s, const RadioEvent *ev, uint32_t now) {
    if (ev->type != EV_ESCAN_RESULT || s->state != WIFI_SCAN_RUNNING || ev->ifidx != 0) return;
    // A stopped scan runs on in the radio: its events carry the older sync id.
    if (ev->data_len >= 10 && rd16(ev->data + 8) != s->sync_id) return;
    if (ev->status == ESCAN_PARTIAL) {
        WifiScanEntry e;
        s->heard++;
        if (!wifi_scan_parse(ev->data, ev->data_len, ev->datalen, &e)) s->dropped++;
        else if (s->tab) keep(s, &e);
        return;
    }
    s->status = (int32_t)ev->status;
    s->ms = (now - s->t0_us) / 1000u;
    s->state = ev->status == 0 ? WIFI_SCAN_DONE : WIFI_SCAN_FAILED;
}
