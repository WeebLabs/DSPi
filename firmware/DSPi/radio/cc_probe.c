/*
 * cc_probe.c: bench readout of the Wi-Fi regulatory domain in use (DSPI_RADIO_BENCH only, SDK-free).
 */
#include "cc_probe.h"

#include <string.h>

#define WLC_GET_VALID_CHANNELS 217u
#define STEP_OUT   0x80u
#define VALID_RESP 260u           // the firmware wants room for WL_NUMCHANNELS (64) entries
#define CC_DRIVER_ERR 1000       // a driver result is stored as RADIO_ERR_* - 1000, apart from radio statuses

enum { S_COUNTRY = 0, S_VALID, S_CHAN0, S_QTXPOWER = S_CHAN0 + CC_PROBE_CHANS, S_EXTRA, S_DONE };

static const uint8_t k_chans[CC_PROBE_CHANS] = { 1, 6, 11, 12, 13, 14 };

static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

void cc_probe_arm(CcProbe *p, const char extra[24]) {
    memset(p, 0, sizeof *p);
    memcpy(p->extra_name, extra, sizeof p->extra_name);
    p->extra_name[sizeof p->extra_name - 1] = '\0';
    p->state = 1;
}

bool cc_probe_due(const CcProbe *p) { return p->state == 1 || p->state == 2; }

// A GET with a parameter: name, NUL, then the value.
static int get_var(RadioSvc *s, const char *name, const void *arg, uint16_t alen, uint16_t resp) {
    uint8_t q[40] = { 0 };
    size_t n = strlen(name) + 1u;
    memcpy(q, name, n);
    memcpy(q + n, arg, alen);
    return radio_ioctl_start(s, WLC_GET_VAR, false, q, (uint16_t)(n + alen), resp);
}

static int start(CcProbe *p, RadioSvc *s, uint8_t k) {
    static const uint8_t zero4[4];
    if (k == S_COUNTRY) return get_var(s, "country", zero4, 0, 12);
    if (k == S_VALID) return radio_ioctl_start(s, WLC_GET_VALID_CHANNELS, false, NULL, 0, VALID_RESP);
    if (k < S_QTXPOWER) {
        uint8_t ch[4] = { k_chans[k - S_CHAN0], 0, 0, 0 };
        return get_var(s, "per_chan_info", ch, 4, 4);
    }
    if (k == S_QTXPOWER) return get_var(s, "qtxpower", zero4, 0, 4);
    return get_var(s, p->extra_name, zero4, 0, CC_PROBE_EXTRA);
}

static void take(CcProbe *p, uint8_t k, uint16_t n) {
    const uint8_t *r = radio_pkt;
    if (k == S_COUNTRY) {
        memcpy(p->country, r, n < 12u ? n : 12u);
    } else if (k == S_VALID && n >= 4u) {
        uint32_t c = get32(r);
        if (c > (n - 4u) / 4u) c = (n - 4u) / 4u;
        p->nvalid = (uint8_t)(c > 255u ? 255u : c);
        for (uint32_t i = 0; i < c && i < CC_PROBE_LIST; i++) p->valid[i] = (uint8_t)get32(r + 4u + 4u * i);
    } else if (k >= S_CHAN0 && k < S_QTXPOWER && n >= 4u) {
        p->chan[k - S_CHAN0] = get32(r);
    } else if (k == S_QTXPOWER && n >= 4u) {
        p->qtxpower = get32(r);
    } else if (k == S_EXTRA) {
        p->extra_len = n < CC_PROBE_EXTRA ? n : (uint16_t)CC_PROBE_EXTRA;
        memcpy(p->extra, r, p->extra_len);
    }
}

void cc_probe_poll(CcProbe *p, RadioSvc *s) {
    if (p->state == 1) {
        p->state = 2;
        p->step = S_COUNTRY;
    }
    if (p->state != 2) return;
    if (p->step & STEP_OUT) {
        uint16_t n = 0;
        int32_t st = 0;
        int r = radio_ioctl_poll(s, &n, &st);
        if (r == RADIO_PENDING) return;
        uint8_t k = (uint8_t)(p->step & ~STEP_OUT);
        p->st[k] = r == RADIO_OK ? 0 : r == RADIO_ERR_IOCTL ? st : r - CC_DRIVER_ERR;
        if (r == RADIO_OK) take(p, k, n);
        p->step = (uint8_t)(k + 1u);
    }
    if (p->step == S_EXTRA && !p->extra_name[0]) p->step = S_DONE;
    if (p->step >= S_DONE) {
        p->state = 3;
        return;
    }
    if (!radio_ioctl_idle(s) || radio_svc_pause_running(s)) return;
    int r = start(p, s, p->step);
    if (r == RADIO_ERR_BUSY) return;
    if (r != RADIO_OK) {
        p->st[p->step] = r - CC_DRIVER_ERR;
        p->step++;
        return;
    }
    p->step |= STEP_OUT;
}

void cc_probe_reply(const CcProbe *p, const RadioBoot *rb, uint8_t *o) {
    memset(o, 0, CC_PROBE_REPLY);
    o[0] = p->state;
    o[1] = (uint8_t)(p->step & ~STEP_OUT);
    o[2] = rb->country_flags;
    o[3] = (uint8_t)rb->country_status;
    memcpy(o + 4, rb->country, 2);
    memcpy(o + 6, rb->country_eff, 2);
    put32(o + 8, (uint32_t)rb->country_rev);
    memcpy(o + 12, p->country, 12);
    o[24] = p->nvalid;
    memcpy(o + 28, p->valid, CC_PROBE_LIST);
    for (uint32_t i = 0; i < CC_PROBE_CHANS; i++) put32(o + 60u + 4u * i, p->chan[i]);
    put32(o + 84, p->qtxpower);
    o[88] = p->extra_len > 255u ? 255u : (uint8_t)p->extra_len;
    memcpy(o + 92, p->extra, CC_PROBE_EXTRA);
    for (uint32_t i = 0; i < 10u; i++) put32(o + 156u + 4u * i, (uint32_t)p->st[i]);
    o[196] = rb->state;
    o[197] = rb->wifi.state;
    o[198] = rb->wifi.channel;
    o[199] = (uint8_t)rb->wifi.rssi;
}
