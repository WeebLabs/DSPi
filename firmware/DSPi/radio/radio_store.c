/*
 * radio_store.c: radio settings record layout, CRC and host-command transforms (SDK-free).
 */
#include "radio_store.h"
#include "../crc32.h"

#include <stddef.h>
#include <string.h>

void radio_store_defaults(RadioStoreRec *r) {
    memset(r, 0, sizeof *r);
    r->wifi_enable = 1;
    r->ctrl_enable = RADIO_CTRL_OPEN;  // open mode on by default; UDP control itself stays off
    radio_store_seal(r);
}

void radio_store_seal(RadioStoreRec *r) {
    r->magic = RADIO_STORE_MAGIC;
    r->version = RADIO_STORE_VERSION;
    r->size = (uint16_t)sizeof *r;
    r->crc = crc32_update(0, (const uint8_t *)r + RADIO_STORE_CRC_FROM, sizeof *r - RADIO_STORE_CRC_FROM);
}

const RadioStoreRec *radio_store_view(const void *p, uint32_t avail) {
    const RadioStoreRec *r = p;
    if (avail < sizeof *r || r->magic != RADIO_STORE_MAGIC || r->version < 1u ||
        r->size < sizeof *r || r->size > avail)
        return NULL;
    uint32_t crc = crc32_update(0, (const uint8_t *)p + RADIO_STORE_CRC_FROM, r->size - RADIO_STORE_CRC_FROM);
    return crc == r->crc ? r : NULL;
}

bool radio_store_load(RadioStoreRec *r, const void *p, uint32_t avail) {
    const RadioStoreRec *v = radio_store_view(p, avail);
    if (!v) {
        radio_store_defaults(r);
        return false;
    }
    memcpy(r, v, sizeof *r);
    return true;
}

bool radio_store_key_part(RadioStoreRec *r, uint8_t half, const uint8_t *p, uint8_t n) {
    WifiCreds *w = &r->wifi;
    if (half > 1 || n == 0 || n > 32) return false;
    if (half == 1 && w->key_len != 32) return false;
    if (half == 0) memset(w->key, 0, sizeof w->key);
    memcpy(w->key + half * 32u, p, n);
    w->key_len = (uint8_t)(half * 32u + n);
    w->key_kind = WIFI_KEY_PASSPHRASE;
    return true;
}

static int hexval(uint8_t c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

uint8_t radio_store_finish(RadioStoreRec *r, uint8_t security, bool key_new) {
    WifiCreds c = r->wifi;
    if (security >= WIFI_SEC_COUNT) return WIFI_R_BAD_CONFIG;
    if (security == WIFI_SEC_OPEN) {
        c.key_kind = WIFI_KEY_NONE;
        c.key_len = 0;
        memset(c.key, 0, sizeof c.key);
    }
    if (key_new && c.key_len == WIFI_KEY_MAX) {
        uint8_t pmk[WIFI_PMK_LEN];
        for (unsigned i = 0; i < WIFI_PMK_LEN; i++) {
            int hi = hexval(c.key[2 * i]), lo = hexval(c.key[2 * i + 1]);
            if (hi < 0 || lo < 0) return WIFI_R_BAD_CONFIG;
            pmk[i] = (uint8_t)(hi << 4 | lo);
        }
        memset(c.key, 0, sizeof c.key);
        memcpy(c.key, pmk, sizeof pmk);
        c.key_len = WIFI_PMK_LEN;
        c.key_kind = WIFI_KEY_PMK;
    }
    if (c.key_len == 0) c.key_kind = WIFI_KEY_NONE;
    if (security == WIFI_SEC_AUTO) security = c.key_kind == WIFI_KEY_NONE ? WIFI_SEC_OPEN : WIFI_SEC_WPA2;
    c.security = security;
    if (wifi_creds_check(&c) != WIFI_R_NONE) return WIFI_R_BAD_CONFIG;
    r->wifi = c;
    return WIFI_R_NONE;
}

void radio_store_forget(RadioStoreRec *r, bool all) {
    if (all) {
        radio_store_defaults(r);
        return;
    }
    memset(&r->wifi, 0, sizeof r->wifi);
}

static uint16_t bond_seq(const uint8_t *b) { return (uint16_t)(b[RADIO_BOND_SEQ] | (b[RADIO_BOND_SEQ + 1] << 8)); }

unsigned radio_store_bond_count(const RadioStoreRec *r) {
    unsigned n = 0;
    for (unsigned i = 0; i < RADIO_STORE_BONDS; i++) n += bond_seq(r->bonds[i]) != 0;
    return n;
}

void radio_store_bond_put(RadioStoreRec *r, const uint8_t b[RADIO_STORE_BOND_LEN]) {
    uint8_t *slot = NULL;
    uint16_t top = 0;
    for (unsigned i = 0; i < RADIO_STORE_BONDS; i++) {
        uint8_t *s = r->bonds[i];
        if (bond_seq(s) > top) top = bond_seq(s);
        if (bond_seq(s) && memcmp(s + RADIO_BOND_ADDR, b + RADIO_BOND_ADDR, 6) == 0) slot = s;
    }
    for (unsigned i = 0; !slot && i < RADIO_STORE_BONDS; i++)
        if (!bond_seq(r->bonds[i])) slot = r->bonds[i];
    if (!slot) {
        slot = r->bonds[0];
        for (unsigned i = 1; i < RADIO_STORE_BONDS; i++)
            if (bond_seq(r->bonds[i]) < bond_seq(slot)) slot = r->bonds[i];
    }
    uint16_t seq = (uint16_t)(top + 1u);
    if (!seq) seq = 1;
    uint8_t vol = slot[RADIO_BOND_VOL];
    memcpy(slot, b, RADIO_STORE_BOND_LEN);
    slot[RADIO_BOND_SEQ] = (uint8_t)seq;
    slot[RADIO_BOND_SEQ + 1] = (uint8_t)(seq >> 8);
    slot[RADIO_BOND_VOL] = vol;
}

bool radio_store_forget_bonds(RadioStoreRec *r) {
    bool changed = false;
    for (unsigned i = 0; i < sizeof r->bonds; i++) changed |= ((const uint8_t *)r->bonds)[i] != 0;
    memset(r->bonds, 0, sizeof r->bonds);
    return changed;
}

void radio_ap_seal(RadioApRec *r) {
    r->magic = RADIO_AP_MAGIC;
    r->crc = crc32_update(0, &r->flags, sizeof *r - offsetof(RadioApRec, flags));
}

void radio_ap_load(RadioApRec *r, const void *sector) {
    memcpy(r, (const uint8_t *)sector + RADIO_AP_OFF, sizeof *r);
    if (r->magic != RADIO_AP_MAGIC || r->name_len > sizeof r->name || r->key_len > WIFI_PASS_MAX ||
        r->crc != crc32_update(0, &r->flags, sizeof *r - offsetof(RadioApRec, flags)))
        memset(r, 0, sizeof *r);
}

bool radio_ap_name(RadioApRec *r, const uint8_t *p, uint8_t n) {
    if (!n || n > sizeof r->name) return false;
    if (n == 1 && !p[0]) n = 0;
    for (uint8_t i = 0; i < n; i++)
        if (p[i] < 0x20u || p[i] == 0x7Fu) return false;
    memset(r->name, 0, sizeof r->name);
    memcpy(r->name, p, n);
    r->name_len = n;
    return true;
}

bool radio_ap_key(RadioApRec *r, const uint8_t *p, uint8_t n) {
    if (n < WIFI_PASS_MIN || n > WIFI_PASS_MAX) return false;
    for (uint8_t i = 0; i < n; i++)
        if (p[i] < 0x20u || p[i] > 0x7Eu) return false;
    memset(r->key, 0, sizeof r->key);
    memcpy(r->key, p, n);
    r->key_len = n;
    r->flags |= RADIO_AP_OWN_KEY;
    return true;
}

void radio_ap_random_key(RadioApRec *r, const uint8_t rnd[12]) {
    static const char set[33] = "abcdefghijkmnpqrstuvwxyz23456789";   // nothing that looks like something else
    memset(r->key, 0, sizeof r->key);
    uint8_t k = 0;
    for (uint8_t i = 0; i < 12u; i++) {
        if (i && !(i & 3u)) r->key[k++] = '-';
        r->key[k++] = (uint8_t)set[rnd[i] & 31u];
    }
    r->key_len = k;
    r->flags &= (uint8_t)~RADIO_AP_OWN_KEY;
}
