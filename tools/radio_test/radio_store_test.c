/*
 * radio_store_test.c: radio settings record layout, CRC, version handling and the
 * host-command transforms of radio_store.c.
 */
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "radio_boot.h"
#include "../crc32.h"
#include "radio_store.h"
#include "test_util.h"

static uint8_t sector[4096];

static void put(const RadioStoreRec *r) {
    memset(sector, 0xFF, sizeof sector);
    memcpy(sector, r, sizeof *r);
}

static uint8_t stage_key(RadioStoreRec *r, const char *k, uint8_t sec) {
    size_t n = strlen(k);
    radio_store_key_part(r, 0, (const uint8_t *)k, (uint8_t)(n > 32 ? 32 : n));
    if (n > 32) radio_store_key_part(r, 1, (const uint8_t *)k + 32, (uint8_t)(n - 32));
    return radio_store_finish(r, sec, true);
}

static void set_ssid(RadioStoreRec *r, const char *s) {
    memset(r->wifi.ssid, 0, sizeof r->wifi.ssid);
    r->wifi.ssid_len = (uint8_t)strlen(s);
    memcpy(r->wifi.ssid, s, r->wifi.ssid_len);
}

static void test_layout(void) {
    CHECK(sizeof(RadioStoreRec) == 384, "record is 384 bytes");
    CHECK(offsetof(RadioStoreRec, wifi) == 12 && offsetof(RadioStoreRec, reserved0) == 112 &&
          offsetof(RadioStoreRec, bonds) == 132 && offsetof(RadioStoreRec, ctrl_port) == 340 &&
          offsetof(RadioStoreRec, airplay) == 342 && offsetof(RadioStoreRec, bt_cfg) == 343 &&
          offsetof(RadioStoreRec, bt_aac_off) == 344 && offsetof(RadioStoreRec, wl_auto) == 345 &&
          offsetof(RadioStoreRec, vban) == 346 && offsetof(RadioStoreRec, vban_name) == 347 &&
          offsetof(RadioStoreRec, bt_aptx_off) == 363 && offsetof(RadioStoreRec, reserved) == 364,
          "v1 field offsets");
    RadioStoreRec r;
    radio_store_defaults(&r);
    CHECK(r.magic == RADIO_STORE_MAGIC && r.version == 1 && r.size == 384 &&
          !(r.reserved0[0] | r.reserved0[1] | r.reserved0[2] | r.reserved0[3]) && r.wifi_enable == 1 && r.ctrl_enable == RADIO_CTRL_OPEN && r.wifi.ssid_len == 0 && r.wl_auto == 0 &&
          r.vban == 0 && r.vban_name[0] == 0 && r.bt_aptx_off == 0, "defaults (VBAN off, no stream name: what records saved before it read)");
    put(&r);
    CHECK(radio_store_view(sector, sizeof sector) == (const RadioStoreRec *)sector, "defaults read back");
    CHECK(radio_store_view(sector, 100) == NULL, "short view refused");
    // Older firmware stored a country at offset 112: such a record still loads, those bytes ignored.
    RadioStoreRec old, out;
    radio_store_defaults(&old);
    memcpy((uint8_t *)&old + 112, "GB", 2);
    radio_store_seal(&old);
    put(&old);
    CHECK(radio_store_load(&out, sector, sizeof sector) && out.wifi_enable == 1 && out.reserved0[0] == 'G',
          "a record with an old country loads unchanged");
}

static void test_corruption(void) {
    RadioStoreRec r, out;
    radio_store_defaults(&r);
    set_ssid(&r, "Home");
    radio_store_seal(&r);
    for (unsigned at = 0; at < sizeof r; at += 7) {
        put(&r);
        sector[at] ^= 0x40;
        CHECK(radio_store_view(sector, sizeof sector) == NULL, "flipped byte %u refused", at);
    }
    memset(sector, 0xFF, sizeof sector);
    CHECK(!radio_store_load(&out, sector, sizeof sector) && out.wifi.ssid_len == 0 &&
          out.reserved0[0] == 0, "erased sector loads defaults");
    put(&r);
    CHECK(radio_store_load(&out, sector, sizeof sector) && out.wifi.ssid_len == 4, "valid record loads");
}

static void test_version(void) {
    // A newer firmware's v2 record: 400 bytes, the v1 fields unchanged at the front.
    RadioStoreRec r;
    radio_store_defaults(&r);
    set_ssid(&r, "Home");
    memset(sector, 0xFF, sizeof sector);
    memcpy(sector, &r, sizeof r);
    memset(sector + sizeof r, 0x5A, 16);
    uint16_t v = 2, size = 400;
    memcpy(sector + 4, &v, 2);
    memcpy(sector + 6, &size, 2);
    uint32_t crc = crc32_update(0, sector + 12, size - 12u);
    memcpy(sector + 8, &crc, 4);
    RadioStoreRec out;
    CHECK(radio_store_load(&out, sector, sizeof sector) && out.wifi.ssid_len == 4 && memcmp(out.wifi.ssid, "Home", 4) == 0,
          "a longer v2 record reads as v1");
    size = 300;
    memcpy(sector + 6, &size, 2);
    crc = crc32_update(0, sector + 12, size - 12u);
    memcpy(sector + 8, &crc, 4);
    CHECK(radio_store_view(sector, sizeof sector) == NULL, "a record shorter than v1 is refused");
    v = 0;
    size = 384;
    memcpy(sector + 4, &v, 2);
    memcpy(sector + 6, &size, 2);
    crc = crc32_update(0, sector + 12, size - 12u);
    memcpy(sector + 8, &crc, 4);
    CHECK(radio_store_view(sector, sizeof sector) == NULL, "version 0 is refused");
}

static void test_transforms(void) {
    RadioStoreRec r;
    radio_store_defaults(&r);
    set_ssid(&r, "Home");
    CHECK(stage_key(&r, "12345678", WIFI_SEC_AUTO) == WIFI_R_NONE && r.wifi.security == WIFI_SEC_WPA2 &&
          r.wifi.key_kind == WIFI_KEY_PASSPHRASE && r.wifi.key_len == 8, "8-byte passphrase, AUTO becomes WPA2");
    RadioStoreRec keep = r;
    CHECK(stage_key(&r, "1234567", WIFI_SEC_WPA2) == WIFI_R_BAD_CONFIG, "7 bytes refused");
    radio_store_finish(&r, WIFI_SEC_WPA2, false);
    char p63[64], hex[65];
    memset(p63, 'a', 63);
    p63[63] = 0;
    radio_store_defaults(&r);
    set_ssid(&r, "Home");
    CHECK(stage_key(&r, p63, WIFI_SEC_WPA3) == WIFI_R_NONE && r.wifi.key_len == 63, "63-byte passphrase, WPA3");
    for (int i = 0; i < 64; i++) hex[i] = "0123456789abcdef"[i % 16];
    hex[64] = 0;
    CHECK(stage_key(&r, hex, WIFI_SEC_WPA2) == WIFI_R_NONE && r.wifi.key_kind == WIFI_KEY_PMK &&
          r.wifi.key_len == 32 && r.wifi.key[0] == 0x01 && r.wifi.key[1] == 0x23 && r.wifi.key[32] == 0,
          "64 hex digits become a 32-byte PMK");
    RadioStoreRec before = r;
    CHECK(radio_store_finish(&r, WIFI_SEC_WPA3, false) == WIFI_R_BAD_CONFIG &&
          memcmp(&r, &before, sizeof r) == 0, "WPA3 with a PMK refused, record unchanged");
    hex[10] = 'g';
    CHECK(stage_key(&r, hex, WIFI_SEC_WPA2) == WIFI_R_BAD_CONFIG, "64 characters with a non-hex digit refused");
    radio_store_defaults(&r);
    set_ssid(&r, "Guest");
    CHECK(radio_store_finish(&r, WIFI_SEC_AUTO, false) == WIFI_R_NONE && r.wifi.security == WIFI_SEC_OPEN,
          "no key, AUTO becomes open");
    r = keep;
    CHECK(radio_store_finish(&r, WIFI_SEC_OPEN, false) == WIFI_R_NONE && r.wifi.key_len == 0 &&
          r.wifi.key[0] == 0 && r.wifi.key_kind == WIFI_KEY_NONE, "open clears a stored key");
    radio_store_defaults(&r);
    CHECK(radio_store_finish(&r, WIFI_SEC_OPEN, false) == WIFI_R_BAD_CONFIG, "no SSID refused");
    CHECK(!radio_store_key_part(&r, 1, (const uint8_t *)"x", 1), "half 1 before a full half 0 refused");
    CHECK(!radio_store_key_part(&r, 2, (const uint8_t *)"x", 1), "half 2 refused");
    uint8_t ctl[9] = "abcdefg\n";
    radio_store_defaults(&r);
    set_ssid(&r, "Home");
    radio_store_key_part(&r, 0, ctl, 8);
    CHECK(radio_store_finish(&r, WIFI_SEC_WPA2, true) == WIFI_R_BAD_CONFIG, "control character refused");
}

static void test_forget(void) {
    RadioStoreRec r;
    radio_store_defaults(&r);
    set_ssid(&r, "Home");
    stage_key(&r, "correct horse", WIFI_SEC_WPA2);
    r.ctrl_enable = RADIO_CTRL_UDP | RADIO_CTRL_BLE;
    memset(r.bonds, 0x77, sizeof r.bonds);
    memset(r.token, 0x33, sizeof r.token);
    RadioStoreRec b = r;
    radio_store_forget(&b, false);
    CHECK(b.wifi.ssid_len == 0 && b.wifi.key_len == 0 && b.wifi.key[0] == 0 &&
          b.bonds[0][0] == 0x77 && b.ctrl_enable == r.ctrl_enable, "forget Wi-Fi: network gone, the rest kept");
    radio_store_forget(&b, true);
    RadioStoreRec d;
    radio_store_defaults(&d);
    CHECK(memcmp(&b, &d, sizeof d) == 0, "forget all: defaults");
}

// Dummy bond: address and key are a pattern from n, never real values.
static void make_bond(uint8_t b[RADIO_STORE_BOND_LEN], uint8_t n) {
    memset(b, 0, RADIO_STORE_BOND_LEN);
    for (unsigned i = 0; i < 6; i++) b[RADIO_BOND_ADDR + i] = (uint8_t)(0xA0u + n);
    for (unsigned i = 0; i < 16; i++) b[RADIO_BOND_KEY + i] = (uint8_t)(n * 16u + i);
    b[RADIO_BOND_TYPE] = 4;
}

static uint16_t seq_at(const RadioStoreRec *r, unsigned i) {
    return (uint16_t)(r->bonds[i][RADIO_BOND_SEQ] | (r->bonds[i][RADIO_BOND_SEQ + 1] << 8));
}

static int slot_of(const RadioStoreRec *r, uint8_t n) {
    for (unsigned i = 0; i < RADIO_STORE_BONDS; i++)
        if (seq_at(r, i) && r->bonds[i][RADIO_BOND_ADDR] == (uint8_t)(0xA0u + n)) return (int)i;
    return -1;
}

static void test_bonds(void) {
    RadioStoreRec r;
    uint8_t b[RADIO_STORE_BOND_LEN];
    radio_store_defaults(&r);
    CHECK(radio_store_bond_count(&r) == 0, "no bonds by default");
    for (uint8_t n = 1; n <= RADIO_STORE_BONDS; n++) {
        make_bond(b, n);
        radio_store_bond_put(&r, b);
    }
    CHECK(radio_store_bond_count(&r) == RADIO_STORE_BONDS, "eight phones fill the table");
    for (uint8_t n = 1; n <= RADIO_STORE_BONDS; n++) {
        int i = slot_of(&r, n);
        CHECK(i >= 0 && seq_at(&r, (unsigned)i) == n && r.bonds[i][RADIO_BOND_KEY] == (uint8_t)(n * 16u),
              "phone %u stored with sequence %u", n, n);
    }
    r.bonds[slot_of(&r, 1)][RADIO_BOND_VOL] = 0x55;
    make_bond(b, 2);
    radio_store_bond_put(&r, b);   // phone 2 pairs again: its own slot, newest sequence
    CHECK(radio_store_bond_count(&r) == 8 && seq_at(&r, (unsigned)slot_of(&r, 2)) == 9, "a re-pair keeps its slot");
    make_bond(b, 9);
    int victim = slot_of(&r, 1);
    radio_store_bond_put(&r, b);   // a ninth phone: the oldest pairing (phone 1) goes
    CHECK(radio_store_bond_count(&r) == 8 && slot_of(&r, 1) < 0 && slot_of(&r, 9) == victim &&
          seq_at(&r, (unsigned)victim) == 10 && r.bonds[victim][RADIO_BOND_VOL] == 0x55 &&
          r.bonds[victim][RADIO_BOND_KEY] == 9u * 16u, "ninth phone evicts the lowest sequence");
    make_bond(b, 10);
    radio_store_bond_put(&r, b);
    CHECK(slot_of(&r, 3) < 0 && slot_of(&r, 2) >= 0 && slot_of(&r, 10) >= 0, "tenth evicts phone 3, re-paired 2 stays");

    // Scope 2: bonds only. Everything else, Bluetooth switches included, is byte-identical.
    set_ssid(&r, "Home");
    stage_key(&r, "correct horse", WIFI_SEC_WPA2);
    r.ctrl_enable = RADIO_CTRL_UDP;
    r.ctrl_port = 5000;
    r.airplay = 1;
    r.bt_cfg = 0x07;
    memset(r.token, 0x33, sizeof r.token);
    RadioStoreRec a = r;
    CHECK(radio_store_forget_bonds(&a), "forget bonds: changed");
    uint8_t zero[sizeof a.bonds];
    memset(zero, 0, sizeof zero);
    CHECK(memcmp(a.bonds, zero, sizeof zero) == 0 && radio_store_bond_count(&a) == 0, "forget bonds: every byte zero");
    memcpy(a.bonds, r.bonds, sizeof r.bonds);
    CHECK(memcmp(&a, &r, sizeof r) == 0, "forget bonds: nothing else touched");
    radio_store_forget_bonds(&a);
    CHECK(!radio_store_forget_bonds(&a), "forget bonds: a second forget changes nothing");
    a.bonds[3][RADIO_BOND_KEY] = 1;   // a stray key byte in an empty slot is still wiped
    CHECK(radio_store_bond_count(&a) == 0 && radio_store_forget_bonds(&a) && a.bonds[3][RADIO_BOND_KEY] == 0,
          "forget bonds: stray bytes in an empty slot");
    make_bond(b, 1);
    radio_store_bond_put(&a, b);
    CHECK(radio_store_bond_count(&a) == 1 && seq_at(&a, 0) == 1, "pairing after a forget starts over");
}

#ifdef DSPI_BT_SOURCE
// Bluetooth as a source: the fields at the record's end, and one pair of headphones among phones.
static void test_source(void) {
    RadioStoreRec r;
    radio_store_defaults(&r);
    CHECK(!r.bt_src && offsetof(RadioStoreRec, bt_src) == 377 && offsetof(RadioStoreRec, bt_src_addr) == 378 &&
          sizeof r.reserved == 13, "at the record's end; an older record receives");
    uint8_t b[RADIO_STORE_BOND_LEN], hp[6], old[6];
    for (uint8_t i = 1; i <= 3; i++) make_bond(b, i), radio_store_bond_put(&r, b);
    memcpy(old, r.bonds[0] + RADIO_BOND_ADDR, 6);
    memcpy(hp, r.bonds[1] + RADIO_BOND_ADDR, 6);
    RadioStoreRec was = r;
    static const uint8_t none[6] = { 9, 9, 9, 9, 9, 9 }, zero[RADIO_STORE_BOND_LEN];
    CHECK(!radio_store_src_choose(&r, none) && !memcmp(&r, &was, sizeof r), "no bond: no choice");
    CHECK(radio_store_src_choose(&r, hp) && !memcmp(r.bt_src_addr, hp, 6), "chosen");
    CHECK((r.bonds[1][RADIO_BOND_TYPE] & RADIO_BOND_IS_HP) && !memcmp(r.bonds[1], was.bonds[1], RADIO_BOND_TYPE), "marked, its key kept");
    CHECK(!memcmp(r.bonds[0], was.bonds[0], sizeof r.bonds[0]) && !memcmp(r.bonds[2], was.bonds[2], 6 * RADIO_STORE_BOND_LEN), "phones untouched");
    radio_store_src_forget(&r, old);   // headphones replaced before the write: the named ones go
    CHECK(!memcmp(r.bonds[0], zero, sizeof zero) && radio_store_bond_count(&r) == 2 && !memcmp(r.bt_src_addr, zero, 6), "forgets the named bond");
    radio_store_src_choose(&r, hp);
    radio_store_src_forget(&r, hp);
    CHECK(radio_store_bond_count(&r) == 1 && !memcmp(r.bonds[1], zero, sizeof zero), "the phone stays");
    radio_store_src_choose(&r, r.bonds[2] + RADIO_BOND_ADDR);
    // The input's list and its "forget" are about phones: the chosen headphones are neither counted nor forgotten.
    radio_store_defaults(&r);
    for (uint8_t i = 1; i <= 4; i++) make_bond(b, i), radio_store_bond_put(&r, b);
    radio_store_src_choose(&r, r.bonds[3] + RADIO_BOND_ADDR);   // earlier headphones: replaced below
    memcpy(hp, r.bonds[1] + RADIO_BOND_ADDR, 6);
    radio_store_src_choose(&r, hp);
    CHECK(radio_store_bond_count(&r) == 3, "headphones are no paired phone (%u)", radio_store_bond_count(&r));
    was = r;
    CHECK(radio_store_forget_bonds(&r) && !radio_store_bond_count(&r), "the phones are forgotten");
    CHECK(!memcmp(r.bonds[1], was.bonds[1], RADIO_STORE_BOND_LEN) && !memcmp(r.bt_src_addr, hp, 6), "the chosen headphones stay, key and choice");
    CHECK(!memcmp(r.bonds[0], zero, sizeof zero) && !memcmp(r.bonds[2], zero, sizeof zero) && !memcmp(r.bonds[3], zero, sizeof zero), "nobody else does");
    CHECK(!radio_store_forget_bonds(&r), "a second forget changes nothing");
}
#endif

int main(void) {
    test_layout();
    test_corruption();
    test_version();
    test_transforms();
    test_forget();
    test_bonds();
#ifdef DSPI_BT_SOURCE
    test_source();
#endif
    return test_summary("radio_store_test");
}
