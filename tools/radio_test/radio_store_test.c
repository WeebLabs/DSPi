/*
 * radio_store_test.c: radio settings record layout, CRC, version handling and the
 * host-command transforms of radio_store.c.
 */
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "radio_boot.h"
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
    CHECK(offsetof(RadioStoreRec, wifi) == 12 && offsetof(RadioStoreRec, country) == 112 &&
          offsetof(RadioStoreRec, bonds) == 132 && offsetof(RadioStoreRec, ctrl_port) == 340 &&
          offsetof(RadioStoreRec, airplay) == 342 && offsetof(RadioStoreRec, bt_cfg) == 343 &&
          offsetof(RadioStoreRec, reserved) == 344,
          "v1 field offsets");
    RadioStoreRec r;
    radio_store_defaults(&r);
    CHECK(r.magic == RADIO_STORE_MAGIC && r.version == 1 && r.size == 384 && memcmp(r.country, "XX", 2) == 0 &&
          r.wifi_enable == 1 && r.ctrl_enable == 0 && r.wifi.ssid_len == 0, "defaults");
    put(&r);
    CHECK(radio_store_view(sector, sizeof sector) == (const RadioStoreRec *)sector, "defaults read back");
    CHECK(radio_store_view(sector, 100) == NULL, "short view refused");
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
          memcmp(out.country, "XX", 2) == 0, "erased sector loads defaults");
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
    uint32_t crc = radio_crc32(0, sector + 12, size - 12u);
    memcpy(sector + 8, &crc, 4);
    RadioStoreRec out;
    CHECK(radio_store_load(&out, sector, sizeof sector) && out.wifi.ssid_len == 4 && memcmp(out.wifi.ssid, "Home", 4) == 0,
          "a longer v2 record reads as v1");
    size = 300;
    memcpy(sector + 6, &size, 2);
    crc = radio_crc32(0, sector + 12, size - 12u);
    memcpy(sector + 8, &crc, 4);
    CHECK(radio_store_view(sector, sizeof sector) == NULL, "a record shorter than v1 is refused");
    v = 0;
    size = 384;
    memcpy(sector + 4, &v, 2);
    memcpy(sector + 6, &size, 2);
    crc = radio_crc32(0, sector + 12, size - 12u);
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
    CHECK(radio_country_ok("GB") && !radio_country_ok("gb") && !radio_country_ok("G1"), "country letters");
}

static void test_factory_forget(void) {
    RadioStoreRec r;
    radio_store_defaults(&r);
    set_ssid(&r, "Home");
    stage_key(&r, "correct horse", WIFI_SEC_WPA2);
    memcpy(r.country, "GB", 2);
    r.ctrl_enable = RADIO_CTRL_UDP | RADIO_CTRL_BLE;
    memset(r.bonds, 0x77, sizeof r.bonds);
    memset(r.token, 0x33, sizeof r.token);
    RadioStoreRec a = r;
    CHECK(radio_store_factory(&a) && a.ctrl_enable == 0, "D2: control off");
    CHECK(memcmp(&a.wifi, &r.wifi, sizeof r.wifi) == 0 && memcmp(a.bonds, r.bonds, sizeof r.bonds) == 0 &&
          memcmp(a.country, "GB", 2) == 0 && memcmp(a.token, r.token, 8) == 0, "D2: network, bonds, country kept");
    CHECK(!radio_store_factory(&a), "D2: a second reset changes nothing");
    a.airplay = 1;
    CHECK(radio_store_factory(&a) && a.airplay == 0, "D2: AirPlay off");
    a.bt_cfg = 0x07;
    CHECK(radio_store_factory(&a) && a.bt_cfg == 0 && memcmp(a.bonds, r.bonds, sizeof r.bonds) == 0,
          "D2: Bluetooth audio off, bonds kept");
    RadioStoreRec b = r;
    radio_store_forget(&b, false);
    CHECK(b.wifi.ssid_len == 0 && b.wifi.key_len == 0 && b.wifi.key[0] == 0 && memcmp(b.country, "GB", 2) == 0 &&
          b.bonds[0][0] == 0x77 && b.ctrl_enable == r.ctrl_enable, "forget Wi-Fi: network gone, the rest kept");
    radio_store_forget(&b, true);
    RadioStoreRec d;
    radio_store_defaults(&d);
    CHECK(memcmp(&b, &d, sizeof d) == 0, "forget all: defaults");
}

int main(void) {
    test_layout();
    test_corruption();
    test_version();
    test_transforms();
    test_factory_forget();
    return test_summary("radio_store_test");
}
