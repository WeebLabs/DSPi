/*
 * wifi_join_test.c: Wi-Fi join, outcomes, reconnect and country against fake_radio.c,
 * reusing the radio_boot_test.c harness. research_wifi.md 1.6 to 1.9.
 */
#define RADIO_BOOT_TEST_NO_MAIN
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-const-variable"
#include "radio_boot_test.c"

#include "wifi_join.h"

enum { C_INFRA = 20, C_AUTH = 22, C_BSSID = 23, C_SSID = 26, C_CHANNEL = 29, C_DISASSOC = 52,
       C_RSSI = 127, C_WSEC = 134, C_WPA_AUTH = 165, C_PMK = 268, C_SETVAR = 263 };
enum { E_SET_SSID = 0, E_AUTH = 3, E_DEAUTH_IND = 6, E_LINK = 16, E_PSK_SUP = 46 };

static WifiCreds C;
static double g_worst_up;        // longest radio_boot_poll() while UP

static uint32_t now32(void) { return (uint32_t)F.now; }

#ifdef RADIO_TEST_GATED
static unsigned g_gate_passes, g_gate_idle;   // UP passes, and those whose Wi-Fi share was not due at entry
#endif

static void up_pass(void) {
    double t0 = F.now;
#ifdef RADIO_TEST_GATED
    // The gated pass (wireless_poll() between housekeeping runs): the Wi-Fi share only when due.
    if (RB.state == RADIO_STATE_UP) {
        g_gate_passes++;
        g_gate_idle += !radio_boot_wifi_due(&RB, now32());
        radio_boot_up_pass(&RB, false);
    } else
#endif
    radio_boot_poll(&RB);
    if (F.now - t0 > g_worst_up) g_worst_up = F.now - t0;
    fake_advance(&F, PASS_US);
}

static void run_us(double us) {
    double t0 = F.now;
    while (F.now - t0 < us) up_pass();
}

static void creds(const char *ssid, const char *key, uint8_t kind, uint8_t sec) {
    memset(&C, 0, sizeof C);
    C.ssid_len = (uint8_t)strlen(ssid);
    memcpy(C.ssid, ssid, C.ssid_len);
    C.key_kind = kind;
    C.security = sec;
    if (key) {
        C.key_len = (uint8_t)strlen(key);
        memcpy(C.key, key, C.key_len);
    }
}

// Boots with synthetic blobs, Bluetooth READY, nothing to join.
static void wj_setup(void) {
    bt_setup(&g_blobs);
    boot(false);
    CHECK(RB.state == RADIO_STATE_UP && bt_run(3e6), "join setup: radio UP and Bluetooth READY");
    F.channel = 6;
    F.rssi = -55;
    static const uint8_t ap[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
    memcpy(F.bssid, ap, 6);
    g_worst_up = 0;
}

// Passes until the fake logs a SET_SSID after log index from, or limit_us. Returns its index.
static int until_ssid(int from, double limit_us) {
    double t0 = F.now;
    while (F.now - t0 < limit_us) {
        for (int i = from; i < F.nlog; i++)
            if (F.log[i].cmd == C_SSID) return i;
        up_pass();
    }
    return -1;
}

static bool until_state(uint8_t st, double limit_us) {
    double t0 = F.now;
    while (RB.wifi.state != st && F.now - t0 < limit_us) up_pass();
    return RB.wifi.state == st;
}

static uint32_t u32le(const uint8_t *p) { return (uint32_t)p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

typedef struct { uint32_t cmd; const char *name; int len; int64_t val; } JExp;   // val -1 unchecked

static void check_join_seq(int from, const JExp *x, int n, const char *what) {
    int got = 0;
    for (int i = from; i < F.nlog && got < n; i++, got++) {
        const FakeIoctl *e = &F.log[i];
        CHECK(e->cmd == x[got].cmd && strcmp(e->name, x[got].name) == 0 && e->set,
              "%s: ioctl %d is cmd %u '%s' (got cmd %u '%s')", what, got, x[got].cmd, x[got].name, e->cmd, e->name);
        if (x[got].len >= 0) CHECK(e->len == x[got].len, "%s: '%s' %u bytes, expected %d", what, x[got].name, e->len,
                                   x[got].len);
        if (x[got].val >= 0) {
            // bsscfg iovars carry the bsscfg index first.
            uint32_t v = strncmp(x[got].name, "bsscfg:", 7) == 0 ? u32le(e->data + 4) : u32le(e->data);
            CHECK(v == (uint32_t)x[got].val, "%s: '%s' cmd %u value 0x%X, expected 0x%X", what, x[got].name,
                  x[got].cmd, v, (uint32_t)x[got].val);
        }
    }
    CHECK(got == n, "%s: %d join ioctls, expected %d", what, got, n);
}

static void succeed(bool secured) {
    fake_queue_event_ex(&F, E_SET_SSID, 0, 0, 0);
    fake_queue_event_ex(&F, E_LINK, 0, 0, 1);
    if (secured) fake_queue_event_ex(&F, E_PSK_SUP, 6, 0, 0);
}

static void test_sequences(void) {
    static const JExp open[] = {
        { C_WSEC, "", 4, 0 }, { C_SETVAR, "bsscfg:sup_wpa", 8, 0 }, { C_INFRA, "", 4, 1 }, { C_AUTH, "", 4, 0 },
        { C_SETVAR, "mfp", 4, 0 }, { C_WPA_AUTH, "", 4, 0 }, { C_SSID, "", 36, 7 },
    };
    static const JExp wpa2[] = {
        { C_WSEC, "", 4, 4 }, { C_SETVAR, "bsscfg:sup_wpa", 8, 1 }, { C_SETVAR, "bsscfg:sup_wpa2_eapver", 8, 0xFFFFFFFF },
        { C_SETVAR, "bsscfg:sup_wpa_tmo", 8, 2500 }, { C_PMK, "", 68, -1 }, { C_INFRA, "", 4, 1 },
        { C_AUTH, "", 4, 0 }, { C_SETVAR, "mfp", 4, 1 }, { C_WPA_AUTH, "", 4, 0x80 }, { C_SSID, "", 36, 7 },
    };
    static const JExp wpa3[] = {
        { C_WSEC, "", 4, 4 }, { C_SETVAR, "bsscfg:sup_wpa", 8, 1 }, { C_SETVAR, "bsscfg:sup_wpa2_eapver", 8, 0xFFFFFFFF },
        { C_SETVAR, "bsscfg:sup_wpa_tmo", 8, 2500 }, { C_SETVAR, "sae_password", 130, -1 }, { C_INFRA, "", 4, 1 },
        { C_AUTH, "", 4, 3 }, { C_SETVAR, "mfp", 4, 2 }, { C_WPA_AUTH, "", 4, 0x40000 }, { C_SSID, "", 36, 7 },
    };
    static const JExp mixed[] = {
        { C_WSEC, "", 4, 4 }, { C_SETVAR, "bsscfg:sup_wpa", 8, 1 }, { C_SETVAR, "bsscfg:sup_wpa2_eapver", 8, 0xFFFFFFFF },
        { C_SETVAR, "bsscfg:sup_wpa_tmo", 8, 2500 }, { C_PMK, "", 68, -1 }, { C_SETVAR, "sae_password", 130, -1 },
        { C_INFRA, "", 4, 1 }, { C_AUTH, "", 4, 3 }, { C_SETVAR, "mfp", 4, 1 }, { C_WPA_AUTH, "", 4, 0x40000 },
        { C_SSID, "", 36, 7 },
    };
    struct { const char *what; const char *key; uint8_t kind, sec; const JExp *x; int n; } cases[] = {
        { "open", NULL, WIFI_KEY_NONE, WIFI_SEC_OPEN, open, 7 },
        { "WPA2", "correct horse", WIFI_KEY_PASSPHRASE, WIFI_SEC_WPA2, wpa2, 10 },
        { "WPA3-only", "correct horse", WIFI_KEY_PASSPHRASE, WIFI_SEC_WPA3, wpa3, 10 },
        { "WPA2/WPA3 mixed", "correct horse", WIFI_KEY_PASSPHRASE, WIFI_SEC_WPA2_WPA3, mixed, 11 },
    };
    for (unsigned k = 0; k < sizeof cases / sizeof cases[0]; k++) {
        wj_setup();
        creds("TestNet", cases[k].key, cases[k].kind, cases[k].sec);
        int from = F.nlog;
        wifi_join_set(&RB.wifi, &C, true, now32());
        int at = until_ssid(from, 1e6);
        CHECK(at >= 0, "%s: SET_SSID issued", cases[k].what);
        check_join_seq(from, cases[k].x, cases[k].n, cases[k].what);
        if (at >= 0) CHECK(memcmp(F.log[at].data + 4, "TestNet", 7) == 0, "%s: SSID bytes", cases[k].what);
        int pmk = fake_find_ioctl(&F, C_PMK, NULL);
        if (pmk >= 0) {
            const FakeIoctl *e = &F.log[pmk];
            CHECK(e->data[0] == 13 && e->data[2] == 1 && memcmp(e->data + 4, "correct horse", 13) == 0,
                  "%s: wsec_pmk length 13, passphrase flag, key bytes", cases[k].what);
        }
        int sae = fake_find_ioctl(&F, C_SETVAR, "sae_password");
        if (sae >= 0) CHECK(F.log[sae].data[0] == 13 && memcmp(F.log[sae].data + 2, "correct horse", 13) == 0,
                            "%s: sae_password length and bytes", cases[k].what);
        succeed(cases[k].sec != WIFI_SEC_OPEN);
        CHECK(until_state(WIFI_ST_JOINED, 1e6), "%s: JOINED (state %u reason %u)", cases[k].what, RB.wifi.state,
              RB.wifi.reason);
        run_us(400e3);
        CHECK(RB.wifi.rssi == -55 && RB.wifi.channel == 6 && memcmp(RB.wifi.bssid, F.bssid, 6) == 0,
              "%s: RSSI %d, channel %u, BSSID after joining", cases[k].what, RB.wifi.rssi, RB.wifi.channel);
        CHECK(RB.bt.state == BT_STATE_READY && RB.bt.bus_errors == 0, "%s: Bluetooth stays READY", cases[k].what);
        CHECK(F.violations == 0, "%s: no contract violations (%s)", cases[k].what, F.first_violation);
    }
    // A PMK (64 hex digits converted by the store) goes with flags 0 and 32 bytes.
    wj_setup();
    creds("TestNet", NULL, WIFI_KEY_PMK, WIFI_SEC_WPA2);
    C.key_len = WIFI_PMK_LEN;
    for (int i = 0; i < 32; i++) C.key[i] = (uint8_t)(0xA0 + i);
    wifi_join_set(&RB.wifi, &C, true, now32());
    until_ssid(0, 1e6);
    int pmk = fake_find_ioctl(&F, C_PMK, NULL);
    CHECK(pmk >= 0 && F.log[pmk].data[0] == 32 && F.log[pmk].data[2] == 0 && F.log[pmk].data[4] == 0xA0,
          "PMK: wsec_pmk length 32, flags 0");
    printf("join sequences: worst radio_boot_poll while UP %.1f us\n", g_worst_up);
}

static void test_not_found_backoff(void) {
    wj_setup();
    creds("NoSuchNet", "correct horse", WIFI_KEY_PASSPHRASE, WIFI_SEC_WPA2);
    wifi_join_set(&RB.wifi, &C, true, now32());
    uint32_t prev_t = 0;
    for (int n = 0; n < 4; n++) {
        int from = F.nlog;
        int at = until_ssid(from, 40e6);
        CHECK(at >= 0, "not found: attempt %d issued SET_SSID", n + 1);
        if (n > 0) CHECK(at == from, "not found: attempt %d re-sends SET_SSID only", n + 1);
        fake_queue_event_ex(&F, E_SET_SSID, 3, 0, 0);
        CHECK(until_state(WIFI_ST_RETRY_WAIT, 1e6) && RB.wifi.reason == WIFI_R_NOT_FOUND,
              "not found: attempt %d ends in RETRY_WAIT, NOT_FOUND (state %u reason %u)", n + 1, RB.wifi.state,
              RB.wifi.reason);
        uint32_t wait = RB.wifi.t_us - now32();
        uint32_t want = 1000000u << n;
        CHECK(wait > want - 20000u && wait <= want, "not found: back-off %u ms after attempt %d", wait / 1000, n + 1);
        CHECK(n == 0 || wait > prev_t, "not found: back-off grows");
        prev_t = wait;
    }
    CHECK(RB.wifi.attempts == 4 && RB.wifi.auth_fails == 0, "not found: 4 attempts, no auth failures");
    CHECK(RB.bt.state == BT_STATE_READY && F.violations == 0, "not found: Bluetooth READY, no violations");
    // The cap: back-off never exceeds 30 s.
    for (int n = 0; n < 4; n++) {
        until_ssid(F.nlog, 40e6);
        fake_queue_event_ex(&F, E_SET_SSID, 3, 0, 0);
        until_state(WIFI_ST_RETRY_WAIT, 1e6);
    }
    CHECK(RB.wifi.t_us - now32() <= 30000000u, "not found: back-off capped at 30 s (%u ms)",
          (RB.wifi.t_us - now32()) / 1000);
}

// An attempt that would begin now if nothing held it: Bluetooth stops calling for it (bt_audio.c).
static void test_owed(void) {
    wj_setup();
    CHECK(!wifi_join_owed(&RB.wifi, now32()), "owed: no network, no attempt");
    creds("NoSuchNet", "correct horse", WIFI_KEY_PASSPHRASE, WIFI_SEC_WPA2);
    RB.wifi.hold = true;
    wifi_join_set(&RB.wifi, &C, true, now32());
    run_us(1e6);
    CHECK(!RB.wifi.attempts && wifi_join_owed(&RB.wifi, now32()), "owed: the first attempt, held (state %u)", RB.wifi.state);
    RB.wifi.hold = false;
    until_ssid(F.nlog, 40e6);
    CHECK(RB.wifi.state == WIFI_ST_JOINING && !wifi_join_owed(&RB.wifi, now32()), "owed: not once it runs");
    fake_queue_event_ex(&F, E_SET_SSID, 3, 0, 0);
    until_state(WIFI_ST_RETRY_WAIT, 1e6);
    CHECK(!wifi_join_owed(&RB.wifi, now32()), "owed: not during the back-off");
    RB.wifi.hold = true;
    run_us(3e6);
    CHECK(RB.wifi.state == WIFI_ST_RETRY_WAIT && wifi_join_owed(&RB.wifi, now32()), "owed: when the back-off is over");
    wifi_join_set(&RB.wifi, NULL, false, now32());
    CHECK(!wifi_join_owed(&RB.wifi, now32()), "owed: Wi-Fi switched off");
    RB.wifi.hold = false;
}

static void test_wrong_passphrase(void) {
    wj_setup();
    creds("TestNet", "wrong passphrase", WIFI_KEY_PASSPHRASE, WIFI_SEC_WPA2);
    wifi_join_set(&RB.wifi, &C, true, now32());
    for (int n = 0; n < 3; n++) {
        CHECK(until_ssid(F.nlog, 40e6) >= 0, "wrong passphrase: attempt %d", n + 1);
        fake_queue_event_ex(&F, E_SET_SSID, 0, 0, 0);
        fake_queue_event_ex(&F, E_PSK_SUP, 8, 15, 0);    // four-way handshake timeout
        uint8_t want = n < 2 ? WIFI_ST_RETRY_WAIT : WIFI_ST_FAILED;
        CHECK(until_state(want, 1e6), "wrong passphrase: attempt %d ends in state %u (got %u reason %u)", n + 1, want,
              RB.wifi.state, RB.wifi.reason);
    }
    CHECK(RB.wifi.reason == WIFI_R_AUTH_FAILED && RB.wifi.auth_fails == 3, "wrong passphrase: AUTH_FAILED after 3");
    run_us(58e6);
    CHECK(RB.wifi.attempts == 3 && RB.wifi.state == WIFI_ST_FAILED, "wrong passphrase: still FAILED after 58 s");
    // Then one attempt a minute, for the case that the air lost the handshakes and not the passphrase.
    for (int n = 4; n < 7; n++) {
        CHECK(until_ssid(F.nlog, 62e6) >= 0 && RB.wifi.attempts == n, "wrong passphrase: attempt %d a minute later", n);
        fake_queue_event_ex(&F, E_SET_SSID, 0, 0, 0);
        fake_queue_event_ex(&F, E_PSK_SUP, 8, 15, 0);
        CHECK(until_state(WIFI_ST_FAILED, 1e6) && RB.wifi.reason == WIFI_R_AUTH_FAILED && RB.wifi.auth_fails == 3,
              "wrong passphrase: attempt %d FAILED at once (state %u)", n, RB.wifi.state);
    }
    CHECK(until_ssid(F.nlog, 62e6) >= 0, "handshakes lost to the air: attempt 7");
    succeed(true);
    CHECK(until_state(WIFI_ST_JOINED, 1e6) && !RB.wifi.auth_fails && RB.wifi.reason == WIFI_R_NONE,
          "handshakes lost to the air: joined in the end (state %u)", RB.wifi.state);
    CHECK(RB.bt.state == BT_STATE_READY && F.violations == 0, "wrong passphrase: Bluetooth READY, no violations");
    // A reason-2 deauthentication during the handshake counts the same way.
    wj_setup();
    wifi_join_set(&RB.wifi, &C, true, now32());
    for (int n = 0; n < 3; n++) {
        until_ssid(F.nlog, 40e6);
        fake_queue_event_ex(&F, E_SET_SSID, 0, 0, 0);
        fake_queue_event_ex(&F, E_DEAUTH_IND, 0, 2, 0);
        until_state(n < 2 ? WIFI_ST_RETRY_WAIT : WIFI_ST_FAILED, 1e6);
    }
    CHECK(RB.wifi.state == WIFI_ST_FAILED && RB.wifi.reason == WIFI_R_AUTH_FAILED,
          "reason-2 deauth three times: AUTH_FAILED");
    // New settings start over.
    wifi_join_set(&RB.wifi, &C, true, now32());
    CHECK(until_ssid(F.nlog, 2e6) >= 0 && RB.wifi.auth_fails == 0, "new settings after FAILED: joining again");
}

static void test_link_loss(void) {
    wj_setup();
    creds("TestNet", "correct horse", WIFI_KEY_PASSPHRASE, WIFI_SEC_WPA2);
    wifi_join_set(&RB.wifi, &C, true, now32());
    until_ssid(0, 1e6);
    succeed(true);
    CHECK(until_state(WIFI_ST_JOINED, 1e6), "link loss: joined first");
    run_us(3e6);
    fake_queue_event_ex(&F, E_LINK, 0, 0, 0);
    CHECK(until_state(WIFI_ST_RETRY_WAIT, 1e6) && RB.wifi.reason == WIFI_R_LINK_LOST && RB.wifi.losses == 1,
          "link loss: LINK_LOST, RETRY_WAIT (state %u reason %u)", RB.wifi.state, RB.wifi.reason);
    uint32_t wait = RB.wifi.t_us - now32();
    CHECK(wait <= 1000000u && wait > 900000u, "link loss: first retry after 1 s (%u ms)", wait / 1000);
    int from = F.nlog;
    CHECK(until_ssid(from, 3e6) >= 0, "link loss: rejoin attempt");
    succeed(true);
    CHECK(until_state(WIFI_ST_JOINED, 1e6) && RB.wifi.joins == 2, "link loss: joined again");

    // A missed link-down event: the BSSID query fails twice and the join notices.
    run_us(3e6);
    F.unassociated = true;
    CHECK(until_state(WIFI_ST_RETRY_WAIT, 12e6) && RB.wifi.reason == WIFI_R_LINK_LOST,
          "silent loss: BSSID refusals end the link (state %u reason %u)", RB.wifi.state, RB.wifi.reason);
    F.unassociated = false;
    from = F.nlog;
    CHECK(until_ssid(from, 3e6) >= 0 && fake_find_ioctl(&F, C_DISASSOC, NULL) >= 0,
          "silent loss: the next attempt is a full join");
    CHECK(RB.bt.state == BT_STATE_READY && F.violations == 0, "link loss: Bluetooth READY, no violations");
}

static void test_timeout_and_leave(void) {
    wj_setup();
    creds("TestNet", "correct horse", WIFI_KEY_PASSPHRASE, WIFI_SEC_WPA2);
    wifi_join_set(&RB.wifi, &C, true, now32());
    until_ssid(0, 1e6);
    CHECK(until_state(WIFI_ST_RETRY_WAIT, 16e6) && RB.wifi.reason == WIFI_R_TIMEOUT, "silence: TIMEOUT after 15 s");
    int from = F.nlog;
    until_ssid(from, 3e6);
    CHECK(from < F.nlog && F.log[from].cmd == C_DISASSOC, "after a timeout the next attempt disassociates first");

    // Settings changed while an ioctl is out: its answer is collected, never taken by another user.
    wifi_join_set(&RB.wifi, &C, true, now32());
    double t0 = F.now;
    while (!(RB.wifi.step & 0x80) && F.now - t0 < 1e6) up_pass();
    CHECK(RB.wifi.step & 0x80, "orphan: an ioctl is out");
    wifi_join_set(&RB.wifi, &C, true, now32());
    CHECK(RB.wifi.orphan, "orphan: marked");
    from = F.nlog;
    CHECK(until_ssid(from, 2e6) >= 0 && !RB.wifi.orphan, "orphan: collected, the new attempt proceeds");
    succeed(true);
    CHECK(until_state(WIFI_ST_JOINED, 1e6), "orphan: joined");

    // Forgetting while joined disassociates and stays OFF.
    from = F.nlog;
    wifi_join_set(&RB.wifi, NULL, true, now32());
    run_us(200e3);
    bool dis = false;
    for (int i = from; i < F.nlog; i++) dis |= F.log[i].cmd == C_DISASSOC;
    CHECK(dis && RB.wifi.state == WIFI_ST_OFF && !RB.wifi.leave, "forget while joined: disassociated, OFF");
    CHECK(radio_ioctl_idle(&RB.svc), "forget: ioctl engine idle afterwards");
    int n0 = F.nlog;
    run_us(5e6);
    CHECK(F.nlog == n0 || fake_find_ioctl(&F, C_SSID, NULL) < n0, "forget: no further join ioctls");
    CHECK(F.violations == 0 && RB.bt.state == BT_STATE_READY, "leave: no violations, Bluetooth READY");
}

static void test_radio_restart(void) {
    wj_setup();
    creds("TestNet", "correct horse", WIFI_KEY_PASSPHRASE, WIFI_SEC_WPA2);
    wifi_join_set(&RB.wifi, &C, true, now32());
    until_ssid(0, 1e6);
    succeed(true);
    until_state(WIFI_ST_JOINED, 1e6);
    radio_boot_restart(&RB, false);
    CHECK(RB.wifi.state == WIFI_ST_WAIT_RADIO && RB.wifi.reason == WIFI_R_RADIO && !RB.wifi.configured,
          "radio restart: WAIT_RADIO, reason RADIO");
    double t0 = F.now;
    while (RB.state == RADIO_STATE_BOOTING && F.now - t0 < 5e6) pass();
    int from = F.nlog;
    CHECK(until_ssid(from, 2e6) >= 0, "radio restart: joins again once UP");
    // While BOOTING nothing of the join ran (the boot sequence check covers the order).
    CHECK(fake_find_ioctl(&F, C_WSEC, NULL) >= 0, "radio restart: full script");
}

static void test_country(void) {
    setup(&g_blobs);
    CHECK(memcmp(RB.country, RADIO_WIFI_COUNTRY, 2) == 0 && RB.country_rev == RADIO_WIFI_COUNTRY_REV,
          "the fixed code is asked for by default");
    memcpy(RB.country, "GB", 2);
    boot(false);
    check_up("country GB");
    int i = fake_find_ioctl(&F, C_SETVAR, "country");
    CHECK(i >= 0 && memcmp(F.log[i].data, "GB", 2) == 0 && memcmp(F.log[i].data + 8, "GB", 2) == 0,
          "country GB sent as abbreviation and code");
    CHECK(memcmp(RB.country_eff, "GB", 2) == 0 && RB.country_flags == 0, "country GB read back, no fallback");
    setup(&g_blobs);
    F.bad_country = "QQ";
    memcpy(RB.country, "QQ", 2);
    boot(false);
    CHECK(RB.state == RADIO_STATE_UP, "refused country: the boot still reaches UP (error %u)", RB.error);
    CHECK(memcmp(RB.country_eff, "XX", 2) == 0 && (RB.country_flags & RADIO_COUNTRY_FALLBACK),
          "refused country: XX in use, fallback flagged");
    CHECK(RB.country_status == -2, "refused country: the radio's status kept (%d)", RB.country_status);
    i = -1;
    for (int k = 0; k < F.nlog; k++)
        if (F.log[k].cmd == C_SETVAR && strcmp(F.log[k].name, "country") == 0) i = k;
    int32_t rev = 0;
    if (i >= 0) memcpy(&rev, F.log[i].data + 4, 4);
    CHECK(i >= 0 && memcmp(F.log[i].data, "XX", 2) == 0 && rev == -1, "refused country: XX asked with revision -1");
    CHECK(F.violations == 0, "country: no violations (%s)", F.first_violation);
}

// Joined on a WPA2 network with the first link queries answered.
static void joined_setup(const char *what) {
    wj_setup();
    creds("TestNet", "correct horse", WIFI_KEY_PASSPHRASE, WIFI_SEC_WPA2);
    wifi_join_set(&RB.wifi, &C, true, now32());
    until_ssid(0, 1e6);
    succeed(true);
    CHECK(until_state(WIFI_ST_JOINED, 1e6), "%s: joined first", what);
    run_us(3e6);
}

// Keeps n data frames queued, as an inbound flood the host cannot drain does.
static void flood_for(double us, int n) {
    double t0 = F.now;
    while (F.now - t0 < us) {
        while (fake_queue_len(&F) < n) fake_queue_data(&F, 200);
        up_pass();
    }
}

// A flood freezes the radio's credit. Link queries that never go out are no sign of a lost
// link; an explicit event, a refused query or a silent radio still are.
static void test_busy_and_dead_radio(void) {
    joined_setup("flood");
    uint32_t to0 = RB.svc.stats.ioctl_timeouts;
    uint16_t losses = RB.wifi.losses;
    F.nlog = 0;   // the ioctl log keeps the first FAKE_LOG_MAX only
    int n0 = 0;
    F.credit_frozen = true;
    flood_for(30e6, 8);
    int queries = 0;
    for (int i = n0; i < F.nlog; i++) queries += F.log[i].cmd == C_BSSID || F.log[i].cmd == C_RSSI;
    printf("flood: 30 s with credit frozen: %d link queries sent, %u ioctl timeouts\n", queries,
           RB.svc.stats.ioctl_timeouts - to0);
    CHECK(RB.wifi.state == WIFI_ST_JOINED && RB.wifi.losses == losses, "flood: still JOINED (state %u reason %u)",
          RB.wifi.state, RB.wifi.reason);
    CHECK(queries >= 1 && RB.svc.stats.ioctl_timeouts > to0, "flood: queries went out on the reserve, then starved");
    F.credit_frozen = false;
    F.stall_pending = true;   // the radio's credit update once it has buffers again
    F.rssi = -41;
    run_us(6e6);
    CHECK(RB.wifi.rssi == -41 && RB.wifi.link_errs == 0, "flood over: link queries answered again (RSSI %d)",
          RB.wifi.rssi);
    CHECK(RB.bt.state == BT_STATE_READY && F.violations == 0, "flood: Bluetooth READY, no violations (%s)",
          F.first_violation);

    // Disassociation event.
    joined_setup("disassoc");
    fake_queue_event_ex(&F, 12, 0, 8, 0);
    CHECK(until_state(WIFI_ST_RETRY_WAIT, 1e6) && RB.wifi.reason == WIFI_R_LINK_LOST,
          "disassoc event: LINK_LOST (state %u reason %u)", RB.wifi.state, RB.wifi.reason);

    // A radio that takes requests but never answers them.
    joined_setup("no answers");
    F.no_resp = true;
    CHECK(until_state(WIFI_ST_RETRY_WAIT, 15e6) && RB.wifi.reason == WIFI_R_LINK_LOST,
          "no answers: LINK_LOST (state %u reason %u)", RB.wifi.state, RB.wifi.reason);
    F.no_resp = false;

    // A radio that goes silent: no frames, no credit, F2 never ready.
    joined_setup("silent");
    F.credit_frozen = true;
    F.credit = F.expect_seq;
    CHECK(until_state(WIFI_ST_RETRY_WAIT, 15e6) && RB.wifi.reason == WIFI_R_LINK_LOST,
          "silent radio: LINK_LOST (state %u reason %u)", RB.wifi.state, RB.wifi.reason);
    F.credit_frozen = false;
}

// No first handshake message (PSK_SUP status 4) is not a wrong key: retries never stop.
static void test_no_m1_retries(void) {
    wj_setup();
    creds("TestNet", "correct horse", WIFI_KEY_PASSPHRASE, WIFI_SEC_WPA2);
    wifi_join_set(&RB.wifi, &C, true, now32());
    for (int n = 0; n < 4; n++) {
        CHECK(until_ssid(F.nlog, 40e6) >= 0, "no M1: attempt %d", n + 1);
        fake_queue_event_ex(&F, E_SET_SSID, 0, 0, 0);
        fake_queue_event_ex(&F, E_PSK_SUP, 4, 15, 0);
        CHECK(until_state(WIFI_ST_RETRY_WAIT, 1e6) && RB.wifi.reason == WIFI_R_JOIN_FAILED && RB.wifi.auth_fails == 0,
              "no M1: attempt %d is JOIN_FAILED, not counted (state %u reason %u)", n + 1, RB.wifi.state, RB.wifi.reason);
    }
    CHECK(until_ssid(F.nlog, 40e6) >= 0, "no M1: a fifth attempt follows");
    succeed(true);
    CHECK(until_state(WIFI_ST_JOINED, 1e6), "no M1: joins once the AP answers");
}

// AUTH events. No answer to the authentication (status 2 or 5) says nothing about the key, whatever the
// security: retries go on. A refusal (1) three times in a row is a wrong password.
static void test_auth_events(void) {
    static const uint8_t st[] = { 2, 5, 2, 2, 5 };
    for (int sae = 0; sae < 2; sae++) {
        wj_setup();
        creds("TestNet", "correct horse", WIFI_KEY_PASSPHRASE, sae ? WIFI_SEC_WPA3 : WIFI_SEC_WPA2);
        wifi_join_set(&RB.wifi, &C, true, now32());
        for (unsigned n = 0; n < sizeof st; n++) {
            CHECK(until_ssid(F.nlog, 40e6) >= 0, "no auth answer: attempt %u", n + 1);
            fake_queue_event_ex(&F, E_AUTH, st[n], 0, 0);
            CHECK(until_state(WIFI_ST_RETRY_WAIT, 1e6) && RB.wifi.reason == WIFI_R_JOIN_FAILED && !RB.wifi.auth_fails,
                  "no auth answer %u: state %u reason %u", n + 1, RB.wifi.state, RB.wifi.reason);
        }
        // Two refusals, an attempt lost to the air, then three: only the three in a row stop the retries.
        static const uint8_t mix[] = { 1, 1, 2, 1, 1, 1 };
        for (unsigned n = 0; n < sizeof mix; n++) {
            until_ssid(F.nlog, 40e6);
            fake_queue_event_ex(&F, E_AUTH, mix[n], 0, 0);
            uint8_t want = n < 5 ? WIFI_ST_RETRY_WAIT : WIFI_ST_FAILED;
            CHECK(until_state(want, 1e6), "auth refusals: event %u ends in state %u", n + 1, RB.wifi.state);
        }
        CHECK(RB.wifi.reason == WIFI_R_AUTH_FAILED, "auth refusals: AUTH_FAILED (%u)", RB.wifi.reason);
    }
}

int main(void) {
    make_synthetic();
    make_synthetic_bt();
    RadioBlobs syn = { syn_fw, syn_fw_len, syn_clm, syn_clm_len, syn_nvram, syn_nvram_len, syn_bt, syn_bt_len };
    g_blobs = syn;
    test_sequences();
    test_not_found_backoff();
    test_owed();
    test_wrong_passphrase();
    test_link_loss();
    test_busy_and_dead_radio();
    test_no_m1_retries();
    test_auth_events();
    test_timeout_and_leave();
    test_radio_restart();
    test_country();
    printf("wifi_join_test: worst radio_boot_poll while UP %.1f us\n", g_worst_up);
    fake_free(&F);
    free(syn_fw);
    free(syn_clm);
    free(syn_nvram);
#ifdef RADIO_TEST_GATED
    printf("gate: Wi-Fi share not due at entry in %u of %u UP passes\n", g_gate_idle, g_gate_passes);
#endif
    return test_summary("wifi_join_test");
}
