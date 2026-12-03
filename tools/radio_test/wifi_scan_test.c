/*
 * wifi_scan_test.c: escan, result parsing and the F2 read length against fake_radio.c,
 * reusing the radio_boot_test.c harness. research_wifi.md 1.6.
 */
#define RADIO_BOOT_TEST_NO_MAIN
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-const-variable"
#include "radio_boot_test.c"

#include "wifi_join.h"
#include "wifi_scan.h"

#define TAB_CAP 8
static WifiScanEntry g_tab[TAB_CAP];
static uint8_t g_ssid[33];
static double g_worst;

static uint32_t now32(void) { return (uint32_t)F.now; }

static void sc_pass(void) {
    double t0 = F.now;
    radio_boot_poll(&RB);
    if (F.now - t0 > g_worst) g_worst = F.now - t0;
    fake_advance(&F, PASS_US);
}

static bool run_until_scan_done(double limit_us) {
    double t0 = F.now;
    while (wifi_scan_busy(&RB.scan) && F.now - t0 < limit_us) sc_pass();
    return !wifi_scan_busy(&RB.scan);
}

static void sc_setup(void) {
    bt_setup(&g_blobs);
    boot(false);
    CHECK(RB.state == RADIO_STATE_UP && bt_run(3e6), "scan setup: radio UP and Bluetooth READY");
    F.escan_ms = 400;
    F.escan_final_status = 0;
    g_worst = 0;
}

// RSN IE: version 1, group, pairwise list, AKM list (suite types under 00-0F-AC).
static uint16_t rsn_ie(uint8_t *p, uint8_t group, const uint8_t *pw, int npw, const uint8_t *akm, int nakm) {
    uint8_t *q = p + 2;
    *q++ = 1; *q++ = 0;
    *q++ = 0x00; *q++ = 0x0F; *q++ = 0xAC; *q++ = group;
    *q++ = (uint8_t)npw; *q++ = 0;
    for (int i = 0; i < npw; i++) { *q++ = 0x00; *q++ = 0x0F; *q++ = 0xAC; *q++ = pw[i]; }
    *q++ = (uint8_t)nakm; *q++ = 0;
    for (int i = 0; i < nakm; i++) { *q++ = 0x00; *q++ = 0x0F; *q++ = 0xAC; *q++ = akm[i]; }
    p[0] = 48;
    p[1] = (uint8_t)(q - p - 2);
    return (uint16_t)(q - p);
}

// WPA vendor IE (00-50-F2 type 1), TKIP group and pairwise, PSK.
static uint16_t wpa_ie(uint8_t *p) {
    static const uint8_t ie[] = { 221, 22, 0x00, 0x50, 0xF2, 1, 1, 0, 0x00, 0x50, 0xF2, 2, 1, 0,
                                  0x00, 0x50, 0xF2, 2, 1, 0, 0x00, 0x50, 0xF2, 2 };
    memcpy(p, ie, sizeof ie);
    return sizeof ie;
}

static const WifiScanEntry *find(const char *ssid) {
    for (int i = 0; i < RB.scan.n; i++)
        if (g_tab[i].ssid_len == strlen(ssid) && memcmp(g_tab[i].ssid, ssid, g_tab[i].ssid_len) == 0)
            return &g_tab[i];
    return NULL;
}

static void test_scan_parse(void) {
    sc_setup();
    uint8_t ies[FAKE_IE_MAX];
    uint16_t n;
    static const uint8_t aes[] = { 4 }, both[] = { 2, 4 }, psk[] = { 2 }, sae[] = { 8 }, psk_sae[] = { 2, 8 },
                         dot1x[] = { 1 };
    const uint8_t a1[6] = { 2, 0, 0, 0, 0, 1 }, a2[6] = { 2, 0, 0, 0, 0, 2 }, a3[6] = { 2, 0, 0, 0, 0, 3 },
                  a4[6] = { 2, 0, 0, 0, 0, 4 }, a5[6] = { 2, 0, 0, 0, 0, 5 }, a6[6] = { 2, 0, 0, 0, 0, 6 },
                  a7[6] = { 2, 0, 0, 0, 0, 7 };
    n = rsn_ie(ies, 4, aes, 1, psk, 1);
    fake_scan_add(&F, "Wpa2Net", a1, 6, -50, 0x0011, ies, n);
    // WPA/WPA2 mixed with a TKIP group, the case that hid behind NOT_FOUND on the bench.
    n = rsn_ie(ies, 2, both, 2, psk, 1);
    n = (uint16_t)(n + wpa_ie(ies + n));
    fake_scan_add(&F, "Homelab Network", a2, 13, -40, 0x0011, ies, n);
    n = rsn_ie(ies, 4, aes, 1, sae, 1);
    fake_scan_add(&F, "Wpa3Net", a3, 1, -70, 0x0011, ies, n);
    n = rsn_ie(ies, 4, aes, 1, psk_sae, 2);
    fake_scan_add(&F, "Transition", a4, 11, -60, 0x0011, ies, n);
    fake_scan_add(&F, "OpenNet", a5, 3, -80, 0x0001, NULL, 0);
    n = rsn_ie(ies, 4, aes, 1, dot1x, 1);
    fake_scan_add(&F, "Corp", a6, 1, -65, 0x0011, ies, n);
    // A beacon whose IEs run past the 640-byte packet buffer: kept, flagged as cut.
    memset(ies, 0, sizeof ies);
    for (n = 0; n + 102 <= 700; n += 102) { ies[n] = 221; ies[n + 1] = 100; }
    n = (uint16_t)(n + rsn_ie(ies + n, 4, aes, 1, psk, 1));
    fake_scan_add(&F, "BigBeacon", a7, 6, -55, 0x0011, ies, n);

    wifi_scan_start(&RB.scan, g_tab, TAB_CAP, NULL);
    CHECK(run_until_scan_done(3e6), "scan: finished");
    CHECK(RB.scan.state == WIFI_SCAN_DONE && RB.scan.status == 0, "scan: DONE, status %d", (int)RB.scan.status);
    CHECK(RB.scan.n == 7 && RB.scan.heard == 14 && RB.scan.dropped == 0,
          "scan: 7 entries from 14 results (n %u heard %u dropped %u)", RB.scan.n, RB.scan.heard, RB.scan.dropped);
    int e = fake_find_ioctl(&F, 263, "escan");
    CHECK(e >= 0 && F.log[e].len == 76, "scan: escan iovar with 76-byte parameters");
    if (e >= 0) CHECK(F.log[e].data[0] == 1 && F.log[e].data[4] == 1 && F.log[e].data[50] == 2,
                      "scan: version 1, action start, any BSS type");
    const WifiScanEntry *w;
    w = find("Wpa2Net");
    CHECK(w && w->sec == (WIFI_SCAN_PRIVACY | WIFI_SCAN_WPA2) && w->cipher == (WIFI_SCAN_P_AES | WIFI_SCAN_G_AES) &&
          w->channel == 6 && w->rssi == -50 && w->seen == 2 && memcmp(w->bssid, a1, 6) == 0, "scan: WPA2 AES entry");
    w = find("Homelab Network");
    CHECK(w && w->sec == (WIFI_SCAN_PRIVACY | WIFI_SCAN_WPA | WIFI_SCAN_WPA2) &&
          w->cipher == (WIFI_SCAN_P_TKIP | WIFI_SCAN_P_AES | WIFI_SCAN_G_TKIP) && w->channel == 13,
          "scan: WPA/WPA2 mixed, TKIP group, channel 13");
    w = find("Wpa3Net");
    CHECK(w && w->sec == (WIFI_SCAN_PRIVACY | WIFI_SCAN_WPA3), "scan: WPA3 SAE entry");
    w = find("Transition");
    CHECK(w && w->sec == (WIFI_SCAN_PRIVACY | WIFI_SCAN_WPA2 | WIFI_SCAN_WPA3), "scan: WPA2/WPA3 transition entry");
    w = find("OpenNet");
    CHECK(w && w->sec == 0 && w->cipher == 0, "scan: open entry");
    w = find("Corp");
    CHECK(w && w->sec == (WIFI_SCAN_PRIVACY | WIFI_SCAN_ENTERPRISE), "scan: 802.1X entry");
    w = find("BigBeacon");
    CHECK(w && (w->sec & WIFI_SCAN_CUT) && !(w->sec & WIFI_SCAN_WPA2), "scan: a cut beacon is kept and flagged");
    CHECK(RB.svc.stats.frame_errors == 0 && F.violations == 0, "scan: no frame errors or contract violations");
    CHECK(g_worst < 100.0, "scan: worst radio_boot_poll %.1f us under 100", g_worst);
}

static void test_scan_full_directed_stop(void) {
    sc_setup();
    for (int i = 0; i < 12; i++) {
        uint8_t b[6] = { 2, 0, 0, 0, 1, (uint8_t)i };
        char name[16];
        snprintf(name, sizeof name, "Net%02d", i);
        fake_scan_add(&F, name, b, 1, (int16_t)(-90 + 3 * i), 0x0001, NULL, 0);
    }
    wifi_scan_start(&RB.scan, g_tab, TAB_CAP, NULL);
    CHECK(run_until_scan_done(3e6) && RB.scan.state == WIFI_SCAN_DONE, "full table: DONE");
    int8_t weakest = 0;
    for (int i = 0; i < RB.scan.n; i++) if (g_tab[i].rssi < weakest) weakest = g_tab[i].rssi;
    CHECK(RB.scan.n == TAB_CAP && weakest == -78 && RB.scan.dropped == 8,
          "full table: the 8 strongest kept (weakest %d, dropped %u)", weakest, RB.scan.dropped);

    g_ssid[0] = 5;
    memcpy(g_ssid + 1, "Net03", 5);
    wifi_scan_start(&RB.scan, g_tab, TAB_CAP, g_ssid);
    CHECK(run_until_scan_done(3e6) && RB.scan.n == 1 && find("Net03"), "directed: only the named network");
    CHECK(F.escan_ssid_len == 5, "directed: SSID sent in the escan parameters");

    // Stopped while running: the old scan's results and final event are ignored by the next one.
    wifi_scan_start(&RB.scan, g_tab, TAB_CAP, NULL);
    while (RB.scan.state != WIFI_SCAN_RUNNING) sc_pass();
    wifi_scan_stop(&RB.scan);
    for (int i = 0; i < 20; i++) sc_pass();
    wifi_scan_start(&RB.scan, g_tab, TAB_CAP, NULL);
    CHECK(run_until_scan_done(3e6) && RB.scan.state == WIFI_SCAN_DONE && RB.scan.n == TAB_CAP,
          "restart after stop: DONE with a full table");
    for (int i = 0; i < RB.scan.n; i++)
        CHECK(g_tab[i].seen <= 2, "restart after stop: no results from the stopped scan (seen %u)", g_tab[i].seen);

    // No final event: the run timeout fails the scan.
    F.escan_no_final = true;
    wifi_scan_start(&RB.scan, g_tab, TAB_CAP, NULL);
    CHECK(run_until_scan_done(10e6) && RB.scan.state == WIFI_SCAN_FAILED, "no final event: FAILED by timeout");
    F.escan_no_final = false;
    F.escan_final_status = 4;
    wifi_scan_start(&RB.scan, g_tab, TAB_CAP, NULL);
    CHECK(run_until_scan_done(3e6) && RB.scan.state == WIFI_SCAN_FAILED && RB.scan.status == 4,
          "aborted final event: FAILED with its status (state %u status %d)", RB.scan.state, (int)RB.scan.status);
    F.escan_final_status = 0;

    wifi_scan_start(&RB.scan, g_tab, TAB_CAP, NULL);
    radio_boot_restart(&RB, false);
    CHECK(RB.scan.state == WIFI_SCAN_FAILED && !RB.scan.out, "radio restart: a waiting scan fails");
}

// The scan waits for a join attempt to end.
static void test_scan_waits_for_join(void) {
    sc_setup();
    static WifiCreds c;
    memset(&c, 0, sizeof c);
    c.ssid_len = 4;
    memcpy(c.ssid, "Gone", 4);
    c.security = WIFI_SEC_OPEN;
    wifi_join_set(&RB.wifi, &c, true, now32());
    while (RB.wifi.state != WIFI_ST_JOINING) sc_pass();
    wifi_scan_start(&RB.scan, g_tab, TAB_CAP, NULL);
    for (int i = 0; i < 200; i++) sc_pass();
    CHECK(RB.scan.state == WIFI_SCAN_WAITING && fake_find_ioctl(&F, 263, "escan") < 0,
          "join attempt: the scan waits");
    fake_queue_event_ex(&F, 0, 3, 0, 0);   // SET_SSID: not found
    CHECK(run_until_scan_done(3e6) && RB.scan.state == WIFI_SCAN_DONE, "join attempt over: the scan runs");
    wifi_join_set(&RB.wifi, NULL, true, now32());
}

// Back-to-back frames of unaligned length, as a LAN's multicast bursts arrive once joined.
static void test_unaligned_burst(void) {
    sc_setup();
    static const uint16_t pay[] = { 647, 656, 699, 656, 290, 1301, 3, 1, 2 };
    uint32_t rx0 = RB.svc.stats.f2_rx;
    for (unsigned i = 0; i < sizeof pay / sizeof pay[0]; i++) fake_queue_data(&F, pay[i]);
    fake_queue_event(&F, 16, 0);
    for (int i = 0; i < 400; i++) sc_pass();
    CHECK(RB.svc.stats.f2_rx - rx0 >= 10 && RB.svc.stats.events >= 1, "burst: every frame read, the event parsed");
    CHECK(RB.svc.stats.frame_errors == 0 && F.f2_overreads == 0 && F.violations == 0,
          "burst: read lengths match the frames (errors %u, overreads %u)", RB.svc.stats.frame_errors,
          F.f2_overreads);
}

int main(void) {
    make_synthetic();
    make_synthetic_bt();
    RadioBlobs syn = { syn_fw, syn_fw_len, syn_clm, syn_clm_len, syn_nvram, syn_nvram_len, syn_bt, syn_bt_len };
    g_blobs = syn;
    test_scan_parse();
    test_scan_full_directed_stop();
    test_scan_waits_for_join();
    test_unaligned_burst();
    fake_free(&F);
    free(syn_fw);
    free(syn_clm);
    free(syn_nvram);
    return test_summary("wifi_scan_test");
}
