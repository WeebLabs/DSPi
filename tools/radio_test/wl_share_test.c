/*
 * wl_share_test.c: AirPlay and the Bluetooth sink side by side (radio/wl_share.h), through a model of the
 * two glue polls (airplay_poll(), bt_audio_poll()) in either order. The refusals themselves run on the
 * real protocol code in ap_recv_test.c (453) and bt_host_test.c (AVDTP Start).
 *   wl_share_test [fuzz steps]   (default 200,000)
 */
#include <stdint.h>
#include <stdlib.h>

#include "wl_share.h"
#include "test_util.h"

enum { IN_USB, IN_I2S, IN_SPDIF, IN_BT, IN_AP, IN_COUNT };
static const char *const k_in[IN_COUNT] = { "USB", "I2S", "S/PDIF", "Bluetooth", "AirPlay" };
// AirPlay holds the arena (and is advertised) only as the selected input.
static bool ap_sel(int in) { return in == IN_AP; }

typedef struct {
    bool ap_on, sink_on, disc, conn, auto_sw, le_on;   // stored settings
    int input;
    bool ap_leased, bt_held;                             // what the polls hold
    uint8_t scan;                                        // Write_Scan_Enable as reach_sync() leaves it
} Model;

static uint8_t cfg_scan(const Model *m) { return (uint8_t)((m->disc ? 1u : 0u) | (m->conn ? 2u : 0u)); }

// airplay_poll(), and airplay_deselect() when the input moved off AirPlay under a held lease.
static void ap_poll(Model *m) {
    if (!m->ap_on || (m->ap_leased && !ap_sel(m->input))) m->ap_leased = false;
    if (!m->ap_leased && wl_share_ap_lease(m->ap_on, ap_sel(m->input))) m->ap_leased = true;
}

// bt_audio_poll(): the lease, then reach_sync().
static void bt_poll(Model *m) {
    if (!wl_share_bt_lease(m->sink_on, m->le_on)) {
        m->bt_held = false;
        m->scan = 0;
        return;
    }
    m->bt_held = true;
    m->scan = wl_share_bt_reachable(m->sink_on, m->auto_sw, m->input == IN_BT) ? cfg_scan(m) : 0u;
}

// One wireless pass: wireless.c runs AirPlay first; the reverse order must give the same result.
static void pass(Model *m, bool bt_first) {
    if (bt_first) {
        bt_poll(m);
        ap_poll(m);
    } else {
        ap_poll(m);
        bt_poll(m);
    }
}

// What each side must show after a pass, from the settings and the input alone: no history, no order.
static void expect(const Model *m, const char *where) {
    bool ap = m->ap_on && ap_sel(m->input), bt = m->sink_on || m->le_on;
    uint8_t scan = m->sink_on && (m->auto_sw || m->input == IN_BT) ? cfg_scan(m) : 0u;
    CHECK(m->ap_leased == ap, "%s: AirPlay %s (want %s; AirPlay %d sink %d BLE %d input %s)", where,
          m->ap_leased ? "leased" : "not leased", ap ? "leased" : "not", m->ap_on, m->sink_on, m->le_on, k_in[m->input]);
    CHECK(m->bt_held == bt && m->scan == scan, "%s: Bluetooth held %d scan %u (want %d, %u; AirPlay %d sink %d BLE %d input %s)",
          where, m->bt_held, m->scan, bt, scan, m->ap_on, m->sink_on, m->le_on, k_in[m->input]);
}

// Boot: every setting and input, both poll orders, three passes. The bench unit's case (bt_cfg 0x0F,
// AirPlay on and the input) must come up with both: AirPlay leased and scan 3.
static void boot_tests(void) {
    for (unsigned bits = 0; bits < 64; bits++)
        for (int in = 0; in < IN_COUNT; in++)
            for (int order = 0; order < 2; order++) {
                Model m = { bits & 1, (bits >> 1) & 1, (bits >> 2) & 1, (bits >> 3) & 1, (bits >> 4) & 1, (bits >> 5) & 1, in,
                            false, false, 0 };
                for (int p = 0; p < 3; p++) pass(&m, order != 0);
                expect(&m, order ? "boot, Bluetooth polled first" : "boot, AirPlay polled first");
            }
    for (int order = 0; order < 2; order++) {
        Model m = { true, true, true, true, true, false, IN_AP, false, false, 0 };
        pass(&m, order != 0);
        CHECK(m.ap_leased && m.bt_held && m.scan == 3, "bench unit at boot (order %d): AirPlay leased, scan 3 (%d, %u)", order,
              m.ap_leased, m.scan);
    }
}

// The 2026-12-13 bench sequence: each enable off and on again, in both orders, from both boot orders.
static void toggle_tests(void) {
    for (int order = 0; order < 2; order++)
        for (int first = 0; first < 2; first++) {
            Model m = { true, true, true, true, true, false, IN_AP, false, false, 0 };
            pass(&m, order != 0);
            for (int k = 0; k < 2; k++) {
                bool *a = (first ^ k) ? &m.sink_on : &m.ap_on;
                *a = false;
                pass(&m, order != 0);
                expect(&m, "one enable off");
                *a = true;
                pass(&m, order != 0);
                CHECK(m.ap_leased && m.bt_held && m.scan == 3, "back on (order %d, first %d, step %d): both available", order,
                      first, k);
            }
        }
}

// BLE control holds the host in every combination and never makes Bluetooth reachable for audio by itself.
static void ble_tests(void) {
    for (unsigned bits = 0; bits < 4; bits++)
        for (int in = 0; in < IN_COUNT; in++) {
            Model m = { bits & 1, (bits >> 1) & 1, true, true, false, true, in, false, false, 0 };
            pass(&m, false);
            CHECK(m.bt_held, "BLE on: host held (AirPlay %d sink %d input %s)", m.ap_on, m.sink_on, k_in[in]);
            CHECK(m.sink_on || m.scan == 0, "BLE alone: scan 0");
            CHECK(m.ap_leased == (m.ap_on && ap_sel(in)), "BLE on: AirPlay unaffected");
        }
}

// Auto switch: reachable from any input with it set; without it, only while Bluetooth is the input.
static void auto_tests(void) {
    for (int in = 0; in < IN_COUNT; in++)
        for (int a = 0; a < 2; a++) {
            Model m = { true, true, true, true, a != 0, false, in, false, false, 0 };
            pass(&m, false);
            CHECK(m.scan == (a || in == IN_BT ? 3u : 0u), "auto switch %d, input %s: scan %u", a, k_in[in], m.scan);
        }
}

// Who may start. An idle phone (connected, AVDTP open, not streaming) and an AirPlay client that has only
// probed are not streams; the start becomes possible again as soon as the other stream ends.
static void start_tests(void) {
    CHECK(wl_share_ap_start_ok(false) && wl_share_bt_start_ok(false), "neither streaming: both may start");
    CHECK(!wl_share_ap_start_ok(true), "A2DP streaming: an AirPlay stream is refused");
    CHECK(!wl_share_bt_start_ok(true), "AirPlay playing: AVDTP Start is refused");
    bool bt_streaming = true, ap_playing = false;
    CHECK(!wl_share_ap_start_ok(bt_streaming), "phone plays");
    bt_streaming = false;   // AVDTP Suspend, Close or the link going
    CHECK(wl_share_ap_start_ok(bt_streaming), "phone stopped: AirPlay may start, no setting changed");
    ap_playing = true;
    CHECK(!wl_share_bt_start_ok(ap_playing) && wl_share_ap_start_ok(bt_streaming), "AirPlay plays: phone refused");
    ap_playing = false;   // FLUSH, TEARDOWN, or 5 s without audio
    CHECK(wl_share_bt_start_ok(ap_playing), "AirPlay stopped: the phone may start");
}

// Idle AirPlay (selected, no stream) never holds Bluetooth off: an auto switch can take the input, and
// AirPlay's lease and advertisement end with it.
static void selected_tests(void) {
    Model m = { true, true, true, true, true, false, IN_AP, false, false, 0 };
    pass(&m, false);
    CHECK(m.ap_leased && m.scan == 3 && wl_share_bt_start_ok(false), "AirPlay selected and idle: Bluetooth reachable and may start");
    m.input = IN_BT;   // the auto switch
    pass(&m, false);
    CHECK(!m.ap_leased && m.scan == 3, "Bluetooth took the input: AirPlay not leased, not advertised");
    m.input = IN_AP;   // the return on disconnect
    pass(&m, true);
    CHECK(m.ap_leased, "back on AirPlay: leased again");
}

// Random settings and inputs between passes in random order: the outcome never depends on what held what before.
static void fuzz(long n) {
    srand(12345);
    Model m = { true, true, true, true, true, false, IN_I2S, false, false, 0 };
    for (long i = 0; i < n; i++) {
        int r = rand() % 8;
        if (r == 0) m.ap_on = !m.ap_on;
        else if (r == 1) m.sink_on = !m.sink_on;
        else if (r == 2) m.le_on = !m.le_on;
        else if (r == 3) m.auto_sw = !m.auto_sw;
        else if (r == 4) m.input = rand() % IN_COUNT;
        else if (r == 5) m.disc = !m.disc;
        else if (r == 6) m.conn = !m.conn;
        pass(&m, rand() & 1);
        expect(&m, "fuzz");
    }
}

int main(int argc, char **argv) {
    boot_tests();
    toggle_tests();
    ble_tests();
    auto_tests();
    start_tests();
    selected_tests();
    fuzz(argc > 1 ? atol(argv[1]) : 200000);
    return test_summary("wl_share_test");
}
