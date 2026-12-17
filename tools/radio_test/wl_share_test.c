/*
 * wl_share_test.c: AirPlay and the Bluetooth sink side by side (radio/wl_share.h), through a model of the
 * two glue polls (airplay_poll(), bt_audio_poll()) in either order, and the scan pause and link drops during a stream.
 * The refusals and the written scan run on the real code in ap_recv_test.c and bt_host_test.c.
 *   wl_share_test [fuzz steps]   (default 200,000)
 */
#include <stdint.h>
#include <stdio.h>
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
    uint8_t scan;                                        // the wanted scan as reach_sync() leaves it (link.scan)
    bool ap_play;                                        // the sender streams (counts only while leased)
    uint64_t now;                                        // model time; the rules see its low 32 bits
    WlHold hold;
    uint8_t out;                                         // Write_Scan_Enable as sent (bt_host_scan_out())
    bool seen;                                           // reference: a pass saw AirPlay playing as the input,
    uint64_t last_play;                                  // the last such pass
    bool linked, streaming, disc_out;                    // the classic link, its A2DP stream, our Disconnect out
    uint64_t disc_at;                                    // when that Disconnect went
    long drops;                                          // Disconnects the hold sent
    bool wifi_ctrl;                                      // RADIO.CTRL_CONFIG: Wi-Fi (UDP) control on
    bool le_linked, le_disc_out, le_adv;                 // the BLE central, our Disconnect out, advertising written
    uint64_t le_disc_at;
    long le_drops;
} Model;

static uint8_t cfg_scan(const Model *m) { return (uint8_t)((m->disc ? 1u : 0u) | (m->conn ? 2u : 0u)); }

// airplay_poll(), and airplay_deselect() when the input moved off AirPlay under a held lease.
static void ap_poll(Model *m) {
    if (!m->ap_on || (m->ap_leased && !ap_sel(m->input))) m->ap_leased = false;
    if (!m->ap_leased && wl_share_ap_lease(m->ap_on, ap_sel(m->input))) m->ap_leased = true;
}

// The reference hold: AirPlay the input and seen playing within WL_SHARE_HOLD_US before now.
static bool ref_held(const Model *m) {
    return ap_sel(m->input) && m->seen && m->now - m->last_play < WL_SHARE_HOLD_US;
}

// bt_audio_poll(): the hold, the lease, then reach_sync().
static void bt_poll(Model *m) {
    bool playing = m->ap_play && m->ap_leased;
    wl_share_hold_pass(&m->hold, playing, ap_sel(m->input), (uint32_t)m->now);
    if (playing && ap_sel(m->input)) m->seen = true, m->last_play = m->now;
    if (!ap_sel(m->input)) m->seen = false;
    if (!m->le_on) m->le_linked = m->le_disc_out = m->le_adv = false;   // bt_le_enable(false): the central goes
    if (!wl_share_bt_lease(m->sink_on, m->le_on)) {
        m->bt_held = m->linked = m->streaming = m->disc_out = false;   // no host, no link
        m->scan = m->out = 0;
        return;
    }
    m->bt_held = true;
    m->scan = wl_share_bt_reachable(m->sink_on, m->auto_sw, m->input == IN_BT) ? cfg_scan(m) : 0u;
    m->out = wl_share_bt_scan_out(m->scan, wl_share_hold_on(&m->hold, (uint32_t)m->now));
    if (wl_share_bt_drop(&m->hold, m->linked, m->streaming, m->disc_out, (uint32_t)m->now)) {
        CHECK(ref_held(m) && !m->disc_out && m->linked && !m->streaming, "a Disconnect only under the hold, for an idle link");
        m->disc_out = true;
        m->disc_at = m->now;
        m->drops++;
    }
    bool le_held = wl_share_le_held(wl_share_hold_on(&m->hold, (uint32_t)m->now), m->wifi_ctrl);
    m->le_adv = m->le_on && !le_held && !m->le_linked;
    if (wl_share_le_drop(&m->hold, m->le_linked, m->wifi_ctrl, m->le_disc_out, (uint32_t)m->now)) {
        CHECK(ref_held(m) && m->wifi_ctrl && !m->le_disc_out && m->le_linked, "a BLE Disconnect only under the hold, Wi-Fi control on");
        m->le_disc_out = true;
        m->le_disc_at = m->now;
        m->le_drops++;
    }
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
    uint8_t out = bt && !ref_held(m) ? scan : 0u;
    CHECK(!m->bt_held || m->out == out, "%s: scan sent %u (want %u; wanted %u, playing %d, input %s)", where, m->out, out,
          m->scan, m->ap_play, k_in[m->input]);
    // An idle link under the hold has its Disconnect out, unless one went less than WL_SHARE_DROP_TICKS ago.
    uint8_t t = (uint8_t)((uint32_t)m->now >> 20);
    bool wait = (m->hold.dropped & (1u << WL_DROP_BT)) && (uint8_t)(t - m->hold.drop_at[WL_DROP_BT]) < WL_SHARE_DROP_TICKS;
    CHECK(!m->bt_held || !ref_held(m) || !m->linked || m->streaming || m->disc_out || wait,
          "%s: an idle link under the hold has its Disconnect", where);
    // BLE control: advertising and the central follow the hold only while Wi-Fi control is on.
    bool le_wait = (m->hold.dropped & (1u << WL_DROP_LE)) && (uint8_t)(t - m->hold.drop_at[WL_DROP_LE]) < WL_SHARE_DROP_TICKS;
    bool le_held = ref_held(m) && m->wifi_ctrl;
    CHECK(!m->bt_held || m->le_adv == (m->le_on && !le_held && !m->le_linked), "%s: advertising %d (BLE %d, held %d, central %d)",
          where, m->le_adv, m->le_on, le_held, m->le_linked);
    CHECK(!m->bt_held || !le_held || !m->le_linked || m->le_disc_out || le_wait, "%s: a central under the hold has its Disconnect", where);
}

// Boot: every setting and input, both poll orders, three passes. The bench unit's case (bt_cfg 0x0F,
// AirPlay on and the input) must come up with both: AirPlay leased and scan 3.
static void boot_tests(void) {
    for (unsigned bits = 0; bits < 64; bits++)
        for (int in = 0; in < IN_COUNT; in++)
            for (int order = 0; order < 2; order++) {
                Model m = { bits & 1, (bits >> 1) & 1, (bits >> 2) & 1, (bits >> 3) & 1, (bits >> 4) & 1, (bits >> 5) & 1, in,
                            false, false, 0, false, 0, { 0 }, 0, false, 0, false, false, false, 0, 0, false, false, false, false, 0, 0 };
                for (int p = 0; p < 3; p++) pass(&m, order != 0);
                expect(&m, order ? "boot, Bluetooth polled first" : "boot, AirPlay polled first");
            }
    for (int order = 0; order < 2; order++) {
        Model m = { true, true, true, true, true, false, IN_AP, false, false, 0, false, 0, { 0 }, 0, false, 0, false, false, false, 0, 0, false, false, false, false, 0, 0 };
        pass(&m, order != 0);
        CHECK(m.ap_leased && m.bt_held && m.scan == 3, "bench unit at boot (order %d): AirPlay leased, scan 3 (%d, %u)", order,
              m.ap_leased, m.scan);
    }
}

// The 2026-12-13 bench sequence: each enable off and on again, in both orders, from both boot orders.
static void toggle_tests(void) {
    for (int order = 0; order < 2; order++)
        for (int first = 0; first < 2; first++) {
            Model m = { true, true, true, true, true, false, IN_AP, false, false, 0, false, 0, { 0 }, 0, false, 0, false, false, false, 0, 0, false, false, false, false, 0, 0 };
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
            Model m = { bits & 1, (bits >> 1) & 1, true, true, false, true, in, false, false, 0, false, 0, { 0 }, 0, false, 0, false, false, false, 0, 0, false, false, false, false, 0, 0 };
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
            Model m = { true, true, true, true, a != 0, false, in, false, false, 0, false, 0, { 0 }, 0, false, 0, false, false, false, 0, 0, false, false, false, false, 0, 0 };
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
    Model m = { true, true, true, true, true, false, IN_AP, false, false, 0, false, 0, { 0 }, 0, false, 0, false, false, false, 0, 0, false, false, false, false, 0, 0 };
    pass(&m, false);
    CHECK(m.ap_leased && m.scan == 3 && wl_share_bt_start_ok(false), "AirPlay selected and idle: Bluetooth reachable and may start");
    m.input = IN_BT;   // the auto switch
    pass(&m, false);
    CHECK(!m.ap_leased && m.scan == 3, "Bluetooth took the input: AirPlay not leased, not advertised");
    m.input = IN_AP;   // the return on disconnect
    pass(&m, true);
    CHECK(m.ap_leased, "back on AirPlay: leased again");
}

// The bench unit (bt_cfg 0x0F, AirPlay the input) through a stream: passes every 100 ms, as the LED
// heartbeat brings at the least. Returns the scan sent after the pass at each step.
static void steps(Model *m, int n, bool playing, const char *what, uint8_t want) {
    for (int k = 0; k < n; k++) {
        m->ap_play = playing;
        m->now += 100000u;
        pass(m, (k & 1) != 0);
        expect(m, what);
        CHECK(m->out == want, "%s, step %d: scan sent %u (want %u)", what, k, m->out, want);
        CHECK(m->scan == 3, "%s, step %d: the wanted scan stays 3 (%u)", what, k, m->scan);
    }
}

static void pause_tests(void) {
    Model m = { true, true, true, true, true, false, IN_AP, false, false, 0, false, 0xFFFFFFFFu - 3000000u, { 0 }, 0,
                false, 0, false, false, false, 0, 0, false, false, false, false, 0, 0 };
    pass(&m, false);
    CHECK(m.out == 3, "idle AirPlay: scans on (%u)", m.out);
    steps(&m, 1, true, "stream starts: off at the first pass", 0);
    steps(&m, 50, true, "playing across the 32-bit time wrap", 0);
    steps(&m, 7, false, "a skip: FLUSH, 0.7 s without audio", 0);
    steps(&m, 20, true, "the next track", 0);
    steps(&m, 49, false, "pause (FLUSH, TEARDOWN), 4.9 s", 0);
    steps(&m, 10, true, "resume on a new connection within the hold", 0);
    steps(&m, 49, false, "stop, 4.9 s", 0);
    steps(&m, 1, false, "stop, 5.0 s: the hold is over", 3);
    steps(&m, 30, false, "idle after the stream", 3);
    steps(&m, 1, true, "a new stream", 0);
    m.input = IN_BT;   // a hand choice or the auto switch moves the input: the hold ends with AirPlay's selection
    m.now += 100000u;
    pass(&m, false);
    CHECK(m.out == 3 && !m.ap_leased, "AirPlay deselected mid-stream: scans back at once (%u)", m.out);
    // Only AirPlay as the input holds: elsewhere a stream cannot play, with or without auto switch.
    for (int in = 0; in < IN_COUNT; in++)
        for (int a = 0; a < 2; a++) {
            Model o = { true, true, true, true, a != 0, false, in, false, false, 0, true, 1000u, { 0 }, 0, false, 0, false, false, false, 0, 0, false, false, false, false, 0, 0 };
            for (int p = 0; p < 3; p++, o.now += 100000u) pass(&o, p & 1);
            CHECK(o.out == (in == IN_AP ? 0u : o.scan), "input %s, auto %d: scan sent %u (wanted %u)", k_in[in], a, o.out, o.scan);
        }
    // BLE control alone (sink off): no classic scan either way, and the host stays held.
    Model b = { true, false, true, true, true, true, IN_AP, false, false, 0, true, 0, { 0 }, 0, false, 0, false, false, false, 0, 0, false, false, false, false, 0, 0 };
    for (int p = 0; p < 3; p++, b.now += 100000u) pass(&b, false);
    CHECK(b.bt_held && b.out == 0 && wl_share_hold_on(&b.hold, (uint32_t)b.now), "BLE alone: held host, scan 0");
    // A hold left armed past half the 32-bit clock reads as over, not as 35 minutes more.
    WlHold h = { 0 };
    wl_share_hold_pass(&h, true, true, 100u);
    CHECK(wl_share_hold_on(&h, 100u + WL_SHARE_HOLD_US - 1u) && !wl_share_hold_on(&h, 100u + WL_SHARE_HOLD_US),
          "hold ends at WL_SHARE_HOLD_US");
    for (uint32_t late = WL_SHARE_HOLD_US; late < 0xF0000000u; late += 0x01000000u)
        CHECK(!wl_share_hold_on(&h, 100u + late), "stale hold %u us on reads over", late);
}

// The classic link under the hold: dropped at the first pass, a failed Disconnect retried after 1 to 2 s
// (never sooner), a playing A2DP stream kept, and after the hold a phone's own link stays.
static void drop_tests(void) {
    Model m = { true, true, true, true, true, false, IN_AP, false, false, 0, false, 0xFFFFFFFFu - 2000000u, { 0 }, 0,
                false, 0, true, false, false, 0, 0, false, false, false, false, 0, 0 };
    pass(&m, false);
    CHECK(!m.disc_out && m.out == 3, "idle AirPlay, phone connected: kept");
    steps(&m, 1, true, "stream starts", 0);
    CHECK(m.disc_out && m.drops == 1, "the link's Disconnect goes at the first held pass");
    m.disc_out = false;   // refused (Command Status error): bt_host clears disc_sent
    uint64_t failed = m.now;
    while (!m.disc_out) steps(&m, 1, true, "retrying", 0);
    CHECK(m.now - failed >= 1u << 20 && m.now - failed <= (2u << 20) + 100000u, "retried %llu us after the failure",
          (unsigned long long)(m.now - failed));
    m.linked = m.disc_out = false;   // Disconnection Complete
    steps(&m, 1, true, "down", 0);
    m.linked = true;   // a phone in through a scan 0 not yet written: dropped at the next pass, no gap
    steps(&m, 1, true, "a link up under the hold", 0);
    CHECK(m.disc_out && m.drops == 3, "the new link's Disconnect goes at once");
    m.linked = m.disc_out = false;
    steps(&m, 40, false, "stop, 4.0 s", 0);
    m.linked = true;
    steps(&m, 1, false, "a link up in the hold's tail", 0);
    CHECK(m.disc_out && m.drops == 4, "the tail drops it too");
    m.linked = m.disc_out = false;
    steps(&m, 8, false, "stop, 4.9 s", 0);
    steps(&m, 1, false, "the hold over", 3);
    m.linked = true;
    steps(&m, 20, false, "the phone reconnects by itself", 3);
    CHECK(!m.disc_out && m.drops == 4, "no hold: kept (drops %ld, out %d)", m.drops, m.disc_out);
    m.streaming = true;
    steps(&m, 1, true, "an AirPlay stream with A2DP playing (refused for real; the rule alone here)", 0);
    CHECK(!m.disc_out, "a playing A2DP stream keeps its link");
    m.streaming = false;
    steps(&m, 1, true, "A2DP suspends under the hold", 0);
    CHECK(m.disc_out && m.drops == 5, "then it goes");
}

// BLE control under the hold: the central goes in the first held pass with the classic link, each failed
// Disconnect retried on its own clock; advertising off until the hold ends; none of it with Wi-Fi control off.
static void le_drop_tests(void) {
    Model m = { true, true, true, true, true, true, IN_AP, false, false, 0, false, 0xFFFFFFFFu - 2000000u, { 0 }, 0,
                false, 0, true, false, false, 0, 0, false, false, false, false, 0, 0 };
    m.wifi_ctrl = m.le_linked = true;
    pass(&m, false);
    CHECK(!m.disc_out && !m.le_disc_out && !m.le_adv, "idle AirPlay: both links kept, no advertising with a central in");
    steps(&m, 1, true, "stream starts", 0);
    CHECK(m.disc_out && m.le_disc_out && m.drops == 1 && m.le_drops == 1, "both Disconnects in the first held pass");
    m.disc_out = false;                    // the classic one refused
    m.le_linked = m.le_disc_out = false;   // the central gone
    uint64_t failed = m.now;
    while (!m.disc_out) steps(&m, 1, true, "classic retrying", 0);
    CHECK(m.now - failed >= 1u << 20 && m.now - failed <= (2u << 20) + 100000u && m.le_drops == 1 && !m.le_adv,
          "classic retried after 1 to 2 s; BLE untouched, advertising still off");
    m.linked = m.disc_out = false;
    m.le_linked = true;   // a central in under the hold (bt_le.c refuses it at once; the pass catches any)
    steps(&m, 1, true, "a central under the hold", 0);
    CHECK(m.le_disc_out && m.le_drops == 2 && m.drops == 2, "its Disconnect goes at the next pass, nothing classic");
    m.le_disc_out = false;   // refused
    failed = m.now;
    while (!m.le_disc_out) steps(&m, 1, true, "BLE retrying", 0);
    CHECK(m.now - failed >= 1u << 20 && m.now - failed <= (2u << 20) + 100000u, "BLE retried after 1 to 2 s (%llu us)",
          (unsigned long long)(m.now - failed));
    m.le_linked = m.le_disc_out = false;
    steps(&m, 49, false, "stop, 4.9 s", 0);
    CHECK(!m.le_adv, "the tail: advertising still off");
    steps(&m, 1, false, "the hold over", 3);
    CHECK(m.le_adv, "hold over: advertising back as configured");
    m.le_on = false;
    steps(&m, 1, false, "BLE control off", 3);
    steps(&m, 10, true, "a stream with BLE control off", 0);
    steps(&m, 49, false, "its tail", 0);
    steps(&m, 1, false, "and its end", 3);
    CHECK(!m.le_adv && m.le_drops == 3, "configured off: off throughout and after");
    // Wi-Fi control off: BLE would be the only wireless control during the stream, so it is left alone.
    m.le_on = true;
    m.wifi_ctrl = false;
    m.le_linked = true;
    steps(&m, 30, true, "Wi-Fi control off, a central in", 0);
    CHECK(!m.le_disc_out && m.le_drops == 3, "Wi-Fi control off: the central kept");
    m.le_linked = false;
    steps(&m, 1, true, "Wi-Fi control off, the central left", 0);
    CHECK(m.le_adv, "Wi-Fi control off: advertising through the stream");
    m.le_linked = true;
    m.wifi_ctrl = true;
    steps(&m, 1, true, "Wi-Fi control switched on mid-stream", 0);
    CHECK(m.le_disc_out && m.le_drops == 4 && !m.le_adv, "held from the next pass");
}

// Random settings and inputs between passes in random order: the outcome never depends on what held what before.
static void fuzz(long n) {
    srand(12345);
    Model m = { true, true, true, true, true, false, IN_I2S, false, false, 0, false, 0xFFFFFFFFu - 60000000u, { 0 }, 0,
                false, 0, false, false, false, 0, 0, false, false, false, false, 0, 0 };
    long held = 0;
    m.wifi_ctrl = true;
    for (long i = 0; i < n; i++) {
        int t = rand() % 100;
        m.now += t < 90 ? (uint32_t)(rand() % 400000) : t < 99 ? (uint32_t)(rand() % 8000000) : (uint32_t)rand() % 0x80000000u;
        if (rand() % 6 == 0) m.ap_play = !m.ap_play;
        int r = rand() % 8;
        if (r == 0) m.ap_on = !m.ap_on;
        else if (r == 1) m.sink_on = !m.sink_on;
        else if (r == 2) m.le_on = !m.le_on;
        else if (r == 3) m.auto_sw = !m.auto_sw;
        else if (r == 4) m.input = rand() % IN_COUNT;
        else if (r == 5) m.disc = !m.disc;
        else if (r == 6) m.conn = !m.conn;
        else if (rand() % 4 == 0) m.wifi_ctrl = !m.wifi_ctrl;
        int l = rand() % 16;
        if (l == 0 && !m.linked && ((m.out & 2u) || rand() % 8 == 0)) m.linked = true;   // the phone, or the race
        else if (l == 1 && m.disc_out) m.disc_out = rand() % 4 == 0 ? false : (m.linked = false);   // failed, or down
        else if (l == 2 && m.linked && !m.disc_out) m.linked = false;   // the phone leaves
        else if (l == 3 && m.linked) m.streaming = !m.streaming && !ref_held(&m);   // AVDTP Start refused under AirPlay
        if (!m.linked) m.streaming = m.disc_out = false;
        int e = rand() % 16;
        if (e == 0 && m.le_on && !m.le_linked && (m.le_adv || rand() % 8 == 0)) m.le_linked = true;   // a central, or the race
        else if (e == 1 && m.le_disc_out) m.le_disc_out = rand() % 4 == 0 ? false : (m.le_linked = false);
        else if (e == 2 && m.le_linked && !m.le_disc_out) m.le_linked = false;
        if (!m.le_linked) m.le_disc_out = false;
        pass(&m, rand() & 1);
        expect(&m, "fuzz");
        held += m.bt_held && m.scan && !m.out;
    }
    printf("fuzz: %ld passes, %ld with the scan held off, %ld links dropped, %ld centrals dropped\n", n, held, m.drops,
           m.le_drops);
    CHECK(held > n / 200, "fuzz reaches the hold");
    CHECK(m.drops > n / 2000, "fuzz drops links");
    CHECK(m.le_drops > n / 2000, "fuzz drops centrals");
}

int main(int argc, char **argv) {
    boot_tests();
    toggle_tests();
    ble_tests();
    auto_tests();
    start_tests();
    selected_tests();
    pause_tests();
    drop_tests();
    le_drop_tests();
    fuzz(argc > 1 ? atol(argv[1]) : 200000);
    return test_summary("wl_share_test");
}
