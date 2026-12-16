/*
 * wl_auto_test.c: the wireless sources' auto switch (radio/wl_share.h): AirPlay's take, wait or refuse,
 * arm and return for both sources with the takeover rule, and the doorman's byte logic (radio/ap_door.c).
 * Design: Documentation/Features/wifi_bluetooth/wireless_sources_spec.md.
 *   wl_auto_test [fuzz steps]   (default 200,000)
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ap_door.h"
#include "bt_auto.h"
#include "wl_share.h"
#include "test_util.h"

enum { IN_USB, IN_I2S, IN_SPDIF, IN_ADAT, IN_BT, IN_AP, IN_COUNT };
static const char *const k_in[IN_COUNT] = { "USB", "I2S", "S/PDIF", "ADAT", "Bluetooth", "AirPlay" };

// ---- the decision table ----

static void decide_tests(void) {
    for (int m = 0; m < 64; m++) {
        bool en = m & 1, au = m & 2, sel = m & 4, bt = m & 8, pend = m & 16, pap = m & 32;
        uint8_t v = wl_share_ap_auto(en, au, sel, bt, pend, pap);
        uint8_t want = !en || !au || bt ? WL_AP_REFUSE : pend ? (pap ? WL_AP_WAIT : WL_AP_REFUSE) : sel ? WL_AP_TAKE : WL_AP_REFUSE;
        CHECK(v == want, "en %d auto %d sel %d bt %d pend %d pend_ap %d: %u, want %u", en, au, sel, bt, pend, pap, v, want);
        if (bt) CHECK(v == WL_AP_REFUSE, "a playing phone is never pre-empted");
        if (v == WL_AP_TAKE) CHECK(!wl_share_bt_start_ok(true), "the claim refuses the phone's Start");
    }
    for (int en = 0; en < 2; en++)
        for (int au = 0; au < 2; au++)
            for (int ld = 0; ld < 2; ld++)
                CHECK(wl_share_ap_door(en, au, ld) == (en && au && !ld), "doorman en %d auto %d leased %d", en, au, ld);
}

// ---- Bluetooth's arm and return through the shared functions: the pre-change code, verbatim ----

static uint8_t old_arm(uint8_t ret, uint8_t active, uint8_t bt) { return active == bt ? ret : (uint8_t)(active + 1u); }
static uint8_t old_return(uint8_t *ret, bool auto_on, uint8_t target, uint8_t bt, bool gone) {
    uint8_t r = *ret;
    if (r == 0 || (auto_on && target == bt && !gone)) return 0;
    *ret = 0;
    return auto_on && target == bt ? r : 0;
}

static void bt_equiv_tests(void) {
    for (int ret = 0; ret <= IN_COUNT; ret++)
        for (int a = 0; a < IN_COUNT; a++) {
            CHECK(bt_auto_arm((uint8_t)ret, (uint8_t)a, IN_BT) == old_arm((uint8_t)ret, (uint8_t)a, IN_BT), "arm %d %d", ret, a);
            for (int m = 0; m < 4; m++) {
                uint8_t r1 = (uint8_t)ret, r2 = (uint8_t)ret;
                uint8_t x = bt_auto_return(&r1, m & 1, (uint8_t)a, IN_BT, m & 2), y = old_return(&r2, m & 1, (uint8_t)a, IN_BT, m & 2);
                CHECK(x == y && r1 == r2, "return ret %d target %d m %d", ret, a, m);
            }
        }
}

// ---- both sources: the model and the reference ----

typedef struct {
    int target;
    bool bt_auto, ap_auto;
    uint8_t bt_ret, ap_ret;   // the firmware's arms
    bool chain;               // reference: the input got here by auto switches since the last hand choice or return
    int home;                 // reference: where the chain started
} Two;

static uint8_t *ret_of(Two *t, int src) { return src == IN_BT ? &t->bt_ret : &t->ap_ret; }
static bool auto_of(const Two *t, int src) { return src == IN_BT ? t->bt_auto : t->ap_auto; }

static void hand(Two *t, int in) {   // INPUT_REQ_HAND: bt_audio_input_chosen() and airplay_input_chosen()
    t->target = in;
    t->bt_ret = t->ap_ret = WL_AUTO_NONE;
    t->chain = false;
}

static void auto_switch(Two *t, int src) {   // bt_audio.c auto_switch(), airplay.c door_decide() on TAKE
    if (!auto_of(t, src)) return;
    int other = src == IN_BT ? IN_AP : IN_BT;
    uint8_t from = wl_share_auto_from((uint8_t)t->target, (uint8_t)other, *ret_of(t, other));
    *ret_of(t, src) = wl_share_auto_arm(*ret_of(t, src), from, (uint8_t)src);
    if (t->target != src) {
        if (!t->chain) t->home = t->target;
        t->chain = true;
    }
    t->target = src;
}

// One poll of src's return. gone: its session ended for good.
static void ret_poll(Two *t, int src, bool gone, const char *what) {
    bool cur = t->target == src;
    uint8_t r = wl_share_auto_return(ret_of(t, src), auto_of(t, src), (uint8_t)t->target, (uint8_t)src, gone);
    // A chain that started on src itself (AirPlay by hand, the phone, AirPlay again) has nowhere to go.
    bool want = cur && gone && t->chain && auto_of(t, src) && t->home != src;
    if (cur && gone && t->home == src) t->chain = false;
    CHECK((r != WL_AUTO_NONE) == want, "%s: %s return %u, want %d (target %s, chain %d)", what, k_in[src], r, want,
          k_in[t->target], t->chain);
    if (r != WL_AUTO_NONE) {
        CHECK(r - 1 == t->home, "%s: %s returns to %s, want %s", what, k_in[src], k_in[r - 1], k_in[t->home]);
        t->target = r - 1;
        t->chain = false;
    }
}

static void set_auto(Two *t, int src, bool on) {   // bt_audio_config(), airplay_config()
    if (src == IN_BT) t->bt_auto = on;
    else t->ap_auto = on;
    if (!on) *ret_of(t, src) = WL_AUTO_NONE;
    if (!on && t->target == src) t->chain = false;
}

static void chain_tests(void) {
    Two t = { IN_USB, true, true, 0, 0, false, IN_USB };
    auto_switch(&t, IN_AP);
    CHECK(t.target == IN_AP && t.ap_ret == IN_USB + 1, "AirPlay takes USB");
    ret_poll(&t, IN_AP, false, "chain");
    CHECK(t.target == IN_AP, "a session alive keeps AirPlay");
    ret_poll(&t, IN_AP, true, "chain");
    CHECK(t.target == IN_USB, "AirPlay gone: back to USB");

    t = (Two){ IN_SPDIF, true, true, 0, 0, false, IN_USB };
    auto_switch(&t, IN_BT);   // phone first, then its stream ends (AVDTP Suspend) and AirPlay takes over
    auto_switch(&t, IN_AP);
    CHECK(t.ap_ret == IN_SPDIF + 1, "AirPlay inherits Bluetooth's S/PDIF (%u)", t.ap_ret);
    ret_poll(&t, IN_BT, false, "takeover");
    CHECK(t.bt_ret == WL_AUTO_NONE, "Bluetooth's arm drops once AirPlay is the target");
    ret_poll(&t, IN_AP, true, "takeover");
    CHECK(t.target == IN_SPDIF, "the return skips the idle phone");

    t = (Two){ IN_BT, true, true, 0, 0, false, IN_USB };   // Bluetooth by hand, then AirPlay's auto switch
    auto_switch(&t, IN_AP);
    ret_poll(&t, IN_AP, true, "hand bt");
    CHECK(t.target == IN_BT, "back to the hand-chosen Bluetooth");

    t = (Two){ IN_USB, true, true, 0, 0, false, IN_USB };
    auto_switch(&t, IN_AP);
    set_auto(&t, IN_AP, false);
    ret_poll(&t, IN_AP, true, "auto off");
    CHECK(t.target == IN_AP, "auto switch turned off: no return");
}

static void fuzz(long n) {
    srand(4242);
    Two t = { IN_USB, true, true, 0, 0, false, IN_USB };
    long returns = 0, takeovers = 0;
    for (long i = 0; i < n; i++) {
        int r = rand() % 12;
        if (r == 0) hand(&t, rand() % IN_COUNT);
        else if (r == 1) set_auto(&t, rand() & 1 ? IN_BT : IN_AP, rand() % 4 != 0);
        else if (r <= 4) {
            int src = rand() & 1 ? IN_BT : IN_AP;
            int other = src == IN_BT ? IN_AP : IN_BT;
            takeovers += t.target == other && *ret_of(&t, other);
            auto_switch(&t, src);
        } else {
            int src = rand() & 1 ? IN_BT : IN_AP;
            int tgt = t.target;
            ret_poll(&t, src, rand() % 3 == 0, "fuzz");
            returns += t.target != tgt;
        }
    }
    printf("fuzz: %ld steps, %ld returns, %ld takeovers\n", n, returns, takeovers);
    CHECK(returns > n / 50 && takeovers > n / 200, "fuzz reaches returns and takeovers");
}

// ---- the doorman ----

static ApDoor D;

static void door_feed_peek(const char *s) {
    memset(&D, 0, sizeof D);
    D.st = AP_DOOR_PEEK;
    ap_door_peek(&D, (const uint8_t *)s, (uint16_t)strlen(s));
}

static uint16_t refuse_all(const char *req, int split) {
    door_feed_peek(req);
    size_t n = strlen(req), at = D.n;
    bool done = ap_door_refuse(&D);
    while (!done && at < n) {
        size_t k = split ? (size_t)(1 + rand() % split) : n - at;
        if (k > n - at) k = n - at;
        done = ap_door_scan(&D, (const uint8_t *)req + at, (uint16_t)k);
        at += k;
    }
    CHECK(done, "head complete: %.20s", req);
    return ap_door_reply(&D);
}

static void door_tests(void) {
    door_feed_peek("OPTIONS * RTSP/1.0\r\n");
    CHECK(D.n == AP_DOOR_PEEK_N && ap_door_peek_ok(&D), "OPTIONS peeks ok");
    door_feed_peek("ANNOUNCE rtsp://x RTSP/1.0\r\n");
    CHECK(ap_door_peek_ok(&D), "ANNOUNCE peeks ok");
    const char *bad[] = { "GET / HTTP/1.1\r\n", "OPTIONSX", "POST /pair-setup", "\x16\x03\x01\x02\x00\x01\x00\x01", "OPTION" };
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        door_feed_peek(bad[i]);
        CHECK(!ap_door_peek_ok(&D), "refused peek %u", i);
    }
    memset(&D, 0, sizeof D);
    D.st = AP_DOOR_PEEK;
    for (const char *p = "OPTIONS *"; *p && D.n < AP_DOOR_PEEK_N; p++) ap_door_peek(&D, (const uint8_t *)p, 1);
    CHECK(ap_door_peek_ok(&D), "a byte at a time");

    const char *opt = "OPTIONS * RTSP/1.0\r\nCSeq: 3\r\nX-Apple-Device-ID: 0xa4d1d2800b68\r\n"
                      "Apple-Challenge: SdX9kFJVxgKVMFof/Znj4Q\r\nDACP-ID: 14413BE4996FEA4D\r\n\r\n";
    const char *want = "RTSP/1.0 453 Not Enough Bandwidth\r\nCSeq: 3\r\nServer: AirTunes/105.1\r\nConnection: close\r\n\r\n";
    for (int split = 0; split <= 7; split++) {
        uint16_t k = refuse_all(opt, split);
        CHECK(k == strlen(want) && !memcmp(D.buf, want, k), "453 reply, split %d: %.*s", split, k, (const char *)D.buf);
    }
    uint16_t k = refuse_all("ANNOUNCE rtsp://1.2.3.4/1 RTSP/1.0\r\ncseq:  4294967\r\nContent-Length: 0\r\n\r\n", 3);
    CHECK(strstr((const char *)D.buf, "CSeq: 4294967\r\n") != NULL && k <= AP_DOOR_BUF, "lower case, long CSeq");
    k = refuse_all("OPTIONS * RTSP/1.0\r\nX-CSeq: 9\r\n\r\n", 0);
    CHECK(!strstr((const char *)D.buf, "CSeq") || strstr((const char *)D.buf, "CSeq: ") == NULL, "no CSeq header: none echoed");
    k = refuse_all("OPTIONS * RTSP/1.0\r\nCSeq: 99999999999999\r\n\r\n", 0);
    CHECK(k <= AP_DOOR_BUF, "an overlong CSeq fits the buffer (%u)", k);
    D.cseq = 0xFFFFFFFEu;
    CHECK(ap_door_reply(&D) <= AP_DOOR_BUF, "the largest reply fits");
    D.cseq = AP_DOOR_CSEQ_NONE;
    CHECK(ap_door_reply(&D) < AP_DOOR_BUF, "the reply without CSeq fits");

    // Random bytes after the peek never overrun and never hang the scan's state.
    for (int i = 0; i < 20000; i++) {
        uint8_t junk[64];
        door_feed_peek("OPTIONS ");
        ap_door_refuse(&D);
        for (int j = 0; j < 8; j++) {
            for (unsigned b = 0; b < sizeof junk; b++) junk[b] = (uint8_t)(rand() % 4 == 0 ? "\r\nC:"[rand() % 4] : rand());
            if (ap_door_scan(&D, junk, sizeof junk)) break;
        }
        CHECK(ap_door_reply(&D) <= AP_DOOR_BUF, "fuzzed reply fits");
    }
}

int main(int argc, char **argv) {
    decide_tests();
    bt_equiv_tests();
    chain_tests();
    door_tests();
    fuzz(argc > 1 ? atol(argv[1]) : 200000);
    return test_summary("wl_auto_test");
}
