/*
 * bt_both_test.c: who may be found, called and connected with the Bluetooth input and output each on or off, and
 * whose the stored pairings are (radio/bt_both.h).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bt_both.h"
#include "bt_resume.h"

static int g_n, g_bad;
#define CHECK(c, ...) do { g_n++; if (!(c)) { g_bad++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint8_t g_store[RADIO_STORE_BONDS][RADIO_STORE_BOND_LEN];
static const uint8_t k_phone[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 }, k_hp[6] = { 0xBC, 0x9A, 0x78, 0x56, 0x34, 0x12 };
static const uint8_t k_other[6] = { 1, 2, 3, 4, 5, 6 };

static void put(uint8_t *b, const uint8_t a[6], uint16_t seq, bool hp) {
    memset(b, 0, RADIO_STORE_BOND_LEN);
    memcpy(b + RADIO_BOND_ADDR, a, 6);
    memset(b + RADIO_BOND_KEY, a[0], 16);
    b[RADIO_BOND_TYPE] = (uint8_t)(4u | (hp ? RADIO_BOND_IS_HP : 0u));
    b[RADIO_BOND_SEQ] = (uint8_t)seq;
    b[RADIO_BOND_SEQ + 1] = (uint8_t)(seq >> 8);
}

static void t_switches(void) {
    for (int v = 0; v < 16; v++) {
        bool in = v & 1, out = v & 2, le = v & 4, reach = in && (v & 8);
        CHECK(bt_both_lease(in, out, le) == (in || out || le), "lease in %d out %d le %d", in, out, le);
        CHECK(bt_both_id_src(in, out) == (out && !in), "identity in %d out %d: headphone source only without the input", in, out);
        uint8_t w = bt_both_scan_in(BT_SCAN_INQUIRY | BT_SCAN_PAGE, reach);
        CHECK(w == (reach ? 3 : 0), "the phone host's scan, reachable %d: %d", reach, w);
        CHECK(bt_both_scan_in(BT_SCAN_PAGE, reach) == (reach ? BT_SCAN_PAGE : 0), "as stored: connectable only");
        CHECK(bt_both_scan_out(out) == (out ? BT_SCAN_PAGE : 0), "headphones may call while the output is on, nobody finds the DSPi through it");
    }
    // Which hosts run decides whether a changed setting starts Bluetooth over.
    CHECK(!bt_both_restart(true, false, false, true, false, false), "nothing changed");
    CHECK(bt_both_restart(true, false, false, true, true, false), "the output goes on");
    CHECK(bt_both_restart(true, true, false, true, false, false), "the output goes off");
    CHECK(bt_both_restart(true, true, false, false, true, false), "the input goes off beside the output: another identity");
    CHECK(bt_both_restart(false, true, false, true, true, false), "the input goes on beside the output");
    CHECK(!bt_both_restart(false, true, true, false, true, false), "BLE goes off beside the output: no restart");
    CHECK(!bt_both_restart(true, false, true, false, false, true), "the input goes off with BLE still on: as ever, the link is dropped and the host stays");
    CHECK(bt_both_restart(true, false, false, false, false, false), "the last one goes off");
    for (int v = 0; v < 8; v++)
        CHECK(!bt_both_restart(false, false, false, v & 1, v & 2, v & 4), "from nothing there is nothing to end (to %d)", v);
}

static void t_bonds(void) {
    memset(g_store, 0, sizeof g_store);
    put(g_store[0], k_phone, 7, false);
    put(g_store[3], k_other, 9, false);
    put(g_store[5], k_hp, 11, true);
    BtBonds b = { .bonds = g_store, .hp = k_hp };
    uint8_t a[6];
    CHECK(bt_bonds_find(&b, k_phone) == g_store[0] && bt_bonds_find(&b, k_hp) == g_store[5], "found where they are stored");
    CHECK(!bt_bonds_is_hp(&b, k_phone) && bt_bonds_is_hp(&b, k_hp), "the mark says which are headphones");
    CHECK(bt_bonds_phone_ok(&b, true, k_phone) && !bt_bonds_phone_ok(&b, true, k_hp), "input on: the phone may connect, headphones never as a phone");
    uint8_t stranger[6] = { 1, 1, 1, 1, 1, 1 };
    CHECK(bt_bonds_phone_ok(&b, true, stranger), "a new phone may (it pairs)");
    CHECK(!bt_bonds_phone_ok(&b, false, k_phone) && !bt_bonds_phone_ok(&b, false, stranger), "input off: nobody");
    CHECK(bt_bonds_hp_ok(&b, k_hp) && !bt_bonds_hp_ok(&b, k_phone) && !bt_bonds_hp_ok(&b, stranger), "the output takes the chosen headphones alone");
    CHECK(bt_bonds_phone_at(&b, true, 0, a) && !memcmp(a, k_other, 6), "called first: the newest phone");
    CHECK(bt_bonds_phone_at(&b, true, 1, a) && !memcmp(a, k_phone, 6), "then the older one");
    CHECK(!bt_bonds_phone_at(&b, true, 2, a), "and no headphones, though they are the newest pairing");
    CHECK(!bt_bonds_phone_at(&b, false, 0, a), "input off: no phone is called");
    CHECK(bt_bonds_hp_at(&b, 0, a) && !memcmp(a, k_hp, 6) && !bt_bonds_hp_at(&b, 1, a), "the output calls the chosen headphones and nobody else");
    // The phone connected last is called first, whichever was paired last: with music on the headphones it is the only one called.
    b.last = k_phone;
    CHECK(bt_bonds_phone_at(&b, true, 0, a) && !memcmp(a, k_phone, 6) && bt_bonds_phone_at(&b, true, 1, a) && !memcmp(a, k_other, 6) && !bt_bonds_phone_at(&b, true, 2, a),
          "the phone last used is called first, and once");
    b.last = k_hp;
    CHECK(bt_bonds_phone_at(&b, true, 0, a) && !memcmp(a, k_other, 6) && bt_bonds_phone_at(&b, true, 1, a) && !bt_bonds_phone_at(&b, true, 2, a), "never if it is headphones by now");
    b.last = stranger;
    CHECK(bt_bonds_phone_at(&b, true, 0, a) && !memcmp(a, k_other, 6) && !bt_bonds_phone_at(&b, true, 2, a), "nor if it is no longer paired");
    b.last = NULL;
    // Pairings not yet written come first, and replace the stored one of the same device.
    uint8_t pi[RADIO_STORE_BOND_LEN], po[RADIO_STORE_BOND_LEN];
    put(pi, k_phone, 0, false);
    memset(pi + RADIO_BOND_KEY, 0x77, 16);
    b.pend_in = pi;
    CHECK(bt_bonds_find(&b, k_phone) == pi, "the new pairing's key, not the stored one's");
    CHECK(bt_bonds_phone_at(&b, true, 0, a) && !memcmp(a, k_phone, 6) && bt_bonds_phone_at(&b, true, 1, a) && !memcmp(a, k_other, 6) && !bt_bonds_phone_at(&b, true, 2, a),
          "called first, and once");
    // The user picks as headphones a device stored as a phone: from the pairing on it is headphones.
    put(po, k_other, 0, true);
    b.pend_out = po, b.hp = k_other;
    CHECK(bt_bonds_find(&b, k_other) == po, "and the new pairing's key is the one that counts, not the one it had as a phone");
    CHECK(bt_bonds_is_hp(&b, k_other) && !bt_bonds_phone_ok(&b, true, k_other) && bt_bonds_hp_ok(&b, k_other), "a phone picked as headphones is headphones");
    CHECK(bt_bonds_phone_at(&b, true, 0, a) && !bt_bonds_phone_at(&b, true, 1, a), "and is not called as a phone any more");
    CHECK(!bt_bonds_hp_ok(&b, k_hp), "headphones no longer chosen are not taken");
    b.pend_out = NULL;   // picked, and connected with the key it had as a phone: the record does not say so yet
    CHECK(bt_bonds_is_hp(&b, k_other) && !bt_bonds_phone_ok(&b, true, k_other) && bt_bonds_hp_ok(&b, k_other), "from the choice on, not from the next write on");
    // Forgotten: no choice, no pairing.
    static const uint8_t zero[6];
    b = (BtBonds){ .bonds = g_store, .hp = zero };
    CHECK(!bt_bonds_hp_ok(&b, k_hp) && !bt_bonds_hp_at(&b, 0, a) && !bt_bonds_hp_ok(&b, zero), "none chosen: none taken, none called");
    b.hp = stranger;
    CHECK(!bt_bonds_hp_ok(&b, stranger) && !bt_bonds_hp_at(&b, 0, a), "chosen but no longer paired: the same");
    b = (BtBonds){ .bonds = NULL, .hp = k_hp };
    CHECK(!bt_bonds_find(&b, k_hp) && !bt_bonds_phone_at(&b, true, 0, a) && bt_bonds_phone_ok(&b, true, k_phone), "no record yet: new phones may pair, nobody is called");
}

// Against a plain model: every device in a random store is a phone's or the headphones', never both, never neither twice.
static void t_random(int rounds) {
    srand(5);
    for (int r = 0; r < rounds; r++) {
        uint8_t dev[4][6], pi[RADIO_STORE_BOND_LEN], po[RADIO_STORE_BOND_LEN];
        for (int i = 0; i < 4; i++) memset(dev[i], 0x10 + i, 6);
        memset(g_store, 0, sizeof g_store);
        for (int i = 0; i < 4; i++) if (rand() & 1) put(g_store[(i * 2 + rand() % 2) % RADIO_STORE_BONDS], dev[i], (uint16_t)(1 + i + 4 * (rand() % 10000)), rand() % 3 == 0);
        BtBonds b = { .bonds = g_store, .hp = dev[rand() % 4] };
        if (rand() & 1) put(pi, dev[rand() % 4], 0, false), b.pend_in = pi;
        if (rand() & 1) put(po, dev[rand() % 4], 0, true), b.pend_out = po;
        if (rand() & 1) b.last = dev[rand() % 4];
        uint8_t a[6], seen = 0;
        for (uint8_t i = 0; bt_bonds_phone_at(&b, true, i, a); i++) {
            CHECK(i < 8, "the round ends");
            if (i >= 8) break;
            uint8_t bit = (uint8_t)(1u << (a[0] - 0x10));
            CHECK(!(seen & bit) && bt_bonds_phone_ok(&b, true, a) && !bt_bonds_is_hp(&b, a) && bt_bonds_find(&b, a), "each phone once, and only phones");
            seen |= bit;
        }
        for (int i = 0; i < 4; i++) {
            bool have = bt_bonds_find(&b, dev[i]) != NULL, hp = bt_bonds_is_hp(&b, dev[i]);
            CHECK(((seen >> i) & 1) == (have && !hp), "every paired phone is called");
            CHECK(!(bt_bonds_hp_ok(&b, dev[i]) && bt_bonds_phone_ok(&b, true, dev[i])), "nobody is both");
            if (bt_bonds_hp_ok(&b, dev[i])) CHECK(have && !memcmp(b.hp, dev[i], 6), "the chosen ones, paired");
        }
    }
}

// aptX and aptX HD take the air the headphones and Wi-Fi need: not offered while the output is on.
static void t_aptx(void) {
    CHECK(bt_both_aptx(true, false), "offered as ever without the output");
    CHECK(!bt_both_aptx(true, true), "not beside the output");
    CHECK(!bt_both_aptx(false, false) && !bt_both_aptx(false, true), "switched off by the user: never");
}

#define S 1000000u
static void t_resume(void) {
    BtResume r = { 0 };
    uint32_t t = 0xFFF00000u;   // the clock wraps on the way
    CHECK(!bt_resume_step(&r, true, k_phone, true, false, t) && !bt_resume_step(&r, true, k_phone, true, false, t + 9 * S), "nothing was playing: nothing is sent");
    bt_resume_arm(&r, k_phone, t);
    CHECK(!bt_resume_step(&r, false, NULL, false, false, t += 3 * S), "the phone is on its way");
    CHECK(!bt_resume_step(&r, true, k_phone, false, false, t += S), "connected, no stream set up yet: play would sound from the phone itself");
    CHECK(!bt_resume_step(&r, true, k_phone, true, false, t += S) && !bt_resume_step(&r, true, k_phone, true, false, t += S), "it may start by itself");
    CHECK(bt_resume_step(&r, true, k_phone, true, false, t += S), "it did not: play");
    CHECK(bt_resume_step(&r, true, k_phone, true, false, t += 1000), "asked again until it went out");
    bt_resume_done(&r);
    CHECK(!bt_resume_step(&r, true, k_phone, true, false, t += 9 * S), "once only");

    bt_resume_arm(&r, k_phone, t);
    CHECK(!bt_resume_step(&r, true, k_phone, true, true, t += S) && !bt_resume_step(&r, true, k_phone, true, false, t += 9 * S), "it plays by itself; paused later, it stays paused");
    bt_resume_arm(&r, k_phone, t);
    CHECK(!bt_resume_step(&r, true, k_other, true, false, t += S) && !bt_resume_step(&r, true, k_phone, true, false, t += 9 * S), "another phone came first: nobody is told to play");
    bt_resume_arm(&r, k_phone, t);
    CHECK(!bt_resume_step(&r, false, NULL, false, false, t += 61 * S) && !bt_resume_step(&r, true, k_phone, true, false, t += S) &&
          !bt_resume_step(&r, true, k_phone, true, false, t += 5 * S), "after a minute it is too late");
    bt_resume_arm(&r, k_phone, t);
    CHECK(!bt_resume_step(&r, true, k_phone, true, false, t += S) && !bt_resume_step(&r, false, NULL, false, false, t += S) &&
          !bt_resume_step(&r, true, k_phone, true, false, t += 5 * S), "the link went again: the wait starts over");
    CHECK(bt_resume_step(&r, true, k_phone, true, false, t += 2 * S), "and then play");
    bt_resume_arm(&r, k_phone, t);
    bt_resume_again(&r, t += 50 * S);
    CHECK(!bt_resume_step(&r, false, NULL, false, false, t += 50 * S) && r.on, "switched again while it waited: a minute from then");
    bt_resume_done(&r);
    bt_resume_again(&r, t);
    CHECK(!r.on, "again starts nothing by itself");

    // What is noted when Bluetooth starts over (user: a switch was used, not the radio's own restart)
    bt_resume_note(&r, false, k_phone, true, t);
    CHECK(!r.on, "nothing played into Bluetooth as the input: nothing to resume");
    bt_resume_note(&r, true, k_phone, false, t);
    CHECK(r.on, "the radio failed while the phone played");
    bt_resume_note(&r, false, k_other, false, t += 40 * S);
    CHECK(!bt_resume_step(&r, false, NULL, false, false, t += 21 * S) && !r.on, "a radio that fails again and again does not make the minute longer");
    bt_resume_arm(&r, k_phone, t);
    bt_resume_note(&r, false, k_other, true, t += 40 * S);
    CHECK(!bt_resume_step(&r, false, NULL, false, false, t += 21 * S) && r.on && !memcmp(r.addr, k_phone, 6), "a second switch does, for the same phone");

    // What the user does meanwhile
    static const struct { uint8_t action; bool sent, on; } k_do[] = {
        { BT_PT_PAUSE, false, false }, { BT_PT_STOP, false, false }, { BT_PT_PAUSE, true, false }, { BT_PT_PLAY, false, true }, { BT_PT_PLAY, true, false },
        { BT_PT_TOGGLE, false, true }, { BT_PT_TOGGLE, true, false }, { BT_PT_NEXT, false, true },
    };
    for (unsigned i = 0; i < sizeof k_do / sizeof k_do[0]; i++) {
        bt_resume_arm(&r, k_phone, t);
        bt_resume_user(&r, k_do[i].action, k_do[i].sent);
        CHECK(r.on == k_do[i].on, "action %u, %s: %s", k_do[i].action, k_do[i].sent ? "sent" : "no phone yet", k_do[i].on ? "still resumed" : "the user's choice stands");
    }
}

int main(int argc, char **argv) {
    t_switches();
    t_bonds();
    t_aptx();
    t_resume();
    t_random(argc > 1 ? atoi(argv[1]) : 20000);
    printf("bt_both_test: %d checks, %d failed: %s\n", g_n, g_bad, g_bad ? "FAIL" : "PASS");
    return g_bad != 0;
}
