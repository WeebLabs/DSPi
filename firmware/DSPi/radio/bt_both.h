/*
 * bt_both.h: Bluetooth input and output, each switched by itself: which hosts run, what each may be found or
 * called by, and whose a stored pairing is. SDK-free so the rules are host-tested; bt_audio.c asks them.
 * Design: current_architecture.md "Bluetooth both ways: settings".
 */
#ifndef BT_BOTH_H
#define BT_BOTH_H

#include <string.h>
#include "bt_host.h"
#include "radio_store.h"

#define BT_BOTH_INLINE static inline __attribute__((always_inline))   // bt_audio.c's RAM poll gate calls these

// Bluetooth is held for the input, the output or BLE control.
BT_BOTH_INLINE bool bt_both_lease(bool in, bool out, bool le) { return in || out || le; }
// With the output alone the DSPi introduces itself as what plays to headphones; as soon as phones may come, as a loudspeaker.
BT_BOTH_INLINE bool bt_both_id_src(bool in, bool out) { return out && !in; }
// Write_Scan_Enable bits. stored: what the user allows the input; reach: phones may come now (wl_share_bt_reachable()).
BT_BOTH_INLINE uint8_t bt_both_scan_in(uint8_t stored, bool reach) { return reach ? stored : 0u; }
BT_BOTH_INLINE uint8_t bt_both_scan_out(bool out) { return out ? BT_SCAN_PAGE : 0u; }
// Whether going from one set of switches to another ends what runs now, so that Bluetooth starts over: the output
// decides how many hosts there are and the radio's sharing mode (wl_share_btc_mode()), and beside it the input the
// DSPi's identity. Without the output it is as ever: the input alone going off drops its link and keeps the host.
BT_BOTH_INLINE bool bt_both_restart(bool in0, bool out0, bool le0, bool in, bool out, bool le) {
    if (!bt_both_lease(in0, out0, le0)) return false;
    return !bt_both_lease(in, out, le) || out != out0 || (out && in != in0);
}

// aptX HD needs twice AAC's air: beside the output and Wi-Fi the phone's sound broke up (2026-12-31). A phone asks for
// the formats when it connects, and switching the output makes it connect again.
BT_BOTH_INLINE bool bt_both_aptx(bool stored, bool out) { return stored && !out; }
// ---- pairings ----

// A pairing not yet written waits with the host that made it. hp: the chosen headphones, zeros none.
typedef struct {
    const uint8_t (*bonds)[RADIO_STORE_BOND_LEN];   // RADIO_STORE_BONDS of them, NULL: no record
    const uint8_t *pend_in, *pend_out;              // NULL none
    const uint8_t *hp;
    const uint8_t *last;                            // the phone connected last since power-on, NULL none
} BtBonds;

static inline uint16_t bt_bond_seq(const uint8_t *b) { return (uint16_t)(b[RADIO_BOND_SEQ] | (b[RADIO_BOND_SEQ + 1] << 8)); }

// The pairing that counts for addr: one not yet written replaces the stored one. NULL none.
static inline const uint8_t *bt_bonds_find(const BtBonds *s, const uint8_t addr[6]) {
    if (s->pend_out && !memcmp(s->pend_out + RADIO_BOND_ADDR, addr, 6)) return s->pend_out;
    if (s->pend_in && !memcmp(s->pend_in + RADIO_BOND_ADDR, addr, 6)) return s->pend_in;
    for (unsigned i = 0; s->bonds && i < RADIO_STORE_BONDS; i++)
        if (bt_bond_seq(s->bonds[i]) && !memcmp(s->bonds[i] + RADIO_BOND_ADDR, addr, 6)) return s->bonds[i];
    return NULL;
}
// Marked as headphones, or chosen a moment ago and not marked in the record yet.
static inline bool bt_bonds_is_hp(const BtBonds *s, const uint8_t addr[6]) {
    const uint8_t *b = bt_bonds_find(s, addr);
    return b && ((b[RADIO_BOND_TYPE] & RADIO_BOND_IS_HP) || !memcmp(addr, s->hp, 6));
}
// Who may connect to the input: anybody but headphones, which would hold the link a phone needs.
static inline bool bt_bonds_phone_ok(const BtBonds *s, bool in, const uint8_t addr[6]) { return in && !bt_bonds_is_hp(s, addr); }
// Who may connect to the output: the chosen headphones, while they are paired.
static inline bool bt_bonds_hp_ok(const BtBonds *s, const uint8_t addr[6]) { return !memcmp(addr, s->hp, 6) && bt_bonds_find(s, addr) != NULL; }

// The phones to call, i from 0: the one just paired, the one connected last, then the others, the newest pairing first.
// False past the last.
static inline bool bt_bonds_phone_at(const BtBonds *s, bool in, uint8_t i, uint8_t addr[6]) {
    if (!in) return false;
    const uint8_t *hit = NULL;
    if (s->pend_in && bt_bonds_find(s, s->pend_in + RADIO_BOND_ADDR) == s->pend_in && !bt_bonds_is_hp(s, s->pend_in + RADIO_BOND_ADDR) && i-- == 0) hit = s->pend_in;
    const uint8_t *last = s->last && !bt_bonds_is_hp(s, s->last) ? bt_bonds_find(s, s->last) : NULL;
    if (last == s->pend_in) last = NULL;
    if (!hit && last && i-- == 0) hit = last;
    for (uint32_t below = 0x10000u; !hit && s->bonds;) {
        const uint8_t *best = NULL;
        uint16_t top = 0;
        for (unsigned k = 0; k < RADIO_STORE_BONDS; k++) {
            const uint8_t *b = s->bonds[k];
            uint16_t q = bt_bond_seq(b);
            if (q > top && q < below && b != last && !bt_bonds_is_hp(s, b + RADIO_BOND_ADDR) && bt_bonds_find(s, b + RADIO_BOND_ADDR) == b) best = b, top = q;
        }
        if (!best) return false;
        if (i-- == 0) hit = best;
        below = top;
    }
    if (!hit) return false;
    memcpy(addr, hit + RADIO_BOND_ADDR, 6);
    return true;
}
// The headphones to call: the chosen ones alone.
static inline bool bt_bonds_hp_at(const BtBonds *s, uint8_t i, uint8_t addr[6]) {
    if (i || !bt_bonds_hp_ok(s, s->hp)) return false;
    memcpy(addr, s->hp, 6);
    return true;
}

#endif // BT_BOTH_H
