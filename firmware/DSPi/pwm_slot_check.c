/*
 * pwm_slot_check.c; whether an output slot can run as PWM
 *
 * See pwm_slot_check.h.
 */

#include "pwm_slot_check.h"
#include "config.h"
#include "control_surfaces.h"   // CS_TYPE_*
#include "vc_pins.h"
#include "hardware/pwm.h"
#include "pico/audio_pwm_multi.h"

// True when an active Control Surfaces PWM binding drives `slice`. Reads the live
// claim list, so main-loop only (pin_state_live() is one static buffer).
static bool cs_drives_slice(int slice) {
    const PinState *st = pin_state_live();
    if (st->overflow) return true;
    for (uint8_t i = 0; i < st->count; i++) {
        const PinClaim *c = &st->claims[i];
        if (c->fn != PIN_FN_CS || pin_claim_state(c) != PIN_CLAIM_ACTIVE) continue;
        uint8_t t = pin_claim_cs_type(c);
        if (t != CS_TYPE_LED_PWM && t != CS_TYPE_AUX_PWM) continue;
        if (c->gpio < NUM_BANK0_GPIOS && (int)pwm_gpio_to_slice_num(c->gpio) == slice) return true;
    }
    return false;
}

bool pwm_slot_pins_valid(int slot, const uint8_t *types, const uint8_t *pins_l, const uint8_t *pins_r, uint32_t rate_hz) {
    if (slot < 0 || slot >= NUM_SPDIF_INSTANCES) return false;
    int s = audio_pwm_pin_pair_slice(pins_l[slot], pins_r[slot]);
    uint32_t k, top;
    if (s < 0 || s == SOFT_VCXO_PWM_SLICE || !audio_pwm_rate_params(rate_hz, &k, &top))
        return false;
    for (int j = 0; j < NUM_SPDIF_INSTANCES; j++) {
        if (j == slot || types[j] == OUTPUT_TYPE_NONE) continue;
        if (pins_l[j] == pins_l[slot] || pins_l[j] == pins_r[slot]) return false;
        if (types[j] == OUTPUT_TYPE_PWM &&
            (pins_r[j] == pins_l[slot] || pins_r[j] == pins_r[slot] ||
             audio_pwm_pin_pair_slice(pins_l[j], pins_r[j]) == s))
            return false;
    }
    return !cs_drives_slice(s);
}
