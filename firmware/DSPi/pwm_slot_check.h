/*
 * pwm_slot_check.h; whether an output slot can run as PWM
 *
 * One rule set for the vendor SET checks and the main loop's transition backstop,
 * so the two can never disagree. Pin rules:
 * Documentation/Features/pwm_output_plan.md.
 */

#ifndef PWM_SLOT_CHECK_H
#define PWM_SLOT_CHECK_H

#include <stdbool.h>
#include <stdint.h>

// Arrays have NUM_SPDIF_INSTANCES entries and describe the prospective configuration.
// types[] is what each slot would run: the pins of an OUTPUT_TYPE_NONE slot block nothing.
// An A/B pair on one slice that is not the soft VCXO's, not owned by a
// control-surface PWM, not another PWM target's; pins no other slot drives; an exact rate split.
bool pwm_slot_pins_valid(int slot, const uint8_t *types, const uint8_t *pins_l, const uint8_t *pins_r, uint32_t rate_hz);

#endif // PWM_SLOT_CHECK_H
