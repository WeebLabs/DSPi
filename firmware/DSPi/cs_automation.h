/*
 * cs_automation.h: events that fire the Control Surfaces macros on their own.
 * Behaviour and rules: Documentation/Features/automations_spec.md.  Main loop only.
 */

#ifndef CS_AUTOMATION_H
#define CS_AUTOMATION_H

#include <stdint.h>
#include <stdbool.h>
#include "control_surfaces.h"

// ---- vendor commands and main loop ----

// Validates and applies one trigger as a live preview; all-zero clears it.
// Returns a CS_STATUS_* / PIN_CONFIG_* code.
uint8_t cs_auto_apply_trigger(uint8_t idx, const CsAutoTrigger *t);
// Live trigger, or the stored one while a revert is replacing it.
void cs_auto_get_trigger(uint8_t idx, CsAutoTrigger *out);
void cs_auto_get_status(CsAutoStatusPacket *out);

#define CS_AUTO_ARM_OFF    0
#define CS_AUTO_ARM_ON     1
#define CS_AUTO_ARM_RESET  2   // arm and clear every breaker trip
void cs_auto_set_arm(uint8_t mode);
bool cs_auto_armed(void);
// The arm switch has a configured position (save_policy.h): a control or automation moves only the
// live one. to_store() is the live config with the configured switch.
void cs_auto_to_store(CsAutoConfig *out);
bool cs_auto_arm_temporary(void);
void cs_auto_arm_keep(void);
void cs_auto_arm_undo(void);

// ---- hooks for control_surfaces.c ----

void cs_auto_load_stored(void);
// Opens the boot window; call once after the first load.
void cs_auto_boot(void);
void cs_auto_revalidate(void);
bool cs_auto_wants_tick(void);
void cs_auto_tick(uint32_t tick, uint64_t now_us);
// Call before an automatic run dispatches a step.
void cs_auto_note_own_change(uint8_t noun, uint8_t index);
// False when the automation gates manual fires and a condition is false.
bool cs_auto_manual_allowed(uint8_t idx);

#endif // CS_AUTOMATION_H
