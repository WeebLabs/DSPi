/*
 * flash_storage.h: the ten user presets. Their index and names, and every device-wide
 * setting, are records in settings_records.h.
 */
#ifndef FLASH_STORAGE_H
#define FLASH_STORAGE_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// Calls that write flash (all but the getters, flash_factory_reset() and the boot load) are for
// the main loop, inside its flash write bracket. They return PRESET_OK or PRESET_ERR_*.

// Boot only, with the flash stage held: opens the settings store, then loads the startup slot,
// or the factory defaults when that slot is empty.
void preset_boot_load(void);

// Saves the live sound settings into a slot and makes it the active one.
uint8_t preset_save(uint8_t slot);

// Loads a slot, or the factory defaults when it is empty, and makes it the active one.
// PRESET_ERR_BUSY: a pre-V45 slot needs the flash stage and another owner holds it; nothing was
// applied, so the caller may retry.
uint8_t preset_load(uint8_t slot);
// True when preset_load() has to rebuild the slot in the flash stage.
bool preset_load_needs_stage(uint8_t slot);

// Erases a slot and its name. An active slot stays selected and runs the factory defaults.
uint8_t preset_delete(uint8_t slot);

// Names are PRESET_NAME_LEN bytes with a terminator. An empty slot can have one.
uint8_t preset_get_name(uint8_t slot, char *name_out);
uint8_t preset_set_name(uint8_t slot, const char *name);

// The slot in `default_slot` is loaded at boot in PRESET_STARTUP_SPECIFIED mode.
uint8_t preset_set_startup(uint8_t mode, uint8_t default_slot);

// Whether wiring, limiter and AC-3 (OUTPUT_CONFIG_MODE_*) or the master volume
// (MASTER_VOLUME_MODE_*) travel with presets. Unknown values mean INDEPENDENT.
void preset_set_output_config_mode(uint8_t mode);
void preset_set_master_volume_mode(uint8_t mode);

// Last active slot that differs from the current one; 0xFF = none.
uint8_t preset_get_previous(void);

// Resets the live sound settings to the factory defaults. Presets and the active slot stay.
void flash_factory_reset(void);

// Audio mute flag, set by preset_load(), cleared by audio callback after
// the mute period expires.  The audio callback checks this flag and outputs
// silence while it is set.
extern volatile bool preset_loading;
extern volatile uint32_t preset_mute_counter;

// Number of samples to mute during preset switch (~5ms at 48kHz)
#define PRESET_MUTE_SAMPLES  256

// Margin (ms) added on top of the configured DAC hardware-mute hold when
// flooring preset_mute_counter against a still-pending hold: preset_loading
// auto-clears when the counter expires (update_preset_mute_envelope), and if
// that happens while a deferred consumer of the flag is still waiting on
// dac_hw_mute_hold_elapsed(), the prefill handshake that owns the mute
// release never fires.  Both arming points enforce the floor:
// prepare_pipeline_reset() (main.c) and flash_mute_hold_samples()
// (flash_write.c).  The margin covers the poll iterations between the hold
// elapsing and the consumer running, plus slop; samples only decrement while
// input is actually processed, so IRQ-off flash blackouts cost nothing.
#define PRESET_MUTE_HOLD_MARGIN_MS  120u

#endif // FLASH_STORAGE_H
