/*
 * flash_storage.h: the ten user presets. Their index and names, and every device-wide
 * setting, are records in settings_records.h.
 */
#ifndef FLASH_STORAGE_H
#define FLASH_STORAGE_H

#include <stdint.h>
#include <stdbool.h>
#include "ac3_config.h"
#include "config.h"
#include "limiter.h"
#include "wiring_record.h"

// preset_save() and preset_delete() write flash: main loop only, with the flash stage held inside
// the flash write bracket. All return PRESET_OK or PRESET_ERR_*.

// Boot only, with the flash stage held: opens the settings store, applies the device's settings,
// then loads the startup slot, or the factory defaults when that slot is empty.
void preset_boot_load(void);

// Saves the live sound settings into a slot and makes it the active one.
uint8_t preset_save(uint8_t slot);

// Loads a slot, or the factory defaults when it is empty, and makes it the active one. The
// caller holds the mute and has set the change's origin (notify_set_source()).
// PRESET_ERR_BUSY: preset_load_needs_stage() and the stage is not held. Nothing was applied.
uint8_t preset_load(uint8_t slot);
// True when preset_load() has to rebuild the slot in the flash stage.
bool preset_load_needs_stage(uint8_t slot);

// Erases a slot and its name. An active slot stays selected and runs the factory defaults.
uint8_t preset_delete(uint8_t slot);

// Names are PRESET_NAME_LEN bytes with a terminator. An empty slot can have one.
uint8_t preset_get_name(uint8_t slot, char *name_out);
uint8_t preset_set_name(uint8_t slot, const char *name);

uint8_t preset_active(void);
// Last active slot that differs from the current one; 0xFF = none.
uint8_t preset_get_previous(void);

// Resets the live sound to its defaults. Presets, device settings and the active slot stay.
void sound_reset(void);

// After the live sound was replaced as a whole: filters, delay lines and the core 1 mode follow.
// Muted, with core 1 idle.
void sound_state_replaced(void);

// Device settings that firmware before the settings log kept in every preset. The caller fills in
// what an unset field means. False for a slot that cannot be read. Uses the flash stage.
typedef struct {
    WiringRecord        wiring;
    LimiterOutputConfig limiter[NUM_OUTPUT_CHANNELS];
    Ac3Config           ac3;
    uint8_t             lg_sound_sync;
    float               master_volume_db;
    int16_t             user_volume;     // 1/256 dB
    uint8_t             input_source;
} PresetOldDevice;
bool preset_old_device_settings(uint8_t slot, PresetOldDevice *d);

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
