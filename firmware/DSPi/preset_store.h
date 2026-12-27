/*
 * preset_store.h: the ten user presets. Each is a snapshot of the sound, and of what its options
 * add, in one of the flash areas, so a save never overwrites the only copy. The list and the
 * names are records in settings_records.h. persistence_redesign_spec.md sections 5 and 6.4.
 */
#ifndef PRESET_STORE_H
#define PRESET_STORE_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// What a preset stores and a load brings back besides the sound. On the wire and in flash.
#define PRESET_RECALL_INPUT          0x01u
#define PRESET_RECALL_USER_VOLUME    0x02u
#define PRESET_RECALL_MASTER_VOLUME  0x04u
#define PRESET_RECALL_WIRING         0x08u
#define PRESET_RECALL_ALL            0x0Fu

// One more than the slots. RP2350 has another in place of PRESET_AREA_WIPED, which is only read:
// installing a UF2 erases it (flash_layout.h).
#if PICO_RP2350
#define PRESET_AREAS       (PRESET_SLOTS + 2)
#define PRESET_AREA_WIPED  9u
#else
#define PRESET_AREAS       (PRESET_SLOTS + 1)
#endif
#define PRESET_NO_AREA  0xFFu
enum { PRESET_UNDO_NONE, PRESET_UNDO_SAVE, PRESET_UNDO_DELETE };

// Boot, with the flash stage held: opens the settings store, applies the device's settings and
// wiring, then the sound of the startup preset, or the defaults when there is none. A startup
// preset with its own wiring gets it from preset_wiring_settle(), once the controls hold their pins.
void preset_boot_load(void);

// ---- Requests, in the order they were made. Any context. ----

typedef enum { PRESET_OP_LOAD, PRESET_OP_SAVE, PRESET_OP_DELETE, PRESET_OP_UNDO, PRESET_OP_RESET_SOUND } PresetOp;
typedef struct {
    uint8_t op, slot;
    uint8_t by;                      // ParamSource of the request
    bool    after_bulk;              // made while a bulk SET waited, which goes first then
} PresetRequest;
bool preset_request(PresetOp op, uint8_t slot);        // false: too many are waiting
bool preset_request_replaces_state(void);              // one that is waiting may replace the live sound
bool preset_request_replaces_sound(const PresetRequest *r);   // this one does, so it runs muted
// What waits next, once the live state is settled. It stays until it is taken.
bool preset_request_next(PresetRequest *r);
void preset_request_take(PresetRequest *r);
bool preset_request_before_bulk(void);                 // a bulk SET has to wait
bool preset_request_writes(void);                      // a save is waiting for the flash stage
bool preset_requests_queued(void);
bool preset_loadable(uint8_t slot);                    // empty, or whole in flash

// ---- Main loop ----

// Stores the live state and makes the slot active. Inside the flash bracket, with the stage held.
uint8_t preset_save(uint8_t slot);
// Loads a preset, or the defaults when the slot is empty, and makes it active. Muted, with core 1
// idle, the receivers stopped and the change's origin set (notify_set_source()).
uint8_t preset_load(uint8_t slot);
// Edit the list, and load the active preset again when it was the one: then under the same conditions.
void preset_delete(uint8_t slot);
void preset_undo(void);
// The live sound back to its defaults. Same conditions as preset_load().
void sound_reset(void);

// The live wiring has to follow the options or the startup preset. Then preset_wiring_settle(),
// under the same conditions as preset_load().
bool preset_wiring_due(void);
void preset_wiring_settle(void);
// The active preset's own wiring, and whether it has any, back to what is stored. It is due then.
void preset_wiring_revert(void);

// ---- State ----

uint8_t preset_active(void);
uint8_t preset_get_previous(void);   // last active slot that differs from the current one, 0xFF = none
uint8_t preset_recall(void);         // PRESET_RECALL_* of the live state
// Stored by the next save. False: a wiring change is still being made.
bool preset_set_recall(uint8_t recall);
// The same from a bulk SET, which brings the wiring along.
void preset_recall_applied(uint8_t recall);

// Names are PRESET_NAME_LEN bytes with a terminator. An empty slot can have one.
uint8_t preset_get_name(uint8_t slot, char *name_out);
uint8_t preset_set_name(uint8_t slot, const char *name);

const void *preset_area(uint8_t area);   // in flash

// Empties every slot. Flash stage held, muted, before a restart.
void presets_erase(void);

#endif // PRESET_STORE_H
