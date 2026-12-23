/*
 * save_policy.h: which changes are stored, and when. It decides and nothing else: the values are
 * in settings_records.h, the mute bracket is the main loop's. Rules and reasons:
 * Documentation/Features/persistence_redesign_spec.md sections 3.5 and 4.
 */
#ifndef SAVE_POLICY_H
#define SAVE_POLICY_H

#include <stdint.h>
#include <stdbool.h>

// Who made the change being applied, from notify_get_source(). A change that is queued keeps its
// ParamSource and sets it again around the code that applies it.
typedef enum { CHANGE_CONFIGURED, CHANGE_BY_HAND, CHANGE_AUTOMATIC } ChangeOrigin;
ChangeOrigin save_change_origin(void);

// A setting changed: a REC_* number, REC_SOUND or REC_NONE. The dispatcher calls it for every
// accepted SET, so other code needs it only for changes that do not arrive as one.
void save_policy_changed(uint8_t tag);
// The same for a record with a configured copy, called by the code that made the value live. The
// copy follows unless the change is temporary.
void save_policy_applied(uint8_t tag);

// Main loop. poll() is true when a save is due. With the flash stage held, prepare() drops what
// is stored already and is false when nothing is left; write() then goes inside the mute bracket.
bool save_policy_poll(void);
bool save_policy_prepare(void);
// Stores everything pending, plus the records in `extra` (a preset operation's own) even during a
// hold. Without the flash stage it keeps them pending. PRESET_OK or an error.
uint8_t save_policy_write(uint32_t extra);

bool save_policy_pending(uint32_t mask);   // any of these records waits to be saved
// A mute bracket opened: what is pending may be written before the audio returns.
void save_policy_muted(void);
// The active preset was saved or loaded, so its sound has no unsaved changes.
void save_policy_sound_clean(void);
// A preset could not be stored. Reported until a save works.
void save_policy_failed(uint8_t status);

// Boot: the preset list was rebuilt from the presets.
void save_policy_list_rebuilt(void);
// Boot. The commit to undo when a save made the device crash, else 0; before settings_init().
uint32_t save_policy_boot(void);
// Changes count from here on.
void save_policy_start(void);
// A restart on purpose follows: it must not look like a crash.
void save_policy_restarting(void);

// Hosts (STORE page).
enum { SAVE_HOLD_END = 0, SAVE_HOLD_BEGIN = 1, SAVE_HOLD_DISCARD = 2 };
bool save_policy_save_now(void);           // false during a hold
void save_policy_hold(uint8_t op);
// True once after a hold ended in a discard: put the stored settings back, then report it.
bool save_policy_discard_due(void);
void save_policy_discarded(void);

enum {
    SAVE_F_SOUND_CHANGED   = 0x0001,       // the preset has unsaved changes
    SAVE_F_DEVICE_PENDING  = 0x0002,
    SAVE_F_VALUE_PENDING   = 0x0004,       // a remembered value
    SAVE_F_WAITS_SILENCE   = 0x0008,
    SAVE_F_HOLD            = 0x0010,
    SAVE_F_WRITE_FAILED    = 0x0020,
    SAVE_F_ROLLED_BACK     = 0x0040,       // at boot
    SAVE_F_LIST_REBUILT    = 0x0080,       // the preset list, at boot
    SAVE_F_TEMPORARY       = 0x0100,       // STORE.TEMPORARY has something to show
    SAVE_F_SOUND_AUTOMATIC = 0x0200,       // an automation changed the sound
    SAVE_F_PRESET_WIRING   = 0x0400,       // the live wiring is the active preset's own
};
typedef struct __attribute__((packed)) {   // STORE.SAVE_STATE
    uint16_t flags;
    uint8_t  last_result;                  // PRESET_OK or PRESET_ERR_*
    uint8_t  seconds;                      // until the save, 0xFF when it waits for silence
    uint32_t saves;                        // since boot
    uint32_t pending;                      // bit per record number
    uint8_t  reserved[4];
} SaveState;
void save_policy_state(SaveState *out);

typedef struct __attribute__((packed)) {   // STORE.TEMPORARY
    uint16_t limiters;                     // bit per output
    uint8_t  others;                       // TEMP_*
    uint8_t  automatic;                    // 1 when an automation made any of them
} TemporaryState;
enum { TEMP_LATENCY = 0x01, TEMP_LG_SOUND_SYNC = 0x02, TEMP_AUTOMATION_ARM = 0x04 };
void save_policy_temporary(TemporaryState *out);
void save_policy_temporary_keep(void);
void save_policy_temporary_undo(void);

#endif // SAVE_POLICY_H
