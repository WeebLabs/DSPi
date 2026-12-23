/*
 * settings_records.h: the device-wide settings, one table row each: where the live value is,
 * its defaults and its check. Adding a field or a group:
 * Documentation/Features/persistence_redesign_spec.md section 11.1.
 */
#ifndef SETTINGS_RECORDS_H
#define SETTINGS_RECORDS_H

#include <stdint.h>
#include <stdbool.h>
#include "bulk_params.h"          // WireLimiterOutput
#include "config.h"
#include "control_surfaces.h"
#include "dac_hw_mute.h"
#include "input_source_names.h"
#include "settings_log.h"
#include "transient_region.h"
#include "i2c_control.h"
#include "uart_control.h"

// Stored in flash: a number never changes meaning and is never reused.
enum {
    REC_PRESET_INDEX = 1, REC_PRESET_NAMES, REC_INPUT_NAMES, REC_BOARD_NAME, REC_WIRING,
    REC_MASTER_VOLUME, REC_DAC_MUTE, REC_UART, REC_I2C, REC_LIMITER, REC_AC3, REC_OUTPUT_LATENCY,
    REC_STATUS_LED, REC_CS_BINDINGS, REC_CS_NAMES, REC_CS_IR, REC_CS_MACROS, REC_CS_DISPLAY,
    REC_CS_AUTO, REC_STARTUP, REC_USER_VOLUME, REC_INPUT_SOURCE, REC_LG_SOUND_SYNC, REC_SAVE_TIMING,
    REC_AUX_STATES,
    REC_COUNT,
    // Not records. What else a SET can change, for the command tables (vendor/pages/*.def).
    REC_SOUND = 0xF0,                // the preset's sound
    REC_NONE,                        // nothing a restart keeps, or the wireless store
    REC_NO_SET,                      // a command without a SET
};
#define REC_BIT(tag)  (1u << (tag))
#define REC_CS_ALL    (REC_BIT(REC_CS_BINDINGS) | REC_BIT(REC_CS_NAMES) | REC_BIT(REC_CS_IR) | \
                       REC_BIT(REC_CS_MACROS) | REC_BIT(REC_CS_DISPLAY) | REC_BIT(REC_CS_AUTO))

typedef struct __attribute__((packed)) {
    uint8_t  last_active_slot;       // the last one a person chose
    uint8_t  previous_slot;          // slot + 1, 0 = none
    uint16_t slot_occupied;          // bit per slot
    uint8_t  area[PRESET_SLOTS];     // flash area of each occupied slot (preset_store.h)
    uint8_t  old_recall[PRESET_SLOTS];   // options of a preset not saved since the upgrade
    uint8_t  undo_kind;              // PRESET_UNDO_*
    uint8_t  undo_slot;
    uint8_t  undo_area;              // PRESET_NO_AREA: the slot was empty
    char     undo_name[PRESET_NAME_LEN];
    uint32_t undo_sequence;          // of the preset in undo_area
} PresetIndex;

typedef struct __attribute__((packed)) {
    uint8_t preset_mode;             // PRESET_STARTUP_*
    uint8_t preset_slot;             // for PRESET_STARTUP_SPECIFIED
    uint8_t volume_mode;             // STARTUP_VOLUME_*
    float   volume_db;               // master volume for STARTUP_VOLUME_FIXED
} StartupConfig;
enum { STARTUP_VOLUME_LAST = 0, STARTUP_VOLUME_FIXED = 1 };

typedef struct __attribute__((packed)) {
    uint8_t mode;                    // SAVE_AFTER_DELAY or SAVE_WHEN_SILENT
    uint8_t seconds;                 // 1 to 60
} SaveTiming;
enum { SAVE_AFTER_DELAY = 0, SAVE_WHEN_SILENT = 1 };

typedef struct __attribute__((packed)) {
    uint16_t on;                     // bit per Control Surfaces slot
    uint16_t level[CS_MAX_BINDINGS]; // 8.8 percent, PWM outputs
} AuxStates;

// Settings a save takes from here. The second group is what a person configured or chose last:
// the live value can differ from it for a while (persistence_redesign_spec.md section 3.5).
typedef struct {
    PresetIndex     index;
    StartupConfig   startup;
    SaveTiming      timing;
    char            preset_names[PRESET_SLOTS][PRESET_NAME_LEN];
    char            input_names[INPUT_SOURCE_NAME_SLOTS][INPUT_SOURCE_NAME_LEN];
    char            board_name[DEVICE_NAME_LEN];
    // As configured: a clash of pins can keep any of the three from coming up.
    DacHwMuteConfig dac_mute;
    UartCtrlConfig  uart;
    I2cCtrlConfig   i2c;

    LimiterOutputConfig limiter[NUM_OUTPUT_CHANNELS];
    float           master_volume_db;
    int16_t         user_volume;     // audio_state.volume, 1/256 dB
    uint8_t         input_source;
    uint8_t         output_latency;
    uint8_t         lg_sound_sync;
    AuxStates       aux;             // outputs that come back as they were
} DeviceSettings;
extern DeviceSettings device_settings;

// Boot, with the flash stage held: opens the log, upgrades an old device, loads device_settings.
// A non-zero `undo_sequence` first takes back every device setting stored from that commit on.
// False when the log held no preset list: it is the defaults, or an old device's.
bool settings_init(uint32_t undo_sequence);

// The stored value, or the defaults. `out` has the record's full size.
void settings_get(uint8_t tag, void *out);
// The same in place, for records whose defaults are all zeros. A save can move it.
const void *settings_view(uint8_t tag);

// False while an upgrade could not be stored: the old directory still holds the settings, so
// nothing may be saved or erased until a later boot has read it.
bool settings_writable(void);
// Erases every device setting but the preset list. Flash stage held, muted, before a restart.
void settings_erase(void);

// Stores the records in `mask` as one write. Needs the flash stage and the mute bracket.
// Unchanged records cost nothing. PRESET_OK or an error. While the device runs, only
// save_policy.c calls it: it decides when, and keeps what a failed write left over.
uint8_t settings_save(uint32_t mask);
// The records in `mask` a save would change. Packs into the flash stage.
uint32_t settings_changed(uint32_t mask);

// What kind of setting a record holds. Bits combine.
#define REC_KIND_REMEMBERED  0x01u   // the last value a person chose, not a device setting
#define REC_KIND_SILENT      0x02u   // saved in silence only, whatever the timing setting says
#define REC_KIND_CLASHES     0x04u   // can stop the device from running: undone after a crash
uint32_t settings_of_kind(uint8_t kind);   // record mask

// Records with a configured copy and a live value.
void settings_capture(uint8_t tag);        // configured copy = live value
bool settings_temporary(uint8_t tag);      // they differ
void settings_reapply(uint8_t tag);        // live value = configured copy
// Loads the stored value again and makes it live, for the rows that know how.
void settings_reload(uint8_t tag);

// For settings_import.c: one log record at this firmware's size and version.
void settings_record(LogRecord *r, uint8_t tag, const void *data);
// Work space behind the page buffer in the flash stage.
#define SETTINGS_SCRATCH_BYTES  (TRANSIENT_STAGE_BYTES - FLASH_LAYOUT_PAGE)

#endif // SETTINGS_RECORDS_H
