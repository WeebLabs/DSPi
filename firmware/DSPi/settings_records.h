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
#include "dac_hw_mute.h"
#include "input_source_names.h"
#include "settings_log.h"
#include "transient_region.h"

// Stored in flash: a number never changes meaning and is never reused.
enum {
    REC_PRESET_INDEX = 1, REC_PRESET_NAMES, REC_INPUT_NAMES, REC_BOARD_NAME, REC_WIRING,
    REC_MASTER_VOLUME, REC_DAC_MUTE, REC_UART, REC_I2C, REC_LIMITER, REC_AC3, REC_OUTPUT_LATENCY,
    REC_STATUS_LED, REC_CS_BINDINGS, REC_CS_NAMES, REC_CS_IR, REC_CS_MACROS, REC_CS_DISPLAY,
    REC_CS_AUTO, REC_COUNT
};
#define REC_BIT(tag)  (1u << (tag))
// Everything CS.SAVE stores.
#define REC_CS_ALL    (REC_BIT(REC_CS_BINDINGS) | REC_BIT(REC_CS_NAMES) | REC_BIT(REC_CS_IR) | \
                       REC_BIT(REC_CS_MACROS) | REC_BIT(REC_CS_DISPLAY) | REC_BIT(REC_CS_AUTO))

typedef struct __attribute__((packed)) {
    uint8_t  startup_mode;           // PRESET_STARTUP_*
    uint8_t  default_slot;
    uint8_t  last_active_slot;
    uint8_t  previous_slot;          // slot + 1, 0 = none
    uint16_t slot_occupied;          // bit per slot
    uint8_t  output_config_mode;     // OUTPUT_CONFIG_MODE_*
    uint8_t  master_volume_mode;     // MASTER_VOLUME_MODE_*
} PresetIndex;

// Settings whose live copy is here. Change a field, then save or defer its record.
typedef struct {
    PresetIndex     index;
    char            preset_names[PRESET_SLOTS][PRESET_NAME_LEN];
    char            input_names[INPUT_SOURCE_NAME_SLOTS][INPUT_SOURCE_NAME_LEN];
    char            board_name[DEVICE_NAME_LEN];
    DacHwMuteConfig dac_mute;        // as stored: boot may leave a clashing mute off
} DeviceSettings;
extern DeviceSettings device_settings;

// Boot, with the flash stage held: opens the log, upgrades an old device, loads device_settings.
void settings_init(void);

// The stored value, or the defaults. `out` has the record's full size.
void settings_get(uint8_t tag, void *out);
// The same in place, for records whose defaults are all zeros. A save can move it.
const void *settings_view(uint8_t tag);

// False while an upgrade could not be stored: the old directory still holds the settings, so
// nothing may be saved or erased until a later boot has read it.
bool settings_writable(void);

// Stores the live values of the records in `mask`, with any deferred ones, as one write. Needs
// the flash stage and the mute bracket. Unchanged records cost nothing. PRESET_OK or an error;
// a failed write is not retried, but device_settings changes join the next save.
uint8_t settings_save(uint32_t mask);
// For device_settings records only: stores them at the next settings_save(), which the main loop
// makes while settings_pending().
void settings_defer(uint32_t mask);
bool settings_pending(void);
// Saves when the caller holds the stage, else defers.
void settings_save_or_defer(uint32_t mask);

// For settings_import.c: one log record at this firmware's size and version.
void settings_record(LogRecord *r, uint8_t tag, const void *data);
// Work space behind the page buffer in the flash stage.
#define SETTINGS_SCRATCH_BYTES  (TRANSIENT_STAGE_BYTES - FLASH_LAYOUT_PAGE)

#endif // SETTINGS_RECORDS_H
