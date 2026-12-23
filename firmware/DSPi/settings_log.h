/*
 * settings_log.h: append-only store of tagged records in two flash banks. It knows
 * nothing about the settings inside. Format and wear figures:
 * Documentation/Features/persistence_redesign_spec.md section 6.
 */
#ifndef SETTINGS_LOG_H
#define SETTINGS_LOG_H

#include <stdint.h>
#include <stdbool.h>
#include "flash_layout.h"

#define SETTINGS_LOG_MAX_TAGS  64   // tags are 1..63

typedef struct {
    uint8_t     tag;
    uint8_t     version;
    uint16_t    len;
    const void *data;      // RAM or flash
} LogRecord;

// Reads both banks and picks the newest valid one. Reads flash only.
void settings_log_mount(void);
// False until something was stored: a new device, or one that has not been upgraded yet.
bool settings_log_exists(void);

// The stored record, 4-byte aligned in flash, or NULL. A write can move it.
const void *settings_log_find(uint8_t tag, uint16_t *len, uint8_t *version);

// Undoing a save. The sequence number of the newest commit, and the record as it stood before the
// commit `sequence`: false when that history is gone, true with *data NULL when it never existed.
uint32_t settings_log_sequence(void);
bool settings_log_before(uint8_t tag, uint32_t sequence, LogRecord *r);

// Stores all records or none. `page` is a word-aligned work buffer of FLASH_LAYOUT_PAGE bytes
// outside the records. False when nothing was stored.
bool settings_log_write(const LogRecord *list, unsigned count, uint8_t *page);

// One step of housekeeping, at most one sector erase or one clean-up copy. Call where a write
// is allowed, but not while a save may still be undone: a clean-up drops the older values.
// False when nothing was due.
bool settings_log_service(uint8_t *page);

#endif // SETTINGS_LOG_H
