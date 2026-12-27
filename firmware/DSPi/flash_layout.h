/*
 * flash_layout.h: every fixed region at the end of flash, highest first. Regions already
 * in the field never move. Map and sizes: current_architecture.md "Flash Layout".
 */
#ifndef FLASH_LAYOUT_H
#define FLASH_LAYOUT_H

#include "pico.h"

// No integer suffixes: SETTINGS_LOG_OFFSET is also evaluated by the assembler (flash_write.c).
#define FLASH_LAYOUT_SECTOR      4096
#define FLASH_LAYOUT_PAGE        256

#if PICO_RP2350
#define SLOT_SECTORS             2   // a preset exceeds one sector here
#else
#define SLOT_SECTORS             1
#endif
#define SLOT_BYTES               (SLOT_SECTORS * FLASH_LAYOUT_SECTOR)

// The directory sector of firmware before the settings log, then ten preset areas.
#define PRESET_TOTAL_SECTORS     (1 + 10 * SLOT_SECTORS)
#define PRESET_BASE_OFFSET       (PICO_FLASH_SIZE_BYTES - PRESET_TOTAL_SECTORS * FLASH_LAYOUT_SECTOR)
#define OLD_DIR_OFFSET           (PRESET_BASE_OFFSET)
#define SLOT_SECTOR_OFFSET(n)    (PRESET_BASE_OFFSET + (1 + (n) * SLOT_SECTORS) * FLASH_LAYOUT_SECTOR)

#define RADIO_SECTOR_OFFSET      (PRESET_BASE_OFFSET - FLASH_LAYOUT_SECTOR)

// Eleventh preset area, so a save never overwrites the only copy.
#define PRESET_SPARE_OFFSET      (RADIO_SECTOR_OFFSET - SLOT_BYTES)

#define SETTINGS_LOG_BANK_BYTES  (16 * FLASH_LAYOUT_SECTOR)
#define SETTINGS_LOG_OFFSET      (PRESET_SPARE_OFFSET - 2 * SETTINGS_LOG_BANK_BYTES)

// Every RP2350 UF2 carries a block that erases the last flash sector when it is installed (chip
// erratum RP2350-E10). That sector is in preset area 9, so a twelfth area takes its place.
#if PICO_RP2350
#define PRESET_TWELFTH_OFFSET    (SETTINGS_LOG_OFFSET - SLOT_BYTES)
#define IMAGE_LIMIT_OFFSET       PRESET_TWELFTH_OFFSET
#else
#define IMAGE_LIMIT_OFFSET       SETTINGS_LOG_OFFSET
#endif

#endif // FLASH_LAYOUT_H
