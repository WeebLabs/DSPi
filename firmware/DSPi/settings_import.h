/*
 * settings_import.h: one-time upgrade from the directory sector of older firmware.
 */
#ifndef SETTINGS_IMPORT_H
#define SETTINGS_IMPORT_H

#include <stdint.h>
#include <stdbool.h>

// True when the old directory is there and readable.
bool settings_import_present(void);
// Stores the old directory's settings as the log's first commit. The directory is only read, so
// older firmware still finds it. `scratch` has SETTINGS_SCRATCH_BYTES. False when it could not.
bool settings_import(uint8_t *page, void *scratch);

#endif // SETTINGS_IMPORT_H
