/*
 * preset_import.h: reads presets of firmware before the preset store, formats V21 to V47.
 */
#ifndef PRESET_IMPORT_H
#define PRESET_IMPORT_H

#include <stdint.h>
#include <stdbool.h>
#include "bulk_params.h"

// A whole old preset saved to `slot`, at `area` in flash.
bool preset_old_valid(const void *area, uint8_t slot);
// Writes what the preset holds over `out`: the sound, the input, the volumes, the wiring, and the
// limiter, decoder and LG Sound Sync settings that presets once had. The rest of `out` stays, so
// it starts as the defaults.
void preset_old_read(const void *area, WireBulkParams *out);
// Its wiring alone. What the preset is too old to hold keeps what `w` has.
void preset_old_wiring(const void *area, WiringRecord *w);

#endif // PRESET_IMPORT_H
