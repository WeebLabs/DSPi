/*
 * input_source_names.h; user names for input sources and for the board
 *
 * Device settings: one entry per InputSource plus the board name.  Design:
 * Documentation/Features/input_source_names_spec.md and device_name_spec.md.
 */

#ifndef INPUT_SOURCE_NAMES_H
#define INPUT_SOURCE_NAMES_H

#include <stdbool.h>
#include <stdint.h>

#include "audio_input.h"
#include "notify.h"

#define INPUT_SOURCE_NAME_LEN    32
#define DEVICE_NAME_LEN          32
// Fixed flash geometry: one spare entry beyond today's sources.
#define INPUT_SOURCE_NAME_SLOTS  8

// AirPlay (8) and VBAN (9) have no entry until the table grows (wifi_bluetooth/implementation_plan.md D3): unnameable.
_Static_assert(INPUT_SOURCE_BLUETOOTH < INPUT_SOURCE_NAME_SLOTS,
               "input source name table must cover every source but the Wi-Fi ones");
_Static_assert(NOTIFY_INPUT_SOURCE_NAME_LEN == INPUT_SOURCE_NAME_LEN &&
               DEVICE_NAME_LEN == INPUT_SOURCE_NAME_LEN,
               "the notify events carry a whole name entry");

// Core 0 main loop. Live and announced at once, with the origin of the running command. A leading
// NUL clears the name. False for an invalid source or one with no entry.
bool input_source_name_set(uint8_t src, const uint8_t *data, uint16_t len);
// Copy the name into out.  All zeros when
// unnamed.  False for an invalid source or one with no entry.
bool input_source_name_get(uint8_t src, char out[INPUT_SOURCE_NAME_LEN]);

// Board name equivalents of the two above.
void device_name_set(const uint8_t *data, uint16_t len);
void device_name_get(char out[DEVICE_NAME_LEN]);
// Puts the stored source and board names back, announcing each one that changes.
void names_restore_stored(void);
// Changes with every board name change (wraps): the radio compares it to follow renames.
uint8_t device_name_generation(void);

#endif // INPUT_SOURCE_NAMES_H
