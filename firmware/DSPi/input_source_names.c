/*
 * input_source_names.c; user names for input sources
 *
 * See input_source_names.h and Documentation/Features/input_source_names_spec.md.
 */

#include "input_source_names.h"
#include "settings_records.h"

#include <string.h>

static uint8_t s_board_name_gen;

static void set_entry(char entry[INPUT_SOURCE_NAME_LEN], const uint8_t *data, uint16_t len) {
    memset(entry, 0, INPUT_SOURCE_NAME_LEN);
    if (len > INPUT_SOURCE_NAME_LEN - 1) len = INPUT_SOURCE_NAME_LEN - 1;
    if (len && data[0] != '\0') memcpy(entry, data, len);
}

bool input_source_name_set(uint8_t src, const uint8_t *data, uint16_t len) {
    if (!input_source_valid(src) || src >= INPUT_SOURCE_NAME_SLOTS) return false;
    set_entry(device_settings.input_names[src], data, len);
    notify_push_input_source_name(src, device_settings.input_names[src], notify_get_source());
    return true;
}

bool input_source_name_get(uint8_t src, char out[INPUT_SOURCE_NAME_LEN]) {
    if (!input_source_valid(src) || src >= INPUT_SOURCE_NAME_SLOTS) return false;
    memcpy(out, device_settings.input_names[src], INPUT_SOURCE_NAME_LEN);
    return true;
}

void device_name_set(const uint8_t *data, uint16_t len) {
    set_entry(device_settings.board_name, data, len);
    s_board_name_gen++;
    notify_push_device_name(device_settings.board_name, notify_get_source());
}

void device_name_get(char out[DEVICE_NAME_LEN]) { memcpy(out, device_settings.board_name, DEVICE_NAME_LEN); }

void names_restore_stored(void) {
    const char (*names)[INPUT_SOURCE_NAME_LEN] = settings_view(REC_INPUT_NAMES);
    for (uint8_t src = 0; src < INPUT_SOURCE_NAME_SLOTS; src++)
        if (memcmp(names[src], device_settings.input_names[src], INPUT_SOURCE_NAME_LEN))
            (void)input_source_name_set(src, (const uint8_t *)names[src], INPUT_SOURCE_NAME_LEN);
    const char *board = settings_view(REC_BOARD_NAME);
    if (memcmp(board, device_settings.board_name, DEVICE_NAME_LEN))
        device_name_set((const uint8_t *)board, DEVICE_NAME_LEN);
}

uint8_t device_name_generation(void) { return s_board_name_gen; }
