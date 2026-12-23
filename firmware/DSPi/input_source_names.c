/*
 * input_source_names.c; user names for input sources
 *
 * See input_source_names.h and Documentation/Features/input_source_names_spec.md.
 */

#include "input_source_names.h"
#include "settings_records.h"

#include "hardware/sync.h"

#include <string.h>

// One staging buffer per source, plus the board's entry after them, so
// back-to-back renames never overwrite each other.  USB stages from IRQ context
// and UART/I2C from the main loop, so every access runs with interrupts disabled.
#define BOARD_ENTRY  INPUT_SOURCE_NAME_SLOTS
#define ENTRIES      (INPUT_SOURCE_NAME_SLOTS + 1)

static char              s_staged[ENTRIES][INPUT_SOURCE_NAME_LEN];
static uint8_t           s_staged_tag[ENTRIES];
static uint8_t           s_staged_gen[ENTRIES];
static volatile uint16_t s_staged_mask;

static void stage_entry(uint8_t src, const uint8_t *data, uint16_t len,
                        ParamSource tag) {
    uint32_t f = save_and_disable_interrupts();
    memset(s_staged[src], 0, INPUT_SOURCE_NAME_LEN);
    if (len > INPUT_SOURCE_NAME_LEN - 1) len = INPUT_SOURCE_NAME_LEN - 1;
    if (len && data[0] != '\0') {
        memcpy(s_staged[src], data, len);
    }
    s_staged_tag[src] = (uint8_t)tag;
    s_staged_gen[src]++;
    s_staged_mask |= (uint16_t)(1u << src);
    restore_interrupts(f);
}

// Where an applied name lives, and what the settings store writes.
static char *applied_entry(uint8_t src) {
    return src == BOARD_ENTRY ? device_settings.board_name : device_settings.input_names[src];
}

static void get_entry(uint8_t src, char out[INPUT_SOURCE_NAME_LEN]) {
    uint32_t f = save_and_disable_interrupts();
    memcpy(out, (s_staged_mask & (1u << src)) ? s_staged[src] : applied_entry(src), INPUT_SOURCE_NAME_LEN);
    restore_interrupts(f);
    out[INPUT_SOURCE_NAME_LEN - 1] = '\0';
}

bool input_source_name_stage(uint8_t src, const uint8_t *data, uint16_t len,
                             ParamSource tag) {
    if (!input_source_valid(src) || src >= INPUT_SOURCE_NAME_SLOTS) return false;
    stage_entry(src, data, len, tag);
    return true;
}

bool input_source_name_get(uint8_t src, char out[INPUT_SOURCE_NAME_LEN]) {
    if (!input_source_valid(src) || src >= INPUT_SOURCE_NAME_SLOTS) return false;
    get_entry(src, out);
    return true;
}

void device_name_stage(const uint8_t *data, uint16_t len, ParamSource tag) {
    stage_entry(BOARD_ENTRY, data, len, tag);
}

void device_name_get(char out[DEVICE_NAME_LEN]) {
    get_entry(BOARD_ENTRY, out);
}

uint8_t device_name_generation(void) {
    return *(volatile uint8_t *)&s_staged_gen[BOARD_ENTRY];
}

bool input_source_names_pending(void) {
    return s_staged_mask != 0;
}

void input_source_names_apply_pending(void) {
    uint8_t tags[ENTRIES];

    uint32_t f = save_and_disable_interrupts();
    uint16_t mask = s_staged_mask;
    for (uint8_t s = 0; s < ENTRIES; s++)
        if (mask & (1u << s)) memcpy(applied_entry(s), s_staged[s], INPUT_SOURCE_NAME_LEN);
    memcpy(tags, s_staged_tag, sizeof(tags));
    s_staged_mask = 0;
    restore_interrupts(f);
    if (!mask) return;

    const uint16_t board = 1u << BOARD_ENTRY;
    (void)settings_save(((mask & board) ? REC_BIT(REC_BOARD_NAME) : 0) |
                        ((mask & (uint16_t)~board) ? REC_BIT(REC_INPUT_NAMES) : 0));

    for (uint8_t s = 0; s < INPUT_SOURCE_NAME_SLOTS; s++) {
        if (mask & (1u << s))
            notify_push_input_source_name(s, applied_entry(s), (ParamSource)tags[s]);
    }
    if (mask & board) notify_push_device_name(applied_entry(BOARD_ENTRY), (ParamSource)tags[BOARD_ENTRY]);
}
