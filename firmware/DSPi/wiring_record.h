/*
 * wiring_record.h: the device's physical wiring as one stored record: output pins, types and
 * PWM settings, clocks, and every input's pins and switches.
 */
#ifndef WIRING_RECORD_H
#define WIRING_RECORD_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// Same layout on both platforms. New fields go at the end; a pin of 0 means unset unless noted.
typedef struct __attribute__((packed)) {
    uint8_t output_pins[8];          // entries past NUM_PIN_OUTPUTS are 0
    uint8_t output_types[4];         // OUTPUT_TYPE_*
    uint8_t i2s_bck_pin;             // LRCLK is the next GPIO
    uint8_t i2s_mck_pin;
    uint8_t i2s_mck_enabled;
    uint8_t i2s_mck_multiplier;      // 0 = 128x, 1 = 256x
    uint8_t spdif_rx_pin;            // S/PDIF input 1
    uint8_t i2s_rx_pin;              // stereo pair 0
    uint8_t i2s_input_rate_p1;       // wire rate encoding + 1, 0 = unset
    uint8_t i2s_input_channels;      // 2, 4, 6 or 8, 0 = unset
    uint8_t i2s_rx_pin_ext[3];       // stereo pairs 1..3
    uint8_t adat_enabled;
    uint8_t adat_pin;
    uint8_t input_blocks;            // input_blocks_encode()
    uint8_t spdif_rx_pin_ext[2];     // S/PDIF inputs 2 and 3; input 4 is below
    uint8_t i2s_clock_mode;          // 0 master, 1 slave
    uint8_t i2s_clock_pin_mode;      // 0 unified, 1 split
    uint8_t i2s_bck_pin_slave;       // split mode's slave BCK, LRCLK is the next GPIO
    uint8_t adat_input_pin;          // 0xFF = unset
    uint8_t adat_input_enabled;
    uint8_t adat_input_clock_mode;   // 0 master, 1 slave
    uint8_t spdif_rx_pin4;
    uint8_t output_pins_r[4];        // PWM right channel
    uint8_t output_pwm_levels[4];    // OUTPUT_PWM_LEVEL_*
} WiringRecord;
_Static_assert(sizeof(WiringRecord) == 43, "stored wiring only grows at its end");

// S/PDIF inputs 2..4 as one array, i = 0..2.
static inline uint8_t *wiring_spdif_ext_pin(WiringRecord *w, uint8_t i) {
    return (i < 2) ? &w->spdif_rx_pin_ext[i] : &w->spdif_rx_pin4;
}
static inline uint8_t wiring_spdif_ext_pin_get(const WiringRecord *w, uint8_t i) {
    return (i < 2) ? w->spdif_rx_pin_ext[i] : w->spdif_rx_pin4;
}

// Input block byte: bits 1:0 S/PDIF count - 1, bit 2 S/PDIF on, bit 3 I2S on.
uint8_t input_blocks_encode(uint8_t spdif_on, uint8_t count, uint8_t i2s_on);
// The same from an S/PDIF 2/3/4 enable mask, as stored before directory V26 and slot V41.
uint8_t input_blocks_from_legacy(uint8_t mask);

void wiring_defaults(void *rec);              // rec is a WiringRecord
void wiring_check(void *rec);
void wiring_from_live(WiringRecord *w);
// Judges the wiring as one unit and installs it in the live globals. Boot setup or the main
// loop's pipeline reset then reconfigures the hardware. `flags` are PIN_VALIDATE_*.
void wiring_apply(const WiringRecord *w, uint8_t flags);

// PWM level a slot runs or is queued to run.
uint8_t output_pwm_level_eventual(uint8_t slot);
// Restore paths: install per-slot levels. A slot that is PWM before and after the restore goes
// through pwm_level_change_mask; any other is written directly. `old_types` is output_types[]
// from before the restore.
void output_pwm_levels_restore(const uint8_t levels[], const uint8_t old_types[], bool boot);

#endif // WIRING_RECORD_H
