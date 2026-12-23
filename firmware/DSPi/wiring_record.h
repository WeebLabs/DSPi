/*
 * wiring_record.h: the device's physical wiring as one stored record: output pins, types and
 * PWM settings, clocks, and every input's pins and switches.
 */
#ifndef WIRING_RECORD_H
#define WIRING_RECORD_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"
#include "dac_hw_mute.h"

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
    uint8_t output_block;            // output_block_encode()
} WiringRecord;
_Static_assert(sizeof(WiringRecord) == 44, "stored wiring only grows at its end");

// S/PDIF inputs 2..4 as one array, i = 0..2.
static inline uint8_t *wiring_spdif_ext_pin(WiringRecord *w, uint8_t i) {
    return (i < 2) ? &w->spdif_rx_pin_ext[i] : &w->spdif_rx_pin4;
}
static inline uint8_t wiring_spdif_ext_pin_get(const WiringRecord *w, uint8_t i) {
    return (i < 2) ? w->spdif_rx_pin_ext[i] : w->spdif_rx_pin4;
}

// Input block byte: bits 1:0 S/PDIF count - 1, bit 2 S/PDIF on, bit 3 I2S on.
uint8_t input_blocks_encode(uint8_t spdif_on, uint8_t count, uint8_t i2s_on);
// The same from an S/PDIF 2/3/4 enable mask, as firmware before 1.1.7 stored it.
uint8_t input_blocks_from_legacy(uint8_t mask);

// Output block byte: bits 2:0 slot count, bit 7 main outputs switched off.
#define OUTPUT_BLOCK_COUNT  0x07u
#define OUTPUT_BLOCK_OFF    0x80u
static inline uint8_t output_block_encode(uint8_t on, uint8_t count) {
    return (uint8_t)(count | (on ? 0 : OUTPUT_BLOCK_OFF));
}

void wiring_defaults(void *rec);              // rec is a WiringRecord
void wiring_check(void *rec);
void wiring_from_live(WiringRecord *w);       // as it runs, corrections included

// The live wiring is the device's, or the active preset's own. Then the device's is kept aside.
bool wiring_is_own(void);
// What to store: a pin that a clash replaced keeps the value that was asked for.
void wiring_chosen(WiringRecord *w);           // the live one
void wiring_device(WiringRecord *w);           // the device's, live or not

// Judge the wiring as one unit with `source` as the input to play, and install it in the live
// globals. Boot setup or the main loop's pipeline reset then moves the hardware. They return the
// input that can play. `dac_mute` is judged with it and corrected, NULL when it is not part of it.
uint8_t wiring_use_device(const WiringRecord *w, DacHwMuteConfig *dac_mute, uint8_t source, uint8_t flags);
// A pin that clashes falls back to the device's wiring, so the result never depends on what ran before.
uint8_t wiring_use_own(const WiringRecord *w, DacHwMuteConfig *dac_mute, uint8_t source);
// The wiring in use becomes the preset's own. Nothing moves.
void wiring_make_own(void);
void wiring_set_device_aside(const WiringRecord *w);   // while the live one is the preset's own
// Whether the wiring has the input switched on.
bool wiring_has_input(const WiringRecord *w, uint8_t source);
// A change of wiring or input is accepted but not made yet.
bool wiring_changes_queued(void);

// PWM level a slot runs or is queued to run.
uint8_t output_pwm_level_eventual(uint8_t slot);
// Restore paths: install per-slot levels. A slot that is PWM before and after the restore goes
// through pwm_level_change_mask; any other is written directly. Call it once output_setup holds
// the restored setup and before the slots follow it.
void output_pwm_levels_restore(const uint8_t levels[]);

#endif // WIRING_RECORD_H
