/*
 * wiring_record.c: see wiring_record.h.
 */
#include "wiring_record.h"
#include "audio_input.h"
#include "spdif_input.h"
#include "usb_audio.h"
#include "adat_output.h"
#include "vc_pins.h"

#include "hardware/sync.h"
#include <stddef.h>
#include <string.h>

uint8_t input_blocks_encode(uint8_t spdif_on, uint8_t count, uint8_t i2s_on) {
    if (count < 1) count = 1;
    if (count > SPDIF_RX_NUM_INPUTS) count = SPDIF_RX_NUM_INPUTS;
    return (uint8_t)((count - 1) | (spdif_on ? 0x04u : 0) | (i2s_on ? 0x08u : 0));
}

static uint8_t input_blocks_count(uint8_t b) {
    uint8_t n = (uint8_t)((b & 0x03u) + 1);
    return n > SPDIF_RX_NUM_INPUTS ? SPDIF_RX_NUM_INPUTS : n;
}

// Input 1 was always on, so the block is on and the count reaches the highest enabled input.
uint8_t input_blocks_from_legacy(uint8_t mask) {
    uint8_t count = 1;
    for (uint8_t i = 0; i < SPDIF_RX_NUM_INPUTS - 1; i++)
        if (mask & (1u << i)) count = (uint8_t)(i + 2);
    return input_blocks_encode(1, count, 0);
}

// No count, or more slots than this board has, means all of them.
static uint8_t output_block_valid(uint8_t b) {
    uint8_t count = b & OUTPUT_BLOCK_COUNT;
    if (count < 1 || count > NUM_SPDIF_INSTANCES) count = NUM_SPDIF_INSTANCES;
#if PICO_RP2350
    return output_block_encode(!(b & OUTPUT_BLOCK_OFF), count);
#else
    return output_block_encode(1, count);   // RP2040 has no switch: this is its only output
#endif
}

// All outputs S/PDIF, one S/PDIF input, everything else off.
void wiring_defaults(void *rec) {
    WiringRecord *cfg = rec;
    memset(cfg, 0, sizeof(*cfg));
    cfg->output_pins[0] = PICO_AUDIO_SPDIF_PIN;
    cfg->output_pins[1] = PICO_SPDIF_PIN_2;
#if PICO_RP2350
    cfg->output_pins[2] = PICO_SPDIF_PIN_3;
    cfg->output_pins[3] = PICO_SPDIF_PIN_4;
#endif
    // output_types[] all 0 (S/PDIF) from memset
    cfg->output_block = output_block_encode(1, NUM_SPDIF_INSTANCES);
    cfg->i2s_bck_pin        = PICO_I2S_BCK_PIN;
    cfg->i2s_mck_pin        = PICO_I2S_MCK_PIN;
    cfg->i2s_mck_enabled    = 0;
    cfg->i2s_mck_multiplier = 0;             // 0 = 128x
    cfg->spdif_rx_pin       = PICO_SPDIF_RX_PIN_DEFAULT;
    // S/PDIF block on with one input, I2S block off; default pins.
    cfg->input_blocks = input_blocks_encode(1, 1, 0);
    for (uint8_t i = 1; i < SPDIF_RX_NUM_INPUTS; i++)
        *wiring_spdif_ext_pin(cfg, i - 1) = spdif_rx_pin_default_for_index(i);
    cfg->i2s_rx_pin         = PICO_I2S_RX_PIN_DEFAULT;
    cfg->i2s_input_rate_p1  = (uint8_t)(i2s_rate_encode(48000) + 1);
    cfg->i2s_input_channels = 2;   // stereo; i2s_rx_pin_ext[] left 0 (unset) by the memset
    // ADAT bulk output: disabled; default pin (0 on RP2040 where absent).
    cfg->adat_enabled = 0;
#if PICO_RP2350
    cfg->adat_pin = PICO_ADAT_PIN;
#else
    cfg->adat_pin = 0;
#endif
    cfg->i2s_clock_mode = I2S_CLOCK_MODE_MASTER;   // master (0) is the default
    cfg->i2s_clock_pin_mode = I2S_CLOCK_PIN_MODE_UNIFIED;  // unified (0) is the default
    cfg->i2s_bck_pin_slave  = PICO_I2S_BCK_PIN_SLAVE;
    // ADAT input: disabled, pin unset (0xFF), master clock.
    cfg->adat_input_pin        = 0xFF;
    cfg->adat_input_enabled    = 0;
    cfg->adat_input_clock_mode = ADAT_CLOCK_MODE_MASTER;
    for (int i = 0; i < NUM_PIN_OUTPUTS; i++) {
        cfg->output_pins_r[i] = pin_pwm_partner(cfg->output_pins[i], 0xFF);
        cfg->output_pwm_levels[i] = OUTPUT_PWM_LEVEL_DEFAULT;
    }
}

// Pins are judged by apply(), against everything else that claims one.
void wiring_check(void *rec) {
    WiringRecord *w = rec;
    for (int i = 0; i < NUM_PIN_OUTPUTS; i++) {
        if (w->output_types[i] >= OUTPUT_TYPE_COUNT) w->output_types[i] = OUTPUT_TYPE_SPDIF;
        if (w->output_pwm_levels[i] > OUTPUT_PWM_LEVEL_HIGH) w->output_pwm_levels[i] = OUTPUT_PWM_LEVEL_DEFAULT;
    }
    w->output_block = output_block_valid(w->output_block);
}

void wiring_from_live(WiringRecord *cfg) {
    memset(cfg, 0, sizeof(*cfg));
    for (int i = 0; i < NUM_PIN_OUTPUTS; i++)     cfg->output_pins[i]  = output_pins[i];
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) cfg->output_types[i] = output_setup.types[i];
    cfg->output_block       = output_block_encode(output_setup.on, output_setup.count);
    cfg->i2s_bck_pin        = i2s_bck_pin;
    cfg->i2s_mck_pin        = i2s_mck_pin;
    cfg->i2s_mck_enabled    = i2s_mck_enabled ? 1 : 0;
    cfg->i2s_mck_multiplier = (i2s_mck_multiplier == 256) ? 1 : 0;  // 0=128x, 1=256x
    cfg->spdif_rx_pin       = spdif_rx_pin;
    cfg->input_blocks = input_blocks_encode(spdif_rx_enabled, spdif_rx_count, i2s_input_enabled);
    for (uint8_t i = 0; i < SPDIF_RX_NUM_INPUTS - 1; i++)
        *wiring_spdif_ext_pin(cfg, i) = spdif_rx_pin_ext[i];
    cfg->i2s_rx_pin         = i2s_rx_pin[0];
    cfg->i2s_input_rate_p1  = (uint8_t)(i2s_rate_encode(i2s_input_rate) + 1);
    cfg->i2s_input_channels = i2s_input_channels;
    for (int p = 0; p < 3; p++)
        cfg->i2s_rx_pin_ext[p] = (p + 1 < I2S_RX_MAX_PAIRS) ? i2s_rx_pin[p + 1] : 0;
    // ADAT bulk output (RP2350 only; zeros on RP2040 where the feature is absent).
#if PICO_RP2350
    cfg->adat_enabled = adat_output_config_enabled() ? 1 : 0;
    cfg->adat_pin     = adat_output_pin();
#else
    cfg->adat_enabled = 0;
    cfg->adat_pin     = 0;
#endif
    // I2S clock master/slave mode (both platforms).
    cfg->i2s_clock_mode = i2s_clock_mode;
    // I2S clock-pin mode + slave-pair BCK (both platforms).
    cfg->i2s_clock_pin_mode = i2s_clock_pin_mode;
    cfg->i2s_bck_pin_slave  = i2s_bck_pin_slave;
    // ADAT input (both platforms; RP2040 keeps state for round-trips).
    cfg->adat_input_pin        = adat_input_pin;
    cfg->adat_input_enabled    = adat_input_enabled ? 1 : 0;
    cfg->adat_input_clock_mode = adat_clock_mode;
    for (int i = 0; i < NUM_PIN_OUTPUTS; i++) {
        cfg->output_pins_r[i] = output_pins_r[i];
        cfg->output_pwm_levels[i] = output_pwm_level_eventual((uint8_t)i);
    }
}

uint8_t output_pwm_level_eventual(uint8_t slot) {
    return (pwm_level_change_mask & (1u << slot)) ? pending_pwm_levels[slot] : output_pwm_levels[slot];
}

void output_pwm_levels_restore(const uint8_t levels[]) {
    for (uint8_t i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        uint8_t lv = (levels[i] <= OUTPUT_PWM_LEVEL_HIGH) ? levels[i] : OUTPUT_PWM_LEVEL_DEFAULT;
        uint8_t bit = (uint8_t)(1u << i);
        uint32_t f = save_and_disable_interrupts();
        if (output_types[i] == OUTPUT_TYPE_PWM && output_slot_runs(&output_setup, i) == OUTPUT_TYPE_PWM) {
            // A slot that stays PWM changes level through the main loop (it may resync).
            if (lv != output_pwm_level_eventual(i)) {
                pending_pwm_levels[i] = lv;
                __dmb();
                pwm_level_change_mask |= bit;
            }
        } else {
            // Any other slot starts, or will start, with the stored level.
            output_pwm_levels[i] = lv;
            if (pwm_level_change_mask & bit) pending_pwm_levels[i] = lv;
        }
        restore_interrupts(f);
    }
}

static WiringRecord s_device;             // the device's wiring while the live one is a preset's own
static bool         s_own;
static WiringRecord s_asked, s_result;    // of the last restore, before and after corrections

// `cfg` over what `pc` holds. A field the record leaves unset keeps it.
static void overlay(PinConfig *out, const WiringRecord *cfg) {
    PinConfig pc = *out;
    memcpy(pc.output_pins, cfg->output_pins, NUM_PIN_OUTPUTS);
    memcpy(pc.output_pins_r, cfg->output_pins_r, NUM_PIN_OUTPUTS);
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++)
        pc.outputs.types[i] = (cfg->output_types[i] < OUTPUT_TYPE_COUNT) ? cfg->output_types[i]
                                                                       : OUTPUT_TYPE_SPDIF;
    const uint8_t block = output_block_valid(cfg->output_block);
    pc.outputs.count = block & OUTPUT_BLOCK_COUNT;
    pc.outputs.on = (block & OUTPUT_BLOCK_OFF) ? 0 : 1;
    if (cfg->spdif_rx_pin != 0) pc.spdif_rx_pin[0] = cfg->spdif_rx_pin;
    for (uint8_t i = 0; i < SPDIF_RX_NUM_INPUTS - 1; i++) {
        uint8_t stored = wiring_spdif_ext_pin_get(cfg, i);
        pc.spdif_rx_pin[i + 1] = stored ? stored : spdif_rx_pin_default_for_index((uint8_t)(i + 1));
    }
    pc.spdif_rx_enabled = (cfg->input_blocks & 0x04u) ? 1 : 0;
    pc.spdif_rx_count = input_blocks_count(cfg->input_blocks);
    pc.i2s_rx_enabled = (cfg->input_blocks & 0x08u) ? 1 : 0;
    pc.mck_pin = cfg->i2s_mck_pin;
    pc.mck_enabled = (cfg->i2s_mck_enabled != 0);
    pc.bck_pin[0] = cfg->i2s_bck_pin;
    if (cfg->i2s_bck_pin_slave) pc.bck_pin[1] = cfg->i2s_bck_pin_slave;
    if (cfg->i2s_clock_pin_mode <= 1) pc.clock_pin_mode = cfg->i2s_clock_pin_mode;
    if (cfg->i2s_clock_mode <= 1) pc.clock_mode = cfg->i2s_clock_mode;
    if (cfg->i2s_rx_pin != 0) pc.i2s_rx_pin[0] = cfg->i2s_rx_pin;
#if I2S_RX_MAX_PAIRS > 1
    for (int p = 1; p < I2S_RX_MAX_PAIRS; p++)
        if (cfg->i2s_rx_pin_ext[p - 1] != 0) pc.i2s_rx_pin[p] = cfg->i2s_rx_pin_ext[p - 1];
#endif
    uint8_t ch = cfg->i2s_input_channels;
    if ((ch == 2 || ch == 4 || ch == 6 || ch == 8) && ch / 2 <= I2S_RX_MAX_PAIRS)
        pc.i2s_rx_pairs = (uint8_t)(ch / 2);
#if PICO_RP2350
    pc.adat_tx_pin = cfg->adat_pin ? cfg->adat_pin : PICO_ADAT_PIN;
    pc.adat_tx_enabled = (cfg->adat_enabled != 0);
    pc.adat_rx_pin = cfg->adat_input_pin;
    pc.adat_rx_enabled = (cfg->adat_input_enabled != 0);
#endif
    *out = pc;
}

bool wiring_has_input(const WiringRecord *w, uint8_t source) {
    PinConfig pc;
    pin_config_capture(&pc);
    overlay(&pc, w);
    pc.input_source = source;
    return pin_config_source_ok(&pc);
}

static void overlay_with_input(PinConfig *pc, const WiringRecord *w, uint8_t source) {
    overlay(pc, w);
    pc->input_source = source;
    pin_config_admit_source(pc, source);
}

// `fallback` takes the place of pins that clash. NULL: the live wiring, or the factory's at boot.
static uint8_t apply(const WiringRecord *cfg, const WiringRecord *fallback, DacHwMuteConfig *dac,
                     uint8_t source, uint8_t flags) {
    PinConfig pc, base;
    PinValidateResult res;
    pin_config_capture(&pc);
    if (fallback) {
        PinConfig live = pc;
        base = pc;
        overlay_with_input(&base, fallback, source);
        pin_config_validate(&base, &live, flags, &res);
    }
    overlay_with_input(&pc, cfg, source);
    if (dac) {
        pc.has_dac_mute = 1;
        pc.dac_mute_enabled = dac->enabled != 0;
        pc.dac_mute_pin = dac->pin;
    }
    pin_restore_apply(&pc, fallback ? &base : NULL, flags, &res);
    if (dac) {
        dac->enabled = pc.dac_mute_enabled;
        dac->pin = pc.dac_mute_pin;
    }
    output_pwm_levels_restore(cfg->output_pwm_levels);
    i2s_mck_multiplier = (cfg->i2s_mck_multiplier == 1) ? 256 : 128;

    // I2S input rate (+1 sentinel: 0 = unset, leave live value alone).
    // No rate change is queued here: state_swap_end() in main.c does it after the input restarts.
    if (cfg->i2s_input_rate_p1 != 0) {
        i2s_input_rate = i2s_rate_decode((uint8_t)(cfg->i2s_input_rate_p1 - 1));
    }

    // I2S clock master/slave mode, as validated.  Dormant applies the global directly;
    // live defers entirely to the main-loop handler, which flips the global
    // and rebuilds input + output clocking atomically (pre-setting it here
    // would let intermediate restarts adopt the new role against outputs
    // still holding the old clocking).
    if (active_input_source != INPUT_SOURCE_I2S) {
        i2s_clock_mode = pc.clock_mode;   // dormant/boot apply
        i2s_clock_mode_change_pending = false;
    } else if (pc.clock_mode != i2s_clock_mode || i2s_clock_mode_change_pending) {
        pending_i2s_clock_mode = pc.clock_mode;
        __dmb();
        i2s_clock_mode_change_pending = true;
    }

    // ADAT input clock mode: dormant writes the global, live is left to the main loop as above.
    if (cfg->adat_input_clock_mode <= 1) {
        if (active_input_source == INPUT_SOURCE_ADAT) {
            if (cfg->adat_input_clock_mode != adat_clock_mode || adat_clock_mode_change_pending) {
                pending_adat_clock_mode = cfg->adat_input_clock_mode;
                __dmb();
                adat_clock_mode_change_pending = true;
            }
        } else {
            adat_clock_mode = cfg->adat_input_clock_mode;
            adat_clock_mode_change_pending = false;
        }
    }

    s_asked = *cfg;
    wiring_from_live(&s_result);
    // Accepted as asked, only made later.
    s_result.i2s_clock_mode = pc.clock_mode;
    s_result.adat_input_clock_mode = s_asked.adat_input_clock_mode;
    return pin_config_source_ok(&pc) ? pc.input_source : INPUT_SOURCE_USB;
}

bool wiring_is_own(void) { return s_own; }

void wiring_chosen(WiringRecord *w) {
    // Two bytes hold several settings, each tracked on its own.
    static const uint8_t whole[] = {0xFF}, in_masks[] = {0x03, 0x04, 0x08};
    static const uint8_t out_masks[] = {OUTPUT_BLOCK_COUNT, OUTPUT_BLOCK_OFF};
    wiring_from_live(w);
    uint8_t *live = (uint8_t *)w, *asked = (uint8_t *)&s_asked, *result = (uint8_t *)&s_result;
    for (unsigned i = 0; i < sizeof *w; i++) {
        const uint8_t *masks = whole;
        unsigned n = sizeof whole;
        if (i == offsetof(WiringRecord, input_blocks)) masks = in_masks, n = sizeof in_masks;
        if (i == offsetof(WiringRecord, output_block)) masks = out_masks, n = sizeof out_masks;
        uint8_t edited = 0;          // bits of the settings changed since
        for (unsigned k = 0; k < n; k++)
            if ((live[i] ^ result[i]) & masks[k]) edited |= masks[k];
        asked[i] = (uint8_t)((asked[i] & ~edited) | (live[i] & edited));
        result[i] = live[i];
        live[i] = asked[i];
    }
}

void wiring_device(WiringRecord *w) {
    if (s_own) *w = s_device;
    else       wiring_chosen(w);
}

void wiring_set_device_aside(const WiringRecord *w) { s_device = *w; }

void wiring_make_own(void) {
    if (s_own) return;
    wiring_chosen(&s_device);
    s_own = true;
}

uint8_t wiring_use_device(const WiringRecord *w, DacHwMuteConfig *dac_mute, uint8_t source, uint8_t flags) {
    const WiringRecord cfg = *w;           // can be s_device
    s_own = false;
    return apply(&cfg, NULL, dac_mute, source, flags);
}

uint8_t wiring_use_own(const WiringRecord *w, DacHwMuteConfig *dac_mute, uint8_t source) {
    wiring_make_own();
    return apply(w, &s_device, dac_mute, source, 0);
}

bool wiring_changes_queued(void) {
    return output_type_change_mask || output_block_change_pending || output_pin_change_mask || pwm_level_change_mask ||
           i2s_clock_mode_change_pending || adat_clock_mode_change_pending || input_source_change_pending;
}
