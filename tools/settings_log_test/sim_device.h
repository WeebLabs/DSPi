/*
 * sim_device.h: the live device state behind settings_records.c, wiring_record.c and
 * save_policy.c. Include after sim_flash.h, once per test. SIM_REAL_PRESETS: the test links the
 * preset store and the sound records (sim_sound.h); otherwise presets are answered from here.
 */
#pragma once
#include <math.h>
#include "ac3_config.h"
#include "audio_input.h"
#include "audio_pipeline.h"
#include "control_surfaces.h"
#include "control_surfaces_display.h"
#include "cs_automation.h"
#include "i2c_control.h"
#include "lg_sound_sync.h"
#include "limiter.h"
#include "notify.h"
#include "output_latency.h"
#include "preset_import.h"
#include "preset_store.h"
#include "save_policy.h"
#include "settings_records.h"
#include "status_led.h"
#include "uart_control.h"
#include "usb_audio.h"
#include "vc_pins.h"

TransientRegion transient_region;
static bool g_stage_held = true;
bool flash_stage_held(void) { return g_stage_held; }
bool transient_region_flash_holds(void) { return g_stage_held; }
static int g_stall_depth;
void output_rings_stall_begin(void) { g_stall_depth++; }
void output_rings_stall_end(void) { sim_check(g_stall_depth-- > 0, "stall end without begin"); }

volatile float master_volume_db;
volatile AudioState audio_state;
LimiterOutputConfig limiter_config[NUM_OUTPUT_CHANNELS];
volatile bool limiter_update_pending;

// Who makes the changes, and what the hosts were told.
static ParamSource g_source;
static uint16_t g_sent_flags;
ParamSource notify_get_source(void) { return g_source; }
void notify_param_write(uint16_t o, uint16_t n, const void *v) { (void)o, (void)n, (void)v; }
void notify_push_save_state(uint16_t f, uint8_t s, uint8_t r) { (void)s, (void)r; g_sent_flags = f; }
void notify_push_bulk_invalidated(ParamSource s) { (void)s; }
#include "limiter.inc"

static uint32_t g_now_us;
static bool g_audible, g_usb_sleeps, g_watchdog_reset;
uint32_t time_us_32(void) { return g_now_us; }
bool pipeline_take_output_audible(void) { return g_audible; }
bool tud_suspended(void) { return g_usb_sleeps; }
bool watchdog_enable_caused_reboot(void) { return g_watchdog_reset; }

// Accepted changes the main loop has not applied yet.
volatile uint8_t output_type_change_mask, output_pin_change_mask, pending_output_types[NUM_SPDIF_INSTANCES];
volatile bool output_block_change_pending;
volatile uint8_t pending_output_count, pending_output_on;
volatile bool bulk_params_pending;
volatile bool ctrl_set_uart_pending, ctrl_set_i2c_pending;
bool dac_hw_mute_set_pending;
static bool g_cs_queued;
bool cs_requests_queued(void) { return g_cs_queued; }
bool control_surfaces_busy(void) { return false; }

static uint8_t g_latency, g_led;
static CsFlashConfig g_cs;
static char g_cs_names[CS_MAX_BINDINGS][CS_NAME_LEN];
static CsIrConfig g_cs_ir;
static CsMacroConfig g_cs_macros;
static CsDisplayFlash g_cs_display;
static CsAutoConfig g_cs_auto;
static bool g_lg, g_armed = true, g_armed_configured = true;
void output_latency_queue(uint8_t id) { g_latency = id; }
bool output_latency_change_pending(void) { return false; }
void lg_sound_sync_set_enabled(bool on) { g_lg = on; }
bool lg_sound_sync_get_enabled(void) { return g_lg; }
void status_led_set(uint8_t mode) { g_led = mode; }
bool cs_auto_arm_temporary(void) { return g_armed != g_armed_configured; }
void cs_auto_arm_keep(void) { g_armed_configured = g_armed; }
void cs_auto_arm_undo(void) { g_armed = g_armed_configured; }

WireBulkParams *notify_image(void) { static WireBulkParams image; return &image; }
#ifndef SIM_REAL_PRESETS
// What the startup preset of an old device held.
static WireBulkParams g_old_slot;
static bool g_old_slot_ok;
static uint8_t g_old_slot_asked;
static bool g_replaces_state;
bool preset_request_replaces_state(void) { return g_replaces_state; }
const void *preset_area(uint8_t area) { return g_flash + SLOT_SECTOR_OFFSET(area); }
bool preset_old_valid(const void *area, uint8_t slot) { (void)area; g_old_slot_asked |= (uint8_t)(1u << (slot & 7)); return g_old_slot_ok; }
void preset_old_read(const void *area, WireBulkParams *out) { (void)area; *out = g_old_slot; }
void preset_old_wiring(const void *area, WiringRecord *w) { (void)area; *w = g_old_slot.wiring.record; }
#endif
uint8_t output_latency_requested(void) { return g_latency; }
const OutputLatencyOption *output_latency_find(uint8_t id) {
    static const OutputLatencyOption any;
    return id >= 1 && id <= 7 ? &any : NULL;
}
uint8_t status_led_mode(void) { return g_led; }
const CsFlashConfig *control_surfaces_config(void) { return &g_cs; }
const char (*control_surfaces_names(void))[CS_NAME_LEN] { return (const char (*)[CS_NAME_LEN])g_cs_names; }
const CsIrConfig *control_surfaces_ir_config(void) { return &g_cs_ir; }
const CsMacroConfig *control_surfaces_macro_config(void) { return &g_cs_macros; }
const CsDisplayFlash *control_surfaces_display_flash(void) { return &g_cs_display; }
void cs_auto_to_store(CsAutoConfig *o) { *o = g_cs_auto; }
bool dac_hw_mute_scalars_valid(const DacHwMuteConfig *c) {
    return !c->enabled || (c->active_low <= 1 && c->hold_ms >= DAC_HW_MUTE_HOLD_MS_MIN &&
                           c->hold_ms <= DAC_HW_MUTE_HOLD_MS_MAX && c->release_ms <= DAC_HW_MUTE_RELEASE_MS_MAX);
}

// Wiring globals.
volatile uint8_t active_input_source, pending_input_source, pending_i2s_clock_mode, pending_adat_clock_mode;
volatile uint8_t pwm_level_change_mask, pending_pwm_levels[NUM_SPDIF_INSTANCES];
volatile bool input_source_change_pending, i2s_clock_mode_change_pending, adat_clock_mode_change_pending;
uint8_t output_pins[NUM_PIN_OUTPUTS], output_pins_r[NUM_PIN_OUTPUTS];
OutputSetup output_setup = {.count = NUM_SPDIF_INSTANCES, .on = 1};
uint8_t output_types[NUM_SPDIF_INSTANCES], output_pwm_levels[NUM_SPDIF_INSTANCES];   // no slot ever runs PWM here
uint8_t spdif_rx_pin, spdif_rx_pin_ext[SPDIF_RX_NUM_INPUTS - 1], spdif_rx_enabled, spdif_rx_count = 1;
uint8_t i2s_input_enabled, i2s_rx_pin[I2S_RX_MAX_PAIRS], i2s_input_channels, i2s_clock_mode;
uint8_t i2s_clock_pin_mode, i2s_bck_pin_slave, i2s_bck_pin, i2s_mck_pin;
uint8_t adat_input_enabled, adat_input_pin, adat_clock_mode;
uint32_t i2s_input_rate = 48000;
bool i2s_mck_enabled;
uint16_t i2s_mck_multiplier = 128;
static uint8_t g_adat_tx_on, g_adat_tx_pin;
bool adat_output_config_enabled(void) { return g_adat_tx_on != 0; }
uint8_t adat_output_pin(void) { return g_adat_tx_pin; }
uint8_t pin_pwm_partner(uint8_t l, uint8_t r) { (void)r; return (uint8_t)(l ^ 1u); }
bool adat_output_set_config(bool on, uint8_t pin) { g_adat_tx_on = on; g_adat_tx_pin = pin; return true; }

// Pin arbitration has its own code and tests. Here one pin can be taken by something else, and an
// output on it falls back as the real one does.
static uint8_t g_taken_pin = 0xFF;
void pin_config_capture(PinConfig *c) {
    *c = (PinConfig){.input_source = active_input_source, .bck_pin = {i2s_bck_pin, i2s_bck_pin_slave},
                     .clock_pin_mode = i2s_clock_pin_mode, .clock_mode = i2s_clock_mode, .mck_enabled = i2s_mck_enabled,
                     .mck_pin = i2s_mck_pin, .spdif_rx_enabled = spdif_rx_enabled, .spdif_rx_count = spdif_rx_count,
                     .i2s_rx_enabled = i2s_input_enabled, .i2s_rx_pairs = i2s_input_channels / 2,
                     .adat_tx_enabled = g_adat_tx_on, .adat_tx_pin = g_adat_tx_pin,
                     .adat_rx_enabled = adat_input_enabled, .adat_rx_pin = adat_input_pin};
    memcpy(c->output_pins, output_pins, sizeof c->output_pins);
    memcpy(c->output_pins_r, output_pins_r, sizeof c->output_pins_r);
    c->outputs = output_setup;
    c->spdif_rx_pin[0] = spdif_rx_pin;
    memcpy(c->spdif_rx_pin + 1, spdif_rx_pin_ext, sizeof spdif_rx_pin_ext);
    memcpy(c->i2s_rx_pin, i2s_rx_pin, sizeof c->i2s_rx_pin);
}
void pin_config_admit_source(PinConfig *c, uint8_t s) {
    if (s == INPUT_SOURCE_I2S) c->i2s_rx_enabled = 1;
    if (s == INPUT_SOURCE_SPDIF) c->spdif_rx_enabled = 1;
}
bool pin_config_source_ok(const PinConfig *c) {
    return c->input_source == INPUT_SOURCE_I2S ? c->i2s_rx_enabled
         : c->input_source == INPUT_SOURCE_SPDIF ? c->spdif_rx_enabled : true;
}
void pin_config_validate(PinConfig *c, const PinConfig *base, uint8_t f, PinValidateResult *r) {
    (void)f;
    *r = (PinValidateResult){0};
    for (int i = 0; i < NUM_PIN_OUTPUTS; i++) if (c->output_pins[i] == g_taken_pin) c->output_pins[i] = base->output_pins[i];
}
void pin_restore_apply(PinConfig *c, const PinConfig *fallback, uint8_t f, PinValidateResult *r) {
    PinConfig live;
    pin_config_capture(&live);
    pin_config_validate(c, fallback ? fallback : &live, f, r);
    memcpy(output_pins, c->output_pins, sizeof c->output_pins);
    memcpy(output_pins_r, c->output_pins_r, sizeof c->output_pins_r);
    output_setup = c->outputs;
    spdif_rx_pin = c->spdif_rx_pin[0];
    memcpy(spdif_rx_pin_ext, c->spdif_rx_pin + 1, sizeof spdif_rx_pin_ext);
    memcpy(i2s_rx_pin, c->i2s_rx_pin, sizeof c->i2s_rx_pin);
    spdif_rx_enabled = c->spdif_rx_enabled, spdif_rx_count = c->spdif_rx_count;
    i2s_input_enabled = c->i2s_rx_enabled, i2s_input_channels = (uint8_t)(c->i2s_rx_pairs * 2);
    i2s_bck_pin = c->bck_pin[0], i2s_bck_pin_slave = c->bck_pin[1], i2s_clock_pin_mode = c->clock_pin_mode;
    i2s_mck_pin = c->mck_pin, i2s_mck_enabled = c->mck_enabled;
    if (PICO_RP2350) {
        g_adat_tx_on = c->adat_tx_enabled, g_adat_tx_pin = c->adat_tx_pin;
        adat_input_enabled = c->adat_rx_enabled, adat_input_pin = c->adat_rx_pin;
    }
}
