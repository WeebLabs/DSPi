/*
 * vc_page_output.c: OUTPUT page. Command set: vendor_command_overhaul_plan.md section 5.4.
 * Type and pin moves only queue work: the main loop applies them inside the
 * muted pipeline reset that keeps every output slot in phase.
 */

#include "vc_core.h"
#include "vc_pins.h"
#include "config.h"
#include "usb_audio.h"
#include "audio_input.h"
#include "output_latency.h"
#include "pwm_slot_check.h"
#include "pico/audio_pwm_multi.h"   // audio_pwm_rate_params
#include "adat_output.h"
#include "dac_hw_mute.h"
#include "bulk_params.h"
#include "notify.h"
#include "hardware/sync.h"

extern DacHwMuteConfig flash_set_dac_hw_mute_val;

// ---- Type and pins ----

static VcResult output_type_get(VcCtx *c) {
    c->out[0] = output_types[c->addr];
    return VC_OK;
}

// The slot's type as the main loop will run it.
static uint8_t slot_type_eventual(uint8_t slot) {
    return (output_type_change_mask & (1u << slot)) ? pending_output_types[slot] : output_types[slot];
}

static uint8_t slot_level_eventual(uint8_t slot) {
    return (pwm_level_change_mask & (1u << slot)) ? pending_pwm_levels[slot] : output_pwm_levels[slot];
}

// Every slot's type as the main loop will run it.
static void slot_types_eventual(uint8_t *types) {
    for (uint8_t i = 0; i < NUM_SPDIF_INSTANCES; i++)
        types[i] = slot_type_eventual(i);
}

static uint8_t latency_selected(void) {
    return flash_set_output_latency_pending ? flash_set_output_latency_id : output_latency_requested();
}

// A switch to PWM, judged by the main loop's own rule (pwm_slot_check.h) so its
// backstop can only fail for what changes after the SET. No rate split is a state
// refusal; anything else is a pin refusal.
static VcResult pwm_switch_check(uint8_t slot) {
    uint8_t types[NUM_SPDIF_INSTANCES];
    slot_types_eventual(types);
    types[slot] = OUTPUT_TYPE_PWM;
    uint32_t k, top;
    if (!audio_pwm_rate_params(output_rate_hz, &k, &top)) return VC_ERR_STATE;
    return pwm_slot_pins_valid(slot, types, output_pins, output_pins_r, output_rate_hz)
               ? VC_OK : VC_ERR_PIN_IN_USE;
}

// Notified at request time against the eventual type; the main loop applies it.
// A slot that brings the I2S clocks up checks the clock pair first; a PWM slot
// checks its pin pair and is refused while a NOT_PWM latency option is selected.
static VcResult output_type_set(VcCtx *c) {
    uint8_t slot = (uint8_t)c->addr;
    uint8_t new_type = vc_in_u8(c, 0);
    if (new_type >= OUTPUT_TYPE_COUNT) return VC_ERR_VALUE;
    if (new_type == OUTPUT_TYPE_PWM && slot_type_eventual(slot) != OUTPUT_TYPE_PWM) {
        const OutputLatencyOption *o = output_latency_find(latency_selected());
        if (o && (o->flags & OUTPUT_LATENCY_FLAG_NOT_PWM)) return VC_ERR_STATE;
    }
    // Judged against the eventual type, so a revert also replaces a queued switch.
    if (new_type != slot_type_eventual(slot)) {
        if (new_type != output_types[slot]) {
            uint8_t st = pin_start_check_output_type(slot, new_type);
            if (st != PIN_CONFIG_SUCCESS) return vc_from_pin_status(st);
        }
        if (new_type == OUTPUT_TYPE_PWM) {
            VcResult r = pwm_switch_check(slot);
            if (r != VC_OK) return r;
        }
        pending_output_types[slot] = new_type;
        __dmb();
        output_type_change_mask |= (uint8_t)(1u << slot);
    }
    notify_param_write((uint16_t)(offsetof(WireBulkParams, i2s_config.output_types) + slot),
                       1, &new_type);
    return VC_OK;
}

static VcResult output_pin_get(VcCtx *c) {
    c->out[0] = output_pins[c->addr];
    return VC_OK;
}

// A PWM slot (live or queued) judges its pair as one PWM_OUT unit, else the data pin alone.
static uint8_t slot_pins_check(uint8_t slot, uint8_t pin_l, uint8_t pin_r) {
    if (output_types[slot] == OUTPUT_TYPE_PWM || slot_type_eventual(slot) == OUTPUT_TYPE_PWM)
        return pin_check_set(PIN_FN_PWM_OUT, slot, pin_l, pin_r);
    (void)pin_r;   // a stored right pin blocks nothing while the slot is not PWM
    return pin_check_set(PIN_FN_OUTPUT, slot, pin_l, 0xFF);
}

// RAM-only; process_pin_changes() restarts the slot in phase with the others. A right
// pin alone restarts nothing unless the slot runs PWM now (a queued switch takes it).
static void slot_pins_commit(uint8_t slot, uint8_t pin_l, uint8_t pin_r) {
    bool moved = pin_l != output_pins[slot] ||
                 (pin_r != output_pins_r[slot] && output_types[slot] == OUTPUT_TYPE_PWM);
    output_pins[slot] = pin_l;
    output_pins_r[slot] = pin_r;
    if (moved) output_pin_change_mask |= (uint8_t)(1u << slot);
}

// The right pin follows the left one when the pair would otherwise break.
static VcResult output_pin_set(VcCtx *c) {
    uint8_t out_idx = (uint8_t)c->addr;
    uint8_t new_pin = vc_in_u8(c, 0);
    if (new_pin == PIN_RESET_TO_DEFAULT) new_pin = default_output_pins[out_idx];
    uint8_t new_r = pin_pwm_partner(new_pin, output_pins_r[out_idx]);
    uint8_t old_r = output_pins_r[out_idx];
    if (new_pin != output_pins[out_idx] || new_r != old_r) {
        uint8_t status = slot_pins_check(out_idx, new_pin, new_r);
        if (status != PIN_CONFIG_SUCCESS) return vc_from_pin_status(status);
        slot_pins_commit(out_idx, new_pin, new_r);
    }
    notify_param_write((uint16_t)(offsetof(WireBulkParams, pins.pins) + out_idx),
                       1, &output_pins[out_idx]);
    if (output_pins_r[out_idx] != old_r)
        notify_param_write((uint16_t)(offsetof(WireBulkParams, pins.pins_r) + out_idx),
                           1, &output_pins_r[out_idx]);
    return VC_OK;
}

static VcResult output_pin_r_get(VcCtx *c) {
    c->out[0] = output_pins_r[c->addr];
    return VC_OK;
}

// Must form a PWM pair with the slot's left pin, whatever the slot's type. 0xFF resets
// it to the left pin's partner.
static VcResult output_pin_r_set(VcCtx *c) {
    uint8_t slot = (uint8_t)c->addr;
    uint8_t new_r = vc_in_u8(c, 0);
    bool reset = new_r == PIN_RESET_TO_DEFAULT;
    if (reset) new_r = pin_pwm_partner(output_pins[slot], 0xFF);
    if (new_r != output_pins_r[slot]) {
        // A reset on a slot not on PWM stores the partner unchecked, as a left-pin SET does.
        bool pwm = output_types[slot] == OUTPUT_TYPE_PWM || slot_type_eventual(slot) == OUTPUT_TYPE_PWM;
        if (!reset || pwm) {
            uint8_t status = pin_check_set(PIN_FN_PWM_OUT, slot, output_pins[slot], new_r);
            if (status != PIN_CONFIG_SUCCESS) return vc_from_pin_status(status);
        }
        slot_pins_commit(slot, output_pins[slot], new_r);
    }
    notify_param_write((uint16_t)(offsetof(WireBulkParams, pins.pins_r) + slot),
                       1, &output_pins_r[slot]);
    return VC_OK;
}

static VcResult output_pwm_pin_avail_get(VcCtx *c) {
    PinAvail a;
    pin_avail(PIN_FN_PWM_OUT, (uint8_t)c->addr, &a);
    c->out_len = pin_avail_serialize(&a, pin_generation_sync(false), c->out, c->out_cap, false);
    return VC_OK;
}

// A queued level reads back at once, like the latency request.
static VcResult output_pwm_level_get(VcCtx *c) {
    c->out[0] = slot_level_eventual((uint8_t)c->addr);
    return VC_OK;
}

// Stored for every slot type; the main loop applies it. An unchanged level queues
// nothing (a queued change fades the slot).
static VcResult output_pwm_level_set(VcCtx *c) {
    uint8_t slot = (uint8_t)c->addr;
    uint8_t level = vc_in_u8(c, 0);
    if (level > OUTPUT_PWM_LEVEL_HIGH) return VC_ERR_VALUE;
    uint8_t cur = slot_level_eventual(slot);
    if (level == cur) {
        notify_param_write((uint16_t)(offsetof(WireBulkParams, pins.pwm_levels) + slot), 1, &level);
        return VC_OK;
    }
    uint32_t f = save_and_disable_interrupts();
    pending_pwm_levels[slot] = level;
    __dmb();
    pwm_level_change_mask |= (uint8_t)(1u << slot);
    restore_interrupts(f);
    notify_param_write((uint16_t)(offsetof(WireBulkParams, pins.pwm_levels) + slot), 1, &level);
    return VC_OK;
}

static VcResult output_pin_avail_get(VcCtx *c) {
    PinAvail a;
    pin_avail(PIN_FN_OUTPUT, (uint8_t)c->addr, &a);
    c->out_len = pin_avail_serialize(&a, pin_generation_sync(false), c->out, c->out_cap, false);
    return VC_OK;
}

// ---- Latency ----

_Static_assert(sizeof(OutputLatencyStatus) == 12, "OUTPUT.LATENCY_STATUS is 12 bytes");
_Static_assert(sizeof(OutputLatencyOptionWire) == 8, "OUTPUT.LATENCY_OPTIONS entries are 8 bytes");

static inline uint16_t frames_to_us(uint32_t frames, uint32_t fs) {
    return (uint16_t)(((uint64_t)frames * 1000000u + fs / 2u) / fs);
}

// A queued request reads back at once, so SET then GET round-trips before the main loop runs.
static VcResult output_latency_get_h(VcCtx *c) {
    c->out[0] = flash_set_output_latency_pending ? flash_set_output_latency_id
                                                 : output_latency_requested();
    return VC_OK;
}

// The main loop owns the flash write and the output restart. Re-sending the stored option is a no-op.
static VcResult output_latency_set_h(VcCtx *c) {
    uint8_t id = vc_in_u8(c, 0);
    if (!output_latency_find(id)) return VC_ERR_VALUE;
    if (output_latency_pwm_blocked(id)) return VC_ERR_STATE;
    if (id == output_latency_requested() && !flash_set_output_latency_pending) return VC_OK;
    flash_set_output_latency_id = id;
    __dmb();
    flash_set_output_latency_pending = true;
    return VC_OK;
}

static VcResult output_latency_status_get(VcCtx *c) {
    uint32_t fs = audio_state.freq ? audio_state.freq : 48000u;
    OutputLatencyStatus st = {0};
    st.requested_id  = output_latency_requested();
    st.effective_id  = output_latency_effective();
    st.effective_us  = frames_to_us(output_ring_target_frames, fs);
    st.target_frames = (uint16_t)output_ring_target_frames;
    st.batch_frames  = (uint16_t)input_batch_frames;
    st.pending       = flash_set_output_latency_pending ? 1 : 0;
    st.option_count  = output_latency_option_count;
    memcpy(c->out, &st, sizeof(st));
    return VC_OK;
}

static VcResult output_latency_options_get(VcCtx *c) {
    uint32_t fs = audio_state.freq ? audio_state.freq : 48000u;
    uint16_t n = 0;
    for (uint8_t i = 0; i < output_latency_option_count; i++) {
        if (n + sizeof(OutputLatencyOptionWire) > c->out_cap) break;
        const OutputLatencyOption *o = &output_latency_options[i];
        const OutputLatencyOption *run = output_latency_resolve(o->id, active_input_source);
        OutputLatencyOptionWire e = {
            .id = o->id,
            .flags = (uint8_t)(o->flags | (run == o ? OUTPUT_LATENCY_WIRE_AVAILABLE : 0)),
            .latency_us = o->latency_us,
            .batch_us = o->batch_us,
            .effective_us = frames_to_us(output_latency_target_frames(run, fs), fs),
        };
        memcpy(c->out + n, &e, sizeof(e));
        n += sizeof(e);
    }
    c->out_len = n;
    return VC_OK;
}

// ---- ADAT TX ----

#if PICO_RP2350
_Static_assert(sizeof(AdatStatus) == 8, "OUTPUT.ADAT_TX_STATUS is 8 bytes");

static VcResult output_adat_tx_enable_get(VcCtx *c) {
    c->out[0] = adat_output_config_enabled() ? 1 : 0;
    return VC_OK;
}

static VcResult output_adat_tx_enable_set(VcCtx *c) {
    uint8_t value = vc_in_u8(c, 0);
    if (value > 1) return VC_ERR_VALUE;
    if (value == (adat_output_config_enabled() ? 1 : 0)) {
        // Unchanged; the notify below still runs.
    } else if (value) {
        uint8_t st = pin_start_check(PIN_FN_ADAT_TX, 0);
        if (st != PIN_CONFIG_SUCCESS) return vc_from_pin_status(st);
        adat_output_set_config(true, adat_output_pin());
    } else {
        adat_output_set_config(false, adat_output_pin());
    }
    uint8_t v = adat_output_config_enabled() ? 1 : 0;
    notify_param_write(offsetof(WireBulkParams, adat_config.enabled), 1, &v);
    return VC_OK;
}

static VcResult output_adat_tx_pin_get(VcCtx *c) {
    c->out[0] = adat_output_pin();
    return VC_OK;
}

// A re-route is allowed while enabled; the deferred apply moves the stream under mute.
// A disabled output stores its pin; enable checks it.
static VcResult output_adat_tx_pin_set(VcCtx *c) {
    uint8_t pin = vc_in_u8(c, 0);
    if (pin == PIN_RESET_TO_DEFAULT) pin = PICO_ADAT_PIN;
    uint8_t st = pin_check_set(PIN_FN_ADAT_TX, 0, pin, 0xFF);
    if (st != PIN_CONFIG_SUCCESS) return vc_from_pin_status(st);
    if (pin != adat_output_pin()) adat_output_set_config(adat_output_config_enabled(), pin);
    uint8_t p = adat_output_pin();
    notify_param_write(offsetof(WireBulkParams, adat_config.pin), 1, &p);
    return VC_OK;
}

static VcResult output_adat_tx_pin_avail_get(VcCtx *c) {
    PinAvail a;
    pin_avail(PIN_FN_ADAT_TX, 0, &a);
    c->out_len = pin_avail_serialize(&a, pin_generation_sync(false), c->out, c->out_cap, false);
    return VC_OK;
}

static VcResult output_adat_tx_status_get(VcCtx *c) {
    AdatStatus s;
    adat_output_get_status(&s);
    memcpy(c->out, &s, sizeof(s));
    return VC_OK;
}
#endif

// ---- DAC hardware mute ----

static VcResult output_dac_mute_config_get(VcCtx *c) {
    DacHwMuteConfig hw;
    dac_hw_mute_get_config(&hw);
    memcpy(c->out, &hw, sizeof(hw));
    return VC_OK;
}

// Scalar fields and pin validity the deferred dac_hw_mute_set_config() would refuse
// are refused here. Ownership still resolves on the main loop; read back to confirm.
static VcResult output_dac_mute_config_set(VcCtx *c) {
    DacHwMuteConfig cfg;
    memcpy(&cfg, c->in, sizeof(cfg));
    if (!dac_hw_mute_scalars_valid(&cfg)) return VC_ERR_VALUE;
    if (cfg.pin != DAC_HW_MUTE_PIN_NONE) {
        PinRequest rq = { PIN_FN_DAC_MUTE, 0, { cfg.pin, 0xFF } };
        if (pin_check(pin_state_live(), &rq, PIN_CHECK_STORE) != PIN_CONFIG_SUCCESS)
            return VC_ERR_PIN_INVALID;
    }
    memcpy((void *)&flash_set_dac_hw_mute_val, &cfg, sizeof(cfg));
    __dmb();
    flash_set_dac_hw_mute_pending = true;
    return VC_OK;
}

static VcResult output_dac_mute_pin_avail_get(VcCtx *c) {
    PinAvail a;
    pin_avail(PIN_FN_DAC_MUTE, 0, &a);
    c->out_len = pin_avail_serialize(&a, pin_generation_sync(false), c->out, c->out_cap, false);
    return VC_OK;
}

// The pulse busy-waits, so it runs from the main loop after the reply.
static VcResult output_dac_mute_test_set(VcCtx *c) {
    (void)c;
    DacHwMuteConfig hw;
    dac_hw_mute_get_config(&hw);
    if (hw.enabled == 0) return VC_ERR_STATE;
    dac_hw_mute_test_pending = true;
    __dmb();
    return VC_OK;
}

#define VC_PAGE_DEF "pages/output.def"
#include "vc_page_table.inc"
