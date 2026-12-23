/*
 * vc_page_output.c: OUTPUT page. Command set: vendor_command_overhaul_plan.md section 5.4.
 * Type, slot count, switch and pin changes only queue work: the main loop applies them inside the
 * muted pipeline reset that keeps every output slot in phase.
 */

#include "vc_core.h"
#include "vc_pins.h"
#include "config.h"
#include "usb_audio.h"
#include "audio_input.h"
#include "output_latency.h"
#include "save_policy.h"
#include "settings_records.h"
#include "pwm_slot_check.h"
#include "pico/audio_pwm_multi.h"   // audio_pwm_rate_params
#include "adat_output.h"
#include "dac_hw_mute.h"
#include "bulk_params.h"
#include "wiring_record.h"
#include "notify.h"
#include "hardware/sync.h"

// ---- Type and pins ----

// Always the type the user chose, also for a slot not in use.
static VcResult output_type_get(VcCtx *c) {
    c->out[0] = output_setup.types[c->addr];
    return VC_OK;
}

// In use now, or once the queued changes are made. Any other slot only stores its settings.
static bool slot_used(uint8_t slot) {
    const OutputSetup eventual = output_setup_eventual();
    return output_slot_used(&output_setup, slot) || output_slot_used(&eventual, slot);
}

// PWM chosen now, or once the queued changes are made.
static bool slot_chose_pwm(uint8_t slot) {
    return output_setup.types[slot] == OUTPUT_TYPE_PWM || output_setup_eventual().types[slot] == OUTPUT_TYPE_PWM;
}

static uint8_t slot_level_eventual(uint8_t slot) {
    return (pwm_level_change_mask & (1u << slot)) ? pending_pwm_levels[slot] : output_pwm_levels[slot];
}

// True while no slot may start PWM: a NOT_PWM latency option, or a rate with no exact split.
static bool pwm_barred(void) {
    const OutputLatencyOption *o = output_latency_find(output_latency_selected());
    uint32_t k, top;
    return (o && (o->flags & OUTPUT_LATENCY_FLAG_NOT_PWM)) || !audio_pwm_rate_params(output_rate_hz, &k, &top);
}

// `slot` starts to run PWM under `after`, judged by the main loop's own rule (pwm_slot_check.h)
// so its backstop can only fail for what changes after the SET.
static VcResult pwm_start_check(const OutputSetup *after, uint8_t slot) {
    uint8_t types[NUM_SPDIF_INSTANCES];
    for (uint8_t i = 0; i < NUM_SPDIF_INSTANCES; i++) types[i] = output_slot_runs(after, i);
    return pwm_slot_pins_valid(slot, types, output_pins, output_pins_r, output_rate_hz)
               ? VC_OK : VC_ERR_PIN_IN_USE;
}

// Judged against the setup the change would produce. A slot that brings the I2S clocks up
// checks the clock pair too.
static VcResult output_type_check(uint8_t slot, uint8_t new_type) {
    OutputSetup after = output_setup_eventual();
    if (!output_slot_used(&after, slot)) return VC_OK;   // judged when it starts
    after.types[slot] = new_type;
    if (new_type == OUTPUT_TYPE_PWM && pwm_barred()) return VC_ERR_STATE;
    // The live type needs no check: it holds its pins until the main loop has switched.
    if (!output_slot_used(&output_setup, slot) || new_type != output_setup.types[slot]) {
        uint8_t st = pin_start_check_output_type(slot, new_type);
        if (st != PIN_CONFIG_SUCCESS) return vc_from_pin_status(st);
    }
    return new_type == OUTPUT_TYPE_PWM ? pwm_start_check(&after, slot) : VC_OK;
}

// Notified at request time against the eventual type; the main loop applies it.
static VcResult output_type_set(VcCtx *c) {
    uint8_t slot = (uint8_t)c->addr;
    uint8_t new_type = vc_in_u8(c, 0);
    if (new_type >= OUTPUT_TYPE_COUNT) return VC_ERR_VALUE;
    const OutputSetup eventual = output_setup_eventual();
    // Judged against the eventual type, so a revert also replaces a queued switch.
    if (new_type != eventual.types[slot]) {
        VcResult r = output_type_check(slot, new_type);
        if (r != VC_OK) return r;
        // A queued bit also waits for the main loop, or it would overwrite the value stored here.
        if (slot_used(slot) || (output_type_change_mask & (1u << slot))) {
            pending_output_types[slot] = new_type;
            __dmb();
            output_type_change_mask |= (uint8_t)(1u << slot);
        } else {
            uint8_t old_types[NUM_SPDIF_INSTANCES];
            memcpy(old_types, output_setup.types, NUM_SPDIF_INSTANCES);
            output_setup.types[slot] = new_type;
            output_default_names_follow(old_types, output_setup.types);
        }
    }
    notify_param_write((uint16_t)(offsetof(WireBulkParams, wiring.record.output_types) + slot),
                       1, &new_type);
    return VC_OK;
}

// ---- Slots in use ----

// All or nothing: every slot the change starts must be able to run, or nothing changes.
static VcResult output_block_check(const OutputSetup *before, const OutputSetup *after) {
    uint8_t st = pin_start_check_output_block(after->on, after->count);
    if (st != PIN_CONFIG_SUCCESS) return vc_from_pin_status(st);
    for (uint8_t i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (output_slot_runs(after, i) != OUTPUT_TYPE_PWM || output_slot_used(before, i)) continue;
        if (output_types[i] == OUTPUT_TYPE_PWM) continue;   // a queued stop is taken back
        if (pwm_barred()) return VC_ERR_STATE;
        VcResult r = pwm_start_check(after, i);
        if (r != VC_OK) return r;
    }
    return VC_OK;
}

static VcResult output_block_set(uint8_t on, uint8_t count) {
    const OutputSetup before = output_setup_eventual();
    OutputSetup after = before;
    after.on = on;
    after.count = count;
    if (on == before.on && count == before.count) return VC_OK;
    VcResult r = output_block_check(&before, &after);
    if (r != VC_OK) return r;
    if (on || output_setup.on || output_block_change_pending) {
        pending_output_on = on;
        pending_output_count = count;
        __dmb();
        output_block_change_pending = true;
    } else {
        output_setup.count = count;   // switched off: nothing runs that could change
    }
    uint8_t v = output_block_encode(on, count);
    notify_param_write(offsetof(WireBulkParams, wiring.record.output_block), 1, &v);
    return VC_OK;
}

static VcResult output_slot_count_get(VcCtx *c) {
    c->out[0] = output_setup.count;
    return VC_OK;
}

static VcResult output_slot_count_set(VcCtx *c) {
    uint8_t v = vc_in_u8(c, 0);
    if (v < 1 || v > NUM_SPDIF_INSTANCES) return VC_ERR_VALUE;
    return output_block_set(output_setup_eventual().on, v);
}

#if PICO_RP2350
static VcResult output_enable_get(VcCtx *c) {
    c->out[0] = output_setup.on;
    return VC_OK;
}

static VcResult output_enable_set(VcCtx *c) {
    uint8_t v = vc_in_u8(c, 0);
    if (v > 1) return VC_ERR_VALUE;
    return output_block_set(v, output_setup_eventual().count);
}
#endif

// ---- Pins and PWM level ----

static VcResult output_pin_get(VcCtx *c) {
    c->out[0] = output_pins[c->addr];
    return VC_OK;
}

// A PWM slot (now or queued) judges its pair as one PWM_OUT unit, else the data pin alone.
// A slot not in use is judged on validity only (pin_check_set()).
static uint8_t slot_pins_check(uint8_t slot, uint8_t pin_l, uint8_t pin_r) {
    if (slot_chose_pwm(slot))
        return pin_check_set(PIN_FN_PWM_OUT, slot, pin_l, pin_r);
    (void)pin_r;   // a stored right pin blocks nothing while the slot is not PWM
    return pin_check_set(PIN_FN_OUTPUT, slot, pin_l, 0xFF);
}

// RAM-only; process_pin_changes() restarts the slot in phase with the others. A right
// pin alone restarts nothing unless the slot runs PWM now (a queued switch takes it). A slot
// not in use takes its pins when it starts.
static void slot_pins_commit(uint8_t slot, uint8_t pin_l, uint8_t pin_r) {
    bool moved = pin_l != output_pins[slot] ||
                 (pin_r != output_pins_r[slot] && output_types[slot] == OUTPUT_TYPE_PWM);
    output_pins[slot] = pin_l;
    output_pins_r[slot] = pin_r;
    if (moved && slot_used(slot)) output_pin_change_mask |= (uint8_t)(1u << slot);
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
    notify_param_write((uint16_t)(offsetof(WireBulkParams, wiring.record.output_pins) + out_idx),
                       1, &output_pins[out_idx]);
    if (output_pins_r[out_idx] != old_r)
        notify_param_write((uint16_t)(offsetof(WireBulkParams, wiring.record.output_pins_r) + out_idx),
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
        if (!reset || slot_chose_pwm(slot)) {
            uint8_t status = pin_check_set(PIN_FN_PWM_OUT, slot, output_pins[slot], new_r);
            if (status != PIN_CONFIG_SUCCESS) return vc_from_pin_status(status);
        }
        slot_pins_commit(slot, output_pins[slot], new_r);
    }
    notify_param_write((uint16_t)(offsetof(WireBulkParams, wiring.record.output_pins_r) + slot),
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
        notify_param_write((uint16_t)(offsetof(WireBulkParams, wiring.record.output_pwm_levels) + slot), 1, &level);
        return VC_OK;
    }
    uint32_t f = save_and_disable_interrupts();
    pending_pwm_levels[slot] = level;
    __dmb();
    pwm_level_change_mask |= (uint8_t)(1u << slot);
    restore_interrupts(f);
    notify_param_write((uint16_t)(offsetof(WireBulkParams, wiring.record.output_pwm_levels) + slot), 1, &level);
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
    c->out[0] = output_latency_selected();
    return VC_OK;
}

static VcResult output_latency_set_h(VcCtx *c) {
    uint8_t id = vc_in_u8(c, 0);
    if (!output_latency_find(id)) return VC_ERR_VALUE;
    if (output_latency_pwm_blocked(id)) return VC_ERR_STATE;
    output_latency_queue(id);
    save_policy_applied(REC_OUTPUT_LATENCY);   // the option in use may have been temporary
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
    st.pending       = output_latency_change_pending() ? 1 : 0;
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
    notify_param_write(offsetof(WireBulkParams, wiring.record.adat_enabled), 1, &v);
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
    notify_param_write(offsetof(WireBulkParams, wiring.record.adat_pin), 1, &p);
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
    dac_hw_mute_set_val = cfg;
    dac_hw_mute_set_pending = true;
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
