/*
 * DSPi Main - USB Audio Device
 * USB Audio with DSP processing and S/PDIF output
 */

#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/unique_id.h"
#include "hardware/watchdog.h"
#include "hardware/vreg.h"
#include "hardware/structs/bus_ctrl.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/timer.h"

// Local headers
#include "config.h"
#include "audio_input.h"
#include "audio_pipeline.h"
#include "output_latency.h"
#include "input_source_names.h"
#include "status_led.h"
#include "loop_prof.h"   // DSPI_LOOP_PROF section marks (empty otherwise)
#include "bg_job.h"
#include "spdif_input.h"
#if DSPI_AC3_BENCH
#include "ac3_bench.h"
#endif
#include "soft_vcxo.h"
#include "clock_diag.h"
#include "i2s_input.h"
#include "spdif_rx.h"
#include "lg_sound_sync.h"
#include "vc_pins.h"
#include "dac_hw_mute.h"
#include "dsp_pipeline.h"
#include "crossover.h"
#include "channel_links.h"
#include "flash_clkdiv.h"
#include "flash_storage.h"
#include "pico/audio_i2s_multi.h"
#include "pico/audio_pwm_multi.h"
#include "pwm_slot_check.h"
#include "adat_output.h"
#include "adat_input.h"
#include "input_servo.h"
#include "core1_worker.h"
#include "siggen.h"
#include "rta.h"
#include "tube.h"
#include "limiter.h"
#include "upmix.h"
#include "usb_audio.h"
#include "notify.h"
#include "uart_control.h"
#include "i2c_control.h"
#include "control_surfaces.h"
#include "cs_automation.h"
#include "loudness.h"
#include "tone.h"
#include "crossfeed.h"
#include "spatial.h"
#include "leveller.h"
#include "bulk_params.h"
#include "transient_region.h"
#include "pico/audio_spdif.h"
#include "usb_feedback_controller.h"
#include "usb_descriptors.h"
#include "tusb.h"
#include "pico/binary_info.h"
#include "build_info.h"
#include "wirecap.h"
#if DSPI_RADIO
#include "wireless.h"
#include "bt_audio.h"
#ifdef DSPI_AIRPLAY_INPUT
#include "airplay.h"
#endif
#ifdef DSPI_VBAN_INPUT
#include "vban.h"
#endif
#endif

// Same stamp SYS.BUILD_INFO reports, embedded in the UF2's binary info
// so `picotool info` can identify a build file or a BOOTSEL-mode device.
bi_decl(bi_program_version_string(BUILD_GIT_DESCRIBE));

// ----------------------------------------------------------------------------
// GLOBAL DEFINITIONS
// ----------------------------------------------------------------------------

// USB audio feedback controller (Q16.16 internal, 10.14 wire)
usb_feedback_ctrl_t fb_ctrl;

// Legacy endpoint-facing values (written by controller, read by sync packet handler)
volatile uint32_t feedback_10_14 = 0;
volatile uint32_t nominal_feedback_10_14 = 0;
volatile bool output_type_switch_in_progress = false;

// Consumer fill level for slot 0 — written by usb_audio.c, read by SOF handler
extern volatile uint8_t spdif0_consumer_fill;

// NOTE: The per-SOF feedback servo tick now lives in the UAC1 class driver
// (usb_audio.c:uac1_driver_sof) which TinyUSB dispatches from the USB IRQ
// whenever an SOF arrives.  No standalone usb_sof_irq() is needed.

volatile int overruns = 0;  // Legacy - kept for compatibility
volatile uint32_t pio_samples_dma = 0;

// Buffer monitoring counters
volatile uint32_t spdif_underruns = 0;     // USB packet gap > 2ms (consumer likely starved)
volatile uint32_t usb_audio_packets = 0;   // Debug: count of USB audio packets received
volatile uint32_t usb_audio_alt_set = 0;   // Debug: last alt setting selected
volatile uint32_t usb_audio_mounted = 0;   // Debug: audio mounted state
static volatile uint8_t clock_176mhz = 0;

extern MatrixMixer matrix_mixer;

// Volume Leveller globals (defined in usb_audio.c)
extern volatile LevellerConfig leveller_config;
extern volatile bool leveller_update_pending;
extern volatile bool leveller_reset_pending;
extern volatile bool leveller_bypassed;
extern LevellerCoeffs leveller_coeffs;
extern LevellerState leveller_state;

static void reset_usb_feedback_loop(void);
static void prepare_pipeline_reset(uint32_t mute_samples);
static void complete_pipeline_reset(void);
static void pwm_levels_take_pending(void);

// Forward declaration — definition further down.  perform_rate_change() needs
// to check this to avoid tearing down a SPDIF lock-acquisition prefill in
// progress.
static bool spdif_prefilling;

// The wireless inputs (Bluetooth, and AirPlay on RP2350) run the S/PDIF handshake with one prefill flag,
// shared since only one is the input; the macros keep plain builds byte-identical ("Bluetooth audio" and
// "AirPlay as an input (stage 7)" in current_architecture.md).
#if DSPI_RADIO
static bool wl_prefilling = false;
#define WL_PREFILLING        wl_prefilling
#define WL_PREFILL_CLEAR()   (wl_prefilling = false)
#define WL_FLASH_RESTART()   (wl_flash_restart(), wl_prefilling = false)
#ifdef DSPI_AIRPLAY_INPUT
#define SRC_IS_AP(src)       ((src) == INPUT_SOURCE_AIRPLAY)
#else
#define SRC_IS_AP(src)       false
#endif
#ifdef DSPI_VBAN_INPUT
#define SRC_IS_VB(src)       ((src) == INPUT_SOURCE_VBAN)
#else
#define SRC_IS_VB(src)       false
#endif
#define SRC_IS_WL(src)       ((src) == INPUT_SOURCE_BLUETOOTH || SRC_IS_AP(src) || SRC_IS_VB(src))

// The source's hooks; AirPlay's and VBAN's mirror Bluetooth's one for one (airplay.h, vban.h).
static bool wl_locked(void) {
#ifdef DSPI_AIRPLAY_INPUT
    if (SRC_IS_AP(active_input_source)) return airplay_locked();
#endif
#ifdef DSPI_VBAN_INPUT
    if (SRC_IS_VB(active_input_source)) return vban_locked();
#endif
    return bt_audio_locked();
}
static uint32_t wl_rate(void) {
#ifdef DSPI_AIRPLAY_INPUT
    if (SRC_IS_AP(active_input_source)) return airplay_rate();
#endif
#ifdef DSPI_VBAN_INPUT
    if (SRC_IS_VB(active_input_source)) return vban_rate();
#endif
    return bt_audio_rate();
}
static void wl_prefill_begin(void) {
#ifdef DSPI_AIRPLAY_INPUT
    if (SRC_IS_AP(active_input_source)) { airplay_prefill_begin(); return; }
#endif
#ifdef DSPI_VBAN_INPUT
    if (SRC_IS_VB(active_input_source)) { vban_prefill_begin(); return; }
#endif
    bt_audio_prefill_begin();
}
static void wl_seed_servo(void) {
#ifdef DSPI_AIRPLAY_INPUT
    if (SRC_IS_AP(active_input_source)) { airplay_seed_servo(); return; }
#endif
#ifdef DSPI_VBAN_INPUT
    if (SRC_IS_VB(active_input_source)) { vban_seed_servo(); return; }
#endif
    bt_audio_seed_servo();
}
static void wl_prefill_end(void) {
#ifdef DSPI_AIRPLAY_INPUT
    if (SRC_IS_AP(active_input_source)) { airplay_prefill_end(); return; }
#endif
#ifdef DSPI_VBAN_INPUT
    if (SRC_IS_VB(active_input_source)) { vban_prefill_end(); return; }
#endif
    bt_audio_prefill_end();
}
static void wl_servo(void) {
#ifdef DSPI_AIRPLAY_INPUT
    if (SRC_IS_AP(active_input_source)) { airplay_servo(); return; }
#endif
#ifdef DSPI_VBAN_INPUT
    if (SRC_IS_VB(active_input_source)) { vban_servo(); return; }
#endif
    bt_audio_servo();
}
static void wl_flash_restart(void) {
#ifdef DSPI_AIRPLAY_INPUT
    if (SRC_IS_AP(active_input_source)) { airplay_flash_restart(); return; }
#endif
#ifdef DSPI_VBAN_INPUT
    if (SRC_IS_VB(active_input_source)) { vban_flash_restart(); return; }
#endif
    bt_audio_flash_restart();
}
#ifdef DSPI_VBAN_INPUT
// The Wi-Fi input's delivery, out of the producer pass so that pass keeps one compare for both. In RAM with all
// an AirPlay delivery with nothing due runs ("AirPlay delivery path in RAM").
static void __attribute__((noinline)) RADIO_HOT_RAM(wl_wifi_deliver)(void) {
    if (SRC_IS_VB(active_input_source)) vban_deliver();
    else airplay_deliver();
}
#endif

// Flash entry for the RAM-pinned reset path; noinline keeps it out of the RAM callers.
// Delivery itself is called directly. Releases each wireless input but keep.
static void __attribute__((noinline)) wl_input_release(uint8_t keep) {
    if (keep != INPUT_SOURCE_BLUETOOTH && bt_audio_on_input) {
        bt_audio_deselect();
        wl_prefilling = false;
    }
#ifdef DSPI_AIRPLAY_INPUT
    if (!SRC_IS_AP(keep) && airplay_sel()) {
        airplay_deselect();
        wl_prefilling = false;
    }
#endif
#ifdef DSPI_VBAN_INPUT
    if (!SRC_IS_VB(keep) && vban_sel()) {
        vban_deselect();
        wl_prefilling = false;
    }
#endif
}
#else
#define WL_PREFILLING        false
#define WL_PREFILL_CLEAR()   ((void)0)
#define WL_FLASH_RESTART()   ((void)0)
#define SRC_IS_WL(src)       false
#endif

// (Previously a sanitize_mck_multiplier_for_rate() helper lived here that
// force-clamped 96 kHz × 256× to 128× because the old PIO-toggle MCK had
// a 6.25 fractional divider in that combo.  CLK_GPOUTn gives 12.5 there —
// still fractional but stable on real hardware — so the clamp has been
// removed.  See audio_i2s_multi.c MCK section for the full divider table.)

// I2S input role election: the input SM is the clock master only when no
// output slot is I2S; otherwise the lowest-index I2S output drives BCK and
// LRCLK (process_type_switches) and the input slaves to those pads.
// In I2S clock-slave mode an EXTERNAL master owns BCK/LRCLK, so the input
// is never the master (i2s_input_start derives the external role itself).
static bool i2s_input_should_be_master(void) {
    if (i2s_clock_mode == I2S_CLOCK_MODE_SLAVE) return false;
    extern uint8_t output_types[];
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (output_types[i] == OUTPUT_TYPE_I2S) return false;
    }
    return true;
}

// Program every set-up S/PDIF slot SM and MCK at the nominal divider for the
// rate (I2S slots are retuned by audio_i2s_update_all_frequencies). Output
// dividers are never trimmed, so only a rate change needs this; a synchronized
// restart must follow.
static void apply_nominal_output_rate(uint32_t sample_freq) {
    extern uint8_t output_types[];
    extern audio_spdif_instance_t *spdif_instance_ptrs[];
    extern bool i2s_mck_enabled;
    extern uint16_t i2s_mck_multiplier;
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (output_types[i] == OUTPUT_TYPE_I2S) continue;
        if (output_types[i] == OUTPUT_TYPE_PWM) {
            // A rate with no exact K/TOP split leaves the slot silent until a valid rate.
            // Stopped first: the pump must not run the old FIFO plan at the new K.
            audio_pwm_instance_t *pinst = pwm_instance_ptrs[i];
            if (!pinst || !pinst->ring) continue;
            if (pinst->enabled) audio_pwm_set_enabled(pinst, false);
            if (!audio_pwm_apply_frequency(pinst, sample_freq))
                printf("Slot %d: PWM cannot run at %lu Hz, slot silent\n", i, (unsigned long)sample_freq);
            else if (pinst->level != output_pwm_levels[i])
                audio_pwm_set_level(pinst, (pwm_level_t)output_pwm_levels[i]);
            continue;
        }
        audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
        if (inst && inst->ring) audio_spdif_apply_pio_frequency(inst, sample_freq);
    }
    if (i2s_mck_enabled) audio_i2s_mck_update_frequency(sample_freq, i2s_mck_multiplier);
}

// defer_output_to_input_prefill: when true, the caller's input prefill handshake
// (the main-loop I2S block) will drain, re-enable outputs in sync, and own the
// DAC-mute release after this returns, so perform_rate_change() must NOT run
// complete_pipeline_reset() (which would re-enable + release the mute early and
// double-drain).  Set by I2S bring-up / runtime I2S rate change / source-switch
// INTO I2S — the last of which is why this is an explicit parameter rather than
// an active_input_source check (active is still the OLD source there).
static void perform_rate_change(uint32_t new_freq, bool defer_output_to_input_prefill) {
    switch (new_freq) { case 44100: case 48000: case 96000: break; default: new_freq = 44100; }

    // Engage mute and wait for Core 1 EQ worker to drain before touching
    // filter coefficients or PIO dividers. Without this bracket, old-rate
    // audio still in the slot rings would play at the new PIO bit-clock
    // (audible pitch shift + resync click).
    prepare_pipeline_reset(PRESET_MUTE_SAMPLES);

    // I2S input bracket: stop across the rate change, restart at the new
    // rate below. Covers the clock-master divider change and re-phases the
    // slave role against the restarted TX master.
    bool i2s_input_was_running =
        (active_input_source == INPUT_SOURCE_I2S &&
         i2s_input_get_state() != I2S_INPUT_INACTIVE);
    if (i2s_input_was_running) {
        i2s_input_stop();
    }

    // Slots set up from here on (type switches) start at the new rate.
    output_rate_hz = new_freq;
    // The latency target and input batch are in frames, so they follow the
    // rate; before the filter recompute below, which derives the sub alignment.
    output_latency_apply(new_freq, active_input_source);

    // Keep the global rate coherent for device-initiated changes (SPDIF
    // lock, I2S rate select). The USB host path already wrote it; for the
    // other sources everything downstream (loudness/crossfeed/leveller
    // recompute handlers, SYS.SYSTEM_STATUS) reads audio_state.freq.
    audio_state.freq = new_freq;
    rta_restart();

#if PICO_RP2350
    // RP2350: 307.2MHz fixed (VCO 1536 / 5 / 1) — no clock switching
#else
    // RP2040: 307.2MHz fixed (VCO 1536 / 5 / 1) — no clock switching
#endif
    // Reset sync
    extern volatile bool sync_started;
    extern volatile uint64_t total_samples_produced;
    sync_started = false;
    total_samples_produced = 0;

    // Pre-compute nominal feedback and reset controller
    nominal_feedback_10_14 = ((uint64_t)new_freq << 14) / 1000;
    feedback_10_14 = nominal_feedback_10_14;
    reset_usb_feedback_loop();

    dsp_recalculate_all_filters((float)new_freq);
    loudness_recompute_pending = true;
    tone_settings_loaded();           // The filters are designed for the rate; muted here, so no glide
    crossfeed_update_pending = true;  // Recalculate crossfeed coefficients for new sample rate
    spatial_update_pending = true;    // Spatializer coefficients carry the rate; pairs reset on it
    leveller_update_pending = true;   // Recalculate leveller coefficients for new sample rate
    psybass_update_pending = true;    // Recalculate psybass coefficients for new sample rate
    subharm_update_pending = true;    // Recalculate subharm coefficients for new sample rate
    tube_update_pending = true;       // Recalculate tube coefficients for new sample rate
    limiter_update_pending = true;    // Release coefficients depend on the rate
#if PICO_RP2350
    upmix_update_pending = true;      // Recalculate upmixer coefficients for new sample rate
#endif

#if PICO_RP2350
    // ADAT rate policy: suspend above 48 kHz, divider refresh otherwise.  The
    // complete_pipeline_reset() below restarts the stream when the rate is
    // valid and the output is configured enabled.
    adat_output_on_rate_change(new_freq);
    // ADAT input mirrors the policy: master mode retunes its RX divider and
    // re-syncs (or parks above 48 kHz); slave mode is a no-op (the detected
    // wire rate drove this change, so its divider is already nominal).
    adat_input_on_rate_change(new_freq);
#endif

    // Atomically update all I2S instances and restart in sync, so master and
    // slave SMs never run at different dividers.
    audio_i2s_update_all_frequencies(new_freq);

    // PWM slots restart at the new rate: queued levels are taken here and applied by the retune below.
    pwm_levels_take_pending();

    // S/PDIF slot dividers and MCK at the new rate. complete_pipeline_reset()
    // (or the caller's prefill block) restarts in sync afterwards.
    apply_nominal_output_rate(new_freq);

    // Reset the output rings (old-rate audio) and restart outputs in sync at
    // the new PIO divider.
    //
    // Exception: while the SPDIF lock-acquisition block is prefilling the
    // rings (spdif_prefilling), a reset here would discard that prefill; its
    // own enable_outputs_in_sync() restarts the outputs at the fill threshold.
    //
    // Likewise skip when the eventual input is I2S (defer_output_to_input_prefill):
    // the main-loop I2S prefill block will drain, re-enable in sync, and own the
    // DAC-mute release.  This is what makes the source-switch-INTO-I2S case
    // correct (active_input_source is still the OLD source here, so
    // complete_pipeline_reset()'s own I2S guard could not fire) and avoids a
    // redundant drain for the runtime / bring-up I2S cases.
    if (!spdif_prefilling && !WL_PREFILLING && !defer_output_to_input_prefill) {
        complete_pipeline_reset();
    }

    // Restart I2S input at the new rate (master divider derives from
    // audio_state.freq inside i2s_input_start)
    if (i2s_input_was_running && active_input_source == INPUT_SOURCE_I2S) {
        i2s_input_start(i2s_input_should_be_master());
    }
}

// Bring up I2S input and hand off to the main-loop prefill handshake.
//
// Precondition: the caller has already engaged the mute (prepare_pipeline_reset)
// and set active_input_source = INPUT_SOURCE_I2S. This applies the selected
// rate and MCK, starts the input, and deliberately does NOT enable outputs:
// it leaves preset_loading set so the main-loop I2S block drains the outputs,
// prefills the rings to the target fill, and starts them in sync (mirroring the SPDIF
// lock-acquisition prefill, minus the lock wait).
//
// When the selected rate differs from the live pipeline rate, perform_rate_change
// is used: it must run its full reset so SPDIF TX dividers are reprogrammed
// (they update via instance teardown/restart). That briefly enables outputs
// emitting muted silence; the main-loop block then re-drains and prefills.
static void i2s_input_bringup_prefill(void) {
    bool master = i2s_input_should_be_master();

    // Clock-slave mode: the external master defines the rate; stay at the
    // current pipeline rate until the lock machinery detects the real one
    // (i2s_slave_check_rate_change arms the change before the prefill).
    if (i2s_clock_mode != I2S_CLOCK_MODE_SLAVE &&
        i2s_input_rate != audio_state.freq) {
        // Eventual input is I2S; the main-loop I2S prefill block owns the
        // output drain/re-enable/mute-release, so defer rather than letting
        // complete_pipeline_reset() release the mute before that drain.
        perform_rate_change(i2s_input_rate, true);
    }

    extern bool i2s_mck_enabled;
    extern uint16_t i2s_mck_multiplier;
    if (i2s_mck_enabled && master) {
        // External source may need MCK; master role implies no I2S outputs,
        // so MCK is not already running for an output. Divider before enable.
        audio_i2s_mck_update_frequency(i2s_input_rate, i2s_mck_multiplier);
        audio_i2s_mck_set_enabled(true);
    }

    i2s_input_start(master);
}

// Reset an SPDIF instance's ring state so it can restart in phase with the
// other output slots after a drain (DMA must already be stopped). The ring
// reset also restarts IEC 60958 block framing from frame 0.
static void spdif_reset_consumer_pipeline(audio_spdif_instance_t *inst) {
    audio_spdif_ring_reset(inst);
}

static void i2s_reset_consumer_pipeline(audio_i2s_instance_t *inst) {
    audio_i2s_ring_reset(inst);
}

// Forward declarations (defined later in this file)
static void pipeline_settle_to_silence(void);
static void prepare_pipeline_reset(uint32_t mute_samples);
static void complete_pipeline_reset(void);
static void drain_and_disable_outputs(void);
static void enable_outputs_in_sync(void);
static uint32_t samples_for_duration_ms(uint32_t sample_rate_hz, uint32_t duration_ms);
static void pipeline_service_producer(bool lock_gated);
static bool pipeline_reset_ready(void);
static bool pipeline_fade_to_silence_poll(void);
static void pipeline_fade_reset(void);

// SPDIF input prefill: outputs disabled while the slot rings fill to the target
static bool spdif_prefilling = false;

// I2S input prefill: same handshake as SPDIF (drain outputs, fill the slot
// rings to the target, then enable in sync) but with no lock wait, since the I2S
// input is synchronous to our own clock domain and runs as soon as started.
// Cleared by prepare_pipeline_reset() so every disruptive op restarts the
// handshake cleanly. Driven by the main-loop I2S block.
static bool i2s_prefilling = false;

// ADAT input prefill: SPDIF-style lock-gated handshake in both clock modes
// (frame sync must be verified before audio flows). Cleared by
// prepare_pipeline_reset(). Driven by the main-loop ADAT block (RP2350).
static bool adat_prefilling = false;

// Input receiver exclusivity: at most one receiver may run, and only the one
// the source in `keep` owns (INPUT_SOURCE_*, or 0xFF for none).  Stops every
// other running receiver; each stop is a no-op when already inactive.  A
// stranded receiver would keep writing a buffer the arena handed to another
// input.  Only the deferred switch handler may write active_input_source.
static void RADIO_LOOP_RAM(stop_foreign_input_receivers)(uint8_t keep) {
    if (!input_source_is_spdif(keep) &&
        spdif_input_get_state() != SPDIF_INPUT_INACTIVE) {
        spdif_input_stop();
        spdif_prefilling = false;
    }
    if (keep != INPUT_SOURCE_I2S &&
        i2s_input_get_state() != I2S_INPUT_INACTIVE) {
        i2s_input_stop();
        i2s_prefilling = false;
    }
#if PICO_RP2350
    if (keep != INPUT_SOURCE_ADAT && adat_input_is_running()) {
        adat_input_stop();
        adat_prefilling = false;
    }
#endif
#if DSPI_RADIO
    wl_input_release(keep);
#endif
}

// Hardware data pin of slot i's live instance, or 0xFF if the slot is not set up.
static uint8_t live_slot_data_pin(int i) {
    extern uint8_t output_types[];
    extern audio_spdif_instance_t *spdif_instance_ptrs[];
    extern audio_i2s_instance_t *i2s_instance_ptrs[];
    if (output_types[i] == OUTPUT_TYPE_I2S) {
        audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
        return (inst && inst->ring) ? inst->data_pin : 0xFF;
    }
    if (output_types[i] == OUTPUT_TYPE_PWM) {
        audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
        return (inst && inst->ring) ? inst->pin_l : 0xFF;
    }
    audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
    return (inst && inst->ring) ? (uint8_t)inst->pin : 0xFF;
}

uint8_t i2s_outputs_live_bck_pin(void) {
    extern audio_i2s_instance_t *i2s_instance_ptrs[];
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
        if (output_types[i] == OUTPUT_TYPE_I2S && inst && inst->ring) return (uint8_t)inst->clock_pin_base;
    }
    return 0xFF;
}

// Release a slot-owned pin to high-Z.  Skips a pad another subsystem has since
// muxed to itself (e.g. the DAC hardware-mute GPIO a bulk SET just claimed).
static void release_slot_gpio(uint pin) {
    if (gpio_get_function(pin) != (gpio_function_t)pio_get_funcsel(PICO_AUDIO_SPDIF_PIO)) return;
    gpio_set_function(pin, GPIO_FUNC_NULL);
    gpio_set_dir(pin, GPIO_IN);
}

// PWM counterpart of release_slot_gpio().
static void release_pwm_slot_gpio(uint pin) {
    if (gpio_get_function(pin) != GPIO_FUNC_PWM) return;
    gpio_set_function(pin, GPIO_FUNC_NULL);
    gpio_set_dir(pin, GPIO_IN);
}

static bool pwm_slot_pins_moved(int i) {
    audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
    return inst && inst->ring && (inst->pin_l != output_pins[i] || inst->pin_r != output_pins_r[i]);
}

// Backstop for the vendor checks, by the same rules (pwm_slot_check.h).
static bool pwm_target_valid(int slot, const uint8_t target_types[]) {
    return pwm_slot_pins_valid(slot, target_types, output_pins, output_pins_r, output_rate_hz);
}

// The effective value of a slot setting the firmware changed after the host was told another.
static void notify_slot_type(int i, uint8_t type) {
    notify_param_write((uint16_t)(offsetof(WireBulkParams, i2s_config.output_types) + i), 1, &type);
}
static void notify_slot_pins(int i) {
    notify_param_write((uint16_t)(offsetof(WireBulkParams, pins.pins) + i), 1, &output_pins[i]);
    notify_param_write((uint16_t)(offsetof(WireBulkParams, pins.pins_r) + i), 1, &output_pins_r[i]);
}

// Queued PWM levels take effect at once. Only while every PWM slot is stopped for a restart.
static void pwm_levels_take_pending(void) {
    uint32_t f = save_and_disable_interrupts();
    uint8_t mask = pwm_level_change_mask;
    pwm_level_change_mask = 0;
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++)
        if ((mask & (1u << i)) && pending_pwm_levels[i] <= OUTPUT_PWM_LEVEL_HIGH)
            output_pwm_levels[i] = pending_pwm_levels[i];
    restore_interrupts(f);
}

// Stopped PWM instances of types[] that stay set up take output_pwm_levels now, so a level
// taken by pwm_levels_take_pending() is not lost. An enabled one must be re-levelled by its caller.
static void pwm_levels_apply_stopped(const uint8_t types[]) {
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
        if (types[i] == OUTPUT_TYPE_PWM && inst && inst->ring && !inst->enabled && inst->freq &&
            inst->level != output_pwm_levels[i])
            audio_pwm_set_level(inst, (pwm_level_t)output_pwm_levels[i]);
    }
}

// S/PDIF instance for slot i on DMA channel i and SM i, both free (mirrors boot).
static void spdif_slot_setup(int i) {
    extern audio_spdif_instance_t *spdif_instance_ptrs[];
    audio_spdif_config_t spdif_cfg = {
        .pin = output_pins[i],
        .dma_channel = i,
#if !PICO_RP2350
        .dma_reload_channel = OUTPUT_SLOT_RELOAD_DMA_BASE + i,
#endif
        .pio_sm = i,
        .pio = PICO_AUDIO_SPDIF_PIO,
        .ring_base = slot_ring_store[i],
    };
    audio_spdif_setup(spdif_instance_ptrs[i], output_rate_hz, &spdif_cfg);
}

// Claims slot i's DMA channel and pins; on failure the instance stays unset
// (ring NULL), every dispatch site skips it and the slot is silent.
static bool pwm_slot_setup(int i) {
    uint8_t lvl = output_pwm_levels[i];
    audio_pwm_config_t cfg = {
        .pin_l = output_pins[i],
        .pin_r = output_pins_r[i],
        .dma_channel = (uint8_t)i,
#if !PICO_RP2350
        .dma_reload_channel = OUTPUT_SLOT_RELOAD_DMA_BASE + i,
#endif
        .level = lvl <= OUTPUT_PWM_LEVEL_HIGH ? lvl : OUTPUT_PWM_LEVEL_DEFAULT,
        .ring_base = slot_ring_store[i],
    };
    if (audio_pwm_setup(pwm_instance_ptrs[i], output_rate_hz, &cfg)) return true;
    printf("Slot %d: PWM setup failed, slot silent\n", i);
    return false;
}

// Ramps the masked PWM slots to 0 % duty before their pins are released,
// servicing the producer meanwhile so the other slots keep their rings fed.
static void pwm_ramp_down_serviced(uint8_t mask) {
    bool any = false;
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
        if (!((mask >> i) & 1u) || output_types[i] != OUTPUT_TYPE_PWM) continue;
        if (!inst || !inst->ring || !inst->enabled) continue;
        audio_pwm_request_stop(inst);
        any = true;
    }
    if (!any) return;
    const uint64_t deadline = time_us_64() + OUTPUT_PWM_RAMP_TIMEOUT_MS * 1000u;
    for (;;) {
        bool done = true;
        for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (!((mask >> i) & 1u) || output_types[i] != OUTPUT_TYPE_PWM) continue;
            if (inst && inst->ring && inst->enabled && !audio_pwm_stop_complete(inst)) done = false;
        }
        if (done || time_us_64() > deadline) return;
        pipeline_service_producer(false);
    }
}

// MCK runs only when locally clocked and something uses I2S (an output slot or
// the input); one rule for every path so a restore can't start a stray MCK.
static void apply_mck_policy(void) {
    extern uint8_t output_types[];
    extern uint8_t  i2s_mck_pin;
    extern bool     i2s_mck_enabled;
    extern uint16_t i2s_mck_multiplier;
    bool any_i2s = (active_input_source == INPUT_SOURCE_I2S);
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++)
        if (output_types[i] == OUTPUT_TYPE_I2S) any_i2s = true;
    audio_i2s_mck_apply_state(i2s_mck_pin,
                              !i2s_slave_mode_active() && any_i2s && i2s_mck_enabled,
                              audio_state.freq, i2s_mck_multiplier);
}

// ---------------------------------------------------------------------------
// process_type_switches: the unified output transition
//
// Brings the live outputs to the configured state (types, I2S clocking, slot
// data pins, MCK pin) in one muted transition with a synchronized
// restart.  Ordering and pin-ownership rules: Documentation/current_architecture.md
// "Runtime Reconfiguration".  Returns false (no disruption) if nothing differs.
//
// change_mask: bitmask of slots whose type may change (bit N = slot N)
// new_types[]: desired output type per slot (only slots in change_mask are read)
// restore: the targets come from a restore (boot, preset load, factory reset,
// bulk SET); a PWM slot that cannot run falls back to S/PDIF, written back to new_types[]
// ---------------------------------------------------------------------------
static bool process_type_switches(uint8_t change_mask, uint8_t new_types[], bool restore) {
    if (change_mask == 0) return false;

    extern uint8_t output_types[];
    extern audio_spdif_instance_t *spdif_instance_ptrs[];
    extern audio_i2s_instance_t *i2s_instance_ptrs[];
    extern uint8_t output_pins[];
    extern bool i2s_mck_enabled;
    extern uint16_t i2s_mck_multiplier;

    uint8_t current_types[NUM_SPDIF_INSTANCES];
    uint8_t target_types[NUM_SPDIF_INSTANCES];
    memcpy(current_types, output_types, NUM_SPDIF_INSTANCES);
    memcpy(target_types, current_types, NUM_SPDIF_INSTANCES);

    // Snapshot requested targets for this batch so ISR updates that arrive
    // mid-switch are handled in the NEXT batch.
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (change_mask & (1u << i)) {
            uint8_t req = new_types[i];
            if (req < OUTPUT_TYPE_COUNT) {
                target_types[i] = req;
            }
        }
    }
    // A PWM target whose pins or rate cannot run: a request stays on its current
    // type, a restore falls back to S/PDIF. The host hears the type that runs.
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (target_types[i] != OUTPUT_TYPE_PWM) continue;
        if (!restore && current_types[i] == OUTPUT_TYPE_PWM) continue;
        if (pwm_target_valid(i, target_types)) continue;
        printf("Slot %d: PWM %s refused (pins or rate)\n", i, restore ? "restore" : "request");
        target_types[i] = restore ? (uint8_t)OUTPUT_TYPE_SPDIF : current_types[i];
        notify_slot_type(i, target_types[i]);
        if (restore) {
            new_types[i] = target_types[i];
            continue;
        }
        // Dropped from the queue now, or it would floor the latency until the transition ends.
        uint32_t f = save_and_disable_interrupts();
        if ((output_type_change_mask & (1u << i)) && pending_output_types[i] == OUTPUT_TYPE_PWM)
            output_type_change_mask &= (uint8_t)~(1u << i);
        restore_interrupts(f);
    }

    // Deterministic master policy: lowest-index active I2S slot is master.
    // In I2S clock-slave mode NO slot is master; every I2S slot runs the
    // external-clock program against the externally driven BCK/LRCLK.
    const bool want_extclk = i2s_slave_mode_active();
    int target_master_slot = -1;
    if (!want_extclk) {
        for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
            if (target_types[i] == OUTPUT_TYPE_I2S) {
                target_master_slot = i;
                break;
            }
        }
    }

    bool any_change = false;
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (target_types[i] != current_types[i]) {
            any_change = true;
            break;
        }
    }
    // Same-type I2S slots still count as a change when their live clocking
    // (master election / external-clock mode / BCK pin) no longer matches
    // the target; clock-mode and input-source transitions, and bulk/preset
    // restores that install a new clock pin/pin mode without a type change,
    // call in with an unchanged type map precisely to trigger this rebuild.
    // The effective BCK tracks the clock-pin mode: SPLIT + slave clocking
    // waits on the slave pair instead of the master pair.
    if (!any_change) {
        for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
            if (target_types[i] != OUTPUT_TYPE_I2S) continue;
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (!inst || !inst->ring) continue;
            if (inst->external_clock != want_extclk ||
                inst->clock_master != (i == target_master_slot) ||
                inst->clock_pin_base != i2s_effective_bck_pin()) {
                any_change = true;
                break;
            }
        }
    }
    // Restores can also move a slot's data pin or the MCK pin.
    for (int i = 0; i < NUM_SPDIF_INSTANCES && !any_change; i++) {
        uint8_t live = live_slot_data_pin(i);
        if (live != 0xFF && live != output_pins[i]) any_change = true;
        if (current_types[i] == OUTPUT_TYPE_PWM && pwm_slot_pins_moved(i)) any_change = true;
    }
    // A stopped MCK moves as bookkeeping, so only a running one forces the
    // transition; if it runs anyway, it still moves in its middle step.
    const uint8_t live_mck_pin = audio_i2s_mck_get_pin();
    const bool mck_pin_moves = (live_mck_pin != 0xFF && live_mck_pin != i2s_mck_pin &&
                                audio_i2s_mck_is_enabled());
    if (mck_pin_moves) any_change = true;
    if (!any_change) return false;

    // Fade the outputs to silence BEFORE masking the USB IRQ below.  The fade
    // needs the producer to keep delivering packets; once the IRQ is off the
    // USB ring can no longer refill, so prepare_pipeline_reset()'s own settle
    // would sit out its defensive cap instead of completing.  Immediate for
    // every real caller: the vendor path pre-gates on pipeline_reset_ready(),
    // preset load has already settled, and boot has no producer.
    pipeline_settle_to_silence();

    // PWM slots leaving PWM or moving pins ramp to 0 % duty first (no pop).
    {
        uint8_t ramp_mask = 0;
        for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
            if (current_types[i] == OUTPUT_TYPE_PWM &&
                (target_types[i] != OUTPUT_TYPE_PWM || pwm_slot_pins_moved(i)))
                ramp_mask |= (uint8_t)(1u << i);
        }
        pwm_ramp_down_serviced(ramp_mask);
    }

    output_type_switch_in_progress = true;
    __dmb();
    const bool usb_irq_was_enabled = irq_is_enabled(USBCTRL_IRQ);
    irq_set_enabled(USBCTRL_IRQ, false);

    usb_audio_drain_ring();
    prepare_pipeline_reset(PRESET_MUTE_SAMPLES);

    // If the caller entered with the DAC hardware mute RELEASED (e.g. a
    // BCK-only restore rebuild discovered after a completed reset already
    // released it on the USB path), the assert above armed a fresh hold;
    // wait it out so the teardown below never stops clocks before the DAC's
    // analog ramp.  Instant for every pre-gated caller (hold already
    // elapsed), so existing paths are unaffected.
    output_rings_stall_begin();
    while (!dac_hw_mute_hold_elapsed()) tight_loop_contents();
    output_rings_stall_end();

    // Suspend SPDIF RX across the type-switch window: its decode-timeout
    // alarms can fire mid-transition and touch PIO/DMA state being mutated.
    // Restart at the end if it was running; a caller that already stopped it
    // (state INACTIVE) owns the restart.
    bool rx_was_running = (input_source_is_spdif(active_input_source) &&
                           spdif_input_get_state() != SPDIF_INPUT_INACTIVE);
    if (rx_was_running) {
        spdif_input_suspend();
        spdif_prefilling = false;
    }
    WL_PREFILL_CLEAR();   // Bluetooth re-runs its lock handshake after the restart below

    // Suspend I2S input too: type switches can move BCK/LRCLK ownership
    // between PIO blocks and change the input's master/slave role.  Restart
    // with a re-elected role at the end.
    bool i2s_rx_was_running = (active_input_source == INPUT_SOURCE_I2S &&
                               i2s_input_get_state() != I2S_INPUT_INACTIVE);
    if (i2s_rx_was_running) {
        i2s_input_stop();
    }

    // Quiesce ALL currently active outputs before any teardown/setup work.
    // Type switching can repurpose SMs/channels and master-clock ownership;
    // doing that while other slots still run DMA/PIO is unsafe and can crash.
    // (Ring path: set_enabled(false) stops the SM and its free-running DMA.)
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (current_types[i] == OUTPUT_TYPE_I2S) {
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (!inst || !inst->ring) continue;
            if (inst->enabled) audio_i2s_set_enabled(inst, false);
        } else if (current_types[i] == OUTPUT_TYPE_PWM) {
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (!inst || !inst->ring) continue;
            if (inst->enabled) audio_pwm_set_enabled(inst, false);
        } else {
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (!inst || !inst->ring) continue;
            if (inst->enabled) audio_spdif_set_enabled(inst, false);
        }
    }

#if PICO_RP2350
    adat_output_release_moving_pin();
#endif

    // ---- Release stage: every outgoing slot pin is freed before any pin is
    // claimed.  Teardowns release their own pins, so all of them run here too;
    // setup and attach_pin only claim. ----
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        uint8_t live = live_slot_data_pin(i);
        if (live != 0xFF && live != output_pins[i]) release_slot_gpio(live);
        if (current_types[i] == OUTPUT_TYPE_PWM && target_types[i] == OUTPUT_TYPE_PWM &&
            pwm_slot_pins_moved(i)) {
            // Staying PWM on new pins: free the old ones here, Pass 2 attaches.
            audio_pwm_instance_t *pinst = pwm_instance_ptrs[i];
            audio_pwm_quiesce(pinst);   // a driven pin released mid-duty pops
            if (pinst->pin_l != output_pins[i]) release_pwm_slot_gpio(pinst->pin_l);
            if (pinst->pin_r != output_pins_r[i]) release_pwm_slot_gpio(pinst->pin_r);
        }
        if (current_types[i] != OUTPUT_TYPE_I2S) continue;
        audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
        if (!inst || !inst->ring || !inst->clock_master) continue;
        bool clocks_kept = (target_master_slot >= 0 &&
                            inst->clock_pin_base == i2s_effective_bck_pin());
        if (!clocks_kept) {
            release_slot_gpio(inst->clock_pin_base);
            release_slot_gpio(inst->clock_pin_base + 1);
        }
    }

    // Same-type I2S slots whose clocking changed are rebuilt: tear them down now.
    bool i2s_rebuild[NUM_SPDIF_INSTANCES] = {false};
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (current_types[i] != OUTPUT_TYPE_I2S || target_types[i] != OUTPUT_TYPE_I2S) continue;
        audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
        if (!inst->ring || inst->clock_master != (i == target_master_slot) ||
            inst->external_clock != want_extclk ||
            inst->clock_pin_base != i2s_effective_bck_pin()) {
            if (inst->enabled) {
                audio_i2s_set_enabled(inst, false);
            }
            audio_i2s_teardown(inst);
            i2s_rebuild[i] = true;
        }
    }

    // ---- Pass 1: Teardown outgoing types ----
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (target_types[i] == current_types[i]) continue;  // No type change

        if (current_types[i] == OUTPUT_TYPE_I2S) {
            // I2S → SPDIF: teardown the I2S instance (releases DMA channel i
            // and PIO SM i; the SPDIF instance is fully re-set-up in Pass 2).
            audio_i2s_teardown(i2s_instance_ptrs[i]);
        } else if (current_types[i] == OUTPUT_TYPE_PWM) {
            // Releases DMA channel i (and its reload partner), the slice and both pins.
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (inst->ring) audio_pwm_teardown(inst);
            memset(inst, 0, sizeof(audio_pwm_instance_t));
        } else {
            // SPDIF → I2S: fully tear down the SPDIF instance so it releases
            // DMA channel i (and PIO SM i) for this slot's I2S instance to
            // claim in Pass 2.  SPDIF and I2S now share one DMA channel per
            // output slot (channel == slot index), freeing the high channels
            // for input use.
            audio_spdif_teardown(spdif_instance_ptrs[i]);
        }
    }

    // ---- Single-owner pins: MCK releases its old pin and claims the new one
    // here, after every slot release and before any slot claim. ----
    if (mck_pin_moves) {
        audio_i2s_mck_apply_state(i2s_mck_pin, false, audio_state.freq, i2s_mck_multiplier);
    }

    // Every PWM slot is stopped here, so queued levels apply before setup.
    pwm_levels_take_pending();
    pwm_levels_apply_stopped(target_types);

    // ---- Pass 2: Setup final types and enforce deterministic master/slave roles ----
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        bool had_i2s = (current_types[i] == OUTPUT_TYPE_I2S);
        bool want_i2s = (target_types[i] == OUTPUT_TYPE_I2S);
        bool had_pwm = (current_types[i] == OUTPUT_TYPE_PWM);

        if (want_i2s) {
            bool want_master = (i == target_master_slot);
            bool need_rebuild = !had_i2s || i2s_rebuild[i];

            if (!need_rebuild) {
                audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
                if (inst->data_pin != output_pins[i])
                    audio_i2s_attach_data_pin(inst, output_pins[i]);
            } else {
                audio_i2s_config_t i2s_cfg = {
                    .data_pin = output_pins[i],
                    .clock_pin_base = i2s_effective_bck_pin(),
                    // Shared with this slot's S/PDIF instance: one DMA channel
                    // per output slot (channel index == slot index).  The
                    // outgoing S/PDIF instance released channel i in Pass 1.
                    .dma_channel = i,
#if !PICO_RP2350
                    .dma_reload_channel = OUTPUT_SLOT_RELOAD_DMA_BASE + i,
#endif
                    .pio_sm = i,
                    .pio = PICO_AUDIO_SPDIF_PIO,
                    .clock_master = want_master,
                    .external_clock = want_extclk,
                    .ring_base = slot_ring_store[i],
                };
                audio_i2s_setup(i2s_instance_ptrs[i], output_rate_hz, &i2s_cfg);
                if (had_i2s) {
                    printf("Slot %d %s I2S master\n", i, want_master ? "promoted to" : "demoted to");
                }
            }
        } else if (target_types[i] == OUTPUT_TYPE_PWM) {
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            bool pwm_ok;
            if (had_pwm && inst->ring) {
                pwm_ok = !pwm_slot_pins_moved(i) ||
                         audio_pwm_attach_pins(inst, output_pins[i], output_pins_r[i]);
                if (!pwm_ok) {
                    audio_pwm_teardown(inst);
                    memset(inst, 0, sizeof(audio_pwm_instance_t));
                }
            } else {
                pwm_ok = pwm_slot_setup(i);
            }
            if (had_i2s) memset(i2s_instance_ptrs[i], 0, sizeof(audio_i2s_instance_t));
            if (!pwm_ok) {
                // Falls back to S/PDIF rather than sit silent holding PWM pin claims.
                printf("Slot %d: PWM could not start, falling back to S/PDIF\n", i);
                target_types[i] = OUTPUT_TYPE_SPDIF;
                spdif_slot_setup(i);
                notify_slot_type(i, OUTPUT_TYPE_SPDIF);
            }
        } else if (had_i2s || had_pwm) {
            // I2S or PWM → SPDIF (the Pass 1 teardown released DMA channel i and
            // PIO SM i): fully re-set-up the S/PDIF instance on the same
            // channel/SM (mirrors boot).
            spdif_slot_setup(i);
            if (had_i2s) memset(i2s_instance_ptrs[i], 0, sizeof(audio_i2s_instance_t));
        } else {
            // SPDIF stays SPDIF: claim a moved pin (the old one was released above).
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (inst && inst->ring && inst->pin != output_pins[i])
                audio_spdif_attach_pin(inst, output_pins[i]);
        }
    }

    // Regenerate default channel names for slots whose type is changing.
    // Only overwrite names that still match the OLD default — user customisations
    // are preserved by string-inequality.  RAM-only; persisted on STORE.PRESET_SAVE.
    for (int slot = 0; slot < NUM_SPDIF_INSTANCES; slot++) {
        if (current_types[slot] == target_types[slot]) continue;
        for (int side = 0; side < 2; side++) {
            int ch = CH_OUT_1 + slot * 2 + side;
            char old_default[PRESET_NAME_LEN];
            char new_default[PRESET_NAME_LEN];
            get_default_channel_name(ch, active_input_source, current_types, old_default);
            get_default_channel_name(ch, active_input_source, target_types, new_default);
            if (strcmp(old_default, new_default) == 0) continue;
            if (strcmp(channel_names[ch], old_default) != 0) continue;
            memcpy(channel_names[ch], new_default, PRESET_NAME_LEN);
            notify_param_write(
                (uint16_t)(offsetof(WireBulkParams, channel_names.names) + ch * WIRE_NAME_LEN),
                WIRE_NAME_LEN, channel_names[ch]);
        }
    }

    memcpy(output_types, target_types, NUM_SPDIF_INSTANCES);

    // In I2S clock-slave mode MCK is forced off: a local MCK would be
    // asynchronous to the external BCK/LRCLK, invalid for downstream converters.
    apply_mck_policy();

    // PWM presence can move the effective latency; outputs are stopped here.
    output_latency_apply(output_rate_hz, active_input_source);

    // Restart all outputs in sync (handles both SPDIF and I2S instances)
    complete_pipeline_reset();

    __dmb();
    output_type_switch_in_progress = false;
    if (usb_irq_was_enabled) {
        irq_set_enabled(USBCTRL_IRQ, true);
    }

    // Restart SPDIF RX if we suspended it above.  If active_input_source
    // changed during the switch (rare — driven by deferred input_source
    // change), skip restart — the input-source handler will manage it.
    if (rx_was_running &&
        input_source_is_spdif(active_input_source) &&
        !input_source_change_pending) {
        spdif_input_start();
    }

    // Restart I2S input with a freshly elected role: the final output types
    // decide whether the input SM is the clock master (no I2S outputs) or
    // slaves to the new output master's BCK/LRCLK.
    if (i2s_rx_was_running &&
        active_input_source == INPUT_SOURCE_I2S &&
        !input_source_change_pending) {
        i2s_input_start(i2s_input_should_be_master());
    }

    printf("Type switch complete: mask=0x%02x\n", change_mask);
    return true;
}

// Rebuild every I2S output slot's clocking without changing types, when a
// transition crosses the I2S clock-slave boundary (mode change, or a source
// switch into/out of slave-clocked I2S).  No-op when nothing mismatches.
static void rebuild_i2s_output_clocking(void) {
    extern uint8_t output_types[];
    uint8_t mask = 0;
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (output_types[i] == OUTPUT_TYPE_I2S) mask |= (uint8_t)(1u << i);
    }
    if (mask) process_type_switches(mask, output_types, false);
}

// Shared tail of boot and the restore handlers: old_types is the live type map
// from before the restore wrote output_types[] and the pin globals.  Returns
// true if it ran a transition, else false after the bookkeeping-only moves
// (stopped MCK), leaving the caller's own completion to run.
static bool apply_restored_outputs(const uint8_t old_types[]) {
    extern uint8_t output_types[];

    uint8_t new_types[NUM_SPDIF_INSTANCES];
    memcpy(new_types, output_types, NUM_SPDIF_INSTANCES);
    memcpy(output_types, old_types, NUM_SPDIF_INSTANCES);
    if (process_type_switches((uint8_t)((1u << NUM_SPDIF_INSTANCES) - 1), new_types, true))
        return true;
    memcpy(output_types, new_types, NUM_SPDIF_INSTANCES);
    apply_mck_policy();
    // The restore may have moved the latency request; the caller's completion restarts on it.
    output_latency_apply(output_rate_hz, active_input_source);
    return false;
}

// ---------------------------------------------------------------------------
// process_pin_changes — deferred output data-pin reassignment for SPDIF/I2S
//
// Reconfigures the data GPIO of one or more output slots, then restarts ALL
// slots in sync via complete_pipeline_reset() so inter-slot sample alignment
// is preserved (CLAUDE.md invariant) — the moved slot re-enters in phase with
// the rest.  Structure mirrors process_type_switches: mute, quiesce, mutate
// pins while disabled, synchronized restart.  Deferred from the vendor command
// so the soft mute + DAC hardware-mute hold run without blocking the USB ISR.
//
// mask: bit N = slot N's output_pins[N] differs from its live data pin.
// ---------------------------------------------------------------------------
static void process_pin_changes(uint8_t mask) {
    if (mask == 0) return;

    extern uint8_t output_types[];
    extern uint8_t output_pins[];
    extern audio_spdif_instance_t *spdif_instance_ptrs[];
    extern audio_i2s_instance_t *i2s_instance_ptrs[];

    // PWM slots about to move ramp to 0 % duty while the wire is still fed.
    {
        uint8_t ramp_mask = 0;
        for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
            if ((mask & (1u << i)) && output_types[i] == OUTPUT_TYPE_PWM && pwm_slot_pins_moved(i))
                ramp_mask |= (uint8_t)(1u << i);
        }
        pwm_ramp_down_serviced(ramp_mask);
    }

    usb_audio_drain_ring();
    prepare_pipeline_reset(PRESET_MUTE_SAMPLES);

    // Suspend SPDIF RX across the reconfiguration: its decode-timeout alarm can
    // fire mid-mutation and touch shared DMA/PIO state.  Restart at the end if
    // it was running.  Mirrors process_type_switches.
    bool rx_was_running = (input_source_is_spdif(active_input_source) &&
                           spdif_input_get_state() != SPDIF_INPUT_INACTIVE);
    if (rx_was_running) {
        spdif_input_suspend();
        spdif_prefilling = false;
    }
    WL_PREFILL_CLEAR();   // Bluetooth re-runs its lock handshake after the restart below

    // Disable every slot before mutating any pin — change_pin asserts !enabled.
    drain_and_disable_outputs();

    // Apply the new pin to each flagged slot while it is disabled.  Skip if it
    // already matches the live pin (e.g. a set-then-revert before this ran).
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (!(mask & (1u << i))) continue;
        if (output_types[i] == OUTPUT_TYPE_I2S) {
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (inst && inst->ring && inst->data_pin != output_pins[i])
                audio_i2s_change_data_pin(inst, output_pins[i]);
        } else if (output_types[i] == OUTPUT_TYPE_PWM) {
            // A refused pair puts the live pins back in the globals (and so the claims)
            // and tells the host; a slot whose setup failed retries here.
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (inst->ring) {
                const uint8_t want_l = output_pins[i], want_r = output_pins_r[i];
                if (pwm_slot_pins_moved(i) &&
                    (!pwm_target_valid(i, output_types) ||
                     !audio_pwm_change_pins(inst, want_l, want_r))) {
                    printf("Slot %d: PWM pin pair refused\n", i);
                    // A newer SET that landed meanwhile is left for its own pass.
                    uint32_t f = save_and_disable_interrupts();
                    if (output_pins[i] == want_l && output_pins_r[i] == want_r) {
                        output_pins[i] = inst->pin_l;
                        output_pins_r[i] = inst->pin_r;
                    }
                    restore_interrupts(f);
                    notify_slot_pins(i);
                }
            } else if (pwm_target_valid(i, output_types)) {
                pwm_slot_setup(i);
            }
        } else {
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (inst && inst->ring && inst->pin != output_pins[i])
                audio_spdif_change_pin(inst, output_pins[i]);
        }
    }

    // Synchronized restart of all slots (also resets USB feedback and releases
    // the DAC hardware mute on USB input; for SPDIF input the lingering
    // preset_loading hands release to the lock-acquisition prefill block).
    // I2S input needs no suspension here: output data-pin moves never change
    // its master/slave role, and complete_pipeline_reset's trailing
    // i2s_input_resync() re-phases a slave against the restarted TX master.
    complete_pipeline_reset();

    // Restart SPDIF RX if we suspended it (unless the source changed mid-op).
    if (rx_was_running &&
        input_source_is_spdif(active_input_source) &&
        !input_source_change_pending) {
        spdif_input_start();
    }

    printf("Pin change complete: mask=0x%02x\n", mask);
}

// ---------------------------------------------------------------------------
// process_pwm_level_changes: applies pending PWM quality levels.  The library
// swaps the modulator in place after the soft fade, without moving the FIFO.
// ---------------------------------------------------------------------------
// True when a masked level change lands on a running slot (a live swap).
static bool pwm_level_changes_live(uint8_t mask, const uint8_t levels[]) {
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (!(mask & (1u << i)) || levels[i] > OUTPUT_PWM_LEVEL_HIGH) continue;
        audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
        if (output_types[i] == OUTPUT_TYPE_PWM && inst && inst->ring && inst->enabled) return true;
    }
    return false;
}

// Queued levels over the live ones. Returns the slots whose level changes.
static uint8_t pwm_level_changes_plan(uint8_t mask, const uint8_t pending[], uint8_t lv[]) {
    uint8_t change = 0;
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        bool queued = (mask & (1u << i)) && pending[i] <= OUTPUT_PWM_LEVEL_HIGH;
        lv[i] = queued ? pending[i] : output_pwm_levels[i];
        if (queued) change |= (uint8_t)(1u << i);
    }
    return change;
}

static void process_pwm_level_changes(void) {
    uint8_t mask = pwm_level_change_mask;
    uint8_t pending[NUM_SPDIF_INSTANCES], levels[NUM_SPDIF_INSTANCES];
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) pending[i] = pending_pwm_levels[i];
    uint8_t change = pwm_level_changes_plan(mask, pending, levels);
    // Retried next pass with the mask kept. A live swap waits for the soft fade
    // only, so the modulator restarts on silence; no slot is stopped.
    if (pwm_level_changes_live(change, levels) && !pipeline_fade_to_silence_poll()) return;

    // Levels and mask are taken together, so a SET landing during the gate is kept.
    uint32_t flags = save_and_disable_interrupts();
    mask = pwm_level_change_mask;
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) pending[i] = pending_pwm_levels[i];
    pwm_level_change_mask = 0;
    restore_interrupts(flags);
    __dmb();
    change = pwm_level_changes_plan(mask, pending, levels);
    bool live = pwm_level_changes_live(change, levels);

    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (!(change & (1u << i))) continue;
        output_pwm_levels[i] = levels[i];
        audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
        if (output_types[i] == OUTPUT_TYPE_PWM && inst && inst->ring && inst->freq)
            audio_pwm_set_level(inst, (pwm_level_t)levels[i]);
    }
    if (live) {
        pipeline_clear_soft_mute_request();   // the envelope ramps back up
        pipeline_fade_reset();
    }
}

// Reset USB async feedback loop state after disruptive output pipeline events
// (type switch, global resync, stream activation).
static void reset_usb_feedback_loop(void) {
    fb_ctrl_reset(&fb_ctrl, nominal_feedback_10_14 << 2);
    feedback_10_14 = nominal_feedback_10_14;
}

// ---------------------------------------------------------------------------
// Two-phase pipeline reset API
//
// Any operation that disrupts output pipeline phase alignment (stream
// start/restart, output type switch) must bracket the disruptive work:
//
//   prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
//   ... type-specific teardown / setup ...
//   complete_pipeline_reset();
//
// For simple cases (stream restart) with no work between phases, call
// both back-to-back.  Only non-disruptive RAM-only operations should call
// prepare_pipeline_reset() alone.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Fade-to-silence before disruptive work
//
// Arming the mute envelope does not make the wire silent: it advances only
// when a packet is processed, and its gain applies ahead of the per-output
// delay lines and output rings.  Disruptive brackets therefore wait on
// pipeline_fade_to_silence_poll(), which reports true only once every ring
// reader has played past the rendered zeros; when no producer is running (no
// packet will ever advance the envelope) it latches the envelope at zero
// instead.  Call paths, ordering against the DAC hardware mute, and the full
// design: Documentation/current_architecture.md "Preset-Switch Mute &
// Pipeline Reset" and Documentation/Features/silent_state_changes_spec.md.
// ---------------------------------------------------------------------------

// Soft-mute request refresh window, in rendered audio.  The waiter refreshes
// it every iteration; this only has to outlast the gap between the last
// refresh and prepare_pipeline_reset() taking ownership.  Kept short so a
// fade that is armed and then abandoned unmutes promptly.
#define PIPELINE_FADE_REQUEST_MS    40u
// Defensive cap on the whole settle (fade + drain), for a producer that
// stalls after being declared live.  Comfortably above the worst real case
// (8 ms fade + ~30 ms of queue + 42 ms of delay line).
#define PIPELINE_FADE_CAP_US    200000u
// A fade that has not been polled for this long belongs to an abandoned
// operation; the next poll starts a fresh one rather than inheriting its
// "already silent" verdict.
#define PIPELINE_FADE_STALE_US   50000u
// Floor on an operation's mute counter: outlasts packets produced between
// prepare_pipeline_reset() and the restart, so the envelope cannot fade back
// up inside the disruptive window.
#define PIPELINE_OP_MUTE_FLOOR_MS 24u

static uint64_t fade_last_poll_us = 0;
static uint64_t fade_start_us = 0;
static bool fade_drain_armed = false;
static uint64_t fade_drain_deadline_us = 0;   // nonzero: time-based drain (no slot enabled)
#define FADE_DRAIN_LEAD_FRAMES 256u           // covers the 96-frame ADAT output lead with margin
// Set when a settle has run to completion and cleared as soon as the envelope
// is seen above zero again.  Lets a nested or back-to-back prepare (a handler
// that runs process_type_switches() and then another bracket, say) skip a
// second fade+drain instead of paying the dwell again for a wire that is
// already silent.  Deliberately NOT inferred from the envelope alone: an
// envelope pinned at zero by a freshly armed mute (usb_audio.c's stream-restart
// re-arm) has not necessarily flushed the delay lines yet.
static bool pipeline_wire_silent = false;

// Discard the in-flight settle's progress (not the wire-silent latch, which
// tracks the state of the outputs rather than of any one operation).
static void pipeline_fade_reset(void) {
    fade_drain_armed = false;
    fade_last_poll_us = 0;
    fade_start_us = 0;
}

// True while something is actually feeding process_input_block(); mirrors the
// producer set the main loop services (and the generator's idle pump, which
// is what fills the rings when no source is streaming).  Public: the CS
// INPUT_LEVEL_MAX noun gates on it (peaks[] freezes when blocks stop).
bool pipeline_producer_is_streaming(void) {
    extern volatile bool sync_started;
    if (active_input_source == INPUT_SOURCE_USB && sync_started) return true;
    if (input_source_is_spdif(active_input_source) &&
        spdif_input_get_state() == SPDIF_INPUT_LOCKED) return true;
#if DSPI_RADIO
    if (active_input_source == INPUT_SOURCE_BLUETOOTH && bt_audio_live) return true;
#endif
#ifdef DSPI_AIRPLAY_INPUT
    if (INPUT_SOURCE_IS_WIFI(active_input_source) && wifi_input_live) return true;
#endif
    if (active_input_source == INPUT_SOURCE_I2S &&
        i2s_input_get_state() == I2S_INPUT_RUNNING) return true;
#if PICO_RP2350
    if (active_input_source == INPUT_SOURCE_ADAT &&
        adat_input_get_state() == ADAT_INPUT_LOCKED) return true;
#endif
    // The generator's idle pump counts only when it would actually run:
    // siggen_pump() refuses while a source change or type switch is in
    // flight, and (for non-USB sources) while preset_loading is set, since
    // that flag is those sources' prefill handshake.  Claiming it as a live
    // producer in those cases would leave the settle waiting for packets
    // that never come.
    if (siggen_running && !input_source_change_pending &&
        !output_type_switch_in_progress &&
        !(preset_loading && active_input_source != INPUT_SOURCE_USB)) return true;
    return false;
}

bool pipeline_input_is_live(void) {
    if (active_input_source == INPUT_SOURCE_USB && !siggen_running) return usb_audio_stream_active();
    return pipeline_producer_is_streaming();
}

// The settle outlasts the fade-in after a refill; the limit matches spdif_input_restarting().
#define INPUT_RESTART_SETTLE_US  200000u
#define INPUT_RESTART_LIMIT_US  3000000u

static struct {
    bool     active;
    bool     live;         // streaming since live_us
    uint8_t  source;
    uint32_t start_us;
    uint32_t live_us;
} input_restart;

// Only a playing input can drop out, so a source that had already stopped is not covered.
static void __attribute__((noinline)) input_restart_note(void) {
    if (!pipeline_input_is_live()) return;
    input_restart.source = active_input_source;
    input_restart.start_us = time_us_32();
    input_restart.live = false;
    input_restart.active = true;
}

bool pipeline_input_restarting(void) {
    if (!input_restart.active) return false;
    uint32_t now = time_us_32();
    if (!pipeline_input_is_live()) {
        input_restart.live = false;
    } else if (!input_restart.live) {
        input_restart.live = true;
        input_restart.live_us = now;
    }
    if (input_restart.source != active_input_source ||
        now - input_restart.start_us >= INPUT_RESTART_LIMIT_US ||
        (input_restart.live && now - input_restart.live_us >= INPUT_RESTART_SETTLE_US))
        input_restart.active = false;
    return input_restart.active;
}

// The limiter's delay can only appear or vanish in silence.  With packets
// flowing, hold the fade and let the pipeline switch once the rings are zero.
// With none (no producer, or USB flagged live but idle) switch directly.
#define LIMITER_ENGAGE_IDLE_US 50000u
static void limiter_engage_service(void) {
    static uint32_t last_count;
    static uint64_t last_packet_us, last_call_us;
    bool want = limiter_wants_engaged();
    uint64_t now = time_us_64();
    uint32_t count = limiter_packet_count();
    // A gap between calls is a blocked main loop, not an idle producer.
    bool stalled_here = (now - last_call_us) > 10000u;
    last_call_us = now;
    if (count != last_count || want == limiter_is_engaged() || stalled_here) {
        last_count = count;
        last_packet_us = now;
    }
    if (want == limiter_is_engaged()) return;
    if (!pipeline_producer_is_streaming() || (now - last_packet_us) > LIMITER_ENGAGE_IDLE_US) {
        limiter_force_engage(want);
        return;
    }
    if (limiter_switch_ready()) return;   // already silent: switches next packet
    uint32_t fs = audio_state.freq ? audio_state.freq : 48000u;
    pipeline_hold_soft_mute(samples_for_duration_ms(fs, PIPELINE_FADE_REQUEST_MS));
}

// One delivery pass over the active producer.  The main loop sets lock_gated so a
// clock-slave I2S input delivers only while LOCKED (pre-lock it would run at a
// foreign rate and drain the prefill's mute counter).  The reset spins clear it,
// so a fade completes on whatever still arrives.
static void RADIO_LOOP_RAM(pipeline_service_producer)(bool lock_gated) {
    input_delivery_mark();
    if (active_input_source == INPUT_SOURCE_USB) {
        usb_audio_drain_ring();
    } else if (input_source_is_spdif(active_input_source)) {
        spdif_input_poll();
#if DSPI_RADIO
    } else if (active_input_source == INPUT_SOURCE_BLUETOOTH) {
        bt_audio_deliver();
#endif
#ifdef DSPI_VBAN_INPUT
    } else if (INPUT_SOURCE_IS_WIFI(active_input_source)) {
        wl_wifi_deliver();
#elif defined(DSPI_AIRPLAY_INPUT)
    } else if (active_input_source == INPUT_SOURCE_AIRPLAY) {
        airplay_deliver();
#endif
#if PICO_RP2350
    } else if (active_input_source == INPUT_SOURCE_ADAT) {
        adat_input_poll();
#endif
    } else if (active_input_source == INPUT_SOURCE_I2S) {
        if (!lock_gated || i2s_clock_mode != I2S_CLOCK_MODE_SLAVE ||
            i2s_slave_get_state() == I2S_SLAVE_LOCKED)
            i2s_input_poll();
    }
    // Generator audio has to fade out like any other source, and the pump is
    // the only block source when no input is streaming.  No-op when idle.
    siggen_pump();
    // Every caller pumps, the blocking spins included: a producer that stalls in
    // one would otherwise replay the previous ring lap once fill + erase-ahead drain.
    output_rings_idle_pump();
}

static bool pipeline_fade_to_silence_poll(void) {
    const uint64_t now = time_us_64();
    if (fade_last_poll_us != 0 && (now - fade_last_poll_us) > PIPELINE_FADE_STALE_US) {
        pipeline_fade_reset();
    }
    if (fade_start_us == 0) fade_start_us = now;
    fade_last_poll_us = now;

    // Audio came back since the last completed settle: this fade starts over.
    if (!pipeline_mute_is_silent()) pipeline_wire_silent = false;

    uint32_t fs = audio_state.freq ? audio_state.freq : 48000u;
    pipeline_request_soft_mute(samples_for_duration_ms(fs, PIPELINE_FADE_REQUEST_MS));

    // Already silent all the way to the wire from an earlier settle.
    if (pipeline_wire_silent) return true;

    if (!pipeline_producer_is_streaming()) {
        // Nothing to fade, and no packet will arrive to advance the envelope.
        pipeline_latch_mute_silence();
        pipeline_wire_silent = true;
        return true;
    }

    // Defensive: a producer that was declared live but stopped delivering.
    if ((now - fade_start_us) > PIPELINE_FADE_CAP_US) {
        pipeline_latch_mute_silence();
        pipeline_wire_silent = true;
        return true;
    }

    if (!fade_drain_armed) {
        if (!pipeline_mute_is_silent()) return false;
        // The envelope reached zero; delay lines still hold pre-fade audio.
        output_rings_silence_mark_arm(pipeline_max_active_delay_samples());
        // No slot left to observe (all slip-stopped): ADAT may still play,
        // so wait the time a slot would have taken to play the mark out.
        fade_drain_deadline_us = 0;
        if (!output_rings_any_enabled() && output_rings_any_slip_stopped()) {
            uint32_t frames = output_ring_target_frames + output_ring_block_cap +
                              pipeline_max_active_delay_samples() + FADE_DRAIN_LEAD_FRAMES;
            fade_drain_deadline_us = now + (uint64_t)frames * 1000000u / fs + 1;
        }
        fade_drain_armed = true;
    }

    if (fade_drain_deadline_us ? now < fade_drain_deadline_us
                               : !output_rings_silence_mark_reached())
        return false;

    pipeline_latch_mute_silence();
    pipeline_wire_silent = true;
    return true;
}

// Blocking form of the fade: spin on the state machine while servicing the
// producer, so the packets the fade needs keep coming even though the main
// loop is not running.  Returns as soon as the wire is silent; immediate for
// callers that already settled and when no producer is running.  Bounded by
// PIPELINE_FADE_CAP_US.
static void pipeline_settle_to_silence(void) {
    while (!pipeline_fade_to_silence_poll()) {
        pipeline_service_producer(false);
        tight_loop_contents();
    }
}

// Phase 1: prepare for disruptive pipeline work.
// Order is load-bearing: fade the wire to observed silence first, fence the
// Core 1 EQ worker after the fade (the settle keeps dispatching EQ work),
// arm the operation's own mute, and only then assert the DAC hardware mute;
// an analog mute engaged before the digital fade completes truncates the
// ramp it exists to cover.  The matching fade back up is armed by
// complete_pipeline_reset() Phase 3.5; prefill-handshake paths fade up
// through the audio they prefill.  Full ordering rationale:
// Documentation/current_architecture.md "DAC Hardware Mute".
static void prepare_pipeline_reset(uint32_t mute_samples) {
    input_restart_note();
    pipeline_settle_to_silence();

    if (core1_mode == CORE1_MODE_EQ_WORKER) {
        while (core1_eq_work.work_ready && !core1_eq_work.work_done)
            tight_loop_contents();
        __dmb();
    }
    // Floor the operation's mute at the post-restart dwell.  The default
    // PRESET_MUTE_SAMPLES is ~5 ms of audio; if anything produces packets
    // between here and complete_pipeline_reset() (the flash bracket's settle
    // loop does), a counter that short expires mid-operation and the envelope
    // starts fading back up into the disruptive window.
    {
        uint32_t min_samples = samples_for_duration_ms(
            audio_state.freq ? audio_state.freq : 48000u,
            PIPELINE_OP_MUTE_FLOOR_MS);
        if (mute_samples < min_samples) mute_samples = min_samples;
    }
    preset_mute_counter = mute_samples;
    preset_loading = true;
    // Cancel any in-progress I2S/ADAT prefill: this disruptive op will
    // re-trigger the handshake via preset_loading once it completes. (No
    // effect on the SPDIF path, which manages spdif_prefilling at its own
    // call sites.)
    i2s_prefilling = false;
    adat_prefilling = false;
    __dmb();

    // preset_loading now owns the mute, so drop the fade request (it would
    // otherwise keep the envelope down for its full refresh window after the
    // operation) and clear the state machine for the next operation.  The
    // envelope itself stays latched at zero; the hand-off is seamless.
    pipeline_clear_soft_mute_request();
    pipeline_fade_reset();

    // Hardware mute after the digital fade, never before it: an analog mute
    // engaged while the signal is still at full level cuts the very ramp it
    // exists to cover, and the step reappears when the pin deasserts.
    dac_hw_mute_assert();

    // preset_loading must outlive any pending hardware-mute hold.  The soft
    // envelope (update_preset_mute_envelope) auto-clears preset_loading after
    // preset_mute_counter samples, and the SPDIF/ADAT/I2S-slave prefill
    // blocks gate their drain on dac_hw_mute_hold_elapsed() while their poll
    // keeps feeding the pipeline; after a fast re-lock (or a pin-swap input
    // restart) with a long configured hold, a small counter expires before
    // the drain is allowed to run, the prefill handshake never fires, and
    // dac_hw_mute_release() is never called: stuck mute.  So when a hold is
    // still pending here, floor the counter to outlast it (hold + margin for
    // the post-hold poll iterations).  Reachable only with a fresh hold: the
    // synchronous reset handlers pre-gate on pipeline_reset_ready(), so by
    // the time their body runs prepare, the hold has elapsed and this is
    // skipped — USB-path mute durations are unchanged.  The flash brackets
    // are covered separately: their settle loop waits the hold out before
    // the blackout when the source is streaming, and flash_program_staged()'s
    // trailing re-arm (flash_mute_hold_samples) applies this same floor for
    // the non-streaming case, where the hold is still pending at completion.
    if (!dac_hw_mute_hold_elapsed()) {
        uint32_t floor_samples = samples_for_duration_ms(
            audio_state.freq,
            (uint32_t)dac_hw_mute_hold_ms() + PRESET_MUTE_HOLD_MARGIN_MS);
        if (preset_mute_counter < floor_samples) {
            preset_mute_counter = floor_samples;
        }
    }
}

// Non-blocking pre-clock-stop barrier for the synchronous reset handlers.
//
// These handlers (preset load, factory reset, bulk params, rate change,
// stream restart, output-type switch, output-pin change, input source switch)
// stop the output
// clocks in the SAME main-loop iteration that they start — so they cannot
// busy-wait the DAC hardware-mute hold without stalling the loop (starving
// usb_audio_drain_ring() / SPDIF polling).  Instead each such handler gates
// its body on this helper:
//
//     if (some_pending && pipeline_reset_ready()) {
//         some_pending = false;
//         ... usb_audio_drain_ring(); prepare_pipeline_reset(N); ...
//         ... disruptive work + complete_pipeline_reset() ...
//     }
//
// While the hold has not elapsed the body is skipped and the pending flag is
// left set, so the main loop falls through and keeps servicing audio; the
// handler retries next iteration.  dac_hw_mute_assert() is idempotent (it does
// not re-arm/extend the hold once asserted), so calling the gate every
// iteration during the wait is safe and cheap and the deadline never slips.
// Returns true immediately when the feature is disabled or hold_ms == 0.
//
// IMPORTANT — the gate engages ONLY the DAC hardware mute, NOT the soft-mute
// flag (preset_loading).  preset_loading also triggers the SPDIF lock-
// acquisition block, which runs EARLIER in the main loop; if the gate held
// preset_loading true across the wait, that block would fire
// drain_and_disable_outputs() on the very iteration the hold elapses — before
// the handler body's complete_pipeline_reset() — leaving spdif_prefilling set
// so the prefill path re-enables a second time with no teardown between, which
// double-starts the SPDIF DMA and breaks inter-slot alignment.  By engaging
// only the hardware mute here, the body's own prepare_pipeline_reset() sets
// preset_loading at the proper time (right before teardown) exactly as it did
// before this feature, so the SPDIF block keeps its original ordering (it
// reacts on the NEXT iteration, after the body's complete).  The hardware mute
// alone is what must lead the clock-stop; every other output keeps playing
// until the body runs.  The body's prepare also fences Core 1 after the body's
// final usb_audio_drain_ring().  The body's complete_pipeline_reset() (or the
// SPDIF lock-block release) owns the matching dac_hw_mute_release().
//
// The gate runs in two stages.  Stage 1 fades the outputs to silence via
// pipeline_fade_to_silence_poll(), which uses its own mute request and so
// leaves preset_loading alone (the prefill-ordering argument above is
// unaffected); the handler body stays skipped, so the main loop keeps
// producing the packets the fade needs.  Stage 2 then asserts the DAC
// hardware mute and waits out its hold, so the analog ramp starts from
// silence.
static bool pipeline_reset_ready(void) {
    if (!pipeline_fade_to_silence_poll()) return false;
    dac_hw_mute_assert();
    return dac_hw_mute_hold_elapsed();
}

// Per-slot teardown: stop the SM and its free-running ring DMA, then reset the
// ring accounting so the next synchronized start begins at frame 0.  Core 1 is
// idle here (prepare_pipeline_reset waited for work_done); the SOF ISR's
// consumed read is made atomic inside the ring reset itself.
static void teardown_output_slot(int slot_idx) {
    extern uint8_t output_types[];
    extern audio_spdif_instance_t *spdif_instance_ptrs[];
    extern audio_i2s_instance_t *i2s_instance_ptrs[];

    if (output_types[slot_idx] == OUTPUT_TYPE_I2S) {
        audio_i2s_instance_t *inst = i2s_instance_ptrs[slot_idx];
        if (!inst || !inst->ring) return;

        // set_enabled(false) stops the SM and the free-running ring DMA;
        // an already-disabled instance has no DMA running.
        if (inst->enabled) audio_i2s_set_enabled(inst, false);
        i2s_reset_consumer_pipeline(inst);
    } else if (output_types[slot_idx] == OUTPUT_TYPE_PWM) {
        // Stops the FIFO DMA; the slice holds its duty until the next start.
        audio_pwm_instance_t *inst = pwm_instance_ptrs[slot_idx];
        if (!inst || !inst->ring) return;
        if (inst->enabled) audio_pwm_set_enabled(inst, false);
        audio_pwm_ring_reset(inst);
    } else {
        audio_spdif_instance_t *inst = spdif_instance_ptrs[slot_idx];
        if (!inst || !inst->ring) return;

        if (inst->enabled) audio_spdif_set_enabled(inst, false);
        spdif_reset_consumer_pipeline(inst);
    }
}

// In I2S clock-slave mode, gate the synchronized output start on an external
// LRCLK falling edge so the SPDIF-vs-I2S inter-slot offset is identical
// across every reset: SPDIF slots begin emitting sample 0 within nanoseconds
// of the gate edge (all priming is hoisted before the gate; only the
// pio_enable_sm_mask_in_sync write follows it), and the external-clock I2S
// program self-frames on the next falling edge, frame 0 already consumed by
// the prepare's OSR priming (i2s_extclk_prime), landing both types on the same
// sample index.  Bounded wait (worst case one frame period, 22.7 us at
// 44.1 kHz, plus margin); on timeout (external clocks absent) it just
// returns; the slave lock machinery re-runs the synchronized start when
// clocks return.  Callers skip the gate when no output slot is I2S (SPDIF
// inter-slot alignment needs only the mask start; input-to-output phase is
// not sample-indexed).  Called with interrupts disabled.
static void i2s_slave_gate_on_lrclk(void) {
    if (!i2s_slave_mode_active()) return;
    // Poll the pin the running RX session was patched with, not the live
    // global (they diverge briefly across a deferred BCK pin change).
    const uint lrclk = (uint)i2s_input_active_bck_pin() + 1;
    const uint64_t deadline = time_us_64() + 35;
    while (!gpio_get(lrclk)) { if (time_us_64() > deadline) return; }
    while (gpio_get(lrclk))  { if (time_us_64() > deadline) return; }
}

// Prepares the PWM slots for the synchronized start; returns the slice mask for
// start_output_slots_in_sync. *cold: a slot starts with its duty ramp (audio follows it).
static uint32_t pwm_prepare_for_sync_start(audio_pwm_instance_t *pwm_sync[], uint pwm_count,
                                           bool *cold) {
    if (cold) {
        *cold = false;
        for (uint i = 0; i < pwm_count; i++)
            if (pwm_sync[i]->freq && pwm_sync[i]->mode != AUDIO_PWM_MODE_RUN) *cold = true;
    }
    return pwm_count ? audio_pwm_enable_sync_prepare(pwm_sync, pwm_count) : 0;
}

// Start every prepared output slot SM in ONE pio_enable_sm_mask_in_sync
// write.  Shared by complete_pipeline_reset (Phase 2) and
// enable_outputs_in_sync; there is deliberately no other start path for
// output slots, so mixed-type start behavior cannot diverge again.
//
// Why one mask write: both output types live on PICO_AUDIO_SPDIF_PIO
// (asserted below), so a combined mask starts SPDIF and I2S SM clocks in
// the same sys_clk cycle AND resets their fractional clkdiv accumulators
// together.  The previous non-slave path issued two group starts
// (audio_spdif_enable_sync then audio_i2s_enable_sync) with the I2S DMA
// priming between them, which left a fixed few-microsecond inter-type
// start skew and unsynchronized divider phase at fractional rates.
// Single-type configs are unchanged (the mask degenerates to one group).
//
// In I2S clock-slave mode the write is additionally gated on an external
// LRCLK edge after both types are primed (only when an extclk I2S slot
// exists; up to ~35 us with IRQs off) so the gate-to-start latency cannot
// smear the extclk slots' one-frame (primed) discard across a frame boundary
// at 96 kHz.
//
// Caller must hold interrupts disabled across this call: the DMAs primed
// by the prepare calls sit stalled against their stopped SMs (the 8-word
// PIO TX FIFO absorbs the head of the transfer). No ISR that reads or
// writes ring state (SOF consumed read, stall alarm) may run between prime
// and start, or one type can start a frame off the other.
// PWM slices are prepared by pwm_prepare_for_sync_start() before the
// interrupts-off section and enabled by one store right after the PIO mask write.
static void start_output_slots_in_sync(audio_spdif_instance_t *spdif_sync[], uint spdif_count,
                                       audio_i2s_instance_t *i2s_sync[], uint i2s_count,
                                       uint32_t pwm_mask) {
    uint32_t mask = 0;
    PIO out_pio = NULL;
    if (spdif_count) {
        mask |= audio_spdif_enable_sync_prepare(spdif_sync, spdif_count);
        out_pio = spdif_sync[0]->pio;
    }
    if (i2s_count) {
        assert(!out_pio || i2s_sync[0]->pio == out_pio);
        mask |= audio_i2s_enable_sync_prepare(i2s_sync, i2s_count);
        out_pio = i2s_sync[0]->pio;
    }
    if (i2s_count && i2s_slave_mode_active()) i2s_slave_gate_on_lrclk();
    if (mask) pio_enable_sm_mask_in_sync(out_pio, mask);
    if (pwm_mask) audio_pwm_enable_sync_start(pwm_mask);
}

// Three-phase pipeline reset.  The IRQ-disabled critical section in
// Phase 2 is intentionally tiny; only the synchronized PIO SM start
// needs atomicity (preserves CLAUDE.md's slot-alignment invariant).
// Phase 1 (per-slot teardown) and Phase 3 (USB feedback reset) run with
// interrupts enabled.
//
// Why keep blackout small: USB audio class ISRs continue to drain
// packets into the audio_ring throughout Phase 1, eliminating a ~1 ms
// USB starvation window that previously compounded the audible I2S DAC
// click on input-source switches.
//
// Phase 2's save_and_disable_interrupts wraps the prime-and-start helper
// (start_output_slots_in_sync); see its comment for why prime and start
// must be atomic.  Do NOT shrink this critical section; the regression
// would only surface on installations actually running both output types.
//
// KNOWN RACE (B1, lg_sound_sync-style benign): Phase 3's
// reset_usb_feedback_loop() performs ~8 non-atomic field writes to
// fb_ctrl, which the SOF ISR reads/writes every 1 ms.  An SOF firing
// mid-reset can observe a transiently inconsistent fb_ctrl struct
// (e.g. rate_valid=true with stale last_total_words) and compute a
// garbage delta.  Impact is bounded by FB_OUTER_CLAMP_Q16: at most one
// wire-feedback packet (1 ms) is off by ±1 sample/frame — well within
// the UAC1 host's normal jitter envelope.  Verified inaudible in
// listening tests.  Moving Phase 3 back inside the Phase 2 bracket
// would close the race (cost: ~8 extra stores in the IRQ-disabled
// section).  Left outside intentionally to keep blackout minimal; if
// fb_ctrl gains additional writers or the clamps are tightened, this
// decision should be revisited.
static void complete_pipeline_reset(void) {
    extern uint8_t output_types[];
    extern audio_spdif_instance_t *spdif_instance_ptrs[];
    extern audio_i2s_instance_t *i2s_instance_ptrs[];

    audio_spdif_instance_t *spdif_sync[NUM_SPDIF_INSTANCES];
    audio_i2s_instance_t *i2s_sync[NUM_SPDIF_INSTANCES];
    audio_pwm_instance_t *pwm_sync[NUM_SPDIF_INSTANCES];
    uint spdif_count = 0;
    uint i2s_count = 0;
    uint pwm_count = 0;

#if PICO_RP2350
    upmix_hard_park();   // spec 6.4: pipeline-forced parks are hard
#endif

    // Phase 1: per-slot teardown — interrupts enabled.
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        teardown_output_slot(i);
        if (output_types[i] == OUTPUT_TYPE_I2S) {
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (inst && inst->ring) i2s_sync[i2s_count++] = inst;
        } else if (output_types[i] == OUTPUT_TYPE_PWM) {
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (inst && inst->ring) pwm_sync[pwm_count++] = inst;
        } else {
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (inst && inst->ring) spdif_sync[spdif_count++] = inst;
        }
    }

    // PWM prepare spins out a pump pass and fills the pulse FIFOs, so it runs
    // with interrupts on; the pump keeps a frozen slice's FIFO current meanwhile.
    bool pwm_cold = false;
    uint32_t pwm_mask = pwm_prepare_for_sync_start(pwm_sync, pwm_count, &pwm_cold);

    // Phase 2: tiny IRQ-disabled section; synchronized single-mask PIO
    // start for every slot of both types (see start_output_slots_in_sync).
    uint32_t flags = save_and_disable_interrupts();
    start_output_slots_in_sync(spdif_sync, spdif_count, i2s_sync, i2s_count, pwm_mask);
    restore_interrupts(flags);

    // Phase 3: USB feedback reset.  See B1 note in block comment above
    // for the (bounded) race with the SOF ISR.
    reset_usb_feedback_loop();

    // Phase 3.5: arm the fade back up.  Hold the envelope at zero until the
    // restarted rings reach their target fill and the DAC mute pin deasserts;
    // a ramp that starts earlier completes under the analog mute (see
    // current_architecture.md "Preset-Switch Mute", fade back up).
    // Floor only, never a shortening: the prefill handshakes own their own
    // unmute, and the flash bracket's longer window is left intact.  Without
    // preset_loading set (a completion with no matching prepare) the dwell
    // goes through the fade request, which cannot be mistaken for a
    // prefill-handshake signal.
    {
        uint32_t fs = audio_state.freq ? audio_state.freq : 48000u;
        uint32_t dwell = output_ring_target_frames +
            samples_for_duration_ms(fs, (uint32_t)dac_hw_mute_release_ms());
        // A cold PWM slot plays its duty ramp first; every slot unmutes after it together.
        if (pwm_cold) dwell += samples_for_duration_ms(fs, AUDIO_PWM_RAMP_MS);
        if (preset_loading) {
            if (preset_mute_counter < dwell) preset_mute_counter = dwell;
        } else {
            pipeline_request_soft_mute(dwell);
        }
    }

    // Phase 4: begin hardware-mute release.  Order is critical: clocks
    // must be running (Phase 2 completed) BEFORE the mute pin deasserts.
    // If release_ms > 0, dac_hw_mute_release() leaves the pin asserted
    // and returns; dac_hw_mute_tick() deasserts it later so the input
    // pipeline keeps draining while the DAC remains muted.
    //
    // EXCEPTION: I2S, SPDIF, or ADAT input with a pending prefill
    // (preset_loading still set): the main-loop prefill block for that source
    // (gated on preset_loading) will DRAIN and disable the outputs again after
    // this returns, then re-enable in sync and own the release (right after its
    // enable_outputs_in_sync()).  Releasing here would un-mute before that
    // drain stops the clocks, and with the default release_ms == 0 the pin
    // deasserts immediately, so the clock-stop click is fully exposed.  Defer
    // to the prefill block in those cases.  (USB has no such prefill drain,
    // so it releases here as before.  The prefill blocks always run while
    // their source is active and preset_loading is set; SPDIF and ADAT hold
    // the mute until lock, which is the intended mute-until-lock behavior, so
    // the mute is never left stuck asserted.  INPUT_SOURCE_ADAT is defined on
    // both platforms but never active on RP2040, so no #if is needed.)
    // input_source_is_spdif() matches the prefill block's own gate, covering
    // SPDIF inputs 2/3 as well; a bare == INPUT_SOURCE_SPDIF here once left
    // those two sources releasing early through this same path.
    if (!(preset_loading &&
          (active_input_source == INPUT_SOURCE_I2S ||
           input_source_is_spdif(active_input_source) || SRC_IS_WL(active_input_source) ||
           active_input_source == INPUT_SOURCE_ADAT))) {
        dac_hw_mute_release();
    }

    // Phase 5: re-phase a slave-role I2S input.  The synchronized start in
    // Phase 2 rewinds the I2S TX clock master to its PIO entry point, which
    // resets LRCLK phase under a running slave input SM; without a resync
    // the input would misframe and swap L/R permanently.  No-op unless the
    // input is RUNNING in the slave role.
    i2s_input_resync();

#if PICO_RP2350
    // Phase 6: restart the ADAT bulk output against current config.  ADAT is
    // deliberately NOT in the Phase 2 sync start: its alignment comes from
    // stream tracking behind a fixed silence cushion, so restarting it here
    // re-establishes the constant ADAT-to-slot offset each epoch without
    // widening the IRQ-disabled section.
    adat_output_resync();
#endif
}

// Disable all outputs, stop their DMA and reset their rings. Outputs stay
// disabled so the rings can be prefilled before starting playback.
// Counterpart: enable_outputs_in_sync().
//
// Like complete_pipeline_reset(), runs the per-slot teardown with main
// interrupts ENABLED — see teardown_output_slot() for the safety argument.
static void drain_and_disable_outputs(void) {
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        teardown_output_slot(i);
    }
#if PICO_RP2350
    adat_output_stream_stop();
#endif
}

// Enable all outputs in sync. Call after consumer buffers have been prefilled.
// Counterpart: drain_and_disable_outputs().
static void enable_outputs_in_sync(void) {
    extern uint8_t output_types[];
    extern audio_spdif_instance_t *spdif_instance_ptrs[];
    extern audio_i2s_instance_t *i2s_instance_ptrs[];

    audio_spdif_instance_t *spdif_sync[NUM_SPDIF_INSTANCES];
    audio_i2s_instance_t *i2s_sync[NUM_SPDIF_INSTANCES];
    audio_pwm_instance_t *pwm_sync[NUM_SPDIF_INSTANCES];
    uint spdif_count = 0;
    uint i2s_count = 0;
    uint pwm_count = 0;

    // PWM prepare runs with interrupts on (see complete_pipeline_reset).
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
        if (output_types[i] == OUTPUT_TYPE_PWM && inst && inst->ring) pwm_sync[pwm_count++] = inst;
    }
    uint32_t pwm_mask = pwm_prepare_for_sync_start(pwm_sync, pwm_count, NULL);

    uint32_t flags = save_and_disable_interrupts();

    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (output_types[i] == OUTPUT_TYPE_I2S) {
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (inst && inst->ring) i2s_sync[i2s_count++] = inst;
        } else if (output_types[i] != OUTPUT_TYPE_PWM) {
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (inst && inst->ring) spdif_sync[spdif_count++] = inst;
        }
    }

    // Synchronized single-mask start for both types; slave-mode LRCLK
    // gating is handled inside (see start_output_slots_in_sync).
    start_output_slots_in_sync(spdif_sync, spdif_count, i2s_sync, i2s_count, pwm_mask);

    restore_interrupts(flags);

    // Re-phase a slave-role I2S input after the TX master restart (see
    // complete_pipeline_reset Phase 5 for the rationale)
    i2s_input_resync();

#if PICO_RP2350
    adat_output_resync();
#endif
}

// Flash writes stall the main loop for tens of milliseconds.  Bracket every
// deferred flash write with these helpers so audio always resumes from a
// deterministic, synchronized state.
//
// Additional anti-pop handling:
//  1) Use a rate-aware mute window (ms-based, not fixed sample count).
//  2) Allow a short pre-flash settle period so muted packets are actually
//     rendered to the outputs before interrupts are blacked out by flash ops.
// Settle must exceed envelope ramp (~8ms) + consumer pipeline drain (~16ms @ 48kHz).
// Premute must exceed settle + flash write (~45ms) + margin so the mute counter
// never expires before the pipeline is reset.  A configured DAC hardware-mute
// hold above ~75 ms burns through this while the settle loop services the
// input, but flash_program_staged()'s trailing re-arm restores preset_loading
// after every write (with the pending-hold floor from flash_mute_hold_samples),
// so the completion path always sees the flag set regardless of hold length.
#define FLASH_WRITE_PREMUTE_MS       120u
#define FLASH_WRITE_FADE_SETTLE_US   30000u

static uint32_t samples_for_duration_ms(uint32_t sample_rate_hz, uint32_t duration_ms) {
    uint64_t samples = ((uint64_t)sample_rate_hz * (uint64_t)duration_ms + 999u) / 1000u;
    if (samples < PRESET_MUTE_SAMPLES) samples = PRESET_MUTE_SAMPLES;
    if (samples > UINT32_MAX) samples = UINT32_MAX;
    return (uint32_t)samples;
}

// Tracks whether prepare_flash_write_operation() tore down SPDIF RX and
// therefore owes complete_flash_write_operation_full() a restart.
// Static file-scope; flash operations are serialized via the main loop.
static bool spdif_suspended_for_flash = false;

// Same contract for I2S input.
static bool i2s_suspended_for_flash = false;

static void prepare_flash_write_operation(void) {
    // Drain the current input source once before the mute engages so the
    // envelope starts from the freshest possible state.
    pipeline_service_producer(false);

    prepare_pipeline_reset(samples_for_duration_ms(audio_state.freq,
                                                   FLASH_WRITE_PREMUTE_MS));

    // The fade already ran inside prepare_pipeline_reset(); this loop does
    // not own it.  It keeps the output rings topped up with muted samples
    // right up to the blackout and absorbs the DAC hardware-mute hold so the
    // DAC has its full ramp time before the window.  Skipped when nothing
    // streams: no audio, so no hold to honor.
    if (pipeline_producer_is_streaming()) {
        uint64_t start_us = time_us_64();
        while ((time_us_64() - start_us) < FLASH_WRITE_FADE_SETTLE_US
               || !dac_hw_mute_hold_elapsed()) {
            pipeline_service_producer(false);
            tight_loop_contents();
        }
    }

    // Final flush just before the ~45 ms flash blackout.  For USB, drain
    // any residuals from the ring.
    if (active_input_source == INPUT_SOURCE_USB) {
        usb_audio_drain_ring();
    }

    // For SPDIF: fully tear down the RX pipeline before the flash blackout.
    // The alternative (keeping SPDIF RX running while IRQs are disabled for
    // ~45 ms × N flash writes) causes decode-timeout alarms to fire on the
    // blackout edge, tearing down DMA/PIO asynchronously while preset_save
    // is between its two flash writes.  That race crashes the core.  Stop
    // cleanly here; complete_flash_write_operation_*() restarts.
    if (input_source_is_spdif(active_input_source) &&
        spdif_input_get_state() != SPDIF_INPUT_INACTIVE) {
        spdif_input_suspend();
        spdif_prefilling = false;
        spdif_suspended_for_flash = true;
    }
    // The wireless inputs have no receiver to stop. Bluetooth's playout discards what it holds and fills
    // again once the phone's backlog has landed; AirPlay's plays silence. The handshake reruns after.
    WL_FLASH_RESTART();

    // For I2S: stop before the blackout too.  The ring DMA itself is
    // IRQ-less and would survive, but on resume the accumulated backlog
    // and a slave SM that free-ran against stalled consumers are simpler
    // to reason about as a clean stop/restart, matching the SPDIF pattern.
    if (active_input_source == INPUT_SOURCE_I2S &&
        i2s_input_get_state() != I2S_INPUT_INACTIVE) {
        i2s_input_stop();
        i2s_suspended_for_flash = true;
    }

    // ADAT is deliberately NOT stopped for the blackout: its RX is an
    // IRQ-less free-running DMA ring (no decode-timeout alarms to race the
    // blackout edge, unlike SPDIF), and the software poll re-acquires frame
    // sync after the ring laps.  preset_loading is still set from
    // prepare_pipeline_reset() above, so the main-loop ADAT lock block
    // re-runs the drain/prefill/enable handshake once LOCKED returns.

    // Last step: one full ring of framed silence covers the main loop until
    // the flash primitives open their stall bracket.
    output_rings_stamp_silence_ahead();
}

// Restart SPDIF RX if prepare_flash_write_operation() tore it down, so
// every flash op symmetrically restarts what it suspended.
static void resume_spdif_after_flash(void) {
    if (!spdif_suspended_for_flash) return;
    spdif_suspended_for_flash = false;

    // If the active source changed during the flash write (e.g. preset load
    // that carries USB as the input source), don't restart — the pending
    // input_source_change_pending handler would immediately stop it again.
    if (!input_source_is_spdif(active_input_source)) return;
    if (input_source_change_pending) return;

    // preset_loading=true is still set from prepare_pipeline_reset(); the
    // main loop's SPDIF lock-acquisition block will fire when lock returns
    // and run the normal drain+prefill handshake.
    spdif_input_start();
}

// Restart I2S input if prepare_flash_write_operation() tore it down.  Same
// symmetry contract as resume_spdif_after_flash().
static void resume_i2s_after_flash(void) {
    if (!i2s_suspended_for_flash) return;
    i2s_suspended_for_flash = false;

    if (active_input_source != INPUT_SOURCE_I2S) return;
    if (input_source_change_pending) return;

    i2s_input_start(i2s_input_should_be_master());
}

// Completion path for EVERY runtime flash write: drain/restart all output
// consumer pipelines and reset feedback state via complete_pipeline_reset(),
// or hand the equivalent synchronized restart to the active input's own
// prefill/re-lock handshake (SPDIF/I2S/ADAT).
//
// Do not reintroduce a lighter completion that skips the restart: a
// metadata-only "light" path once resumed halted clocks mid-frame and left
// BCK-PLL DACs (PCM5102 with SCK grounded) persistently mis-locked in the
// field.  The clocks no longer halt (selective blackout), but this unified
// completion is still what refills the drained rings from a deterministic
// synchronized state and is the shared owner of the feedback reset and the
// DAC mute release; dropping the restart for topology-unchanged writes is
// the separate no-teardown-completions work.  Full history and rationale:
// Documentation/current_architecture.md "Flash Operation Safety".
// Input half of the flash completion, shared with callers whose own
// output transition already did the synchronized restart.
static void complete_flash_write_resume_inputs(void) {
    // Restart SPDIF RX if prepare_flash_write_operation() suspended it.
    // The lock-acquisition block in the main loop will drain outputs and
    // run the prefill handshake once RX re-locks.
    resume_spdif_after_flash();

    // Restart I2S input likewise.  Unlike SPDIF it has no lock handshake:
    // the input falls through to complete_pipeline_reset() (the
    // non-SPDIF branch), whose trailing i2s_input_resync() re-phases a
    // slave against the freshly restarted TX master.
    resume_i2s_after_flash();
}

static void complete_flash_write_operation_full(void) {
    complete_flash_write_resume_inputs();

    if (input_source_is_spdif(active_input_source) || SRC_IS_WL(active_input_source)) {
        // For SPDIF (and Bluetooth) input the lock-acquisition prefill path owns the
        // synchronized restart and the DAC mute release once RX re-locks; a
        // reset here would only be undone by it.  The hardware mute stays
        // asserted until then.
        reset_usb_feedback_loop();
        return;
    }

    // USB input: feedback loop and USB ring handle blackout recovery; a full
    // pipeline reset is safe and keeps inter-slot phase synchronized.
    complete_pipeline_reset();
}

void core0_init() {
#if DSPI_RADIO
    // GPIO 23 and 25 are WL_REG_ON and radio CS on a W board; the LED is radio GPIO 0.
    // The bus program loads at PIO1 offset 0 before any receiver program can.
    if (wireless_present()) {
        wireless_claim_pio();
    } else {
        gpio_init(25); gpio_set_dir(25, GPIO_OUT);
    }
#else
    // LED setup
    gpio_init(25); gpio_set_dir(25, GPIO_OUT);
#endif

#if PICO_RP2350
    // Enable flush-to-zero and default-NaN for audio processing.
    // Prevents denormal performance penalty in SVF/biquad state decay.
    {
        uint32_t fpscr;
        __asm__ volatile("vmrs %0, fpscr" : "=r"(fpscr));
        fpscr |= (1 << 24) | (1 << 25);  // FZ + DN bits
        __asm__ volatile("vmsr fpscr, %0" : : "r"(fpscr));
    }

    // RP2350: 307.2MHz (VCO 1536 / 5 / 1) — integer SPDIF/I2S dividers at 48kHz
    vreg_set_voltage(VREG_VOLTAGE_1_15);
    busy_wait_ms(10);

    if (!set_sys_clock_hz(307200000, false)) {
        set_sys_clock_hz(150000000, false);
    }

    // Drop flash clock from ROM default (~102 MHz) to sys_clk/6 ≈ 51.2 MHz
    // for parity with RP2040.  Subsequent flash ops go through the wrappers
    // in flash_clkdiv.c which restore this after each erase/program.
    dspi_flash_apply_clkdiv();
#else
    vreg_set_voltage(VREG_VOLTAGE_1_15);
    busy_wait_ms(10);
    // 307.2MHz -> VCO 1536 MHz / 5 / 1 — integer SPDIF/I2S dividers at 48kHz
    set_sys_clock_pll(1536000000, 5, 1);
#endif

#if !DSPI_RADIO
    gpio_init(23); gpio_set_dir(23, GPIO_OUT); gpio_put(23, 1);
#else
    if (!wireless_present()) { gpio_init(23); gpio_set_dir(23, GPIO_OUT); gpio_put(23, 1); }
#endif

    pico_get_unique_board_id_string(usb_descriptor_str_serial, 17);

    bus_ctrl_hw->priority = BUSCTRL_BUS_PRIORITY_DMA_W_BITS | BUSCTRL_BUS_PRIORITY_DMA_R_BITS;

    // Soft VCXO (system PLL trim): claims its explicit DMA channels, DMA
    // timer 0 and PWM pacer slice before any dynamic DMA claims below.
    soft_vcxo_init();

    // Claim the output-ring stall alarm before any flash write can open a
    // stall bracket.
    output_rings_stall_init();

    // Bench clock/audio-path diagnostics: enable the TX starvation monitors
    // and seed the timing baselines.  No-op when DSPI_CLOCK_DIAG is 0.
    clock_diag_init();

    // Live latency state for the default option until the stored one loads
    // (after preset_boot_load below); nothing streams before then.
    output_latency_apply(48000u, INPUT_SOURCE_USB);

    // SPDIF claims fixed DMA channels (channel == slot index), so it must init
    // before anything that calls dma_claim_unused_channel().
    usb_sound_card_init();
#if DSPI_RADIO
    if (wireless_present()) wireless_claim_dma();
#endif

#if PICO_RP2350
    // Templates only, no hardware; must precede the first adat_output_resync()
    // (reachable via process_type_switches -> complete_pipeline_reset below).
    adat_output_init();
    adat_input_init();
#endif

    // Initialize feedback controller and nominal rate
    fb_ctrl_init(&fb_ctrl);
    nominal_feedback_10_14 = ((uint64_t)audio_state.freq << 14) / 1000;
    feedback_10_14 = nominal_feedback_10_14;

    // Load preset from flash.  Always selects a preset (factory defaults if
    // the target slot is empty).  Migrates legacy data on first boot.
    // Nothing else can own the region before the transports start below.
    bool boot_flash = transient_region_flash_acquire();
#if DSPI_RADIO
    // A boot preset saved on Bluetooth is dropped unless the sink enable is known first.
    if (wireless_present()) wireless_boot_config();
#endif
    preset_boot_load();
    status_led_boot(preset_get_status_led_mode());
    if (boot_flash) transient_region_flash_release();
    output_latency_request(preset_get_output_latency());
    output_latency_apply(48000u, active_input_source);

    {
        uint32_t flags = save_and_disable_interrupts();
        dsp_recalculate_all_filters(48000.0f);
        dsp_update_delay_samples(48000.0f);
        restore_interrupts(flags);

        // Apply output types and pins from the preset (before Core 1 starts).
        // usb_sound_card_init() created every slot as SPDIF on the default
        // pins and set MCK up on its default pin; this also syncs MCK.
        {
            uint8_t boot_live_types[NUM_SPDIF_INSTANCES];
            for (int i = 0; i < NUM_SPDIF_INSTANCES; i++)
                boot_live_types[i] = OUTPUT_TYPE_SPDIF;
            apply_restored_outputs(boot_live_types);
        }
    }

    // DAC hardware mute init: after preset_boot_load() (its config lives in
    // dir_cache) and after the output pins settle, so no slot release can
    // take back a GPIO this claims.
    {
        DacHwMuteConfig hw;
        preset_get_dac_hw_mute(&hw);
        // Judged against the IO just restored; a clash leaves the mute off and its pin stored.
        if (hw.enabled && dac_hw_mute_validate(&hw) != PIN_CONFIG_SUCCESS) hw.enabled = 0;
        dac_hw_mute_init(&hw);
    }

#if PICO_RP2350
    // Start the ADAT bulk output if the loaded config enables it.  Boot paths
    // that ran complete_pipeline_reset() above already did this; idempotent.
    adat_output_resync();
#endif

    // Published before audio starts (uses loaded or default params)
    loudness_update_now(loudness_enabled, effective_vol_index,
                        loudness_ref_spl, loudness_intensity_pct, loudness_treble_enabled, 48000.0f);

    // Initial volume leveller setup (uses loaded or default params)
    leveller_compute_coefficients(&leveller_coeffs, (const LevellerConfig *)&leveller_config, 48000.0f);
    leveller_reset_state(&leveller_state);
    leveller_bypassed = !leveller_config.enabled;

    // Initial psychoacoustic bass setup (uses loaded or default params)
    psybass_apply_config((const PsybassConfig *)&psybass_config, 48000.0f);

    // Initial subharmonic synthesizer setup (uses loaded or default params)
    subharm_apply_config((const SubharmConfig *)&subharm_config, 48000.0f);

    // Initial tube preamp setup (uses loaded or default params)
    tube_apply_config((const TubeConfig *)&tube_config, 48000.0f);

    // Initial spatializer setup (uses loaded or default params)
    spatial_apply_config(48000.0f);

    // Initial tone setup: publishes the loaded settings without a glide
    tone_settings_loaded();
    tone_service(48000.0f);

    // Initial output limiter setup; the delay engages via the main loop.
    limiter_apply_config(48000.0f);

#if PICO_RP2350
    // Initial upmixer setup (uses loaded or default params)
    upmix_apply_profiles(48000.0f);
#endif

    // Initial Core 1 mode from output enables (may have been loaded from flash)
    core1_mode = derive_core1_mode();
    multicore_launch_core1(core1_worker_launch);

    // Initialize SPDIF RX subsystem (no PIO/DMA resources claimed yet)
    spdif_input_init();

    // Initialize I2S RX subsystem (no PIO/DMA resources claimed yet)
    i2s_input_init();

    // Initialize the LG Sound Sync state machine.  Must come AFTER
    // preset_boot_load() (which sets s_enabled from the loaded slot via
    // apply_slot_to_live → lg_sound_sync_set_enabled) so the streaks/
    // last-decoded fields are zeroed without clobbering the just-loaded
    // user preference.  s_enabled is intentionally not reset here.
    //
    // Note on notification ordering: any notify_param_write() calls
    // emitted from preset_boot_load()'s apply path land in the still-
    // zeroed notify ring before notify_init() runs, then are silently
    // discarded when notify_init() resets head/tail. This is the
    // established pattern (every per-preset setting has the same
    // shape) and is benign — the post-init shadow is rebaselined
    // from final live state via bulk_params_collect, so the host
    // never sees a stale value. If a future change moves any
    // ring-consumer to run before notify_init(), preset_boot_load()
    // should be wrapped in notify_begin_bulk(PARAM_SRC_PRESET) to
    // collapse the otherwise-many discarded entries into one tagged
    // BULK_INVALIDATED. */
    lg_sound_sync_init();

    // If the loaded preset has SPDIF as input source, start RX hardware.
    // Output remains muted until lock is acquired (handled in main loop).
    //
    // IMPORTANT: prepare_pipeline_reset() must run BEFORE spdif_input_start()
    // here so preset_loading=true is set when the lock-acquisition block
    // (line ~834) evaluates on the first post-lock main-loop iteration.
    // Without this, the block's precondition (`preset_loading && !prefilling`)
    // is never satisfied, so drain_and_disable_outputs() → prefill →
    // enable_outputs_in_sync() never runs; outputs instead stream from
    // whatever fill state usb_sound_card_init() left behind, producing the
    // "feedback targeting lower fill" asymmetry between boot-with-SPDIF and
    // the runtime USB→SPDIF switch.  The runtime path already calls this;
    // boot was the odd one out.
    // Only the switch handler writes the source, so it is USB here; should that
    // change, hand USB's arena claim over before a receiver start panics on it.
    if (active_input_source != INPUT_SOURCE_USB) usb_audio_arena_release();
    if (input_source_is_spdif(active_input_source)) {
        prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
        spdif_input_start();
#if DSPI_RADIO
    } else if (active_input_source == INPUT_SOURCE_BLUETOOTH) {
        prepare_pipeline_reset(PRESET_MUTE_SAMPLES);   // muted until the playout is ready
        bt_audio_select();
#endif
#ifdef DSPI_AIRPLAY_INPUT
    } else if (active_input_source == INPUT_SOURCE_AIRPLAY) {
        prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
        airplay_select();
#endif
#ifdef DSPI_VBAN_INPUT
    } else if (active_input_source == INPUT_SOURCE_VBAN) {
        prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
        vban_select();
#endif
    } else if (active_input_source == INPUT_SOURCE_I2S) {
        // Defensive parity with the SPDIF branch.  In practice
        // apply_slot_to_live() defers the source via
        // input_source_change_pending, so boot-into-I2S normally runs
        // through the main-loop switch handler instead; this covers any
        // path that sets the source directly before we get here.
        //
        // Bring up the input with the rate applied but outputs left muted;
        // the main-loop I2S block prefills the rings to the target then enables in
        // sync (same handshake as the runtime switch).
        prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
        i2s_input_bringup_prefill();
    }
#if PICO_RP2350
    else if (active_input_source == INPUT_SOURCE_ADAT) {
        // Same parity for boot-into-ADAT: outputs stay muted until the
        // receiver locks; the main-loop ADAT block owns drain/prefill/enable.
        prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
        // Master mode: the device is the rate authority (shared with I2S
        // master mode); apply the selected rate before starting.  Slave mode
        // detects the wire rate and arms its own change after lock.
        if (adat_clock_mode == ADAT_CLOCK_MODE_MASTER &&
            i2s_input_rate != audio_state.freq) {
            perform_rate_change(i2s_input_rate, true);
            dsp_update_delay_samples((float)i2s_input_rate);
        }
        adat_input_start();
    }
#endif

    // Baseline the notification shadow from the fully-initialised live state.
    // Must come after preset_boot_load() / apply_factory_defaults() so any
    // subsequent param_write call sees a truthful baseline and only emits
    // notifications on real changes.
    notify_init();

    // External control interfaces (UART / I2C target).  Deliberately last:
    // after preset_boot_load() (persisted config available), after every
    // audio pin claim above (a stored control config whose pins now collide
    // is quietly kept down, visible via XPORT.STATUS), and
    // after notify_init() so the UART bring-up's notify-consumer activation
    // is not wiped by the consumer-table reset.  Both interfaces ship
    // disabled.
    {
        UartCtrlConfig ucfg;
        I2cCtrlConfig  icfg;
        preset_get_ctrl_iface(&ucfg, &icfg);
        // Record the boot validation results so XPORT.STATUS is
        // truthful when a stored config's pins now collide (live stays 0).
        ctrl_uart_last_status = uart_ctrl_init(&ucfg);
        ctrl_i2c_last_status  = i2c_ctrl_init(&icfg);
    }

    // Control Surfaces (physical controls/indicators on user GPIOs).  Last of
    // all: after every other pin claim (a stored binding whose pins now
    // collide is kept down, visible via CS.STATUS) and after
    // notify_init so its dispatched writes notify normally.  Pot/switch
    // boot-sync dispatches fire from the first main-loop ticks, not here.
    control_surfaces_init();
    rta_init();
#if DSPI_RADIO
    // After preset_boot_load() so no boot-time flash write can overlap the blob upload.
    if (wireless_present()) wireless_init();
#endif
}

// Store one band and publish its coefficients.  p.channel and p.band are already valid.
static void eq_band_apply(EqParamPacket p, uint16_t qpx) {
    bool is_xover = (p.band >= XOVER_BAND_BASE &&
                     p.band < (XOVER_BAND_BASE + MAX_XOVER_BANDS));
    uint8_t local = is_xover ? (uint8_t)(p.band - XOVER_BAND_BASE) : p.band;

    if (is_xover) {
        xover_recipes[p.channel][local] = p;
        // Notification offset points into the WireCrossoverConfig
        // section, NOT eq[].  Apps receiving PARAM_CHANGED can
        // distinguish the section by offset; bulk readers see the
        // same byte position they got from STORE.ALL_PARAMS.
        WireBandParams wbp;
        memset(&wbp, 0, sizeof(wbp));
        wbp.type    = (uint8_t)p.type;
        wbp.bypass  = (p.bypass == 1) ? 1 : 0;
        wbp.freq    = p.freq;
        wbp.q       = p.Q;
        wbp.gain_db = p.gain_db;
        uint16_t off = (uint16_t)(offsetof(WireBulkParams, crossovers)
            + offsetof(WireCrossoverConfig, bands)
            + ((uint16_t)p.channel * WIRE_MAX_XOVER_BANDS + local) * sizeof(WireBandParams));
        notify_param_write(off, sizeof(WireBandParams), &wbp);
    } else {
        // Store the LT target Qp before filter_recipes so it is in
        // place ahead of the dsp_compute_coefficients call below.
        peq_qp_x512[p.channel][p.band] = qpx;
        filter_recipes[p.channel][p.band] = p;
        WireBandParams wbp;
        memset(&wbp, 0, sizeof(wbp));
        wbp.type    = (uint8_t)p.type;
        wbp.bypass  = (p.bypass == 1) ? 1 : 0;
        wbp.freq    = p.freq;
        wbp.q       = p.Q;
        wbp.gain_db = p.gain_db;
        // LT bands carry Qp (Q*512, LE) in the otherwise-zero reserved
        // bytes so notification readers can recover the 4th parameter.
        if (p.type == FILTER_LINKWITZ_TRANSFORM) {
            wbp.reserved[0] = (uint8_t)(qpx & 0xFF);
            wbp.reserved[1] = (uint8_t)((qpx >> 8) & 0xFF);
        }
        uint16_t off = (uint16_t)(offsetof(WireBulkParams, eq)
            + ((uint16_t)p.channel * WIRE_MAX_BANDS + p.band) * sizeof(WireBandParams));
        notify_param_write(off, sizeof(WireBandParams), &wbp);
    }

    // If updating a Core 1 output's channel, wait for Core 1 to
    // finish current work before modifying coefficients.  Applies
    // equally to PEQ and crossover — both run on Core 1 for the
    // same output range when EQ_WORKER mode is active.
    bool is_core1_channel = (p.channel >= (CH_OUT_1 + CORE1_EQ_FIRST_OUTPUT) &&
                             p.channel <= (CH_OUT_1 + CORE1_EQ_LAST_OUTPUT));
    if (is_core1_channel && core1_mode == CORE1_MODE_EQ_WORKER) {
        while (core1_eq_work.work_ready && !core1_eq_work.work_done) {
            tight_loop_contents();
        }
        __dmb();
    }

    uint32_t flags = save_and_disable_interrupts();
    if (is_xover) {
        // Input channels have no cascade storage; upstream handlers
        // reject them, and this guard keeps a stray one in bounds.
        if (p.channel >= CH_OUT_1) {
            uint8_t out = (uint8_t)(p.channel - CH_OUT_1);
            xover_design_filter(&p, &xover_filters[out][local],
                                (float)audio_state.freq);
            xover_update_output_bypass(out);
        }
    } else {
        dsp_compute_coefficients(&p, &filters[p.channel][p.band],
                                (float)audio_state.freq);
        // Recalculate channel bypass flag (PEQ side)
        bool all_bypassed = true;
        for (int b = 0; b < channel_band_counts[p.channel]; b++) {
            if (!filters[p.channel][b].bypass) {
                all_bypassed = false;
                break;
            }
        }
        channel_bypassed[p.channel] = all_bypassed;
    }
    restore_interrupts(flags);
}

// A main-loop delivery point (current_architecture.md "Delivery points").
static void deliver_stream_input(void) {
    pipeline_service_producer(true);
}

// Lock, prefill and signal-loss handshakes of the active input. Once per main
// loop pass, ahead of the delivery poll (pipeline_service_producer).
static void input_service_handshakes(void) {
    // In non-USB modes, defensively flush so any packet pushed by the ISR
    // in the brief window straddling an active_input_source change can't
    // sit stale until the next USB→x switch.
    if (active_input_source != INPUT_SOURCE_USB) {
        usb_audio_flush_ring();
    }

    if (input_source_is_spdif(active_input_source)) {
        SpdifInputState rx_state = spdif_input_get_state();

        // Lock acquired: drain outputs, seed the VCXO, prefill, then start. The DAC
        // mute hold armed by prepare_pipeline_reset() must complete BEFORE the drain
        // stops the output clocks; the seed waits for a usable rate window.
        if (rx_state == SPDIF_INPUT_LOCKED && preset_loading && !spdif_prefilling
                && dac_hw_mute_hold_elapsed() && spdif_input_seed_ready()) {
            spdif_input_check_rate_change();
            // Disable outputs and drain consumer buffers so they can
            // be prefilled with real audio before playback begins.
            drain_and_disable_outputs();
            // Step sys_clk to the source while every output clock is stopped.
            spdif_input_seed_servo();
            preset_loading = false;
            preset_mute_counter = 0;
            spdif_prefilling = true;
            spdif_input_discard_queued();   // prefill starts from live input
        } else if (rx_state == SPDIF_INPUT_LOCKED && preset_loading && !spdif_prefilling) {
            // Muted blocks keep flowing while this waits and burn preset_mute_counter;
            // left to expire it clears preset_loading and this branch never fires.
            uint32_t floor_samples = samples_for_duration_ms(
                audio_state.freq ? audio_state.freq : 48000u, PIPELINE_OP_MUTE_FLOOR_MS);
            if (preset_mute_counter < floor_samples) preset_mute_counter = floor_samples;
        }

        // Prefill: wait for the slot 0 ring to reach the target fill before enabling outputs
        if (spdif_prefilling) {
            if (slot_fill_at_target(0)) {
                enable_outputs_in_sync();
                spdif_prefilling = false;
                // This flow skips complete_pipeline_reset(), so this is the only
                // release of the DAC mute it armed (else XSMT stays asserted).
                // Clocks must be running first (Phase 4 order, current_architecture.md).
                dac_hw_mute_release();
            }
        }

        // Handle lock loss: mute output immediately
        if (rx_state == SPDIF_INPUT_RELOCKING && !preset_loading && !spdif_prefilling) {
            prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
            spdif_prefilling = false;
            pipeline_reset_cpu_metering();
        }
    }

#if DSPI_RADIO
    // Wireless: the S/PDIF flow, with "locked" meaning the playout holds its depth or plays (Bluetooth),
    // or a stream records (AirPlay). Underruns inside a stream play faded silence and never get here.
    else if (SRC_IS_WL(active_input_source)) {
        bool locked = wl_locked();
        if (locked && preset_loading && !wl_prefilling && dac_hw_mute_hold_elapsed()) {
            uint32_t rate = wl_rate();
            if (rate && rate != audio_state.freq) {
                pending_rate = rate;   // the S/PDIF way: the rate handler retunes, prefill waits
                __dmb();
                rate_change_pending = true;
            }
            wl_prefill_begin();   // reads slot 0's fill, which the drain discards
            drain_and_disable_outputs();
            wl_seed_servo();   // sys_clk steps while every output clock is stopped
            preset_loading = false;
            preset_mute_counter = 0;
            wl_prefilling = true;
        } else if (locked && preset_loading && !wl_prefilling) {
            uint32_t floor_samples = samples_for_duration_ms(
                audio_state.freq ? audio_state.freq : 48000u, PIPELINE_OP_MUTE_FLOOR_MS);
            if (preset_mute_counter < floor_samples) preset_mute_counter = floor_samples;
        }

        if (wl_prefilling && slot_fill_at_target(0)) {
            wl_prefill_end();   // reads the prefilled fill, before the outputs take any
            enable_outputs_in_sync();
            wl_prefilling = false;
            dac_hw_mute_release();   // this flow skips complete_pipeline_reset(), as S/PDIF's does
        }

        if (!locked && !preset_loading && !wl_prefilling) {
            prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
            pipeline_reset_cpu_metering();
        }
    }
#endif

#if PICO_RP2350
    // ADAT input.  Both clock modes run the SPDIF-style
    // lock-gated flow: frame sync must be found and verified before audio
    // flows, and outputs prefill against real input audio.  Master mode
    // simply has no rate detection or servo behind the same states.
    else if (active_input_source == INPUT_SOURCE_ADAT) {
        AdatInputState ad_state = adat_input_get_state();

        // Lock acquired: drain outputs, prefill, then start (same gating
        // as the SPDIF block; see its comment for the DAC-mute hold).
        // In slave mode a detected-rate mismatch defers a rate change
        // instead; prefill re-triggers once the pipeline rate matches.
        if (ad_state == ADAT_INPUT_LOCKED && preset_loading && !adat_prefilling
                && dac_hw_mute_hold_elapsed()) {
            if (!adat_input_check_rate_change()) {
                drain_and_disable_outputs();
                preset_loading = false;
                preset_mute_counter = 0;
                adat_prefilling = true;
                adat_input_discard_queued();   // prefill starts from live input
            }
        }

        // The LOCKED gate matters (mirrors the I2S slave prefill): never
        // enable outputs against a receiver that lost sync mid-prefill.
        if (adat_prefilling && ad_state == ADAT_INPUT_LOCKED &&
            slot_fill_at_target(0)) {
            enable_outputs_in_sync();
            adat_prefilling = false;
            // Release the DAC hardware mute now that clocks are running
            // (Phase 4 ordering, same as the SPDIF prefill path).
            dac_hw_mute_release();
        }

        // Sync or signal loss: mute. No receiver restart is needed
        // (unlike the I2S slave's stalled wait-driven SMs): the RX PIO
        // free-runs and the poll re-acquires frame sync in software.
        if (ad_state == ADAT_INPUT_RELOCKING && !preset_loading) {
            prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
            pipeline_reset_cpu_metering();
        }
    }
#endif

    else if (active_input_source == INPUT_SOURCE_I2S &&
             i2s_clock_mode == I2S_CLOCK_MODE_SLAVE) {
        // Clock-slave mode: SPDIF-style lock-gated flow. Outputs stay muted
        // until the external rate locks; the input keeps producing through the
        // prefill (its clocks never stop), so the rings fill with real audio.
        i2s_slave_poll();
        I2sSlaveState sl_state = i2s_slave_get_state();

        if (sl_state == I2S_SLAVE_LOCKED && preset_loading && !i2s_prefilling
                && dac_hw_mute_hold_elapsed()) {
            if (!i2s_slave_check_rate_change()) {
                drain_and_disable_outputs();
                preset_loading = false;
                preset_mute_counter = 0;
                i2s_prefilling = true;
                i2s_input_discard_queued();   // prefill starts from live input
            }
            // else: the deferred rate change restarts the input; prefill
            // re-triggers when it re-locks at the new pipeline rate.
        }

        // LOCKED gate: never enable against a possibly misframed RX. This is a
        // deliberate second start after complete_pipeline_reset()'s possibly
        // ungated one, and is what re-establishes the inter-type offset: do not
        // optimise it away.
        if (i2s_prefilling && sl_state == I2S_SLAVE_LOCKED &&
            slot_fill_at_target(0)) {
            enable_outputs_in_sync();
            i2s_prefilling = false;
            // Release the DAC hardware mute now that clocks are running
            // (Phase 4 ordering, same as the SPDIF prefill path).
            dac_hw_mute_release();
        }

        // Clock loss or rate change: mute if not already, then ALWAYS restart
        // the receiver so its SMs re-frame on the returning clocks. Never skip
        // the restart while preset_loading is set, or RELOCKING could re-acquire
        // LOCKED with a misframed receiver. One-shot: it re-arms into ACQUIRING.
        if (sl_state == I2S_SLAVE_RELOCKING) {
            if (!preset_loading) {
                prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
                pipeline_reset_cpu_metering();
            }
            i2s_input_stop();
            i2s_input_start(i2s_input_should_be_master());
        }
    }
    // Master clock mode: no lock and no servo (the input runs on our own
    // clock), but the same prefill handshake as S/PDIF, triggered by
    // preset_loading and starting once the DAC-mute hold has elapsed.
    else if (active_input_source == INPUT_SOURCE_I2S) {
        bool i2s_master = i2s_input_is_clock_master();

        if (preset_loading && !i2s_prefilling && dac_hw_mute_hold_elapsed()) {
            // Disable outputs and reset their rings so they can be
            // prefilled before playback begins.
            drain_and_disable_outputs();
            preset_loading = false;
            preset_mute_counter = 0;
            i2s_prefilling = true;
            i2s_input_discard_queued();   // prefill starts from live input
        }

        if (i2s_prefilling &&
            slot_fill_at_target(0)) {
            enable_outputs_in_sync();
            i2s_prefilling = false;
            // Release the DAC hardware mute now that clocks are running
            // (Phase 4 ordering, same as the SPDIF prefill path).
            dac_hw_mute_release();
        } else if (i2s_prefilling && !i2s_master) {
            // Slave role: the drain stopped the output clock master that clocks
            // this input, so it produces nothing; prefill with silence until
            // enable_outputs_in_sync() restarts the clocks and re-phases the
            // input (i2s_input_resync). The master role fills with real audio.
            i2s_input_prefill_silence(output_ring_block_cap);
        }
    }
}

// Clock servo of the active input, once per pass. Each servo gates its own tick
// on time (INPUT_SERVO_TICK_US).
static void input_service_servos(void) {
    if (input_source_is_spdif(active_input_source)) {
        // Hold while muted or prefilling: the fill term would steer on rings that
        // are stopped or filling from empty. The lock-time seed sets the trim.
        if (!preset_loading && !spdif_prefilling)
            spdif_input_update_clock_servo();
    }
#if DSPI_RADIO
    else if (SRC_IS_WL(active_input_source)) {
        if (!preset_loading && !wl_prefilling) wl_servo();   // same hold as S/PDIF
    }
#endif
#if PICO_RP2350
    else if (active_input_source == INPUT_SOURCE_ADAT) {
        adat_input_update_clock_servo();   // slave mode + LOCKED only
    }
#endif
    else if (active_input_source == INPUT_SOURCE_I2S &&
             i2s_clock_mode == I2S_CLOCK_MODE_SLAVE) {
        i2s_slave_update_clock_servo();
    }
}

// AC-3 / DTS decode floor (decode_floor.h): re-resolve the output latency when
// the service's wish changes what runs. Same deferred apply as OUTPUT.LATENCY,
// minus the flash write, so the receiver is not suspended and the stream survives.
static void decode_floor_service(void) {
    bool want = spdif_input_decode_floor();
    if (want == output_latency_decode_floor()) return;
    if (!output_latency_floor_changes(want, active_input_source)) {
        output_latency_set_decode_floor(want);   // nothing runs differently
        return;
    }
    // An open S/PDIF reset (mute or prefill) re-anchors every ring at the new
    // target through its own handshake, so it only needs the new state.
    bool open = input_source_is_spdif(active_input_source) && (preset_loading || spdif_prefilling);
    if (!open) {
        if (!pipeline_reset_ready()) return;
        prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
    }
    output_latency_set_decode_floor(want);
    output_latency_apply(audio_state.freq, active_input_source);
    dsp_update_delay_samples((float)audio_state.freq);
    if (!open) complete_flash_write_operation_full();   // nothing suspended: the plain completion
}

int main(void) {
#if !DSPI_RADIO
    // Initial LED on to show we're alive
    gpio_init(25); gpio_set_dir(25, GPIO_OUT);
    gpio_put(25, 1);
#else
    // Before any pin setup: the probe drives GPIO 25 and reads GPIO 29, then restores both.
    wireless_probe();
    if (!wireless_present()) { gpio_init(25); gpio_set_dir(25, GPIO_OUT); gpio_put(25, 1); }
#endif

#if !PICO_RP2350
    set_sys_clock_pll(1536000000, 4, 2);
#endif

    core0_init();

    // Enable watchdog
    watchdog_enable(8000, 1);

    while (1) {
        // Update watchdog
        watchdog_update();
        LOOP_PROF(LP_HEAD);

        // Bench diagnostics: cheap per-iteration sampling (fc0 service, loop
        // gap, min consumer fill, PWM-pacer movement).  No-op when the flag
        // is 0.
        clock_diag_sample();

        // TinyUSB device task — processes enumeration, control transfers, and
        // deferred bus events.  Must be called at least once per main-loop
        // iteration.  Audio RX and feedback tx happen from USB IRQ via our
        // UAC1 class driver callbacks, so tud_task() is not latency-critical
        // for the audio stream itself.
        LOOP_PROF(LP_USB_VENDOR);
        tud_task();

        // Fire any queued device→host notifications to EP 0x83.  Emit is
        // deferred from update_master_volume() to here so we never call
        // usbd_edpt_xfer from within a control-transfer DATA stage.
        LOOP_PROF(LP_NOTIFY);
        usb_notify_tick();

        // External control transports: parse any complete UART/I2C frames
        // and dispatch them through the shared vendor-command surface.
        // Both are cheap no-ops while disabled and never block; heavy work
        // (bulk apply, flash) stays on the existing deferred paths below.
#if DSPI_RADIO
        LOOP_PROF(LP_WIRELESS);
        if (wireless_present()) {
            wireless_tick();
        } else {
            // No radio: the LED is GPIO 25 as on a plain build; a W board drives radio GPIO 0.
            status_led_gpio_poll(time_us_32());
#ifdef DSPI_RADIO_BENCH
            bt_audio_bench_poll();   // the injector's playout, which no wireless poll ticks here
#endif
        }
#endif
        LOOP_PROF(LP_TRANSPORTS);
        uart_ctrl_poll();
        i2c_ctrl_poll();

        // LG Sound Sync detection tick — internally throttled and
        // gated on (feature enabled && SPDIF input && SPDIF locked).
        // Cheap on the not-applicable path; safe to call every loop.
        lg_sound_sync_tick();

        // DAC hardware-mute deadline check — releases async test pulses
        // and post-clock-restart release holds on schedule.  Two loads +
        // branches when no deadline is in flight (the steady state).
        dac_hw_mute_tick();

        // Pin map generation (pin_availability_query_spec.md section 9): recomputed at
        // most every 50 ms; PIN_MAP_CHANGED is only ever pushed from here.
        {
            static uint32_t pin_gen_last_us;
            uint32_t now_us = time_us_32();
            if ((uint32_t)(now_us - pin_gen_last_us) >= 50000u) {
                pin_gen_last_us = now_us;
                pin_generation_sync(true);
                input_sources_notify_sync();   // INPUT.SOURCES edge, same 50 ms cadence
            }
        }

        // Stream input is delivered between every segment that can run long
        // (host commands, housekeeping, a background step, deferred work), so
        // two of them never add up into one input gap (current_architecture.md
        // "Delivery points").
        LOOP_PROF(LP_DELIVERY_HOST);
        deliver_stream_input();

        // Control Surfaces poll: debounce buttons/switches, decode encoders,
        // read pots, drive LEDs.  Internally throttled to 1 kHz; immediate
        // no-op while no binding is active.
        LOOP_PROF(LP_CS_TICK);
        if (input_restart.active) (void)pipeline_input_restarting();   // keeps its settle current
        control_surfaces_tick();

        // Test-signal generator: apply staged configs and emit deferred
        // notifications.  Its blocks are pumped at the delivery points
        // (pipeline_service_producer).  Immediate no-op while idle.
        LOOP_PROF(LP_SIGGEN);
        siggen_service();


        // Spectrum analyser: apply staged config, liveness, auto-off. Its
        // transform runs as a background job.  Immediate no-op while idle.
        LOOP_PROF(LP_RTA);
        rta_service();

#if DSPI_AC3_BENCH
        // Bench builds only: a requested run decodes the embedded frames
        // here and blocks the loop for its duration.
        ac3_bench_service();
#endif

        LOOP_PROF(LP_INPUT);
        input_service_handshakes();
        deliver_stream_input();
        input_service_servos();

        // S/PDIF bitstream detection reporting and the AC-3 / DTS decode slices,
        // a long segment of its own, so a delivery follows it ("Delivery points").
        if (input_source_is_spdif(active_input_source)) {
            spdif_input_bitstream_service();
            deliver_stream_input();
        }

        // One budgeted step of long background work (analyser transform,
        // loudness coefficients, Control Surfaces revert); see bg_job.h.
        LOOP_PROF(LP_BG_JOBS);
        bg_run_one();
        LOOP_PROF(LP_DELIVERY_BG);
        deliver_stream_input();

        LOOP_PROF(LP_FLASH_SETS);
        // Handle deferred flash SET commands (fire-and-forget, no result).
        // Atomic snapshot: briefly disable IRQs to copy payload + clear flag,
        // preventing the USB ISR from overwriting payload mid-read.
        // Every one of these completes via complete_flash_write_operation_full()
        // even though only metadata changed: the flash blackout froze the output
        // clocks mid-frame, and external DACs clocked from BCK need the clean
        // synchronized restart (see the completion helper's comment).
        // Each write first takes the transient region as its FLASH owner; when
        // that fails its flag stays set and the next pass retries.
        {
#if DSPI_RADIO
            // Radio settings sector; the take hands over a committed stage or loads the record.
            if (wireless_store_write_pending() && wireless_store_take()) {
                prepare_flash_write_operation();
                wireless_store_write();
                complete_flash_write_operation_full();
            }
#endif
            extern volatile bool flash_set_name_pending;
            if (flash_set_name_pending && transient_region_flash_acquire()) {
                char name[PRESET_NAME_LEN];
                uint8_t slot;
                uint32_t f = save_and_disable_interrupts();
                extern uint8_t flash_set_name_slot;
                extern char flash_set_name_buf[];
                slot = flash_set_name_slot;
                memcpy(name, flash_set_name_buf, PRESET_NAME_LEN);
                flash_set_name_pending = false;
                restore_interrupts(f);
                prepare_flash_write_operation();
                uint8_t status = preset_set_name(slot, name);
                transient_region_flash_release();
                complete_flash_write_operation_full();
                if (status != PRESET_OK) {
                    printf("preset_set_name failed: slot=%u err=%u\n",
                           (unsigned)slot, (unsigned)status);
                }
            }

            extern volatile bool flash_set_startup_pending;
            if (flash_set_startup_pending && transient_region_flash_acquire()) {
                uint8_t mode, slot;
                uint32_t f = save_and_disable_interrupts();
                extern uint8_t flash_set_startup_mode;
                extern uint8_t flash_set_startup_slot;
                mode = flash_set_startup_mode;
                slot = flash_set_startup_slot;
                flash_set_startup_pending = false;
                restore_interrupts(f);
                prepare_flash_write_operation();
                uint8_t status = preset_set_startup(mode, slot);
                transient_region_flash_release();
                complete_flash_write_operation_full();
                if (status != PRESET_OK) {
                    printf("preset_set_startup failed: mode=%u slot=%u err=%u\n",
                           (unsigned)mode, (unsigned)slot, (unsigned)status);
                }
            }

            if (status_led_write_pending() && transient_region_flash_acquire()) {
                prepare_flash_write_operation();
                status_led_store_pending();
                transient_region_flash_release();
                complete_flash_write_operation_full();
            }

            if (input_source_names_pending() && transient_region_flash_acquire()) {
                prepare_flash_write_operation();
                input_source_names_apply_pending();
                transient_region_flash_release();
                complete_flash_write_operation_full();
            }

            // Latency: the full completion restarts every output at the new
            // target together, so slot alignment is untouched by the change.
            // Pending stays set until then, so a host can tell when it landed.
            if (flash_set_output_latency_pending && transient_region_flash_acquire()) {
                uint8_t id = flash_set_output_latency_id;
                prepare_flash_write_operation();
                preset_set_output_latency(id);
                transient_region_flash_release();
                output_latency_request(id);
                output_latency_apply(audio_state.freq, active_input_source);
                dsp_update_delay_samples((float)audio_state.freq);
                complete_flash_write_operation_full();
                uint32_t f = save_and_disable_interrupts();
                if (flash_set_output_latency_id == id) flash_set_output_latency_pending = false;
                restore_interrupts(f);
            }

            extern volatile bool flash_set_output_config_mode_pending;
            if (flash_set_output_config_mode_pending && transient_region_flash_acquire()) {
                uint8_t val;
                uint32_t f = save_and_disable_interrupts();
                extern uint8_t flash_set_output_config_mode_val;
                val = flash_set_output_config_mode_val;
                flash_set_output_config_mode_pending = false;
                restore_interrupts(f);
                prepare_flash_write_operation();
                preset_set_output_config_mode(val);
                transient_region_flash_release();
                complete_flash_write_operation_full();
            }

            extern volatile bool flash_save_output_config_pending;
            if (flash_save_output_config_pending && transient_region_flash_acquire()) {
                uint32_t f = save_and_disable_interrupts();
                flash_save_output_config_pending = false;
                restore_interrupts(f);
                prepare_flash_write_operation();
                preset_save_output_config();
                transient_region_flash_release();
                complete_flash_write_operation_full();
            }

            extern volatile bool flash_set_master_volume_mode_pending;
            if (flash_set_master_volume_mode_pending && transient_region_flash_acquire()) {
                uint8_t val;
                uint32_t f = save_and_disable_interrupts();
                extern uint8_t flash_set_master_volume_mode_val;
                val = flash_set_master_volume_mode_val;
                flash_set_master_volume_mode_pending = false;
                restore_interrupts(f);
                prepare_flash_write_operation();
                preset_set_master_volume_mode(val);
                transient_region_flash_release();
                complete_flash_write_operation_full();
            }

            extern volatile bool flash_save_master_volume_pending;
            if (flash_save_master_volume_pending && transient_region_flash_acquire()) {
                uint32_t f = save_and_disable_interrupts();
                flash_save_master_volume_pending = false;
                restore_interrupts(f);
                prepare_flash_write_operation();
                preset_save_master_volume();
                transient_region_flash_release();
                complete_flash_write_operation_full();
            }

            // UART / I2C control-interface config (USB-only SETs, deferred).
            // Live apply first (GPIO/IRQ work, no flash); persist to the
            // directory only when the new config validated, so a bad SET
            // can never clobber a good stored config.
            if (ctrl_set_uart_pending && transient_region_flash_acquire()) {
                UartCtrlConfig cfg;
                uint32_t f = save_and_disable_interrupts();
                memcpy(&cfg, (const void *)&ctrl_set_uart_val, sizeof(cfg));
                ctrl_set_uart_pending = false;
                restore_interrupts(f);
                uint8_t status = uart_ctrl_apply(&cfg);
                ctrl_uart_last_status = status;
                if (status == PIN_CONFIG_SUCCESS) {
                    prepare_flash_write_operation();
                    preset_set_ctrl_iface(&cfg, NULL);
                    transient_region_flash_release();
                    complete_flash_write_operation_full();
                } else {
                    transient_region_flash_release();
                }
            }

            if (ctrl_set_i2c_pending && transient_region_flash_acquire()) {
                I2cCtrlConfig cfg;
                uint32_t f = save_and_disable_interrupts();
                memcpy(&cfg, (const void *)&ctrl_set_i2c_val, sizeof(cfg));
                ctrl_set_i2c_pending = false;
                restore_interrupts(f);
                uint8_t status = i2c_ctrl_apply(&cfg);
                ctrl_i2c_last_status = status;
                if (status == PIN_CONFIG_SUCCESS) {
                    prepare_flash_write_operation();
                    preset_set_ctrl_iface(NULL, &cfg);
                    transient_region_flash_release();
                    complete_flash_write_operation_full();
                } else {
                    transient_region_flash_release();
                }
            }

            // Control Surfaces deferred requests wait, still pending, while a
            // revert job reloads the stored config (control_surfaces_busy()).
            if (!control_surfaces_busy()) {
                // Control Surfaces binding SET (deferred).  Live-only preview:
                // apply does the GPIO/ADC claims but no flash; a successful apply
                // just marks the live config dirty.  CS.SAVE persists the
                // whole config later; CS.REVERT discards the preview.
                if (cs_set_binding_pending) {
                    CsBinding b;
                    uint8_t slot;
                    uint32_t f = save_and_disable_interrupts();
                    memcpy(&b, (const void *)&cs_set_binding_val, sizeof(b));
                    slot = cs_set_binding_slot;
                    cs_set_binding_pending = false;
                    restore_interrupts(f);
                    uint8_t status = control_surfaces_apply_binding(slot, &b);
                    cs_last_status = status;
                    cs_last_slot = slot;
                    if (status == PIN_CONFIG_SUCCESS) {
                        control_surfaces_set_dirty(true);
                    }
                }

                // Control Surfaces slot-name SET (deferred).  Live-only preview
                // like the binding SET: update the live name table, mark dirty,
                // no flash.  Slot range was validated at the vendor handler.
                if (cs_set_name_pending) {
                    char name[CS_NAME_LEN];
                    uint8_t slot;
                    uint32_t f = save_and_disable_interrupts();
                    memcpy(name, cs_set_name_val, sizeof(name));
                    slot = cs_set_name_slot;
                    cs_set_name_pending = false;
                    restore_interrupts(f);
                    uint8_t status = control_surfaces_apply_name(slot, name);
                    cs_last_status = status;
                    cs_last_slot = slot;
                    if (status == PIN_CONFIG_SUCCESS) {
                        control_surfaces_set_dirty(true);
                    }
                }

                // Control Surfaces IR-command SET (deferred).  Live-only preview
                // like the binding SET: apply the command, mark dirty on success,
                // no flash.  Sub-slot is reported as 0x80 | slot in cs_last_slot.
                if (cs_set_ir_cmd_pending) {
                    IrCommand c;
                    uint8_t slot;
                    uint32_t f = save_and_disable_interrupts();
                    memcpy(&c, (const void *)&cs_set_ir_cmd_val, sizeof(c));
                    slot = cs_set_ir_cmd_slot;
                    cs_set_ir_cmd_pending = false;
                    restore_interrupts(f);
                    uint8_t status = control_surfaces_apply_ir_cmd(slot, &c);
                    cs_last_status = status;
                    cs_last_slot = 0x80 | slot;
                    if (status == PIN_CONFIG_SUCCESS) {
                        control_surfaces_set_dirty(true);
                    }
                }

                // Control Surfaces macro header SET (deferred).  Name and step
                // count only; the steps come through their own handoff below.
                // Macros report as 0x60 | idx.
                if (cs_set_macro_hdr_pending) {
                    CsMacroHeaderWire h;
                    uint8_t slot;
                    uint32_t f = save_and_disable_interrupts();
                    memcpy(&h, (const void *)&cs_set_macro_hdr_val, sizeof(h));
                    slot = cs_set_macro_hdr_slot;
                    cs_set_macro_hdr_pending = false;
                    restore_interrupts(f);
                    uint8_t status = control_surfaces_apply_macro_header(slot, &h);
                    cs_last_status = status;
                    cs_last_slot = 0x60 | slot;
                    if (status == PIN_CONFIG_SUCCESS) {
                        control_surfaces_set_dirty(true);
                    }
                }

                // Control Surfaces macro step SET (deferred).  Macro and step
                // indices were both range-checked at the vendor handler; the
                // sequencer re-validates the record at fire time anyway.
                if (cs_set_macro_step_pending) {
                    CsMacroStep s;
                    uint8_t slot, step;
                    uint32_t f = save_and_disable_interrupts();
                    memcpy(&s, (const void *)&cs_set_macro_step_val, sizeof(s));
                    slot = cs_set_macro_step_slot;
                    step = cs_set_macro_step_idx;
                    cs_set_macro_step_pending = false;
                    restore_interrupts(f);
                    uint8_t status = control_surfaces_apply_macro_step(slot, step, &s);
                    cs_last_status = status;
                    cs_last_slot = 0x60 | slot;
                    if (status == PIN_CONFIG_SUCCESS) {
                        control_surfaces_set_dirty(true);
                    }
                }

                // Control Surfaces display config SET (deferred).  The apply talks
                // to the I2C display and repaints, so it must not run in the USB
                // control path.  Device-global: reports as a bare 0x50.
                if (cs_set_disp_cfg_pending) {
                    CsDisplayCfg c;
                    uint32_t f = save_and_disable_interrupts();
                    memcpy(&c, (const void *)&cs_set_disp_cfg_val, sizeof(c));
                    cs_set_disp_cfg_pending = false;
                    restore_interrupts(f);
                    uint8_t status = control_surfaces_apply_display_cfg(&c);
                    cs_last_status = status;
                    cs_last_slot = 0x50;
                    if (status == PIN_CONFIG_SUCCESS) {
                        control_surfaces_set_dirty(true);
                    }
                }

                // Control Surfaces display page SET (deferred).  The page index was
                // range-checked at the vendor handler.  Pages report as 0x50 | page.
                if (cs_set_disp_page_pending) {
                    CsDisplayPage p;
                    uint8_t slot;
                    uint32_t f = save_and_disable_interrupts();
                    memcpy(&p, (const void *)&cs_set_disp_page_val, sizeof(p));
                    slot = cs_set_disp_page_slot;
                    cs_set_disp_page_pending = false;
                    restore_interrupts(f);
                    uint8_t status = control_surfaces_apply_display_page(slot, &p);
                    cs_last_status = status;
                    cs_last_slot = 0x50 | slot;
                    if (status == PIN_CONFIG_SUCCESS) {
                        control_surfaces_set_dirty(true);
                    }
                }

                // Control Surfaces automation trigger SET (deferred).  Reports as 0x70 | automation.
                if (cs_set_auto_pending) {
                    CsAutoTrigger t;
                    uint8_t slot;
                    uint32_t f = save_and_disable_interrupts();
                    memcpy(&t, (const void *)&cs_set_auto_val, sizeof(t));
                    slot = cs_set_auto_slot;
                    bool usb = cs_set_auto_usb;
                    cs_set_auto_pending = false;
                    restore_interrupts(f);
                    // Repeats the SET handler's check: a revert or step SET since then can bring a USB-only step back.
                    uint8_t status = (!usb && (t.flags & CS_AUTO_FLAG_ENABLED) &&
                                      control_surfaces_macro_stores_usb_only(slot))
                                         ? CS_STATUS_INVALID_TRIGGER
                                         : cs_auto_apply_trigger(slot, &t);
                    cs_last_status = status;
                    cs_last_slot = 0x70 | slot;
                    if (status == PIN_CONFIG_SUCCESS) {
                        control_surfaces_set_dirty(true);
                    }
                }

                // Control Surfaces SAVE (deferred).  Persist the whole live config
                // (bindings + IR commands + slot names + macros + automations +
                // display config and pages) in one directory flash write, then clear the
                // dirty preview flag on success.
                if (cs_save_pending && transient_region_flash_acquire()) {
                    uint32_t f = save_and_disable_interrupts();
                    cs_save_pending = false;
                    restore_interrupts(f);
                    // SAVED-mode aux slots fold their live values into their
                    // binding's boot fields now, before the cfg is copied out.
                    control_surfaces_aux_prepare_save();
                    prepare_flash_write_operation();
                    uint8_t rc = preset_set_cs_all(control_surfaces_config(),
                                                   control_surfaces_ir_config(),
                                                   control_surfaces_names(),
                                                   control_surfaces_macro_config(),
                                                   control_surfaces_display_flash(),
                                                   cs_auto_config());
                    transient_region_flash_release();
                    complete_flash_write_operation_full();
                    cs_last_status = (rc == PRESET_OK) ? PIN_CONFIG_SUCCESS
                                                       : CS_STATUS_FLASH_ERROR;
                    cs_last_slot = 0xFF;
                    if (rc == PRESET_OK) {
                        control_surfaces_set_dirty(false);
                    }
                }

                // Control Surfaces REVERT (deferred).  Starts the background job
                // that re-applies the stored config (GPIO reclaims, no flash); its
                // completion clears the dirty flag and posts SUCCESS.
                if (cs_revert_pending) {
                    uint32_t f = save_and_disable_interrupts();
                    cs_revert_pending = false;
                    restore_interrupts(f);
                    control_surfaces_revert_begin();
                }
            }

            // DAC hardware mute config update (deferred from USB ISR).
            // dac_hw_mute_set_config does validation, applies live pin
            // claims, writes the directory (~45 ms flash), and emits the
            // wire-format notify so other connected hosts see the new
            // state.  prepare_flash_write_operation brackets so SPDIF RX
            // and other peripherals survive the flash blackout.
            extern volatile bool flash_set_dac_hw_mute_pending;
            extern DacHwMuteConfig flash_set_dac_hw_mute_val;
            if (flash_set_dac_hw_mute_pending && transient_region_flash_acquire()) {
                DacHwMuteConfig hw;
                uint32_t f = save_and_disable_interrupts();
                memcpy(&hw, (const void *)&flash_set_dac_hw_mute_val, sizeof(hw));
                flash_set_dac_hw_mute_pending = false;
                restore_interrupts(f);
                prepare_flash_write_operation();
                (void)dac_hw_mute_set_config(&hw);
                transient_region_flash_release();
                complete_flash_write_operation_full();
            }

            // A directory write a restore deferred and that did not land inline.
            if (preset_dir_flush_pending() && transient_region_flash_acquire()) {
                prepare_flash_write_operation();
                (void)preset_dir_flush_service();
                transient_region_flash_release();
                complete_flash_write_operation_full();
            }

            // DAC hardware mute test pulse — starts asynchronously and
            // releases via dac_hw_mute_tick() on the main loop's normal
            // cadence.  A synchronous busy-wait here would block the
            // audio drain and starve SPDIF/I²S outputs (~48 ms producer-
            // pool depth at 48 kHz) — see dac_hw_mute.c for the design
            // note.
            extern volatile bool dac_hw_mute_test_pending;
            if (dac_hw_mute_test_pending) {
                uint32_t f = save_and_disable_interrupts();
                dac_hw_mute_test_pending = false;
                restore_interrupts(f);
                (void)dac_hw_mute_test_start();
            }
        }

        LOOP_PROF(LP_EQ_UPDATES);
        // Handle EQ / crossover band parameter updates from USB.  The
        // pending_packet's `band` field is the wire band index (already
        // normalized at the vendor handler boundary — see
        // crossover_filters_spec.md):
        //   0..channel_band_counts-1 → PEQ
        //   XOVER_BAND_BASE..XOVER_BAND_BASE+MAX_XOVER_BANDS-1 → crossover band (band - XOVER_BAND_BASE)
        // Anything else is invalid and would have been rejected upstream.
        links_task();
        if (eq_update_pending) {
            EqParamPacket p = pending_packet;
            uint16_t qpx = pending_eq_qp_x512;
            eq_update_pending = false;

            eq_band_apply(p, qpx);
            // Linked channels take the same band.  Their hosts did not send it, hence the tag.
            bool xover = p.band >= XOVER_BAND_BASE;
            uint16_t mates = links_members(p.channel, xover ? LINK_S_XOVER : LINK_S_EQ, p.band, NULL);
            mates &= (uint16_t)~(1u << p.channel);
            notify_set_source(PARAM_SRC_INTERNAL);
            for (uint8_t ch = 0; mates; ch++, mates >>= 1) {
                if (!(mates & 1u) || (!xover && p.band >= channel_band_counts[ch])) continue;
                p.channel = ch;
                eq_band_apply(p, qpx);
            }
            notify_set_source(PARAM_SRC_UNKNOWN);
        }

        LOOP_PROF(LP_COEFF_UPDATES);
        // Handle sample rate changes.  Gated on the non-blocking DAC
        // hardware-mute hold; perform_rate_change()'s own
        // prepare_pipeline_reset() then engages the soft mute + Core 1 fence
        // and re-asserts the (already-held) hardware mute idempotently.
        if (rate_change_pending && pipeline_reset_ready()) {
            uint32_t r = pending_rate;
            rate_change_pending = false;
            usb_audio_drain_ring();  // Process old-rate packets before clock switch
            // For I2S/ADAT input the main-loop prefill block owns the output
            // restart + mute release; defer so complete_pipeline_reset()
            // doesn't release the mute before that block's drain (for ADAT,
            // before the receiver has even re-locked).  USB/SPDIF restart here.
            perform_rate_change(r, active_input_source == INPUT_SOURCE_I2S ||
                                   active_input_source == INPUT_SOURCE_ADAT);
        }

        decode_floor_service();

        // Loudness coefficients for the current volume step; computed by a bg job.
        if (loudness_recompute_pending) {
            loudness_recompute_pending = false;
            loudness_update_begin(loudness_enabled, effective_vol_index, loudness_ref_spl,
                                  loudness_intensity_pct, loudness_treble_enabled, (float)audio_state.freq);
        }

        tone_service((float)audio_state.freq);

        // Handle crossfeed coefficient updates: compute into the inactive
        // buffer and publish (NULL = disabled); pair states are reset by
        // the pipeline whenever a pair is skipped.
        if (crossfeed_update_pending) {
            crossfeed_update_pending = false;
            crossfeed_apply_config((const CrossfeedConfig *)&crossfeed_config, (float)audio_state.freq);
        }
        // Spatializer: same publish model, but the set is never NULL (fading pairs need it).
        if (spatial_update_pending) {
            spatial_update_pending = false;
            spatial_apply_config((float)audio_state.freq);
        }

        // Handle psychoacoustic bass coefficient updates: same double-buffer
        // publish model as crossfeed (NULL = disabled); per-output states are
        // reset by the pipeline whenever an output is skipped.
        if (psybass_update_pending) {
            psybass_update_pending = false;
            psybass_apply_config((const PsybassConfig *)&psybass_config, (float)audio_state.freq);
        }

        // Handle subharmonic synthesizer coefficient updates: same publish
        // model as psybass (NULL = disabled; per-output states reset by the
        // pipeline whenever an output is skipped).
        if (subharm_update_pending) {
            subharm_update_pending = false;
            subharm_apply_config((const SubharmConfig *)&subharm_config, (float)audio_state.freq);
        }

        // Handle tube preamp coefficient updates: same publish model as
        // psybass (NULL = disabled; per-output states reset by the pipeline
        // whenever an output is skipped).
        if (tube_update_pending) {
            tube_update_pending = false;
            tube_apply_config((const TubeConfig *)&tube_config, (float)audio_state.freq);
        }

        // Output limiter: publish coefficients, then bring the lookahead delay
        // into line with them (switched only in silence, spec 2.3).
        if (limiter_update_pending) {
            limiter_update_pending = false;
            limiter_apply_config((float)audio_state.freq);
        }
        limiter_engage_service();

#if PICO_RP2350
        // Handle upmixer coefficient updates: same double-buffer publish
        // model (NULL = disabled); the audio path latches what it runs.
        if (upmix_update_pending) {
            upmix_update_pending = false;
            upmix_apply_profiles((float)audio_state.freq);
        }
        // Upmixer fades advance only with packets; park while none flow.
        if (!pipeline_producer_is_streaming()) upmix_hard_park();
#endif

        // Handle volume leveller coefficient updates
        if (leveller_update_pending) {
            leveller_update_pending = false;
            leveller_compute_coefficients(&leveller_coeffs, (const LevellerConfig *)&leveller_config, (float)audio_state.freq);
            if (leveller_reset_pending) {
                leveller_reset_pending = false;
                leveller_reset_state(&leveller_state);
            }
            leveller_bypassed = !leveller_config.enabled;
        }

        LOOP_PROF(LP_DEFERRED_OPS);
        // Handle USB stream restart (alt 0 -> alt > 0): re-lock all active output
        // pipelines so consumer fill/phase starts aligned after host re-prime.
        {
            extern volatile bool stream_restart_resync_pending;
            if (stream_restart_resync_pending && pipeline_reset_ready()) {
                stream_restart_resync_pending = false;
                __dmb();

                usb_audio_drain_ring();   // Process remaining packets
                usb_audio_flush_ring();   // Discard stale data from previous stream

                // Engage the soft mute and fence Core 1 (the drains above
                // re-dispatch it) before the synchronized teardown/restart.
                // The gate held the DAC hardware mute; this re-asserts it
                // idempotently (hold not re-armed).
                prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
                complete_pipeline_reset();
                printf("USB stream restart: outputs resynced\n");
            }
        }

        // Handle deferred preset operations.
        // These were moved out of the USB IRQ to avoid:
        //  - 45ms interrupt blackout from flash writes inside an ISR
        //  - Missing pipeline reset after preset_load (stale consumer buffers
        //    with old DSP parameters would play out for ~24ms)
        //  - Delay line bleed-through when delay length changes between presets
        {
            extern volatile bool preset_load_pending;
            extern volatile bool preset_save_pending;
            extern volatile uint8_t pending_preset_load_slot;
            extern volatile uint8_t pending_preset_save_slot;

            // A pre-current slot needs the flash stage: the region is taken before the
            // gate and held until the load, so a busy region waits unmuted.
            static bool preset_load_region_held = false;
            if (!preset_load_pending && preset_load_region_held) {
                transient_region_flash_release();
                preset_load_region_held = false;
            }
            bool load_needs_region = preset_load_pending && !preset_load_region_held &&
                                     preset_load_needs_stage(pending_preset_load_slot);
            if (load_needs_region) preset_load_region_held = transient_region_flash_acquire();
            if (preset_load_pending && (preset_load_region_held || !load_needs_region) &&
                pipeline_reset_ready()) {
                preset_load_pending = false;
                __dmb();
                const uint8_t load_slot = pending_preset_load_slot;

                // Generator state is strictly transient: a preset load always
                // silences it (audio is already muted here, so no fade).
                siggen_stop_immediate(SIGGEN_STOP_PRESET);
                rta_restart();

                extern uint8_t output_types[];

                // Snapshot current output types BEFORE load so we can detect
                // which slots need hardware reconfiguration afterward.
                uint8_t old_types[NUM_SPDIF_INSTANCES];
                memcpy(old_types, output_types, NUM_SPDIF_INSTANCES);

                usb_audio_drain_ring();
                // Engage the soft mute and fence Core 1 after the drain.  The
                // gate held the DAC hardware mute; this re-asserts it
                // idempotently (hold not re-armed).
                prepare_pipeline_reset(PRESET_MUTE_SAMPLES);

                // Tear down SPDIF RX across the flash write (preset_load's
                // dir_flush does a ~45 ms blackout).  Leaving RX running
                // during the blackout lets decode-timeout alarms fire on the
                // post-blackout edge, racing with the downstream pipeline.
                // See prepare_flash_write_operation() for the same pattern.
                bool suspended_spdif = false;
                if (input_source_is_spdif(active_input_source) &&
                    spdif_input_get_state() != SPDIF_INPUT_INACTIVE) {
                    spdif_input_suspend();
                    spdif_prefilling = false;
                    suspended_spdif = true;
                }
                WL_PREFILL_CLEAR();   // its lock handshake reruns once preset_loading clears the way

                // Same for I2S input: the loaded preset may change output
                // types (input role re-election) and the flash blackout
                // stalls the consumer side.  Restarted once below.
                bool suspended_i2s = false;
                if (active_input_source == INPUT_SOURCE_I2S &&
                    i2s_input_get_state() != I2S_INPUT_INACTIVE) {
                    i2s_input_stop();
                    suspended_i2s = true;
                }

                // Apply the new preset: overwrites all DSP state (EQ, delays,
                // matrix, gains, output_types[]), recalculates filter coefficients,
                // transitions Core 1 mode, and writes the directory to flash.
                // Without the region the load still runs now and its directory
                // write is deferred, so it keeps its place against a bulk SET.
                bool dir_held = preset_load_region_held || transient_region_flash_acquire();
                preset_load_region_held = false;
                uint8_t load_status = preset_load(load_slot);
                if (dir_held) transient_region_flash_release();
                // Busy stage (the slot changed after the pre-check): nothing was applied
                // or announced, so the bracket below restarts the outputs and it retries.
                if (load_status == PRESET_ERR_BUSY) {
                    preset_load_pending = true;
                    printf("preset_load deferred: flash stage busy\n");
                }

                // SPDIF RX restart is deferred until after process_type_switches
                // (or the no-type-change branch) below.  Restarting here would
                // race with process_type_switches' own RX management — RX
                // would be torn down and re-acquired twice, doubling the audible
                // glitch on a preset switch that also flips an output type.

                // Move the outputs to the loaded config (types, clocking, pins)
                // in one transition; with nothing to move, finish as before.
                if (!apply_restored_outputs(old_types)) {
                    if (input_source_is_spdif(active_input_source) || SRC_IS_WL(active_input_source)) {
                        // SPDIF input: don't drain/re-enable the output pipeline.
                        // The rings hold muted samples queued by the preset-mute
                        // window; draining them would restart the outputs against
                        // empty rings and produce pops or uneven fill. The rings
                        // play on and stay silent until the mute envelope fades in.
                        reset_usb_feedback_loop();
                    } else {
                        complete_pipeline_reset();
                    }
                }

                // Restart SPDIF RX once, after all type-switch / pipeline
                // work is done.  Skipped if the preset switched the input
                // source — input_source_change_pending will manage RX
                // when its handler fires below.
                if (suspended_spdif &&
                    input_source_is_spdif(active_input_source) &&
                    !input_source_change_pending) {
                    spdif_input_start();
                }

                // Restart I2S input once, with a freshly elected role (the
                // loaded preset may have changed the output types).  If the
                // loaded preset selects a different I2S rate, defer a rate
                // change; perform_rate_change's own bracket restarts the
                // input at the new rate.
                if (suspended_i2s &&
                    active_input_source == INPUT_SOURCE_I2S &&
                    !input_source_change_pending) {
                    i2s_input_start(i2s_input_should_be_master());
                    // io_config_apply() may have flagged a pin hot-swap
                    // (i2s_rx_pin_change_pending) OR a full restart for a
                    // multichannel / channel-count change (i2s_input_restart_
                    // pending) while applying the slot; this restart already
                    // used the new config, so consume BOTH to avoid a redundant
                    // deferred restart (and its extra mute).
                    i2s_rx_pin_change_pending = false;
                    i2s_input_restart_pending = false;
                    // Master mode only: in slave mode the stored rate is
                    // dormant (the external master defines the rate; the lock
                    // machinery re-rates as needed).  Check the EFFECTIVE
                    // mode: this apply may itself have deferred a flip to
                    // slave, in which case the live global still reads
                    // master here.
                    uint8_t eff_mode = i2s_clock_mode_change_pending
                                           ? pending_i2s_clock_mode
                                           : i2s_clock_mode;
                    if (eff_mode != I2S_CLOCK_MODE_SLAVE &&
                        i2s_input_rate != audio_state.freq) {
                        pending_rate = i2s_input_rate;
                        __dmb();
                        rate_change_pending = true;
                    }
                }
            }

            if (preset_save_pending && transient_region_flash_acquire()) {
                preset_save_pending = false;
                __dmb();

                // Even though save does not modify DSP parameters, it performs
                // two flash writes (slot + directory), each with long interrupt
                // blackout.  Always do a full post-write resync so outputs
                // cannot remain in a skewed/underfilled state.
                prepare_flash_write_operation();
                uint8_t status = preset_save(pending_preset_save_slot);
                transient_region_flash_release();
                complete_flash_write_operation_full();
                if (status != PRESET_OK) {
                    printf("preset_save failed: slot=%u err=%u\n",
                           (unsigned)pending_preset_save_slot, (unsigned)status);
                }
            }

            extern volatile uint16_t preset_delete_mask;
            if (preset_delete_mask) {
                // Atomically snapshot and clear the mask so new deletes
                // arriving during processing are captured in the next pass.
                uint32_t flags = save_and_disable_interrupts();
                uint16_t mask = preset_delete_mask;
                preset_delete_mask = 0;
                restore_interrupts(flags);

                extern uint8_t output_types[];

                // Snapshot output types before deletes — if the active
                // slot is deleted, apply_factory_defaults() resets
                // output_types[] to all-SPDIF without a hardware switch.
                uint8_t old_types[NUM_SPDIF_INSTANCES];
                memcpy(old_types, output_types, NUM_SPDIF_INSTANCES);

                // Single prepare/complete bracket around all deletes —
                // each preset_delete() does its own flash erase internally.
                // The erase needs no stage; only the directory write is
                // deferred when the region is busy, as for a preset load.
                bool dir_held = transient_region_flash_acquire();
                prepare_flash_write_operation();
                for (int slot = 0; slot < PRESET_SLOTS; slot++) {
                    if (mask & (1u << slot)) {
                        preset_delete(slot);
                    }
                }
                if (dir_held) transient_region_flash_release();

                // Deleting the active slot applies factory defaults, which can
                // change output types and pins.  A transition does the restart
                // itself; the flash bracket's input resume still has to run.
                if (apply_restored_outputs(old_types)) {
                    complete_flash_write_resume_inputs();
                } else {
                    complete_flash_write_operation_full();
                }
            }

            extern volatile bool factory_reset_pending;
            if (factory_reset_pending && pipeline_reset_ready()) {
                factory_reset_pending = false;
                __dmb();

                // Transient generator state: factory reset silences it.
                siggen_stop_immediate(SIGGEN_STOP_PRESET);
                rta_restart();

                extern uint8_t output_types[];

                // Snapshot current output types before reset clears them to
                // all-SPDIF so we can detect I2S→SPDIF transitions.
                uint8_t old_types[NUM_SPDIF_INSTANCES];
                memcpy(old_types, output_types, NUM_SPDIF_INSTANCES);

                usb_audio_drain_ring();
                // Engage the soft mute and fence Core 1 after the drain before
                // mutating shared DSP state (delay-line zeroing below touches
                // buffers Core 1 reads).  Gate held the DAC hardware mute;
                // idempotent re-assert (hold not re-armed).
                prepare_pipeline_reset(PRESET_MUTE_SAMPLES);

                // Tear down SPDIF RX across the reset (recalc + delay-line
                // zeroing mutate state the live RX path consumes; its decode-
                // timeout alarm IRQ can fire mid-mutation).  Same hazard/guard
                // as preset_load_pending and bulk_params_pending.  Restarted
                // at the end (or by process_type_switches if types changed and
                // RX is still down — it leaves caller-stopped RX alone).
                bool suspended_spdif = false;
                if (input_source_is_spdif(active_input_source) &&
                    spdif_input_get_state() != SPDIF_INPUT_INACTIVE) {
                    spdif_input_suspend();
                    spdif_prefilling = false;
                    suspended_spdif = true;
                }
                WL_PREFILL_CLEAR();   // its lock handshake reruns once preset_loading clears the way

                // Same teardown for I2S input.  flash_factory_reset() queues a
                // switch to USB, so the restart guard below normally skips;
                // the suspension still matters for the mutation window itself.
                bool suspended_i2s = false;
                if (active_input_source == INPUT_SOURCE_I2S &&
                    i2s_input_get_state() != I2S_INPUT_INACTIVE) {
                    i2s_input_stop();
                    suspended_i2s = true;
                }

                flash_factory_reset();
                dsp_recalculate_all_filters((float)audio_state.freq);
                dsp_update_delay_samples((float)audio_state.freq);
                loudness_recompute_pending = true;
                crossfeed_update_pending = true;
                spatial_update_pending = true;

                // Zero delay lines to prevent stale audio bleed-through
                delay_lines_clear();
                limiter_reset_all();

                // Transition Core 1 mode to match new output enable state
                Core1Mode new_mode = derive_core1_mode();
                if (new_mode != core1_mode) {
                    core1_mode = new_mode;
                    __sev();
                }

                if (!apply_restored_outputs(old_types)) {
                    complete_pipeline_reset();
                }

                // Restart SPDIF RX if we suspended it above (skip if an input-
                // source change is pending — that handler manages RX).
                if (suspended_spdif &&
                    input_source_is_spdif(active_input_source) &&
                    !input_source_change_pending) {
                    spdif_input_start();
                }

                // I2S input mirror (normally skipped: factory reset queues a
                // switch to USB).  Defensive parity with the preset/
                // bulk mirrors: if this ever runs, consume any restore-raised
                // I2S restart flags so the deferred handler doesn't re-restart.
                if (suspended_i2s &&
                    active_input_source == INPUT_SOURCE_I2S &&
                    !input_source_change_pending) {
                    i2s_input_start(i2s_input_should_be_master());
                    i2s_rx_pin_change_pending = false;
                    i2s_input_restart_pending = false;
                }
            }
        }

        // Handle output type change (deferred from USB ISR — needs heap allocation)
        {
            extern volatile uint8_t output_type_change_mask;
            extern volatile uint8_t pending_output_types[];

            // Gated on the non-blocking DAC hardware-mute hold.
            // process_type_switches()'s own prepare_pipeline_reset() then
            // engages the soft mute + Core 1 fence and re-asserts the
            // (already-held) hardware mute; its teardown runs after the hold.
            if (output_type_change_mask && pipeline_reset_ready()) {
                // The bits stay set until output_types holds the new map, so the
                // vendor side and the latency rules see the eventual type throughout.
                uint8_t types[NUM_SPDIF_INSTANCES];
                uint32_t f = save_and_disable_interrupts();
                uint8_t mask = output_type_change_mask;
                for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) types[i] = pending_output_types[i];
                restore_interrupts(f);
                process_type_switches(mask, types, false);
                // A request that changed meanwhile keeps its bit for the next pass.
                f = save_and_disable_interrupts();
                for (int i = 0; i < NUM_SPDIF_INSTANCES; i++)
                    if ((mask & (1u << i)) && pending_output_types[i] == types[i])
                        output_type_change_mask &= (uint8_t)~(1u << i);
                restore_interrupts(f);
            }
        }

        // PWM quality level changes (deferred from the vendor SET).
        if (pwm_level_change_mask) process_pwm_level_changes();

#if PICO_RP2350
        // ADAT bulk-output service: silence top-up every pass; deferred config
        // apply (vendor enable/pin change) through the same muted-restart
        // bracket the other output config paths use.  Reset paths that already
        // ran complete_pipeline_reset() cleared the dirty flag on the way.
        // Serviced BEFORE process_pin_changes so an ADAT disable releases its
        // GPIO before a queued slot re-pin can be installed on it.
        adat_output_task();
        if (adat_output_config_dirty && pipeline_reset_ready()) {
            prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
            complete_pipeline_reset();
        }
#endif

        // Handle deferred output data-pin reassignment (SPDIF/I2S slots).
        // Gated on the DAC hardware-mute hold like the other reset handlers;
        // process_pin_changes() mutes, repins, and restarts all slots in sync.
        {
            extern volatile uint8_t output_pin_change_mask;
            if (output_pin_change_mask && pipeline_reset_ready()) {
                uint8_t mask = output_pin_change_mask;
                output_pin_change_mask = 0;
                __dmb();
                process_pin_changes(mask);
            }
        }

        // Handle bulk parameter SET (deferred from USB IRQ)
        if (bulk_params_pending && pipeline_reset_ready()) {
            extern uint8_t output_types[];

            // Snapshot current output types BEFORE apply so we can detect
            // which slots need hardware reconfiguration afterward.  Without
            // this, bulk SET would change output_types[] in RAM while the
            // SPDIF/I2S hardware stayed in its previous configuration —
            // slots flipped to I2S would keep emitting biphase-mark on the
            // data pin, audible as loud noise on the wired-up I2S receiver.
            uint8_t old_types[NUM_SPDIF_INSTANCES];
            memcpy(old_types, output_types, NUM_SPDIF_INSTANCES);

            usb_audio_drain_ring();  // Process before full state swap
            // Engage the soft mute and fence Core 1 after the drain before
            // bulk_params_apply() mutates coefficients / matrix state Core 1
            // reads.  Gate held the DAC hardware mute; idempotent re-assert
            // (hold not re-armed).
            prepare_pipeline_reset(PRESET_MUTE_SAMPLES);

            // Tear down SPDIF RX across the full-state swap.  bulk_params_apply()
            // + dsp_recalculate_all_filters() mutate the very coefficients/matrix
            // the live SPDIF input path consumes, and pico_spdif_rx's decode-
            // timeout alarm IRQ can fire mid-mutation and touch PIO/DMA state we
            // are reconfiguring — the same hazard preset_load_pending guards. Left
            // running, this races the swap and faults the core (8s watchdog reset).
            // Restarted once at the end (or by the input-source handler if the
            // bulk payload changed the source).
            bool suspended_spdif = false;
            if (input_source_is_spdif(active_input_source) &&
                spdif_input_get_state() != SPDIF_INPUT_INACTIVE) {
                spdif_input_suspend();
                spdif_prefilling = false;
                suspended_spdif = true;
            }
            WL_PREFILL_CLEAR();

            // Same teardown for I2S input: the bulk payload can change
            // output types (role re-election), the BCK pin, the data pin
            // and the I2S rate.  Restarted once at the end.
            bool suspended_i2s = false;
            if (active_input_source == INPUT_SOURCE_I2S &&
                i2s_input_get_state() != I2S_INPUT_INACTIVE) {
                i2s_input_stop();
                suspended_i2s = true;
            }

            // Apply the received parameters.  Pin config is applied only in
            // with-preset mode (output_config_mode == 1); in independent mode the
            // device-global IO is left to apply_output_config_from_mode / the
            // explicit STORE.OUTPUT_CONFIG_SAVE, so a bulk push doesn't stomp it.
            uint16_t _occ; uint8_t _m, _d, _la, oc_mode, _mv_mode;
            preset_get_directory(&_occ, &_m, &_d, &_la, &oc_mode, &_mv_mode);
            int err = bulk_params_apply(&transient_region.bulk,
                                        oc_mode == OUTPUT_CONFIG_MODE_WITH_PRESET);
            // The flag guards bulk_param_buf against a new acquire, so it drops
            // only after the apply's last read of the payload.
            __dmb();
            bulk_params_pending = false;
            // The apply deferred its directory write (DAC mute) until the payload
            // was consumed; it lands here, inside this handler's mute bracket,
            // unless a transport took the region first (then a later pass writes it).
            if (preset_dir_flush_pending() && transient_region_flash_acquire()) {
                (void)preset_dir_flush_service();
                transient_region_flash_release();
            }
            if (err == 0) {
                float rate = (float)audio_state.freq;
                dsp_recalculate_all_filters(rate);
                dsp_update_delay_samples(rate);

                // Transition Core 1 mode to match new output enable state
                Core1Mode new_mode = derive_core1_mode();
                if (new_mode != core1_mode) {
                    core1_mode = new_mode;
                    __sev();
                }

                if (!apply_restored_outputs(old_types)) {
                    if (input_source_is_spdif(active_input_source) || SRC_IS_WL(active_input_source)) {
                        // SPDIF input: don't drain/re-enable the output pipeline.
                        // Same rationale as the preset_load_pending path.
                        reset_usb_feedback_loop();
                    } else {
                        // Resync so the post-mute restart is sample-aligned.
                        complete_pipeline_reset();
                    }
                }
            }

            // Restart SPDIF RX if we suspended it above (outside the err==0
            // guard so a rejected payload still restores RX).  Skip if the
            // bulk payload queued an input-source change — that handler owns
            // RX restart then.  Mirrors preset_load_pending.
            if (suspended_spdif &&
                input_source_is_spdif(active_input_source) &&
                !input_source_change_pending) {
                spdif_input_start();
            }

            // I2S input mirror: restart with a freshly elected role.  A bulk
            // apply may have raised i2s_rx_pin_change_pending (pin) or
            // i2s_input_restart_pending (channel-count / multichannel); the
            // restart here already picks up the new config, so clear BOTH to
            // avoid a redundant deferred restart (and its extra mute).
            if (suspended_i2s &&
                active_input_source == INPUT_SOURCE_I2S &&
                !input_source_change_pending) {
                i2s_input_start(i2s_input_should_be_master());
                i2s_rx_pin_change_pending = false;
                i2s_input_restart_pending = false;
                // Master mode only: in slave mode the stored rate is dormant
                // (the external master defines the rate; the lock machinery
                // re-rates as needed).  Check the EFFECTIVE mode: this apply
                // may itself have deferred a flip to slave, in which case the
                // live global still reads master here.
                uint8_t eff_mode = i2s_clock_mode_change_pending
                                       ? pending_i2s_clock_mode
                                       : i2s_clock_mode;
                if (eff_mode != I2S_CLOCK_MODE_SLAVE &&
                    i2s_input_rate != audio_state.freq) {
                    pending_rate = i2s_input_rate;
                    __dmb();
                    rate_change_pending = true;
                }
            }
        }

        // Handle deferred I2S clock-mode change (master <-> slave).  Runs
        // BEFORE the input-source switch so a combined apply (preset / bulk
        // params changing both) records the mode dormantly first and the
        // source switch below brings everything up in one reset.  Only a
        // live I2S source needs work: restart the input with the new role,
        // rebuild the I2S output slots' clocking (process_type_switches also
        // applies the slave-mode MCK policy), and handle MCK for the
        // no-I2S-output case here.
        if (i2s_clock_mode_change_pending) {
            if (active_input_source != INPUT_SOURCE_I2S) {
                // Dormant apply: the mode only matters while I2S is the
                // source, so just record it for the next switch into I2S.
                i2s_clock_mode_change_pending = false;
                __dmb();
                if (i2s_clock_mode != pending_i2s_clock_mode) {
                    i2s_clock_mode = pending_i2s_clock_mode;
                    uint8_t wire_mode = i2s_clock_mode;
                    notify_param_write(offsetof(WireBulkParams,
                                                input_config.i2s_clock_mode),
                                       1, &wire_mode);
                }
            } else if (pending_i2s_clock_mode == i2s_clock_mode) {
                // Redundant request (e.g. a slave-then-master toggle pair
                // consumed in one go): the live hardware already matches;
                // consume without a spurious muted rebuild.  Every path that
                // arms the flag with an unchanged value relies on this (the
                // preset/bulk apply paths defer without pre-setting the
                // global, so a real change always differs here).
                i2s_clock_mode_change_pending = false;
                __dmb();
            } else if (pipeline_reset_ready()) {
                i2s_clock_mode_change_pending = false;
                __dmb();
                prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
                if (i2s_input_get_state() != I2S_INPUT_INACTIVE) {
                    i2s_input_stop();
                }
                i2s_clock_mode = pending_i2s_clock_mode;
                rebuild_i2s_output_clocking();

                extern bool i2s_mck_enabled;
                extern uint16_t i2s_mck_multiplier;
                if (i2s_clock_mode == I2S_CLOCK_MODE_SLAVE) {
                    // External master owns all clocks; a locally generated
                    // MCK would be asynchronous to them.
                    audio_i2s_mck_set_enabled(false);
                    // Drop any pending stored-rate change that raced the flip
                    // (e.g. armed by a restore mirror or INPUT.I2S_RX_RATE just
                    // before this handler ran): in slave mode the lock
                    // machinery re-detects and re-arms the external rate.
                    rate_change_pending = false;
                } else {
                    // Back to master mode: return to the selected rate.
                    // i2s_input_stop() above already parked the soft VCXO.
                    if (i2s_input_rate != audio_state.freq) {
                        perform_rate_change(i2s_input_rate, true);
                    }
                    if (i2s_mck_enabled && i2s_input_should_be_master()) {
                        audio_i2s_mck_update_frequency(i2s_input_rate,
                                                       i2s_mck_multiplier);
                        audio_i2s_mck_set_enabled(true);
                    }
                }

                i2s_input_start(i2s_input_should_be_master());
                // The I2S main-loop block owns the drain/prefill/enable and
                // the DAC-mute release (preset_loading is set).

                // Notify at apply time (mirrors the input-source pattern).
                uint8_t wire_mode = i2s_clock_mode;
                notify_param_write(offsetof(WireBulkParams,
                                            input_config.i2s_clock_mode),
                                   1, &wire_mode);
            }
        }

        // Handle deferred ADAT clock-mode change.  Much lighter than the I2S
        // flip: the receiver is receive-only, so outputs need no structural
        // rebuild; restart the receiver in the new mode and restore the rate
        // authority.
        if (adat_clock_mode_change_pending) {
            if (pending_adat_clock_mode == adat_clock_mode) {
                adat_clock_mode_change_pending = false;
                __dmb();
            } else if (active_input_source != INPUT_SOURCE_ADAT) {
                // Dormant flip: nothing running, just adopt the mode.
                adat_clock_mode_change_pending = false;
                __dmb();
                adat_clock_mode = pending_adat_clock_mode;
                uint8_t wire_mode_p1 = (uint8_t)(adat_clock_mode + 1);
                notify_param_write(offsetof(WireBulkParams,
                                            input_config.adat_clock_mode_p1),
                                   1, &wire_mode_p1);
            } else if (pipeline_reset_ready()) {
                adat_clock_mode_change_pending = false;
                __dmb();
#if PICO_RP2350
                prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
                adat_input_stop();
                adat_clock_mode = pending_adat_clock_mode;
                if (adat_clock_mode == ADAT_CLOCK_MODE_SLAVE) {
                    // The wire rate is re-detected after lock; drop any
                    // stored-rate change that raced the flip (mirrors the
                    // I2S clock-mode handler's clear).
                    rate_change_pending = false;
                } else {
                    // Back to master: return to the selected device rate.
                    // adat_input_stop() above already parked the soft VCXO.
                    if (i2s_input_rate != audio_state.freq) {
                        perform_rate_change(i2s_input_rate, true);
                    }
                }
                adat_input_start();
                // The ADAT main-loop block owns drain/prefill/enable and the
                // DAC-mute release (preset_loading is set).

                uint8_t wire_mode_p1 = (uint8_t)(adat_clock_mode + 1);
                notify_param_write(offsetof(WireBulkParams,
                                            input_config.adat_clock_mode_p1),
                                   1, &wire_mode_p1);
#endif
            }
        }

        // Enforce receiver exclusivity once per iteration.  Legitimate
        // stop/start pairs live inside a single iteration, so anything still
        // running here against a different active source is a leak.
        stop_foreign_input_receivers(active_input_source);

        // Handle deferred input source switch
        if (input_source_change_pending) {
            uint8_t new_source = pending_input_source;
            uint8_t old_source = active_input_source;
            // Selectable, not just valid: a switch into a disabled optional SPDIF
            // (e.g. from a stored preset in INDEPENDENT mode) is consumed as
            // a no-op instead of bringing up an unclaimed GPIO.
            bool real_switch = (new_source != old_source) && input_source_selectable(new_source);

            if (!real_switch) {
                // No-op request (same / invalid source): consume without
                // engaging the mute so a redundant switch can't arm the
                // hardware mute and leave it asserted forever.
                input_source_change_pending = false;
                __dmb();
            } else if (pipeline_reset_ready()) {
                input_source_change_pending = false;
                __dmb();

                usb_audio_drain_ring();
                // Engage the soft mute and fence Core 1 after the drain before
                // the source teardown.  Gate held the DAC hardware mute;
                // idempotent re-assert (hold not re-armed).
                prepare_pipeline_reset(PRESET_MUTE_SAMPLES);

                // Stop every receiver the new source does not own, by actual
                // running state rather than by old_source.  The per-branch stops
                // below are then no-ops; they still own rate / MCK / divider work.
                stop_foreign_input_receivers(new_source);

                // Stop old source hardware.  A SPDIF-to-SPDIF input switch
                // takes this stop branch and the is-spdif start branch below:
                // full stop/reset/start on the new input's GPIO, outputs
                // muted until the new source locks.
                if (input_source_is_spdif(old_source) || SRC_IS_WL(old_source)) {
#if DSPI_RADIO
                    if (old_source == INPUT_SOURCE_BLUETOOTH) {
                        bt_audio_deselect();   // playout stops, arena released, trim parked
                        wl_prefilling = false;
                    } else
#endif
#ifdef DSPI_AIRPLAY_INPUT
                    if (old_source == INPUT_SOURCE_AIRPLAY) {
                        airplay_deselect();   // lease, advertisement and arena released, trim parked
                        wl_prefilling = false;
                    } else
#endif
#ifdef DSPI_VBAN_INPUT
                    if (old_source == INPUT_SOURCE_VBAN) {
                        vban_deselect();   // ring, buffer and arena released, trim parked
                        wl_prefilling = false;
                    } else
#endif
                    {
                        spdif_input_stop();
                        spdif_prefilling = false;
                    }

                    // Restore nominal output PIO dividers — the clock servo
                    // adjusts them during SPDIF input and they must be reset
                    // to prevent garbled audio on the new input source.
                    // perform_rate_change() recalculates all PIO dividers,
                    // filter coefficients, and resets the feedback loop.
                    // When the new source is I2S, go straight to its selected
                    // rate so the switch costs a single reset instead of two.
                    // In slave clock mode the stored I2S rate is dormant
                    // (auto-detected after lock), so stay at the current rate.
                    uint32_t target_rate = audio_state.freq;
                    if (new_source == INPUT_SOURCE_USB) {
                        target_rate = usb_audio_get_selected_rate();
                    } else if (new_source == INPUT_SOURCE_I2S &&
                               i2s_clock_mode != I2S_CLOCK_MODE_SLAVE) {
                        target_rate = i2s_input_rate;
                    } else if (new_source == INPUT_SOURCE_ADAT &&
                               adat_clock_mode != ADAT_CLOCK_MODE_SLAVE) {
                        // ADAT master mode shares the I2S device rate authority
                        target_rate = i2s_input_rate;
                    }
                    // Switching INTO I2S: defer the output restart + mute release
                    // to the I2S prefill block (active_input_source is still
                    // SPDIF here, so complete_pipeline_reset()'s I2S guard can't
                    // fire).  Switching INTO another SPDIF input: defer likewise,
                    // so the SPDIF lock/prefill block owns the restart and the
                    // outputs stay muted until the new input locks (same flow as
                    // USB to SPDIF).  Switching INTO ADAT: defer to its
                    // lock/prefill block the same way.  Switching to USB:
                    // complete_pipeline_reset() runs here.
                    perform_rate_change(target_rate,
                                        new_source == INPUT_SOURCE_I2S ||
                                        new_source == INPUT_SOURCE_ADAT ||
                                        input_source_is_spdif(new_source) || SRC_IS_WL(new_source));
                    dsp_update_delay_samples((float)target_rate);

                    // Reset DSP state to prevent stale SPDIF data leaking
                    leveller_reset_pending = true;
                    pipeline_reset_cpu_metering();
                } else if (old_source == INPUT_SOURCE_I2S) {
                    i2s_input_stop();

                    // USB endpoint rate is retained while another source is
                    // active; apply it now without letting USB retune I2S live.
                    if (new_source == INPUT_SOURCE_USB) {
                        uint32_t target_rate = usb_audio_get_selected_rate();
                        if (target_rate != audio_state.freq) {
                            perform_rate_change(target_rate, false);
                            dsp_update_delay_samples((float)target_rate);
                        }
                    }

                    // MCK was running for the external source; stop it when
                    // no I2S output still needs it.
                    if (i2s_mck_enabled && i2s_input_should_be_master()) {
                        audio_i2s_mck_set_enabled(false);
                    }

                    // Reset DSP state to prevent stale I2S data leaking
                    leveller_reset_pending = true;
                    pipeline_reset_cpu_metering();
                }
#if PICO_RP2350
                else if (old_source == INPUT_SOURCE_ADAT) {
                    adat_input_stop();
                    adat_prefilling = false;

                    // USB endpoint rate is retained while another source is
                    // active; apply it now (mirrors the I2S branch).
                    if (new_source == INPUT_SOURCE_USB) {
                        uint32_t target_rate = usb_audio_get_selected_rate();
                        if (target_rate != audio_state.freq) {
                            perform_rate_change(target_rate, false);
                            dsp_update_delay_samples((float)target_rate);
                        }
                    }

                    // Reset DSP state to prevent stale ADAT data leaking
                    leveller_reset_pending = true;
                    pipeline_reset_cpu_metering();
                }
#endif

                // Regenerate input-channel default names for the new source —
                // ALL input channels, including the multichannel extras (2..7),
                // so 4/6/8-ch I2S and USB inputs relabel ("USB 3" -> "I2S 3"),
                // not just the stereo pair.  Custom names are preserved by
                // string-inequality.  RAM-only; persisted on STORE.PRESET_SAVE.
                {
                    extern uint8_t output_types[];
                    for (int ch = 0; ch < NUM_INPUT_CHANNELS; ch++) {
                        char old_default[PRESET_NAME_LEN];
                        char new_default[PRESET_NAME_LEN];
                        get_default_channel_name(ch, old_source, output_types, old_default);
                        get_default_channel_name(ch, new_source, output_types, new_default);
                        if (strcmp(old_default, new_default) == 0) continue;
                        if (strcmp(channel_names[ch], old_default) != 0) continue;
                        memcpy(channel_names[ch], new_default, PRESET_NAME_LEN);
                        notify_param_write(
                            (uint16_t)(offsetof(WireBulkParams, channel_names.names) + ch * WIRE_NAME_LEN),
                            WIRE_NAME_LEN, channel_names[ch]);
                    }
                }

                // The USB ring slots live in the input capture arena. Claim it
                // before the flip; on leaving USB, no push can follow the flip,
                // so flush and release before the new receiver's start claims.
                if (new_source == INPUT_SOURCE_USB) usb_audio_arena_claim();
                active_input_source = new_source;
                if (old_source == INPUT_SOURCE_USB) usb_audio_arena_release();
                rta_restart();

                // The option in force depends on the source (low latency needs a
                // stream input); re-derive it before the new source's restart or
                // prefill, which re-anchors every ring at the result.
                output_latency_apply(audio_state.freq, new_source);
                dsp_update_delay_samples((float)audio_state.freq);

                // Drop any pending rate change armed for the OLD source (e.g.
                // a USB SET_CUR that landed after this iteration's rate-change
                // handler already ran, or a detector arm that raced the
                // switch).  Left set, it would fire next iteration and retune
                // the pipeline under the NEW source; the original decorative-
                // USB bug through a side door.  Every path below re-derives
                // the rate itself: the SPDIF-source branch already called
                // perform_rate_change, SPDIF/I2S targets re-arm via their
                // lock/prefill machinery, and the USB target re-checks the
                // retained endpoint selection after its reset.  Mirrors the
                // clock-mode flip handler's clear.  Placed after the source
                // flip so an IRQ arm during the teardown above is also caught;
                // from here on, only the new source can legitimately arm.
                rate_change_pending = false;

                // Notify the LG Sound Sync module of the source change.
                // On a switch away from SPDIF it demotes to absent without
                // touching vol_mul (audio_thaw_host_volume() below
                // handles vol_mul on USB transitions); on a switch into
                // SPDIF it re-arms the streaks for fresh detection.
                lg_sound_sync_on_input_source_change(active_input_source);

                // I2S output slots change clocking at the slave-mode boundary
                // (internal clkout/dataout <-> external-clock program), and
                // MCK policy flips with them.  Rebuild whenever a source
                // switch crosses into or out of slave-clocked I2S.  active
                // source is already the NEW one, so process_type_switches
                // elects the correct clocking; the extra reset it performs
                // stays muted (preset_loading is set).
                if (i2s_clock_mode == I2S_CLOCK_MODE_SLAVE &&
                    (old_source == INPUT_SOURCE_I2S || new_source == INPUT_SOURCE_I2S)) {
                    rebuild_i2s_output_clocking();
                }

                // Start new source hardware
                if (input_source_is_spdif(new_source)) {
                    spdif_input_start();
                    // Don't complete_pipeline_reset yet — output stays muted
                    // until SPDIF lock is acquired (input_service_handshakes)
#if DSPI_RADIO
                } else if (new_source == INPUT_SOURCE_BLUETOOTH) {
                    bt_audio_select();   // muted until the playout is ready, as S/PDIF waits for lock
#endif
#ifdef DSPI_AIRPLAY_INPUT
                } else if (new_source == INPUT_SOURCE_AIRPLAY) {
                    airplay_select();   // muted until a stream records
#endif
#ifdef DSPI_VBAN_INPUT
                } else if (new_source == INPUT_SOURCE_VBAN) {
                    vban_select();   // muted until a stream locks
#endif
                } else if (new_source == INPUT_SOURCE_I2S) {
                    // Apply rate + MCK and start the input, but do NOT enable
                    // outputs here.  The mute is already engaged (the
                    // prepare_pipeline_reset above), so the main-loop I2S block
                    // drains the outputs, prefills the rings to the target, and
                    // starts them in sync.  This gives I2S the same startup
                    // fill margin as USB/SPDIF instead of whatever low level the
                    // transient leaves.
                    i2s_input_bringup_prefill();
                }
#if PICO_RP2350
                else if (new_source == INPUT_SOURCE_ADAT) {
                    // Master mode: apply the selected device rate (shared with
                    // I2S master mode) if the old-source branch above did not
                    // already retune to it.  Slave mode detects the wire rate
                    // and arms its own change after lock.
                    if (adat_clock_mode == ADAT_CLOCK_MODE_MASTER &&
                        i2s_input_rate != audio_state.freq) {
                        perform_rate_change(i2s_input_rate, true);
                        dsp_update_delay_samples((float)i2s_input_rate);
                    }
                    adat_input_start();
                    // Outputs stay muted until frame sync locks; the main-loop
                    // ADAT block owns drain/prefill/enable + the mute release.
                }
#endif
                else {
                    // Switching to USB: flush stale ring data, complete reset
                    usb_audio_flush_ring();
                    complete_pipeline_reset();

                    audio_thaw_host_volume();

                    // Close the switch-window race: a host SET_CUR that
                    // landed after the old-source branch read the retained
                    // selection but before active_input_source flipped above
                    // was recorded without arming (USB was not the active
                    // source yet), and the switch applied the older value.
                    // Re-check now that USB owns the pipeline; the deferred
                    // handler performs the retune.
                    uint32_t usb_rate = usb_audio_get_selected_rate();
                    if (usb_rate != audio_state.freq) {
                        pending_rate = usb_rate;
                        __dmb();
                        rate_change_pending = true;
                    }
                }

                printf("Input source: %u -> %u\n",
                       (unsigned)old_source, (unsigned)new_source);

                // Notify host that the active input source has changed.
                // Source tag carries through from the SET dispatcher if
                // this came from INPUT.SOURCE.
                uint8_t wire_src = (uint8_t)active_input_source;
                notify_param_write(offsetof(WireBulkParams, input_config.input_source),
                                   1, &wire_src);
                // The active input channel count can change with the source
                // (USB alt count / I2S count / stereo for S/PDIF).  Push the
                // input-format event so a host driving relayout off it reacts to
                // the switch, mirroring the USB-alt-change path.
                notify_push_input_format(active_input_channel_count());
            }
        }

        // Handle deferred SPDIF RX pin hot-swap. Set when the ACTIVE SPDIF
        // input's pin is updated (by vendor command, bulk params apply, or
        // preset load) while that input is the live source; restart picks up
        // the new GPIO via spdif_rx_active_pin(). RX library teardown is too
        // heavy for USB ISR context, so we run stop/start here.
        // Persistence is slot-scoped (STORE.PRESET_SAVE), so no flash
        // write happens here.
        extern volatile bool spdif_rx_pin_change_pending;
        if (spdif_rx_pin_change_pending) {
            spdif_rx_pin_change_pending = false;
            if (input_source_is_spdif(active_input_source) &&
                spdif_input_get_state() != SPDIF_INPUT_INACTIVE) {
                // Fade before stopping the receiver: once RX is down the
                // producer is gone and prepare_pipeline_reset()'s settle has
                // nothing left to fade with, so the swap would cut live audio.
                pipeline_settle_to_silence();
                spdif_input_suspend();
                spdif_prefilling = false;
                // Restart on the new pin; outputs stay muted until lock
                // is acquired (input_service_handshakes).
                prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
                spdif_input_start();
            }
        }

        // Handle deferred ADAT input restart: pin hot-swap while ADAT is the
        // live source (same shape as the SPDIF pin swap above).  When ADAT
        // is not the active source the new pin is only a stored preference.
        if (adat_input_restart_pending) {
            adat_input_restart_pending = false;
#if PICO_RP2350
            if (active_input_source == INPUT_SOURCE_ADAT &&
                adat_input_get_state() != ADAT_INPUT_INACTIVE) {
                // Fade first, for the same reason as the SPDIF pin swap
                // above: stopping the receiver removes the producer.
                pipeline_settle_to_silence();
                adat_input_stop();
                adat_prefilling = false;
                prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
                adat_input_start();
            }
#endif
        }

        // Handle deferred I2S RX restarts: data-pin hot-swap and full
        // restart after a BCK pin change in the input-master role.  Gated on
        // pipeline_reset_ready() like every other reset handler.  Outputs are
        // left muted after the restart; input_service_handshakes() prefills
        // the rings to the target and enables them in sync, so no explicit
        // complete_pipeline_reset() is needed here.
        if ((i2s_rx_pin_change_pending || i2s_input_restart_pending) &&
            pipeline_reset_ready()) {
            i2s_rx_pin_change_pending = false;
            i2s_input_restart_pending = false;
            if (active_input_source == INPUT_SOURCE_I2S &&
                i2s_input_get_state() != I2S_INPUT_INACTIVE) {
                prepare_pipeline_reset(PRESET_MUTE_SAMPLES);
                i2s_input_stop();
                i2s_input_start(i2s_input_should_be_master());
            }
        }

        LOOP_PROF(LP_DELIVERY_END);
        deliver_stream_input();

        // Bench diagnostics: once-per-second CLKDIAG console dump (internally
        // throttled).  No-op when DSPI_CLOCK_DIAG is 0.
        clock_diag_poll();
#ifdef DSPI_WIRECAP
        wirecap_poll();
#endif

#if !DSPI_RADIO
        status_led_gpio_poll(time_us_32());
#endif
    }
}
