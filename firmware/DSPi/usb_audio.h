/*
 * USB Audio Interface Header for DSPi
 * pico-extras usb_device UAC1 implementation
 */

#ifndef USB_AUDIO_H
#define USB_AUDIO_H

#include "config.h"
#include "pico/types.h"
#include "loudness.h"
#include "leveller.h"

// ----------------------------------------------------------------------------
// AUDIO STATE (exposed to Main)
// ----------------------------------------------------------------------------

typedef struct {
    uint32_t freq;
    int16_t volume;
    int16_t vol_mul;
    bool mute;
} AudioState;

extern volatile AudioState audio_state;
extern volatile bool bypass_master_eq;

// Per-input-channel preamp gain (indexed by input channel: 0=USB L, 1=USB R,
// 2..7 = extra channels in RP2350 8-channel USB mode)
extern volatile float global_preamp_db[NUM_INPUT_CHANNELS];
extern volatile int32_t global_preamp_mul[NUM_INPUT_CHANNELS];
extern volatile float global_preamp_linear[NUM_INPUT_CHANNELS];

// Active USB input channel count: 2 (stereo alts 1/2) or 4/6/8
// (RP2350 alts 3..6). Used by the input-agnostic audio pipeline to
// select the number of active input channels. Always 2 on RP2040.
extern volatile uint8_t usb_input_channels;

// Longest gap between audio-carrying host packets since reset_buffer_watermarks(),
// in microseconds (SYS.USB_AUDIO_STATUS).  Unlike spdif_underruns it is not capped at 50 ms:
// a host that stops sending without closing the stream shows here.
extern volatile uint32_t usb_audio_worst_packet_gap_us;

// Host-selected rate for the USB playback endpoint.  This remains distinct
// from audio_state.freq while another input source owns the live pipeline.
uint32_t usb_audio_get_selected_rate(void);

// Master volume — device-side ceiling on all output (does not affect DSP stages)
extern volatile float master_volume_db;
extern volatile float master_volume_linear;
extern volatile int32_t master_volume_q15;

// Vendor-channel user mute (ROUTE.USER_MUTE).  Separate from audio_state.mute
// because the two have different gating semantics: UAC1 mute is USB-gated by the
// audio pipeline (the OS mute key must not silence SPDIF playback), whereas the
// vendor channel always applies, symmetric with ROUTE.USER_VOLUME's
// always-apply contract.  Pipeline ORs them: muted = (audio_state.mute &&
// host_active) || user_mute.  audio_state.volume IS shared with UAC1 because the
// volume value itself is source-agnostic (the gating is inside the apply call,
// not the field), so no parallel field is needed for volume.
extern volatile bool user_mute;

// Loudness compensation
extern volatile bool loudness_enabled;
extern volatile float loudness_ref_spl;
extern volatile float loudness_intensity_pct;
extern volatile bool loudness_treble_enabled;   // false: bass shelf only (DYN.LOUDNESS_TREBLE)
// Set by anything that changes the coefficients' inputs (volume, enable, ref
// SPL, intensity, rate); the main loop clears it and calls loudness_update_begin().
extern volatile bool loudness_recompute_pending;
// Output-channel mask: bit k = compensate output k (see loudness.h)
extern volatile uint16_t loudness_output_mask;
// The vol_index paired with vol_mul, whichever owner drives it (USB, LG Sound
// Sync); loudness coefficients are computed for it, never for audio_state.volume.
// 0 at boot, matching vol_mul's BSS-zero state before the first volume set.
extern volatile uint8_t effective_vol_index;

// Crossfeed
#include "crossfeed.h"
extern volatile CrossfeedConfig crossfeed_config;
extern volatile bool crossfeed_update_pending;

// Psychoacoustic bass (config/state/coeffs live in psybass.c)
#include "psybass.h"

// Subharmonic synthesizer (config/state/coeffs live in subharm.c)
#include "subharm.h"

// Volume Leveller
extern volatile LevellerConfig leveller_config;
extern volatile bool leveller_update_pending;
extern volatile bool leveller_reset_pending;
extern volatile bool leveller_bypassed;
extern LevellerCoeffs leveller_coeffs;
extern LevellerState leveller_state;

// Matrix Mixer
extern MatrixMixer matrix_mixer;

// ----------------------------------------------------------------------------
// EQ UPDATE FLAGS (for main loop to handle)
// ----------------------------------------------------------------------------

extern volatile bool eq_update_pending;
extern volatile EqParamPacket pending_packet;
// Linkwitz Transform target Qp (Q*512); latched with pending_packet, consumed by the eq_update_pending handler.
extern volatile uint16_t pending_eq_qp_x512;
extern volatile bool rate_change_pending;
extern volatile uint32_t pending_rate;
#ifdef DSPI_WIRECAP
// Bench rig only: the host's rate request path, without a USB audio stream.
void wirecap_usb_set_selected_rate(uint32_t rate);
#endif
extern volatile bool bulk_params_pending;
extern volatile bool output_type_switch_in_progress;
extern char channel_names[NUM_CHANNELS][PRESET_NAME_LEN];
// Compute the canonical default name for a channel given input source and output slot types.
// `output_types` may be NULL when `ch` is an input channel.
void get_default_channel_name(int ch, uint8_t input_source,
                              const uint8_t *output_types, char *buf);

// Core 1 mode derivation (used by preset load and bulk params)
Core1Mode derive_core1_mode(void);

// ----------------------------------------------------------------------------
// OUTPUT SLOT STATE
// ----------------------------------------------------------------------------

extern uint8_t output_pins[];
extern uint8_t output_types[];
// PWM slots: right-channel GPIO (the slice partner of output_pins[i] or its alias) and
// quality level. Kept for every slot, used only while the slot is OUTPUT_TYPE_PWM.
extern uint8_t output_pins_r[];
extern uint8_t output_pwm_levels[];
extern struct audio_pwm_instance *pwm_instance_ptrs[];
extern struct audio_spdif_instance *spdif_instance_ptrs[];
extern struct audio_i2s_instance *i2s_instance_ptrs[];
extern uint32_t output_rate_hz;
// Per-slot output ring storage, shared by the slot's S/PDIF and I2S
// instances across output-type switches (see usb_audio.c). Sized by the
// S/PDIF ring geometry; the row length macro comes from pico/audio_spdif.h,
// so include it only where that header is already present.
#include "pico/audio_spdif.h"
extern uint8_t slot_ring_store[][PICO_AUDIO_SPDIF_RING_BYTES];

// I2S clock configuration
extern uint8_t i2s_bck_pin;
extern uint8_t i2s_mck_pin;
extern bool    i2s_mck_enabled;
extern uint16_t i2s_mck_multiplier;

// ----------------------------------------------------------------------------
// DEFERRED COMMAND FLAGS (written by vendor SET, read by main loop)
// ----------------------------------------------------------------------------

extern volatile bool flash_set_name_pending;
extern uint8_t flash_set_name_slot;
extern char    flash_set_name_buf[];

extern volatile bool flash_set_startup_pending;
extern uint8_t flash_set_startup_mode;
extern uint8_t flash_set_startup_slot;

extern volatile bool flash_set_output_config_mode_pending;
extern uint8_t flash_set_output_config_mode_val;
extern volatile bool flash_set_output_latency_pending;
extern uint8_t flash_set_output_latency_id;
extern volatile bool flash_save_output_config_pending;

extern volatile bool flash_set_master_volume_mode_pending;
extern uint8_t flash_set_master_volume_mode_val;
extern volatile bool flash_save_master_volume_pending;

// DAC hardware mute deferred state.  See usb_audio.c for documentation.
// Declared here as forward-declared opaque-pointer-style — the full type
// (DacHwMuteConfig from dac_hw_mute.h) is included in usb_audio.c.  This
// header avoids dragging dac_hw_mute.h into every translation unit that
// includes usb_audio.h.
struct DacHwMuteConfig;
extern volatile bool flash_set_dac_hw_mute_pending;
extern volatile bool dac_hw_mute_test_pending;

extern volatile bool flash_set_spdif_rx_pin_pending;

// External control interface (UART / I2C) config apply+persist, deferred to
// the main loop.  Last-status bytes feed XPORT.STATUS.
extern volatile bool ctrl_set_uart_pending;
extern UartCtrlConfig ctrl_set_uart_val;
extern volatile uint8_t ctrl_uart_last_status;
extern volatile bool ctrl_set_i2c_pending;
extern I2cCtrlConfig ctrl_set_i2c_val;
extern volatile uint8_t ctrl_i2c_last_status;

extern volatile bool preset_save_pending;
extern volatile bool preset_load_pending;
extern volatile bool factory_reset_pending;
extern volatile uint8_t pending_preset_load_slot;
extern volatile uint8_t pending_preset_save_slot;
extern volatile uint16_t preset_delete_mask;

extern volatile uint8_t output_type_change_mask;

// BCK of the clock pair the live I2S output slots run on, or 0xFF (main.c).
uint8_t i2s_outputs_live_bck_pin(void);
extern volatile uint8_t pending_output_types[];
extern volatile uint8_t output_pin_change_mask;
// PWM level change, deferred to the main loop like type switches (bit N = slot N).
extern volatile uint8_t pwm_level_change_mask;
extern volatile uint8_t pending_pwm_levels[];
extern volatile bool stream_restart_resync_pending;

// Sync state (used by vendor GET handler for buffer stats)
extern volatile bool sync_started;

// ----------------------------------------------------------------------------
// VOLUME CONSTANT (shared by audio_set_volume and vendor command handlers)
// ----------------------------------------------------------------------------

#define CENTER_VOLUME_INDEX 60

// ----------------------------------------------------------------------------
// SHARED HELPERS (defined in usb_audio.c, called from the vendor/ handlers)
// ----------------------------------------------------------------------------

// Ring buffer accessor (audio_ring is static in usb_audio.c)
uint32_t usb_audio_ring_overrun_count(void);

int32_t preamp_linear_to_q28(float linear);
void update_preamp(uint8_t ch, float db);
void update_master_volume(float db);

// Update the user-perceived volume — same quantity the UAC1 host slider drives.
// Writes audio_state.volume in 8.8-fixed-point dB encoding so a subsequent UAC1
// GET_CUR roundtrips the same value, then unconditionally calls
// apply_vol_index_to_audio() so vol_mul AND the loudness-coefficient pointer
// follow.  Bypasses the input-source guard inside audio_set_volume() —
// vendor/hardware-control callers want the change applied immediately, not
// silently cached for a future SPDIF→USB switch.  Caller-side conventions
// (e.g. "Console only writes during non-USB input") are not enforced here.
void update_user_volume(float db);

// Apply a vol_index in [0..CENTER_VOLUME_INDEX] to the live audio path.
// Updates audio_state.vol_mul (consumed click-free by the audio pipeline's
// per-packet ramp) and marks the loudness coefficients for recompute; they
// follow within a few main-loop passes.  Does NOT touch audio_state.volume: the
// caller owns whether the host's reported volume is changing or re-applied.
//
// Single funnel for every owner of the user-perceived volume (USB host
// slider via audio_set_volume(), LG Sound Sync via lg_sound_sync.c, etc.) so
// loudness compensation always tracks the same quantity that drives vol_mul.
//
// Main-loop only.  vol_mul is a 16-bit field that on RP2040 is not single-
// instruction atomic relative to the audio pipeline reading it; the existing
// pipeline code tolerates that races through the per-packet ramp, but the
// design intent is for this to be called from the main thread.
void apply_vol_index_to_audio(uint8_t vol_index);

// ----------------------------------------------------------------------------
// API
// ----------------------------------------------------------------------------

void usb_sound_card_init(void);

// UAC1 host volume write.  Applies and returns true only while USB is the input
// source; otherwise parks the value and leaves audio_state.volume untouched.
bool audio_set_volume(int16_t volume);

// On a switch to USB, apply a host volume parked while another input was live.
// No-op if a vendor, control-surface or preset write has superseded it.
void audio_thaw_host_volume(void);

// Push a master-volume change to the host over the interrupt IN endpoint.
// Called internally from update_master_volume(); the ROUTE.MASTER_VOLUME
// handler (vendor/vc_page_route.c) brackets its update_master_volume() call with notify_master_vol_host_initiated so
// the echo-suppression #define (NOTIFY_SUPPRESS_HOST_ECHO) can distinguish
// host-originated from device-originated changes.  Only sets pending state;
// the actual xfer fires from usb_notify_tick() (main loop) or xfer_cb.
void usb_notify_master_volume(float db);
extern volatile bool notify_master_vol_host_initiated;

// Drain any pending device→host notifications to the interrupt IN endpoint.
// Called once per iteration from the main loop in main.c.
void usb_notify_tick(void);

// USB audio ring buffer — main-loop entry points for decoupled DSP processing
void usb_audio_drain_ring(void);   // Process all pending USB audio packets
void usb_audio_flush_ring(void);   // Discard stale ring data + reset gap timestamp
void usb_audio_arena_claim(void);    // Source switch into USB, before the flip
void usb_audio_arena_release(void);  // Source switch out of USB, after the flip
bool usb_audio_stream_active(void); // Packets arriving within the gap threshold

// Exposed in usb_descriptors.h (populated by main.c from the chip unique ID).

#endif // USB_AUDIO_H
