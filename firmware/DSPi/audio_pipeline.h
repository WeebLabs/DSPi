/*
 * audio_pipeline.h — Input-agnostic DSP pipeline for DSPi
 *
 * Extracted from usb_audio.c: process_input_block() and associated
 * pipeline state (loudness filter state, crossfeed, leveller, preset
 * mute envelope, CPU metering, buffer watermarks).
 */

#ifndef AUDIO_PIPELINE_H
#define AUDIO_PIPELINE_H

#include "pico.h"
#include "config.h"

// Generic DSP pipeline entry point — processes buf_l/buf_r through
// loudness, EQ, leveller, crossfeed, matrix mixer, per-output
// EQ/gain/delay, and output encoding.
// buf_l[] and buf_r[] must be filled by the caller before invoking.
void process_input_block(uint32_t sample_count);

// Number of active input channels for the current input source: the USB alt's
// channel count, the I2S input channel count, or the stereo pair for S/PDIF;
// clamped to NUM_INPUT_CHANNELS.  Single source of truth for the DSP pipeline's
// input dimension AND the host-visible status (INPUT.STATUS), so the two can
// never disagree about how many inputs are live.
uint8_t active_input_channel_count(void);

// Reset CPU load metering state — called on audio gap detection
void pipeline_reset_cpu_metering(void);

#if DSPI_RADIO
// Silence frames the underrun recovery has skipped the slot by (its underrun_frames; a stats reset or a
// type switch zeroes it): source time played without audio, which a buffered input owes (bt_audio.c).
uint32_t slot_skipped_frames(uint slot);
// Once per radio share window: with no packet since the last call, publishes cpu0_load as the shares alone.
void cpu0_load_idle_publish(void);
#endif

// ---------------------------------------------------------------------------
// Preset/reset mute envelope: observation and control
//
// The envelope is the final output gain applied to every slot (see
// update_preset_mute_envelope in audio_pipeline.c).  These entry points let
// the pipeline-reset bracket in main.c fade the wire to silence BEFORE it
// stops any clock, and prove it got there, instead of arming a mute and
// tearing down in the same breath.  All are main-thread only.
// ---------------------------------------------------------------------------

// The outputs are muted while it is set. The audio path clears it after preset_mute_counter
// samples, or the prefill handshake of the active input does.
extern volatile bool preset_loading;
extern volatile uint32_t preset_mute_counter;
#define PRESET_MUTE_SAMPLES  256     // about 5 ms at 48 kHz
// Added to the DAC hardware-mute hold when it sets the counter: were the mute to end first, the
// handshake that waits for that hold would never run. Covers the passes between the two.
#define PRESET_MUTE_HOLD_MARGIN_MS  120u

// Drive the envelope to zero for the next `samples` samples of audio without
// touching `preset_loading` (which doubles as the input prefill-handshake
// signal).  Refreshable: each call restarts the countdown, so a waiter calls
// it every iteration; if the waiter disappears the request expires on its own
// and audio fades back up.
void pipeline_request_soft_mute(uint32_t samples);

// Like pipeline_request_soft_mute() but never shortens a longer outstanding
// request, so a second requester cannot cut another's dwell short.
void pipeline_hold_soft_mute(uint32_t samples);

// Drop the request from pipeline_request_soft_mute() immediately.  Used once
// `preset_loading` has taken ownership of the mute.
void pipeline_clear_soft_mute_request(void);

// True once a processed packet has actually rendered the envelope down to
// zero, i.e. the fade-out is complete in the audio that has been produced,
// not merely armed.
bool pipeline_mute_is_silent(void);

// Force the envelope (and the per-packet ramp's starting value) to zero.  For
// the case where no producer is running: the envelope only advances when a
// packet is processed, so elapsed time alone can never complete a fade.
void pipeline_latch_mute_silence(void);

// Longest configured per-output delay, in samples.  The mute gain is applied
// ahead of the delay lines, so a fade-out is only truly on the wire once this
// many samples have been pushed through behind it.
uint32_t pipeline_max_active_delay_samples(void);

// Shared input sample buffers (filled by active input source)
#if PICO_RP2350
extern float buf_l[192], buf_r[192];
extern float buf_out[NUM_OUTPUT_CHANNELS][192];
// Extra input channels 2..7 for multichannel input modes (inputs 0/1 remain
// buf_l/buf_r, shared with every input source).  Written by the 8-channel USB
// deinterleave AND the multichannel I2S deinterleave; read by the matrix only
// when n_active_inputs > 2 (active_input_channel_count()), so stale contents can
// never leak into stereo or S/PDIF processing.
extern float buf_in_ext[NUM_INPUT_CHANNELS - NUM_STEREO_INPUTS][192];

// Last float pass over output pairs [first_pair, first_pair + n_pairs): RTA tap,
// peak/clip metering, in-place S24 conversion of the rows and the output delay at
// delay_widx (meters see the pre-delay signal). Both cores call it for their own
// pairs; see "Output metering and finalization" in current_architecture.md.
// Returns a mask of absolute pair indices whose slots must play silence (both outputs disabled).
uint8_t output_pairs_meter_finalize(int first_pair, int n_pairs, bool finalize_s24,
                                    uint32_t n, uint32_t delay_widx);
#else
extern int32_t buf_l[192], buf_r[192];
extern int32_t buf_out[NUM_OUTPUT_CHANNELS][192];

// Converts pair's two Q28 rows to S24 in place (zeroed when both outputs are
// disabled) and runs their output delay at delay_widx. Call after every Q28 reader.
void output_pair_finalize_q28(int pair, uint32_t n, uint32_t delay_widx);
#endif

// Buffer statistics helpers (used by the vendor/ handlers and pipeline)
uint get_slot_consumer_fill(uint slot);
// Sample-granular fill in buffer units (0..16) for the clock servo;
// negative when no valid reading exists (type switch, slot not running).
float get_slot_consumer_fill_frac(uint slot);
// True once the slot's ring holds output_ring_target_frames (the prefill
// threshold); false while no valid reading exists.
bool slot_fill_at_target(uint slot);
// Delivery bounds for one stream-input call: returns the most frames it may
// deliver and sets *min_frames to the fewest worth a call (the latency option's
// batch). While the slots are stopped for a prefill both shrink to what brings
// slot 0 to the target, so the outputs start on it; 0 means wait for the start.
uint32_t producer_block_bounds(uint32_t *min_frames);
bool output_rings_any_enabled(void);
bool output_rings_any_slip_stopped(void);
// Blocking ramp of the masked running PWM slots to 0 % duty (call before a
// reboot or anything that releases their pins). False on timeout.
bool output_pwm_ramp_down(uint8_t slot_mask, uint32_t timeout_ms);
// Ramp wait bound: the 20 ms ramp plus pump latency.
#define OUTPUT_PWM_RAMP_TIMEOUT_MS 50u

// Ring health (SYS.PIPELINE_STATS): blocks refused by group admission
// (cumulative), and the lowest enabled-slot fill seen just before a write, in
// frames (UINT32_MAX = none since reset_buffer_watermarks()).
extern volatile uint32_t output_ring_drops;
extern volatile uint32_t output_ring_min_prewrite;
// Worst gap between input deliveries since reset_buffer_watermarks(), in
// microseconds (SYS.PIPELINE_STATS): how long a stream input can go unread, which
// bounds the usable latency margin. Marked by each pipeline_service_producer().
extern volatile uint32_t input_delivery_worst_gap_us;
void input_delivery_mark(void);
// Ring stale-audio protection (see audio_pipeline.c): main-loop idle pump and
// a one-shot full-ring silence stamp.
void output_rings_idle_pump(void);
void output_rings_stamp_silence_ahead(void);
// Stall bracket: while open, a RAM-resident timer alarm keeps every enabled
// ring stamped with framed silence ahead of its reader. Open only where no
// ring is written, reset or torn down. Nestable.
void output_rings_stall_init(void);
void output_rings_stall_begin(void);
void output_rings_stall_end(void);
// NVIC bit of the stall alarm, for the flash blackout keep mask (0 before init).
uint32_t output_rings_stall_nvic_mask(void);
// Fade drain: latch write positions when the mute envelope reaches zero, then
// poll until every enabled reader has played extra_frames past them.
void output_rings_silence_mark_arm(uint32_t extra_frames);
bool output_rings_silence_mark_reached(void);
#if PICO_RP2350
// Signed ring fill in frames (negative = reader ahead of writer); 0 when the
// slot is not running.  RAM-resident; the ADAT output anchors to it.
int32_t output_ring_fill_signed(uint slot);
#endif
// Live sample-granular fill in frames; false = no valid reading.
bool get_slot_consumer_fill_frames(uint slot, uint32_t *frames);
void get_slot_consumer_stats(uint slot, uint *cons_free,
                             uint *cons_prepared, uint *playing);
void reset_buffer_watermarks(void);

// Buffer watermark state (read by vendor GET handlers)
extern uint16_t buffer_stats_sequence;
extern uint8_t spdif_consumer_min_fill_pct[];
extern uint8_t spdif_consumer_max_fill_pct[];

// True when a block since the last call left an enabled output above -70 dBFS, after volume and
// mute. Every block counts, which polling the meters would not give.
bool pipeline_take_output_audible(void);

#endif // AUDIO_PIPELINE_H
