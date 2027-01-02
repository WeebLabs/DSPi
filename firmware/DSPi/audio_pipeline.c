/*
 * audio_pipeline.c — Input-agnostic DSP pipeline for DSPi
 *
 * Extracted from usb_audio.c: process_input_block() and associated
 * pipeline state (preset mute envelope, CPU metering, buffer watermarks).
 *
 * All output slot state DEFINITIONS remain in usb_audio.c; this file
 * accesses them via extern declarations in usb_audio.h.
 */

#include "audio_pipeline.h"
#include "usb_audio.h"
#include "audio_input.h"
#include "spdif_input.h"
#include "i2s_input.h"
#include "config.h"
#include "dsp_pipeline.h"
#include "crossover.h"
#include "loudness.h"
#include "tone.h"
#include "crossfeed.h"
#include "spatial.h"
#include "leveller.h"
#include "core1_worker.h"
#include "siggen.h"
#include "rta.h"
#include "upmix.h"
#include "tube.h"
#include "limiter.h"
#include "adat_output.h"
#include "output_s24.h"
#include "matrix_mix.h"
#include "loopback.h"   // DSPI_LOOPBACK slot-0 capture tap (self-guarded; empty otherwise)
#include "output_latency.h"
#if DSPI_RADIO
#include "bt_audio.h"
#include "wireless.h"
#endif
#include "audio_input.h"
#ifdef DSPI_AIRPLAY_INPUT
#include "airplay.h"
#endif
#include "pico/audio_spdif.h"
#include "pico/audio_i2s_multi.h"
#include "pico/audio_pwm_multi.h"
#include "hardware/timer.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/dma.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

// Defined with the buffer statistics helpers below.
static bool output_rings_pre_give(uint32_t frames);
static void output_rings_write_block(uint32_t frames, uint8_t silent_slots);

// spdif0_consumer_fill is defined in usb_audio.c and read by main.c
extern volatile uint8_t spdif0_consumer_fill;

// ----------------------------------------------------------------------------
// PIPELINE STATE (moved from usb_audio.c)
// ----------------------------------------------------------------------------

// Loudness compensation filter state lives in loudness.c
// (loudness_output_state[NUM_OUTPUT_CHANNELS], shared with the Core 1 worker).

// Subharm decimation phase reference: absolute sample count of the packet start.
static uint32_t sh_sample_ctr = 0;

// Crossfeed per-pair state and published coefficients live in crossfeed.c
// (crossfeed_pair_state[NUM_SPDIF_INSTANCES], current_crossfeed_coeffs).

// Volume Leveller state
LevellerCoeffs leveller_coeffs;
LevellerState leveller_state;

// Shared output buffer — file scope so Core 1 can access via pointer
#if PICO_RP2350
float buf_out[NUM_OUTPUT_CHANNELS][192];
#else
int32_t buf_out[NUM_OUTPUT_CHANNELS][192];
#endif

// Shared input buffers — file scope for pipeline access.  `input_bufs[]` lets
// the per-input EQ + metering and the matrix address any input channel
// uniformly (input k -> input_bufs[k]).  Inputs 0/1 are the stereo bus
// (buf_l/buf_r, shared by every source); higher inputs carry audio only in a
// multichannel USB alt.
#if PICO_RP2350
float buf_l[192], buf_r[192];
float buf_in_ext[NUM_INPUT_CHANNELS - NUM_STEREO_INPUTS][192];   // inputs 2..7
float *const input_bufs[NUM_INPUT_CHANNELS] = {
    buf_l, buf_r,
    buf_in_ext[0], buf_in_ext[1], buf_in_ext[2],
    buf_in_ext[3], buf_in_ext[4], buf_in_ext[5],
};
#else
int32_t buf_l[192], buf_r[192];
int32_t *const input_bufs[NUM_INPUT_CHANNELS] = { buf_l, buf_r };
#endif

// Budget-based CPU load metering (Core 0)
// Measures busy_us / budget_us where budget = sample_count / sample_rate.
// Immune to bursty delivery (SPDIF RX DMA delivers 192-sample blocks every ~4ms).
static uint32_t cpu0_load_q8 = 0;         // EMA in Q8 fixed point (0-25600 = 0-100%)

#if DSPI_RADIO
// Main-loop work outside the packet meter, Q8 percent, summed before the one rounding.
static inline uint32_t cpu0_shares_q8(void) {
    return ((uint32_t)spdif_decode_cpu_pct << 8) + bt_audio_cpu_q8 + wireless_cpu_q8;
}

void cpu0_load_idle_publish(void) {
    static uint32_t seen;
    uint32_t n = limiter_packet_count();
    if (n == seen) {
        uint32_t load = (cpu0_shares_q8() + 128u) >> 8;
        global_status.cpu0_load = (uint8_t)(load > 100u ? 100u : load);
    }
    seen = n;
}
#endif

// Buffer statistics watermark tracking
uint16_t buffer_stats_sequence = 0;
uint8_t spdif_consumer_min_fill_pct[NUM_SPDIF_INSTANCES];
uint8_t spdif_consumer_max_fill_pct[NUM_SPDIF_INSTANCES];

// Forward declarations for internal helpers
static void update_buffer_watermarks(void);
static inline void update_slot0_fill_fast(void);

// ----------------------------------------------------------------------------
// OUTPUT VOLUME RAMPING (host vol × master vol × preset_mute_gain)
// ----------------------------------------------------------------------------
//
// USB host volume changes (and mute toggles, master volume changes,
// preset_mute transitions) all funnel into a single composite gain that is
// applied after per-output EQ.  Snapping that gain at packet boundaries
// produces audible clicks because a typical 1 dB host step is a ~12% linear
// jump.  We hold the previous packet's ending value and linearly interpolate
// to the new target across the packet (sample 0 = prev, sample sample_count =
// new target), giving a click-free ramp shared by every output.  Both Core 0
// and Core 1 work from the same start+step, so per-output gains stay
// proportional and output slots remain phase-aligned.
#if PICO_RP2350
static float vol_mul_master_prev = 0.0f;
#else
static int32_t vol_mul_master_prev_q15 = 0;
#endif

// ----------------------------------------------------------------------------
// PRESET MUTE SMOOTHING
// ----------------------------------------------------------------------------

// Preset mute smoothing
//
// Flash-backed operations (preset save/load/delete, settings writes) drive
// `preset_loading` to force a temporary mute. A hard step between full-scale
// and zero can produce an audible pop on some DAC chains, so we apply a short
// envelope around the mute gate.
//
// The envelope runs in packet context (process_audio_packet) and advances by
// `sample_count` each call, giving a time-based transition that is consistent
// across 44.1/48/96 kHz.
#define PRESET_MUTE_TRANSITION_MS 8u
volatile bool preset_loading = false;
volatile uint32_t preset_mute_counter = 0;
static float preset_mute_smooth_gain = 1.0f;  // 1.0 = full level, 0.0 = muted

// Second, independent mute request used by the pipeline-reset fade-out
// (main.c: pipeline_fade_to_silence_poll).  It drives the SAME envelope to
// zero but deliberately does NOT touch `preset_loading`, because that flag
// doubles as the SPDIF/I2S/ADAT prefill-handshake signal: setting it before
// the reset body runs would make the main-loop lock blocks tear the outputs
// down at the wrong moment (see pipeline_reset_ready() in main.c).
//
// It is a sample countdown rather than a plain flag so an abandoned fade
// (a pending handler that is cleared without ever running the reset) always
// self-heals: the request expires and the envelope fades back up.  The
// requester refreshes it every main-loop iteration while it waits.
static volatile uint32_t preset_mute_request_counter = 0;

static inline uint32_t preset_mute_transition_samples(uint32_t sample_rate_hz) {
    uint64_t samples = ((uint64_t)sample_rate_hz * PRESET_MUTE_TRANSITION_MS + 999u) / 1000u;
    if (samples < 1u) samples = 1u;
    if (samples > UINT32_MAX) samples = UINT32_MAX;
    return (uint32_t)samples;
}

#define AUDIBLE_PEAK  10u          // of 32767: -70 dBFS
static volatile bool output_audible;

bool pipeline_take_output_audible(void) {
    bool heard = output_audible;
    output_audible = false;
    return heard;
}

void pipeline_request_soft_mute(uint32_t samples) {
    if (samples == 0) samples = 1;
    preset_mute_request_counter = samples;   // refresh, never accumulate
    __dmb();
}

void pipeline_hold_soft_mute(uint32_t samples) {
    if (preset_mute_request_counter < samples) preset_mute_request_counter = samples;
    __dmb();
}

void pipeline_clear_soft_mute_request(void) {
    preset_mute_request_counter = 0;
    __dmb();
}

bool pipeline_mute_is_silent(void) {
    return preset_mute_smooth_gain <= 0.0f;
}

void pipeline_latch_mute_silence(void) {
    // Pin both the envelope and the per-packet ramp's starting value at zero.
    // Wall-clock time cannot advance the envelope (it only moves when a packet
    // is processed), so without this a reset performed while no producer is
    // running would let the first packet after the operation start its ramp
    // from the pre-fade gain.
    preset_mute_smooth_gain = 0.0f;
#if PICO_RP2350
    vol_mul_master_prev = 0.0f;
#else
    vol_mul_master_prev_q15 = 0;
#endif
}

uint32_t pipeline_max_active_delay_samples(void) {
    int32_t max_delay = 0;
    for (int i = 0; i < NUM_DELAY_CHANNELS; i++) {
        if (channel_delay_samples[i] > max_delay) max_delay = channel_delay_samples[i];
    }
    // The limiter's lookahead ring sits after the mute gain as well.
    return (uint32_t)max_delay + limiter_latency_samples();
}

static inline float update_preset_mute_envelope(uint32_t sample_count, uint32_t sample_rate_hz) {
    // Latch current mute state for THIS packet so the final muted packet
    // remains fully in the fade-out direction even when the counter expires.
    bool request_active = (preset_mute_request_counter > 0);
    bool mute_active_for_packet = preset_loading || request_active;

    if (preset_loading) {
        if (preset_mute_counter > sample_count) {
            preset_mute_counter -= sample_count;
        } else {
            preset_mute_counter = 0;
            preset_loading = false;
        }
    }
    if (request_active) {
        if (preset_mute_request_counter > sample_count) {
            preset_mute_request_counter -= sample_count;
        } else {
            preset_mute_request_counter = 0;
        }
    }

    float target = mute_active_for_packet ? 0.0f : 1.0f;
    if (sample_count == 0) {
        // Nothing is rendered by a zero-length packet, so the envelope must
        // not move: snapping it to the target here used to let an empty
        // packet skip the fade back up, so the next real packet ramped to
        // full level within its own length instead of over the 8 ms window.
        return preset_mute_smooth_gain;
    }

    float step = (float)sample_count / (float)preset_mute_transition_samples(sample_rate_hz);
    if (step > 1.0f) step = 1.0f;

    if (preset_mute_smooth_gain < target) {
        preset_mute_smooth_gain += step;
        if (preset_mute_smooth_gain > target) preset_mute_smooth_gain = target;
    } else if (preset_mute_smooth_gain > target) {
        preset_mute_smooth_gain -= step;
        if (preset_mute_smooth_gain < target) preset_mute_smooth_gain = target;
    }

    return preset_mute_smooth_gain;
}

// ----------------------------------------------------------------------------
// CPU METERING RESET
// ----------------------------------------------------------------------------

void pipeline_reset_cpu_metering(void) {
    cpu0_load_q8 = 0;
}

// ----------------------------------------------------------------------------
// Input-agnostic DSP pipeline: per-input EQ, leveller, matrix mixer,
// per-pair crossfeed, per-output EQ/gain/loudness/delay, output encoding, buffer return,
// CPU metering.  Reads from file-scope buf_l[]/buf_r[] (filled by caller).
// ----------------------------------------------------------------------------

// Single source of truth for the active input channel count (see header).
// RAM-resident so process_input_block() can call it without an XIP stall.
uint8_t __not_in_flash_func(active_input_channel_count)(void) {
    int n;
    if (active_input_source == INPUT_SOURCE_USB)
        n = usb_input_channels;
    else if (active_input_source == INPUT_SOURCE_I2S)
        n = i2s_input_channels;
    else if (active_input_source == INPUT_SOURCE_ADAT)
        n = 8;                            // ADAT is always 8 channels
    else
        n = spdif_decode_active ? 6 : NUM_STEREO_INPUTS;   // S/PDIF: PCM pair or decoded AC-3/DTS
    if (n > NUM_INPUT_CHANNELS) n = NUM_INPUT_CHANNELS;
    return (uint8_t)n;
}

#if PICO_RP2350
// RTA taps run before finalization because the conversion overwrites the float
// rows. Not inlined: one RAM copy serves all three callers.
uint8_t __noinline DSP_TIME_CRITICAL output_pairs_meter_finalize(int first_pair, int n_pairs,
                                                      bool finalize_s24, uint32_t n,
                                                      uint32_t delay_widx) {
    float pk[NUM_SPDIF_INSTANCES * 2];
    uint8_t silent = 0;
    int first = first_pair * 2;
    int end = first + n_pairs * 2;
    bool dly = any_delay_active;
    for (int l = first; l < end; l += 2) {
        bool en[2] = { matrix_mixer.outputs[l].enabled, matrix_mixer.outputs[l + 1].enabled };
        // A fully disabled pair's slot plays silence and only ADAT reads its rows, so they
        // are converted (and metered) only while ADAT runs. Its delay lines just park.
        bool conv = en[0] || en[1] || finalize_s24;
        for (int k = 0; k < 2; k++) {
            int out = l + k;
            rta_tap(RTA_TAP_OUTPUT, (uint8_t)out, buf_out[out], n);
            pk[out] = conv ? output_block_to_s24_inplace(buf_out[out], n) : 0.0f;
            if (dly)
                delay24_run(out, (delay_s24_t *)buf_out[out], delay_widx, n, en[k]);
        }
        if (!en[0] && !en[1]) silent |= (uint8_t)(1u << (l / 2));
    }
    for (int out = first; out < end; out++) {
        global_status.peaks[CH_OUT_1 + out] = (uint16_t)(fminf(1.0f, pk[out]) * 32767.0f);
        if (pk[out] > CLIP_THRESH_F) global_status.clip_flags |= (1u << (CH_OUT_1 + out));
    }
    return silent;
}
#else
// Both cores call it for their own pair; a disabled output's delay only parks its line.
void __noinline DSP_TIME_CRITICAL output_pair_finalize_q28(int pair, uint32_t n,
                                                          uint32_t delay_widx) {
    int l = pair * 2;
    int32_t *bl = buf_out[l];
    int32_t *br = buf_out[l + 1];
    bool en_l = matrix_mixer.outputs[l].enabled;
    bool en_r = matrix_mixer.outputs[l + 1].enabled;
    if (!en_l && !en_r) {
        memset(bl, 0, n * sizeof(int32_t));
        memset(br, 0, n * sizeof(int32_t));
    } else {
        for (uint32_t i = 0; i < n; i++) {
            bl[i] = q28_to_s24(bl[i]);
            br[i] = q28_to_s24(br[i]);
        }
    }
    if (any_delay_active) {
        delay24_run(l, bl, delay_widx, n, en_l);
        delay24_run(l + 1, br, delay_widx, n, en_r);
    }
}
#endif

// Never inline: a copy inlined into a flash caller (siggen_pump) would run the
// whole pipeline from XIP, invisible to check_ram_placement.py.
void __no_inline_not_in_flash_func(process_input_block)(uint32_t sample_count) {
    uint32_t packet_start = time_us_32();
    // Must precede the Core 1 dispatch below: eq_worker_loop reads rta_view
    // after work_ready, and rta_packet_end() reads it back after work_done.
    rta_packet_begin(sample_count);

    update_slot0_fill_fast();

    // Admission gate, hoisted ABOVE every output side effect (slot ring writes
    // and the ADAT push at the end): a rejected block must vanish from EVERY
    // output together, or the outputs acquire a permanent content offset.
    // Space only grows between here and the writes, so early admission stays valid.
    bool rings_admit = output_rings_pre_give(sample_count);
    // Slots that play silence this packet (both outputs disabled). RP2040 zeroes
    // those rows instead and never sets a bit.
    uint8_t slot_silent = 0;
    if (!rings_admit && sample_count) output_ring_drops++;

    // Watermark tracking is diagnostic-only; run at lower cadence to keep
    // the packet callback lean under heavy DSP/output load.
    static uint8_t watermark_div = 0;
    if ((++watermark_div & 0x07u) == 0) {
        update_buffer_watermarks();
    }

    uint32_t sample_rate_hz = audio_state.freq;
    float preset_mute_gain = update_preset_mute_envelope(sample_count, sample_rate_hz);

#if PICO_RP2350
    // ------------------------------------------------------------------------
    // RP2350 FLOAT PIPELINE WITH MATRIX MIXER
    // ------------------------------------------------------------------------
    const float inv_32768 = 1.0f / 32768.0f;

    // vol_mul_master_target: composite output gain target for THIS packet
    //   (host volume × preset_mute_gain × master volume).
    // We linearly ramp from vol_mul_master_prev (last packet's ending value)
    // to the new target across sample_count samples; in steady state the step
    // is zero and the gain loops fall back to the original constant-gain
    // fast-path (no extra per-sample work).
    //
    // Mute sources:
    //   1. UAC1 host MUTE control (audio_state.mute) — USB-gated so the OS
    //      mute key can't silence SPDIF playback.  Host volume is likewise
    //      parked by audio_set_volume() when source != USB.
    //   2. ROUTE.USER_MUTE vendor channel (user_mute): always honored, no
    //      input-source guard.  Symmetric with ROUTE.USER_VOLUME's
    //      always-apply contract: an external control surface that mutes via
    //      the vendor channel expects audio to actually go silent.
    //
    // Snapshot both flags (and active_input_source via host_active) into
    // locals so the OR is over a consistent view — protects against any
    // future move of vendor handlers off the main loop.  Today these all
    // live on Core 0 so a torn read is impossible, but the snapshot is one
    // ldr per packet and pays for itself in clarity.
    bool s_uac_mute  = audio_state.mute;
    bool s_user_mute = user_mute;
    bool host_active = (active_input_source == INPUT_SOURCE_USB);
    bool muted = (s_uac_mute && host_active) || s_user_mute;
    float vol_mul_target = muted
                           ? 0.0f : (float)audio_state.vol_mul * inv_32768;
    vol_mul_target *= preset_mute_gain;
    float vol_mul_master_target = vol_mul_target * master_volume_linear;
    float vol_mul_master_start  = vol_mul_master_prev;
    float vol_mul_master_step   = (sample_count > 0)
        ? (vol_mul_master_target - vol_mul_master_start) / (float)sample_count
        : 0.0f;
    // Only snap prev forward when this packet actually carried audio. A
    // zero-length packet would otherwise eat the delta and force the next real
    // packet to hard-snap from start==target, undoing the ramp.
    if (sample_count > 0) {
        vol_mul_master_prev = vol_mul_master_target;
    }

    bool is_bypassed = bypass_master_eq;

    // Active input count for this packet (see active_input_channel_count()):
    // the USB alt's channel count, the I2S input channel count, or the stereo
    // pair for S/PDIF.  Each active input gets its own PEQ, then the leveller
    // (channel-count agnostic, mask-driven), then the matrix.  The matrix
    // iterates n_active_inputs, so buf_in_ext (inputs 2..7) is read ONLY when
    // those inputs are actually active; stale samples can never leak into
    // stereo / S/PDIF output.  (Crossfeed runs per output pair post-matrix,
    // so it is input-count agnostic and no longer bypassed in multichannel.)
    int n_active_inputs = active_input_channel_count();

    // Loudness snapshot for this packet: one coefficient pointer + output
    // mask, shared with Core 1 via core1_eq_work so both cores apply the
    // same view.  Compensation runs per output (post-gain) in PASS 5-7 on
    // the outputs selected by loudness_output_mask; input-count agnostic.
    const LoudnessCoeffs *loud_coeffs = loudness_enabled ? current_loudness_coeffs : NULL;
    uint16_t loud_mask = loudness_output_mask;
    const ToneSet *tone_set = current_tone_set;   // same single view; carries its own mask
    tone_frames += sample_count;

    // Crossfeed snapshot for this packet: published coefficient pointer
    // (NULL = disabled) + output pair mask, shared with Core 1 via
    // core1_eq_work.  Runs per output pair post-matrix (PASS 4.5).
    const CrossfeedCoeffs *xf_coeffs = (const CrossfeedCoeffs *)current_crossfeed_coeffs;
    uint8_t xf_mask = crossfeed_config.output_pair_mask;
    // Spatializer snapshot: published set plus the live pair mask (spec 7.1).
    const SpatialCoeffs *sp_coeffs = (const SpatialCoeffs *)current_spatial_coeffs;
    uint8_t sp_mask = spatial_config.pair_mask;

    // Psychoacoustic bass snapshot for this packet: published coefficient
    // pointer (NULL = disabled) + output mask, shared with Core 1 via
    // core1_eq_work.  Runs per output pre-crossover in PASS 5-7 (it must see
    // the low band before any high-pass crossover removes it).
    const PsybassCoeffs *pb_coeffs = (const PsybassCoeffs *)current_psybass_coeffs;
    uint16_t pb_mask = psybass_config.output_mask;
    // Tube preamp snapshot: same model, runs after psybass, pre-crossover.
    const TubeCoeffs *tb_coeffs = (const TubeCoeffs *)current_tube_coeffs;
    uint16_t tb_mask = tube_config.output_mask;

    // Subharmonic synthesizer snapshot for this packet: same model as psybass
    // (pointer NULL = disabled, output mask, shared with Core 1 via
    // core1_eq_work).  Runs per output pre-crossover, ahead of psybass.
    const SubharmCoeffs *sh_coeffs = (const SubharmCoeffs *)current_subharm_coeffs;
    uint16_t sh_mask = subharm_config.output_mask;
    uint8_t  sh_flags = subharm_flags_snapshot();
    // One decimation phase per packet for every output, so the sub path never
    // drifts between slots when an output re-enters processing.
    uint8_t  sh_phase = subharm_packet_phase(sh_coeffs, sh_sample_ctr);
    sh_sample_ctr += sample_count;

    // ========== PASS 2: Per-Input EQ + Metering ==========
    // Each active input channel gets its own PEQ (the generalized "master EQ"),
    // then a post-EQ peak/clip meter into global_status.  Runs only for active
    // inputs (n_active_inputs); inputs above that are zeroed so the host shows
    // no stale activity.
    for (int k = 0; k < n_active_inputs; k++) {
        float *ibuf = input_bufs[k];
        if (!is_bypassed && !channel_bypassed[k]) {
            dsp_process_channel_block(filters[k], ibuf, sample_count, k);
        }
        float pk = block_peak_abs(ibuf, sample_count);
        global_status.peaks[k] = (uint16_t)(fminf(1.0f, pk) * 32767.0f);
        if (pk > CLIP_THRESH_F) global_status.clip_flags |= (1u << k);
        rta_tap(RTA_TAP_INPUT, (uint8_t)k, ibuf, sample_count);
    }
    for (int k = n_active_inputs; k < NUM_INPUT_CHANNELS; k++)
        global_status.peaks[k] = 0;

    // ========== PASS 2.5: Volume Leveller ==========
    // Channel-count agnostic: detector/apply masks select input channels,
    // one linked gain preserves the mix balance.  With lookahead on, ALL
    // active inputs are delayed identically inside the leveller, so
    // inter-channel (and therefore inter-output-slot) alignment holds.
    if (!leveller_bypassed) {
        leveller_process_block(&leveller_state, &leveller_coeffs,
                               (const LevellerConfig *)&leveller_config,
                               input_bufs, (uint32_t)n_active_inputs,
                               sample_count);
    }

    // ========== PASS 3: Upmixer claim snapshot ==========
    // Outputs the upmixer claims omit its source rows below; it injects its
    // generated channels after the matrix (upmixer_v2_spec.md section 6).
    uint16_t out_enabled = 0;
    for (int out = 0; out < NUM_OUTPUT_CHANNELS; out++)
        if (matrix_mixer.outputs[out].enabled) out_enabled |= (uint16_t)(1u << out);
    UpmixClaim um_claim;
    const UpmixCoeffs *um_coeffs = upmix_claim((uint8_t)n_active_inputs, sample_rate_hz,
                                               out_enabled, &um_claim);

    // ========== PASS 4: Matrix Mixing (block-based, output-major) ==========
    // Sources are gated by n_active_inputs, so buf_in_ext rows are read only
    // when they carry real input.  Every output uses the same sample_count and
    // index, so inter-output alignment holds exactly (CLAUDE.md hard rule).
    for (int out = 0; out < NUM_OUTPUT_CHANNELS; out++) {
        float *dst = buf_out[out];
        if (!(out_enabled & (1u << out))) {
            memset(dst, 0, sample_count * sizeof(float));
            continue;
        }
        bool claimed = um_claim.claimed & (1u << out);

        // Snapshot active crosspoints for this output (once, not per sample)
        const float *src[NUM_INPUT_CHANNELS];
        float        gain[NUM_INPUT_CHANNELS];
        int n = 0;
        for (int in = 0; in < n_active_inputs; in++) {
            MatrixCrosspoint *xp = &matrix_mixer.crosspoints[in][out];
            if (!xp->enabled) continue;
            float g = xp->phase_invert ? -xp->gain_linear : xp->gain_linear;
            if (g == 0.0f) continue;
            if (claimed && (in == um_claim.src_a || in == um_claim.src_b)) {
                uint8_t k = um_claim.side_n[out]++;
                um_claim.side_src[out][k] = input_bufs[in];
                um_claim.side_gain[out][k] = g;
                continue;
            }
            src[n]  = input_bufs[in];
            gain[n] = g;
            n++;
        }

        if (n == 0) {
            memset(dst, 0, sample_count * sizeof(float));
            continue;
        }

        matrix_mix_output(dst, src, gain, n, sample_count);
    }

    // Upmixer render and injection: same sample index on every output, no
    // added latency, before the generator so siggen still replaces whole outputs.
    if (um_coeffs)
        upmix_run(um_coeffs, &um_claim, input_bufs, buf_out, sample_count);

    // Test-signal injection: replaces the matrix mix on generator channels
    // before per-output processing and the Core 1 dispatch, so every output
    // slot still advances by the same sample_count (alignment preserved).
    if (siggen_running)
        siggen_render(buf_out, sample_count, sample_rate_hz);

    // ========== PASS 5-7: Per-Output EQ + Gain + Delay + Output ==========
    // ADAT-active snapshot for THIS packet: gates the ADAT push and whether a
    // disabled pair is converted and metered (output_pairs_meter_finalize).
    // Sampled once so both cores and the ADAT push agree within the packet
    // (resync runs on this same thread, so the value cannot change mid-call).
    bool finalize_s24 = adat_output_is_active();

    // One mode snapshot for the limiter and the branch below, so both agree.
    bool dual_core = (core1_mode == CORE1_MODE_EQ_WORKER);
    // Output limiter packet setup: must precede the Core 1 dispatch.  An
    // all-zero composite gain is what lets it switch its delay silently.
    limiter_packet_begin(sample_count,
                         vol_mul_master_start == 0.0f && vol_mul_master_target == 0.0f,
                         dual_core);

    if (dual_core) {
        // --- Dual-core path: Core 1 handles EQ+delay+SPDIF for outputs 2-7 ---

        // Dispatch to Core 1 — both cores share the same vol ramp params so
        // outputs assigned to either core stay phase-aligned.
        core1_eq_work.finalize_s24 = finalize_s24;
        core1_eq_work.sample_count = sample_count;
        core1_eq_work.vol_mul_start = vol_mul_master_start;
        core1_eq_work.vol_mul_step  = vol_mul_master_step;
        core1_eq_work.delay_write_idx = delay_write_idx;
        core1_eq_work.loud_coeffs = loud_coeffs;
        core1_eq_work.loud_mask = loud_mask;
        core1_eq_work.tone_set = tone_set;
        core1_eq_work.xfeed_coeffs = xf_coeffs;
        core1_eq_work.xfeed_mask = xf_mask;
        core1_eq_work.spatial_coeffs = sp_coeffs;
        core1_eq_work.spatial_mask = sp_mask;
        core1_eq_work.psybass_coeffs = pb_coeffs;
        core1_eq_work.psybass_mask = pb_mask;
        core1_eq_work.tube_coeffs = tb_coeffs;
        core1_eq_work.tube_mask = tb_mask;
        core1_eq_work.subharm_coeffs = sh_coeffs;
        core1_eq_work.subharm_mask = sh_mask;
        core1_eq_work.subharm_flags = sh_flags;
        core1_eq_work.subharm_phase = sh_phase;
        core1_eq_work.work_done = false;
        __dmb();
        core1_eq_work.work_ready = true;
        __sev();

        // ========== PASS 4.5: Crossfeed (per output pair, pre-EQ) ==========
        // Core 0 owns pair 0; Core 1 runs pairs 1-3 inside eq_worker_loop.
        // Pre-EQ so per-output (headphone) EQ shapes the post-crossfeed signal.
        spatial_process_pairs(sp_coeffs, sp_mask, 0, 0, buf_out, sample_count);
        crossfeed_process_pairs(xf_coeffs, xf_mask, 0, 0, buf_out, sample_count);

        // Subharmonic synthesizer for Core 0's outputs, pre-crossover and
        // ahead of psybass so it divides the program bass rather than
        // synthesized harmonics.  Linked pairs, singles and resets are all
        // decided inside the pass from the per-packet snapshot.
        subharm_process_outputs(sh_coeffs, sh_mask, sh_flags, sh_phase,
                                0, CORE1_EQ_FIRST_OUTPUT - 1, buf_out, sample_count);

        // Core 0: EQ + gain for outputs 0-1
        for (int out = 0; out < CORE1_EQ_FIRST_OUTPUT; out++) {
            if (!matrix_mixer.outputs[out].enabled) {
                loudness_reset_output_state(&loudness_output_state[out]);
                tone_output[out].live = false;
                psybass_reset_output_state(&psybass_output_state[out]);
                tube_reset_output_state(&tube_output_state[out]);
                continue;
            }
            // Psychoacoustic bass on masked outputs, pre-crossover (must see
            // the low band before any high-pass crossover removes it).
            // Skipped-and-cleared when masked off, muted, or RAW.
            if (pb_coeffs && ((pb_mask >> out) & 1u)
                && !matrix_mixer.outputs[out].mute
                && !(siggen_raw_mask & (1u << out))) {
                psybass_process_output_block(pb_coeffs, &psybass_output_state[out],
                                             buf_out[out], sample_count);
            } else {
                psybass_reset_output_state(&psybass_output_state[out]);
            }
            // Tube preamp after psybass, pre-crossover; same skip-and-reset predicate.
            if (tb_coeffs && ((tb_mask >> out) & 1u)
                && !matrix_mixer.outputs[out].mute
                && !(siggen_raw_mask & (1u << out))) {
                tube_process_output_block(tb_coeffs, &tube_output_state[out],
                                          buf_out[out], sample_count);
            } else {
                tube_reset_output_state(&tube_output_state[out]);
            }
            if (!matrix_mixer.outputs[out].mute && !(siggen_raw_mask & (1u << out))) {
                uint8_t eq_ch = CH_OUT_1 + out;
                if (!output_xover_bypassed[out])
                    xover_process_channel_block(xover_filters[out], buf_out[out], sample_count);
                if (!channel_bypassed[eq_ch]) {
                    dsp_process_channel_block(filters[eq_ch], buf_out[out], sample_count, eq_ch);
                }
            }
            // Output gain ramps from gain_start → gain_start + N*step across the
            // packet (host vol × master vol × preset_mute, scaled by per-output
            // matrix gain).  In steady state step==0 and we drop into the same
            // constant-gain branches as before — no per-sample overhead.
            float matrix_gain = matrix_mixer.outputs[out].gain_linear;
            float gain_start = matrix_mixer.outputs[out].mute ? 0.0f
                               : matrix_gain * vol_mul_master_start;
            float gain_step  = matrix_mixer.outputs[out].mute ? 0.0f
                               : matrix_gain * vol_mul_master_step;
            // Tone ahead of the gain, so that a fade to silence takes the bass still ringing in its
            // filters down with it.  Skipped when this packet is silent or a RAW test signal.
            tone_output_block(tone_set, (uint32_t)out, buf_out[out], sample_count,
                              !(siggen_raw_mask & (1u << out)) && !(gain_start == 0.0f && gain_step == 0.0f));
            if (gain_step == 0.0f) {
                if (gain_start == 0.0f) {
                    memset(buf_out[out], 0, sample_count * sizeof(float));
                } else if (gain_start != 1.0f) {
                    float *dst = buf_out[out];
                    for (uint32_t i = 0; i < sample_count; i++)
                        dst[i] *= gain_start;
                }
            } else {
                float *dst = buf_out[out];
                float gain = gain_start;
                for (uint32_t i = 0; i < sample_count; i++) {
                    dst[i] *= gain;
                    gain += gain_step;
                }
            }

            // Volume-keyed loudness on masked outputs, post-gain (loudness
            // only boosts at low volume, so headroom is maximal here).
            // Skipped-and-cleared when masked off, muted to zero this
            // packet, or carrying a RAW test signal.
            if (loud_coeffs && ((loud_mask >> out) & 1u)
                && !(siggen_raw_mask & (1u << out))
                && !(gain_start == 0.0f && gain_step == 0.0f)) {
                loudness_process_output_block(loud_coeffs,
                                              &loudness_output_state[out],
                                              buf_out[out], sample_count);
            } else {
                loudness_reset_output_state(&loudness_output_state[out]);
            }
        }

        // Output limiter for Core 0's outputs; meets Core 1 inside when a
        // link group spans both cores (limiter.h).
        limiter_process_outputs(0, CORE1_EQ_FIRST_OUTPUT - 1, buf_out, sample_count, 0);

        // Core 0: meter + finalize + delay S/PDIF pair 0 (outputs 0-1).
        slot_silent = output_pairs_meter_finalize(0, 1, finalize_s24, sample_count,
                                                  delay_write_idx);

        // Wait for Core 1 (EQ + delay + S/PDIF for outputs 2-7)
        while (!core1_eq_work.work_done) {
            __wfe();
        }
        __dmb();
        slot_silent |= core1_eq_work.silent_pairs;

        // Update shared delay write index (both cores used same base)
        if (any_delay_active) {
            delay_write_idx = (delay_write_idx + sample_count) & MAX_DELAY_MASK;
        }
    } else {
        // --- Single-core path: all outputs on Core 0 ---

        // ========== PASS 4.5: Crossfeed (per output pair, pre-EQ) ==========
        spatial_process_pairs(sp_coeffs, sp_mask, 0, NUM_SPDIF_INSTANCES - 1, buf_out, sample_count);
        crossfeed_process_pairs(xf_coeffs, xf_mask, 0, NUM_SPDIF_INSTANCES - 1,
                                buf_out, sample_count);

        // Subharmonic synthesizer, pre-crossover (see dual-core branch above).
        subharm_process_outputs(sh_coeffs, sh_mask, sh_flags, sh_phase,
                                0, NUM_OUTPUT_CHANNELS - 1, buf_out, sample_count);

        // EQ + gain (per-sample vol ramp, see Core 0 dual-core branch above for
        // rationale; steady-state step==0 falls back to constant-gain path).
        for (int out = 0; out < NUM_OUTPUT_CHANNELS; out++) {
            if (!matrix_mixer.outputs[out].enabled) {
                loudness_reset_output_state(&loudness_output_state[out]);
                tone_output[out].live = false;
                psybass_reset_output_state(&psybass_output_state[out]);
                tube_reset_output_state(&tube_output_state[out]);
                continue;
            }
            // Psychoacoustic bass, pre-crossover (see dual-core branch above).
            if (pb_coeffs && ((pb_mask >> out) & 1u)
                && !matrix_mixer.outputs[out].mute
                && !(siggen_raw_mask & (1u << out))) {
                psybass_process_output_block(pb_coeffs, &psybass_output_state[out],
                                             buf_out[out], sample_count);
            } else {
                psybass_reset_output_state(&psybass_output_state[out]);
            }
            // Tube preamp after psybass, pre-crossover; same skip-and-reset predicate.
            if (tb_coeffs && ((tb_mask >> out) & 1u)
                && !matrix_mixer.outputs[out].mute
                && !(siggen_raw_mask & (1u << out))) {
                tube_process_output_block(tb_coeffs, &tube_output_state[out],
                                          buf_out[out], sample_count);
            } else {
                tube_reset_output_state(&tube_output_state[out]);
            }
            if (!matrix_mixer.outputs[out].mute && !(siggen_raw_mask & (1u << out))) {
                uint8_t eq_ch = CH_OUT_1 + out;
                if (!output_xover_bypassed[out])
                    xover_process_channel_block(xover_filters[out], buf_out[out], sample_count);
                if (!channel_bypassed[eq_ch]) {
                    dsp_process_channel_block(filters[eq_ch], buf_out[out], sample_count, eq_ch);
                }
            }
            float matrix_gain = matrix_mixer.outputs[out].gain_linear;
            float gain_start = matrix_mixer.outputs[out].mute ? 0.0f
                               : matrix_gain * vol_mul_master_start;
            float gain_step  = matrix_mixer.outputs[out].mute ? 0.0f
                               : matrix_gain * vol_mul_master_step;
            // Tone ahead of the gain, so that a fade to silence takes the bass still ringing in its
            // filters down with it.  Skipped when this packet is silent or a RAW test signal.
            tone_output_block(tone_set, (uint32_t)out, buf_out[out], sample_count,
                              !(siggen_raw_mask & (1u << out)) && !(gain_start == 0.0f && gain_step == 0.0f));
            if (gain_step == 0.0f) {
                if (gain_start == 0.0f) {
                    memset(buf_out[out], 0, sample_count * sizeof(float));
                } else if (gain_start != 1.0f) {
                    float *dst = buf_out[out];
                    for (uint32_t i = 0; i < sample_count; i++)
                        dst[i] *= gain_start;
                }
            } else {
                float *dst = buf_out[out];
                float gain = gain_start;
                for (uint32_t i = 0; i < sample_count; i++) {
                    dst[i] *= gain;
                    gain += gain_step;
                }
            }

            // Volume-keyed loudness on masked outputs, post-gain (see
            // dual-core Core 0 branch above for rationale).
            if (loud_coeffs && ((loud_mask >> out) & 1u)
                && !(siggen_raw_mask & (1u << out))
                && !(gain_start == 0.0f && gain_step == 0.0f)) {
                loudness_process_output_block(loud_coeffs,
                                              &loudness_output_state[out],
                                              buf_out[out], sample_count);
            } else {
                loudness_reset_output_state(&loudness_output_state[out]);
            }
        }

        // Output limiter, post-gain and ahead of the delay lines (limiter.h).
        limiter_process_outputs(0, NUM_OUTPUT_CHANNELS - 1, buf_out, sample_count, 0);

        // Meter + finalize + delay all S/PDIF pairs (outputs 0-7).
        uint32_t widx = delay_write_idx;
        slot_silent = output_pairs_meter_finalize(0, NUM_SPDIF_INSTANCES,
                                    finalize_s24, sample_count, widx);

        if (any_delay_active)
            delay_write_idx = (widx + sample_count) & MAX_DELAY_MASK;
    }
    limiter_packet_end(sample_count);

    // (Per-input peaks/clip are written in PASS 2, above.)

#else
    // ------------------------------------------------------------------------
    // RP2040 BLOCK-BASED FIXED-POINT PIPELINE WITH MATRIX MIXER
    // 2 SPDIF stereo pairs, dual-core EQ worker
    // ------------------------------------------------------------------------
    // Composite output gain target for THIS packet (host vol × preset_mute ×
    // master vol, Q15).  See RP2350 branch above for the ramp rationale; on
    // RP2040 the start/step values are int32 Q15 to keep the inner gain loop
    // pure-integer.  Steady-state step==0 falls back to the original
    // constant-gain branch — no per-sample overhead when nothing is moving.
    // See RP2350 branch above for mute-source rationale (UAC1 USB-gated +
    // vendor always-applies, ORed) and the snapshot-into-locals discipline.
    bool s_uac_mute  = audio_state.mute;
    bool s_user_mute = user_mute;
    bool host_active = (active_input_source == INPUT_SOURCE_USB);
    bool muted = (s_uac_mute && host_active) || s_user_mute;
    int32_t vol_mul = muted ? 0 : audio_state.vol_mul;
    int32_t preset_mute_gain_q15 = (int32_t)(preset_mute_gain * 32768.0f + 0.5f);
    if (preset_mute_gain_q15 < 0) preset_mute_gain_q15 = 0;
    if (preset_mute_gain_q15 > 32768) preset_mute_gain_q15 = 32768;
    vol_mul = fast_mul_q15(vol_mul, preset_mute_gain_q15);
    int32_t vol_mul_master_target = fast_mul_q15(vol_mul, master_volume_q15);
    int32_t vol_mul_master_start_q15 = vol_mul_master_prev_q15;
    int32_t vol_mul_master_step_q15 = (sample_count > 0)
        ? (vol_mul_master_target - vol_mul_master_start_q15) / (int32_t)sample_count
        : 0;
    // Only snap prev forward when this packet actually carried audio (see
    // matching guard in RP2350 branch above for rationale).
    if (sample_count > 0) {
        vol_mul_master_prev_q15 = vol_mul_master_target;
    }

    bool is_bypassed = bypass_master_eq;

    // Loudness snapshot for this packet: one coefficient pointer + output
    // mask, shared with Core 1 via core1_eq_work (see RP2350 branch above).
    // Compensation runs per output (post-gain) in PASS 5-7.
    const LoudnessCoeffs *loud_coeffs = loudness_enabled ? current_loudness_coeffs : NULL;
    uint16_t loud_mask = loudness_output_mask;
    const ToneSet *tone_set = current_tone_set;   // same single view; carries its own mask
    tone_frames += sample_count;

    // Crossfeed snapshot for this packet (see RP2350 branch above): runs per
    // output pair post-matrix, shared with Core 1 via core1_eq_work.
    const CrossfeedCoeffs *xf_coeffs = (const CrossfeedCoeffs *)current_crossfeed_coeffs;
    uint8_t xf_mask = crossfeed_config.output_pair_mask;
    // Spatializer snapshot: published set plus the live pair mask (spec 7.1).
    const SpatialCoeffs *sp_coeffs = (const SpatialCoeffs *)current_spatial_coeffs;
    uint8_t sp_mask = spatial_config.pair_mask;

    // Psychoacoustic bass snapshot for this packet (see RP2350 branch above):
    // runs per output pre-crossover, shared with Core 1 via core1_eq_work.
    const PsybassCoeffs *pb_coeffs = (const PsybassCoeffs *)current_psybass_coeffs;
    uint16_t pb_mask = psybass_config.output_mask;
    // Tube preamp snapshot: same model, runs after psybass, pre-crossover.
    const TubeCoeffs *tb_coeffs = (const TubeCoeffs *)current_tube_coeffs;
    uint16_t tb_mask = tube_config.output_mask;

    // Subharmonic synthesizer snapshot for this packet (see RP2350 branch
    // above): per output pre-crossover, ahead of psybass, shared with Core 1.
    const SubharmCoeffs *sh_coeffs = (const SubharmCoeffs *)current_subharm_coeffs;
    uint16_t sh_mask = subharm_config.output_mask;
    uint8_t  sh_flags = subharm_flags_snapshot();
    // One decimation phase per packet for every output, so the sub path never
    // drifts between slots when an output re-enters processing.
    uint8_t  sh_phase = subharm_packet_phase(sh_coeffs, sh_sample_ctr);
    sh_sample_ctr += sample_count;

    // ========== PASS 2: Per-Input EQ + Metering ========== (RP2040: 2 inputs)
    for (int k = 0; k < NUM_INPUT_CHANNELS; k++) {
        int32_t *ibuf = input_bufs[k];
        if (!is_bypassed && !channel_bypassed[k]) {
            dsp_process_channel_block(filters[k], ibuf, sample_count, k);
        }
        int32_t pk = 0;
        for (uint32_t i = 0; i < sample_count; i++) {
            int32_t a = abs(ibuf[i]); if (a > pk) pk = a;
        }
        global_status.peaks[k] = peak_to_meter_q28(pk);
        if (pk > CLIP_THRESH_Q28) global_status.clip_flags |= (1u << k);
        rta_tap(RTA_TAP_INPUT, (uint8_t)k, ibuf, sample_count);
    }

    // ========== PASS 2.5: Volume Leveller ========== (masks select L/R)
    if (!leveller_bypassed) {
        leveller_process_block(&leveller_state, &leveller_coeffs,
                               (const LevellerConfig *)&leveller_config,
                               input_bufs, NUM_INPUT_CHANNELS, sample_count);
    }

    // ========== PASS 4: Matrix Mixing (block-based, output-major) ==========
    for (int out = 0; out < NUM_OUTPUT_CHANNELS; out++) {
        if (!matrix_mixer.outputs[out].enabled) {
            memset(buf_out[out], 0, sample_count * sizeof(int32_t));
            continue;
        }

        MatrixCrosspoint *xp_l = &matrix_mixer.crosspoints[0][out];
        MatrixCrosspoint *xp_r = &matrix_mixer.crosspoints[1][out];
        int32_t gain_l_q15 = xp_l->enabled ? (int32_t)((xp_l->phase_invert ? -xp_l->gain_linear : xp_l->gain_linear) * 32768.0f) : 0;
        int32_t gain_r_q15 = xp_r->enabled ? (int32_t)((xp_r->phase_invert ? -xp_r->gain_linear : xp_r->gain_linear) * 32768.0f) : 0;

        int32_t *dst = buf_out[out];
        if (gain_l_q15 != 0 && gain_r_q15 != 0) {
            for (uint32_t i = 0; i < sample_count; i++)
                dst[i] = fast_mul_q15(buf_l[i], gain_l_q15) + fast_mul_q15(buf_r[i], gain_r_q15);
        } else if (gain_l_q15 != 0) {
            for (uint32_t i = 0; i < sample_count; i++)
                dst[i] = fast_mul_q15(buf_l[i], gain_l_q15);
        } else if (gain_r_q15 != 0) {
            for (uint32_t i = 0; i < sample_count; i++)
                dst[i] = fast_mul_q15(buf_r[i], gain_r_q15);
        } else {
            memset(dst, 0, sample_count * sizeof(int32_t));
        }
    }

    // Test-signal injection: replaces the matrix mix on generator channels
    // before per-output processing and the Core 1 dispatch, so every output
    // slot still advances by the same sample_count (alignment preserved).
    if (siggen_running)
        siggen_render(buf_out, sample_count, sample_rate_hz);

    // ========== PASS 5-7: Per-Output EQ + Gain + Delay + Output ==========
    // One mode snapshot for the limiter and the branch below, so both agree.
    bool dual_core = (core1_mode == CORE1_MODE_EQ_WORKER);
    // Output limiter packet setup: must precede the Core 1 dispatch.  An
    // all-zero composite gain is what lets it switch its delay silently.
    limiter_packet_begin(sample_count,
                         vol_mul_master_start_q15 == 0 && vol_mul_master_target == 0,
                         dual_core);

    if (dual_core) {
        // --- Dual-core path: Core 0 handles pair 1, Core 1 handles pair 2 ---

        // Dispatch to Core 1 — both cores share the same vol ramp params so
        // outputs assigned to either core stay phase-aligned.
        core1_eq_work.sample_count = sample_count;
        core1_eq_work.vol_mul_start = vol_mul_master_start_q15;
        core1_eq_work.vol_mul_step  = vol_mul_master_step_q15;
        core1_eq_work.delay_write_idx = delay_write_idx;
        core1_eq_work.loud_coeffs = loud_coeffs;
        core1_eq_work.loud_mask = loud_mask;
        core1_eq_work.tone_set = tone_set;
        core1_eq_work.xfeed_coeffs = xf_coeffs;
        core1_eq_work.xfeed_mask = xf_mask;
        core1_eq_work.spatial_coeffs = sp_coeffs;
        core1_eq_work.spatial_mask = sp_mask;
        core1_eq_work.psybass_coeffs = pb_coeffs;
        core1_eq_work.psybass_mask = pb_mask;
        core1_eq_work.tube_coeffs = tb_coeffs;
        core1_eq_work.tube_mask = tb_mask;
        core1_eq_work.subharm_coeffs = sh_coeffs;
        core1_eq_work.subharm_mask = sh_mask;
        core1_eq_work.subharm_flags = sh_flags;
        core1_eq_work.subharm_phase = sh_phase;
        core1_eq_work.work_done = false;
        __dmb();
        core1_eq_work.work_ready = true;
        __sev();

        // ========== PASS 4.5: Crossfeed (per output pair, pre-EQ) ==========
        // Core 0 owns pair 0; Core 1 runs pair 1 inside eq_worker_loop.
        spatial_process_pairs(sp_coeffs, sp_mask, 0, 0, buf_out, sample_count);
        crossfeed_process_pairs(xf_coeffs, xf_mask, 0, 0, buf_out, sample_count);

        // Subharmonic synthesizer for Core 0's outputs, pre-crossover and
        // ahead of psybass (see the RP2350 branch above).
        subharm_process_outputs(sh_coeffs, sh_mask, sh_flags, sh_phase,
                                0, CORE1_EQ_FIRST_OUTPUT - 1, buf_out, sample_count);

        // Core 0: EQ + gain for outputs 0-1 (SPDIF pair 1)
        for (int out = 0; out < CORE1_EQ_FIRST_OUTPUT; out++) {
            if (!matrix_mixer.outputs[out].enabled) {
                loudness_reset_output_state(&loudness_output_state[out]);
                tone_output[out].live = false;
                psybass_reset_output_state(&psybass_output_state[out]);
                tube_reset_output_state(&tube_output_state[out]);
                continue;
            }
            // Psychoacoustic bass on masked outputs, pre-crossover (must see
            // the low band before any high-pass crossover removes it).
            // Skipped-and-cleared when masked off, muted, or RAW.
            if (pb_coeffs && ((pb_mask >> out) & 1u)
                && !matrix_mixer.outputs[out].mute
                && !(siggen_raw_mask & (1u << out))) {
                psybass_process_output_block(pb_coeffs, &psybass_output_state[out],
                                             buf_out[out], sample_count);
            } else {
                psybass_reset_output_state(&psybass_output_state[out]);
            }
            // Tube preamp after psybass, pre-crossover; same skip-and-reset predicate.
            if (tb_coeffs && ((tb_mask >> out) & 1u)
                && !matrix_mixer.outputs[out].mute
                && !(siggen_raw_mask & (1u << out))) {
                tube_process_output_block(tb_coeffs, &tube_output_state[out],
                                          buf_out[out], sample_count);
            } else {
                tube_reset_output_state(&tube_output_state[out]);
            }
            if (!matrix_mixer.outputs[out].mute && !(siggen_raw_mask & (1u << out))) {
                uint8_t eq_ch = CH_OUT_1 + out;
                if (!output_xover_bypassed[out])
                    xover_process_channel_block(xover_filters[out], buf_out[out], sample_count);
                if (!channel_bypassed[eq_ch])
                    dsp_process_channel_block(filters[eq_ch], buf_out[out], sample_count, eq_ch);
            }
            // Per-sample vol ramp; step==0 in steady state → constant-gain path.
            float matrix_gain_f = matrix_mixer.outputs[out].gain_linear;
            int32_t gain_start = matrix_mixer.outputs[out].mute ? 0
                                 : (int32_t)(matrix_gain_f * (float)vol_mul_master_start_q15);
            int32_t gain_step  = matrix_mixer.outputs[out].mute ? 0
                                 : (int32_t)(matrix_gain_f * (float)vol_mul_master_step_q15);
            // Tone ahead of the gain, so that a fade to silence takes the bass still ringing in its
            // filters down with it.  Skipped when this packet is silent or a RAW test signal.
            tone_output_block(tone_set, (uint32_t)out, buf_out[out], sample_count,
                              !(siggen_raw_mask & (1u << out)) && !(gain_start == 0 && gain_step == 0));
            if (gain_step == 0) {
                if (gain_start == 0) {
                    memset(buf_out[out], 0, sample_count * sizeof(int32_t));
                } else {
                    int32_t *dst = buf_out[out];
                    for (uint32_t i = 0; i < sample_count; i++)
                        dst[i] = fast_mul_q15(dst[i], gain_start);
                }
            } else {
                int32_t *dst = buf_out[out];
                int32_t gain = gain_start;
                for (uint32_t i = 0; i < sample_count; i++) {
                    dst[i] = fast_mul_q15(dst[i], gain);
                    gain += gain_step;
                }
            }

            // Volume-keyed loudness on masked outputs, post-gain (loudness
            // only boosts at low volume, so Q28 headroom is maximal here).
            // Skipped-and-cleared when masked off, muted to zero this
            // packet, or carrying a RAW test signal.
            if (loud_coeffs && ((loud_mask >> out) & 1u)
                && !(siggen_raw_mask & (1u << out))
                && !(gain_start == 0 && gain_step == 0)) {
                loudness_process_output_block(loud_coeffs,
                                              &loudness_output_state[out],
                                              buf_out[out], sample_count);
            } else {
                loudness_reset_output_state(&loudness_output_state[out]);
            }
        }

        // Output limiter for Core 0's outputs; meets Core 1 inside when a
        // link group spans both cores (limiter.h).
        limiter_process_outputs(0, CORE1_EQ_FIRST_OUTPUT - 1, buf_out, sample_count, 0);

        // Core 0: Peaks for outputs 0..CORE1_EQ_FIRST_OUTPUT-1
        for (int out = 0; out < CORE1_EQ_FIRST_OUTPUT; out++) {
            int32_t peak = 0;
            for (uint32_t i = 0; i < sample_count; i++) {
                int32_t a = abs(buf_out[out][i]);
                if (a > peak) peak = a;
            }
            global_status.peaks[CH_OUT_1 + out] = peak_to_meter_q28(peak);
            if (peak > CLIP_THRESH_Q28) global_status.clip_flags |= (1u << (CH_OUT_1 + out));
            rta_tap(RTA_TAP_OUTPUT, (uint8_t)out, buf_out[out], sample_count);
        }

        // Core 0: S24 finalize + delay for pair 1 (outputs 0-1)
        output_pair_finalize_q28(0, sample_count, delay_write_idx);

        // Wait for Core 1 (EQ + delay + S/PDIF for outputs 2-3)
        while (!core1_eq_work.work_done) {
            __wfe();
        }
        __dmb();

        // Update shared delay write index
        if (any_delay_active) {
            delay_write_idx = (delay_write_idx + sample_count) & MAX_DELAY_MASK;
        }
    } else {
        // --- Single-core path: all outputs on Core 0 ---
        uint32_t saved_delay_write_idx = delay_write_idx;

        // ========== PASS 4.5: Crossfeed (per output pair, pre-EQ) ==========
        spatial_process_pairs(sp_coeffs, sp_mask, 0, NUM_SPDIF_INSTANCES - 1, buf_out, sample_count);
        crossfeed_process_pairs(xf_coeffs, xf_mask, 0, NUM_SPDIF_INSTANCES - 1,
                                buf_out, sample_count);

        // Subharmonic synthesizer, pre-crossover (see dual-core branch above).
        subharm_process_outputs(sh_coeffs, sh_mask, sh_flags, sh_phase,
                                0, NUM_OUTPUT_CHANNELS - 1, buf_out, sample_count);

        // EQ + gain (block-based, per-sample vol ramp; step==0 in steady state
        // → constant-gain path with no extra per-sample work).
        for (int out = 0; out < NUM_OUTPUT_CHANNELS; out++) {
            if (!matrix_mixer.outputs[out].enabled) {
                loudness_reset_output_state(&loudness_output_state[out]);
                tone_output[out].live = false;
                psybass_reset_output_state(&psybass_output_state[out]);
                tube_reset_output_state(&tube_output_state[out]);
                continue;
            }
            // Psychoacoustic bass, pre-crossover (see dual-core branch above).
            if (pb_coeffs && ((pb_mask >> out) & 1u)
                && !matrix_mixer.outputs[out].mute
                && !(siggen_raw_mask & (1u << out))) {
                psybass_process_output_block(pb_coeffs, &psybass_output_state[out],
                                             buf_out[out], sample_count);
            } else {
                psybass_reset_output_state(&psybass_output_state[out]);
            }
            // Tube preamp after psybass, pre-crossover; same skip-and-reset predicate.
            if (tb_coeffs && ((tb_mask >> out) & 1u)
                && !matrix_mixer.outputs[out].mute
                && !(siggen_raw_mask & (1u << out))) {
                tube_process_output_block(tb_coeffs, &tube_output_state[out],
                                          buf_out[out], sample_count);
            } else {
                tube_reset_output_state(&tube_output_state[out]);
            }
            if (!matrix_mixer.outputs[out].mute && !(siggen_raw_mask & (1u << out))) {
                uint8_t eq_ch = CH_OUT_1 + out;
                if (!output_xover_bypassed[out])
                    xover_process_channel_block(xover_filters[out], buf_out[out], sample_count);
                if (!channel_bypassed[eq_ch])
                    dsp_process_channel_block(filters[eq_ch], buf_out[out], sample_count, eq_ch);
            }
            float matrix_gain_f = matrix_mixer.outputs[out].gain_linear;
            int32_t gain_start = matrix_mixer.outputs[out].mute ? 0
                                 : (int32_t)(matrix_gain_f * (float)vol_mul_master_start_q15);
            int32_t gain_step  = matrix_mixer.outputs[out].mute ? 0
                                 : (int32_t)(matrix_gain_f * (float)vol_mul_master_step_q15);
            // Tone ahead of the gain, so that a fade to silence takes the bass still ringing in its
            // filters down with it.  Skipped when this packet is silent or a RAW test signal.
            tone_output_block(tone_set, (uint32_t)out, buf_out[out], sample_count,
                              !(siggen_raw_mask & (1u << out)) && !(gain_start == 0 && gain_step == 0));
            if (gain_step == 0) {
                if (gain_start == 0) {
                    memset(buf_out[out], 0, sample_count * sizeof(int32_t));
                } else {
                    int32_t *dst = buf_out[out];
                    for (uint32_t i = 0; i < sample_count; i++)
                        dst[i] = fast_mul_q15(dst[i], gain_start);
                }
            } else {
                int32_t *dst = buf_out[out];
                int32_t gain = gain_start;
                for (uint32_t i = 0; i < sample_count; i++) {
                    dst[i] = fast_mul_q15(dst[i], gain);
                    gain += gain_step;
                }
            }

            // Volume-keyed loudness on masked outputs, post-gain (see
            // dual-core Core 0 branch above for rationale).
            if (loud_coeffs && ((loud_mask >> out) & 1u)
                && !(siggen_raw_mask & (1u << out))
                && !(gain_start == 0 && gain_step == 0)) {
                loudness_process_output_block(loud_coeffs,
                                              &loudness_output_state[out],
                                              buf_out[out], sample_count);
            } else {
                loudness_reset_output_state(&loudness_output_state[out]);
            }
        }

        // Output limiter, post-gain and ahead of the delay lines (limiter.h).
        limiter_process_outputs(0, NUM_OUTPUT_CHANNELS - 1, buf_out, sample_count, 0);

        // Peaks for all SPDIF outputs
        for (int out = 0; out < NUM_SPDIF_INSTANCES * 2; out++) {
            int32_t peak = 0;
            for (uint32_t i = 0; i < sample_count; i++) {
                int32_t a = abs(buf_out[out][i]);
                if (a > peak) peak = a;
            }
            global_status.peaks[CH_OUT_1 + out] = peak_to_meter_q28(peak);
            if (peak > CLIP_THRESH_Q28) global_status.clip_flags |= (1u << (CH_OUT_1 + out));
            rta_tap(RTA_TAP_OUTPUT, (uint8_t)out, buf_out[out], sample_count);
        }

        // S24 finalize + delay (2 stereo pairs); all outputs share one base write index.
        for (int pair = 0; pair < NUM_SPDIF_INSTANCES; pair++)
            output_pair_finalize_q28(pair, sample_count, saved_delay_write_idx);

        if (any_delay_active)
            delay_write_idx = (saved_delay_write_idx + sample_count) & MAX_DELAY_MASK;
    }
    limiter_packet_end(sample_count);

    // (Per-input peaks/clip are written in PASS 2, above.)
#endif

    for (int out = 0; out < NUM_OUTPUT_CHANNELS; out++)
        if (global_status.peaks[CH_OUT_1 + out] > AUDIBLE_PEAK && matrix_mixer.outputs[out].enabled)
            output_audible = true;

#ifdef DSPI_LOOPBACK
    // Loopback capture tap (debug build): slot 0's finalized 24-bit rows, or
    // silence when the slot plays silence. Gated on admission like every output,
    // so the capture holds exactly what slot 0 plays.
    if (rings_admit) {
        if (slot_silent & 1u)
            loopback_push_slot0(NULL, NULL, sample_count);
        else
            loopback_push_slot0((const out_s24_t *)buf_out[0], (const out_s24_t *)buf_out[1],
                                sample_count);
    }
#endif

    // rings_admit was decided at the top of this function; monotone space
    // keeps it valid here.
    if (rings_admit) output_rings_write_block(sample_count, slot_silent);

#if PICO_RP2350
    // ADAT bulk output tap: buf_out[0..7] hold in-place delayed S24 for every
    // pipeline variant here (see output_s24.h), and pushing
    // AFTER the slot writes keeps the ADAT ring lead bounded by the slot-0
    // fill; see adat_output.c.  The snapshot gate keeps the push and the
    // conversion mode consistent within the packet.
    if (finalize_s24 && rings_admit)
        adat_output_push_block((const out_s24_t (*)[192])buf_out, sample_count);
#endif

    rta_packet_end(sample_count);
    uint32_t packet_end = time_us_32();

    // Budget-based CPU metering: compare processing time against the time
    // budget for sample_count samples.  Immune to bursty calling patterns
    // (SPDIF RX DMA delivers 192-sample blocks every ~4ms at 48kHz; the old
    // idle-time approach clamped that 4ms gap to zero → permanent 100%).
    {
        uint32_t busy_us = packet_end - packet_start;
        uint32_t budget_us = (uint32_t)((uint64_t)sample_count * 1000000u / sample_rate_hz);
        if (budget_us > 0) {
            uint32_t inst_q8 = (busy_us * 25600) / budget_us;
            if (inst_q8 > 25600) inst_q8 = 25600;  // cap at 100%
            cpu0_load_q8 = cpu0_load_q8 - (cpu0_load_q8 >> 3) + (inst_q8 >> 3);
        }
#if DSPI_RADIO
        // AC-3 / DTS decode, Bluetooth decode and delivery, and the radio poll run outside this meter.
        uint32_t load = (cpu0_load_q8 + cpu0_shares_q8() + 128) >> 8;
        if (load > 100u) load = 100u;
#else
        uint32_t load = (cpu0_load_q8 + 128) >> 8;
#if PICO_RP2350
        // AC-3 / DTS decode runs on the main loop, outside this packet meter.
        load += spdif_decode_cpu_pct;
        if (load > 100u) load = 100u;
#endif
#endif
        global_status.cpu0_load = (uint8_t)load;
    }
}

// ----------------------------------------------------------------------------
// BUFFER STATISTICS HELPERS
// ----------------------------------------------------------------------------

// A dry episode runs from the first recovery to the next block that finds no
// ring dry, and is judged when it ends (see output_rings_pre_give()).
enum { RINGS_DRY_NONE, RINGS_DRY_OWED, RINGS_DRY_EXCUSED };
static uint8_t output_rings_dry = RINGS_DRY_NONE;
static uint32_t output_rings_dry_frames;   // silence this episode has played so far
static uint32_t output_rings_skipped;      // every skip, excused or not (output_rings_skipped_frames())

// One recovery inside a dry episode. It is an underrun only if a producer owed audio throughout: nothing
// playing, a mute window, a reset's first block or a closed USB stream excuses all of it (a host stops
// sending a few ms before it selects alt 0). Flash: an excused episode calls this once.
static void __noinline rings_dry_note(uint32_t skip, bool fresh) {
    if (output_rings_dry == RINGS_DRY_NONE) {
        output_rings_dry = RINGS_DRY_OWED;
        output_rings_dry_frames = 0;
    }
    output_rings_dry_frames += skip;
    bool owed;
    if (active_input_source == INPUT_SOURCE_USB)   // a second without packets is a paused host that kept its stream open
        owed = siggen_running || (usb_audio_alt_set != 0 && output_rings_dry_frames < output_rate_hz);
    else
        owed = pipeline_producer_is_streaming();
    if (fresh || preset_loading || !owed) output_rings_dry = RINGS_DRY_EXCUSED;
}

// Audio is back. One episode counts once, however many passes the idle pump re-anchored.
static void __noinline rings_dry_end(void) {
    bool owed = output_rings_dry == RINGS_DRY_OWED;
    output_rings_dry = RINGS_DRY_NONE;
    if (!owed) return;
    extern volatile int overruns;
    overruns++;
    for (uint i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (output_types[i] == OUTPUT_TYPE_I2S) {
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (inst && inst->ring && inst->enabled) inst->underrun_frames += output_rings_dry_frames;
        } else if (output_types[i] == OUTPUT_TYPE_PWM) {
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (inst && inst->ring && inst->enabled) inst->underrun_frames += output_rings_dry_frames;
        } else {
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (inst && inst->ring && inst->enabled) inst->underrun_frames += output_rings_dry_frames;
        }
    }
}

// Pre-give gate, once per block: (1) underrun recovery, deficit measured
// against the worst enabled slot, one identical skip everywhere; then
// (2) group admission, true only when EVERY enabled slot can accept the
// WHOLE block. Space only grows between this check and the writes, so an
// admitted block can never be partially written; a rejected block is
// dropped uniformly before any ring (or the ADAT mirror) sees it, which
// is what keeps wr_frames, and therefore alignment, identical across
// slots at the writable cap.
DSP_TIME_CRITICAL
static bool output_rings_pre_give(uint32_t frames) {
    uint32_t max_deficit = 0;
    uint32_t ref_fill = UINT32_MAX;
    uint32_t ref_lead = 0;   // reader lead of the slot that set max_deficit (PWM only)
    // One position read per slot serves recovery and admission. The reader only
    // advances meanwhile, so the reused value can only overstate fill (conservative).
    uint32_t consumed[NUM_SPDIF_INSTANCES];
    for (uint i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        int32_t deficit = 0;
        uint32_t prewrite_fill = UINT32_MAX;
        uint32_t lead = 0;
        if (output_types[i] == OUTPUT_TYPE_I2S) {
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (!inst || !inst->ring || !inst->enabled) continue;
            consumed[i] = audio_i2s_ring_consumed_frames(inst);
            deficit = (int32_t)(consumed[i] - inst->wr_frames);
            prewrite_fill = inst->recovery_prewrite_fill_frames;
        } else if (output_types[i] == OUTPUT_TYPE_PWM) {
            // Deficit against the pump's reader, which runs a lead ahead of play;
            // its prewrite fill is reader-based too, so the skip stays exact.
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (!inst || !inst->ring || !inst->enabled) continue;
            consumed[i] = audio_pwm_ring_consumed_frames(inst);
            lead = inst->reader_lead_frames;
            deficit = (int32_t)(consumed[i] + lead - inst->wr_frames);
            prewrite_fill = inst->recovery_prewrite_fill_frames;
        } else {
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (!inst || !inst->ring || !inst->enabled) continue;
            consumed[i] = audio_spdif_ring_consumed_frames(inst);
            deficit = (int32_t)(consumed[i] - inst->wr_frames);
            prewrite_fill = inst->recovery_prewrite_fill_frames;
        }
        if (deficit > 0 && (uint32_t)deficit > max_deficit) {
            max_deficit = (uint32_t)deficit;
            ref_fill = prewrite_fill;
            ref_lead = lead;
        }
    }
    // No successful content since reset (or corrupt snapshot): there is no
    // established slot/content mapping to preserve. The idle pump (frames == 0)
    // then leaves the anchor to the first real block, which can place it
    // exactly, unless the deficit nears the signed fill range.
    bool fresh = (ref_fill == UINT32_MAX || ref_fill > PICO_AUDIO_SPDIF_RING_FRAMES);
    bool recover = max_deficit != 0 && !(frames == 0 && fresh && max_deficit < (1u << 24));
    if (recover) {
        // Sample-exact recovery. Each ring writer snapshots its fill BEFORE
        // its final successful block; deficit + pre-write fill is exactly the
        // missing-source interval. The servo's post-write snapshot would also
        // count that block and misplace the content by its frame count.
        if (fresh) {
            // Land the post-write play fill (what the servos regulate) on the
            // target; a PWM deficit is reader-based, so its lead comes off.
            uint32_t t = output_ring_target_frames;
            ref_fill = t > frames + ref_lead ? t - frames - ref_lead : 0;
        }
        uint32_t skip = max_deficit + ref_fill;
        for (uint i = 0; i < NUM_SPDIF_INSTANCES; i++) {
            if (output_types[i] == OUTPUT_TYPE_I2S) {
                audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
                if (inst && inst->ring && inst->enabled)
                    audio_i2s_ring_skip(inst, skip);
            } else if (output_types[i] == OUTPUT_TYPE_PWM) {
                audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
                if (inst && inst->ring && inst->enabled)
                    audio_pwm_ring_skip(inst, skip);
            } else {
                audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
                if (inst && inst->ring && inst->enabled)
                    audio_spdif_ring_skip(inst, skip);
            }
        }
#if PICO_RP2350
        adat_output_on_slot_skip(skip);
#endif
        output_rings_skipped += skip;
        if (output_rings_dry != RINGS_DRY_EXCUSED) rings_dry_note(skip, fresh);
    } else if (max_deficit == 0 && frames > 0 && output_rings_dry != RINGS_DRY_NONE) {
        rings_dry_end();
    }

    // Group admission: every enabled slot ring must fit the whole block.
    for (uint i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        int32_t fill;
        if (output_types[i] == OUTPUT_TYPE_I2S) {
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (!inst || !inst->ring || !inst->enabled) continue;
            fill = (int32_t)(inst->wr_frames - consumed[i]);
            if (fill < 0) fill = 0;
            if ((uint32_t)fill + frames >
                PICO_AUDIO_I2S_RING_FRAMES - PICO_AUDIO_I2S_ERASE_AHEAD)
                return false;
        } else if (output_types[i] == OUTPUT_TYPE_PWM) {
            // Play-based fill, the same cap the PWM ring writer admits against.
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (!inst || !inst->ring || !inst->enabled) continue;
            fill = (int32_t)(inst->wr_frames - consumed[i]);
            if (fill < 0) fill = 0;
            if ((uint32_t)fill + frames >
                PICO_AUDIO_PWM_RING_FRAMES - PICO_AUDIO_PWM_ERASE_AHEAD)
                return false;
        } else {
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (!inst || !inst->ring || !inst->enabled) continue;
            fill = (int32_t)(inst->wr_frames - consumed[i]);
            if (fill < 0) fill = 0;
            if ((uint32_t)fill + frames >
                PICO_AUDIO_SPDIF_RING_FRAMES - PICO_AUDIO_SPDIF_ERASE_AHEAD)
                return false;
        }
    }
    return true;
}

// Copy one admitted block from the finalized S24 rows into every set-up slot
// ring, enabled or not (a ring may be prefilling before its synchronized start).
// A silent_slots bit means that slot plays all-zero frames this packet.
DSP_TIME_CRITICAL
static void output_rings_write_block(uint32_t frames, uint8_t silent_slots) {
    uint32_t low = output_ring_min_prewrite;
    for (uint i = 0; i < NUM_SPDIF_INSTANCES; i++) {
#if PICO_RP2350
        const int32_t *l = (const out_s24_t *)buf_out[i * 2];
        const int32_t *r = (const out_s24_t *)buf_out[i * 2 + 1];
#else
        const int32_t *l = buf_out[i * 2];
        const int32_t *r = buf_out[i * 2 + 1];
#endif
        bool silent = (silent_slots >> i) & 1u;
        if (output_types[i] == OUTPUT_TYPE_I2S) {
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (!inst || !inst->ring) continue;
            if (silent) audio_i2s_ring_write_silence(inst, frames);
            else audio_i2s_ring_write_s32(inst, l, r, frames);
            if (inst->enabled && inst->recovery_prewrite_fill_frames < low)
                low = inst->recovery_prewrite_fill_frames;
        } else if (output_types[i] == OUTPUT_TYPE_PWM) {
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (!inst || !inst->ring) continue;
            if (silent) audio_pwm_ring_write_silence(inst, frames);
            else audio_pwm_ring_write_s32(inst, l, r, frames);
            if (inst->enabled && inst->recovery_prewrite_fill_frames < low)
                low = inst->recovery_prewrite_fill_frames;
        } else {
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (!inst || !inst->ring) continue;
            if (silent) audio_spdif_ring_write_silence(inst, frames);
            else audio_spdif_ring_write_s32(inst, l, r, frames);
            if (inst->enabled && inst->recovery_prewrite_fill_frames < low)
                low = inst->recovery_prewrite_fill_frames;
        }
    }
    output_ring_min_prewrite = low;
}

// Idle silence pump: with no producer running (USB pause, source gaps), keep each
// ring silent ahead of its reader so the DMA never loops stale audio. Acts only once
// a reader has passed its writer (a higher gate sits inside the fill sawtooth). Runs
// after every main.c pipeline_service_producer() call, blocking spins included.
DSP_TIME_CRITICAL
void output_rings_idle_pump(void) {
    if (output_type_switch_in_progress) return;
    // Re-anchor here as well as in the give path: with no gives flowing
    // (source switch, host stream stopped) the writer must still track the
    // reader, or the deficit grows without bound. No-op when fill >= 0.
    (void)output_rings_pre_give(0);
    for (uint i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        // Signed fill: a reader-ahead deficit must ENGAGE the pump, not
        // read as a huge unsigned fill and disarm it.
        if (output_types[i] == OUTPUT_TYPE_I2S) {
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (inst && inst->ring && inst->enabled &&
                (int32_t)(inst->wr_frames - audio_i2s_ring_consumed_frames(inst)) < 0)
                audio_i2s_ring_silence_pump(inst, 192u);
        } else if (output_types[i] == OUTPUT_TYPE_PWM) {
            // Gate on the pump's reader: it reads a lead ahead of play.
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (inst && inst->ring && inst->enabled &&
                (int32_t)(inst->wr_frames - audio_pwm_ring_reader_frames(inst)) < 0)
                audio_pwm_ring_silence_pump(inst, 192u);
        } else {
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (inst && inst->ring && inst->enabled &&
                (int32_t)(inst->wr_frames - audio_spdif_ring_consumed_frames(inst)) < 0)
                audio_spdif_ring_silence_pump(inst, 192u);
        }
    }
}

// Stamp correctly framed silence one full ring ahead of every enabled slot's
// reader; never touches unplayed audio. Callers guarantee that no ring is
// being written, reset or torn down meanwhile (flash prepare, stall bracket).
DSP_TIME_CRITICAL
void output_rings_stamp_silence_ahead(void) {
    for (uint i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (output_types[i] == OUTPUT_TYPE_I2S) {
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (inst && inst->ring && inst->enabled)
                audio_i2s_ring_silence_pump(inst, PICO_AUDIO_I2S_RING_FRAMES);
        } else if (output_types[i] == OUTPUT_TYPE_PWM) {
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (inst && inst->ring && inst->enabled)
                audio_pwm_ring_silence_pump(inst, PICO_AUDIO_PWM_RING_FRAMES);
        } else {
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (inst && inst->ring && inst->enabled)
                audio_spdif_ring_silence_pump(inst, PICO_AUDIO_SPDIF_RING_FRAMES);
        }
    }
}

// ----------------------------------------------------------------------------
// STALL BRACKET
// ----------------------------------------------------------------------------
// A RAM-resident timer alarm re-stamps silence ahead of every reader while the
// main loop cannot run its idle pump, so a stalled ring never replays stale or
// mis-framed content (current_architecture.md "Output Ring Stall Bracket").

// Inside one slot ring lap at 96 kHz (5.3 ms) and half the ADAT cushion
// (96 frames, 2 ms at 48 kHz), which the ADAT keep-alive must top up in time.
#define OUTPUT_RINGS_STALL_PERIOD_US 1000u

static int stall_alarm = -1;
static uint stall_irq;
static uint stall_depth;

// Flash-window root (check_ram_placement.py): runs while XIP is unavailable.
DSP_TIME_CRITICAL
static void output_rings_stall_irq(void) {
    timer_hw_t *t = PICO_DEFAULT_TIMER_INSTANCE();
    t->intr = 1u << stall_alarm;
    output_rings_stamp_silence_ahead();
#if PICO_RP2350
    adat_output_keepalive();
#endif
    t->alarm[stall_alarm] = t->timerawl + OUTPUT_RINGS_STALL_PERIOD_US;
}

void output_rings_stall_init(void) {
    stall_alarm = hardware_alarm_claim_unused(true);
    stall_irq = hardware_alarm_get_irq_num((uint)stall_alarm);
    irq_set_exclusive_handler(stall_irq, output_rings_stall_irq);
    hw_set_bits(&PICO_DEFAULT_TIMER_INSTANCE()->inte, 1u << stall_alarm);
}

// Called from the RAM-resident flash blackout.
DSP_TIME_CRITICAL
uint32_t output_rings_stall_nvic_mask(void) {
    return (stall_alarm < 0) ? 0u : (1u << stall_irq);
}

void output_rings_stall_begin(void) {
    if (stall_alarm < 0 || stall_depth++ != 0) return;
    output_rings_stamp_silence_ahead();
    timer_hw_t *t = PICO_DEFAULT_TIMER_INSTANCE();
    t->alarm[stall_alarm] = t->timerawl + OUTPUT_RINGS_STALL_PERIOD_US;
    irq_set_enabled(stall_irq, true);
}

void output_rings_stall_end(void) {
    if (stall_alarm < 0 || stall_depth == 0 || --stall_depth != 0) return;
    irq_set_enabled(stall_irq, false);
    timer_hw_t *t = PICO_DEFAULT_TIMER_INSTANCE();
    t->armed = 1u << stall_alarm;   // write-1-to-disarm
    t->intr = 1u << stall_alarm;
}

// ----------------------------------------------------------------------------
// SILENCE MARK
// ----------------------------------------------------------------------------
// Per-slot write positions latched when the mute envelope reaches zero. Every
// frame from mark + extra on is rendered silence, so the wire is silent once
// each reader has passed that point (main.c pipeline_fade_to_silence_poll).

static uint32_t silence_mark_wr[NUM_SPDIF_INSTANCES];
static uint32_t silence_mark_extra;

void output_rings_silence_mark_arm(uint32_t extra_frames) {
    for (uint i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        uint32_t wr = 0;
        if (output_types[i] == OUTPUT_TYPE_I2S) {
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (inst && inst->ring) wr = inst->wr_frames;
        } else if (output_types[i] == OUTPUT_TYPE_PWM) {
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (inst && inst->ring) wr = inst->wr_frames;
        } else {
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (inst && inst->ring) wr = inst->wr_frames;
        }
        silence_mark_wr[i] = wr;
    }
    silence_mark_extra = extra_frames;
}

bool output_rings_silence_mark_reached(void) {
    for (uint i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        uint32_t wr, consumed;
        if (output_types[i] == OUTPUT_TYPE_I2S) {
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (!inst || !inst->ring || !inst->enabled) continue;
            wr = inst->wr_frames;
            consumed = audio_i2s_ring_consumed_frames(inst);
        } else if (output_types[i] == OUTPUT_TYPE_PWM) {
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (!inst || !inst->ring || !inst->enabled) continue;
            wr = inst->wr_frames;
            consumed = audio_pwm_ring_consumed_frames(inst);
        } else {
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (!inst || !inst->ring || !inst->enabled) continue;
            wr = inst->wr_frames;
            consumed = audio_spdif_ring_consumed_frames(inst);
        }
        // A ring reset since arming restarted from stamped silence.
        if ((int32_t)(wr - silence_mark_wr[i]) < 0) continue;
        if ((int32_t)(consumed - (silence_mark_wr[i] + silence_mark_extra)) < 0)
            return false;
    }
    return true;
}

#if PICO_RP2350
DSP_TIME_CRITICAL
int32_t output_ring_fill_signed(uint slot) {
    if (output_types[slot] == OUTPUT_TYPE_I2S) {
        audio_i2s_instance_t *inst = i2s_instance_ptrs[slot];
        if (!inst || !inst->ring || !inst->enabled) return 0;
        return (int32_t)(inst->wr_frames - audio_i2s_ring_consumed_frames(inst));
    }
    if (output_types[slot] == OUTPUT_TYPE_PWM) {
        audio_pwm_instance_t *inst = pwm_instance_ptrs[slot];
        if (!inst || !inst->ring || !inst->enabled) return 0;
        return (int32_t)(inst->wr_frames - audio_pwm_ring_consumed_frames(inst));
    }
    audio_spdif_instance_t *inst = spdif_instance_ptrs[slot];
    if (!inst || !inst->ring || !inst->enabled) return 0;
    return (int32_t)(inst->wr_frames - audio_spdif_ring_consumed_frames(inst));
}
#endif

#define SLOT_FILL_MAX_BUCKETS       SPDIF_CONSUMER_BUFFER_COUNT

volatile uint32_t output_ring_drops = 0;
volatile uint32_t output_ring_min_prewrite = UINT32_MAX;
volatile uint32_t input_delivery_worst_gap_us = 0;
static uint32_t input_delivery_last_us = 0;

void RADIO_LOOP_RAM(input_delivery_mark)(void) {
    uint32_t now = time_us_32();
    if (input_delivery_last_us && now - input_delivery_last_us > input_delivery_worst_gap_us)
        input_delivery_worst_gap_us = now - input_delivery_last_us;
    input_delivery_last_us = now;
}

// Live ring fill in frames for a slot; returns false when no valid reading
// exists (type switch in progress, slot not set up). RAM-pinned: the per-packet
// fill update calls it, and three types are too large for GCC to inline.
DSP_TIME_CRITICAL
static bool slot_ring_fill(uint slot, uint32_t *fill_frames) {
    if (output_type_switch_in_progress) return false;
    if (output_types[slot] == OUTPUT_TYPE_I2S) {
        audio_i2s_instance_t *inst = i2s_instance_ptrs[slot];
        if (!inst || !inst->ring) return false;
        *fill_frames = audio_i2s_ring_fill_frames(inst);
    } else if (output_types[slot] == OUTPUT_TYPE_PWM) {
        audio_pwm_instance_t *inst = pwm_instance_ptrs[slot];
        if (!inst || !inst->ring) return false;
        *fill_frames = audio_pwm_ring_fill_frames(inst);
    } else {
        audio_spdif_instance_t *inst = spdif_instance_ptrs[slot];
        if (!inst || !inst->ring) return false;
        *fill_frames = audio_spdif_ring_fill_frames(inst);
    }
    // Reader ahead of writer (producer idle) is a deficit, not a huge fill.
    if ((int32_t)*fill_frames < 0) *fill_frames = 0;
    return true;
}

void get_slot_consumer_stats(uint slot, uint *cons_free, uint *cons_prepared, uint *playing) {
    // Bucket mapping keeps SYS.BUFFER_STATS byte-compatible:
    // prepared = fill buckets, free = capacity minus fill, playing = enabled.
    uint32_t fill;
    if (!slot_ring_fill(slot, &fill)) {
        *cons_free = SLOT_FILL_MAX_BUCKETS;
        *cons_prepared = 0;
        *playing = 0;
        return;
    }
    uint buckets = fill / SLOT_FILL_FRAMES_PER_BUCKET;
    if (buckets > SLOT_FILL_MAX_BUCKETS) buckets = SLOT_FILL_MAX_BUCKETS;
    *cons_prepared = buckets;
    *cons_free = SLOT_FILL_MAX_BUCKETS - buckets;
    if (output_types[slot] == OUTPUT_TYPE_I2S) {
        *playing = (i2s_instance_ptrs[slot] && i2s_instance_ptrs[slot]->enabled) ? 1 : 0;
    } else if (output_types[slot] == OUTPUT_TYPE_PWM) {
        *playing = (pwm_instance_ptrs[slot] && pwm_instance_ptrs[slot]->enabled) ? 1 : 0;
    } else {
        *playing = (spdif_instance_ptrs[slot] && spdif_instance_ptrs[slot]->enabled) ? 1 : 0;
    }
}

DSP_TIME_CRITICAL
uint get_slot_consumer_fill(uint slot) {
    // Bucket units (0..16): the scale of SYS.BUFFER_STATS.
    uint32_t fill;
    if (!slot_ring_fill(slot, &fill)) return 0;
    uint buckets = fill / SLOT_FILL_FRAMES_PER_BUCKET;
    return (buckets > SLOT_FILL_MAX_BUCKETS) ? SLOT_FILL_MAX_BUCKETS : buckets;
}

// Live ring fill in frames for the vendor stats path (sample-granular).
// Returns false when no valid reading exists.
bool get_slot_consumer_fill_frames(uint slot, uint32_t *frames) {
    return slot_ring_fill(slot, frames);
}

#if DSPI_RADIO
// Flash: read by the wireless playouts outside the audio path.
uint32_t output_rings_skipped_frames(void) { return output_rings_skipped; }
#endif

bool RADIO_LOOP_RAM(slot_fill_at_target)(uint slot) {
    uint32_t fill;
    return slot_ring_fill(slot, &fill) && fill >= output_ring_target_frames;
}

// True while any set-up output slot is enabled. Slip handling disables only
// the extclk slots; the rest keep playing and still need the producer.
DSP_TIME_CRITICAL
bool output_rings_any_enabled(void) {
    for (uint i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (output_types[i] == OUTPUT_TYPE_I2S) {
            audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
            if (inst && inst->ring && inst->enabled) return true;
        } else if (output_types[i] == OUTPUT_TYPE_PWM) {
            audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
            if (inst && inst->ring && inst->enabled) return true;
        } else {
            audio_spdif_instance_t *inst = spdif_instance_ptrs[i];
            if (inst && inst->ring && inst->enabled) return true;
        }
    }
    return false;
}

// Ramps every running PWM slot to 0 % duty so its coupling capacitor does not
// pop. Needs the Core 1 pump; false on timeout.
bool output_pwm_ramp_down(uint8_t slot_mask, uint32_t timeout_ms) {
    audio_pwm_instance_t *list[NUM_SPDIF_INSTANCES];
    uint n = 0;
    for (uint i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        audio_pwm_instance_t *inst = pwm_instance_ptrs[i];
        if (!((slot_mask >> i) & 1u) || output_types[i] != OUTPUT_TYPE_PWM) continue;
        if (inst && inst->ring && inst->enabled) list[n++] = inst;
    }
    return n == 0 || audio_pwm_ramp_down_wait(list, n, timeout_ms);
}

// True while any I2S slot is disabled by a slip stop (not a teardown).
bool output_rings_any_slip_stopped(void) {
    for (uint i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        audio_i2s_instance_t *inst = i2s_instance_ptrs[i];
        if (output_types[i] == OUTPUT_TYPE_I2S && inst && inst->ring && inst->slip_stopped)
            return true;
    }
    return false;
}

DSP_TIME_CRITICAL
uint32_t producer_block_bounds(uint32_t *min_frames) {
    uint32_t max = output_ring_block_cap;
    bool running;
    if (output_types[0] == OUTPUT_TYPE_I2S) {
        audio_i2s_instance_t *inst = i2s_instance_ptrs[0];
        running = !inst || inst->enabled;
    } else if (output_types[0] == OUTPUT_TYPE_PWM) {
        audio_pwm_instance_t *inst = pwm_instance_ptrs[0];
        running = !inst || inst->enabled;
    } else {
        audio_spdif_instance_t *inst = spdif_instance_ptrs[0];
        running = !inst || inst->enabled;
    }
    // The prefill cap belongs to a real prefill. A slip-stopped slot 0 must not
    // starve the slots and ADAT still playing, which need a normal fade.
    if (!running && output_types[0] == OUTPUT_TYPE_I2S && i2s_instance_ptrs[0] &&
        i2s_instance_ptrs[0]->slip_stopped)
        running = true;
    uint32_t fill;
    if (!running && slot_ring_fill(0, &fill)) {
        uint32_t room = fill < output_ring_target_frames ? output_ring_target_frames - fill : 0;
        if (room < max) max = room;
    }
    *min_frames = input_batch_frames < max ? input_batch_frames : max;
    return max;
}

// Fractional fill for the clock servo, in bucket units, from the ring's
// cumulative-count snapshot pair: produced and consumed frame totals are
// latched together at the end of each block write, so the measurement is
// taken at a constant production phase and the block-arrival sawtooth
// never enters it. Negative = no valid reading this tick.
// Flash-resident: called only from the servo tick (input_servo_apply).
float get_slot_consumer_fill_frac(uint slot) {
    if (output_type_switch_in_progress) return -1.0f;

    uint32_t produced, consumed;
    if (output_types[slot] == OUTPUT_TYPE_I2S) {
        audio_i2s_instance_t *inst = i2s_instance_ptrs[slot];
        if (!inst || !inst->ring) return -1.0f;
        produced = inst->snap_produced_frames;
        consumed = inst->snap_consumed_frames;
    } else if (output_types[slot] == OUTPUT_TYPE_PWM) {
        audio_pwm_instance_t *inst = pwm_instance_ptrs[slot];
        if (!inst || !inst->ring) return -1.0f;
        produced = inst->snap_produced_frames;
        consumed = inst->snap_consumed_frames;
    } else {
        audio_spdif_instance_t *inst = spdif_instance_ptrs[slot];
        if (!inst || !inst->ring) return -1.0f;
        produced = inst->snap_produced_frames;
        consumed = inst->snap_consumed_frames;
    }
    return (float)(int32_t)(produced - consumed) *
           (1.0f / (float)SLOT_FILL_FRAMES_PER_BUCKET);
}

// Servo-critical: update slot-0 fill every packet with minimal work.
static inline void update_slot0_fill_fast(void) {
    spdif0_consumer_fill = (uint8_t)get_slot_consumer_fill(0);
}

void reset_buffer_watermarks(void) {
    output_ring_min_prewrite = UINT32_MAX;
    input_delivery_worst_gap_us = 0;
    input_delivery_last_us = 0;
    usb_audio_worst_packet_gap_us = 0;
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        spdif_consumer_min_fill_pct[i] = 100;
        spdif_consumer_max_fill_pct[i] = 0;
    }
}

DSP_TIME_CRITICAL
static void update_buffer_watermarks(void) {
    uint consumer_capacity = SPDIF_CONSUMER_BUFFER_COUNT;

    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) {
        if (output_types[i] == OUTPUT_TYPE_NONE) continue;   // a stopped slot is no underrun
        uint fill = get_slot_consumer_fill(i);
        uint8_t cons_pct = (uint8_t)(fill * 100 / consumer_capacity);
        if (cons_pct < spdif_consumer_min_fill_pct[i]) spdif_consumer_min_fill_pct[i] = cons_pct;
        if (cons_pct > spdif_consumer_max_fill_pct[i]) spdif_consumer_max_fill_pct[i] = cons_pct;
        if (i == 0) spdif0_consumer_fill = (uint8_t)fill;
    }
}

// ----------------------------------------------------------------------------
// TEST-SIGNAL PUMP
// ----------------------------------------------------------------------------
//
// process_input_block() is normally driven by whichever input source delivers
// samples.  When the generator is running and no source is streaming, nothing
// would call it and the outputs would drain to silence, so the main loop
// calls this pump instead.  It feeds zero-input blocks, paced by the slot-0
// consumer fill level (the same signal the USB feedback servo and the SPDIF
// prefill logic use), topping up to the target fill.  Every block goes through the
// full pipeline, so inter-slot alignment and the delay-line write index
// advance exactly as they do for a real input source.
void RADIO_LOOP_RAM(siggen_pump)(void) {
    if (!siggen_running) return;

    // Never pump while the pipeline is owned by someone else: an input
    // source actively delivering blocks, a pending source change, an output
    // type switch rebuilding the slots, or a flash operation (preset mute).
    //
    // preset_loading needs care: it is only ever cleared by the block path
    // consuming preset_mute_counter (preset_mute_gain_step), which needs
    // blocks to flow.  In USB mode with no host stream the pump is the only
    // block source, so refusing on preset_loading would deadlock - boot (or
    // a stream-restart resync) leaves preset_loading latched until the next
    // host stream, and a started generator sits in FADE_IN forever, silent.
    // Pump through the mute instead: blocks render muted until the counter
    // clears, then the generator fades in.  (Actual preset loads stop the
    // generator via siggen_stop_immediate, so !siggen_running already gates
    // those.)  Non-USB sources keep the refusal: their preset_loading
    // doubles as the lock-acquisition / prefill handshake signal
    // (main-loop SPDIF/I2S blocks) and must not be consumed by the pump.
    if (preset_loading && active_input_source != INPUT_SOURCE_USB) return;
    // No slot instance yet means usb_sound_card_init() has not run.
    if (input_source_change_pending ||
        output_type_switch_in_progress || spdif_instance_ptrs[0] == NULL)
        return;
    bool streaming =
        (active_input_source == INPUT_SOURCE_USB && usb_audio_stream_active()) ||
        (input_source_is_spdif(active_input_source) &&
         spdif_input_get_state() == SPDIF_INPUT_LOCKED) ||
        (active_input_source == INPUT_SOURCE_I2S &&
         i2s_input_get_state() == I2S_INPUT_RUNNING);
#if DSPI_RADIO
    streaming = streaming || (active_input_source == INPUT_SOURCE_BLUETOOTH && bt_audio_live);
#endif
#ifdef DSPI_AIRPLAY_INPUT
    streaming = streaming || (INPUT_SOURCE_IS_WIFI(active_input_source) && wifi_input_live);
#endif
    if (streaming) return;

    // Bounded top-up per call to keep the main loop responsive; the loop
    // spins fast enough to sustain any supported rate.  Blocks stay within
    // the producer cap, or the fill overshoots the target by a whole block.
    const uint32_t n = output_ring_block_cap;
    for (int b = 0; b < 2; b++) {
        if (slot_fill_at_target(0))
            break;
        int n_in = active_input_channel_count();
        for (int k = 0; k < n_in; k++)
            memset(input_bufs[k], 0, n * sizeof(input_bufs[0][0]));
        process_input_block(n);
    }
}
