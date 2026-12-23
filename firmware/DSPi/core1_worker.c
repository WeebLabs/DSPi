#include <string.h>
#include <stdlib.h>
#include "core1_worker.h"
#include "rta.h"
#include "dsp_pipeline.h"
#include "crossover.h"
#include "usb_audio.h"
#include "siggen.h"     // siggen_raw_mask: per-output EQ bypass in RAW mode
#include "tube.h"
#include "tone.h"
#include "spatial.h"
#include "limiter.h"
#include "audio_pipeline.h" // output_pairs_meter_finalize
#include "pico/stdlib.h"
#include "hardware/timer.h"
#include "hardware/sync.h"
#include "pico/multicore.h"
#include "pico/audio_pwm_multi.h"

// Core 1 mode and EQ worker handshake
volatile Core1Mode core1_mode = CORE1_MODE_IDLE;
Core1EqWork core1_eq_work = {0};

// Budget-based CPU load metering (Core 1 EQ worker)
static uint32_t c1eq_load_q8 = 0;

// PWM pump interrupt time not already inside a measured span (wrapping counter).
static uint32_t pump_busy_mark;

static inline __attribute__((always_inline)) uint32_t pump_busy_since_mark(void) {
    uint32_t now = audio_pwm_pump_busy_us();
    uint32_t d = now - pump_busy_mark;
    pump_busy_mark = now;
    return d;
}

// Idle-mode Core 1 load: the pump's share of wall time over ~100 ms windows.
#define CORE1_IDLE_METER_US 100000u
static uint32_t idle_meter_start_us;

static void __not_in_flash_func(core1_idle_meter_reset)(void) {
    (void)pump_busy_since_mark();
    idle_meter_start_us = time_us_32();
    global_status.cpu1_load = 0;
}

static void __not_in_flash_func(core1_idle_meter)(void) {
    uint32_t elapsed = time_us_32() - idle_meter_start_us;
    if (elapsed < CORE1_IDLE_METER_US) return;
    uint32_t pct = (pump_busy_since_mark() * 100u + elapsed / 2u) / elapsed;
    global_status.cpu1_load = (uint8_t)(pct > 100u ? 100u : pct);
    idle_meter_start_us += elapsed;
}

// ----------------------------------------------------------------------------
// EQ WORKER LOOP (RP2350 only, requires DCP and block-based EQ)
// Processes EQ + gain for outputs CORE1_EQ_FIRST_OUTPUT..CORE1_EQ_LAST_OUTPUT
// in parallel with Core 0 processing outputs 0-1
// ----------------------------------------------------------------------------
#if PICO_RP2350
static void __not_in_flash_func(eq_worker_loop)() {
    c1eq_load_q8 = 0;
    (void)pump_busy_since_mark();

    while (core1_mode == CORE1_MODE_EQ_WORKER) {
        // Wait for work from Core 0
        while (!core1_eq_work.work_ready) {
            if (core1_mode != CORE1_MODE_EQ_WORKER) return;
            __wfe();
        }
        __dmb();

        uint32_t work_start = time_us_32();
        // Pump time while waiting for work; pump time inside the work is in its wall time.
        uint32_t pump_idle_us = pump_busy_since_mark();

        // Read work descriptor. vol_mul_start / vol_mul_step encode the
        // shared per-sample ramp (see audio_pipeline.c).
        float (*buf_out)[192] = core1_eq_work.buf_out;
        uint32_t sample_count = core1_eq_work.sample_count;
        float vol_mul_start = core1_eq_work.vol_mul_start;
        float vol_mul_step  = core1_eq_work.vol_mul_step;
        const LoudnessCoeffs *loud_coeffs =
            (const LoudnessCoeffs *)core1_eq_work.loud_coeffs;
        uint16_t loud_mask = core1_eq_work.loud_mask;
        const ToneSet *tone_set = (const ToneSet *)core1_eq_work.tone_set;
        const PsybassCoeffs *pb_coeffs =
            (const PsybassCoeffs *)core1_eq_work.psybass_coeffs;
        uint16_t pb_mask = core1_eq_work.psybass_mask;
        const TubeCoeffs *tb_coeffs =
            (const TubeCoeffs *)core1_eq_work.tube_coeffs;
        uint16_t tb_mask = core1_eq_work.tube_mask;
        const SubharmCoeffs *sh_coeffs =
            (const SubharmCoeffs *)core1_eq_work.subharm_coeffs;
        uint16_t sh_mask = core1_eq_work.subharm_mask;

        // Crossfeed for Core 1's pairs, pre-EQ (Core 0 owns pair 0; snapshot
        // comes from core1_eq_work so both cores apply the same view).
        spatial_process_pairs((const SpatialCoeffs *)core1_eq_work.spatial_coeffs,
                              core1_eq_work.spatial_mask,
                              CORE1_EQ_FIRST_OUTPUT / 2, CORE1_EQ_LAST_OUTPUT / 2,
                              buf_out, sample_count);
        crossfeed_process_pairs((const CrossfeedCoeffs *)core1_eq_work.xfeed_coeffs,
                                core1_eq_work.xfeed_mask,
                                CORE1_EQ_FIRST_OUTPUT / 2, CORE1_EQ_LAST_OUTPUT / 2,
                                buf_out, sample_count);

        // Subharmonic synthesizer for Core 1's outputs, pre-crossover and
        // ahead of psybass (snapshot comes from core1_eq_work so both cores
        // share one view per packet).
        subharm_process_outputs(sh_coeffs, sh_mask, core1_eq_work.subharm_flags,
                                core1_eq_work.subharm_phase, CORE1_EQ_FIRST_OUTPUT, CORE1_EQ_LAST_OUTPUT,
                                buf_out, sample_count);

        // Process EQ + gain for outputs assigned to Core 1
        extern MatrixMixer matrix_mixer;
        for (int out = CORE1_EQ_FIRST_OUTPUT; out <= CORE1_EQ_LAST_OUTPUT; out++) {
            if (!matrix_mixer.outputs[out].enabled) {
                loudness_reset_output_state(&loudness_output_state[out]);
                tone_output[out].live = false;
                psybass_reset_output_state(&psybass_output_state[out]);
                tube_reset_output_state(&tube_output_state[out]);
                continue;
            }

            // Psychoacoustic bass on masked outputs, pre-crossover (same
            // predicate as Core 0 in audio_pipeline.c; snapshot comes from
            // core1_eq_work so both cores share one view per packet).
            if (pb_coeffs && ((pb_mask >> out) & 1u)
                && !matrix_mixer.outputs[out].mute
                && !(siggen_raw_mask & (1u << out))) {
                psybass_process_output_block(pb_coeffs, &psybass_output_state[out],
                                             buf_out[out], sample_count);
            } else {
                psybass_reset_output_state(&psybass_output_state[out]);
            }
            // Tube preamp after psybass, pre-crossover; same predicate and snapshot.
            if (tb_coeffs && ((tb_mask >> out) & 1u)
                && !matrix_mixer.outputs[out].mute
                && !(siggen_raw_mask & (1u << out))) {
                tube_process_output_block(tb_coeffs, &tube_output_state[out],
                                          buf_out[out], sample_count);
            } else {
                tube_reset_output_state(&tube_output_state[out]);
            }

            // Output crossover + EQ
            if (!matrix_mixer.outputs[out].mute && !(siggen_raw_mask & (1u << out))) {
                uint8_t eq_ch = CH_OUT_1 + out;
                if (!output_xover_bypassed[out])
                    xover_process_channel_block(xover_filters[out], buf_out[out], sample_count);
                if (!channel_bypassed[eq_ch]) {
                    dsp_process_channel_block(filters[eq_ch], buf_out[out], sample_count, eq_ch);
                }
            }

            // Combined gain + volume. Per-sample linear ramp (step==0 in
            // steady state falls back to the constant-gain path).
            float matrix_gain = matrix_mixer.outputs[out].gain_linear;
            float gain_start = matrix_mixer.outputs[out].mute ? 0.0f
                               : matrix_gain * vol_mul_start;
            float gain_step  = matrix_mixer.outputs[out].mute ? 0.0f
                               : matrix_gain * vol_mul_step;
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

            // Volume-keyed loudness on masked outputs, post-gain (same
            // predicate as Core 0 in audio_pipeline.c; snapshot comes from
            // core1_eq_work so both cores share one view per packet).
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

        // Output limiter for Core 1's outputs, ahead of the delay lines.  It
        // meets Core 0 inside when a link group spans both cores (limiter.h).
        limiter_process_outputs(CORE1_EQ_FIRST_OUTPUT, CORE1_EQ_LAST_OUTPUT,
                                buf_out, sample_count, 1);

        // Meter + finalize + delay pairs 1-3 (outputs 2-7), using Core 0's
        // per-packet finalize mode snapshot so both cores agree.
        core1_eq_work.silent_pairs = output_pairs_meter_finalize(CORE1_EQ_FIRST_OUTPUT / 2, 3,
                                    core1_eq_work.finalize_s24 != 0, sample_count,
                                    core1_eq_work.delay_write_idx);

        uint32_t work_end = time_us_32();
        (void)pump_busy_since_mark();

        // Budget-based CPU metering (same approach as Core 0)
        {
            uint32_t busy_us = work_end - work_start + pump_idle_us;
            uint32_t budget_us = (uint32_t)((uint64_t)sample_count * 1000000u / audio_state.freq);
            if (budget_us > 0) {
                uint32_t inst_q8 = (busy_us * 25600) / budget_us;
                if (inst_q8 > 25600) inst_q8 = 25600;
                c1eq_load_q8 = c1eq_load_q8 - (c1eq_load_q8 >> 3) + (inst_q8 >> 3);
            }
            global_status.cpu1_load = (uint8_t)((c1eq_load_q8 + 128) >> 8);
        }

        // Signal completion to Core 0
        core1_eq_work.work_ready = false;
        __dmb();
        core1_eq_work.work_done = true;
        __sev();
    }

    global_status.cpu1_load = 0;
}
#else
// ----------------------------------------------------------------------------
// EQ WORKER LOOP (RP2040, block-based Q28 fixed-point)
// Processes EQ + gain + delay + SPDIF for outputs CORE1_EQ_FIRST_OUTPUT..CORE1_EQ_LAST_OUTPUT
// in parallel with Core 0 processing outputs 0-1
// ----------------------------------------------------------------------------
static void __not_in_flash_func(eq_worker_loop)() {
    c1eq_load_q8 = 0;
    (void)pump_busy_since_mark();

    while (core1_mode == CORE1_MODE_EQ_WORKER) {
        // Wait for work from Core 0
        while (!core1_eq_work.work_ready) {
            if (core1_mode != CORE1_MODE_EQ_WORKER) return;
            __wfe();
        }
        __dmb();

        uint32_t work_start = time_us_32();
        // Pump time while waiting for work; pump time inside the work is in its wall time.
        uint32_t pump_idle_us = pump_busy_since_mark();

        // Read work descriptor. vol_mul_start / vol_mul_step encode the
        // shared per-sample Q15 ramp (see audio_pipeline.c).
        int32_t (*buf_out)[192] = core1_eq_work.buf_out;
        uint32_t sample_count = core1_eq_work.sample_count;
        int32_t vol_mul_start_q15 = core1_eq_work.vol_mul_start;
        int32_t vol_mul_step_q15  = core1_eq_work.vol_mul_step;
        const LoudnessCoeffs *loud_coeffs =
            (const LoudnessCoeffs *)core1_eq_work.loud_coeffs;
        uint16_t loud_mask = core1_eq_work.loud_mask;
        const ToneSet *tone_set = (const ToneSet *)core1_eq_work.tone_set;
        const PsybassCoeffs *pb_coeffs =
            (const PsybassCoeffs *)core1_eq_work.psybass_coeffs;
        uint16_t pb_mask = core1_eq_work.psybass_mask;
        const TubeCoeffs *tb_coeffs =
            (const TubeCoeffs *)core1_eq_work.tube_coeffs;
        uint16_t tb_mask = core1_eq_work.tube_mask;
        const SubharmCoeffs *sh_coeffs =
            (const SubharmCoeffs *)core1_eq_work.subharm_coeffs;
        uint16_t sh_mask = core1_eq_work.subharm_mask;

        // Crossfeed for Core 1's pair, pre-EQ (Core 0 owns pair 0; snapshot
        // comes from core1_eq_work so both cores apply the same view).
        spatial_process_pairs((const SpatialCoeffs *)core1_eq_work.spatial_coeffs,
                              core1_eq_work.spatial_mask,
                              CORE1_EQ_FIRST_OUTPUT / 2, CORE1_EQ_LAST_OUTPUT / 2,
                              buf_out, sample_count);
        crossfeed_process_pairs((const CrossfeedCoeffs *)core1_eq_work.xfeed_coeffs,
                                core1_eq_work.xfeed_mask,
                                CORE1_EQ_FIRST_OUTPUT / 2, CORE1_EQ_LAST_OUTPUT / 2,
                                buf_out, sample_count);

        // Subharmonic synthesizer for Core 1's outputs, pre-crossover and
        // ahead of psybass (snapshot comes from core1_eq_work so both cores
        // share one view per packet).
        subharm_process_outputs(sh_coeffs, sh_mask, core1_eq_work.subharm_flags,
                                core1_eq_work.subharm_phase, CORE1_EQ_FIRST_OUTPUT, CORE1_EQ_LAST_OUTPUT,
                                buf_out, sample_count);

        // Process EQ + gain for outputs assigned to Core 1
        extern MatrixMixer matrix_mixer;
        for (int out = CORE1_EQ_FIRST_OUTPUT; out <= CORE1_EQ_LAST_OUTPUT; out++) {
            if (!matrix_mixer.outputs[out].enabled) {
                loudness_reset_output_state(&loudness_output_state[out]);
                tone_output[out].live = false;
                psybass_reset_output_state(&psybass_output_state[out]);
                tube_reset_output_state(&tube_output_state[out]);
                continue;
            }

            // Psychoacoustic bass on masked outputs, pre-crossover (same
            // predicate as Core 0 in audio_pipeline.c; snapshot comes from
            // core1_eq_work so both cores share one view per packet).
            if (pb_coeffs && ((pb_mask >> out) & 1u)
                && !matrix_mixer.outputs[out].mute
                && !(siggen_raw_mask & (1u << out))) {
                psybass_process_output_block(pb_coeffs, &psybass_output_state[out],
                                             buf_out[out], sample_count);
            } else {
                psybass_reset_output_state(&psybass_output_state[out]);
            }
            // Tube preamp after psybass, pre-crossover; same predicate and snapshot.
            if (tb_coeffs && ((tb_mask >> out) & 1u)
                && !matrix_mixer.outputs[out].mute
                && !(siggen_raw_mask & (1u << out))) {
                tube_process_output_block(tb_coeffs, &tube_output_state[out],
                                          buf_out[out], sample_count);
            } else {
                tube_reset_output_state(&tube_output_state[out]);
            }

            // Output crossover + EQ (block-based)
            if (!matrix_mixer.outputs[out].mute && !(siggen_raw_mask & (1u << out))) {
                uint8_t eq_ch = CH_OUT_1 + out;
                if (!output_xover_bypassed[out])
                    xover_process_channel_block(xover_filters[out], buf_out[out], sample_count);
                if (!channel_bypassed[eq_ch]) {
                    dsp_process_channel_block(filters[eq_ch], buf_out[out], sample_count, eq_ch);
                }
            }

            // Combined gain + volume (Q15). Per-sample ramp; step==0 falls
            // back to constant-gain path.
            float matrix_gain_f = matrix_mixer.outputs[out].gain_linear;
            int32_t gain_start = matrix_mixer.outputs[out].mute ? 0
                                 : (int32_t)(matrix_gain_f * (float)vol_mul_start_q15);
            int32_t gain_step  = matrix_mixer.outputs[out].mute ? 0
                                 : (int32_t)(matrix_gain_f * (float)vol_mul_step_q15);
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

            // Volume-keyed loudness on masked outputs, post-gain (same
            // predicate as Core 0 in audio_pipeline.c; snapshot comes from
            // core1_eq_work so both cores share one view per packet).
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

        // Output limiter for Core 1's outputs, ahead of the delay lines.  It
        // meets Core 0 inside when a link group spans both cores (limiter.h).
        limiter_process_outputs(CORE1_EQ_FIRST_OUTPUT, CORE1_EQ_LAST_OUTPUT,
                                buf_out, sample_count, 1);

        // Peak metering for Core 1 outputs
        for (int out = CORE1_EQ_FIRST_OUTPUT; out <= CORE1_EQ_LAST_OUTPUT; out++) {
            int32_t peak = 0;
            for (uint32_t i = 0; i < sample_count; i++) {
                int32_t a = abs(buf_out[out][i]);
                if (a > peak) peak = a;
            }
            global_status.peaks[CH_OUT_1 + out] = peak_to_meter_q28(peak);
            if (peak > CLIP_THRESH_Q28) global_status.clip_flags |= (1u << (CH_OUT_1 + out));
            rta_tap(RTA_TAP_OUTPUT, (uint8_t)out, buf_out[out], sample_count);
        }

        // S24 finalize + delay for Core 1's pair (outputs 2-3), in place in buf_out.
        output_pair_finalize_q28(CORE1_EQ_FIRST_OUTPUT / 2, sample_count,
                                 core1_eq_work.delay_write_idx);

        uint32_t work_end = time_us_32();
        (void)pump_busy_since_mark();

        // Budget-based CPU metering (same approach as Core 0)
        {
            uint32_t busy_us = work_end - work_start + pump_idle_us;
            uint32_t budget_us = (uint32_t)((uint64_t)sample_count * 1000000u / audio_state.freq);
            if (budget_us > 0) {
                uint32_t inst_q8 = (busy_us * 25600) / budget_us;
                if (inst_q8 > 25600) inst_q8 = 25600;
                c1eq_load_q8 = c1eq_load_q8 - (c1eq_load_q8 >> 3) + (inst_q8 >> 3);
            }
            global_status.cpu1_load = (uint8_t)((c1eq_load_q8 + 128) >> 8);
        }

        // Signal completion to Core 0
        core1_eq_work.work_ready = false;
        __dmb();
        core1_eq_work.work_done = true;
        __sev();
    }

    global_status.cpu1_load = 0;
}
#endif

// ----------------------------------------------------------------------------
// CORE 1 LAUNCH: one-time flash-resident setup, then the RAM dispatcher
// ----------------------------------------------------------------------------
void core1_worker_launch(void) {
    // Register as a lockout victim so Core 0 can safely park us in RAM
    // during flash erase/program operations (XIP is quiesced).
    multicore_lockout_victim_init();
    // The PWM output pump runs on Core 1 in every mode; its IRQ is RAM-resident.
    audio_pwm_pump_start();
    core1_worker_entry();
}

// ----------------------------------------------------------------------------
// CORE 1 ENTRY: mode dispatcher
// ----------------------------------------------------------------------------
void __not_in_flash_func(core1_worker_entry)() {
#if PICO_RP2350
    // Enable flush-to-zero and default-NaN on Core 1 (each core has its own FPSCR).
    // Prevents denormal performance penalty in SVF/biquad state decay.
    {
        uint32_t fpscr;
        __asm__ volatile("vmrs %0, fpscr" : "=r"(fpscr));
        fpscr |= (1 << 24) | (1 << 25);  // FZ + DN bits
        __asm__ volatile("vmsr fpscr, %0" : : "r"(fpscr));
    }
#endif

    bool idle_metering = false;
    while (1) {
        switch (core1_mode) {
            case CORE1_MODE_EQ_WORKER:
                eq_worker_loop();
                idle_metering = false;
                break;
            default:
                if (!idle_metering) {
                    core1_idle_meter_reset();
                    idle_metering = true;
                }
                core1_idle_meter();
                __wfe();
                break;
        }
    }
}
