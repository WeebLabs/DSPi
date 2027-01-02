/*
 * Copyright (c) 2026 WeebLabs
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _PICO_AUDIO_PWM_MULTI_H
#define _PICO_AUDIO_PWM_MULTI_H

#include "pico.h"
#include "hardware/address_mapped.h"
#include "pico/pwm_mod.h"
#include "pico/pwm_fifo_math.h"

/** \file audio_pwm_multi.h
 *  \defgroup pico_audio_pwm_multi pico_audio_pwm_multi
 *  Multi-instance PWM audio output on hardware PWM slices
 *
 * Third output type beside pico_audio_spdif_multi and pico_audio_i2s_multi, with the same
 * instance contract. The slot ring holds plain S24 samples; a Core 1 timer interrupt (the pump)
 * modulates them into a 512-word pulse FIFO that DMA plays into one slice's CC register.
 * Design and timing: Documentation/Features/pwm_output_plan.md.
 */

#ifdef __cplusplus
extern "C" {
#endif

#ifndef PICO_AUDIO_PWM_MAX_INSTANCES
#if PICO_RP2350
#define PICO_AUDIO_PWM_MAX_INSTANCES 4
#else
#define PICO_AUDIO_PWM_MAX_INSTANCES 2
#endif
#endif

// Same geometry and erase-ahead as the sibling rings, so group admission is type-uniform.
#define PICO_AUDIO_PWM_RING_FRAMES  512u
#define PICO_AUDIO_PWM_RING_BYTES   (PICO_AUDIO_PWM_RING_FRAMES * 2u * 4u)
#define PICO_AUDIO_PWM_ERASE_AHEAD  64u

#define AUDIO_PWM_PUMP_PERIOD_US    PWM_PUMP_PERIOD_US
#define AUDIO_PWM_RAMP_MS           20u
// Below the SIO FIFO IRQ that multicore lockout uses (SDK default priority), so lockout preempts the pump.
#define AUDIO_PWM_PUMP_IRQ_PRIORITY 0xC0u

// Pump mode per slot. Ramps write duty words only, so audio is muted for their length.
enum {
    AUDIO_PWM_MODE_RAMP_UP = 0,  // hold value to 50 % duty, then run
    AUDIO_PWM_MODE_RUN,          // modulating samples
    AUDIO_PWM_MODE_RAMP_DOWN,    // to 0 % duty, then stopped
    AUDIO_PWM_MODE_STOPPED,      // 0 % duty
};

typedef struct audio_pwm_instance {
    // Hardware config (set in setup)
    uint8_t dma_channel;
    uint8_t dma_reload_channel; // RP2040 only: free-running reload pair partner
    uint8_t pin_l;              // left channel GPIO
    uint8_t pin_r;              // right channel GPIO, the other output of pin_l's slice
    uint8_t slice;
    uint8_t instance_index;     // Stable slot identity (== dma_channel), also the FIFO index
    bool    swap;               // left plays on channel B (pin_l is the odd GPIO)

    // Runtime state
    uint32_t freq;              // 0 when the rate has no exact K/TOP split (instance refuses to start)
    volatile bool enabled;
    uint8_t level;              // pwm_level_t
    pwm_mod_cfg_t cfg;
    pwm_fifo_offset_t off;      // for the current level
    uint32_t reader_lead_frames;
    uint8_t chunk_frames;       // run segment size, pwm_fifo_chunk_frames(K)
    uint32_t pulse_hz;          // words played per second (freq * K)
    uint32_t pulse_per_us_q32;  // pulse_hz / 1e6 in Q32: lap math without a 64-bit divide
    uint32_t k_inv;             // pwm_fifo_kinv(K): play position update without a divide
    uint32_t silence_word;
    uint32_t ramp_words;
    uint32_t *fifo;

    // Ring state; same model and counters as the sibling libraries.
    int32_t *ring;                      // slot ring base (caller-owned)
    volatile uint32_t wr_frames;
    uint32_t erased_frames;
    volatile uint32_t underrun_frames;
    volatile uint32_t drop_frames;
    volatile uint32_t late_writes;      // ring writes the pump had already read past (core 0)

    // Core 0 consumed side (play position), mutated only under a brief IRQ-off section.
    uint32_t last_read_addr;
    uint32_t last_read_time_us;
    pwm_fifo_play_t consumed;

    volatile uint32_t snap_produced_frames;
    volatile uint32_t snap_consumed_frames;
    // Fill before the last successful block write, measured against the READER
    // (audio_pwm_ring_reader_frames), so the group skip formula stays exact for this type.
    volatile uint32_t recovery_prewrite_fill_frames;

    // Pump side (Core 1 only, except under the core 0 pump lock).
    uint32_t pump_last_addr;
    uint32_t pump_last_time_us;
    pwm_fifo_state_t fs;
    pwm_mod_ch_t mod[2];
    volatile uint8_t mode;
    bool flash_hold;
    int32_t ramp_acc;           // duty, Q16 compare counts
    int32_t ramp_step;
    uint32_t ramp_left;
    volatile bool stop_done;
    uint32_t stop_word;
    volatile uint32_t pump_jumps;   // runs that found the frontier behind play
} audio_pwm_instance_t;

typedef struct audio_pwm_config {
    uint8_t pin_l;
    uint8_t pin_r;
    uint8_t dma_channel;
    uint8_t dma_reload_channel; // RP2040 only (ignored on RP2350)
    uint8_t level;              // pwm_level_t
    void   *ring_base;          // caller-owned slot ring; PWM uses the first PICO_AUDIO_PWM_RING_BYTES
} audio_pwm_config_t;

// ---------------------------------------------------------------------------
// Pins, rate, level
// ---------------------------------------------------------------------------

// Slice of a valid pin pair (A and B outputs of one slice, either order), else -1.
int audio_pwm_pin_pair_slice(uint pin_l, uint pin_r);

// K and TOP for a rate at the live sys clock, from the shared base divider. False: no exact split.
bool audio_pwm_rate_params(uint32_t sample_freq, uint32_t *k, uint32_t *top);

// False (instance left unchanged) on an invalid pin pair, level or rate split.
bool audio_pwm_setup(audio_pwm_instance_t *inst, uint32_t sample_freq, const audio_pwm_config_t *config);
void audio_pwm_teardown(audio_pwm_instance_t *inst);

// Retunes K/TOP; the caller restarts outputs in sync afterwards. False leaves freq at 0 and the
// instance refuses to start until a valid rate is applied.
bool audio_pwm_apply_frequency(audio_pwm_instance_t *inst, uint32_t sample_freq);

// Moves the slot onto a new pair. The caller quiesces it and releases every outgoing pin first, as
// another slot may be taking the old ones. False (nothing changed) on an invalid pair.
bool audio_pwm_attach_pins(audio_pwm_instance_t *inst, uint pin_l, uint pin_r);

// Stops DMA and ramps a driven slice to 0 % duty by direct compare writes, blocking for about
// AUDIO_PWM_RAMP_MS; pins stay muxed. Call before releasing a slot's pins outside this library.
void audio_pwm_quiesce(audio_pwm_instance_t *inst);

// Resets only this slot's modulator and moves its FIFO offset; DMA is never re-anchored. Exact at
// every level, since every start uses the same counter preload.
bool audio_pwm_set_level(audio_pwm_instance_t *inst, pwm_level_t level);

// ---------------------------------------------------------------------------
// Ring output API (same contract as the siblings)
// ---------------------------------------------------------------------------

void audio_pwm_ring_write_s32(audio_pwm_instance_t *inst, const int32_t *l, const int32_t *r, uint32_t frames);
void audio_pwm_ring_write_silence(audio_pwm_instance_t *inst, uint32_t frames);
// Play position in frames since ring reset; wrap-coherent with wr_frames. Fill, latency, servo.
uint32_t audio_pwm_ring_consumed_frames(audio_pwm_instance_t *inst);
// Play position in sibling word units (2 per frame), for USB feedback and clock diagnostics.
uint32_t audio_pwm_ring_consumed_words(audio_pwm_instance_t *inst);
// Upper bound of the ring frames the pump has already read. Deficit and recovery use this.
static inline uint32_t audio_pwm_reader_from_consumed(const audio_pwm_instance_t *inst, uint32_t consumed) {
    return consumed + inst->reader_lead_frames;
}
uint32_t audio_pwm_ring_reader_frames(audio_pwm_instance_t *inst);
static inline uint32_t audio_pwm_ring_produced_frames(audio_pwm_instance_t *inst) { return inst->wr_frames; }
uint32_t audio_pwm_ring_fill_frames(audio_pwm_instance_t *inst);
void audio_pwm_ring_reset(audio_pwm_instance_t *inst);
void audio_pwm_ring_skip(audio_pwm_instance_t *inst, uint32_t frames);
void audio_pwm_ring_silence_pump(audio_pwm_instance_t *inst, uint32_t max_frames);

// ---------------------------------------------------------------------------
// Start / stop
// ---------------------------------------------------------------------------

// Fills each FIFO with the hold word and configures DMA; the slice keeps playing its current hold
// (0 % if never driven). Returns the slice mask for audio_pwm_enable_sync_start, 0 if nothing can start.
uint32_t audio_pwm_enable_sync_prepare(audio_pwm_instance_t *instances[], uint count);
// RAM-resident, interrupts off, same core as prepare: starts the PIO outputs, then the masked slices
// a fixed time later, so the caller must not start the PIO itself. pio_bits is what
// pio_enable_sm_mask_in_sync would set in pio_ctrl (0: no PIO outputs). The mask must be the last prepare's.
void audio_pwm_enable_sync_start(uint32_t slice_mask, io_rw_32 *pio_ctrl, uint32_t pio_bits);
void audio_pwm_enable_sync(audio_pwm_instance_t *instances[], uint count);

// Stops DMA; the slice keeps running at the hold duty (50 % after a run, 0 % after a ramp down).
void audio_pwm_set_enabled(audio_pwm_instance_t *inst, bool enabled);

// Pump ramp to 0 % duty on an enabled instance (needs the pump running). Teardown and pin changes
// ramp any driven slice themselves, so skipping this only costs the blocking fallback.
void audio_pwm_request_stop(audio_pwm_instance_t *inst);
static inline bool audio_pwm_stop_complete(const audio_pwm_instance_t *inst) { return inst->stop_done; }
// Pump ramp on every listed enabled instance and a direct ramp on any disabled but driven one, then
// waits; false on timeout (pump not running).
bool audio_pwm_ramp_down_wait(audio_pwm_instance_t *instances[], uint count, uint32_t timeout_ms);

// ---------------------------------------------------------------------------
// Core 1 pump and flash
// ---------------------------------------------------------------------------

// Call on Core 1: claims a free timer alarm and enables its IRQ in Core 1's NVIC. False if no alarm.
bool audio_pwm_pump_start(void);
void audio_pwm_pump_stop(void);
// Cumulative microseconds Core 1 has spent in the pump interrupt (wraps at 2^32); read deltas.
// Timed in sys cycles with Core 1's SysTick, which audio_pwm_pump_start enables.
uint32_t audio_pwm_pump_busy_us(void);

// Call on core 0 before the flash lockout parks Core 1: every enabled FIFO becomes hold words.
void audio_pwm_flash_silence(void);
// After the flash window: modulator state resets and the pump's play position is re-read from the
// core 0 consumed position; the frame to FIFO word mapping never moves.
void audio_pwm_flash_resume(void);

// ---------------------------------------------------------------------------
// Diagnostics (same units as the siblings: frames of silence played while audio was owed)
// ---------------------------------------------------------------------------

void audio_pwm_reset_dma_starvations(void);
uint32_t audio_pwm_get_dma_starvations(void);
uint32_t audio_pwm_get_dma_starvations_instance(uint index);
// Ring writes whose first frame the pump had already modulated (as erased silence), total and per
// slot (index == dma_channel); counted on core 0.
uint32_t audio_pwm_get_late_writes(void);
uint32_t audio_pwm_get_late_writes_instance(uint index);
void audio_pwm_reset_late_writes(void);

#ifdef __cplusplus
}
#endif

#endif
