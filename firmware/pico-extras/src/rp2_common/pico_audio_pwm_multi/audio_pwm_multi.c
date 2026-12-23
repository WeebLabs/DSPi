/*
 * Copyright (c) 2026 WeebLabs
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stddef.h>
#include <string.h>
#include "pico/audio_pwm_multi.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"
#include "hardware/dma.h"
#include "hardware/structs/dma_debug.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "hardware/clocks.h"
#include "hardware/structs/systick.h"
#include "pico/time.h"
#include "audio_clock_div.h"

// Model and FIFO math, not to be redefined per platform.
_Static_assert((PWM_FIFO_WORDS & (PWM_FIFO_WORDS - 1u)) == 0, "FIFO must be a power of two");
_Static_assert(PWM_PUMP_LEAD_WORDS + PWM_MOD_K_MAX < PWM_FIFO_WORDS, "lead must stay inside one FIFO");
_Static_assert(PWM_PUMP_GUARD_WORDS + PWM_MOD_K_MAX <= PWM_PUMP_LEAD_WORDS, "reader bound assumes guard < lead");
_Static_assert(PWM_PUMP_CHUNK_WORDS >= PWM_MOD_K_MAX, "a run segment must hold a whole frame");
// One period plus one segment of start jitter between services must leave a slot above the guard.
_Static_assert(PWM_PUMP_GUARD_WORDS + (PWM_PULSE_HZ_MAX * (PWM_PUMP_PERIOD_US + PWM_PUMP_SEG_MAX_US) + 999999u)
               / 1000000u < PWM_PUMP_LEAD_WORDS, "one timer period leaves the next pass behind");
// An elapsed time up to PWM_LAP_FREE_US must round to under half a FIFO at the fastest pulse rate.
_Static_assert((uint64_t)PWM_LAP_FREE_US * (((uint64_t)PWM_PULSE_HZ_MAX << 32) / 1000000u) + (1ull << 31) <
               ((uint64_t)(PWM_FIFO_WORDS / 2u) << 32), "lap fast path could hide a whole FIFO lap");
// M0+ keeps the top two priority bits; the lockout IRQ keeps the SDK default.
_Static_assert((AUDIO_PWM_PUMP_IRQ_PRIORITY & 0xC0u) > (PICO_DEFAULT_IRQ_PRIORITY & 0xC0u),
               "the pump must sit below the multicore lockout IRQ");

#define FIFO_BYTES       (PWM_FIFO_WORDS * 4u)
#define RING_FRAMES      PICO_AUDIO_PWM_RING_FRAMES
#define RING_MASK        (RING_FRAMES - 1u)
#define WRITABLE_FRAMES  (RING_FRAMES - PICO_AUDIO_PWM_ERASE_AHEAD)

// Direct compare ramp step for a slice whose DMA is stopped.
#define AUDIO_PWM_PARK_STEP_US 50u

#if PICO_RP2350
#define SYST_CSR_ENABLE    M33_SYST_CSR_ENABLE_BITS
#define SYST_CSR_CLKSOURCE M33_SYST_CSR_CLKSOURCE_BITS
#else
#define SYST_CSR_ENABLE    M0PLUS_SYST_CSR_ENABLE_BITS
#define SYST_CSR_CLKSOURCE M0PLUS_SYST_CSR_CLKSOURCE_BITS
#endif

// Pulse FIFOs, read by DMA through flash windows (so RAM, never const).
static uint32_t pwm_fifo_store[PICO_AUDIO_PWM_MAX_INSTANCES][PWM_FIFO_WORDS] __attribute__((aligned(FIFO_BYTES)));

#if !PICO_RP2350
// RP2040 reload source word; RAM for the same reason.
static uint32_t pwm_fifo_words_const = PWM_FIFO_WORDS;
#endif

static audio_pwm_instance_t *pwm_instances[PICO_AUDIO_PWM_MAX_INSTANCES];
static volatile uint pwm_instance_count;

// Core 0 / Core 1 handshake (Dekker: each side stores its flag, barriers, then reads the other's).
static volatile uint32_t pump_hold;
static volatile bool pump_busy;
static int pump_alarm = -1;
static uint pump_irq_num;
static uint32_t pump_target;    // last armed alarm time, us
static uint pump_rr;            // slot a budget-cut pass resumes with

// Pump busy time, timed with Core 1's SysTick in sys cycles (the 1 us timer would bias each pass).
static volatile uint32_t pump_busy_us;
static uint32_t pump_busy_frac_cycles;
static uint32_t pump_cycles_per_us = 1;

static inline __attribute__((always_inline)) void pump_lock(void) {
    uint32_t save = save_and_disable_interrupts();
    pump_hold++;
    restore_interrupts(save);
    __dmb();
    while (pump_busy) tight_loop_contents();
    __dmb();
}

static inline __attribute__((always_inline)) void pump_unlock(void) {
    __dmb();
    uint32_t save = save_and_disable_interrupts();
    pump_hold--;
    restore_interrupts(save);
}

static inline __attribute__((always_inline)) void mod_zero(pwm_mod_ch_t ch[2]) {
    volatile uint32_t *p = (volatile uint32_t *)ch;
    for (uint i = 0; i < 2u * sizeof(pwm_mod_ch_t) / 4u; i++) p[i] = 0;
}

static inline __attribute__((always_inline)) uint32_t duty_word(uint32_t v) { return v | (v << 16); }

// Ramp accumulator for 50 %: the modulator's silence compare value, so a ramp ends on it exactly.
static inline __attribute__((always_inline)) int32_t half_duty_acc(const audio_pwm_instance_t *inst) {
    return (int32_t)(inst->silence_word & 0xFFFFu) << 16;
}

static inline __attribute__((always_inline)) uint32_t hold_word(const audio_pwm_instance_t *inst) {
    if (inst->mode == AUDIO_PWM_MODE_RUN) return inst->silence_word;
    return duty_word((uint32_t)inst->ramp_acc >> 16);
}

// Ascending word order, in at most two contiguous runs split at the FIFO end.
static inline __attribute__((always_inline)) void fifo_fill(uint32_t *fifo, uint32_t word, uint32_t count,
                                                            uint32_t value) {
    while (count) {
        uint32_t b = word & PWM_FIFO_MASK, run = PWM_FIFO_WORDS - b;
        if (run > count) run = count;
        word += run;
        count -= run;
        for (uint32_t *p = fifo + b, *e = p + run; p != e; p++) *p = value;
    }
}

// Elapsed time picks whole FIFO laps only while the slice actually runs this instance's DMA.
static inline __attribute__((always_inline)) uint32_t lap_corrected(const audio_pwm_instance_t *inst,
                                                                    uint32_t delta, uint32_t elapsed_us) {
    if (elapsed_us <= PWM_LAP_FREE_US) return delta;   // no whole lap is possible yet
    if (!inst->enabled || !(pwm_hw->en & (1u << inst->slice))) return delta;
    // Runs on every stall tick of a flash window, so no division helper here.
    uint32_t expected = (uint32_t)(((uint64_t)elapsed_us * inst->pulse_per_us_q32 + (1ull << 31)) >> 32);
    if (expected < PWM_FIFO_WORDS / 2u) return delta;
    return pwm_fifo_lap_words(delta, expected);
}

// ---------------------------------------------------------------------------
// Rate and level
// ---------------------------------------------------------------------------

bool audio_pwm_rate_params(uint32_t sample_freq, uint32_t *k, uint32_t *top) {
    if (sample_freq == 0) return false;
    return pwm_fifo_derive_rate(audio_base_divider_16_8(sample_freq), sample_freq, k, top);
}

int audio_pwm_pin_pair_slice(uint pin_l, uint pin_r) {
    if (pin_l >= NUM_BANK0_GPIOS || pin_r >= NUM_BANK0_GPIOS || pin_l == pin_r) return -1;
    uint s = pwm_gpio_to_slice_num(pin_l);
    if (s != pwm_gpio_to_slice_num(pin_r)) return -1;
    if (pwm_gpio_to_channel(pin_l) == pwm_gpio_to_channel(pin_r)) return -1;
    return (int)s;
}

// Commits rate and level derived state, or changes nothing and returns false.
static bool pwm_configure(audio_pwm_instance_t *inst, uint32_t sample_freq, pwm_level_t level) {
    uint32_t k, top;
    pwm_mod_cfg_t cfg;
    if (!audio_pwm_rate_params(sample_freq, &k, &top)) return false;
    if (!pwm_mod_config(&cfg, level, k, top)) return false;
    // The pump guard is sized for this pulse rate (a faster sys clock raises K at TOP <= 400).
    if (sample_freq * k > PWM_PULSE_HZ_MAX) return false;
    pwm_fifo_offset_t off = pwm_fifo_offset(level, k);
    uint32_t lead = pwm_fifo_reader_lead_frames(k, off.n, off.d);
    // Erase-ahead must cover every frame the pump may read past the writer.
    if (lead > PICO_AUDIO_PWM_ERASE_AHEAD) return false;
    inst->cfg = cfg;
    inst->off = off;
    inst->level = (uint8_t)level;
    inst->reader_lead_frames = lead;
    inst->chunk_frames = (uint8_t)pwm_fifo_chunk_frames(k);
    inst->freq = sample_freq;
    inst->pulse_hz = sample_freq * k;
    inst->pulse_per_us_q32 = (uint32_t)(((uint64_t)inst->pulse_hz << 32) / 1000000u);
    inst->k_inv = pwm_fifo_kinv(k);
    inst->silence_word = pwm_mod_silence_word(top);
    inst->ramp_words = inst->pulse_hz / (1000u / AUDIO_PWM_RAMP_MS);
    return true;
}

static void ramp_begin(audio_pwm_instance_t *inst, uint8_t mode, int32_t target) {
    inst->mode = mode;
    inst->ramp_step = (int32_t)(((int64_t)target - inst->ramp_acc) / (int64_t)inst->ramp_words);
    inst->ramp_left = inst->ramp_words;
}

// Restarts a ramp from the duty the pin plays now (the compare value DMA last wrote, not the
// frontier a lead ahead) at the nominal slope, so a hold stamped from here has no step. Pump locked.
static inline __attribute__((always_inline)) void ramp_rebase_to_pin(audio_pwm_instance_t *inst) {
    if (inst->mode == AUDIO_PWM_MODE_RUN) return;
    uint32_t half = inst->silence_word & 0xFFFFu;
    uint32_t v = pwm_hw->slice[inst->slice].cc & 0xFFFFu;
    if (inst->mode == AUDIO_PWM_MODE_STOPPED) {
        if (!v) return;
        inst->mode = AUDIO_PWM_MODE_RAMP_DOWN;   // still playing the ramp-down tail
        inst->stop_done = false;
    }
    bool up = inst->mode == AUDIO_PWM_MODE_RAMP_UP;
    uint32_t dist = up ? (v < half ? half - v : 0u) : v;
    uint32_t left = half ? (dist * inst->ramp_words + half - 1u) / half : 0u;
    inst->ramp_acc = (int32_t)(v << 16);
    inst->ramp_left = left;
    inst->ramp_step = left ? ((up ? half_duty_acc(inst) : 0) - inst->ramp_acc) / (int32_t)left : 0;
}

// ---------------------------------------------------------------------------
// Consumed side (core 0)
// ---------------------------------------------------------------------------

static inline __attribute__((always_inline)) void consumed_advance(audio_pwm_instance_t *inst) {
    uint32_t now = time_us_32();
    uint32_t addr = dma_channel_hw_addr(inst->dma_channel)->read_addr;
    uint32_t delta = ((addr - inst->last_read_addr) & (FIFO_BYTES - 1u)) / 4u;
    inst->last_read_addr = addr;
    uint32_t elapsed = now - inst->last_read_time_us;
    inst->last_read_time_us = now;
    pwm_fifo_play_advance(&inst->consumed, lap_corrected(inst, delta, elapsed), inst->cfg.k, inst->k_inv);
}

uint32_t __not_in_flash_func(audio_pwm_ring_consumed_frames)(audio_pwm_instance_t *inst) {
    uint32_t save = save_and_disable_interrupts();
    consumed_advance(inst);
    uint32_t out = inst->consumed.frames;
    restore_interrupts(save);
    return out;
}

uint32_t __not_in_flash_func(audio_pwm_ring_consumed_words)(audio_pwm_instance_t *inst) {
    uint32_t save = save_and_disable_interrupts();
    consumed_advance(inst);
    uint32_t out = inst->consumed.frames * 2u + (inst->consumed.rem * 2u) / inst->cfg.k;
    restore_interrupts(save);
    return out;
}

uint32_t __not_in_flash_func(audio_pwm_ring_reader_frames)(audio_pwm_instance_t *inst) {
    return audio_pwm_ring_consumed_frames(inst) + inst->reader_lead_frames;
}

uint32_t __not_in_flash_func(audio_pwm_ring_fill_frames)(audio_pwm_instance_t *inst) {
    return inst->wr_frames - audio_pwm_ring_consumed_frames(inst);
}

// ---------------------------------------------------------------------------
// Sample ring (plain S24, two words per frame, no DMA)
// ---------------------------------------------------------------------------

static inline __attribute__((always_inline)) void stamp_silence_run(audio_pwm_instance_t *inst, uint32_t e,
                                                                    uint32_t n) {
    int32_t *ring = inst->ring;
    for (; n; n--, e++) {
        uint32_t i = 2u * (e & RING_MASK);
        ring[i] = 0;
        ring[i + 1u] = 0;
    }
}

void audio_pwm_ring_reset(audio_pwm_instance_t *inst) {
    // DMA must be stopped. Atomic against the SOF ISR's consumed read.
    uint32_t save = save_and_disable_interrupts();
    inst->wr_frames = 0;
    inst->erased_frames = 0;
    inst->consumed.words = 0;
    inst->consumed.frames = 0;
    inst->consumed.rem = 0;
    inst->last_read_addr = (uint32_t)(uintptr_t)inst->fifo;
    inst->last_read_time_us = time_us_32();
    inst->snap_produced_frames = 0;
    inst->snap_consumed_frames = 0;
    inst->recovery_prewrite_fill_frames = UINT32_MAX;
    dma_channel_set_read_addr(inst->dma_channel, inst->fifo, false);
    restore_interrupts(save);
    audio_pwm_ring_silence_pump(inst, RING_FRAMES);
}

void __not_in_flash_func(audio_pwm_ring_skip)(audio_pwm_instance_t *inst, uint32_t frames) {
    inst->underrun_frames += frames;
    inst->wr_frames += frames;
    uint32_t target = inst->wr_frames + PICO_AUDIO_PWM_ERASE_AHEAD;
    uint32_t e = inst->erased_frames;
    if ((int32_t)(target - e) > (int32_t)RING_FRAMES) e = target - RING_FRAMES;
    if ((int32_t)(target - e) > 0) {
        stamp_silence_run(inst, e, target - e);
        e = target;
    }
    inst->erased_frames = e;
}

void __not_in_flash_func(audio_pwm_ring_silence_pump)(audio_pwm_instance_t *inst, uint32_t max_frames) {
    uint32_t consumed = audio_pwm_ring_consumed_frames(inst);
    uint32_t target = consumed + RING_FRAMES;
    uint32_t e = inst->erased_frames;
    if ((int32_t)(e - inst->wr_frames) < 0) e = inst->wr_frames;
    int32_t need = (int32_t)(target - e);
    if (need <= 0) return;
    uint32_t n = ((uint32_t)need > max_frames) ? max_frames : (uint32_t)need;
    stamp_silence_run(inst, e, n);
    inst->erased_frames = e + n;
}

// Same admission, erase-ahead and snapshots as the S/PDIF writer (see audio_spdif.c).
static void __not_in_flash_func(pwm_ring_write)(audio_pwm_instance_t *inst, const int32_t *l,
                                                const int32_t *r, uint32_t frames, bool silent) {
    uint32_t consumed = audio_pwm_ring_consumed_frames(inst);
    int32_t signed_fill = (int32_t)(inst->wr_frames - consumed);
    uint32_t fill = (signed_fill > 0) ? (uint32_t)signed_fill : 0u;
    uint32_t writable = (fill < WRITABLE_FRAMES) ? (WRITABLE_FRAMES - fill) : 0;
    if (frames > writable) {
        inst->drop_frames += frames;
        inst->snap_produced_frames = inst->wr_frames;
        inst->snap_consumed_frames = consumed;
        return;
    }
    int32_t reader_fill = (int32_t)(inst->wr_frames - (consumed + inst->reader_lead_frames));

    uint32_t w = inst->wr_frames;
    // Ring frames below next_frame + d were already modulated (as erased silence). Racy by design.
    if (inst->enabled && inst->mode == AUDIO_PWM_MODE_RUN &&
        (int32_t)(w - (*(volatile uint32_t *)&inst->fs.next_frame + inst->off.d)) < 0)
        inst->late_writes++;
    int32_t *ring = inst->ring;
    for (uint32_t i = 0; i < frames; i++) {
        uint32_t j = 2u * ((w + i) & RING_MASK);
        ring[j] = silent ? 0 : l[i];
        ring[j + 1u] = silent ? 0 : r[i];
    }
    w += frames;
    inst->wr_frames = w;

    uint32_t e = inst->erased_frames;
    if ((int32_t)(e - w) < 0) e = w;
    uint32_t target = w + PICO_AUDIO_PWM_ERASE_AHEAD;
    if ((int32_t)(target - e) > 0) {
        stamp_silence_run(inst, e, target - e);
        e = target;
    }
    inst->erased_frames = e;

    inst->recovery_prewrite_fill_frames = (reader_fill > 0) ? (uint32_t)reader_fill : 0u;
    inst->snap_produced_frames = w;
    inst->snap_consumed_frames = consumed;
}

void __not_in_flash_func(audio_pwm_ring_write_s32)(audio_pwm_instance_t *inst, const int32_t *l,
                                                   const int32_t *r, uint32_t frames) {
    pwm_ring_write(inst, l, r, frames, false);
}

void __not_in_flash_func(audio_pwm_ring_write_silence)(audio_pwm_instance_t *inst, uint32_t frames) {
    pwm_ring_write(inst, NULL, NULL, frames, true);
}

// ---------------------------------------------------------------------------
// FIFO DMA
// ---------------------------------------------------------------------------

static void ring_dma_arm(audio_pwm_instance_t *inst, uint32_t start_word) {
    uint32_t *start = inst->fifo + (start_word & PWM_FIFO_MASK);
    uint32_t now = time_us_32();
    inst->last_read_addr = (uint32_t)(uintptr_t)start;
    inst->last_read_time_us = now;
    inst->pump_last_addr = (uint32_t)(uintptr_t)start;
    inst->pump_last_time_us = now;

    dma_channel_config c = dma_channel_get_default_config(inst->dma_channel);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_ring(&c, false, __builtin_ctz(FIFO_BYTES));
    channel_config_set_dreq(&c, pwm_get_dreq(inst->slice));
    channel_config_set_high_priority(&c, true);
    volatile void *cc = &pwm_hw->slice[inst->slice].cc;

    // Not triggered here: audio_pwm_enable_sync_start starts it once the slice is frozen.
#if PICO_RP2350
    dma_channel_set_config(inst->dma_channel, &c, false);
    dma_channel_set_write_addr(inst->dma_channel, cc, false);
    dma_channel_set_read_addr(inst->dma_channel, start, false);
    dma_channel_set_trans_count(inst->dma_channel, dma_encode_endless_transfer_count(), false);
#else
    dma_channel_config r = dma_channel_get_default_config(inst->dma_reload_channel);
    channel_config_set_transfer_data_size(&r, DMA_SIZE_32);
    channel_config_set_read_increment(&r, false);
    channel_config_set_write_increment(&r, false);
    dma_channel_configure(inst->dma_reload_channel, &r,
                          &dma_hw->ch[inst->dma_channel].al1_transfer_count_trig,
                          &pwm_fifo_words_const, 1, false);
    channel_config_set_chain_to(&c, inst->dma_reload_channel);
    dma_channel_set_config(inst->dma_channel, &c, false);
    dma_channel_set_write_addr(inst->dma_channel, cc, false);
    dma_channel_set_read_addr(inst->dma_channel, start, false);
    dma_channel_set_trans_count(inst->dma_channel, PWM_FIFO_WORDS, false);
#endif
}

static void ring_dma_stop(audio_pwm_instance_t *inst) {
#if !PICO_RP2350
    hw_write_masked(&dma_hw->ch[inst->dma_channel].al1_ctrl,
                    (uint32_t)inst->dma_channel << DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB,
                    DMA_CH0_CTRL_TRIG_CHAIN_TO_BITS);
    dma_hw->abort = (1u << inst->dma_channel) | (1u << inst->dma_reload_channel);
    while ((dma_hw->ch[inst->dma_channel].ctrl_trig & DMA_CH0_CTRL_TRIG_BUSY_BITS) ||
           (dma_hw->ch[inst->dma_reload_channel].ctrl_trig & DMA_CH0_CTRL_TRIG_BUSY_BITS))
        tight_loop_contents();
#else
    dma_channel_abort(inst->dma_channel);
    dma_channel_hw_addr(inst->dma_channel)->transfer_count = 0;
#endif
}

// ---------------------------------------------------------------------------
// Slice and pins
// ---------------------------------------------------------------------------

// Phase-correct, clk_sys undivided, period 2*TOP: the register wrap is TOP - 1. Runs at 0 % duty.
static void slice_init(audio_pwm_instance_t *inst) {
    pwm_config pc = pwm_get_default_config();
    pwm_config_set_phase_correct(&pc, true);
    pwm_config_set_clkdiv_int(&pc, 1);
    pwm_config_set_wrap(&pc, (uint16_t)(inst->cfg.top - 1u));
    pwm_init(inst->slice, &pc, false);
    pwm_hw->slice[inst->slice].cc = 0;
    hw_set_bits(&pwm_hw->en, 1u << inst->slice);
}

static void slice_off(uint slice) {
    hw_clear_bits(&pwm_hw->en, 1u << slice);
    pwm_hw->slice[slice].cc = 0;
}

static void claim_pins(audio_pwm_instance_t *inst, uint pin_l, uint pin_r) {
    inst->pin_l = (uint8_t)pin_l;
    inst->pin_r = (uint8_t)pin_r;
    inst->swap = pwm_gpio_to_channel(pin_l) == PWM_CHAN_B;
    const uint pins[2] = {pin_l, pin_r};
    for (uint i = 0; i < 2; i++) {
        gpio_disable_pulls(pins[i]);
        gpio_set_oeover(pins[i], GPIO_OVERRIDE_NORMAL);
        gpio_set_outover(pins[i], GPIO_OVERRIDE_NORMAL);
        gpio_set_function(pins[i], GPIO_FUNC_PWM);
    }
}

// Only pins still muxed to PWM are ours to release.
static void release_pins(audio_pwm_instance_t *inst) {
    const uint pins[2] = {inst->pin_l, inst->pin_r};
    for (uint i = 0; i < 2; i++) {
        if (gpio_get_function(pins[i]) != GPIO_FUNC_PWM) continue;
        gpio_set_oeover(pins[i], GPIO_OVERRIDE_NORMAL);
        gpio_set_outover(pins[i], GPIO_OVERRIDE_NORMAL);
        gpio_set_function(pins[i], GPIO_FUNC_NULL);
        gpio_set_dir(pins[i], GPIO_IN);
    }
}

// ---------------------------------------------------------------------------
// Setup / teardown
// ---------------------------------------------------------------------------

bool audio_pwm_setup(audio_pwm_instance_t *inst, uint32_t sample_freq, const audio_pwm_config_t *config) {
    int slice = audio_pwm_pin_pair_slice(config->pin_l, config->pin_r);
    if (slice < 0 || config->ring_base == NULL) return false;
    if (config->dma_channel >= PICO_AUDIO_PWM_MAX_INSTANCES) return false;
    if (pwm_instance_count >= PICO_AUDIO_PWM_MAX_INSTANCES) return false;
    if (!pwm_configure(inst, sample_freq, (pwm_level_t)config->level)) return false;

    inst->dma_channel = config->dma_channel;
    inst->dma_reload_channel = config->dma_reload_channel;
    inst->instance_index = config->dma_channel;
    inst->slice = (uint8_t)slice;
    inst->fifo = pwm_fifo_store[inst->instance_index];
    inst->ring = (int32_t *)config->ring_base;
    inst->enabled = false;
    inst->flash_hold = false;
    inst->underrun_frames = 0;
    inst->drop_frames = 0;
    inst->late_writes = 0;
    inst->pump_jumps = 0;
    inst->mode = AUDIO_PWM_MODE_STOPPED;
    inst->ramp_acc = 0;
    inst->ramp_step = 0;
    inst->ramp_left = 0;
    inst->stop_done = true;
    mod_zero(inst->mod);
    audio_pwm_ring_reset(inst);

    dma_channel_claim(inst->dma_channel);
#if !PICO_RP2350
    dma_channel_claim(inst->dma_reload_channel);
#endif
    slice_init(inst);
    claim_pins(inst, config->pin_l, config->pin_r);

    pump_lock();
    pwm_instances[pwm_instance_count++] = inst;
    pump_unlock();
    return true;
}

// Ramps a slice whose DMA is stopped from its compare value to 0 % by direct writes, then marks the
// slot stopped. Core 0 only, never under the pump lock (it blocks for AUDIO_PWM_RAMP_MS).
static void park_ramp_down(audio_pwm_instance_t *inst) {
    uint s = inst->slice;
    uint32_t cc = pwm_hw->slice[s].cc;
    uint32_t v = (cc >> 16) > (cc & 0xFFFFu) ? (cc >> 16) : (cc & 0xFFFFu);
    bool driven = v && (pwm_hw->en & (1u << s)) &&
                  (gpio_get_function(inst->pin_l) == GPIO_FUNC_PWM || gpio_get_function(inst->pin_r) == GPIO_FUNC_PWM);
    if (driven) {
        timer_hw_t *t = PICO_DEFAULT_TIMER_INSTANCE();
        const uint32_t steps = AUDIO_PWM_RAMP_MS * 1000u / AUDIO_PWM_PARK_STEP_US;
        uint32_t next = t->timerawl;
        for (uint32_t i = steps; i; i--) {
            pwm_hw->slice[s].cc = duty_word(v * (i - 1u) / steps);
            next += AUDIO_PWM_PARK_STEP_US;
            while ((int32_t)(t->timerawl - next) < 0) tight_loop_contents();
        }
    }
    pwm_hw->slice[s].cc = 0;
    inst->mode = AUDIO_PWM_MODE_STOPPED;
    inst->ramp_acc = 0;
    inst->ramp_step = 0;
    inst->ramp_left = 0;
    inst->stop_done = true;
}

void audio_pwm_quiesce(audio_pwm_instance_t *inst) {
    if (inst->enabled) audio_pwm_set_enabled(inst, false);
    park_ramp_down(inst);
}

void audio_pwm_teardown(audio_pwm_instance_t *inst) {
    audio_pwm_quiesce(inst);
    pump_lock();
    ring_dma_stop(inst);
    slice_off(inst->slice);
    for (uint i = 0; i < pwm_instance_count; i++) {
        if (pwm_instances[i] != inst) continue;
        for (uint j = i; j + 1u < pwm_instance_count; j++) pwm_instances[j] = pwm_instances[j + 1u];
        pwm_instance_count--;
        break;
    }
    inst->enabled = false;
    inst->ring = NULL;
    pump_unlock();
    release_pins(inst);
    dma_channel_unclaim(inst->dma_channel);
#if !PICO_RP2350
    dma_channel_unclaim(inst->dma_reload_channel);
#endif
}

bool audio_pwm_apply_frequency(audio_pwm_instance_t *inst, uint32_t sample_freq) {
    pump_lock();
    uint32_t old_top = inst->cfg.top;
    bool ok = pwm_configure(inst, sample_freq, (pwm_level_t)inst->level);
    if (!ok) {
        inst->freq = 0;
    } else {
        // Keep the parked duty proportionally (50 % stays 50 %).
        inst->ramp_acc = (int32_t)(((int64_t)inst->ramp_acc * inst->cfg.top) / old_top);
        pwm_set_wrap(inst->slice, (uint16_t)(inst->cfg.top - 1u));
        if (!inst->enabled) pwm_hw->slice[inst->slice].cc = hold_word(inst);
    }
    pump_unlock();
    return ok;
}

bool audio_pwm_attach_pins(audio_pwm_instance_t *inst, uint pin_l, uint pin_r) {
    int slice = audio_pwm_pin_pair_slice(pin_l, pin_r);
    if (slice < 0) return false;
    audio_pwm_quiesce(inst);
    pump_lock();
    ring_dma_stop(inst);
    slice_off(inst->slice);
    inst->slice = (uint8_t)slice;
    slice_init(inst);
    pump_unlock();
    claim_pins(inst, pin_l, pin_r);
    return true;
}

bool audio_pwm_change_pins(audio_pwm_instance_t *inst, uint pin_l, uint pin_r) {
    if (audio_pwm_pin_pair_slice(pin_l, pin_r) < 0) return false;
    audio_pwm_quiesce(inst);
    release_pins(inst);
    return audio_pwm_attach_pins(inst, pin_l, pin_r);
}

bool audio_pwm_set_level(audio_pwm_instance_t *inst, pwm_level_t level) {
    pump_lock();
    bool ok = inst->freq != 0 && pwm_configure(inst, inst->freq, level);
    if (ok) {
        mod_zero(inst->mod);
        pwm_fifo_state_set_n(&inst->fs, inst->off.n);
    }
    pump_unlock();
    return ok;
}

// ---------------------------------------------------------------------------
// Start / stop
// ---------------------------------------------------------------------------

// Free-running SysTick on the processor clock, no interrupt; nothing else in the image uses it.
static void systick_run(void) {
    if (systick_hw->csr & SYST_CSR_ENABLE) return;
    systick_hw->rvr = 0x00FFFFFFu;
    systick_hw->cvr = 0;
    systick_hw->csr = SYST_CSR_CLKSOURCE | SYST_CSR_ENABLE;
}

static bool prepare_one(audio_pwm_instance_t *inst) {
    if (!inst->ring || inst->freq == 0) return false;
    inst->enabled = false;
    __dmb();
    ring_dma_stop(inst);
    ramp_rebase_to_pin(inst);

    // The slice keeps running at the hold duty (0 % if never driven) until the start freezes it.
    if (inst->mode != AUDIO_PWM_MODE_RUN) ramp_begin(inst, AUDIO_PWM_MODE_RAMP_UP, half_duty_acc(inst));
    uint32_t hold = hold_word(inst);
    fifo_fill(inst->fifo, 0, PWM_FIFO_WORDS, hold);
    pwm_hw->slice[inst->slice].cc = hold;
    hw_set_bits(&pwm_hw->en, 1u << inst->slice);
    inst->stop_done = false;
    inst->flash_hold = false;
    mod_zero(inst->mod);

    // Resume at the consumed position (zero after a ring reset), like the sibling arms.
    uint32_t save = save_and_disable_interrupts();
    pwm_fifo_state_anchor(&inst->fs, inst->consumed, inst->cfg.k, inst->off.n);
    ring_dma_arm(inst, inst->consumed.words);
    restore_interrupts(save);
    return true;
}

// Start table filled by prepare.
static struct {
    io_rw_32 *ctr;
    uint32_t ctr_val;
    io_rw_32 *ctdreq;
} start_tab[PICO_AUDIO_PWM_MAX_INSTANCES];
static audio_pwm_instance_t *start_inst[PICO_AUDIO_PWM_MAX_INSTANCES];
static uint start_n;
static uint32_t start_delay_cycles;
static uint32_t start_slice_mask;

uint32_t audio_pwm_enable_sync_prepare(audio_pwm_instance_t *instances[], uint count) {
    uint32_t mask = 0;
    uint n = 0;
    systick_run();   // this core's own SysTick times the start
    pump_lock();
    for (uint i = 0; i < count && n < PICO_AUDIO_PWM_MAX_INSTANCES; i++) {
        audio_pwm_instance_t *inst = instances[i];
        if (!prepare_one(inst)) continue;
        mask |= 1u << inst->slice;
        start_tab[n].ctr = &pwm_hw->slice[inst->slice].ctr;
        start_tab[n].ctr_val = PWM_START_PRELOAD_CTR(inst->cfg.top);
        start_tab[n].ctdreq = &dma_debug_hw->ch[inst->dma_channel].dbg_ctdreq;
        start_inst[n++] = inst;
    }
    start_n = n;
    start_delay_cycles = n ? PWM_START_DELAY_CYCLES(start_inst[0]->cfg.k, start_inst[0]->cfg.top) : 0;
    start_slice_mask = mask;
    pump_unlock();
    return mask;
}

#define START_ELAPSED(t0) (((t0) - systick_hw->cvr) & 0x00FFFFFFu)

// Enables the slices `total` cycles after t0. A counted loop in RAM is stretched when DMA uses its
// bank, so SysTick is polled up to the last few cycles; the asm keeps the store next to the loop.
static __force_inline void start_enable_at(uint32_t t0, uint32_t total, uint32_t slice_mask) {
    int32_t left;
    do left = (int32_t)(total - START_ELAPSED(t0)); while (left > 24);
    if (left < 0) left = 0;
#if defined(__arm__)
    io_rw_32 *en_set = hw_set_alias(&pwm_hw->en);
    __asm__ volatile(".syntax unified\n.p2align 2\n1: subs %0, #3\n bcs 1b\n str %1, [%2]\n"
                     : "+l"(left) : "l"(slice_mask), "l"(en_set) : "cc", "memory");
#else
    hw_set_bits(&pwm_hw->en, slice_mask);
#endif
}

// Interrupts off. The PIO outputs start first, with nothing in front of them, and the slices exactly
// start_delay_cycles later, timed by SysTick so the setup in between may vary. The setup freezes the
// slices, preloads the counters and clears any DREQ credit counted while they ran (a DBG_CTDREQ write
// clears it). DMA starts after the enable, well before the first wrap (TOP cycles later).
void __not_in_flash_func(audio_pwm_enable_sync_start)(uint32_t slice_mask, io_rw_32 *pio_ctrl, uint32_t pio_bits) {
    if (pio_bits) hw_set_bits(pio_ctrl, pio_bits);
    uint32_t t0 = systick_hw->cvr;
    if (!slice_mask || slice_mask != start_slice_mask) return;
    // Frozen pins hold one level, so the freeze waits until just before the enable.
    while (START_ELAPSED(t0) < start_delay_cycles - PWM_START_SETUP_CYCLES) tight_loop_contents();
    hw_clear_bits(&pwm_hw->en, slice_mask);
    for (uint i = 0; i < start_n; i++) {
        *start_tab[i].ctr = start_tab[i].ctr_val;
        *start_tab[i].ctdreq = 0;
    }
    start_enable_at(t0, start_delay_cycles, slice_mask);
    for (uint i = 0; i < start_n; i++) {
#if PICO_RP2350
        dma_channel_set_trans_count(start_inst[i]->dma_channel, dma_encode_endless_transfer_count(), true);
#else
        dma_channel_set_trans_count(start_inst[i]->dma_channel, PWM_FIFO_WORDS, true);
#endif
    }
    uint32_t now = time_us_32();
    for (uint i = 0; i < start_n; i++) {
        audio_pwm_instance_t *inst = start_inst[i];
        inst->last_read_time_us = now;
        inst->pump_last_time_us = now;
        inst->enabled = true;
    }
    start_slice_mask = 0;
}

void audio_pwm_enable_sync(audio_pwm_instance_t *instances[], uint count) {
    uint32_t mask = audio_pwm_enable_sync_prepare(instances, count);
    uint32_t save = save_and_disable_interrupts();
    audio_pwm_enable_sync_start(mask, NULL, 0);
    restore_interrupts(save);
}

void audio_pwm_set_enabled(audio_pwm_instance_t *inst, bool enabled) {
    if (enabled == inst->enabled) return;
    if (enabled) {
        audio_pwm_instance_t *one[1] = {inst};
        audio_pwm_enable_sync(one, 1);
        return;
    }
    pump_lock();
    // Cleared before DMA stops, so a consumed read in between never adds time-based laps.
    inst->enabled = false;
    __dmb();
    ring_dma_stop(inst);
    ramp_rebase_to_pin(inst);
    pwm_hw->slice[inst->slice].cc = hold_word(inst);
    hw_set_bits(&pwm_hw->en, 1u << inst->slice);
    pump_unlock();
    gpio_set_outover(inst->pin_l, GPIO_OVERRIDE_NORMAL);
    gpio_set_outover(inst->pin_r, GPIO_OVERRIDE_NORMAL);
}

void audio_pwm_request_stop(audio_pwm_instance_t *inst) {
    pump_lock();
    if (!inst->enabled) {
        inst->stop_done = inst->mode == AUDIO_PWM_MODE_STOPPED;
    } else if (inst->mode == AUDIO_PWM_MODE_RUN || inst->mode == AUDIO_PWM_MODE_RAMP_UP) {
        if (inst->mode == AUDIO_PWM_MODE_RUN) inst->ramp_acc = half_duty_acc(inst);
        ramp_begin(inst, AUDIO_PWM_MODE_RAMP_DOWN, 0);
        inst->stop_done = false;
    }
    pump_unlock();
}

bool audio_pwm_ramp_down_wait(audio_pwm_instance_t *instances[], uint count, uint32_t timeout_ms) {
    for (uint i = 0; i < count; i++) audio_pwm_request_stop(instances[i]);
    // The pump ramps the enabled ones meanwhile.
    for (uint i = 0; i < count; i++) {
        if (!instances[i]->enabled && instances[i]->ring) park_ramp_down(instances[i]);
    }
    uint64_t deadline = time_us_64() + (uint64_t)timeout_ms * 1000u;
    for (;;) {
        bool done = true;
        for (uint i = 0; i < count; i++) {
            if (instances[i]->enabled && !instances[i]->stop_done) done = false;
        }
        if (done) return true;
        if (time_us_64() > deadline) return false;
        tight_loop_contents();
    }
}

// ---------------------------------------------------------------------------
// Pump (Core 1 timer interrupt, RAM-resident)
// ---------------------------------------------------------------------------
// Each pass stamps hold words for every live slot, then serves slots round-robin in segments
// (play sample, then at most one chunk) until PWM_PUMP_BUDGET_US. Timing: pwm_output_plan.md.

static inline __attribute__((always_inline)) bool pump_live(const audio_pwm_instance_t *inst) {
    return inst->enabled && !inst->flash_hold && inst->freq;
}

static void __not_in_flash_func(pump_sample)(audio_pwm_instance_t *inst) {
    uint32_t save = save_and_disable_interrupts();
    uint32_t now = time_us_32();
    uint32_t addr = dma_channel_hw_addr(inst->dma_channel)->read_addr;
    restore_interrupts(save);
    uint32_t delta = ((addr - inst->pump_last_addr) & (FIFO_BYTES - 1u)) / 4u;
    uint32_t elapsed = now - inst->pump_last_time_us;
    inst->pump_last_addr = addr;
    inst->pump_last_time_us = now;
    pwm_fifo_play_advance(&inst->fs.play, lap_corrected(inst, delta, elapsed), inst->cfg.k, inst->k_inv);
}

static inline __attribute__((always_inline)) void pump_check_stopped(audio_pwm_instance_t *inst) {
    if (inst->mode == AUDIO_PWM_MODE_STOPPED && (int32_t)(inst->fs.play.words - inst->stop_word) >= 0)
        inst->stop_done = true;
}

// Hold stamping one FIFO ahead keeps a slot the budget skipped stale-free.
static void __not_in_flash_func(pump_maintain)(audio_pwm_instance_t *inst) {
    pump_sample(inst);
    pwm_fifo_plan_t p;
    pwm_fifo_plan_erase(&inst->fs, &p);
    fifo_fill(inst->fifo, p.erase_word, p.erase_count, hold_word(inst));
    pump_check_stopped(inst);
}

// One ramp segment up to the lead; true once the slot has switched to run mode.
static bool __not_in_flash_func(pump_ramp)(audio_pwm_instance_t *inst) {
    pwm_fifo_state_t *s = &inst->fs;
    pwm_fifo_plan_t p;
    pump_sample(inst);
    pwm_fifo_plan_words(s, &p);
    if (p.jumped) inst->pump_jumps++;
    fifo_fill(inst->fifo, p.gap_word, p.gap_count, hold_word(inst));
    uint32_t w = p.word;
    for (uint32_t count = p.nwords; count; count--, w++) {
        if (inst->ramp_left == 0) {
            if (inst->mode == AUDIO_PWM_MODE_RAMP_UP) {
                // Audio starts at the next whole frame; restamp everything ahead as silence.
                s->wr_word = w;
                s->erased_word = w;
                pwm_fifo_state_set_n(s, inst->off.n);
                inst->mode = AUDIO_PWM_MODE_RUN;
                return true;
            }
            if (inst->mode == AUDIO_PWM_MODE_RAMP_DOWN) {
                inst->mode = AUDIO_PWM_MODE_STOPPED;
                inst->ramp_acc = 0;
                inst->ramp_step = 0;
                inst->stop_word = w;
                s->erased_word = w;
            }
        } else {
            inst->ramp_acc += inst->ramp_step;
            if (--inst->ramp_left == 0)
                inst->ramp_acc = (inst->mode == AUDIO_PWM_MODE_RAMP_UP) ? half_duty_acc(inst) : 0;
        }
        inst->fifo[w & PWM_FIFO_MASK] = duty_word((uint32_t)inst->ramp_acc >> 16);
    }
    s->wr_word = w;
    pump_check_stopped(inst);
    return false;
}

// Serves one slot up to the lead; false when the pass budget ran out first.
static bool __not_in_flash_func(pump_service)(audio_pwm_instance_t *inst, uint32_t start_us) {
    timer_hw_t *t = PICO_DEFAULT_TIMER_INSTANCE();
    if (inst->mode != AUDIO_PWM_MODE_RUN) {
        if (t->timerawl - start_us >= PWM_PUMP_BUDGET_US) return false;
        if (!pump_ramp(inst)) return true;
    }
    for (;;) {
        if (t->timerawl - start_us >= PWM_PUMP_BUDGET_US) return false;
        pump_sample(inst);
        pwm_fifo_plan_t p;
        pwm_fifo_plan_chunk(&inst->fs, &p, inst->chunk_frames);
        if (p.jumped) inst->pump_jumps++;
        if (p.reset_mod) mod_zero(inst->mod);
        fifo_fill(inst->fifo, p.gap_word, p.gap_count, inst->silence_word);
        if (!p.nframes) return true;
        pwm_mod_run(&inst->cfg, inst->mod, inst->ring, RING_MASK, p.frame + inst->off.d, inst->swap,
                    inst->fifo, p.word, p.nframes);
    }
}

// Re-checks after the store, since the alarm matches on equality and a passed target is lost.
static void __not_in_flash_func(pump_arm)(timer_hw_t *t, uint32_t target) {
    uint32_t bit = 1u << pump_alarm;
    for (;;) {
        t->alarm[pump_alarm] = target;
        if ((int32_t)(target - t->timerawl) > 0) break;
        t->armed = bit;   // write-1-to-disarm
        t->intr = bit;
        irq_clear(pump_irq_num);
        target = t->timerawl + PWM_PUMP_MIN_GAP_US;
    }
    pump_target = target;
}

// Flash-window safe: touches only RAM. Below the lockout IRQ, which may park Core 1 mid-pass;
// core 0 must not take the pump lock between lockout start and end (flash_silence comes first).
static void __not_in_flash_func(audio_pwm_pump_irq)(void) {
    uint32_t cyc_start = systick_hw->cvr;
    timer_hw_t *t = PICO_DEFAULT_TIMER_INSTANCE();
    t->intr = 1u << pump_alarm;
    uint32_t start_us = t->timerawl;

    pump_busy = true;
    __dmb();
    if (!pump_hold) {
        uint n = pwm_instance_count;
        for (uint i = 0; i < n; i++) {
            if (pump_live(pwm_instances[i])) pump_maintain(pwm_instances[i]);
        }
        uint i = pump_rr < n ? pump_rr : 0u;
        for (uint j = 0; j < n; j++, i = (i + 1u < n) ? i + 1u : 0u) {
            audio_pwm_instance_t *inst = pwm_instances[i];
            if (pump_live(inst) && !pump_service(inst, start_us)) {
                pump_rr = i;
                break;
            }
        }
    }
    __dmb();
    pump_busy = false;

    // Next pass one period on, but always leave thread mode the minimum gap.
    uint32_t target = pump_target + PWM_PUMP_PERIOD_US;
    uint32_t now = t->timerawl;
    if ((int32_t)(target - now) < (int32_t)PWM_PUMP_MIN_GAP_US) target = now + PWM_PUMP_MIN_GAP_US;
    pump_arm(t, target);

    // SysTick counts down through 24 bits; a pass is far shorter than one wrap.
    uint32_t frac = pump_busy_frac_cycles + ((cyc_start - systick_hw->cvr) & 0x00FFFFFFu);
    uint32_t us = frac / pump_cycles_per_us;
    pump_busy_frac_cycles = frac - us * pump_cycles_per_us;
    pump_busy_us += us;
}

uint32_t __not_in_flash_func(audio_pwm_pump_busy_us)(void) { return pump_busy_us; }

bool audio_pwm_pump_start(void) {
    if (pump_alarm >= 0) return true;
    int a = hardware_alarm_claim_unused(false);
    if (a < 0) return false;
    pump_alarm = a;
    pump_irq_num = hardware_alarm_get_irq_num((uint)a);
    systick_run();
    pump_cycles_per_us = (clock_get_hz(clk_sys) + 500000u) / 1000000u;
    irq_set_exclusive_handler(pump_irq_num, audio_pwm_pump_irq);
    irq_set_priority(pump_irq_num, AUDIO_PWM_PUMP_IRQ_PRIORITY);
    timer_hw_t *t = PICO_DEFAULT_TIMER_INSTANCE();
    hw_set_bits(&t->inte, 1u << a);
    uint32_t save = save_and_disable_interrupts();
    pump_arm(t, t->timerawl + PWM_PUMP_PERIOD_US);
    restore_interrupts(save);
    irq_set_enabled(pump_irq_num, true);
    return true;
}

void audio_pwm_pump_stop(void) {
    if (pump_alarm < 0) return;
    irq_set_enabled(pump_irq_num, false);
    timer_hw_t *t = PICO_DEFAULT_TIMER_INSTANCE();
    hw_clear_bits(&t->inte, 1u << pump_alarm);
    t->armed = 1u << pump_alarm;   // write-1-to-disarm
    t->intr = 1u << pump_alarm;
    irq_remove_handler(pump_irq_num, audio_pwm_pump_irq);
    hardware_alarm_unclaim((uint)pump_alarm);
    pump_alarm = -1;
}

// ---------------------------------------------------------------------------
// Flash
// ---------------------------------------------------------------------------

void __not_in_flash_func(audio_pwm_flash_silence)(void) {
    pump_lock();
    for (uint i = 0; i < pwm_instance_count; i++) {
        audio_pwm_instance_t *inst = pwm_instances[i];
        if (!inst->enabled) continue;
        ramp_rebase_to_pin(inst);
        fifo_fill(inst->fifo, 0, PWM_FIFO_WORDS, hold_word(inst));
        inst->flash_hold = true;
    }
    pump_unlock();
}

void audio_pwm_flash_resume(void) {
    pump_lock();
    for (uint i = 0; i < pwm_instance_count; i++) {
        audio_pwm_instance_t *inst = pwm_instances[i];
        if (!inst->flash_hold) continue;
        // Core 0's consumed side kept counting through the window (stall bracket ticks under one FIFO
        // lap), unlike the pump's own lap estimate, which assumes the nominal rate.
        uint32_t save = save_and_disable_interrupts();
        consumed_advance(inst);
        inst->fs.play = inst->consumed;
        inst->pump_last_addr = inst->last_read_addr;
        inst->pump_last_time_us = inst->last_read_time_us;
        restore_interrupts(save);
        inst->flash_hold = false;
        mod_zero(inst->mod);
        pwm_fifo_state_set_n(&inst->fs, inst->off.n);
    }
    pump_unlock();
}

// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------

void audio_pwm_reset_dma_starvations(void) {
    for (uint i = 0; i < pwm_instance_count; i++) {
        pwm_instances[i]->underrun_frames = 0;
        pwm_instances[i]->drop_frames = 0;
    }
}

uint32_t audio_pwm_get_dma_starvations(void) {
    uint32_t total = 0;
    for (uint i = 0; i < pwm_instance_count; i++) total += pwm_instances[i]->underrun_frames;
    return total;
}

uint32_t audio_pwm_get_dma_starvations_instance(uint index) {
    for (uint i = 0; i < pwm_instance_count; i++) {
        if (pwm_instances[i]->instance_index == index) return pwm_instances[i]->underrun_frames;
    }
    return 0;
}

void audio_pwm_reset_late_writes(void) {
    for (uint i = 0; i < pwm_instance_count; i++) pwm_instances[i]->late_writes = 0;
}

uint32_t audio_pwm_get_late_writes(void) {
    uint32_t total = 0;
    for (uint i = 0; i < pwm_instance_count; i++) total += pwm_instances[i]->late_writes;
    return total;
}

uint32_t audio_pwm_get_late_writes_instance(uint index) {
    for (uint i = 0; i < pwm_instance_count; i++) {
        if (pwm_instances[i]->instance_index == index) return pwm_instances[i]->late_writes;
    }
    return 0;
}
