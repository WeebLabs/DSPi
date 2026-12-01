/*
 * Copyright (c) 2026 WeebLabs
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Multi-instance I2S audio output library for RP2040/RP2350.
 *
 * Architecture mirrors pico_audio_spdif_multi: instance-based API, one
 * free-running DMA ring per slot with no IRQs, per-PIO-block program caching,
 * and synchronized multi-instance start.
 *
 * Key differences from SPDIF:
 *   - PIO program: 8-instruction I2S master (vs 4-instruction SPDIF NRZI)
 *   - Ring stride: 8 bytes/frame (2 × int32) vs 16 bytes (2 × subframe)
 *   - DMA words per sample: 2 (vs 4 for SPDIF)
 *   - Encoding: simple left-shift by 8 (vs NRZI lookup table)
 *   - No preambles, channel status, or block structure
 *   - BCK/LRCLK shared across instances (side-set), data pin independent
 *   - Includes the MCK generator (CLK_GPOUTn, no PIO SM)
 */

// Per-block ring writer and pumps; must stay in RAM under XIP builds on both
// platforms (called from the RAM-resident pipeline and the stall alarm).
#define I2S_TIME_CRITICAL __attribute__((noinline, section(".time_critical")))

#include <stdio.h>
#include <string.h>
#include <stddef.h>
#include <stdlib.h>
#include "pico/audio_i2s_multi.h"
#include "audio_i2s_clkout.pio.h"
#include "audio_i2s_dataout.pio.h"
#include "audio_i2s_dataout_extclk.pio.h"
// MCK is no longer PIO-driven (audio_mck.pio is gone) — see the MCK section
// below for the CLK_GPOUTn-based replacement.
#include "hardware/pio.h"
#include "hardware/gpio.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/clocks.h"   // CLK_GPOUTn config + clock_gpio_init_int_frac8()
#include "hardware/sync.h"
#include "pico/time.h"
#include "audio_clock_div.h"

// ---------------------------------------------------------------------------
// Global shared state
// ---------------------------------------------------------------------------

// PIO program offsets per PIO block — loaded once per block, persist forever
static int i2s_pio_program_offset[3] = {-1, -1, -1};          // Master program
static int i2s_slave_pio_program_offset[3] = {-1, -1, -1};    // Slave program

// External-clock slave program: BCK/LRCLK GPIO numbers are patched into its
// `wait gpio` instructions at load time (the clock pins are runtime config),
// so unlike the two programs above it must be reloaded if the pin changes.
#define I2S_EXTCLK_PROG_LEN \
    (sizeof(audio_i2s_dataout_extclk_program_instructions) / sizeof(uint16_t))
static int i2s_extclk_pio_program_offset[3] = {-1, -1, -1};
static uint8_t i2s_extclk_patched_bck[3] = {0xFF, 0xFF, 0xFF};
static uint16_t i2s_extclk_prog_ram[I2S_EXTCLK_PROG_LEN];

// Fixed layout (PICO_AUDIO_I2S_PIO_PROGRAM_BASE): the two clocking modes
// overlay the same region and evict each other.
#define I2S_CLKOUT_PROG_LEN \
    (sizeof(audio_i2s_clkout_program_instructions) / sizeof(uint16_t))
#define I2S_CLKOUT_OFFSET   (PICO_AUDIO_I2S_PIO_PROGRAM_BASE)
#define I2S_DATAOUT_OFFSET  (PICO_AUDIO_I2S_PIO_PROGRAM_BASE + I2S_CLKOUT_PROG_LEN)
#define I2S_EXTCLK_OFFSET   (PICO_AUDIO_I2S_PIO_PROGRAM_BASE)
_Static_assert(I2S_CLKOUT_PROG_LEN + sizeof(audio_i2s_dataout_program_instructions) /
               sizeof(uint16_t) == PICO_AUDIO_I2S_PIO_MASTER_LENGTH,
               "update PICO_AUDIO_I2S_PIO_MASTER_LENGTH");
_Static_assert(I2S_EXTCLK_PROG_LEN == PICO_AUDIO_I2S_PIO_EXTCLK_LENGTH,
               "update PICO_AUDIO_I2S_PIO_EXTCLK_LENGTH");
_Static_assert(PICO_AUDIO_I2S_PIO_PROGRAM_BASE + PICO_AUDIO_I2S_PIO_MASTER_LENGTH <=
               PIO_INSTRUCTION_COUNT, "I2S master programs overflow PIO");
_Static_assert(PICO_AUDIO_I2S_PIO_PROGRAM_BASE + PICO_AUDIO_I2S_PIO_EXTCLK_LENGTH <=
               PIO_INSTRUCTION_COUNT, "I2S extclk program overflows PIO");
static struct pio_program i2s_extclk_prog = {
    .instructions = i2s_extclk_prog_ram,
    .length = (uint8_t)I2S_EXTCLK_PROG_LEN,
    .origin = -1,
};

// Which registered I2S instance index is the clock master (-1 = none).
// Only the master SM runs the master PIO program (side-set drives BCK/LRCLK).
// All other I2S SMs run the slave program (data-only, no clock output).
static int8_t i2s_clock_master_index = -1;

// Instance registry (starvation getters, group ops, master election)
static audio_i2s_instance_t *i2s_instances[PICO_AUDIO_I2S_MAX_INSTANCES];
static uint i2s_instance_count = 0;

// Ring geometry (see the S/PDIF library's "Ring output model" comment; the
// I2S ring is the same design with 2 words/frame and pad-pattern silence).
// Non-zero padding in the low 8 bits of every 32-bit wire word so a DAC's
// zero-detect mute never latches (full rationale at the encode section).
#define I2S_PAD_PATTERN   0x01

#define I2S_RING_FRAMES   PICO_AUDIO_I2S_RING_FRAMES
#define I2S_RING_MASK     (I2S_RING_FRAMES - 1u)
#define I2S_RING_WORDS    (I2S_RING_FRAMES * 2u)
#define I2S_RING_BYTES    PICO_AUDIO_I2S_RING_BYTES
#define I2S_WRITABLE_FRAMES (I2S_RING_FRAMES - PICO_AUDIO_I2S_ERASE_AHEAD)
_Static_assert((I2S_RING_FRAMES & (I2S_RING_FRAMES - 1)) == 0,
               "I2S ring frame count must be a power of two");

// Stamp n pad-silence frames at absolute frames [e, e+n), split at the ring
// wrap into contiguous runs. Always inline: callers run while flash may be unavailable.
static inline __attribute__((always_inline))
void i2s_stamp_pad_run(int32_t *ring, uint32_t e, uint32_t n) {
    while (n) {
        uint32_t pos = e & I2S_RING_MASK;
        uint32_t seg = I2S_RING_FRAMES - pos;
        if (seg > n) seg = n;
        int32_t *dst = ring + pos * 2u;
        e += seg;
        n -= seg;
        for (; seg; seg--, dst += 2) {
            dst[0] = (int32_t)I2S_PAD_PATTERN;
            dst[1] = (int32_t)I2S_PAD_PATTERN;
        }
    }
}

// Stamp n audio frames from planar L and R at absolute frames [w, w+n): 24-bit
// audio at [31:8], pad pattern below so a 32-bit DAC's zero-detect never latches.
static inline __attribute__((always_inline))
void i2s_stamp_audio_run(int32_t *__restrict ring, uint32_t w,
                         const int32_t *__restrict l, const int32_t *__restrict r,
                         uint32_t n) {
    while (n) {
        uint32_t pos = w & I2S_RING_MASK;
        uint32_t seg = I2S_RING_FRAMES - pos;
        if (seg > n) seg = n;
        int32_t *dst = ring + pos * 2u;
        w += seg;
        n -= seg;
        // Pad held in a register so the shift folds into ORR (shifted operand).
        uint32_t pad = I2S_PAD_PATTERN;
        __asm__("" : "+r"(pad));
        int32_t *end = dst + seg * 2u;
        do {
            uint32_t sl = (uint32_t)*l++, sr = (uint32_t)*r++;
            dst[0] = (int32_t)((sl << 8) | pad);
            dst[1] = (int32_t)((sr << 8) | pad);
            dst += 2;
        } while (dst != end);
    }
}

#if !PICO_RP2350
// Reload source word for the RP2040 free-running pair. Deliberately
// non-const: the DMA reads it from RAM during flash blackout windows
// where an XIP fetch would stall the ring.
static uint32_t i2s_ring_words_const = I2S_RING_WORDS;
#endif

// ---------------------------------------------------------------------------
// MCK generator state
// ---------------------------------------------------------------------------
//
// MCK is generated by one of the four hardware CLK_GPOUTn clock outputs.
// No PIO state machine is consumed — we hand the GPIO directly to the
// chip's clock peripheral and let it divide clk_sys down to the desired
// MCK frequency.  See the MCK generator functions further below for the
// divider derivation; the in-line comment block there is the canonical
// reference.

static uint8_t  mck_pin_current = 0xFFu;   // 0xFF = uninitialised; setup() seeds.
static bool     mck_running     = false;   // true ⇔ pad mux routed to clk_gpoutN
                                           // for mck_pin_current AND a divider
                                           // has been programmed.  False on boot.
static uint32_t mck_div_24_8    = 0u;      // Last computed 24.8 fixed-point
                                           // divider.  Zero ≡ "never set" — an
                                           // enable in this state is refused.

// Account a pad stamp of absolute frames [s, t), t the new erase frontier. Call before
// erased_frames moves. The run only extends the tail if it starts at the old frontier.
static inline __attribute__((always_inline))
void i2s_pad_tail_stamped(audio_i2s_instance_t *inst, uint32_t s, uint32_t t) {
    uint32_t tail = (s == inst->erased_frames) ? inst->pad_tail_frames + (t - s) : t - s;
    inst->pad_tail_frames = (tail > I2S_RING_FRAMES) ? I2S_RING_FRAMES : tail;
}

// ---------------------------------------------------------------------------
// Ring accounting (same model as the S/PDIF library)
// ---------------------------------------------------------------------------

// Advance consumed_words/consumed_frames from the DMA read pointer. Caller holds
// interrupts off; inlined so both public readers take a single critical section.
static inline __attribute__((always_inline))
void i2s_consumed_advance(audio_i2s_instance_t *inst) {
    uint32_t now = time_us_32();
    uint32_t addr = dma_channel_hw_addr(inst->dma_channel)->read_addr;
    uint32_t delta = (addr - inst->last_read_addr) & (I2S_RING_BYTES - 1u);
    inst->last_read_addr = addr;
    uint32_t elapsed_us = now - inst->last_read_time_us;
    inst->last_read_time_us = now;
    uint32_t words = delta / 4u;
    // The address supplies the exact in-ring remainder; elapsed time only
    // selects complete laps missed during a long main-loop/flash blackout.
    // SM bit too: between enable_sync_prepare and the gated mask start
    // (external LRCLK gate in I2S clock-slave mode) enabled is true while
    // nothing consumes; elapsed time must not inject phantom laps there.
    if (inst->enabled && inst->freq != 0 &&
        (inst->pio->ctrl & (1u << inst->pio_sm))) {
        // Fast path: under half a ring of elapsed time the rounded lap count
        // below is provably zero, so the 64-bit divide runs only after a
        // genuinely late read (see the S/PDIF twin).
        uint64_t scaled = (uint64_t)elapsed_us * inst->freq * 2u + 500000u;
        if (scaled >= (uint64_t)(I2S_RING_WORDS / 2u) * 1000000u) {
            uint64_t expected_words = scaled / 1000000u;
            if (expected_words > words) {
                uint64_t missing = expected_words - words;
                uint32_t laps = (uint32_t)((missing + I2S_RING_WORDS / 2u) /
                                           I2S_RING_WORDS);
                words += laps * I2S_RING_WORDS;
            }
        }
    }
    inst->consumed_words += words;
    // Frames-native counter: wraps at 2^32 FRAMES, coherent with wr_frames.
    // consumed_words divided down would wrap at 2^31 frames and desync
    // all fill math after hours of continuous playback; the remainder
    // carries mid-frame DMA positions across calls.
    uint32_t t = inst->consumed_word_rem + words;
    inst->consumed_frames += t / 2u;
    inst->consumed_word_rem = (uint8_t)(t % 2u);
}

I2S_TIME_CRITICAL
uint32_t audio_i2s_ring_consumed_words(audio_i2s_instance_t *inst) {
    uint32_t save = save_and_disable_interrupts();
    i2s_consumed_advance(inst);
    uint32_t out = inst->consumed_words;
    restore_interrupts(save);
    return out;
}

// Frames consumed since ring reset; the ONLY counter valid for fill and
// deficit arithmetic (wrap-coherent with wr_frames).
I2S_TIME_CRITICAL
uint32_t audio_i2s_ring_consumed_frames(audio_i2s_instance_t *inst) {
    uint32_t save = save_and_disable_interrupts();
    i2s_consumed_advance(inst);
    uint32_t out = inst->consumed_frames;
    restore_interrupts(save);
    return out;
}

I2S_TIME_CRITICAL
uint32_t audio_i2s_ring_fill_frames(audio_i2s_instance_t *inst) {
    return inst->wr_frames - audio_i2s_ring_consumed_frames(inst);
}

void audio_i2s_ring_reset(audio_i2s_instance_t *inst) {
    // Atomic against the SOF ISR's consumed read: between the anchor and the
    // hardware re-point it would count the stale address as a full lap.
    uint32_t save = save_and_disable_interrupts();
    inst->wr_frames = 0;
    inst->erased_frames = 0;
    inst->pad_tail_frames = 0;
    inst->slip_stopped = false;
    inst->consumed_words = 0;
    inst->consumed_frames = 0;
    inst->consumed_word_rem = 0;
    inst->last_read_addr = (uint32_t)(uintptr_t)inst->ring;
    inst->last_read_time_us = time_us_32();
    inst->snap_produced_frames = 0;
    inst->snap_consumed_frames = 0;
    inst->recovery_prewrite_fill_frames = UINT32_MAX;
    // Re-anchor the HARDWARE read pointer too: the abort left it frozen
    // mid-ring, and any consumed/fill read before the next arm would
    // otherwise count a bogus base-to-stale delta into consumed_words,
    // skewing this slot's accounting (and its re-arm offset) against the
    // others. DMA is stopped here per the contract, so the write is safe.
    dma_channel_set_read_addr(inst->dma_channel, inst->ring, false);
    restore_interrupts(save);
    // Stamp the whole ring with valid CURRENT-format silence: the re-arm
    // prefetches into the PIO FIFO straight from position 0, and after an
    // output-type switch (shared store) or at boot (uninitialized RAM) the raw
    // contents are not valid for this format. Must follow the read-addr
    // re-anchor above so the pump's consumed read is exactly zero.
    audio_i2s_ring_silence_pump(inst, I2S_RING_FRAMES);
}

I2S_TIME_CRITICAL
void audio_i2s_ring_skip(audio_i2s_instance_t *inst, uint32_t frames) {
    inst->underrun_frames += frames;
    inst->wr_frames += frames;
    // Restamp silence through the new margin (see the S/PDIF twin).
    uint32_t target = inst->wr_frames + PICO_AUDIO_I2S_ERASE_AHEAD;
    uint32_t e = inst->erased_frames;
    if ((int32_t)(target - e) > (int32_t)I2S_RING_FRAMES) e = target - I2S_RING_FRAMES;
    if ((int32_t)(target - e) > 0) {
        i2s_stamp_pad_run(inst->ring, e, target - e);
        i2s_pad_tail_stamped(inst, e, target);
        e = target;
    }
    inst->erased_frames = e;
}

// Silence pump; see the S/PDIF twin for the contract.
I2S_TIME_CRITICAL
void audio_i2s_ring_silence_pump(audio_i2s_instance_t *inst, uint32_t max_frames) {
    uint32_t consumed = audio_i2s_ring_consumed_frames(inst);
    uint32_t target = consumed + I2S_RING_FRAMES;
    uint32_t e = inst->erased_frames;
    if ((int32_t)(e - inst->wr_frames) < 0) e = inst->wr_frames;
    int32_t need = (int32_t)(target - e);
    if (need <= 0) return;
    uint32_t n = ((uint32_t)need > max_frames) ? max_frames : (uint32_t)need;
    i2s_stamp_pad_run(inst->ring, e, n);
    i2s_pad_tail_stamped(inst, e, e + n);
    inst->erased_frames = e + n;
}

// A silent block encodes to I2S_PAD_PATTERN in every word, so with the whole ring
// already pad its stores are skipped. Counters and snapshots advance identically.
static inline __attribute__((always_inline))
void i2s_ring_write(audio_i2s_instance_t *inst, const int32_t *l, const int32_t *r,
                    uint32_t frames, bool silent) {
    uint32_t consumed = audio_i2s_ring_consumed_frames(inst);
    // Reader ahead of the writer is a deficit, not a full ring (see the
    // S/PDIF twin): rejecting it would split this slot's wr from its peers'.
    int32_t signed_fill = (int32_t)(inst->wr_frames - consumed);
    uint32_t fill = (signed_fill > 0) ? (uint32_t)signed_fill : 0u;

    // All-or-nothing: a partial write would advance this slot's wr by a
    // different amount than its peers', permanently skewing alignment. The
    // DSPi give path admits a block only when EVERY enabled slot has space,
    // and space only grows afterwards, so this reject is unreachable there.
    uint32_t writable = (fill < I2S_WRITABLE_FRAMES) ? (I2S_WRITABLE_FRAMES - fill) : 0;
    if (frames > writable) {
        inst->drop_frames += frames;
        inst->snap_produced_frames = inst->wr_frames;
        inst->snap_consumed_frames = consumed;
        return;
    }

    int32_t *ring = inst->ring;
    uint32_t w = inst->wr_frames;
    const uint32_t w0 = w, e0 = inst->erased_frames, tail0 = inst->pad_tail_frames;
    const bool stores = !silent || tail0 < I2S_RING_FRAMES;
    if (stores) {
        if (silent) i2s_stamp_pad_run(ring, w, frames);
        else        i2s_stamp_audio_run(ring, w, l, r, frames);
    }
    w += frames;
    inst->wr_frames = w;

    // Signed ordering: raw compares break at the uint32 counter wrap.
    uint32_t e = e0;
    if ((int32_t)(e - w) < 0) e = w;
    uint32_t target = w + PICO_AUDIO_I2S_ERASE_AHEAD;
    if ((int32_t)(target - e) > 0) {
        if (stores) i2s_stamp_pad_run(ring, e, target - e);
        e = target;
    }
    inst->erased_frames = e;
    // Silent: pad runs unbroken up to e, from below e0 (or from w0 if e0 lagged). Audio
    // restarts the count: with the frontier over a lap ahead the block lands in the tail.
    if (silent) {
        uint32_t tail = ((int32_t)(e0 - w0) >= 0) ? tail0 + (e - e0) : e - w0;
        inst->pad_tail_frames = (tail > I2S_RING_FRAMES) ? I2S_RING_FRAMES : tail;
    } else {
        inst->pad_tail_frames = 0;
    }

    // Recovery needs the fill before THIS block, not the post-write servo
    // snapshot below. The just-written frames remain real audio ahead of
    // PDM's first inserted zero and must not be counted as recovery silence.
    // Clamped at 0 like the S/PDIF twin.
    inst->recovery_prewrite_fill_frames = fill;

    inst->snap_produced_frames = w;
    inst->snap_consumed_frames = consumed;
}

I2S_TIME_CRITICAL
void audio_i2s_ring_write_s32(audio_i2s_instance_t *inst,
                              const int32_t *l, const int32_t *r, uint32_t frames) {
    i2s_ring_write(inst, l, r, frames, false);
}

I2S_TIME_CRITICAL
void audio_i2s_ring_write_silence(audio_i2s_instance_t *inst, uint32_t frames) {
    i2s_ring_write(inst, NULL, NULL, frames, true);
}

// ---------------------------------------------------------------------------
// Free-running DMA arm/stop
// ---------------------------------------------------------------------------

static void i2s_ring_dma_arm(audio_i2s_instance_t *inst) {
    pio_sm_clear_fifos(inst->pio, inst->pio_sm);

    // Anchor and hardware address move together (see the ring reset).
    uint32_t save = save_and_disable_interrupts();
    uint32_t offset = (inst->consumed_words * 4u) & (I2S_RING_BYTES - 1u);
    uint8_t *start = (uint8_t *)inst->ring + offset;
    // Keep the unwrap anchor exactly in step with the address programmed
    // below so the first consumed read after (re)arm sees a zero delta.
    inst->last_read_addr = (uint32_t)(uintptr_t)start;
    inst->last_read_time_us = time_us_32();

    dma_channel_config c = dma_channel_get_default_config(inst->dma_channel);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_ring(&c, false, __builtin_ctz(I2S_RING_BYTES));
    channel_config_set_dreq(&c, pio_get_dreq(inst->pio, inst->pio_sm, true));
    channel_config_set_high_priority(&c, true);

#if PICO_RP2350
    dma_channel_set_config(inst->dma_channel, &c, false);
    dma_channel_set_write_addr(inst->dma_channel, &inst->pio->txf[inst->pio_sm], false);
    dma_channel_set_read_addr(inst->dma_channel, start, false);
    dma_channel_set_trans_count(inst->dma_channel,
                                dma_encode_endless_transfer_count(), true);
#else
    dma_channel_config r = dma_channel_get_default_config(inst->dma_reload_channel);
    channel_config_set_transfer_data_size(&r, DMA_SIZE_32);
    channel_config_set_read_increment(&r, false);
    channel_config_set_write_increment(&r, false);
    dma_channel_configure(inst->dma_reload_channel, &r,
                          &dma_hw->ch[inst->dma_channel].al1_transfer_count_trig,
                          &i2s_ring_words_const, 1, false);

    channel_config_set_chain_to(&c, inst->dma_reload_channel);
    dma_channel_set_config(inst->dma_channel, &c, false);
    dma_channel_set_write_addr(inst->dma_channel, &inst->pio->txf[inst->pio_sm], false);
    dma_channel_set_read_addr(inst->dma_channel, start, false);
    dma_channel_set_trans_count(inst->dma_channel, I2S_RING_WORDS, true);
#endif
    restore_interrupts(save);
}

I2S_TIME_CRITICAL
static void i2s_ring_dma_stop(audio_i2s_instance_t *inst) {
#if !PICO_RP2350
    // Break the chain loop before aborting so the reload cannot re-arm the
    // data channel mid-abort.
    hw_write_masked(&dma_hw->ch[inst->dma_channel].al1_ctrl,
                    (uint32_t)inst->dma_channel << DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB,
                    DMA_CH0_CTRL_TRIG_CHAIN_TO_BITS);
    dma_hw->abort = (1u << inst->dma_channel) | (1u << inst->dma_reload_channel);
    while ((dma_hw->ch[inst->dma_channel].ctrl_trig & DMA_CH0_CTRL_TRIG_BUSY_BITS) ||
           (dma_hw->ch[inst->dma_reload_channel].ctrl_trig & DMA_CH0_CTRL_TRIG_BUSY_BITS))
        tight_loop_contents();
#else
    dma_channel_abort(inst->dma_channel);
    // Leave ENDLESS mode (mirrors adat_input_stop).
    dma_channel_hw_addr(inst->dma_channel)->transfer_count = 0;
#endif
}

// ---------------------------------------------------------------------------
// PIO block index helper
// ---------------------------------------------------------------------------

static PIO i2s_pio_block_from_index(uint8_t idx) {
    switch (idx) {
        case 0: return pio0;
        case 1: return pio1;
#if NUM_PIOS > 2
        case 2: return pio2;
#endif
        default: panic("Invalid PIO index %d", idx);
    }
}

// ---------------------------------------------------------------------------
// Clock divider calculation
// ---------------------------------------------------------------------------

// I2S timing:
//   Each audio bit takes 2 PIO clocks (out + jmp instruction pair).
//   32 bits/channel × 2 channels = 64 bits/frame × 2 clocks/bit = 128 PIO
//   clocks per stereo sample.
//
//   PIO_clk = sample_freq × 128
//
//   divider (24.8 fixed-point) = sys_clk × 256 / PIO_clk
//                               = sys_clk × 256 / (sample_freq × 128)
//                               = sys_clk × 2 / sample_freq
//
//   At 307.2 MHz / 48 kHz: divider = 12800 → integer 50, fractional 0
//   (zero PIO clock jitter)

// Patch the 5-bit GPIO index field of a `wait gpio` instruction.
static inline uint16_t i2s_patch_wait_gpio(uint16_t instr, uint8_t pin) {
    return (uint16_t)((instr & ~0x1Fu) | (pin & 0x1Fu));
}

// Remove the external-clock slave program from a PIO block if loaded.  Also
// called from the master/dataout setup paths: the extclk program (17) plus
// clkout (8) and dataout (8) overflow the 32-slot block, so the two clocking
// modes evict each other's programs.  Safe because clocking mode is global:
// a mode rebuild tears down every I2S SM before any setup path runs.
static void i2s_extclk_evict_program(PIO pio) {
    uint idx = pio_get_index(pio);
    if (i2s_extclk_pio_program_offset[idx] < 0) return;
    for (uint i = 0; i < i2s_instance_count; i++) {
        assert(!(i2s_instances[i]->external_clock &&
                 i2s_instances[i]->pio == pio && i2s_instances[i]->enabled));
    }
    pio_remove_program(pio, &i2s_extclk_prog,
                       (uint)i2s_extclk_pio_program_offset[idx]);
    pio_interrupt_clear(pio, AUDIO_I2S_EXTCLK_SLIP_IRQ);   // no stale slip across modes
    i2s_extclk_pio_program_offset[idx] = -1;
    i2s_extclk_patched_bck[idx] = 0xFF;
}

// Release every I2S program on a block with no I2S instance left, so the
// S/PDIF library can load its 16-slot PIO encoder there; the next I2S setup
// reloads lazily. Called only from teardown once the registry is updated.
static void i2s_release_block_programs(PIO pio) {
    uint idx = pio_get_index(pio);
    i2s_extclk_evict_program(pio);
    if (i2s_pio_program_offset[idx] >= 0) {
        pio_remove_program(pio, &audio_i2s_clkout_program,
                           (uint)i2s_pio_program_offset[idx]);
        i2s_pio_program_offset[idx] = -1;
    }
    if (i2s_slave_pio_program_offset[idx] >= 0) {
        pio_remove_program(pio, &audio_i2s_dataout_program,
                           (uint)i2s_slave_pio_program_offset[idx]);
        i2s_slave_pio_program_offset[idx] = -1;
    }
}

// (Re)load the external-clock slave program on a PIO block with the current
// BCK/LRCLK GPIOs patched into its wait instructions.  Reloads (remove + add)
// only when the patched pin differs; no extclk SM on the block may be enabled
// during a reload (every enable path re-jumps SMs to the entry point, so a
// relocated offset cannot strand a disabled SM's PC).
//
// Patching per audio_i2s_dataout_extclk.pio: the program is authored with
// placeholder GPIO indices (0 = BCK, 1 = LRCLK); every WAIT-source-GPIO
// instruction gets its 5-bit index rewritten to the runtime pin.
static uint i2s_extclk_load_program(PIO pio, uint8_t bck_pin) {
    uint idx = pio_get_index(pio);
    if (i2s_extclk_pio_program_offset[idx] >= 0) {
        if (i2s_extclk_patched_bck[idx] == bck_pin)
            return (uint)i2s_extclk_pio_program_offset[idx];
        // Load-bearing invariant: reload only with every extclk SM disabled.
        i2s_extclk_evict_program(pio);
    }

    // Make room: evict the master-clocking programs (see i2s_extclk_evict_program).
    if (i2s_pio_program_offset[idx] >= 0) {
        pio_remove_program(pio, &audio_i2s_clkout_program,
                           (uint)i2s_pio_program_offset[idx]);
        i2s_pio_program_offset[idx] = -1;
    }
    if (i2s_slave_pio_program_offset[idx] >= 0) {
        pio_remove_program(pio, &audio_i2s_dataout_program,
                           (uint)i2s_slave_pio_program_offset[idx]);
        i2s_slave_pio_program_offset[idx] = -1;
    }

    memcpy(i2s_extclk_prog_ram, audio_i2s_dataout_extclk_program_instructions,
           sizeof(i2s_extclk_prog_ram));
    for (uint i = 0; i < I2S_EXTCLK_PROG_LEN; i++) {
        uint16_t instr = i2s_extclk_prog_ram[i];
        if ((instr >> 13) != 0x1u) continue;         // not a WAIT
        if (((instr >> 5) & 0x3u) != 0u) continue;   // WAIT source not GPIO
        uint8_t pin = (instr & 0x1Fu) ? (uint8_t)(bck_pin + 1) : bck_pin;
        i2s_extclk_prog_ram[i] = i2s_patch_wait_gpio(instr, pin);
    }
    i2s_extclk_patched_bck[idx] = bck_pin;
    // Jmp targets are relocated by the SDK; the patch above touches only WAITs.
    int off = pio_add_program_at_offset(pio, &i2s_extclk_prog, I2S_EXTCLK_OFFSET);
    if (off < 0) panic("I2S extclk program does not fit in PIO%u", idx);
    i2s_extclk_pio_program_offset[idx] = off;
    return (uint)off;
}

// Compute the I2S clock divider in 24.8 fixed-point for a given sample rate.
static uint32_t i2s_compute_divider(uint32_t sample_freq) {
    // Exactly 2x the shared base, never an independently rounded sys*2/Fs
    // (audio_clock_div.h): a ratio error between output types is a rate
    // offset no common sys_clk trim can correct.
    uint32_t divider = audio_base_divider_16_8(sample_freq) * 2u;
    assert(divider < 0x1000000);
    return divider;
}

// Update clock divider for a single instance AND all other I2S instances on
// the same PIO block.  All I2S SMs must run at the same rate because they
// share BCK/LRCLK timing from the master.  External-clock slave SMs are
// wait-driven at divider 1.0; their dividers are never touched, but freq
// is still tracked for bookkeeping.
static void i2s_update_pio_frequency(audio_i2s_instance_t *inst, uint32_t sample_freq) {
    uint32_t divider = i2s_compute_divider(sample_freq);

    printf("I2S clock divider 0x%x/256 (%u.%u) for %d Hz (all %d instances)\n",
           (uint)divider, (uint)(divider >> 8), (uint)(divider & 0xff),
           (int)sample_freq, i2s_instance_count);

    // Apply to ALL registered I2S instances on the same PIO block
    for (uint i = 0; i < i2s_instance_count; i++) {
        audio_i2s_instance_t *other = i2s_instances[i];
        if (other && other->pio == inst->pio) {
            if (!other->external_clock) {
                pio_sm_set_clkdiv_int_frac(other->pio, other->pio_sm,
                                            divider >> 8u, divider & 0xffu);
            }
            other->freq = sample_freq;
        }
    }
}

// ---------------------------------------------------------------------------
// I2S sample encoding: left-justify 24-bit audio into 32-bit I2S frames
//
// Writer input: interleaved int32_t L/R pairs, 24-bit audio in bits [23:0]
// Ring words:   interleaved int32_t L/R pairs, 24-bit audio in bits [31:8]
//
// The PIO shifts MSB-first, so audio must be in the upper 24 bits.
// The lower 8 bits carry an anti-zero-detect-mute marker so DACs configured
// for 32-bit input never see an all-zero word — defeats auto-mute clicks
// without perturbing the 24-bit audio at [31:8].  See I2S_PAD_PATTERN.
//
// This is dramatically simpler than SPDIF BMC encoding — just a left-shift.
// ---------------------------------------------------------------------------

// Anti-zero-detect-mute padding written into the bottom 8 bits of every I2S
// frame.  The audio data at [31:8] is bit-perfect 24-bit; this byte sits in
// the I2S "padding" region that 24-bit DACs ignore and 32-bit DACs evaluate
// for zero-detect.  Constant 0x01 keeps every wire word non-zero with the
// minimum possible disturbance — a single LSB at bit 0 of the 32-bit frame.
// 24-bit-configured DACs are not helped by this trick (they can't see [7:0]);
// for them the muted-output click problem must be addressed elsewhere.
// (I2S_PAD_PATTERN itself is defined with the ring geometry near the top.)

// ---------------------------------------------------------------------------
// audio_i2s_setup
// ---------------------------------------------------------------------------

void audio_i2s_setup(audio_i2s_instance_t *inst, uint32_t sample_freq,
                     const audio_i2s_config_t *config) {
    assert(i2s_instance_count < PICO_AUDIO_I2S_MAX_INSTANCES);

    // Store hardware config into instance
    inst->pio = i2s_pio_block_from_index(config->pio);
    inst->pio_sm = config->pio_sm;
    inst->dma_channel = config->dma_channel;
    inst->data_pin = config->data_pin;
    inst->clock_pin_base = config->clock_pin_base;
    inst->external_clock = config->external_clock;
    inst->clock_master = config->external_clock ? false : config->clock_master;
    inst->dma_reload_channel = config->dma_reload_channel;
    inst->freq = 0;
    inst->enabled = false;
    // Stable slot identity for stats and the shared slot ring.
    inst->instance_index = config->dma_channel;
    assert(config->ring_base != NULL);
    assert(((uintptr_t)config->ring_base & (I2S_RING_BYTES - 1u)) == 0);
    inst->ring = (int32_t *)config->ring_base;
    inst->underrun_frames = 0;
    inst->drop_frames = 0;
    audio_i2s_ring_reset(inst);

    // GPIO init for data pin (always)
    pio_gpio_init(inst->pio, config->data_pin);

    // Claim SM
    pio_sm_claim(inst->pio, inst->pio_sm);

    if (inst->external_clock) {
        // ---- EXTERNAL-CLOCK SLAVE: waits on BCK/LRCLK driven by an
        // external master; both clock pads are inputs, nothing on-chip
        // drives them ----

        // Make the clock pads readable: SIO function clears the RP2350 pad
        // isolation latch, direction stays input.  Idempotent with the I2S
        // clock-slave input path, which shares the same pads.
        gpio_init(config->clock_pin_base);
        gpio_set_input_enabled(config->clock_pin_base, true);
        gpio_init(config->clock_pin_base + 1);
        gpio_set_input_enabled(config->clock_pin_base + 1, true);

        uint offset = i2s_extclk_load_program(inst->pio, config->clock_pin_base);
        audio_i2s_dataout_extclk_program_init(inst->pio, inst->pio_sm, offset,
                                              config->data_pin, config->clock_pin_base);

        printf("I2S setup: SM%d as EXT-CLK SLAVE (data GPIO %d, BCK GPIO %d)\n",
               inst->pio_sm, inst->data_pin, inst->clock_pin_base);
    } else if (config->clock_master) {
        // ---- MASTER: drives BCK/LRCLK via side-set ----

        // GPIO init for clock pins (master only)
        pio_gpio_init(inst->pio, config->clock_pin_base);
        pio_gpio_init(inst->pio, config->clock_pin_base + 1);

        // Load master PIO program once per PIO block (evicting the extclk
        // program first if a slave-mode session left it loaded: the two
        // clocking modes cannot share the block's instruction memory)
        if (i2s_pio_program_offset[config->pio] < 0) {
            i2s_extclk_evict_program(inst->pio);
            int off = pio_add_program_at_offset(inst->pio, &audio_i2s_clkout_program,
                                                I2S_CLKOUT_OFFSET);
            if (off < 0) panic("I2S clkout program does not fit in PIO%u", config->pio);
            i2s_pio_program_offset[config->pio] = off;
        }
        uint offset = (uint)i2s_pio_program_offset[config->pio];

        // Initialize with master program (side-set drives BCK/LRCLK)
        audio_i2s_clkout_program_init(inst->pio, inst->pio_sm, offset,
                                   config->data_pin, config->clock_pin_base);

        // Track this instance as the clock master
        i2s_clock_master_index = (int8_t)i2s_instance_count;  // Will be registered below

        printf("I2S setup: SM%d as MASTER (data GPIO %d, BCK GPIO %d)\n",
               inst->pio_sm, inst->data_pin, inst->clock_pin_base);
    } else {
        // ---- SLAVE: data-only, no clock output ----

        // Do NOT init BCK/LRCLK pins — master owns them

        // Load slave PIO program once per PIO block (evicting the extclk
        // program first if a slave-mode session left it loaded)
        if (i2s_slave_pio_program_offset[config->pio] < 0) {
            i2s_extclk_evict_program(inst->pio);
            int off = pio_add_program_at_offset(inst->pio, &audio_i2s_dataout_program,
                                                I2S_DATAOUT_OFFSET);
            if (off < 0) panic("I2S dataout program does not fit in PIO%u", config->pio);
            i2s_slave_pio_program_offset[config->pio] = off;
        }
        uint offset = (uint)i2s_slave_pio_program_offset[config->pio];

        // Initialize with slave program (no side-set, data pin only)
        audio_i2s_dataout_program_init(inst->pio, inst->pio_sm, offset,
                                         config->data_pin);

        printf("I2S setup: SM%d as SLAVE (data GPIO %d)\n",
               inst->pio_sm, inst->data_pin);
    }

    __mem_fence_release();

    // Claim DMA; configuration happens at each arm.
    dma_channel_claim(inst->dma_channel);
#if !PICO_RP2350
    dma_channel_claim(inst->dma_reload_channel);
#endif

    // Register instance.
    uint32_t save = save_and_disable_interrupts();
    i2s_instances[i2s_instance_count++] = inst;
    restore_interrupts(save);

    // After registration: the update retunes every I2S SM on this block.
    i2s_update_pio_frequency(inst, sample_freq);
}

// ---------------------------------------------------------------------------
// audio_i2s_set_enabled
// ---------------------------------------------------------------------------

void audio_i2s_set_enabled(audio_i2s_instance_t *inst, bool enabled) {
    if (enabled != inst->enabled) {
        if (enabled) {
            // Extclk slots start only through the primed synchronized start;
            // a lone enable would skip the frame-0 priming and misalign the slot.
            if (inst->external_clock)
                panic("I2S extclk slot enabled outside enable_sync_prepare");
            i2s_ring_dma_arm(inst);
            pio_sm_set_enabled(inst->pio, inst->pio_sm, true);
        } else {
            pio_sm_set_enabled(inst->pio, inst->pio_sm, false);
            i2s_ring_dma_stop(inst);
        }
        inst->enabled = enabled;
    }
}

// ---------------------------------------------------------------------------
// audio_i2s_change_data_pin
// ---------------------------------------------------------------------------

// Release a pin to high-Z, but only while it is still muxed to `pio`: a pin
// another subsystem claimed (SIO, GPCK, another PIO) is no longer ours.
static void i2s_release_pin(PIO pio, uint pin) {
    if (gpio_get_function(pin) != (gpio_function_t)pio_get_funcsel(pio)) return;
    gpio_set_function(pin, GPIO_FUNC_NULL);
    gpio_set_dir(pin, GPIO_IN);
}

void audio_i2s_change_data_pin(audio_i2s_instance_t *inst, uint new_pin) {
    assert(!inst->enabled);

    i2s_release_pin(inst->pio, inst->data_pin);

    audio_i2s_attach_data_pin(inst, new_pin);
}

// ---------------------------------------------------------------------------
// audio_i2s_attach_data_pin
// ---------------------------------------------------------------------------

void audio_i2s_attach_data_pin(audio_i2s_instance_t *inst, uint new_pin) {
    assert(!inst->enabled);

    i2s_ring_dma_stop(inst);

    // Claim new data pin for PIO
    pio_gpio_init(inst->pio, new_pin);

    // Reinitialize SM with new data pin using the correct program for role
    uint pio_idx = pio_get_index(inst->pio);
    if (inst->external_clock) {
        assert(i2s_extclk_pio_program_offset[pio_idx] >= 0);
        audio_i2s_dataout_extclk_program_init(inst->pio, inst->pio_sm,
                (uint)i2s_extclk_pio_program_offset[pio_idx], new_pin,
                inst->clock_pin_base);
    } else if (inst->clock_master) {
        assert(i2s_pio_program_offset[pio_idx] >= 0);
        uint offset = (uint)i2s_pio_program_offset[pio_idx];
        audio_i2s_clkout_program_init(inst->pio, inst->pio_sm, offset,
                                   new_pin, inst->clock_pin_base);
    } else {
        assert(i2s_slave_pio_program_offset[pio_idx] >= 0);
        uint offset = (uint)i2s_slave_pio_program_offset[pio_idx];
        audio_i2s_dataout_program_init(inst->pio, inst->pio_sm, offset, new_pin);
    }

    // Restore clock divider (pio_sm_init resets it to default)
    if (inst->freq != 0) {
        i2s_update_pio_frequency(inst, inst->freq);
    }

    // pio_sm_init() reset this SM's clock divider phase accumulator.
    // Restart ALL I2S SM dividers on this PIO block so they stay phase-aligned.
    // Without this, the re-inited SM's divider is at phase 0 while others are
    // at arbitrary phases — causing permanent bit-level misalignment.
    {
        uint32_t sm_mask = 0;
        for (uint i = 0; i < i2s_instance_count; i++) {
            if (i2s_instances[i]->pio == inst->pio)
                sm_mask |= (1u << i2s_instances[i]->pio_sm);
        }
        if (sm_mask)
            pio_clkdiv_restart_sm_mask(inst->pio, sm_mask);
    }

    inst->data_pin = new_pin;
}

// Prime a stopped, freshly restarted extclk SM whose DMA is armed: consume
// frame 0 and leave one OSR bit, or the slot lands a sample off its peers.
// Valid only right after pio_sm_restart; see current_architecture.md
// "Extclk start priming" under "Framing-slip watchdog".
static void i2s_extclk_prime(audio_i2s_instance_t *inst) {
    PIO pio = inst->pio;
    uint sm = inst->pio_sm;
    // The armed DMA fills the FIFO in well under a microsecond; a PULL exec'd
    // on an empty FIFO would stall latched in the stopped SM.
    const volatile uint32_t *dma_read = &dma_channel_hw_addr(inst->dma_channel)->read_addr;
    for (uint spin = 0; !pio_sm_is_tx_fifo_full(pio, sm); spin++)
        if (spin > 100000u) panic("I2S extclk prime: TX FIFO not filling");
    uint32_t before = *dma_read;
    pio_sm_exec(pio, sm, pio_encode_pull(false, true));
    pio_sm_exec(pio, sm, pio_encode_out(pio_null, 32));
    pio_sm_exec(pio, sm, pio_encode_pull(false, true));
    pio_sm_exec(pio, sm, pio_encode_out(pio_null, 31));
    // Refilled FIFO = exactly the words the SM took. Any count but two means
    // the SM_RESTART "OSR empty" assumption is wrong and channels would swap.
    for (uint spin = 0; !pio_sm_is_tx_fifo_full(pio, sm); spin++)
        if (spin > 100000u) panic("I2S extclk prime: TX FIFO not refilling");
    uint32_t taken = ((*dma_read - before) & (I2S_RING_BYTES - 1u)) / 4u;
    if (taken != 2u) panic("I2S extclk prime: SM took %u words", (uint)taken);
}

// ---------------------------------------------------------------------------
// audio_i2s_enable_sync — synchronized start for multiple instances
// ---------------------------------------------------------------------------

// Prepare-only half of the synchronized start: SM rewind, ring DMA
// priming and enabled-flag bookkeeping, WITHOUT starting the SMs.  Returns
// the SM mask for the (single, shared) PIO block; the caller performs the
// pio_enable_sm_mask_in_sync.  Lets a caller prime BOTH output types first
// and then start every slot in one mask write (the I2S clock-slave path
// gates that write on an external LRCLK edge).
uint32_t audio_i2s_enable_sync_prepare(audio_i2s_instance_t *instances[], uint count) {
    assert(count > 0 && count <= PICO_AUDIO_I2S_MAX_INSTANCES);

    // Rewind each SM to a known program entry state before synchronous start.
    // pio_enable_sm_mask_in_sync() aligns divider phase, but does not reset
    // instruction position or shift counters. Without this reset, previously
    // running SMs can resume at different bit positions and produce data/clock
    // misalignment (audible as white-noise-like corruption).
    for (uint i = 0; i < count; i++) {
        audio_i2s_instance_t *inst = instances[i];
        uint pio_idx = pio_get_index(inst->pio);
        uint entry_pc;

        if (inst->external_clock) {
            assert(i2s_extclk_pio_program_offset[pio_idx] >= 0);
            entry_pc = (uint)i2s_extclk_pio_program_offset[pio_idx] +
                       audio_i2s_dataout_extclk_offset_entry_point;
        } else if (inst->clock_master) {
            assert(i2s_pio_program_offset[pio_idx] >= 0);
            entry_pc = (uint)i2s_pio_program_offset[pio_idx] + audio_i2s_clkout_offset_entry_point;
        } else {
            assert(i2s_slave_pio_program_offset[pio_idx] >= 0);
            entry_pc = (uint)i2s_slave_pio_program_offset[pio_idx] + audio_i2s_dataout_offset_entry_point;
        }

        // A parked extclk SM (framing slip) must not run on from the jump.
        if (inst->external_clock)
            pio_sm_set_enabled(inst->pio, inst->pio_sm, false);
        pio_sm_clear_fifos(inst->pio, inst->pio_sm);
        pio_sm_restart(inst->pio, inst->pio_sm);
        pio_sm_exec(inst->pio, inst->pio_sm, pio_encode_jmp(entry_pc));

        // Cleared with the SM stopped: this restart IS the slip handling, and
        // a stale flag would re-trigger the slip watchdog after re-lock.
        if (inst->external_clock)
            pio_interrupt_clear(inst->pio, AUDIO_I2S_EXTCLK_SLIP_IRQ);
    }

    // Arm free-running DMA for all instances (pre-fills each PIO FIFO,
    // then stalls on DREQ until the synchronized SM start).
    for (uint i = 0; i < count; i++) {
        i2s_ring_dma_arm(instances[i]);
        if (instances[i]->external_clock) i2s_extclk_prime(instances[i]);
    }

    // All instances share one PIO block (asserted); build its SM mask
    uint32_t sm_mask = 0;
    for (uint i = 0; i < count; i++) {
        assert(instances[i]->pio == instances[0]->pio);
        sm_mask |= (1u << instances[i]->pio_sm);
    }

    for (uint i = 0; i < count; i++) {
        instances[i]->enabled = true;
        instances[i]->slip_stopped = false;
    }
    return sm_mask;
}

void audio_i2s_enable_sync(audio_i2s_instance_t *instances[], uint count) {
    uint32_t sm_mask = audio_i2s_enable_sync_prepare(instances, count);

    // Disable interrupts briefly and start all SMs synchronously
    uint32_t save = save_and_disable_interrupts();
    pio_enable_sm_mask_in_sync(instances[0]->pio, sm_mask);
    restore_interrupts(save);
}

// Starvation counters are FRAMES of silence exposed to the wire (ring
// underrun accounting, always on).
void audio_i2s_reset_dma_starvations(void) {
    for (uint i = 0; i < i2s_instance_count; i++) {
        i2s_instances[i]->underrun_frames = 0;
        i2s_instances[i]->drop_frames = 0;
    }
}

uint32_t audio_i2s_get_dma_starvations(void) {
    uint32_t total = 0;
    for (uint i = 0; i < i2s_instance_count; i++) {
        total += i2s_instances[i]->underrun_frames;
    }
    return total;
}

uint32_t audio_i2s_get_dma_starvations_instance(uint index) {
    for (uint i = 0; i < i2s_instance_count; i++) {
        if (i2s_instances[i]->instance_index == index) {
            return i2s_instances[i]->underrun_frames;
        }
    }
    return 0;
}

// ---------------------------------------------------------------------------
// audio_i2s_teardown — full cleanup for output type switching
// ---------------------------------------------------------------------------

void audio_i2s_teardown(audio_i2s_instance_t *inst) {
    // Disable if still running
    if (inst->enabled) {
        audio_i2s_set_enabled(inst, false);
    } else {
        i2s_ring_dma_stop(inst);
    }

    // Setup reassigns ring from config; NULL marks the slot as not set up.
    inst->ring = NULL;

    // Release data pin
    i2s_release_pin(inst->pio, inst->data_pin);

    // Unclaim DMA channel(s) and PIO SM
    dma_channel_unclaim(inst->dma_channel);
#if !PICO_RP2350
    dma_channel_unclaim(inst->dma_reload_channel);
#endif
    pio_sm_unclaim(inst->pio, inst->pio_sm);

    // Remove from the instance registry atomically against interrupt-context readers.
    bool was_master = inst->clock_master;
    uint32_t save = save_and_disable_interrupts();
    for (uint i = 0; i < i2s_instance_count; i++) {
        if (i2s_instances[i] == inst) {
            for (uint j = i; j < i2s_instance_count - 1; j++) {
                i2s_instances[j] = i2s_instances[j + 1];
            }
            i2s_instance_count--;
            break;
        }
    }

    // Master election bookkeeping
    if (was_master) {
        i2s_clock_master_index = -1;

        if (i2s_instance_count == 0) {
            // Last I2S instance removed — release BCK/LRCLK to high-Z
            i2s_release_pin(inst->pio, inst->clock_pin_base);
            i2s_release_pin(inst->pio, inst->clock_pin_base + 1);
        }
        // If other instances remain, do NOT release BCK/LRCLK — the pins
        // hold their last driven level (no high-Z glitch). The caller is
        // responsible for promoting a slave to master and restarting in sync.
    }
    restore_interrupts(save);

    bool block_idle = true;
    for (uint i = 0; i < i2s_instance_count; i++) {
        if (i2s_instances[i]->pio == inst->pio) { block_idle = false; break; }
    }
    if (block_idle) i2s_release_block_programs(inst->pio);

    printf("I2S teardown: SM%d %s, data GPIO %d (instances remaining: %d)\n",
           inst->pio_sm, was_master ? "(was master)" : "(slave)",
           inst->data_pin, i2s_instance_count);
}

// ---------------------------------------------------------------------------
// Atomic frequency update for all I2S instances (called on sample rate change)
// ---------------------------------------------------------------------------

void audio_i2s_update_all_frequencies(uint32_t sample_freq) {
    if (i2s_instance_count == 0) return;

    uint32_t divider = i2s_compute_divider(sample_freq);

    // Update divider on ALL instances and build masks for restart.
    // all_sm_mask covers every registered SM for clkdiv phase reset.
    uint32_t all_sm_mask = 0;
    audio_i2s_instance_t *active[PICO_AUDIO_I2S_MAX_INSTANCES];
    uint active_count = 0;
    PIO pio = NULL;

    for (uint i = 0; i < i2s_instance_count; i++) {
        audio_i2s_instance_t *inst = i2s_instances[i];

        // Quiesce currently enabled instances before sync re-enable
        // (set_enabled(false) stops the SM and the free-running DMA).
        if (inst->enabled) {
            audio_i2s_set_enabled(inst, false);
            active[active_count++] = inst;
        }

        if (!inst->external_clock) {
            pio_sm_set_clkdiv_int_frac(inst->pio, inst->pio_sm,
                                        divider >> 8u, divider & 0xffu);
        }
        inst->freq = sample_freq;
        all_sm_mask |= (1u << inst->pio_sm);
        pio = inst->pio;
    }

    // Reset clkdiv phase for ALL SMs (including disabled ones) so they're
    // phase-aligned when later re-enabled. Without this, a disabled SM's
    // divider accumulator drifts and it starts misaligned.
    if (pio && all_sm_mask) {
        pio_clkdiv_restart_sm_mask(pio, all_sm_mask);
    }

    // Restart previously enabled SMs in sync
    if (active_count > 0 && pio) {
        audio_i2s_enable_sync(active, active_count);
    }

    printf("I2S rate change: all %d instances updated to %d Hz\n",
           i2s_instance_count, (int)sample_freq);
}

// ---------------------------------------------------------------------------
// Master election query
// ---------------------------------------------------------------------------

int8_t audio_i2s_get_clock_master_index(void) {
    return i2s_clock_master_index;
}

// ---------------------------------------------------------------------------
// External-clock framing-slip flag
// ---------------------------------------------------------------------------

// Disable every extclk slot exactly as set_enabled(false) would (SM, DMA,
// enabled flag), then clear the flag: a parked SM re-raises it every cycle.
// Disabled slots leave admission/fade/underrun accounting; only the
// synchronized start (enable_sync_prepare) brings them back.
void __time_critical_func(audio_i2s_extclk_stop)(void) {
    uint32_t save = save_and_disable_interrupts();
    for (uint i = 0; i < i2s_instance_count; i++) {
        audio_i2s_instance_t *inst = i2s_instances[i];
        if (!inst->external_clock || !inst->enabled) continue;
        pio_sm_set_enabled(inst->pio, inst->pio_sm, false);
        i2s_ring_dma_stop(inst);
        inst->enabled = false;
        inst->slip_stopped = true;
    }
    for (uint8_t idx = 0; idx < 3; idx++) {
        if (i2s_extclk_pio_program_offset[idx] >= 0)
            pio_interrupt_clear(i2s_pio_block_from_index(idx), AUDIO_I2S_EXTCLK_SLIP_IRQ);
    }
    restore_interrupts(save);
}

// Read-and-clear; only extclk SMs raise PIO irqs on this block. Stops them
// first (audio_i2s_extclk_stop) so one slip reads once until the restart.
bool __time_critical_func(audio_i2s_extclk_framing_slipped)(void) {
    bool slipped = false;
    for (uint8_t idx = 0; idx < 3; idx++) {
        if (i2s_extclk_pio_program_offset[idx] < 0) continue;
        if (pio_interrupt_get(i2s_pio_block_from_index(idx), AUDIO_I2S_EXTCLK_SLIP_IRQ))
            slipped = true;
    }
    if (slipped) audio_i2s_extclk_stop();
    return slipped;
}

// ---------------------------------------------------------------------------
// MCK generator functions
// ---------------------------------------------------------------------------
//
// Lifecycle:
//
//   audio_i2s_mck_setup(pin)
//     ↓ (records pin; no hardware effect — boot is free of MCK power-on chirp)
//   audio_i2s_mck_update_frequency(Fs, mult)
//     ↓ (computes 24.8 divider; reloads it if running)
//   audio_i2s_mck_set_enabled(true)
//     ↓ (configures CLK_GPOUTn divider + AUXSRC; routes pad mux)
//   ...running...
//   audio_i2s_mck_set_enabled(false)
//     ↓ (disconnects pad mux; pin floats; generator left running internally)
//
// Glitchless rate change:
//   audio_i2s_mck_update_frequency() is idempotent and safe to call while
//   running.  clock_gpio_init_int_frac8() reloads the DIV register and
//   re-asserts the ENABLE bit without dropping the pin between cycles.
//
// Reference table at sys_clk = 307.2 MHz:
//
//   Fs      Mult    MCK target      Divider 24.8                  Type
//   48k     128×    6.144  MHz      sys_clk × 256 / (48k × 128)   = 50.0    integer
//   48k     256×    12.288 MHz      sys_clk × 256 / (48k × 256)   = 25.0    integer
//   96k     128×    12.288 MHz      sys_clk × 256 / (96k × 128)   = 25.0    integer
//   96k     256×    24.576 MHz      sys_clk × 256 / (96k × 256)   = 12.5    fractional
//
// Only 96 kHz × 256× remains fractional.  Earlier PIO-based revisions had
// fractional dividers at every 256× combination and at 96 kHz × 128× (the
// PIO toggle program's pio_clk = 2 × MCK halved divider precision).

void audio_i2s_mck_setup(uint pin) {
    // "Claim a pin, don't drive it."  Actual GPOUTn block configuration is
    // deferred to the first set_enabled(true) call so we don't burn a clock
    // generator at boot when the user hasn't asked for MCK.  This matches
    // the pre-GPOUT lifecycle: callers expect setup() to be safe and silent.
    mck_pin_current = (uint8_t)pin;
    mck_running = false;
    mck_div_24_8 = 0u;
    printf("MCK setup: GPIO %u (CLK_GPOUTn-driven; not yet running)\n", pin);
}

void audio_i2s_mck_set_enabled(bool enabled) {
    // setup() has the contract of seeding mck_pin_current.  If a caller
    // enables before setup() they get a no-op (matches the old "mck_pio
    // == NULL" guard semantics).
    if (mck_pin_current == 0xFFu) return;

    if (enabled) {
        if (mck_running) return;  // already on — no-op (idempotent)
        if (mck_div_24_8 == 0u) {
            // update_frequency() was never called.  Refusing here is the
            // safe option: enabling with an undefined divider would let
            // CLK_GPOUTn use whatever DIV register value it last had,
            // which on a fresh boot can be 0 → undefined hardware behaviour.
            printf("MCK enable: no divider configured; refusing\n");
            return;
        }
        // clock_gpio_init_int_frac8() routes the pad mux to the CLK_GPOUTn
        // block selected by GPIO_TO_GPOUT_CLOCK_HANDLE(pin), loads the 24.8
        // divider, sets AUXSRC = clk_sys, and asserts ENABLE.  All four
        // GPOUTn blocks share the same AUXSRC encoding for clk_sys, so we
        // can use the GPOUT0 macro symbol regardless of which block the
        // pin actually maps to.  Calling this again with a new divider is
        // glitchless and drops no pin transitions.
        clock_gpio_init_int_frac8(mck_pin_current,
                                  CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_VALUE_CLK_SYS,
                                  mck_div_24_8 >> 8u,
                                  (uint8_t)(mck_div_24_8 & 0xFFu));
        mck_running = true;
        printf("MCK enabled on GPIO %u\n", (uint)mck_pin_current);
    } else {
        if (!mck_running) return;  // already off — no-op
        // The Pico SDK exposes no public API to stop a CLK_GPOUTn generator,
        // only to disconnect the pad mux.  That's sufficient for the user-
        // visible "MCK off" semantics: the pin floats (we drive GPIO_IN to
        // make that explicit), no clock leaves the chip.  The generator
        // continues running internally — quiescent draw is a few µA, well
        // below the noise floor of the rest of the design.
        // Only while the pad is still ours (another subsystem may own it now).
        if (gpio_get_function(mck_pin_current) == GPIO_FUNC_GPCK) {
            gpio_set_function(mck_pin_current, GPIO_FUNC_NULL);
            gpio_set_dir(mck_pin_current, GPIO_IN);
        }
        mck_running = false;
        printf("MCK disabled on GPIO %u\n", (uint)mck_pin_current);
    }
}

void audio_i2s_mck_update_frequency(uint32_t sample_freq, uint32_t multiplier) {
    if (mck_pin_current == 0xFFu) return;

    // Defensive fallback for unexpected wire/flash values.  The vendor
    // command layer already restricts the wire encoding to {0, 1} ↔
    // {128, 256}, but a stale preset or a bulk_params payload from an
    // older firmware could still smuggle in a different number.
    if (multiplier != 128 && multiplier != 256) {
        printf("MCK invalid multiplier %u, forcing 128\n", (uint)multiplier);
        multiplier = 128;
    }

    // CLK_GPOUTn 24.8 divider = sys / (Fs * multiplier), taken from the shared
    // base by exact scaling (audio_clock_div.h); an independently truncated
    // sys*256/(Fs*mult) lands one LSB (~144 ppm at 44.1 kHz) off BCK.
    uint32_t divider = audio_base_divider_16_8(sample_freq) * (256u / multiplier);

    printf("MCK divider 0x%x/256 (%u.%u) for %d Hz × %u = %u Hz (CLK_GPOUTn)\n",
           (uint)divider, (uint)(divider >> 8), (uint)(divider & 0xff),
           (int)sample_freq, (uint)multiplier,
           (uint)(sample_freq * multiplier));

    assert(divider < 0x1000000);
    mck_div_24_8 = divider;

    if (mck_running) {
        // Glitchless reload: re-call clock_gpio_init_int_frac8() with the
        // new divider.  AUXSRC stays clk_sys, ENABLE stays asserted, the
        // pad mux stays connected — only the DIV register changes.
        clock_gpio_init_int_frac8(mck_pin_current,
                                  CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_VALUE_CLK_SYS,
                                  divider >> 8u,
                                  (uint8_t)(divider & 0xFFu));
    }
}

void audio_i2s_mck_change_pin(uint new_pin) {
    if (mck_pin_current == 0xFFu) return;
    // Vendor-layer contract: caller has already verified !mck_running.  The
    // contract exists because rerouting CLK_GPOUTn to a new pin while the
    // generator is live is fiddly (potentially routes both pins for a
    // cycle) and not worth the complexity for a config knob the user only
    // touches at setup.
    assert(!mck_running);

    // Pure book-keeping change — no hardware until next set_enabled(true),
    // which calls clock_gpio_init_int_frac8(new_pin, ...).  That call
    // inspects the pin number and configures the appropriate CLK_GPOUTn
    // block via GPIO_TO_GPOUT_CLOCK_HANDLE().
    mck_pin_current = (uint8_t)new_pin;
    printf("MCK pin changed to GPIO %u (takes effect on next enable)\n", new_pin);
}

uint8_t audio_i2s_mck_get_pin(void) {
    return mck_pin_current;
}

bool audio_i2s_mck_is_enabled(void) {
    return mck_running;
}

void audio_i2s_mck_apply_state(uint pin, bool enabled,
                               uint32_t sample_freq, uint32_t multiplier) {
    // Apply-path sync helper — see header for rationale.  Sequences the
    // three primitives so the library tracks a desired (pin, enabled,
    // Fs, mult) tuple atomically.  No-op until setup() has run.
    if (mck_pin_current == 0xFFu) return;

    // 1. Pin sync.  change_pin contractually requires !mck_running, so
    //    drop the GPOUTn pad mux first if the pin is changing while the
    //    clock is live.  This is the only place where the pin can change
    //    while MCK is running — the vendor command path enforces "disable
    //    first" at the validation layer; the apply path didn't, hence
    //    this helper.
    if ((uint8_t)pin != mck_pin_current) {
        if (mck_running) {
            audio_i2s_mck_set_enabled(false);
        }
        audio_i2s_mck_change_pin(pin);
    }

    if (enabled) {
        // 2. Recompute divider for current Fs/multiplier.  If MCK is
        //    already running, this is a glitchless DIV reload; if off,
        //    just stashes mck_div_24_8 for the upcoming set_enabled.
        audio_i2s_mck_update_frequency(sample_freq, multiplier);
        // 3. Start it if not already.
        if (!mck_running) {
            audio_i2s_mck_set_enabled(true);
        }
    } else {
        // Caller wants MCK off — stop it if running.
        if (mck_running) {
            audio_i2s_mck_set_enabled(false);
        }
    }
}
