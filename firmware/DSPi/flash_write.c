/*
 * flash_write.c: see flash_write.h.
 */
#include "flash_write.h"
#include "audio_pipeline.h"      // output-ring stall bracket, preset_loading, preset_mute_counter
#include "dac_hw_mute.h"
#include "flash_clkdiv.h"
#include "transient_region.h"
#include "usb_audio.h"
#include "usb_feedback_controller.h"
#ifdef DSPI_RADIO
#include "wireless.h"
#endif

#include "hardware/structs/nvic.h"
#include "hardware/sync.h"
#include "pico/audio_pwm_multi.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"

#include <stdio.h>
#include <string.h>

extern volatile uint32_t feedback_10_14;
extern volatile uint32_t nominal_feedback_10_14;
extern usb_feedback_ctrl_t fb_ctrl;

_Static_assert(OLD_DIR_OFFSET % FLASH_LAYOUT_SECTOR == 0 &&
               IMAGE_LIMIT_OFFSET >= PICO_FLASH_SIZE_BYTES / 2,
               "stored regions are whole sectors and leave the image at least half the flash");
_Static_assert(FLASH_STAGE_BYTES % FLASH_LAYOUT_PAGE == 0 &&
               FLASH_STAGE_BYTES <= sizeof(transient_region.bytes),
               "the stage must hold whole program pages inside the region");

// The first address an image may not reach; both linker scripts ASSERT against it.
#define ASM_TEXT_(x)  #x
#define ASM_TEXT(x)   ASM_TEXT_(x)
__asm__(".global dspi_image_limit\n.set dspi_image_limit, 0x10000000 + " ASM_TEXT(IMAGE_LIMIT_OFFSET));

const void *flash_read_ptr(uint32_t offset) { return (const void *)(XIP_BASE + offset); }

// About 10 ms at any rate, never below 512 samples, and longer while a DAC hardware mute hold is
// pending: nothing else keeps preset_loading up until that hold ends on an idle source.
uint32_t flash_mute_hold_samples(void) {
    uint32_t ms = 10u;
    if (!dac_hw_mute_hold_elapsed()) ms += (uint32_t)dac_hw_mute_hold_ms() + PRESET_MUTE_HOLD_MARGIN_MS;
    uint64_t samples = ((uint64_t)audio_state.freq * ms + 999u) / 1000u;
    return samples < 512u ? 512u : (uint32_t)samples;
}

#ifndef DSPI_PLATFORM_LIVE_FLASH
// ---------------------------------------------------------------------------
// Interrupt blackout
// ---------------------------------------------------------------------------

// Masks everything but the output-ring stall alarm, which keeps stamping framed silence while
// flash is unavailable. Everything that alarm reaches must stay in RAM (check_ram_placement.py).
// Write ICER/ISER directly: the SDK helper clears interrupts latched during the window.
// Rationale: current_architecture.md "Selective NVIC blackout".

// The kept alarm is a timer interrupt, always in word 0. RP2350's word 1 is masked whole: its
// UART and I2C handlers run from flash and would fault mid-window.
#if PICO_RP2350
#define FLASH_BLACKOUT_ISER   (nvic_hw->iser[0])
#define FLASH_BLACKOUT_ICER   (nvic_hw->icer[0])
#define FLASH_BLACKOUT_ISER1  (nvic_hw->iser[1])
#define FLASH_BLACKOUT_ICER1  (nvic_hw->icer[1])
#else
#define FLASH_BLACKOUT_ISER  (nvic_hw->iser)
#define FLASH_BLACKOUT_ICER  (nvic_hw->icer)
#endif

static uint32_t flash_blackout_saved_iser = 0;
#if PICO_RP2350
static uint32_t flash_blackout_saved_iser1 = 0;
#endif
static uint32_t flash_blackout_primask = 0;
static bool     flash_blackout_used_primask = false;

// RAM-resident: they bracket calls that quiesce XIP, and keeping them out of
// flash removes any question about the return path.
static void __no_inline_not_in_flash_func(flash_irq_blackout_begin)(void) {
    // In a handler the mask cannot make the alarm preempt, so everything stops instead.
    if (__get_current_exception() != 0) {
        flash_blackout_used_primask = true;
        flash_blackout_primask = save_and_disable_interrupts();
        return;
    }
    flash_blackout_used_primask = false;
#if PICO_RP2350
    // Word 1 first, reverse of the restore order below.
    flash_blackout_saved_iser1 = FLASH_BLACKOUT_ISER1;
    FLASH_BLACKOUT_ICER1 = flash_blackout_saved_iser1;
#endif
    flash_blackout_saved_iser = FLASH_BLACKOUT_ISER;
    FLASH_BLACKOUT_ICER = flash_blackout_saved_iser & ~output_rings_stall_nvic_mask();
    __dsb();
    __isb();
}

static void __no_inline_not_in_flash_func(flash_irq_blackout_end)(void) {
    if (flash_blackout_used_primask) {
        flash_blackout_used_primask = false;
        restore_interrupts(flash_blackout_primask);
        return;
    }
    // Word 0 first: an interrupt can fire between the two writes, and a pending UART or I2C
    // handler in word 1 must find the core interrupts already restored.
    FLASH_BLACKOUT_ISER = flash_blackout_saved_iser;
#if PICO_RP2350
    FLASH_BLACKOUT_ISER1 = flash_blackout_saved_iser1;
#endif
    __dsb();
    __isb();
}

// ---------------------------------------------------------------------------
// The write window
// ---------------------------------------------------------------------------

static bool s_core1_parked;

// Never poll audio input in here: a Core 1 dispatch inside the window crashes.
void flash_write_begin(void) {
    // No lockout before Core 1 launches, nor in IRQ context where the SDK's locks are unsafe.
    s_core1_parked = multicore_lockout_victim_is_initialized(1) && __get_current_exception() == 0;
    // Lockout and window both stall the idle pump, so the slot rings are held silent from here.
    output_rings_stall_begin();
    // Before the lockout: it waits for a running pump pass, which a parked Core 1 never ends.
    audio_pwm_flash_silence();
    if (s_core1_parked) multicore_lockout_start_blocking();
#ifdef DSPI_RADIO
    wireless_flash_quiesce();   // a radio DMA may be reading the blob from flash
#endif
    flash_irq_blackout_begin();
}
#else
void flash_write_begin(void) {}
void flash_write_end(void) {}
#endif

void flash_write_erase(uint32_t offset, size_t len) { dspi_flash_range_erase(offset, len); }

void flash_write_program(uint32_t offset, const uint8_t *data, size_t len) {
    dspi_flash_range_program(offset, data, len);
}

#ifndef DSPI_PLATFORM_LIVE_FLASH
void flash_write_end(void) {
    flash_irq_blackout_end();
#ifdef DSPI_RADIO
    wireless_flash_resume();
#endif
    if (s_core1_parked) multicore_lockout_end_blocking();
    audio_pwm_flash_resume();
    output_rings_stall_end();

    // The host saw no feedback during the blackout.
    fb_ctrl_reset(&fb_ctrl, nominal_feedback_10_14 << 2);
    feedback_10_14 = nominal_feedback_10_14;

    // Hold the mute across the restart that completes every flash write.
    preset_mute_counter = flash_mute_hold_samples();
    preset_loading = true;
}
#endif

// ---------------------------------------------------------------------------
// Whole-sector writes from the stage
// ---------------------------------------------------------------------------

// Without the region the bytes would land in a bulk payload or reply someone else owns.
bool flash_stage_held(void) {
    if (transient_region_flash_holds()) return true;
    printf("flash: write refused, staging region not held\n");
    return false;
}

int flash_write_stage(uint32_t offset, size_t len) {
    size_t program = (len + FLASH_LAYOUT_PAGE - 1) & ~(size_t)(FLASH_LAYOUT_PAGE - 1);
    size_t erase = (len + FLASH_LAYOUT_SECTOR - 1) & ~(size_t)(FLASH_LAYOUT_SECTOR - 1);
    if (len > FLASH_STAGE_BYTES || !flash_stage_held()) return -1;
    flash_write_begin();
    flash_write_erase(offset, erase);
    flash_write_program(offset, flash_stage_bytes, program);
    flash_write_end();
    return memcmp(flash_read_ptr(offset), flash_stage_bytes, len) == 0 ? 0 : -1;
}

#ifdef DSPI_RADIO
_Static_assert(TRANSIENT_RADIO_STAGE_BYTES % FLASH_LAYOUT_PAGE == 0 &&
               TRANSIENT_RADIO_STAGE_BYTES <= FLASH_STAGE_BYTES, "radio stage is whole pages of the stage");

const void *radio_sector_xip(void) { return flash_read_ptr(RADIO_SECTOR_OFFSET); }

void radio_sector_erase(void) {
    flash_write_begin();
    flash_write_erase(RADIO_SECTOR_OFFSET, FLASH_LAYOUT_SECTOR);
    flash_write_end();
}

// The caller built the record in the stage, holds the region as FLASH and brackets this like
// any flash write.
int radio_sector_program(size_t len) {
    if (len > TRANSIENT_RADIO_STAGE_BYTES) return -1;
    memset(flash_stage_bytes + len, 0xFF, TRANSIENT_RADIO_STAGE_BYTES - len);
    return flash_write_stage(RADIO_SECTOR_OFFSET, TRANSIENT_RADIO_STAGE_BYTES);
}
#endif
