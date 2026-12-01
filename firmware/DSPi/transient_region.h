/*
 * transient_region.h: one RAM region for the buffers that are idle almost all
 * the time: the bulk parameter buffer and the flash staging buffer. The bulk
 * lock in vendor/vc_bulk.c decides who owns it. Design and sizes:
 * Documentation/current_architecture.md "Transient Region".
 */

#ifndef TRANSIENT_REGION_H
#define TRANSIENT_REGION_H

#include <stdint.h>
#include <stdbool.h>
#include "pico.h"
#include "bulk_params.h"

// Flash staging size, round_up(max(sizeof(PresetSlot), sizeof(PresetDirectory)), 256).
// flash_storage.c asserts the exact value, so a layout change fails the build here.
#if PICO_RP2350
#define TRANSIENT_STAGE_BYTES  6656u
#else
#define TRANSIENT_STAGE_BYTES  3584u
#endif

#define TRANSIENT_ROUND256(x)  ((((x) + 255u) / 256u) * 256u)
#define TRANSIENT_REGION_BYTES \
    TRANSIENT_ROUND256(WIRE_BULK_BUF_SIZE > TRANSIENT_STAGE_BYTES ? WIRE_BULK_BUF_SIZE \
                                                                  : TRANSIENT_STAGE_BYTES)

// Every view starts at offset 0. The flash stage is reached through a may_alias
// PresetSlot type inside flash_storage.c, where that type is private.
typedef union {
    uint8_t        bytes[TRANSIENT_REGION_BYTES];
    WireBulkParams bulk;
} __attribute__((aligned(256))) TransientRegion;

extern TransientRegion transient_region;

#define bulk_param_buf (transient_region.bytes)

// FLASH owner of the bulk lock, main loop only. It never goes stale. False while
// another owner holds the region or a bulk SET awaits apply: leave the work pending.
bool transient_region_flash_acquire(void);
void transient_region_flash_release(void);
bool transient_region_flash_holds(void);

#endif // TRANSIENT_REGION_H
