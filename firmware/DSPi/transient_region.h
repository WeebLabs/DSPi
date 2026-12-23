/*
 * transient_region.h: one RAM region for the buffers that are idle almost all
 * the time: the bulk parameter buffer, the flash staging buffer and, in its
 * tail, the spectrum analyser's capture buffer. The bulk lock in vendor/vc_bulk.c
 * decides who owns it. Design, sizes and the eviction handshake:
 * Documentation/current_architecture.md "Transient Region".
 */

#ifndef TRANSIENT_REGION_H
#define TRANSIENT_REGION_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "pico.h"
#include "bulk_params.h"
#include "rta_fft.h"   // rta_sample_t, RTA_MAX_POINTS

// Flash staging size, whole 256-byte pages: one PresetSlot, or a settings page buffer with its
// scratch (settings_records.h). flash_storage.c and settings_import.c assert that both fit.
#if PICO_RP2350
#define TRANSIENT_STAGE_BYTES  6656u
#else
#define TRANSIENT_STAGE_BYTES  4096u
#endif

#define TRANSIENT_ROUND256(x)  ((((x) + 255u) / 256u) * 256u)
#define TRANSIENT_REGION_BYTES \
    TRANSIENT_ROUND256(WIRE_BULK_BUF_SIZE > TRANSIENT_STAGE_BYTES ? WIRE_BULK_BUF_SIZE \
                                                                  : TRANSIENT_STAGE_BYTES)

// The analyser capture buffer ends the region. A region owner whose extent
// reaches TRANSIENT_RTA_OFFSET must evict the analyser (rta_evict()) first.
#define TRANSIENT_RTA_BYTES    (RTA_MAX_POINTS * sizeof(rta_sample_t))
#define TRANSIENT_RTA_OFFSET   (TRANSIENT_REGION_BYTES - TRANSIENT_RTA_BYTES)
#define TRANSIENT_FLASH_EVICTS_RTA  (TRANSIENT_STAGE_BYTES > TRANSIENT_RTA_OFFSET)

// The bulk and analyser views start at 0. The flash stage is reached through a
// may_alias PresetSlot type inside flash_storage.c, where that type is private.
typedef union {
    uint8_t        bytes[TRANSIENT_REGION_BYTES];
    WireBulkParams bulk;
    struct {
        uint8_t      below[TRANSIENT_RTA_OFFSET];
        rta_sample_t samples[RTA_MAX_POINTS];
    } rta;
} __attribute__((aligned(256))) TransientRegion;

_Static_assert(sizeof(TransientRegion) == TRANSIENT_REGION_BYTES &&
               offsetof(TransientRegion, rta.samples) == TRANSIENT_RTA_OFFSET &&
               TRANSIENT_RTA_OFFSET % 8u == 0,
               "the analyser tail must end the region, sample-aligned");

extern TransientRegion transient_region;

#define bulk_param_buf (transient_region.bytes)

// FLASH owner of the bulk lock, main loop only. It never goes stale. False while
// another owner holds the region or a bulk SET awaits apply: leave the work pending.
bool transient_region_flash_acquire(void);
void transient_region_flash_release(void);
bool transient_region_flash_holds(void);

#ifdef DSPI_RADIO
// RADIO owner: Wi-Fi settings staged at the region head between host SETs (wireless.c).
// Never reclaimed as stale. radio_to_flash hands the stage to the FLASH owner unchanged.
#define TRANSIENT_RADIO_STAGE_BYTES 512u
// Wi-Fi scan, held only while a scan runs and its results wait: directed SSID, then the table.
#define TRANSIENT_RADIO_SCAN_SSID   TRANSIENT_RADIO_STAGE_BYTES
#define TRANSIENT_RADIO_SCAN_TAB    (TRANSIENT_RADIO_STAGE_BYTES + 36u)
#define TRANSIENT_RADIO_SCAN_MAX    32u
#define TRANSIENT_RADIO_BYTES       (TRANSIENT_RADIO_SCAN_TAB + TRANSIENT_RADIO_SCAN_MAX * 44u)
bool transient_region_radio_acquire(void);
void transient_region_radio_release(void);
bool transient_region_radio_holds(void);
bool transient_region_radio_to_flash(void);
#endif

// True when no owner whose extent reaches the analyser tail holds the region and
// no bulk SET awaits apply. Call with interrupts disabled (rta.c resume).
bool transient_region_rta_free(void);

#endif // TRANSIENT_REGION_H
