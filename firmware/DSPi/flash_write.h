/*
 * flash_write.h: the only path that erases or programs flash at run time. Callers hold the
 * main loop's mute bracket around it. current_architecture.md "Selective NVIC blackout".
 */
#ifndef FLASH_WRITE_H
#define FLASH_WRITE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "flash_layout.h"

const void *flash_read_ptr(uint32_t offset);

// Bracket for the two calls below: Core 1 parked, interrupts masked but for the output stall
// alarm, outputs held on framed silence. Flash is readable between the calls.
void flash_write_begin(void);
void flash_write_erase(uint32_t offset, size_t len);                      // whole sectors
void flash_write_program(uint32_t offset, const uint8_t *data, size_t len);   // whole pages, from RAM
void flash_write_end(void);

// The staging area at the head of the transient region, usable while its FLASH owner is the caller.
#define FLASH_STAGE_BYTES  TRANSIENT_STAGE_BYTES
#define flash_stage_bytes  (transient_region.bytes)
bool flash_stage_held(void);
// Erases the sectors under the first `len` stage bytes and programs them. The caller has filled
// the stage with 0xFF past `len`. 0 when it reads back.
int flash_write_stage(uint32_t offset, size_t len);

// Samples to hold the mute after a flash write.
uint32_t flash_mute_hold_samples(void);

#ifdef DSPI_RADIO
// Radio settings sector (radio/radio_store.h).
const void *radio_sector_xip(void);
int radio_sector_program(size_t len);
void radio_sector_erase(void);
#endif

#endif // FLASH_WRITE_H
