// Stands in for the header pioasm makes: only where the state machine drives matters here.
#pragma once
#include "pico.h"
#define audio_spdif_bmc_offset_entry_point 0u
static const uint16_t audio_spdif_bmc_program_instructions[14];
static const pio_program_t audio_spdif_bmc_program = {audio_spdif_bmc_program_instructions, 14, -1};
static inline void spdif_bmc_program_init(PIO p, uint sm, uint offset, uint pin) { (void)p, (void)offset; g_sm_pin[sm] = (int)pin; }
