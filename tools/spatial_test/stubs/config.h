/* Host stand-in for firmware/DSPi/config.h: only what spatial.c needs. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#ifndef PICO_RP2350
#define PICO_RP2350 1
#endif
#if PICO_RP2350
#define NUM_SPDIF_INSTANCES 4
#define NUM_OUTPUT_CHANNELS 8
#else
#define NUM_SPDIF_INSTANCES 2
#define NUM_OUTPUT_CHANNELS 4
#endif
#define AUDIO_BUFFER_SAMPLES 192
#define DSP_TIME_CRITICAL
#define NUM_CHANNELS (PICO_RP2350 ? 16 : 6)   /* channel_links.h, through bulk_params.h */
#define MAX_BANDS 12
