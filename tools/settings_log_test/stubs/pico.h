#pragma once
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef unsigned int uint;
#define PICO_FLASH_SIZE_BYTES (PICO_RP2350 ? 4 * 1024 * 1024 : 2 * 1024 * 1024)
