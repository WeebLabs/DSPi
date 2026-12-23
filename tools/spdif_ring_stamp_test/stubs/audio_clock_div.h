#pragma once
#include "pico.h"
static inline uint32_t audio_base_divider_16_8(uint32_t rate) { (void)rate; return 0x500; }
