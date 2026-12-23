#pragma once
#include "pico.h"
int audio_pwm_pin_pair_slice(uint pin_l, uint pin_r);
bool audio_pwm_rate_params(uint32_t sample_freq, uint32_t *k, uint32_t *top);
