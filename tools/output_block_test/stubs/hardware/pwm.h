#pragma once
#define NUM_BANK0_GPIOS 30
static inline unsigned pwm_gpio_to_slice_num(unsigned g) { return (g >> 1u) & 7u; }
