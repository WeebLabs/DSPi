#pragma once
#define GPIO_FUNC_I2C 3
void gpio_set_function(unsigned g, int f);
void gpio_pull_up(unsigned g);
