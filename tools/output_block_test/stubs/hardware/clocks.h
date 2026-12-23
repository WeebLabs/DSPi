#pragma once
#define clk_sys 5
#define GPIO_TO_GPOUT_CLOCK_HANDLE(pin, none) ((pin) == 13 || (pin) == 21 || ((pin) >= 23 && (pin) <= 25) ? 0 : (none))
