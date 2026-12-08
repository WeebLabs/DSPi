// Host stand-in for the Pico SDK header: RAM placement means nothing off target.
#pragma once
#define __not_in_flash_func(fn) fn
