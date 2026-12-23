#pragma once
#include <stdbool.h>
bool watchdog_enable_caused_reboot(void);
static inline void watchdog_update(void) {}
