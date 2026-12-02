#ifndef CORE1_WORKER_H
#define CORE1_WORKER_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// Core 1 launch target: lockout victim init and PWM pump start, then core1_worker_entry().
void core1_worker_launch(void);
// RAM-resident dispatcher on core1_mode (IDLE or EQ_WORKER); never returns.
void core1_worker_entry(void);

// Core 1 mode and EQ worker state (written by Core 0, read by Core 1)
extern volatile Core1Mode core1_mode;
extern Core1EqWork core1_eq_work;

#endif // CORE1_WORKER_H
