/*
 * radio_id.h: boot-time radio identity check, gSPI bit-banged through pin callbacks (SDK-free).
 * Used by the presence probe: current_architecture.md "Radio presence probe".
 */
#ifndef RADIO_ID_H
#define RADIO_ID_H

#include <stdbool.h>
#include <stdint.h>

// Pin operations on WL_REG_ON, CS, clock and the one data wire. All pins start as outputs.
typedef struct RadioIdPins {
    void (*reg_on)(void *ctx, bool high);
    void (*cs)(void *ctx, bool high);
    void (*clk)(void *ctx, bool high);
    void (*data_out)(void *ctx, bool high);   // drive the data wire
    void (*data_release)(void *ctx);          // stop driving it (the pad pull-down holds it)
    bool (*data_in)(void *ctx);
    void (*wait_us)(void *ctx, uint32_t us);
} RadioIdPins;

#define RADIO_ID_OFF_US   20000u   // WL_REG_ON low before power-on, as RADIO_STEP_POWER_OFF
#define RADIO_ID_ON_US    50000u   // power-on to the first read, as RADIO_STEP_POWER_ON
#define RADIO_ID_GAP_US   1000u    // between reads, as RADIO_STEP_TEST_POLL
#define RADIO_ID_TRIES    200u     // last read about 280 ms after power-on: past the SDK's 250 ms wait
#define RADIO_ID_HALF_US  1u       // half a clock period

// One F0 0x14 read in the power-on 16-bit word mode, returned unswapped (0xFEEDBEAD from a radio).
uint32_t radio_id_read_test(const RadioIdPins *p, void *ctx);
// Power-cycles the radio and polls the test register. Leaves WL_REG_ON low, CS high, clock low,
// data released. True when the radio answered with RADIO_TEST_PATTERN.
bool radio_id_check(const RadioIdPins *p, void *ctx);

#endif // RADIO_ID_H
