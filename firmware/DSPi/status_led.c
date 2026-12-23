/*
 * status_led.c: board LED mode, and the GPIO driver for boards without a radio.
 */
#include "status_led.h"
#include "settings_records.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"

#define STATUS_LED_HALF_PERIOD_US 500000u

#define LIT_UNKNOWN 2u   // core0_init() re-inits GPIO 25, so the first poll always writes

static volatile uint8_t s_mode = STATUS_LED_BLINK;
static volatile bool    s_store;
static uint8_t          s_lit = LIT_UNKNOWN;
static uint32_t         s_next_us;

void status_led_boot(uint8_t mode) { s_mode = mode <= STATUS_LED_OFF ? mode : STATUS_LED_BLINK; }

uint8_t status_led_mode(void) { return s_mode; }

// The same mode again queues nothing: every flash write costs an audio blackout.
void status_led_set(uint8_t mode) {
    if (mode == s_mode && !s_store) return;
    s_mode = mode;
    __dmb();
    s_store = true;
}

bool status_led_write_pending(void) { return s_store; }

// Cleared before the mode is read, so a SET that lands during the write raises it again.
void status_led_store_pending(void) {
    s_store = false;
    __dmb();
    (void)settings_save(REC_BIT(REC_STATUS_LED));
}

void status_led_gpio_poll(uint32_t now_us) {
    uint8_t m = s_mode;
    if (m != STATUS_LED_BLINK) {
        uint8_t want = m == STATUS_LED_SOLID ? 1u : 0u;
        if (want != s_lit) {
            gpio_put(STATUS_LED_GPIO, want != 0);
            s_lit = want;
        }
        s_next_us = now_us;   // back to blink toggles at once
        return;
    }
    if ((int32_t)(now_us - s_next_us) < 0) return;
    s_lit = s_lit == 1u ? 0u : 1u;
    gpio_put(STATUS_LED_GPIO, s_lit != 0);
    s_next_us = now_us + STATUS_LED_HALF_PERIOD_US;
}
