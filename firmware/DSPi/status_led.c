/*
 * status_led.c: board LED mode, and the GPIO driver for boards without a radio.
 */
#include "status_led.h"
#include "hardware/gpio.h"

#define STATUS_LED_HALF_PERIOD_US 500000u

#define LIT_UNKNOWN 2u   // core0_init() re-inits GPIO 25, so the first poll always writes

static volatile uint8_t s_mode = STATUS_LED_BLINK;
static uint8_t          s_lit = LIT_UNKNOWN;
static uint32_t         s_next_us;

uint8_t status_led_mode(void) { return s_mode; }

void status_led_set(uint8_t mode) { s_mode = mode <= STATUS_LED_OFF ? mode : STATUS_LED_BLINK; }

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
