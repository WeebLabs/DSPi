/*
 * status_led.h: the board LED mode (blink, solid, off), one setting for every board type.
 * Stored in the preset directory; design: current_architecture.md "Status LED mode".
 */
#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <stdbool.h>
#include <stdint.h>

#define STATUS_LED_BLINK  0u   // 1 Hz; directories from before the setting read 0
#define STATUS_LED_SOLID  1u
#define STATUS_LED_OFF    2u
#define STATUS_LED_GPIO   25u  // plain Pico and Pico 2; W boards drive radio GPIO 0 instead

void    status_led_boot(uint8_t mode);       // the stored mode, once the directory has loaded
uint8_t status_led_mode(void);
void    status_led_set(uint8_t mode);        // live at once; the main loop stores it
bool    status_led_write_pending(void);
void    status_led_store_pending(void);      // main loop, inside a flash write bracket
void    status_led_gpio_poll(uint32_t now_us);   // boards whose LED is STATUS_LED_GPIO

#endif // STATUS_LED_H
