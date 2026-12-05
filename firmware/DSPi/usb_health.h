/*
 * usb_health.h: USB bus and EP0 counters, radio bench builds only (DSPI_RADIO_BENCH).
 * Tells a host-side USB failure from a device-side one. Design: current_architecture.md
 * "USB health counters (bench)".
 */
#ifndef USB_HEALTH_H
#define USB_HEALTH_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t setups;          // SETUPs the USB IRQ handed to the stack's event queue
    uint32_t ep0_done;        // EP0 transfer stages the stack completed (tud_task)
    uint32_t served;          // control-request entries in tud_task: stalled requests count too
    uint32_t last_setup_us;
    uint16_t bus_resets, unplugs, suspends, resumes, mounts, umounts;
    uint8_t  last_setup[8];   // as on the wire: bmRequestType, bRequest, wValue, wIndex, wLength
    uint32_t mark_served, mark_setups, mark_us;   // EP0 wedge check
    uint32_t next_save_us;
    uint32_t setup_irqs;      // SETUPs the IRQ handed to the stack, queued or not (wedge study)
    uint32_t ep0_stalls;      // EP0 STALLs the stack armed (both directions count)
    uint8_t  stall_setup[8];  // the request being handled at the last EP0 STALL
} UsbHealth;

// Previous boot's copy, from watchdog scratch 0 to 3. Nothing survives a power cycle.
typedef struct {
    uint32_t words[4];        // all zero when the last reset left no copy
    uint8_t  reset;           // 0 power-on or other, 1 watchdog timeout, 2 software reboot
} UsbHealthPrev;

void usb_health_init(void);            // early in boot, before the first usb_health_poll()
void usb_health_poll(uint32_t now_us); // main loop: refresh the scratch copy, EP0 wedge check
bool usb_health_bus_bad(void);         // the stack reports not mounted, or suspended
const UsbHealth *usb_health(void);
const UsbHealthPrev *usb_health_prev(void);
// DIAG.USB_EP0_STATE: the counters above plus the live EP0, SIE and NVIC state (32 B).
void usb_health_ep0_state(uint8_t out[32]);

#endif // USB_HEALTH_H
