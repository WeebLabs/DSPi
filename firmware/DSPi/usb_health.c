/*
 * usb_health.c: USB bus and EP0 counters for radio bench builds. The IRQ-side hook counts
 * what reaches the stack; the main-loop side counts what the stack completed.
 */
#include "usb_health.h"
#include "restart.h"

#include <string.h>
#include "tusb.h"
#include "device/dcd.h"
#include "hardware/structs/usb.h"
#include "hardware/watchdog.h"
#include "hardware/irq.h"

#define SAVE_PERIOD_US  250000u
#define WEDGE_SETUPS    8u          // SETUPs queued with none reaching the request handler...
#define WEDGE_US        3000000u    // ...for this long: the stack is skipping every SETUP
#define SNAP_MAGIC      0xB5u
#define SNAP_PERIODIC   1u
#define SNAP_WEDGE      2u

static UsbHealth s_h;
static UsbHealthPrev s_prev;

// Runs in the USB IRQ for every event the stack queued. Flash resident: the flash
// blackout masks the USB IRQ, so it never runs with XIP down.
void tud_event_hook_cb(uint8_t rhport, uint32_t eventid, bool in_isr) {
    (void)rhport;
    (void)in_isr;
    switch (eventid) {
    case DCD_EVENT_SETUP_RECEIVED:
        s_h.setups++;
        memcpy(s_h.last_setup, (const void *)usb_dpram->setup_packet, 8);
        s_h.last_setup_us = time_us_32();
        break;
    case DCD_EVENT_BUS_RESET: s_h.bus_resets++; break;
    case DCD_EVENT_UNPLUGGED: s_h.unplugs++; break;
    case DCD_EVENT_SUSPEND:   s_h.suspends++; break;
    case DCD_EVENT_RESUME:    s_h.resumes++; break;
    default: break;
    }
}

void tud_mount_cb(void) { s_h.mounts++; }
void tud_umount_cb(void) { s_h.umounts++; }

// Linked with --wrap=usbd_control_xfer_cb: every EP0 data or status stage the stack finished.
bool __real_usbd_control_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t n);
bool __wrap_usbd_control_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t n) {
    s_h.ep0_done++;
    return __real_usbd_control_xfer_cb(rhport, ep_addr, result, n);
}

// Linked with --wrap=usbd_control_set_complete_callback: called at the start of every control
// request tud_task processes, stalled ones included. A wedged stack skips them all.
void __real_usbd_control_set_complete_callback(void *fp);
void __wrap_usbd_control_set_complete_callback(void *fp) {
    s_h.served++;
    __real_usbd_control_set_complete_callback(fp);
}

// Linked with --wrap=dcd_event_handler and --wrap=dcd_edpt_stall: a SETUP the stack's full event
// queue drops shows as setup_irqs above setups, which leaves its skip counter one high for good.
void __real_dcd_event_handler(dcd_event_t const *event, bool in_isr);
void __wrap_dcd_event_handler(dcd_event_t const *event, bool in_isr) {
    if (event->event_id == DCD_EVENT_SETUP_RECEIVED) s_h.setup_irqs++;
    __real_dcd_event_handler(event, in_isr);
}

void __real_dcd_edpt_stall(uint8_t rhport, uint8_t ep_addr);
void __wrap_dcd_edpt_stall(uint8_t rhport, uint8_t ep_addr) {
    if ((ep_addr & 0x7Fu) == 0) {
        s_h.ep0_stalls++;
        memcpy(s_h.stall_setup, (const void *)usb_dpram->setup_packet, 8);
    }
    __real_dcd_edpt_stall(rhport, ep_addr);
}

void usb_health_ep0_state(uint8_t out[32]) {
    uint32_t w[7] = {
        s_h.setup_irqs, s_h.setups, s_h.ep0_stalls, usb_hw->sie_status, usb_hw->inte,
        (usb_dpram->ep_buf_ctrl[0].in & 0xFFFFu) | (usb_dpram->ep_buf_ctrl[0].out << 16),
        usb_hw->ep_stall_arm | (irq_is_enabled(USBCTRL_IRQ) ? 0x100u : 0u) | (tud_task_event_ready() ? 0x200u : 0u),
    };
    memcpy(out, w, sizeof w);
    memcpy(out + 28, s_h.stall_setup, 4);   // bmRequestType, bRequest, wValue
}

static uint32_t sat8(uint32_t v) { return v > 255u ? 255u : v; }

static void snapshot(uint8_t reason, uint32_t now) {
    uint32_t idle_s = s_h.last_setup_us ? sat8((now - s_h.last_setup_us) / 1000000u) : 255u;
    uint32_t flags = (tud_mounted() ? 1u : 0u) | (tud_suspended() ? 2u : 0u) |
                     (s_h.setups - s_h.mark_setups >= WEDGE_SETUPS ? 4u : 0u);
    const uint8_t *q = s_h.last_setup;
    watchdog_hw->scratch[0] = ((uint32_t)SNAP_MAGIC << 24) | ((uint32_t)reason << 16) | (flags << 8) | idle_s;
    watchdog_hw->scratch[1] = (s_h.setups << 16) | (s_h.ep0_done & 0xFFFFu);
    watchdog_hw->scratch[2] = sat8(s_h.bus_resets) | (sat8(s_h.suspends) << 8) | (sat8(s_h.resumes) << 16) |
                              ((s_h.mounts & 0xFu) << 24) | ((uint32_t)(s_h.umounts & 0xFu) << 28);
    watchdog_hw->scratch[3] = q[0] | ((uint32_t)q[1] << 8) | ((uint32_t)q[3] << 16) | ((uint32_t)q[5] << 24);
}

void usb_health_init(void) {
    if ((watchdog_hw->scratch[0] >> 24) == SNAP_MAGIC)
        for (int i = 0; i < 4; i++) s_prev.words[i] = watchdog_hw->scratch[i];
    s_prev.reset = watchdog_enable_caused_reboot() ? 1u : watchdog_caused_reboot() ? 2u : 0u;
    for (int i = 0; i < 4; i++) watchdog_hw->scratch[i] = 0;
    s_h.mark_us = time_us_32();
}

void usb_health_poll(uint32_t now) {
    if (s_h.served != s_h.mark_served) {
        s_h.mark_served = s_h.served;
        s_h.mark_setups = s_h.setups;
        s_h.mark_us = now;
    } else if (s_h.setups - s_h.mark_setups >= WEDGE_SETUPS && now - s_h.mark_us > WEDGE_US) {
        // SETUPs keep arriving and none is served: reboot so the counters can be read.
        snapshot(SNAP_WEDGE, now);
        restart_request(RESTART_REBOOT);
        return;                     // the periodic snapshot would hide this one
    }
    if ((int32_t)(now - s_h.next_save_us) >= 0) {
        snapshot(SNAP_PERIODIC, now);
        s_h.next_save_us = now + SAVE_PERIOD_US;
    }
}

bool usb_health_bus_bad(void) { return !tud_mounted() || tud_suspended(); }
const UsbHealth *usb_health(void) { return &s_h; }
const UsbHealthPrev *usb_health_prev(void) { return &s_prev; }
