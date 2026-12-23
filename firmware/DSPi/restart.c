/*
 * restart.c: see restart.h.
 */
#include "restart.h"
#include "save_policy.h"
#include "audio_pipeline.h"
#include "preset_store.h"

#include "hardware/watchdog.h"
#include "pico/audio_pwm_multi.h"
#include "pico/bootrom.h"
#include "pico/platform.h"
#include "pico/time.h"

#define SAVE_WAIT_US  1000000u     // a change that cannot be stored must not block a restart

static RestartKind s_kind;
static bool        s_saving;
static uint32_t    s_since_us;
static uint8_t     s_erase;

void restart_request(RestartKind kind) {
    if (s_kind != RESTART_NONE) return;
    s_kind = kind;
    s_since_us = time_us_32();
    s_saving = save_policy_save_now();
}

static void __attribute__((noreturn)) restart_now(RestartKind kind) {
    save_policy_restarting();
    output_pwm_ramp_down(0xFF, OUTPUT_PWM_RAMP_TIMEOUT_MS);   // no pop on the PWM outputs
    if (kind == RESTART_BOOTLOADER) reset_usb_boot(0, 0);
    watchdog_reboot(0, 0, 0);
    for (;;) tight_loop_contents();
}

static bool still_storing(void) {
    if (time_us_32() - s_since_us >= SAVE_WAIT_US) return false;
    return preset_requests_queued() || (s_saving && save_policy_pending(~0u));
}

void restart_service(void) {
    if (s_kind == RESTART_NONE || still_storing()) return;
    restart_now(s_kind);
}

void restart_erase(uint8_t what) {
    s_erase = what;
    s_since_us = time_us_32();
    s_saving = !(what & RESTART_ERASE_DEVICE) && save_policy_save_now();
}

// Late enough for the reply to go out.
uint8_t restart_erase_due(void) {
    return time_us_32() - s_since_us > 100000u && !still_storing() ? s_erase : 0;
}
void restart_erased(void) { restart_now(RESTART_REBOOT); }
