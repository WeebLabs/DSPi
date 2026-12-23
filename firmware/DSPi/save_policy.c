/*
 * save_policy.c: see save_policy.h.
 */
#include "save_policy.h"
#include "audio_input.h"
#include "audio_pipeline.h"
#include "control_surfaces.h"
#include "cs_automation.h"
#include "dac_hw_mute.h"
#include "limiter.h"
#include "notify.h"
#include "output_latency.h"
#include "preset_store.h"
#include "settings_log.h"
#include "settings_records.h"
#include "transient_region.h"
#include "usb_audio.h"
#include "flash_write.h"
#include "wiring_record.h"

#include "hardware/watchdog.h"
#include "pico/platform.h"
#include "pico/time.h"
#include "tusb.h"
#include <string.h>

#define TICK_MS        10u
#define QUIET_MS       2000u     // silence before a save may use it
#define SETTLED_MS     1000u     // and time without a new change
#define HOLD_LIMIT_MS  10000u    // a host that stopped repeating its hold is gone
#define WATCH_MS       60000u    // a crash this soon after a save is blamed on it

static struct {
    uint32_t tick_us;
    uint32_t pending;            // record bits
    uint32_t since_change_ms, quiet_ms, hold_ms;
    uint32_t saves;
    uint16_t sent_flags;
    uint16_t sticky;             // SAVE_F_* that last until restart, and the two sound flags
    uint8_t  last_result;
    bool     on;
    bool     force;              // write as soon as possible
    bool     muted;              // a mute bracket opened on this pass
    bool     tried;              // the last write failed and nothing changed since
    bool     hold, discard;
    bool     automatic;          // an automation changed a device setting
    bool     suspended;
} s;

// Survives a watchdog reset, so a crash can be tied to the save before it. Two entries: the
// oldest save still being watched and the newest, whose time starts when the oldest passes.
typedef struct {
    uint32_t magic;
    uint32_t sequence[2];        // commit, 0 = none
    uint32_t left_ms[2];
    uint32_t check;
} SaveWatch;
#define WATCH_MAGIC 0x48435457u  // "WTCH"
static SaveWatch __uninitialized_ram(s_watch);

static uint32_t watch_sum(void) {
    return s_watch.magic ^ s_watch.sequence[0] ^ (s_watch.sequence[1] << 1) ^
           (s_watch.left_ms[0] << 2) ^ (s_watch.left_ms[1] << 3);
}

static void watch_tick(uint32_t ms) {
    if (!s_watch.sequence[0]) return;
    for (int i = 0; i < 2; i++) s_watch.left_ms[i] -= s_watch.left_ms[i] < ms ? s_watch.left_ms[i] : ms;
    if (!s_watch.left_ms[0]) {
        s_watch.sequence[0] = s_watch.left_ms[1] ? s_watch.sequence[1] : 0;
        s_watch.left_ms[0] = s_watch.left_ms[1];
        s_watch.sequence[1] = s_watch.left_ms[1] = 0;
    }
    s_watch.check = watch_sum();
}

static void watch_save(uint32_t sequence) {
    int i = s_watch.sequence[0] ? 1 : 0;
    s_watch.sequence[i] = sequence;
    s_watch.left_ms[i] = WATCH_MS;
    s_watch.check = watch_sum();
}

void save_policy_restarting(void) {
    s_watch = (SaveWatch){.magic = WATCH_MAGIC};
    s_watch.check = watch_sum();
}

void save_policy_list_rebuilt(void) {
    s.sticky |= SAVE_F_LIST_REBUILT;
    s.pending |= REC_BIT(REC_PRESET_INDEX) | REC_BIT(REC_PRESET_NAMES);
}

uint32_t save_policy_boot(void) {
    uint32_t undo = 0;
    if (watchdog_enable_caused_reboot() && s_watch.magic == WATCH_MAGIC && s_watch.check == watch_sum())
        undo = s_watch.sequence[0];
    if (undo) s.sticky |= SAVE_F_ROLLED_BACK;
    save_policy_restarting();
    return undo;
}

void save_policy_start(void) { s.on = true; }

// ---------------------------------------------------------------------------
// Changes
// ---------------------------------------------------------------------------

ChangeOrigin save_change_origin(void) {
    switch (notify_get_source()) {
        case PARAM_SRC_GPIO:
        case PARAM_SRC_UAC1:       return CHANGE_BY_HAND;
        case PARAM_SRC_AUTOMATION: return CHANGE_AUTOMATIC;
        default:                   return CHANGE_CONFIGURED;
    }
}

static bool is_remembered(uint8_t tag) { return settings_of_kind(REC_KIND_REMEMBERED) & REC_BIT(tag); }

// Whether a change by this origin is stored at all.
static bool stored_change(uint8_t tag, ChangeOrigin by) {
    return by == CHANGE_CONFIGURED || (by == CHANGE_BY_HAND && is_remembered(tag));
}

void save_policy_changed(uint8_t tag) {
    if (tag == REC_WIRING && wiring_is_own()) tag = REC_SOUND;   // it is part of the preset then
    if (tag >= REC_NONE || !s.on) return;
    ChangeOrigin by = save_change_origin();
    if (by != CHANGE_AUTOMATIC) s.since_change_ms = 0;
    if (tag == REC_SOUND) {
        s.sticky |= by == CHANGE_AUTOMATIC ? SAVE_F_SOUND_AUTOMATIC : SAVE_F_SOUND_CHANGED;
    } else if (stored_change(tag, by)) {
        s.pending |= REC_BIT(tag);
        s.tried = false;
    } else if (by == CHANGE_AUTOMATIC && !is_remembered(tag)) {
        s.automatic = true;
    }
}

void save_policy_applied(uint8_t tag) {
    if (s.on && stored_change(tag, save_change_origin())) settings_capture(tag);
    save_policy_changed(tag);
}

void save_policy_failed(uint8_t status) { s.last_result = status; }

void save_policy_sound_clean(void) { s.sticky &= (uint16_t)~(SAVE_F_SOUND_CHANGED | SAVE_F_SOUND_AUTOMATIC); }

// ---------------------------------------------------------------------------
// When
// ---------------------------------------------------------------------------

// Records whose save waits for silence.
static uint32_t patient(void) {
    return device_settings.timing.mode == SAVE_WHEN_SILENT ? ~0u : settings_of_kind(REC_KIND_SILENT);
}

// A record packed now would miss a change that is accepted but not applied yet.
static bool changes_queued(void) {
    return wiring_changes_queued() || bulk_params_pending || preset_request_replaces_state() ||
           output_latency_change_pending() || ctrl_set_uart_pending || ctrl_set_i2c_pending ||
           dac_hw_mute_set_pending ||
           cs_requests_queued() || control_surfaces_busy();
}

static uint16_t flags_now(void) {
    TemporaryState t;
    save_policy_temporary(&t);
    bool temporary = t.limiters || t.others;
    if (!temporary) s.automatic = false;
    uint32_t values = settings_of_kind(REC_KIND_REMEMBERED);
    return (uint16_t)(s.sticky |
        ((s.pending & ~values) ? SAVE_F_DEVICE_PENDING : 0) |
        ((s.pending & values) ? SAVE_F_VALUE_PENDING : 0) |
        ((s.pending && !(s.pending & ~patient())) ? SAVE_F_WAITS_SILENCE : 0) |
        (s.hold || s.discard ? SAVE_F_HOLD : 0) |   // until a discard is done
        (s.last_result != PRESET_OK ? SAVE_F_WRITE_FAILED : 0) |
        (temporary ? SAVE_F_TEMPORARY : 0) |
        (wiring_is_own() ? SAVE_F_PRESET_WIRING : 0));
}

// Silence that is already there shortens the wait, also for records that wait for it.
static uint8_t seconds_left(void) {
    if (!s.pending) return 0;
    if (s.hold || s.tried) return 0xFF;
    uint32_t wait = device_settings.timing.seconds * 1000u;
    if (s.quiet_ms >= QUIET_MS) wait = SETTLED_MS;
    else if (!(s.pending & ~patient())) return 0xFF;
    return s.since_change_ms >= wait ? 0 : (uint8_t)((wait - s.since_change_ms + 999u) / 1000u);
}

static void add_ms(uint32_t *t, uint32_t ms) { *t = *t > 0x7FFFFFFFu ? *t : *t + ms; }

static void tick(uint32_t ms) {
    add_ms(&s.since_change_ms, ms);
    if (pipeline_take_output_audible()) s.quiet_ms = 0;
    else add_ms(&s.quiet_ms, ms);
    watch_tick(ms);

    // A computer that sleeps may cut the power next.
    bool suspended = active_input_source == INPUT_SOURCE_USB && tud_suspended();
    if (suspended && !s.suspended) s.force = true;
    s.suspended = suspended;

    if (s.hold) {
        add_ms(&s.hold_ms, ms);
        if (s.hold_ms >= HOLD_LIMIT_MS) save_policy_hold(SAVE_HOLD_DISCARD);
    }

    uint16_t flags = flags_now();
    if (flags != s.sent_flags) {
        s.sent_flags = flags;
        notify_push_save_state(flags, seconds_left(), s.last_result);
    }
}

bool save_policy_poll(void) {
    bool muted = s.muted;
    s.muted = false;
    uint32_t ms = (time_us_32() - s.tick_us) / 1000u;
    if (ms >= TICK_MS) {
        s.tick_us += ms * 1000u;
        tick(ms);
    }
    if (!s.pending) s.force = false;
    if (!s.pending || s.hold || s.discard || changes_queued()) return false;
    if (s.force) return true;
    if (s.tried) return false;
    if (muted) return true;
    if (s.quiet_ms >= QUIET_MS && s.since_change_ms >= SETTLED_MS) return true;
    return (s.pending & ~patient()) && s.since_change_ms >= device_settings.timing.seconds * 1000u;
}

bool save_policy_pending(uint32_t mask) { return (s.pending & mask) != 0; }
void save_policy_muted(void) { s.muted = true; }

bool save_policy_prepare(void) {
    s.pending = settings_changed(s.pending);
    return s.pending != 0;
}

uint8_t save_policy_write(uint32_t extra) {
    // A preset save can come while the pending records are held, being discarded or still
    // waiting for a queued change. They keep their bits then.
    bool all = !(s.hold || s.discard || changes_queued());
    uint32_t mask = extra | (all ? s.pending : 0u);
    s.muted = false;
    if (all) s.force = false;
    if (!mask) return PRESET_OK;
    if (!transient_region_flash_holds()) {
        s.pending |= extra;
        return PRESET_ERR_BUSY;
    }
    // Cleaning up drops the older values, so never while one may still be needed, nor after.
    if (!s_watch.sequence[0]) (void)settings_log_service(flash_stage_bytes);
    bool watch = settings_changed(mask & settings_of_kind(REC_KIND_CLASHES)) ||
                 ((extra & REC_BIT(REC_PRESET_INDEX)) && wiring_is_own());
    s.last_result = settings_save(mask);
    if (s.last_result != PRESET_OK) {
        s.pending |= mask;
        s.tried = true;
        return s.last_result;
    }
    if (watch) watch_save(settings_log_sequence());
    s.pending &= ~mask;
    s.saves++;
    return PRESET_OK;
}

// ---------------------------------------------------------------------------
// Hosts
// ---------------------------------------------------------------------------

bool save_policy_save_now(void) {
    if (s.hold) return false;
    if (!s.pending) s.last_result = PRESET_OK;   // a preset that failed has to be saved again itself
    s.force = true;
    return true;
}

void save_policy_hold(uint8_t op) {
    if (op == SAVE_HOLD_BEGIN) {
        s.hold = true;
        s.hold_ms = 0;
        return;
    }
    if (!s.hold) return;
    s.hold = false;
    if (op == SAVE_HOLD_END) s.force = true;
    else                     s.discard = true;
}

bool save_policy_discard_due(void) { return s.discard && !changes_queued(); }

void save_policy_discarded(void) {
    s.discard = false;
    s.pending &= settings_of_kind(REC_KIND_REMEMBERED);   // what a person chose stays chosen
}

void save_policy_state(SaveState *out) {
    *out = (SaveState){.flags = flags_now(), .last_result = s.last_result, .seconds = seconds_left(),
                       .saves = s.saves, .pending = s.pending};
}

void save_policy_temporary(TemporaryState *out) {
    *out = (TemporaryState){0};
    for (int k = 0; k < NUM_OUTPUT_CHANNELS; k++)
        if (memcmp(&limiter_config[k], &device_settings.limiter[k], sizeof limiter_config[k]))
            out->limiters |= (uint16_t)(1u << k);
    if (settings_temporary(REC_OUTPUT_LATENCY)) out->others |= TEMP_LATENCY;
    if (settings_temporary(REC_LG_SOUND_SYNC))  out->others |= TEMP_LG_SOUND_SYNC;
    if (cs_auto_arm_temporary())                out->others |= TEMP_AUTOMATION_ARM;
    out->automatic = s.automatic && (out->limiters || out->others);
}

void save_policy_temporary_keep(void) {
    save_policy_applied(REC_LIMITER);
    save_policy_applied(REC_OUTPUT_LATENCY);
    save_policy_applied(REC_LG_SOUND_SYNC);
    cs_auto_arm_keep();
    save_policy_changed(REC_CS_AUTO);
}

void save_policy_temporary_undo(void) {
    settings_reapply(REC_LIMITER);
    settings_reapply(REC_LG_SOUND_SYNC);
    output_latency_queue(device_settings.output_latency);
    cs_auto_arm_undo();
    notify_push_bulk_invalidated(notify_get_source());
}
