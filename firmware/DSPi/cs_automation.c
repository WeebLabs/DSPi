/*
 * cs_automation.c: trigger engine for Control Surfaces automations.
 * Trigger n watches its events and fires macro n through the shared sequencer in
 * control_surfaces.c.  Rules: Documentation/Features/automations_spec.md.
 */

#include "cs_automation.h"
#include "audio_input.h"
#include "audio_pipeline.h"
#include "config.h"
#include "settings_records.h"
#include "notify.h"
#include "spdif_input.h"
#include "usb_audio.h"

#include "pico/time.h"

#include <math.h>
#include <string.h>

#define AUTO_BOOT_WINDOW_US   10000000u
#define AUTO_MARK_MS          500u      // own-change marks outlive the landing by this
#define AUTO_BUDGET           8u        // automatic runs before the breaker trips
#define AUTO_REFILL_MS        180000u   // one run returns to every budget this often
#define AUTO_MAX_DT           25u       // 10 ms units; a longer loop stall counts as this much
#define AUTO_EVENT_BITS       ((1u << CS_AUTO_MAX_EVENTS) - 1u)

_Static_assert(CS_MAX_MACROS == 8, "queue, trip and watch masks are 8 bits wide");

static CsAutoConfig s_auto;                       // live triggers
static uint8_t  s_status[CS_MAX_MACROS];          // CS_STATUS_* of each trigger
static uint16_t s_elapsed[CS_MAX_MACROS][CS_AUTO_MAX_EVENTS];  // 10 ms units the raw state differed
static uint16_t s_peak_thr[CS_MAX_MACROS][CS_AUTO_MAX_EVENTS]; // raw peak for the level nouns
// One bit per event term.
static uint8_t  s_filt[CS_MAX_MACROS];            // state after hold-off and release
static uint8_t  s_base[CS_MAX_MACROS];            // take the next reading without firing
static uint8_t  s_mark[CS_MAX_MACROS];            // an automatic run is changing this noun
static uint8_t  s_fired[CS_MAX_MACROS];           // events behind a pending run
static uint8_t  s_budget[CS_MAX_MACROS];
static uint8_t  s_fire_count[CS_MAX_MACROS];
// One bit per automation.
static uint8_t  s_watch;                          // enabled and valid
static uint8_t  s_pending;
static uint8_t  s_tripped;
static uint8_t  s_last_fired = 0xFF;
static uint8_t  s_last_event;
static bool     s_marks_live;
static bool     s_mark_landing;                   // the marked change was not in place last tick
static uint32_t s_mark_ms;
static uint32_t s_refill_ms;
static uint16_t s_pass_cs;                        // 10 ms clock at the last pass over all eight
static uint8_t  s_pass_dt;
static uint64_t s_boot_end_us;

// ---------------------------------------------------------------------------
// Terms
// ---------------------------------------------------------------------------

static bool term_empty(const CsAutoTerm *t) { return t->op == CS_AUTO_OP_NONE; }

static bool is_level_noun(uint8_t noun) {
    return noun == CS_NOUN_LEVEL || noun == CS_NOUN_INPUT_LEVEL_MAX;
}

static bool bytes_zero(const void *p, size_t n) {
    const uint8_t *b = p;
    while (n--) if (*b++) return false;
    return true;
}

// Smallest raw peak at or above an 8.8 dB value. The nouns read -60 for everything quieter, so -60
// is compared as a real level: "below -60" is silence.
static uint16_t peak_threshold(int16_t db_q8) {
    if (db_q8 < -60 * 256) db_q8 = -60 * 256;
    return (uint16_t)ceilf(32767.0f * powf(10.0f, (float)db_q8 * (1.0f / (256.0f * 20.0f))));
}

// Meters keep their last value when blocks stop, so a dead source reads as silence.
static uint16_t raw_peak(uint8_t noun, uint8_t ch) {
    if (!pipeline_input_is_live()) return 0;
    if (noun == CS_NOUN_LEVEL) return global_status.peaks[ch];
    uint16_t pk = 0;
    uint8_t n = active_input_channel_count();
    for (uint8_t i = 0; i < n; i++)
        if (global_status.peaks[i] > pk) pk = global_status.peaks[i];
    return pk;
}

// Placeholder readings are false for every op, NE and LT included.
static bool has_reading(const CsAutoTerm *t, const CsNounDesc *nd, float v) {
    if (nd->kind == CS_KIND_ENUM) return v < 255.0f;
    if (t->noun == CS_NOUN_WIFI_RSSI || t->noun == CS_NOUN_BT_SIGNAL)
        return v > cs_decode(nd->unit, nd->min_q);
    return !cs_unit_is_log(nd->unit) || v > 0.0f;
}

static bool channel_true(const CsAutoTerm *t, const CsNounDesc *nd, uint8_t ch, uint16_t peak_thr) {
    if (is_level_noun(t->noun))
        return (raw_peak(t->noun, ch) >= peak_thr) == (t->op == CS_AUTO_OP_GE);
    float v = cs_noun_get(t->noun, ch, t->index);
    if (!has_reading(t, nd, v)) return false;
    switch (t->op) {
        case CS_AUTO_OP_EQ: return (int)v == (int)t->value;
        case CS_AUTO_OP_NE: return (int)v != (int)t->value;
        case CS_AUTO_OP_GE: return v >= cs_decode(nd->unit, t->value);
        case CS_AUTO_OP_LT: return v < cs_decode(nd->unit, t->value);
        default:            return false;
    }
}

// Live state of a validated term.
static bool term_true(const CsAutoTerm *t, uint16_t peak_thr) {
    const CsNounDesc *nd = &cs_noun_table[t->noun];
    if (t->targets == 0) return channel_true(t, nd, 0, peak_thr);
    bool all = (t->flags & CS_FLAG_REQUIRE_ALL) != 0;
    for (uint32_t m = t->targets; m; m &= m - 1)
        if (channel_true(t, nd, (uint8_t)__builtin_ctz(m), peak_thr) != all) return !all;
    return all;
}

// The device is replacing its own state: every term holds.
static bool replacing_state(void) {
    return cs_state_replace_pending() || input_source_change_pending;
}

// An input restart the device asked for looks like the source going away.
static bool term_held(const CsAutoTerm *t) {
    switch (t->noun) {
        case CS_NOUN_SPDIF_LOCK:
        case CS_NOUN_SPDIF_FORMAT:
        case CS_NOUN_LG_PRESENT:
        case CS_NOUN_LG_MUTED:
            return spdif_input_restarting();
        case CS_NOUN_LEVEL:
        case CS_NOUN_INPUT_LEVEL_MAX:
        case CS_NOUN_USB_STREAMING:
        case CS_NOUN_BT_BUFFER:
            return spdif_input_restarting() || pipeline_input_restarting();
        default:
            return false;
    }
}

static uint8_t used_events(const CsAutoTrigger *t) {
    uint8_t used = 0;
    for (uint8_t e = 0; e < CS_AUTO_MAX_EVENTS; e++)
        if (!term_empty(&t->events[e])) used |= (uint8_t)(1u << e);
    return used;
}

static bool conditions_true(const CsAutoTrigger *t) {
    for (uint8_t c = 0; c < CS_AUTO_MAX_CONDITIONS; c++) {
        const CsAutoTerm *k = &t->conditions[c];
        if (term_empty(k)) continue;
        if (!term_true(k, is_level_noun(k->noun) ? peak_threshold(k->value) : 0)) return false;
    }
    return true;
}

static bool events_held(const CsAutoTrigger *t, uint8_t events) {
    for (uint8_t e = 0; e < CS_AUTO_MAX_EVENTS; e++)
        if ((events & (1u << e)) && term_held(&t->events[e])) return true;
    return false;
}

static bool conditions_held(const CsAutoTrigger *t) {
    for (uint8_t c = 0; c < CS_AUTO_MAX_CONDITIONS; c++)
        if (!term_empty(&t->conditions[c]) && term_held(&t->conditions[c])) return true;
    return false;
}

// ---------------------------------------------------------------------------
// Validation
// ---------------------------------------------------------------------------

static uint8_t validate_term(const CsAutoTerm *t) {
    if (term_empty(t))
        return bytes_zero(t, sizeof(*t)) ? PIN_CONFIG_SUCCESS : CS_STATUS_INVALID_TRIGGER;
    if (t->noun >= CS_NOUN_COUNT || t->noun == CS_NOUN_MACRO) return CS_STATUS_INVALID_TRIGGER;
    const CsNounDesc *nd = &cs_noun_table[t->noun];
    const uint16_t readable = CS_ACT_BIT(CS_ACT_IND_EQUALS) | CS_ACT_BIT(CS_ACT_IND_ABOVE) |
                              CS_ACT_BIT(CS_ACT_IND_LEVEL);
    if (!(nd->actions & readable)) return CS_STATUS_INVALID_TRIGGER;
    if (t->flags & (uint8_t)~CS_FLAG_REQUIRE_ALL) return CS_STATUS_INVALID_TRIGGER;
    if ((t->flags & CS_FLAG_REQUIRE_ALL) && !cs_targets_multi(t->targets))
        return CS_STATUS_INVALID_TRIGGER;
    uint8_t st = cs_noun_validate_targets(t->noun, t->targets, t->index);
    if (st != PIN_CONFIG_SUCCESS) return st;

    int lo, hi;
    bool equality = t->op == CS_AUTO_OP_EQ || t->op == CS_AUTO_OP_NE;
    bool order    = t->op == CS_AUTO_OP_GE || t->op == CS_AUTO_OP_LT;
    switch (nd->kind) {
        case CS_KIND_BOOL:       lo = 0; hi = 1;                  if (!equality) return CS_STATUS_INVALID_TRIGGER; break;
        case CS_KIND_ENUM:       lo = 0; hi = nd->enum_count - 1; if (!equality) return CS_STATUS_INVALID_TRIGGER; break;
        case CS_KIND_CONTINUOUS: lo = nd->min_q; hi = nd->max_q;  if (!order) return CS_STATUS_INVALID_TRIGGER; break;
        default: return CS_STATUS_INVALID_TRIGGER;
    }
    return (t->value < lo || t->value > hi) ? CS_STATUS_INVALID_VALUE : PIN_CONFIG_SUCCESS;
}

static uint8_t validate_trigger(const CsAutoTrigger *t) {
    if ((t->flags & (uint8_t)~CS_AUTO_FLAGS_ALL) || t->reserved) return CS_STATUS_INVALID_TRIGGER;
    if ((t->flags & CS_AUTO_FLAG_ENABLED) && !used_events(t)) return CS_STATUS_INVALID_TRIGGER;
    for (uint8_t e = 0; e < CS_AUTO_MAX_EVENTS; e++) {
        uint8_t st = validate_term(&t->events[e]);
        if (st != PIN_CONFIG_SUCCESS) return st;
    }
    for (uint8_t c = 0; c < CS_AUTO_MAX_CONDITIONS; c++) {
        uint8_t st = validate_term(&t->conditions[c]);
        if (st != PIN_CONFIG_SUCCESS) return st;
    }
    return PIN_CONFIG_SUCCESS;
}

// ---------------------------------------------------------------------------
// Arming
// ---------------------------------------------------------------------------

// Events start over from their next reading, without firing.
static void rebaseline(uint8_t a) {
    s_base[a] = AUTO_EVENT_BITS;
    s_filt[a] = 0;                  // a held term keeps its bit until it can be read
    s_fired[a] = 0;
    s_pending &= (uint8_t)~(1u << a);
    memset(s_elapsed[a], 0, sizeof(s_elapsed[a]));
}

static void reset_breaker(uint8_t a) {
    s_budget[a] = AUTO_BUDGET;
    s_tripped &= (uint8_t)~(1u << a);
}

// Everything derived from trigger a after it, or an aux output it names, changed.
static void refresh_trigger(uint8_t a) {
    const CsAutoTrigger *t = &s_auto.triggers[a];
    s_status[a] = validate_trigger(t);
    for (uint8_t e = 0; e < CS_AUTO_MAX_EVENTS; e++)
        s_peak_thr[a][e] = is_level_noun(t->events[e].noun) ? peak_threshold(t->events[e].value) : 0;
    if ((t->flags & CS_AUTO_FLAG_ENABLED) && s_status[a] == PIN_CONFIG_SUCCESS)
        s_watch |= (uint8_t)(1u << a);
    else
        s_watch &= (uint8_t)~(1u << a);
    rebaseline(a);
}

static bool s_arm_configured = true;

bool cs_auto_armed(void) { return !(s_auto.flags & CS_AUTO_CFG_DISARMED); }

void cs_auto_set_arm(uint8_t mode) {
    bool was = cs_auto_armed();
    if (mode == CS_AUTO_ARM_OFF) s_auto.flags |= CS_AUTO_CFG_DISARMED;
    else                         s_auto.flags &= (uint8_t)~CS_AUTO_CFG_DISARMED;
    if (mode == CS_AUTO_ARM_OFF) s_pending = 0;
    for (uint8_t a = 0; a < CS_MAX_MACROS; a++) {
        bool reset = mode == CS_AUTO_ARM_RESET && (s_tripped & (1u << a));
        if (mode == CS_AUTO_ARM_RESET) reset_breaker(a);
        if (reset || (mode != CS_AUTO_ARM_OFF && !was)) rebaseline(a);
    }
}

uint8_t cs_auto_apply_trigger(uint8_t idx, const CsAutoTrigger *t) {
    if (control_surfaces_busy()) return CS_STATUS_BUSY;
    if (idx >= CS_MAX_MACROS) return CS_STATUS_INVALID_MACRO;
    uint8_t st = validate_trigger(t);
    if (st != PIN_CONFIG_SUCCESS) return st;
    s_auto.triggers[idx] = *t;
    refresh_trigger(idx);
    reset_breaker(idx);
    return PIN_CONFIG_SUCCESS;
}

void cs_auto_load_stored(void) {
    memcpy(&s_auto, settings_view(REC_CS_AUTO), sizeof(s_auto));
    if (s_auto.version > CS_AUTO_CONFIG_VERSION) memset(&s_auto, 0, sizeof(s_auto));
    s_auto.version = CS_AUTO_CONFIG_VERSION;
    s_auto.flags &= CS_AUTO_CFG_DISARMED;
    memset(s_auto.reserved, 0, sizeof(s_auto.reserved));
    cs_auto_arm_keep();
    s_marks_live = false;
    memset(s_mark, 0, sizeof(s_mark));
    for (uint8_t a = 0; a < CS_MAX_MACROS; a++) {
        CsAutoTrigger *t = &s_auto.triggers[a];
        if ((t->flags & (uint8_t)~CS_AUTO_FLAGS_ALL) || t->reserved) memset(t, 0, sizeof(*t));
        refresh_trigger(a);
        reset_breaker(a);
    }
}

void cs_auto_boot(void) {
    uint64_t now = time_us_64();
    s_boot_end_us = now + AUTO_BOOT_WINDOW_US;
    s_refill_ms = (uint32_t)(now / 1000u);
    for (uint8_t a = 0; a < CS_MAX_MACROS; a++) {
        if (!(s_auto.triggers[a].flags & CS_AUTO_FLAG_FIRE_AT_BOOT)) continue;
        s_base[a] = 0;      // starts false, so anything already true counts as a change
        s_filt[a] = 0;
    }
}

// Only a change of validity restarts a trigger; an unrelated aux edit must not.
void cs_auto_revalidate(void) {
    for (uint8_t a = 0; a < CS_MAX_MACROS; a++)
        if (validate_trigger(&s_auto.triggers[a]) != s_status[a]) refresh_trigger(a);
}

// ---------------------------------------------------------------------------
// Engine
// ---------------------------------------------------------------------------

bool cs_auto_wants_tick(void) {
    return cs_auto_armed() && s_watch;   // a tripped one waits for its refill
}

void cs_auto_note_own_change(uint8_t noun, uint8_t index) {
    const uint16_t indicators = CS_ACT_BIT(CS_ACT_IND_EQUALS) | CS_ACT_BIT(CS_ACT_IND_ABOVE) |
                                CS_ACT_BIT(CS_ACT_IND_LEVEL);
    bool preset = noun == CS_NOUN_PRESET || noun == CS_NOUN_PRESET_RELOAD ||
                  noun == CS_NOUN_PRESET_PREVIOUS;
    for (uint8_t a = 0; a < CS_MAX_MACROS; a++) {
        if (!(s_watch & (1u << a))) continue;
        for (uint8_t e = 0; e < CS_AUTO_MAX_EVENTS; e++) {
            const CsAutoTerm *t = &s_auto.triggers[a].events[e];
            if (term_empty(t)) continue;
            // Channels are not compared: channel links and limiter groups carry a write to others.
            bool hit = preset ? (cs_noun_table[t->noun].actions & (uint16_t)~indicators) != 0
                              : (t->noun == noun && t->index == index);
            if (hit) s_mark[a] |= (uint8_t)(1u << e);
        }
    }
    s_marks_live = true;
    s_mark_ms = (uint32_t)(time_us_64() / 1000u);
}

static void tick_marks(uint32_t now_ms) {
    if (!s_marks_live) return;
    const bool landing = cs_macro_dispatch_owed() || replacing_state();
    // Restarted once more after it lands: the pass that lands it can block for longer than the wait.
    if (landing || s_mark_landing) {
        s_mark_landing = landing;
        s_mark_ms = now_ms;
        return;
    }
    if (now_ms - s_mark_ms < AUTO_MARK_MS) return;
    s_marks_live = false;
    memset(s_mark, 0, sizeof(s_mark));
}

static void tick_budget(uint32_t now_ms) {
    if (now_ms - s_refill_ms < AUTO_REFILL_MS) return;
    // The tick sleeps while nothing is watched, so several refills can be due at once.
    uint32_t due = (now_ms - s_refill_ms) / AUTO_REFILL_MS;
    s_refill_ms += due * AUTO_REFILL_MS;
    for (uint8_t a = 0; a < CS_MAX_MACROS; a++) {
        uint32_t b = s_budget[a] + due;
        s_budget[a] = (uint8_t)(b > AUTO_BUDGET ? AUTO_BUDGET : b);
        // With a run to spend it watches again, so a loop goes on at the refill rate at most.
        if (s_tripped & (1u << a)) {
            s_tripped &= (uint8_t)~(1u << a);
            rebaseline(a);
        }
    }
}

static void event_fired(uint8_t a, uint8_t event) {
    if (s_budget[a] == 0) {
        s_tripped |= (uint8_t)(1u << a);
        rebaseline(a);
        notify_push_cs_automation(a, CS_AUTO_NOTE_TRIPPED, event);
        return;
    }
    if (!(s_pending & (1u << a))) s_fired[a] = 0;
    s_pending |= (uint8_t)(1u << a);
    s_fired[a] |= (uint8_t)(1u << event);
}

static void evaluate(uint8_t a, bool in_boot_window) {
    const CsAutoTrigger *t = &s_auto.triggers[a];
    const uint8_t used = used_events(t);
    const bool follow_all = in_boot_window && !(t->flags & CS_AUTO_FLAG_FIRE_AT_BOOT);
    uint8_t rose = 0;
    for (uint8_t e = 0; e < CS_AUTO_MAX_EVENTS; e++) {
        const uint8_t bit = (uint8_t)(1u << e);
        if (!(used & bit) || term_held(&t->events[e])) continue;
        const bool raw = term_true(&t->events[e], s_peak_thr[a][e]);
        const bool was = (s_filt[a] & bit) != 0;
        if (follow_all || ((s_base[a] | s_mark[a]) & bit)) {
            s_filt[a] = (uint8_t)(raw ? (s_filt[a] | bit) : (s_filt[a] & ~bit));
            s_base[a] &= (uint8_t)~bit;
            s_elapsed[a][e] = 0;
            continue;
        }
        if (raw == was) { s_elapsed[a][e] = 0; continue; }
        // The first differing sample only starts the timer: the pass before it may have been a long stall.
        uint32_t el = s_elapsed[a][e] ? (uint32_t)s_elapsed[a][e] + s_pass_dt : 1u;
        s_elapsed[a][e] = (uint16_t)(el > 0xFFFFu ? 0xFFFFu : el);
        const uint16_t need = raw ? t->hold_off
                                  : (t->release ? t->release : CS_AUTO_RELEASE_DEFAULT);
        if (s_elapsed[a][e] < need) continue;
        s_elapsed[a][e] = 0;
        s_filt[a] ^= bit;
        if (raw) rose |= bit;
    }
    if (!rose) return;
    if ((t->flags & CS_AUTO_FLAG_ALL_EVENTS) && (s_filt[a] & used) != used) return;
    for (uint8_t m = rose; m && !(s_tripped & (1u << a)); m &= (uint8_t)(m - 1))
        event_fired(a, (uint8_t)__builtin_ctz(m));
}

// Starts at most one pending run, lowest automation first.
static void run_queue(void) {
    if (!s_pending || cs_macro_running_index() != 0xFF || replacing_state()) return;
    for (uint8_t m = s_pending; m; m &= (uint8_t)(m - 1)) {
        const uint8_t a = (uint8_t)__builtin_ctz(m);
        const CsAutoTrigger *t = &s_auto.triggers[a];
        const uint8_t used = used_events(t);
        if (conditions_held(t) ||
            events_held(t, (t->flags & CS_AUTO_FLAG_ALL_EVENTS) ? used : s_fired[a])) continue;
        s_pending &= (uint8_t)~(1u << a);

        const uint8_t still = s_fired[a] & s_filt[a];
        const uint8_t event = (uint8_t)__builtin_ctz(still ? still : s_fired[a]);
        const bool ended = (t->flags & CS_AUTO_FLAG_ALL_EVENTS) ? (s_filt[a] & used) != used : !still;
        if (ended || !conditions_true(t)) {
            notify_push_cs_automation(a, ended ? CS_AUTO_NOTE_EVENT_ENDED
                                               : CS_AUTO_NOTE_CONDITION_FALSE, event);
            continue;
        }
        s_budget[a]--;
        if (s_fire_count[a] < 0xFF) s_fire_count[a]++;
        s_last_fired = a;
        s_last_event = event;
        cs_macro_start_auto(a);
        notify_push_cs_automation(a, CS_AUTO_NOTE_STARTED, event);
        return;
    }
}

void cs_auto_tick(uint32_t tick, uint64_t now_us) {
    if (!cs_auto_wants_tick() || control_surfaces_busy()) return;
    const uint32_t now_ms = (uint32_t)(now_us / 1000u);
    const uint8_t a = (uint8_t)(tick % CS_MAX_MACROS);
    if (a == 0) {
        uint16_t cs = (uint16_t)(now_us / 10000u);
        uint16_t dt = (uint16_t)(cs - s_pass_cs);
        s_pass_dt = (uint8_t)(dt > AUTO_MAX_DT ? AUTO_MAX_DT : dt);
        s_pass_cs = cs;
    }
    tick_marks(now_ms);
    tick_budget(now_ms);
    if ((s_watch & (uint8_t)~s_tripped & (1u << a)) && !replacing_state())
        evaluate(a, now_us < s_boot_end_us);
    run_queue();
}

bool cs_auto_manual_allowed(uint8_t idx) {
    const CsAutoTrigger *t = &s_auto.triggers[idx];
    if (!(t->flags & CS_AUTO_FLAG_GATE_MANUAL)) return true;
    // An invalid trigger or a receiver restart leaves nothing to judge by, so the gate stays shut.
    if (s_status[idx] == PIN_CONFIG_SUCCESS && !conditions_held(t) && conditions_true(t)) return true;
    notify_push_cs_automation(idx, CS_AUTO_NOTE_MANUAL_REFUSED, 0xFF);
    return false;
}

// ---------------------------------------------------------------------------
// Reads
// ---------------------------------------------------------------------------

void cs_auto_to_store(CsAutoConfig *out) {
    *out = s_auto;
    if (s_arm_configured) out->flags &= (uint8_t)~CS_AUTO_CFG_DISARMED;
    else                  out->flags |= CS_AUTO_CFG_DISARMED;
}

bool cs_auto_arm_temporary(void) { return cs_auto_armed() != s_arm_configured; }
void cs_auto_arm_keep(void) { s_arm_configured = cs_auto_armed(); }
void cs_auto_arm_undo(void) {
    if (cs_auto_arm_temporary()) cs_auto_set_arm(s_arm_configured ? CS_AUTO_ARM_ON : CS_AUTO_ARM_OFF);
}

void cs_auto_get_trigger(uint8_t idx, CsAutoTrigger *out) {
    if (idx >= CS_MAX_MACROS) { memset(out, 0, sizeof(*out)); return; }
    const CsAutoConfig *from = control_surfaces_busy() ? settings_view(REC_CS_AUTO) : &s_auto;
    *out = from->triggers[idx];
}

void cs_auto_get_status(CsAutoStatusPacket *out) {
    out->max_events     = CS_AUTO_MAX_EVENTS;
    out->max_conditions = CS_AUTO_MAX_CONDITIONS;
    out->state          = (uint8_t)((cs_auto_armed() ? CS_AUTO_STATE_ARMED : 0) |
                                    (time_us_64() < s_boot_end_us ? CS_AUTO_STATE_BOOT_WINDOW : 0));
    out->running        = cs_macro_run_is_auto() ? cs_macro_running_index() : 0xFF;
    out->pending_mask   = s_pending;
    out->tripped_mask   = s_tripped;
    out->last_fired     = s_last_fired;
    out->last_event     = s_last_event;
    memcpy(out->status, s_status, sizeof(out->status));
    memcpy(out->fire_count, s_fire_count, sizeof(out->fire_count));
}
