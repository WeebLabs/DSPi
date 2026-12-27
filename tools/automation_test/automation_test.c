/*
 * automation_test.c: host checks for the automation engine.  The engine, the macro sequencer and the noun
 * table are the firmware's own; the device state they read and change is the small model below.
 */
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cs_automation.c"
#include "bt_audio.h"
#include "crossover.h"
#include "psybass.h"
#include "subharm.h"
#include "tube.h"
#include "limiter.h"
#include "upmix.h"
#include "loudness.h"
#include "tone.h"
#include "output_latency.h"
#include "iec61937.h"

#include "units.inc"
#include "nouns.inc"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)

// ---- Device model ----------------------------------------------------------------------------------

static uint64_t g_now;
static uint32_t g_tick;
static float g_val[CS_NOUN_COUNT][16];
static bool g_streaming, g_spdif_restart, g_input_restart, g_revert;
static int g_land_block_ms;    // how long the pass that lands it blocks the loop
static int g_land_ms;          // a queued preset load or input switch lands when this runs out
static int g_next_preset = -1, g_next_input = -1;
static uint8_t g_previous = 0xFF;
static CsAutoConfig g_stored;

volatile bool bulk_params_pending, input_source_change_pending;
static bool g_load_queued, g_save_queued;
bool preset_request_replaces_state(void) { return g_load_queued; }
bool preset_request_writes(void) { return g_save_queued; }
volatile uint8_t active_input_source;
volatile SystemStatusPacket global_status;
uint8_t channel_band_counts[NUM_CHANNELS];

uint64_t time_us_64(void) { return g_now; }
bool pipeline_input_is_live(void) { return g_streaming; }
uint8_t active_input_channel_count(void) { return 2; }
bool spdif_input_restarting(void) { return g_spdif_restart; }
bool pipeline_input_restarting(void) { return g_input_restart; }
bool control_surfaces_busy(void) { return g_revert; }
uint8_t control_surfaces_slot_type(uint8_t s) { return s == 4 ? CS_TYPE_AUX_OUT : CS_TYPE_NONE; }
const void *settings_view(uint8_t tag) { (void)tag; return &g_stored; }
float cs_noun_get(uint8_t noun, uint8_t ch, uint8_t index) {
    (void)index;
    return noun == CS_NOUN_AUTOMATION_ARM ? cs_auto_armed() : g_val[noun][ch];
}

static struct { uint8_t a, why, ev; } g_note[256];
static int g_notes;
void notify_push_cs_automation(uint8_t a, uint8_t why, uint8_t ev) {
    if (g_notes < 256) { g_note[g_notes].a = a; g_note[g_notes].why = why; g_note[g_notes].ev = ev; }
    g_notes++;
}
static int notes(int a, int why) {
    int n = 0;
    for (int i = 0; i < g_notes && i < 256; i++) n += (a < 0 || g_note[i].a == a) && g_note[i].why == why;
    return n;
}

// ---- The sequencer's surroundings ------------------------------------------------------------------

typedef struct { bool pending; float value; } CsOpState;
typedef struct { uint32_t pend_mask; } CsMultiOp;
static CsMacroConfig s_macros;
static uint8_t s_macro_run = 0xFF, s_macro_step;
static bool s_auto_dispatch;
static uint32_t s_macro_delay;
static bool s_macro_fired, s_macro_auto;
static CsOpState s_macro_op;
static CsMultiOp s_macro_mop;
static CsMacroStep s_macro_cur;
static int g_dispatched;

static bool cs_binding_multi(const CsBinding *b) { return cs_targets_multi(b->targets); }
static void model_set(const CsBinding *b) {
    g_dispatched++;
    switch (b->noun) {
        case CS_NOUN_PRESET_PREVIOUS:
            if (g_previous == 0xFF) return;
            g_next_preset = g_previous;
            g_load_queued = true;
            g_land_ms = 60;
            return;
        case CS_NOUN_PRESET:
            g_next_preset = b->value;
            g_load_queued = true;
            g_land_ms = 60;
            return;
        case CS_NOUN_INPUT_SOURCE:
            g_next_input = b->value;
            input_source_change_pending = true;
            g_land_ms = 700;
            return;
        case CS_NOUN_AUTOMATION_ARM: cs_auto_set_arm((uint8_t)b->value); return;
        default: break;
    }
    float v = b->action == CS_ACT_TOGGLE ? !g_val[b->noun][cs_first_target(b->targets)] : b->value;
    if (!b->targets) { g_val[b->noun][0] = v; return; }
    for (uint32_t m = b->targets; m; m &= m - 1) g_val[b->noun][__builtin_ctz(m)] = v;
}
static void cs_multi_press(const CsBinding *b, CsMultiOp *mop) { (void)mop; model_set(b); }
static void cs_button_press(const CsBinding *b, CsOpState *op) { (void)op; model_set(b); }

#include "macro.inc"

static int g_restart_ms;
static void user_preset(int p) {
    if (p == (int)g_val[CS_NOUN_PRESET][0]) return;
    g_previous = (uint8_t)g_val[CS_NOUN_PRESET][0];
    g_val[CS_NOUN_PRESET][0] = (float)p;
}

// A receiver restart: the format reads PCM and the lock drops until it ends.
static float g_true_format;
static void restart_receiver(int ms) {
    g_spdif_restart = true;
    g_restart_ms = ms;
    g_val[CS_NOUN_SPDIF_FORMAT][0] = 0;
    g_val[CS_NOUN_SPDIF_LOCK][0] = 0;
}
static void source_format(int f) {
    g_true_format = (float)f;
    if (!g_restart_ms) g_val[CS_NOUN_SPDIF_FORMAT][0] = (float)f;
}

static void run_ms(int ms) {
    while (ms-- > 0) {
        g_now += 1000;
        g_tick++;
        if (g_land_ms && !--g_land_ms) {
            if (g_next_preset >= 0) { user_preset(g_next_preset); restart_receiver(400); }
            if (g_next_input >= 0) g_val[CS_NOUN_INPUT_SOURCE][0] = (float)g_next_input;
            g_next_preset = g_next_input = -1;
            g_load_queued = input_source_change_pending = false;
            g_now += (uint64_t)g_land_block_ms * 1000;
        }
        if (g_restart_ms) {
            g_restart_ms--;
            if (g_restart_ms == 200) {   // locked again; the restart query still holds 200 ms
                g_val[CS_NOUN_SPDIF_LOCK][0] = 1;
                g_val[CS_NOUN_SPDIF_FORMAT][0] = g_true_format;
            }
            if (!g_restart_ms) g_spdif_restart = false;
        }
        if (s_macro_run == 0xFF && !cs_auto_wants_tick()) continue;
        if (s_macro_run != 0xFF) cs_tick_macro();
        cs_auto_tick(g_tick, g_now);
    }
}

// ---- Fixtures --------------------------------------------------------------------------------------

#define EN   CS_AUTO_FLAG_ENABLED
#define BOOT CS_AUTO_FLAG_FIRE_AT_BOOT
#define ALL  CS_AUTO_FLAG_ALL_EVENTS
#define GATE CS_AUTO_FLAG_GATE_MANUAL

static CsAutoTerm term(uint8_t noun, uint8_t op, int value) {
    return (CsAutoTerm){.noun = noun, .op = op, .value = (int16_t)value};
}
static CsMacroStep step(uint8_t noun, uint8_t action, int value) {
    return (CsMacroStep){.noun = noun, .action = action, .value = (int16_t)value};
}
static void macro(int m, int n, const CsMacroStep *s) {
    memcpy(s_macros.macros[m].steps, s, (size_t)n * sizeof *s);
    s_macros.macros[m].step_count = (uint8_t)n;
}
#define MACRO(m, ...) do { CsMacroStep s_[] = {__VA_ARGS__}; macro(m, (int)(sizeof s_ / sizeof *s_), s_); } while (0)

// A fresh device, past its boot window unless `boot` is set.
static void reset(bool boot) {
    memset(g_val, 0, sizeof g_val);
    memset(&s_macros, 0, sizeof s_macros);
    memset(&g_stored, 0, sizeof g_stored);
    memset((void *)&global_status, 0, sizeof global_status);
    memset(s_fire_count, 0, sizeof s_fire_count);
    g_load_queued = bulk_params_pending = input_source_change_pending = false;
    g_streaming = g_spdif_restart = g_input_restart = g_revert = false;
    g_land_ms = g_land_block_ms = g_restart_ms = g_notes = g_dispatched = 0;
    g_next_preset = g_next_input = -1;
    g_previous = 0xFF;
    g_true_format = 0;
    s_macro_run = 0xFF;
    g_now += 60000000;
    s_last_fired = 0xFF;
    cs_auto_load_stored();
    cs_auto_boot();
    if (!boot) g_now += 10000000;
}
static uint8_t arm(int a, CsAutoTrigger t) { return cs_auto_apply_trigger((uint8_t)a, &t); }
static int runs(int a) { return s_fire_count[a]; }

// ---- Validation ------------------------------------------------------------------------------------

static void test_validation(void) {
    reset(false);
    CsAutoTrigger ok = {.flags = EN, .events = {term(CS_NOUN_SPDIF_LOCK, CS_AUTO_OP_EQ, 1)}};
    CHECK(arm(0, ok) == PIN_CONFIG_SUCCESS, "plain trigger");
    CHECK(arm(0, (CsAutoTrigger){0}) == PIN_CONFIG_SUCCESS, "all zero clears");
    CHECK(arm(0, (CsAutoTrigger){.flags = EN}) == CS_STATUS_INVALID_TRIGGER, "enabled needs an event");
    CHECK(arm(8, ok) == CS_STATUS_INVALID_MACRO, "index range");

    static const struct { const char *what; CsAutoTerm t; uint8_t want; } k[] = {
        {"unknown op", {CS_NOUN_USER_MUTE, 5, 0, 0, 0, 1}, CS_STATUS_INVALID_TRIGGER},
        {"empty term with a value", {0, 0, 0, 0, 0, 1}, CS_STATUS_INVALID_TRIGGER},
        {"unknown noun", {CS_NOUN_COUNT, 1, 0, 0, 0, 0}, CS_STATUS_INVALID_TRIGGER},
        {"macro noun", {CS_NOUN_MACRO, 1, 0, 0, 0, 0}, CS_STATUS_INVALID_TRIGGER},
        {"trigger-only noun", {CS_NOUN_PRESET_SAVE, 1, 0, 0, 0, 0}, CS_STATUS_INVALID_TRIGGER},
        {"previous preset", {CS_NOUN_PRESET_PREVIOUS, 1, 0, 0, 0, 0}, CS_STATUS_INVALID_TRIGGER},
        {"text noun", {CS_NOUN_BT_TITLE, 1, 0, 0, 0, 0}, CS_STATUS_INVALID_TRIGGER},
        {"page value", {CS_NOUN_PAGE_VALUE, 1, 0, 0, 0, 0}, CS_STATUS_INVALID_TRIGGER},
        {"order on a bool", {CS_NOUN_USER_MUTE, 3, 0, 0, 0, 1}, CS_STATUS_INVALID_TRIGGER},
        {"equality on a level", {CS_NOUN_INPUT_LEVEL_MAX, 1, 0, 0, 0, 0}, CS_STATUS_INVALID_TRIGGER},
        {"bool value", {CS_NOUN_USER_MUTE, 1, 0, 0, 0, 2}, CS_STATUS_INVALID_VALUE},
        {"enum value", {CS_NOUN_SPDIF_FORMAT, 1, 0, 0, 0, 4}, CS_STATUS_INVALID_VALUE},
        {"last enum value", {CS_NOUN_SPDIF_FORMAT, 2, 0, 0, 0, 3}, PIN_CONFIG_SUCCESS},
        {"level below range", {CS_NOUN_INPUT_LEVEL_MAX, 3, 0, 0, 0, -61 * 256}, CS_STATUS_INVALID_VALUE},
        {"no channel", {CS_NOUN_OUTPUT_MUTE, 1, 0, 0, 0, 1}, CS_STATUS_INVALID_TARGET},
        {"channel on a global noun", {CS_NOUN_USER_MUTE, 1, 0, 0, 1, 1}, CS_STATUS_INVALID_TARGET},
        {"require all, one channel", {CS_NOUN_OUTPUT_MUTE, 1, 0x80, 0, 1, 1}, CS_STATUS_INVALID_TRIGGER},
        {"require all, two channels", {CS_NOUN_OUTPUT_MUTE, 1, 0x80, 0, 3, 1}, PIN_CONFIG_SUCCESS},
        {"unknown flag", {CS_NOUN_OUTPUT_MUTE, 1, 0x40, 0, 3, 1}, CS_STATUS_INVALID_TRIGGER},
        {"aux slot", {CS_NOUN_AUX, 1, 0, 0, 1 << 4, 1}, PIN_CONFIG_SUCCESS},
        {"not an aux slot", {CS_NOUN_AUX, 1, 0, 0, 1 << 5, 1}, CS_STATUS_INVALID_AUX},
    };
    for (size_t i = 0; i < sizeof k / sizeof *k; i++) {
        CsAutoTrigger e = {.events = {k[i].t}}, c = {.conditions = {k[i].t}};
        CHECK(arm(1, e) == k[i].want, "%s as an event: 0x%02x", k[i].what, arm(1, e));
        CHECK(arm(1, c) == k[i].want, "%s as a condition: 0x%02x", k[i].what, arm(1, c));
    }
    CsAutoTrigger bad = ok;
    bad.flags |= 0x10;
    CHECK(arm(0, bad) == CS_STATUS_INVALID_TRIGGER, "undefined flag");
    bad = ok;
    bad.reserved = 1;
    CHECK(arm(0, bad) == CS_STATUS_INVALID_TRIGGER, "reserved byte");
    g_revert = true;
    CHECK(arm(0, ok) == CS_STATUS_BUSY, "refused while a revert runs");
}

// ---- Timing and logic ------------------------------------------------------------------------------

static void test_delays(void) {
    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    arm(0, (CsAutoTrigger){.flags = EN, .hold_off = 50, .events = {term(CS_NOUN_USER_MUTE, CS_AUTO_OP_EQ, 1)}});
    run_ms(50);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(450);
    CHECK(runs(0) == 0, "hold-off not reached");
    g_val[CS_NOUN_USER_MUTE][0] = 0; run_ms(20);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(450);
    CHECK(runs(0) == 0, "a dropout restarts the hold-off");
    run_ms(100);
    CHECK(runs(0) == 1 && g_val[CS_NOUN_LOUDNESS][0] == 1, "fires after the hold-off: %d", runs(0));
    run_ms(5000);
    CHECK(runs(0) == 1, "once while it stays true");
    g_val[CS_NOUN_USER_MUTE][0] = 0; run_ms(1900);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(2000);
    CHECK(runs(0) == 1, "back before the default 2 s release: no second run");
    g_val[CS_NOUN_USER_MUTE][0] = 0; run_ms(2100);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(600);
    CHECK(runs(0) == 2, "rearmed after the release");

    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    arm(0, (CsAutoTrigger){.flags = EN, .hold_off = 65535, .events = {term(CS_NOUN_USER_MUTE, CS_AUTO_OP_EQ, 1)}});
    run_ms(20);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(655000);
    CHECK(runs(0) == 0, "longest hold-off still waiting");
    run_ms(500);
    CHECK(runs(0) == 1, "longest hold-off fires");

    // A loop stall just before the change is first seen is not time the event held.
    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    arm(0, (CsAutoTrigger){.flags = EN, .hold_off = 20, .events = {term(CS_NOUN_USER_MUTE, CS_AUTO_OP_EQ, 1)}});
    run_ms(50);
    g_val[CS_NOUN_USER_MUTE][0] = 1; g_now += 249000; run_ms(150);
    CHECK(runs(0) == 0, "stall not credited to the hold-off");
    run_ms(100);
    CHECK(runs(0) == 1, "and it fires on time after it");
}

static void test_logic(void) {
    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    MACRO(1, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    CsAutoTrigger t = {.flags = EN, .release = 1, .events = {term(CS_NOUN_USER_MUTE, CS_AUTO_OP_EQ, 1),
                                                            term(CS_NOUN_SPDIF_LOCK, CS_AUTO_OP_EQ, 1)}};
    arm(0, t);
    t.flags |= ALL;
    arm(1, t);
    run_ms(50);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(50);
    CHECK(runs(0) == 1 && runs(1) == 0, "any fires on the first, all waits");
    g_val[CS_NOUN_SPDIF_LOCK][0] = 1; run_ms(50);
    CHECK(runs(0) == 2 && runs(1) == 1, "any fires on the second too, all fires once: %d %d", runs(0), runs(1));
    CHECK(s_last_event == 1, "status names the event behind the last run");
    g_val[CS_NOUN_USER_MUTE][0] = 0; run_ms(50);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(50);
    CHECK(runs(1) == 2, "all fires again once one event has gone and come back");

    // Placeholders match nothing, not even "differs from".
    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    g_val[CS_NOUN_SAMPLE_RATE][0] = 0;
    arm(0, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_SAMPLE_RATE, CS_AUTO_OP_NE, 0),
                                                   term(CS_NOUN_WIFI_RSSI, CS_AUTO_OP_LT, -70 * 256)}});
    g_val[CS_NOUN_WIFI_RSSI][0] = -50; run_ms(50);
    g_val[CS_NOUN_WIFI_RSSI][0] = -100;
    g_val[CS_NOUN_SAMPLE_RATE][0] = 255; run_ms(50);
    CHECK(runs(0) == 0, "no reading, no event");
    g_val[CS_NOUN_WIFI_RSSI][0] = -80; run_ms(50);
    CHECK(runs(0) == 1, "a weak signal is a reading");
    g_val[CS_NOUN_SAMPLE_RATE][0] = 2; run_ms(50);
    CHECK(runs(0) == 2, "a real rate is a reading");

    // Several channels: any, or every one.
    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    MACRO(1, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    CsAutoTerm m = {.noun = CS_NOUN_OUTPUT_MUTE, .op = CS_AUTO_OP_EQ, .targets = 0x5, .value = 1};
    arm(0, (CsAutoTrigger){.flags = EN, .events = {m}});
    m.flags = CS_FLAG_REQUIRE_ALL;
    arm(1, (CsAutoTrigger){.flags = EN, .events = {m}});
    run_ms(50);
    g_val[CS_NOUN_OUTPUT_MUTE][1] = 1; run_ms(50);
    CHECK(runs(0) == 0 && runs(1) == 0, "a channel outside the mask");
    g_val[CS_NOUN_OUTPUT_MUTE][2] = 1; run_ms(50);
    CHECK(runs(0) == 1 && runs(1) == 0, "one channel of two");
    g_val[CS_NOUN_OUTPUT_MUTE][0] = 1; run_ms(50);
    CHECK(runs(0) == 1 && runs(1) == 1, "both channels");
}

static void test_levels(void) {
    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    MACRO(1, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 0));
    CsAutoTerm on = term(CS_NOUN_INPUT_LEVEL_MAX, CS_AUTO_OP_GE, -40 * 256);
    CsAutoTerm off = {.noun = CS_NOUN_LEVEL, .op = CS_AUTO_OP_LT, .targets = 1, .value = -40 * 256};
    arm(0, (CsAutoTrigger){.flags = EN, .events = {on}});
    arm(1, (CsAutoTrigger){.flags = EN, .hold_off = 100, .events = {off}});
    global_status.peaks[1] = 330;   // -39.9 dB
    run_ms(50);
    CHECK(runs(0) == 0, "a frozen meter with nothing playing is silence");
    g_streaming = true;
    global_status.peaks[0] = 3000;
    run_ms(50);
    CHECK(runs(0) == 1, "signal present");
    run_ms(2100);
    g_streaming = false; run_ms(500);
    CHECK(runs(1) == 0, "quiet, still in the hold-off");
    run_ms(700);
    CHECK(runs(1) == 1, "stopped audio counts as quiet");
    // The bottom of the range: silence is below it, and an idle source is not at it.
    CHECK(peak_threshold(-60 * 256) > 0, "below -60 dB can be true");
    static const int db[] = {0, -1, -20, -40, -59, -60};
    for (size_t i = 0; i < sizeof db / sizeof *db; i++) {
        uint16_t thr = peak_threshold((int16_t)(db[i] * 256));
        float at = 20.0f * log10f(thr / 32767.0f);
        CHECK(thr <= 32767 && at >= db[i] - 0.001f && at < db[i] + 0.3f, "threshold %d dB: %u", db[i], thr);
    }
}

// ---- Queue -----------------------------------------------------------------------------------------

static void test_queue(void) {
    reset(false);
    CsMacroStep slow = step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1);
    slow.pre_delay = 100;   // 1 s
    MACRO(0, step(CS_NOUN_LEVELLER, CS_ACT_SET, 1));
    MACRO(1, step(CS_NOUN_CROSSFEED, CS_ACT_SET, 1));
    MACRO(3, slow);
    CsAutoTrigger t = {.flags = EN, .release = 1, .events = {term(CS_NOUN_USER_MUTE, CS_AUTO_OP_EQ, 1)}};
    arm(1, t);
    arm(0, t);
    run_ms(50);
    CHECK(control_surfaces_macro_fire(3) == PIN_CONFIG_SUCCESS, "manual run");
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(200);
    CHECK(s_pending == 3 && runs(0) == 0 && s_macro_run == 3, "automatic runs wait for a manual one");
    run_ms(900);
    CHECK(runs(0) == 1 && runs(1) == 1 && g_note[0].a == 0 && g_note[1].a == 1, "then run lowest first");
    CHECK(g_val[CS_NOUN_LOUDNESS][0] == 1, "the manual run finished");

    g_notes = 0;
    g_val[CS_NOUN_USER_MUTE][0] = 0; run_ms(50);
    control_surfaces_macro_fire(3);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(100);
    g_val[CS_NOUN_USER_MUTE][0] = 0; run_ms(1200);
    CHECK(runs(0) == 1 && notes(-1, CS_AUTO_NOTE_EVENT_ENDED) == 2, "over before its turn: dropped");

    // A manual fire cancels an automatic run; what waits runs afterwards.
    reset(false);
    MACRO(0, slow);
    MACRO(1, step(CS_NOUN_CROSSFEED, CS_ACT_SET, 1));
    MACRO(3, step(CS_NOUN_LEVELLER, CS_ACT_SET, 1));
    arm(0, t);
    arm(1, t);
    run_ms(50);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(100);
    CsAutoStatusPacket st;
    cs_auto_get_status(&st);
    CHECK(st.running == 0 && st.pending_mask == 2 && st.state == CS_AUTO_STATE_ARMED, "status while one runs");
    control_surfaces_macro_fire(3); run_ms(100);
    CHECK(g_val[CS_NOUN_LOUDNESS][0] == 0 && g_val[CS_NOUN_LEVELLER][0] == 1 && runs(1) == 1, "cancel, then the queue");

    // Conditions are read when the run starts.
    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    t.conditions[0] = term(CS_NOUN_INPUT_SOURCE, CS_AUTO_OP_EQ, 1);
    t.conditions[2] = term(CS_NOUN_PRESET, CS_AUTO_OP_NE, 5);
    arm(0, t);
    run_ms(50);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(50);
    CHECK(runs(0) == 0 && notes(0, CS_AUTO_NOTE_CONDITION_FALSE) == 1, "a false condition drops the run");
    g_val[CS_NOUN_INPUT_SOURCE][0] = 1; run_ms(500);
    CHECK(runs(0) == 0, "a condition coming true starts nothing");
    g_val[CS_NOUN_USER_MUTE][0] = 0; run_ms(50);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(50);
    CHECK(runs(0) == 1, "every condition true");
}

// ---- The device's own dropouts and changes ---------------------------------------------------------

// Spec section 1.4.
static void arm_dts_pair(void) {
    MACRO(0, step(CS_NOUN_PRESET, CS_ACT_SET, 2));
    MACRO(1, step(CS_NOUN_PRESET_PREVIOUS, CS_ACT_TRIGGER, 0));
    arm(0, (CsAutoTrigger){.flags = EN | BOOT, .hold_off = 50, .events = {term(CS_NOUN_SPDIF_FORMAT, CS_AUTO_OP_EQ, 2)},
                           .conditions = {term(CS_NOUN_INPUT_SOURCE, CS_AUTO_OP_EQ, 1)}});
    arm(1, (CsAutoTrigger){.flags = EN | BOOT, .hold_off = 50, .events = {term(CS_NOUN_SPDIF_FORMAT, CS_AUTO_OP_NE, 2)},
                           .conditions = {term(CS_NOUN_PRESET, CS_AUTO_OP_EQ, 2)}});
}

static void test_dts_pair(void) {
    reset(false);
    g_val[CS_NOUN_INPUT_SOURCE][0] = 1;
    g_val[CS_NOUN_SPDIF_LOCK][0] = 1;
    g_val[CS_NOUN_PRESET][0] = 4;
    arm_dts_pair();
    run_ms(3000);
    CHECK(runs(0) + runs(1) == 0, "nothing on PCM");
    source_format(2); run_ms(10000);
    CHECK(g_val[CS_NOUN_PRESET][0] == 2 && runs(0) == 1 && runs(1) == 0, "DTS loads the preset once: %d %d", runs(0), runs(1));
    restart_receiver(400); run_ms(5000);
    CHECK(runs(0) == 1 && runs(1) == 0, "a flash write's restart fires nothing");
    source_format(0); run_ms(10000);
    CHECK(g_val[CS_NOUN_PRESET][0] == 4 && runs(0) == 1 && runs(1) == 1, "and back once: %d %d", runs(0), runs(1));
    source_format(2); run_ms(5000);
    user_preset(7);
    source_format(0); run_ms(5000);
    CHECK(g_val[CS_NOUN_PRESET][0] == 7 && runs(1) == 1, "a preset the user picked stays");

    // A run whose condition reads the restarting receiver waits for it.
    reset(false);
    source_format(2);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    arm(0, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_USER_MUTE, CS_AUTO_OP_EQ, 1)},
                           .conditions = {term(CS_NOUN_SPDIF_FORMAT, CS_AUTO_OP_EQ, 2)}});
    run_ms(50);
    restart_receiver(400);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(200);
    CHECK(runs(0) == 0 && s_pending == 1, "held while the receiver restarts");
    run_ms(400);
    CHECK(runs(0) == 1, "then judged on the real format");
}

// A flash write restarts whichever input is playing, so its level drops out for a moment.
static void test_input_restart(void) {
    reset(false);
    g_streaming = g_val[CS_NOUN_USB_STREAMING][0] = 1;
    global_status.peaks[0] = 3000;
    for (uint8_t i = 0; i < 4; i++) MACRO(i, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    arm(0, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_INPUT_LEVEL_MAX, CS_AUTO_OP_LT, -50 * 256)}});
    arm(1, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_USB_STREAMING, CS_AUTO_OP_EQ, 0)}});
    arm(2, (CsAutoTrigger){.flags = EN, .events = {{CS_NOUN_LEVEL, CS_AUTO_OP_LT, 0, 0, 1, -50 * 256}}});
    arm(3, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_USER_MUTE, CS_AUTO_OP_EQ, 1)}});
    run_ms(100);
    g_input_restart = true; g_streaming = g_val[CS_NOUN_USB_STREAMING][0] = 0; run_ms(400);
    CHECK(runs(0) + runs(1) + runs(2) == 0, "the gap fires nothing: %d %d %d", runs(0), runs(1), runs(2));
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(50);
    CHECK(runs(3) == 1, "other events keep working");
    g_streaming = g_val[CS_NOUN_USB_STREAMING][0] = 1; g_input_restart = false; run_ms(400);
    CHECK(runs(0) + runs(1) + runs(2) == 0, "nor does the return");
    g_streaming = g_val[CS_NOUN_USB_STREAMING][0] = 0; run_ms(100);
    CHECK(runs(0) == 1 && runs(1) == 1 && runs(2) == 1, "a real stop does: %d %d %d", runs(0), runs(1), runs(2));
}

static void test_own_changes(void) {
    // An automatic preset load does not set off "when preset is 3"; a manual one does.
    reset(false);
    MACRO(0, step(CS_NOUN_PRESET, CS_ACT_SET, 3));
    MACRO(1, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    arm(0, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_SPDIF_FORMAT, CS_AUTO_OP_EQ, 1)}});
    arm(1, (CsAutoTrigger){.flags = EN, .release = 1, .events = {term(CS_NOUN_PRESET, CS_AUTO_OP_EQ, 3)}});
    run_ms(50);
    source_format(1); run_ms(3000);
    CHECK(runs(0) == 1 && runs(1) == 0 && g_val[CS_NOUN_PRESET][0] == 3, "own preset load is not an event");
    user_preset(1); run_ms(50);
    user_preset(3); run_ms(50);
    CHECK(runs(1) == 1, "the user's is");
    user_preset(1); run_ms(50);
    control_surfaces_macro_fire(0); run_ms(1000);
    CHECK(runs(1) == 2, "and so is a macro started by hand");

    // An input switch lands long after its one-step run has ended.
    reset(false);
    MACRO(0, step(CS_NOUN_INPUT_SOURCE, CS_ACT_SET, 1));
    MACRO(1, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    MACRO(2, step(CS_NOUN_CROSSFEED, CS_ACT_SET, 1));
    arm(0, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_USER_MUTE, CS_AUTO_OP_EQ, 1)}});
    arm(1, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_INPUT_SOURCE, CS_AUTO_OP_EQ, 1)}});
    arm(2, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_SPDIF_LOCK, CS_AUTO_OP_EQ, 1)}});
    run_ms(50);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(20);
    CHECK(runs(0) == 1 && input_source_change_pending, "switch queued");
    run_ms(100);
    CHECK(s_macro_run == 0xFF, "run over before the switch lands");
    run_ms(2000);
    CHECK(g_val[CS_NOUN_INPUT_SOURCE][0] == 1 && runs(1) == 0, "the late landing is still its own change");
    g_val[CS_NOUN_SPDIF_LOCK][0] = 1; run_ms(50);
    CHECK(runs(2) == 1, "a read-only consequence is an event");

    // The pass that lands the change can block for longer than the marks last.
    reset(false);
    g_land_block_ms = 520;
    MACRO(0, step(CS_NOUN_PRESET, CS_ACT_SET, 3));
    MACRO(1, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    arm(0, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_USER_MUTE, CS_AUTO_OP_EQ, 1)}});
    arm(1, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_PRESET, CS_AUTO_OP_EQ, 3)}});
    run_ms(50);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(3000);
    CHECK(runs(0) == 1 && g_val[CS_NOUN_PRESET][0] == 3 && runs(1) == 0, "a slow landing is still its own change");

    // The user changing something else during the run still counts.
    reset(false);
    CsMacroStep late = step(CS_NOUN_CROSSFEED, CS_ACT_SET, 1);
    late.pre_delay = 50;
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1), late);
    MACRO(1, step(CS_NOUN_LEVELLER, CS_ACT_SET, 1));
    MACRO(2, step(CS_NOUN_LEVELLER, CS_ACT_SET, 1));
    arm(0, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_USER_MUTE, CS_AUTO_OP_EQ, 1)}});
    arm(1, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_LOUDNESS, CS_AUTO_OP_EQ, 1)}});
    arm(2, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_PRESET, CS_AUTO_OP_EQ, 6)}});
    run_ms(50);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(50);
    user_preset(6); run_ms(50);
    control_surfaces_macro_fire(7);   // empty macro: a button that only cancels
    run_ms(2000);
    CHECK(runs(1) == 0 && runs(2) == 1, "cancelled run keeps its marks, unrelated change fires: %d %d", runs(1), runs(2));
    CHECK(g_val[CS_NOUN_CROSSFEED][0] == 0, "and the run was cancelled");
}

// ---- Breaker, boot, arming, gate -------------------------------------------------------------------

static void test_breaker(void) {
    // A loop through a read-only noun: every run makes its own event go away and come back.
    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_TOGGLE, 0));
    CsAutoTrigger t = {.flags = EN, .release = 1, .events = {term(CS_NOUN_SPDIF_LOCK, CS_AUTO_OP_EQ, 1)}};
    arm(0, t);
    run_ms(20);
    for (int i = 0; i < 20; i++) {
        g_val[CS_NOUN_SPDIF_LOCK][0] = 1; run_ms(50);
        g_val[CS_NOUN_SPDIF_LOCK][0] = 0; run_ms(50);
    }
    CHECK(runs(0) == 8 && s_tripped == 1 && notes(0, CS_AUTO_NOTE_TRIPPED) == 1, "fast loop: %d runs", runs(0));
    CHECK(control_surfaces_macro_fire(0) == PIN_CONFIG_SUCCESS, "manual fires still work");
    run_ms(10);
    cs_auto_set_arm(CS_AUTO_ARM_ON);
    CHECK(s_tripped == 1, "arming alone keeps the trip");
    cs_auto_set_arm(CS_AUTO_ARM_RESET);
    run_ms(50);
    g_val[CS_NOUN_SPDIF_LOCK][0] = 1; run_ms(50);
    CHECK(s_tripped == 0 && runs(0) == 9, "reset by the arm command");

    // With its next refill a tripped one watches again, and what is true by then does not fire.
    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_TOGGLE, 0));
    arm(0, t); run_ms(20);
    for (int i = 0; i < 9; i++) {
        g_val[CS_NOUN_SPDIF_LOCK][0] = 1; run_ms(50);
        g_val[CS_NOUN_SPDIF_LOCK][0] = 0; run_ms(50);
    }
    CHECK(runs(0) == 8 && s_tripped == 1, "tripped again");
    CHECK(cs_auto_wants_tick(), "the tick goes on for the refill");
    g_val[CS_NOUN_SPDIF_LOCK][0] = 1; run_ms(180000);
    CHECK(!s_tripped && runs(0) == 8, "back after 3 minutes, without a run: %d", runs(0));
    g_val[CS_NOUN_SPDIF_LOCK][0] = 0; run_ms(50);
    g_val[CS_NOUN_SPDIF_LOCK][0] = 1; run_ms(50);
    CHECK(runs(0) == 9, "and the next event fires: %d", runs(0));

    // Once a minute is held to the refill rate; every four minutes never trips.
    for (int slow = 0; slow < 2; slow++) {
        reset(false);
        MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_TOGGLE, 0));
        arm(0, t); run_ms(20);
        for (int i = 0; i < 40; i++) {
            g_val[CS_NOUN_SPDIF_LOCK][0] = 1; run_ms(slow ? 200000 : 30000);
            g_val[CS_NOUN_SPDIF_LOCK][0] = 0; run_ms(slow ? 40000 : 30000);
        }
        if (slow) CHECK(runs(0) == 40 && !s_tripped, "4 minute cycle: %d runs", runs(0));
        else      CHECK(runs(0) >= 19 && runs(0) <= 22 && notes(0, CS_AUTO_NOTE_TRIPPED) > 0, "1 minute cycle: %d runs", runs(0));
    }
}

static void test_boot(void) {
    for (int flag = 0; flag < 2; flag++) {
        reset(false);
        MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
        MACRO(1, step(CS_NOUN_CROSSFEED, CS_ACT_SET, 1));
        uint8_t f = (uint8_t)(EN | (flag ? BOOT : 0));
        CsMacroConfig keep = s_macros;
        reset(true);
        s_macros = keep;
        g_stored = (CsAutoConfig){.version = 1, .triggers = {
            {.flags = f, .events = {term(CS_NOUN_USER_MUTE, CS_AUTO_OP_EQ, 0)}},
            {.flags = f, .events = {term(CS_NOUN_SPDIF_LOCK, CS_AUTO_OP_EQ, 1)}}}};
        cs_auto_load_stored();
        cs_auto_boot();
        CsAutoStatusPacket st;
        cs_auto_get_status(&st);
        CHECK(st.state == (CS_AUTO_STATE_ARMED | CS_AUTO_STATE_BOOT_WINDOW), "boot window open");
        run_ms(300);
        g_val[CS_NOUN_SPDIF_LOCK][0] = 1; run_ms(9000);
        CHECK(runs(0) == flag && runs(1) == flag, "flag %d in the window: %d %d", flag, runs(0), runs(1));
        run_ms(2000);
        cs_auto_get_status(&st);
        CHECK(st.state == CS_AUTO_STATE_ARMED && runs(0) == flag && runs(1) == flag, "nothing at its end");
        g_val[CS_NOUN_SPDIF_LOCK][0] = 0; run_ms(2200);
        g_val[CS_NOUN_SPDIF_LOCK][0] = 1; run_ms(50);
        CHECK(runs(1) == flag + 1, "a change after the window fires");
    }
}

static void test_arming(void) {
    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    MACRO(1, step(CS_NOUN_AUTOMATION_ARM, CS_ACT_SET, 0));
    CsAutoTrigger t = {.flags = EN | BOOT, .release = 1, .events = {term(CS_NOUN_USER_MUTE, CS_AUTO_OP_EQ, 1)}};
    g_val[CS_NOUN_USER_MUTE][0] = 1;
    arm(0, t); run_ms(500);
    CHECK(runs(0) == 0, "an edit takes the current state as its start");
    cs_auto_set_arm(CS_AUTO_ARM_OFF);
    CHECK(!cs_auto_armed() && !cs_auto_wants_tick() && (s_auto.flags & CS_AUTO_CFG_DISARMED), "disarmed");
    g_val[CS_NOUN_USER_MUTE][0] = 0; run_ms(100);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(100);
    cs_auto_set_arm(CS_AUTO_ARM_ON); run_ms(100);
    CHECK(runs(0) == 0, "arming starts from the current state");
    g_val[CS_NOUN_USER_MUTE][0] = 0; run_ms(100);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(100);
    CHECK(runs(0) == 1, "and then watches");

    // One automation switching the others off drops what waits.
    arm(1, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_SPDIF_LOCK, CS_AUTO_OP_EQ, 1)}});
    arm(2, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_SPDIF_LOCK, CS_AUTO_OP_EQ, 1)}});
    MACRO(2, step(CS_NOUN_CROSSFEED, CS_ACT_SET, 1));
    run_ms(20);
    g_val[CS_NOUN_SPDIF_LOCK][0] = 1; run_ms(100);
    CHECK(!cs_auto_armed() && !s_pending, "disarmed by an automation");

    // Switched off by an automation, the stored switch stays on until someone keeps the change.
    CsAutoConfig stored;
    cs_auto_to_store(&stored);
    CHECK(cs_auto_arm_temporary() && !(stored.flags & CS_AUTO_CFG_DISARMED), "a temporary switch is not stored");
    cs_auto_arm_undo();
    CHECK(cs_auto_armed() && !cs_auto_arm_temporary(), "undone");
    cs_auto_set_arm(CS_AUTO_ARM_OFF);
    cs_auto_arm_keep();
    cs_auto_to_store(&stored);
    CHECK(!cs_auto_arm_temporary() && (stored.flags & CS_AUTO_CFG_DISARMED), "kept");

    // Revert: the stored set replaces the live one without firing.
    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    g_stored = (CsAutoConfig){.version = 1, .triggers = {t}};
    g_stored.triggers[1].flags = 0x40;   // implausible
    g_val[CS_NOUN_USER_MUTE][0] = 1;
    g_revert = true;
    CsAutoTrigger got;
    cs_auto_get_trigger(0, &got);
    CHECK(!memcmp(&got, &t, sizeof t), "reads answer from the stored set during a revert");
    cs_auto_load_stored();
    g_revert = false;
    run_ms(500);
    CHECK(runs(0) == 0 && s_auto.triggers[1].flags == 0, "revert fires nothing and drops nonsense");
    g_stored.version = 2;
    cs_auto_load_stored();
    CHECK(!cs_auto_wants_tick(), "a future version loads as empty");
}

static void test_gate(void) {
    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    arm(0, (CsAutoTrigger){.flags = GATE, .conditions = {term(CS_NOUN_INPUT_SOURCE, CS_AUTO_OP_EQ, 1)}});
    CHECK(control_surfaces_macro_fire(0) == CS_STATUS_CONDITION_FALSE && s_macro_run == 0xFF, "gate shut");
    CHECK(notes(0, CS_AUTO_NOTE_MANUAL_REFUSED) == 1 && g_note[0].ev == 0xFF, "and reported");
    g_val[CS_NOUN_INPUT_SOURCE][0] = 1;
    CHECK(control_surfaces_macro_fire(0) == PIN_CONFIG_SUCCESS, "gate open");
    run_ms(20);
    CHECK(g_val[CS_NOUN_LOUDNESS][0] == 1 && runs(0) == 0, "a manual run is not counted");
    g_val[CS_NOUN_INPUT_SOURCE][0] = 0;
    arm(0, (CsAutoTrigger){.conditions = {term(CS_NOUN_INPUT_SOURCE, CS_AUTO_OP_EQ, 1)}});
    CHECK(control_surfaces_macro_fire(0) == PIN_CONFIG_SUCCESS, "ungated ignores the conditions");

    for (int op = CS_AUTO_OP_EQ; op <= CS_AUTO_OP_NE; op++) {
        arm(0, (CsAutoTrigger){.flags = GATE, .conditions = {term(CS_NOUN_SPDIF_FORMAT, (uint8_t)op, 2)}});
        source_format(op == CS_AUTO_OP_EQ ? 2 : 0);
        CHECK(control_surfaces_macro_fire(0) == PIN_CONFIG_SUCCESS, "format gate open, op %d", op);
        restart_receiver(400); run_ms(50);
        CHECK(control_surfaces_macro_fire(0) == CS_STATUS_CONDITION_FALSE, "shut during a restart, op %d", op);
        run_ms(500);
        CHECK(control_surfaces_macro_fire(0) == PIN_CONFIG_SUCCESS, "open again after it, op %d", op);
        run_ms(20);
    }
}

// A paused term must not carry a stale state into an edited trigger or a queued run.
static void test_held_events(void) {
    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    g_val[CS_NOUN_CROSSFEED][0] = 1;
    arm(0, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_CROSSFEED, CS_AUTO_OP_EQ, 1)}});
    run_ms(50);
    restart_receiver(400);
    arm(0, (CsAutoTrigger){.flags = EN | ALL, .events = {term(CS_NOUN_SPDIF_FORMAT, CS_AUTO_OP_EQ, 2),
                                                         term(CS_NOUN_USER_MUTE, CS_AUTO_OP_EQ, 1)}});
    run_ms(50);
    g_val[CS_NOUN_USER_MUTE][0] = 1; run_ms(100);
    CHECK(runs(0) == 0, "an edit during a restart drops the old event's state");

    reset(false);
    MACRO(0, step(CS_NOUN_LOUDNESS, CS_ACT_SET, 1));
    MACRO(1, step(CS_NOUN_CROSSFEED, CS_ACT_SET, 1), step(CS_NOUN_CROSSFEED, CS_ACT_SET, 0));
    s_macros.macros[1].steps[1].pre_delay = 10;
    arm(0, (CsAutoTrigger){.flags = EN, .events = {term(CS_NOUN_SPDIF_FORMAT, CS_AUTO_OP_EQ, 2)}});
    run_ms(50);
    control_surfaces_macro_fire(1);
    source_format(2); run_ms(50);
    CHECK((s_pending & 1) && runs(0) == 0, "queued behind the manual run");
    restart_receiver(400); run_ms(200);
    CHECK((s_pending & 1) && runs(0) == 0, "held while its event cannot be read");
    run_ms(400);
    CHECK(runs(0) == 1, "runs once the format is back");
}

int main(void) {
    test_validation();
    test_delays();
    test_logic();
    test_levels();
    test_queue();
    test_dts_pair();
    test_input_restart();
    test_own_changes();
    test_breaker();
    test_boot();
    test_arming();
    test_gate();
    test_held_events();
    printf("automation_test (%d in + %d out): %d checks, %d failed: %s\n", NUM_INPUT_CHANNELS,
           NUM_OUTPUT_CHANNELS, g_checks, g_fail, g_fail ? "FAIL" : "PASS");
    return g_fail != 0;
}
