/*
 * cs_targets_test.c: host checks for Control Surfaces channel selection.  run.sh cuts the real directory
 * types, dir_load_cache() with its converters and sanitizers, the target validators and the page title
 * code out of the firmware, and builds this once per platform channel count.
 */
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "dac_hw_mute.h"
#include "limiter.h"
#include "input_source_names.h"
#include "ac3_config.h"
#include "output_latency.h"
#include "status_led.h"
#include "control_surfaces.h"
#include "control_surfaces_display.h"

// ---- What the extracted firmware code reads -----------------------------------------------------

const CsNounDesc cs_noun_table[CS_NOUN_COUNT] = {
#include "nouns.inc"
};
const CsNounDesc *control_surfaces_noun_desc(uint8_t n) { return n < CS_NOUN_COUNT ? &cs_noun_table[n] : NULL; }
uint8_t channel_band_counts[NUM_CHANNELS];
static uint8_t g_slot_type[CS_MAX_BINDINGS];
uint8_t control_surfaces_slot_type(uint8_t slot) { return g_slot_type[slot]; }
static const char *g_slot_name = "";
const char *control_surfaces_get_name(uint8_t slot) { (void)slot; return g_slot_name; }

#define DISP_MAX_COLS 21
static uint32_t g_flash[1024];   // the directory sector the loader reads
#define DIR_ADDR  ((const PresetDirectory *)(const void *)g_flash)
#define DIR_MAGIC 0x44535032u
static int g_flushes;

// The flash the real dir_flush() programs. A failed program leaves the sector erased.
#define FLASH_STAGE_BYTES 4096
#define DIR_SECTOR_OFFSET 0
static uint8_t flash_stage_bytes[FLASH_STAGE_BYTES] __attribute__((aligned(4)));
static bool g_stage_held = true, g_program_fails;
static bool flash_stage_held(void) { return g_stage_held; }
static int flash_program_staged(uint32_t offset, size_t len) {
    (void)offset;
    g_flushes++;
    memset(g_flash, 0xFF, sizeof g_flash);
    if (g_program_fails) return -1;
    memcpy(g_flash, flash_stage_bytes, len);
    return 0;
}

#include "label.inc"
#include "validate.inc"
#include "flash.inc"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)

// ---- Migration ------------------------------------------------------------------------------------

#define SUB_OUT NUM_OUTPUT_CHANNELS   // the output V28 removed, as an output and as a DSP channel
#define SUB_DSP NUM_CHANNELS
#define G  CS_V1_FLAG_GROUP
#define PG CS_V1_DPAGE_GROUP

// One old channel reference and what it becomes. `gone` entries are cleared whole.
typedef struct { const char *what; uint8_t noun, target; bool grouped; uint16_t want; bool gone; } Ref;
static const Ref k_refs[] = {
    {"output 1", CS_NOUN_OUTPUT_GAIN, 0, false, 0x1, false},
    {"last output", CS_NOUN_OUTPUT_GAIN, NUM_OUTPUT_CHANNELS - 1, false, 1u << (NUM_OUTPUT_CHANNELS - 1), false},
    {"input 2", CS_NOUN_PREAMP, 1, false, 0x2, false},
    {"DSP channel", CS_NOUN_CLIP_CH, CH_OUT_1, false, 1u << CH_OUT_1, false},
    {"last DSP channel band", CS_NOUN_FILTER_GAIN, NUM_CHANNELS - 1, false, 1u << (NUM_CHANNELS - 1), false},
    {"untargeted", CS_NOUN_USER_VOLUME, 0, false, 0, false},
    {"untargeted, stray target", CS_NOUN_USER_VOLUME, 3, false, 0, false},
    {"aux slot 5", CS_NOUN_AUX, 5, false, 1u << 5, false},
    {"aux level slot 15", CS_NOUN_AUX_LEVEL, 15, false, 1u << 15, false},
    {"aux slot out of range", CS_NOUN_AUX, 16, false, 0, false},
    {"input out of range", CS_NOUN_PREAMP, NUM_INPUT_CHANNELS, false, 0, false},
    {"output past the removed one", CS_NOUN_OUTPUT_GAIN, SUB_OUT + 1, false, 0, false},
    {"target 200", CS_NOUN_OUTPUT_GAIN, 200, false, 0, false},
    {"removed output", CS_NOUN_OUTPUT_GAIN, SUB_OUT, false, 0, true},
    {"removed DSP channel", CS_NOUN_FILTER_FREQ, SUB_DSP, false, 0, true},
    {"output group", CS_NOUN_OUTPUT_GAIN, 0, true, 0x3, false},
    {"output group with the removed one", CS_NOUN_OUTPUT_GAIN, 1, true, 0x2, false},
    {"group of the removed output alone", CS_NOUN_OUTPUT_GAIN, 2, true, 0, true},
    {"input group", CS_NOUN_PREAMP, 3, true, 0x3, false},
    {"DSP group", CS_NOUN_CLIP_CH, 4, true, 0x1 | 1u << CH_OUT_1, false},
    {"DSP group on a band", CS_NOUN_FILTER_BYPASS, 4, true, 0x1 | 1u << CH_OUT_1, false},
    {"input group on a band", CS_NOUN_FILTER_BYPASS, 3, true, 0, false},
    {"output group on an input noun", CS_NOUN_PREAMP, 0, true, 0, false},
    {"DSP group of the removed channel", CS_NOUN_FILTER_BYPASS, 5, true, 0, true},
    {"empty group", CS_NOUN_OUTPUT_GAIN, 6, true, 0, false},
    {"group with an unknown channel", CS_NOUN_PREAMP, 7, true, 0, false},
    {"group index out of range", CS_NOUN_OUTPUT_GAIN, 8, true, 0, false},
    {"aux noun with a group", CS_NOUN_AUX, 0, true, 0, false},
};
#define NREFS ((int)(sizeof k_refs / sizeof k_refs[0]))

static CsGroup_v1 old_group(uint8_t kind, uint32_t mask, const char *name) {
    CsGroup_v1 g;
    memset(&g, 0, sizeof g);
    g.target_kind = kind;
    g.member_mask = mask;
    strncpy(g.name, name, CS_NAME_LEN - 1);
    return g;
}

static void old_groups(CsGroupConfig_v1 *t) {
    memset(t, 0, sizeof *t);
    t->version = 1;
    t->groups[0] = old_group(CS_TARGET_OUTPUT_CH, 0x3, "Mains");
    t->groups[1] = old_group(CS_TARGET_OUTPUT_CH, 0x2 | 1u << SUB_OUT, "Right and sub");
    t->groups[2] = old_group(CS_TARGET_OUTPUT_CH, 1u << SUB_OUT, "Sub");
    t->groups[3] = old_group(CS_TARGET_INPUT_CH, 0x3, "");
    t->groups[4] = old_group(CS_TARGET_DSP_CH, 0x1 | 1u << CH_OUT_1, "A name that is long");
    t->groups[5] = old_group(CS_TARGET_DSP_CH, 1u << SUB_DSP, "Sub DSP");
    // groups[6] stays empty
    t->groups[7] = old_group(CS_TARGET_INPUT_CH, 0x1 | 1u << NUM_INPUT_CHANNELS, "Bad input");
}

static CsBinding_v2 old_binding(const Ref *r) {
    return (CsBinding_v2){.type = CS_TYPE_ENCODER, .noun = r->noun, .action = CS_ACT_ADJUST,
        .flags = (uint8_t)(CS_FLAG_WRAP | (r->grouped ? G | CS_FLAG_MATCH_ABS : 0)), .gpio = {2, 3},
        .event = 1, .target = r->target, .index = 4, .base_bright = 5, .value = -6, .step = 7, .range_min = -8,
        .range_max = 9, .on_delay = 1000, .off_delay = 1100, .extras = 12};
}

static void check_binding(const CsBinding *n, const Ref *r, const char *path) {
    static const CsBinding zero;
    if (r->gone) {
        CHECK(!memcmp(n, &zero, sizeof zero), "%s binding, %s: cleared", path, r->what);
        return;
    }
    uint8_t fl = CS_FLAG_WRAP | (r->grouped && cs_targets_multi(r->want) ? CS_FLAG_MATCH_ABS : 0);
    CHECK(n->targets == r->want && n->flags == fl, "%s binding, %s: targets 0x%x flags 0x%x", path, r->what,
          n->targets, n->flags);
    CHECK(n->type == CS_TYPE_ENCODER && n->noun == r->noun && n->action == CS_ACT_ADJUST && n->gpio[0] == 2 &&
              n->gpio[1] == 3 && n->event == 1 && n->index == 4 && n->base_bright == 5 && n->value == -6 &&
              n->step == 7 && n->range_min == -8 && n->range_max == 9 && n->on_delay == 1000 &&
              n->off_delay == 1100 && n->extras == 12, "%s binding, %s: other fields", path, r->what);
}

static IrCommand_v1 old_ir(const Ref *r) {
    return (IrCommand_v1){.noun = r->noun, .action = CS_ACT_IND_EQUALS,
        .flags = (uint8_t)(r->grouped ? G | CS_FLAG_REQUIRE_ALL : 0), .target = r->target, .index = 4,
        .protocol = 1, .value = -6, .step = 7, .code = 0xDEADBEEF};
}

static void check_ir(const IrCommand *n, const Ref *r, const char *path) {
    static const IrCommand zero;
    if (r->gone) {
        CHECK(!memcmp(n, &zero, sizeof zero), "%s IR, %s: cleared", path, r->what);
        return;
    }
    uint8_t fl = r->grouped && cs_targets_multi(r->want) ? CS_FLAG_REQUIRE_ALL : 0;
    CHECK(n->targets == r->want && n->flags == fl && n->noun == r->noun && n->action == CS_ACT_IND_EQUALS &&
              n->index == 4 && n->protocol == 1 && n->value == -6 && n->step == 7 && n->code == 0xDEADBEEF,
          "%s IR, %s: targets 0x%x", path, r->what, n->targets);
}

static CsMacroStep_v1 old_step(const Ref *r) {
    return (CsMacroStep_v1){.noun = r->noun, .action = CS_ACT_SET, .flags = (uint8_t)(r->grouped ? G : 0),
        .target = r->target, .index = 4, .value = -6, .step = 7, .pre_delay = 800};
}

static void check_step(const CsMacroStep *n, const Ref *r) {
    static const CsMacroStep zero;
    if (r->gone) {
        CHECK(!memcmp(n, &zero, sizeof zero), "macro step, %s: cleared", r->what);
        return;
    }
    CHECK(n->targets == r->want && n->flags == 0 && n->noun == r->noun && n->action == CS_ACT_SET &&
              n->index == 4 && n->value == -6 && n->step == 7 && n->pre_delay == 800,
          "macro step, %s: targets 0x%x", r->what, n->targets);
}

static CsDisplayPage_v1 old_page(const Ref *r) {
    return (CsDisplayPage_v1){.noun = r->noun, .target = r->target, .index = 4,
        .flags = (uint8_t)(CS_DPAGE_ACTIVE | CS_DPAGE_BAR | (r->grouped ? PG : 0))};
}

static void check_page(const CsDisplayPage *n, const Ref *r) {
    static const CsDisplayPage zero;
    if (r->gone) {
        CHECK(!memcmp(n, &zero, sizeof zero), "page, %s: cleared", r->what);
        return;
    }
    CHECK(n->targets == r->want && n->flags == (CS_DPAGE_ACTIVE | CS_DPAGE_BAR) && n->noun == r->noun &&
              n->index == 4, "page, %s: targets 0x%x flags 0x%x", r->what, n->targets, n->flags);
}

// Stamp a directory image as `version` with a matching CRC and load it as a boot would.
static bool load(void *dir, size_t size, uint16_t version) {
    PresetDirectory *h = dir;   // the 12-byte header is common to every version from V4
    h->magic = DIR_MAGIC;
    h->version = version;
    size_t off = offsetof(PresetDirectory, startup_mode);
    h->crc32 = crc32((const uint8_t *)dir + off, size - off);
    memset(g_flash, 0xFF, sizeof g_flash);
    memcpy(g_flash, dir, size);
    memset(&dir_cache, 0xEE, sizeof dir_cache);
    g_flushes = 0;
    return dir_load_cache();
}

#define FILL_COMMON(d) do {                                                          \
    memset(&(d), 0, sizeof(d));                                                      \
    (d).startup_mode = 1; (d).default_slot = 3; (d).slot_occupied = 0x155;           \
    (d).master_volume_db = -12.5f; strcpy((d).slot_names[2], "Two");                 \
    (d).output_config.output_pins[NUM_PIN_OUTPUTS] = 9;                              \
} while (0)

static void check_common(const char *path, int flushes) {
    CHECK(dir_cache_valid && g_flushes == flushes, "%s: valid, written back %d times", path, g_flushes);
    CHECK(dir_cache.startup_mode == 1 && dir_cache.default_slot == 3 && dir_cache.slot_occupied == 0x155 &&
              dir_cache.master_volume_db == -12.5f && !strcmp(dir_cache.slot_names[2], "Two"),
          "%s: directory head kept", path);
    CHECK(dir_cache.output_config.output_pins[NUM_PIN_OUTPUTS] == 0, "%s: removed output pin cleared", path);
    CHECK(dir_cache.cs_config.version == CS_CONFIG_VERSION && dir_cache.cs_ir.version == CS_IR_CONFIG_VERSION &&
              dir_cache.cs_macros.version == CS_MACRO_CONFIG_VERSION &&
              dir_cache.cs_display.version == CS_DISPLAY_CONFIG_VERSION, "%s: table versions", path);
}

// Fill the V29-layout tables with k_refs[first..], as many as each table holds.
static void fill_v29(PresetDirectory_v29 *d, int first) {
    FILL_COMMON(*d);
    d->cs_config.version = 2;
    d->cs_ir.version = 2;
    d->cs_macros.version = 1;
    d->cs_display.version = 1;
    old_groups(&d->cs_groups);
    strcpy(d->cs_names[4], "Knob");
    for (int i = 0; i < 16 && first + i < NREFS; i++) {
        const Ref *r = &k_refs[first + i];
        d->cs_config.bindings[i] = old_binding(r);
        d->cs_ir.cmds[i] = old_ir(r);
        d->cs_display.pages[i] = old_page(r);
        // Two references a macro, each beside a step that always survives.
        CsMacro_v1 *m = &d->cs_macros.macros[i / 2];
        snprintf(m->name, sizeof m->name, "Macro %d", i / 2);
        m->step_count = 3;
        m->steps[i % 2] = old_step(r);
        m->steps[2] = old_step(&k_refs[0]);
    }
    d->cs_display.cfg = (CsDisplayCfg){CS_DMODE_FIXED, 2, 30, 20, 0, 0, 100, 0, 0};
    d->limiter.version = 1;
    d->limiter.out[1].enabled = 1;
    d->output_latency.option_id = 5;
    strcpy(d->input_source_names[1], "TV");
    strcpy(d->device_name, "Lounge");
    memset(&d->ac3, 0x5A, sizeof d->ac3);
    memset(&d->pwm_output, 0x3C, sizeof d->pwm_output);
    d->status_led_mode = 1;
}

static void check_tables(int first, const char *path, bool macros, bool display) {
    for (int i = 0; i < 16 && first + i < NREFS; i++) {
        const Ref *r = &k_refs[first + i];
        check_binding(&dir_cache.cs_config.bindings[i], r, path);
        check_ir(&dir_cache.cs_ir.cmds[i], r, path);
        if (macros) {
            const CsMacro *m = &dir_cache.cs_macros.macros[i / 2];
            char name[16];
            snprintf(name, sizeof name, "Macro %d", i / 2);
            check_step(&m->steps[i % 2], r);
            check_step(&m->steps[2], &k_refs[0]);
            CHECK(m->step_count == 3 && !strcmp(m->name, name), "%s macro %d: name and length", path, i / 2);
        }
        if (display) check_page(&dir_cache.cs_display.pages[i], r);
    }
    CHECK(!strcmp(dir_cache.cs_names[4], "Knob"), "%s: slot names kept", path);
}

// Directories V18..V29: the same tables, cut off where each version ended.
static void test_v29_family(void) {
    static const struct { uint16_t version; size_t size; } vers[] = {
        {18, sizeof(PresetDirectory_v18)}, {19, sizeof(PresetDirectory_v19)}, {20, sizeof(PresetDirectory_v20)},
        {21, sizeof(PresetDirectory_v19)}, {22, PRESET_DIRECTORY_V22_SIZE}, {23, PRESET_DIRECTORY_V23_SIZE},
        {24, PRESET_DIRECTORY_V24_SIZE}, {25, PRESET_DIRECTORY_V26_SIZE}, {26, PRESET_DIRECTORY_V26_SIZE},
        {27, PRESET_DIRECTORY_V27_SIZE}, {28, PRESET_DIRECTORY_V28_SIZE}, {29, PRESET_DIRECTORY_V29_SIZE},
    };
    for (unsigned v = 0; v < sizeof vers / sizeof vers[0]; v++) {
        for (int first = 0; first < NREFS; first += 16) {
            uint32_t img[1024];
            PresetDirectory_v29 d;
            char path[8];
            snprintf(path, sizeof path, "V%u", vers[v].version);
            fill_v29(&d, first);
            memset(img, 0, sizeof img);
            memcpy(img, &d, vers[v].size < sizeof d ? vers[v].size : sizeof d);
            // V20's aux table sat where the limiter does now: it must not be read as one.
            if (vers[v].version == 20)
                memset((uint8_t *)img + offsetof(PresetDirectory_v29, limiter), 0xA5,
                       vers[v].size - offsetof(PresetDirectory_v29, limiter));
            CHECK(load(img, vers[v].size, vers[v].version), "%s loads", path);
            check_common(path, 1);
            check_tables(first, path, true, vers[v].version >= 19);
            CHECK(vers[v].version < 19 || dir_cache.cs_display.cfg.home_page == 2, "%s: display config", path);
            CHECK(dir_cache.limiter.out[1].enabled == (vers[v].version >= 22), "%s: limiter tail", path);
            CHECK((dir_cache.output_latency.option_id == 5) == (vers[v].version >= 23), "%s: latency tail", path);
            CHECK(!strcmp(dir_cache.input_source_names[1], vers[v].version >= 24 ? "TV" : ""), "%s: input names", path);
            CHECK(!strcmp(dir_cache.device_name, vers[v].version >= 25 ? "Lounge" : ""), "%s: device name", path);
            CHECK((dir_cache.ac3.version == 0x5A) == (vers[v].version >= 27), "%s: AC-3 tail", path);
            CHECK((dir_cache.pwm_output.version == 0x3C) == (vers[v].version >= 28), "%s: PWM tail", path);
            CHECK(dir_cache.status_led_mode == (vers[v].version >= 29), "%s: status LED tail", path);
        }
    }
}

// Before V18 there were no groups: a set flag bit 0x20 names nothing.
#define PRE_GROUP_CASE(V, SIZE_IR, HAS_IR) do {                                                        \
    PresetDirectory_v##V d;                                                                            \
    int slots = 0;                                                                                     \
    const Ref *used[16];                                                                               \
    FILL_COMMON(d);                                                                                    \
    d.cs_config.version = 2;                                                                           \
    for (int i = 0; i < NREFS && slots < 16; i++)                                                      \
        if (!k_refs[i].grouped) { used[slots] = &k_refs[i]; d.cs_config.bindings[slots++] = old_binding(&k_refs[i]); } \
    HAS_IR(for (int i = 0; i < SIZE_IR && i < slots; i++) d.cs_ir.cmds[i] = old_ir(used[i]);           \
           d.cs_ir.cmds[SIZE_IR - 1] = old_ir(&k_refs[13]); d.cs_ir.version = SIZE_IR / 8;)            \
    CHECK(load(&d, sizeof d, V), "V" #V " loads");                                                     \
    check_common("V" #V, 1);                                                                           \
    for (int i = 0; i < slots; i++) check_binding(&dir_cache.cs_config.bindings[i], used[i], "V" #V);  \
    HAS_IR(for (int i = 0; i < SIZE_IR - 1 && i < slots; i++) check_ir(&dir_cache.cs_ir.cmds[i], used[i], "V" #V); \
           check_ir(&dir_cache.cs_ir.cmds[SIZE_IR - 1], &k_refs[13], "V" #V);)                         \
} while (0)
#define YES(...) __VA_ARGS__
#define NO(...)

static void test_pre_group_versions(void) {
    PRE_GROUP_CASE(9, 8, NO);
    PRE_GROUP_CASE(10, 8, NO);
    PRE_GROUP_CASE(11, 8, YES);
    PRE_GROUP_CASE(12, 8, YES);
    PRE_GROUP_CASE(13, 8, YES);
    PRE_GROUP_CASE(14, 8, YES);
    PRE_GROUP_CASE(15, 8, YES);
    PRE_GROUP_CASE(16, 8, YES);
    PRE_GROUP_CASE(17, 16, YES);
}

#define V1_BINDING_CASE(V) do {                                                                        \
    PresetDirectory_v##V d;                                                                            \
    FILL_COMMON(d);                                                                                    \
    d.cs_config.version = 1;                                                                           \
    d.cs_config.bindings[0] = (CsBinding_v1){.type = CS_TYPE_BUTTON, .noun = CS_NOUN_USER_MUTE,        \
        .action = CS_ACT_TOGGLE, .flags = CS_FLAG_INVERT, .gpio = {7, 0xFF}, .value = 1, .step = 2,    \
        .range_min = -3, .range_max = 4};                                                              \
    d.cs_config.bindings[7] = d.cs_config.bindings[0];                                                 \
    CHECK(load(&d, sizeof d, V), "V" #V " loads");                                                     \
    const CsBinding want = {.type = CS_TYPE_BUTTON, .noun = CS_NOUN_USER_MUTE, .action = CS_ACT_TOGGLE, \
        .flags = CS_FLAG_INVERT, .gpio = {7, 0xFF}, .value = 1, .step = 2, .range_min = -3, .range_max = 4}; \
    static const CsBinding zero;                                                                       \
    CHECK(!memcmp(&dir_cache.cs_config.bindings[0], &want, sizeof want) &&                             \
              !memcmp(&dir_cache.cs_config.bindings[7], &want, sizeof want) &&                         \
              !memcmp(&dir_cache.cs_config.bindings[8], &zero, sizeof zero), "V" #V " 16-byte bindings"); \
    CHECK(dir_cache.cs_config.version == CS_CONFIG_VERSION && dir_cache_valid && g_flushes == 1, "V" #V " version"); \
} while (0)

static void test_first_versions(void) {
    V1_BINDING_CASE(7);
    V1_BINDING_CASE(8);
}

// The IR, display and aux containers reuse fields and must come through field for field.
static void test_containers(void) {
    PresetDirectory_v29 d;
    fill_v29(&d, 0);
    memset(d.cs_config.bindings, 0, sizeof d.cs_config.bindings);
    d.cs_config.bindings[0] = (CsBinding_v2){.type = CS_TYPE_IR, .flags = CS_FLAG_INVERT, .gpio = {5, 0xFF}};
    d.cs_config.bindings[1] = (CsBinding_v2){.type = CS_TYPE_DISPLAY, .gpio = {4, 5},
        .index = CS_DISP_MODEL_LCD2004, .value = 0x3F};
    d.cs_config.bindings[2] = (CsBinding_v2){.type = CS_TYPE_AUX_OUT, .flags = CS_FLAG_INVERT, .gpio = {6, 0xFF},
        .on_delay = 65535, .off_delay = 300, .extras = CS_AUX_X_MASK & ~CS_AUX_X_LINEAR};
    d.cs_config.bindings[15] = (CsBinding_v2){.type = CS_TYPE_AUX_PWM, .gpio = {8, 0xFF}, .base_bright = 80,
        .value = 12800, .on_delay = 1, .off_delay = 2, .extras = CS_AUX_X_MASK};
    CHECK(load(&d, sizeof d, 29), "containers load");
    const CsBinding ir = {.type = CS_TYPE_IR, .flags = CS_FLAG_INVERT, .gpio = {5, 0xFF}};
    const CsBinding disp = {.type = CS_TYPE_DISPLAY, .gpio = {4, 5}, .index = CS_DISP_MODEL_LCD2004, .value = 0x3F};
    const CsBinding aux = {.type = CS_TYPE_AUX_OUT, .flags = CS_FLAG_INVERT, .gpio = {6, 0xFF}, .on_delay = 65535,
        .off_delay = 300, .extras = CS_AUX_X_MASK & ~CS_AUX_X_LINEAR};
    const CsBinding pwm = {.type = CS_TYPE_AUX_PWM, .gpio = {8, 0xFF}, .base_bright = 80, .value = 12800,
        .on_delay = 1, .off_delay = 2, .extras = CS_AUX_X_MASK};
    const CsBinding *b = dir_cache.cs_config.bindings;
    CHECK(!memcmp(&b[0], &ir, sizeof ir), "IR receiver");
    CHECK(!memcmp(&b[1], &disp, sizeof disp), "display: model and address");
    CHECK(!memcmp(&b[2], &aux, sizeof aux), "aux output: delays and extras");
    CHECK(!memcmp(&b[15], &pwm, sizeof pwm), "aux PWM: level, ceiling, delays, extras");
}

static void test_macros_and_labels(void) {
    const Ref gone = {"", CS_NOUN_OUTPUT_GAIN, SUB_OUT, false, 0, true};
    const Ref idle = {"", CS_NOUN_OUTPUT_GAIN, 200, false, 0, false};
    PresetDirectory_v29 d;
    fill_v29(&d, 0);
    memset(d.cs_macros.macros, 0, sizeof d.cs_macros.macros);
    CsMacro_v1 *m = d.cs_macros.macros;
    strcpy(m[0].name, "Sub only");
    m[0].step_count = 2;
    m[0].steps[0] = m[0].steps[1] = old_step(&gone);
    strcpy(m[1].name, "Idle step");
    m[1].step_count = 1;
    m[1].steps[0] = old_step(&idle);
    strcpy(m[2].name, "Name only");
    m[3].step_count = 200;
    m[3].steps[7] = old_step(&k_refs[0]);
    memset(d.cs_display.pages, 0, sizeof d.cs_display.pages);
    CsDisplayPage_v1 *p = d.cs_display.pages;
    const uint8_t gr = CS_DPAGE_ACTIVE | PG;
    p[0] = (CsDisplayPage_v1){CS_NOUN_OUTPUT_GAIN, 0, 0, gr};
    p[1] = (CsDisplayPage_v1){CS_NOUN_FILTER_GAIN, 4, 0, gr};
    p[2] = (CsDisplayPage_v1){CS_NOUN_PREAMP, 3, 0, gr};
    p[3] = (CsDisplayPage_v1){CS_NOUN_OUTPUT_GAIN, 0, 0, CS_DPAGE_ACTIVE};
    p[4] = (CsDisplayPage_v1){CS_NOUN_OUTPUT_GAIN, 2, 0, gr};
    p[5] = (CsDisplayPage_v1){CS_NOUN_OUTPUT_GAIN, 0, 0, PG};
    p[6] = (CsDisplayPage_v1){CS_NOUN_OUTPUT_GAIN, 0, 0, 0x80 | CS_DPAGE_ACTIVE};
    CHECK(load(&d, sizeof d, 29), "macros and pages load");

    static const CsMacro empty_macro;
    static const CsDisplayPage empty_page;
    const CsMacro *n = dir_cache.cs_macros.macros;
    CHECK(!memcmp(&n[0], &empty_macro, sizeof empty_macro), "macro of the removed output alone: emptied");
    CHECK(n[1].step_count == 1 && n[1].steps[0].noun == CS_NOUN_OUTPUT_GAIN && n[1].steps[0].targets == 0,
          "macro step with no channels: kept idle");
    CHECK(!strcmp(n[2].name, "Name only"), "macro with a name and no steps: kept");
    CHECK(n[3].step_count == CS_MAX_MACRO_STEPS && n[3].steps[7].targets == 1, "macro length clamped");

    const CsDisplayPage *q = dir_cache.cs_display.pages;
    char want[64];
    snprintf(want, sizeof want, "Mains %s", cs_display_noun_label(CS_NOUN_OUTPUT_GAIN));
    CHECK(!strcmp(q[0].label, want) && q[0].targets == 3, "group name label: \"%s\"", q[0].label);
    CHECK(strlen(q[1].label) == 18 && !strncmp(q[1].label, "A name that is long ", 18), "label cut to 18: \"%s\"",
          q[1].label);
    CHECK(q[2].targets == 3 && !q[2].label[0], "unnamed group: no label");
    CHECK(q[3].targets == 1 && !q[3].label[0], "single channel: no label");
    CHECK(!memcmp(&q[4], &empty_page, sizeof empty_page), "page on the removed output: cleared");
    CHECK(!memcmp(&q[5], &empty_page, sizeof empty_page) && !memcmp(&q[6], &empty_page, sizeof empty_page),
          "inactive page and page with an unknown flag: cleared");
}

// Implausible blobs load as empty tables, and nothing they name is trusted.
static void test_damaged(void) {
    static const CsFlashConfig no_bindings = {.version = CS_CONFIG_VERSION};
    static const CsIrConfig no_ir = {.version = CS_IR_CONFIG_VERSION};
    static const CsMacroConfig no_macros = {.version = CS_MACRO_CONFIG_VERSION};
    static const CsDisplayFlash no_display = {.version = CS_DISPLAY_CONFIG_VERSION};
    PresetDirectory_v29 d;
    fill_v29(&d, 0);
    d.cs_config.version = 3;
    d.cs_ir.reserved[1] = 1;
    d.cs_macros.version = 2;
    d.cs_display.reserved[2] = 1;
    CHECK(load(&d, sizeof d, 29), "damaged blobs load");
    CHECK(!memcmp(&dir_cache.cs_config, &no_bindings, sizeof no_bindings) &&
              !memcmp(&dir_cache.cs_ir, &no_ir, sizeof no_ir) &&
              !memcmp(&dir_cache.cs_macros, &no_macros, sizeof no_macros) &&
              !memcmp(&dir_cache.cs_display, &no_display, sizeof no_display), "each damaged table is empty");
    fill_v29(&d, 0);
    d.cs_groups.version = 2;
    d.cs_config.bindings[0] = old_binding(&k_refs[15]);
    d.cs_config.bindings[1].noun = 250;
    d.cs_config.bindings[1].flags = G;
    CHECK(load(&d, sizeof d, 29) && dir_cache.cs_config.bindings[0].targets == 0 &&
              dir_cache.cs_config.bindings[0].type == CS_TYPE_ENCODER, "unknown group table: references idle");
    CHECK(dir_cache.cs_config.bindings[1].type == CS_TYPE_NONE, "unknown noun: slot reset");
    fill_v29(&d, 0);
    d.cs_groups.groups[0].reserved[1] = 1;
    d.cs_config.bindings[0] = old_binding(&k_refs[15]);
    CHECK(load(&d, sizeof d, 29) && dir_cache.cs_config.bindings[0].targets == 0, "dirty group: reference idle");
    fill_v29(&d, 0);
    load(&d, sizeof d, 29);
    ((uint8_t *)g_flash)[200] ^= 1;
    CHECK(!dir_load_cache() && !dir_cache_valid, "bad CRC refused");
}

// A migrated directory reloads as the current version unchanged, and is not written again.
static void test_current(void) {
    PresetDirectory_v29 d;
    fill_v29(&d, 0);
    load(&d, sizeof d, 29);
    static PresetDirectory saved;
    saved = dir_cache;
    memset(saved.cs_display.pages[0].label, 'x', CS_PAGE_LABEL_LEN);   // unterminated on flash
    PresetDirectory img = saved;
    CHECK(load(&img, sizeof img, DIR_VERSION_CURRENT) && g_flushes == 0, "current version loads without a write");
    saved.cs_display.pages[0].label[CS_PAGE_LABEL_LEN - 1] = 0;
    size_t off = offsetof(PresetDirectory, startup_mode);
    CHECK(!memcmp((uint8_t *)&dir_cache + off, (uint8_t *)&saved + off, sizeof saved - off),
          "nothing converts twice, and a label always ends");
    CHECK(!load(&img, sizeof img, DIR_VERSION_CURRENT + 1), "a newer directory is refused");
}

// ---- Validation -------------------------------------------------------------------------------------

// ---- Automations in the directory sector ----------------------------------------------------------

static CsAutoConfig autos(uint8_t mark) {
    CsAutoConfig a = {.version = CS_AUTO_CONFIG_VERSION};
    a.triggers[7].hold_off = mark;
    a.triggers[7].conditions[2].value = -5;
    return a;
}

static void test_automations(void) {
    static const CsAutoConfig zero;
    PresetDirectory img;
    memset(&img, 0, sizeof img);
    img.status_led_mode = 1;
    img.last_active_slot = 3;
    img.previous_slot = 9;   // past the end of a V30 record, so it must not be read
    CHECK(load(&img, PRESET_DIRECTORY_V30_SIZE, 30), "V30 loads");
    CHECK(dir_cache.status_led_mode == 1 && dir_cache.last_active_slot == 3 && dir_cache.previous_slot == 0,
          "V30: tail kept, no previous preset");
    CHECK(DIR_ADDR->version == DIR_VERSION_CURRENT && !memcmp(preset_stored_cs_auto(), &zero, sizeof zero),
          "V30 is rewritten as the current version with no automations");

    CsAutoConfig a = autos(11);
    CHECK(dir_flush_with(&a) == 0 && !memcmp(preset_stored_cs_auto(), &a, sizeof a), "a save stores the live triggers");
    dir_set_active(5);
    CHECK(dir_cache.last_active_slot == 5 && dir_cache.previous_slot == 4, "previous is the slot left");
    dir_set_active(5);
    CHECK(dir_cache.previous_slot == 4, "loading the active preset again keeps previous");
    CHECK(dir_flush() == 0 && !memcmp(preset_stored_cs_auto(), &a, sizeof a), "another write carries them over");
    CHECK(dir_load_cache() && dir_cache.previous_slot == 4, "the written sector loads");

    ((uint8_t *)g_flash)[sizeof(PresetDirectory) + 20] ^= 1;
    CHECK(!memcmp(preset_stored_cs_auto(), &zero, sizeof zero), "a damaged block reads as none");
    CHECK(dir_load_cache(), "and does not take the directory with it");

    CHECK(dir_flush_with(&a) == 0, "stored again");
    g_stage_held = false;
    CHECK(dir_flush() != 0 && !memcmp(preset_stored_cs_auto(), &a, sizeof a), "no stage, no write");
    g_stage_held = true;
    g_program_fails = true;
    CHECK(dir_flush() != 0 && !memcmp(preset_stored_cs_auto(), &zero, sizeof zero), "a failed write reports it");
    g_program_fails = false;
    CHECK(dir_flush_with(&a) == 0 && !memcmp(preset_stored_cs_auto(), &a, sizeof a), "the next save restores them");

    dir_fresh = true;   // the directory was unusable and a new one starts
    CHECK(!memcmp(preset_stored_cs_auto(), &zero, sizeof zero), "a new directory starts without them");
    CHECK(dir_flush() == 0 && !dir_fresh && !memcmp(preset_stored_cs_auto(), &zero, sizeof zero), "and stores none");
}

static void test_validation(void) {
    const uint8_t ok = PIN_CONFIG_SUCCESS, bad = CS_STATUS_INVALID_TARGET;
    for (int ch = 0; ch < NUM_CHANNELS; ch++) channel_band_counts[ch] = 10;
#define V cs_noun_validate_targets
    const uint16_t ins = (uint16_t)((1u << NUM_INPUT_CHANNELS) - 1u), outs = (uint16_t)((1u << NUM_OUTPUT_CHANNELS) - 1u);
    const uint16_t all = (uint16_t)((1ul << NUM_CHANNELS) - 1u), first_out = 1u << CH_OUT_1;
    static const uint8_t targeted[] = {CS_NOUN_PREAMP, CS_NOUN_OUTPUT_GAIN, CS_NOUN_CLIP_CH, CS_NOUN_FILTER_GAIN,
                                       CS_NOUN_AUX};
    for (unsigned i = 0; i < sizeof targeted; i++) CHECK(V(targeted[i], 0, 0) == bad, "noun %u: no channels", targeted[i]);
    CHECK(V(CS_NOUN_USER_VOLUME, 0, 0) == ok && V(CS_NOUN_USER_VOLUME, 1, 0) == bad &&
              V(CS_NOUN_USER_VOLUME, 0, 1) == bad, "untargeted nouns carry zeros");
    CHECK(V(CS_NOUN_PREAMP, 1, 0) == ok && V(CS_NOUN_PREAMP, ins, 0) == ok, "input: one and all");
    CHECK(V(CS_NOUN_PREAMP, (uint16_t)(ins + 1u), 0) == bad && V(CS_NOUN_PREAMP, (uint16_t)(1u | (ins + 1u)), 0) == bad,
          "input: one unknown channel refuses the record");
    CHECK(V(CS_NOUN_PREAMP, 1, 1) == bad, "input: an index is refused");
    CHECK(V(CS_NOUN_OUTPUT_GAIN, 1, 0) == ok && V(CS_NOUN_OUTPUT_GAIN, outs, 0) == ok &&
              V(CS_NOUN_OUTPUT_GAIN, (uint16_t)(outs + 1u), 0) == bad && V(CS_NOUN_OUTPUT_GAIN, 0xFFFF, 0) == bad,
          "output: one, all, unknown");
    CHECK(V(CS_NOUN_CLIP_CH, all, 0) == ok && V(CS_NOUN_CLIP_CH, first_out | 1u, 0) == ok, "DSP: all, mixed");
    CHECK(NUM_CHANNELS >= 16 || V(CS_NOUN_CLIP_CH, (uint16_t)(1ul << NUM_CHANNELS), 0) == bad, "DSP: unknown");
    CHECK(V(CS_NOUN_FILTER_GAIN, all, 9) == ok && V(CS_NOUN_FILTER_GAIN, 1, 10) == bad, "band: last, past the last");
    CHECK(V(CS_NOUN_FILTER_FREQ, first_out, XOVER_BAND_BASE) == ok &&
              V(CS_NOUN_FILTER_FREQ, first_out | first_out << 1, XOVER_BAND_BASE) == ok &&
              V(CS_NOUN_FILTER_FREQ, 1u | first_out, XOVER_BAND_BASE) == bad &&
              V(CS_NOUN_FILTER_GAIN, first_out, XOVER_BAND_BASE) == bad, "band: crossover on outputs only");
    channel_band_counts[1] = 2;
    CHECK(V(CS_NOUN_FILTER_BYPASS, 0x1, 5) == ok && V(CS_NOUN_FILTER_BYPASS, 0x3, 5) == bad,
          "band: every channel must have it");
    channel_band_counts[1] = 10;
    g_slot_type[3] = CS_TYPE_AUX_OUT, g_slot_type[4] = CS_TYPE_AUX_PWM;
    CHECK(V(CS_NOUN_AUX, 1u << 3, 0) == ok && V(CS_NOUN_AUX, 1u << 4, 0) == ok &&
              V(CS_NOUN_AUX_LEVEL, 1u << 4, 0) == ok, "aux: its slot");
    CHECK(V(CS_NOUN_AUX, 1u << 5, 0) == CS_STATUS_INVALID_AUX && V(CS_NOUN_AUX_LEVEL, 1u << 3, 0) == CS_STATUS_INVALID_AUX,
          "aux: not an aux slot, no level");
    CHECK(V(CS_NOUN_AUX, 3u << 3, 0) == bad, "aux: exactly one slot");
#undef V

    const CsNounDesc *cont = &cs_noun_table[CS_NOUN_OUTPUT_GAIN], *flag = &cs_noun_table[CS_NOUN_OUTPUT_MUTE];
    const uint8_t inv = CS_STATUS_INVALID_VALUE;
#define F cs_validate_multi_flags
    CHECK(F(CS_FLAG_INVERT | CS_FLAG_WRAP, CS_ACT_ADJUST, 1, cont) == ok, "plain flags");
    CHECK(F(0x20, CS_ACT_ADJUST, 3, cont) == inv && F(0x20, CS_ACT_TOGGLE, 0, flag) == inv, "bit 0x20 refused");
    CHECK(F(CS_FLAG_MATCH_ABS, CS_ACT_ADJUST, 3, cont) == ok && F(CS_FLAG_MATCH_ABS, CS_ACT_ADJUST, 1, cont) == inv &&
              F(CS_FLAG_MATCH_ABS, CS_ACT_ADJUST, 0, cont) == inv && F(CS_FLAG_MATCH_ABS, CS_ACT_STEP, 3, cont) == inv,
          "MATCH_ABS: ADJUST on two or more channels");
    CHECK(F(CS_FLAG_REQUIRE_ALL, CS_ACT_IND_EQUALS, 3, flag) == ok && F(CS_FLAG_REQUIRE_ALL, CS_ACT_IND_ABOVE, 3, cont) == ok &&
              F(CS_FLAG_REQUIRE_ALL, CS_ACT_IND_EQUALS, 2, flag) == inv && F(CS_FLAG_REQUIRE_ALL, CS_ACT_TOGGLE, 3, flag) == inv,
          "REQUIRE_ALL: indicator condition on two or more channels");
#undef F
}

// ---- Titles -----------------------------------------------------------------------------------------

static void title(const char *label, uint8_t noun, uint16_t targets, uint8_t index, bool tight, uint8_t cols,
                  const char *want) {
    CsDisplayPage p = {.noun = noun, .index = index, .targets = targets, .flags = CS_DPAGE_ACTIVE};
    char out[64], full[64];
    snprintf(p.label, sizeof p.label, "%s", label);
    disp_format_label(&p, out, sizeof out, tight, cols);
    const char *base = cs_display_noun_label(noun), *star = strchr(want, '*');   // '*' stands for the noun label
    if (star) snprintf(full, sizeof full, "%.*s%s%s", (int)(star - want), want, base, star + 1);
    else snprintf(full, sizeof full, "%s", want);
    CHECK(!strcmp(out, full), "title \"%s\", wanted \"%s\"", out, full);
}

static void test_titles(void) {
    const uint16_t outs = (uint16_t)((1u << NUM_OUTPUT_CHANNELS) - 1u), ins = (uint16_t)((1u << NUM_INPUT_CHANNELS) - 1u);
    title("Couch bass", CS_NOUN_OUTPUT_GAIN, 0x3, 0, false, 16, "Couch bass");
    title("Couch bass", CS_NOUN_OUTPUT_GAIN, 0x3, 0, true, 8, "Couch bass");
    title("Eighteen letters!!", CS_NOUN_USER_VOLUME, 0, 0, false, 16, "Eighteen letters!!");
    title("Mine", CS_NOUN_BT_NOW_PLAYING, 0, 0, false, 16, "*");
    title("", CS_NOUN_USER_VOLUME, 0, 0, false, 16, "*");
    title("", CS_NOUN_OUTPUT_GAIN, 0, 0, false, 16, "*");
    title("", CS_NOUN_OUTPUT_GAIN, 0x4, 0, false, 16, "Out3 *");
    title("", CS_NOUN_OUTPUT_GAIN, 0x4, 0, true, 16, "O3 *");
    title("", CS_NOUN_PREAMP, 0x2, 0, false, 21, "In2 *");
    title("", CS_NOUN_CLIP_CH, (uint16_t)(0x5u << NUM_INPUT_CHANNELS), 0, false, 21, "Out1,3 *");
    title("", CS_NOUN_CLIP_CH, ins, 0, false, 21, "All In *");
    title("", CS_NOUN_CLIP_CH, (uint16_t)(outs << NUM_INPUT_CHANNELS), 0, false, 21, "All Out *");
    title("", CS_NOUN_CLIP_CH, (uint16_t)((1u << NUM_CHANNELS) - 1u), 0, false, 21, "All Ch *");
    title("", CS_NOUN_CLIP_CH, (uint16_t)(1u | (1u << NUM_INPUT_CHANNELS)), 0, false, 21, "2 ch *");
    title("", CS_NOUN_FILTER_FREQ, (uint16_t)(0x7u << NUM_INPUT_CHANNELS), XOVER_BAND_BASE, false, 21, "Out1-3 X1 *");
    title("", CS_NOUN_FILTER_FREQ, (uint16_t)(1u << NUM_INPUT_CHANNELS), XOVER_BAND_BASE + 1, true, 21, "O1X2 *");
    title("", CS_NOUN_OUTPUT_GAIN, 0x5, 0, false, 21, "Out1,3 *");
    title("", CS_NOUN_OUTPUT_GAIN, 0x3, 0, false, 21, "Out1,2 *");
    title("", CS_NOUN_OUTPUT_GAIN, 0x7, 0, false, 21, "Out1-3 *");
    title("", CS_NOUN_OUTPUT_GAIN, 0x7, 0, true, 21, "O1-3 *");
    title("", CS_NOUN_OUTPUT_GAIN, outs, 0, false, 21, "All Out *");
    title("", CS_NOUN_PREAMP, ins, 0, false, 21, "All In *");
    title("", CS_NOUN_FILTER_GAIN, 0x2, 2, false, 21, "In2 B3 *");
    title("", CS_NOUN_FILTER_GAIN, 0x2, 2, true, 21, "I2B3 *");
    title("", CS_NOUN_CLIP_CH, 0x15, 0, false, 8, "3 ch *");
    title("", CS_NOUN_CLIP_CH, 0x15, 0, true, 6, "3ch *");
    title("", CS_NOUN_AUX, 1u << 4, 0, false, 16, "* 5");
    g_slot_name = "Pump";
    title("", CS_NOUN_AUX, 1u << 4, 0, false, 16, "Pump");
    title("", CS_NOUN_AUX_LEVEL, 1u << 4, 0, true, 16, "Pump Lvl");
}

int main(void) {
    test_v29_family();
    test_pre_group_versions();
    test_first_versions();
    test_containers();
    test_macros_and_labels();
    test_damaged();
    test_current();
    test_automations();
    test_validation();
    test_titles();
    printf("cs_targets_test (%d in + %d out): %d checks, %d failed: %s\n", NUM_INPUT_CHANNELS,
           NUM_OUTPUT_CHANNELS, g_checks, g_fail, g_fail ? "FAIL" : "PASS");
    return g_fail != 0;
}
