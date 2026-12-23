/*
 * settings_import.c: reads the settings of firmware before the settings log.
 *
 * Those lived in one directory sector, versions 1 to 31. Every version is the same sequence of
 * blocks; k_blocks says which versions hold a block and how large it was. This file never grows:
 * new settings start in the log.
 */
#include "settings_import.h"
#include "settings_records.h"
#include "notify.h"              // notify_image(): work space for a preset
#include "preset_import.h"
#include "preset_store.h"
#include "ac3_config.h"
#include "lg_sound_sync.h"
#include "wiring_record.h"
#include "control_surfaces.h"
#include "control_surfaces_display.h"   // cs_display_noun_label(): page labels
#include "crc32.h"
#include "flash_write.h"

#include <stdio.h>
#include <string.h>

#define DIR_MAGIC    0x44535032u   // "DSP2"
#define DIR_VERSION  31            // the last one written

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    uint32_t crc;                    // over the blocks
} DirHeader;

typedef struct __attribute__((packed)) {
    uint8_t  startup_mode;
    uint8_t  default_slot;
    uint8_t  last_active_slot;
    uint8_t  output_config_mode;
    uint16_t slot_occupied;
    uint8_t  master_volume_mode;     // V1: "include master volume", the same values
    uint8_t  spdif_rx_pin;           // read from V2 and V3 only, later copies are in the wiring
} DirIndex;

typedef struct __attribute__((packed)) {
    uint8_t version;                 // 0 = never saved
    uint8_t reserved[3];
    WireLimiterOutput out[9];
} DirLimiter;

typedef struct __attribute__((packed)) {
    uint8_t version;                 // 0 = never saved
    uint8_t value[3];
} DirSmall;                          // output latency (id) and AC-3 (enabled, drc, dialnorm)

typedef struct __attribute__((packed)) {
    uint8_t version;                 // 0 = never saved
    uint8_t pins_r[4];
    uint8_t levels[4];
    uint8_t reserved[3];
} DirPwm;

// Control Surfaces tables of directories V7 and V8.
typedef struct __attribute__((packed)) {
    uint8_t type;
    uint8_t noun;
    uint8_t action;
    uint8_t flags;
    uint8_t gpio[2];
    uint8_t reserved[2];
    int16_t value;
    int16_t step;
    int16_t range_min;
    int16_t range_max;
} CsBinding_v1;                      // 16 bytes

typedef struct __attribute__((packed)) {
    uint8_t       version;          // == 1
    uint8_t       reserved[3];
    CsBinding_v1  bindings[8];
} CsFlashConfig_v1;                 // 132 bytes

// Those of V9..V29, whose entries named one channel, or one of the groups below when
// their GROUP flag was set.
#define CS_V1_MAX_GROUPS   8
#define CS_V1_FLAG_GROUP   0x20      // binding, IR command and macro step flags
#define CS_V1_DPAGE_GROUP  0x02      // display page flags

typedef struct __attribute__((packed)) {
    uint8_t  type;
    uint8_t  noun;
    uint8_t  action;
    uint8_t  flags;
    uint8_t  gpio[2];
    uint8_t  event;
    uint8_t  target;                 // channel, aux slot, or group index
    uint8_t  index;
    uint8_t  base_bright;
    int16_t  value;
    int16_t  step;
    int16_t  range_min;
    int16_t  range_max;
    uint16_t on_delay;
    uint16_t off_delay;
    uint8_t  extras;
    uint8_t  reserved2;
} CsBinding_v2;                      // 24 bytes

typedef struct __attribute__((packed)) {
    uint8_t      version;            // <= 2
    uint8_t      reserved[3];
    CsBinding_v2 bindings[16];
} CsFlashConfig_v2;                  // 388 bytes

typedef struct __attribute__((packed)) {
    uint8_t  noun;
    uint8_t  action;
    uint8_t  flags;
    uint8_t  target;
    uint8_t  index;
    uint8_t  protocol;
    int16_t  value;
    int16_t  step;
    uint8_t  reserved[2];
    uint32_t code;
} IrCommand_v1;                      // 16 bytes

typedef struct __attribute__((packed)) {
    uint8_t      version;            // 1: directories V11..V16
    uint8_t      reserved[3];
    IrCommand_v1 cmds[8];
} CsIrConfig_v1;                     // 132 bytes

typedef struct __attribute__((packed)) {
    uint8_t      version;            // <= 2: directories V17..V29
    uint8_t      reserved[3];
    IrCommand_v1 cmds[16];
} CsIrConfig_v2;                     // 260 bytes

typedef struct __attribute__((packed)) {
    uint8_t  target_kind;            // CS_TARGET_INPUT_CH / _OUTPUT_CH / _DSP_CH; 0 = empty
    uint8_t  reserved[3];
    uint32_t member_mask;            // counted in the kind's own channel space
    char     name[CS_NAME_LEN];
} CsGroup_v1;                        // 40 bytes

typedef struct __attribute__((packed)) {
    uint8_t    version;              // <= 1
    uint8_t    reserved[3];
    CsGroup_v1 groups[CS_V1_MAX_GROUPS];
} CsGroupConfig_v1;                  // 324 bytes

typedef struct __attribute__((packed)) {
    uint8_t  noun;
    uint8_t  action;
    uint8_t  flags;
    uint8_t  target;
    uint8_t  index;
    uint8_t  reserved;
    int16_t  value;
    int16_t  step;
    uint16_t pre_delay;
} CsMacroStep_v1;                    // 12 bytes

typedef struct __attribute__((packed)) {
    char           name[CS_NAME_LEN];
    uint8_t        step_count;
    uint8_t        reserved[3];
    CsMacroStep_v1 steps[8];
} CsMacro_v1;                        // 132 bytes

typedef struct __attribute__((packed)) {
    uint8_t    version;              // <= 1
    uint8_t    reserved[3];
    CsMacro_v1 macros[8];
} CsMacroConfig_v1;                  // 1060 bytes

typedef struct __attribute__((packed)) {
    uint8_t noun;
    uint8_t target;
    uint8_t index;
    uint8_t flags;
} CsDisplayPage_v1;                  // 4 bytes

typedef struct __attribute__((packed)) {
    uint8_t          version;        // <= 1
    uint8_t          reserved[3];
    CsDisplayCfg     cfg;
    CsDisplayPage_v1 pages[16];
} CsDisplayFlash_v1;                 // 80 bytes

_Static_assert(sizeof(CsFlashConfig_v1) == 132 && sizeof(CsFlashConfig_v2) == 388 &&
               sizeof(CsIrConfig_v1) == 132 && sizeof(CsIrConfig_v2) == 260 &&
               sizeof(CsGroupConfig_v1) == 324 && sizeof(CsMacroConfig_v1) == 1060 &&
               sizeof(CsDisplayFlash_v1) == 80,
               "pre-V30 Control Surfaces geometry is frozen");


enum {
    B_INDEX, B_VOLUME, B_NAMES, B_DAC, B_WIRING, B_UART, B_I2C, B_CS_CONFIG, B_CS_NAMES, B_CS_IR,
    B_CS_GROUPS, B_CS_MACROS, B_CS_DISPLAY, B_CS_AUX, B_LIMITER, B_LATENCY, B_INPUT_NAMES,
    B_BOARD_NAME, B_AC3, B_PWM, B_LED, B_PREVIOUS, B_COUNT
};

// Flash order. A block whose size changed has one row per size.
static const struct { uint8_t block, first, last; uint16_t size; } k_blocks[] = {
    {B_INDEX,        1, 31,   8},
    {B_VOLUME,       2, 31,   4},
    {B_NAMES,        1, 31, 320},
    {B_DAC,          3, 31,  16},
    {B_WIRING,       4,  4,  20}, {B_WIRING,  5,  7, 23}, {B_WIRING,  8, 11, 25}, {B_WIRING, 12, 12, 28},
    {B_WIRING,      13, 13,  29}, {B_WIRING, 14, 14, 31}, {B_WIRING, 15, 15, 34}, {B_WIRING, 16, 31, 35},
    {B_UART,         6, 31,   8},
    {B_I2C,          6, 31,   8},
    {B_CS_CONFIG,    7,  8, sizeof(CsFlashConfig_v1)},
    {B_CS_CONFIG,    9, 29, sizeof(CsFlashConfig_v2)},
    {B_CS_CONFIG,   30, 31, 388},
    {B_CS_NAMES,    10, 31, 512},
    {B_CS_IR,       11, 16, sizeof(CsIrConfig_v1)},
    {B_CS_IR,       17, 29, sizeof(CsIrConfig_v2)},
    {B_CS_IR,       30, 31, 260},
    {B_CS_GROUPS,   18, 29, sizeof(CsGroupConfig_v1)},
    {B_CS_MACROS,   18, 31, 1060},
    {B_CS_DISPLAY,  19, 29, sizeof(CsDisplayFlash_v1)},
    {B_CS_DISPLAY,  30, 31, 400},
    {B_CS_AUX,      20, 20, 292},    // dropped by V21
    {B_LIMITER,     22, 31, sizeof(DirLimiter)},
    {B_LATENCY,     23, 31, sizeof(DirSmall)},
    {B_INPUT_NAMES, 24, 31, 256},
    {B_BOARD_NAME,  25, 31,  32},
    {B_AC3,         27, 31, sizeof(DirSmall)},
    {B_PWM,         28, 31, sizeof(DirPwm)},
    {B_LED,         29, 31,   4},
    {B_PREVIOUS,    31, 31,   4},
};

_Static_assert(sizeof(DirHeader) == 12 && sizeof(DirIndex) == 8 && sizeof(DirLimiter) == 112 &&
               sizeof(DirPwm) == 12, "old directory geometry");
// Records copied unconverted. One that changes shape needs its old type kept here first.
_Static_assert(sizeof(DacHwMuteConfig) == 16 && sizeof(UartCtrlConfig) == 8 && sizeof(I2cCtrlConfig) == 8 &&
               sizeof(CsFlashConfig) == 388 && sizeof(CsIrConfig) == 260 && sizeof(CsMacroConfig) == 1060 &&
               sizeof(CsDisplayFlash) == 400 && sizeof(CsAutoConfig) == 436,
               "a record copied from the old directory changed size");

// The channels an old reference named. Outputs and DSP channels may still name the output V28
// removed, one past the last: its bit is dropped, and *removed says it was the only one.
static uint16_t cs_targets_from_v1(uint8_t noun, uint8_t target, bool grouped,
                                   const CsGroupConfig_v1 *groups, bool *removed) {
    *removed = false;
    const CsNounDesc *nd = control_surfaces_noun_desc(noun);
    if (!nd || nd->target_kind == CS_TARGET_NONE) return 0;
    uint8_t kind = (nd->target_kind == CS_TARGET_DSP_BAND) ? CS_TARGET_DSP_CH : nd->target_kind;
    uint32_t count = (kind == CS_TARGET_INPUT_CH)  ? NUM_INPUT_CHANNELS
                   : (kind == CS_TARGET_OUTPUT_CH) ? NUM_OUTPUT_CHANNELS
                   : (kind == CS_TARGET_DSP_CH)    ? NUM_CHANNELS : CS_MAX_BINDINGS;
    uint32_t gone = (kind == CS_TARGET_OUTPUT_CH || kind == CS_TARGET_DSP_CH) ? 1u << count : 0;
    uint32_t known = ((1u << count) - 1u) | gone;
    uint32_t m = 0;
    if (!grouped) {
        if (target < 32) m = (1u << target) & known;
    } else if (groups && target < CS_V1_MAX_GROUPS && kind != CS_TARGET_AUX) {
        const CsGroup_v1 *g = &groups->groups[target];
        if (g->target_kind == kind && (g->member_mask & ~known) == 0 &&
            !g->reserved[0] && !g->reserved[1] && !g->reserved[2])
            m = g->member_mask;
    }
    *removed = (m != 0 && m == gone);
    return (uint16_t)(m & ~gone);
}

// MATCH_ABS and REQUIRE_ALL now need two or more channels; on one they changed nothing.
static uint8_t cs_flags_from_v1(uint8_t flags, uint16_t targets) {
    flags &= (uint8_t)~CS_V1_FLAG_GROUP;
    if (!cs_targets_multi(targets)) flags &= (uint8_t)~(CS_FLAG_MATCH_ABS | CS_FLAG_REQUIRE_ALL);
    return flags;
}

// The IR, display and aux containers carry noun 0, so their reused fields copy as they are.
static void cs_binding_from_v2(CsBinding *n, const CsBinding_v2 *o, const CsGroupConfig_v1 *groups) {
    if (o->type == CS_TYPE_NONE) return;
    bool removed;
    uint16_t targets = cs_targets_from_v1(o->noun, o->target, (o->flags & CS_V1_FLAG_GROUP) != 0,
                                          groups, &removed);
    if (removed) return;
    n->type        = o->type;
    n->noun        = o->noun;
    n->action      = o->action;
    n->flags       = cs_flags_from_v1(o->flags, targets);
    n->gpio[0]     = o->gpio[0];
    n->gpio[1]     = o->gpio[1];
    n->targets     = targets;
    n->event       = o->event;
    n->index       = o->index;
    n->base_bright = o->base_bright;
    n->extras      = o->extras;
    n->value       = o->value;
    n->step        = o->step;
    n->range_min   = o->range_min;
    n->range_max   = o->range_max;
    n->on_delay    = o->on_delay;
    n->off_delay   = o->off_delay;
}

static void cs_config_from_v2(CsFlashConfig *dst, const CsFlashConfig_v2 *src, const CsGroupConfig_v1 *groups) {
    memset(dst, 0, sizeof(*dst));
    dst->version = CS_CONFIG_VERSION;
    if (src->version > 2) return;
    for (int s = 0; s < CS_MAX_BINDINGS; s++)
        cs_binding_from_v2(&dst->bindings[s], &src->bindings[s], groups);
}

// Eight shorter bindings with no event, target or index: a short press on the first channel.
static void cs_config_from_v1(CsFlashConfig *dst, const CsFlashConfig_v1 *src) {
    memset(dst, 0, sizeof(*dst));
    dst->version = CS_CONFIG_VERSION;
    for (int s = 0; s < 8; s++) {
        const CsBinding_v1 *o = &src->bindings[s];
        const CsBinding_v2 b = {
            .type = o->type, .noun = o->noun, .action = o->action, .flags = o->flags,
            .gpio = {o->gpio[0], o->gpio[1]}, .value = o->value, .step = o->step,
            .range_min = o->range_min, .range_max = o->range_max,
        };
        cs_binding_from_v2(&dst->bindings[s], &b, NULL);
    }
}

static void cs_ir_from_v1(CsIrConfig *dst, const IrCommand_v1 *cmds, int count, const CsGroupConfig_v1 *groups) {
    memset(dst, 0, sizeof(*dst));
    dst->version = CS_IR_CONFIG_VERSION;
    for (int s = 0; s < count; s++) {
        const IrCommand_v1 *o = &cmds[s];
        IrCommand *n = &dst->cmds[s];
        if (o->protocol == CS_IR_PROTO_NONE) continue;
        bool removed;
        uint16_t targets = cs_targets_from_v1(o->noun, o->target, (o->flags & CS_V1_FLAG_GROUP) != 0,
                                              groups, &removed);
        if (removed) continue;
        n->noun     = o->noun;
        n->action   = o->action;
        n->flags    = cs_flags_from_v1(o->flags, targets);
        n->index    = o->index;
        n->targets  = targets;
        n->value    = o->value;
        n->step     = o->step;
        n->protocol = o->protocol;
        n->code     = o->code;
    }
}

static void cs_macros_from_v1(CsMacroConfig *dst, const CsMacroConfig_v1 *src, const CsGroupConfig_v1 *groups) {
    static const CsMacroStep empty_step;
    memset(dst, 0, sizeof(*dst));
    dst->version = CS_MACRO_CONFIG_VERSION;
    if (src->version > 1 || src->reserved[0] || src->reserved[1] || src->reserved[2]) return;
    for (int m = 0; m < CS_MAX_MACROS; m++) {
        const CsMacro_v1 *om = &src->macros[m];
        CsMacro *nm = &dst->macros[m];
        memcpy(nm->name, om->name, CS_NAME_LEN);
        nm->step_count = om->step_count > CS_MAX_MACRO_STEPS ? CS_MAX_MACRO_STEPS : om->step_count;
        bool cleared = false, any_left = false;
        for (int k = 0; k < CS_MAX_MACRO_STEPS; k++) {
            const CsMacroStep_v1 *o = &om->steps[k];
            CsMacroStep *n = &nm->steps[k];
            bool removed;
            uint16_t targets = cs_targets_from_v1(o->noun, o->target, (o->flags & CS_V1_FLAG_GROUP) != 0,
                                                  groups, &removed);
            if (removed) { cleared = true; continue; }
            n->noun      = o->noun;
            n->action    = o->action;
            n->flags     = cs_flags_from_v1(o->flags, targets);
            n->index     = o->index;
            n->targets   = targets;
            n->value     = o->value;
            n->step      = o->step;
            n->pre_delay = o->pre_delay;
            if (k < nm->step_count && memcmp(n, &empty_step, sizeof(*n)) != 0) any_left = true;
        }
        // A macro of the removed output alone has nothing left to run: empty it.
        if (cleared && !any_left) memset(nm, 0, sizeof(*nm));
    }
}

static void cs_display_from_v1(CsDisplayFlash *dst, const CsDisplayFlash_v1 *src, const CsGroupConfig_v1 *groups) {
    memset(dst, 0, sizeof(*dst));
    dst->version = CS_DISPLAY_CONFIG_VERSION;
    if (src->version > 1 || src->reserved[0] || src->reserved[1] || src->reserved[2]) return;
    dst->cfg = src->cfg;
    for (int p = 0; p < CS_MAX_DISPLAY_PAGES; p++) {
        const CsDisplayPage_v1 *o = &src->pages[p];
        CsDisplayPage *n = &dst->pages[p];
        const uint8_t keep = CS_DPAGE_ACTIVE | CS_DPAGE_LARGE | CS_DPAGE_BAR;
        if (!(o->flags & CS_DPAGE_ACTIVE) || (o->flags & (uint8_t)~(keep | CS_V1_DPAGE_GROUP))) continue;
        bool grouped = (o->flags & CS_V1_DPAGE_GROUP) != 0, removed;
        uint16_t targets = cs_targets_from_v1(o->noun, o->target, grouped, groups, &removed);
        if (removed) continue;
        n->noun    = o->noun;
        n->index   = o->index;
        n->targets = targets;
        n->flags   = o->flags & keep;
        // The title a named group gave the page becomes its label, cut to fit.
        if (grouped && groups && o->target < CS_V1_MAX_GROUPS && groups->groups[o->target].name[0])
            (void)snprintf(n->label, sizeof(n->label), "%.*s %s", CS_NAME_LEN - 1,
                           groups->groups[o->target].name, cs_display_noun_label(o->noun));
    }
}

// Where converted records are built, in the staging area.
typedef struct {
    CsFlashConfig  cs_config;
    CsIrConfig     cs_ir;
    CsMacroConfig  cs_macros;
    CsDisplayFlash cs_display;
} ImportWork;
_Static_assert(sizeof(ImportWork) <= SETTINGS_SCRATCH_BYTES, "the import must fit the staging area");

static bool block_known(uint8_t version, const uint8_t reserved[3], uint8_t newest) {
    return version <= newest && !reserved[0] && !reserved[1] && !reserved[2];
}

// Finds every block of the stored directory. Its version, or 0 when there is none to read.
static uint8_t find_blocks(const void *at[B_COUNT], uint16_t size[B_COUNT], const uint8_t **after) {
    const uint8_t *dir = flash_read_ptr(OLD_DIR_OFFSET);
    const DirHeader *h = (const DirHeader *)dir;
    if (h->magic != DIR_MAGIC || h->version < 1 || h->version > DIR_VERSION) return 0;
    uint32_t end = sizeof *h;
    for (unsigned i = 0; i < sizeof k_blocks / sizeof k_blocks[0]; i++) {
        if (h->version < k_blocks[i].first || h->version > k_blocks[i].last) continue;
        at[k_blocks[i].block] = dir + end;
        size[k_blocks[i].block] = k_blocks[i].size;
        end += k_blocks[i].size;
    }
    *after = dir + end;
    return crc32_update(0, dir + sizeof *h, end - sizeof *h) == h->crc ? (uint8_t)h->version : 0;
}

bool settings_import_present(void) {
    const void *at[B_COUNT];
    uint16_t size[B_COUNT];
    const uint8_t *after;
    return find_blocks(at, size, &after) != 0;
}

// Each older wiring layout is a prefix of the next.
static void wiring_from_dir(WiringRecord *w, const void *const at[B_COUNT], const uint16_t size[B_COUNT], uint8_t v) {
    wiring_defaults(w);
    if (!at[B_WIRING]) {
        if (v >= 2) w->spdif_rx_pin = ((const DirIndex *)at[B_INDEX])->spdif_rx_pin;
        return;
    }
    memset(w, 0, sizeof *w);
    memcpy(w, at[B_WIRING], size[B_WIRING]);
    if (v < 15) w->adat_input_pin = 0xFF;
    if (v < 26) w->input_blocks = input_blocks_from_legacy(w->input_blocks);
    if (v < 28) w->output_pins[NUM_PIN_OUTPUTS] = 0;   // the output V28 removed
    const DirPwm *pwm = at[B_PWM];
    for (int i = 0; i < NUM_PIN_OUTPUTS; i++) {
        bool saved = pwm && pwm->version == 1;
        w->output_pins_r[i] = saved ? pwm->pins_r[i] : (uint8_t)(w->output_pins[i] ^ 1u);
        w->output_pwm_levels[i] = saved ? pwm->levels[i] : OUTPUT_PWM_LEVEL_DEFAULT;
        // Data from before PWM existed can never select it.
        if (!saved && w->output_types[i] == OUTPUT_TYPE_PWM) w->output_types[i] = OUTPUT_TYPE_SPDIF;
    }
    w->output_block = output_block_encode(1, NUM_SPDIF_INSTANCES);
}

static uint8_t startup_slot(const DirIndex *ix) {
    return ix->startup_mode == PRESET_STARTUP_SPECIFIED ? ix->default_slot : ix->last_active_slot;
}

bool settings_import(uint8_t *page, void *scratch) {
    const void *at[B_COUNT] = {0};
    uint16_t size[B_COUNT] = {0};
    const uint8_t *after;
    const uint8_t v = find_blocks(at, size, &after);
    if (!v) return false;

    const DirIndex *ix = at[B_INDEX];
    const bool preset_wiring = ix->output_config_mode == 1, preset_volume = ix->master_volume_mode == 1;
    const DirLimiter *lim = at[B_LIMITER];
    const DirSmall *lat = at[B_LATENCY], *ac3 = at[B_AC3];

    // The device comes up as it would have: with what its startup preset held, where the old
    // modes said so.
    WireBulkParams *dev = notify_image();
    memset(dev, 0, sizeof *dev);
    dev->lg_sound_sync.enabled = LG_SOUND_SYNC_DEFAULT_ENABLED;
    dev->master_volume.master_volume_db = MASTER_VOL_DEFAULT_DB;
    WiringRecord wiring;
    wiring_from_dir(&wiring, at, size, v);
    dev->wiring.record = wiring;
    limiter_config_defaults(dev->limiter.outputs);
    ac3_config_defaults((Ac3Config *)&dev->ac3);
    const uint8_t slot = startup_slot(ix);
    const bool have_slot = slot < PRESET_SLOTS && ((ix->slot_occupied >> slot) & 1u) &&
                           preset_old_valid(preset_area(slot), slot);
    if (have_slot) preset_old_read(preset_area(slot), dev);
    if (!preset_wiring) {
        dev->wiring.record = wiring;
        limiter_config_defaults(dev->limiter.outputs);
        ac3_config_defaults((Ac3Config *)&dev->ac3);
        if (lim && lim->version == 1) memcpy(dev->limiter.outputs, lim->out, NUM_OUTPUT_CHANNELS * sizeof lim->out[0]);
        if (ac3 && ac3->version == 1) memcpy(&dev->ac3, ac3->value, sizeof ac3->value);
    } else if (!have_slot) {
        wiring_defaults(&dev->wiring.record);
    }
    if (!preset_volume) {
        dev->master_volume.master_volume_db = MASTER_VOL_DEFAULT_DB;
        if (at[B_VOLUME]) memcpy(&dev->master_volume.master_volume_db, at[B_VOLUME], sizeof(float));
    }
    const float master_db = dev->master_volume.master_volume_db;
    const int16_t user_volume = (int16_t)(dev->user_volume.user_volume_db * 256.0f);

    PresetIndex index;
    settings_get(REC_PRESET_INDEX, &index);      // the defaults: nothing is stored yet
    index.last_active_slot = ix->last_active_slot;
    index.previous_slot = at[B_PREVIOUS] ? *(const uint8_t *)at[B_PREVIOUS] : 0;
    index.slot_occupied = ix->slot_occupied;
    for (uint8_t s = 0; s < PRESET_SLOTS; s++) {
        if (preset_volume) index.old_recall[s] |= PRESET_RECALL_MASTER_VOLUME;
        if (!preset_wiring || !((ix->slot_occupied >> s) & 1u) || !preset_old_valid(preset_area(s), s)) continue;
        // Wired like the device, so the option stays off.
        WiringRecord own = dev->wiring.record;
        preset_old_wiring(preset_area(s), &own);
        if (memcmp(&own, &dev->wiring.record, sizeof own)) index.old_recall[s] |= PRESET_RECALL_WIRING;
    }
    // Older firmware always offered I2S. After the loop above: the presets are compared without it.
    if (dev->input.source == INPUT_SOURCE_I2S) dev->wiring.record.input_blocks |= 0x08u;
    const StartupConfig startup = {.preset_mode = ix->startup_mode, .preset_slot = ix->default_slot,
                                   .volume_mode = preset_volume ? STARTUP_VOLUME_LAST : STARTUP_VOLUME_FIXED,
                                   .volume_db = master_db};

    ImportWork *w = scratch;
    memset(w, 0, sizeof *w);
    LogRecord list[REC_COUNT];
    unsigned n = 0;
#define ADD(tag, ptr)  settings_record(&list[n++], (tag), (ptr))

    ADD(REC_PRESET_INDEX, &index);
    ADD(REC_STARTUP, &startup);
    ADD(REC_PRESET_NAMES, at[B_NAMES]);
    ADD(REC_WIRING, &dev->wiring.record);
    ADD(REC_LIMITER, dev->limiter.outputs);
    ADD(REC_AC3, &dev->ac3);
    ADD(REC_LG_SOUND_SYNC, &dev->lg_sound_sync.enabled);
    ADD(REC_MASTER_VOLUME, &master_db);
    ADD(REC_USER_VOLUME, &user_volume);
    ADD(REC_INPUT_SOURCE, &dev->input.source);
    if (at[B_DAC]) ADD(REC_DAC_MUTE, at[B_DAC]);
    if (at[B_UART]) ADD(REC_UART, at[B_UART]);
    if (at[B_I2C]) ADD(REC_I2C, at[B_I2C]);

    if (lat && lat->version == 1) ADD(REC_OUTPUT_LATENCY, lat->value);
    if (at[B_LED]) ADD(REC_STATUS_LED, at[B_LED]);
    if (at[B_INPUT_NAMES]) ADD(REC_INPUT_NAMES, at[B_INPUT_NAMES]);
    if (at[B_BOARD_NAME]) ADD(REC_BOARD_NAME, at[B_BOARD_NAME]);

    const CsGroupConfig_v1 *groups = at[B_CS_GROUPS];
    if (groups && !block_known(groups->version, groups->reserved, 1)) groups = NULL;
    if (at[B_CS_NAMES]) ADD(REC_CS_NAMES, at[B_CS_NAMES]);
    if (v >= 30) {
        ADD(REC_CS_BINDINGS, at[B_CS_CONFIG]);
        ADD(REC_CS_IR, at[B_CS_IR]);
        ADD(REC_CS_MACROS, at[B_CS_MACROS]);
        ADD(REC_CS_DISPLAY, at[B_CS_DISPLAY]);
    } else {
        if (v >= 9) cs_config_from_v2(&w->cs_config, at[B_CS_CONFIG], groups);
        else if (v >= 7) cs_config_from_v1(&w->cs_config, at[B_CS_CONFIG]);
        if (v >= 7) ADD(REC_CS_BINDINGS, &w->cs_config);
        if (v >= 17) {
            const CsIrConfig_v2 *ir = at[B_CS_IR];
            if (block_known(ir->version, ir->reserved, 2)) cs_ir_from_v1(&w->cs_ir, ir->cmds, 16, groups);
        } else if (v >= 11) {
            cs_ir_from_v1(&w->cs_ir, ((const CsIrConfig_v1 *)at[B_CS_IR])->cmds, 8, NULL);
        }
        if (v >= 11) ADD(REC_CS_IR, &w->cs_ir);
        if (v >= 18) { cs_macros_from_v1(&w->cs_macros, at[B_CS_MACROS], groups); ADD(REC_CS_MACROS, &w->cs_macros); }
        if (v >= 19) { cs_display_from_v1(&w->cs_display, at[B_CS_DISPLAY], groups); ADD(REC_CS_DISPLAY, &w->cs_display); }
    }
    // Outputs that come back as they were kept their state in the binding.
    AuxStates aux = {0};
    const CsFlashConfig *cs = v >= 30 ? at[B_CS_CONFIG] : &w->cs_config;
    for (int b = 0; b < CS_MAX_BINDINGS; b++) {
        if (!(cs->bindings[b].extras & CS_AUX_X_BOOT_SAVED)) continue;
        if (cs->bindings[b].type != CS_TYPE_AUX_OUT && cs->bindings[b].type != CS_TYPE_AUX_PWM) continue;
        if (cs->bindings[b].extras & CS_AUX_X_BOOT_ON) aux.on |= (uint16_t)(1u << b);
        aux.level[b] = (uint16_t)cs->bindings[b].value;
    }
    ADD(REC_AUX_STATES, &aux);
    // The automations follow the directory with a checksum of their own.
    if (v == 31) {
        uint32_t crc;
        memcpy(&crc, after + sizeof(CsAutoConfig), sizeof crc);
        if (crc32_update(0, after, sizeof(CsAutoConfig)) == crc) ADD(REC_CS_AUTO, after);
    }
#undef ADD
    return settings_log_write(list, n, page);
}
