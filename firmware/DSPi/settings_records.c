/*
 * settings_records.c: see settings_records.h.
 */
#include "settings_records.h"
#include "ac3_config.h"
#include "audio_pipeline.h"      // output-ring stall bracket
#include "control_surfaces.h"
#include "control_surfaces_display.h"
#include "cs_automation.h"
#include "flash_write.h"
#include "i2c_control.h"
#include "limiter.h"
#include "audio_input.h"
#include "lg_sound_sync.h"
#include "output_latency.h"
#include "preset_store.h"
#include "settings_import.h"
#include "status_led.h"
#include "uart_control.h"
#include "usb_audio.h"
#include "wiring_record.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

DeviceSettings device_settings;

typedef struct {
    uint16_t size;
    uint8_t  version;                  // raised only when a layout cannot be extended
    uint8_t  kind;                     // REC_KIND_*
    void    *ram;                      // in device_settings: what a save stores, else NULL
    const void *(*live)(void *buf);    // the live value, packed into buf if need be
    void   (*defaults)(void *rec);     // NULL: all zeros
    void   (*check)(void *rec);        // replaces every bad value
    void   (*apply)(const void *rec);  // makes it live, NULL when main.c does that itself
} RecordRow;

// ---------------------------------------------------------------------------
// Rows
// ---------------------------------------------------------------------------

static float in_range(float v, float lo, float hi, float dflt) {
    return v != v ? dflt : v < lo ? lo : v > hi ? hi : v;
}

// As older firmware left it: every preset in its home area, storing the input and the volume.
static void index_defaults(void *rec) {
    PresetIndex *p = rec;
    for (int s = 0; s < PRESET_SLOTS; s++) {
        p->area[s] = (uint8_t)s;
        p->old_recall[s] = PRESET_RECALL_INPUT | PRESET_RECALL_USER_VOLUME;
    }
}
static void index_check(void *rec) {
    PresetIndex *p = rec;
    if (p->last_active_slot >= PRESET_SLOTS) p->last_active_slot = 0;
    if (p->previous_slot > PRESET_SLOTS) p->previous_slot = 0;
    p->slot_occupied &= (1u << PRESET_SLOTS) - 1u;
    for (int s = 0; s < PRESET_SLOTS; s++) {
        if (p->area[s] >= PRESET_AREAS) p->slot_occupied &= (uint16_t)~(1u << s);
        p->old_recall[s] &= PRESET_RECALL_ALL;
    }
    if (p->undo_kind > PRESET_UNDO_DELETE || p->undo_slot >= PRESET_SLOTS) p->undo_kind = PRESET_UNDO_NONE;
    p->undo_name[PRESET_NAME_LEN - 1] = '\0';
}

static void startup_defaults(void *rec) {
    *(StartupConfig *)rec = (StartupConfig){.preset_mode = PRESET_STARTUP_LAST_ACTIVE,
                                            .volume_mode = STARTUP_VOLUME_LAST,
                                            .volume_db = MASTER_VOL_DEFAULT_DB};
}
static void startup_check(void *rec) {
    StartupConfig *p = rec;
    float db = p->volume_db;
    if (p->preset_mode > PRESET_STARTUP_LAST_ACTIVE) p->preset_mode = PRESET_STARTUP_LAST_ACTIVE;
    if (p->preset_slot >= PRESET_SLOTS) p->preset_slot = 0;
    if (p->volume_mode > STARTUP_VOLUME_FIXED) p->volume_mode = STARTUP_VOLUME_LAST;
    p->volume_db = in_range(db, MASTER_VOL_MUTE_DB, MASTER_VOL_MAX_DB, MASTER_VOL_DEFAULT_DB);
}

static void timing_defaults(void *rec) {
    *(SaveTiming *)rec = (SaveTiming){.mode = SAVE_AFTER_DELAY, .seconds = 3};
}
static void timing_check(void *rec) {
    const SaveTiming *t = rec;
    if (t->mode > SAVE_WHEN_SILENT || t->seconds < 1 || t->seconds > 60) timing_defaults(rec);
}

_Static_assert(PRESET_NAME_LEN == 32 && INPUT_SOURCE_NAME_LEN == 32 && DEVICE_NAME_LEN == 32 &&
               CS_NAME_LEN == 32, "one terminator check serves every name table");
static void terminate(void *rec, unsigned count) {
    for (unsigned i = 0; i < count; i++) ((char *)rec)[i * 32u + 31u] = '\0';
}
static void preset_names_defaults(void *rec) { strcpy(rec, "Default"); }
static void preset_names_check(void *rec) { terminate(rec, PRESET_SLOTS); }
static void input_names_check(void *rec) { terminate(rec, INPUT_SOURCE_NAME_SLOTS); }
static void board_name_check(void *rec) { terminate(rec, 1); }
static void cs_names_check(void *rec) { terminate(rec, CS_MAX_BINDINGS); }

static const void *wiring_live(void *buf) { wiring_device(buf); return buf; }

static const void *volume_live(void *buf) { *(float *)buf = master_volume_db; return buf; }
static void volume_defaults(void *rec) { *(float *)rec = MASTER_VOL_DEFAULT_DB; }
static void volume_check(void *rec) {
    float *v = rec;
    *v = in_range(*v, MASTER_VOL_MUTE_DB, MASTER_VOL_MAX_DB, MASTER_VOL_DEFAULT_DB);
}

static const void *user_volume_live(void *buf) { *(int16_t *)buf = audio_state.volume; return buf; }
static void user_volume_check(void *rec) {
    int16_t *v = rec;
    if (*v > 0) *v = 0;
    if (*v < -(CENTER_VOLUME_INDEX * 256)) *v = -(CENTER_VOLUME_INDEX * 256);
}

static const void *input_source_live(void *buf) { *(uint8_t *)buf = active_input_source; return buf; }
static void input_source_check(void *rec) {
    if (!input_source_valid(*(uint8_t *)rec)) *(uint8_t *)rec = INPUT_SOURCE_USB;
}

static const void *lg_live(void *buf) { *(uint8_t *)buf = lg_sound_sync_get_enabled() ? 1 : 0; return buf; }
static void lg_defaults(void *rec) { *(uint8_t *)rec = LG_SOUND_SYNC_DEFAULT_ENABLED ? 1 : 0; }
static void lg_check(void *rec) { *(uint8_t *)rec = *(uint8_t *)rec != 0; }
static void lg_apply(const void *rec) { lg_sound_sync_set_enabled(*(const uint8_t *)rec != 0); }

// The common PCM5102A wiring, switched off.
static void dac_mute_defaults(void *rec) {
    *(DacHwMuteConfig *)rec = (DacHwMuteConfig){.active_low = DAC_HW_MUTE_DEFAULT_ACTIVE_LOW,
                                                .pin = DAC_HW_MUTE_DEFAULT_PIN,
                                                .hold_ms = DAC_HW_MUTE_DEFAULT_HOLD_MS,
                                                .release_ms = DAC_HW_MUTE_DEFAULT_RELEASE_MS};
}
static void dac_mute_check(void *rec) {
    if (!dac_hw_mute_scalars_valid(rec)) dac_mute_defaults(rec);
}

// The control interfaces' pins are judged when they come up.
static void uart_defaults(void *rec) {
    *(UartCtrlConfig *)rec = (UartCtrlConfig){.tx_pin = UART_CTRL_DEFAULT_TX_PIN,
                                              .rx_pin = UART_CTRL_DEFAULT_RX_PIN,
                                              .baud = UART_CTRL_DEFAULT_BAUD};
}
static void uart_check(void *rec) {
    UartCtrlConfig *u = rec;
    if (u->enabled > 1 || u->tx_pin > 29 || u->rx_pin > 29 ||
        u->baud < UART_CTRL_BAUD_MIN || u->baud > UART_CTRL_BAUD_MAX) uart_defaults(rec);
    if (u->notify_enable > 1) u->notify_enable = 0;
}
static void i2c_defaults(void *rec) {
    *(I2cCtrlConfig *)rec = (I2cCtrlConfig){.sda_pin = I2C_CTRL_DEFAULT_SDA_PIN,
                                            .scl_pin = I2C_CTRL_DEFAULT_SCL_PIN,
                                            .address = I2C_CTRL_DEFAULT_ADDRESS};
}
static void i2c_check(void *rec) {
    const I2cCtrlConfig *i = rec;
    if (i->enabled > 1 || i->sda_pin > 29 || i->scl_pin > 29 ||
        i->address < I2C_CTRL_ADDRESS_MIN || i->address > I2C_CTRL_ADDRESS_MAX) i2c_defaults(rec);
}

static const void *limiter_live(void *buf) { (void)buf; return limiter_config; }
static void limiter_defaults(void *rec) { limiter_config_defaults(rec); }
static void limiter_check(void *rec) { limiter_config_check(rec); }
static void limiter_apply(const void *rec) {
    memcpy(limiter_config, rec, sizeof limiter_config);
    limiter_update_pending = true;
}

static const void *ac3_live(void *buf) { (void)buf; return &ac3_config; }
static void ac3_defaults(void *rec) { ac3_config_defaults(rec); }
static void ac3_check(void *rec) { (void)ac3_config_sanitize(rec); }
static void ac3_apply(const void *rec) { ac3_config = *(const Ac3Config *)rec; }

static const void *latency_live(void *buf) { *(uint8_t *)buf = output_latency_requested(); return buf; }
static void latency_defaults(void *rec) { *(uint8_t *)rec = OUTPUT_LATENCY_DEFAULT; }
static void latency_check(void *rec) {
    if (!output_latency_find(*(uint8_t *)rec)) latency_defaults(rec);
}

static const void *led_live(void *buf) { *(uint8_t *)buf = status_led_mode(); return buf; }
static void led_check(void *rec) {
    if (*(uint8_t *)rec > STATUS_LED_OFF) *(uint8_t *)rec = STATUS_LED_BLINK;
}
static void led_apply(const void *rec) { status_led_set(*(const uint8_t *)rec); }

// Control Surfaces entries get a shallow check here; the engine judges each one as it loads.
// The layout byte is always the current one: LogRecord.version tells layouts apart.
static const void *cs_bindings_live(void *buf) { (void)buf; return control_surfaces_config(); }
static void cs_bindings_check(void *rec) {
    CsFlashConfig *c = rec;
    c->version = CS_CONFIG_VERSION;
    for (int s = 0; s < CS_MAX_BINDINGS; s++) {
        const CsBinding *b = &c->bindings[s];
        if (b->type >= CS_TYPE_COUNT ||
            (b->type != CS_TYPE_NONE && (b->noun >= CS_NOUN_COUNT || b->action >= CS_ACT_COUNT ||
                                         b->event >= CS_EVT_COUNT)))
            memset(&c->bindings[s], 0, sizeof(CsBinding));
    }
}
static const void *cs_names_live(void *buf) { (void)buf; return control_surfaces_names(); }

static const void *cs_ir_live(void *buf) { (void)buf; return control_surfaces_ir_config(); }
static void cs_ir_check(void *rec) {
    CsIrConfig *c = rec;
    c->version = CS_IR_CONFIG_VERSION;
    for (int s = 0; s < CS_MAX_IR_COMMANDS; s++) {
        const IrCommand *i = &c->cmds[s];
        if (i->protocol >= CS_IR_PROTO_COUNT ||
            (i->protocol != CS_IR_PROTO_NONE && (i->noun >= CS_NOUN_COUNT || i->action >= CS_ACT_COUNT)))
            memset(&c->cmds[s], 0, sizeof(IrCommand));
    }
}

static const void *cs_macros_live(void *buf) { (void)buf; return control_surfaces_macro_config(); }
static void cs_macros_check(void *rec) {
    CsMacroConfig *c = rec;
    c->version = CS_MACRO_CONFIG_VERSION;
    for (int m = 0; m < CS_MAX_MACROS; m++) {
        if (c->macros[m].step_count > CS_MAX_MACRO_STEPS) c->macros[m].step_count = CS_MAX_MACRO_STEPS;
        c->macros[m].name[CS_NAME_LEN - 1] = '\0';
    }
}

static const void *cs_display_rec_live(void *buf) { (void)buf; return control_surfaces_display_flash(); }
static void cs_display_check(void *rec) {
    CsDisplayFlash *c = rec;
    c->version = CS_DISPLAY_CONFIG_VERSION;
    if (c->cfg.mode > CS_DMODE_CYCLE_ALL) c->cfg.mode = CS_DMODE_FIXED;
    if (c->cfg.home_page >= CS_MAX_DISPLAY_PAGES) c->cfg.home_page = 0;
    for (int p = 0; p < CS_MAX_DISPLAY_PAGES; p++) {
        if (c->pages[p].flags & ~(uint8_t)(CS_DPAGE_ACTIVE | CS_DPAGE_LARGE | CS_DPAGE_BAR))
            memset(&c->pages[p], 0, sizeof(CsDisplayPage));
        c->pages[p].label[CS_PAGE_LABEL_LEN - 1] = '\0';
    }
}

static const void *cs_auto_live(void *buf) { cs_auto_to_store(buf); return buf; }
// Judged when an aux output comes up with its value.
static void aux_check(void *rec) { (void)rec; }
static void cs_auto_check(void *rec) { ((CsAutoConfig *)rec)->version = CS_AUTO_CONFIG_VERSION; }

#define DS(field)  sizeof device_settings.field, 1
#define REMEMBERED (REC_KIND_REMEMBERED | REC_KIND_SILENT)
static const RecordRow k_rows[REC_COUNT] = {
    // size and version, kind, ram, live, defaults, check, apply
    [REC_PRESET_INDEX]   = {DS(index), REC_KIND_REMEMBERED, &device_settings.index, NULL, index_defaults, index_check, NULL},
    [REC_PRESET_NAMES]   = {DS(preset_names), 0, device_settings.preset_names, NULL, preset_names_defaults, preset_names_check, NULL},
    [REC_INPUT_NAMES]    = {DS(input_names), 0, device_settings.input_names, NULL, NULL, input_names_check, NULL},
    [REC_BOARD_NAME]     = {DS(board_name), 0, device_settings.board_name, NULL, NULL, board_name_check, NULL},
    [REC_WIRING]         = {sizeof(WiringRecord), 1, REC_KIND_CLASHES, NULL, wiring_live, wiring_defaults, wiring_check, NULL},
    [REC_MASTER_VOLUME]  = {DS(master_volume_db), REMEMBERED, &device_settings.master_volume_db, volume_live, volume_defaults, volume_check, NULL},
    [REC_DAC_MUTE]       = {DS(dac_mute), REC_KIND_CLASHES, &device_settings.dac_mute, NULL, dac_mute_defaults, dac_mute_check, NULL},
    [REC_UART]           = {DS(uart), REC_KIND_CLASHES, &device_settings.uart, NULL, uart_defaults, uart_check, NULL},
    [REC_I2C]            = {DS(i2c), REC_KIND_CLASHES, &device_settings.i2c, NULL, i2c_defaults, i2c_check, NULL},
    [REC_LIMITER]        = {DS(limiter), REC_KIND_SILENT, device_settings.limiter, limiter_live, limiter_defaults, limiter_check, limiter_apply},
    [REC_AC3]            = {sizeof(Ac3Config), 1, REC_KIND_CLASHES, NULL, ac3_live, ac3_defaults, ac3_check, ac3_apply},
    [REC_OUTPUT_LATENCY] = {DS(output_latency), REC_KIND_CLASHES, &device_settings.output_latency, latency_live, latency_defaults, latency_check, NULL},
    [REC_STATUS_LED]     = {1, 1, 0, NULL, led_live, NULL, led_check, led_apply},
    [REC_CS_BINDINGS]    = {sizeof(CsFlashConfig), 1, REC_KIND_CLASHES, NULL, cs_bindings_live, NULL, cs_bindings_check, NULL},
    [REC_CS_NAMES]       = {CS_MAX_BINDINGS * CS_NAME_LEN, 1, 0, NULL, cs_names_live, NULL, cs_names_check, NULL},
    [REC_CS_IR]          = {sizeof(CsIrConfig), 1, REC_KIND_CLASHES, NULL, cs_ir_live, NULL, cs_ir_check, NULL},
    [REC_CS_MACROS]      = {sizeof(CsMacroConfig), 1, REC_KIND_CLASHES, NULL, cs_macros_live, NULL, cs_macros_check, NULL},
    [REC_CS_DISPLAY]     = {sizeof(CsDisplayFlash), 1, REC_KIND_CLASHES, NULL, cs_display_rec_live, NULL, cs_display_check, NULL},
    [REC_CS_AUTO]        = {sizeof(CsAutoConfig), 1, REC_KIND_CLASHES, NULL, cs_auto_live, NULL, cs_auto_check, NULL},
    [REC_STARTUP]        = {DS(startup), 0, &device_settings.startup, NULL, startup_defaults, startup_check, NULL},
    [REC_USER_VOLUME]    = {DS(user_volume), REMEMBERED, &device_settings.user_volume, user_volume_live, NULL, user_volume_check, NULL},
    [REC_INPUT_SOURCE]   = {DS(input_source), REMEMBERED, &device_settings.input_source, input_source_live, NULL, input_source_check, NULL},
    [REC_LG_SOUND_SYNC]  = {DS(lg_sound_sync), 0, &device_settings.lg_sound_sync, lg_live, lg_defaults, lg_check, lg_apply},
    [REC_AUX_STATES]     = {DS(aux), REMEMBERED, &device_settings.aux, NULL, NULL, aux_check, NULL},
    [REC_SAVE_TIMING]    = {DS(timing), 0, &device_settings.timing, NULL, timing_defaults, timing_check, NULL},
};
#undef DS
#undef REMEMBERED
_Static_assert((int)REC_COUNT <= 32 && (int)REC_COUNT < (int)REC_SOUND, "save masks are 32 bits");

// ---------------------------------------------------------------------------
// Reading
// ---------------------------------------------------------------------------

// The stored record of a layout this firmware knows, or NULL.
static const void *stored(uint8_t tag, uint16_t *len) {
    uint8_t version;
    const void *p = settings_log_find(tag, len, &version);
    return p && version == k_rows[tag].version ? p : NULL;
}

void settings_get(uint8_t tag, void *out) {
    const RecordRow *r = &k_rows[tag];
    uint16_t len;
    const void *p = stored(tag, &len);
    memset(out, 0, r->size);
    if (r->defaults) r->defaults(out);
    if (p) memcpy(out, p, len < r->size ? len : r->size);
    r->check(out);
}

const void *settings_view(uint8_t tag) {
    static const uint32_t zeros[sizeof(CsMacroConfig) / 4];
    _Static_assert(sizeof zeros >= sizeof(CsMacroConfig) && sizeof zeros >= sizeof(CsAutoConfig),
                   "covers the largest record read in place");
    uint16_t len;
    const void *p = stored(tag, &len);
    return p && len >= k_rows[tag].size ? p : zeros;   // settings_init() rewrote short ones
}

// ---------------------------------------------------------------------------
// Writing
// ---------------------------------------------------------------------------

#define PAGE_BUF  (flash_stage_bytes)
#define SCRATCH   (flash_stage_bytes + FLASH_LAYOUT_PAGE)

static bool     s_read_only;     // an upgrade failed: a save now would hide the old settings

void settings_record(LogRecord *r, uint8_t tag, const void *data) {
    *r = (LogRecord){tag, k_rows[tag].version, k_rows[tag].size, data};
}

static bool differs(uint8_t tag, const void *live) {
    uint16_t len;
    const void *p = stored(tag, &len);
    return !p || len < k_rows[tag].size || memcmp(p, live, k_rows[tag].size) != 0;
}

bool settings_writable(void) { return !s_read_only; }

// Extends a record packed at `buf` with the fields a newer firmware stored after it.
static void keep_newer_fields(LogRecord *r, uint8_t *buf, uint32_t room) {
    uint16_t len;
    const uint8_t *p = stored(r->tag, &len);
    if (!p || len <= r->len || len > room) return;
    memmove(buf, r->data, r->len);
    memcpy(buf + r->len, p + r->len, len - r->len);
    r->data = buf;
    r->len = len;
}

static const void *value_to_store(uint8_t tag, void *buf) {
    const RecordRow *r = &k_rows[tag];
    return r->ram ? r->ram : r->live(buf);
}

uint32_t settings_changed(uint32_t mask) {
    for (uint8_t tag = 1; tag < REC_COUNT; tag++)
        if ((mask & REC_BIT(tag)) && !differs(tag, value_to_store(tag, SCRATCH))) mask &= ~REC_BIT(tag);
    return mask;
}

uint8_t settings_save(uint32_t mask) {
    LogRecord list[REC_COUNT];
    unsigned n = 0;
    uint32_t used = 0;
    bool ok = settings_writable() && flash_stage_held();
    // Reading and checking flash between the write windows can take longer than the rings hold.
    output_rings_stall_begin();
    for (uint8_t tag = 1; ok && tag < REC_COUNT; tag++) {
        if (!(mask & REC_BIT(tag))) continue;
        const void *live = value_to_store(tag, SCRATCH + used);
        if (!differs(tag, live)) continue;
        settings_record(&list[n], tag, live);
        keep_newer_fields(&list[n], SCRATCH + used, SETTINGS_SCRATCH_BYTES - used);
        if (list[n].data == SCRATCH + used) used += (list[n].len + 3u) & ~3u;
        n++;
    }
    ok = ok && settings_log_write(list, n, PAGE_BUF);
    output_rings_stall_end();
    if (!ok) printf("settings: save failed\n");
    return ok ? PRESET_OK : PRESET_ERR_FLASH_WRITE;
}

uint32_t settings_of_kind(uint8_t kind) {
    uint32_t mask = 0;
    for (uint8_t tag = 1; tag < REC_COUNT; tag++)
        if (k_rows[tag].kind & kind) mask |= REC_BIT(tag);
    return mask;
}

// ---------------------------------------------------------------------------
// Configured copies
// ---------------------------------------------------------------------------

static uint32_t s_pack[1];   // the packed copies are at most a float

static const void *copied_live(uint8_t tag) {
    const RecordRow *r = &k_rows[tag];
    return r->ram && r->live ? r->live(s_pack) : NULL;
}

void settings_capture(uint8_t tag) {
    const void *live = copied_live(tag);
    if (live) memcpy(k_rows[tag].ram, live, k_rows[tag].size);
}

bool settings_temporary(uint8_t tag) {
    const void *live = copied_live(tag);
    return live && memcmp(k_rows[tag].ram, live, k_rows[tag].size) != 0;
}

void settings_reapply(uint8_t tag) {
    const RecordRow *r = &k_rows[tag];
    if (r->apply && r->ram) r->apply(r->ram);
}

void settings_reload(uint8_t tag) {
    const RecordRow *r = &k_rows[tag];
    if (r->ram) settings_get(tag, r->ram);
    if (r->ram || !r->apply) {
        settings_reapply(tag);
    } else {
        _Static_assert(sizeof(Ac3Config) <= sizeof s_pack, "rows applied without a copy fit here");
        settings_get(tag, s_pack);
        r->apply(s_pack);
    }
}

// ---------------------------------------------------------------------------
// Boot
// ---------------------------------------------------------------------------

// Stores again what every clash-prone record held before the commit `sequence`.
static void undo_from(uint32_t sequence) {
    LogRecord list[REC_COUNT];
    unsigned n = 0;
    uint32_t used = 0;
    for (uint8_t tag = 1; tag < REC_COUNT; tag++) {
        LogRecord *r = &list[n];
        uint16_t len;
        const void *now = settings_log_find(tag, &len, NULL);
        if (!(k_rows[tag].kind & REC_KIND_CLASHES) || !now) continue;
        if (!settings_log_before(tag, sequence, r) || r->data == now) continue;
        if (!r->data) {                              // first stored by that save
            uint8_t *rec = SCRATCH + used;
            memset(rec, 0, k_rows[tag].size);
            if (k_rows[tag].defaults) k_rows[tag].defaults(rec);
            k_rows[tag].check(rec);
            settings_record(r, tag, rec);
            used += (k_rows[tag].size + 3u) & ~3u;
        }
        n++;
    }
    (void)settings_log_write(list, n, PAGE_BUF);
}

bool settings_init(uint32_t undo_sequence) {
    settings_log_mount();
    const bool listed = settings_log_find(REC_PRESET_INDEX, NULL, NULL) != NULL;
    if (!settings_log_exists() && settings_import_present())
        s_read_only = !flash_stage_held() || !settings_import(PAGE_BUF, SCRATCH);
    if (undo_sequence && settings_log_exists() && flash_stage_held()) undo_from(undo_sequence);

    for (uint8_t tag = 1; tag < REC_COUNT; tag++) {
        const RecordRow *r = &k_rows[tag];
        if (r->ram) settings_get(tag, r->ram);
        // settings_view() hands out flash, so a short or damaged record is repaired there.
        uint16_t len;
        const uint8_t *p = stored(tag, &len);
        if (!p || !flash_stage_held()) continue;
        LogRecord rec;
        settings_get(tag, SCRATCH);
        settings_record(&rec, tag, SCRATCH);
        if (!differs(tag, SCRATCH)) continue;
        keep_newer_fields(&rec, SCRATCH, SETTINGS_SCRATCH_BYTES);
        (void)settings_log_write(&rec, 1, PAGE_BUF);
    }
    return listed;
}

// The old directory first: without a log it would be imported again.
void settings_erase(void) {
    flash_write_begin();
    flash_write_erase(OLD_DIR_OFFSET, FLASH_LAYOUT_SECTOR);
    flash_write_end();
    (void)settings_log_erase();
    (void)settings_save(REC_BIT(REC_PRESET_INDEX) | REC_BIT(REC_PRESET_NAMES));
}
