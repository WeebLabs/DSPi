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
#include "output_latency.h"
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
    void    *ram;                      // live copy in device_settings, else NULL
    const void *(*live)(void *buf);    // rows without `ram`: the live value, packed into buf if need be
    void   (*defaults)(void *rec);     // NULL: all zeros
    void   (*check)(void *rec);        // replaces every bad value
} RecordRow;

// ---------------------------------------------------------------------------
// Rows
// ---------------------------------------------------------------------------

static void index_defaults(void *rec) {
    *(PresetIndex *)rec = (PresetIndex){.startup_mode = PRESET_STARTUP_SPECIFIED,
                                        .output_config_mode = OUTPUT_CONFIG_MODE_WITH_PRESET,
                                        .master_volume_mode = MASTER_VOLUME_MODE_INDEPENDENT};
}
static void index_check(void *rec) {
    PresetIndex *p = rec;
    if (p->startup_mode > PRESET_STARTUP_LAST_ACTIVE) p->startup_mode = PRESET_STARTUP_SPECIFIED;
    if (p->default_slot >= PRESET_SLOTS) p->default_slot = 0;
    if (p->last_active_slot >= PRESET_SLOTS) p->last_active_slot = p->default_slot;
    if (p->previous_slot > PRESET_SLOTS) p->previous_slot = 0;
    p->slot_occupied &= (1u << PRESET_SLOTS) - 1u;
    if (p->output_config_mode > OUTPUT_CONFIG_MODE_WITH_PRESET) p->output_config_mode = OUTPUT_CONFIG_MODE_INDEPENDENT;
    if (p->master_volume_mode > MASTER_VOLUME_MODE_WITH_PRESET) p->master_volume_mode = MASTER_VOLUME_MODE_INDEPENDENT;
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

static const void *wiring_live(void *buf) { wiring_from_live(buf); return buf; }

static const void *volume_live(void *buf) { *(float *)buf = master_volume_db; return buf; }
static void volume_defaults(void *rec) { *(float *)rec = MASTER_VOL_DEFAULT_DB; }
static void volume_check(void *rec) {
    if (!isfinite(*(float *)rec)) volume_defaults(rec);
}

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
static const void *uart_live(void *buf) { (void)uart_ctrl_live_config(buf); return buf; }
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
static const void *i2c_live(void *buf) { (void)i2c_ctrl_live_config(buf); return buf; }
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

static const void *limiter_live(void *buf) {
    WireLimiterOutput *o = buf;
    for (int k = 0; k < NUM_OUTPUT_CHANNELS; k++)
        o[k] = (WireLimiterOutput){.enabled = limiter_config[k].enabled ? 1 : 0,
                                   .link_group = limiter_config[k].link_group,
                                   .threshold_db = limiter_config[k].threshold_db,
                                   .release_ms = limiter_config[k].release_ms};
    return buf;
}
static void limiter_defaults(void *rec) {
    WireLimiterOutput *o = rec;
    for (int k = 0; k < NUM_OUTPUT_CHANNELS; k++)
        o[k] = (WireLimiterOutput){.threshold_db = LIMITER_DEFAULT_THRESHOLD,
                                   .release_ms = LIMITER_DEFAULT_RELEASE};
}
static float in_range(float v, float lo, float hi, float dflt) {
    return v != v ? dflt : v < lo ? lo : v > hi ? hi : v;
}
static void limiter_check(void *rec) {
    WireLimiterOutput *o = rec;
    for (int k = 0; k < NUM_OUTPUT_CHANNELS; k++) {
        o[k].enabled = o[k].enabled != 0;
        if (o[k].link_group > LIMITER_LINK_GROUP_MAX) o[k].link_group = 0;
        o[k].threshold_db = in_range(o[k].threshold_db, LIMITER_THRESHOLD_MIN, LIMITER_THRESHOLD_MAX,
                                     LIMITER_DEFAULT_THRESHOLD);
        o[k].release_ms = in_range(o[k].release_ms, LIMITER_RELEASE_MIN, LIMITER_RELEASE_MAX,
                                   LIMITER_DEFAULT_RELEASE);
    }
}

static const void *ac3_live(void *buf) { (void)buf; return &ac3_config; }
static void ac3_defaults(void *rec) { ac3_config_defaults(rec); }
static void ac3_check(void *rec) { (void)ac3_config_sanitize(rec); }

static const void *latency_live(void *buf) { *(uint8_t *)buf = output_latency_requested(); return buf; }
static void latency_defaults(void *rec) { *(uint8_t *)rec = OUTPUT_LATENCY_DEFAULT; }
static void latency_check(void *rec) {
    if (!output_latency_find(*(uint8_t *)rec)) latency_defaults(rec);
}

static const void *led_live(void *buf) { *(uint8_t *)buf = status_led_mode(); return buf; }
static void led_check(void *rec) {
    if (*(uint8_t *)rec > STATUS_LED_OFF) *(uint8_t *)rec = STATUS_LED_BLINK;
}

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

static const void *cs_auto_live(void *buf) { (void)buf; return cs_auto_config(); }
static void cs_auto_check(void *rec) { ((CsAutoConfig *)rec)->version = CS_AUTO_CONFIG_VERSION; }

static const RecordRow k_rows[REC_COUNT] = {
    [REC_PRESET_INDEX]   = {sizeof(PresetIndex), 1, &device_settings.index, NULL, index_defaults, index_check},
    [REC_PRESET_NAMES]   = {sizeof device_settings.preset_names, 1, device_settings.preset_names, NULL, preset_names_defaults, preset_names_check},
    [REC_INPUT_NAMES]    = {sizeof device_settings.input_names, 1, device_settings.input_names, NULL, NULL, input_names_check},
    [REC_BOARD_NAME]     = {sizeof device_settings.board_name, 1, device_settings.board_name, NULL, NULL, board_name_check},
    [REC_WIRING]         = {sizeof(WiringRecord), 1, NULL, wiring_live, wiring_defaults, wiring_check},
    [REC_MASTER_VOLUME]  = {sizeof(float), 1, NULL, volume_live, volume_defaults, volume_check},
    [REC_DAC_MUTE]       = {sizeof(DacHwMuteConfig), 1, &device_settings.dac_mute, NULL, dac_mute_defaults, dac_mute_check},
    [REC_UART]           = {sizeof(UartCtrlConfig), 1, NULL, uart_live, uart_defaults, uart_check},
    [REC_I2C]            = {sizeof(I2cCtrlConfig), 1, NULL, i2c_live, i2c_defaults, i2c_check},
    [REC_LIMITER]        = {NUM_OUTPUT_CHANNELS * sizeof(WireLimiterOutput), 1, NULL, limiter_live, limiter_defaults, limiter_check},
    [REC_AC3]            = {sizeof(Ac3Config), 1, NULL, ac3_live, ac3_defaults, ac3_check},
    [REC_OUTPUT_LATENCY] = {1, 1, NULL, latency_live, latency_defaults, latency_check},
    [REC_STATUS_LED]     = {1, 1, NULL, led_live, NULL, led_check},
    [REC_CS_BINDINGS]    = {sizeof(CsFlashConfig), 1, NULL, cs_bindings_live, NULL, cs_bindings_check},
    [REC_CS_NAMES]       = {CS_MAX_BINDINGS * CS_NAME_LEN, 1, NULL, cs_names_live, NULL, cs_names_check},
    [REC_CS_IR]          = {sizeof(CsIrConfig), 1, NULL, cs_ir_live, NULL, cs_ir_check},
    [REC_CS_MACROS]      = {sizeof(CsMacroConfig), 1, NULL, cs_macros_live, NULL, cs_macros_check},
    [REC_CS_DISPLAY]     = {sizeof(CsDisplayFlash), 1, NULL, cs_display_rec_live, NULL, cs_display_check},
    [REC_CS_AUTO]        = {sizeof(CsAutoConfig), 1, NULL, cs_auto_live, NULL, cs_auto_check},
};
_Static_assert(REC_COUNT <= 32, "save masks are 32 bits");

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

static uint32_t s_unsaved;       // records the next save includes
static uint32_t s_ram_rows;      // records whose live copy is in device_settings
static bool     s_due;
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

uint8_t settings_save(uint32_t mask) {
    s_unsaved |= mask;
    s_due = false;
    LogRecord list[REC_COUNT];
    unsigned n = 0;
    uint32_t used = 0;
    bool ok = settings_writable() && flash_stage_held();
    // Reading and checking flash between the write windows can take longer than the rings hold.
    output_rings_stall_begin();
    for (uint8_t tag = 1; ok && tag < REC_COUNT; tag++) {
        const RecordRow *r = &k_rows[tag];
        if (!(s_unsaved & REC_BIT(tag))) continue;
        const void *live = r->ram ? r->ram : r->live(SCRATCH + used);
        if (!differs(tag, live)) continue;
        settings_record(&list[n], tag, live);
        keep_newer_fields(&list[n], SCRATCH + used, SETTINGS_SCRATCH_BYTES - used);
        if (list[n].data == SCRATCH + used) used += (list[n].len + 3u) & ~3u;
        n++;
    }
    ok = ok && settings_log_write(list, n, PAGE_BUF);
    s_unsaved &= ok ? 0 : s_ram_rows;
    if (ok && n) (void)settings_log_service(PAGE_BUF);
    output_rings_stall_end();
    if (!ok) printf("settings: save failed\n");
    return ok ? PRESET_OK : PRESET_ERR_FLASH_WRITE;
}

void settings_defer(uint32_t mask) {
    s_unsaved |= mask & s_ram_rows;
    s_due = false;
    for (uint8_t tag = 1; tag < REC_COUNT; tag++)
        if ((s_unsaved & REC_BIT(tag)) && differs(tag, k_rows[tag].ram)) s_due = true;
}

bool settings_pending(void) { return s_due; }

void settings_save_or_defer(uint32_t mask) {
    if (transient_region_flash_holds()) (void)settings_save(mask);
    else settings_defer(mask);
}

void settings_init(void) {
    settings_log_mount();
    if (!settings_log_exists() && settings_import_present())
        s_read_only = !flash_stage_held() || !settings_import(PAGE_BUF, SCRATCH);

    for (uint8_t tag = 1; tag < REC_COUNT; tag++) {
        const RecordRow *r = &k_rows[tag];
        if (r->ram) {
            s_ram_rows |= REC_BIT(tag);
            settings_get(tag, r->ram);
        }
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
}
