/*
 * settings_records_test.c: every record's defaults, check and round trip, the save rules, and
 * the upgrade from each old directory version, with power cuts.
 */
#include "sim_flash.h"
#include "sim_device.h"
#include "settings_records.c"
#include "settings_import.c"
#include "old_directory.h"

const CsNounDesc *control_surfaces_noun_desc(uint8_t n) { (void)n; return NULL; }
const char *cs_display_noun_label(uint8_t n) { (void)n; return ""; }

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint32_t g_seed = 1;
static uint32_t rnd(void) { g_seed ^= g_seed << 13; g_seed ^= g_seed >> 17; g_seed ^= g_seed << 5; return g_seed; }

#define MAX_REC 1060
static void boot(void) {
    sim_reboot();
    s_read_only = false;
    memset(&device_settings, 0xEE, sizeof device_settings);
    settings_init(0);
}
static void new_device(void) {
    memset(g_flash, 0xFF, sizeof g_flash);
    g_stage_held = true;
    boot();
}

// Where a save takes the value from. The wiring is packed from globals: set_live().
static void *live_ptr(uint8_t tag) {
    switch (tag) {
    case REC_AC3: return &ac3_config;
    case REC_STATUS_LED: return &g_led;
    case REC_CS_BINDINGS: return &g_cs;
    case REC_CS_NAMES: return g_cs_names;
    case REC_CS_IR: return &g_cs_ir;
    case REC_CS_MACROS: return &g_cs_macros;
    case REC_CS_DISPLAY: return &g_cs_display;
    case REC_CS_AUTO: return &g_cs_auto;
    default: return k_rows[tag].ram;
    }
}
static void set_wiring(const WiringRecord *w) {
    memcpy(output_pins, w->output_pins, NUM_PIN_OUTPUTS);
    memcpy(output_pins_r, w->output_pins_r, NUM_PIN_OUTPUTS);
    memcpy(output_setup.types, w->output_types, NUM_SPDIF_INSTANCES);
    output_setup.count = w->output_block & OUTPUT_BLOCK_COUNT;
    output_setup.on = !(w->output_block & OUTPUT_BLOCK_OFF);
    memcpy(output_pwm_levels, w->output_pwm_levels, NUM_SPDIF_INSTANCES);
    i2s_bck_pin = w->i2s_bck_pin;
    i2s_mck_pin = w->i2s_mck_pin;
    i2s_mck_enabled = w->i2s_mck_enabled;
    i2s_mck_multiplier = w->i2s_mck_multiplier ? 256 : 128;
    spdif_rx_pin = w->spdif_rx_pin;
    for (uint8_t i = 0; i < SPDIF_RX_NUM_INPUTS - 1; i++) spdif_rx_pin_ext[i] = wiring_spdif_ext_pin_get(w, i);
    spdif_rx_enabled = (w->input_blocks >> 2) & 1;
    spdif_rx_count = (uint8_t)((w->input_blocks & 3) + 1);
    i2s_input_enabled = (w->input_blocks >> 3) & 1;
    i2s_rx_pin[0] = w->i2s_rx_pin;
    for (int p = 1; p < I2S_RX_MAX_PAIRS; p++) i2s_rx_pin[p] = w->i2s_rx_pin_ext[p - 1];
    i2s_input_rate = i2s_rate_decode((uint8_t)(w->i2s_input_rate_p1 - 1));
    i2s_input_channels = w->i2s_input_channels;
    g_adat_tx_on = w->adat_enabled;
    g_adat_tx_pin = w->adat_pin;
    i2s_clock_mode = w->i2s_clock_mode;
    i2s_clock_pin_mode = w->i2s_clock_pin_mode;
    i2s_bck_pin_slave = w->i2s_bck_pin_slave;
    adat_input_pin = w->adat_input_pin;
    adat_input_enabled = w->adat_input_enabled;
    adat_clock_mode = w->adat_input_clock_mode;
}
static void set_live(uint8_t tag, const void *rec) {
    if (tag == REC_WIRING) set_wiring(rec);
    else memcpy(live_ptr(tag), rec, k_rows[tag].size);
}

// A value the row's own check accepts, different for every `mark`.
static void sample(uint8_t tag, uint8_t mark, void *rec) {
    const RecordRow *r = &k_rows[tag];
    uint8_t *b = rec;
    memset(rec, 0, r->size);
    if (r->defaults) r->defaults(rec);
    switch (tag) {
    case REC_PRESET_INDEX: *(PresetIndex *)rec = (PresetIndex){
        .last_active_slot = mark % 10, .previous_slot = (mark + 1) % 10, .slot_occupied = 1u << (mark % 10),
        .area = {0, 1, 2, 3, 4, 5, 6, 7, 8, 10}, .old_recall = {mark & 15}, .undo_kind = PRESET_UNDO_DELETE,
        .undo_slot = 3, .undo_area = 9, .undo_name = {(char)('A' + mark % 20)}};
        break;
    case REC_STARTUP: *(StartupConfig *)rec = (StartupConfig){1, mark % 10, STARTUP_VOLUME_FIXED, -(float)mark}; break;
    case REC_SAVE_TIMING: *(SaveTiming *)rec = (SaveTiming){SAVE_WHEN_SILENT, (uint8_t)(1 + mark % 60)}; break;
    case REC_USER_VOLUME: *(int16_t *)rec = (int16_t)(-16 * mark); break;
    case REC_INPUT_SOURCE: *b = mark % 3; break;
    case REC_LG_SOUND_SYNC: *b = mark & 1; break;
    case REC_AUX_STATES: ((AuxStates *)rec)->on = mark; ((AuxStates *)rec)->level[CS_MAX_BINDINGS - 1] = mark; break;
    case REC_WIRING: {
        // Every byte distinct where the field allows it, so a field that is not packed shows.
        WiringRecord *w = rec;
        for (int i = 0; i < NUM_PIN_OUTPUTS; i++) {
            w->output_pins[i] = (uint8_t)(30 + mark % 8 + i);
            w->output_pins_r[i] = (uint8_t)(50 + mark % 8 + i);
            w->output_types[i] = (uint8_t)((mark + i) % OUTPUT_TYPE_COUNT);
            w->output_pwm_levels[i] = (uint8_t)((mark + i) % (OUTPUT_PWM_LEVEL_HIGH + 1));
        }
        w->i2s_bck_pin = 60; w->i2s_mck_pin = 61; w->i2s_mck_enabled = 1; w->i2s_mck_multiplier = 1;
        w->spdif_rx_pin = 62; w->i2s_rx_pin = 63; w->i2s_input_rate_p1 = (uint8_t)(i2s_rate_encode(96000) + 1);
        w->i2s_input_channels = 4;
        for (int p = 1; p < I2S_RX_MAX_PAIRS; p++) w->i2s_rx_pin_ext[p - 1] = (uint8_t)(64 + p);
        if (PICO_RP2350) { w->adat_enabled = 1; w->adat_pin = 68; }
        w->input_blocks = input_blocks_encode(1, SPDIF_RX_NUM_INPUTS, 1);
        for (uint8_t i = 0; i < SPDIF_RX_NUM_INPUTS - 1; i++) *wiring_spdif_ext_pin(w, i) = (uint8_t)(70 + i);
        w->i2s_clock_mode = 1; w->i2s_clock_pin_mode = 1; w->i2s_bck_pin_slave = 73;
        w->adat_input_pin = 74; w->adat_input_enabled = 1; w->adat_input_clock_mode = 1;
        w->output_block = output_block_encode(!PICO_RP2350 || mark % 2, (uint8_t)(1 + mark % NUM_SPDIF_INSTANCES));
        break;
    }
    case REC_MASTER_VOLUME: *(float *)rec = -(float)mark / 2; break;
    case REC_DAC_MUTE: ((DacHwMuteConfig *)rec)->pin = mark; break;
    case REC_UART: ((UartCtrlConfig *)rec)->baud = UART_CTRL_BAUD_MIN + mark; break;
    case REC_I2C: ((I2cCtrlConfig *)rec)->address = (uint8_t)(I2C_CTRL_ADDRESS_MIN + mark % 64); break;
    case REC_LIMITER:
        for (int k = 0; k < NUM_OUTPUT_CHANNELS; k++)
            ((LimiterOutputConfig *)rec)[k] = (LimiterOutputConfig){.enabled = 1, .link_group = k < 2,   // a group shares its settings
                .threshold_db = -(float)(1 + (mark + k / 2) % 10), .release_ms = 100.0f + mark};
        break;
    case REC_AC3: ((Ac3Config *)rec)->drc_mode = mark % 3; ((Ac3Config *)rec)->dialnorm_mode = mark & 1; break;
    case REC_OUTPUT_LATENCY: *b = (uint8_t)(1 + mark % 7); break;
    case REC_STATUS_LED: *b = mark % (STATUS_LED_OFF + 1); break;
    case REC_PRESET_NAMES: case REC_INPUT_NAMES: case REC_BOARD_NAME: case REC_CS_NAMES:
        for (unsigned i = 0; i < r->size; i += 32) snprintf((char *)b + i, 32, "Name %u of %u", i / 32, mark);
        break;
    default:   // Control Surfaces: the last field of the first and last entry
        b[0] = 0;
        r->check(rec);
        if (tag == REC_CS_BINDINGS) ((CsFlashConfig *)rec)->bindings[CS_MAX_BINDINGS - 1] = (CsBinding){.type = CS_TYPE_BUTTON, .gpio = {mark, 0xFF}};
        if (tag == REC_CS_IR) ((CsIrConfig *)rec)->cmds[CS_MAX_IR_COMMANDS - 1] = (IrCommand){.protocol = 1, .code = mark};
        if (tag == REC_CS_MACROS) ((CsMacroConfig *)rec)->macros[CS_MAX_MACROS - 1].steps[7].value = mark;
        if (tag == REC_CS_DISPLAY) ((CsDisplayFlash *)rec)->pages[CS_MAX_DISPLAY_PAGES - 1].label[3] = (char)(mark | 1);
        if (tag == REC_CS_AUTO) ((CsAutoConfig *)rec)->triggers[7].hold_off = mark;
    }
}

#define ALL_RECORDS (((1u << REC_COUNT) - 1u) & ~1u)
static void set_all(uint8_t mark) {
    static uint32_t rec[MAX_REC / 4];
    for (uint8_t t = 1; t < REC_COUNT; t++) { sample(t, mark, rec); set_live(t, rec); }
}
// Whether every stored record holds sample `mark`.
static bool all_are(uint8_t mark) {
    static uint32_t want[MAX_REC / 4], got[MAX_REC / 4];
    for (uint8_t t = 1; t < REC_COUNT; t++) {
        sample(t, mark, want);
        settings_get(t, got);
        if (memcmp(want, got, k_rows[t].size) != 0) return false;
    }
    return true;
}

static void test_rows(void) {
    static uint32_t a[MAX_REC / 4], b[MAX_REC / 4];
    new_device();
    for (uint8_t t = 1; t < REC_COUNT; t++) {
        const RecordRow *r = &k_rows[t];
        CHECK(r->size && r->size <= MAX_REC && r->version && r->check && (r->ram || r->live), "record %u: a whole row", t);
        CHECK(sizeof(WiringRecord) == 44 && r->size + 8u <= SETTINGS_SCRATCH_BYTES, "record %u: fits the scratch", t);
        settings_get(t, a);
        memcpy(b, a, sizeof b);
        r->check(b);
        CHECK(!memcmp(a, b, r->size), "record %u: the defaults pass the check", t);
        for (int i = 0; i < 300; i++) {
            for (unsigned k = 0; k < MAX_REC / 4; k++) a[k] = (i & 1) ? rnd() : rnd() & 0x03030303u;
            r->check(a);
            memcpy(b, a, sizeof b);
            r->check(b);
            CHECK(!memcmp(a, b, r->size), "record %u: one check settles any contents", t);
        }
        sample(t, 7, a);
        memcpy(b, a, sizeof b);
        r->check(b);
        CHECK(!memcmp(a, b, r->size), "record %u: the test value is a good one", t);

        // Stored, read back after a restart, and free when nothing changed.
        set_live(t, a);
        CHECK(settings_save(REC_BIT(t)) == PRESET_OK, "record %u saves", t);
        boot();
        settings_get(t, b);
        CHECK(!memcmp(a, b, r->size), "record %u survives a restart", t);
        if (!r->defaults) CHECK(!memcmp(settings_view(t), a, r->size), "record %u reads in place", t);
        if (r->ram) CHECK(!memcmp(r->ram, a, r->size), "record %u loads into RAM", t);
        long ops = g_ops;
        CHECK(settings_save(REC_BIT(t)) == PRESET_OK && g_ops == ops, "record %u: an unchanged save writes nothing", t);
    }
}

// The store knows every page flag, or pages saved with one would come back empty.
static void test_display_page_flags(void) {
    static CsDisplayFlash d;
    for (unsigned f = 0; f < 256; f++) {
        memset(&d, 0, sizeof d);
        d.pages[0] = (CsDisplayPage){.noun = CS_NOUN_MASTER_VOLUME, .flags = (uint8_t)f, .label = "Kept"};
        k_rows[REC_CS_DISPLAY].check(&d);
        const bool known = !(f & ~(unsigned)(CS_DPAGE_ACTIVE | CS_DPAGE_LARGE | CS_DPAGE_BAR | CS_DPAGE_OVERVIEW | CS_DPAGE_METERS));
        CHECK(known ? d.pages[0].flags == f && d.pages[0].label[0] == 'K' : !d.pages[0].flags && !d.pages[0].label[0],
              "page flags 0x%02x: %s", f, known ? "kept" : "the page is emptied");
    }
}

static void test_new_device(void) {
    memset(g_flash, 0xFF, sizeof g_flash);
    long ops = g_ops;
    boot();
    CHECK(g_ops == ops, "a new device writes nothing at boot");
    CHECK(!settings_log_exists(), "and has nothing stored");
    CHECK(!strcmp(device_settings.preset_names[0], "Default") && !device_settings.preset_names[1][0] &&
          device_settings.startup.preset_mode == PRESET_STARTUP_LAST_ACTIVE &&
          device_settings.startup.volume_mode == STARTUP_VOLUME_LAST && device_settings.timing.seconds == 3 &&
          !device_settings.dac_mute.enabled && device_settings.dac_mute.pin == DAC_HW_MUTE_DEFAULT_PIN,
          "factory settings");
    static const uint8_t zeros[MAX_REC];
    CHECK(!memcmp(settings_view(REC_CS_MACROS), zeros, sizeof zeros), "an unset table reads as zeros");
}

// Power fails at every step of a save of everything: all old or all new.
static void test_save_power_cuts(void) {
    static uint8_t before[sizeof g_flash];
    new_device();
    set_all(1);
    CHECK(settings_save(ALL_RECORDS) == PRESET_OK, "the first save");
    boot();
    CHECK(all_are(1), "everything is stored");
    memcpy(before, g_flash, sizeof before);
    int old_state = 0, new_state = 0;
    static const uint32_t partial[] = {0, 1, 100, 255, 256};
    for (long cut = 0; cut < 200; cut++) {
        bool finished = false;
        for (unsigned k = 0; k < 5; k++) {
            memcpy(g_flash, before, sizeof before);
            boot();
            set_all(2);
            g_cut = cut, g_cut_bytes = partial[k];
            if (!setjmp(g_power)) { (void)settings_save(ALL_RECORDS); finished = true; }
            boot();
            bool o = all_are(1), n = all_are(2);
            CHECK(o != n, "cut at step %ld, %u bytes in: one whole state", cut, partial[k]);
            CHECK(!finished || n, "a finished save is stored");
            old_state += o, new_state += n;
        }
        if (finished) break;
    }
    CHECK(old_state && new_state, "both outcomes were seen");
}

static void test_refusals(void) {
    new_device();
    set_all(1);
    (void)settings_save(ALL_RECORDS);
    CHECK(settings_changed(ALL_RECORDS) == 0, "nothing differs right after a save");
    device_settings.dac_mute.pin = 10;
    g_led ^= 1;
    CHECK(settings_changed(ALL_RECORDS) == (REC_BIT(REC_DAC_MUTE) | REC_BIT(REC_STATUS_LED)), "only what changed does");
    g_bad_programs = 1000;
    CHECK(settings_save(REC_BIT(REC_DAC_MUTE)) == PRESET_ERR_FLASH_WRITE, "a failed write says so");
    g_bad_programs = 0;
    CHECK(settings_save(REC_BIT(REC_DAC_MUTE)) == PRESET_OK, "the next save works");
    boot();
    CHECK(device_settings.dac_mute.pin == 10, "and stores the value");
    g_stage_held = false;
    device_settings.dac_mute.pin = 11;
    long ops = g_ops;
    CHECK(settings_save(REC_BIT(REC_DAC_MUTE)) != PRESET_OK && g_ops == ops, "no stage, no write");
    g_stage_held = true;
}

// Every row with a configured copy: the live value can leave it and come back.
static void test_copies(void) {
    static uint32_t rec[MAX_REC / 4];
    int copies = 0;
    new_device();
    for (uint8_t t = 1; t < REC_COUNT; t++) {
        const RecordRow *r = &k_rows[t];
        CHECK(settings_temporary(t) == false || (r->ram && r->live), "record %u: only copies can be temporary", t);
        if (!r->ram || !r->live) continue;
        copies++;
        settings_capture(t);
        CHECK(!settings_temporary(t), "record %u: captured", t);
        sample(t, 5, rec);
        memcpy(r->ram, rec, r->size);
        CHECK(settings_temporary(t), "record %u: the live value differs", t);
        if (r->apply) {
            settings_reapply(t);
            CHECK(!settings_temporary(t) && !memcmp(r->ram, rec, r->size), "record %u: live again", t);
        } else {
            settings_capture(t);
            CHECK(!settings_temporary(t) && memcmp(r->ram, rec, r->size), "record %u: the copy followed", t);
        }
    }
    CHECK(copies == 6, "%d rows with a copy", copies);

    // A discarded hold goes back to flash, wherever the row keeps its value.
    set_all(3);
    (void)settings_save(ALL_RECORDS);
    device_settings.timing.seconds = 50;
    ac3_config.drc_mode = 2;
    g_led = 2;
    device_settings.limiter[0].release_ms = 500;
    memcpy(limiter_config, device_settings.limiter, sizeof limiter_config);
    settings_reload(REC_SAVE_TIMING), settings_reload(REC_AC3), settings_reload(REC_STATUS_LED), settings_reload(REC_LIMITER);
    CHECK(settings_changed(ALL_RECORDS) == 0 && limiter_config[0].release_ms == 103.0f, "stored values are back");
}

// A save that crashed the device is taken back, and only what can cause a crash.
static void test_undo(void) {
    new_device();
    set_all(1);
    (void)settings_save(ALL_RECORDS);
    device_settings.uart.enabled = 1;
    strcpy(device_settings.board_name, "Kept");
    uint32_t first = settings_log_sequence() + 1;
    (void)settings_save(REC_BIT(REC_UART) | REC_BIT(REC_BOARD_NAME));
    device_settings.i2c.enabled = 1;
    (void)settings_save(REC_BIT(REC_I2C));
    device_settings.master_volume_db = -33;
    (void)settings_save(REC_BIT(REC_MASTER_VOLUME));
    sim_reboot();
    settings_init(first);
    CHECK(!device_settings.uart.enabled && !device_settings.i2c.enabled, "interfaces are off again");
    CHECK(!strcmp(device_settings.board_name, "Kept") && device_settings.master_volume_db == -33, "the rest stays");
    boot();
    CHECK(!device_settings.uart.enabled && !strcmp(device_settings.board_name, "Kept"), "for good");

    // First stored by the bad save: back to the defaults.
    new_device();
    device_settings.uart.enabled = 1;
    (void)settings_save(REC_BIT(REC_UART));
    first = settings_log_sequence();
    sim_reboot();
    settings_init(first);
    CHECK(!device_settings.uart.enabled, "a first save is undone to the defaults");
}

// The switch and count: what a record may hold, and what comes back live.
static void test_output_block(void) {
    WiringRecord w;
    for (unsigned b = 0; b < 256; b++) {
        wiring_defaults(&w);
        w.output_block = (uint8_t)b;
        wiring_check(&w);
        const unsigned count = b & 7, valid = count >= 1 && count <= NUM_SPDIF_INSTANCES ? count : NUM_SPDIF_INSTANCES;
        CHECK(w.output_block == (valid | (PICO_RP2350 ? b & 0x80 : 0)), "output block 0x%02x", b);
    }
    for (uint8_t on = PICO_RP2350 ? 0 : 1; on <= 1; on++)
        for (uint8_t count = 1; count <= NUM_SPDIF_INSTANCES; count++) {
            new_device();
            output_setup.on = on, output_setup.count = count, output_setup.types[1] = OUTPUT_TYPE_PWM;
            CHECK(settings_save(REC_BIT(REC_WIRING)) == PRESET_OK, "store %u %u", on, count);
            output_setup = (OutputSetup){.count = NUM_SPDIF_INSTANCES, .on = 1};
            boot();
            settings_get(REC_WIRING, &w);
            wiring_use_device(&w, NULL, INPUT_SOURCE_USB, PIN_VALIDATE_BOOT);
            CHECK(output_setup.on == on && output_setup.count == count && output_setup.types[1] == OUTPUT_TYPE_PWM,
                  "%u of the slots, switch %u, after a restart", count, on);
        }
}

// Records longer, shorter, newer or damaged compared to what this firmware writes.
static void test_other_lengths(void) {
    static uint32_t page[FLASH_LAYOUT_PAGE / 4], rec[MAX_REC / 4 + 4], got[MAX_REC / 4];
    new_device();
    // A shorter wiring record: the missing PWM fields take their defaults.
    sample(REC_WIRING, 5, rec);
    LogRecord r = {REC_WIRING, 1, 35, rec};
    CHECK(settings_log_write(&r, 1, (uint8_t *)page), "a short record");
    boot();
    WiringRecord w, d;
    settings_get(REC_WIRING, &w);
    wiring_defaults(&d);
    CHECK(!memcmp(&w, rec, 35) && !memcmp(w.output_pins_r, d.output_pins_r, 8), "fields it lacks are defaults");
    uint16_t len;
    uint8_t ver;
    CHECK(settings_log_find(REC_WIRING, &len, &ver) && len == sizeof(WiringRecord), "and it is completed in flash");

    // One from before the switch and count, which end the record: every slot, switched on.
    sample(REC_WIRING, 4, rec);
    r = (LogRecord){REC_WIRING, 1, 43, rec};
    CHECK(settings_log_write(&r, 1, (uint8_t *)page), "a 43-byte record");
    boot();
    settings_get(REC_WIRING, &w);
    CHECK(!memcmp(&w, rec, 43) && w.output_block == NUM_SPDIF_INSTANCES, "all slots, switched on");

    // A longer one from newer firmware: its tail survives a save here.
    sample(REC_BOARD_NAME, 1, rec);
    memcpy((uint8_t *)rec + 32, "tail", 4);
    r = (LogRecord){REC_BOARD_NAME, 1, 36, rec};
    CHECK(settings_log_write(&r, 1, (uint8_t *)page), "a long record");
    boot();
    CHECK(!strcmp(device_settings.board_name, "Name 0 of 1"), "its known part reads");
    strcpy(device_settings.board_name, "Kitchen");
    CHECK(settings_save(REC_BIT(REC_BOARD_NAME)) == PRESET_OK, "and saves");
    const char *p = settings_log_find(REC_BOARD_NAME, &len, &ver);
    CHECK(p && len == 36 && !strcmp(p, "Kitchen") && !memcmp(p + 32, "tail", 4), "with the unknown tail kept");

    // Another layout is not read as this one.
    sample(REC_STATUS_LED, 1, rec);
    r = (LogRecord){REC_STATUS_LED, 2, 1, rec};
    CHECK(settings_log_write(&r, 1, (uint8_t *)page), "a record of another layout");
    boot();
    settings_get(REC_STATUS_LED, got);
    CHECK(*(uint8_t *)got == STATUS_LED_BLINK, "reads as the default");

    // Bad contents behind a good checksum are repaired in flash, where tables are read in place.
    memset(rec, 0xFF, sizeof rec);
    r = (LogRecord){REC_CS_MACROS, 1, sizeof(CsMacroConfig), rec};
    CHECK(settings_log_write(&r, 1, (uint8_t *)page), "bad contents");
    boot();
    const CsMacroConfig *m = settings_view(REC_CS_MACROS);
    CHECK(m->macros[3].step_count == CS_MAX_MACRO_STEPS && !m->macros[3].name[CS_NAME_LEN - 1], "are repaired");

    // The repair of a longer record keeps its tail as well.
    memset(rec, 0xFF, sizeof rec);
    r = (LogRecord){REC_CS_MACROS, 1, sizeof(CsMacroConfig) + 8, rec};
    CHECK(settings_log_write(&r, 1, (uint8_t *)page), "bad contents with a tail");
    boot();
    p = settings_log_find(REC_CS_MACROS, &len, &ver);
    CHECK(((const CsMacroConfig *)p)->macros[3].step_count == CS_MAX_MACRO_STEPS &&
          len == sizeof(CsMacroConfig) + 8 && !memcmp(p + sizeof(CsMacroConfig), rec, 8), "repaired, tail kept");
}

// ---- Upgrade --------------------------------------------------------------------------------------

// `with_preset`: wiring, limiter, decoding and volume came from the startup preset.
static void old_device(OldDirectory *d, uint8_t version, bool with_preset) {
    g_old_slot_ok = true;
    g_old_slot = (WireBulkParams){.lg_sound_sync.enabled = 1, .master_volume.master_volume_db = -7,
                                  .user_volume.user_volume_db = -9, .input.source = INPUT_SOURCE_SPDIF, .ac3 = {.enabled = 1, .drc_mode = 1, .dialnorm_mode = 1}};
    wiring_defaults(&g_old_slot.wiring.record);
    g_old_slot.wiring.record.i2s_bck_pin = 19;
    limiter_config_defaults(g_old_slot.limiter.outputs);
    g_old_slot.limiter.outputs[2].enabled = 1;
    memset(d, 0, sizeof *d);
    d->index = (DirIndex){1, 3, 4, with_preset, 0x155, with_preset, 24};
    d->volume = -12.5f;
    strcpy(d->names[2], "Two");
    d->dac = (DacHwMuteConfig){.enabled = 1, .active_low = 1, .pin = 7, .hold_ms = DAC_HW_MUTE_HOLD_MS_MIN};
    wiring_defaults(&d->wiring);
    d->wiring.i2s_bck_pin = 21;
    d->wiring.output_types[1] = OUTPUT_TYPE_I2S;
    d->wiring.input_blocks = version < 26 ? 0x02 : input_blocks_encode(1, 3, 0);   // inputs 1..3 on
    d->uart = (UartCtrlConfig){.enabled = 1, .tx_pin = 4, .rx_pin = 5, .baud = UART_CTRL_BAUD_MIN};
    d->i2c = (I2cCtrlConfig){.sda_pin = 2, .scl_pin = 3, .address = I2C_CTRL_ADDRESS_MIN + 1};
    strcpy(d->cs_names[4], "Knob");
    d->limiter.version = 1;
    d->limiter.out[1] = (LimiterOutputConfig){.enabled = 1, .threshold_db = -3, .release_ms = 200};
    d->latency = (DirSmall){1, {5, 0, 0}};
    d->ac3 = (DirSmall){1, {1, 2, 0}};
    strcpy(d->input_names[1], "TV");
    strcpy(d->board_name, "Lounge");
    d->pwm.version = 1;
    for (int i = 0; i < 4; i++) d->pwm.pins_r[i] = (uint8_t)(40 + i);
    d->led[0] = 1;
    d->previous[0] = 6;
    d->cs_macros_v30.macros[2].step_count = 3;
    d->cs_config_v30.bindings[5] = (CsBinding){.type = CS_TYPE_AUX_PWM, .gpio = {15, 0xFF}, .value = 0x1234,
                                               .extras = CS_AUX_X_BOOT_SAVED | CS_AUX_X_BOOT_ON};
    d->cs_config_v30.bindings[6] = (CsBinding){.type = CS_TYPE_AUX_OUT, .gpio = {14, 0xFF}, .value = 0x99,
                                               .extras = CS_AUX_X_BOOT_ON};
    d->autos.triggers[7].hold_off = 11;
}

static void check_upgraded(uint8_t v, bool p) {
    const DeviceSettings *s = &device_settings;
    CHECK(settings_log_exists() && s->startup.preset_mode == 1 && s->startup.preset_slot == 3 &&
          s->index.last_active_slot == 4 && s->index.slot_occupied == 0x155 &&
          s->index.previous_slot == (v == 31 ? 6 : 0) && !strcmp(s->preset_names[2], "Two"), "V%u: presets", v);
    float db = p ? -7.0f : v >= 2 ? -12.5f : MASTER_VOL_DEFAULT_DB;
    CHECK(s->master_volume_db == db && s->startup.volume_db == db &&
          s->startup.volume_mode == (p ? STARTUP_VOLUME_LAST : STARTUP_VOLUME_FIXED), "V%u: volume", v);
    CHECK((g_old_slot_asked & (1u << 4)) && s->lg_sound_sync == 1 && s->user_volume == -256 * 9 &&
          s->input_source == INPUT_SOURCE_SPDIF, "V%u: from the startup preset", v);
    CHECK(device_settings.dac_mute.enabled == (v >= 3), "V%u: DAC mute", v);
    CHECK(s->uart.enabled == (v >= 6) && (s->i2c.address == I2C_CTRL_ADDRESS_MIN + 1) == (v >= 6), "V%u: control interfaces", v);
    uint8_t led;
    Ac3Config ac3;
    WiringRecord w;
    settings_get(REC_STATUS_LED, &led);
    settings_get(REC_AC3, &ac3);
    settings_get(REC_WIRING, &w);
    CHECK(s->output_latency == (v >= 23 ? 5 : OUTPUT_LATENCY_DEFAULT) && led == (v >= 29), "V%u: small settings", v);
    CHECK(s->aux.on == (v >= 30 ? 0x20 : 0) && s->aux.level[5] == (v >= 30 ? 0x1234 : 0) && !s->aux.level[6], "V%u: aux outputs", v);
    // Old presets always brought the input and the volume. This one is wired as the device is.
    CHECK(s->index.old_recall[2] == (PRESET_RECALL_INPUT | PRESET_RECALL_USER_VOLUME | (p ? PRESET_RECALL_MASTER_VOLUME : 0)),
          "V%u: options of old presets", v);
    if (p) {
        CHECK(!memcmp(&w, &g_old_slot.wiring.record, sizeof w) && !memcmp(s->limiter, g_old_slot.limiter.outputs, sizeof s->limiter) &&
              !memcmp(&ac3, &g_old_slot.ac3, sizeof ac3), "V%u: wiring, limiter and decoding of the preset", v);
    } else {
        CHECK(w.i2s_bck_pin == (v >= 4 ? 21 : PICO_I2S_BCK_PIN) && w.output_types[1] == (v >= 4 ? OUTPUT_TYPE_I2S : 0) &&
              w.adat_input_pin == 0xFF, "V%u: wiring", v);
        CHECK(w.spdif_rx_pin == (v == 2 || v == 3 ? 24 : PICO_SPDIF_RX_PIN_DEFAULT), "V%u: S/PDIF pin", v);
        CHECK(w.input_blocks == input_blocks_encode(1, v >= 12 ? 3 : 1, 0), "V%u: S/PDIF inputs", v);
        CHECK(w.output_pins_r[1] == (v >= 28 ? 41 : w.output_pins[1] ^ 1), "V%u: PWM pins", v);
        CHECK(s->limiter[1].enabled == (v >= 22) &&
              s->limiter[0].threshold_db == (v >= 22 ? 0.0f : LIMITER_DEFAULT_THRESHOLD), "V%u: limiter", v);
        CHECK((ac3.drc_mode == 2) == (v >= 27), "V%u: decoding", v);
    }
    CHECK(!strcmp(device_settings.input_names[1], v >= 24 ? "TV" : "") &&
          !strcmp(device_settings.board_name, v >= 25 ? "Lounge" : ""), "V%u: names", v);
    CHECK(!strcmp((const char *)settings_view(REC_CS_NAMES) + 4 * CS_NAME_LEN, v >= 10 ? "Knob" : ""), "V%u: control names", v);
    CHECK((((const CsMacroConfig *)settings_view(REC_CS_MACROS))->macros[2].step_count == 3) == (v >= 30), "V%u: macros", v);
    CHECK(((const CsAutoConfig *)settings_view(REC_CS_AUTO))->triggers[7].hold_off == (v == 31 ? 11 : 0), "V%u: automations", v);
}

static void test_upgrade(void) {
    static OldDirectory d;
    static uint8_t image[sizeof g_flash], dir[FLASH_LAYOUT_SECTOR];
    for (unsigned run = 2; run <= 63; run++) {
        const uint8_t v = (uint8_t)(run / 2);
        const bool p = run & 1;
        memset(g_flash, 0xFF, sizeof g_flash);
        old_device(&d, v, p);
        CHECK(old_directory_store(&d, v), "V%u: the length that version had", v);
        memcpy(dir, g_flash + OLD_DIR_OFFSET, sizeof dir);
        memcpy(image, g_flash, sizeof image);
        boot();
        check_upgraded(v, p);
        long ops = g_ops;
        boot();
        check_upgraded(v, p);
        CHECK(g_ops == ops, "V%u: upgraded once", v);

        // Power fails at every step: the next boot finishes the job from the untouched directory.
        for (long cut = 0; cut < 100; cut++) {
            memcpy(g_flash, image, sizeof image);
            sim_reboot();
            s_read_only = false;
            g_cut = cut, g_cut_bytes = (uint32_t)(cut * 37 % 257);
            bool finished = false;
            if (!setjmp(g_power)) { settings_init(0); finished = true; }
            boot();
            check_upgraded(v, p);
            CHECK(!memcmp(dir, g_flash + OLD_DIR_OFFSET, sizeof dir), "V%u: the old directory stays", v);
            if (finished) break;
            CHECK(cut < 99, "V%u: the upgrade ends", v);
        }
    }
    // A startup preset that cannot be read: the factory wiring, as the old firmware would have had.
    memset(g_flash, 0xFF, sizeof g_flash);
    old_device(&d, 31, true);
    old_directory_store(&d, 31);
    g_old_slot_ok = false;
    boot();
    WiringRecord w, want;
    settings_get(REC_WIRING, &w);
    wiring_defaults(&want);
    CHECK(!memcmp(&w, &want, sizeof w) && device_settings.master_volume_db == MASTER_VOL_DEFAULT_DB &&
          !device_settings.limiter[1].enabled, "a damaged startup preset");
    old_device(&d, 31, false);

    // Firmware without input switches always offered I2S: a device that used it keeps it.
    for (int p = 0; p < 2; p++) {
        memset(g_flash, 0xFF, sizeof g_flash);
        old_device(&d, 25, p);
        g_old_slot.input.source = INPUT_SOURCE_I2S;
        old_directory_store(&d, 25);
        boot();
        settings_get(REC_WIRING, &w);
        CHECK(device_settings.input_source == INPUT_SOURCE_I2S && (w.input_blocks & 0x08u), "I2S input stays on");
        CHECK(!(device_settings.index.old_recall[2] & PRESET_RECALL_WIRING), "and gives no preset wiring of its own");
    }
    old_device(&d, 31, false);

    // Unreadable directories count as none.
    old_directory_store(&d, 31);
    g_flash[OLD_DIR_OFFSET + 200] ^= 1;
    CHECK(!settings_import_present(), "a damaged directory is refused");
    old_directory_store(&d, 31);
    ((DirHeader *)(void *)(g_flash + OLD_DIR_OFFSET))->version = 32;
    CHECK(!settings_import_present(), "a newer one too");

    // A damaged automation block costs only the automations.
    memset(g_flash, 0xFF, sizeof g_flash);
    old_device(&d, 31, false);
    old_directory_store(&d, 31);
    g_flash[OLD_DIR_OFFSET + k_dir_bytes[31] + 20] ^= 1;
    boot();
    CHECK(((const CsAutoConfig *)settings_view(REC_CS_AUTO))->triggers[7].hold_off == 0 &&
          !strcmp(device_settings.board_name, "Lounge"), "damaged automations only");

    // An upgrade that cannot be stored blocks saves, so nothing hides the old settings.
    memset(g_flash, 0xFF, sizeof g_flash);
    old_directory_store(&d, 31);
    sim_reboot();
    s_read_only = false;
    g_bad_programs = 1000;
    settings_init(0);
    g_bad_programs = 0;
    CHECK(settings_save(ALL_RECORDS) == PRESET_ERR_FLASH_WRITE && !settings_log_exists(), "no save after a failed upgrade");
    CHECK(!settings_writable(), "and presets are told so");
    boot();
    check_upgraded(31, false);
    CHECK(settings_writable(), "until a boot stores it");

    // One refused header program is retried within the same boot.
    memset(g_flash, 0xFF, sizeof g_flash);
    old_directory_store(&d, 31);
    sim_reboot();
    s_read_only = false;
    g_bad_at = SETTINGS_LOG_OFFSET;
    settings_init(0);
    CHECK(!g_bad_at && settings_writable(), "a bad header program is retried");
    check_upgraded(31, false);
}

int main(void) {
    test_rows();
    test_display_page_flags();
    test_new_device();
    test_save_power_cuts();
    test_refusals();
    test_copies();
    test_undo();
    test_output_block();
    test_other_lengths();
    test_upgrade();
    printf("settings_records_test (RP%s): %d checks, %d failed: %s\n", PICO_RP2350 ? "2350" : "2040", g_checks, g_fail,
           g_fail ? "FAIL" : "PASS");
    return g_fail != 0;
}
