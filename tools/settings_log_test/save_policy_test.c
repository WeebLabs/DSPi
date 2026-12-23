/*
 * save_policy_test.c: which changes are stored and when, against the real records and log. The
 * clock is simulated: run() is the main loop.
 */
#include "sim_flash.h"
#include "sim_device.h"
#include "save_policy.c"

const CsNounDesc *control_surfaces_noun_desc(uint8_t n) { (void)n; return NULL; }
const char *cs_display_noun_label(uint8_t n) { (void)n; return ""; }

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)

static void reset(bool by_watchdog) {
    sim_reboot();
    memset(&s, 0, sizeof s);
    g_watchdog_reset = by_watchdog;
    settings_init(save_policy_boot());
    for (uint8_t t = 1; t < REC_COUNT; t++) settings_reapply(t);
    master_volume_db = device_settings.master_volume_db;
    g_latency = device_settings.output_latency;
    active_input_source = device_settings.input_source;
    s.tick_us = g_now_us;
    save_policy_start();
}
static void new_device(void) {
    memset(g_flash, 0xFF, sizeof g_flash);
    memset(&s_watch, 0, sizeof s_watch);
    g_audible = g_usb_sleeps = g_cs_queued = false;
    g_armed = g_armed_configured = true;
    g_source = PARAM_SRC_HOST_SET;
    reset(false);
}
static bool step(void) {
    if (!save_policy_poll() || !save_policy_prepare()) return false;
    return save_policy_write(0) == PRESET_OK;
}
// Milliseconds until something is stored, or -1 when that takes longer than `limit`.
static int run(int limit) {
    for (int ms = 0; ms <= limit; ms += 10) {
        if (step()) return ms;
        g_now_us += 10000;
    }
    return -1;
}
static uint16_t flags(void) { SaveState st; save_policy_state(&st); return st.flags; }
static uint8_t seconds(void) { SaveState st; save_policy_state(&st); return st.seconds; }
static bool near(int ms, int want) { return ms >= want - 20 && ms <= want + 20; }

static void set_volume(ParamSource by, float db) {
    g_source = by;
    master_volume_db = db;
    save_policy_applied(REC_MASTER_VOLUME);
}
static void set_limiter(ParamSource by, uint8_t out, float db) {
    g_source = by;
    limiter_set_param(out, LIMITER_PARAM_THRESHOLD_DB, db);
    save_policy_changed(REC_LIMITER);
}
static void set_board(const char *name) {
    g_source = PARAM_SRC_HOST_SET;
    strcpy(device_settings.board_name, name);
    save_policy_changed(REC_BOARD_NAME);
}
static void set_uart(uint8_t on) {
    g_source = PARAM_SRC_HOST_SET;
    device_settings.uart.enabled = on;
    save_policy_changed(REC_UART);
}

// Spec 3.5: who changed it decides whether it is stored.
static void test_origins(void) {
    static const ParamSource configured[] = {PARAM_SRC_HOST_SET, PARAM_SRC_BULK_SET, PARAM_SRC_UART, PARAM_SRC_I2C,
                                             PARAM_SRC_UDP, PARAM_SRC_BLE, PARAM_SRC_PRESET};
    static const ParamSource by_hand[] = {PARAM_SRC_GPIO, PARAM_SRC_UAC1};
    new_device();
    for (unsigned i = 0; i < sizeof configured / sizeof configured[0]; i++) {
        set_limiter(configured[i], 1, -1.0f - (float)i);
        CHECK(run(4000) >= 0 && device_settings.limiter[1].threshold_db == -1.0f - (float)i, "source %d configures", configured[i]);
    }
    for (int i = 0; i < 2; i++) {
        set_limiter(by_hand[i], 1, -10);
        CHECK(run(5000) < 0 && device_settings.limiter[1].threshold_db != -10, "source %d: temporary device setting", by_hand[i]);
        CHECK((flags() & SAVE_F_TEMPORARY) && !(flags() & SAVE_F_DEVICE_PENDING), "and shown as one");
        save_policy_temporary_undo();
        set_volume(by_hand[i], -20.0f - (float)i);
        CHECK(run(4000) >= 0 && device_settings.master_volume_db == -20.0f - (float)i, "source %d: volume is remembered", by_hand[i]);
        g_source = by_hand[i];
        save_policy_changed(REC_SOUND);
        CHECK(flags() & SAVE_F_SOUND_CHANGED, "the sound has changes");
        save_policy_sound_clean();
    }
    set_volume(PARAM_SRC_AUTOMATION, -30);
    CHECK(run(5000) < 0 && device_settings.master_volume_db == -21, "an automation's volume is not remembered");
    save_policy_changed(REC_SOUND);
    CHECK((flags() & (SAVE_F_SOUND_CHANGED | SAVE_F_SOUND_AUTOMATIC)) == SAVE_F_SOUND_AUTOMATIC, "nor does it ask to save the sound");
    set_volume(PARAM_SRC_HOST_SET, -30);
    CHECK(run(4000) >= 0, "the same value chosen by a person is");
}

// One temporary limiter, one configured: only the second survives.
static void test_temporary(void) {
    new_device();
    set_limiter(PARAM_SRC_AUTOMATION, 3, -12);
    TemporaryState t;
    save_policy_temporary(&t);
    CHECK(t.limiters == 8 && !t.others && t.automatic == 1, "output 4, by an automation");
    set_limiter(PARAM_SRC_HOST_SET, 0, -5);
    CHECK(run(4000) >= 0, "the configured one is stored");
    CHECK(limiter_config[3].threshold_db == -12, "the temporary one still runs");
    reset(false);
    CHECK(limiter_config[0].threshold_db == -5 && limiter_config[3].threshold_db == LIMITER_DEFAULT_THRESHOLD, "and is gone after a restart");

    set_limiter(PARAM_SRC_GPIO, 3, -12);
    g_armed = false;
    g_latency = 6;
    save_policy_temporary(&t);
    CHECK(t.limiters == 8 && t.others == (TEMP_LATENCY | TEMP_AUTOMATION_ARM) && !t.automatic, "by hand");
    g_source = PARAM_SRC_HOST_SET;
    save_policy_temporary_keep();
    CHECK(!(flags() & SAVE_F_TEMPORARY) && run(4000) >= 0, "kept");
    reset(false);
    CHECK(limiter_config[3].threshold_db == -12 && device_settings.output_latency == 6, "for good");
    set_limiter(PARAM_SRC_GPIO, 3, -1);
    g_source = PARAM_SRC_HOST_SET;
    save_policy_temporary_undo();
    CHECK(limiter_config[3].threshold_db == -12 && !(flags() & SAVE_F_TEMPORARY) && run(5000) < 0, "undone, nothing to store");
}

static void test_timing(void) {
    new_device();
    CHECK(run(5000) < 0, "nothing to save");
    g_audible = true;
    run(3000);
    set_board("A");
    CHECK(seconds() == 3 && near(run(5000), 3000), "a device setting after 3 s, music or not");
    set_board("B");
    run(2000);
    set_board("C");
    CHECK(near(run(5000), 3000), "from the last change");
    device_settings.timing.seconds = 10;
    set_board("D");
    CHECK(near(run(12000), 10000), "or after the chosen time");

    // Volume and limiters never interrupt music.
    set_volume(PARAM_SRC_HOST_SET, -9);
    set_limiter(PARAM_SRC_HOST_SET, 0, -2);
    CHECK(run(60000) < 0 && (flags() & SAVE_F_WAITS_SILENCE) && seconds() == 0xFF, "they wait");
    g_audible = false;
    CHECK(near(run(5000), 2000), "for 2 s of silence");
    CHECK(!(flags() & (SAVE_F_VALUE_PENDING | SAVE_F_DEVICE_PENDING)), "all stored");
    set_volume(PARAM_SRC_HOST_SET, -8);
    CHECK(seconds() == 1, "the count knows of the silence");
    CHECK(near(run(5000), 1000), "in silence a second after the change");
    set_board("S");
    CHECK(seconds() == 1 && near(run(5000), 1000), "a device setting too, whatever the chosen time");
    g_audible = true;
    run(100);
    set_volume(PARAM_SRC_HOST_SET, -7);
    set_board("E");
    CHECK(near(run(12000), 10000) && !(flags() & SAVE_F_VALUE_PENDING), "a due save takes the volume along");
    set_volume(PARAM_SRC_HOST_SET, -6);
    run(100);
    save_policy_muted();
    CHECK(run(100) == 0, "so does any mute");
    set_volume(PARAM_SRC_HOST_SET, -5);
    CHECK(save_policy_save_now() && run(100) == 0, "and Save now");

    g_source = PARAM_SRC_HOST_SET;
    device_settings.timing.mode = SAVE_WHEN_SILENT;
    save_policy_changed(REC_SAVE_TIMING);
    CHECK(run(60000) < 0, "in the silent mode everything waits");
    g_usb_sleeps = true;
    CHECK(run(100) >= 0, "a sleeping computer may cut the power");
    g_audible = false;
}

static void test_queue_and_waste(void) {
    new_device();
    run(3000);
    set_board("A");
    g_cs_queued = true;
    CHECK(run(8000) < 0, "not while a change waits to be applied");
    g_cs_queued = false;
    CHECK(run(100) == 0, "then at once");
    long ops = g_ops;
    set_board("B");
    set_board("A");
    CHECK(run(8000) < 0 && g_ops == ops && !(flags() & SAVE_F_DEVICE_PENDING), "a change taken back writes nothing");

    set_board("C");
    g_bad_programs = 1000;
    int tries = 0;
    for (int i = 0; i < 2000; i++) {
        if (save_policy_poll() && save_policy_prepare()) { tries++; (void)save_policy_write(0); }
        g_now_us += 10000;
    }
    g_bad_programs = 0;
    CHECK(tries == 1 && (flags() & SAVE_F_WRITE_FAILED) && (flags() & SAVE_F_DEVICE_PENDING), "a failed save is reported, not repeated (%d)", tries);
    CHECK(save_policy_save_now() && run(100) == 0 && !(flags() & SAVE_F_WRITE_FAILED), "until asked");

    g_stage_held = false;
    CHECK(save_policy_write(REC_BIT(REC_PRESET_INDEX)) == PRESET_ERR_BUSY && save_policy_pending(REC_BIT(REC_PRESET_INDEX)), "without the stage it stays owed");
    g_stage_held = true;
}

// A preset save writes its own records whatever the state of the others.
static void test_preset_save(void) {
    const uint32_t index = REC_BIT(REC_PRESET_INDEX);
    new_device();
    run(3000);
    set_board("A");
    g_cs_queued = true;
    device_settings.index.slot_occupied = 3;
    CHECK(save_policy_write(index) == PRESET_OK && (flags() & SAVE_F_DEVICE_PENDING), "a queued change stays owed");
    g_cs_queued = false;
    CHECK(run(4000) >= 0, "and is saved later");

    save_policy_hold(SAVE_HOLD_BEGIN);
    set_board("B");
    save_policy_hold(SAVE_HOLD_DISCARD);
    device_settings.index.slot_occupied = 7;
    CHECK(save_policy_write(index) == PRESET_OK, "a preset save before the discard");
    settings_reload(REC_BOARD_NAME);
    save_policy_discarded();
    CHECK(!strcmp(device_settings.board_name, "A") && device_settings.index.slot_occupied == 7, "does not store what is discarded");
}

static void test_hold(void) {
    new_device();
    run(3000);
    save_policy_hold(SAVE_HOLD_BEGIN);
    set_board("A");
    CHECK(run(8000) < 0 && (flags() & SAVE_F_HOLD) && !save_policy_save_now(), "a hold stops every save");
    save_policy_hold(SAVE_HOLD_BEGIN);
    CHECK(run(8000) < 0 && (flags() & SAVE_F_HOLD), "for as long as it is repeated");
    save_policy_hold(SAVE_HOLD_END);
    CHECK(run(100) == 0 && !(flags() & SAVE_F_HOLD), "its end saves at once");

    save_policy_hold(SAVE_HOLD_BEGIN);
    set_board("B");
    set_volume(PARAM_SRC_GPIO, -11);
    CHECK(run(9900) < 0 && !save_policy_discard_due(), "held");
    CHECK(run(500) < 0 && save_policy_discard_due(), "a host that went away: discard");
    settings_reload(REC_BOARD_NAME);
    save_policy_discarded();
    CHECK(!save_policy_discard_due() && !strcmp(device_settings.board_name, "A") && !(flags() & SAVE_F_DEVICE_PENDING), "back");
    CHECK(run(3000) >= 0, "the volume a person chose is still stored");
    reset(false);
    CHECK(device_settings.master_volume_db == -11 && !strcmp(device_settings.board_name, "A"), "after a restart too");
    save_policy_hold(SAVE_HOLD_DISCARD);
    CHECK(!save_policy_discard_due(), "no hold, nothing to discard");
}

// Spec 4.6.
static void test_rollback(void) {
    new_device();
    run(3000);
    set_uart(1);
    CHECK(run(4000) >= 0, "saved");
    run(30000);
    reset(true);
    CHECK(!device_settings.uart.enabled && (flags() & SAVE_F_ROLLED_BACK), "a crash within a minute takes it back");
    reset(true);
    CHECK(!(flags() & SAVE_F_ROLLED_BACK), "once");

    set_uart(1);
    run(4000);
    run(61000);
    reset(true);
    CHECK(device_settings.uart.enabled && !(flags() & SAVE_F_ROLLED_BACK), "a later one does not");

    set_uart(0);
    run(4000);
    reset(false);
    CHECK(!device_settings.uart.enabled, "nor a power cut");
    set_uart(1);
    run(4000);
    save_policy_restarting();
    reset(true);
    CHECK(device_settings.uart.enabled, "nor a restart on purpose");

    // The bad save is followed by a good one, and the clock of the first runs out.
    set_uart(0);
    run(4000);
    run(50000);
    g_source = PARAM_SRC_HOST_SET;
    device_settings.i2c.enabled = 1;
    save_policy_changed(REC_I2C);
    run(4000);
    run(15000);
    reset(true);
    CHECK(!device_settings.uart.enabled && !device_settings.i2c.enabled, "only the save still watched is undone");

    // The watched save is the one that moves the log to its other bank.
    new_device();
    run(3000);
    const uint8_t *last_page = &g_flash[SETTINGS_LOG_OFFSET + SETTINGS_LOG_BANK_BYTES - FLASH_LAYOUT_PAGE];
    const LogRecord name = {REC_BOARD_NAME, 1, DEVICE_NAME_LEN, device_settings.board_name};
    while (*last_page == 0xFF && settings_log_write(&name, 1, flash_stage_bytes)) {}
    set_uart(1);
    CHECK(run(4000) >= 0, "saved");
    reset(true);
    CHECK(!device_settings.uart.enabled && (flags() & SAVE_F_ROLLED_BACK), "undone across a bank switch");

    set_board("X");
    run(4000);
    reset(true);
    CHECK(!strcmp(device_settings.board_name, "X"), "a name cannot crash the device");
}

// Changes to wiring that belongs to the preset are changes to the preset.
static void test_own_wiring(void) {
    new_device();
    run(3000);
    WiringRecord device;
    settings_get(REC_WIRING, &device);
    wiring_use_device(&device, NULL, INPUT_SOURCE_USB, PIN_VALIDATE_BOOT);
    WiringRecord own = device;
    own.output_pins[1] = 27;
    wiring_use_own(&own, NULL, INPUT_SOURCE_USB);
    CHECK(output_pins[1] == 27 && (flags() & SAVE_F_PRESET_WIRING), "plays on its own wiring");
    output_pins[0] = 26;
    g_source = PARAM_SRC_HOST_SET;
    save_policy_changed(REC_WIRING);
    CHECK((flags() & SAVE_F_SOUND_CHANGED) && !(flags() & SAVE_F_DEVICE_PENDING), "a new pin waits for Save Preset");
    CHECK(run(5000) < 0, "and is not stored for the device");
    save_policy_sound_clean();
    set_board("A");
    CHECK(run(4000) >= 0, "the device's settings still are");
    WiringRecord stored;
    settings_get(REC_WIRING, &stored);
    CHECK(!memcmp(&stored, &device, sizeof stored), "with the device's own wiring untouched");
    wiring_device(&own);
    wiring_use_device(&own, NULL, INPUT_SOURCE_USB, 0);
    CHECK(output_pins[0] == device.output_pins[0] && output_pins[1] == device.output_pins[1] &&
          !(flags() & SAVE_F_PRESET_WIRING), "which returns");
}

int main(void) {
    test_origins();
    test_temporary();
    test_timing();
    test_queue_and_waste();
    test_preset_save();
    test_hold();
    test_rollback();
    test_own_wiring();
    printf("save_policy_test (RP%s): %d checks, %d failed: %s\n", PICO_RP2350 ? "2350" : "2040", g_checks, g_fail,
           g_fail ? "FAIL" : "PASS");
    return g_fail != 0;
}
