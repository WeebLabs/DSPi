/*
 * preset_store_test.c: presets against the real store, records and save rules. The live sound is
 * filled with random settings; a save and a load must bring back every byte that a host can read.
 */
#define SIM_REAL_PRESETS
#include "sim_flash.h"
#include "sim_device.h"
#include "sim_sound.h"
#include "crc32.h"
#include "sound_records.h"
#include "old_preset.h"
#include "preset_import.c"
#include "preset_store.c"
#include "save_policy.c"

const CsNounDesc *control_surfaces_noun_desc(uint8_t n) { (void)n; return NULL; }
const char *cs_display_noun_label(uint8_t n) { (void)n; return ""; }

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint32_t g_seed = 1;
static uint32_t rnd(void) { g_seed ^= g_seed << 13; g_seed ^= g_seed >> 17; g_seed ^= g_seed << 5; return g_seed; }
static float rnd_db(void) { return -(float)(rnd() % 400) / 10.0f; }

static void boot(void) {
    sim_reboot();
    memset(&s, 0, sizeof s);
    s_request_count = 0;
    s_startup_wiring = false;
    input_source_change_pending = bulk_params_pending = false;
    g_stage_held = true;
    g_stall_depth = g_bulk_depth = 0;
    active_input_source = INPUT_SOURCE_USB;
    memset(&device_settings, 0xEE, sizeof device_settings);
    preset_boot_load();
    save_policy_start();
    if (preset_wiring_due()) preset_wiring_settle();
    g_source = PARAM_SRC_HOST_SET;
}
static void new_device(void) {
    memset(g_flash, 0xFF, sizeof g_flash);
    g_taken_pin = 0xFF;
    g_input_waits = false;
    boot();
}
static uint16_t flags(void) { SaveState st; save_policy_state(&st); return st.flags; }

// A band as a host sets it.
static EqParamPacket band(int ch, int wire_band) {
    return (EqParamPacket){.channel = (uint8_t)ch, .band = (uint8_t)wire_band, .type = (uint8_t)(1 + rnd() % 7),
                           .bypass = rnd() & 1, .freq = 20.0f + (float)(rnd() % 10000), .Q = 0.5f, .gain_db = rnd_db()};
}
// Every group of the sound set to something new.
static void random_sound(void) {
    bypass_master_eq = rnd() & 1;
    loudness_enabled = rnd() & 1, loudness_treble_enabled = rnd() & 1;
    loudness_output_mask = (uint16_t)rnd(), loudness_ref_spl = rnd_db(), loudness_intensity_pct = rnd_db();
    crossfeed_config.enabled = rnd() & 1, crossfeed_config.preset = rnd() % 4, crossfeed_config.custom_fc = rnd_db();
    for (int i = 0; i < NUM_INPUT_CHANNELS; i++) {
        global_preamp_db[i] = rnd_db();
        for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
            matrix_mixer.crosspoints[i][o].enabled = rnd() & 1;
            matrix_mixer.crosspoints[i][o].phase_invert = rnd() & 1;
            matrix_mixer.crosspoints[i][o].gain_db = rnd_db();
        }
    }
    for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
        OutputChannel *c = &matrix_mixer.outputs[o];
        c->enabled = rnd() & 1, c->mute = rnd() & 1, c->gain_db = rnd_db(), c->delay_ms = (float)(rnd() % 40);
        channel_delays_ms[CH_OUT_1 + o] = c->delay_ms;
    }
    for (int c = 0; c < NUM_CHANNELS; c++) {
        if (c < CH_OUT_1) channel_delays_ms[c] = (float)(rnd() % 40);
        for (int b = 0; b < MAX_BANDS; b++) filter_recipes[c][b] = band(c, b), peq_qp_x512[c][b] = 0;
        filter_recipes[c][3].type = FILTER_LINKWITZ_TRANSFORM, peq_qp_x512[c][3] = (uint16_t)(1 + rnd() % 900);
        for (int b = 0; b < MAX_XOVER_BANDS && c >= CH_OUT_1; b++) xover_recipes[c][b] = band(c, XOVER_BAND_BASE + b);
        snprintf(channel_names[c], PRESET_NAME_LEN, "n%u", (unsigned)rnd());
    }
    leveller_config.enabled = rnd() & 1, leveller_config.amount = rnd_db(), leveller_config.apply_mask = (uint8_t)rnd();
    psybass_config.enabled = rnd() & 1, psybass_config.drive_db = rnd_db(), psybass_config.output_mask = (uint16_t)rnd();
    subharm_config.enabled = rnd() & 1, subharm_config.ceiling_db = rnd_db(), subharm_config.select_mode = rnd() & 1;
    tube_config.enabled = rnd() & 1, tube_config.trim_db = rnd_db(), tube_config.tube_type = rnd() & 1;
    g_tone.enabled = rnd() & 1, g_tone.tilt_db = rnd_db();
    g_spatial.enabled = rnd() & 1, g_spatial.width_pct = rnd_db();
#if PICO_RP2350
    g_upmix[1].enabled = rnd() & 1, g_upmix[1].routes[6].out_mask = (uint16_t)rnd(), g_upmix[0].src_a = 3;
#endif
    links_defaults(channel_links, rnd() & 1);
    g_source = PARAM_SRC_HOST_SET;
    save_policy_changed(REC_SOUND);
}

// The sound alone, for comparing.
static const size_t k_sound_from = offsetof(WireBulkParams, bypass), k_sound_to = offsetof(WireBulkParams, preset);
static void look(WireBulkParams *b) { bulk_params_collect(b); }
static bool same_sound(const WireBulkParams *a, const WireBulkParams *b) {
    return !memcmp((const uint8_t *)a + k_sound_from, (const uint8_t *)b + k_sound_from, k_sound_to - k_sound_from);
}
static bool sounds_like(const WireBulkParams *want) { WireBulkParams b; look(&b); return same_sound(&b, want); }

// The main loop: everything that waits, in order.
static void serve(void) {
    PresetRequest r;
    for (int guard = 0; guard < 50; guard++) {
        if (preset_wiring_due()) { preset_wiring_settle(); continue; }
        if (!preset_request_next(&r)) return;
        preset_request_take(&r);
        const ParamSource by = g_source;
        g_source = (ParamSource)r.by;
        switch (r.op) {
            case PRESET_OP_LOAD:   (void)preset_load(r.slot); break;
            case PRESET_OP_SAVE:   (void)preset_save(r.slot); break;
            case PRESET_OP_DELETE: preset_delete(r.slot); break;
            case PRESET_OP_UNDO:   preset_undo(); break;
            default:               sound_reset(); break;
        }
        g_source = by;
        CHECK(!g_stall_depth && !g_bulk_depth, "every bracket is closed");
    }
}
static void ask(PresetOp op, uint8_t slot) { g_source = PARAM_SRC_HOST_SET; CHECK(preset_request(op, slot), "room"); serve(); }
static void store_list(void) { if (save_policy_pending(~0u)) CHECK(save_policy_write(0) == PRESET_OK, "stored"); }

static void name(uint8_t slot, const char *text) { (void)preset_set_name(slot, text); save_policy_changed(REC_PRESET_NAMES); }

// ---- Tests ----------------------------------------------------------------------------------------

static void test_records(void) {
    uint32_t seen[8] = {0};
    static uint8_t covered[sizeof(WireBulkParams)];
    for (unsigned i = 0; i < k_sound_record_count; i++) {
        const SoundRecord *s = &k_sound_records[i];
        CHECK(s->tag && !((seen[s->tag / 32] >> (s->tag % 32)) & 1u) && s->version && s->size, "record %u: a whole row", i);
        seen[s->tag / 32] |= 1u << (s->tag % 32);
        CHECK((s->tag >= SND_WIRING) == (s->recall != 0), "record %u: an option's record", i);
        for (unsigned k = 0; k < s->size; k++) CHECK(!covered[s->offset + k]++, "record %u: bytes stored once", i);
    }
    // What no record holds: the entries this board does not have.
    unsigned missed = 0;
    for (size_t k = k_sound_from; k < k_sound_to; k++) missed += !covered[k];
    const unsigned out = WIRE_MAX_OUTPUT_CHANNELS - NUM_OUTPUT_CHANNELS, in = WIRE_MAX_INPUT_CHANNELS - NUM_INPUT_CHANNELS;
    const unsigned dead = in * 64 + out * 12 + (WIRE_MAX_CHANNELS - NUM_INPUT_CHANNELS) * 4 + in * 4 +
                          (in + out) * (MAX_BANDS * 16 + WIRE_NAME_LEN) + out * MAX_XOVER_BANDS * 16 +
                          (PICO_RP2350 ? 0 : (unsigned)sizeof(((WireBulkParams *)0)->upmix));
    CHECK(missed == dead, "every sound byte is stored: %u missing, %u expected", missed, dead);
}

static void test_round_trip(void) {
    static WireBulkParams a, b, flat;
    new_device();
    look(&flat);
    CHECK(preset_active() == 0 && !device_settings.index.slot_occupied, "a new device plays an empty slot 1");
    random_sound();
    look(&a);
    name(3, "Movie");
    ask(PRESET_OP_SAVE, 3);
    CHECK(preset_active() == 3 && !(flags() & SAVE_F_SOUND_CHANGED) && preset_get_previous() == 0, "saved and active");
    random_sound();
    look(&b);
    CHECK(!same_sound(&a, &b) && (flags() & SAVE_F_SOUND_CHANGED), "edited since");
    ask(PRESET_OP_SAVE, 4);
    ask(PRESET_OP_LOAD, 3);
    CHECK(sounds_like(&a) && !(flags() & SAVE_F_SOUND_CHANGED), "loads as saved");
    ask(PRESET_OP_LOAD, 4);
    CHECK(sounds_like(&b) && preset_get_previous() == 3, "and the other");
    ask(PRESET_OP_LOAD, 9);
    CHECK(sounds_like(&flat) && preset_active() == 9, "an empty slot loads the defaults");
    ask(PRESET_OP_LOAD, 3);
    store_list();
    boot();
    CHECK(sounds_like(&a) && preset_active() == 3 && !strcmp(device_settings.preset_names[3], "Movie"), "comes back at power on: %d %d %s", sounds_like(&a), preset_active(), device_settings.preset_names[3]);
    random_sound();
    subharm_config.solo = user_mute = true;
    ask(PRESET_OP_RESET_SOUND, 0);
    CHECK(sounds_like(&flat) && preset_active() == 3 && !subharm_config.solo && !user_mute && (flags() & SAVE_F_SOUND_CHANGED), "a reset is an edit");
    ask(PRESET_OP_LOAD, 3);
    CHECK(sounds_like(&a), "and leaves the preset alone");

    // Someone else's load is not what comes back at power on.
    g_source = PARAM_SRC_AUTOMATION;
    CHECK(preset_request(PRESET_OP_LOAD, 4), "by an automation");
    serve();
    store_list();
    CHECK(sounds_like(&b), "plays");
    boot();
    CHECK(preset_active() == 3 && sounds_like(&a), "until the next power on");
    g_source = PARAM_SRC_GPIO;
    CHECK(preset_request(PRESET_OP_LOAD, 4), "by a button");
    serve();
    store_list();
    boot();
    CHECK(preset_active() == 4 && sounds_like(&b), "a person's choice stays");
}

static void test_undo(void) {
    static WireBulkParams a, b;
    new_device();
    random_sound(); look(&a);
    ask(PRESET_OP_SAVE, 2);
    CHECK(device_settings.index.undo_kind == PRESET_UNDO_SAVE, "the first save can be undone");
    ask(PRESET_OP_UNDO, 0);
    CHECK(!device_settings.index.slot_occupied && sounds_like(&a) && (flags() & SAVE_F_SOUND_CHANGED), "back to an empty slot, still playing");
    ask(PRESET_OP_SAVE, 2);
    random_sound(); look(&b);
    ask(PRESET_OP_SAVE, 2);
    ask(PRESET_OP_UNDO, 0);
    CHECK(sounds_like(&a) && device_settings.index.undo_kind == PRESET_UNDO_NONE, "the replaced preset is back and plays");
    ask(PRESET_OP_UNDO, 0);
    CHECK(sounds_like(&a), "once");

    // Every slot in use: the undo copy is the spare area.
    for (uint8_t s = 0; s < PRESET_SLOTS; s++) { name(s, "x"); ask(PRESET_OP_SAVE, s); }
    random_sound(); look(&b);
    ask(PRESET_OP_SAVE, 7);
    uint32_t areas = 0;
    for (int s = 0; s < PRESET_SLOTS; s++) areas |= 1u << device_settings.index.area[s];
    CHECK(__builtin_popcount(areas) == PRESET_SLOTS && !((areas >> device_settings.index.undo_area) & 1u), "ten presets and an undo copy");
    ask(PRESET_OP_LOAD, 1);
    ask(PRESET_OP_UNDO, 0);
    CHECK(preset_active() == 1 && sounds_like(&a), "undoing another slot changes nothing that plays");
    ask(PRESET_OP_LOAD, 7);
    CHECK(sounds_like(&a), "slot 8 holds the old one");
    ask(PRESET_OP_DELETE, 7);
    CHECK(!((device_settings.index.slot_occupied >> 7) & 1u) && !device_settings.preset_names[7][0] && !sounds_like(&a), "deleted, defaults play");
    store_list();
    boot();
    ask(PRESET_OP_UNDO, 0);
    CHECK(preset_active() == 7 && sounds_like(&a) && !strcmp(device_settings.preset_names[7], "x"), "brought back after a restart, with its name");
}

// Power fails at every step of a save. Every other preset stays, and the slot has the old or the new one.
static void test_power_cuts(void) {
    static WireBulkParams old, new, other;
    static uint8_t image[sizeof g_flash];
    new_device();
    random_sound(); look(&other); ask(PRESET_OP_SAVE, 0);
    random_sound(); look(&old); ask(PRESET_OP_SAVE, 1);
    store_list();
    memcpy(image, g_flash, sizeof image);
    int olds = 0, news = 0;
    for (long cut = 0; cut < 200; cut++) {
        memcpy(g_flash, image, sizeof image);
        g_seed = 77;
        boot();
        random_sound(); look(&new);
        g_cut = cut, g_cut_bytes = (uint32_t)(cut * 53 % 257);
        bool finished = false;
        if (!setjmp(g_power)) { finished = preset_save(1) == PRESET_OK; }
        boot();
        const bool is_old = sounds_like(&old), is_new = sounds_like(&new);
        CHECK(is_old || is_new, "cut %ld: a whole preset", cut);
        CHECK(!finished || is_new, "cut %ld: reported saved", cut);
        olds += is_old, news += is_new;
        ask(PRESET_OP_LOAD, 0);
        CHECK(sounds_like(&other), "cut %ld: the other preset", cut);
        if (finished) break;
        CHECK(cut < 199, "the save ends");
    }
    CHECK(olds > 3 && news > 0, "both outcomes were seen");

    // A failing sector: the save reports it and the old preset stays.
    memcpy(g_flash, image, sizeof image);
    boot();
    random_sound();
    g_bad_programs = 1000;
    CHECK(preset_save(1) == PRESET_ERR_FLASH_WRITE, "a dead area is reported");
    save_policy_failed(PRESET_ERR_FLASH_WRITE);
    CHECK(flags() & SAVE_F_WRITE_FAILED, "to hosts too");
    CHECK(save_policy_save_now() && !(flags() & SAVE_F_WRITE_FAILED), "until it is dismissed");
    g_bad_programs = 0;
    CHECK(preset_load(1) == PRESET_OK && sounds_like(&old), "and the preset is as it was");
    g_bad_programs = 1;
    random_sound(); look(&new);
    CHECK(preset_save(1) == PRESET_OK && preset_load(1) == PRESET_OK && sounds_like(&new), "one bad write is repeated");

    // All ten full, so a save reuses the undo copy: afterwards the undo gives a whole preset or nothing.
    static uint8_t full[sizeof g_flash];
    new_device();
    for (uint8_t s = 0; s < PRESET_SLOTS; s++) { random_sound(); ask(PRESET_OP_SAVE, s); }
    random_sound(); look(&old); ask(PRESET_OP_SAVE, 1);
    random_sound(); look(&other); ask(PRESET_OP_SAVE, 1);   // undo: `old`
    store_list();
    memcpy(full, g_flash, sizeof full);
    for (long cut = 0; cut < 200; cut++) {
        memcpy(g_flash, full, sizeof full);
        g_seed = 78;
        boot();
        random_sound(); look(&new);
        g_cut = cut, g_cut_bytes = (uint32_t)(cut * 53 % 257);
        bool finished = false;
        if (!setjmp(g_power)) { finished = preset_save(1) == PRESET_OK; }
        boot();
        const bool offered = device_settings.index.undo_kind != PRESET_UNDO_NONE;
        ask(PRESET_OP_LOAD, 1);
        const bool saved = sounds_like(&new);
        ask(PRESET_OP_UNDO, 0);
        CHECK(sounds_like(offered ? (saved ? &other : &old) : saved ? &new : &other), "cut %ld: undo", cut);
        if (finished) break;
    }
}

static void test_rebuild(void) {
    static WireBulkParams a, b;
    new_device();
    random_sound();
    name(4, "Before"); ask(PRESET_OP_SAVE, 4);
    random_sound(); look(&a); ask(PRESET_OP_SAVE, 4);
    random_sound(); look(&b); name(8, "Eight"); ask(PRESET_OP_SAVE, 8);
    CHECK(settings_log_erase(), "the settings are lost");
    boot();
    CHECK(device_settings.index.slot_occupied == (1u << 4 | 1u << 8) && (flags() & SAVE_F_LIST_REBUILT), "the list is found again");
    CHECK(!strcmp(device_settings.preset_names[4], "Before") && !strcmp(device_settings.preset_names[8], "Eight"), "with the names");
    ask(PRESET_OP_LOAD, 4);
    CHECK(sounds_like(&a), "the newer of two");
    ask(PRESET_OP_LOAD, 8);
    CHECK(sounds_like(&b), "and the other");
    store_list();
    boot();
    CHECK(device_settings.index.slot_occupied == (1u << 4 | 1u << 8) && !(flags() & SAVE_F_LIST_REBUILT), "then stored");
}

// ---- Wiring ----

static uint8_t stored_pin(void) { WiringRecord w; settings_get(REC_WIRING, &w); return w.output_pins[0]; }

static void test_options(void) {
    new_device();
    const uint8_t pin = output_pins[0];
    active_input_source = INPUT_SOURCE_SPDIF;
    update_master_volume(-10); update_user_volume(-20);
    CHECK(preset_set_recall(PRESET_RECALL_INPUT | PRESET_RECALL_MASTER_VOLUME), "input and master volume");
    ask(PRESET_OP_SAVE, 1);
    CHECK(preset_set_recall(PRESET_RECALL_USER_VOLUME), "volume");
    ask(PRESET_OP_SAVE, 2);
    CHECK(preset_set_recall(0), "nothing");
    active_input_source = INPUT_SOURCE_USB;
    update_master_volume(-1); update_user_volume(-2);
    ask(PRESET_OP_LOAD, 1);
    CHECK(active_input_source == INPUT_SOURCE_SPDIF && master_volume_db == -10 && audio_state.volume == -512 &&
          preset_recall() == (PRESET_RECALL_INPUT | PRESET_RECALL_MASTER_VOLUME), "what preset 2 stores");
    active_input_source = INPUT_SOURCE_USB;
    ask(PRESET_OP_LOAD, 2);
    CHECK(active_input_source == INPUT_SOURCE_USB && master_volume_db == -10 && audio_state.volume == -20 * 256, "what preset 3 stores");
    ask(PRESET_OP_LOAD, 5);
    CHECK(!preset_recall() && master_volume_db == -10, "an empty slot stores nothing");

    // A preset with its own wiring.
    ask(PRESET_OP_LOAD, 2);
    CHECK(preset_set_recall(PRESET_RECALL_WIRING) && wiring_is_own() && output_pins[0] == pin, "nothing moves");
    output_pins[0] = 30, i2s_input_enabled = 1, active_input_source = INPUT_SOURCE_I2S;
    save_policy_changed(REC_WIRING);
    ask(PRESET_OP_SAVE, 2);
    store_list();
    CHECK(stored_pin() == pin, "the device keeps its wiring");
    ask(PRESET_OP_LOAD, 1);
    CHECK(!wiring_is_own() && output_pins[0] == pin && !i2s_input_enabled && active_input_source == INPUT_SOURCE_SPDIF, "which returns");
    ask(PRESET_OP_LOAD, 2);
    CHECK(wiring_is_own() && output_pins[0] == 30 && i2s_input_enabled, "and the preset's");
    active_input_source = INPUT_SOURCE_I2S;
    ask(PRESET_OP_LOAD, 5);
    CHECK(active_input_source == INPUT_SOURCE_USB && output_pins[0] == pin, "an input the device has switched off");
    ask(PRESET_OP_LOAD, 2);
    store_list();
    boot();
    CHECK(preset_active() == 2 && wiring_is_own() && output_pins[0] == 30 && stored_pin() == pin, "at power on");
    CHECK(preset_set_recall(0), "switched off");
    serve();
    CHECK(!wiring_is_own() && output_pins[0] == pin, "the device's wiring returns");
    ask(PRESET_OP_LOAD, 2);
    ask(PRESET_OP_DELETE, 2);
    CHECK(!wiring_is_own() && output_pins[0] == pin, "as it does for a deleted preset");
    ask(PRESET_OP_UNDO, 0);
    CHECK(wiring_is_own() && output_pins[0] == 30, "and undone");

    // A pin that something else took: the device's stands in, but the preset keeps its own.
    ask(PRESET_OP_LOAD, 1);
    g_taken_pin = 30;
    ask(PRESET_OP_LOAD, 2);
    CHECK(output_pins[0] == pin, "a clash falls back");
    ask(PRESET_OP_SAVE, 2);
    g_taken_pin = 0xFF;
    ask(PRESET_OP_LOAD, 1);
    ask(PRESET_OP_LOAD, 2);
    CHECK(output_pins[0] == 30, "and the choice survives a save");
    wiring_make_own();
    CHECK(!save_policy_pending(REC_BIT(REC_WIRING)), "nothing was ever owed for the device");

    // The slot count and the main output switch travel with the wiring.
    output_setup.count = 1, output_setup.on = !PICO_RP2350;
    ask(PRESET_OP_SAVE, 2);
    ask(PRESET_OP_LOAD, 1);
    CHECK(output_setup.count == NUM_SPDIF_INSTANCES && output_setup.on, "the device runs every slot");
    ask(PRESET_OP_LOAD, 2);
    CHECK(output_setup.count == 1 && output_setup.on == !PICO_RP2350, "the preset one, switched off");

    ask(PRESET_OP_SAVE, 7);
    ask(PRESET_OP_LOAD, 1);
    CHECK(preset_get_previous() == 7, "the one before");
    ask(PRESET_OP_SAVE, 8);
    ask(PRESET_OP_LOAD, 1);
    CHECK(preset_get_previous() == 8, "the one before");
    ask(PRESET_OP_UNDO, 0);
    CHECK(preset_get_previous() == 0xFF && !(device_settings.index.slot_occupied & (1u << 8)), "gone with its first save");
}

static void test_queue(void) {
    static WireBulkParams a;
    PresetRequest r;
    new_device();
    random_sound(); look(&a);
    (void)preset_request(PRESET_OP_SAVE, 0);
    (void)preset_request(PRESET_OP_LOAD, 1);
    (void)preset_request(PRESET_OP_LOAD, 2);
    (void)preset_request(PRESET_OP_LOAD, 0);
    CHECK(s_request_count == 2, "only the last load of a row counts");
    CHECK(preset_request_writes() && preset_request_replaces_state() && !preset_request_before_bulk(), "what waits");
    serve();
    CHECK(sounds_like(&a) && preset_active() == 0, "a save, then its load");
    for (unsigned i = 0; i < sizeof s_requests / sizeof s_requests[0]; i++) CHECK(preset_request(PRESET_OP_DELETE, 9), "room");
    CHECK(!preset_request(PRESET_OP_DELETE, 9), "a full queue says so");
    serve();

    // Around a bulk SET, in the order they came.
    (void)preset_request(PRESET_OP_LOAD, 3);
    bulk_params_pending = true;
    (void)preset_request(PRESET_OP_LOAD, 4);
    CHECK(s_request_count == 2 && preset_request_before_bulk() && preset_request_next(&r) && r.slot == 3, "the load goes first");
    preset_request_take(&r);
    CHECK(!preset_request_next(&r) && !preset_request_before_bulk(), "the next waits for the bulk SET");
    bulk_params_pending = false;
    CHECK(preset_request_next(&r) && r.slot == 4, "and follows it");
    input_source_change_pending = true;
    CHECK(!preset_request_next(&r) && !preset_set_recall(PRESET_RECALL_WIRING), "nothing starts between two wirings");
    input_source_change_pending = false;
    serve();
}

// ---- Bulk ----

static void test_bulk(void) {
    static WireBulkParams a, b;
    new_device();
    random_sound();
    limiter_config[1].enabled = 1, limiter_config[1].threshold_db = -6;
    active_input_source = INPUT_SOURCE_SPDIF;
    CHECK(preset_set_recall(PRESET_RECALL_WIRING | PRESET_RECALL_INPUT), "own wiring");
    output_pins[1] = 33;
    look(&a);
    new_device();
    a.header.flags = 0;
    CHECK(!bulk_params_apply(&a) && sounds_like(&a) && output_pins[1] != 33 && !limiter_config[1].enabled && !preset_recall(), "the sound alone");
    a.header.flags = WIRE_FLAG_DEVICE;
    const uint8_t pin = output_pins[1];
    CHECK(!bulk_params_apply(&a), "all of it");
    a.header.flags = 0;
    look(&b);
    CHECK(!memcmp(&a, &b, sizeof a), "reads back byte for byte");
    CHECK(wiring_is_own() && output_pins[1] == 33 && g_bulk_depth == 0, "as the preset's own");
    ask(PRESET_OP_LOAD, 6);
    CHECK(output_pins[1] == pin, "the device keeps its wiring");
    b.header.format_version--;
    CHECK(bulk_params_apply(&b) == -4, "another version is refused");
}

// ---- Older firmware ----

#pragma clang diagnostic ignored "-Waddress-of-packed-member"
#define SET(field, value)  do { if (v < 45) p44.field = (value); else p47.field = (value); } while (0)
// Fills both layouts alike, then compares what the import reads with the fields by name.
static void test_old_presets(void) {
    static OldPresetV44 p44;
    static OldPresetV47 p47;
    static WireBulkParams got, dflt;
    static uint8_t area[SLOT_BYTES];
    for (uint8_t v = 21; v <= 47; v++) {
        new_device();
        for (size_t i = 0; i < sizeof p44; i++) ((uint8_t *)&p44)[i] = (uint8_t)rnd();
        for (size_t i = 0; i < sizeof p47; i++) ((uint8_t *)&p47)[i] = (uint8_t)rnd();
        for (int i = 0; i < NUM_INPUT_CHANNELS; i++)
            for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
                const WireCrosspoint x = {.enabled = rnd() % 6 == 0, .phase_invert = rnd() & 1, .gain_db = rnd_db()};
                SET(matrix_crosspoints[i][o], x);
            }
        for (int c = 0; c < NUM_CHANNELS; c++) { SET(filter_recipes[c][0].type, FILTER_LINKWITZ_TRANSFORM); SET(filter_recipes[c][1].type, 1); }
        SET(user_vol_index, 40); SET(lg_sound_sync_enabled, 1); SET(loudness_treble_off, v & 1);
        SET(input_blocks, v < 41 ? 0x02 : input_blocks_encode(1, 2, 1)); SET(i2s_mck_multiplier, 1); SET(i2s_mck_enabled, 1);
        SET(i2s_clock_mode, 1); SET(i2s_clock_pin_mode, 1); SET(adat_input_enabled, 1); SET(adat_input_clock_mode, 1);
        SET(i2s_rx_pin, 0); SET(adat_pin, 9);
        for (int i = 0; i < NUM_PIN_OUTPUTS; i++) { SET(output_types[i], i % (v < 45 ? 2 : 3)); p47.output_pwm_levels[i] = 1; }
        old_preset_store(v < 45 ? (void *)&p44 : (void *)&p47, v, 6, area);
        CHECK(preset_old_valid(area, 6) == (v != 40) && !preset_old_valid(area, 5), "V%u: recognised", v);
        area[old_preset_bytes(v) - 1] ^= 1;
        CHECK(!preset_old_valid(area, 6), "V%u: covered to its last byte", v);
        area[old_preset_bytes(v) - 1] ^= 1;
        if (v == 40) continue;

        sound_defaults(&dflt);
        wiring_defaults(&dflt.wiring.record);
        got = dflt;
        preset_old_read(area, &got);
#define P(field)  (*(v < 45 ? &p44.field : &p47.field))
#define EQ(a, b)  (!memcmp(&(a), &(b), sizeof(b)))
#define SAME(name, a, b)  CHECK(EQ(a, b), "V%u: " name, v)
#define SINCE(first, a, b, d)  CHECK(v >= (first) ? EQ(a, b) : EQ(a, d), "V%u: " #a, v)
        for (int c = 0; c < NUM_CHANNELS; c++) {
            SAME("name", got.channel_names.names[c], P(channel_names[c]));
            SAME("delay", got.delays.delay_ms[c], P(delays_ms[c]));
            for (int b = 0; b < MAX_BANDS; b++) {
                SAME("band", got.eq[c][b].type, P(filter_recipes[c][b].type));
                SAME("band", got.eq[c][b].freq, P(filter_recipes[c][b].freq));
                SAME("band", got.eq[c][b].gain_db, P(filter_recipes[c][b].gain_db));
            }
            uint16_t qp, none = 0;
            memcpy(&qp, got.eq[c][0].reserved, 2);
            SINCE(30, qp, P(peq_qp_x512[c][0]), none);
            memcpy(&qp, got.eq[c][1].reserved, 2);
            CHECK(!qp, "V%u: only a Linkwitz Transform has a target Q", v);
        }
        for (int o = 0; o < NUM_OUTPUT_CHANNELS; o++) {
            SAME("output", got.outputs[o], P(matrix_outputs[o]));
            for (int b = 0; b < MAX_XOVER_BANDS; b++) SAME("crossover", got.crossovers[o][b].freq, P(xover_recipes[CH_OUT_1 + o][b].freq));
            for (int i = 0; i < NUM_INPUT_CHANNELS; i++) SAME("crosspoint", got.crosspoints[i][o], P(matrix_crosspoints[i][o]));
            if (v >= 39) {
                SAME("limiter", got.limiter.outputs[o].threshold_db, P(limiter_threshold_db[o]));
                SAME("limiter", got.limiter.outputs[o].release_ms, P(limiter_release_ms[o]));
                SAME("limiter", got.limiter.outputs[o].link_group, P(limiter_link_group[o]));
            }
        }
        for (int i = 0; i < NUM_INPUT_CHANNELS; i++) SAME("preamp", got.preamp.preamp_db[i], P(preamp_db_per_ch[i]));
        SAME("bypass", got.bypass.bypass, P(bypass));
        SAME("loudness", got.loudness.ref_spl, P(loudness_ref_spl));
        CHECK(got.loudness.treble == (P(loudness_treble_off) != 1), "V%u: loudness treble", v);
        SAME("crossfeed", got.crossfeed.custom_feed_db, P(crossfeed_custom_feed_db));
        SINCE(27, got.crossfeed.output_pair_mask, P(crossfeed_output_pair_mask), dflt.crossfeed.output_pair_mask);
        SAME("leveller", got.leveller.gate_threshold_db, P(leveller_gate_threshold_db));
        SINCE(25, got.leveller.apply_mask, P(leveller_apply_mask), dflt.leveller.apply_mask);
        SAME("master volume", got.master_volume.master_volume_db, P(master_volume_db));
        SAME("input", got.input.source, P(input_source));
        CHECK(got.user_volume.user_volume_db == 40 - CENTER_VOLUME_INDEX && got.lg_sound_sync.enabled == 1, "V%u: volume", v);
        SINCE(31, got.psybass.original_db, P(psybass_original_db), dflt.psybass.original_db);
        SINCE(36, got.subharm.boost_db, P(subharm_boost_db), dflt.subharm.boost_db);
        SINCE(37, got.subharm.ceiling_db, P(subharm_ceiling_db), dflt.subharm.ceiling_db);
        SINCE(38, got.tube.trim_db, P(tube_trim_db), dflt.tube.trim_db);
        SINCE(43, got.spatial, P(spatial), dflt.spatial);
        SINCE(44, got.ac3.dialnorm_mode, P(ac3_dialnorm_mode), dflt.ac3.dialnorm_mode);
        SINCE(47, got.tone, p47.tone, dflt.tone);
        const uint16_t have = (1u << NUM_OUTPUT_CHANNELS) - 1u, gone = (uint16_t)~have;
#define MASK(first, a, b_, d)  do { uint16_t b; memcpy(&b, &b_, 2); CHECK((a) == (v < (first) ? (d) : v < 45 ? (uint16_t)(((b) & have) | ((d) & gone)) : (b)), "V%u: " #a, v); } while (0)
        MASK(26, got.loudness.output_mask, P(loudness_output_mask), dflt.loudness.output_mask);
        MASK(31, got.psybass.output_mask, P(psybass_output_mask), dflt.psybass.output_mask);
        MASK(36, got.subharm.output_mask, P(subharm_output_mask), dflt.subharm.output_mask);
        MASK(38, got.tube.output_mask, P(tube_output_mask), dflt.tube.output_mask);
        CHECK(v < 46 ? got.links.entries[0].channels == 0 : EQ(got.links.entries, p47.channel_links), "V%u: links", v);
        if (PICO_RP2350) {
            SINCE(33, got.upmix[0].decorr_pct, P(upmix_decorr_pct), dflt.upmix[0].decorr_pct);
            SINCE(42, got.upmix[1].strength_pct, *(float *)(P(upmix_v2) + 36 + 4), dflt.upmix[1].strength_pct);
        }

        const WiringRecord *w = &got.wiring.record, *d = &dflt.wiring.record;
        for (int i = 0; i < NUM_PIN_OUTPUTS; i++) {
            SAME("pin", w->output_pins[i], P(output_pins[i]));
            CHECK(w->output_types[i] == P(output_types[i]), "V%u: output type", v);
            CHECK(w->output_pins_r[i] == (v < 45 ? pin_pwm_partner(w->output_pins[i], 0xFF) : p47.output_pins_r[i]), "V%u: right pin", v);
            CHECK(w->output_pwm_levels[i] == (v < 45 ? OUTPUT_PWM_LEVEL_DEFAULT : 1), "V%u: quality", v);
        }
        SAME("BCK", w->i2s_bck_pin, P(i2s_bck_pin));
        CHECK(w->i2s_mck_multiplier == 1 && w->i2s_mck_enabled == 1 && w->i2s_rx_pin == d->i2s_rx_pin, "V%u: clocks", v);
        CHECK(w->input_blocks == (v < 24 ? d->input_blocks : v < 41 ? input_blocks_from_legacy(2) : input_blocks_encode(1, 2, 1)), "V%u: inputs", v);
        CHECK(w->i2s_clock_mode == (v >= 28) && w->i2s_clock_pin_mode == (v >= 29) && w->adat_input_enabled == (v >= 32), "V%u: clock modes", v);
        SINCE(35, w->spdif_rx_pin4, P(spdif_rx_pin4), d->spdif_rx_pin4);
        SINCE(23, w->adat_pin, P(adat_pin), d->adat_pin);
    }
}

// In the slot where older firmware left it, until it is saved again.
static void test_old_in_place(void) {
    static OldPresetV47 p;
    static WireBulkParams a, b;
    new_device();
    ask(PRESET_OP_SAVE, 9);
    random_sound(); look(&a);
    memcpy(p.peq_qp_x512, peq_qp_x512, sizeof p.peq_qp_x512);
    for (int c = 0; c < NUM_CHANNELS; c++) {
        memcpy(p.filter_recipes[c], filter_recipes[c], sizeof p.filter_recipes[c]);
        memcpy(p.xover_recipes[c], xover_recipes[c], sizeof p.xover_recipes[c]);
        memcpy(p.channel_names[c], channel_names[c], sizeof p.channel_names[c]);
    }
    WiringRecord w;
    wiring_from_live(&w);
    memcpy(p.output_pins, w.output_pins, NUM_PIN_OUTPUTS);
    p.output_pins[0] = 31;
    p.i2s_bck_pin = w.i2s_bck_pin, p.input_blocks = w.input_blocks, p.adat_input_pin = 0xFF;
    old_preset_store(&p, 47, 5, g_flash + SLOT_SECTOR_OFFSET(5));
    output_setup.count = 1;
    save_policy_changed(REC_WIRING);
    store_list();
    boot();
    CHECK(device_settings.index.slot_occupied == 1u << 9, "the stored list knows no such preset");
    device_settings.index.slot_occupied |= 1u << 5;
    device_settings.index.area[5] = 5;
    device_settings.index.old_recall[5] = PRESET_RECALL_WIRING;
    ask(PRESET_OP_LOAD, 5);
    look(&b);
    CHECK(!memcmp(a.eq, b.eq, sizeof a.eq) && !memcmp(&a.channel_names, &b.channel_names, sizeof a.channel_names), "plays");
    CHECK(wiring_is_own() && output_pins[0] == 31, "on its own wiring");
    CHECK(output_setup.count == 1 && output_setup.on, "with the device's slot count, which it never held");
    ask(PRESET_OP_SAVE, 5);
    CHECK(device_settings.index.area[5] != 5 && device_settings.index.undo_area == 5, "saved elsewhere, the old one kept for undo");
    ask(PRESET_OP_LOAD, 0);
    ask(PRESET_OP_LOAD, 5);
    look(&a);
    CHECK(!memcmp(a.eq, b.eq, sizeof a.eq) && output_pins[0] == 31, "the same preset in the new format");
    ask(PRESET_OP_UNDO, 0);
    look(&a);
    CHECK(!memcmp(a.eq, b.eq, sizeof a.eq) && output_pins[0] == 31, "and undone to the old one");

    // Without the option, the wiring it holds is never the device's.
    ask(PRESET_OP_LOAD, 0);
    const uint8_t pin = output_pins[0];
    CHECK(pin != 31, "the device's pin");
    ask(PRESET_OP_LOAD, 5);
    CHECK(wiring_is_own(), "wiring of its own");
    device_settings.index.old_recall[5] = 0;
    ask(PRESET_OP_LOAD, 5);
    CHECK(!wiring_is_own() && output_pins[0] == pin, "after a preset with its own wiring");
    device_settings.index.old_recall[5] = PRESET_RECALL_INPUT;
    p.input_source = INPUT_SOURCE_I2S;
    p.input_blocks = input_blocks_encode(1, 1, 1);
    old_preset_store(&p, 47, 5, g_flash + SLOT_SECTOR_OFFSET(5));
    CHECK(!i2s_input_enabled, "the device has I2S input off");
    ask(PRESET_OP_LOAD, 5);
    CHECK(i2s_input_enabled && output_pins[0] == pin && active_input_source == INPUT_SOURCE_I2S, "an input that is off is lent");
    spdif_rx_count = 2;
    wiring_device(&w);
    CHECK(w.input_blocks == input_blocks_encode(1, 2, 0), "and an edit beside it does not store that");
}

#if PICO_RP2350
// Installing a UF2 erases the last sector and programs its last page (flash_layout.h).
static void install_uf2(void) {
    memset(g_flash + PICO_FLASH_SIZE_BYTES - FLASH_LAYOUT_SECTOR, 0xFF, FLASH_LAYOUT_SECTOR);
    memset(g_flash + PICO_FLASH_SIZE_BYTES - FLASH_LAYOUT_PAGE, 0xEF, FLASH_LAYOUT_PAGE);
}
// Slot `s` as beta4 may have left it: its preset in the area that an install erases.
static void put_in_wiped_area(uint8_t s) {
    memcpy(g_flash + area_offset(PRESET_AREA_WIPED), preset_area(device_settings.index.area[s]), SLOT_BYTES);
    device_settings.index.area[s] = PRESET_AREA_WIPED;
    save_policy_changed(REC_PRESET_INDEX);
    store_list();
}

static void test_install(void) {
    static WireBulkParams sound[PRESET_SLOTS], a, b;
    static uint8_t image[sizeof g_flash];
    static OldPresetV47 old;
    new_device();
    for (int i = 0; i < 40; i++) {
        const uint8_t s = (uint8_t)(i < PRESET_SLOTS ? i : (int)(rnd() % PRESET_SLOTS));
        random_sound(); look(&sound[s]); ask(PRESET_OP_SAVE, s);
        CHECK(device_settings.index.area[s] != PRESET_AREA_WIPED, "save %d went where an install erases", i);
    }
    install_uf2();
    boot();
    for (uint8_t s = 0; s < PRESET_SLOTS; s++) {
        CHECK(preset_load(s) == PRESET_OK && sounds_like(&sound[s]), "slot %d after an install", s);
    }

    // The preset of every slot moves out at boot, whenever the power fails during it.
    put_in_wiped_area(6);
    memcpy(image, g_flash, sizeof image);
    bool finished = false;
    for (long cut = 0; !finished && cut < 200; cut++) {
        memcpy(g_flash, image, sizeof image);
        sim_reboot();
        memset(&s, 0, sizeof s);
        g_stage_held = true;
        g_cut = cut, g_cut_bytes = (uint32_t)(cut * 53 % 257);
        if (!setjmp(g_power)) { preset_boot_load(); finished = g_cut >= 0; }
        boot();
        CHECK(device_settings.index.area[6] != PRESET_AREA_WIPED, "cut %ld: moved", cut);
        install_uf2();
        boot();
        for (uint8_t s = 0; s < PRESET_SLOTS; s++)
            CHECK(preset_load(s) == PRESET_OK && sounds_like(&sound[s]), "cut %ld: slot %d", cut, s);
    }
    CHECK(finished, "the move ends");

    // An undo copy moves too.
    new_device();
    random_sound(); look(&a); ask(PRESET_OP_SAVE, 2);
    put_in_wiped_area(2);
    random_sound(); ask(PRESET_OP_SAVE, 2);
    store_list();
    boot();
    install_uf2();
    boot();
    ask(PRESET_OP_UNDO, 0);
    ask(PRESET_OP_LOAD, 2);
    CHECK(sounds_like(&a), "the undo survives an install");

    // A preset of older firmware in slot 10 is found again after the list is lost.
    new_device();
    old_preset_store(&old, 47, 9, g_flash + SLOT_SECTOR_OFFSET(9));
    device_settings.index.slot_occupied = 1u << 9;
    device_settings.index.area[9] = 9;
    save_policy_changed(REC_PRESET_INDEX);
    store_list();
    boot();
    CHECK(device_settings.index.area[9] != 9 && preset_load(9) == PRESET_OK, "an old preset moves");
    look(&a);
    install_uf2();
    CHECK(settings_log_erase(), "the settings are lost");
    boot();
    CHECK(device_settings.index.slot_occupied == 1u << 9 && preset_load(9) == PRESET_OK, "and is found");
    look(&b);
    CHECK(same_sound(&a, &b), "unchanged");
}
#endif

// Spec 4.6: a preset whose wiring crashes the device goes back to the one before.
static void test_crash(void) {
    new_device();
    const uint8_t pin = output_pins[0];
    random_sound();
    ask(PRESET_OP_SAVE, 2);
    CHECK(preset_set_recall(PRESET_RECALL_WIRING), "own wiring");
    output_pins[0] = 30;
    ask(PRESET_OP_SAVE, 2);
    boot();
    CHECK(output_pins[0] == 30, "a power cut keeps it");
    output_pins[0] = 29;
    ask(PRESET_OP_SAVE, 2);
    g_watchdog_reset = true;
    boot();
    CHECK(output_pins[0] == 30 && (flags() & SAVE_F_ROLLED_BACK), "the version before");
    boot();
    CHECK(output_pins[0] == 30 && !(flags() & SAVE_F_ROLLED_BACK), "once");
    output_pins[0] = 28;
    name(7, "New"); ask(PRESET_OP_SAVE, 7);
    boot();
    CHECK(!(device_settings.index.slot_occupied & (1u << 7)), "a first save leaves an empty slot");
    ask(PRESET_OP_LOAD, 2);
    ask(PRESET_OP_SAVE, 2);
    save_policy_restarting();
    device_settings.uart.enabled = 1;
    save_policy_changed(REC_UART);
    store_list();
    boot();
    CHECK(!device_settings.uart.enabled && output_pins[0] == 30 && device_settings.index.undo_kind == PRESET_UNDO_SAVE,
          "a crash after another save leaves the preset alone");
    g_watchdog_reset = false;
    CHECK(preset_set_recall(0), "off"); serve();
    CHECK(output_pins[0] == pin, "the device's");
}

// Spec 4.5: a discarded hold puts the stored wiring of the active preset back.
static void test_revert(void) {
    new_device();
    const uint8_t pin = output_pins[0];
    CHECK(preset_set_recall(PRESET_RECALL_WIRING), "own wiring");
    output_pins[0] = 30;
    ask(PRESET_OP_SAVE, 0);
    output_pins[0] = 29;
    preset_wiring_revert(); serve();
    CHECK(wiring_is_own() && output_pins[0] == 30, "an edited pin");
    CHECK(preset_set_recall(PRESET_RECALL_INPUT), "off"); serve();
    CHECK(output_pins[0] == pin, "the device's");
    preset_wiring_revert(); serve();
    CHECK(wiring_is_own() && output_pins[0] == 30 && preset_recall() == (PRESET_RECALL_INPUT | PRESET_RECALL_WIRING), "the option");
    ask(PRESET_OP_LOAD, 4);
    CHECK(preset_set_recall(PRESET_RECALL_WIRING), "on, but not stored");
    output_pins[0] = 28;
    preset_wiring_revert(); serve();
    CHECK(!wiring_is_own() && output_pins[0] == pin && !preset_recall(), "back to the device's");
}

// Reading a preset for its wiring alone leaves the sound that plays.
static void test_wiring_leaves_sound(void) {
    static WireBulkParams a, dflt;
    static OldPresetV44 old;
    static uint8_t area[SLOT_BYTES];
    new_device();
    do random_sound(); while (!g_tone.tilt_db || !g_spatial.width_pct);
    links_defaults(channel_links, false);
    look(&a);
    sound_defaults(&dflt);
    CHECK(sounds_like(&a) && !same_sound(&a, &dflt), "building the defaults");
    CHECK(preset_set_recall(PRESET_RECALL_WIRING), "own wiring");
    ask(PRESET_OP_SAVE, 3);
    store_list();
    boot();
    CHECK(wiring_is_own() && sounds_like(&a), "at power on");
    preset_wiring_revert(); serve();
    CHECK(wiring_is_own() && sounds_like(&a), "after a discarded hold");
    CHECK(preset_set_recall(0), "off"); serve();
    CHECK(!wiring_is_own() && sounds_like(&a), "after the option is switched off");
    preset_wiring_revert(); serve();
    CHECK(sounds_like(&a), "and back on");

    // A preset from before links existed: they follow from its inputs.
    old_preset_store(&old, 39, 3, area);
    preset_old_read(area, &dflt);
    CHECK(dflt.links.entries[0].channels == 3 && !channel_links[0].channels, "reading an old preset");
}

// Names given during a hold are stored with their presets, so a discard keeps the two together.
static void test_hold_names(void) {
    new_device();
    name(2, "Old"); ask(PRESET_OP_SAVE, 2);
    store_list();
    save_policy_hold(SAVE_HOLD_BEGIN);
    name(2, "New"); ask(PRESET_OP_SAVE, 2);
    save_policy_hold(SAVE_HOLD_DISCARD);
    settings_reload(REC_PRESET_NAMES);
    save_policy_discarded();
    CHECK(!strcmp(device_settings.preset_names[2], "New"), "after a discard: %s", device_settings.preset_names[2]);
    boot();
    CHECK(!strcmp(device_settings.preset_names[2], "New"), "after a restart: %s", device_settings.preset_names[2]);
}

// ---- Records of other firmware ----

static void test_other_records(void) {
    static WireBulkParams a;
    static uint32_t page[FLASH_LAYOUT_PAGE / 4];
    new_device();
    ask(PRESET_OP_SAVE, 0);
    // One longer record, one shorter, one of another layout, one nobody knows.
    uint8_t loud[20] = {1, 0, 0x34, 0x12}, tone[8] = {1, 0, 0x78, 0x56}, junk[5] = {9, 9, 9, 9, 9}, bypass[4] = {1};
    const LogRecord list[] = {{SND_LOUDNESS, 1, sizeof loud, loud}, {0x7E, 1, sizeof junk, junk},
                              {SND_BYPASS, 2, sizeof bypass, bypass}, {SND_TONE, 1, sizeof tone, tone}};
    AreaHeader h = {.magic = AREA_MAGIC, .slot = 0, .sequence = 9};
    for (int i = 0; i < 4; i++) h.len = (uint16_t)(h.len + record_bytes(list[i].len));
    h.crc = crc32_update(0, (uint8_t *)&h + CRC_START, sizeof h - CRC_START);
    for (int i = 0; i < 4; i++) h.crc = record_crc(h.crc, &list[i]);
    PageWriter w = {.page = (uint8_t *)page, .offset = area_offset(device_settings.index.area[0])};
    flash_write_begin();
    flash_write_erase(w.offset, SLOT_BYTES);
    page_put(&w, &h, sizeof h);
    for (int i = 0; i < 4; i++) record_put(&w, &list[i]);
    page_flush(&w);
    flash_write_end();
    CHECK(preset_load(0) == PRESET_OK, "loads");
    look(&a);
    CHECK(a.loudness.enabled == 1 && a.loudness.output_mask == 0x1234, "a longer record gives what is known");
    CHECK(a.tone.enabled == 1 && a.tone.output_mask == 0x5678 && a.tone.tilt_db == 0, "a shorter one leaves the default");
    CHECK(!a.bypass.bypass, "another layout reads as the default");
}

static void test_erase(void) {
    static WireBulkParams a;
    new_device();
    random_sound(); look(&a);
    name(3, "Keep"); ask(PRESET_OP_SAVE, 3);
    strcpy(device_settings.board_name, "Lounge");
    save_policy_changed(REC_BOARD_NAME);
    store_list();
    settings_erase();
    boot();
    CHECK(!device_settings.board_name[0] && !strcmp(device_settings.preset_names[3], "Keep"), "device settings alone");
    ask(PRESET_OP_LOAD, 3);
    CHECK(sounds_like(&a), "the presets stay");
    strcpy(device_settings.board_name, "Lounge");
    save_policy_changed(REC_BOARD_NAME);
    store_list();
    presets_erase();
    boot();
    CHECK(!strcmp(device_settings.board_name, "Lounge") && !device_settings.index.slot_occupied &&
          !device_settings.preset_names[3][0] && !sounds_like(&a) && !(flags() & SAVE_F_LIST_REBUILT), "presets alone");
}

int main(void) {
    test_records();
    test_round_trip();
    test_undo();
    test_power_cuts();
    test_rebuild();
    test_options();
    test_queue();
    test_bulk();
    test_old_presets();
    test_old_in_place();
#if PICO_RP2350
    test_install();
#endif
    test_crash();
    test_revert();
    test_wiring_leaves_sound();
    test_hold_names();
    test_other_records();
    test_erase();
    printf("preset_store_test (RP%s): %d checks, %d failed: %s\n", PICO_RP2350 ? "2350" : "2040", g_checks, g_fail,
           g_fail ? "FAIL" : "PASS");
    return g_fail != 0;
}
