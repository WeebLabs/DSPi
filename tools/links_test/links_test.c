/*
 * links_test.c: host checks for channel links.  run.sh cuts the setters and the Control Surfaces
 * fan-out out of the firmware; only the live state and the notification sink are stand-ins.
 */
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "channel_links.h"
#include "control_surfaces.h"
#include "bulk_params.h"
#include "matrix_gain.h"
#include "notify.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)
#define NEAR(a, b) (fabsf((a) - (b)) < 1e-3f)

// ---- Live state ----------------------------------------------------------------------------------

float global_preamp_db[NUM_INPUT_CHANNELS];
MatrixMixer matrix_mixer;
float channel_delays_ms[NUM_CHANNELS];
uint8_t channel_band_counts[NUM_CHANNELS];
EqParamPacket filter_recipes[NUM_CHANNELS][MAX_BANDS], xover_recipes[NUM_CHANNELS][MAX_XOVER_BANDS];
uint16_t peq_qp_x512[NUM_CHANNELS][MAX_BANDS];
bool eq_update_pending;
EqParamPacket pending_packet;
uint16_t pending_eq_qp_x512;
static struct { uint32_t freq; } audio_state = { 48000 };
static int g_recomputes;
void dsp_update_delay_samples(float fs) { (void)fs; g_recomputes++; }

static ParamSource g_src;
static struct { uint16_t off; ParamSource src; float v; } g_note[64];
static int g_notes;
void notify_set_source(ParamSource s) { g_src = s; }
ParamSource notify_get_source(void) { return g_src; }
void notify_param_write(uint16_t off, uint16_t size, const void *v) {
    if (g_notes >= 64) return;
    g_note[g_notes].off = off;
    g_note[g_notes].src = g_src;
    if (size == 4) memcpy(&g_note[g_notes].v, v, 4);
    g_notes++;
}
static ParamSource note_src(size_t off) {
    for (int i = g_notes - 1; i >= 0; i--) if (g_note[i].off == off) return g_note[i].src;
    return (ParamSource)255;
}
void update_preamp(uint8_t ch, float db) {
    global_preamp_db[ch] = db;
    notify_param_write((uint16_t)(offsetof(WireBulkParams, preamp.preamp_db) + ch * 4u), 4, &db);
}

#include "apply.inc"

// The band apply of main.c, without the coefficients.
static void eq_pass(void) {
    links_task();
    if (!eq_update_pending) return;
    eq_update_pending = false;
    EqParamPacket p = pending_packet;
    bool x = p.band >= XOVER_BAND_BASE;
    uint16_t m = links_members(p.channel, x ? LINK_S_XOVER : LINK_S_EQ, p.band, NULL);
    for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
        if (!(m & (1u << c))) continue;
        p.channel = c;
        if (x) xover_recipes[c][p.band - XOVER_BAND_BASE] = p;
        else { filter_recipes[c][p.band] = p; peq_qp_x512[c][p.band] = pending_eq_qp_x512; }
    }
}

// ---- Control Surfaces ----------------------------------------------------------------------------

const CsNounDesc cs_noun_table[CS_NOUN_COUNT] = {
    [CS_NOUN_PREAMP]       = { .kind = CS_KIND_CONTINUOUS, .unit = CS_UNIT_DB, .min_q = -24 * 256, .max_q = 24 * 256, .target_kind = CS_TARGET_INPUT_CH },
    [CS_NOUN_OUTPUT_GAIN]  = { .kind = CS_KIND_CONTINUOUS, .unit = CS_UNIT_DB, .min_q = -60 * 256, .max_q = 12 * 256, .target_kind = CS_TARGET_OUTPUT_CH },
    [CS_NOUN_OUTPUT_MUTE]  = { .kind = CS_KIND_BOOL, .target_kind = CS_TARGET_OUTPUT_CH },
    [CS_NOUN_MASTER_VOLUME] = { .kind = CS_KIND_CONTINUOUS, .actions = CS_ACT_BIT(CS_ACT_STEP) },
    [CS_NOUN_CPU_LOAD]     = { .kind = CS_KIND_CONTINUOUS, .actions = CS_ACT_BIT(CS_ACT_IND_ABOVE) },
    [CS_NOUN_LOUDNESS]     = { .kind = CS_KIND_BOOL, .actions = CS_ACT_BIT(CS_ACT_TOGGLE) | CS_ACT_BIT(CS_ACT_SET) },
    [CS_NOUN_MACRO]        = { .kind = CS_KIND_ENUM, .actions = CS_ACT_BIT(CS_ACT_SET) | CS_ACT_BIT(CS_ACT_IND_EQUALS) },
    [CS_NOUN_FILTER_FREQ]  = { .kind = CS_KIND_CONTINUOUS, .unit = CS_UNIT_HZ, .min_q = 20, .max_q = 20000, .target_kind = CS_TARGET_DSP_BAND, .dflags = CS_NDF_DEFERRED },
};
static int g_dispatches;
void cs_display_note_adjust(uint8_t n, uint16_t t, uint8_t i) { (void)n, (void)t, (void)i; }
static int g_uses;
void cs_display_note_use(void) { g_uses++; }
float cs_noun_get(uint8_t noun, uint8_t t, uint8_t index) {
    return noun == CS_NOUN_PREAMP ? global_preamp_db[t] : noun == CS_NOUN_OUTPUT_GAIN ? matrix_mixer.outputs[t].gain_db
         : noun == CS_NOUN_OUTPUT_MUTE ? matrix_mixer.outputs[t].mute : filter_recipes[t][index].freq;
}
bool cs_noun_dispatch(uint8_t noun, uint8_t t, uint8_t index, float v) {
    g_dispatches++;
    if (noun == CS_NOUN_PREAMP) links_set_gain(t, v);
    else if (noun == CS_NOUN_OUTPUT_GAIN) links_set_gain((uint8_t)(CH_OUT_1 + t), v);
    else if (noun == CS_NOUN_OUTPUT_MUTE) links_set_mute(t, v >= 0.5f);
    else {
        if (eq_update_pending) return false;
        pending_packet = filter_recipes[t][index];
        pending_packet.channel = t;
        pending_packet.band = index;
        pending_packet.freq = v;
        eq_update_pending = true;
    }
    return true;
}
typedef struct { bool shadow_active; float shadow; } CsOpState;
static CsDisplayPage g_shown;
static int g_steps, g_presses;
bool cs_display_resolve_current(CsDisplayPage *p) { *p = g_shown; return true; }
bool cs_display_edit_armed(void) { return true; }
const CsDisplayFlash *control_surfaces_display_flash(void) { static const CsDisplayFlash f; return &f; }
uint8_t cs_noun_validate_targets(uint8_t n, uint16_t t, uint8_t i) { (void)n, (void)t, (void)i; return PIN_CONFIG_SUCCESS; }
static void cs_display_page_nav(int dir) { (void)dir; }
static void cs_apply_step(const CsBinding *b, CsOpState *op, int dir, int n) { (void)b, (void)op, (void)dir, (void)n; g_steps++; }
static void cs_button_press(const CsBinding *b, CsOpState *op) { (void)b, (void)op; g_presses++; }
#include "mates.inc"
#include "cs.inc"
static int cs_enum_step(const CsBinding *b, const CsOpState *op, int dir) { (void)b, (void)op, (void)dir; return -1; }

// ---- Tests ---------------------------------------------------------------------------------------

#define O(n) ((uint16_t)(1u << (CH_OUT_1 + (n))))
#define G(n) matrix_mixer.outputs[n].gain_db

static void reset(void) {
    memset(channel_links, 0, sizeof(channel_links));
    memset(&matrix_mixer, 0, sizeof(matrix_mixer));
    memset(global_preamp_db, 0, sizeof(global_preamp_db));
    memset(channel_delays_ms, 0, sizeof(channel_delays_ms));
    memset(filter_recipes, 0, sizeof(filter_recipes));
    memset(xover_recipes, 0, sizeof(xover_recipes));
    for (int c = 0; c < NUM_CHANNELS; c++) channel_band_counts[c] = 10;
    links_match_bands = 0;
    eq_update_pending = false;
    g_notes = g_dispatches = g_recomputes = 0;
    g_src = PARAM_SRC_HOST_SET;
}
static LinkCheck put(uint8_t i, uint16_t ch, uint8_t set, uint8_t keep, uint16_t bands) {
    ChannelLink l = { .channels = ch, .settings = set, .keep = keep, .eq_bands = bands };
    LinkCheck r = links_check(channel_links, i, &l);
    if (r == LINK_OK) channel_links[i] = l;
    return r;
}

static void test_table(void) {
    reset();
    CHECK(put(0, 0x0001, LINK_S_EQ, 0, 1) == LINK_BAD_VALUE, "one channel");
    CHECK(put(0, (uint16_t)(1 | O(0)), LINK_S_EQ, 0, 1) == LINK_BAD_VALUE, "input with output");
    CHECK(put(0, 0x0003, LINK_S_MUTE, 0, 0) == LINK_BAD_VALUE, "mute on inputs");
    CHECK(put(0, 0x0003, LINK_S_EQ, 0, 0) == LINK_BAD_VALUE, "EQ without bands");
    CHECK(put(0, 0x0003, LINK_S_GAIN, 0, 1) == LINK_BAD_VALUE, "bands without EQ");
    CHECK(put(0, 0x0003, LINK_S_GAIN, LINK_S_DELAY, 0) == LINK_BAD_VALUE, "keep on an unshared setting");
    CHECK(put(0, 0x0003, 0, 0, 0) == LINK_BAD_VALUE, "nothing shared");
    CHECK(put(0, O(0) | O(1), LINK_S_OUTPUTS, LINK_S_GAIN, 0x0FFF) == LINK_OK, "output pair");
    CHECK(put(1, O(1) | O(2), LINK_S_GAIN, 0, 0) == LINK_TAKEN, "gain already held");
    CHECK(put(1, O(1) | O(2), LINK_S_EQ, 0, 4) == LINK_TAKEN, "band already held");
    CHECK(put(1, O(2) | O(3), LINK_S_GAIN, 0, 0) == LINK_OK, "other channels");
    CHECK(put(0, O(0) | O(1), LINK_S_EQ, 0, 7) == LINK_OK, "an entry never clashes with itself");
    CHECK(put(2, O(1) | O(2), LINK_S_EQ, 0, 0x38) == LINK_OK, "other bands");
    CHECK(links_members(CH_OUT_1 + 1, LINK_S_EQ, 0, NULL) == (O(0) | O(1)), "band 0 link");
    CHECK(links_members(CH_OUT_1 + 1, LINK_S_EQ, 4, NULL) == (O(1) | O(2)), "band 4 link");
    CHECK(links_members(CH_OUT_1 + 1, LINK_S_EQ, 9, NULL) == O(1), "free band");

    ChannelLink t[MAX_CHANNEL_LINKS];
    memset(t, 0xFF, sizeof(t));
    links_load(t);
    for (int i = 0; i < MAX_CHANNEL_LINKS; i++) CHECK(channel_links[i].channels == 0, "erased flash loads empty");
    memset(t, 0, sizeof(t));
    t[0] = (ChannelLink){ .channels = O(0) | O(1), .settings = LINK_S_GAIN };
    t[3] = (ChannelLink){ .channels = O(1) | O(2), .settings = LINK_S_GAIN };
    links_load(t);
    CHECK(channel_links[0].channels && !channel_links[3].channels, "the first claim wins");
    links_defaults(channel_links, true);
    CHECK(links_check(channel_links, 0, &channel_links[0]) == LINK_OK && channel_links[0].channels == 3, "default link is valid");
}

static void test_follow(void) {
    reset();
    put(0, O(0) | O(1), LINK_S_GAIN | LINK_S_MUTE | LINK_S_DELAY, LINK_S_GAIN | LINK_S_DELAY, 0);
    G(0) = -3; G(1) = -5; G(2) = -1;
    links_set_gain(CH_OUT_1, -1);
    CHECK(NEAR(G(0), -1) && NEAR(G(1), -3) && NEAR(G(2), -1), "moves together: %g %g %g", G(0), G(1), G(2));
    CHECK(note_src(link_out_off(0, offsetof(WireOutputChannel, gain_db))) == PARAM_SRC_HOST_SET, "own write keeps its tag");
    CHECK(note_src(link_out_off(1, offsetof(WireOutputChannel, gain_db))) == PARAM_SRC_INTERNAL, "partner is the firmware's");
    CHECK(g_src == PARAM_SRC_HOST_SET, "tag restored");
    links_set_gain(CH_OUT_1 + 1, 12);
    CHECK(NEAR(G(0), 12) && NEAR(G(1), 10), "stops when the first reaches the top: %g %g", G(0), G(1));
    CHECK(note_src(link_out_off(1, offsetof(WireOutputChannel, gain_db))) == PARAM_SRC_INTERNAL, "limited value reaches its sender");
    links_set_gain(CH_OUT_1 + 1, -80);
    CHECK(NEAR(G(1), -60) && NEAR(G(0), -58), "and the bottom: %g %g", G(0), G(1));
    links_set_mute(1, 1);
    CHECK(matrix_mixer.outputs[0].mute && matrix_mixer.outputs[1].mute && !matrix_mixer.outputs[2].mute, "mute");
    matrix_mixer.outputs[1].delay_ms = 2;
    links_set_delay(0, 1.5f);
    CHECK(NEAR(channel_delays_ms[CH_OUT_1], 1.5f) && NEAR(channel_delays_ms[CH_OUT_1 + 1], 3.5f) && g_recomputes == 1, "delay in one recompute");
    links_set_delay(1, 0);
    CHECK(NEAR(matrix_mixer.outputs[0].delay_ms, 0) && NEAR(matrix_mixer.outputs[1].delay_ms, 2), "delay stops at zero");
    links_follow = 0;
    links_set_gain(CH_OUT_1, -20);
    links_follow = LINK_FOLLOW_ALL;
    CHECK(NEAR(G(0), -20) && NEAR(G(1), -60), "one channel only");
    put(0, O(0) | O(1), LINK_S_GAIN, 0, 0);
    links_set_gain(CH_OUT_1, -7);
    CHECK(G(0) == -7 && G(1) == -7, "identical");
    links_set_gain(CH_OUT_1 + 2, 30);
    CHECK(G(2) == 30, "an unlinked write is untouched");
}

static void test_match(void) {
    reset();
    put(0, O(0) | O(1), LINK_S_EQ | LINK_S_XOVER | LINK_S_MUTE | LINK_S_GAIN, LINK_S_GAIN, 0x0007);
    for (int b = 0; b < 10; b++) filter_recipes[CH_OUT_1][b].freq = 100.0f + (float)b;
    for (int b = 0; b < MAX_XOVER_BANDS; b++) xover_recipes[CH_OUT_1][b].freq = 2000.0f + (float)b;
    peq_qp_x512[CH_OUT_1][1] = 77;
    matrix_mixer.outputs[0].mute = 1;
    G(1) = -4;
    CHECK(links_match(0, CH_OUT_1), "match starts");
    CHECK(!links_match(0, CH_OUT_1), "a second match waits");
    for (int i = 0; i < 10; i++) eq_pass();
    CHECK(filter_recipes[CH_OUT_1 + 1][2].freq == 102 && filter_recipes[CH_OUT_1 + 1][3].freq == 0, "only shared bands copied");
    CHECK(xover_recipes[CH_OUT_1 + 1][3].freq == 2003 && peq_qp_x512[CH_OUT_1 + 1][1] == 77, "crossover and Qp copied");
    CHECK(matrix_mixer.outputs[1].mute == 1 && G(1) == -4, "mute copied, kept gain difference left alone");
    links_match(0, CH_OUT_1);
    ChannelLink none[MAX_CHANNEL_LINKS];
    links_defaults(none, false);
    links_load(none);
    eq_pass();
    CHECK(!links_match_bands && !eq_update_pending, "a new table ends the copy");
}

static CsBinding bind(uint8_t noun, uint16_t targets, uint8_t action) {
    CsBinding b;
    memset(&b, 0, sizeof(b));
    b.noun = noun; b.targets = targets; b.action = action;
    return b;
}

static void test_surfaces(void) {
    reset();
    CsMultiOp mop;
    memset(&mop, 0, sizeof(mop));
    put(0, O(0) | O(1) | O(2), LINK_S_GAIN | LINK_S_MUTE, LINK_S_GAIN, 0);
    G(0) = -10; G(1) = -12; G(2) = -20; G(3) = -5;

    CsBinding step = bind(CS_NOUN_OUTPUT_GAIN, 0xB, CS_ACT_STEP);   // outputs 1, 2 and 4; 3 is linked but not listed
    cs_multi_step(&step, &mop, +1, 2);
    CHECK(g_dispatches == 2, "one write for the link, one for output 4: %d", g_dispatches);
    CHECK(NEAR(G(0), -8) && NEAR(G(1), -10) && NEAR(G(2), -18) && NEAR(G(3), -3), "each moved once: %g %g %g %g", G(0), G(1), G(2), G(3));
    cs_multi_step(&step, &mop, +1, 100);
    CHECK(NEAR(G(0), 12) && NEAR(G(1), 10) && NEAR(G(2), 2) && NEAR(G(3), 12), "limits: %g %g %g %g", G(0), G(1), G(2), G(3));
    cs_multi_step(&step, &mop, -1, 1);
    CHECK(NEAR(G(0), 11) && NEAR(G(3), 12), "the link turns back at once, output 4 keeps its offset: %g %g", G(0), G(3));

    memset(&mop, 0, sizeof(mop));
    G(0) = -10; G(1) = -12; G(2) = -20; G(3) = -5;
    CsBinding set = bind(CS_NOUN_OUTPUT_GAIN, 0xB, CS_ACT_SET);
    set.value = -6 * 256;
    cs_multi_press(&set, &mop);
    CHECK(NEAR(G(0), -5) && NEAR(G(1), -7) && NEAR(G(2), -15) && NEAR(G(3), -6), "Set moves the average: %g %g %g %g", G(0), G(1), G(2), G(3));
    cs_multi_press(&set, &mop);
    CHECK(NEAR(G(0), -5) && NEAR(G(1), -7), "Set twice changes nothing: %g %g", G(0), G(1));

    memset(&mop, 0, sizeof(mop));
    CsBinding pot = bind(CS_NOUN_OUTPUT_GAIN, 0x3, CS_ACT_ADJUST);
    cs_multi_adjust(&pot, &mop, -20);
    CHECK(NEAR(G(0), -19) && NEAR(G(1), -21) && NEAR(G(2), -29), "pot moves the average: %g %g %g", G(0), G(1), G(2));
    pot.flags = CS_FLAG_MATCH_ABS;
    cs_multi_adjust(&pot, &mop, -10);
    CHECK(NEAR(G(0), -10) && NEAR(G(1), -10) && NEAR(G(2), -20), "Match equalises the listed channels: %g %g %g", G(0), G(1), G(2));
    CHECK(links_follow == LINK_FOLLOW_ALL, "follow scope restored");

    memset(&mop, 0, sizeof(mop));
    g_dispatches = 0;
    CsBinding mute = bind(CS_NOUN_OUTPUT_MUTE, 0x7, CS_ACT_TOGGLE);
    cs_multi_press(&mute, &mop);
    CHECK(g_dispatches == 1 && matrix_mixer.outputs[2].mute && !matrix_mixer.outputs[3].mute, "mute toggles the link once");

    reset();
    memset(&mop, 0, sizeof(mop));
    links_defaults(channel_links, true);
    global_preamp_db[1] = -3;
    CsBinding trim = bind(CS_NOUN_PREAMP, 0x3, CS_ACT_STEP);
    cs_multi_step(&trim, &mop, -1, 3);
    CHECK(NEAR(global_preamp_db[0], -3) && NEAR(global_preamp_db[1], -6), "input trim: %g %g", global_preamp_db[0], global_preamp_db[1]);

    memset(&mop, 0, sizeof(mop));
    filter_recipes[0][2].freq = filter_recipes[1][2].freq = 1000;
    CsBinding freq = bind(CS_NOUN_FILTER_FREQ, 0x3, CS_ACT_STEP);
    freq.index = 2;
    cs_multi_step(&freq, &mop, +1, 12);
    eq_pass();
    CHECK(!mop.pend_mask && NEAR(filter_recipes[0][2].freq, 2000) && NEAR(filter_recipes[1][2].freq, 2000),
          "one octave, once: %g %g", filter_recipes[0][2].freq, filter_recipes[1][2].freq);
    channel_links[0].eq_bands &= (uint16_t)~4u;
    g_dispatches = 0;
    cs_multi_step(&freq, &mop, +1, 1);
    CHECK(g_dispatches == 2, "an unlinked band is written per channel");
}

// A knob on the shown value: pages without a step or a toggle ignore it, and it keeps the display awake all the same.
static void test_page_value(void) {
    static const struct { uint8_t noun; int steps, presses; } want[] = {
        {CS_NOUN_MASTER_VOLUME, 1, 0}, {CS_NOUN_LOUDNESS, 0, 1}, {CS_NOUN_CPU_LOAD, 0, 0}, {CS_NOUN_MACRO, 0, 0}};
    for (unsigned i = 0; i < sizeof want / sizeof want[0]; i++) {
        CsBinding knob = bind(CS_NOUN_PAGE_VALUE, 0, CS_ACT_STEP);
        CsOpState op = {0};
        CsMultiOp mop = {0};
        uint32_t key = 0;
        g_shown = (CsDisplayPage){.noun = want[i].noun};
        g_steps = g_presses = g_uses = 0;
        cs_pagevalue_apply(&knob, &op, &mop, &key, 1, 1, CS_ACT_STEP);
        CHECK(g_steps == want[i].steps && g_presses == want[i].presses, "noun %u: %d steps, %d presses", want[i].noun, g_steps, g_presses);
        CHECK(g_uses == 1, "noun %u: the display hears of it %d times", want[i].noun, g_uses);
    }
    // So does a step that finds its end stop (the stub's cs_enum_step()).
    CsBinding mute = bind(CS_NOUN_OUTPUT_MUTE, 0x3, CS_ACT_INC);
    CsMultiOp mop = {0};
    g_uses = 0;
    cs_multi_step(&mute, &mop, +1, 1);
    CHECK(g_uses == 1 && !mop.pend_mask, "an end stop: the display hears of it %d times", g_uses);
}

int main(void) {
    test_table();
    test_follow();
    test_match();
    test_surfaces();
    test_page_value();
    printf("links_test (%d in + %d out): %d checks, %d failed: %s\n", NUM_INPUT_CHANNELS, NUM_OUTPUT_CHANNELS,
           g_checks, g_fail, g_fail ? "FAIL" : "PASS");
    return g_fail != 0;
}
