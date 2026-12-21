/*
 * cs_group_test.c: host checks for untyped Control Surfaces groups.  run.sh pulls the real
 * cs_groups_from_v1, dir_copy_v29_layout, cs_group_resolve and cs_noun_validate_target_ch out of
 * the firmware sources into extract.inc, and builds this once per platform channel count.
 */
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "control_surfaces.h"

// ---- What the extracted firmware code reads -----------------------------------------------------

uint8_t channel_band_counts[NUM_CHANNELS];
static CsGroupConfig s_groups;
static uint8_t s_group_status[CS_MAX_GROUPS];
static CsNounDesc g_nouns[CS_NOUN_COUNT];   // the descriptors each check sets up
#define cs_noun_table g_nouns
uint8_t control_surfaces_slot_type(uint8_t slot) { (void)slot; return CS_TYPE_NONE; }

// Stand-ins for the directory layouts: same member names and order as the firmware's, with the
// group table between an opaque prefix and tail so the copy is checked byte for byte.
typedef struct __attribute__((packed)) {
    uint8_t hdr[12];
    uint8_t startup_mode;
    uint8_t prefix[37];
    uint8_t cs_groups[324];
    uint8_t cs_macros[50];
} PresetDirectory_v29;
typedef struct __attribute__((packed)) {
    uint8_t hdr[12];
    uint8_t startup_mode;
    uint8_t prefix[37];
    CsGroupConfig cs_groups;
    uint8_t cs_macros[50];
} PresetDirectory;
static PresetDirectory dir_cache;

#include "extract.inc"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)

#define IN_ALL   ((1u << NUM_INPUT_CHANNELS) - 1u)
#define OUT_BIT(o) (1u << (NUM_INPUT_CHANNELS + (o)))

static CsGroup_v1 old_group(uint8_t kind, uint32_t mask, const char *name) {
    CsGroup_v1 g;
    memset(&g, 0, sizeof(g));
    g.target_kind = kind;
    g.member_mask = mask;
    strncpy(g.name, name, CS_NAME_LEN - 1);
    return g;
}

static void test_migration(void) {
    CsGroupConfig_v1 v1;
    memset(&v1, 0, sizeof(v1));
    v1.version = 1;
    v1.groups[0] = old_group(CS_TARGET_INPUT_CH, 0x3, "Inputs");
    v1.groups[1] = old_group(CS_TARGET_OUTPUT_CH, 0x3, "Mains");
    v1.groups[2] = old_group(CS_TARGET_DSP_CH, 0x1u | (1u << CH_OUT_1), "Mixed");
    // groups[3] stays empty (kind 0)
    v1.groups[4] = old_group(CS_TARGET_OUTPUT_CH, 1u << NUM_OUTPUT_CHANNELS, "SubOnly");   // pre-V28 sub
    v1.groups[5] = old_group(CS_TARGET_DSP_CH, 0x1u | (1u << NUM_CHANNELS), "InPlusSub");
    v1.groups[6] = old_group(CS_TARGET_INPUT_CH, 1u << NUM_INPUT_CHANNELS, "BadInput");
    v1.groups[7] = old_group(9, 0x1, "BadKind");

    // Build an old data block: prefix bytes, the v1 table, tail bytes.
    PresetDirectory_v29 old;
    for (size_t i = 0; i < sizeof(old); i++) ((uint8_t *)&old)[i] = (uint8_t)(i * 7 + 3);
    memcpy(old.cs_groups, &v1, sizeof(v1));
    memset(&dir_cache, 0xEE, sizeof(dir_cache));
    const uint8_t *src = &old.startup_mode;
    dir_copy_v29_layout(src, sizeof(old) - offsetof(PresetDirectory_v29, startup_mode));

    CHECK(dir_cache.startup_mode == old.startup_mode &&
          memcmp(dir_cache.prefix, old.prefix, sizeof(old.prefix)) == 0, "prefix copied in place");
    CHECK(memcmp(dir_cache.cs_macros, old.cs_macros, sizeof(old.cs_macros)) == 0,
          "tail moved down to the new cs_macros offset");
    const CsGroupConfig *c = &dir_cache.cs_groups;
    CHECK(c->version == CS_GROUP_CONFIG_VERSION, "version %u", c->version);
    CHECK(c->groups[0].member_mask == 0x3 && strcmp(c->groups[0].name, "Inputs") == 0, "input group unchanged");
    CHECK(c->groups[1].member_mask == (OUT_BIT(0) | OUT_BIT(1)) && strcmp(c->groups[1].name, "Mains") == 0,
          "output group shifted past the inputs: 0x%x", c->groups[1].member_mask);
    CHECK(c->groups[2].member_mask == (0x1u | (1u << CH_OUT_1)), "DSP group unchanged");
    CHECK(c->groups[3].member_mask == 0 && c->groups[3].name[0] == 0, "empty group stays empty");
    CHECK(c->groups[4].member_mask == (1u << NUM_CHANNELS), "old output sub lands on bit NUM_CHANNELS");
    CHECK(c->groups[5].member_mask == (0x1u | (1u << NUM_CHANNELS)), "old DSP sub lands on bit NUM_CHANNELS");
    CHECK(c->groups[6].member_mask == 0 && c->groups[6].name[0] == 0, "input group past the inputs empties");
    CHECK(c->groups[7].member_mask == 0 && c->groups[7].name[0] == 0, "unknown kind empties");

    // A V17-length block stops before the group table: only the prefix moves.
    memset(&dir_cache, 0, sizeof(dir_cache));
    dir_copy_v29_layout(src, offsetof(PresetDirectory_v29, cs_groups) - offsetof(PresetDirectory_v29, startup_mode));
    CHECK(dir_cache.cs_groups.version == 0 && dir_cache.cs_macros[0] == 0, "short block leaves the table zero");
}

static void set_group(uint8_t g, uint32_t mask) {
    memset(&s_groups.groups[g], 0, sizeof(CsGroup));
    s_groups.groups[g].member_mask = mask;
    s_group_status[g] = PIN_CONFIG_SUCCESS;
}

static void test_resolver(void) {
    for (int ch = 0; ch < NUM_CHANNELS; ch++) channel_band_counts[ch] = 10;
    cs_noun_table[CS_NOUN_PREAMP].target_kind = CS_TARGET_INPUT_CH;
    cs_noun_table[CS_NOUN_PREAMP].target_count = NUM_INPUT_CHANNELS;
    cs_noun_table[CS_NOUN_OUTPUT_MUTE].target_kind = CS_TARGET_OUTPUT_CH;
    cs_noun_table[CS_NOUN_OUTPUT_MUTE].target_count = NUM_OUTPUT_CHANNELS;
    cs_noun_table[CS_NOUN_CLIP_CH].target_kind = CS_TARGET_DSP_CH;
    cs_noun_table[CS_NOUN_CLIP_CH].target_count = NUM_CHANNELS;
    cs_noun_table[CS_NOUN_FILTER_BYPASS].target_kind = CS_TARGET_DSP_BAND;
    cs_noun_table[CS_NOUN_FILTER_BYPASS].target_count = NUM_CHANNELS;
    cs_noun_table[CS_NOUN_FILTER_GAIN].target_kind = CS_TARGET_DSP_BAND;
    cs_noun_table[CS_NOUN_FILTER_GAIN].target_count = NUM_CHANNELS;
    cs_noun_table[CS_NOUN_AUX].target_kind = CS_TARGET_AUX;
    cs_noun_table[CS_NOUN_AUX].target_count = CS_MAX_BINDINGS;

    const uint32_t ins = 0x3, outs = OUT_BIT(0) | OUT_BIT(1), mixed = ins | outs;
    set_group(0, ins);
    set_group(1, outs);
    set_group(2, mixed);
    set_group(3, 0);

    CHECK(cs_group_resolve(CS_NOUN_PREAMP, 0, 0) == 0x3, "input noun, input group");
    CHECK(cs_group_resolve(CS_NOUN_PREAMP, 0, 1) == 0, "input noun, output group: nothing applies");
    CHECK(cs_group_resolve(CS_NOUN_PREAMP, 0, 2) == 0x3, "input noun, mixed group takes the inputs");
    CHECK(cs_group_resolve(CS_NOUN_OUTPUT_MUTE, 0, 0) == 0, "output noun, input group: nothing applies");
    CHECK(cs_group_resolve(CS_NOUN_OUTPUT_MUTE, 0, 1) == 0x3, "output noun re-bases outputs to 0");
    CHECK(cs_group_resolve(CS_NOUN_OUTPUT_MUTE, 0, 2) == 0x3, "output noun, mixed group takes the outputs");
    CHECK(cs_group_resolve(CS_NOUN_CLIP_CH, 0, 2) == mixed, "DSP noun takes the whole mask");
    CHECK(cs_group_resolve(CS_NOUN_FILTER_BYPASS, 3, 0) == ins, "PEQ band on an input group (the reported case)");
    CHECK(cs_group_resolve(CS_NOUN_FILTER_BYPASS, 3, 2) == mixed, "PEQ band on a mixed group");
    CHECK(cs_group_resolve(CS_NOUN_FILTER_BYPASS, XOVER_BAND_BASE, 2) == outs,
          "crossover band skips the inputs of a mixed group");
    CHECK(cs_group_resolve(CS_NOUN_FILTER_BYPASS, XOVER_BAND_BASE, 0) == 0,
          "crossover band on an input group: nothing applies");
    CHECK(cs_group_resolve(CS_NOUN_FILTER_GAIN, XOVER_BAND_BASE, 2) == 0, "gain has no crossover band");
    CHECK(cs_group_resolve(CS_NOUN_FILTER_BYPASS, 15, 2) == 0, "band past every member");
    channel_band_counts[1] = 2;
    CHECK(cs_group_resolve(CS_NOUN_FILTER_BYPASS, 5, 2) == (mixed & ~0x2u), "member without the band is skipped");
    channel_band_counts[1] = 10;
    CHECK(cs_group_resolve(CS_NOUN_AUX, 0, 2) == 0, "aux nouns are never grouped");
    CHECK(cs_group_resolve(CS_NOUN_CLIP_CH, 0, 3) == 0, "empty group");
    CHECK(cs_group_resolve(CS_NOUN_CLIP_CH, 0, CS_MAX_GROUPS) == 0, "group index out of range");
    s_group_status[2] = CS_STATUS_INVALID_GROUP;
    CHECK(cs_group_resolve(CS_NOUN_CLIP_CH, 0, 2) == 0, "invalid stored group");
    // Display anchor: lowest applicable member in the noun's own space.
    s_group_status[2] = PIN_CONFIG_SUCCESS;
    CHECK(__builtin_ctz(cs_group_resolve(CS_NOUN_OUTPUT_MUTE, 0, 2)) == 0, "output anchor is output 0, not input 0");
}

int main(void) {
    test_migration();
    test_resolver();
    printf("cs_group_test (%d in + %d out): %d checks, %d failed: %s\n", NUM_INPUT_CHANNELS,
           NUM_OUTPUT_CHANNELS, g_checks, g_fail, g_fail ? "FAIL" : "PASS");
    return g_fail != 0;
}
