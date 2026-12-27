/*
 * aux_reload_test.c: what aux outputs come back with after a boot and after a discarded save hold.
 * run.sh cuts the reload out of control_surfaces.c; pins, validation and other types are stubs.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "control_surfaces.h"
#include "settings_records.h"

#define CS_LEVEL_UNKNOWN 0xFF
#define CS_POT_SEED_TICKS 1
#ifndef CS_ADC_PIN_FIRST
#define CS_ADC_PIN_FIRST 26
#endif

typedef struct { uint8_t type, on; uint16_t level; } CsAuxCarry;
typedef struct { int unused; } Op;
typedef struct {
    bool active;
    uint8_t aux_on, sw_stable, sw_candidate, enc_prev, led_lit, led_raw, led_cond;
    uint16_t aux_level, enc_gap, pot_filt, pwm_level;
    int pot_settle;
    uint32_t led_edge_ms;
    Op op;
} CsRuntime;

DeviceSettings device_settings;
static CsFlashConfig s_stored, s_cfg;
static CsRuntime s_rt[CS_MAX_BINDINGS];
static Op s_mop[CS_MAX_BINDINGS];
static CsAuxCarry s_aux_carry[CS_MAX_BINDINGS];
static uint8_t s_slot_status[CS_MAX_BINDINGS], s_ir_op[4], s_ir_mop[4], s_ir_cmd_status[4], s_ir_slot;
static char s_names[CS_MAX_BINDINGS][CS_NAME_LEN];
static struct { uint8_t pin; } s_btn[CS_MAX_BINDINGS];
static struct { uint8_t version; } s_ir;
static bool s_ir_hold;
static int g_saves;

void save_policy_changed(uint8_t tag) { g_saves += tag == REC_AUX_STATES; }
const void *settings_view(uint8_t tag) { return tag == REC_CS_NAMES ? (const void *)s_names : &s_stored; }
static const CsBinding *cs_reverted_binding(uint8_t slot) { return &s_stored.bindings[slot]; }
static bool cs_type_is_aux(uint8_t t) { return t == CS_TYPE_AUX_OUT || t == CS_TYPE_AUX_PWM; }
static uint16_t cs_aux_duty(const CsBinding *b, uint8_t on, uint16_t level) { (void)b; return on ? level : 0; }
static uint8_t cs_validate(const CsBinding *b, uint8_t slot) { (void)b; (void)slot; return PIN_CONFIG_SUCCESS; }
static void cs_claim_pins(uint8_t slot) { s_rt[slot].active = true; }
static void stub(void) {}
#define time_us_64()                       ((uint64_t)0)
#define gpio_get(p)                        0
#define adc_select_input(i)                ((void)0)
#define adc_read()                         0
#define cs_ir_attach(pin, inv)             stub()
#define cs_binding_multi(b)                false
#define cs_multi_momentary_release(b, op)  stub()
#define cs_momentary_release(b, op)        stub()
#define cs_release_pins(slot, b)           stub()
#define cs_revalidate_aux_dependents(s)    stub()
#define cs_reset_macros                    stub
#define cs_load_stored_macros              stub
#define cs_display_reset                   stub
#define cs_display_load_stored             stub
#define cs_load_stored_ir                  stub
#define cs_macro_recount_status            stub
#define cs_bindings_changed                stub
#define cs_auto_load_stored                stub

#include "aux_reload.inc"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)

static void reload(void) {
    s_rl.phase = CS_RL_STASH;
    s_rl.slot = 0;
    while (!cs_reload_unit()) {}
}
static void power_on(void) {
    memset(&s_cfg, 0, sizeof s_cfg);
    memset(s_rt, 0, sizeof s_rt);
    memset(s_aux_carry, 0, sizeof s_aux_carry);
    g_saves = 0;
    reload();
}

int main(void) {
    s_stored.version = CS_CONFIG_VERSION;
    // 2 and 3 return as left, 4 and 5 at their boot fields.
    s_stored.bindings[2] = (CsBinding){.type = CS_TYPE_AUX_OUT, .gpio = {6, 0xFF}, .extras = CS_AUX_X_BOOT_SAVED | CS_AUX_X_BOOT_ON};
    s_stored.bindings[3] = (CsBinding){.type = CS_TYPE_AUX_PWM, .gpio = {8, 0xFF}, .extras = CS_AUX_X_BOOT_SAVED};
    s_stored.bindings[4] = (CsBinding){.type = CS_TYPE_AUX_OUT, .gpio = {9, 0xFF}, .extras = CS_AUX_X_BOOT_ON};
    s_stored.bindings[5] = (CsBinding){.type = CS_TYPE_AUX_PWM, .gpio = {10, 0xFF}, .value = 0x1000};
    device_settings.aux.on = 1u << 3;
    device_settings.aux.level[3] = 0x3200;

    power_on();
    CHECK(!s_rt[2].aux_on, "left off: %d", s_rt[2].aux_on);
    CHECK(s_rt[3].aux_on && s_rt[3].aux_level == 0x3200, "left on at a level: %d 0x%x", s_rt[3].aux_on, s_rt[3].aux_level);
    CHECK(s_rt[4].aux_on && !s_rt[5].aux_on && s_rt[5].aux_level == 0x1000, "boot fields");
    CHECK(device_settings.aux.on == 1u << 3 && device_settings.aux.level[3] == 0x3200 && !g_saves, "nothing to store");

    // A discarded hold leaves live outputs as they are, whatever they would boot to.
    s_rt[2].aux_on = 1, s_rt[3].aux_level = 0x1900, s_rt[4].aux_on = 0, s_rt[5].aux_on = 1;
    reload();
    CHECK(s_rt[2].aux_on && s_rt[3].aux_on && s_rt[3].aux_level == 0x1900, "as-left outputs stay");
    CHECK(!s_rt[4].aux_on && s_rt[5].aux_on, "so do the others");
    CHECK(!g_saves, "and nothing is stored for it");

    // The hold had changed the slot's type: the stored one returns as it was left.
    s_cfg.bindings[3].type = CS_TYPE_AUX_OUT;
    s_rt[3].aux_on = 0, s_rt[3].aux_level = 0;
    reload();
    CHECK(s_rt[3].aux_on && s_rt[3].aux_level == 0x3200, "a slot whose type was changed: 0x%x", s_rt[3].aux_level);

    // An edit of a live slot keeps its value, and the next edit does not inherit it.
    s_rt[4].aux_on = 1;
    CHECK(cs_apply_binding_slot(4, &s_stored.bindings[4]) == PIN_CONFIG_SUCCESS && s_rt[4].aux_on, "same type");
    static const CsBinding none;
    (void)cs_apply_binding_slot(4, &none);
    CsBinding off = s_stored.bindings[4];
    off.extras = 0;
    (void)cs_apply_binding_slot(4, &off);
    CHECK(!s_rt[4].aux_on, "a new output starts at its boot fields");

    printf("aux_reload_test (RP%s): %d checks, %d failed: %s\n", PICO_RP2350 ? "2350" : "2040", g_checks, g_fail,
           g_fail ? "FAIL" : "PASS");
    return g_fail != 0;
}
