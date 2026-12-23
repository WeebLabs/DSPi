// Host test of OUTPUT.SLOT_COUNT and OUTPUT.ENABLE with the real handlers (vc_page_output.c) and
// pin rules (vc_pins.c, pwm_slot_check.c). Spec: Documentation/Features/output_count_spec.md.
#include <stdio.h>
#include <string.h>
#include "vc_page_output.c"

static unsigned s_checks, s_fails;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); puts(""); } } while (0)

// ---- The device around them ----

OutputSetup output_setup;
uint8_t output_types[NUM_SPDIF_INSTANCES], output_pwm_levels[NUM_SPDIF_INSTANCES];
uint8_t output_pins[NUM_PIN_OUTPUTS], output_pins_r[NUM_PIN_OUTPUTS];
volatile uint8_t output_type_change_mask, pending_output_types[NUM_SPDIF_INSTANCES], output_pin_change_mask;
volatile bool output_block_change_pending;
volatile uint8_t pending_output_count, pending_output_on, pwm_level_change_mask, pending_pwm_levels[NUM_SPDIF_INSTANCES];
volatile uint8_t active_input_source, pending_input_source, pending_i2s_clock_mode;
volatile bool input_source_change_pending, i2s_clock_mode_change_pending, spdif_rx_pin_change_pending;
volatile bool i2s_input_restart_pending, adat_input_restart_pending;
bool dac_hw_mute_set_pending;
DacHwMuteConfig dac_hw_mute_set_val;
uint8_t spdif_rx_pin, spdif_rx_pin_ext[SPDIF_RX_NUM_INPUTS - 1], spdif_rx_enabled, spdif_rx_count;
uint8_t i2s_input_enabled, i2s_rx_pin[I2S_RX_MAX_PAIRS], i2s_input_channels, i2s_clock_mode;
uint8_t i2s_clock_pin_mode, i2s_bck_pin_slave, i2s_bck_pin, i2s_mck_pin;
bool i2s_mck_enabled;
uint8_t adat_input_enabled, adat_input_pin;
uint32_t output_rate_hz;
static uint8_t g_adat_on, g_adat_pin, g_latency_flags;
static unsigned g_renames, g_notified_offset;
static uint8_t g_notified;

bool adat_output_config_enabled(void) { return g_adat_on; }
uint8_t adat_output_pin(void) { return g_adat_pin; }
uint8_t adat_output_hw_pin(void) { return g_adat_on ? g_adat_pin : 0xFF; }
void adat_output_set_config(bool on, uint8_t pin) { g_adat_on = on, g_adat_pin = pin; }
uint8_t i2s_input_live_bck_pin(void) { return 0xFF; }
uint8_t i2s_outputs_live_bck_pin(void) {
    for (int i = 0; i < NUM_SPDIF_INSTANCES; i++) if (output_types[i] == OUTPUT_TYPE_I2S) return i2s_bck_pin;
    return 0xFF;
}
bool uart_ctrl_live_config(UartCtrlConfig *c) { *c = (UartCtrlConfig){.tx_pin = 0xFF, .rx_pin = 0xFF}; return false; }
bool i2c_ctrl_live_config(I2cCtrlConfig *c) { *c = (I2cCtrlConfig){.sda_pin = 0xFF, .scl_pin = 0xFF}; return false; }
void dac_hw_mute_get_config(DacHwMuteConfig *c) { *c = (DacHwMuteConfig){.pin = DAC_HW_MUTE_PIN_NONE}; }
bool dac_hw_mute_owns_pin(uint8_t p) { (void)p; return false; }
void control_surfaces_add_pin_claims(PinState *st) { (void)st; }
uint8_t output_latency_selected(void) { return 1; }
const OutputLatencyOption *output_latency_find(uint8_t id) {
    static OutputLatencyOption o;
    (void)id;
    o.flags = g_latency_flags;
    return &o;
}
int audio_pwm_pin_pair_slice(uint l, uint r) {
    return l < 30 && r < 30 && l != r && (l & 1u) != (r & 1u) && ((l >> 1) & 7u) == ((r >> 1) & 7u) ? (int)((l >> 1) & 7u) : -1;
}
bool audio_pwm_rate_params(uint32_t f, uint32_t *k, uint32_t *top) { *k = *top = 1; return f == 48000; }
void output_default_names_follow(const uint8_t a[], const uint8_t b[]) { g_renames += memcmp(a, b, NUM_SPDIF_INSTANCES) != 0; }
void notify_param_write(uint16_t off, uint16_t len, const void *v) { (void)len; g_notified_offset = off; g_notified = *(const uint8_t *)v; }

// What the main loop makes of the queued changes.
static void main_loop(void) {
    output_setup = output_setup_eventual();
    output_type_change_mask = output_pin_change_mask = 0;
    output_block_change_pending = false;
    for (uint8_t i = 0; i < NUM_SPDIF_INSTANCES; i++) output_types[i] = output_slot_runs(&output_setup, i);
}

static void new_device(void) {
    output_type_change_mask = 0, output_block_change_pending = false;
    memset(&output_setup, 0, sizeof output_setup);
    output_setup.count = NUM_SPDIF_INSTANCES, output_setup.on = 1;
    memcpy(output_pins, default_output_pins, sizeof output_pins);
    for (int i = 0; i < NUM_PIN_OUTPUTS; i++) output_pins_r[i] = output_pins[i] ^ 1u;
    spdif_rx_pin = PICO_SPDIF_RX_PIN_DEFAULT, spdif_rx_enabled = 0, spdif_rx_count = 1;
    for (int i = 0; i < SPDIF_RX_NUM_INPUTS - 1; i++) spdif_rx_pin_ext[i] = (uint8_t)(20 + i);
    for (int i = 0; i < I2S_RX_MAX_PAIRS; i++) i2s_rx_pin[i] = (uint8_t)(1 + i);
    i2s_input_enabled = 0, i2s_input_channels = 2, i2s_bck_pin = PICO_I2S_BCK_PIN, i2s_bck_pin_slave = PICO_I2S_BCK_PIN_SLAVE;
    i2s_mck_pin = PICO_I2S_MCK_PIN, i2s_mck_enabled = false;
    g_adat_on = 0, g_adat_pin = 12, adat_input_enabled = 0, adat_input_pin = 0xFF;
    output_rate_hz = 48000, g_latency_flags = 0;
    main_loop();
}

static VcResult set(VcHandler h, uint16_t addr, uint8_t v) {
    VcCtx c = {.addr = addr, .in = &v, .in_len = 1};
    return h(&c);
}
static uint8_t get(VcHandler h, uint16_t addr) {
    uint8_t v = 0;
    VcCtx c = {.addr = addr, .out = &v, .out_cap = 1};
    (void)h(&c);
    return v;
}
#define COUNT(v)     set(output_slot_count_set, 0, v)
#define TYPE(i, v)   set(output_type_set, i, v)
#define PIN(i, v)    set(output_pin_set, i, v)
static bool queued(void) { return output_block_change_pending || output_type_change_mask || output_pin_change_mask; }

static void test_count(void) {
    new_device();
    CHECK(COUNT(0) == VC_ERR_VALUE && COUNT(NUM_SPDIF_INSTANCES + 1) == VC_ERR_VALUE && !queued(), "out of range");
    CHECK(COUNT(NUM_SPDIF_INSTANCES) == VC_OK && !queued(), "no change restarts nothing");
    CHECK(COUNT(1) == VC_OK && get(output_slot_count_get, 0) == NUM_SPDIF_INSTANCES, "live until it is done");
    CHECK(g_notified_offset == offsetof(WireBulkParams, wiring.record.output_block) && g_notified == 1, "hosts are told");
    CHECK(pin_fn_in_use(pin_state_live(), PIN_FN_OUTPUT, 1), "the pin is held until then");
    main_loop();
    CHECK(get(output_slot_count_get, 0) == 1 && output_types[0] == OUTPUT_TYPE_SPDIF && output_types[1] == OUTPUT_TYPE_NONE, "one slot");
    CHECK(!pin_fn_in_use(pin_state_live(), PIN_FN_OUTPUT, 1) && pin_fn_in_use(pin_state_live(), PIN_FN_OUTPUT, 0), "its pin is free");

    // A slot not in use only stores.
    g_renames = 0;
    CHECK(TYPE(1, OUTPUT_TYPE_I2S) == VC_OK && PIN(1, 6) == VC_OK && !queued(), "nothing restarts");
    CHECK(get(output_type_get, 1) == OUTPUT_TYPE_I2S && get(output_pin_get, 1) == 6 && g_renames == 1, "but it is stored");
    CHECK(TYPE(1, OUTPUT_TYPE_COUNT) == VC_ERR_VALUE && PIN(1, 24) == VC_ERR_PIN_INVALID, "validity still counts");
    CHECK(!pin_fn_in_use(pin_state_live(), PIN_FN_I2S_CLK, 0), "a stopped I2S slot holds no clocks");
    CHECK(COUNT(2) == VC_ERR_PIN_IN_USE && !queued(), "slot 1 has the pin");
    CHECK(PIN(1, 10) == VC_OK && COUNT(2) == VC_OK, "moved away");
    main_loop();
    CHECK(output_types[1] == OUTPUT_TYPE_I2S && pin_fn_in_use(pin_state_live(), PIN_FN_I2S_CLK, 0), "it starts as stored");

    // The clock pair is claimed as well.
    CHECK(COUNT(1) == VC_OK, "stop");
    main_loop();
    CHECK(PIN(0, i2s_bck_pin) == VC_OK, "a free clock pin");
    main_loop();
    CHECK(COUNT(2) == VC_ERR_PIN_IN_USE, "which the I2S slot needs");
}

static void test_pwm(void) {
    new_device();
    CHECK(TYPE(0, OUTPUT_TYPE_PWM) == VC_ERR_PIN_IN_USE, "slot 2 has the right pin");
    CHECK(COUNT(1) == VC_OK, "stop slot 2");
    main_loop();
    CHECK(TYPE(0, OUTPUT_TYPE_PWM) == VC_OK, "PWM on the factory pins");
    main_loop();
    CHECK(output_types[0] == OUTPUT_TYPE_PWM && COUNT(2) == VC_ERR_PIN_IN_USE && !queued(), "slot 2 cannot come back");
    CHECK(PIN(1, 10) == VC_OK && TYPE(1, OUTPUT_TYPE_PWM) == VC_OK && !queued(), "slot 2 set up beside it");
    g_latency_flags = OUTPUT_LATENCY_FLAG_NOT_PWM;
    CHECK(COUNT(2) == VC_ERR_STATE, "a latency option without PWM");
    g_latency_flags = 0, output_rate_hz = 44100;
    CHECK(COUNT(2) == VC_ERR_STATE, "a rate without PWM");
    output_rate_hz = 48000, output_pins_r[1] = 13;
    CHECK(COUNT(2) == VC_ERR_PIN_INVALID, "not a pair");
    output_pins_r[1] = 11;
    CHECK(COUNT(2) == VC_OK, "two PWM slots");
    main_loop();
    CHECK(output_types[1] == OUTPUT_TYPE_PWM, "running");
    // Taken back before it happened, whatever a new start would say.
    CHECK(COUNT(1) == VC_OK && output_block_change_pending, "queued");
    g_latency_flags = OUTPUT_LATENCY_FLAG_NOT_PWM;
    CHECK(COUNT(2) == VC_OK, "taken back");
    main_loop();
    CHECK(output_types[1] == OUTPUT_TYPE_PWM && output_setup.count == 2, "as it was");
}

// Changes queued on top of each other.
static void test_queue(void) {
    new_device();
    CHECK(COUNT(1) == VC_OK && TYPE(1, OUTPUT_TYPE_I2S) == VC_OK && (output_type_change_mask & 2), "a slot about to stop");
    CHECK(PIN(1, 11) == VC_OK, "and its pin");
    main_loop();
    CHECK(output_types[1] == OUTPUT_TYPE_NONE && output_setup.types[1] == OUTPUT_TYPE_I2S && output_pins[1] == 11, "stopped, both stored");
    CHECK(COUNT(2) == VC_OK && TYPE(1, OUTPUT_TYPE_SPDIF) == VC_OK, "a slot about to start");
    main_loop();
    CHECK(output_types[1] == OUTPUT_TYPE_SPDIF, "starts as the last type asked for");
    CHECK(COUNT(1) == VC_OK, "stop");
    main_loop();
    CHECK(COUNT(2) == VC_OK && PIN(1, 6) == VC_ERR_PIN_IN_USE, "about to start: its pin is judged");
}

#if PICO_RP2350
#define ENABLE(v)    set(output_enable_set, 0, v)
static void test_switch(void) {
    new_device();
    CHECK(ENABLE(2) == VC_ERR_VALUE && ENABLE(1) == VC_OK && !queued(), "values");
    CHECK(TYPE(0, OUTPUT_TYPE_I2S) == VC_OK, "slot 1 as I2S");
    main_loop();
    CHECK(ENABLE(0) == VC_OK && g_notified == (4 | OUTPUT_BLOCK_OFF) && get(output_enable_get, 0) == 1, "off is queued");
    main_loop();
    CHECK(output_types[0] == OUTPUT_TYPE_SPDIF && output_types[1] == OUTPUT_TYPE_NONE && output_types[3] == OUTPUT_TYPE_NONE, "slot 1 runs on");
    CHECK(get(output_enable_get, 0) == 0 && get(output_type_get, 0) == OUTPUT_TYPE_I2S, "and still reads as I2S");
    const PinState *st = pin_state_live();
    for (uint8_t i = 0; i < 4; i++) CHECK(!pin_fn_in_use(st, PIN_FN_OUTPUT, i), "pin %u is free", i);
    CHECK(!pin_fn_in_use(st, PIN_FN_I2S_CLK, 0), "and the clocks");

    // ADAT takes slot 1's pin.
    CHECK(set(output_adat_tx_pin_set, 0, 6) == VC_OK && set(output_adat_tx_enable_set, 0, 1) == VC_OK, "ADAT on GPIO 6");
    CHECK(ENABLE(1) == VC_ERR_PIN_IN_USE && !queued(), "all or nothing");
    CHECK(COUNT(2) == VC_OK && !queued() && get(output_slot_count_get, 0) == 2, "the count is only stored");
    CHECK(TYPE(0, OUTPUT_TYPE_SPDIF) == VC_OK && PIN(0, 10) == VC_OK && !queued(), "slot 1 edited while off");
    CHECK(ENABLE(1) == VC_OK, "on again");
    main_loop();
    CHECK(output_types[0] == OUTPUT_TYPE_SPDIF && output_types[1] == OUTPUT_TYPE_SPDIF && output_types[2] == OUTPUT_TYPE_NONE, "two slots");
    CHECK(set(output_adat_tx_pin_set, 0, 10) == VC_ERR_PIN_IN_USE, "slot 1 has it now");

    // Off and on before the main loop looks; a count while off is pending.
    CHECK(ENABLE(0) == VC_OK && COUNT(4) == VC_OK && ENABLE(1) == VC_OK, "in one go");
    main_loop();
    CHECK(output_setup.on && output_setup.count == 4 && output_types[3] == OUTPUT_TYPE_SPDIF, "the last of each");
}
#endif

int main(void) {
    test_count();
    test_pwm();
    test_queue();
#if PICO_RP2350
    test_switch();
#endif
    printf("output_block_test (%s): %u checks, %u failed: %s\n", PICO_RP2350 ? "RP2350" : "RP2040", s_checks, s_fails, s_fails ? "FAIL" : "PASS");
    return s_fails != 0;
}
