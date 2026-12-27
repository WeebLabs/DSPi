/*
 * output_pins_test.c: moves of output data pins, in every order one batch can hold them.
 * run.sh cuts process_pin_changes() and its helpers out of main.c; pads and the libraries are fakes.
 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef unsigned uint;
typedef int gpio_function_t;
enum { OUTPUT_TYPE_SPDIF, OUTPUT_TYPE_I2S, OUTPUT_TYPE_PWM, OUTPUT_TYPE_NONE };
#define NUM_SPDIF_INSTANCES (PICO_RP2350 ? 4 : 2)
#define AUDIO_SPDIF_PIN_NONE 0xFFu
#define PICO_AUDIO_SPDIF_PIO 0
#define PRESET_MUTE_SAMPLES 0
#define SPDIF_INPUT_INACTIVE 0
#define GPIO_IN 0
#define GPIO_FUNC_PWM 4
#define GPIO_FUNC_NULL 31
#define PIO_FUNC 6
#define N NUM_SPDIF_INSTANCES

typedef struct { void *ring; uint pin; } audio_spdif_instance_t;
typedef struct { void *ring; uint data_pin; } audio_i2s_instance_t;
typedef struct { void *ring; uint8_t pin_l, pin_r; } audio_pwm_instance_t;
typedef struct { uint8_t on, count; } OutputSetup;

static int func[30];
uint8_t output_types[4], output_pins[4], output_pins_r[4];
static audio_spdif_instance_t sp[4];
static audio_i2s_instance_t i2[4];
static audio_pwm_instance_t pw[4];
audio_spdif_instance_t *spdif_instance_ptrs[4] = {&sp[0], &sp[1], &sp[2], &sp[3]};
audio_i2s_instance_t *i2s_instance_ptrs[4] = {&i2[0], &i2[1], &i2[2], &i2[3]};
static audio_pwm_instance_t *pwm_instance_ptrs[4] = {&pw[0], &pw[1], &pw[2], &pw[3]};
static OutputSetup output_setup;
static uint32_t output_rate_hz;
static int active_input_source, g_restarts, g_setups, g_notes;
static uint8_t g_ramped;
static bool spdif_prefilling, input_source_change_pending;
static uint8_t g_refuse;   // the pin no PWM pair may start on

static bool output_slot_used(const OutputSetup *s, uint8_t i) { return s->on && i < s->count; }
static int gpio_get_function(uint p) { assert(p < 30); return func[p]; }
static void gpio_set_function(uint p, int f) { assert(p < 30); func[p] = f; }
static void gpio_set_dir(uint p, int d) { (void)p, (void)d; }
static int pio_get_instance(int i) { return i; }
static int pio_get_funcsel(int p) { return PIO_FUNC + p; }
static uint32_t save_and_disable_interrupts(void) { return 0; }
static void restore_interrupts(uint32_t f) { (void)f; }
static void pwm_ramp_down_serviced(uint8_t m) { g_ramped = m; }
static void usb_audio_drain_ring(void) {}
static void prepare_pipeline_reset(int n) { (void)n; }
static bool input_source_is_spdif(int s) { return s == 1; }
static int spdif_input_get_state(void) { return 0; }
static void spdif_input_suspend(void) {}
static void spdif_input_start(void) {}
#define WL_PREFILL_CLEAR() ((void)0)
static void drain_and_disable_outputs(void) {}
static void complete_pipeline_reset(void) { g_restarts++; }
static void notify_slot_pins(int i) { (void)i; g_notes++; }
static void audio_pwm_quiesce(audio_pwm_instance_t *p) { (void)p; }
static bool pwm_slot_pins_valid(int i, const uint8_t *t, const uint8_t *l, const uint8_t *r, uint32_t hz) {
    (void)hz;
    for (int j = 0; j < N; j++)
        if (j != i && t[j] == OUTPUT_TYPE_PWM && l[j] >> 1 == l[i] >> 1) return false;
    return l[i] != g_refuse && (l[i] ^ 1) == r[i];
}
static void claim(uint pin, int f) {
    assert(func[pin] == GPIO_FUNC_NULL);   // two owners would fight over the pad
    func[pin] = f;
}
static void audio_spdif_attach_pin(audio_spdif_instance_t *i, uint p) { claim(p, PIO_FUNC); i->pin = p; }
static void audio_i2s_attach_data_pin(audio_i2s_instance_t *i, uint p) { claim(p, PIO_FUNC); i->data_pin = p; }
static bool audio_pwm_attach_pins(audio_pwm_instance_t *i, uint l, uint r) {
    claim(l, GPIO_FUNC_PWM), claim(r, GPIO_FUNC_PWM);
    i->pin_l = (uint8_t)l, i->pin_r = (uint8_t)r;
    return true;
}
static bool pwm_slot_setup(int i) {
    pw[i].ring = pw;
    g_setups++;
    return audio_pwm_attach_pins(&pw[i], output_pins[i], output_pins_r[i]);
}
#define printf(...) ((void)0)
#include "pin_moves.inc"
#undef printf

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL line %d: ", __LINE__); \
                           printf(__VA_ARGS__); printf("\n"); } } while (0)

static void start(const uint8_t *types, const uint8_t *pins) {
    for (int p = 0; p < 30; p++) func[p] = GPIO_FUNC_NULL;
    memset(sp, 0, sizeof sp), memset(i2, 0, sizeof i2), memset(pw, 0, sizeof pw);
    output_setup = (OutputSetup){1, N};
    g_refuse = 0xFF;
    g_restarts = g_setups = g_notes = 0;
    for (int i = 0; i < N; i++) {
        output_types[i] = types[i];
        output_pins[i] = pins[i];
        output_pins_r[i] = pins[i] ^ 1;
        if (types[i] == OUTPUT_TYPE_SPDIF) sp[i].ring = sp, audio_spdif_attach_pin(&sp[i], pins[i]);
        else if (types[i] == OUTPUT_TYPE_I2S) i2[i].ring = i2, audio_i2s_attach_data_pin(&i2[i], pins[i]);
        else pw[i].ring = pw, audio_pwm_attach_pins(&pw[i], pins[i], pins[i] ^ 1);
    }
}
// Every slot drives its own pin and nothing else is driven.
static void check_pads(const char *what) {
    int want[30];
    for (int p = 0; p < 30; p++) want[p] = GPIO_FUNC_NULL;
    for (int i = 0; i < N; i++) {
        if (!output_slot_used(&output_setup, (uint8_t)i)) continue;
        bool pwm = output_types[i] == OUTPUT_TYPE_PWM;
        want[output_pins[i]] = pwm ? GPIO_FUNC_PWM : PIO_FUNC;
        if (pwm) want[output_pins_r[i]] = GPIO_FUNC_PWM;
        CHECK(live_slot_data_pin(i) == output_pins[i], "%s: slot %d on %d, set to %d", what, i, live_slot_data_pin(i), output_pins[i]);
    }
    for (int p = 0; p < 30; p++) CHECK(func[p] == want[p], "%s: GPIO %d has function %d, not %d", what, p, func[p], want[p]);
    CHECK(g_restarts == 1, "%s: %d restarts", what, g_restarts);
}

int main(void) {
    // Every assignment of the slots to a few pins, from each mix of types, with every flag mask: slots
    // move in chains, swaps and rings, and one whose flag came late still lets go of its pin.
    static const uint8_t from[4] = {6, 10, 14, 18}, spot[5] = {6, 10, 14, 18, 20};
    int types_n = 1, pins_n = 1;
    for (int i = 0; i < N; i++) types_n *= 3, pins_n *= 5;
    for (int t = 0; t < types_n; t++)
        for (int v = 0; v < pins_n; v++) {
            uint8_t ty[4], to[4];
            bool clash = false;
            for (int i = 0, a = t, b = v; i < N; i++, a /= 3, b /= 5) {
                ty[i] = (uint8_t)(a % 3), to[i] = spot[b % 5];
                for (int j = 0; j < i; j++) clash |= to[j] == to[i];
            }
            if (clash) continue;
            for (int mask = 1; mask < 1 << N; mask++) {
                start(ty, from);
                for (int i = 0; i < N; i++) output_pins[i] = to[i], output_pins_r[i] = to[i] ^ 1;
                process_pin_changes((uint8_t)mask);
                check_pads("moves");
            }
        }

    // A pin something else took meanwhile is left alone.
    const uint8_t all_sp[4] = {0};
    start(all_sp, from);
    func[6] = 5;
    output_pins[0] = 20;
    process_pin_changes(1);
    CHECK(func[6] == 5 && func[20] == PIO_FUNC, "a pad with another owner");

    // A slot not in use claims nothing, and takes its pin when it starts.
    start(all_sp, from);
    output_setup.count = 1, sp[1].ring = NULL, func[10] = GPIO_FUNC_NULL;
    output_pins[1] = 20;
    process_pin_changes(2);
    CHECK(func[20] == GPIO_FUNC_NULL && !sp[1].ring, "a stopped slot");
    start(all_sp, from);
    output_setup.on = 0, sp[0].pin = AUDIO_SPDIF_PIN_NONE, func[6] = GPIO_FUNC_NULL;
    process_pin_changes(1);
    CHECK(func[6] == GPIO_FUNC_NULL && sp[0].pin == AUDIO_SPDIF_PIN_NONE, "slot 0 running with no pin");

    // PWM: a refused pair stays where it is and the host is told; a slot whose setup failed retries.
    const uint8_t one_pwm[4] = {OUTPUT_TYPE_PWM};
    start(one_pwm, from);
    g_refuse = 20;
    output_pins[0] = 20, output_pins_r[0] = 21;
    process_pin_changes(1);
    CHECK(g_ramped == 1 && g_notes == 1 && output_pins[0] == 6 && output_pins_r[0] == 7, "a refused pair goes back");
    check_pads("refused");
    // Slots that wanted the pins of a refused pair stay as well, whichever is checked first.
    const uint8_t two_pwm[4] = {OUTPUT_TYPE_PWM, OUTPUT_TYPE_PWM};
    for (int k = 0; k < 2; k++) {
        start(two_pwm, from);
        g_refuse = 20;
        output_pins[k] = 20, output_pins_r[k] = 21;
        output_pins[!k] = from[k], output_pins_r[!k] = from[k] ^ 1;
        process_pin_changes(3);
        CHECK(g_notes == 2 && output_pins[0] == from[0] && output_pins[1] == from[1], "both of a refused chain go back");
        check_pads("refused chain");
    }
    start(one_pwm, from);
    pw[0].ring = NULL, func[6] = func[7] = GPIO_FUNC_NULL;
    process_pin_changes(1);
    CHECK(g_setups == 1, "a failed setup retries");
    check_pads("retry");

    printf("output_pins_test (RP%s): %d checks, %d failed: %s\n", PICO_RP2350 ? "2350" : "2040", g_checks, g_fail,
           g_fail ? "FAIL" : "PASS");
    return g_fail != 0;
}
