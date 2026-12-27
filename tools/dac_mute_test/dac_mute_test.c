// Host test of who holds the DAC hardware mute, with the real dac_hw_mute.c. The rule is in
// Documentation/current_architecture.md "DAC Hardware Mute".
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

static uint64_t g_now = 1000000;
static bool g_level;                     // of the mute pin, low = muted
enum { GPIO_IN, GPIO_OUT };
static uint64_t time_us_64(void) { return g_now; }
static void gpio_init(unsigned p) { (void)p; }
static void gpio_set_dir(unsigned p, int d) { (void)p; (void)d; }
static void gpio_put(unsigned p, bool v) { (void)p; g_level = v; }

#include "dac_hw_mute.c"

static unsigned s_checks, s_fails;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); puts(""); } } while (0)

#define HOLD_MS 20u
#define PASS_US 1000u

static void new_device(uint16_t release_ms) {
    const DacHwMuteConfig c = {.enabled = 1, .active_low = 1, .pin = 16, .hold_ms = HOLD_MS, .release_ms = release_ms};
    dac_hw_mute_init(NULL);
    dac_hw_mute_init(&c);
    (void)dac_hw_mute_gate_dropped();
}

// One main-loop pass up to its handlers. True when an unused mute was let go.
static bool pass(void) {
    g_now += PASS_US;
    const bool dropped = dac_hw_mute_gate_dropped();
    if (dropped) dac_hw_mute_release();      // release_dropped_gate()
    dac_hw_mute_tick();
    return dropped;
}

// A change that waits out the hold, then resets. Its hold is armed once.
static void test_reset(void) {
    new_device(0);
    unsigned passes = 0;
    do { CHECK(!pass(), "a mute still asked for stays"); passes++; } while (!dac_hw_mute_gate() && passes < 100);
    CHECK(passes == HOLD_MS + 1, "the hold runs out on time, not after %u passes", passes);
    dac_hw_mute_assert();                    // prepare_pipeline_reset()
    for (int i = 0; i < 50; i++) CHECK(!pass() && dac_hw_mute_is_asserted(), "an input may wait for lock");
    dac_hw_mute_release();
    CHECK(!dac_hw_mute_is_asserted() && !pass(), "released by the reset alone");
}

// Taken back during the hold, or found to be nothing once it is over.
static void test_abandoned(void) {
    for (unsigned polls = 1; polls <= HOLD_MS + 1; polls += HOLD_MS) {
        new_device(0);
        bool ready = false;
        for (unsigned i = 0; i < polls; i++) { (void)pass(); ready = dac_hw_mute_gate(); }
        CHECK(ready == (polls > HOLD_MS) && dac_hw_mute_is_asserted(), "%u polls", polls);
        CHECK(!pass() && dac_hw_mute_is_asserted(), "the pass after the last request still counts it");
        CHECK(pass() && !dac_hw_mute_is_asserted() && g_level, "then the pin lets go");
        CHECK(!pass(), "once");
        (void)dac_hw_mute_gate();
        CHECK(dac_hw_mute_is_asserted() && !dac_hw_mute_hold_elapsed(), "the next change gets a full hold");
    }
    new_device(5);
    (void)dac_hw_mute_gate();
    (void)pass();
    CHECK(pass() && dac_hw_mute_is_asserted(), "a release time is kept");
    for (int i = 0; i < 5; i++) (void)pass();
    CHECK(!dac_hw_mute_is_asserted(), "and ends");
}

// A request while an input waits for lock must not end that input's mute.
static void test_not_the_owner(void) {
    new_device(0);
    dac_hw_mute_assert();
    for (unsigned i = 0; i < HOLD_MS + 5; i++) { (void)pass(); (void)dac_hw_mute_gate(); }
    for (int i = 0; i < 5; i++) CHECK(!pass() && dac_hw_mute_is_asserted(), "the input still holds it");
    // The input starts to play while the change still waits.
    (void)dac_hw_mute_gate();
    dac_hw_mute_release();
    (void)dac_hw_mute_gate();
    (void)pass();
    CHECK(dac_hw_mute_is_asserted() && pass() && !dac_hw_mute_is_asserted(), "from then on it is the change's own");
}

// A discarded save hold takes the pin off and on again under a reset's mute (device_settings_discard()).
static void test_reconfigured(void) {
    new_device(0);
    dac_hw_mute_assert();
    const DacHwMuteConfig c = {.enabled = 1, .active_low = 1, .pin = 17, .hold_ms = HOLD_MS};
    dac_hw_mute_init(NULL);
    dac_hw_mute_init(&c);
    CHECK(!dac_hw_mute_is_asserted(), "taking the pin off drops the mute");
    dac_hw_mute_assert();
    for (int i = 0; i < 50; i++) CHECK(!pass() && dac_hw_mute_is_asserted() && !g_level, "asserted again it stays");
    dac_hw_mute_release();
    CHECK(!dac_hw_mute_is_asserted() && g_level, "until the reset ends");
}

static void test_disabled(void) {
    dac_hw_mute_init(NULL);
    CHECK(dac_hw_mute_gate() && !dac_hw_mute_is_asserted(), "no hold without a mute pin");
    for (int i = 0; i < 3; i++) (void)pass();
    CHECK(!dac_hw_mute_is_asserted(), "and nothing to release");
}

int main(void) {
    test_reset();
    test_abandoned();
    test_not_the_owner();
    test_reconfigured();
    test_disabled();
    printf("dac_mute_test: %u checks, %u failed: %s\n", s_checks, s_fails, s_fails ? "FAIL" : "PASS");
    return s_fails != 0;
}
