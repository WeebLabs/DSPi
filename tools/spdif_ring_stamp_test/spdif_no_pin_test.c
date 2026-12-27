// Host test: an S/PDIF instance with no pin keeps every counter of one with a pin, touches no
// GPIO, and plays nothing stale when its pin returns. Run: tools/spdif_ring_stamp_test/run.sh
#include <stdio.h>
#include <string.h>
#include "audio_spdif.c"

pio_hw_t g_pio[2];
dma_hw_t g_dma;
uint32_t g_now_us;
int g_sm_pin[4];
unsigned g_gpio_calls;

static uint32_t s_rings[2][RING_WORDS] __attribute__((aligned(RING_BYTES)));
static audio_spdif_instance_t s_with, s_without;
static unsigned s_checks, s_fails;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { if (s_fails++ < 10) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); puts(""); } } } while (0)

static uint32_t rng = 12345u;
static uint32_t rnd(uint32_t n) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng % n; }

static void setup(audio_spdif_instance_t *inst, unsigned i, uint8_t pin) {
    const audio_spdif_config_t c = {.pin = pin, .dma_channel = (uint8_t)i, .dma_reload_channel = (uint8_t)(i + 8),
                                    .pio_sm = (uint8_t)i, .pio = 0, .ring_base = s_rings[i]};
    audio_spdif_setup(inst, 48000, &c);
}

// Both rings are read at the same pace.
static void play(uint32_t words, uint32_t us) {
    g_now_us += us;
    for (unsigned i = 0; i < 2; i++) {
        const uint32_t base = (uint32_t)(uintptr_t)s_rings[i];
        g_dma.ch[i].read_addr = base + ((g_dma.ch[i].read_addr - base + words * 4u) & (RING_BYTES - 1u));
    }
}

static bool same_counters(void) {
    const audio_spdif_instance_t *a = &s_with, *b = &s_without;
    return a->wr_frames == b->wr_frames && a->erased_frames == b->erased_frames && a->consumed_words == b->consumed_words &&
           a->consumed_frames == b->consumed_frames && a->consumed_word_rem == b->consumed_word_rem &&
           a->underrun_frames == b->underrun_frames && a->drop_frames == b->drop_frames &&
           a->snap_produced_frames == b->snap_produced_frames && a->snap_consumed_frames == b->snap_consumed_frames &&
           a->recovery_prewrite_fill_frames == b->recovery_prewrite_fill_frames;
}

static bool is_silence(const uint32_t *ring) {
    static uint32_t want[RING_WORDS];
    spdif_stamp_silence(want, RING_FRAMES, spdif_channel_status, 0, RING_FRAMES);
    return memcmp(ring, want, sizeof want) == 0;
}

int main(void) {
    static int32_t l[RING_FRAMES], r[RING_FRAMES];
    audio_spdif_instance_t *both[2] = {&s_with, &s_without};
    memset(s_rings, 0xA5, sizeof s_rings);
    setup(&s_with, 0, 6);
    const unsigned calls = g_gpio_calls;
    setup(&s_without, 1, AUDIO_SPDIF_PIN_NONE);
    CHECK(g_gpio_calls == calls, "no GPIO is set up");
    CHECK(g_sm_pin[0] == 6 && g_sm_pin[1] == (int)AUDIO_SPDIF_PADLESS_PIO_PIN, "where they drive");
    CHECK(is_silence(s_rings[1]), "no words of another format are left in the ring");
    for (int i = 0; i < 2; i++) audio_spdif_set_enabled(both[i], true);

    static uint32_t before[RING_WORDS];
    memcpy(before, s_rings[1], sizeof before);
    for (int step = 0; step < 300000; step++) {
        const uint32_t n = 1 + rnd(200), what = rnd(100);
        for (uint32_t i = 0; i < n; i++) l[i] = (int32_t)rnd(1u << 24), r[i] = (int32_t)rnd(1u << 24);
        for (int i = 0; i < 2; i++) {
            if (what < 60) audio_spdif_ring_write_s32(both[i], l, r, n);
            else if (what < 75) audio_spdif_ring_write_silence(both[i], n);
            else if (what < 85) audio_spdif_ring_silence_pump(both[i], n);
            else if (what < 90) audio_spdif_ring_skip(both[i], n);
            else if (what == 99) {
                audio_spdif_set_enabled(both[i], false);
                audio_spdif_ring_reset(both[i]);
                audio_spdif_set_enabled(both[i], true);
            }
        }
        // Mostly real time, with an occasional stall of several rings.
        const uint32_t words = what == 98 ? rnd(4 * RING_WORDS) : rnd(260);
        play(words, (uint32_t)((uint64_t)words * 1000000u / 96000u));
        CHECK(audio_spdif_ring_fill_frames(&s_with) == audio_spdif_ring_fill_frames(&s_without), "step %d: fill", step);
        CHECK(same_counters(), "step %d: counters", step);
    }
    CHECK(!memcmp(before, s_rings[1], sizeof before), "nothing is written for a slot nobody hears");

    // The pin comes back as a transition brings it back: stop, attach, reset, start.
    const unsigned idle = g_gpio_calls;
    audio_spdif_set_enabled(&s_without, false);
    audio_spdif_attach_pin(&s_without, AUDIO_SPDIF_PIN_NONE);
    CHECK(g_gpio_calls == idle, "no pin claims no GPIO");
    audio_spdif_attach_pin(&s_without, 9);
    memset(s_rings[1], 0xA5, sizeof s_rings[1]);
    audio_spdif_ring_reset(&s_without);
    CHECK(g_sm_pin[1] == 9 && s_without.pin == 9 && is_silence(s_rings[1]), "a pin again, and silence first");
    audio_spdif_ring_write_s32(&s_without, l, r, 48);
    CHECK(!is_silence(s_rings[1]), "then audio");

    // Losing the pin moves the state machine off the GPIO.
    audio_spdif_attach_pin(&s_without, AUDIO_SPDIF_PIN_NONE);
    CHECK(g_sm_pin[1] == (int)AUDIO_SPDIF_PADLESS_PIO_PIN && s_without.pin == AUDIO_SPDIF_PIN_NONE, "off its GPIO");
    const unsigned gone = g_gpio_calls;
    audio_spdif_teardown(&s_without);
    CHECK(g_gpio_calls == gone && !s_without.ring, "torn down without a GPIO");
    printf("spdif_no_pin_test (%s): %u checks, %u failed: %s\n", PICO_RP2350 ? "RP2350" : "RP2040", s_checks, s_fails, s_fails ? "FAIL" : "PASS");
    return s_fails != 0;
}
