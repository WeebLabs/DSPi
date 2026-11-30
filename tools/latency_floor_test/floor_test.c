/*
 * floor_test.c; host test of the AC-3 / DTS output latency floor: the real
 * output_latency.c resolve rule (built against stubs/), and decode_floor_step()
 * driven by the real detector and capture under a model of the service.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "output_latency.h"
#include "audio_input.h"
#include "codec_stream.h"
#include "decode_floor.h"

static int failures = 0, checks = 0;
#define CHECK(c, ...) do { checks++; if (!(c)) { failures++; printf("  FAIL %d: ", __LINE__); \
    printf(__VA_ARGS__); printf("\n"); } } while (0)

// ---- Part 1: resolve rule ---------------------------------------------------

static uint8_t expect_id(uint8_t id, uint8_t src, bool floor) {
    if (!output_latency_find(id)) id = OUTPUT_LATENCY_DEFAULT;
    if (src == INPUT_SOURCE_USB && id < OUTPUT_LATENCY_2MS) return OUTPUT_LATENCY_2MS;
    if (floor && input_source_is_spdif(src) && id < OUTPUT_LATENCY_4MS) return OUTPUT_LATENCY_4MS;
    return id;
}

static void test_resolve(void) {
    printf("== resolve rule\n");
    const uint8_t srcs[] = { INPUT_SOURCE_USB, INPUT_SOURCE_SPDIF, INPUT_SOURCE_I2S, INPUT_SOURCE_ADAT,
                             INPUT_SOURCE_SPDIF2, INPUT_SOURCE_SPDIF3, INPUT_SOURCE_SPDIF4 };
    const uint8_t ids[] = { 0, 1, 2, 3, 4, 5, 6, 7, 99 };
    for (int f = 0; f < 2; f++) {
        for (size_t s = 0; s < sizeof(srcs); s++) {
            for (size_t i = 0; i < sizeof(ids); i++) {
                output_latency_set_decode_floor(f);
                output_latency_request(ids[i]);
                uint8_t want = expect_id(ids[i], srcs[s], f);
                CHECK(output_latency_resolve(ids[i], srcs[s])->id == want,
                      "resolve id %u src %u floor %d", ids[i], srcs[s], f);
                output_latency_apply(48000u, srcs[s]);
                CHECK(output_latency_effective() == want, "effective id %u src %u floor %d",
                      ids[i], srcs[s], f);
                CHECK(output_latency_requested() == (output_latency_find(ids[i]) ? ids[i]
                      : OUTPUT_LATENCY_DEFAULT), "requested unchanged by the floor");
                bool changes = expect_id(ids[i], srcs[s], !f) != want;
                CHECK(output_latency_floor_changes(!f, srcs[s]) == changes,
                      "floor_changes id %u src %u to %d", ids[i], srcs[s], !f);
                CHECK(!output_latency_floor_changes(f, srcs[s]), "no change to the same floor");
            }
        }
    }
    output_latency_set_decode_floor(true);
    output_latency_request(OUTPUT_LATENCY_0P67MS);
    output_latency_apply(48000u, INPUT_SOURCE_SPDIF);
    CHECK(output_ring_target_frames == 192 && input_batch_frames == 48,
          "floored 0.67 ms runs the 4 ms target and batch: %u / %u",
          (unsigned)output_ring_target_frames, (unsigned)input_batch_frames);
    output_latency_set_decode_floor(false);
    output_latency_apply(48000u, INPUT_SOURCE_SPDIF);
    CHECK(output_ring_target_frames == 32 && input_batch_frames == 16,
          "released 0.67 ms returns to 32 / 16: %u / %u",
          (unsigned)output_ring_target_frames, (unsigned)input_batch_frames);
}

// ---- Part 2: assert / release ---------------------------------------------

#define POLL_FRAMES 48
#define MAX_WORDS   (2u * 48000u * 12u)

static uint16_t *carrier;   // payload of each word (bits 27:12 of the S/PDIF word)
static size_t n_words;
static uint32_t rng = 1;

static uint16_t rnd16(void) { rng = rng * 1664525u + 1013904223u; return (uint16_t)(rng >> 16); }
static void put(uint16_t w) { if (n_words < MAX_WORDS) carrier[n_words++] = w; }
static uint32_t frame_now(void) { return (uint32_t)(n_words / 2u); }
// PCM noise (or digital silence) up to an absolute frame.
static void pcm_until(uint32_t frame, bool silent) { while (frame_now() < frame) put(silent ? 0 : rnd16()); }

// One IEC 61937 burst at the current frame, padded to `period` frames.  Returns
// the frame of its Pb.
static uint32_t burst(uint8_t type, uint16_t bytes, uint32_t period) {
    uint32_t start = frame_now();
    put(IEC61937_PA); put(IEC61937_PB);
    uint32_t pb = start;
    put(type); put((uint16_t)(bytes * 8u));
    for (uint32_t k = 0; k < (bytes + 1u) / 2u; k++) put(0x0101);
    while (frame_now() < start + period) put(0);
    return pb;
}

// One raw DTS CD frame (1024 words) starting at the current frame.
static uint32_t dtscd_frame(void) {
    uint32_t start = frame_now();
    put(0x1FFF); put(0xE800); put(0x07F5);
    while (n_words % 2u) put(0x0101);
    while (frame_now() < start + DTSCD_PERIOD_WORDS / 2u) put(0x0101);
    return start;
}

typedef struct {
    Iec61937Detector det;
    CodecStream cs;
    bool enabled, was_decoding, reset_pending, floor;
} Sim;

static uint8_t sim_frames[CODEC_STREAM_SLOTS][CODEC_STREAM_FRAME_BYTES];
static DecodeBlock sim_blocks[CODEC_STREAM_BLOCKS];
static CodecDecoder sim_dec;
static DtsAdpcmHistory sim_adpcm;

static void sim_init(Sim *s) {
    memset(s, 0, sizeof(*s));
    iec61937_reset(&s->det);
    codec_stream_init(&s->cs, sim_frames, sim_blocks, &sim_dec, &sim_adpcm);
    s->enabled = true;
}

// bs_reset(): lock loss or acquisition, start, stop and suspend (spdif_input.c).
static void sim_bs_reset(Sim *s) { iec61937_reset(&s->det); s->reset_pending = true; }

// The decision half of spdif_input_bitstream_service(), without the decode slices.
static void sim_service(Sim *s) {
    if (s->reset_pending) { s->reset_pending = false; codec_stream_reset(&s->cs); }
    bool decoding = s->enabled && s->cs.active && s->det.hold != 0 && s->cs.live != CODEC_NONE;
    if ((s->was_decoding && !decoding) || (!decoding && s->cs.active && s->det.hold == 0))
        codec_stream_reset(&s->cs);
    s->was_decoding = decoding;
    DecodeFloorIn in = { s->enabled, s->cs.live != CODEC_NONE, s->det.hold != 0,
                         s->det.cd == DTSCD_PENDING };
    s->floor = decode_floor_step(s->floor, &in);
}

// Poll and service one batch; returns false past the end of the carrier.
static bool sim_poll(Sim *s, size_t *w) {
    if (*w + 2u * POLL_FRAMES > n_words) return false;
    uint32_t base = s->cs.pos;
    for (uint32_t k = 0; k < POLL_FRAMES; k++, *w += 2) {
        codec_stream_feed(&s->cs, &s->det, (uint32_t)carrier[*w] << 12, base + k);
        codec_stream_feed(&s->cs, &s->det, (uint32_t)carrier[*w + 1] << 12, base + k);
    }
    codec_stream_skip(&s->cs, POLL_FRAMES);
    sim_service(s);
    return true;
}

typedef struct { int changes; uint32_t first_on, first_off; } Trace;

// Run the whole carrier; `hook` may act on the sim after each poll at a frame.
static Trace run(Sim *s, void (*hook)(Sim *, uint32_t)) {
    Trace t = { 0, 0xFFFFFFFFu, 0xFFFFFFFFu };
    size_t w = 0;
    bool last = false;
    while (sim_poll(s, &w)) {
        uint32_t f = (uint32_t)(w / 2u);
        if (hook) hook(s, f);
        if (s->floor != last) {
            t.changes++;
            if (s->floor && t.first_on == 0xFFFFFFFFu) t.first_on = f;
            if (!s->floor && t.first_off == 0xFFFFFFFFu) t.first_off = f;
            last = s->floor;
        }
    }
    return t;
}

#define AC3_PERIOD 1536u
#define DTS_PERIOD 512u
#define HOLD_FRAMES (IEC61937_HOLD_WORDS / 2u)

static void test_pcm(void) {
    printf("== PCM never asserts\n");
    n_words = 0; pcm_until(48000u * 4u, false); pcm_until(48000u * 5u, true);
    Sim s; sim_init(&s);
    Trace t = run(&s, NULL);
    CHECK(t.changes == 0, "PCM changed the floor %d times", t.changes);
}

// Codec bursts from frame 1000, `n` of them, then PCM.
static void stream_end_case(const char *name, uint8_t type, uint16_t bytes, uint32_t period,
                            uint32_t delay) {
    printf("== %s: asserts before the first decoded frame, releases at hold expiry\n", name);
    n_words = 0; pcm_until(1000, false);
    uint32_t first = 0, lastpb = 0;
    for (int k = 0; k < 40; k++) { lastpb = burst(type, bytes, period); if (!k) first = lastpb; }
    pcm_until(lastpb + HOLD_FRAMES + 4000u, false);
    Sim s; sim_init(&s);
    Trace t = run(&s, NULL);
    CHECK(t.changes == 2, "%d changes", t.changes);
    CHECK(t.first_on > first && t.first_on <= first + 2u * POLL_FRAMES,
          "asserted at %u, first Pb %u", t.first_on, first);
    CHECK(t.first_on < first + delay, "asserted at %u, first decoded frame %u", t.first_on, first + delay);
    CHECK(t.first_off >= lastpb + HOLD_FRAMES && t.first_off <= lastpb + HOLD_FRAMES + 2u * POLL_FRAMES,
          "released at %u, hold expires %u", t.first_off, lastpb + HOLD_FRAMES);
    printf("  first Pb %u, asserted %u (+%u), first decoded frame +%u; last Pb %u, released %u (+%u)\n",
           first, t.first_on, t.first_on - first, delay, lastpb, t.first_off, t.first_off - lastpb);
}

static void test_dtscd(void) {
    printf("== raw DTS CD: asserts once confirmed, before the first decoded frame\n");
    n_words = 0; pcm_until(1000, false);
    uint32_t first = 0, last = 0;
    for (int k = 0; k < 40; k++) { last = dtscd_frame(); if (!k) first = last; }
    pcm_until(last + HOLD_FRAMES + 4000u, false);
    Sim s; sim_init(&s);
    Trace t = run(&s, NULL);
    uint32_t confirm = first + DTSCD_PERIOD_WORDS / 2u;
    CHECK(t.changes == 2, "%d changes", t.changes);
    CHECK(t.first_on >= confirm && t.first_on <= confirm + 2u * POLL_FRAMES,
          "asserted at %u, confirmation %u", t.first_on, confirm);
    CHECK(t.first_on < first + 768u, "asserted at %u, first decoded frame %u", t.first_on, first + 768u);
    printf("  first sync %u, asserted %u (+%u), first decoded frame +768; released %u\n",
           first, t.first_on, t.first_on - first, t.first_off);

    printf("== a lone DTS CD sync in PCM never asserts\n");
    n_words = 0; pcm_until(1000, false); dtscd_frame(); pcm_until(20000, false);
    sim_init(&s);
    t = run(&s, NULL);
    CHECK(t.changes == 0, "%d changes", t.changes);
}

static void test_no_flap(void) {
    printf("== null and pause bursts and a gap inside the hold do not flap\n");
    n_words = 0; pcm_until(1000, false);
    for (int k = 0; k < 10; k++) burst(IEC61937_TYPE_AC3, 1000, AC3_PERIOD);
    for (int k = 0; k < 10; k++) burst(IEC61937_TYPE_PAUSE, 32, AC3_PERIOD);
    for (int k = 0; k < 10; k++) burst(IEC61937_TYPE_NULL, 0, AC3_PERIOD);
    for (int k = 0; k < 10; k++) burst(IEC61937_TYPE_AC3, 1000, AC3_PERIOD);
    uint32_t lastpb = burst(IEC61937_TYPE_AC3, 1000, AC3_PERIOD);
    pcm_until(lastpb + HOLD_FRAMES - 200u, true);       // silent gap ending inside the hold
    for (int k = 0; k < 10; k++) burst(IEC61937_TYPE_DTS1, 1000, DTS_PERIOD);
    lastpb = burst(IEC61937_TYPE_DTS1, 1000, DTS_PERIOD);
    pcm_until(lastpb + HOLD_FRAMES - 200u, false);      // PCM-like gap ending inside the hold
    for (int k = 0; k < 10; k++) burst(IEC61937_TYPE_AC3, 1000, AC3_PERIOD);
    Sim s; sim_init(&s);
    Trace t = run(&s, NULL);
    CHECK(t.changes == 1, "%d changes (expected one assert, no release)", t.changes);

    printf("== a gap past the hold releases once and re-asserts once\n");
    n_words = 0; pcm_until(1000, false);
    for (int k = 0; k < 4; k++) lastpb = burst(IEC61937_TYPE_AC3, 1000, AC3_PERIOD);
    pcm_until(lastpb + HOLD_FRAMES + 200u, true);
    for (int k = 0; k < 4; k++) burst(IEC61937_TYPE_AC3, 1000, AC3_PERIOD);
    sim_init(&s);
    t = run(&s, NULL);
    CHECK(t.changes == 3, "%d changes", t.changes);
}

static uint32_t hook_at, hook_at2;
static void hook_toggle(Sim *s, uint32_t f) {
    if (f >= hook_at && f < hook_at + POLL_FRAMES) s->enabled = false;
    if (f >= hook_at2 && f < hook_at2 + POLL_FRAMES) s->enabled = true;
}
static void hook_reset(Sim *s, uint32_t f) {
    if (f >= hook_at && f < hook_at + POLL_FRAMES) { sim_bs_reset(s); sim_service(s); }
}

static void test_toggles(void) {
    printf("== decode disable and enable mid-stream\n");
    n_words = 0; pcm_until(1000, false);
    for (int k = 0; k < 30; k++) burst(IEC61937_TYPE_AC3, 1000, AC3_PERIOD);
    hook_at = 1000u + 10u * AC3_PERIOD + 100u;
    hook_at2 = 1000u + 20u * AC3_PERIOD + 100u;
    Sim s; sim_init(&s);
    Trace t = run(&s, hook_toggle);
    CHECK(t.changes == 3, "%d changes (assert, release on disable, assert on enable)", t.changes);
    CHECK(t.first_off >= hook_at && t.first_off <= hook_at + 2u * POLL_FRAMES,
          "released at %u, disabled at %u", t.first_off, hook_at);

    printf("== enable while the stream is live re-asserts within one period\n");
    sim_init(&s);
    size_t w = 0;
    uint32_t on_again = 0;
    while (sim_poll(&s, &w)) {
        uint32_t f = (uint32_t)(w / 2u);
        hook_toggle(&s, f);
        if (f > hook_at2 && s.floor && !on_again) on_again = f;
    }
    CHECK(on_again && on_again <= hook_at2 + AC3_PERIOD + 2u * POLL_FRAMES,
          "re-asserted at %u, enabled at %u", on_again, hook_at2);

    printf("== lock loss and source switch release at once\n");
    hook_at = 1000u + 10u * AC3_PERIOD + 100u;
    sim_init(&s);
    t = run(&s, hook_reset);
    CHECK(t.first_off >= hook_at && t.first_off <= hook_at + POLL_FRAMES,
          "released at %u, reset at %u", t.first_off, hook_at);
    CHECK(t.changes == 3, "%d changes (the stream continues, so it re-asserts)", t.changes);
}

int main(void) {
    carrier = malloc(MAX_WORDS * sizeof(*carrier));
    test_resolve();
    test_pcm();
    stream_end_case("AC-3", IEC61937_TYPE_AC3, 1000, AC3_PERIOD, codec_desc[CODEC_AC3].delay);
    stream_end_case("DTS type I", IEC61937_TYPE_DTS1, 1000, DTS_PERIOD, codec_desc[CODEC_DTS].delay);
    test_dtscd();
    test_no_flap();
    test_toggles();
    printf("%d checks, %d failures\n%s\n", checks, failures, failures ? "FAIL" : "ALL PASS");
    return failures ? 1 : 0;
}
