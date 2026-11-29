/*
 * iec61937_test.c; host harness for the firmware's IEC 61937 burst detector
 * (firmware/DSPi/iec61937.h).  Synthesises S/PDIF word streams and checks the
 * mute hold, format reporting and period measurement, and the raw DTS CD
 * sync detector (first match mutes, confirmation, release, parity).
 *
 * cc -O2 -o iec61937_test iec61937_test.c && ./iec61937_test
 */

#include <stdio.h>
#include <stdlib.h>
#include "../../firmware/DSPi/iec61937.h"

static int failures = 0;

#define CHECK(cond, ...) do { \
    if (!(cond)) { failures++; printf("  FAIL %s:%d: ", __FILE__, __LINE__); \
                   printf(__VA_ARGS__); printf("\n"); } } while (0)

// A payload word sits at bits 27:12 of the receiver's 32-bit word.
static uint32_t word(uint16_t payload) { return (uint32_t)payload << 12; }

// Feed one stereo frame; returns the detector's mute verdict after the pair.
static bool frame(Iec61937Detector *d, uint16_t l, uint16_t r) {
    iec61937_feed(d, word(l));
    return iec61937_feed(d, word(r));
}

// One burst period: preamble, payload words, zero stuffing to the period.
// pa_in_right shifts the whole burst by one word (receiver paired late).
static void burst(Iec61937Detector *d, uint8_t data_type, uint16_t pd,
                  uint32_t payload_words, uint32_t period_frames,
                  bool pa_in_right, uint32_t *muted_frames) {
    uint32_t total_words = period_frames * 2;
    uint16_t stream[8192];
    uint32_t n = 0;
    if (pa_in_right) stream[n++] = 0;
    stream[n++] = IEC61937_PA;
    stream[n++] = IEC61937_PB;
    stream[n++] = (uint16_t)(data_type & 0x1F);
    stream[n++] = pd;
    for (uint32_t i = 0; i < payload_words && n < total_words; i++) stream[n++] = (uint16_t)(0x1234 + i);
    while (n < total_words) stream[n++] = 0;
    for (uint32_t i = 0; i + 1 < total_words; i += 2) {
        if (frame(d, stream[i], stream[i + 1])) (*muted_frames)++;
    }
}

static void test_pcm_never_mutes(void) {
    printf("pcm_never_mutes\n");
    Iec61937Detector d;
    iec61937_reset(&d);
    uint32_t muted = 0;
    srand(1);
    for (uint32_t i = 0; i < 200000; i++) {
        if (frame(&d, (uint16_t)rand(), (uint16_t)rand())) muted++;
    }
    // Pa in L then Pb in R by chance is 2^-32 per frame; a random stream must
    // never trip the detector.  Also exercise Pa alone and Pb alone.
    frame(&d, IEC61937_PA, 0x0000);
    frame(&d, 0x0000, IEC61937_PB);
    frame(&d, IEC61937_PB, IEC61937_PA);
    CHECK(muted == 0, "random PCM muted %u frames", muted);
    CHECK(d.hold == 0 && d.burst_count == 0, "stray Pa/Pb counted as burst");
    CHECK(d.format == IEC61937_FORMAT_PCM, "format %u", d.format);
}

static void test_ac3_stream(void) {
    printf("ac3_stream\n");
    Iec61937Detector d;
    iec61937_reset(&d);
    uint32_t muted = 0;
    // 448 kbps AC-3 at 48 kHz: 1792 bytes = 896 payload words, period 1536.
    for (int i = 0; i < 10; i++) burst(&d, IEC61937_TYPE_AC3, 1792 * 8, 896, 1536, false, &muted);
    CHECK(muted == 10 * 1536, "muted %u of %u frames", muted, 10 * 1536);
    CHECK(d.format == IEC61937_FORMAT_AC3, "format %u", d.format);
    CHECK(d.data_type == IEC61937_TYPE_AC3, "data type %u", d.data_type);
    CHECK(d.pd == 1792 * 8, "pd %u", d.pd);
    CHECK(d.period == 1536, "period %u", d.period);
    CHECK(d.burst_count == 10, "burst_count %u", d.burst_count);
    CHECK(d.pc_error == 0, "pc_error set");

    // Stream ends: the hold runs from the last preamble, so PCM resumes
    // HOLD_WORDS minus the period's own words after the last burst.
    uint32_t still = 0;
    uint32_t first_pcm = 0;
    for (uint32_t i = 0; i < 6000; i++) {
        bool m = frame(&d, 0x0100, 0x0200);
        if (m) still++; else if (!first_pcm) first_pcm = i;
    }
    uint32_t expect = (IEC61937_HOLD_WORDS - (1536 * 2 - 2)) / 2 - 1;
    CHECK(still == expect, "hold released after %u frames (expected %u)", still, expect);
    CHECK(first_pcm == expect, "PCM resumed at frame %u", first_pcm);
}

static void test_dts_types_and_pause(void) {
    printf("dts_types_and_pause\n");
    Iec61937Detector d;
    iec61937_reset(&d);
    uint32_t muted = 0;
    burst(&d, IEC61937_TYPE_DTS1, 2012, 1006, 512, false, &muted);
    CHECK(d.format == IEC61937_FORMAT_DTS, "type I format %u", d.format);
    burst(&d, IEC61937_TYPE_DTS2, 4024, 2012, 1024, false, &muted);
    CHECK(d.period == 512, "period after type I->II %u", d.period);
    burst(&d, IEC61937_TYPE_DTS3, 8048, 4024, 2048, false, &muted);
    CHECK(d.period == 1024, "period after type II->III %u", d.period);
    CHECK(d.format == IEC61937_FORMAT_DTS, "type III format %u", d.format);
    // Pause bursts keep the last data format and keep the mute.
    for (int i = 0; i < 4; i++) burst(&d, IEC61937_TYPE_PAUSE, 0, 0, 2048, false, &muted);
    CHECK(d.format == IEC61937_FORMAT_DTS, "pause changed format to %u", d.format);
    CHECK(d.hold != 0, "pause burst did not hold the mute");
    CHECK(muted == 512 + 1024 + 2048 + 4 * 2048, "muted %u", muted);
}

static void test_other_and_error_flag(void) {
    printf("other_and_error_flag\n");
    Iec61937Detector d;
    iec61937_reset(&d);
    uint32_t muted = 0;
    // Pause with no preceding data burst reports OTHER, not PCM.
    burst(&d, IEC61937_TYPE_PAUSE, 0, 0, 1024, false, &muted);
    CHECK(d.format == IEC61937_FORMAT_OTHER, "lone pause format %u", d.format);
    // MPEG-2 AAC (type 7) is a bitstream this firmware does not name.
    burst(&d, 7, 100, 50, 1024, false, &muted);
    CHECK(d.format == IEC61937_FORMAT_OTHER, "AAC format %u", d.format);
    // Pc error flag (bit 7) is captured with the data type.
    burst(&d, (uint8_t)(0x80 | IEC61937_TYPE_AC3), 100, 50, 1536, false, &muted);
    CHECK(d.data_type == IEC61937_TYPE_AC3, "data type with error flag %u", d.data_type);
    CHECK(d.pc_error == 0, "error flag must come from Pc bit 7, got %u", d.pc_error);
    // Feed Pc with bit 7 set explicitly (burst() masks the type to 5 bits).
    frame(&d, IEC61937_PA, IEC61937_PB);
    frame(&d, 0x0080 | IEC61937_TYPE_AC3, 1234);
    CHECK(d.pc_error == 1, "error flag not captured");
    CHECK(muted > 0, "never muted");
}

static void test_misaligned_pairs(void) {
    printf("misaligned_pairs\n");
    Iec61937Detector d;
    iec61937_reset(&d);
    uint32_t muted = 0;
    for (int i = 0; i < 4; i++) burst(&d, IEC61937_TYPE_AC3, 1536 * 8, 768, 1536, true, &muted);
    CHECK(d.burst_count == 4, "burst_count %u with Pa in the right subframe", d.burst_count);
    CHECK(d.format == IEC61937_FORMAT_AC3, "format %u", d.format);
    CHECK(d.data_type == IEC61937_TYPE_AC3, "data type %u", d.data_type);
    CHECK(d.pd == 1536 * 8, "pd %u", d.pd);
    CHECK(d.period == 1536, "period %u", d.period);
    // The frame holding the late Pa is only recognised one frame later; the
    // poll zeroes it retroactively (spdif_input.c), so the detector may miss
    // exactly that one.
    CHECK(muted == 4 * 1536 - 1, "muted %u", muted);
}

static void test_reset_clears(void) {
    printf("reset_clears\n");
    Iec61937Detector d;
    iec61937_reset(&d);
    uint32_t muted = 0;
    burst(&d, IEC61937_TYPE_AC3, 100, 50, 1536, false, &muted);
    iec61937_reset(&d);
    CHECK(d.hold == 0 && d.format == IEC61937_FORMAT_PCM && d.data_type == IEC61937_TYPE_NONE
          && d.burst_count == 0 && d.period == 0, "reset left state behind");
    CHECK(!frame(&d, 0, 0), "muted after reset");
}

// ---- Raw DTS CD -------------------------------------------------------------

// Feed a word stream in pairs; counts the frames the detector mutes.
static uint32_t feed_words(Iec61937Detector *d, const uint16_t *w, uint32_t n) {
    uint32_t muted = 0;
    for (uint32_t i = 0; i + 1 < n; i += 2)
        if (frame(d, w[i], w[i + 1])) muted++;
    return muted;
}

// A DTS CD carrier: `lead` random words, then `frames` DTS frames of 1024
// words (sync then random payload), then `tail` random words.  skip_sync
// replaces that frame's sync with payload (a missed sync).
static uint16_t *dtscd_stream(uint32_t lead, int frames, uint32_t tail, int skip_sync,
                              uint32_t *n_out) {
    uint32_t n = lead + (uint32_t)frames * DTSCD_PERIOD_WORDS + tail;
    uint16_t *w = malloc(n * sizeof(uint16_t));
    for (uint32_t i = 0; i < n; i++) w[i] = (uint16_t)(rand() & 0x3FFF);   // 14-bit payload
    for (int f = 0; f < frames; f++) {
        if (f == skip_sync) continue;
        uint32_t at = lead + (uint32_t)f * DTSCD_PERIOD_WORDS;
        w[at] = 0x1FFF; w[at + 1] = 0xE800; w[at + 2] = (uint16_t)(0x07F0 | (rand() & 0xF));
    }
    *n_out = n;
    return w;
}

static void test_dtscd_false_sync(void) {
    printf("dtscd_false_sync\n");
    for (int parity = 0; parity < 2; parity++) {
        Iec61937Detector d;
        iec61937_reset(&d);
        srand(7 + parity);
        uint32_t n;
        uint16_t *w = dtscd_stream(4000 + parity, 1, 6000, -1, &n);
        uint32_t muted = feed_words(&d, w, 4000 + parity + 4);   // up to just past the sync
        CHECK(d.cd == DTSCD_PENDING, "parity %d: first match not pending (%u)", parity, d.cd);
        CHECK(d.hold != 0 && d.format == IEC61937_FORMAT_OTHER, "parity %d: first match did not mute as OTHER", parity);
        muted += feed_words(&d, w + 4000 + parity + 4, n - (4000 + parity + 4));
        // The match lands on sync word 2; the frame holding word 0 is the
        // poll's to zero retroactively.  The hold then runs one period.
        CHECK(muted == 512, "parity %d: false sync muted %u frames (expected 512)", parity, muted);
        CHECK(d.hold == 0, "parity %d: still holding", parity);
        CHECK(d.burst_count == 0 && d.data_type == IEC61937_TYPE_NONE, "parity %d: counted as a stream", parity);
        free(w);
    }
    // Two of three sync words, and the words in the wrong order, never match.
    Iec61937Detector d;
    iec61937_reset(&d);
    uint16_t near[] = { 0x1FFF, 0xE800, 0x07E0, 0, 0x1FFF, 0x07F0, 0xE800, 0, 0xE800, 0x1FFF, 0x07F0, 0 };
    CHECK(feed_words(&d, near, 12) == 0 && d.cd == DTSCD_NONE, "near-miss sync matched");
    // 400k random 14-bit words with no sync: never mutes.
    srand(3);
    uint32_t muted = 0;
    for (int i = 0; i < 200000; i++)
        if (frame(&d, (uint16_t)rand(), (uint16_t)rand())) muted++;
    CHECK(muted == 0 && d.cd == DTSCD_NONE, "random PCM matched a DTS CD sync (%u muted)", muted);
}

static void test_dtscd_stream(void) {
    printf("dtscd_stream\n");
    for (int parity = 0; parity < 2; parity++) {
        Iec61937Detector d;
        iec61937_reset(&d);
        srand(11 + parity);
        uint32_t lead = 2000 + parity, n;
        uint16_t *w = dtscd_stream(lead, 20, 12000, -1, &n);
        // Until the first sync nothing mutes; from it on every frame does.
        uint32_t first = (lead + 2) / 2;   // frame of the matching third word
        uint32_t muted_before = feed_words(&d, w, first * 2);
        CHECK(muted_before == 0, "parity %d: muted before the first sync", parity);
        uint32_t confirm_at = (lead + DTSCD_PERIOD_WORDS + 2) / 2 + 1;
        uint32_t muted = feed_words(&d, w + first * 2, (confirm_at - first) * 2);
        CHECK(muted == confirm_at - first, "parity %d: gap before confirmation (%u of %u)", parity, muted, confirm_at - first);
        CHECK(d.cd == DTSCD_CONFIRMED && d.format == IEC61937_FORMAT_DTS, "parity %d: not confirmed", parity);
        CHECK(d.data_type == IEC61937_TYPE_NONE && d.pd == 16384 && d.period == 512,
              "parity %d: data_type %u pd %u period %u", parity, d.data_type, d.pd, d.period);
        uint32_t end = (lead + 20 * DTSCD_PERIOD_WORDS) / 2;
        muted = feed_words(&d, w + confirm_at * 2, (end - confirm_at) * 2);
        CHECK(muted == end - confirm_at, "parity %d: stream not muted throughout", parity);
        CHECK(d.burst_count == 19, "parity %d: %u confirmed syncs (expected 19)", parity, d.burst_count);
        // After the last sync the hold runs HOLD_WORDS from its third word.
        muted = feed_words(&d, w + end * 2, n - end * 2);
        uint32_t last = lead + 19 * DTSCD_PERIOD_WORDS + 2;
        uint32_t expect = (last + IEC61937_HOLD_WORDS - 2) / 2 - end + 1;   // last muted R word: last + HOLD - 1
        CHECK(muted == expect, "parity %d: hold after the stream %u frames (expected %u)", parity, muted, expect);
        CHECK(d.hold == 0, "parity %d: still holding", parity);
        free(w);
    }
}

static void test_dtscd_missed_and_misplaced(void) {
    printf("dtscd_missed_and_misplaced\n");
    Iec61937Detector d;
    iec61937_reset(&d);
    srand(5);
    uint32_t n;
    uint16_t *w = dtscd_stream(1000, 10, 2000, 5, &n);   // frame 5 lost its sync
    uint32_t muted_start = feed_words(&d, w, 1000);
    uint32_t muted = feed_words(&d, w + 1000, 10 * DTSCD_PERIOD_WORDS);
    CHECK(muted_start == 0 && muted == 10 * DTSCD_PERIOD_WORDS / 2 - 1, "missed sync broke the mute (%u)", muted);
    CHECK(d.cd == DTSCD_CONFIRMED && d.burst_count == 8, "missed sync lost confirmation (cd %u count %u)", d.cd, d.burst_count);
    free(w);
    // A second sync off the period (1000 words) is a new first match.
    iec61937_reset(&d);
    uint16_t m[4000] = {0};
    m[100] = 0x1FFF; m[101] = 0xE800; m[102] = 0x07F3;
    m[1100] = 0x1FFF; m[1101] = 0xE800; m[1102] = 0x07F3;
    feed_words(&d, m, 4000);
    CHECK(d.cd == DTSCD_PENDING && d.burst_count == 0, "off-period sync confirmed");
    CHECK(d.format != IEC61937_FORMAT_DTS, "off-period sync reported DTS");
    CHECK(d.hold == 0, "off-period sync held past one period");
}

static void test_dtscd_and_bursts(void) {
    printf("dtscd_and_bursts\n");
    Iec61937Detector d;
    iec61937_reset(&d);
    uint32_t muted = 0;
    // Type I bursts carrying 14-bit frames: the sync at the payload head is
    // the frame's own and is ignored, on either subframe parity.
    for (int parity = 0; parity < 2; parity++) {
        iec61937_reset(&d);
        muted = 0;
        for (int i = 0; i < 6; i++) {
            uint16_t stream[1026] = {0};
            int o = parity;
            stream[o + 0] = IEC61937_PA; stream[o + 1] = IEC61937_PB;
            stream[o + 2] = IEC61937_TYPE_DTS1; stream[o + 3] = 1152 * 8;
            stream[o + 4] = 0x1FFF; stream[o + 5] = 0xE800; stream[o + 6] = 0x07F0;
            muted += feed_words(&d, stream, 1024);
        }
        CHECK(d.cd == DTSCD_NONE && d.format == IEC61937_FORMAT_DTS && d.data_type == IEC61937_TYPE_DTS1,
              "parity %d: 14-bit type I payload sync: cd %u format %u type %u", parity, d.cd, d.format, d.data_type);
        CHECK(d.period == 512 && d.burst_count == 6 && d.pd == 1152 * 8,
              "parity %d: bursts disturbed: period %u count %u", parity, d.period, d.burst_count);
        CHECK(muted == 6 * 512 - (uint32_t)parity, "parity %d: muted %u", parity, muted);
    }
    // A confirmed DTS CD stream, then a type I burst stream takes over.
    iec61937_reset(&d);
    srand(9);
    uint32_t n;
    uint16_t *w = dtscd_stream(10, 4, 0, -1, &n);
    feed_words(&d, w, n);
    CHECK(d.cd == DTSCD_CONFIRMED, "CD stream not confirmed");
    free(w);
    burst(&d, IEC61937_TYPE_DTS1, 2012 * 8, 1006, 512, false, &muted);
    burst(&d, IEC61937_TYPE_DTS1, 2012 * 8, 1006, 512, false, &muted);
    CHECK(d.cd == DTSCD_NONE && d.data_type == IEC61937_TYPE_DTS1 && d.period == 512,
          "burst after CD: cd %u type %u period %u", d.cd, d.data_type, d.period);
}

// A burst stream, a gap of `gap` words, then a raw DTS CD: the mute never
// lapses from the CD's first sync on, whatever the gap and alignment.
static void burst_then_cd(uint8_t type, uint32_t period, uint32_t gap) {
    Iec61937Detector d;
    iec61937_reset(&d);
    srand(gap + type);
    uint32_t muted = 0;
    for (int i = 0; i < 6; i++)
        burst(&d, type, type == IEC61937_TYPE_AC3 ? 1792 * 8 : 2012 * 8,
              type == IEC61937_TYPE_AC3 ? 896 : 1006, period, false, &muted);
    uint32_t n;
    uint16_t *w = dtscd_stream(gap, 10, 0, -1, &n);
    for (uint32_t i = 0; i < gap; i++) w[i] = 0;
    uint32_t unmuted = 0;
    for (uint32_t i = 0; i < n; i++) {
        bool hold = iec61937_feed(&d, word(w[i]));
        if (i >= gap + 2 && !hold) unmuted++;
    }
    CHECK(unmuted == 0, "type %u gap %u: %u CD words unmuted", type, gap, unmuted);
    CHECK(d.cd == DTSCD_CONFIRMED && d.format == IEC61937_FORMAT_DTS, "type %u gap %u: CD not confirmed", type, gap);
    free(w);
}

static void test_bursts_then_dtscd(void) {
    printf("bursts_then_dtscd\n");
    const uint32_t gaps[] = { 0, 1, 301, 519, 865, 5000, 8191, 9001 };
    for (unsigned i = 0; i < sizeof(gaps) / sizeof(gaps[0]); i++) {
        burst_then_cd(IEC61937_TYPE_AC3, 1536, gaps[i]);
        burst_then_cd(IEC61937_TYPE_DTS1, 512, gaps[i]);
    }
}

int main(void) {
    test_pcm_never_mutes();
    test_ac3_stream();
    test_dts_types_and_pause();
    test_other_and_error_flag();
    test_misaligned_pairs();
    test_reset_clears();
    test_dtscd_false_sync();
    test_dtscd_stream();
    test_dtscd_missed_and_misplaced();
    test_dtscd_and_bursts();
    test_bursts_then_dtscd();
    if (failures) {
        printf("%d FAILURE(S)\n", failures);
        return 1;
    }
    printf("ALL PASS\n");
    return 0;
}
