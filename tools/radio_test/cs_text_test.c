/*
 * cs_text_test.c: the display's text fold (UTF-8 to the font's ASCII), the joined track lines, the scroll
 * timeline, the track progress line and the stream summaries (firmware/DSPi/control_surfaces_text.c). Optional
 * argument: fuzz rounds.
 */
#include <ctype.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "control_surfaces_text.h"
#include "test_util.h"

static void fold_is(const char *in, uint8_t cap, const char *want, int line) {
    char out[256];
    memset(out, 0x55, sizeof out);
    uint8_t n = cs_text_fold(in, out, cap);
    CHECK(n == strlen(want) && !strcmp(out, want), "line %d: fold gave \"%s\" (%u), want \"%s\"", line, out, n, want);
}
#define FOLD(in, want) fold_is(in, 64, want, __LINE__)

static void fold_tests(void) {
    FOLD("Hello, World ~!", "Hello, World ~!");
    FOLD("", "");
    FOLD("Beyonc\xC3\xA9", "Beyonce");
    FOLD("Mot\xC3\xB6rhead", "Motorhead");
    FOLD("Sigur R\xC3\xB3s", "Sigur Ros");
    FOLD("\xC3\x86ther \xC3\x98 \xC3\x9F", "Ather O s");                 // ligature and sharp s to one letter
    FOLD("\xC5\x81\xC3\xB3\x64\xC5\xBA \xC5\x92uvre \xC4\xB1", "Lodz Ouvre i");   // Latin Extended-A
    FOLD("\xE2\x80\x9CHi\xE2\x80\x9D \xE2\x80\x98x\xE2\x80\x99", "\"Hi\" 'x'");
    FOLD("a\xE2\x80\x94" "b\xE2\x80\x93" "c\xE2\x88\x92" "d", "a-b-c-d");          // em dash, en dash, minus
    FOLD("Wait\xE2\x80\xA6", "Wait...");
    FOLD("a\xC2\xA0" "b\xC2\xAD" "c\xE2\x80\x8B" "d\xEF\xBB\xBF" "e", "a bcde");   // NBSP, soft hyphen, ZWSP, BOM
    FOLD("e\xCC\x81" "a\xCC\x88", "ea");                                       // combining marks dropped
    FOLD("\xF0\x9F\x8E\xB5 \xE6\x97\xA5\xE6\x9C\xAC", "? ??");                  // emoji and CJK
    FOLD("tab\there\nnew\x7F", "tab here new ");                               // controls to spaces
    FOLD("\xC3" "a", "?a");                                                    // a lead with no continuation
    FOLD("\xC0\x80", "??");                                                    // an overlong NUL
    FOLD("\xED\xA0\x80", "?");                                                 // a surrogate
    FOLD("\xF4\x90\x80\x80", "?");                                             // past U+10FFFF
    FOLD("\xE2\x82", "?");                                                     // cut short by the end
    FOLD("\x80\xBF", "??");                                                    // stray continuations
    FOLD("\xFF\xFE", "??");
    fold_is("abcdef", 4, "abc", __LINE__);
    fold_is("a\xE2\x80\xA6", 3, "a.", __LINE__);   // the ellipsis stops at the end like any text
    fold_is("abc", 1, "", __LINE__);
    char sentinel = 'Z';
    CHECK(cs_text_fold("abc", &sentinel, 0) == 0 && sentinel == 'Z', "cap 0: nothing written");

    // Every code point of the two tables folds to one printable character or to nothing.
    bool ok = true;
    for (uint32_t cp = 0xA0; cp < 0x180; cp++) {
        char in[3] = { (char)(0xC0 | cp >> 6), (char)(0x80 | (cp & 0x3F)), 0 }, out[8];
        uint8_t n = cs_text_fold(in, out, sizeof out);
        ok &= (n == 1 && out[0] >= 32 && out[0] <= 126) || (n == 0 && cp == 0xAD);
    }
    for (uint32_t cp = 0x2000; cp < 0x2070; cp++) {
        char in[4] = { (char)(0xE0 | cp >> 12), (char)(0x80 | ((cp >> 6) & 0x3F)), (char)(0x80 | (cp & 0x3F)), 0 }, out[8];
        uint8_t n = cs_text_fold(in, out, sizeof out);
        for (uint8_t i = 0; i < n; i++) ok &= out[i] >= 32 && out[i] <= 126;
        ok &= n <= 3 && out[n] == 0;
    }
    CHECK(ok, "U+00A0..U+017F and U+2000..U+206F: printable or dropped");
}

static uint32_t g_rng = 7;
static int rnd(int m) {
    g_rng = g_rng * 1103515245u + 12345u;
    return (int)((g_rng >> 8) % (uint32_t)m);
}

static void fold_fuzz(int rounds) {
    int bad = 0;
    for (int r = 0; r < rounds; r++) {
        char in[96], out[80];
        int n = rnd(95);
        for (int i = 0; i < n; i++) {
            int k = rnd(4);
            in[i] = (char)(k == 0 ? 0x20 + rnd(95) : k == 1 ? 0x80 + rnd(64) : 1 + rnd(255));
        }
        in[n] = 0;
        uint8_t cap = (uint8_t)(1 + rnd(80));
        memset(out, 0x55, sizeof out);
        uint8_t m = cs_text_fold(in, out, cap);
        bool ok = m < cap && out[m] == 0 && (cap == sizeof out || out[cap] == 0x55);
        for (uint8_t i = 0; i < m; i++) ok &= out[i] >= 32 && out[i] <= 126;
        bad += !ok;
    }
    CHECK(bad == 0, "fold fuzz: %d of %d outputs printable, terminated, within cap", rounds - bad, rounds);
}


// The firmware's field caps with their NUL (radio/bt_host.h) and the joined line's (bt_audio.h).
#define TITLE_CAP  64
#define ARTIST_CAP 48
#define LINE_CAP   114

static void join_is(const char *a, const char *b, const char *dup, uint8_t cap, const char *want, int line) {
    char out[256];
    memset(out, 0x55, sizeof out);
    uint8_t n = cs_text_join(a, b, dup, out, cap);
    CHECK(n == strlen(want) && !strcmp(out, want) && out[cap] == 0x55, "line %d: join gave \"%s\" (%u), want \"%s\"",
          line, out, n, want);
}
#define JOIN(a, b, dup, want) join_is(a, b, dup, LINE_CAP, want, __LINE__)

static void join_tests(void) {
    // Every combination of the two fields present and absent, with and without a dup to test against.
    JOIN("Song", "Band", NULL, "Song - Band");
    JOIN("Song", "", NULL, "Song");
    JOIN("", "Band", NULL, "Band");
    JOIN("", "", NULL, "");
    JOIN(NULL, NULL, NULL, "");
    JOIN("Song", NULL, NULL, "Song");
    JOIN(NULL, "Band", NULL, "Band");
    JOIN("Band", "Album", "Song", "Band - Album");
    JOIN("Band", "", "Song", "Band");
    JOIN("", "Album", "Song", "Album");
    JOIN("", "", "Song", "");
    JOIN("Band", "Album", "", "Band - Album");     // no title: nothing to repeat
    JOIN("Band", "Album", NULL, "Band - Album");
    // A single's album repeats the title: dropped, also with Apple's " - Single", in any case and padding.
    JOIN("Band", "Song", "Song", "Band");
    JOIN("Band", "SONG", "song", "Band");
    JOIN("Band", "  Song ", " Song", "Band");
    JOIN("Band", "Song - Single", "Song", "Band");
    JOIN("Band", "song - SINGLE", "Song", "Band");
    JOIN("", "Song - Single", "Song", "");
    JOIN("", "Song", "Song", "");
    JOIN("Band", "Song - EP", "Song", "Band - Song - EP");          // an EP holds more than the title
    JOIN("Band", "Song - Singles", "Song", "Band - Song - Singles");
    JOIN("Band", "Song - Sin", "Song", "Band - Song - Sin");          // a part of the suffix is not it
    JOIN("Band", "Song -", "Song", "Band - Song -");
    JOIN("Band", "Song  - Single", "Song", "Band - Song  - Single");  // nor with the spacing changed
    JOIN("Band", "Song (Deluxe)", "Song", "Band - Song (Deluxe)");
    JOIN("Band", "Son", "Song", "Band - Son");
    JOIN("Band", "Songs", "Song", "Band - Songs");
    JOIN("Band", "Song", "Songs", "Band - Song");
    JOIN("Band", " - Single", "", "Band - - Single");               // an empty title repeats nothing
    JOIN("Weezer", "Weezer", "Buddy Holly", "Weezer - Weezer");     // only the title counts, not the artist
    JOIN("Beyonc\xC3\xA9", "D\xC3\xA9j\xC3\xA0 Vu", "DEJA VU", "Beyonce");   // compared after the fold
    // Fields are folded and trimmed; a field of spaces or controls is empty.
    JOIN("  Song  ", "\tBand\n", NULL, "Song - Band");
    JOIN("   ", "Band", NULL, "Band");
    JOIN("Song", " \t ", NULL, "Song");
    JOIN("\xE2\x80\x8B", "Band", NULL, "Band");                     // a zero-width space alone
    JOIN("Mot\xC3\xB6rhead \xE2\x80\x94 Live", "Lemmy\xE2\x80\xA6", NULL, "Motorhead - Live - Lemmy...");
    JOIN("\xF0\x9F\x8E\xB5", "Band", NULL, "? - Band");
    // Cut short by the cap, never past it: a lone separator is never left behind.
    join_is("Song", "Band", NULL, 5, "Song", __LINE__);
    join_is("Song", "Band", NULL, 8, "Song", __LINE__);
    join_is("Song", "Band", NULL, 9, "Song - B", __LINE__);
    join_is("Song", "Band", NULL, 1, "", __LINE__);
    join_is("", "Band", NULL, 3, "Ba", __LINE__);
    char z = 'Z';
    CHECK(cs_text_join("a", "b", NULL, &z, 0) == 0 && z == 'Z', "cap 0: nothing written");

    // The longest fields: 63 + 3 + 47 = 113 columns, inside the firmware's line buffer with room for the NUL.
    char t[TITLE_CAP], a[ARTIST_CAP], out[LINE_CAP + 8];
    memset(t, 'T', sizeof t - 1);
    t[sizeof t - 1] = 0;
    memset(a, 'A', sizeof a - 1);
    a[sizeof a - 1] = 0;
    memset(out, 0x55, sizeof out);
    uint8_t n = cs_text_join(t, a, NULL, out, LINE_CAP);
    CHECK(n == 113 && out[113] == 0 && out[63] == ' ' && out[64] == '-' && out[66] == 'A' && (uint8_t)out[114] == 0x55,
          "title 63 and artist 47: %u columns", n);
    n = cs_text_join(a, a, t, out, LINE_CAP);
    CHECK(n == 97 && out[97] == 0, "artist 47 and album 47: %u columns", n);
}

// The join as specified, from strings already folded: trim each, drop empties, drop b repeating dup.
static void ref_trim(char *s) {
    size_t i = 0, n = strlen(s);
    while (i < n && s[i] == ' ') i++;
    while (n > i && s[n - 1] == ' ') n--;
    memmove(s, s + i, n - i);
    s[n - i] = 0;
}

static bool ref_same(const char *b, const char *d) {
    size_t nb = strlen(b), nd = strlen(d);
    if (!nd || nb < nd) return false;
    for (size_t i = 0; i < nd; i++)
        if (tolower((unsigned char)b[i]) != tolower((unsigned char)d[i])) return false;
    if (nb == nd) return true;
    if (nb != nd + 9) return false;
    for (size_t i = 0; i < 9; i++)
        if (tolower((unsigned char)b[nd + i]) != " - single"[i]) return false;
    return true;
}

static uint32_t g_jrng = 99;
static int jrnd(int m) {
    g_jrng = g_jrng * 1103515245u + 12345u;
    return (int)((g_jrng >> 8) % (uint32_t)m);
}

static void rand_field(char *f, int cap, const char *like) {
    int n = jrnd(4) == 0 ? 0 : jrnd(cap);
    if (like && jrnd(3) == 0) {   // often a near copy, so the repeat rule is exercised
        snprintf(f, (size_t)cap, jrnd(2) ? "%s" : " %s - single ", like);
        for (char *c = f; *c; c++)
            if (jrnd(4) == 0) *c = (char)toupper((unsigned char)*c);
        return;
    }
    for (int i = 0; i < n; i++) {
        int k = jrnd(6);
        f[i] = (char)(k == 0 ? ' ' : k == 1 ? 0x80 + jrnd(64) : k == 2 ? 0xC2 + jrnd(30) : k == 3 ? '-' : 'a' + jrnd(26));
    }
    f[n] = 0;
}

static void join_fuzz(int rounds) {
    int bad = 0;
    for (int r = 0; r < rounds; r++) {
        char t[TITLE_CAP], a[ARTIST_CAP], b[ARTIST_CAP];
        rand_field(t, TITLE_CAP, NULL);
        rand_field(a, ARTIST_CAP, NULL);
        rand_field(b, ARTIST_CAP, t);
        // Reference from each field folded alone (the fold itself is tested above).
        char ft[TITLE_CAP], fa[ARTIST_CAP], fb[ARTIST_CAP], want[LINE_CAP * 2], got[LINE_CAP + 8];
        cs_text_fold(t, ft, sizeof ft);
        cs_text_fold(a, fa, sizeof fa);
        cs_text_fold(b, fb, sizeof fb);
        ref_trim(ft), ref_trim(fa), ref_trim(fb);
        bool dup = r & 1;
        if (dup && ref_same(fb, ft)) fb[0] = 0;
        snprintf(want, sizeof want, "%s%s%s", fa, fa[0] && fb[0] ? " - " : "", fb);
        memset(got, 0x55, sizeof got);
        uint8_t n = cs_text_join(a, b, dup ? t : NULL, got, LINE_CAP);
        bool ok = n == strlen(want) && !strcmp(got, want) && (uint8_t)got[LINE_CAP] == 0x55;
        for (uint8_t i = 0; i < n; i++) ok &= got[i] >= 32 && got[i] <= 126;
        ok &= !n || (got[0] != ' ' && got[n - 1] != ' ');
        uint8_t cap1 = (uint8_t)(1 + jrnd(LINE_CAP));
        memset(got, 0x55, sizeof got);
        uint8_t n1 = cs_text_join(a, b, dup ? t : NULL, got, cap1);
        ok &= n1 < cap1 && got[n1] == 0 && (uint8_t)got[cap1] == 0x55 && !strncmp(got, want, n1);
        // The title on its own row (BT Track) and the title with the artist (Now Playing).
        n = cs_text_join(t, a, NULL, got, LINE_CAP);
        snprintf(want, sizeof want, "%s%s%s", ft, ft[0] && fa[0] ? " - " : "", fa);
        ok &= n == strlen(want) && !strcmp(got, want) && n < LINE_CAP;
        n = cs_text_join(t, NULL, NULL, got, TITLE_CAP);
        ok &= n == strlen(ft) && !strcmp(got, ft);
        // Any cap: within it, terminated, a prefix of the uncut line that never stops inside the separator.
        uint8_t cap = (uint8_t)(1 + jrnd(LINE_CAP));
        memset(got, 0x55, sizeof got);
        n = cs_text_join(t, a, NULL, got, cap);
        ok &= n < cap && got[n] == 0 && (uint8_t)got[cap] == 0x55 && !strncmp(got, want, n);
        size_t lt = strlen(ft);
        ok &= !(lt && fa[0] && n > lt && n <= lt + 3u);
        bad += !ok;
        if (!ok && bad < 4) printf("  join fuzz round %d: \"%s\" want \"%s\"\n", r, got, want);
    }
    CHECK(bad == 0, "join fuzz: %d of %d rounds as the reference", rounds - bad, rounds);
}

static void scroll_tests(void) {
    CHECK(cs_text_scroll(16, 16, 5000) == 0 && cs_text_scroll(3, 16, 9999) == 0 && cs_text_scroll(40, 0, 3000) == 0,
          "fits, or no room: never scrolls");
    // 20 columns through 16: four steps; held 2 s, a step each 350 ms, held 1.5 s at the end, then back.
    const struct { uint32_t t; uint8_t off; } pts[] = {
        { 0, 0 }, { 1999, 0 }, { 2000, 1 }, { 2349, 1 }, { 2350, 2 }, { 3049, 3 }, { 3050, 4 }, { 4549, 4 }, { 4550, 0 },
        { 4550 + 2000, 1 },
    };
    for (unsigned i = 0; i < sizeof pts / sizeof pts[0]; i++)
        CHECK(cs_text_scroll(20, 16, pts[i].t) == pts[i].off, "20 in 16 at %u ms: %u, want %u", pts[i].t,
              cs_text_scroll(20, 16, pts[i].t), pts[i].off);
    CHECK(cs_text_scroll(17, 16, 2000) == 1 && cs_text_scroll(17, 16, 3499) == 1 && cs_text_scroll(17, 16, 3500) == 0,
          "one step: shown from 2 s to 3.5 s");
    bool ok = true;
    for (uint8_t len = 1; len < 120; len++) {
        for (uint8_t w = 1; w <= 21; w++) {
            uint8_t prev = 0;
            uint32_t period = len > w ? CS_TEXT_HOLD_MS + (len - w - 1u) * CS_TEXT_STEP_MS + CS_TEXT_END_MS : 1u;
            for (uint32_t t = 0; t < period; t += 50) {
                uint8_t o = cs_text_scroll(len, w, t);
                ok &= o >= prev && o + w <= (len > w ? len : w) && o <= prev + 1u;
                prev = o;
            }
            ok &= len <= w || prev == len - w;
            ok &= cs_text_scroll(len, w, UINT32_MAX) + w <= (len > w ? len : w);
        }
    }
    CHECK(ok, "every length and width: one column at a time, never past the end, the end reached");
}


// Two rows on one clock (the two-line pages): they step at the same instants, the shorter waits at its end,
// both are back at the start together. Every width a line can have, at the longest joined line (113).
static void span_tests(void) {
    bool ok = true;
    int combos = 0;
    for (uint8_t w0 = 1; w0 <= 21; w0++) {
        for (uint8_t w1 = 1; w1 <= 21; w1++) {
            uint8_t lens[][2] = { {113, 97}, {63, 97}, {113, 0}, {20, 21}, {17, 113}, {5, 5} };
            for (unsigned c = 0; c < sizeof lens / sizeof lens[0]; c++) {
                uint8_t l0 = lens[c][0], l1 = lens[c][1];
                uint8_t o0 = l0 > w0 ? (uint8_t)(l0 - w0) : 0, o1 = l1 > w1 ? (uint8_t)(l1 - w1) : 0;
                uint8_t span = o0 > o1 ? o0 : o1;
                uint32_t period = span ? CS_TEXT_HOLD_MS + (span - 1u) * CS_TEXT_STEP_MS + CS_TEXT_END_MS : 1u;
                uint8_t p0 = 0, p1 = 0;
                for (uint32_t t = 0; t <= period; t += 25) {
                    uint8_t a = cs_text_scroll_span(l0, w0, span, CS_TEXT_STEP_MS, t), b = cs_text_scroll_span(l1, w1, span, CS_TEXT_STEP_MS, t);
                    ok &= a <= o0 && b <= o1;
                    if (t < period) {
                        ok &= a >= p0 && a <= p0 + 1u && b >= p1 && b <= p1 + 1u;
                        // In phase: a row that has not reached its end moves exactly when the other does.
                        if (a != p0 && p1 < o1) ok &= b != p1;
                        if (b != p1 && p0 < o0) ok &= a != p0;
                        // The longer row matches the single-row timeline exactly.
                        if (o0 == span) ok &= a == cs_text_scroll(l0, w0, t);
                        if (o1 == span) ok &= b == cs_text_scroll(l1, w1, t);
                    }
                    if (t + 25 > period - CS_TEXT_END_MS && t < period) ok &= a == o0 && b == o1;   // both at their end
                    p0 = a, p1 = b;
                }
                ok &= cs_text_scroll_span(l0, w0, span, CS_TEXT_STEP_MS, period) == 0 && cs_text_scroll_span(l1, w1, span, CS_TEXT_STEP_MS, period) == 0;
                combos++;
            }
        }
    }
    CHECK(ok, "two rows on one clock: %d width and length pairs in phase, each to its end, back together", combos);
    CHECK(cs_text_scroll_span(113, 16, 0, CS_TEXT_STEP_MS, 5000) == 0 &&
          cs_text_scroll_span(113, 0, 97, CS_TEXT_STEP_MS, 5000) == 0 && cs_text_scroll_span(113, 16, 97, 0, 5000) == 0,
          "no span, no room or no step");
    // 113 columns through 16: 97 steps, 2 + 96 x 0.35 + 1.5 = 37.1 s round.
    CHECK(cs_text_scroll(113, 16, 2000 + 95 * 350) == 96 && cs_text_scroll(113, 16, 2000 + 96 * 350) == 97 &&
          cs_text_scroll(113, 16, 37099) == 97 && cs_text_scroll(113, 16, 37100) == 0, "113 in 16: a 37.1 s round");
}

// Reference timeline in 64 bits, for any step.
static uint8_t ref_scroll(uint8_t len, uint8_t w, uint8_t span, uint32_t step, uint32_t t) {
    if (!w || len <= w || !span || !step) return 0;
    uint64_t tt = t % ((uint64_t)CS_TEXT_HOLD_MS + (uint64_t)(span - 1u) * step + CS_TEXT_END_MS);
    if (tt < CS_TEXT_HOLD_MS) return 0;
    uint64_t off = (tt - CS_TEXT_HOLD_MS) / step + 1u, own = (uint64_t)(len - w);
    if (off > span) off = span;
    return (uint8_t)(off < own ? off : own);
}

// The step set from the display config (CsDisplayCfg.scroll_step, 10 ms units, 0 the default).
static void step_tests(void) {
    CHECK(cs_text_step_ms(0) == CS_TEXT_STEP_MS && cs_text_step_ms(35) == 350 && cs_text_step_ms(10) == 100 &&
          cs_text_step_ms(60) == 600 && cs_text_step_ms(250) == 2500, "step of the config byte: 0 is 350 ms, else 10 ms units");
    bool ok = true;
    for (uint8_t len = 1; len < 120; len++)
        for (uint8_t w = 1; w <= 21; w++) {
            uint8_t span = len > w ? (uint8_t)(len - w) : 0u;
            for (uint32_t t = 0; t < 50000; t += 7)
                ok &= cs_text_scroll_span(len, w, span, cs_text_step_ms(0), t) == cs_text_scroll(len, w, t) &&
                      cs_text_scroll_span(len, w, span, 350, t) == ref_scroll(len, w, span, 350, t);
        }
    CHECK(ok, "the default step (byte 0) gives the old timeline at every length, width and time");
    // 20 columns through 16 at each step: held 2 s, a column each step, held 1.5 s at the end, then back.
    static const uint8_t steps[] = {10, 11, 35, 60, 249, 250};
    for (unsigned i = 0; i < sizeof steps; i++) {
        uint32_t st = cs_text_step_ms(steps[i]), period = CS_TEXT_HOLD_MS + 3u * st + CS_TEXT_END_MS;
        ok = cs_text_scroll_span(20, 16, 4, st, 1999) == 0 && cs_text_scroll_span(20, 16, 4, st, 2000) == 1;
        for (uint32_t k = 1; k < 4; k++)
            ok &= cs_text_scroll_span(20, 16, 4, st, 2000 + k * st - 1) == k &&
                  cs_text_scroll_span(20, 16, 4, st, 2000 + k * st) == k + 1;
        ok &= cs_text_scroll_span(20, 16, 4, st, period - 1) == 4 && cs_text_scroll_span(20, 16, 4, st, period) == 0 &&
              cs_text_scroll_span(20, 16, 4, st, period + 2000) == 1;
        CHECK(ok, "20 in 16 at %u ms a column: a step every %u ms, a %u ms round", st, st, period);
    }
    // The slowest step on the longest line: 113 through 16 at 2.5 s, 2 + 96 x 2.5 + 1.5 = 243.5 s round.
    uint32_t st = cs_text_step_ms(250);
    CHECK(cs_text_scroll_span(113, 16, 97, st, 2000 + 95 * st) == 96 &&
          cs_text_scroll_span(113, 16, 97, st, 2000 + 96 * st) == 97 && cs_text_scroll_span(113, 16, 97, st, 243499) == 97 &&
          cs_text_scroll_span(113, 16, 97, st, 243500) == 0, "113 in 16 at 2.5 s: a 243.5 s round");
    // Against the 64-bit reference at and past the extremes, to the end of the 32-bit clock.
    static const uint32_t big[] = {1, 100, 350, 2500, 10000};
    static const uint8_t lens[][3] = {{113, 16, 97}, {113, 1, 112}, {255, 1, 254}, {120, 12, 108}, {40, 21, 19}};
    ok = true;
    uint32_t x = 12345;
    for (unsigned b = 0; b < sizeof big / sizeof big[0]; b++)
        for (unsigned l = 0; l < sizeof lens / sizeof lens[0]; l++)
            for (int r = 0; r < 20000; r++) {
                x ^= x << 13, x ^= x >> 17, x ^= x << 5;
                uint32_t t = r < 3 ? UINT32_MAX - (uint32_t)r : x;
                uint8_t o = cs_text_scroll_span(lens[l][0], lens[l][1], lens[l][2], big[b], t);
                ok &= o == ref_scroll(lens[l][0], lens[l][1], lens[l][2], big[b], t) && o + lens[l][1] <= lens[l][0];
            }
    CHECK(ok, "steps of 1 ms to 10 s, lines to 255 columns, any 32-bit time: as the 64-bit reference, never past the end");
}

static void prog_is(uint32_t pos, uint32_t len, uint8_t w, bool tight, const char *want, int line) {
    char out[32];
    memset(out, 0x55, sizeof out);
    uint8_t n = cs_text_progress(pos, len, out, w, tight);
    CHECK(n == strlen(want) && !strcmp(out, want) && n <= w, "line %d: progress \"%s\" (%u) in %u, want \"%s\"", line, out, n,
          w, want);
}
#define PROG(pos, len, w, tight, want) prog_is(pos, len, w, tight, want, __LINE__)
#define UNK CS_TEXT_UNKNOWN

static void progress_tests(void) {
    PROG(83000, 225000, 21, false, "1:23 / 3:45");
    PROG(83999, 225999, 21, false, "1:23 / 3:45");            // seconds truncate, both alike
    PROG(0, 225000, 21, false, "0:00 / 3:45");
    PROG(225000, 225000, 12, false, "3:45 / 3:45");           // the large font's 12 columns
    PROG(754000, 2700000, 12, false, "12:34/45:00");          // 13 with spaces: the tight form
    PROG(754000, 2700000, 13, false, "12:34 / 45:00");
    PROG(83000, 225000, 9, false, "1:23/3:45");
    PROG(83000, 225000, 8, false, "1:23");                    // too narrow for both: elapsed alone
    PROG(83000, 225000, 21, true, "1:23/3:45");               // tight asked for: never the spaces
    PROG(3599000, 3599000, 21, false, "59:59 / 59:59");
    PROG(754000, 3600000, 21, false, "0:12:34 / 1:00:00");    // hours once the length reaches one, on both
    PROG(3723000, 7384000, 16, false, "1:02:03/2:03:04");     // a 16-column line
    PROG(3723000, 7384000, 12, false, "1:02:03");
    PROG(83000, UNK, 21, false, "1:23");                      // no length: elapsed alone
    PROG(3723000, UNK, 21, false, "1:02:03");                 // and hours from the elapsed time
    PROG(UNK, 225000, 21, false, "--");
    PROG(UNK, UNK, 21, false, "--");
    PROG(4294967294u, 4294967294u, 21, false, "1193:02:47/1193:02:47");   // the largest values fit 21 columns
    PROG(4294967294u, UNK, 21, false, "1193:02:47");
    PROG(4294967294u, 225000, 21, false, "71582:47 / 3:45");  // past the length (callers clamp): still in bounds
    PROG(83000, 225000, 3, false, "1:2");                     // narrower than any form: cut to the width
    PROG(83000, 225000, 0, false, "");
    bool ok = true;
    char out[32];
    for (uint32_t i = 0; i < 200000; i++) {   // every width, any value: within w, NUL-terminated, starts with elapsed
        uint32_t pos = i % 7 == 0 ? UNK : (uint32_t)rand() * 7919u, len = i % 5 == 0 ? UNK : (uint32_t)rand() * 104729u;
        uint8_t w = (uint8_t)(i % 22);
        memset(out, 0x55, sizeof out);
        uint8_t n = cs_text_progress(pos, len, out, w, i & 1);
        ok &= n <= w && out[n] == 0 && strlen(out) == n;
        for (uint8_t k = 0; k < n; k++) ok &= (out[k] >= '0' && out[k] <= '9') || out[k] == ':' || out[k] == '/' || out[k] == ' ' || out[k] == '-';
    }
    CHECK(ok, "random positions, lengths and widths: within the width, digits and separators only");
}

static void stream_is(uint8_t state, const char *codec, uint32_t bps, uint32_t hz, uint8_t cap, const char *want,
                      int line) {
    char out[40];
    memset(out, 0x55, sizeof out);
    CsStream st = { state, codec, bps, hz };
    uint8_t n = cs_text_stream(&st, out, cap);
    CHECK(n == strlen(want) && !strcmp(out, want) && (cap >= sizeof out || (uint8_t)out[cap] == 0x55),
          "line %d: stream gave \"%s\" (%u), want \"%s\"", line, out, n, want);
}

static void stream_tests(void) {
    stream_is(CS_STREAM_OFF, NULL, 0, 0, 17, "Off", __LINE__);
    stream_is(CS_STREAM_IDLE, "SBC", 327993, 44100, 17, "Idle", __LINE__);
    stream_is(CS_STREAM_CONNECTED, NULL, 0, 0, 17, "Connected", __LINE__);
    stream_is(CS_STREAM_NO_RADIO, NULL, 0, 0, 17, "No radio", __LINE__);
    stream_is(CS_STREAM_ON, "SBC", 327993, 44100, 17, "SBC 328k 44.1k", __LINE__);
    stream_is(CS_STREAM_ON, "SBC", 345000, 48000, 17, "SBC 345k 48k", __LINE__);
    stream_is(CS_STREAM_ON, "AAC", 255499, 44100, 17, "AAC 255k 44.1k", __LINE__);
    stream_is(CS_STREAM_ON, "AAC", 255500, 44100, 17, "AAC 256k 44.1k", __LINE__);
    stream_is(CS_STREAM_ON, "AAC", 0, 48000, 17, "AAC 48k", __LINE__);   // the first second: no rate yet
    stream_is(CS_STREAM_ON, "ALAC", 912345, 44100, 17, "ALAC 912k 44.1k", __LINE__);
    stream_is(CS_STREAM_ON, "ALAC", 1411200, 44100, 17, "ALAC 1411k 44.1k", __LINE__);
    stream_is(CS_STREAM_ON, "ALAC", 912345, 44100, 10, "ALAC 912k", __LINE__);   // a short cap cuts
    stream_is(CS_STREAM_ON, "SBC", 327993, 88200, 17, "SBC 328k 88.2k", __LINE__);
    stream_is(7, NULL, 0, 0, 17, "", __LINE__);
    char z = 'Z';
    CsStream st = { CS_STREAM_OFF, NULL, 0, 0 };
    CHECK(cs_text_stream(&st, &z, 0) == 0 && z == 'Z', "cap 0: nothing written");
}

int main(int argc, char **argv) {
    fold_tests();
    fold_fuzz(argc > 1 ? atoi(argv[1]) : 200000);
    join_tests();
    join_fuzz(argc > 1 ? atoi(argv[1]) : 200000);
    scroll_tests();
    span_tests();
    step_tests();
    progress_tests();
    stream_tests();
    return test_summary("cs_text_test");
}
