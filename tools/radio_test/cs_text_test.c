/*
 * cs_text_test.c: the display's text fold (UTF-8 to the font's ASCII), the scroll timeline and the track
 * progress line (firmware/DSPi/control_surfaces_text.c). Optional argument: random fold rounds.
 */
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
    for (uint8_t len = 1; len < 64; len++) {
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

int main(int argc, char **argv) {
    fold_tests();
    fold_fuzz(argc > 1 ? atoi(argv[1]) : 200000);
    scroll_tests();
    progress_tests();
    return test_summary("cs_text_test");
}
