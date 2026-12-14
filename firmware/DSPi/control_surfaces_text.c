/*
 * control_surfaces_text.c: see control_surfaces_text.h.
 */
#include "control_surfaces_text.h"

#define DROP   '\1'   // the code point shows nothing (zero-width, soft hyphen, bidi marks)
#define DOTS   '\2'   // the ellipsis, three columns

// U+00A0..U+017F: Latin-1 symbols, then Latin-1 and Latin Extended-A letters as their base letter.
static const char k_latin[] = " !cL?Y|S\"Ca<-" "\1" "R-" "o+23'uP.,1o>????"
                               "AAAAAAACEEEEIIII" "DNOOOOOxOUUUUYTs" "aaaaaaaceeeeiiii" "dnooooo/ouuuuyty"
                               "AaAaAaCcCcCcCcDd" "DdEeEeEeEeEeGgGg" "GgGgHhHhIiIiIiIi" "IiIiJjKkkLlLlLlL"
                               "lLlNnNnNnnNnOoOo" "OoOoRrRrRrSsSsSs" "SsTtTtTtUuUuUuUu" "UuUuWwYyYZzZzZzs";
_Static_assert(sizeof k_latin == 0x180 - 0xA0 + 1, "U+00A0..U+017F");

// U+2000..U+203A: spaces, zero-width marks, dashes, quotes and the rest of general punctuation.
static const char k_punct[] = "           " "\1\1\1\1\1" "------|_" "''," "'" "\"\"\"\"" "++*>." "." "\2" "-"
                              "  " "\1\1\1\1\1" " " "%%'\"\"`\"\"^<>";
_Static_assert(sizeof k_punct == 0x203B - 0x2000 + 1, "U+2000..U+203A");

// One code point from p (NUL terminated): its byte count, *cp 0xFFFD for a malformed or overlong
// sequence. A sequence cut short is one bad code point, and the byte that cut it decodes on its own.
static uint8_t utf8_next(const uint8_t *p, uint32_t *cp) {
    uint8_t c = p[0], k;
    uint32_t v, min;
    if (c < 0x80u) {
        *cp = c;
        return 1;
    }
    if (c >= 0xC2u && c <= 0xDFu) {
        k = 2, v = c & 0x1Fu, min = 0x80u;
    } else if ((c & 0xF0u) == 0xE0u) {
        k = 3, v = c & 0x0Fu, min = 0x800u;
    } else if (c >= 0xF0u && c <= 0xF4u) {
        k = 4, v = c & 0x07u, min = 0x10000u;
    } else {
        *cp = 0xFFFDu;
        return 1;
    }
    for (uint8_t i = 1; i < k; i++) {
        if ((p[i] & 0xC0u) != 0x80u) {   // also stops at the NUL
            *cp = 0xFFFDu;
            return i;
        }
        v = v << 6 | (p[i] & 0x3Fu);
    }
    *cp = v < min || v > 0x10FFFFu || (v >= 0xD800u && v <= 0xDFFFu) ? 0xFFFDu : v;
    return k;
}

static char fold_cp(uint32_t cp) {
    if (cp < 0x20u || (cp >= 0x7Fu && cp < 0xA0u)) return ' ';   // controls
    if (cp < 0x7Fu) return (char)cp;
    if (cp < 0x180u) return k_latin[cp - 0xA0u];   // cp >= 0xA0 here
    if (cp >= 0x300u && cp < 0x370u) return DROP;   // combining marks: the base letter stands alone
    if (cp >= 0x2000u && cp < 0x2000u + sizeof k_punct - 1u) return k_punct[cp - 0x2000u];
    if (cp == 0x2212u) return '-';   // minus sign
    if (cp == 0xFEFFu || (cp >= 0xFE00u && cp <= 0xFE0Fu)) return DROP;   // BOM, variation selectors
    return '?';
}

uint8_t cs_text_fold(const char *s, char *out, uint8_t cap) {
    const uint8_t *p = (const uint8_t *)s;
    uint8_t n = 0;
    if (!cap) return 0;
    while (*p && n + 1u < cap) {
        uint32_t cp;
        p += utf8_next(p, &cp);
        char c = fold_cp(cp);
        if (c == DROP) continue;
        if (c != DOTS) {
            out[n++] = c;
            continue;
        }
        for (uint8_t i = 0; i < 3 && n + 1u < cap; i++) out[n++] = '.';
    }
    out[n] = '\0';
    return n;
}

uint8_t cs_text_scroll_span(uint8_t len, uint8_t w, uint8_t span, uint32_t step_ms, uint32_t t_ms) {
    if (!w || len <= w || !span || !step_ms) return 0;
    uint32_t own = (uint32_t)(len - w);
    t_ms %= CS_TEXT_HOLD_MS + (span - 1u) * step_ms + CS_TEXT_END_MS;
    if (t_ms < CS_TEXT_HOLD_MS) return 0;
    uint32_t off = (t_ms - CS_TEXT_HOLD_MS) / step_ms + 1u;
    if (off > span) off = span;
    return (uint8_t)(off < own ? off : own);
}

uint8_t cs_text_scroll(uint8_t len, uint8_t w, uint32_t t_ms) {
    return cs_text_scroll_span(len, w, len > w ? (uint8_t)(len - w) : 0u, CS_TEXT_STEP_MS, t_ms);
}

// A field folded and trimmed one character at a time, so comparing two needs no buffer.
typedef struct {
    const uint8_t *p;
    uint8_t sp, dots;   // inner spaces and ellipsis dots still owed
    char held;          // the character after those spaces
    bool started;       // past the leading spaces
} FoldIt;

static void fold_it(FoldIt *it, const char *s) {
    *it = (FoldIt){ (const uint8_t *)(s ? s : ""), 0, 0, 0, false };
}

// The next character of the trimmed fold, 0 at its end (trailing spaces never come out).
static char fold_next(FoldIt *it) {
    if (it->sp) return it->sp--, ' ';
    if (it->held) {
        char c = it->held;
        it->held = 0;
        return c;
    }
    if (it->dots) return it->dots--, '.';
    uint8_t sp = 0;
    while (*it->p) {
        uint32_t cp;
        it->p += utf8_next(it->p, &cp);
        char c = fold_cp(cp);
        if (c == DROP) continue;
        if (c == ' ') {
            sp = (uint8_t)(sp + it->started);
            continue;
        }
        it->started = true;
        if (c == DOTS) c = '.', it->dots = 2;
        if (!sp) return c;
        it->sp = (uint8_t)(sp - 1u), it->held = c;
        return ' ';
    }
    return 0;
}

// s folded and trimmed into out; *cut when cap stopped it short (what fits is a prefix of the whole).
static uint8_t fold_trim(const char *s, char *out, uint8_t cap, bool *cut) {
    FoldIt it;
    uint8_t n = 0;
    char c;
    fold_it(&it, s);
    *cut = false;
    if (!cap) return 0;
    while ((c = fold_next(&it))) {
        if (n + 1u >= cap) {
            *cut = true;
            break;
        }
        out[n++] = c;
    }
    while (n && out[n - 1u] == ' ') n--;
    out[n] = '\0';
    return n;
}

static char lower(char c) { return c >= 'A' && c <= 'Z' ? (char)(c + ('a' - 'A')) : c; }

// b repeats dup once both are folded and trimmed, alone or with " - Single" after it, in any case.
static bool repeats(const char *b, const char *dup) {
    static const char k_single[] = " - single";
    FoldIt ib, id;
    char cb, cd;
    bool any = false;
    fold_it(&ib, b);
    fold_it(&id, dup);
    while ((cd = fold_next(&id))) {
        if (lower(fold_next(&ib)) != lower(cd)) return false;
        any = true;
    }
    uint8_t i = 0;
    while ((cb = fold_next(&ib))) {
        if (i == sizeof k_single - 1u || lower(cb) != k_single[i]) return false;
        i++;
    }
    return any && (i == 0 || i == sizeof k_single - 1u);
}

uint8_t cs_text_join(const char *a, const char *b, const char *dup, char *out, uint8_t cap) {
    bool cut;
    uint8_t n = fold_trim(a, out, cap, &cut);
    unsigned at = n ? n + 3u : 0u;   // where b goes, after the separator
    if (cut || at + 1u >= cap || (dup && repeats(b, dup))) return n;
    uint8_t k = fold_trim(b, out + at, (uint8_t)(cap - at), &cut);
    if (!k) {
        out[n] = '\0';
        return n;
    }
    if (n) out[n] = ' ', out[n + 1u] = '-', out[n + 2u] = ' ';
    return (uint8_t)(at + k);
}

static uint8_t put_num(char *o, uint32_t v, uint8_t min_digits) {
    char d[10];
    uint8_t k = 0;
    do {
        d[k++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v || k < min_digits);
    for (uint8_t i = 0; i < k; i++) o[i] = d[k - 1u - i];
    return k;
}

// m:ss, or h:mm:ss with hours (up to 1193 h, 10 columns).
static uint8_t put_time(char *o, uint32_t ms, bool hours) {
    uint32_t s = ms / 1000u, m = s / 60u;
    uint8_t n = hours ? put_num(o, m / 60u, 1) : 0u;
    if (hours) o[n++] = ':';
    n = (uint8_t)(n + put_num(o + n, hours ? m % 60u : m, hours ? 2u : 1u));
    o[n++] = ':';
    return (uint8_t)(n + put_num(o + n, s % 60u, 2));
}

uint8_t cs_text_progress(uint32_t pos_ms, uint32_t len_ms, char *out, uint8_t w, bool tight) {
    char b[24];   // two 10-column times and " / "
    uint8_t n;
    if (pos_ms == CS_TEXT_UNKNOWN) {
        b[0] = b[1] = '-';
        n = 2;
    } else {
        bool known = len_ms != CS_TEXT_UNKNOWN, hours = (known ? len_ms : pos_ms) >= 3600000u;
        uint8_t e = put_time(b, pos_ms, hours);
        n = e;
        if (known) {
            char t[10];
            uint8_t tn = put_time(t, len_ms, hours);
            bool sp = !tight && e + 3u + tn <= w;
            if (e + (sp ? 3u : 1u) + tn <= w) {
                if (sp) b[n++] = ' ';
                b[n++] = '/';
                if (sp) b[n++] = ' ';
                for (uint8_t i = 0; i < tn; i++) b[n++] = t[i];
            }
        }
    }
    if (n > w) n = w;
    for (uint8_t i = 0; i < n; i++) out[i] = b[i];
    out[n] = '\0';
    return n;
}

uint8_t cs_text_stream(const CsStream *s, char *out, uint8_t cap) {
    static const char *const k_word[] = { "Off", "Idle", "Connected", "", "No radio" };
    char b[32];   // a 4-letter codec and two 10-digit numbers fit with their units
    uint8_t n = 0;
    const char *w = s->state < sizeof k_word / sizeof k_word[0] ? k_word[s->state] : "";
    if (s->state != CS_STREAM_ON) {
        while (w[n]) b[n] = w[n], n++;
    } else {
        for (const char *c = s->codec ? s->codec : ""; *c && n < 4u; c++) b[n++] = *c;
        b[n++] = ' ';
        if (s->bps) {   // whole kbit/s: a wobble below that never reaches the glass
            n = (uint8_t)(n + put_num(b + n, (s->bps + 500u) / 1000u, 1));
            b[n++] = 'k';
            b[n++] = ' ';
        }
        uint32_t tenths = (s->hz + 50u) / 100u;   // 44.1k, 48k
        n = (uint8_t)(n + put_num(b + n, tenths / 10u, 1));
        if (tenths % 10u) b[n++] = '.', b[n++] = (char)('0' + tenths % 10u);
        b[n++] = 'k';
    }
    if (!cap) return 0;
    if (n >= cap) n = (uint8_t)(cap - 1u);
    for (uint8_t i = 0; i < n; i++) out[i] = b[i];
    out[n] = '\0';
    return n;
}
