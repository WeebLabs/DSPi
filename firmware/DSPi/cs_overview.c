/*
 * cs_overview.c: see cs_overview.h. Integer text only: the firmware's printf is built without %f.
 */
#include "cs_overview.h"
#include "cs_overview_font.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Pixel rows of the picture before it moves.
#define Y_TOP      0
#define Y_NUMBER   13
#define Y_BAR      45
#define BAR_H      5
#define GLYPH_GAP  3      // between large glyphs
#define UNIT_GAP   5      // number to "dB"
#define CHAR_W     6      // small font pitch
#define TOP_CHARS  ((CS_OVERVIEW_SPAN + 1) / CHAR_W)   // the last one needs no gap after it

typedef struct { uint8_t (*fb)[CS_OVERVIEW_W]; uint8_t dx, dy; } Canvas;

// One pixel column, bit 0 at y.
static void column(const Canvas *c, int x, int y, uint32_t bits) {
    x += c->dx;
    y += c->dy;
    if (x < 0 || x >= CS_OVERVIEW_W) return;
    int row = y >> 3;
    const int down = y & 7;
    c->fb[row][x] |= (uint8_t)(bits << down);
    for (bits >>= 8 - down; bits && ++row < CS_OVERVIEW_ROWS; bits >>= 8) c->fb[row][x] |= (uint8_t)bits;
}

static void box(const Canvas *c, int x, int y, int w, int h) {
    for (int i = 0; i < w; i++) column(c, x + i, y, (1u << h) - 1u);
}

static void small_text(const Canvas *c, int x, int y, const char *s, const uint8_t (*font)[5]) {
    for (; *s; s++, x += CHAR_W) {
        const uint8_t *g = font[(*s < 32 || *s > 126) ? 0 : *s - 32];
        for (int i = 0; i < 5; i++) column(c, x + i, y, g[i]);
    }
}

// Proportional text in a generated font; returns its width.  c NULL only measures.
static int large_text(const Canvas *c, int x, int y, const char *s, const OverviewGlyph *set, unsigned n,
                      const uint32_t *cols) {
    int w = 0;
    for (; *s; s++) {
        unsigned i = 0;
        while (i < n && set[i].c != *s) i++;
        if (i == n) continue;
        for (int k = 0; c && k < set[i].w; k++) column(c, x + w + k, y, cols[set[i].at + k]);
        w += set[i].w + GLYPH_GAP;
    }
    return w ? w - GLYPH_GAP : 0;
}
#define NUMBER(c, x, y, s) large_text(c, x, y, s, overview_number, sizeof overview_number / sizeof *overview_number, \
                                      overview_number_cols)
#define UNIT(c, x, y, s)   large_text(c, x, y, s, overview_unit, sizeof overview_unit / sizeof *overview_unit, \
                                      overview_unit_cols)

static void top_line(const Canvas *c, const CsOverview *v, const uint8_t (*font)[5]) {
    // The states right, in this order; those without room go, the least telling first.
    char other[12] = "";
    if (v->flags & (CS_OVERVIEW_USER | CS_OVERVIEW_MASTER))
        snprintf(other, sizeof other, "%s%d", (v->flags & CS_OVERVIEW_USER) ? "USER" : "MASTER", v->other_db);
    const char *const word[4] = {(v->flags & CS_OVERVIEW_CLIP) ? "CLIP" : "", other,
                                 (v->flags & CS_OVERVIEW_LOUD) ? "LOUD" : "",
                                 (v->flags & CS_OVERVIEW_EDIT) ? "EDIT" : ""};
    static const uint8_t k_rank[4] = {0, 3, 1, 2};
    bool keep[4] = {false};
    int used = 0;   // characters, with the space before each but the first
    for (int i = 0; i < 4; i++) {
        const int n = (int)strlen(word[k_rank[i]]), with = used + n + (used ? 1 : 0);
        if (!n || with > TOP_CHARS) continue;
        keep[k_rank[i]] = true;
        used = with;
    }
    char right[TOP_CHARS + 2] = "";
    for (int i = 0; i < 4; i++) {
        if (!keep[i]) continue;
        if (right[0]) strcat(right, " ");
        strcat(right, word[i]);
    }

    const int room = TOP_CHARS - used - (used ? 1 : 0);
    char left[24] = "";
    if (v->label[0]) {
        snprintf(left, sizeof left, "%.*s", room > 0 ? room : 0, v->label);
    } else {
        char rate[8], bits[8] = "";
        if (v->rate_100hz % 10u) snprintf(rate, sizeof rate, "%u.%u", v->rate_100hz / 10u % 1000u, v->rate_100hz % 10u);
        else snprintf(rate, sizeof rate, "%u", v->rate_100hz / 10u % 1000u);
        if (v->bits) snprintf(bits, sizeof bits, " %u-bit", v->bits);
        int n = snprintf(left, sizeof left, "%s kHz%s", rate, bits);
        if (n > room) {
            if (v->bits) snprintf(bits, sizeof bits, "/%u", v->bits);
            n = snprintf(left, sizeof left, "%sk%s", rate, bits);
        }
        if (n > room) left[0] = '\0';
    }
    small_text(c, 0, Y_TOP, left, font);
    small_text(c, CS_OVERVIEW_SPAN + 1 - used * CHAR_W, Y_TOP, right, font);
}

static void number(const Canvas *c, const CsOverview *v) {
    if (v->flags & CS_OVERVIEW_MUTED) {
        NUMBER(c, (CS_OVERVIEW_SPAN - NUMBER(NULL, 0, 0, "MUTED")) / 2, Y_NUMBER, "MUTED");
        return;
    }
    char num[12];
    const int a = abs(v->tenths);
    snprintf(num, sizeof num, "%s%d.%d", v->tenths < 0 ? "-" : "", a / 10, a % 10);
    const int w = NUMBER(NULL, 0, 0, num), u = UNIT_GAP + UNIT(NULL, 0, 0, "dB");
    const bool unit = w + u <= CS_OVERVIEW_SPAN;   // "-127.0" fills the line alone
    const int x = (CS_OVERVIEW_SPAN - w - (unit ? u : 0)) / 2;
    NUMBER(c, x, Y_NUMBER, num);
    if (unit) UNIT(c, x + w + UNIT_GAP, Y_NUMBER + OVERVIEW_NUMBER_H - OVERVIEW_UNIT_H, "dB");
}

void cs_overview_draw(uint8_t fb[CS_OVERVIEW_ROWS][CS_OVERVIEW_W], const CsOverview *v, const uint8_t (*font)[5],
                      uint8_t dx, uint8_t dy, uint8_t part) {
    const Canvas c = {fb, dx, dy};
    if (part == 0) {
        memset(fb, 0, CS_OVERVIEW_ROWS * CS_OVERVIEW_W);
        top_line(&c, v, font);
    } else if (part == 1) {
        number(&c, v);
    } else if (v->flags & CS_OVERVIEW_BAR) {
        // The rest of the range is a thin line, so little of the panel stays lit.
        box(&c, 0, Y_BAR, v->bar_px, BAR_H);
        box(&c, v->bar_px, Y_BAR + BAR_H / 2, CS_OVERVIEW_SPAN - v->bar_px, 1);
    }
}

uint8_t cs_overview_px(float db) {
    const float n = (db + 60.0f) * (1.0f / 60.0f);
    return (uint8_t)((n < 0.0f ? 0.0f : n > 1.0f ? 1.0f : n) * CS_OVERVIEW_SPAN + 0.5f);
}

void cs_overview_drift(uint32_t minutes, uint8_t *dx, uint8_t *dy) {
    static const uint8_t k_at[12][2] = {{0, 0}, {1, 0}, {2, 0}, {3, 0}, {3, 1}, {3, 2},
                                        {3, 3}, {2, 3}, {1, 3}, {0, 3}, {0, 2}, {0, 1}};
    const uint8_t *at = k_at[minutes % 12u];
    *dx = at[0];
    *dy = at[1];
}
