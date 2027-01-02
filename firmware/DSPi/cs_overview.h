/*
 * cs_overview.h: the overview page of a 128x64 graphic OLED (CS_DPAGE_OVERVIEW), SDK-free: volume, sample format,
 * the states that change what is heard, a volume bar and two input level bars, drawn into a page-ordered framebuffer.
 * Spec: Documentation/Features/control_surfaces_display_spec.md, "Overview page".
 */
#ifndef CS_OVERVIEW_H
#define CS_OVERVIEW_H

#include <stdbool.h>
#include <stdint.h>

#define CS_OVERVIEW_W      128
#define CS_OVERVIEW_ROWS   8      // of 8 pixels, as the panel takes them
#define CS_OVERVIEW_DRIFT  3      // pixels the picture may move right and down
#define CS_OVERVIEW_SPAN   (CS_OVERVIEW_W - CS_OVERVIEW_DRIFT)

// CsOverview.flags
#define CS_OVERVIEW_MUTED  0x01   // in place of the number
#define CS_OVERVIEW_LOUD   0x02
#define CS_OVERVIEW_CLIP   0x04
#define CS_OVERVIEW_EDIT   0x08
#define CS_OVERVIEW_BAR    0x10
#define CS_OVERVIEW_USER   0x20   // other_db is the User Volume
#define CS_OVERVIEW_MASTER 0x40   // other_db is the Master Volume

// What the picture shows, apart from the level bars.  No padding, so two compare with memcmp().
typedef struct {
    int16_t  tenths;              // the page's volume, 0.1 dB
    uint16_t rate_100hz;          // 441, 480, 960
    int8_t   other_db;            // the volume the page is not about, whole dB
    uint8_t  bits;                // 0 = unknown, left out
    uint8_t  bar_px;              // cs_overview_px() of the volume
    uint8_t  flags;
    char     label[20];           // in place of the format; empty = none
} CsOverview;
_Static_assert(sizeof(CsOverview) == 28, "CsOverview has padding");

// Draws one of CS_OVERVIEW_PARTS parts, moved by dx and dy; part 0 clears first.  In parts because the whole picture
// holds up the audio loop long enough to drain an output ring.  font is the driver's 5x8 font from ' '.
#define CS_OVERVIEW_PARTS  3
void cs_overview_draw(uint8_t fb[CS_OVERVIEW_ROWS][CS_OVERVIEW_W], const CsOverview *v, const uint8_t (*font)[5],
                      uint8_t dx, uint8_t dy, uint8_t part);

// Pixels of a bar lit by db, -60..0 dB over CS_OVERVIEW_SPAN.
uint8_t cs_overview_px(float db);

// The place of the picture after so many minutes: a small loop, so no edge wears in one place.
void cs_overview_drift(uint32_t minutes, uint8_t *dx, uint8_t *dy);

// The level bars are not drawn but laid over a row as it is sent, so a moving level costs no drawing.
#define CS_OVERVIEW_METER_Y(ch)  ((ch) ? 58u : 54u)
#define CS_OVERVIEW_METER_H      2u

// Rows level bar ch covers, a bit each.
static inline uint8_t cs_overview_meter_rows(uint8_t ch, uint8_t dy) {
    const unsigned y = CS_OVERVIEW_METER_Y(ch) + dy;
    return (uint8_t)(1u << (y >> 3) | 1u << ((y + CS_OVERVIEW_METER_H - 1u) >> 3));
}

// The pixels level bar ch lights in any of its columns on a row.
static inline uint8_t cs_overview_meter_mask(uint8_t ch, uint8_t dy, uint8_t row) {
    const unsigned y = CS_OVERVIEW_METER_Y(ch) + dy, bits = ((1u << CS_OVERVIEW_METER_H) - 1u) << (y & 7u);
    return row == y >> 3 ? (uint8_t)bits : row == (y >> 3) + 1u ? (uint8_t)(bits >> 8) : 0u;
}

#endif // CS_OVERVIEW_H
