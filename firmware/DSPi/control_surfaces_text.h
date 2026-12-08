/*
 * control_surfaces_text.h: free text on the display (the Bluetooth now playing pages), SDK-free:
 * UTF-8 folded to the font's ASCII, and the sideways scroll of a line wider than its row.
 * Spec: Documentation/Features/control_surfaces_display_spec.md, "Text pages".
 */
#ifndef CONTROL_SURFACES_TEXT_H
#define CONTROL_SURFACES_TEXT_H

#include <stdint.h>

// Scroll timeline: the start held, one column a step, the end held, then back to the start.
#define CS_TEXT_HOLD_MS  2000u
#define CS_TEXT_STEP_MS  350u    // a row costs at most ~18 ms of bus (spec, "Text pages")
#define CS_TEXT_END_MS   1500u

// s folded into out (cap bytes, NUL included): ASCII 32..126 only. Returns the length.
uint8_t cs_text_fold(const char *s, char *out, uint8_t cap);
// First column shown t_ms into the scroll of a len-column line through a w-column window (0 when it fits).
uint8_t cs_text_scroll(uint8_t len, uint8_t w, uint32_t t_ms);

#endif // CONTROL_SURFACES_TEXT_H
