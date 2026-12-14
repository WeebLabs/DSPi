/*
 * control_surfaces_text.h: free text on the display (the Bluetooth now playing and stream pages), SDK-free:
 * UTF-8 folded to the font's ASCII, track lines joined from fields, the sideways scroll of a line wider than its row,
 * track times and stream summaries.
 * Spec: Documentation/Features/control_surfaces_display_spec.md, "Text pages".
 */
#ifndef CONTROL_SURFACES_TEXT_H
#define CONTROL_SURFACES_TEXT_H

#include <stdbool.h>
#include <stdint.h>

// Scroll timeline: the start held, one column a step, the end held, then back to the start.
#define CS_TEXT_HOLD_MS  2000u
#define CS_TEXT_STEP_MS  350u    // the default step; both lines of a page cost at most ~26 ms of bus (spec, "Text pages")
#define CS_TEXT_END_MS   1500u
#define CS_TEXT_POP_STEP_MS 500u   // a track change pop-up, whatever the page step

// Step of CsDisplayCfg.scroll_step (10 ms units, range-checked by the caller): 0 is the default.
static inline uint32_t cs_text_step_ms(uint8_t scroll_step) {
    return scroll_step ? scroll_step * 10u : CS_TEXT_STEP_MS;
}

// s folded into out (cap bytes, NUL included): ASCII 32..126 only. Returns the length.
uint8_t cs_text_fold(const char *s, char *out, uint8_t cap);
// First column shown t_ms into the scroll of a len-column line through a w-column window (0 when it fits),
// at the default step.
uint8_t cs_text_scroll(uint8_t len, uint8_t w, uint32_t t_ms);
// The same for rows sharing one clock, step_ms a column (1 ms to 10 s): span is the widest len - w among
// them, so all step together and a shorter row waits at its end until the longest has finished.
uint8_t cs_text_scroll_span(uint8_t len, uint8_t w, uint8_t span, uint32_t step_ms, uint32_t t_ms);
// Folded and trimmed fields a and b joined by " - ", an empty one dropped with its separator. b is also
// dropped when it repeats dup, alone or with " - Single" (a single's album). NULL reads "". A short cap cuts
// the line, never inside the separator.
uint8_t cs_text_join(const char *a, const char *b, const char *dup, char *out, uint8_t cap);

#define CS_TEXT_UNKNOWN  0xFFFFFFFFu
// Track progress into out (w + 1 bytes or more): "1:23 / 3:45", else "1:23/3:45" (first choice when tight),
// else the elapsed time alone, whichever fits w; hours once the length reaches one. "--" with no position.
uint8_t cs_text_progress(uint32_t pos_ms, uint32_t len_ms, char *out, uint8_t w, bool tight);

// One wireless stream as a stream page shows it (bt_audio_stream_facts(), airplay_stream_facts()).
enum { CS_STREAM_OFF = 0, CS_STREAM_IDLE, CS_STREAM_CONNECTED, CS_STREAM_ON, CS_STREAM_NO_RADIO };
typedef struct CsStream {
    uint8_t     state;   // CS_STREAM_*; the rest is read only while CS_STREAM_ON
    const char *codec;   // "SBC", "AAC", "ALAC"
    uint32_t    bps;     // payload bit/s, 0 while not yet known
    uint32_t    hz;      // sample rate
} CsStream;
// The state word, or "SBC 328k 44.1k" (the bitrate left out while unknown), into out (cap bytes). Returns the length.
uint8_t cs_text_stream(const CsStream *s, char *out, uint8_t cap);

#endif // CONTROL_SURFACES_TEXT_H
