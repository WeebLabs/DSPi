/*
 * iec61937.h; IEC 61937 data-burst and raw DTS CD detector for the S/PDIF
 * input.
 *
 * Header-only and SDK-free so the host harness (tools/iec61937_test) compiles
 * the same code the firmware runs.  Phase 0 of the AC-3 / DTS plan: see
 * Documentation/Features/ac3_dts_decoding_plan.md and the architecture doc's
 * "IEC 61937 Bitstream Detection" section.
 */

#ifndef IEC61937_H
#define IEC61937_H

#include <stdint.h>
#include <stdbool.h>

#define IEC61937_PA               0xF872u
#define IEC61937_PB               0x4E1Fu

// Pc data types (bits 4:0) this firmware recognises.
#define IEC61937_TYPE_NULL        0
#define IEC61937_TYPE_AC3         1
#define IEC61937_TYPE_PAUSE       3
#define IEC61937_TYPE_DTS1        11
#define IEC61937_TYPE_DTS2        12
#define IEC61937_TYPE_DTS3        13
#define IEC61937_TYPE_NONE        0xFF   // no burst seen yet

// Reported format (SpdifBitstreamStatus.format, NOTIFY_EVT_SPDIF_FORMAT).
#define IEC61937_FORMAT_PCM       0
#define IEC61937_FORMAT_AC3       1
#define IEC61937_FORMAT_DTS       2
#define IEC61937_FORMAT_OTHER     3      // burst of another type, or non-audio flag only

// Words (not frames) a burst keeps the input muted after its preamble.  Two
// DTS type III periods (2048 frames each) is the longest legal gap between
// preambles; 8192 words = 4096 frames covers it with margin at every rate.
#define IEC61937_HOLD_WORDS       8192u
#define IEC61937_PAPB             ((IEC61937_PA << 16) | IEC61937_PB)

// Raw DTS CD (no preamble): the 14-bit little-endian sync as three carrier
// words, the third under a mask.  One frame is 2048 bytes, 1024 words.
#define DTSCD_SYNC01              0x1FFFE800u
#define DTSCD_SYNC2               0x07F0u
#define DTSCD_SYNC2_MASK          0xFFF0u
#define DTSCD_PERIOD_WORDS        1024u
#define DTSCD_FRAME_BYTES         2048u

// Detector phases.  SYNC2 and CD each last one word.
#define IEC61937_PHASE_SCAN       0
#define IEC61937_PHASE_PC         1      // next word is Pc
#define IEC61937_PHASE_PD         2      // next word is Pd
#define IEC61937_PHASE_SYNC2      3      // DTS CD sync words 0 and 1 seen
#define IEC61937_PHASE_CD         4      // DTS CD sync matched on the last word

// Raw DTS CD state.  PENDING mutes but never decodes.
#define DTSCD_NONE                0
#define DTSCD_PENDING             1      // one sync, no confirmation yet
#define DTSCD_CONFIRMED           2      // a sync one period after the last

typedef struct {
    uint32_t prev;         // last two payload words, newest in the low half
    uint8_t  phase;        // IEC61937_PHASE_*
    uint8_t  data_type;    // Pc bits 4:0 of the last burst, IEC61937_TYPE_NONE if none
    uint8_t  pc_error;     // Pc bit 7 (error flag) of the last burst
    uint8_t  format;       // IEC61937_FORMAT_* derived from data_type
    uint8_t  cd;           // DTSCD_* of the last raw DTS CD sync
    uint16_t pd;           // Pd of the last burst (length in bits, AC-3 and DTS core alike)
    uint16_t period;       // frames between the last two preambles (0 = unknown)
    uint32_t hold;         // words of mute remaining (0 = not holding)
    uint32_t words;        // words fed since reset (wraps)
    uint32_t pa_word;      // words at the last preamble's Pb
    uint32_t cd_word;      // words at the last DTS CD sync's third word
    uint32_t burst_count;  // preambles (and confirmed DTS CD syncs) seen since reset
} Iec61937Detector;

static inline void iec61937_reset(Iec61937Detector *d) {
    d->prev = 0;
    d->phase = IEC61937_PHASE_SCAN;
    d->data_type = IEC61937_TYPE_NONE;
    d->pc_error = 0;
    d->format = IEC61937_FORMAT_PCM;
    d->cd = DTSCD_NONE;
    d->pd = 0;
    d->period = 0;
    d->hold = 0;
    d->words = 0;
    d->pa_word = 0;
    d->cd_word = 0;
    d->burst_count = 0;
}

// Null and pause bursts carry no data type of their own; they keep the
// format of the data burst they follow so a host does not see PCM flicker.
static inline uint8_t iec61937_format_for(uint8_t data_type, uint8_t current) {
    switch (data_type) {
        case IEC61937_TYPE_AC3:  return IEC61937_FORMAT_AC3;
        case IEC61937_TYPE_DTS1:
        case IEC61937_TYPE_DTS2:
        case IEC61937_TYPE_DTS3: return IEC61937_FORMAT_DTS;
        case IEC61937_TYPE_NULL:
        case IEC61937_TYPE_PAUSE:
            return current == IEC61937_FORMAT_PCM ? IEC61937_FORMAT_OTHER : current;
        default:                 return IEC61937_FORMAT_OTHER;
    }
}

// A raw DTS CD sync just matched.  Only a 14-bit payload's own sync is
// ignored: its third word is 5 words after Pb (Pb sets the hold, Pc, Pd and
// three sync words each decrement it first).  The first sync mutes one period;
// a sync exactly one period later confirms the stream.
#define DTSCD_IN_BURST_HOLD       (IEC61937_HOLD_WORDS - 5u)
__attribute__((always_inline))
static inline void iec61937_dtscd_sync(Iec61937Detector *d) {
    if (d->cd == DTSCD_NONE && d->hold == DTSCD_IN_BURST_HOLD) return;
    uint32_t dist = d->words - d->cd_word;
    bool in_step = dist == DTSCD_PERIOD_WORDS ||
                   (d->cd == DTSCD_CONFIRMED && d->hold && dist % DTSCD_PERIOD_WORDS == 0);
    d->phase = IEC61937_PHASE_CD;
    d->cd_word = d->words;
    if (d->cd != DTSCD_NONE && in_step) {
        d->cd = DTSCD_CONFIRMED;
        d->hold = IEC61937_HOLD_WORDS;
        d->format = IEC61937_FORMAT_DTS;
        d->data_type = IEC61937_TYPE_NONE;
        d->pc_error = 0;
        d->pd = (uint16_t)(DTSCD_FRAME_BYTES * 8u);
        d->period = (uint16_t)(dist / 2u <= 0xFFFFu ? dist / 2u : 0u);
        d->burst_count++;
        return;
    }
    // A stream whose hold still runs (bursts, or a confirmed CD) keeps its format.
    if (!d->hold) d->format = IEC61937_FORMAT_OTHER;
    d->cd = DTSCD_PENDING;
    if (d->hold < DTSCD_PERIOD_WORDS) d->hold = DTSCD_PERIOD_WORDS;
}

// The rare path (a preamble, then its Pc and Pd, or a DTS CD sync) is kept
// out of line so the per-word feed stays a few instructions when inlined into
// a -O3 loop; the including file may define IEC61937_COLD_ATTR to place it in RAM.
#ifndef IEC61937_COLD_ATTR
#define IEC61937_COLD_ATTR __attribute__((noinline, unused))
#endif
IEC61937_COLD_ATTR
static void iec61937_event(Iec61937Detector *d, uint16_t w) {
    switch (d->phase) {
    case IEC61937_PHASE_PC:
        d->data_type = (uint8_t)(w & 0x1Fu);
        d->pc_error  = (uint8_t)((w >> 7) & 1u);
        d->format    = iec61937_format_for(d->data_type, d->format);
        d->phase = IEC61937_PHASE_PD;
        return;
    case IEC61937_PHASE_PD:
        d->pd = w;
        d->phase = IEC61937_PHASE_SCAN;
        return;
    case IEC61937_PHASE_SYNC2:
        d->phase = IEC61937_PHASE_SCAN;
        if ((w & DTSCD_SYNC2_MASK) == DTSCD_SYNC2) iec61937_dtscd_sync(d);
        return;
    case IEC61937_PHASE_CD:
        d->phase = IEC61937_PHASE_SCAN;
        return;
    default:
        break;
    }
    if (d->prev == DTSCD_SYNC01) { d->phase = IEC61937_PHASE_SYNC2; return; }
    // Pb: words counts it, so the Pa-to-Pa distance is the same as Pb to Pb.
    uint32_t words = d->words - d->pa_word;
    if (d->burst_count > 0 && words / 2u <= 0xFFFFu) d->period = (uint16_t)(words / 2u);
    d->pa_word = d->words;
    d->burst_count++;
    d->hold = IEC61937_HOLD_WORDS;
    d->cd = DTSCD_NONE;
    d->phase = IEC61937_PHASE_PC;
}

// Feed one S/PDIF word (payload in the top 16 of its 24 audio bits).  Returns
// true while the input must stay muted.  Pa/Pb and the DTS CD sync match
// across consecutive words whatever their subframe parity, each with one
// compare on the word pair; keep it that way (this runs per word in RAM).
static inline bool iec61937_feed(Iec61937Detector *d, uint32_t spdif_word) {
    uint16_t w = (uint16_t)(spdif_word >> 12);
    uint32_t pair = (d->prev << 16) | w;
    d->prev = pair;
    d->words++;
    if (d->hold) d->hold--;
    if (__builtin_expect(d->phase != 0 || pair == IEC61937_PAPB || pair == DTSCD_SYNC01, 0))
        iec61937_event(d, w);
    return d->hold != 0;
}

#endif // IEC61937_H
