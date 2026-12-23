/*
 * sound_records.h: every group of sound settings, one table row each. Bulk transfers, presets,
 * Reset Sound and the import of old presets all go through it. The settings are held as a
 * WireBulkParams image; a stored record is the bytes of one of its sections.
 */
#ifndef SOUND_RECORDS_H
#define SOUND_RECORDS_H

#include <stdint.h>
#include <stdbool.h>
#include "bulk_params.h"

// Stored in flash: a number never changes meaning and is never reused. Input and output sides are
// apart so that a later shared speaker setup can move the output side.
enum {
    SND_BYPASS = 1, SND_LOUDNESS, SND_CROSSFEED, SND_MATRIX, SND_OUTPUTS, SND_DELAYS_IN, SND_PREAMP,
    SND_EQ_IN, SND_EQ_OUT, SND_CROSSOVERS, SND_NAMES_IN, SND_NAMES_OUT, SND_LEVELLER, SND_PSYBASS,
    SND_SUBHARM, SND_TUBE, SND_SPATIAL, SND_UPMIX, SND_LINKS, SND_TONE,
    // What the preset options say it stores; preset_store.c applies these.
    SND_OPTIONS = 0x40, SND_WIRING, SND_INPUT, SND_MASTER_VOLUME, SND_USER_VOLUME,
};

// One stored record: where its bytes are in the image. Only the channels this board has.
typedef struct {
    uint8_t  tag;
    uint8_t  version;                // raised only when a layout cannot be extended
    uint8_t  recall;                 // stored only with this preset option, 0 = always
    uint16_t offset, size;
} SoundRecord;
extern const SoundRecord k_sound_records[];
extern const uint8_t k_sound_record_count;

// The whole live state into the image. The rest of the image is left alone.
void sound_pack(WireBulkParams *out);
// The defaults. Some run through the live settings, so only for an image that replaces them.
void sound_defaults(WireBulkParams *out);
// The image into the live settings. Every value is checked here or where its coefficients are
// computed. Muted, inside a notify bulk bracket; sound_state_replaced() must follow.
void sound_apply(const WireBulkParams *in);

// After the live sound was replaced as a whole: filters, delay lines and the core 1 mode follow.
// Muted, with core 1 idle.
void sound_state_replaced(void);

#endif // SOUND_RECORDS_H
