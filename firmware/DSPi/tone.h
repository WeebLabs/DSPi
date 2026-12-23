#ifndef TONE_H
#define TONE_H

#include <stdbool.h>
#include <stdint.h>
#include "config.h"

// Bass, treble and tilt: two subtractive shelving filters per output, both platforms.
// Design: Documentation/Features/tone_control_spec.md.

#define TONE_RANGE_DB             12.0f     // every knob, either way
#define TONE_FILTER_MAX_DB        14.0f     // Q28 coefficient range at 96 kHz (spec 5.3)
#define TONE_DEFAULT_OUTPUT_MASK  0xFFFFu   // bit k = output k

#if PICO_RP2350
typedef float   tone_sample_t;
#else
typedef int32_t tone_sample_t;   // Q28
#endif

typedef struct {
    bool     enabled;
    uint16_t output_mask;
    float    bass_db, treble_db, tilt_db;
} ToneConfig;

// Wire image, also the preset form: 16 bytes, spec 6.2.
typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  reserved;
    uint16_t output_mask;
    float    bass_db, treble_db, tilt_db;
} ToneConfigPacket;
_Static_assert(sizeof(ToneConfigPacket) == 16, "ToneConfigPacket wire size");

// Published coefficients. Filter is the PEQ's own section type; its state fields stay 0 here.
typedef struct {
    Filter   f[2];           // bass (carrying the tone gain), treble
    uint32_t seq;            // changes with every publish
    uint16_t output_mask;
    uint16_t ramp;           // samples a change takes at least: one glide tick
    bool     flat;           // both filters are exact passthrough
} ToneSet;

// Per output: the coefficients last used and the filter state. Touched only by the core that owns the output.
typedef struct {
    Filter   f[2];
    uint32_t seq;
    uint16_t left;           // samples left in the running ramp
#if !PICO_RP2350
    uint16_t tail;           // samples until a filter that reached 0 dB may stop
#endif
    bool     live;           // false: start from flat with clear state
} ToneOutput;

extern volatile ToneConfig tone_config;
extern const ToneSet *volatile current_tone_set;      // never NULL
extern ToneOutput tone_output[NUM_OUTPUT_CHANNELS];
extern uint32_t tone_frames;   // samples played, the glide's clock; core 0 main loop only

void tone_config_defaults(void);
void tone_config_to_packet(ToneConfigPacket *out);
void tone_packet_to_config(const ToneConfigPacket *in);   // non-finite becomes 0, the rest is clamped

// Main loop: move the filter gains toward the settings and publish. Returns at once when settled.
void tone_service(float fs);
// Settings changed: tone_service() glides to them.
void tone_settings_changed(void);
// Settings or rate changed under mute: the next tone_service() goes straight to the final values.
void tone_settings_loaded(void);

// Filter gains for a setting, in dB, and the coefficients for a pair of gains (spec 3.1, 3.2).
void tone_filter_gains(const ToneConfig *cfg, float *bass_db, float *treble_db);
float tone_cut_db(float bass_db, float treble_db);   // what puts the louder end at 0 dB
void tone_design(ToneSet *s, float bass_db, float treble_db, float cut_db, float fs);

// One output's packet, in place, on the core that owns the output. run is false for a
// disabled, silent or RAW output. Out of line: RP2040 has no RAM to spare for copies.
void tone_output_block(const ToneSet *s, uint32_t out, tone_sample_t *buf, uint32_t n, bool run);

#endif // TONE_H
