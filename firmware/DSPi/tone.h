#ifndef TONE_H
#define TONE_H

#include <stdbool.h>
#include <stdint.h>
#include "config.h"

// Bass, treble and tilt: two subtractive shelving filters per output, both platforms.
// Design: Documentation/Features/tone_control_spec.md.

#define TONE_RANGE_DB             12.0f     // every knob, either way
#define TONE_DEFAULT_OUTPUT_MASK  0xFFFFu   // bit k = output k

// Whose curves the knobs follow; stored in presets. Documentation/Features/tone_quad_modes_spec.md.
enum { TONE_MODE_STANDARD, TONE_MODE_QUAD33, TONE_MODE_QUAD34, TONE_MODE_COUNT };

#if PICO_RP2350
typedef float   tone_sample_t;
#else
typedef int32_t tone_sample_t;   // Q28
#endif

typedef struct {
    bool     enabled;
    uint8_t  mode;           // TONE_MODE_*
    uint16_t output_mask;
    float    bass_db, treble_db, tilt_db;   // all kept in every mode, used or not
} ToneConfig;

// Wire image, also the preset form: 16 bytes, spec 6.2.
typedef struct __attribute__((packed)) {
    uint8_t  enabled;
    uint8_t  mode;           // unknown values load as Standard
    uint16_t output_mask;
    float    bass_db, treble_db, tilt_db;
} ToneConfigPacket;
_Static_assert(sizeof(ToneConfigPacket) == 16, "ToneConfigPacket wire size");

// Published coefficients. Filter is the PEQ's own section type; its state fields stay 0 here.
typedef struct {
    Filter   f[2];           // treble, then bass; they share the cut (spec 5.1)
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

void tone_packet_defaults(ToneConfigPacket *out);          // the live settings stay
void tone_config_to_packet(ToneConfigPacket *out);
void tone_packet_to_config(const ToneConfigPacket *in);   // non-finite becomes 0, the rest is clamped

// Main loop: move the curve toward the settings and publish. Returns at once when settled.
void tone_service(float fs);
// Settings changed: tone_service() glides to them.
void tone_settings_changed(void);
// Settings or rate changed under mute: the next tone_service() goes straight to the final values.
void tone_settings_loaded(void);

// Coefficients for the knobs { bass, treble, tilt }, and the cut that puts the curve's peak at 0 dB (spec 3).
float tone_cut_db(const float db[3], uint8_t mode, float fs);
void tone_design(ToneSet *s, const float db[3], uint8_t mode, float cut_db, float fs);

// One output's packet, in place, on the core that owns the output. run is false for a
// disabled, silent or RAW output. Out of line: RP2040 has no RAM to spare for copies.
void tone_output_block(const ToneSet *s, uint32_t out, tone_sample_t *buf, uint32_t n, bool run);

#endif // TONE_H
