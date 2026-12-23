/*
 * output_latency.h; selectable output latency options
 *
 * A fixed table of options, each a slot ring fill target plus the input batch
 * it needs, and the live state derived from the selected one. Design, limits
 * and measurements: Documentation/current_architecture.md "Output Latency".
 */

#ifndef OUTPUT_LATENCY_H
#define OUTPUT_LATENCY_H

#include <stdbool.h>
#include <stdint.h>

// Option IDs are the wire and flash values. 0 is never valid, so a zeroed
// store reads as unset and takes the default.
// The two low-latency options batch stream inputs at 0.33 ms and need a
// stream input; they differ only in margin (current_architecture.md).
typedef enum {
    OUTPUT_LATENCY_0P67MS = 1,
    OUTPUT_LATENCY_1MS    = 2,
    OUTPUT_LATENCY_2MS    = 3,
    OUTPUT_LATENCY_3MS    = 4,
    OUTPUT_LATENCY_4MS    = 5,
    OUTPUT_LATENCY_6MS    = 6,
    OUTPUT_LATENCY_8MS    = 7,
} OutputLatencyId;

#define OUTPUT_LATENCY_DEFAULT  OUTPUT_LATENCY_4MS

// Needs a sample-stream input (S/PDIF, I2S, ADAT). USB delivers whole 1 ms
// packets, so a target under one packet would run dry between them.
#define OUTPUT_LATENCY_FLAG_STREAM_ONLY  0x01u
// Refused while any output slot is PWM (live or pending): the pump needs more lead.
#define OUTPUT_LATENCY_FLAG_NOT_PWM      0x02u

typedef struct {
    uint8_t  id;          // OutputLatencyId
    uint8_t  flags;       // OUTPUT_LATENCY_FLAG_*
    uint16_t latency_us;  // slot ring fill target
    uint16_t batch_us;    // frames per pipeline call from a stream input
} OutputLatencyOption;

extern const OutputLatencyOption output_latency_options[];
extern const uint8_t output_latency_option_count;

// Live state of the effective option at the current rate, published together by
// output_latency_apply() and read on the audio hot paths.
extern volatile uint32_t output_ring_target_frames;  // slot ring fill target
extern volatile uint32_t input_batch_frames;         // a stream input waits for this many
extern volatile uint32_t output_ring_block_cap;      // no producer delivers more per call

// NULL for an unknown ID.
const OutputLatencyOption *output_latency_find(uint8_t id);

// The option a source runs for a request: a stream-only request on USB, or a NOT_PWM
// request while a slot is PWM, runs as the lowest option with neither barring flag
// (3 ms with PWM), and while the decode floor is set an S/PDIF source runs anything
// below 4 ms as 4 ms. An unknown request runs as the default.
const OutputLatencyOption *output_latency_resolve(uint8_t id, uint8_t source);

// AC-3 / DTS decode floor (current_architecture.md "AC-3 Decoding"). Setting it
// changes nothing live: output_latency_apply() inside a reset bracket does.
void output_latency_set_decode_floor(bool on);
bool output_latency_decode_floor(void);
// True when setting the floor to `on` would change the option `source` runs.
bool output_latency_floor_changes(bool on, uint8_t source);

// Ring fill target, in frames, an option gives at a rate (ring ceiling applied).
uint32_t output_latency_target_frames(const OutputLatencyOption *opt, uint32_t fs);

// The request (an unknown ID records the default) and the option in force.
void output_latency_request(uint8_t id);
uint8_t output_latency_requested(void);
// A change waits for the main loop, which restarts every output for it. queue() keeps the origin
// of the running command, selected() is the option with that change, and take() makes it the
// request and returns who asked. The change stays pending until done().
void output_latency_queue(uint8_t id);
bool output_latency_change_pending(void);
uint8_t output_latency_selected(void);
uint8_t output_latency_take(void);
void output_latency_done(void);
uint8_t output_latency_effective(void);

// Any output slot PWM, counting queued type switches.
bool output_slots_any_pwm(void);
// True when `id` cannot be selected because a slot is PWM.
bool output_latency_pwm_blocked(uint8_t id);

// Re-derive the live state for the request, rate and active source. Every slot
// shares the result, so call it only inside a pipeline reset bracket (or before
// audio starts): the restart then re-anchors every ring at the new target together.
void output_latency_apply(uint32_t fs, uint8_t source);

#endif // OUTPUT_LATENCY_H
