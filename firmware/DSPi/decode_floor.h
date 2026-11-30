/*
 * decode_floor.h; when AC-3 / DTS decode holds the output latency at 4 ms or
 * more.  SDK-free (host test tools/latency_floor_test).  The rule and its
 * timing: Documentation/current_architecture.md "AC-3 Decoding".
 */

#ifndef DECODE_FLOOR_H
#define DECODE_FLOOR_H

#include <stdbool.h>

typedef struct {
    bool enabled;      // decode enabled (ac3_config.enabled)
    bool live;         // a decodable stream is arriving (codec_stream.live)
    bool holding;      // the detector's burst hold is running
    bool cd_pending;   // the last raw DTS CD sync is not yet confirmed
} DecodeFloorIn;

// Asserts once a decodable stream arrives (a raw DTS CD once confirmed) and
// holds until the burst hold lapses or decode is disabled, so null and pause
// bursts and gaps inside the hold never release it.
static inline bool decode_floor_step(bool asserted, const DecodeFloorIn *in) {
    if (!in->enabled || !in->live || !in->holding) return false;
    return asserted || !in->cd_pending;
}

#endif // DECODE_FLOOR_H
