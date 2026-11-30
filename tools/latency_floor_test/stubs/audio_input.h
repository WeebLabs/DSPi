// Host stub for tools/latency_floor_test: the source IDs output_latency.c reads.
#ifndef AUDIO_INPUT_H
#define AUDIO_INPUT_H
#include <stdbool.h>
#include <stdint.h>
enum { INPUT_SOURCE_USB = 0, INPUT_SOURCE_SPDIF = 1, INPUT_SOURCE_I2S = 2, INPUT_SOURCE_ADAT = 3,
       INPUT_SOURCE_SPDIF2 = 4, INPUT_SOURCE_SPDIF3 = 5, INPUT_SOURCE_SPDIF4 = 6 };
static inline bool input_source_is_spdif(uint8_t src) {
    return src == INPUT_SOURCE_SPDIF || (src >= INPUT_SOURCE_SPDIF2 && src <= INPUT_SOURCE_SPDIF4);
}
#endif
