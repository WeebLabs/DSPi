// Host stub for tools/latency_floor_test (firmware/DSPi/config.h value).
#define AUDIO_BUFFER_SAMPLES  192
#include <stdint.h>
typedef struct __attribute__((packed)) {
    uint8_t  id, flags;
    uint16_t latency_us, batch_us, effective_us;
} OutputLatencyOptionWire;
