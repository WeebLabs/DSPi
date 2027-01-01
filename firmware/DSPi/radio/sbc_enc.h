/*
 * sbc_enc.h: SBC encoder of the Bluetooth source role (DSPI_BT_SOURCE): a thin wrapper over the
 * Bluedroid encoder (Apache-2.0). One instance, main loop only.
 */
#ifndef SBC_ENC_H
#define SBC_ENC_H

#include <stdbool.h>
#include <stdint.h>

// sbc: a configured A2DP SBC information element (one bit in every field); bitpool sbc[3].
// False when the element is not a single configuration.
bool sbc_enc_init(const uint8_t sbc[4]);
uint16_t sbc_enc_samples(const uint8_t sbc[4]);     // samples per channel in a frame
uint16_t sbc_enc_frame_len(const uint8_t sbc[4]);   // A2DP 1.3 12.9
// Encodes one frame of interleaved stereo; pcm may be overwritten (mono configurations mix in place).
uint16_t sbc_enc_frame(int16_t *pcm, uint8_t *out);

#endif // SBC_ENC_H
