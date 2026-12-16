/*
 * ap_aes.h: AES-128-CBC decryption for AirPlay audio (SDK-free; CBC loop in RAM on RP2350). Not constant
 * time: the AirPlay session key protects nothing worth a timing attack on this device.
 * Design: "AirPlay crypto (stage 3)" in Documentation/current_architecture.md.
 */
#ifndef AP_AES_H
#define AP_AES_H

#include <stdint.h>

typedef struct {
    uint32_t rk[44];         // decryption round keys, equivalent inverse cipher order
} ApAes128;

void ap_aes128_dec_key(ApAes128 *k, const uint8_t key[16]);
// In place; iv is updated to the last ciphertext block, so calls may continue a stream.
void ap_aes128_cbc_dec(const ApAes128 *k, uint8_t iv[16], uint8_t *buf, uint32_t blocks);

#endif // AP_AES_H
