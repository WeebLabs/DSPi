/*
 * ap_sha1.h: SHA-1 (FIPS 180-4) for the AirPlay RSA-OAEP key unwrap (SDK-free, flash only).
 * Design: "AirPlay crypto (stage 3)" in Documentation/current_architecture.md.
 */
#ifndef AP_SHA1_H
#define AP_SHA1_H

#include <stdint.h>

#define AP_SHA1_LEN 20u

typedef struct {
    uint32_t h[5];
    uint32_t total;          // bytes hashed so far (messages here are a few hundred bytes)
    uint8_t  buf[64];
    uint8_t  used;
} ApSha1;

void ap_sha1_init(ApSha1 *c);
// At most one block compression per 64 bytes fed, so a caller can bound its work per call.
void ap_sha1_update(ApSha1 *c, const uint8_t *p, uint32_t n);
void ap_sha1_final(ApSha1 *c, uint8_t out[AP_SHA1_LEN]);

#endif // AP_SHA1_H
