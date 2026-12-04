/*
 * ap_sha1.c: SHA-1, straightforward FIPS 180-4 rounds with a 16-word rolling schedule.
 */
#include "ap_sha1.h"

#include <string.h>

static uint32_t rol(uint32_t x, unsigned n) { return (x << n) | (x >> (32u - n)); }

static void compress(uint32_t h[5], const uint8_t *p) {
    uint32_t w[16];
    for (unsigned i = 0; i < 16; i++)
        w[i] = (uint32_t)p[4 * i] << 24 | (uint32_t)p[4 * i + 1] << 16 | (uint32_t)p[4 * i + 2] << 8 | p[4 * i + 3];
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (unsigned i = 0; i < 80; i++) {
        uint32_t f, k;
        if (i >= 16) {
            uint32_t x = w[(i + 13) & 15] ^ w[(i + 8) & 15] ^ w[(i + 2) & 15] ^ w[i & 15];
            w[i & 15] = rol(x, 1);
        }
        if (i < 20) f = (b & c) | (~b & d), k = 0x5A827999u;
        else if (i < 40) f = b ^ c ^ d, k = 0x6ED9EBA1u;
        else if (i < 60) f = (b & c) | (b & d) | (c & d), k = 0x8F1BBCDCu;
        else f = b ^ c ^ d, k = 0xCA62C1D6u;
        uint32_t t = rol(a, 5) + f + e + k + w[i & 15];
        e = d;
        d = c;
        c = rol(b, 30);
        b = a;
        a = t;
    }
    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
}

void ap_sha1_init(ApSha1 *c) {
    static const uint32_t iv[5] = { 0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u, 0xC3D2E1F0u };
    memcpy(c->h, iv, sizeof iv);
    c->total = 0;
    c->used = 0;
}

void ap_sha1_update(ApSha1 *c, const uint8_t *p, uint32_t n) {
    c->total += n;
    while (n) {
        uint32_t take = 64u - c->used;
        if (take > n) take = n;
        memcpy(c->buf + c->used, p, take);
        c->used = (uint8_t)(c->used + take);
        p += take;
        n -= take;
        if (c->used == 64u) {
            compress(c->h, c->buf);
            c->used = 0;
        }
    }
}

void ap_sha1_final(ApSha1 *c, uint8_t out[AP_SHA1_LEN]) {
    uint64_t bits = (uint64_t)c->total * 8u;
    c->buf[c->used++] = 0x80;
    if (c->used > 56u) {
        memset(c->buf + c->used, 0, 64u - c->used);
        compress(c->h, c->buf);
        c->used = 0;
    }
    memset(c->buf + c->used, 0, 56u - c->used);
    for (unsigned i = 0; i < 8; i++) c->buf[63 - i] = (uint8_t)(bits >> (8u * i));
    compress(c->h, c->buf);
    for (unsigned i = 0; i < 5; i++) {
        out[4 * i] = (uint8_t)(c->h[i] >> 24);
        out[4 * i + 1] = (uint8_t)(c->h[i] >> 16);
        out[4 * i + 2] = (uint8_t)(c->h[i] >> 8);
        out[4 * i + 3] = (uint8_t)c->h[i];
    }
}
