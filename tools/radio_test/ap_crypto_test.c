/*
 * ap_crypto_test.c: SHA-1, AES-128-CBC and the RSA-2048 private operations (ap_*.c) against
 * vectors from the openssl command line (ap_vectors.py), with the slicing checked on a fake clock.
 * Built twice by run.sh, with 16-bit and with 32-bit limbs.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ap_aes.h"
#include "ap_rsa.h"
#include "ap_sha1.h"
#include "test_util.h"
#define AP_KEY_BENCH_VECTORS
#include "airplay_key.h"
#include "ap_vectors.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

static uint32_t g_clock;
static uint32_t fake_now(void) { return g_clock++; }   // every read is 1 us later

static ApRsaWork W;
static ap_limb IO[AP_IO_LIMBS];
static ApRsa R;

// Runs to completion in steps with the given budget; returns the step count and widest step.
static unsigned run(uint32_t budget, uint32_t *widest) {
    unsigned steps = 0;
    *widest = 0;
    while (R.state == AP_RSA_BUSY && steps < 10000000u) {
        uint32_t t0 = g_clock, u0 = R.units;
        ap_rsa_step(&R, g_clock + budget);
        steps++;
        if (R.units - u0 > *widest) *widest = R.units - u0;
        CHECK(g_clock - t0 <= budget + 4u || R.units - u0 == 1, "step ran past its deadline (%u us)", g_clock - t0);
    }
    return steps;
}

static void test_sha1(void) {
    for (unsigned i = 0; i < COUNT(sha_vec); i++) {
        ApSha1 c;
        uint8_t d[20];
        ap_sha1_init(&c);
        // Odd feed sizes cross the block boundary at every offset.
        for (unsigned at = 0; at < sha_vec[i].n;) {
            unsigned n = 1u + (at * 7u + i) % 70u;
            if (n > sha_vec[i].n - at) n = sha_vec[i].n - at;
            ap_sha1_update(&c, sha_vec[i].m + at, n);
            at += n;
        }
        ap_sha1_final(&c, d);
        CHECK(memcmp(d, sha_vec[i].d, 20) == 0, "SHA-1 vector %u (%u bytes)", i, sha_vec[i].n);
    }
}

static void test_aes(void) {
    // FIPS 197 appendix C.1.
    static const uint8_t k[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15 };
    static const uint8_t ct[16] = { 0x69, 0xC4, 0xE0, 0xD8, 0x6A, 0x7B, 0x04, 0x30,
                                    0xD8, 0xCD, 0xB7, 0x80, 0x70, 0xB4, 0xC5, 0x5A };
    static const uint8_t pt[16] = { 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
                                    0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF };
    ApAes128 a;
    uint8_t iv[16] = { 0 }, b[16];
    ap_aes128_dec_key(&a, k);
    memcpy(b, ct, 16);
    ap_aes128_cbc_dec(&a, iv, b, 1);
    CHECK(memcmp(b, pt, 16) == 0, "FIPS 197 C.1 decrypt");
    CHECK(memcmp(iv, ct, 16) == 0, "CBC chains the IV to the last ciphertext block");
    // NIST SP 800-38A F.2.2 (CBC-AES128.Decrypt): whole, then split at every block, at every byte alignment.
    static const uint8_t k2[16] = { 0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
                                    0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c };
    static const uint8_t ct2[64] = {
        0x76, 0x49, 0xab, 0xac, 0x81, 0x19, 0xb2, 0x46, 0xce, 0xe9, 0x8e, 0x9b, 0x12, 0xe9, 0x19, 0x7d,
        0x50, 0x86, 0xcb, 0x9b, 0x50, 0x72, 0x19, 0xee, 0x95, 0xdb, 0x11, 0x3a, 0x91, 0x76, 0x78, 0xb2,
        0x73, 0xbe, 0xd6, 0xb8, 0xe3, 0xc1, 0x74, 0x3b, 0x71, 0x16, 0xe6, 0x9e, 0x22, 0x22, 0x95, 0x16,
        0x3f, 0xf1, 0xca, 0xa1, 0x68, 0x1f, 0xac, 0x09, 0x12, 0x0e, 0xca, 0x30, 0x75, 0x86, 0xe1, 0xa7 };
    static const uint8_t pt2[64] = {
        0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96, 0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a,
        0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03, 0xac, 0x9c, 0x9e, 0xb7, 0x6f, 0xac, 0x45, 0xaf, 0x8e, 0x51,
        0x30, 0xc8, 0x1c, 0x46, 0xa3, 0x5c, 0xe4, 0x11, 0xe5, 0xfb, 0xc1, 0x19, 0x1a, 0x0a, 0x52, 0xef,
        0xf6, 0x9f, 0x24, 0x45, 0xdf, 0x4f, 0x9b, 0x17, 0xad, 0x2b, 0x41, 0x7b, 0xe6, 0x6c, 0x37, 0x10 };
    ap_aes128_dec_key(&a, k2);
    for (unsigned split = 0; split <= 4; split++)
        for (unsigned al = 0; al < 4; al++) {
            uint8_t m[64 + 4], iv2[16 + 4];
            uint8_t *x = m + al, *v = iv2 + (3u - al);
            memcpy(x, ct2, 64);
            for (unsigned i = 0; i < 16; i++) v[i] = (uint8_t)i;
            ap_aes128_cbc_dec(&a, v, x, split);
            ap_aes128_cbc_dec(&a, v, x + 16u * split, 4u - split);
            CHECK(memcmp(x, pt2, 64) == 0, "SP 800-38A F.2.2, split after %u blocks, alignment %u", split, al);
            CHECK(memcmp(v, ct2 + 48, 16) == 0, "SP 800-38A F.2.2 IV chained, split %u, alignment %u", split, al);
        }
    static uint8_t buf[1600];
    for (unsigned i = 0; i < COUNT(aes_vec); i++) {
        const AesVec *v = &aes_vec[i];
        ap_aes128_dec_key(&a, v->k);
        memcpy(iv, v->iv, 16);
        memcpy(buf, v->ct, v->n);
        // Two calls split at a block boundary give the same result as one.
        uint32_t blocks = v->n / 16u, first = blocks / 3u;
        ap_aes128_cbc_dec(&a, iv, buf, first);
        ap_aes128_cbc_dec(&a, iv, buf + 16u * first, blocks - first);
        CHECK(memcmp(buf, v->pt, v->n) == 0, "AES-128-CBC vector %u (%u bytes)", i, v->n);
    }
}

static void test_sign(void) {
    uint32_t widest;
    for (unsigned i = 0; i < COUNT(sig_vec); i++) {
        ap_rsa_init(&R, &ap_airplay_key, &W, IO, fake_now);
        CHECK(ap_rsa_sign_begin(&R, sig_vec[i].m, sig_vec[i].n) == 0, "sign begin %u", i);
        unsigned steps = run(i & 1 ? 1000000u : 20u, &widest);
        CHECK(R.state == AP_RSA_DONE && memcmp(ap_rsa_bytes(&R), sig_vec[i].s, 256) == 0,
              "signature %u (%u bytes) equals openssl's", i, sig_vec[i].n);
        if (i == 0) printf("sign: %u units, %u steps of 20 us, widest %u units\n", R.units, steps, widest);
    }
    ap_rsa_init(&R, &ap_airplay_key, &W, IO, fake_now);
    CHECK(ap_rsa_sign_begin(&R, sig_vec[0].m, 246) != 0, "a message over 245 bytes refused");
    ap_rsa_init(&R, &ap_airplay_key, &W, IO, fake_now);
    ap_rsa_sign_begin(&R, ap_key_bench_msg, sizeof ap_key_bench_msg);
    run(50u, &widest);
    CHECK(memcmp(ap_rsa_bytes(&R), ap_key_bench_sig, 256) == 0, "bench vector signature (gen_key_header.py)");
}

static void test_oaep(void) {
    uint32_t widest;
    for (unsigned i = 0; i < COUNT(oaep_vec); i++) {
        const OaepVec *v = &oaep_vec[i];
        ap_rsa_init(&R, &ap_airplay_key, &W, IO, fake_now);
        memcpy(ap_rsa_bytes(&R), v->c, 256);
        ap_rsa_oaep_begin(&R);
        unsigned steps = run(i ? 15u : 100u, &widest);
        if (v->err == 0)
            CHECK(R.state == AP_RSA_DONE && memcmp(R.key_out, v->k, 16) == 0, "OAEP vector %u unwraps to the key", i);
        else if (v->err > 0)
            CHECK(R.state == AP_RSA_FAIL && R.err == v->err, "OAEP vector %u fails with %d (got state %u err %u)", i,
                  v->err, R.state, R.err);
        else
            CHECK(R.state == AP_RSA_FAIL, "PKCS#1 v1.5 block refused by OAEP (err %u)", R.err);
        if (i == 0) printf("oaep: %u units, %u steps of 100 us, widest %u units\n", R.units, steps, widest);
    }
    ap_rsa_init(&R, &ap_airplay_key, &W, IO, fake_now);
    memcpy(ap_rsa_bytes(&R), ap_key_bench_oaep, 256);
    ap_rsa_oaep_begin(&R);
    run(1000u, &widest);
    CHECK(R.state == AP_RSA_DONE && memcmp(R.key_out, ap_key_bench_aes, 16) == 0, "bench vector unwrap");
    CHECK(ap_rsa_oaep_begin(&R) == 0 && R.state == AP_RSA_BUSY, "a finished job starts again");
    CHECK(ap_rsa_sign_begin(&R, ap_key_bench_msg, 32) != 0, "begin refused while busy");
}

int main(void) {
    printf("limbs: %d bits, work area %u bytes, job %u bytes\n", AP_LIMB_BITS, (unsigned)sizeof W, (unsigned)sizeof R);
    test_sha1();
    test_aes();
    test_sign();
    test_oaep();
    return test_summary(AP_LIMB_BITS == 16 ? "ap_crypto_test (16-bit limbs)" : "ap_crypto_test (32-bit limbs)");
}
