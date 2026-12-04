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
