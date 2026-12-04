/*
 * ap_rsa.h: RSA-2048 private-key operations for AirPlay 1 (SDK-free, flash only): PKCS#1 v1.5
 * signing of a raw block (Apple-Response) and RSA-OAEP (SHA-1, MGF1) unwrap of the AES key.
 * CRT with Montgomery products and a 4-bit sliding window, run in slices of one product row.
 * Not constant time: the key is public. Design: "AirPlay crypto (stage 3)" in current_architecture.md.
 */
#ifndef AP_RSA_H
#define AP_RSA_H

#include <stdbool.h>
#include <stdint.h>
#include "ap_sha1.h"

// Cortex-M0+ has no 32 x 32 to 64-bit multiply, so it uses 16-bit limbs whose products fit 32 bits.
#ifndef AP_LIMB_BITS
#if defined(__ARM_ARCH_6M__)
#define AP_LIMB_BITS 16
#else
#define AP_LIMB_BITS 32
#endif
#endif
#if AP_LIMB_BITS == 16
typedef uint16_t ap_limb;
typedef uint32_t ap_dlimb;
#elif AP_LIMB_BITS == 32
typedef uint32_t ap_limb;
typedef uint64_t ap_dlimb;
#else
#error "AP_LIMB_BITS must be 16 or 32"
#endif

#define AP_RSA_BYTES   256u                         // RSA-2048
#define AP_HALF        (1024u / AP_LIMB_BITS)       // limbs in p, q and the CRT values
#define AP_IO_LIMBS    (2u * AP_HALF)               // the 256-byte in and out block
#define AP_WIN_BITS    4u
#define AP_TABLE       (1u << (AP_WIN_BITS - 1u))   // odd powers x, x^3, ..., x^15

// CRT key: little-endian limb arrays (gen_key_header.py writes them). p0 and q0 are
// -p^-1 and -q^-1 mod 2^AP_LIMB_BITS; rrp and rrq are 2^2048 mod p and mod q.
typedef struct {
    const ap_limb *p, *q, *dp, *dq, *qinv, *rrp, *rrq;
    ap_limb p0, q0;
} ApRsaKey;

// Scratch for one operation, about 1.7 KB. Production overlays it on the empty AirPlay ring.
typedef struct {
    ap_limb tab[AP_TABLE][AP_HALF];
    ap_limb acc[AP_HALF], tmp[AP_HALF], s1[AP_HALF], s2[AP_HALF];
    ap_limb t[AP_HALF + 1];
} ApRsaWork;

enum { AP_RSA_IDLE = 0, AP_RSA_BUSY, AP_RSA_DONE, AP_RSA_FAIL };
// Why an unwrap failed (ApRsa.err). Values reach the bench GET: append only.
enum { AP_RSA_E_NONE = 0, AP_RSA_E_ARG, AP_RSA_E_Y, AP_RSA_E_LHASH, AP_RSA_E_SEP, AP_RSA_E_LEN };

typedef struct {
    const ApRsaKey *key;
    ApRsaWork *w;
    ap_limb   *io;            // AP_IO_LIMBS: the input block, then the result, big-endian bytes
    uint32_t (*now_us)(void);
    // The Montgomery product in progress: out = a * b / 2^1024 mod m, one row per unit.
    const ap_limb *pa, *pb, *pm;
    ap_limb   *pout;
    ap_limb    pm0;
    uint8_t    row;
    bool       prod;
    uint8_t    op, state, phase, sub, prime;   // prime 0 is p, 1 is q
    uint8_t    sq_left, mul_idx, err;
    bool       started;
    int16_t    bit;           // exponent bit cursor
    uint32_t   units;         // product rows and control steps run
    uint16_t   est_ctl;       // widest control step so far this operation (rows are re-measured per step)
    uint16_t   worst_ctl, worst_row;   // widest unit of each kind this operation, us
    ApSha1     sha;           // OAEP
    uint8_t    seed[AP_SHA1_LEN];
    uint8_t    key_out[16];   // the unwrapped AES key once DONE
} ApRsa;

// io is ap_limb aligned and AP_RSA_BYTES long; ap_rsa_bytes() views it as bytes.
static inline uint8_t *ap_rsa_bytes(ApRsa *r) { return (uint8_t *)r->io; }
void ap_rsa_init(ApRsa *r, const ApRsaKey *k, ApRsaWork *w, ap_limb *io, uint32_t (*now_us)(void));
// Apple-Response: EM = 00 01 FF..FF 00 || msg (no DigestInfo), signed. Result in io, big-endian.
int  ap_rsa_sign_begin(ApRsa *r, const uint8_t *msg, uint16_t len);
// rsaaeskey: the caller has written the 256-byte ciphertext into io. Result in key_out.
int  ap_rsa_oaep_begin(ApRsa *r);
// Runs units until the next would end past deadline (at least one). Returns the state.
int  ap_rsa_step(ApRsa *r, uint32_t deadline_us);

#endif // AP_RSA_H
