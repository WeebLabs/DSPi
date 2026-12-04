/*
 * ap_rsa.c: RSA-2048 CRT private operation in units of one Montgomery row, plus the PKCS#1 v1.5
 * and OAEP wrappers. Sequence: reduce the input mod p and q, exponentiate each half with a
 * sliding window, recombine with Garner's formula, then (OAEP) unmask with MGF1-SHA-1.
 */
#include "ap_rsa.h"

#include <string.h>

#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "ap_rsa.c views limb arrays as little-endian bytes"
#endif

#define N   AP_HALF
#define LB  AP_LIMB_BITS

enum { OP_SIGN = 1, OP_OAEP };
enum { PH_REDUCE = 0, PH_TABLE, PH_EXP, PH_EXP_DONE, PH_CRT, PH_MUL, PH_OAEP, PH_MGF, PH_CHECK };

static const ap_limb k_one[N] = { 1 };
#define AP_RSA_CTL_EST_US 40u   // first guess for a control step, raised to the widest seen
// SHA-1 of the empty label (RFC 8017 7.1.2, lHash).
static const uint8_t k_lhash[AP_SHA1_LEN] = { 0xDA, 0x39, 0xA3, 0xEE, 0x5E, 0x6B, 0x4B, 0x0D, 0x32, 0x55,
                                              0xBF, 0xEF, 0x95, 0x60, 0x18, 0x90, 0xAF, 0xD8, 0x07, 0x09 };

static void reverse(uint8_t *p, unsigned n) {
    for (unsigned i = 0; i < n / 2u; i++) {
        uint8_t t = p[i];
        p[i] = p[n - 1u - i];
        p[n - 1u - i] = t;
    }
}

static ap_limb add_n(ap_limb *o, const ap_limb *a, const ap_limb *b) {
    ap_dlimb c = 0;
    for (unsigned i = 0; i < N; i++) {
        c += (ap_dlimb)a[i] + b[i];
        o[i] = (ap_limb)c;
        c >>= LB;
    }
    return (ap_limb)c;
}

static ap_limb sub_n(ap_limb *o, const ap_limb *a, const ap_limb *b) {
    ap_limb borrow = 0;
    for (unsigned i = 0; i < N; i++) {
        ap_dlimb d = (ap_dlimb)a[i] - b[i] - borrow;
        o[i] = (ap_limb)d;
        borrow = (ap_limb)((d >> LB) & 1u);
    }
    return borrow;
}

static bool geq_n(const ap_limb *a, const ap_limb *b) {
    for (unsigned i = N; i-- > 0;)
        if (a[i] != b[i]) return a[i] > b[i];
    return true;
}

static bool get_bit(const ap_limb *e, int i) { return (e[(unsigned)i / LB] >> ((unsigned)i % LB)) & 1u; }

static const ap_limb *mod_of(const ApRsa *r) { return r->prime ? r->key->q : r->key->p; }
static ap_limb *half_of(ApRsa *r) { return r->prime ? r->w->s2 : r->w->s1; }

static void prod_start(ApRsa *r, const ap_limb *a, const ap_limb *b, ap_limb *out) {
    r->pa = a;
    r->pb = b;
    r->pout = out;
    r->pm = mod_of(r);
    r->pm0 = r->prime ? r->key->q0 : r->key->p0;
    r->row = 0;
    r->prod = true;
    memset(r->w->t, 0, sizeof r->w->t);
}

// One row: t = (t + a[i] * b + m * mod) / 2^LB with both products in one pass, two carries.
// t stays below b + mod, so with b < mod one subtraction at the end brings it under mod.
static void prod_row(ApRsa *r) {
    ap_limb *t = r->w->t;
    const ap_limb *b = r->pb, *m = r->pm;
    if (r->row == N) {
        if (t[N] || geq_n(t, m)) sub_n(t, t, m);
        memcpy(r->pout, t, N * sizeof(ap_limb));
        r->prod = false;
        return;
    }
    ap_limb ai = r->pa[r->row++];
    ap_dlimb z1 = (ap_dlimb)t[0] + (ap_dlimb)ai * b[0];
    ap_limb q = (ap_limb)((ap_dlimb)(ap_limb)z1 * r->pm0);
    ap_dlimb z2 = (ap_dlimb)(ap_limb)z1 + (ap_dlimb)q * m[0];
    ap_dlimb c1 = z1 >> LB, c2 = z2 >> LB;
    for (unsigned j = 1; j < N; j++) {
        z1 = (ap_dlimb)t[j] + (ap_dlimb)ai * b[j] + c1;
        z2 = (ap_dlimb)(ap_limb)z1 + (ap_dlimb)q * m[j] + c2;
        t[j - 1] = (ap_limb)z2;
        c1 = z1 >> LB;
        c2 = z2 >> LB;
    }
    z1 = (ap_dlimb)t[N] + c1;
    z2 = (ap_dlimb)(ap_limb)z1 + c2;
    t[N - 1] = (ap_limb)z2;
    t[N] = (ap_limb)((z1 >> LB) + (z2 >> LB));
}

// Sliding window, left to right: squarings and odd-power products in Montgomery form.
static void exp_unit(ApRsa *r) {
    ApRsaWork *w = r->w;
    const ap_limb *e = r->prime ? r->key->dq : r->key->dp;
    for (;;) {
        if (r->sq_left) {
            r->sq_left--;
            prod_start(r, w->acc, w->acc, w->acc);
            return;
        }
        if (r->mul_idx) {
            unsigned k = r->mul_idx - 1u;
            r->mul_idx = 0;
            if (!r->started) {
                memcpy(w->acc, w->tab[k], sizeof w->acc);
                r->started = true;
                return;
            }
            prod_start(r, w->acc, w->tab[k], w->acc);
            return;
        }
        if (r->bit < 0) {
            prod_start(r, w->acc, k_one, half_of(r));   // out of Montgomery form
            r->phase = PH_EXP_DONE;
            return;
        }
        if (!get_bit(e, r->bit)) {
            if (r->started) r->sq_left = 1;
            r->bit--;
            continue;
        }
        int j = r->bit - (int)AP_WIN_BITS + 1;
        if (j < 0) j = 0;
        while (!get_bit(e, j)) j++;
        unsigned v = 0;
        for (int i = r->bit; i >= j; i--) v = (v << 1) | get_bit(e, i);
        if (r->started) r->sq_left = (uint8_t)(r->bit - j + 1);
        r->mul_idx = (uint8_t)((v >> 1) + 1u);
        r->bit = (int16_t)(j - 1);
    }
}

static void fail(ApRsa *r, uint8_t err) {
    r->state = AP_RSA_FAIL;
    r->err = err;
}

// OAEP decode (RFC 8017 7.1.2) of EM in io: Y, maskedSeed (20), maskedDB (235).
static void oaep_unit(ApRsa *r) {
    uint8_t *em = ap_rsa_bytes(r);
    uint8_t *db = em + 1 + AP_SHA1_LEN;
    const unsigned db_len = AP_RSA_BYTES - 1u - AP_SHA1_LEN;
    uint8_t h[AP_SHA1_LEN];
    if (r->phase == PH_OAEP) {
        // seedMask = SHA-1(maskedDB || 0), fed 64 bytes per unit.
        unsigned at = (unsigned)r->sub * 64u;
        if (r->sub == 0) {
            if (em[0] != 0) {
                fail(r, AP_RSA_E_Y);
                return;
            }
            ap_sha1_init(&r->sha);
        }
        if (at < db_len) {
            ap_sha1_update(&r->sha, db + at, at + 64u <= db_len ? 64u : db_len - at);
            r->sub++;
            return;
        }
        static const uint8_t zero4[4] = { 0 };
        ap_sha1_update(&r->sha, zero4, 4);
        ap_sha1_final(&r->sha, h);
        for (unsigned i = 0; i < AP_SHA1_LEN; i++) r->seed[i] = em[1 + i] ^ h[i];
        r->phase = PH_MGF;
        r->sub = 0;
        return;
    }
    if (r->phase == PH_MGF) {
        // dbMask block k = SHA-1(seed || k), one compression per unit.
        unsigned at = (unsigned)r->sub * AP_SHA1_LEN;
        uint8_t ctr[4] = { 0, 0, 0, r->sub };
        ap_sha1_init(&r->sha);
        ap_sha1_update(&r->sha, r->seed, AP_SHA1_LEN);
        ap_sha1_update(&r->sha, ctr, 4);
        ap_sha1_final(&r->sha, h);
        for (unsigned i = 0; i < AP_SHA1_LEN && at + i < db_len; i++) db[at + i] ^= h[i];
        if (at + AP_SHA1_LEN >= db_len) r->phase = PH_CHECK;
        r->sub++;
        return;
    }
    if (memcmp(db, k_lhash, AP_SHA1_LEN) != 0) {
        fail(r, AP_RSA_E_LHASH);
        return;
    }
    unsigned i = AP_SHA1_LEN;
    while (i < db_len && db[i] == 0) i++;
    if (i == db_len || db[i] != 1) {
        fail(r, AP_RSA_E_SEP);
        return;
    }
    if (db_len - i - 1u != sizeof r->key_out) {
        fail(r, AP_RSA_E_LEN);
        return;
    }
    memcpy(r->key_out, db + i + 1, sizeof r->key_out);
    r->state = AP_RSA_DONE;
}

// One control step: starts the next product or does one O(N) step of its own.
static void control(ApRsa *r) {
    ApRsaWork *w = r->w;
    const ApRsaKey *k = r->key;
    switch (r->phase) {
    case PH_REDUCE: {
        // x R mod m = lo R + hi R^2 (mod m): lo and hi are below 2^1024, rr below m.
        const ap_limb *rr = r->prime ? k->rrq : k->rrp;
        switch (r->sub++) {
        case 0: prod_start(r, r->io, rr, w->tmp); return;
        case 1: prod_start(r, r->io + N, rr, w->acc); return;
        case 2: prod_start(r, w->acc, rr, w->acc); return;
        default: {
            ap_limb *x = half_of(r);
            ap_limb c = add_n(x, w->tmp, w->acc);
            if (c || geq_n(x, mod_of(r))) sub_n(x, x, mod_of(r));
            r->sub = 0;
            if (r->prime == 0) {
                r->prime = 1;
            } else {
                r->prime = 0;
                r->phase = PH_TABLE;
            }
            return;
        }
        }
    }
    case PH_TABLE:
        if (r->sub == 0) {
            memcpy(w->tab[0], half_of(r), sizeof w->tab[0]);
            r->sub++;
            prod_start(r, w->tab[0], w->tab[0], w->acc);   // x^2
            return;
        }
        if (r->sub < AP_TABLE) {
            prod_start(r, w->tab[r->sub - 1u], w->acc, w->tab[r->sub]);
            r->sub++;
            return;
        }
        {
            const ap_limb *e = r->prime ? k->dq : k->dp;
            int top = (int)(N * LB) - 1;
            while (top > 0 && !get_bit(e, top)) top--;
            r->bit = (int16_t)top;
            r->started = false;
            r->sq_left = r->mul_idx = 0;
            r->phase = PH_EXP;
        }
        return;
    case PH_EXP:
        exp_unit(r);
        return;
    case PH_EXP_DONE:
        r->sub = 0;
        if (r->prime == 0) {
            r->prime = 1;
            r->phase = PH_TABLE;
        } else {
            r->prime = 0;
            r->phase = PH_CRT;
        }
        return;
    case PH_CRT:
        // h = qinv (s1 - s2) mod p; s2 < q < 2p, so one subtraction reduces it mod p.
        switch (r->sub++) {
        case 0:
            memcpy(w->tmp, w->s2, sizeof w->tmp);
            if (geq_n(w->tmp, k->p)) sub_n(w->tmp, w->tmp, k->p);
            if (sub_n(w->tmp, w->s1, w->tmp)) add_n(w->tmp, w->tmp, k->p);
            prod_start(r, w->tmp, k->qinv, w->acc);
            return;
        case 1:
            prod_start(r, w->acc, k->rrp, w->acc);
            return;
        default:
            memset(r->io, 0, AP_IO_LIMBS * sizeof(ap_limb));
            r->phase = PH_MUL;
            r->sub = 0;
            return;
        }
    case PH_MUL:
        // io = h * q + s2, one row of the schoolbook product per unit.
        if (r->sub < N) {
            ap_limb hi = w->acc[r->sub];
            ap_limb *o = r->io + r->sub;
            ap_dlimb c = 0;
            for (unsigned j = 0; j < N; j++) {
                c += (ap_dlimb)o[j] + (ap_dlimb)hi * k->q[j];
                o[j] = (ap_limb)c;
                c >>= LB;
            }
            o[N] = (ap_limb)c;
            r->sub++;
            return;
        }
        {
            ap_dlimb c = 0;
            for (unsigned j = 0; j < AP_IO_LIMBS; j++) {
                c += (ap_dlimb)r->io[j] + (j < N ? w->s2[j] : 0u);
                r->io[j] = (ap_limb)c;
                c >>= LB;
            }
            reverse(ap_rsa_bytes(r), AP_RSA_BYTES);
        }
        if (r->op == OP_SIGN) {
            r->state = AP_RSA_DONE;
        } else {
            r->phase = PH_OAEP;
            r->sub = 0;
        }
        return;
    default:
        oaep_unit(r);
        return;
    }
}

void ap_rsa_init(ApRsa *r, const ApRsaKey *k, ApRsaWork *w, ap_limb *io, uint32_t (*now_us)(void)) {
    memset(r, 0, sizeof *r);
    r->key = k;
    r->w = w;
    r->io = io;
    r->now_us = now_us;
}

static int begin(ApRsa *r, uint8_t op) {
    if (r->state == AP_RSA_BUSY) return AP_RSA_E_ARG;
    reverse(ap_rsa_bytes(r), AP_RSA_BYTES);   // big-endian block to little-endian limbs
    r->op = op;
    r->state = AP_RSA_BUSY;
    r->phase = PH_REDUCE;
    r->sub = r->prime = 0;
    r->prod = false;
    r->err = AP_RSA_E_NONE;
    r->units = 0;
    r->est_ctl = AP_RSA_CTL_EST_US;
    r->worst_ctl = r->worst_row = 0;
    memset(r->key_out, 0, sizeof r->key_out);
    return AP_RSA_E_NONE;
}

int ap_rsa_sign_begin(ApRsa *r, const uint8_t *msg, uint16_t len) {
    if (r->state == AP_RSA_BUSY || len > AP_RSA_BYTES - 11u) return AP_RSA_E_ARG;
    uint8_t *em = ap_rsa_bytes(r);
    em[0] = 0;
    em[1] = 1;
    memset(em + 2, 0xFF, AP_RSA_BYTES - 3u - len);
    em[AP_RSA_BYTES - 1u - len] = 0;
    memcpy(em + AP_RSA_BYTES - len, msg, len);
    return begin(r, OP_SIGN);
}

int ap_rsa_oaep_begin(ApRsa *r) { return begin(r, OP_OAEP); }

int ap_rsa_step(ApRsa *r, uint32_t deadline_us) {
    uint32_t est_row = 0;
    for (bool first = true; r->state == AP_RSA_BUSY; first = false) {
        bool row = r->prod;
        // A control step can cost ten rows (SHA-1, carries): its estimate outlives the step.
        if (!first && (int32_t)(r->now_us() + (row ? est_row : r->est_ctl) - deadline_us) >= 0) break;
        uint32_t t0 = r->now_us();
        if (row) prod_row(r);
        else control(r);
        r->units++;
        uint32_t d = r->now_us() - t0;
        uint16_t d16 = (uint16_t)(d > 0xFFFFu ? 0xFFFFu : d);
        if (row) {
            if (d > est_row) est_row = d;
            if (d16 > r->worst_row) r->worst_row = d16;
        } else {
            if (d16 > r->est_ctl) r->est_ctl = d16;
            if (d16 > r->worst_ctl) r->worst_ctl = d16;
        }
    }
    return r->state;
}
