// Target side of m33_check.sh under QEMU semihosting (mps2-an505). alac_pred4_m33 (alac_dec_m33.S) against
// the C pred4(): whole decoders on in.bin's packets and mutations of them, then the kernel alone on seeded
// arrays split at random call boundaries. QEMU runs with -icount, so SysTick ticks track instructions.
#include <stdint.h>
#include <string.h>

#include "alac_dec.h"

#define F      ALAC_MAX_FRAMES
#define MAXPKT (F * 2u * 3u + 64u)

int c_alac_dec_init(AlacDec *d, const AlacConfig *c, int32_t *u, int32_t *v);
int c_alac_dec_begin(AlacDec *d, const uint8_t *p, uint32_t len);
int c_alac_dec_step(AlacDec *d);
void c_alac_dec_output(AlacDec *d, int16_t (*out)[2], uint32_t k);
void c_pred4(int32_t *o, AlacChan *cp, unsigned cb, uint32_t j, uint32_t j1);
void alac_pred4_m33(int32_t *o, AlacChan *cp, unsigned cb, uint32_t j, uint32_t j1);
int aapcs_probe(int32_t *o, AlacChan *cp, unsigned cb, uint32_t j, uint32_t j1);

static int sh(int op, void *arg) {
    register int r0 __asm__("r0") = op;
    register void *r1 __asm__("r1") = arg;
    __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
    return r0;
}
static void leave(uintptr_t why) {
    sh(0x18, (void *)why);
    for (;;) {
    }
}
static void put(const char *s) { sh(4, (void *)s); }
static char *put_u(char *o, uint32_t v) {
    char b[12];
    int n = 0;
    do b[n++] = (char)('0' + v % 10u); while (v /= 10u);
    while (n) *o++ = b[--n];
    return o;
}
// "tag a=1 b=2 ...\n" from names and values.
static void pr(const char *tag, int n, const char *const *nm, const uint32_t *v) {
    char line[256], *o = line;
    while (*tag) *o++ = *tag++;
    for (int i = 0; i < n; i++) {
        *o++ = ' ';
        for (const char *q = nm[i]; *q;) *o++ = *q++;
        *o++ = '=';
        o = put_u(o, v[i]);
    }
    *o++ = '\n';
    *o = 0;
    put(line);
}

#define CVR (*(volatile uint32_t *)0xE000E018)
static inline uint32_t since(uint32_t t0) { return (t0 - CVR) & 0xFFFFFFu; }

static uint32_t rng = 0x2545F491u;
static uint32_t rnd(void) {
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}

static int fi;
static int rd(void *p, uint32_t n) {
    uintptr_t a[3] = { (uintptr_t)fi, (uintptr_t)p, n };
    return sh(6, a) == 0;
}

static uint32_t fails;
static void fail(const char *what, uint32_t a, uint32_t b) {
    if (++fails <= 20u) pr(what, 2, (const char *const[]){ "a", "b" }, (const uint32_t[]){ a, b });
}

// ---- whole decoders ----
static int32_t au[F], av[F], cu[F], cv[F];
static uint8_t pk[MAXPKT + ALAC_PAD], ap[MAXPKT + ALAC_PAD], cp_[MAXPKT + ALAC_PAD];
static int16_t apcm[F][2], cpcm[F][2];
static AlacDec ad, cd;
static uint32_t t_pred[2], s_pred[2];   // ticks and samples of order-4 predictor steps: C, M33

static int dec(int m33, const uint8_t *p, uint32_t n) {
    AlacDec *d = m33 ? &ad : &cd;
    uint8_t *b = m33 ? ap : cp_;
    memcpy(b, p, n);
    memset(b + n, 0, ALAC_PAD);
    int r = m33 ? alac_dec_begin(d, b, n) : c_alac_dec_begin(d, b, n);
    if (r) return r;
    for (uint32_t steps = 0;; steps++) {
        int timed = d->phase == 2u && d->cp[d->ch].num == 4u;
        uint32_t c0 = d->c, run = ALAC_PRED_OPS / 5u;
        if (run > d->n - c0) run = d->n - c0;
        uint32_t t0 = CVR;
        r = m33 ? alac_dec_step(d) : c_alac_dec_step(d);
        if (timed) {
            t_pred[m33] += since(t0);
            s_pred[m33] += run;
        }
        if (r <= 0) break;
        if (steps > 100000u) return -100;
    }
    if (r < 0) return r;
    uint32_t k = d->n;
    for (uint32_t i = 0; i < k; i += 64)
        (m33 ? alac_dec_output : c_alac_dec_output)(d, (m33 ? apcm : cpcm) + i, k - i < 64 ? k - i : 64);
    return (int)k;
}

static uint32_t n_same, n_decoded, n_o4;
static void both(const uint8_t *p, uint32_t n) {
    int a = dec(1, p, n), c = dec(0, p, n);
    if (a != c) return fail("FAIL result", (uint32_t)a, (uint32_t)c);
    if (a > 0) {
        if (memcmp(apcm, cpcm, (size_t)a * sizeof apcm[0])) return fail("FAIL pcm", (uint32_t)a, n);
        if (memcmp(au, cu, (size_t)a * 4u) || memcmp(av, cv, (size_t)a * 4u)) return fail("FAIL samples", (uint32_t)a, n);
        if (memcmp(ad.cp, cd.cp, sizeof ad.cp)) return fail("FAIL coefs", ad.cp[0].num, ad.cp[1].num);
        n_decoded++;
        n_o4 += (ad.cp[0].num == 4u) + (ad.nch > 1u && ad.cp[1].num == 4u);
    }
    n_same++;
}

static void packets(void) {
    static uint8_t m[MAXPKT];
    uint32_t npk = 0, nmut = 0;
    for (;;) {
        uint8_t tag;
        if (!rd(&tag, 1)) leave(0x20023);
        if (tag == 'E') break;
        if (tag == 'C') {
            AlacConfig c;
            if (!rd(&c, 8)) leave(0x20023);
            if (c.frame_len > F) c.frame_len = F;
            if (alac_dec_init(&ad, &c, au, av) || c_alac_dec_init(&cd, &c, cu, cv)) fail("FAIL config", c.frame_len, c.kb);
            continue;
        }
        uint32_t n;
        if (tag != 'P' || !rd(&n, 4) || n > MAXPKT || !rd(pk, n)) leave(0x20023);
        npk++;
        both(pk, n);
        for (unsigned it = 0; it < MUT_PER_PACKET && n; it++, nmut++) {
            uint32_t k = n;
            memcpy(m, pk, n);
            unsigned kind = rnd() % 4u;
            if (kind == 0) for (unsigned j = 1 + rnd() % 4u; j--;) m[rnd() % k] ^= (uint8_t)(1u << (rnd() % 8u));
            else if (kind == 1) for (unsigned j = 1 + rnd() % 16u; j--;) m[rnd() % k] = (uint8_t)rnd();
            else if (kind == 2) k = 1 + rnd() % k;
            else m[3 + rnd() % (k > 3 ? k - 3 : 1)] ^= (uint8_t)rnd();
            both(m, k);
        }
    }
    pr("packets", 6, (const char *const[]){ "files_packets", "mutations", "same", "decoded", "order4_channels", "fails" },
       (const uint32_t[]){ npk, nmut, n_same, n_decoded, n_o4, fails });
    pr("pred4_steps", 4, (const char *const[]){ "c_ticks", "c_samples", "m33_ticks", "m33_samples" },
       (const uint32_t[]){ t_pred[0], s_pred[0], t_pred[1], s_pred[1] });
}

// ---- the kernel alone ----
static const int32_t k_edge[] = { INT32_MIN, INT32_MAX, 0, 1, -1, 2, -2, 0x7FFF, -0x8000, 0x8000, -0x8001, 0xFFFF,
                                  0x10000, -0x10000, 0x40000000, -0x40000000, INT32_MIN + 1, INT32_MAX - 1 };
static const int16_t k_cedge[] = { 32767, -32768, 32766, -32767, 0, 1, -1 };

static int32_t val(unsigned mode, unsigned cb, int hist) {
    switch (mode) {
    case 0:   // as the decoder: history within cb bits, residuals small
        if (hist) return (int32_t)(rnd() << (32u - cb)) >> (32u - cb);
        return (int32_t)(rnd() % 4001u) - 2000;
    case 1: return (int32_t)rnd();
    case 2: return k_edge[rnd() % (sizeof k_edge / sizeof k_edge[0])];
    default: return (rnd() & 1u) ? (int32_t)rnd() : k_edge[rnd() % (sizeof k_edge / sizeof k_edge[0])];
    }
}

static int32_t ka[F + 8], kb[F + 8];
static void kernel(void) {
    uint32_t calls = 0, aapcs = 0, cbs[33] = { 0 }, dens[16] = { 0 }, edge_coefs = 0, wraps = 0;
    for (uint32_t it = 0; it < KERNEL_ITERS; it++) {
        uint32_t n = 6u + rnd() % (it % 8u ? 60u : 400u);
        unsigned mode = rnd() % 4u, sel = rnd() % 8u;
        unsigned cb = sel < 3 ? 16u : sel < 6 ? 17u : 1u + rnd() % 32u;
        unsigned den = rnd() % 16u;   // the frame's 4-bit field
        cbs[cb]++;
        dens[den]++;
        for (uint32_t i = 0; i < n + 8u; i++) ka[i] = val(mode, cb, i < 9u || (rnd() & 1u));
        if (mode == 0)
            for (uint32_t i = 9; i < n + 4u; i++) ka[i] = val(0, cb, 0);
        memcpy(kb, ka, sizeof ka[0] * (n + 8u));
        AlacChan x, y;
        memset(&x, 0, sizeof x);
        x.den = (uint8_t)den;
        x.num = 4;
        for (unsigned k = 0; k < 32; k++) x.coefs[k] = (int16_t)rnd();
        for (unsigned k = 0; k < 4; k++)
            if (rnd() % 3u == 0) {
                x.coefs[k] = k_cedge[rnd() % (sizeof k_cedge / sizeof k_cedge[0])];
                edge_coefs++;
            }
        y = x;
        for (uint32_t j = 5; j < n;) {
            uint32_t step = (rnd() & 1u) ? 1u + rnd() % 4u : 1u + rnd() % n;
            uint32_t j1 = j + step < n ? j + step : n;
            int16_t before[4];
            memcpy(before, x.coefs, sizeof before);
            c_pred4(ka + 4, &x, cb, j, j1);
            for (unsigned k = 0; k < 4; k++)   // a coefficient that wrapped (seen when the run is short)
                wraps += (before[k] == 32767 && x.coefs[k] < 0) || (before[k] == -32768 && x.coefs[k] > 0);
            if (rnd() & 1u) alac_pred4_m33(kb + 4, &y, cb, j, j1);
            else if (aapcs_probe(kb + 4, &y, cb, j, j1)) fail("FAIL aapcs", it, j);
            else aapcs++;
            calls++;
            if (memcmp(ka, kb, sizeof ka[0] * (n + 8u)) || memcmp(&x, &y, sizeof x)) {
                if (++fails <= 20u)
                    pr("FAIL kernel", 6, (const char *const[]){ "array", "j", "j1", "mode", "cb", "den" },
                       (const uint32_t[]){ it, j, j1, mode, cb, den });
                break;
            }
            j = j1;
        }
    }
    pr("kernel", 6, (const char *const[]){ "arrays", "calls", "aapcs_checked", "edge_coefs", "cb16", "cb17" },
       (const uint32_t[]){ KERNEL_ITERS, calls, aapcs, edge_coefs, cbs[16], cbs[17] });
    uint32_t cb_seen = 0, den_seen = 0;
    for (unsigned i = 1; i <= 32; i++) cb_seen += cbs[i] != 0;
    for (unsigned i = 0; i < 16; i++) den_seen += dens[i] != 0;
    pr("coverage", 3, (const char *const[]){ "cb_values_of_32", "den_values_of_16", "coef_wraps" },
       (const uint32_t[]){ cb_seen, den_seen, wraps });
}

int main(void) {
    *(volatile uint32_t *)0xE000E014 = 0xFFFFFFu;
    *(volatile uint32_t *)0xE000E018 = 0;
    *(volatile uint32_t *)0xE000E010 = 5;
    uint32_t t0 = CVR;
    __asm__ volatile("ldr r0, =500000\n1: subs r0, #1\n bne 1b\n" ::: "r0", "cc");
    uint32_t cal = since(t0);
    pr("calibration", 1, (const char *const[]){ "ticks_per_1M_instructions" }, &cal);
    uintptr_t o[3] = { (uintptr_t)"in.bin", 1, 6 };
    fi = sh(1, o);
    if (fi < 0) leave(0x20023);
    packets();
    kernel();
    put(fails ? "M33CHECK FAIL\n" : "M33CHECK PASS\n");
    leave(0x20026);
    return 0;
}

extern uint32_t __stack_top, __bss_start__, __bss_end__, __data_load, __data_start, __data_end;

void reset(void) {
    for (uint32_t *p = &__data_start, *s = &__data_load; p < &__data_end;) *p++ = *s++;
    for (uint32_t *p = &__bss_start__; p < &__bss_end__;) *p++ = 0;
    main();
}

void fault(void) { leave(0x20023); }

__attribute__((section(".vectors"), used)) const void *const vec[16] = { &__stack_top, reset, fault, fault,
                                                                       fault, fault, fault };
