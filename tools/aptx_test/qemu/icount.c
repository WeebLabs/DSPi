// Instruction counts of aptx_dec_block() under QEMU -icount (icount.sh): a CMSDK timer read around each
// block gives virtual time, converted to instructions by a calibration loop of known length.
// Counts, not cycles: the cycle cost per instruction on the real core is an estimate.
#include "aptx_dec.h"
#include "aptx_prof.h"

#include <stddef.h>
#include <stdint.h>

#ifndef TIMER_BASE
#define TIMER_BASE 0x40000000u
#endif
#define T_CTRL  (*(volatile uint32_t *)(TIMER_BASE + 0x0))
#define T_VALUE (*(volatile uint32_t *)(TIMER_BASE + 0x4))
#define T_RELOAD (*(volatile uint32_t *)(TIMER_BASE + 0x8))

uint32_t icount_now(void) { return ~T_VALUE; }   // the timer counts down

#if defined(APTX_PROF) && APTX_PROF
uint32_t aptx_prof_cur[APTX_PROF_STAGES], aptx_prof_mark;
#endif

static int sh(int op, void *arg) {
    register int r0 __asm__("r0") = op;
    register void *r1 __asm__("r1") = arg;
    __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
    return r0;
}

static void say(const char *s) { sh(4, (void *)s); }   // SYS_WRITE0

static void say_u(const char *tag, uint64_t v) {
    char b[48], *p = b + sizeof b;
    *--p = 0;
    *--p = ' ';
    do { *--p = (char)('0' + v % 10); v /= 10; } while (v);
    say(tag);
    say(p);
}

static uint8_t g_in[1u << 20];
static AptxDec g_dec;

// One line per vector: "rec hd blocks sum min max [stage ticks...]", ticks of the timer; icount.sh converts.
static void run(const uint8_t *in, size_t n) {
    size_t p = 0;
    while (p + 6 <= n) {
        unsigned hd = in[p], chunk = in[p + 1];
        size_t len = (size_t)in[p + 2] | (size_t)in[p + 3] << 8 | (size_t)in[p + 4] << 16 | (size_t)in[p + 5] << 24;
        const uint8_t *b = in + p + 6;
        p += 6 + len;
        if (chunk) continue;
        aptx_dec_init(&g_dec, hd != 0);
        unsigned bs = hd ? APTX_HD_BLOCK : APTX_BLOCK, blocks = 0;
        uint32_t mn = 0xFFFFFFFFu, mx = 0;
        uint64_t sum = 0;
#ifdef ICOUNT_STREAM
        // The stream path: ICOUNT_STREAM bytes per call; min and max are per call, per block.
        static int32_t lr[2 * APTX_PAIRS * (ICOUNT_STREAM / APTX_BLOCK + 1)];
        for (size_t i = 0; i < len;) {
            unsigned c = len - i < ICOUNT_STREAM ? (unsigned)(len - i) : ICOUNT_STREAM, used;
            uint32_t t0 = icount_now();
            unsigned pairs = aptx_dec_stream(&g_dec, b + i, c, lr, sizeof lr / 8, &used);
            uint32_t t = icount_now() - t0;
            i += used;
            blocks += pairs / APTX_PAIRS;
            sum += t;
            if (pairs) {
                t /= pairs / APTX_PAIRS;
                mn = t < mn ? t : mn;
                mx = t > mx ? t : mx;
            }
        }
        (void)bs;
#else
        int32_t lr[8];
        for (size_t i = 0; i + bs <= len; i += bs, blocks++) {
            uint32_t t0 = icount_now();
            aptx_dec_block(&g_dec, b + i, lr);
            uint32_t t = icount_now() - t0;
            sum += t;
            mn = t < mn ? t : mn;
            mx = t > mx ? t : mx;
        }
#endif
        say_u("rec ", hd);
        say_u("", blocks);
        say_u("", sum);
        say_u("", mn);
        say_u("", mx);
#if defined(APTX_PROF) && APTX_PROF
        for (unsigned s = 0; s < APTX_PROF_STAGES; s++) {
            say_u("", aptx_prof_cur[s]);
            aptx_prof_cur[s] = 0;
        }
#endif
        say("\n");
    }
}

int main(void) {
    T_RELOAD = 0xFFFFFFFFu;
    T_VALUE = 0xFFFFFFFFu;
    T_CTRL = 1;
    // 2 instructions per iteration: the calibration of timer ticks to instructions.
    uint32_t k = 1u << 20, t0 = icount_now();
    __asm__ volatile(".syntax unified\n1: subs %0, %0, #1\n bne 1b" : "+l"(k) : : "cc");
    uint32_t ticks = icount_now() - t0;
    say_u("cal ", ticks);
    say_u("", 2u << 20);
    say("\n");

    uintptr_t o[3] = { (uintptr_t)"in.bin", 1, 6 };
    int fi = sh(1, o);
    uintptr_t l[1] = { (uintptr_t)fi };
    int n = sh(12, l);
    if (fi >= 0 && n > 0 && (size_t)n <= sizeof g_in) {
        uintptr_t rd[3] = { (uintptr_t)fi, (uintptr_t)g_in, (uintptr_t)n };
        sh(6, rd);
        run(g_in, (size_t)n);
    }
    sh(0x18, (void *)0x20026);
    for (;;) {
    }
}

extern uint32_t __stack_top, __bss_start__, __bss_end__, __data_load, __data_start, __data_end;

void reset(void) {
    for (uint32_t *p = &__data_start, *s = &__data_load; p < &__data_end;) *p++ = *s++;
    for (uint32_t *p = &__bss_start__; p < &__bss_end__;) *p++ = 0;
    main();
}

void fault(void) { sh(0x18, (void *)0x20023); }

__attribute__((section(".vectors"), used)) const void *const vec[16] = { &__stack_top, reset, fault, fault,
                                                                       fault, fault, fault };
