// Target side of m0_check.sh under QEMU semihosting: decodes in.bin into out.bin through the
// Thumb-1 path (sbc_dec_m0.S). M3 and M0+ run the same Thumb-1 code; only cycle counts differ.
#include <stddef.h>
#include <stdint.h>

void run_stream(const uint8_t *in, size_t n);

static int sh(int op, void *arg) {
    register int r0 __asm__("r0") = op;
    register void *r1 __asm__("r1") = arg;
    __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
    return r0;
}

static int g_fo;
static uint8_t g_in[3800u << 10];

void emit(const void *p, size_t n) {
    uintptr_t a[3] = { (uintptr_t)g_fo, (uintptr_t)p, n };
    sh(5, a);   // SYS_WRITE
}

static void leave(uintptr_t why) {
    sh(0x18, (void *)why);   // SYS_EXIT
    for (;;) {
    }
}

int main(void) {
    uintptr_t o[3] = { (uintptr_t)"in.bin", 1, 6 };
    int fi = sh(1, o);
    uintptr_t l[1] = { (uintptr_t)fi };
    int n = sh(12, l);   // SYS_FLEN
    if (fi < 0 || n < 0 || (size_t)n > sizeof g_in) leave(0x20023);
    uintptr_t rd[3] = { (uintptr_t)fi, (uintptr_t)g_in, (uintptr_t)n };
    sh(6, rd);
    uintptr_t w[3] = { (uintptr_t)"out.bin", 5, 7 };
    g_fo = sh(1, w);
    run_stream(g_in, (size_t)n);
    uintptr_t c[1] = { (uintptr_t)g_fo };
    sh(2, c);
    leave(0x20026);   // ADP_Stopped_ApplicationExit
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
