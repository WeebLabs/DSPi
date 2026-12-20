// Target side of m33_check.sh under QEMU semihosting (mps2-an505 for M33, mps2-an385 for M0+ code):
// decodes the records of IN_FILE into out.bin with the firmware decoder, one record in memory at a time.
#include <stddef.h>
#include <stdint.h>

void run_record(unsigned hd, unsigned chunk, const uint8_t *b, size_t len);

#ifndef IN_FILE
#define IN_FILE "in.bin"
#endif

static int sh(int op, void *arg) {
    register int r0 __asm__("r0") = op;
    register void *r1 __asm__("r1") = arg;
    __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
    return r0;
}

static int g_fo;
static uint8_t g_in[1u << 18];

void emit(const void *p, size_t n) {
    uintptr_t a[3] = { (uintptr_t)g_fo, (uintptr_t)p, n };
    sh(5, a);   // SYS_WRITE
}

static void leave(uintptr_t why) {
    sh(0x18, (void *)why);   // SYS_EXIT
    for (;;) {
    }
}

static int rd(int fi, void *p, size_t n) {
    uintptr_t a[3] = { (uintptr_t)fi, (uintptr_t)p, n };
    return sh(6, a);   // SYS_READ: bytes not read
}

int main(void) {
    uintptr_t o[3] = { (uintptr_t)IN_FILE, 1, sizeof IN_FILE - 1 };
    int fi = sh(1, o);
    if (fi < 0) leave(0x20023);
    uintptr_t w[3] = { (uintptr_t)"out.bin", 5, 7 };
    g_fo = sh(1, w);
    uint8_t h[6];
    while (rd(fi, h, 6) == 0) {
        size_t len = (size_t)h[2] | (size_t)h[3] << 8 | (size_t)h[4] << 16 | (size_t)h[5] << 24;
        if (len > sizeof g_in || rd(fi, g_in, len) != 0) leave(0x20023);
        run_record(h[0], h[1], g_in, len);
    }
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
