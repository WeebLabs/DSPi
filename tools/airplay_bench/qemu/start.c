#include <stdint.h>
#include <string.h>
extern uint32_t __stack_top, __bss_start__, __bss_end__;
int main(void);
void Reset_Handler(void) {
    for (uint32_t *p = &__bss_start__; p < &__bss_end__; p++) *p = 0;
    main();
    // semihosting exit
    register uint32_t r0 __asm__("r0") = 0x18; register uint32_t r1 __asm__("r1") = 0x20026;
    __asm__ volatile("bkpt 0xAB" :: "r"(r0), "r"(r1));
    for (;;) {}
}
void Default_Handler(void) { for (;;) {} }
__attribute__((section(".vectors"), used)) const void *vectors[16] = {
    &__stack_top, Reset_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, 0, 0, 0, 0, Default_Handler, Default_Handler, 0, Default_Handler, Default_Handler };
void sh_puts(const char *s) {
    register uint32_t r0 __asm__("r0") = 0x04; register const char *r1 __asm__("r1") = s;
    __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
}
