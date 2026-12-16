// aapcs_probe(): calls alac_pred4_m33 with r4 to r11 set to markers; 0 when they and sp come back intact.
.syntax unified
.cpu cortex-m33
.thumb
.text
.global aapcs_probe
.type aapcs_probe, %function
aapcs_probe:
    push {r4-r11, lr}
    ldr r12, [sp, #36]
    sub sp, sp, #8
    str r12, [sp]
    ldr r4, =0x4A4A0004
    ldr r5, =0x5A5A0005
    ldr r6, =0x6A6A0006
    ldr r7, =0x7A7A0007
    ldr r8, =0x8A8A0008
    ldr r9, =0x9A9A0009
    ldr r10, =0xAAAA000A
    ldr r11, =0xBABA000B
    mov lr, sp
    ldr r12, =g_probe_sp
    str lr, [r12]
    bl alac_pred4_m33
    mov r1, sp
    ldr r2, =g_probe_sp
    ldr r2, [r2]
    cmp r1, r2
    bne 1f
    ldr r1, =0x4A4A0004
    cmp r4, r1
    bne 1f
    ldr r1, =0x5A5A0005
    cmp r5, r1
    bne 1f
    ldr r1, =0x6A6A0006
    cmp r6, r1
    bne 1f
    ldr r1, =0x7A7A0007
    cmp r7, r1
    bne 1f
    ldr r1, =0x8A8A0008
    cmp r8, r1
    bne 1f
    ldr r1, =0x9A9A0009
    cmp r9, r1
    bne 1f
    ldr r1, =0xAAAA000A
    cmp r10, r1
    bne 1f
    ldr r1, =0xBABA000B
    cmp r11, r1
    bne 1f
    movs r0, #0
    b 2f
1:  movs r0, #1
2:  add sp, sp, #8
    pop {r4-r11, pc}
.ltorg
.bss
.balign 4
.global g_probe_sp
g_probe_sp: .space 4
