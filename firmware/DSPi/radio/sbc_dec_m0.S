// sbc_dec_m0.S: SBC synthesis for Cortex-M0+, bit-exact with the C paths in sbc_dec.c (only the
// target bench checksum checks it). Formats: current_architecture.md "SBC decoder speed and RAM placement".
.syntax unified
.cpu cortex-m0plus
.thumb

#define SAT_SHIFT 27        // 15 + OFRAC in sbc_dec.c
#define OUT_SHIFT 4         // 16 - OFRAC
#define ROW_BYTES 80        // one window row: 20 taps

// void sbc_window_m0(const int32_t (*hv)[10], const int32_t *w, const uint16_t *offs,
//                    int32_t *out, unsigned m)
// For each of m outputs: 10 taps, even slots from hv + offs[2j], odd slots from hv + offs[2j+1]
// (byte offsets), window row w + 80 j. An offs[2j+1] with bit 15 set marks a row whose taps of one
// parity are all zero: 5 taps 8 B apart from hv + offs[2j] and w + (offs[2j+1] & 0x7FFF).
// Per tap: H += (x >> 8) w and L += x w (low 32 bits). L - 256 H is sum (x & 255) w, under 2^31.
.section .text.sbc_window_m0, "ax", %progbits   // mono only: flash
.global sbc_window_m0
.type sbc_window_m0, %function
.thumb_func
sbc_window_m0:
    push {r4-r7, lr}
    mov r4, r8
    mov r5, r9
    mov r6, r10
    mov r7, r11
    push {r4-r7}
    ldr r4, [sp, #36]
    mov r8, r0
    mov r9, r2
    mov r10, r3
    mov r11, r4
    mov r2, r1

// r3 = H, r4 = L; x in r5, w in r7, wb the window row.
.macro TAP0 xo, wo, row, wb=r2
    ldr r4, [\row, #\xo]
    ldr r7, [\wb, #\wo]
    asrs r3, r4, #8
    muls r3, r7
    muls r4, r7
.endm
.macro TAP xo, wo, row, wb=r2
    ldr r5, [\row, #\xo]
    ldr r7, [\wb, #\wo]
    asrs r6, r5, #8
    muls r6, r7
    muls r5, r7
    adds r3, r6
    adds r4, r5
.endm

1:  mov r5, r9
    ldrh r0, [r5, #0]
    ldrh r1, [r5, #2]
    adds r5, #4
    mov r9, r5
    add r0, r8
    lsls r5, r1, #16
    bmi 4f
    add r1, r8
    TAP0 0, 0, r0
    TAP 4, 4, r1
    TAP 8, 8, r0
    TAP 12, 12, r1
    TAP 16, 16, r0
    TAP 20, 20, r1
    TAP 24, 24, r0
    TAP 28, 28, r1
    TAP 32, 32, r0
    TAP 36, 36, r1
2:  lsls r5, r3, #8
    subs r4, r4, r5
    asrs r4, r4, #8
    adds r3, r4
    asrs r5, r3, #SAT_SHIFT
    adds r5, #1
    cmp r5, #1
    bhi 5f
3:  lsls r3, r3, #OUT_SHIFT
    mov r5, r10
    stm r5!, {r3}
    mov r10, r5
    adds r2, #ROW_BYTES
    mov r5, r11
    subs r5, #1
    mov r11, r5
    bne 1b
    pop {r4-r7}
    mov r8, r4
    mov r9, r5
    mov r10, r6
    mov r11, r7
    pop {r4-r7, pc}
4:  lsls r5, r5, #1             // half row: window offset (offs & 0x7FFF)
    lsrs r5, r5, #17
    adds r1, r2, r5
    TAP0 0, 0, r0, r1
    TAP 8, 8, r0, r1
    TAP 16, 16, r0, r1
    TAP 24, 24, r0, r1
    TAP 32, 32, r0, r1
    b 2b
5:  asrs r3, r3, #31            // clamp: lim when positive, ~lim = -lim - 1 when negative
    ldr r5, =((1 << SAT_SHIFT) - 1)
    eors r3, r5
    b 3b
.ltorg
.size sbc_window_m0, . - sbc_window_m0

// void sbc_window2_m0(const int32_t (*hv)[10], const int32_t *w, const uint16_t *offs,
//                     int32_t *out0, int32_t *out1, unsigned m)
// sbc_window_m0() for both channels in one pass (channel 1's history 320 B after channel 0's),
// sharing each window load. out1 NULL: PCM16 pairs (left, right) at out0, as pcm16(q31()) rounds.
#if DSPI_RADIO
.section .time_critical.sbc_window2_m0, "ax", %progbits
#else
.section .text.sbc_window2_m0, "ax", %progbits
#endif
.global sbc_window2_m0
.type sbc_window2_m0, %function
.thumb_func
sbc_window2_m0:
    push {r4-r7, lr}
    mov r4, r8
    mov r5, r9
    mov r6, r10
    mov r7, r11
    push {r4-r7}
    sub sp, #16                 // [sp] hv, [sp, #4] out0, [sp, #8] out1, [sp, #12] outputs left
    ldr r4, [sp, #52]
    ldr r5, [sp, #56]
    str r0, [sp, #0]
    str r3, [sp, #4]
    str r4, [sp, #8]
    str r5, [sp, #12]
    mov r12, r2
    mov r4, r1

// r8/r9 = H/L of channel 0, r10/r11 of channel 1; w in r5, x in r6, t in r7, wb the window row.
.macro TAP2 xo, wo, ra, rb, wb, first
    ldr r5, [\wb, #\wo]
    ldr r6, [\ra, #\xo]
    asrs r7, r6, #8
    muls r7, r5
    muls r6, r5
.if \first
    mov r8, r7
    mov r9, r6
.else
    add r8, r7
    add r9, r6
.endif
    ldr r6, [\rb, #\xo]
    asrs r7, r6, #8
    muls r7, r5
    muls r6, r5
.if \first
    mov r10, r7
    mov r11, r6
.else
    add r10, r7
    add r11, r6
.endif
.endm

// H + (L - 256 H) / 256, clamped and shifted to Q31, stored through the pointer at [sp, #slot].
.macro SUM2 h, l
    mov r5, \h
    mov r6, \l
    lsls r7, r5, #8
    subs r6, r6, r7
    asrs r6, r6, #8
    adds r5, r6
.endm
.macro FIN2 h, l, slot
    SUM2 \h, \l
    asrs r6, r5, #SAT_SHIFT
    adds r6, #1
    cmp r6, #1
    bls 7f
    asrs r5, r5, #31
    ldr r6, =((1 << SAT_SHIFT) - 1)
    eors r5, r6
7:  lsls r5, r5, #OUT_SHIFT
    ldr r6, [sp, #\slot]
    stm r6!, {r5}
    str r6, [sp, #\slot]
.endm
// The same sum rounded to PCM16, ((x >> 11) + 1) >> 1 saturated, stored at [sp, #4] + off.
.macro FIN2P h, l, off
    SUM2 \h, \l
    asrs r5, r5, #(SAT_SHIFT - 16)
    adds r5, #1
    asrs r5, r5, #1
    asrs r6, r5, #15
    adds r6, #1
    cmp r6, #1
    bls 7f
    asrs r5, r5, #31
    ldr r6, =0x7FFF
    eors r5, r6
7:  ldr r6, [sp, #4]
    strh r5, [r6, #\off]
.endm

1:  mov r5, r12
    ldrh r0, [r5, #0]
    ldrh r1, [r5, #2]
    adds r5, #4
    mov r12, r5
    ldr r6, [sp, #0]
    adds r0, r6                 // channel 0, even slots
    movs r7, #160
    lsls r7, r7, #1
    adds r2, r0, r7             // channel 1, even slots
    lsls r5, r1, #16
    bpl 5f
    b 4f
5:  adds r1, r6                 // channel 0, odd slots
    adds r3, r1, r7             // channel 1, odd slots
    TAP2 0, 0, r0, r2, r4, 1
    TAP2 4, 4, r1, r3, r4, 0
    TAP2 8, 8, r0, r2, r4, 0
    TAP2 12, 12, r1, r3, r4, 0
    TAP2 16, 16, r0, r2, r4, 0
    TAP2 20, 20, r1, r3, r4, 0
    TAP2 24, 24, r0, r2, r4, 0
    TAP2 28, 28, r1, r3, r4, 0
    TAP2 32, 32, r0, r2, r4, 0
    TAP2 36, 36, r1, r3, r4, 0
2:  ldr r5, [sp, #8]
    cmp r5, #0
    beq 3f
    FIN2 r8, r9, 4
    FIN2 r10, r11, 8
8:  adds r4, #ROW_BYTES
    ldr r5, [sp, #12]
    subs r5, #1
    str r5, [sp, #12]
    beq 6f
    b 1b
6:  add sp, #16
    pop {r4-r7}
    mov r8, r4
    mov r9, r5
    mov r10, r6
    mov r11, r7
    pop {r4-r7, pc}
4:  lsls r5, r5, #1             // half row: window offset (offs & 0x7FFF)
    lsrs r5, r5, #17
    adds r1, r4, r5
    TAP2 0, 0, r0, r2, r1, 1
    TAP2 8, 8, r0, r2, r1, 0
    TAP2 16, 16, r0, r2, r1, 0
    TAP2 24, 24, r0, r2, r1, 0
    TAP2 32, 32, r0, r2, r1, 0
    b 2b
3:  FIN2P r8, r9, 0
    FIN2P r10, r11, 2
    adds r6, #4
    str r6, [sp, #4]
    b 8b
.ltorg
.size sbc_window2_m0, . - sbc_window2_m0

// Q16 DCT constants, as in sbc_dec.c.
#define C8_1 60547
#define C8_3 25080
#define R2 46341
#define C16_1 64277
#define S16_1 12785
#define C16_3 54491
#define S16_3 36410

// dst = mul16(a, c) with r12 = 0x8000: (a >> 16) c + ((a & 0xFFFF) c + 0x8000) >> 16. t is
// clobbered; t may be a when a is not needed afterwards.
.macro MUL16 dst, a, c, t
    asrs \dst, \a, #16
    muls \dst, \c
    uxth \t, \a
    muls \t, \c
    add \t, r12
    lsrs \t, \t, #16
    adds \dst, \t
.endm

// r0 |= x ^ (x >> 31): any history value outside [-2^20, 2^20) sets a bit at 20 or above.
.macro CHK x, t
    asrs \t, \x, #31
    eors \t, \x
    orrs r0, \t
.endm

// uint32_t sbc_dct8_m0(const int32_t *s, int32_t *col)
// The eight distinct matrixing values of one block into col[0], col[10], ... col[70] (the history
// rows at slot head), as matrix() computes them. Returns nonzero when one needs the clamp.
#if DSPI_RADIO
.section .time_critical.sbc_dct8_m0, "ax", %progbits
#else
.section .text.sbc_dct8_m0, "ax", %progbits
#endif
.global sbc_dct8_m0
.type sbc_dct8_m0, %function
.thumb_func
sbc_dct8_m0:
    push {r4-r7, lr}
    mov r4, r8
    mov r5, r9
    mov r6, r10
    mov r7, r11
    push {r4-r7}
    movs r6, #128
    lsls r6, r6, #8
    mov r12, r6
    ldr r2, [r0, #0]
    ldr r3, [r0, #28]
    subs r4, r2, r3
    adds r2, r2, r3             // a0
    mov r8, r4                  // b0
    ldr r3, [r0, #4]
    ldr r4, [r0, #24]
    subs r5, r3, r4
    adds r3, r3, r4             // a1
    mov r9, r5                  // b1
    ldr r4, [r0, #8]
    ldr r5, [r0, #20]
    subs r6, r4, r5
    adds r4, r4, r5             // a2
    mov r10, r6                 // b2
    ldr r5, [r0, #12]
    ldr r6, [r0, #16]
    subs r7, r5, r6
    adds r5, r5, r6             // a3
    mov r11, r7                 // b3
    adds r6, r2, r5             // p0
    subs r2, r2, r5             // q0
    adds r5, r3, r4             // p1
    subs r3, r3, r4             // q1
    adds r4, r6, r5             // y0
    subs r6, r6, r5             // p0 - p1
    negs r4, r4
    asrs r0, r4, #31
    eors r0, r4
    adds r1, #160
    str r4, [r1, #120]          // row 7: -y0
    ldr r7, =R2
    MUL16 r4, r6, r7, r5        // y2
    CHK r4, r5
    subs r1, #160
    str r4, [r1, #0]            // row 0: y2
    ldr r7, =C8_1
    MUL16 r4, r2, r7, r5        // q0 c8_1
    MUL16 r6, r3, r7, r5        // q1 c8_1
    ldr r7, =C8_3
    MUL16 r5, r3, r7, r3        // q1 c8_3
    adds r4, r5                 // y1
    MUL16 r5, r2, r7, r2        // q0 c8_3
    subs r5, r5, r6             // y3
    CHK r5, r2
    str r5, [r1, #80]           // row 2: y3
    negs r4, r4
    CHK r4, r2
    adds r1, #160
    str r4, [r1, #40]           // row 5: -y1
    subs r1, #160
    mov r2, r8                  // b0
    mov r3, r11                 // b3
    ldr r7, =C16_3
    MUL16 r4, r3, r7, r5        // b3 c16_3
    MUL16 r6, r2, r7, r5        // b0 c16_3
    ldr r7, =S16_3
    MUL16 r5, r2, r7, r2        // b0 s16_3
    adds r4, r5                 // y4
    MUL16 r5, r3, r7, r3        // b3 s16_3
    subs r6, r6, r5             // y7
    mov r8, r4
    mov r11, r6
    mov r2, r9                  // b1
    mov r3, r10                 // b2
    ldr r7, =C16_1
    MUL16 r4, r3, r7, r5        // b2 c16_1
    MUL16 r6, r2, r7, r5        // b1 c16_1
    ldr r7, =S16_1
    MUL16 r5, r2, r7, r2        // b1 s16_1
    adds r4, r5                 // y5
    MUL16 r5, r3, r7, r3        // b2 s16_1
    subs r6, r6, r5             // y6
    mov r2, r8                  // y4
    mov r3, r11                 // y7
    subs r5, r2, r6
    CHK r5, r7
    str r5, [r1, #40]           // row 1: y4 - y6
    subs r5, r4, r3
    CHK r5, r7
    adds r1, #160
    str r5, [r1, #0]            // row 4: y5 - y7
    adds r2, r2, r6             // z4
    adds r3, r3, r4             // z7
    subs r4, r3, r2             // z7 - z4
    adds r6, r3, r2             // z7 + z4
    ldr r7, =R2
    MUL16 r5, r6, r7, r6
    negs r5, r5
    CHK r5, r6
    str r5, [r1, #80]           // row 6: -(z7 + z4) r2
    MUL16 r5, r4, r7, r4
    CHK r5, r6
    subs r1, #160
    str r5, [r1, #120]          // row 3: (z7 - z4) r2
    lsrs r0, r0, #20
    pop {r4-r7}
    mov r8, r4
    mov r9, r5
    mov r10, r6
    mov r11, r7
    pop {r4-r7, pc}
.ltorg
.size sbc_dct8_m0, . - sbc_dct8_m0

// uint32_t sbc_unpack_m0(const uint8_t *bits, int32_t *s, unsigned n, SbcBits *br, const uint32_t *dq)
// n samples: bits[i] bits each (scale factor at bits[i + 16]), dequantised into s[i] as dequant()
// does up to 12 bits. Above 12 bits s[i] keeps the raw sample and bit i of the result is set.
// br: { acc, nb, p, end }, the bit reader of sbc_dec.c; dq: { 2 F, (2 - 2^b) F } per b.
#if DSPI_RADIO
.section .time_critical.sbc_unpack_m0, "ax", %progbits
#else
.section .text.sbc_unpack_m0, "ax", %progbits
#endif
.global sbc_unpack_m0
.type sbc_unpack_m0, %function
.thumb_func
sbc_unpack_m0:
    push {r4-r7, lr}
    mov r4, r8
    mov r5, r9
    mov r6, r10
    mov r7, r11
    push {r0, r3, r4-r7}        // [sp] bits start, [sp, #4] br
    ldr r4, [sp, #44]           // dq (5th argument)
    mov r9, r4
    adds r2, r0, r2
    mov r8, r2                  // bits end
    movs r2, #0
    mov r11, r2                 // wide mask
    ldr r2, [r3, #12]
    mov r10, r2                 // frame end
    ldr r5, [r3, #8]            // p
    ldr r4, [r3, #4]            // nb
    ldr r3, [r3, #0]            // acc
    cmp r0, r8
    beq 9f
1:  ldrb r6, [r0]
    cmp r6, #0
    beq 7f
    cmp r4, r6
    blo 5f
2:  movs r2, r3
    movs r7, #32
    subs r7, r7, r6
    lsrs r2, r7                 // q
    lsls r3, r6
    subs r4, r4, r6
    cmp r6, #12
    bhi 8f
    lsls r6, r6, #3
    add r6, r9
    ldr r7, [r6, #0]
    muls r2, r7
    ldr r7, [r6, #4]
    adds r2, r7                 // n F (wraps through 2^32 like the C)
    ldrb r7, [r0, #16]
    movs r6, #25
    subs r6, r6, r7
    asrs r2, r6
    adds r2, #1
    asrs r2, r2, #1
3:  stm r1!, {r2}
    adds r0, #1
    cmp r0, r8
    bne 1b
9:  ldr r2, [sp, #4]
    str r3, [r2, #0]
    str r4, [r2, #4]
    str r5, [r2, #8]
    mov r0, r11
    add sp, #8
    pop {r4-r7}
    mov r8, r4
    mov r9, r5
    mov r10, r6
    mov r11, r7
    pop {r4-r7, pc}
5:  mov r7, r10                 // refill 16 bits; bytes at or past the frame end read 0
    adds r2, r5, #1
    cmp r2, r7
    bhs 6f
    ldrb r2, [r5, #0]
    ldrb r7, [r5, #1]
    lsls r2, r2, #8
    orrs r2, r7
4:  movs r7, #16
    subs r7, r7, r4
    lsls r2, r7
    orrs r3, r2
    adds r4, #16
    adds r5, #2
    b 2b
6:  movs r2, #0
    cmp r5, r7
    bhs 4b
    ldrb r2, [r5, #0]
    lsls r2, r2, #8
    b 4b
7:  movs r2, #0
    b 3b
8:  ldr r7, [sp, #0]            // above 12 bits: keep q, flag sample i
    subs r7, r0, r7
    movs r6, #1
    lsls r6, r7
    mov r7, r11
    orrs r7, r6
    mov r11, r7
    b 3b
.size sbc_unpack_m0, . - sbc_unpack_m0
