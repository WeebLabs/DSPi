// sbc_dec_m0.S: SBC decoding for Cortex-M0+, bit-exact with the C paths in sbc_dec.c (checked by
// tools/sbc_test/m0_check.sh under QEMU). Formats: current_architecture.md "SBC decoder speed and RAM placement".
.syntax unified
.cpu cortex-m0plus
.thumb

#define SAT_SHIFT 27        // 15 + OFRAC in sbc_dec.c
#define OUT_SHIFT 4         // 16 - OFRAC

#if DSPI_RADIO
#define HOT(name) .section .time_critical.name, "ax", %progbits
#else
#define HOT(name) .section .text.name, "ax", %progbits
#endif

// void sbc_window_m0(const int32_t *hv, const int32_t *w, const uint16_t *offs, int32_t *out, unsigned m)
// One channel's history at hv (slots 8 B apart). For each of m outputs: 10 taps, even slots from
// hv + offs[2j], odd slots from hv + offs[2j+1] (byte offsets), window row w + 80 j. An offs[2j+1]
// with bit 15 set marks a row whose taps of one parity are all zero: 5 taps 16 B apart from
// hv + offs[2j] and w + (offs[2j+1] & 0x7FFF). Per tap: H += (x >> 8) w and L += x w (low 32 bits).
.section .text.sbc_window_m0, "ax", %progbits   // mono and 4 subbands only: flash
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
    TAP 8, 4, r1
    TAP 16, 8, r0
    TAP 24, 12, r1
    TAP 32, 16, r0
    TAP 40, 20, r1
    TAP 48, 24, r0
    TAP 56, 28, r1
    TAP 64, 32, r0
    TAP 72, 36, r1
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
    adds r2, #80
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
    TAP 16, 8, r0, r1
    TAP 32, 16, r0, r1
    TAP 48, 24, r0, r1
    TAP 64, 32, r0, r1
    b 2b
5:  asrs r3, r3, #31            // clamp: lim when positive, ~lim = -lim - 1 when negative
    ldr r5, =((1 << SAT_SHIFT) - 1)
    eors r3, r5
    b 3b
.ltorg
.size sbc_window_m0, . - sbc_window_m0

// Q16 DCT constants, as in sbc_dec.c.
#define C8_1 60547
#define C8_3 25080
#define R2 46341
#define C16_1 64277
#define S16_1 12785
#define C16_3 54491
#define S16_3 36410
#define VMAX ((1 << 20) - 1)

// dst = mul16(a, c) with r12 = 0x8000: (a >> 16) c + ((a & 0xFFFF) c + 0x8000) >> 16. t is
// clobbered; t may be a when a is not needed afterwards, dst may not.
.macro MUL16 dst, a, c, t
    asrs \dst, \a, #16
    muls \dst, \c
    uxth \t, \a
    muls \t, \c
    add \t, r12
    lsrs \t, \t, #16
    adds \dst, \t
.endm

// r3 |= x ^ (x >> 31): any history value outside [-2^20, 2^20) sets a bit at 20 or above.
.macro CHK x, t
    asrs \t, \x, #31
    eors \t, \x
    orrs r3, \t
.endm

// sbc_synth8_m0() frame: the s pointer, then the store pointers of the matrixing for channel 0
// (channel 1 is 4 B on): rows 0 and 7 (Q), and the a and b rows of the pairs 1-4, 2-5, 3-6.
#define F_S 0
#define F_Q 4
#define F_A0 8
#define F_B0 12
#define F_A1 16
#define F_B1 20
#define F_A2 24
#define F_B2 28
#define F_V 32
#define F_HD 36
#define F_OUT 40
#define F_K0 44
#define FRAME 48
#define F_W (FRAME + 36)            // fifth argument, above the saved registers

// One channel's matrixing (s at F_S + so) into history slot hd (+ po for channel 1), as matrix().
.macro DCT8 so, po
    ldr r0, [sp, #F_S]
.if \so
    adds r0, #\so
.endif
    ldm r0, {r0-r7}
    adds r0, r0, r7             // a0 = s0 + s7
    lsls r7, r7, #1
    subs r7, r0, r7             // b0 = s0 - s7
    adds r1, r1, r6
    lsls r6, r6, #1
    subs r6, r1, r6             // a1, b1
    adds r2, r2, r5
    lsls r5, r5, #1
    subs r5, r2, r5             // a2, b2
    adds r3, r3, r4
    lsls r4, r4, #1
    subs r4, r3, r4             // a3, b3
    mov r8, r7
    mov r9, r6
    mov r10, r5
    mov r11, r4
    adds r4, r0, r3             // p0
    subs r0, r0, r3             // q0
    adds r5, r1, r2             // p1
    subs r1, r1, r2             // q1
    adds r2, r4, r5
    negs r2, r2                 // row 7: -y0
    asrs r3, r2, #31
    eors r3, r2
    ldr r6, [sp, #F_Q]
    str r2, [r6, #80 + \po]
    subs r4, r4, r5             // p0 - p1
    ldr r7, =R2
    MUL16 r5, r4, r7, r4        // row 0: y2
    CHK r5, r2
    str r5, [r6, #\po]
    ldr r7, =C8_1
    MUL16 r4, r0, r7, r5        // q0 c8_1
    MUL16 r6, r1, r7, r5        // q1 c8_1
    ldr r7, =C8_3
    MUL16 r5, r1, r7, r1        // q1 c8_3
    adds r4, r5                 // y1
    MUL16 r5, r0, r7, r0        // q0 c8_3
    subs r5, r5, r6             // row 2: y3
    negs r4, r4                 // row 5: -y1
    CHK r5, r0
    CHK r4, r0
    ldr r6, [sp, #F_A1]
    str r5, [r6, #\po]
    ldr r6, [sp, #F_B1]
    str r4, [r6, #\po]
    mov r0, r8                  // b0
    mov r1, r11                 // b3
    ldr r7, =C16_3
    MUL16 r4, r1, r7, r5        // b3 c16_3
    MUL16 r6, r0, r7, r5        // b0 c16_3
    ldr r7, =S16_3
    MUL16 r5, r0, r7, r0        // b0 s16_3
    adds r4, r5                 // y4
    MUL16 r5, r1, r7, r1        // b3 s16_3
    subs r6, r6, r5             // y7
    mov r8, r4
    mov r11, r6
    mov r0, r9                  // b1
    mov r1, r10                 // b2
    ldr r7, =C16_1
    MUL16 r4, r1, r7, r5        // b2 c16_1
    MUL16 r6, r0, r7, r5        // b1 c16_1
    ldr r7, =S16_1
    MUL16 r5, r0, r7, r0        // b1 s16_1
    adds r4, r5                 // y5
    MUL16 r5, r1, r7, r1        // b2 s16_1
    subs r6, r6, r5             // y6
    mov r0, r8                  // y4
    mov r1, r11                 // y7
    subs r5, r0, r6             // row 1: y4 - y6
    CHK r5, r7
    subs r2, r4, r1             // row 4: y5 - y7
    CHK r2, r7
    ldr r7, [sp, #F_A0]
    str r5, [r7, #\po]
    ldr r7, [sp, #F_B0]
    str r2, [r7, #\po]
    adds r0, r0, r6             // z4
    adds r1, r1, r4             // z7
    subs r4, r1, r0
    adds r6, r1, r0
    ldr r7, =R2
    MUL16 r5, r6, r7, r6
    negs r5, r5                 // row 6: -(z7 + z4) r2
    CHK r5, r6
    MUL16 r2, r4, r7, r4        // row 3: (z7 - z4) r2
    CHK r2, r6
    ldr r7, [sp, #F_A2]
    str r2, [r7, #\po]
    ldr r7, [sp, #F_B2]
    str r5, [r7, #\po]
    lsrs r3, r3, #20
    beq 1f
    movs r0, #\po
    bl synth8_clamp
1:
.endm

// One window tap for both channels: x of channel 0 and 1 from r4 (walking), w at r5 + wo.
// Channel 0 sums H/L in r8/r9, channel 1 in r6/r7.
.macro TAPW wo, skip=0
    ldm r4!, {r0, r1}
.if \skip
    adds r4, #8
.endif
    ldr r2, [r5, #\wo]
    asrs r3, r0, #8
    muls r3, r2
    add r8, r3
    muls r0, r2
    add r9, r0
    asrs r3, r1, #8
    muls r3, r2
    adds r6, r3
    muls r1, r2
    adds r7, r1
.endm
// The first tap of an output starts the four sums.
.macro TAPW0 skip=0
    ldm r4!, {r0, r7}
.if \skip
    adds r4, #8
.endif
    ldr r2, [r5, #0]
    asrs r6, r7, #8
    muls r6, r2
    muls r7, r2
    asrs r3, r0, #8
    muls r3, r2
    mov r8, r3
    muls r0, r2
    mov r9, r0
.endm

// void sbc_synth8_m0(int32_t *v, const int32_t *s, void *out, unsigned hd, const int32_t *w)
// Matrixing of both channels (s: 8 samples of channel 0, then 8 of channel 1) into history slot
// hd, then the window from w = k_win8 at slot 0. out: PCM16 pairs (left, right) as pcm16(q31())
// rounds, or with bit 0 set Q31 into int32_t[2][8] at out - 1. History layout: sbc_dec.c k_phys.
HOT(sbc_synth8_m0)
.global sbc_synth8_m0
.type sbc_synth8_m0, %function
.thumb_func
sbc_synth8_m0:
    push {r4-r7, lr}
    mov r4, r8
    mov r5, r9
    mov r6, r10
    mov r7, r11
    push {r4-r7}
    sub sp, #FRAME
    str r1, [sp, #F_S]
    str r0, [sp, #F_V]
    str r3, [sp, #F_HD]
    str r2, [sp, #F_OUT]
    lsls r7, r3, #31
    asrs r7, r7, #31
    movs r6, #80
    ands r7, r6                 // 80 at an odd slot: the pairs swap rows
    lsls r3, r3, #3
    adds r0, r0, r3             // P: slot hd of row 0
    adds r2, r0, r7             // A0
    subs r3, r0, r7
    adds r3, #80                // B0
    movs r1, #240
    lsls r1, r1, #1
    adds r1, r0                 // Q: rows 0 and 7
    movs r7, #160
    adds r4, r2, r7             // A1
    adds r5, r3, r7             // B1
    adds r6, r4, r7             // A2
    adds r7, r5, r7             // B2
    add r0, sp, #F_Q
    stm r0!, {r1-r7}
    movs r6, #128
    lsls r6, r6, #8
    mov r12, r6
    DCT8 0, 0
    DCT8 32, 4
    b 9f
.ltorg
9:  ldr r0, [sp, #F_V]
    mov r12, r0
    ldr r0, [sp, #F_HD]
    lsls r0, r0, #31
    lsrs r0, r0, #27            // 16 at an odd head
    ldr r1, =k_rows8
    adds r0, r1
    mov r11, r0
    ldr r5, [sp, #F_W]
    ldr r0, [sp, #F_OUT]
    ldr r1, =.Lw_fin16
    lsrs r2, r0, #1             // carry: Q31 output
    bcc 3f
    subs r0, #1
    ldr r1, =.Lw_fin31
3:  mov r10, r0
    mov lr, r1                  // every output's taps end in a jump to its finishing code
    b .Lw_head

// r4 walks one history row (both channels per slot), r5 the window row, r10 the output, r11 the
// row codes (0xFF ends the loop). Channel 0 sums in r8/r9 and channel 1 in r6/r7.
.Lw_more:
    cmp r4, #0xFF
    beq 4f
    b .Lw_half
4:  add sp, #FRAME
    pop {r4-r7}
    mov r8, r4
    mov r9, r5
    mov r10, r6
    mov r11, r7
    pop {r4-r7, pc}
// H + (L - 256 H) / 256 per channel, as Q31 (clamped as q31()), channel 1 32 B after channel 0.
.Lw_fin31:
    lsls r3, r6, #8
    subs r7, r7, r3
    asrs r7, r7, #8
    adds r6, r6, r7
    mov r0, r8
    mov r1, r9
    lsls r3, r0, #8
    subs r1, r1, r3
    asrs r1, r1, #8
    adds r0, r0, r1
    asrs r2, r0, #SAT_SHIFT
    adds r2, #1
    cmp r2, #1
    bls 1f
    asrs r0, r0, #31
    ldr r2, =((1 << SAT_SHIFT) - 1)
    eors r0, r2
1:  lsls r0, r0, #OUT_SHIFT
    asrs r2, r6, #SAT_SHIFT
    adds r2, #1
    cmp r2, #1
    bls 2f
    asrs r6, r6, #31
    ldr r2, =((1 << SAT_SHIFT) - 1)
    eors r6, r2
2:  lsls r6, r6, #OUT_SHIFT
    mov r3, r10
    str r0, [r3, #0]
    str r6, [r3, #32]
    adds r3, #4
    mov r10, r3
    adds r5, #80
    b .Lw_head
.Lw_sat1:
    asrs r6, r6, #31            // PCM16 saturation: 0x7FFF, or ~0x7FFF when negative
    ldr r2, =0x7FFF
    eors r6, r2
    b .Lw_s1
.Lw_sat0:
    asrs r0, r0, #31
    ldr r2, =0x7FFF
    eors r0, r2
    b .Lw_s0
// The same sums as PCM16 pairs, rounded and saturated as pcm16(q31()); falls into the next output.
.Lw_fin16:
    lsls r3, r6, #8
    subs r7, r7, r3
    asrs r7, r7, #8
    adds r6, r6, r7
    mov r0, r8
    mov r1, r9
    lsls r3, r0, #8
    subs r1, r1, r3
    asrs r1, r1, #8
    adds r0, r0, r1
    asrs r6, r6, #(SAT_SHIFT - 16)
    adds r6, #1
    asrs r6, r6, #1
    sxth r2, r6
    cmp r2, r6
    bne .Lw_sat1
.Lw_s1:
    asrs r0, r0, #(SAT_SHIFT - 16)
    adds r0, #1
    asrs r0, r0, #1
    sxth r2, r0
    cmp r2, r0
    bne .Lw_sat0
.Lw_s0:
    lsls r6, r6, #16
    uxth r0, r0
    orrs r0, r6
    mov r3, r10
    stm r3!, {r0}
    mov r10, r3
    adds r5, #80
.Lw_head:
    mov r3, r11
    ldrb r4, [r3]
    adds r3, #1
    mov r11, r3
    lsls r3, r4, #25            // carry: a half row or the end
    bcs .Lw_more
    lsrs r4, r3, #22
    add r4, r12
    TAPW0
    TAPW 4
    TAPW 8
    TAPW 12
    TAPW 16
    TAPW 20
    TAPW 24
    TAPW 28
    TAPW 32
    TAPW 36
    mov pc, lr
.Lw_half:                       // five taps 16 B apart from the first slot
    lsrs r4, r3, #22
    lsls r3, r4, #28
    lsrs r3, r3, #29            // 4 x first slot: the window offset
    add r4, r12
    adds r5, r5, r3
    str r3, [sp, #F_K0]
    TAPW0 1
    TAPW 8, 1
    TAPW 16, 1
    TAPW 24, 1
    TAPW 32
    ldr r3, [sp, #F_K0]
    subs r5, r5, r3
    mov pc, lr

// r0: channel offset. Clamps the eight values DCT8 just stored, as vclamp() (called by bl).
synth8_clamp:
    add r5, sp, #F_Q
    ldr r1, [r5]
    adds r1, r0
    movs r4, #80                // row 7 first, then row 0 and the six pair rows
    movs r6, #8
1:  ldr r2, [r1, r4]
    asrs r3, r2, #20
    adds r3, #1
    cmp r3, #1
    bls 2f
    asrs r2, r2, #31
    ldr r3, =VMAX
    eors r2, r3
    str r2, [r1, r4]
2:  subs r6, #1
    beq 3f
    movs r4, #0
    ldr r1, [r5]
    adds r5, #4
    adds r1, r0
    b 1b
3:  bx lr
.ltorg
.size sbc_synth8_m0, . - sbc_synth8_m0

// Row codes of sbc_synth8_m0() by head parity: physical row x 10 + first slot, bit 7 a half row,
// 0xFF the end. The odd-head codes start 16 B on.
HOT(k_rows8)
.type k_rows8, %object
k_rows8:
    .byte 60, 0, 20, 40, 0x80 | 71, 40, 20, 0, 0xFF, 0, 0, 0, 0, 0, 0, 0
    .byte 60, 10, 30, 50, 0x80 | 70, 50, 30, 10, 0xFF
.size k_rows8, . - k_rows8

// void sbc_unpack8_m0(SbcDec *d, int32_t *s, const uint32_t *dq, const uint32_t *recip)
// The 16 samples of one 8-subband stereo block as unpack_block() leaves them: dequantised (above
// 12 bits as dequant_wide()), joint pairs resolved, d->pos moved on. Field offsets: sbc_dec.c.
#define D_LEN 10
#define D_JOIN 12
#define D_BITS 14
#define D_P 48
#define D_POS 52
#define D_BLKBITS 54
.macro JOIN o
    lsrs r2, r2, #1
    bcc 11f
    ldr r3, [r1, #\o]
    ldr r4, [r1, #(\o + 32)]
    adds r5, r3, r4
    subs r3, r3, r4
    str r5, [r1, #\o]
    str r3, [r1, #(\o + 32)]
11:
.endm
HOT(sbc_unpack8_m0)
.global sbc_unpack8_m0
.type sbc_unpack8_m0, %function
.thumb_func
sbc_unpack8_m0:
    push {r4-r7, lr}
    mov r12, r2                 // dq
    subs r3, #52                // recip - 4 x 13: indexed by 4 b
    ldr r5, [r0, #D_P]
    ldrh r2, [r0, #D_LEN]
    adds r2, r5, r2             // frame end
    push {r2, r3}
    ldrh r6, [r0, #D_POS]
    lsrs r2, r6, #3
    adds r5, r5, r2             // byte of the first bit
    adds r0, #D_BITS
    movs r2, r0
    adds r2, #16
    mov lr, r2                  // bits end
    ldr r7, [sp, #0]
    adds r2, r5, #1             // first 16 bits, as the refill below
    cmp r2, r7
    blo 13f
    movs r2, #0                 // the first bits at or past the frame end
    cmp r5, r7
    bhs 10f
    ldrb r2, [r5, #0]
    lsls r2, r2, #8
    adds r5, #1
    b 10f
13: ldrb r2, [r5, #0]
    ldrb r7, [r5, #1]
    lsls r2, r2, #8
    orrs r2, r7
    adds r5, #2
10: lsls r3, r2, #16
    movs r4, #7
    ands r6, r4
    lsls r3, r6                 // skip pos & 7 bits
    movs r4, #16
    subs r4, r4, r6
// r3 holds r4 bits, most significant first; r5 the next frame byte.
1:  ldrb r6, [r0]
    cmp r6, #0
    beq 7f
    subs r4, r4, r6
    bmi 5f
2:  movs r2, r3
    movs r7, #32
    subs r7, r7, r6
    lsrs r2, r7                 // q
    lsls r3, r6
    cmp r6, #12
    bhi 8f
    lsls r6, r6, #3
    add r6, r12
    ldm r6, {r6, r7}
    muls r2, r6
    adds r2, r7                 // n F (wraps through 2^32 like the C)
    ldrb r7, [r0, #16]
    movs r6, #25
    subs r6, r6, r7
    asrs r2, r6
    adds r2, #1
    asrs r2, r2, #1
3:  stm r1!, {r2}
    adds r0, #1
    cmp r0, lr
    bne 1b
    subs r1, #64                // joint pairs: s[0][sb] + s[1][sb] and the difference
    subs r0, #(D_BITS + 16)
    ldrb r2, [r0, #D_JOIN]
    ldrh r3, [r0, #D_POS]
    ldrh r4, [r0, #D_BLKBITS]
    adds r3, r3, r4
    strh r3, [r0, #D_POS]
    JOIN 0
    JOIN 4
    JOIN 8
    JOIN 12
    JOIN 16
    JOIN 20
    JOIN 24
    add sp, #8
    pop {r4-r7, pc}
5:  adds r4, r4, r6             // refill 16 bits; bytes at or past the frame end read 0
    ldr r7, [sp, #0]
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
    subs r4, r4, r6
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
8:  push {r3, r4}               // above 12 bits: n = 2 q + 2 - 2^b times recip[b - 13], as dequant_wide()
    lsls r2, r2, #1
    adds r2, #2
    movs r7, #1
    lsls r7, r6
    subs r2, r2, r7
    ldrb r7, [r0, #16]
    subs r4, r6, r7             // b - sf
    lsls r6, r6, #2
    ldr r7, [sp, #12]
    ldr r7, [r7, r6]
    lsls r6, r7, #17
    lsrs r6, r6, #17
    muls r6, r2                 // lo
    lsrs r7, r7, #15
    muls r2, r7                 // hi
    asrs r6, r6, #15
    adds r2, r2, r6
    adds r4, #9                 // k - 16
    movs r7, #1
    lsls r7, r4
    adds r2, r2, r7
    adds r4, #1
    asrs r2, r4
    pop {r3, r4}
    b 3b
.size sbc_unpack8_m0, . - sbc_unpack8_m0

// uint32_t sbc_unpack_m0(const uint8_t *bits, int32_t *s, unsigned n, SbcBits *br, const uint32_t *dq)
// n samples: bits[i] bits each (scale factor at bits[i + 16]), dequantised into s[i] as dequant()
// does up to 12 bits. Above 12 bits s[i] keeps the raw sample and bit i of the result is set.
// br: { acc, nb, p, end }, the bit reader of sbc_dec.c; dq: { 2 F, (2 - 2^b) F } per b.
.section .text.sbc_unpack_m0, "ax", %progbits   // mono and 4 subbands only: flash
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
