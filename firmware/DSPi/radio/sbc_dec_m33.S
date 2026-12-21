// sbc_dec_m33.S: SBC unpack and synthesis for Cortex-M33, bit-exact with the C path in sbc_dec.c (checked
// by tools/sbc_test/m33_check.sh under QEMU). Design and measurements: current_architecture.md
// "SBC M33 synthesis kernel (RP2350)" and "SBC M33 unpack kernel (RP2350)".
.syntax unified
.cpu cortex-m33
.thumb

// RAM-resident like RADIO_SBC_RAM (radio_ram.h): from flash the worst decode slice triples ("SBC decoder speed
// and RAM placement"). Budgeted in scripts/check_ram_placement.py RADIO_DATA_EXTRA.
#if DSPI_CODEC_OVL
#define HOT(name) .section .ovl_sbc.name, "ax", %progbits
#else
#define HOT(name) .section .time_critical.name, "ax", %progbits
#endif

// mul16(a, c) = (a c + 2^15) >> 16 is SMMULR by c << 16 for c < 2^15, else SMMLAR by (c - 2^16) << 16 plus a.
#define K(c) (((c) << 16) & 0xFFFFFFFF)
#define K8_1 K(60547)
#define K8_3 K(25080)
#define KR2 K(46341)
#define K16_1 K(64277)
#define KS16_1 K(12785)
#define K16_3 K(54491)
#define KS16_3 K(36410)

// Frame below the saved registers: output, history row bases for the window.
#define F_OUT 0
#define F_RV 4                  // v + 80 x odd: rows of the output pairs
#define F_R6 8                  // v + 480: row 6 (output 0)
#define F_H 12                  // row 7 at the first slot of output 4's five taps
#define F_HW 16                 // its window
#define FRAME 20
#define F_W (FRAME + 36)

// One channel's matrixing (8 samples at r11, which moves on) into slot bases r8 (P), r9 (A), r10 (B)
// plus po, as matrix() with vclamp(): P + 480 row 6, P + 560 row 7, A and B the pair rows (k_phys).
.macro DCT8 po
    ldm r11!, {r0-r7}
    adds r0, r0, r7
    sub r7, r0, r7, lsl #1      // a0, b0
    adds r1, r1, r6
    sub r6, r1, r6, lsl #1      // a1, b1
    adds r2, r2, r5
    sub r5, r2, r5, lsl #1      // a2, b2
    adds r3, r3, r4
    sub r4, r3, r4, lsl #1      // a3, b3
    adds r0, r0, r3
    sub r3, r0, r3, lsl #1      // p0, q0
    adds r1, r1, r2
    sub r2, r1, r2, lsl #1      // p1, q1
    rsb r12, r0, #0
    sub r12, r12, r1            // -y0
    ssat r12, #21, r12
    str r12, [r8, #(560 + \po)]
    subs r0, r0, r1
    ldr lr, =KR2
    smmlar r0, r0, lr, r0       // y2
    ssat r0, #21, r0
    str r0, [r8, #(480 + \po)]
    ldr r1, =K8_1
    smmlar r0, r3, r1, r3       // q0 c8_1
    smmlar r12, r2, r1, r2      // q1 c8_1
    ldr r1, =K8_3
    smmlar r0, r2, r1, r0       // y1
    smmulr r3, r3, r1           // q0 c8_3
    subs r3, r3, r12            // y3
    rsbs r0, r0, #0
    ssat r3, #21, r3
    str r3, [r9, #(160 + \po)]
    ssat r0, #21, r0
    str r0, [r10, #(160 + \po)]
    ldr r1, =K16_3
    smmlar r0, r4, r1, r4       // b3 c16_3
    smmlar r2, r7, r1, r7       // b0 c16_3
    ldr r1, =KS16_3
    adds r0, r0, r7
    smmlar r0, r7, r1, r0       // y4
    smmlar r3, r4, r1, r4       // b3 s16_3
    subs r2, r2, r3             // y7
    ldr r1, =K16_1
    smmlar r3, r5, r1, r5       // b2 c16_1
    smmlar r4, r6, r1, r6       // b1 c16_1
    ldr r1, =KS16_1
    smmlar r3, r6, r1, r3       // y5
    smmulr r12, r5, r1          // b2 s16_1
    subs r4, r4, r12            // y6
    subs r1, r0, r4             // y4 - y6
    ssat r1, #21, r1
    str r1, [r9, #\po]
    subs r5, r3, r2             // y5 - y7
    ssat r5, #21, r5
    str r5, [r10, #\po]
    adds r0, r0, r4             // z4
    adds r2, r2, r3             // z7
    subs r1, r2, r0
    smmlar r1, r1, lr, r1       // (z7 - z4) r2
    ssat r1, #21, r1
    str r1, [r9, #(320 + \po)]
    adds r2, r2, r0
    smmlar r2, r2, lr, r2
    rsbs r2, r2, #0             // -(z7 + z4) r2
    ssat r2, #21, r2
    str r2, [r10, #(320 + \po)]
.endm

// Both channels of one output from 64-bit sums (l0:h0, l1:h1), stored by the out pointer ro: a PCM16 pair
// as pcm16(q31()), or with bit 0 of ro set Q31 into int32_t[2][8] at ro - 1. The PCM16 form takes bits 19
// up of the sum directly: |sum| < 2^39 under the history clamp, so it equals (int32_t)(sum >> 8) >> 11.
.macro FINQ l0, h0, l1, h1
    lsrs \l0, \l0, #8
    orr \l0, \l0, \h0, lsl #24
    ssat \l0, #28, \l0
    lsls \l0, \l0, #4
    lsrs \l1, \l1, #8
    orr \l1, \l1, \h1, lsl #24
    ssat \l1, #28, \l1
    lsls \l1, \l1, #4
.endm
.macro FIN16 l0, h0, l1, h1
    lsrs \l0, \l0, #19
    orr \l0, \l0, \h0, lsl #13
    adds \l0, \l0, #1
    ssat \l0, #16, \l0, asr #1
    lsrs \l1, \l1, #19
    orr \l1, \l1, \h1, lsl #13
    adds \l1, \l1, #1
    ssat \l1, #16, \l1, asr #1
    pkhbt \l0, \l0, \l1, lsl #16
.endm
.macro FIN1 j, ro
    ldr \ro, [sp, #F_OUT]
    tst \ro, #1
    bne 1f
    FIN16 r0, r1, r2, r3
    str r0, [\ro, #(4 * \j)]
    b 2f
1:  FINQ r0, r1, r2, r3
    str r0, [\ro, #(4 * \j - 1)]
    str r2, [\ro, #(4 * \j + 31)]
2:
.endm

// Single output: tap k of n from hist hb + hs k (both channels) and window wb + ws k, sums r0:r1 and
// r2:r3. Loads run one tap ahead in r4-r6 / r7, r12, lr.
.macro LD1 set, k, hb, hs, wb, ws, ho=0, wo=0
.if \set
    ldrd r7, r12, [\hb, #((\ho)+(\hs)*(\k))]
    ldr lr, [\wb, #((\wo)+(\ws)*(\k))]
.else
    ldrd r4, r5, [\hb, #((\ho)+(\hs)*(\k))]
    ldr r6, [\wb, #((\wo)+(\ws)*(\k))]
.endif
.endm
.macro MAC1 set, k
.if \set
.if \k
    smlal r0, r1, r7, lr
    smlal r2, r3, r12, lr
.else
    smull r0, r1, r7, lr
    smull r2, r3, r12, lr
.endif
.else
.if \k
    smlal r0, r1, r4, r6
    smlal r2, r3, r5, r6
.else
    smull r0, r1, r4, r6
    smull r2, r3, r5, r6
.endif
.endif
.endm
.macro OUT1 n, hb, hs, wb, ws, ho=0, wo=0
    LD1 0, 0, \hb, \hs, \wb, \ws, \ho, \wo
    .set .Lk, 0
    .rept \n
    .if .Lk+1 < \n
    LD1 (.Lk+1)&1, (.Lk+1), \hb, \hs, \wb, \ws, \ho, \wo
    .endif
    MAC1 .Lk&1, .Lk
    .set .Lk, .Lk+1
    .endr
.endm

// Outputs ja and jb = 8 - ja share history row r10 + ro: per slot one ldrd of both channels and the two
// window words; sums ja r0:r1 / r2:r3, jb r4:r5 / r6:r7.
.macro TAP2 k, ro, ja, jb
    ldrd r8, r9, [r10, #((\ro)+8*(\k))]
    ldr r12, [r11, #(80*(\ja)+4*(\k))]
    ldr lr, [r11, #(80*(\jb)+4*(\k))]
.if \k
    smlal r0, r1, r8, r12
    smlal r2, r3, r9, r12
    smlal r4, r5, r8, lr
    smlal r6, r7, r9, lr
.else
    smull r0, r1, r8, r12
    smull r2, r3, r9, r12
    smull r4, r5, r8, lr
    smull r6, r7, r9, lr
.endif
.endm
.macro OUT2 ro, ja, jb
    .set .Lk, 0
    .rept 10
    TAP2 .Lk, \ro, \ja, \jb
    .set .Lk, .Lk+1
    .endr
    ldr r8, [sp, #F_OUT]
    tst r8, #1
    bne 1f
    FIN16 r0, r1, r2, r3
    FIN16 r4, r5, r6, r7
    str r0, [r8, #(4 * \ja)]
    str r4, [r8, #(4 * \jb)]
    b 2f
1:  FINQ r0, r1, r2, r3
    FINQ r4, r5, r6, r7
    str r0, [r8, #(4 * \ja - 1)]
    str r2, [r8, #(4 * \ja + 31)]
    str r4, [r8, #(4 * \jb - 1)]
    str r6, [r8, #(4 * \jb + 31)]
2:
.endm

// void sbc_synth8_m33(int32_t *v, const int32_t *s, void *out, unsigned hd, const int32_t *w)
// The interface of sbc_synth8_m0(): matrixing of both channels into history slot hd, then the window from
// w = k_win8 at slot 0, to PCM16 pairs or (out | 1) Q31. History layout: sbc_dec.c k_phys.

HOT(sbc_synth8_m33)
.p2align 4
.global sbc_synth8_m33
.type sbc_synth8_m33, %function
.thumb_func
sbc_synth8_m33:
    push {r4-r11, lr}
    sub sp, #FRAME
    ldr r4, [sp, #F_W]
    and r5, r3, #1              // odd head
    lsls r6, r5, #4
    add r6, r6, r6, lsl #2      // 80 odd
    str r2, [sp, #F_OUT]
    adds r7, r0, r6
    str r7, [sp, #F_RV]
    add r7, r0, #480
    str r7, [sp, #F_R6]
    add r7, r0, #568            // output 4 reads slots 1, 3, .. at an even head, 0, 2, .. at an odd one
    sub r7, r7, r5, lsl #3
    str r7, [sp, #F_H]
    add r7, r4, #324
    sub r7, r7, r5, lsl #2
    str r7, [sp, #F_HW]
    add r8, r0, r3, lsl #3      // P: slot hd of row 0
    adds r9, r8, r6             // A
    add r10, r8, #80
    subs r10, r10, r6           // B
    mov r11, r1
    DCT8 0
    DCT8 4
#if DSPI_SBC_PROF
    ldr r0, =0xE0001004         // SBC_PROF_LAP(SBC_PROF_MATRIX): DWT_CYCCNT, sbc_prof.mark and .cur[4]
    ldr r0, [r0]
    ldr r1, =sbc_prof
    ldr r2, [r1, #0]
    ldr r3, [r1, #20]
    subs r2, r0, r2
    add r3, r3, r2
    str r3, [r1, #20]
    str r0, [r1, #0]
#endif
    b 9f
.ltorg
.p2align 2
9:  ldr r11, [sp, #F_W]
    ldr r8, [sp, #F_R6]
    OUT1 10, r8, 8, r11, 4
    FIN1 0, r8
    ldr r8, [sp, #F_H]
    ldr r9, [sp, #F_HW]
    OUT1 5, r8, 16, r9, 8
    FIN1 4, r8
    ldr r10, [sp, #F_RV]
    OUT2 0, 1, 7
    OUT2 160, 2, 6
    OUT2 320, 3, 5
    add sp, #FRAME
    pop {r4-r11, pc}
.size sbc_synth8_m33, . - sbc_synth8_m33

// void sbc_unpack8_m33(SbcDec *d, int32_t *s, const SbcTab *tab, const uint32_t *recip)
// The work of sbc_unpack8_m0() from the per-frame table of sbc_dec.c prep8(). SbcDec offsets: sbc_dec.c.
#define D_LEN 10
#define D_JOIN 12
#define D_BITS 14
#define D_P 48
#define D_POS 52
#define D_BLKBITS 54
#define T_WIDE 256
#define U_D 0                   // frame: d, recip, then the zero-padded tail copy
#define U_RC 4
#define U_BUF 8
#define UFRAME 48

// One sample into v from the table entry at r0 (moves on): a word load at its bit (block start r3, frame
// base r2), then (q m + a) >> s. b = 0 shifts by 32 and gives 0 without a branch.
.macro SMP v
    ldm r0!, {r4-r7}
    add r8, r3, r4, lsr #16
    add r9, r2, r8, lsr #3
    ldr \v, [r9]
    and r8, r8, #7
    rev \v, \v
    lsl \v, \v, r8
    lsr \v, \v, r4
    mla \v, \v, r5, r6
    asr \v, \v, r7
.endm
// Both channels of subband sb, joint resolved by the mask in lr (subband 7 is never joint).
.macro PAIR sb
    SMP r10
    SMP r11
.if \sb < 7
    tst lr, #(1 << \sb)
    itt ne
    addne r10, r10, r11
    subne r11, r10, r11, lsl #1
.endif
    str r10, [r1, #(4 * \sb)]
    str r11, [r1, #(32 + 4 * \sb)]
.endm

HOT(sbc_unpack8_m33)
.p2align 4
.global sbc_unpack8_m33
.type sbc_unpack8_m33, %function
.thumb_func
sbc_unpack8_m33:
    push {r4-r11, lr}
    sub sp, #UFRAME
    strd r0, r3, [sp, #U_D]
    ldr r4, [r0, #D_P]
    ldrh r5, [r0, #D_LEN]
    ldrh r3, [r0, #D_POS]
    ldrh r6, [r0, #D_BLKBITS]
    ldrb lr, [r0, #D_JOIN]
    ldr r7, [r2, #T_WIDE]
    add r6, r6, r3
    strh r6, [r0, #D_POS]
    cmp r7, #0
    it ne
    movne lr, #0                // wide samples: joint after their dequantisation, at 6
    mov r0, r2
    add r6, r6, #32             // a sample's word load reads 3 B past its first byte: near the frame
    cmp r5, r6, lsr #3          // end, read a copy with zeros past the end instead, as bits_fill() does
    bcc 5f
    mov r2, r4
1:  PAIR 0
    PAIR 1
    PAIR 2
    PAIR 3
    PAIR 4
    PAIR 5
    PAIR 6
    PAIR 7
    ldr r4, [r0]                // wide mask (r0 = tab + 256)
    cbnz r4, 6f
    add sp, #UFRAME
    pop {r4-r11, pc}

5:  lsrs r6, r3, #3             // tail copy: bytes from the block's first byte to the frame end
    add r4, r4, r6
    add r8, sp, #U_BUF
    sub r2, r8, r6
    movs r10, #0
    movs r11, #0
    strd r10, r11, [r8, #0]
    strd r10, r11, [r8, #8]
    strd r10, r11, [r8, #16]
    strd r10, r11, [r8, #24]
    strd r10, r11, [r8, #32]
    subs r5, r5, r6             // at most 36 by the test above
    ble 1b
7:  ldrb r9, [r4], #1
    strb r9, [r8], #1
    subs r5, r5, #1
    bne 7b
    b 1b

6:  ldrd r12, r11, [sp, #U_D]   // above 12 bits, as dequant_wide(): d, recip
    add r12, r12, #D_BITS
    movs r10, #0                // sample ch * 8 + sb, at s + 4 x that
8:  lsrs r4, r4, #1
    bcc 9f
    ldrb r5, [r12, r10]         // b
    add r6, r10, #16
    ldrb r6, [r12, r6]          // sf
    ldr r7, [r1, r10, lsl #2]   // q
    lsls r7, r7, #1
    adds r7, r7, #2
    movs r8, #1
    lsls r8, r8, r5
    subs r7, r7, r8             // n = 2 q + 2 - 2^b
    add r8, r11, r5, lsl #2
    ldr r8, [r8, #-52]          // recip[b - 13]
    subs r5, r5, r6
    adds r5, r5, #9             // k - 16
    lsrs r9, r8, #15
    mul r9, r7, r9              // hi
    ubfx r8, r8, #0, #15
    mul r8, r7, r8              // lo
    add r9, r9, r8, asr #15
    movs r8, #1
    lsls r8, r8, r5
    add r9, r9, r8
    adds r5, r5, #1
    asrs r9, r9, r5
    str r9, [r1, r10, lsl #2]
9:  add r10, r10, #1
    cmp r4, #0
    bne 8b
    ldrb r4, [r12, #(D_JOIN - D_BITS)]
10: lsrs r4, r4, #1
    bcc 11f
    ldr r5, [r1]
    ldr r6, [r1, #32]
    adds r7, r5, r6
    subs r5, r5, r6
    str r7, [r1]
    str r5, [r1, #32]
11: add r1, r1, #4
    cmp r4, #0
    bne 10b
    add sp, #UFRAME
    pop {r4-r11, pc}
.size sbc_unpack8_m33, . - sbc_unpack8_m33
