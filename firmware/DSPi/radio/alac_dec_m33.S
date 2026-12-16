// alac_dec_m33.S: the ALAC order-4 predictor for Cortex-M33, bit-exact with pred4() in alac_dec.c (checked
// by tools/alac_test/m33_check.sh under QEMU). Design and measurements: current_architecture.md "ALAC decoder".
.syntax unified
.cpu cortex-m33
.thumb

// RAM-resident (AirPlay RP2350 builds only): budgeted in scripts/check_ram_placement.py AIRPLAY_DATA_EXTRA.
.section .time_critical.alac_pred4_m33, "ax", %progbits

// Registers in the loop. dd = top - h (the C's dd) replaces each history word after the load, so the
// dot product is minus the C's sum. r1 low byte is 32 - cb, r2 low byte den: shifts read only bits 7:0.
p       .req r0             // &o[j]
cnt     .req r1             // -(samples left + 1) << 8 | (32 - cb): carries out when the run is done
dh      .req r2             // half << 8 | den, exact for the frame's 4-bit den (not past 24)
acc     .req r3
top     .req r4
e4      .req r5
e3      .req r6
e2      .req r7
e1      .req r8
k0      .req r9
k1      .req r10
k2      .req r11
del     .req r12
k3      .req lr

// Error positive: c -= sign(dd), del -= m (|dd| >> den), the sample is done once del <= 0.
.macro POS c, d, m
    cmp \d, #0
    it gt
    subgt \c, \c, #1
    itt lt
    addlt \c, \c, #1
    rsblt \d, \d, #0        // INT_MIN stays INT_MIN, as the C's 0u - dd
    sxth \c, \c
    asr \d, \d, dh
.if \m == 3
    add \d, \d, \d, lsl #1
.endif
.if \m == 2
    sub del, del, \d, lsl #1
.else
    sub del, del, \d
.endif
    cmp del, #0             // not the sub's flags: le after a sub would compare without the wrap
    ble 1b
.endm

// Error negative: c += sign(dd), del -= m (-|dd| >> den), done once del >= 0 (N of the wrapped result).
.macro NEG c, d, m
    cmp \d, #0
    it lt
    sublt \c, \c, #1
    itt gt
    addgt \c, \c, #1
    rsbgt \d, \d, #0
    sxth \c, \c
    asr \d, \d, dh
.if \m == 3
    add \d, \d, \d, lsl #1
.endif
.if \m == 2
    subs del, del, \d, lsl #1
.else
    subs del, del, \d
.endif
    bpl 1b
.endm

// void alac_pred4_m33(int32_t *o, AlacChan *cp, unsigned cb, uint32_t j, uint32_t j1): pred4(), j > 4.
.global alac_pred4_m33
.type alac_pred4_m33, %function
.balign 4
alac_pred4_m33:
    push {r1, r4-r11, lr}
    ldrb r4, [r1, #1]                   // den
    ldrsh k0, [r1, #4]
    ldrsh k1, [r1, #6]
    ldrsh k2, [r1, #8]
    ldrsh k3, [r1, #10]
    ldr del, [sp, #40]                  // j1
    rsb r5, r2, #32
    movs r6, #1
    lsls r6, r6, r4
    lsrs r6, r6, #1                     // half, 0 when den is 0
    orr dh, r4, r6, lsl #8
    sub del, del, r3
    mvns del, del
    orr cnt, r5, del, lsl #8
    add p, p, r3, lsl #2
1:
    adds cnt, cnt, #256
    bcs 9f
    ldmdb p, {r4-r8}                    // o[j - 5] (top) to o[j - 1]
    ldr del, [p]
    sub e1, top, e1
    sub e2, top, e2
    sub e3, top, e3
    sub e4, top, e4
    mul acc, k0, e1
    mla acc, k1, e2, acc
    mla acc, k2, e3, acc
    mla acc, k3, e4, acc
    rsb acc, acc, dh, lsr #8            // sum + half
    asr acc, acc, dh
    add acc, acc, del
    add acc, acc, top
    lsl acc, acc, cnt
    asr acc, acc, cnt
    str acc, [p], #4
    cmp del, #0
    bgt 2f
    beq 1b
    NEG k3, e4, 1
    NEG k2, e3, 2
    NEG k1, e2, 3
    cmp e1, #0
    it lt
    sublt k0, k0, #1
    it gt
    addgt k0, k0, #1
    sxth k0, k0
    b 1b
2:
    POS k3, e4, 1
    POS k2, e3, 2
    POS k1, e2, 3
    cmp e1, #0
    it gt
    subgt k0, k0, #1
    it lt
    addlt k0, k0, #1
    sxth k0, k0
    b 1b
9:
    pop {r1}
    strh k0, [r1, #4]
    strh k1, [r1, #6]
    strh k2, [r1, #8]
    strh k3, [r1, #10]
    pop {r4-r11, pc}
.size alac_pred4_m33, . - alac_pred4_m33
