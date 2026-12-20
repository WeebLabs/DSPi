// aptx_micro.S (DSPI_APTX_BENCH): Cortex-M33 timing probes for DIAG.APTX_MICRO. Each test repeats its body 32
// times in a loop of 64 from RAM; aptx_bench.c times it and the host subtracts test 0. Table and results:
// current_architecture.md "Cortex-M33 instruction timing (RP2350)".
.syntax unified
.cpu cortex-m33
.thumb

// void aptx_micro_N(uint32_t *buf): r4 = buf (loads), r5 = buf + 64 (stores), lr the loop count.
.macro MICRO n
.balign 16
.global aptx_micro_\n
.type aptx_micro_\n, %function
.thumb_func
aptx_micro_\n:
    push  {r4-r11, lr}
    mov   r4, r0
    add   r5, r0, #64
    movs  r0, #3
    movs  r1, #127
    movs  r2, #5
    movs  r3, #7
    movs  r6, #9
    movs  r7, #11
    mov   r8, #13
    mov   r9, #15
    mov   r10, #17
    mov   r11, #19
    mov   r12, #21
    mov   lr, #64
    cmp   r0, r1
    b     .Lloop\n
.balign 16
.Lloop\n:
    .rept 32
    BODY\n
    .endr
    subs  lr, lr, #1
    bne   .Lloop\n
    pop   {r4-r11, pc}
.size aptx_micro_\n, . - aptx_micro_\n
.endm

.macro BODY0
.endm
.macro BODY1
    adds  r0, r0, r1
.endm
.macro BODY2
    adds  r0, r0, r1
    adds  r2, r2, r3
.endm
.macro BODY3
    add.w r0, r0, r1
    add.w r2, r2, r3
.endm
.macro BODY4
    movs  r0, #1
    adds  r2, r2, r3
.endm
.macro BODY5
    lsls  r0, r1, #2
    adds  r2, r2, r3
.endm
.macro BODY6
    asrs  r0, r6, #9
    adcs  r2, r1
.endm
.macro BODY7
    asrs.w r0, r6, #9
    adc.w r2, r2, #127
.endm
.macro BODY8
    cmp   r0, r1
    it    gt
    movgt r2, r3
.endm
.macro BODY9
    cmp   r0, r1
    it    gt
    movgt.w r2, r3
.endm
.macro BODY10
    cmp   r9, r10
    itee  gt
    movgt r9, r10
    cmnle r9, r10
    rsble r9, r10, #0
.endm
.macro BODY11
    adds  r2, r2, r3
    it    gt
    addgt r0, r0, r1
.endm
.macro BODY12
    add.w r2, r2, r3
    it    gt
    addgt.w r0, r0, r1
.endm
.macro BODY13
    ldr   r0, [r4]
.endm
.macro BODY14
    ldr   r0, [r4]
    add.w r2, r2, r3
.endm
.macro BODY15
    ldr   r0, [r4]
    adds  r2, r2, r3
.endm
.macro BODY16
    ldrd  r0, r1, [r4]
.endm
.macro BODY17
    ldrd  r0, r1, [r4]
    add.w r2, r2, r3
.endm
.macro BODY18
    ldr   r0, [r4]
    adds  r0, r0, r1
.endm
.macro BODY19
    str   r0, [r5]
.endm
.macro BODY20
    str   r0, [r5]
    add.w r2, r2, r3
.endm
.macro BODY21
    strd  r0, r1, [r5]
.endm
.macro BODY22
    strd  r0, r1, [r5]
    add.w r2, r2, r3
.endm
.macro BODY23
    str   r0, [r5]
    str   r1, [r5, #4]
    add.w r2, r2, r3
.endm
.macro BODY24
    b.w   1f
1:  add.w r2, r2, r3
.endm
.macro BODY25
    b.w   1f
    nop.n
1:  add.w r2, r2, r3
    nop.n
.endm
.macro BODY26
    add.w r2, r2, r3
    nop.n
    nop.n
.endm
.macro BODY27
    smlal r0, r1, r2, r3
.endm
.macro BODY28
    lsls  r0, r1, #1
    lsrs  r2, r3, #1
.endm
.macro BODY29
    eors.w r12, r3, r6, asr #32
    adc.w r12, r10, r12
.endm
.macro BODY30
    movs  r0, #1
    movs  r2, #2
.endm
.macro BODY31
    adds  r0, #1
    adds  r2, #1
.endm
.macro BODY32
    adds  r0, r0, r1
    adds  r0, r0, r2
.endm
.macro BODY33
    ldr   r0, [r4]
    ldr   r1, [r4, #4]
.endm
.macro BODY34
    ldr   r0, [r4]
    str   r1, [r5]
.endm
.macro BODY35
    str   r0, [r5]
    ldr   r1, [r4]
.endm
.macro BODY36
    ldrd  r0, r1, [r4]
    strd  r2, r3, [r5]
.endm
.macro BODY37
    strd  r0, r1, [r5]
    ldrd  r2, r3, [r4]
.endm
.macro BODY38
    ldr   r8, [r4]
.endm
.macro BODY39
    ldr.w r0, [r4]
.endm
// The kernel's tap (aptx_dec_m33.S TAP) with the sum in r0:r1.
.macro BODY40
    eors  r12, r3, r6, asr #32
    adc   r12, r10, r12
    asrs  r2, r12, #9
    adc   r12, r12, #127
    sub   r10, r10, r12, asr #8
    smlal r0, r1, r9, r10
.endm
// The same tap with 16-bit rounding: x in r2, 127 in r1.
.macro BODY41
    eors  r2, r3, r6, asr #32
    adc   r2, r10, r2
    asrs  r0, r2, #9
    adcs  r2, r1
    sub   r10, r10, r2, asr #8
    smlal r8, r11, r9, r10
.endm
// The kernel's tap pair: two loads, two taps, one STRD.
.macro BODY42
    ldrd  r6, r7, [r4]
    ldrd  r10, r11, [r5]
    eors  r12, r3, r6, asr #32
    adc   r12, r10, r12
    asrs  r2, r12, #9
    adc   r12, r12, #127
    sub   r10, r10, r12, asr #8
    smlal r0, r1, r9, r10
    eors  r12, r3, r7, asr #32
    adc   r12, r11, r12
    asrs  r2, r12, #9
    adc   r12, r12, #127
    sub   r11, r11, r12, asr #8
    smlal r0, r1, r6, r11
    strd  r10, r11, [r5]
.endm
// The pair with each weight stored as soon as it is ready.
.macro BODY43
    ldrd  r6, r7, [r4]
    ldrd  r10, r11, [r5]
    eors  r12, r3, r6, asr #32
    adc   r12, r10, r12
    asrs  r2, r12, #9
    adc   r12, r12, #127
    sub   r10, r10, r12, asr #8
    smlal r0, r1, r9, r10
    str   r10, [r5]
    eors  r12, r3, r7, asr #32
    adc   r12, r11, r12
    asrs  r2, r12, #9
    adc   r12, r12, #127
    sub   r11, r11, r12, asr #8
    smlal r0, r1, r6, r11
    str   r11, [r5, #4]
.endm
// The pair with the STRD between the two taps' tails (weight 0 stored early with STR, then weight 1).
.macro BODY44
    ldrd  r6, r7, [r4]
    ldrd  r10, r11, [r5]
    eors  r12, r3, r6, asr #32
    adc   r12, r10, r12
    asrs  r2, r12, #9
    adc   r12, r12, #127
    sub   r10, r10, r12, asr #8
    eors  r12, r3, r7, asr #32
    smlal r0, r1, r9, r10
    adc   r12, r11, r12
    asrs  r2, r12, #9
    adc   r12, r12, #127
    sub   r11, r11, r12, asr #8
    strd  r10, r11, [r5]
    smlal r0, r1, r6, r11
.endm
// Two independent 16-bit pairs of mixed kinds, and a 16-bit then 32-bit pair.
.macro BODY45
    adds  r0, r0, r1
    lsls  r2, r3, #1
.endm
.macro BODY46
    adds  r0, r0, r1
    add.w r2, r2, r3
.endm
.macro BODY47
    nop.n
.endm
.macro BODY48
    ldr   r0, [r4]
    ldr   r1, [r4, #4]
    add.w r2, r2, r3
.endm
.macro BODY49
    ldrd  r0, r1, [r4]
    ldrd  r2, r3, [r4, #8]
.endm

.macro BODY50
    add.w r0, r1, r2, lsl #2
.endm
.macro BODY51
    adds.w r0, r1, r2, lsl #2
.endm
.macro BODY52
    eors.w r0, r1, r2, lsl #2
.endm
.macro BODY53
    eors.w r12, r3, r6, asr #32
.endm
.macro BODY54
    eor.w r12, r3, r6, asr #31
.endm
.macro BODY55
    eors.w r12, r3, r6, asr #31
.endm
.macro BODY56
    eors.w r12, r3, r6
.endm
.macro BODY57
    adds r2, r2, r3
    sub.w r0, r0, r2, asr #8
.endm
.macro BODY58
    adds r2, r2, r3
    sub.w r0, r0, r2
.endm
.macro BODY59
    adds r2, r2, r3
    sub.w r0, r2, r0, asr #8
.endm
.macro BODY60
    adc.w r12, r12, #127
    sub.w r10, r10, r12, asr #8
.endm
.macro BODY61
    adc.w r12, r12, #127
    sub.w r10, r10, r12
.endm
.macro BODY62
    adc.w r12, r12, #127
    add.w r0, r0, r1
    sub.w r10, r10, r12, asr #8
.endm
.macro BODY63
    sub.w r10, r10, r11
    smlal r0, r1, r9, r10
.endm
.macro BODY64
    ssat r0, #24, r2
.endm
.macro BODY65
    usat r0, #15, r2
.endm
.macro BODY66
    sbfx r0, r2, #3, #5
.endm
.macro BODY67
    pkhbt r0, r2, r3, lsl #16
.endm
.macro BODY68
    ssub16 r0, r2, r3
    sel r6, r2, r3
.endm
.macro BODY69
    smulbb r0, r2, r3
.endm
.macro BODY70
    mul r0, r2, r3
.endm
.macro BODY71
    smull r0, r1, r2, r3
    adds r6, r6, r0
.endm
.macro BODY72
    smlal r0, r1, r2, r3
    adds r6, r6, r0
.endm
.macro BODY73
    ldr r6, [r4]
    eor.w r12, r3, r6, asr #31
.endm
.macro BODY74
    ldrd r6, r7, [r4]
    eor.w r12, r3, r6, asr #31
.endm
.macro BODY75
    adds r6, r1, r6
    asr.w r6, r6, #31
    it ne
    orrne r6, r6, #1
.endm
.macro BODY76
    adds r7, r1, r6
    asr.w r0, r7, #31
    add r5, r6
    it ne
    orrne r0, r0, #1
.endm
.macro BODY77
    adds r7, r1, r6
    asr.w r0, r7, #31
    rsb r2, r7, #0
    sub.w r0, r0, r2, asr #31
.endm
.macro BODY78
    lsls r6, r1, #10
    sbcs r6, r6, #0x80000000
    lsr r1, r1, #22
    adc r1, r1, r2, lsl #10
    ssat r1, #24, r1
.endm
.macro BODY79
    asrs r2, r12, #9
    adc r12, r12, #127
.endm
.macro BODY80
    ldr r6, [r4]
    add.w r0, r0, r1
    eor.w r12, r3, r6, asr #31
.endm
.macro BODY81
    ldrd r6, r7, [r4]
    add.w r0, r0, r1
    eor.w r12, r3, r6, asr #31
.endm
.macro BODY82
    ldrd r6, r7, [r4]
    adds r0, r0, r6
.endm
.macro BODY83
    ldrd r6, r7, [r4]
    adds r0, r0, r7
.endm
.macro BODY84
    ldrd r6, r7, [r4]
    add.w r0, r0, r1
    adds r0, r0, r6
.endm
.macro BODY85
    smull r0, r1, r2, r3
    smlal r0, r1, r6, r7
.endm
.macro BODY86
    mul r0, r2, r3
    add.w r6, r6, r0
.endm
.macro BODY87
    ssat r0, #24, r2
    add.w r6, r6, r0
.endm
.macro BODY88
    lsl.w r0, r2, #3
    add.w r6, r6, r0, lsl #2
.endm
.macro BODY89
    add.w r6, r6, r1, lsl #2
    add.w r0, r0, r6
.endm
.macro BODY90
    cbz r0, 1f
1: add.w r2, r2, r3
.endm
.macro BODY91
    cmp r0, r1
    bne.w 1f
1: add.w r2, r2, r3
.endm
.macro BODY92
    cmp r0, r0
    bne.w 1f
    add.w r2, r2, r3
1: nop.n
.endm
.macro BODY93
    movw r0, #1234
    movt r0, #5678
.endm
.macro BODY94
    str r0, [r5]
    adds r6, r6, r0
.endm
.macro BODY95
    strd r0, r1, [r5]
    str r2, [r5, #8]
.endm
.macro BODY96
    ldr r0, [r4]
    ldr r1, [r4, #4]
    adds r6, r6, r0
.endm
.macro BODY97
    ldrd r0, r1, [r4]
    add.w r2, r2, r3
    adds r6, r6, r0
.endm
.macro BODY98
    ubfx r6, r4, #3, #5
    ldr r0, [r4, r6, lsl #2]
.endm
.macro BODY99
    sub.w r10, r10, r12, asr #8
    smlal r0, r1, r9, r10
.endm
.macro BODY100
    ldrd r6, r7, [r4]
    add.w r0, r0, r1
    adds r2, r2, r7
.endm
.macro BODY101
    smull r0, r1, r2, r3
    adds r6, r6, r1
.endm
.macro BODY102
    smull r0, r1, r2, r3
    add.w r8, r8, r9
    adds r6, r6, r0
.endm
.macro BODY103
    smulbb r0, r2, r3
    add.w r8, r8, r9
    adds r6, r6, r0
.endm
.macro BODY104
    adc.w r0, r0, r1, lsl #10
    add.w r8, r8, r9
    ssat r0, #24, r0
.endm
.macro BODY105
    adc.w r0, r0, r1, lsl #10
    ssat r0, #24, r0
.endm
.macro BODY106
    lsls r6, r1, #10
    sbcs r6, r6, #0x80000000
.endm
.macro BODY107
    strd r0, r1, [r5]
    ldr r2, [r4]
.endm
.macro BODY108
    ldrb r0, [r4]
    ldrb r1, [r4, #1]
    orr.w r2, r1, r0, lsl #8
.endm
.macro BODY109
    lsls r6, r1, #10
    sbcs r6, r6, #0x80000000
    lsr r1, r1, #22
    adc r1, r1, r2, lsl #10
    lsls r6, r0, #10
    sbcs r6, r6, #0x80000000
    lsr r0, r0, #22
    adc r0, r0, r3, lsl #10
    ssat r1, #24, r1
    ssat r0, #24, r0
.endm
.macro BODY110
    ldr r6, [r4]
    ldrd r0, r1, [r4]
.endm
.macro BODY111
    mul r0, r2, r3
    add.w r8, r8, r9
    adds r6, r6, r0
.endm
.macro BODY112
    and r2, r11, r6, asr #31
    asrs r12, r10, #9
    adc r12, r10, r3
    sub.w r10, r10, r12, asr #8
    add r10, r10, r2
    smlal r0, r1, r9, r10
.endm
.macro BODY113
    ldrd r6, r7, [r4]
    ldrd r8, r10, [r5]
    and r2, r11, r6, asr #31
    asrs r12, r8, #9
    adc r12, r8, r3
    sub.w r8, r8, r12, asr #8
    add r8, r8, r2
    smlal r0, r1, r9, r8
    and r2, r11, r7, asr #31
    asrs r12, r10, #9
    adc r12, r10, r3
    sub.w r10, r10, r12, asr #8
    add r10, r10, r2
    smlal r0, r1, r6, r10
    strd r8, r10, [r5]
.endm
.macro BODY114
    ldrd r6, r7, [r4]
    ldrd r8, r10, [r5]
    and r2, r11, r6, asr #31
    asrs r12, r8, #9
    adc r12, r8, r3
    sub.w r8, r8, r12, asr #8
    add r8, r8, r2
    smlal r0, r1, r9, r8
    and r2, r11, r7, asr #31
    asrs r12, r10, #9
    adc r12, r10, r3
    sub.w r10, r10, r12, asr #8
    add r10, r10, r2
    smlal r0, r1, r6, r10
    str r8, [r5]
    str r10, [r5, #4]
.endm
.macro BODY115
    ldr r6, [r4]
    ldr r7, [r4, #4]
    ldr r8, [r5]
    ldr r10, [r5, #4]
    and r2, r11, r6, asr #31
    asrs r12, r8, #9
    adc r12, r8, r3
    sub.w r8, r8, r12, asr #8
    add r8, r8, r2
    smlal r0, r1, r9, r8
    and r2, r11, r7, asr #31
    asrs r12, r10, #9
    adc r12, r10, r3
    sub.w r10, r10, r12, asr #8
    add r10, r10, r2
    smlal r0, r1, r6, r10
    strd r8, r10, [r5]
.endm
.macro BODY116
    ldrd r6, r7, [r4]
    add.w r0, r0, r1
    add.w r2, r2, r3
    adds r2, r2, r7
.endm
.macro BODY117
    smlal r0, r1, r2, r3
    add.w r8, r8, r9
    adds r6, r6, r1
.endm
.macro BODY118
    lsls r6, r1, #10
    sbcs r0, r0, #0x80000000
.endm
.macro BODY119
    lsls r6, r1, #10
    sbcs r7, r6, #0x80000000
.endm
.macro BODY120
    lsls r6, r1, #10
    adds r7, r6, r0
.endm
.macro BODY121
    asrs r12, r10, #9
    adc r12, r10, r3
.endm
.macro BODY122
    asrs r2, r10, #9
    adc r12, r10, r3
.endm
.macro BODY123
    asrs r12, r10, #9
    add.w r12, r10, r3
.endm
.macro BODY124
    lsls r6, r1, #10
    add.w r2, r2, r3
    sbcs r6, r6, #0x80000000
.endm
.macro BODY125
    lsl.w r6, r1, #10
    adds r6, r6, r0
.endm
.macro BODY126
    adds r6, r1, r0
    adcs r6, r6, r0
.endm
.macro BODY127
    sbcs r6, r6, #0x80000000
.endm
.macro BODY128
    subs r6, r6, #0x80000000
.endm
.macro BODY129
    sbc r6, r6, #0x80000000
.endm
.macro BODY130
    sbcs r6, r6, r7
.endm
.macro BODY131
    lsls r6, r1, #10
    sbcs r6, r6, r7
.endm
.macro BODY132
    adcs r6, r6, #0x10000
.endm
.macro BODY133
    cmp r6, #0x80000000
.endm
.macro BODY134
    sbcs r6, r6, #255
.endm
.macro BODY135
    sbcs r6, r6, r7, lsl #31
.endm
.macro BODY136
    mov r6, #0x300000
.endm
.macro BODY137
    and r6, r6, #0x00ff00ff
.endm
.macro BODY138
    rsb r6, r9, #0x3c0000
.endm
.macro BODY139
    add r6, r6, #0x10000
.endm
.macro BODY140
    lsls r6, r1, #10
    sbcs r6, r6, r7, lsl #31
    adc r0, r0, r2, lsl #10
.endm

.section .time_critical.aptx_micro, "ax", %progbits
MICRO 0
MICRO 1
MICRO 2
MICRO 3
MICRO 4
MICRO 5
MICRO 6
MICRO 7
MICRO 8
MICRO 9
MICRO 10
MICRO 11
MICRO 12
MICRO 13
MICRO 14
MICRO 15
MICRO 16
MICRO 17
MICRO 18
MICRO 19
MICRO 20
MICRO 21
MICRO 22
MICRO 23
MICRO 24
MICRO 25
MICRO 26
MICRO 27
MICRO 28
MICRO 29
MICRO 30
MICRO 31
MICRO 32
MICRO 33
MICRO 34
MICRO 35
MICRO 36
MICRO 37
MICRO 38
MICRO 39
MICRO 40
MICRO 41
MICRO 42
MICRO 43
MICRO 44
MICRO 45
MICRO 46
MICRO 47
MICRO 48
MICRO 49
MICRO 50
MICRO 51
MICRO 52
MICRO 53
MICRO 54
MICRO 55
MICRO 56
MICRO 57
MICRO 58
MICRO 59
MICRO 60
MICRO 61
MICRO 62
MICRO 63
MICRO 64
MICRO 65
MICRO 66
MICRO 67
MICRO 68
MICRO 69
MICRO 70
MICRO 71
MICRO 72
MICRO 73
MICRO 74
MICRO 75
MICRO 76
MICRO 77
MICRO 78
MICRO 79
MICRO 80
MICRO 81
MICRO 82
MICRO 83
MICRO 84
MICRO 85
MICRO 86
MICRO 87
MICRO 88
MICRO 89
MICRO 90
MICRO 91
MICRO 92
MICRO 93
MICRO 94
MICRO 95
MICRO 96
MICRO 97
MICRO 98
MICRO 99
MICRO 100
MICRO 101
MICRO 102
MICRO 103
MICRO 104
MICRO 105
MICRO 106
MICRO 107
MICRO 108
MICRO 109
MICRO 110
MICRO 111
MICRO 112
MICRO 113
MICRO 114
MICRO 115
MICRO 116
MICRO 117
MICRO 118
MICRO 119
MICRO 120
MICRO 121
MICRO 122
MICRO 123
MICRO 124
MICRO 125
MICRO 126
MICRO 127
MICRO 128
MICRO 129
MICRO 130
MICRO 131
MICRO 132
MICRO 133
MICRO 134
MICRO 135
MICRO 136
MICRO 137
MICRO 138
MICRO 139
MICRO 140

// Executed instructions per body, and the function table, for aptx_bench.c.
.section .rodata.aptx_micro, "a", %progbits
.balign 4
.global aptx_micro_insns
aptx_micro_insns:
    .byte 0, 1, 2, 2, 2, 2, 2, 2, 3, 3, 5, 3, 3, 1, 2, 2, 1, 2, 2, 1, 2, 1, 2, 3, 2, 3, 3, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 6, 6, 15, 16, 15, 2, 2, 1, 3, 2, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 3, 2, 1, 1, 1, 1, 2, 1, 1, 2, 2, 2, 2, 4, 5, 4, 5, 2, 3, 3, 2, 2, 3, 2, 2, 2, 2, 2, 2, 3, 4, 2, 2, 2, 3, 3, 2, 2, 3, 2, 3, 3, 3, 2, 2, 2, 3, 10, 2, 3, 6, 15, 16, 17, 4, 3, 2, 2, 2, 2, 2, 2, 3, 2, 2, 1, 1, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 3
.balign 4
.global aptx_micro_fn
aptx_micro_fn:
    .irp n, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45,46,47,48,49,50,51,52,53,54,55,56,57,58,59,60,61,62,63,64,65,66,67,68,69,70,71,72,73,74,75,76,77,78,79,80,81,82,83,84,85,86,87,88,89,90,91,92,93,94,95,96,97,98,99,100,101,102,103,104,105,106,107,108,109,110,111,112,113,114,115,116,117,118,119,120,121,122,123,124,125,126,127,128,129,130,131,132,133,134,135,136,137,138,139,140
    .word aptx_micro_\n
    .endr
.global aptx_micro_count
aptx_micro_count:
    .word 141
