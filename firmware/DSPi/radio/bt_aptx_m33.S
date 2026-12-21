// bt_aptx_m33.S: an aptX HD or aptX stream's per-delivery pull and per-record step for Cortex-M33, run from a copy
// beside the kernel in the arena tail. Position independent: no literal pools, no calls but the kernel through
// d->kern. Each is bit-exact with the C it stands in for (tools/aptx_test/m33_play_check.sh).
.syntax unified
.cpu cortex-m33
.fpu fpv5-sp-d16
.thumb

// Layout of BtPlay, BtAptx and AptxDec, asserted in bt_play.c.
#define P_STATE 0
#define P_CUT 2
#define P_SPF 8
#define P_RING 28
#define P_CAP 32
#define P_HEAD 34
#define P_USED 38
#define P_FRAMES 40
#define P_CUR_BUSY 42
#define P_SRD 44
#define P_SWR 46
#define P_SKIP 52
#define P_FADE_IN 56
#define P_PLAYED 92
#define P_FILL_MIN 124
#define P_SMASK 140
#define P_APT 148
#define A_DEC 0
#define A_STG 4
#define A_SLOW 48
#define A_PULL_SLOW 52
#define A_DL 56
#define A_DR 60
#define A_G 64
#define A_FLAGS 68              // fresh, hunt, kept, then hn in the top byte
#define A_MUTE_RAMP 72          // mute, ramp
#define D_BS 3165
#define D_KERN 3296
#define RUN 2                   // BT_PLAY_RUN
#define HOLD 64                 // BT_PLAY_APTX_HOLD, also BT_PLAY_FADE
#define REC 37                  // BT_PLAY_APTX_REC
#define BLOCKS 6                // BT_PLAY_APTX_BLOCKS
#define SPF 24                  // BT_PLAY_APTX_SPF

.section .rodata.bt_aptx_m33, "a", %progbits
.balign 4
.global bt_aptx_m33
bt_aptx_m33:

// int32_t pull(BtPlay *p, uint32_t n, int32_t pk, uint32_t t0): bt_play_take32() then bt_play_copy32_f32() to
// a->dl, a->dr at a->g[0], a->g[1], returning the peak. Anything else goes to a->pull_slow with the same arguments.
.global bt_aptx_m33_pull
bt_aptx_m33_pull:
    push    {r4-r7, lr}
    ldrb    r4, [r0, #P_STATE]
    cmp     r4, #RUN
    bne     .Lp_no
    ldrb    r4, [r0, #P_CUT]
    ldrb    r5, [r0, #P_CUR_BUSY]
    orrs    r4, r5
    bne     .Lp_no
    ldrh    r4, [r0, #P_SRD]
    ldrh    r5, [r0, #P_SWR]
    subs    r5, r5, r4
    uxth    r5, r5                  // stage count
    add     r12, r1, #HOLD
    cmp     r5, r12
    blo     .Lp_no
    ldrh    r6, [r0, #P_FRAMES]
    ldrh    r7, [r0, #P_SPF]
    mla     r6, r6, r7, r5          // fill: frames x spf + stage
    ldr     r5, [r0, #P_SKIP]
    subs    r5, r6, r5
    it      lo
    movlo   r5, #0
    cmp     r5, r12                 // the fill past the skip covers the pull and a fade
    blo     .Lp_no
    adds    r5, r4, r1
    strh    r5, [r0, #P_SRD]
    subs    r6, r6, r1              // the fill after the take: the lowest in frames is kept
    ldrh    r5, [r0, #P_FILL_MIN]
    muls    r5, r7, r5
    cmp     r6, r5
    bhs     1f
    udiv    r5, r6, r7
    strh    r5, [r0, #P_FILL_MIN]
1:  ldr     r6, [r0, #P_APT]
    ldr     r5, [r6, #A_G]
    vldr    s4, [r5]
    vldr    s5, [r5, #4]
    lsls    r5, r2, #8              // the peak before the shift: max(pk << 8, |x|) >> 8 is max(pk, |x| >> 8)
    ldr     r2, [r6, #A_DL]
    ldr     r3, [r6, #A_DR]
    ldr     r6, [r6, #A_STG]
    ldrh    r7, [r0, #P_SMASK]
    ands    r4, r7
2:  add     lr, r6, r4, lsl #3
    ldrd    r0, r12, [lr]
    eor     lr, r0, r0, asr #31     // (a < 0 ? -(a + 1) : a), the fold bt_play_copy32_f32() shifts
    cmp     r5, lr
    it      lt
    movlt   r5, lr
    eor     lr, r12, r12, asr #31
    cmp     r5, lr
    it      lt
    movlt   r5, lr
    vmov    s0, s1, r0, r12
    vcvt.f32.s32 s0, s0, #23        // exact: a 24-bit integer times 2^-23, as (float)a * (1.0f / 8388608.0f)
    vcvt.f32.s32 s1, s1, #23
    vmul.f32 s0, s0, s4
    vmul.f32 s1, s1, s5
    vstmia  r2!, {s0}
    vstmia  r3!, {s1}
    adds    r4, #1
    ands    r4, r7
    subs    r1, #1
    bne     2b
    asrs    r0, r5, #8
    pop     {r4-r7, pc}
.Lp_no:
    ldr     r12, [r0, #P_APT]
    ldr     r12, [r12, #A_PULL_SLOW]
    pop     {r4-r7, lr}
    bx      r12

// bool step(BtPlay *p): apt_step()'s plain record, the ring keeping a record after it. A parity failure goes to
// a->slow with the blocks that passed (record popped, played counted, swr past them), anything else with -1.
.balign 2
.global bt_aptx_m33_step
bt_aptx_m33_step:
    push    {r4-r8, lr}
    mov     r4, r0
    ldrh    r0, [r4, #P_SWR]
    ldrh    r1, [r4, #P_SRD]
    ldrh    r2, [r4, #P_SMASK]
    subs    r1, r0, r1
    uxth    r1, r1
    movs    r3, #(SPF - 1)
    subs    r3, r2, r3              // stage length less a record
    cmp     r1, r3
    bhi     .Ls_no                  // no room for a record
    mov     r6, r0
    ands    r6, r2                  // w
    adds    r2, #1
    subs    r2, r2, r6
    lsrs    r2, r2, #2              // whole blocks before the stage wraps
    cmp     r2, #BLOCKS
    bhs     3f
    lsls    r0, r6, #30
    bne     .Ls_no                  // a block would straddle the wrap
    b       4f
3:  movs    r2, #BLOCKS
4:  mov     r8, r2                  // blocks of the first run
    ldrh    r0, [r4, #P_FRAMES]
    cmp     r0, #2
    blo     .Ls_no                  // the pop would empty the ring
    ldrh    r1, [r4, #P_HEAD]
    ldrh    r0, [r4, #P_CAP]
    subs    r0, r0, r1
    cmp     r0, #(REC + 2)
    blo     .Ls_no                  // a wrap marker may sit at head
    ldr     r7, [r4, #P_RING]
    adds    r7, r7, r1
    ldrb    r0, [r7]
    cmp     r0, #REC
    bne     .Ls_no
    ldrb    r0, [r7, #1]            // length flags (lost)
    ldrb    r1, [r7, #2]            // lost-block mask and gap flag
    orrs    r0, r1
    bne     .Ls_no
    ldr     r5, [r4, #P_APT]
    ldr     r0, [r5, #A_FLAGS]
    lsls    r0, r0, #8
    ldr     r1, [r5, #A_MUTE_RAMP]
    orrs    r0, r1
    ldr     r1, [r4, #P_SKIP]
    orrs    r0, r1
    ldrh    r1, [r4, #P_FADE_IN]
    orrs    r0, r1
    bne     .Ls_no
    ldr     r0, [r5, #A_DEC]
    ldr     r12, [r0, #D_KERN]
    adds    r1, r7, #3
    ldr     r2, [r5, #A_STG]
    add     r2, r2, r6, lsl #3
    mov     r3, r8
    blx     r12
    cmp     r0, r8
    bne     5f                      // a parity failure before the wrap
    cmp     r0, #BLOCKS
    beq     5f
    mov     r6, r0                  // the rest from the stage's start
    ldr     r0, [r5, #A_DEC]
    ldr     r12, [r0, #D_KERN]
    ldrb    r1, [r0, #D_BS]         // block bytes: 6 aptX HD, 4 aptX
    muls    r1, r6, r1
    adds    r1, r1, r7
    adds    r1, #3
    ldr     r2, [r5, #A_STG]
    movs    r3, #BLOCKS
    subs    r3, r3, r6
    blx     r12
    adds    r0, r0, r6
5:  ldr     r1, [r4, #P_PLAYED]
    adds    r1, #1
    str     r1, [r4, #P_PLAYED]
    ldrh    r1, [r4, #P_SWR]
    add     r1, r1, r0, lsl #2
    strh    r1, [r4, #P_SWR]
    ldrh    r1, [r4, #P_HEAD]
    adds    r1, #(REC + 2)
    ldrh    r2, [r4, #P_CAP]
    cmp     r1, r2
    bne     6f
    movs    r1, #0
6:  strh    r1, [r4, #P_HEAD]
    ldrh    r1, [r4, #P_USED]
    subs    r1, #(REC + 2)
    strh    r1, [r4, #P_USED]
    ldrh    r1, [r4, #P_FRAMES]
    subs    r1, #1
    strh    r1, [r4, #P_FRAMES]
    cmp     r0, #BLOCKS
    bne     7f
    movs    r0, #1
    pop     {r4-r8, pc}
.Ls_no:
    movs    r0, #0
    mvns    r0, r0
    ldr     r5, [r4, #P_APT]
7:  mov     r1, r0
    mov     r0, r4
    ldr     r12, [r5, #A_SLOW]
    pop     {r4-r8, lr}
    bx      r12

.global bt_aptx_m33_end
bt_aptx_m33_end:
