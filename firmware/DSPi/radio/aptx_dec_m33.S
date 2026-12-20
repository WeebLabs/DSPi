// aptx_dec_m33.S: the aptX block decoder for Cortex-M33, n blocks a call, bit-exact with the C path in aptx_dec.c
// (tools/aptx_test/m33_check.sh). Position independent: aptx_dec_place() runs a copy. No literal pools, no
// calls out, tables through d->tab. Design, counts and cycle model: current_architecture.md "aptX M33 kernels".
.syntax unified
.cpu cortex-m33
.thumb

// The bench assembles this again under its own names (aptx_bench_var.c).
#ifndef APTX_M33_NAME
#define APTX_M33_NAME aptx_dec_block_m33
#endif
#ifndef APTX_M33_SECTION
#define APTX_M33_SECTION .time_critical.aptx_m33
#endif

// Layout of AptxDec, AptxChan and AptxBand, asserted in aptx_dec.c.
#define D_TAB 3160
#define D_HD 3164
#define D_PIN 3166
#define D_SYNC 3168
#define C_SIZE 1580
#define C_HIST 128
#define C_DW 132
#define C_RD 348
#define C_QIN 812
#define C_QOUT 1324

// Frame below the saved registers.
#define F_QD 0                  // record of the code and dither of bands 0 to 3, interleaved
#define F_CH 32                 // channel being decoded
#define F_HD 36                 // D_HD, for the per-channel unpack branch
#define F_IN 40                 // its codeword bytes
#define F_PAR 44                // received sync bits, xor; F_K must follow
#define F_K 48                  // blocks decoded with good sync; F_N must follow
#define F_N 52                  // blocks asked for
#define F_D 56
#define F_LR 60                 // output column of the channel
#define F_SYN 64                // synthesis rows; step mantissas at +128
#define F_QS 68
#define F_MID 72                // inner outputs 0 and 1 while the second inner pair runs
#define F_PO 80                 // channel + 4 x outer position
#define F_REC 84                // code-0 record of bands 0 to 3
#define FRAME 104

// One band: inverse quantiser, step update, sign predictor, prediction. r0 = channel on entry and exit.
.macro BAND b, len, tap, ring, fmax
aptx_m33_band\b:                       // stage marks for tools/aptx_test/icount.sh
    ldrd  r7, r6, [sp, #F_QD + 8 * \b]      // record, dither
.if \b == 0
    movw  r5, #32620                        // bands 1 to 3: set at the end of the band before
.endif
    ldr   r12, [r0, #32 * \b + 20]          // qfac, keeps r7 away from its LDRD
    ldr   r3, [r7, #4]                      // dither factor, three ahead of its SMULL
    ldr   r2, [r7]                          // interval / 2
    ldr   r4, [r7, #8]                      // step selector offset
    smull r7, r6, r6, r3
    add   r6, r6, r2
    lsrs  r2, r6, #1                        // round half even at bit 32 (lo + 2^31 - 1 + hi & 1)
    sbcs  r3, r7, #0x80000000               // 2 cycles, as is any shifted-register form (M33 timing table)
    adc   r6, r6, #0
    ssat  r6, #24, r6                       // qr
    smull r1, r12, r12, r6
    ldrd  r2, r3, [r0, #32 * \b + 24]       // fsel | head << 16, psign1 | psign0 << 16
    lsr   r1, r1, #19
    smulbb r5, r2, r5
    ldrd  r10, r11, [r0, #32 * \b]          // sw0, sw1, early: fills the SMULBB result latency
    add   r6, r5, r4, lsl #15
    lsls  r6, r6, #17                       // round half even at bit 15
    orr   r1, r1, r12, lsl #13              // rdiff
    sbcs  r6, r6, #0x80000000
    adc   r4, r4, r5, asr #15
    movw  r5, #\fmax                        // keeps the shifted ADC away from USAT
    usat  r4, #15, r4
    ssub16 r6, r5, r4
    sel   r4, r4, r5                        // fsel, 0 to fmax
    ldr   r5, [sp, #F_QS]
    ubfx  r6, r4, #3, #5
    ldr   r5, [r5, r6, lsl #2]
    lsr   r6, r4, #8
    rsb   r6, r6, #(\fmax >> 8)
    asr   r5, r5, r6
    str   r5, [r0, #32 * \b + 20]           // qfac
    ldrd  r5, r7, [r0, #32 * \b + 12]       // pred, pdiff
    lsr   r2, r2, #16
    subs  r2, r2, #1
    it    mi
    addmi r2, r2, #\len
    pkhbt r4, r4, r2, lsl #16               // fsel | new head << 16

aptx_m33_sign\b:
    adds  r6, r1, r7
    asr.w r6, r6, #31
    add   r5, r5, r7                        // 16-bit, flags kept: the IT after it is free
    it    ne
    orrne r6, r6, #1                        // sign of rdiff + pdiff
    ssat  r5, #24, r5                       // psample
    smulbt r7, r6, r3                       // ss0
    smulbb r8, r6, r3                       // ss1
    orr   r6, r6, #1
    pkhbt r3, r6, r3, lsl #16
    strd  r4, r3, [r0, #32 * \b + 24]
    // sw1 term from -clip(rne(ss1 sw1, 1)) at 21 bits: its floor to 16 equals the reference's clip at 2^20.
    mul   r6, r8, r11
    rsb   r9, r10, r10, lsl #8
    asrs  r12, r6, #2
    adc   r6, r6, #0
    ssat  r6, #21, r6, asr #1
    rsb   r6, r6, #0
    bic   r6, r6, #15
    sub   r9, r9, r10
    add   r9, r9, r7, lsl #23
    add   r9, r9, r6, lsl #4
    asrs  r6, r9, #9
    adc   r9, r9, #127
    asr   r9, r9, #8
    cmp   r9, lr
    itee  gt
    movgt r9, lr
    cmnle r9, lr
    rsble r9, lr, #0                        // sw0
    rsb   r6, r9, #0x3C0000
    rsb   r4, r11, r11, lsl #8
    add   r4, r4, r8, lsl #23
    add   r4, r4, r8, lsl #22
    asrs  r7, r4, #9
    adc   r4, r4, #127
    asr   r4, r4, #8
    cmp   r4, r6
    itee  gt
    movgt r4, r6
    cmnle r4, r6
    rsble r4, r6, #0                        // sw1

aptx_m33_pred\b:
    ldr   r3, [r0, #32 * \b + 8]            // recon
    add   r5, r1, r5
    ssat  r5, #24, r5
    smull r6, r7, r9, r3
    smlal r6, r7, r4, r5
    strd  r9, r4, [r0, #32 * \b]
    lsr   r6, r6, #22
    orr   r6, r6, r7, lsl #10
    rsb   r12, r1, #0
    ssat  r6, #24, r6
    strd  r5, r6, [r0, #32 * \b + 8]        // recon, pred
    asr   r12, r12, #31
    sub   r12, r12, r1, asr #31             // -sgn(rdiff)
    lsl   r3, r12, #23
    add   r3, r3, #127                      // the taps add NS + 127 in one ADC
    lsl   lr, r12, #16                      // and select -(2 NS >> 8) by the older sign
    mov   r9, r1
    add   r1, r0, r2, lsl #2
    str   r9, [r1, #C_RD + 4 * \ring]
    str   r9, [r1, #C_RD + 4 * (\ring + \len)]
    .set  aptx_j, 0
    .rept (\len - 1) / 2
    PAIR  aptx_j, (C_RD + 4 * (\ring + 1)), (C_DW + 4 * \tap)
    .set  aptx_j, aptx_j + 1
    .endr
    mov   lr, #0x300000                     // fills the SMLAL result latency
    lsr   r4, r4, #22
    orr   r4, r4, r5, lsl #10
.if \b == 3
    ldr   r1, [sp, #F_D]
.else
    movw  r5, #32620                        // the next band's, fills the shifted ORR before SSAT
.endif
    ssat  r4, #24, r4
    str   r4, [r0, #32 * \b + 16]           // pdiff
aptx_m33_end\b:
.endm

// Taps 2j and 2j + 1: r1 = ring at the head, r3 = -sgn(rdiff) << 23, r5:r4 the sum. Even pairs load r6, r7
// and multiply r9 first (rdiff on pair 0), odd pairs the reverse, so no value is moved between pairs.
.macro TAP w, o, c, first, j=r12
    // NS is a multiple of 2^23, so it leaves bit 8 alone and splits out of the rounded shift exactly.
    and   r2, lr, \o, asr #31
    asrs  \j, \w, #9                       // C = bit 8 of w for the ADC
    adc   r12, \w, r3                       // r3 = NS + 127
    sub   \w, \w, r12, asr #8
    add   \w, \w, r2
.if \first
    smull r4, r5, \c, \w
.else
    smlal r4, r5, \c, \w
.endif
.endm
.macro PAIR j, ro, wo
.if \j & 1
    ldrd  r8, r9, [r1, #\ro + 8 * \j]
    ldrd  r10, r11, [r0, #\wo + 8 * \j]
    TAP   r10, r8, r7, 0, r6
    TAP   r11, r9, r8, 0, r6
.else
    ldrd  r6, r7, [r1, #\ro + 8 * \j]
    ldrd  r10, r11, [r0, #\wo + 8 * \j]
.if \j == 0
    TAP   r10, r6, r9, 1, r8
.else
    TAP   r10, r6, r9, 0, r8
.endif
    TAP   r11, r7, r6, 0, r8
.endif
    strd  r10, r11, [r0, #\wo + 8 * \j]
.endm

// One synthesis pair at r0 = &f0[p] (f1 = f0 + 32 words) with r3 = 16 coefficients: pushes r1 - r2 and
// r1 + r2, returns filter 0 in r10 and filter 1 (coefficients reversed) in r1. Keeps r0, r3, r12.
.macro GROUP k, first
    ldrd  r4, r5, [r3, #8 * \k]
    ldrd  r6, r7, [r0, #4 + 8 * \k]
    ldrd  r8, r9, [r0, #128 + 4 + 4 * (14 - 2 * \k)]
.if \first
    smull r10, r11, r4, r6
    smlal r10, r11, r5, r7
    smull r1, r2, r4, r9                    // r9 three after its LDRD
.else
    smlal r10, r11, r4, r6
    smlal r10, r11, r5, r7
    smlal r1, r2, r4, r9
.endif
    smlal r1, r2, r5, r8
.endm
.macro OUT lo, hi, t=r4
    lsls  \t, \lo, #10                      // round half even at bit 22
    sbcs  \t, \t, #0x80000000
    lsr   \lo, \lo, #22
    adc   \lo, \lo, \hi, lsl #10
    ssat  \lo, #24, \lo
.endm

// Two OUTs with each SSAT two instructions after its shifted ADC.
.macro OUT2 lo, hi, lo2, hi2, t
    lsls  \t, \lo, #10                      // round half even at bit 22
    lsr   \lo, \lo, #22
    sbcs  \t, \t, #0x80000000
    adc   \lo, \lo, \hi, lsl #10
    lsls  \t, \lo2, #10
    lsr   \lo2, \lo2, #22
    sbcs  \t, \t, #0x80000000
    adc   \lo2, \lo2, \hi2, lsl #10
    ssat  \lo, #24, \lo
    ssat  \lo2, #24, \lo2
.endm

.macro QMF2
    sub   r4, r1, r2
    add   r5, r1, r2
    str   r4, [r0]
    str   r4, [r0, #64]
    str   r5, [r0, #128]
    str   r5, [r0, #192]
    GROUP 0, 1
    GROUP 1, 0
    GROUP 2, 0
    GROUP 3, 0
    GROUP 4, 0
    GROUP 5, 0
    GROUP 6, 0
    GROUP 7, 0
    OUT2  r10, r11, r1, r2, r4
.endm

.section APTX_M33_SECTION, "ax", %progbits
// unsigned APTX_M33_NAME(AptxDec *d, const uint8_t *in, int32_t *lr, unsigned n), n >= 1: decodes up to n
// blocks and returns how many passed sync; a failing block is decoded and ends the call.
.balign 4
.global APTX_M33_NAME
.type APTX_M33_NAME, %function
.thumb_func
APTX_M33_NAME:
    push  {r3-r11, lr}
    sub   sp, sp, #FRAME
    str   r3, [sp, #F_N]
    ldr   r3, [r0, #D_TAB]
    ldrb  r12, [r0, #D_HD]
    str   r0, [sp, #F_D]
    strd  r12, r1, [sp, #F_HD]              // F_HD, F_IN
    str   r2, [sp, #F_LR]
    movs  r1, #0
    strd  r1, r1, [sp, #F_PAR]              // F_PAR, F_K
    add   r1, r3, #128
    strd  r3, r1, [sp, #F_SYN]
    ldrd  r4, r5, [r3, #256]                // record offsets of bands 0 to 3
    ldrd  r6, r7, [r3, #264]
    add   r4, r4, r3
    add   r5, r5, r3
    add   r6, r6, r3
    add   r7, r7, r3
    strd  r4, r5, [sp, #F_REC]
    strd  r6, r7, [sp, #F_REC + 8]
.Lblock:
aptx_m33_block:
    str   r0, [sp, #F_CH]
    mov   lr, #0x300000                     // sw0 limit through the bands
.Lchan:
    ldr   r2, [sp, #F_HD]
    ldr   r1, [sp, #F_IN]
    ldr   r10, [r0, #C_HIST]
    cbz   r2, .Laptx
    ldrb  r3, [r1, #0]
    ldrb  r4, [r1, #1]
    ldrb  r5, [r1, #2]
    adds  r1, r1, #3
    orr   r5, r5, r4, lsl #8
    orr   r5, r5, r3, lsl #16
    sbfx  r6, r5, #0, #9
    sbfx  r7, r5, #9, #6
    sbfx  r8, r5, #15, #4
    sbfx  r9, r5, #19, #5
    b     .Lunpacked
.Laptx:
    ldrb  r3, [r1, #0]
    ldrb  r4, [r1, #1]
    adds  r1, r1, #2
    orr   r5, r4, r3, lsl #8
    sbfx  r6, r5, #0, #7
    sbfx  r7, r5, #7, #4
    sbfx  r8, r5, #11, #2
    sbfx  r9, r5, #13, #3
.Lunpacked:
    str   r1, [sp, #F_IN]
    ldr   r12, [sp, #F_PAR]
    asr   r2, r10, #7
    movw  r3, #(5184443 & 0xFFFF)
    movt  r3, #(5184443 >> 16)
    smull r3, r4, r2, r3
    eor   r12, r12, r9
    lsr   r2, r3, #22
    orr   r2, r2, r4, lsl #10
    add   r2, r2, r3, lsl #2                // dither
    str   r12, [sp, #F_PAR]
    eor   r4, r6, r7
    eor   r4, r4, r8
    eor   r4, r4, r9
    eor   r4, r4, r2, lsr #25
    bfi   r9, r4, #0, #1                    // the HF LSB carries the decoder's own parity
    and   r3, r6, #3
    and   r4, r7, #2
    orr   r3, r3, r4, lsl #1
    bfi   r3, r8, #3, #1
    lsl   r10, r10, #4
    add   r10, r10, r3, lsl #8
    str   r10, [r0, #C_HIST]
    ldrd  r4, r5, [sp, #F_REC]
    lsl   r3, r2, #23
    add   r6, r4, r6, lsl #4
    strd  r6, r3, [sp, #F_QD]
    lsl   r3, r2, #18
    add   r7, r5, r7, lsl #4
    strd  r7, r3, [sp, #F_QD + 8]
    ldrd  r4, r5, [sp, #F_REC + 8]
    lsl   r3, r2, #13
    add   r8, r4, r8, lsl #4
    strd  r8, r3, [sp, #F_QD + 16]
    lsl   r3, r2, #8
    add   r9, r5, r9, lsl #4
    strd  r9, r3, [sp, #F_QD + 24]
    BAND  0, 25, 0, 0, 0x11FF
    BAND  1, 13, 24, 50, 0x14FF
    BAND  2, 7, 36, 76, 0x16FF
    BAND  3, 13, 42, 90, 0x15FF
    cmp   r0, r1
    add   r0, r0, #C_SIZE
    str   r0, [sp, #F_CH]
    beq   .Lchan

    mov   r0, r1
    str   r1, [sp, #F_CH]
aptx_m33_qmf:
.Lqmf:
    ldr   r3, [sp, #F_D]
    mov   lr, r0
    ldr   r1, [r0, #8]                      // band 0 and 1 recon
    ldrb  r4, [r3, #D_PIN]
    ldrb  r5, [r3, #D_PIN + 1]
    ldr   r2, [r0, #40]
    add   r12, r0, r4, lsl #2
    add   r5, r0, r5, lsl #2
    ldr   r3, [sp, #F_SYN]
    add   r5, r5, #C_QOUT
    add   r0, r12, #C_QIN
    str   r5, [sp, #F_PO]
    QMF2
    strd  r10, r1, [sp, #F_MID]
    ldr   r1, [lr, #72]                     // band 2 and 3 recon
    ldr   r2, [lr, #104]
    add   r0, r12, #(C_QIN + 256)
    QMF2
    // Outer pair: both pushes first, then one pass per filter yields its outputs at p and p + 1. Sample k of the
    // 17 meets c[k] for p and c[k - 1] for p + 1 (reversed for filter 1); sums in r2:r1 and r5:r4.
    ldr   r0, [sp, #F_PO]
    ldrd  r4, r5, [sp, #F_MID]              // inner outputs 0 and 1; r10, r1 hold 2 and 3
    add   r3, r3, #64
    ldr   r12, [r0, #4]                     // the oldest samples of the first windows, before the pushes
    ldr   lr, [r0, #128 + 4]
    ldrd  r6, r7, [r3]
    sub   r8, r4, r10
    sub   r9, r5, r1
    add   r10, r4, r10
    add   r11, r5, r1
    strd  r8, r9, [r0]
    strd  r8, r9, [r0, #64]
    strd  r10, r11, [r0, #128]
    strd  r10, r11, [r0, #192]
    smull r1, r2, r12, r6
    ldr   r12, [sp, #F_LR]
    ldrd  r10, r11, [r0, #8]
    ldrd  r8, r9, [r3, #8]
    smlal r1, r2, r10, r7
    smull r4, r5, r10, r6
    smlal r1, r2, r11, r8
    smlal r4, r5, r11, r7
    ldrd  r10, r11, [r0, #16]
    ldrd  r6, r7, [r3, #16]
    smlal r1, r2, r10, r9
    smlal r4, r5, r10, r8
    smlal r1, r2, r11, r6
    smlal r4, r5, r11, r9
    ldrd  r10, r11, [r0, #24]
    ldrd  r8, r9, [r3, #24]
    smlal r1, r2, r10, r7
    smlal r4, r5, r10, r6
    smlal r1, r2, r11, r8
    smlal r4, r5, r11, r7
    ldrd  r10, r11, [r0, #32]
    ldrd  r6, r7, [r3, #32]
    smlal r1, r2, r10, r9
    smlal r4, r5, r10, r8
    smlal r1, r2, r11, r6
    smlal r4, r5, r11, r9
    ldrd  r10, r11, [r0, #40]
    ldrd  r8, r9, [r3, #40]
    smlal r1, r2, r10, r7
    smlal r4, r5, r10, r6
    smlal r1, r2, r11, r8
    smlal r4, r5, r11, r7
    ldrd  r10, r11, [r0, #48]
    ldrd  r6, r7, [r3, #48]
    smlal r1, r2, r10, r9
    smlal r4, r5, r10, r8
    smlal r1, r2, r11, r6
    smlal r4, r5, r11, r9
    ldrd  r10, r11, [r0, #56]
    ldrd  r8, r9, [r3, #56]
    smlal r4, r5, r10, r6
    smlal r1, r2, r10, r7
    smlal r4, r5, r11, r7
    ldrd  r6, r7, [r0, #64]
    smlal r1, r2, r11, r8
    smlal r1, r2, r6, r9
    smlal r4, r5, r6, r8
    smlal r4, r5, r7, r9
    OUT2  r1, r2, r4, r5, r6
    ldrd  r6, r7, [r3, #56]
    str   r1, [r12, #0]
    str   r4, [r12, #16]
    smull r1, r2, lr, r7
    ldrd  r10, r11, [r0, #136]
    ldrd  r8, r9, [r3, #48]
    smlal r1, r2, r10, r6
    smull r4, r5, r10, r7
    smlal r1, r2, r11, r9
    smlal r4, r5, r11, r6
    ldrd  r10, r11, [r0, #144]
    ldrd  r6, r7, [r3, #40]
    smlal r1, r2, r10, r8
    smlal r4, r5, r10, r9
    smlal r1, r2, r11, r7
    smlal r4, r5, r11, r8
    ldrd  r10, r11, [r0, #152]
    ldrd  r8, r9, [r3, #32]
    smlal r1, r2, r10, r6
    smlal r4, r5, r10, r7
    smlal r1, r2, r11, r9
    smlal r4, r5, r11, r6
    ldrd  r10, r11, [r0, #160]
    ldrd  r6, r7, [r3, #24]
    smlal r1, r2, r10, r8
    smlal r4, r5, r10, r9
    smlal r1, r2, r11, r7
    smlal r4, r5, r11, r8
    ldrd  r10, r11, [r0, #168]
    ldrd  r8, r9, [r3, #16]
    smlal r1, r2, r10, r6
    smlal r4, r5, r10, r7
    smlal r1, r2, r11, r9
    smlal r4, r5, r11, r6
    ldrd  r10, r11, [r0, #176]
    ldrd  r6, r7, [r3, #8]
    smlal r1, r2, r10, r8
    smlal r4, r5, r10, r9
    smlal r1, r2, r11, r7
    smlal r4, r5, r11, r8
    ldrd  r10, r11, [r0, #184]
    ldrd  r8, r9, [r3, #0]
    smlal r1, r2, r10, r6
    smlal r4, r5, r10, r7
    smlal r4, r5, r11, r6
    ldrd  r6, r7, [r0, #192]
    smlal r1, r2, r11, r9
    ldr   r0, [sp, #F_CH]
    ldr   r3, [sp, #F_D]
    smlal r1, r2, r6, r8
    smlal r4, r5, r6, r9
    smlal r4, r5, r7, r8
    OUT2  r1, r2, r4, r5, r6
    str   r1, [r12, #8]
    str   r4, [r12, #24]
    add   r12, r12, #4
    str   r12, [sp, #F_LR]
    cmp   r0, r3
    add   r0, r0, #C_SIZE
    str   r0, [sp, #F_CH]
    beq   .Lqmf

aptx_m33_qmf_end:
    ldrh  r1, [r3, #D_PIN]                  // pin | pout << 8: + 1 and + 2, mod 16
    ldrb  r2, [r3, #D_SYNC]
    ldr   r0, [sp, #F_PAR]
    add   r1, r1, #0x201
    bic   r1, r1, #0x10
    bic   r1, r1, #0x1000
    strh  r1, [r3, #D_PIN]
    cmp   r2, #7
    it    eq
    eoreq r0, r0, #1                        // the eighth block carries odd parity
    add   r2, r2, #1
    and   r2, r2, #7
    strb  r2, [r3, #D_SYNC]
    ldrd  r1, r2, [sp, #F_K]
    lsls  r0, r0, #31                       // Z: parity good
    bne   .Lend
    adds  r1, r1, #1
    cmp   r1, r2
    beq   .Lend
    ldr   r12, [sp, #F_LR]
    movs  r2, #0
    strd  r2, r1, [sp, #F_PAR]
    add   r12, r12, #24                     // the channel loop moved it 2 of 8 words
    mov   r0, r3
    str   r12, [sp, #F_LR]
    b     .Lblock
.Lend:
    mov   r0, r1
    add   sp, sp, #FRAME
    pop   {r3-r11, pc}
#define APTX_M33_CAT2(a, b) a##b
#define APTX_M33_CAT(a, b) APTX_M33_CAT2(a, b)
.global APTX_M33_CAT(APTX_M33_NAME, _end)
APTX_M33_CAT(APTX_M33_NAME, _end):
.size APTX_M33_NAME, . - APTX_M33_NAME
