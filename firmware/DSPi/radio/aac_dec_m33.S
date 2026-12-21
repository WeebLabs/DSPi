// aac_dec_m33.S: AAC-LC kernels for Cortex-M33: spectral Huffman read, TNS, transform and windowing. Their
// output is identical to the C path in aac_dec.c (tools/aac_test/m33_check.sh, under QEMU). Design and
// measurements: current_architecture.md "AAC M33 kernels (RP2350)".
.syntax unified
.cpu cortex-m33
.fpu fpv5-sp-d16
.thumb

// Separate VMUL and VADD only, in the C order: VFMA holds the M33 FPU longer and rounds differently.
// Where C multiplies by a twiddle of exactly 0 or 1 a kernel may skip it, which changes only the
// sign of a zero. Budgeted in scripts/check_ram_placement.py RADIO_DATA_EXTRA.
#if DSPI_CODEC_OVL
#define HOT(name) .section .ovl_aac.name, "ax", %progbits   // radio/codec_ovl.h
#else
#define HOT(name) .section .time_critical.name, "ax", %progbits
#endif

.macro FUNC name
    .global \name
    .type \name, %function
    .thumb_func
    .align 2
\name:
.endm

// fft_stage() butterfly on (a, b) with W = c - j s: a + b, then (a - b) W. Temporaries s12 to s17.
.macro BFLY ar, ai, br, bi, c, s
    vsub.f32 s12, \ar, \br
    vsub.f32 s13, \ai, \bi
    vadd.f32 \ar, \ar, \br
    vadd.f32 \ai, \ai, \bi
    vmul.f32 s14, s12, \c
    vmul.f32 s15, s13, \s
    vmul.f32 s16, s13, \c
    vmul.f32 s17, s12, \s
    vadd.f32 \br, s14, s15
    vsub.f32 \bi, s16, s17
.endm

// The same at index j + half/2, whose twiddle C reads as (-s, c).
.macro BFLY_R ar, ai, br, bi, c, s
    vsub.f32 s12, \ar, \br
    vsub.f32 s13, \ai, \bi
    vadd.f32 \ar, \ar, \br
    vadd.f32 \ai, \ai, \bi
    vmul.f32 s14, s13, \c
    vmul.f32 s15, s12, \s
    vnmul.f32 s16, s12, \c
    vmul.f32 s17, s13, \s
    vsub.f32 \br, s14, s15
    vsub.f32 \bi, s16, s17
.endm

// void aac_fft_first_m33(float *x, unsigned m, const float *win, const float *q): pre_rot() and the
// first fft_stage(). Group k holds slots k, N-1-k, N/2-1-k and N/2+k (N = m/2), closed under both.
HOT(aac_fft_first_m33)
FUNC aac_fft_first_m33
    push {r4-r11, lr}
    vpush {s16-s27}
    mov r12, r1
    mov lr, r3
    mov r4, r2                  // win[2k] upwards
    add r5, r2, r12, lsl #2     // end of win[m-2-2k] downwards
    add r6, r2, r12, lsl #1     // end of win[N-2-2k] downwards
    mov r7, r6                  // win[N+2k] upwards
    add r1, r0, r12, lsl #2     // end of slot N-1-k downwards
    add r2, r0, r12, lsl #1     // end of slot N/2-1-k downwards
    mov r3, r2                  // slot N/2+k upwards
    mov r8, lr                  // q[qi]
    add r9, lr, #2048           // q[512 - qi]
    mov r10, #16384
    udiv r10, r10, r12          // twiddle step in bytes: 4 x 2048 / N
    lsr r11, r12, #3
1:  vldmia r0, {s0-s1}          // slot k: a, b
    vldmdb r1!, {s2-s3}         // slot N-1-k: c, e
    vldmdb r2!, {s4-s5}
    vldmia r3, {s6-s7}
    vldmia r4!, {s8-s9}         // s1, c2 of pre_rot() iteration k
    vldmdb r5!, {s10-s11}       // s2, c1
    vldmdb r6!, {s12-s13}       // s1, c2 of iteration N/2-1-k
    vldmia r7!, {s14-s15}       // s2, c1
    vmul.f32 s16, s0, s11
    vmul.f32 s17, s3, s8
    vmul.f32 s18, s3, s11
    vmul.f32 s19, s0, s8
    vmul.f32 s20, s2, s9
    vmul.f32 s21, s1, s10
    vmul.f32 s22, s1, s9
    vmul.f32 s23, s2, s10
    vadd.f32 s0, s16, s17
    vsub.f32 s1, s18, s19
    vadd.f32 s2, s20, s21
    vsub.f32 s3, s22, s23
    vmul.f32 s16, s4, s15
    vmul.f32 s17, s7, s12
    vmul.f32 s18, s7, s15
    vmul.f32 s19, s4, s12
    vmul.f32 s20, s6, s13
    vmul.f32 s21, s5, s14
    vmul.f32 s22, s5, s13
    vmul.f32 s23, s6, s14
    vadd.f32 s4, s16, s17
    vsub.f32 s5, s18, s19
    vadd.f32 s6, s20, s21
    vsub.f32 s7, s22, s23
    vldr s24, [r9]              // stage twiddle of j = k
    vldr s25, [r8]
    sub r12, r9, r10
    vldr s26, [r12]             // j = N/2-1-k: c = -q[512 - qi - step], s = q[qi + step]
    add r12, r8, r10
    vldr s27, [r12]
    vneg.f32 s26, s26
    add r8, r8, r10
    sub r9, r9, r10
    BFLY s0, s1, s6, s7, s24, s25
    BFLY s4, s5, s2, s3, s26, s27
    vstmia r0!, {s0-s1}
    vstmia r1, {s2-s3}
    vstmia r2, {s4-s5}
    vstmia r3!, {s6-s7}
    subs r11, r11, #1
    bne 1b
    vpop {s16-s27}
    pop {r4-r11, pc}
.size aac_fft_first_m33, . - aac_fft_first_m33

// void aac_fft_pass_m33(float *z, unsigned l, unsigned half, const float *q): fft_stage() at half,
// then at half/2, in one pass over slots i, i+half/2, i+half, i+3half/2. Half 2 has trivial twiddles.
HOT(aac_fft_pass_m33)
FUNC aac_fft_pass_m33
    push {r4-r11, lr}
    vpush {s16-s17}
    cmp r2, #2
    beq 5f
    mov r8, r3
    mov r11, r0
    clz r5, r2
    rsb r5, r5, #31             // log2(half)
    mov r10, #4096
    lsr r10, r10, r5            // stage twiddle step in bytes
    add r5, r5, #1
    lsr r6, r1, r5              // blocks of 2 half slots
    lsl r12, r2, #2             // half/2 slots in bytes
    lsl lr, r2, #3              // half slots in bytes
    lsl r4, r2, #4              // block stride
    lsr r7, r2, #1
    movs r9, #0                 // 4 qi
1:  add r0, r8, r9
    vldr s9, [r0]               // s = q[qi]
    rsb r1, r9, #2048
    add r1, r8, r1
    vldr s8, [r1]               // c = q[512 - qi]
    lsl r2, r9, #1              // second stage: 2 qi
    cmp r2, #2048
    bhi 2f
    add r0, r8, r2
    vldr s11, [r0]
    rsb r1, r2, #2048
    add r1, r8, r1
    vldr s10, [r1]
    b 3f
2:  sub r1, r2, #2048
    add r1, r8, r1
    vldr s10, [r1]
    vneg.f32 s10, s10           // c = -q[2 qi - 512]
    rsb r0, r2, #4096
    add r0, r8, r0
    vldr s11, [r0]              // s = q[1024 - 2 qi]
3:  mov r0, r11
    add r1, r0, r12
    add r2, r0, lr
    add r3, r2, r12
    mov r5, r6
4:  vldmia r0, {s0-s1}
    vldmia r1, {s2-s3}
    vldmia r2, {s4-s5}
    vldmia r3, {s6-s7}
    BFLY s0, s1, s4, s5, s8, s9
    BFLY_R s2, s3, s6, s7, s8, s9
    BFLY s0, s1, s2, s3, s10, s11
    BFLY s4, s5, s6, s7, s10, s11
    vstmia r0, {s0-s1}
    vstmia r1, {s2-s3}
    vstmia r2, {s4-s5}
    vstmia r3, {s6-s7}
    add r0, r0, r4
    add r1, r1, r4
    add r2, r2, r4
    add r3, r3, r4
    subs r5, r5, #1
    bne 4b
    add r11, r11, #8
    add r9, r9, r10
    subs r7, r7, #1
    bne 1b
    b 7f
5:  lsrs r1, r1, #2             // stages 2 and 1: twiddles 1, -j and 1
6:  vldmia r0, {s0-s7}
    vsub.f32 s12, s0, s4
    vsub.f32 s13, s1, s5
    vadd.f32 s0, s0, s4
    vadd.f32 s1, s1, s5
    vsub.f32 s14, s2, s6
    vsub.f32 s15, s3, s7
    vadd.f32 s2, s2, s6
    vadd.f32 s3, s3, s7
    vadd.f32 s4, s0, s2
    vadd.f32 s5, s1, s3
    vsub.f32 s6, s0, s2
    vsub.f32 s7, s1, s3
    vadd.f32 s8, s12, s15
    vsub.f32 s9, s13, s14
    vsub.f32 s10, s12, s15
    vadd.f32 s11, s13, s14
    vstmia r0!, {s4-s11}
    subs r1, r1, #1
    bne 6b
7:  vpop {s16-s17}
    pop {r4-r11, pc}
.size aac_fft_pass_m33, . - aac_fft_pass_m33

// post_rot() of pair p reading (R1, I1) and (R2, I2), written to slots p and r12. Uses r10, r11.
.macro POST p, R1, I1, R2, I2
    mul r10, \p, r6
    add r11, r2, r10            // q + p qs
    sub r10, r4, r10            // q + 512 - qs - p qs
    vldr s16, [r11]             // s1
    vldr s19, [r10]             // s2
    add r11, r11, r6
    add r10, r10, r6
    vldr s17, [r11]             // c2
    vldr s18, [r10]             // c1
    vmul.f32 s20, \R1, s18
    vmul.f32 s21, \I1, s16
    vmul.f32 s22, \R2, s19
    vmul.f32 s23, \I2, s17
    vadd.f32 s20, s20, s21
    vsub.f32 s21, s22, s23
    vmul.f32 s22, \R2, s17
    vmul.f32 s23, \I2, s19
    vmul.f32 \R2, \R1, s16
    vmul.f32 \I2, \I1, s18
    vadd.f32 s22, s22, s23
    vsub.f32 s23, \R2, \I2
    add r10, r0, \p, lsl #3
    vstmia r10, {s20-s21}
    add r10, r0, r12, lsl #3
    vstmia r10, {s22-s23}
.endm

// void aac_fft_last_m33(float *x, unsigned m, const float *q, unsigned qs): bitrev() then post_rot().
// Pair n reads the pair at rev(n), and that pair reads pair n, so the two are done together in place.
HOT(aac_fft_last_m33)
FUNC aac_fft_last_m33
    push {r4-r11, lr}
    vpush {s16-s23}
    lsr r9, r1, #1              // N
    clz r5, r9
    add r5, r5, #1              // rbit shift for log2(N) bits
    lsl r6, r3, #2              // qs in bytes
    add r4, r2, #2048
    sub r4, r4, r6
    lsr r8, r9, #1
    sub r9, r9, #1
    movs r7, #0                 // n
1:  rbit r10, r7
    lsr r10, r10, r5            // r = rev(n)
    sub r11, r9, r10            // N-1-r
    sub r12, r9, r7             // nn = N-1-n
    add r1, r0, r10, lsl #3
    add r3, r0, r11, lsl #3
    cmp r10, r11
    bhi 2f
    cmp r10, r7                 // partner pair r reads slots n, nn
    blo 4f
    mov lr, r10
    vldmia r1, {s0-s1}
    vldmia r3, {s2-s3}
    add r1, r0, r7, lsl #3
    add r3, r0, r12, lsl #3
    b 3f
2:  cmp r11, r7                 // partner pair N-1-r reads slots nn, n
    blo 4f
    mov lr, r11
    vldmia r1, {s0-s1}
    vldmia r3, {s2-s3}
    add r3, r0, r7, lsl #3
    add r1, r0, r12, lsl #3
3:  vldmia r1, {s4-s5}
    vldmia r3, {s6-s7}
    POST r7, s0, s1, s2, s3
    cmp lr, r7
    beq 4f
    sub r12, r9, lr
    POST lr, s4, s5, s6, s7
4:  adds r7, r7, #1
    cmp r7, r8
    blo 1b
    vpop {s16-s23}
    pop {r4-r11, pc}
.size aac_fft_last_m33, . - aac_fft_last_m33

// One shape of win2_shape() in aac_dec.c, n samples. r4 x, r5 wx, r6 y, r7 wy; downward ones point
// one past their first sample. flt: floats to r0, else PCM16 at r0 with a stride of two.
.macro W2LOOP mode, flt
    lsrs r8, r1, #2
    beq 2f
1:
  .if \mode == 0
    vldmdb r4!, {s0-s3}         // x[i] is s3
    vldmdb r5!, {s4-s7}
    vldmia r6!, {s8-s11}
    vldmia r7!, {s12-s15}
    vmul.f32 s16, s8, s12
    vmul.f32 s17, s3, s7
    vmul.f32 s18, s9, s13
    vmul.f32 s19, s2, s6
    vmul.f32 s20, s10, s14
    vmul.f32 s21, s1, s5
    vmul.f32 s22, s11, s15
    vmul.f32 s23, s0, s4
    vsub.f32 s16, s16, s17
    vsub.f32 s17, s18, s19
    vsub.f32 s18, s20, s21
    vsub.f32 s19, s22, s23
  .else
    vldmia r4!, {s0-s3}
    vldmdb r5!, {s4-s7}         // wx[i] is s7
    vldmdb r6!, {s8-s11}        // y[i] is s11
    vldmia r7!, {s12-s15}
    vnmul.f32 s16, s0, s7
    vnmul.f32 s17, s11, s12
    vnmul.f32 s18, s1, s6
    vnmul.f32 s19, s10, s13
    vnmul.f32 s20, s2, s5
    vnmul.f32 s21, s9, s14
    vnmul.f32 s22, s3, s4
    vnmul.f32 s23, s8, s15
    vadd.f32 s16, s16, s17
    vadd.f32 s17, s18, s19
    vadd.f32 s18, s20, s21
    vadd.f32 s19, s22, s23
  .endif
  .if \flt
    vstmia r0!, {s16-s19}
  .else
    vcvta.s32.f32 s16, s16
    vcvta.s32.f32 s17, s17
    vcvta.s32.f32 s18, s18
    vcvta.s32.f32 s19, s19
    vmov r2, r3, s16, s17
    ssat r2, #16, r2
    ssat r3, #16, r3
    strh r2, [r0], #4
    strh r3, [r0], #4
    vmov r2, r3, s18, s19
    ssat r2, #16, r2
    ssat r3, #16, r3
    strh r2, [r0], #4
    strh r3, [r0], #4
  .endif
    subs r8, r8, #1
    bne 1b
2:  ands r1, r1, #3
    beq 4f
3:
  .if \mode == 0
    vldmdb r4!, {s0}
    vldmdb r5!, {s4}
    vldmia r6!, {s8}
    vldmia r7!, {s12}
    vmul.f32 s16, s8, s12
    vmul.f32 s17, s0, s4
    vsub.f32 s16, s16, s17
  .else
    vldmia r4!, {s0}
    vldmdb r5!, {s4}
    vldmdb r6!, {s8}
    vldmia r7!, {s12}
    vnmul.f32 s16, s0, s4
    vnmul.f32 s17, s8, s12
    vadd.f32 s16, s16, s17
  .endif
  .if \flt
    vstmia r0!, {s16}
  .else
    vcvta.s32.f32 s16, s16
    vmov r2, s16
    ssat r2, #16, r2
    strh r2, [r0], #4
  .endif
    subs r1, r1, #1
    bne 3b
4:
.endm

// void aac_win2_m33(void *out, unsigned n, const float *const *ptr, unsigned mode): ptr is x, wx, y, wy
// at the first sample. Mode bit 0: shape 1 (-x wx - y wy), else shape 0 (y wy - x wx); bit 1: floats.
HOT(aac_win2_m33)
FUNC aac_win2_m33
    push {r4-r8, lr}
    vpush {s16-s23}
    ldm r2, {r4-r7}
    tst r3, #1
    bne 20f
    add r4, r4, #4
    add r5, r5, #4
    tst r3, #2
    bne 10f
    W2LOOP 0, 0
    b 90f
10: W2LOOP 0, 1
    b 90f
20: add r5, r5, #4
    add r6, r6, #4
    tst r3, #2
    bne 30f
    W2LOOP 1, 0
    b 90f
30: W2LOOP 1, 1
90: vpop {s16-s23}
    pop {r4-r8, pc}
.size aac_win2_m33, . - aac_win2_m33

// ---------------------------------------------------------------- spectral Huffman read

// AacBits fields (offsets static-asserted in aac_dec.c).
#define AB_RING 0
#define AB_SIZE 4
#define AB_POS 8
#define AB_LEFT 12
#define AB_CACHE 16
#define AB_N 20
#define AB_AVAIL 24
#define AB_USED 28

// aac_band_m33() frame, at r8 throughout.
#define B_SQ 0                  // -gain, 0, gain: books 1 and 2
#define B_RING 12
#define B_REST 16               // record bytes past the ring end, not yet in the segment
#define B_W4 20                 // band width in bytes
#define B_NWIN 24
#define B_WT 28                 // step weight of the escapes
#define B_AV0 32
#define B_BITS 36
#define B_FRAME 40

// Registers: r0 out, r1 window end, r2 table, r3 first-level width, r4 cache, r5 valid bits, r6 avail,
// r7 pow43, r8 frame, r9 next byte, r10 end of the contiguous segment, r11 r12 lr scratch.

// Refill to 25 valid bits or more, as aac_bits_peek(). A word load leaves the record's own next bits
// past n in the cache, which later loads OR in again unchanged.
.macro FILL
    cmp r5, #24
    bgt .Lfd\@
    sub r11, r10, r9
    cmp r11, #4
    blo .Lfs\@
    ldr r11, [r9]
    rev r11, r11
    lsr r11, r11, r5
    orr r4, r4, r11
    rsb r11, r5, #32
    lsr r11, r11, #3
    add r9, r9, r11
    add r5, r5, r11, lsl #3
    b .Lfd\@
.Lfs\@:
    push {lr}
    bl band_fill_bytes
    pop {lr}
.Lfd\@:
.endm

.macro SKIP r
    lsl r4, r4, \r
    sub r5, r5, \r
    sub r6, r6, \r
.endm

// Unsigned values packed from the top of r12 above a marker bit: pow43[v] x gain, then a sign bit
// when v is not 0. Each value is width bits.
.macro ULOOP width
1:  lsr lr, r12, #(32 - \width)
    lsl r12, r12, #\width
    cmp lr, #0
    beq 2f
    add r11, r7, lr, lsl #2
    vldr s0, [r11]
    vmul.f32 s0, s0, s16
    vmov lr, s0
    tst r4, #0x80000000
    it ne
    eorne lr, lr, #0x80000000
    mov r11, #1
    SKIP r11
2:  str lr, [r0], #4
    cmp r12, #0x80000000
    bne 1b
.endm

// Signed value v - 4 (books 5 and 6). The flags of subs survive to the eor.
.macro SVAL v
    subs \v, \v, #4
    it mi
    rsbmi \v, \v, #0
    add r11, r7, \v, lsl #2
    vldr s0, [r11]
    vmul.f32 s0, s0, s16
    vmov r11, s0
    it mi
    eormi r11, r11, #0x80000000
    str r11, [r0], #4
.endm

// Book 11 value at bit sh of r12 (8 bits, 16 escapes) with its sign at bit sh + 8.
.macro EVAL sh
    ubfx r11, r12, #\sh, #8
    cmp r11, #16
    beq 1f
    add r11, r7, r11, lsl #2
    vldr s0, [r11]
    b 2f
1:  bl band_esc
2:  vmul.f32 s0, s0, s16
    vmov r11, s0
    tst r12, #(0x100 << \sh)
    it ne
    eorne r11, r11, #0x80000000
    str r11, [r0], #4
.endm

// After each window, as read_band_fast(): stop on an overrun, else on to the next window or out.
.macro WINEND loop
    cmp r6, #0
    blt .Lbshort
    ldr r11, [r8, #B_NWIN]
    subs r11, r11, #1
    beq .Lbok
    str r11, [r8, #B_NWIN]
    ldr r11, [r8, #B_W4]
    sub r0, r0, r11
    add r0, r0, #512
    add r1, r0, r11
    b \loop
.endm

// int aac_band_m33(AacBits *b, float *p, const AacBand *a): read_band_fast(), the same values, bits and
// result. Returns the step weight of the escapes, or AAC_E_SHORT / AAC_E_SYNTAX.
HOT(aac_band_m33)
FUNC aac_band_m33
    push {r4-r11, lr}
    vpush {s16}
    sub sp, sp, #B_FRAME
    mov r8, sp
    str r0, [r8, #B_BITS]
    ldr r4, [r0, #AB_CACHE]
    ldr r5, [r0, #AB_N]
    ldr r6, [r0, #AB_AVAIL]
    str r6, [r8, #B_AV0]
    ldr r11, [r0, #AB_RING]
    str r11, [r8, #B_RING]
    ldr r12, [r0, #AB_POS]
    ldr lr, [r0, #AB_LEFT]
    add r9, r11, r12
    ldr r11, [r0, #AB_SIZE]
    sub r11, r11, r12           // bytes to the ring end
    cmp lr, r11
    it ls
    movls r11, lr
    sub r12, lr, r11
    str r12, [r8, #B_REST]
    add r10, r9, r11
    mov r0, r1
    ldr r12, [r2, #8]           // gain
    vmov s16, r12
    str r12, [r8, #B_SQ + 8]
    eor r12, r12, #0x80000000
    str r12, [r8, #B_SQ]
    movs r12, #0
    str r12, [r8, #B_SQ + 4]
    str r12, [r8, #B_WT]
    ldrh r11, [r2, #12]
    lsl r11, r11, #2
    str r11, [r8, #B_W4]
    add r1, r0, r11
    ldrb r11, [r2, #14]
    str r11, [r8, #B_NWIN]
    ldrb r12, [r2, #15]         // book
    ldrb r3, [r2, #16]
    ldr r7, [r2, #4]
    ldr r2, [r2, #0]
    cmp r12, #2
    bls .Lbq
    cmp r12, #4
    bls .Lbu4
    cmp r12, #6
    bls .Lbs2
    cmp r12, #10
    bls .Lbu2
    b .Lbesc
.Lbq:
1:  bl band_huff
    ubfx lr, r12, #6, #2
    ldr lr, [r8, lr, lsl #2]
    ubfx r11, r12, #4, #2
    ldr r11, [r8, r11, lsl #2]
    strd lr, r11, [r0], #8
    ubfx lr, r12, #2, #2
    ldr lr, [r8, lr, lsl #2]
    and r11, r12, #3
    ldr r11, [r8, r11, lsl #2]
    strd lr, r11, [r0], #8
    cmp r0, r1
    blo 1b
    WINEND .Lbq
.Lbu4:
3:  bl band_huff
    lsl r12, r12, #24
    orr r12, r12, #0x800000
    ULOOP 2
    cmp r0, r1
    blo 3b
    WINEND .Lbu4
.Lbs2:
1:  bl band_huff
    ubfx lr, r12, #5, #5
    SVAL lr
    and lr, r12, #31
    SVAL lr
    cmp r0, r1
    blo 1b
    WINEND .Lbs2
.Lbu2:
3:  bl band_huff
    lsl r12, r12, #22
    orr r12, r12, #0x200000
    ULOOP 5
    cmp r0, r1
    blo 3b
    WINEND .Lbu2
.Lbesc:
3:  bl band_huff
    ubfx lr, r12, #5, #5
    and r12, r12, #31
    cmp lr, #0
    beq 1f
    lsr r11, r4, #31
    orr lr, lr, r11, lsl #8
    mov r11, #1
    SKIP r11
1:  cmp r12, #0
    beq 2f
    lsr r11, r4, #31
    orr r12, r12, r11, lsl #8
    mov r11, #1
    SKIP r11
2:  orr r12, r12, lr, lsl #16
    EVAL 16
    EVAL 0
    cmp r0, r1
    blo 3b
    WINEND .Lbesc
.Lbok:
    ldr r0, [r8, #B_WT]
    b .Lbout
.Lbshort:
    mvn r0, #0                  // AAC_E_SHORT
    b .Lbout
.Lbbad:
    mvn r0, #1                  // AAC_E_SYNTAX
.Lbout:
    ldr r11, [r8, #B_BITS]
    str r4, [r11, #AB_CACHE]
    str r5, [r11, #AB_N]
    str r6, [r11, #AB_AVAIL]
    ldr r12, [r8, #B_AV0]
    sub r12, r12, r6
    ldr lr, [r11, #AB_USED]
    add lr, lr, r12
    str lr, [r11, #AB_USED]
    ldr r12, [r8, #B_REST]
    sub lr, r10, r9
    add lr, lr, r12
    str lr, [r11, #AB_LEFT]
    ldr r12, [r8, #B_RING]
    sub lr, r9, r12
    ldr r12, [r11, #AB_SIZE]
    cmp lr, r12
    it eq
    moveq lr, #0
    str lr, [r11, #AB_POS]
    add sp, sp, #B_FRAME
    vpop {s16}
    pop {r4-r11, pc}

// huff(): the leaf entry of the next codeword into r12, then refilled for the sign bits that follow.
band_huff:
    push {lr}
    FILL
    rsb lr, r3, #32
    lsr lr, r4, lr
    ldrh r12, [r2, lr, lsl #1]
    tst r12, #0x8000
    beq 2f
    mov lr, r3
1:  SKIP lr
    ubfx lr, r12, #11, #4
    FILL
    rsb r11, lr, #32
    lsr r11, r4, r11
    bfc r12, #11, #21
    add r11, r11, r12
    ldrh r12, [r2, r11, lsl #1]
    tst r12, #0x8000
    bne 1b
2:  ubfx lr, r12, #11, #4
    SKIP lr
    FILL
    pop {pc}

// escape() then pow43() into s0, the same operations: Newton steps on f^3 = q^4 above the table.
// Adds the escape's step weight. Past eight leading ones it leaves through .Lbbad.
band_esc:
    push {r3, lr}
    FILL
    mvn r11, r4
    clz r11, r11
    cmp r11, #8
    bhi 9f
    add r11, r11, #1
    SKIP r11
    rsb r11, r11, #28           // 31 - nb
    lsr r3, r4, #1
    orr r3, r3, #0x80000000
    lsr r3, r3, r11             // (1 << nb) + the next nb bits
    rsb r11, r11, #31
    SKIP r11
    ldr r11, [r8, #B_WT]
    cmp r3, #128
    bhs 1f
    add r11, r11, #2
    str r11, [r8, #B_WT]
    add r11, r7, r3, lsl #2
    vldr s0, [r11]
    pop {r3, pc}
1:  add r11, r11, #8
    str r11, [r8, #B_WT]
    vmov.f32 s1, #1.0
    vmov.f32 s2, #16.0
    mov r11, r3
2:  lsr r11, r11, #3
    vmul.f32 s1, s1, s2
    cmp r11, #128
    bhs 2b
    add r11, r7, r11, lsl #2
    vldr s0, [r11]
    vmul.f32 s1, s1, s0
    vmov s3, r3
    vcvt.f32.u32 s3, s3
    vmul.f32 s4, s3, s3
    vmul.f32 s4, s4, s3
    vmul.f32 s4, s4, s3
    ldr r11, =0x3EAAAAAB        // 1.0f / 3.0f
    vmov s5, r11
    movs r11, #3
3:  vmul.f32 s6, s1, s1
    vdiv.f32 s6, s4, s6
    vadd.f32 s7, s1, s1
    vadd.f32 s7, s7, s6
    vmul.f32 s1, s7, s5
    subs r11, r11, #1
    bne 3b
    vmov.f32 s0, s1
    pop {r3, pc}
9:  pop {r3, lr}
    b .Lbbad

// FILL near the end of the segment: one byte at a time, across the ring end, then zeros past the record.
band_fill_bytes:
1:  cmp r9, r10
    bhs 2f
    ldrb r11, [r9], #1
    b 3f
2:  ldr r11, [r8, #B_REST]
    cmp r11, #0
    beq 3f
    ldr r9, [r8, #B_RING]
    add r10, r9, r11
    movs r11, #0
    str r11, [r8, #B_REST]
    ldrb r11, [r9], #1
3:  lsl r11, r11, #24
    lsr r11, r11, r5
    orr r4, r4, r11
    adds r5, r5, #8
    cmp r5, #24
    ble 1b
    bx lr
.ltorg
.size aac_band_m33, . - aac_band_m33

// ---------------------------------------------------------------- TNS

// void aac_tns_m33(float *p, unsigned count, const float *a, unsigned order_dir): tns_run() past the
// first order samples. a points at tns_a[order], so s16 to s27 hold a[1..order] right-aligned (aac_dec.h).
HOT(aac_tns_m33)
FUNC aac_tns_m33
    push {r4-r6, lr}
    vpush {s16-s27}
    and r4, r3, #0xFF
    vldmia r2, {s16-s27}
    rsb r5, r4, #12             // slots skipped
    add r12, r5, r5, lsl #1     // each slot is 12 bytes
    tst r3, #0x100
    bne 1f
    adr r6, 4f
    lsl r5, r5, #2              // history base: p + (12 - order)
    mov r4, #4
    b 2f
1:  adr r6, 5f
    lsl r5, r5, #2
    rsb r5, r5, #0              // p - (12 - order) when filtering downwards
    mvn r4, #3
2:  add r6, r6, r12, lsl #2
    orr r6, r6, #1
3:  vldr s0, [r0]
    add lr, r0, r5
    bx r6
.align 2
4:
    vldr s1, [lr, #-4]
    vmul.f32 s1, s16, s1
    vsub.f32 s0, s0, s1
    vldr s2, [lr, #-8]
    vmul.f32 s2, s17, s2
    vsub.f32 s0, s0, s2
    vldr s1, [lr, #-12]
    vmul.f32 s1, s18, s1
    vsub.f32 s0, s0, s1
    vldr s2, [lr, #-16]
    vmul.f32 s2, s19, s2
    vsub.f32 s0, s0, s2
    vldr s1, [lr, #-20]
    vmul.f32 s1, s20, s1
    vsub.f32 s0, s0, s1
    vldr s2, [lr, #-24]
    vmul.f32 s2, s21, s2
    vsub.f32 s0, s0, s2
    vldr s1, [lr, #-28]
    vmul.f32 s1, s22, s1
    vsub.f32 s0, s0, s1
    vldr s2, [lr, #-32]
    vmul.f32 s2, s23, s2
    vsub.f32 s0, s0, s2
    vldr s1, [lr, #-36]
    vmul.f32 s1, s24, s1
    vsub.f32 s0, s0, s1
    vldr s2, [lr, #-40]
    vmul.f32 s2, s25, s2
    vsub.f32 s0, s0, s2
    vldr s1, [lr, #-44]
    vmul.f32 s1, s26, s1
    vsub.f32 s0, s0, s1
    vldr s2, [lr, #-48]
    vmul.f32 s2, s27, s2
    vsub.f32 s0, s0, s2
    b 6f
.align 2
5:
    vldr s1, [lr, #4]
    vmul.f32 s1, s16, s1
    vsub.f32 s0, s0, s1
    vldr s2, [lr, #8]
    vmul.f32 s2, s17, s2
    vsub.f32 s0, s0, s2
    vldr s1, [lr, #12]
    vmul.f32 s1, s18, s1
    vsub.f32 s0, s0, s1
    vldr s2, [lr, #16]
    vmul.f32 s2, s19, s2
    vsub.f32 s0, s0, s2
    vldr s1, [lr, #20]
    vmul.f32 s1, s20, s1
    vsub.f32 s0, s0, s1
    vldr s2, [lr, #24]
    vmul.f32 s2, s21, s2
    vsub.f32 s0, s0, s2
    vldr s1, [lr, #28]
    vmul.f32 s1, s22, s1
    vsub.f32 s0, s0, s1
    vldr s2, [lr, #32]
    vmul.f32 s2, s23, s2
    vsub.f32 s0, s0, s2
    vldr s1, [lr, #36]
    vmul.f32 s1, s24, s1
    vsub.f32 s0, s0, s1
    vldr s2, [lr, #40]
    vmul.f32 s2, s25, s2
    vsub.f32 s0, s0, s2
    vldr s1, [lr, #44]
    vmul.f32 s1, s26, s1
    vsub.f32 s0, s0, s1
    vldr s2, [lr, #48]
    vmul.f32 s2, s27, s2
    vsub.f32 s0, s0, s2
6:  vstr s0, [r0]
    add r0, r0, r4
    subs r1, r1, #1
    bne 3b
    vpop {s16-s27}
    pop {r4-r6, pc}
.size aac_tns_m33, . - aac_tns_m33
