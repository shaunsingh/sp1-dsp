.syntax unified
.thumb

// void sp1_emit_i24_stereo(const float *in_lr, int32_t *out_i2s_lr,
//                          size_t frames, float gain, uint32_t dither_flag,
//                          uint32_t *rng_io, uint32_t *rng_prev_io)
// hard-float: r0=in_lr, r1=out_lr, r2=frames (even when dithered), s0=gain,
//             r3=dither_flag, [sp]=rng_io, [sp+4]=rng_prev_io
// s2-s5: scaled input, s6-s9: dither, s10-s13: result
// s14/s15: previous l/r noise term, s16-s21: knee constants, s22: temp
.macro TPDF_FRAME dl, dr, pl, pr, nl, nr
    eor     r6, r6, r6, lsl #13
    eor     r6, r6, r6, lsr #17
    eor     r6, r6, r6, lsl #5
    lsr     r7, r6, #16
    vmov    \nl, r6
    vmov    \nr, r7
    vcvt.f32.s16 \nl, \nl, #16
    vcvt.f32.s16 \nr, \nr, #16
    vsub.f32 \dl, \nl, \pl
    vsub.f32 \dr, \nr, \pr
.endm

.section .ramfunc.sp1_emit_i24_stereo,"ax",%progbits
.align 3
.global sp1_emit_i24_stereo
.thumb_func
.type sp1_emit_i24_stereo, %function
sp1_emit_i24_stereo:
    cmp     r2, #0
    beq     .em_ret
    push    {r4-r11, lr}
    vpush   {s16-s22}
    ldr     r12, =0x4afffffe    // 8388607.0f
    vmov    s1, r12
    vmul.f32 s0, s0, s1
    cmp     r3, #0
    beq     .em_nloop
    ldr     r4, [sp, #64]       // rng_io (9*4 + 7*4 = 64)
    ldr     r5, [sp, #68]       // rng_prev_io
    ldr     r6, [r4]            // rng
    ldr     r7, [r5]            // rng_prev (packed lo=prev_rL, hi=prev_rR)
    vmov    s14, r7
    lsr     r7, r7, #16
    vmov    s15, r7
    vcvt.f32.s16 s14, s14, #16
    vcvt.f32.s16 s15, s15, #16
    mov     r11, #0x00790079
    mov     r12, #0x00f100f1

.em_dloop:
    vldmia  r0!, {s2-s5}
    vmul.f32 s2, s2, s0
    vmul.f32 s3, s3, s0
    vmul.f32 s4, s4, s0
    vmul.f32 s5, s5, s0
    // single xorshift32 per frame supplies lo/hi 16-bit hp-shaped tpdf terms
    TPDF_FRAME s6, s7, s14, s15, s10, s11
    TPDF_FRAME s8, s9, s10, s11, s14, s15
    vadd.f32 s10, s2, s6
    vadd.f32 s11, s3, s7
    vadd.f32 s12, s4, s8
    vadd.f32 s13, s5, s9
    vcvtr.s32.f32 s10, s10
    vcvtr.s32.f32 s11, s11
    vcvtr.s32.f32 s12, s12
    vcvtr.s32.f32 s13, s13
    vmov    r7, r8, s10, s11
    vmov    r9, r10, s12, s13
    // bits 31:16 of all four outputs inside [-0x79, 0x78], just under the 0.95 knee
    pkhtb   r3, r8, r7, asr #16
    pkhtb   lr, r10, r9, asr #16
    uadd16  r3, r3, r11
    uadd16  lr, lr, r11
    uqsub16 r3, r3, r12
    uqsub16 lr, lr, r12
    orrs    r3, r3, lr
    bne     .em_knee
.em_store:
    subs    r2, r2, #2
    stmia   r1!, {r7-r10}
    bhi     .em_dloop
    str     r6, [r4]
    str     r6, [r5]
    vpop    {s16-s22}
    pop     {r4-r11, pc}

.em_knee:
    vldr    s16, .em_k_inv
    vldr    s17, .em_k_start
    vldr    s18, .em_k_slope
    vldr    s19, .em_k_range
    vmov.f32 s20, #1.0
    vmov.f32 s21, #0.5
    vmov.f32 s10, s2
    vmov.f32 s11, s6
    bl      .em_soft
    mov     r7, r3
    vmov.f32 s10, s3
    vmov.f32 s11, s7
    bl      .em_soft
    mov     r8, r3
    vmov.f32 s10, s4
    vmov.f32 s11, s8
    bl      .em_soft
    mov     r9, r3
    vmov.f32 s10, s5
    vmov.f32 s11, s9
    bl      .em_soft
    mov     r10, r3
    b       .em_store

// quartic knee on |x| > 0.95 (0.99995f cap leaves +/-1 lsb dither headroom)
// s10=scaled sample, s11=dither, returns r3, clobbers s12/s13
.em_soft:
    vmov    r3, s10
    bic     r3, r3, #0x80000000
    cmp     r3, #0x7f800000
    bhs     .em_soft_bad
    vabs.f32 s12, s10
    vmul.f32 s12, s12, s16
    vcmp.f32 s12, s17
    vmrs    APSR_nzcv, FPSCR
    bls     .em_soft_cvt
    vsub.f32 s12, s12, s17
    vmul.f32 s12, s12, s18
    vcmp.f32 s12, s20
    vmrs    APSR_nzcv, FPSCR
    it      hi
    vmovhi.f32 s12, s20
    vmul.f32 s13, s12, s12
    vmul.f32 s13, s13, s12
    vmul.f32 s22, s12, s21
    vsub.f32 s22, s22, s20
    vmul.f32 s13, s13, s22
    vadd.f32 s12, s12, s13      // u + u^3 * (0.5 * u - 1)
    vmul.f32 s12, s12, s19
    vadd.f32 s12, s12, s17
    vmul.f32 s12, s12, s1
    vcmp.f32 s10, #0.0
    vmrs    APSR_nzcv, FPSCR
    it      mi
    vnegmi.f32 s12, s12
    vmov.f32 s10, s12
.em_soft_cvt:
    vadd.f32 s10, s10, s11
    vcvtr.s32.f32 s10, s10
    vmov    r3, s10
    ssat    r3, #24, r3
    bx      lr
.em_soft_bad:
    vsub.f32 s10, s16, s16
    b       .em_soft_cvt

.em_nloop:
    vldmia  r0!, {s2, s3}
    vmul.f32 s2, s2, s0
    vmul.f32 s3, s3, s0
    vcvtr.s32.f32 s2, s2
    vcvtr.s32.f32 s3, s3
    vmov    r9, r10, s2, s3
    ssat    r7, #24, r9
    ssat    r8, #24, r10
    cmp     r7, r9
    it      eq
    cmpeq   r8, r10
    bne     .em_nclip           // over range, the only place an infinity can sit
.em_nstore:
    subs    r2, r2, #1
    stmia   r1!, {r7, r8}
    bne     .em_nloop
    vpop    {s16-s22}
    pop     {r4-r11, pc}
.em_ret:
    bx      lr

// finite overs keep the rail, non-finite input becomes silence
.em_nclip:
    ldrd    r3, r4, [r0, #-8]
    lsl     r3, r3, #1
    lsl     r4, r4, #1
    cmp     r3, #0xff000000
    it      hs
    movhs   r7, #0
    cmp     r4, #0xff000000
    it      hs
    movhs   r8, #0
    b       .em_nstore
.align 2
.em_k_inv:
    .word   0x34000001          // 1/8388607
.em_k_start:
    .word   0x3f733333          // 0.95
.em_k_slope:
    .word   0x41202900          // 1/0.0999
.em_k_range:
    .word   0x3dcc985f          // 0.0999
.size sp1_emit_i24_stereo, .-sp1_emit_i24_stereo

// void sp1_scale_stereo_f32(float *lr, size_t frames, float gain)
.section .ramfunc.sp1_scale_stereo_f32,"ax",%progbits
.align 3
.global sp1_scale_stereo_f32
.thumb_func
.type sp1_scale_stereo_f32, %function
sp1_scale_stereo_f32:
    subs    r1, r1, #4
    blo     2f
1:
    vldmia  r0, {s2-s9}
    .irp    r, s2, s3, s4, s5, s6, s7, s8, s9
    vmul.f32 \r, \r, s0
    .endr
    subs    r1, r1, #4
    vstmia  r0!, {s2-s9}
    bhs     1b
2:
    adds    r1, r1, #4
    beq     4f
3:
    vldmia  r0, {s2, s3}
    vmul.f32 s2, s2, s0
    vmul.f32 s3, s3, s0
    subs    r1, r1, #1
    vstmia  r0!, {s2, s3}
    bne     3b
4:
    bx      lr
.size sp1_scale_stereo_f32, .-sp1_scale_stereo_f32

// void sp1_cvt_f32_q28(int32_t *dst, const float *src, size_t samples)
// saturating round-toward-zero, samples must be even
.section .ramfunc.sp1_cvt_f32_q28,"ax",%progbits
.align 3
.global sp1_cvt_f32_q28
.thumb_func
.type sp1_cvt_f32_q28, %function
sp1_cvt_f32_q28:
    subs    r2, r2, #8
    blo     2f
1:
    vldmia  r1!, {s0-s7}
    .irp    r, s0, s1, s2, s3, s4, s5, s6, s7
    vcvt.s32.f32 \r, \r, #28
    .endr
    subs    r2, r2, #8
    vstmia  r0!, {s0-s7}
    bhs     1b
2:
    adds    r2, r2, #8
    beq     4f
3:
    vldmia  r1!, {s0, s1}
    vcvt.s32.f32 s0, s0, #28
    vcvt.s32.f32 s1, s1, #28
    subs    r2, r2, #2
    vstmia  r0!, {s0, s1}
    bne     3b
4:
    bx      lr
.size sp1_cvt_f32_q28, .-sp1_cvt_f32_q28
