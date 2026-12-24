.syntax unified
.thumb

// stereo-interleaved unfactored df2t general biquad (5 coeffs, 2-section loop)
// state layout matches sp1_bq_st_t {s1l, s2l, s1r, s2r}
.macro BQ_GEN5_S xl, xr, yl, yr, b0, b1, b2, a1n, a2n, s1l, s2l, s1r, s2r, t0, t1, t2, t3
    vmul.f32 \yl,  \xl,  \b0
    vmul.f32 \yr,  \xr,  \b0
    vmul.f32 \t0,  \xl,  \b1
    vmul.f32 \t1,  \xr,  \b1
    vadd.f32 \yl,  \yl,  \s1l
    vadd.f32 \yr,  \yr,  \s1r
    vmul.f32 \t2,  \xl,  \b2
    vmul.f32 \t3,  \xr,  \b2
    vadd.f32 \t0,  \t0,  \s2l
    vadd.f32 \t1,  \t1,  \s2r
    vmul.f32 \s1l, \yl,  \a1n
    vmul.f32 \s1r, \yr,  \a1n
    vmul.f32 \s2l, \yl,  \a2n
    vmul.f32 \s2r, \yr,  \a2n
    vadd.f32 \s1l, \s1l, \t0
    vadd.f32 \s1r, \s1r, \t1
    vadd.f32 \s2l, \s2l, \t2
    vadd.f32 \s2r, \s2r, \t3
.endm

// stereo-interleaved peaking error-form (b1 = a1, b2 = a2 - k)
.macro BQ_PEAK_S xl, xr, k, a1n, a2n, d1l, d2l, d1r, d2r, gl, gr, el, er, t0, t1
    vmul.f32 \gl,  \xl,  \k
    vmul.f32 \gr,  \xr,  \k
    vadd.f32 \el,  \gl,  \d1l
    vadd.f32 \er,  \gr,  \d1r
    vadd.f32 \xl,  \xl,  \el
    vadd.f32 \xr,  \xr,  \er
    vmul.f32 \d1l, \el,  \a1n
    vmul.f32 \d1r, \er,  \a1n
    vmul.f32 \t0,  \el,  \a2n
    vmul.f32 \t1,  \er,  \a2n
    vadd.f32 \d1l, \d1l, \d2l
    vadd.f32 \d1r, \d1r, \d2r
    vsub.f32 \d2l, \t0,  \gl
    vsub.f32 \d2r, \t1,  \gr
.endm

// void sp1_bq_gen_stereo(const sp1_bq_gen_t *c, sp1_bq_st_t *st, uint32_t n,
//                        const float *in_lr, float *out_lr, size_t frames)
// args: r0=c, r1=st, r2=n, r3=in_lr, [sp]=out_lr, [sp+4]=frames (even)
.section .ramfunc.sp1_bq_gen_stereo,"ax",%progbits
.align 3
.global sp1_bq_gen_stereo
.thumb_func
.type sp1_bq_gen_stereo, %function
sp1_bq_gen_stereo:
    cmp     r2, #0
    beq     .gs_ret
    push    {r4-r7, lr}
    vpush   {s16-s31}
    ldr     r4, [sp, #84]       // out_lr (5*4 + 16*4 = 84)
    ldr     r5, [sp, #88]       // frames
    cmp     r5, #0
    beq     .gs_done

.gs_loop2:
    cmp     r2, #2
    blt     .gs_one
    vldmia  r0!, {s0-s9}        // 2 sections * 5 coeffs
    vldmia  r1,  {s10-s17}      // 2 sections * 4 stereo states
    mov     r6, r3              // src
    mov     r7, r4              // dst
    mov.w   r12, r5             // frame count
    .balign 4
.gs2_f:
    vldmia  r6!, {s18-s21}
    BQ_GEN5_S s18, s19, s22, s23, s0, s1, s2, s3, s4, s10, s11, s12, s13, s24, s25, s26, s27
    BQ_GEN5_S s22, s23, s18, s19, s5, s6, s7, s8, s9, s14, s15, s16, s17, s24, s25, s26, s27
    BQ_GEN5_S s20, s21, s22, s23, s0, s1, s2, s3, s4, s10, s11, s12, s13, s24, s25, s26, s27
    BQ_GEN5_S s22, s23, s20, s21, s5, s6, s7, s8, s9, s14, s15, s16, s17, s24, s25, s26, s27
    subs    r12, r12, #2
    vstmia  r7!, {s18-s21}
    bne     .gs2_f
    vstmia  r1!, {s10-s17}
    mov     r3, r4              // next passes are in-place on out_lr
    subs    r2, r2, #2
    bne     .gs_loop2
    b       .gs_done

.gs_one:
    vldmia  r0!, {s0-s4}        // 1 section * 5 coeffs
    vldmia  r1,  {s10-s13}      // 1 section * 4 stereo states
    .balign 4
.gs1_f:
    vldmia  r3!, {s18-s21}
    BQ_GEN5_S s18, s19, s22, s23, s0, s1, s2, s3, s4, s10, s11, s12, s13, s26, s27, s28, s29
    BQ_GEN5_S s20, s21, s24, s25, s0, s1, s2, s3, s4, s10, s11, s12, s13, s26, s27, s28, s29
    vstmia  r4!, {s22-s25}
    subs    r5, r5, #2
    bne     .gs1_f
    vstmia  r1!, {s10-s13}

.gs_done:
    vpop    {s16-s31}
    pop     {r4-r7, pc}
.gs_ret:
    bx      lr
.size sp1_bq_gen_stereo, .-sp1_bq_gen_stereo

// void sp1_bq_peak_stereo(const sp1_bq_peak_t *c, sp1_bq_st_t *st, uint32_t n,
//                         const float *in_lr, float *out_lr, size_t frames)
// args: r0=c, r1=st, r2=n, r3=in_lr, [sp]=out_lr, [sp+4]=frames (even)
.section .ramfunc.sp1_bq_peak_stereo,"ax",%progbits
.align 3
.global sp1_bq_peak_stereo
.thumb_func
.type sp1_bq_peak_stereo, %function
sp1_bq_peak_stereo:
    cmp     r2, #0
    beq     .ps_ret
    push    {r4-r7, lr}
    vpush   {s16-s31}
    ldr     r4, [sp, #84]       // out_lr (5*4 + 16*4 = 84)
    ldr     r5, [sp, #88]       // frames
    cmp     r5, #0
    beq     .ps_done

.ps_loop3:
    cmp     r2, #3
    blt     .ps_tail
    vldmia  r0!, {s0-s8}        // 3 peaking sections * 3 coeffs
    vldmia  r1,  {s9-s20}       // 3 sections * 4 stereo states
    mov     r6, r3
    mov     r7, r4
    mov.w   r12, r5
    .balign 4
.ps3_f:
    vldmia  r6!, {s21-s24}
    BQ_PEAK_S s21, s22, s0, s1, s2, s9,  s10, s11, s12, s25, s26, s27, s28, s29, s30
    BQ_PEAK_S s21, s22, s3, s4, s5, s13, s14, s15, s16, s25, s26, s27, s28, s29, s30
    BQ_PEAK_S s21, s22, s6, s7, s8, s17, s18, s19, s20, s25, s26, s27, s28, s29, s30
    BQ_PEAK_S s23, s24, s0, s1, s2, s9,  s10, s11, s12, s25, s26, s27, s28, s29, s30
    BQ_PEAK_S s23, s24, s3, s4, s5, s13, s14, s15, s16, s25, s26, s27, s28, s29, s30
    BQ_PEAK_S s23, s24, s6, s7, s8, s17, s18, s19, s20, s25, s26, s27, s28, s29, s30
    subs    r12, r12, #2
    vstmia  r7!, {s21-s24}
    bne     .ps3_f
    vstmia  r1!, {s9-s20}
    mov     r3, r4
    subs    r2, r2, #3
    bne     .ps_loop3
    b       .ps_done

.ps_tail:
    cmp     r2, #2
    blt     .ps_one
    vldmia  r0!, {s0-s5}
    vldmia  r1,  {s12-s19}
    .balign 4
.ps2_f:
    vldmia  r3!, {s22-s25}
    BQ_PEAK_S s22, s23, s0, s1, s2, s12, s13, s14, s15, s26, s27, s28, s29, s30, s31
    BQ_PEAK_S s22, s23, s3, s4, s5, s16, s17, s18, s19, s26, s27, s28, s29, s30, s31
    BQ_PEAK_S s24, s25, s0, s1, s2, s12, s13, s14, s15, s26, s27, s28, s29, s30, s31
    BQ_PEAK_S s24, s25, s3, s4, s5, s16, s17, s18, s19, s26, s27, s28, s29, s30, s31
    vstmia  r4!, {s22-s25}
    subs    r5, r5, #2
    bne     .ps2_f
    vstmia  r1!, {s12-s19}
    b       .ps_done

.ps_one:
    vldmia  r0!, {s0-s2}
    vldmia  r1,  {s12-s15}
    .balign 4
.ps1_f:
    vldmia  r3!, {s22-s25}
    BQ_PEAK_S s22, s23, s0, s1, s2, s12, s13, s14, s15, s26, s27, s28, s29, s30, s31
    BQ_PEAK_S s24, s25, s0, s1, s2, s12, s13, s14, s15, s26, s27, s28, s29, s30, s31
    subs    r5, r5, #2
    vstmia  r4!, {s22-s25}
    bne     .ps1_f
    vstmia  r1!, {s12-s15}

.ps_done:
    vpop    {s16-s31}
    pop     {r4-r7, pc}
.ps_ret:
    bx      lr
.size sp1_bq_peak_stereo, .-sp1_bq_peak_stereo
