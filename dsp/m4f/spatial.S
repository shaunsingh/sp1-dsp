.syntax unified
.cpu cortex-m4
.fpu fpv4-sp-d16
.thumb

// 48 khz spatial stereo kernels, l/r interleaved

#include "bqmac.inc"

.equ AP_LEN,  37
#ifndef SP1_SPATIAL_NO_REVERB
.equ ER_LEN,  256
.equ ER_MASK, 255
.equ ER_TAP1, 137
.equ ER_TAP2, 227
#endif

// void sp1_spatial_front_asm(float *states, const float *cfg, const float *src, float *sub_buf,
//                            float *lr_buf, float *amb48, float *ap_l, float *ap_r,
//                            uint32_t *ap_p_io, float *env_raw, uint32_t e_ph)
.section .ramfunc.sp1_spatial_front_asm, "ax", %progbits
.align 2
.thumb_func
.global sp1_spatial_front_asm
.type sp1_spatial_front_asm, %function
sp1_spatial_front_asm:
    push    {r4-r11, lr}
    vpush   {s16-s31}
    ldr     r4,  [sp, #100]     // lr_buf
#ifndef SP1_SPATIAL_NO_REVERB
    ldr     r5,  [sp, #104]     // amb48 (128 floats)
#endif
    ldr     r6,  [sp, #108]     // ap_l
    ldr     r7,  [sp, #112]     // ap_r
    ldr     r8,  [sp, #116]     // ap_p_io
    ldr     r9,  [sp, #120]     // env_raw (8 * 8 floats)
    ldr     r10, [sp, #124]     // e_ph (0..7)
    ldr     r8,  [r8]           // ap_p (0..36)
    add     r6,  r6, r8, lsl #2
    add     r7,  r7, r8, lsl #2
    mov     r11, #AP_LEN
    sub     r11, r11, r8
    mov     r12, r10
#ifndef SP1_SPATIAL_NO_REVERB
    add     r10, r1, #56        // &cfg[14] = { rs_base, drs0, drs1 }
#endif
    vldmia  r1, {s0-s7}         // xo160k, xo160na, xo850k, xo850na, xo3800k, xo3800na, g_sub_h, gap
    vldmia  r0, {s8-s15}        // lp0_l, lp0_r, lp0b_l, lp0b_r, lp1_l, lp1_r, lp2_l, lp2_r
    add     r1, r1, #32
    vldmia  r1, {s16-s21}       // m_base, dm0, dm1, s_base, ds0, ds1
    ldr     lr, [sp, #116]
    movs    r1, #64

.balign 4
.Lfr_loop:
    vldmia  r2!, {s22, s23}    // xl, xr

    // 160 hz lr2 interleaved l/r
    vmul.f32 s24, s22, s0
    vmul.f32 s25, s23, s0
    vadd.f32 s26, s24, s8       // l0a
    vadd.f32 s27, s25, s9       // r0a
    vmul.f32 s28, s26, s1
    vmul.f32 s29, s27, s1
    vadd.f32 s8,  s24, s28      // lp0_l
    vadd.f32 s9,  s25, s29      // lp0_r
    vmul.f32 s24, s26, s0
    vmul.f32 s25, s27, s0
    vadd.f32 s28, s24, s10      // b0l
    vadd.f32 s29, s25, s11      // b0r
    vmul.f32 s30, s28, s1
    vmul.f32 s31, s29, s1
    vadd.f32 s10, s24, s30      // lp0b_l
    vadd.f32 s11, s25, s31      // lp0b_r
    vadd.f32 s26, s26, s26
    vadd.f32 s27, s27, s27
    vsub.f32 s26, s26, s28
    vsub.f32 s27, s27, s29
    vsub.f32 s22, s26, s22      // r1l
    vsub.f32 s23, s27, s23      // r1r

    // sub_buf[i] interleaved with 850 hz start
    vadd.f32 s30, s28, s29      // b0l + b0r
    vmul.f32 s24, s22, s2       // k*r1l
    vmul.f32 s25, s23, s2       // k*r1r
    vmul.f32 s30, s30, s6       // g_sub_h * (b0l + b0r)
    vadd.f32 s26, s24, s12      // b1l
    vadd.f32 s27, s25, s13      // b1r
    vstmia  r3!, {s30}
    vmul.f32 s30, s26, s3
    vmul.f32 s31, s27, s3
    vadd.f32 s12, s24, s30      // lp1_l
    vadd.f32 s13, s25, s31      // lp1_r
    vsub.f32 s24, s22, s26      // r2l
    vsub.f32 s25, s23, s27      // r2r

    // 3800 hz interleaved l/r
    vmul.f32 s30, s24, s4
    vmul.f32 s31, s25, s4
    subs    r12, r12, #1
    bpl     .Lfr_b2_noenv
    vstmia  r9!, {s28, s29}    // b0l, b0r
    vstmia  r9!, {s26, s27}    // b1l, b1r
    vadd.f32 s28, s30, s14      // b2l
    vadd.f32 s29, s31, s15      // b2r
    vmul.f32 s24, s28, s5
    vmul.f32 s25, s29, s5
    vadd.f32 s14, s30, s24      // lp2_l
    vadd.f32 s15, s31, s25      // lp2_r
    vstmia  r9!, {s28, s29}    // b2l, b2r
    vsub.f32 s30, s22, s26      // r2l
    vsub.f32 s31, s23, s27      // r2r
    vsub.f32 s30, s30, s28      // b3l
    vsub.f32 s31, s31, s29      // b3r
    vstmia  r9!, {s30, s31}
    movs    r12, #7
    b       .Lfr_amb
.Lfr_b2_noenv:
    vadd.f32 s28, s30, s14      // b2l
    vadd.f32 s29, s31, s15      // b2r
    vmul.f32 s24, s28, s5
    vmul.f32 s25, s29, s5
    vadd.f32 s14, s30, s24      // lp2_l
    vadd.f32 s15, s31, s25      // lp2_r

.Lfr_amb:
#ifndef SP1_SPATIAL_NO_REVERB
    // native 48 khz amb interleaved l/r:
    //   al =  0.5*(r1l - r1r) + rs_base*r1l + drs0*b1l + drs1*b2l
    //   ar = -0.5*(r1l - r1r) + rs_base*r1r + drs0*b1r + drs1*b2r
    vmov.f32 s30, #0.5
    vsub.f32 s31, s22, s23      // r1l - r1r
    vldr    s24, [r10, #0]     // rs_base
    vmul.f32 s31, s31, s30      // sd
    vmul.f32 s25, s23, s24      // rs_base * r1r
    vmul.f32 s24, s22, s24      // rs_base * r1l
    vldr    s30, [r10, #4]     // drs0
    vsub.f32 s25, s25, s31      // ar partial
    vadd.f32 s24, s24, s31      // al partial
    vmul.f32 s31, s26, s30      // drs0 * b1l
    vmul.f32 s30, s27, s30      // drs0 * b1r
    vadd.f32 s24, s24, s31
    vadd.f32 s25, s25, s30
    vldr    s30, [r10, #8]     // drs1
    vmul.f32 s31, s28, s30      // drs1 * b2l
    vmul.f32 s30, s29, s30      // drs1 * b2r
    vadd.f32 s24, s24, s31      // al
    vadd.f32 s25, s25, s30      // ar
    vstmia  r5!, {s24, s25}
#endif
    // collapsed m/s interleaved
    vadd.f32 s24, s22, s23      // rm
    vsub.f32 s25, s22, s23      // rs_d
    vmul.f32 s24, s24, s16
    vmul.f32 s25, s25, s19
    vadd.f32 s30, s26, s27      // b1m
    vsub.f32 s31, s26, s27      // b1s
    vmul.f32 s30, s30, s17
    vmul.f32 s31, s31, s20
    vadd.f32 s24, s24, s30
    vadd.f32 s25, s25, s31
    vadd.f32 s30, s28, s29      // b2m
    vsub.f32 s31, s28, s29      // b2s
    vmul.f32 s30, s30, s18
    vmul.f32 s31, s31, s21
    vadd.f32 s24, s24, s30      // m_s
    vadd.f32 s25, s25, s31      // s_s
    vldr    s30, [r6]          // ap l state
    vldr    s31, [r7]          // ap r state
    vadd.f32 s22, s24, s25      // out_hl
    vsub.f32 s23, s24, s25      // out_hr

    // allpass interleaved l/r
    vmul.f32 s26, s22, s7
    vmul.f32 s27, s23, s7
    vsub.f32 s24, s30, s26
    vadd.f32 s25, s31, s27
    vstmia  r4!, {s24, s25}
    vmul.f32 s26, s24, s7
    vmul.f32 s27, s25, s7
    vadd.f32 s22, s22, s26
    vsub.f32 s23, s23, s27
    vstmia  r6!, {s22}
    vstmia  r7!, {s23}
    subs    r11, r11, #1
    ittt    eq
    subeq   r6, r6, #(AP_LEN * 4)
    subeq   r7, r7, #(AP_LEN * 4)
    moveq   r11, #AP_LEN
    subs    r1, r1, #1
    bne.w   .Lfr_loop

    vstmia  r0, {s8-s15}
    movs    r1, #AP_LEN
    sub     r1, r1, r11
    str     r1, [lr]
    vpop    {s16-s31}
    pop     {r4-r11, pc}
.size sp1_spatial_front_asm, .-sp1_spatial_front_asm

#ifndef SP1_SPATIAL_NO_REVERB
// void sp1_spatial_er_asm(float *er_st, const float *amb48, float *lr_buf,
//                         float *er_l, float *er_r, uint32_t *er_wr_io, float er_w)
// damped cross-er with wrap-split pointers
.section .ramfunc.sp1_spatial_er_asm, "ax", %progbits
.align 2
.thumb_func
.global sp1_spatial_er_asm
.type sp1_spatial_er_asm, %function
sp1_spatial_er_asm:
    push    {r4-r11, lr}
    vpush   {s16-s21}
    ldr     r4, [sp, #60]       // er_r
    ldr     r5, [sp, #64]       // er_wr_io
    ldr     r6, [r5]            // er_wr (0..255)
    vmov.f32 s2, s0             // er_w
    vldr    s3, .Ler_damp
    vldr    s4, .Ler_near
    vldr    s5, .Ler_far
    vldmia  r0, {s0, s1}        // er_lp_l, er_lp_r
    movs    r12, #64
.Ler_outer:
    sub     r8, r6, #ER_TAP1
    and     r8, r8, #ER_MASK
    sub     r9, r6, #ER_TAP2
    and     r9, r9, #ER_MASK
    mov     r7, r12
    rsb     lr, r6, #ER_LEN
    cmp     r7, lr
    it      hi
    movhi   r7, lr
    rsb     lr, r8, #ER_LEN
    cmp     r7, lr
    it      hi
    movhi   r7, lr
    rsb     lr, r9, #ER_LEN
    cmp     r7, lr
    it      hi
    movhi   r7, lr
    sub     r12, r12, r7
    add     r10, r3, r6, lsl #2
    add     r11, r4, r6, lsl #2
    add     r6, r6, r7
    and     r6, r6, #ER_MASK
    add     lr, r3, r8, lsl #2
    add     r5, r4, r8, lsl #2
    add     r8, r3, r9, lsl #2
    add     r9, r4, r9, lsl #2
    // an odd span enters at the second lane without reading across a wrap
    lsrs    r7, r7, #1
    bcc     .Ler_inner
    adds    r7, r7, #1
    vldmia  r1!, {s8, s9}
    vldmia  r5!, {s11}
    vldmia  r8!, {s13}
    vldmia  lr!, {s15}
    vldmia  r9!, {s17}
    vldmia  r2, {s20, s21}
    b       .Ler_second

.Ler_inner:
    vldmia  r1!, {s6-s9}
    vldmia  r5!, {s10, s11}
    vldmia  r8!, {s12, s13}
    vldmia  lr!, {s14, s15}
    vldmia  r9!, {s16, s17}
    vldmia  r2, {s18-s21}

    vsub.f32 s6, s6, s0
    vsub.f32 s7, s7, s1
    vmul.f32 s6, s6, s3
    vmul.f32 s7, s7, s3
    vadd.f32 s0, s0, s6
    vadd.f32 s1, s1, s7
    vstmia  r10!, {s0}
    vstmia  r11!, {s1}
    vmul.f32 s10, s10, s4
    vmul.f32 s14, s14, s4
    vmul.f32 s12, s12, s5
    vmul.f32 s16, s16, s5
    vsub.f32 s6, s10, s12
    vsub.f32 s7, s14, s16
    vmul.f32 s6, s6, s2
    vmul.f32 s7, s7, s2
    vadd.f32 s18, s18, s6
    vadd.f32 s19, s19, s7
    vstmia  r2!, {s18, s19}
.Ler_second:
    vsub.f32 s8, s8, s0
    vsub.f32 s9, s9, s1
    vmul.f32 s8, s8, s3
    vmul.f32 s9, s9, s3
    vadd.f32 s0, s0, s8
    vadd.f32 s1, s1, s9
    vstmia  r10!, {s0}
    vstmia  r11!, {s1}
    vmul.f32 s11, s11, s4
    vmul.f32 s15, s15, s4
    vmul.f32 s13, s13, s5
    vmul.f32 s17, s17, s5
    vsub.f32 s6, s11, s13
    vsub.f32 s7, s15, s17
    vmul.f32 s6, s6, s2
    vmul.f32 s7, s7, s2
    vadd.f32 s20, s20, s6
    vadd.f32 s21, s21, s7
    vstmia  r2!, {s20, s21}
    subs    r7, r7, #1
    bne     .Ler_inner
    cmp     r12, #0
    bne     .Ler_outer
    ldr     r5, [sp, #64]
    vstmia  r0, {s0, s1}
    str     r6, [r5]
    vpop    {s16-s21}
    pop     {r4-r11, pc}
.size sp1_spatial_er_asm, .-sp1_spatial_er_asm
.balign 4
.Ler_damp: .word 0x3ea66666     // 0.325f
.Ler_near: .word 0x3f266666     // 0.65f
.Ler_far:  .word 0x3eb33333     // 0.35f

#endif

// void sp1_spatial_pinna_asm(float *pq_st, const float *pq_k, const float *lr_buf,
//                            const float *sub_buf, float *dst, uint32_t pairs)
// 2-batched stereo l/r-interleaved b0 == 1.0f pinna cascade
.section .ramfunc.sp1_spatial_pinna_asm, "ax", %progbits
.align 2
.thumb_func
.global sp1_spatial_pinna_asm
.type sp1_spatial_pinna_asm, %function
sp1_spatial_pinna_asm:
    push    {r4, r5, lr}
    vpush   {s16-s31}
    ldr     r4, [sp, #76]
    ldr     r5, [sp, #80]
    cmp     r5, #0
    beq     .Lpin_done
    vldmia  r1, {s0-s9}         // ad1, ad2, aa1, aa2, bd1, bd2, ba1, ba2, trim, trim_p
    vldmia  r0, {s10-s17}       // l0.s1..r1.s2
.Lpin_loop:
    vldmia  r2!, {s18, s19, s20, s21}
    vldmia  r3!, {s22, s23}
    vmul.f32 s22, s22, s8
    vmul.f32 s23, s23, s8
    BQ1_B0ONE_STEREO s18, s19, s24, s25, s10, s11, s14, s15, s0, s1, s2, s3, s28, s29, s30, s31
    BQ1_B0ONE_STEREO s24, s25, s18, s19, s12, s13, s16, s17, s4, s5, s6, s7, s28, s29, s30, s31
    vmul.f32 s24, s18, s9
    vmul.f32 s25, s19, s9
    vadd.f32 s24, s24, s22
    vadd.f32 s25, s25, s22
    BQ1_B0ONE_STEREO s20, s21, s26, s27, s10, s11, s14, s15, s0, s1, s2, s3, s28, s29, s30, s31
    BQ1_B0ONE_STEREO s26, s27, s20, s21, s12, s13, s16, s17, s4, s5, s6, s7, s28, s29, s30, s31
    vmul.f32 s26, s20, s9
    vmul.f32 s27, s21, s9
    vadd.f32 s26, s26, s23
    vadd.f32 s27, s27, s23
    vstmia  r4!, {s24, s25, s26, s27}
    subs    r5, r5, #1
    bne     .Lpin_loop
    vstmia  r0, {s10-s17}
.Lpin_done:
    vpop    {s16-s31}
    pop     {r4, r5, pc}
.size sp1_spatial_pinna_asm, .-sp1_spatial_pinna_asm
