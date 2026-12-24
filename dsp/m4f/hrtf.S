.syntax unified
.cpu cortex-m4
.fpu fpv4-sp-d16
.thumb

// 48 khz atmos hrtf, center/lfe, and presence kernels
// f32 variants stay in flash (live usb audio uses i16/i24)

#include "bqmac.inc"

.equ OFF_PAIR_ITD, 40
.equ ITD_BYTES,    512

// stereo general biquad (l/r interleaved)
.macro BQ1_STEREO s_xl, s_xr, s_yl, s_yr, s_s1l, s_s2l, s_s1r, s_s2r, s_b0, s_b1, s_b2, s_a1, s_a2, s_t0l, s_t0r, s_t1l, s_t1r
    vmul.f32 \s_yl,  \s_xl,  \s_b0
    vmul.f32 \s_yr,  \s_xr,  \s_b0
    vadd.f32 \s_yl,  \s_yl,  \s_s1l
    vadd.f32 \s_yr,  \s_yr,  \s_s1r
    vmul.f32 \s_t0l, \s_xl,  \s_b1
    vmul.f32 \s_t0r, \s_xr,  \s_b1
    vmul.f32 \s_t1l, \s_s1l, \s_a2
    vmul.f32 \s_t1r, \s_s1r, \s_a2
    vmul.f32 \s_s1l, \s_s1l, \s_a1
    vmul.f32 \s_s1r, \s_s1r, \s_a1
    vadd.f32 \s_s1l, \s_s1l, \s_t0l
    vadd.f32 \s_s1r, \s_s1r, \s_t0r
    vadd.f32 \s_s1l, \s_s1l, \s_s2l
    vadd.f32 \s_s1r, \s_s1r, \s_s2r
    vmul.f32 \s_t0l, \s_xl,  \s_b2
    vmul.f32 \s_t0r, \s_xr,  \s_b2
    vadd.f32 \s_s2l, \s_t1l, \s_t0l
    vadd.f32 \s_s2r, \s_t1r, \s_t0r
.endm

// fmt: 0=f32, 1=i16, 2=i24 (byte stride in r12)
.macro LOAD_PAIR fmt
.if \fmt == 1
    ldr     r1, [r4], #16
    lsrs    r3, r1, #16
    vmov    s24, s25, r1, r3
    vcvt.f32.s16 s24, s24, #15
    vcvt.f32.s16 s25, s25, #15
.elseif \fmt == 2
    ldr     r1, [r4]
    ldr     r3, [r4, #2]
    lsls    r1, r1, #8
    bic     r3, r3, #0xff
    vmov    s24, s25, r1, r3
    vcvt.f32.s32 s24, s24, #31
    vcvt.f32.s32 s25, s25, #31
    add.w   r4, r4, r12
.else
    vldmia  r4, {s24, s25}
    add     r4, r4, #32
.endif
.endm

// one-frame hrtf stereo step; outputs in s24/s25
// itd cursors never wrap inside a run, the cross path is a leaky integrator with gain folded in
.macro HRTF_FRAME_48 fmt, has_hf
    LOAD_PAIR \fmt
    vmul.f32 s26, s24, s11
    vmul.f32 s27, s25, s11
    vmul.f32 s22, s22, s10
    vmul.f32 s23, s23, s10
.if \has_hf
    vmul.f32 s30, s24, s12
    vmul.f32 s31, s25, s12
.endif
    vadd.f32 s22, s22, s26
    vadd.f32 s23, s23, s27
.if \has_hf
    vadd.f32 s26, s22, s30
    vadd.f32 s27, s23, s31
    vstmia  r5!, {s26, s27}
.else
    vstmia  r5!, {s22, s23}
.endif
    BQ1_STEREO       s24, s25, s26, s27, s14, s15, s18, s19, s0, s1, s2, s3, s4, s28, s29, s30, s31
    BQ1_B0ONE_STEREO s26, s27, s24, s25, s16, s17, s20, s21, s6, s7, s8, s9, s28, s29, s30, s31
    vldmia  r6!, {s30, s31}
    vadd.f32 s24, s24, s31
    vadd.f32 s25, s25, s30
.endm

// hrtf entry: per-func section
// the pair with a direct cross term (front, gh != 0) opens the mix, all others accumulate
.macro HRTF_ENTRY_48 name, fmt, is_ram
.if \is_ram
.section .ramfunc.\name, "ax", %progbits
.else
.section .text.\name, "ax", %progbits
.endif
.align 2
.thumb_func
.global \name
.type \name, %function
\name:
    push    {r4-r11, lr}
    vpush   {s16-s31}
    mov     r4, r2
    ldm     r3, {r7, r8, r9, r11, r12}  // lr, send, wr, n, byte stride
    vldmia  r1, {s0-s13}        // cfg: ab0..aa2 bb0..ba2 lp_a lp_b gh send_w
    vldmia  r0, {s14-s23}       // left[2], right[2], lp_l, lp_r
    ldr     r3, [r1, #56]       // delay
    add     lr, r0, #OFF_PAIR_ITD
    add     r5, lr, r9, lsl #3
    sub     r6, r9, r3
    and     r6, r6, #63
    add     r6, lr, r6, lsl #3
    add     r10, lr, #ITD_BYTES
    .balign 4
10: // frames until either itd cursor wraps
    cmp     r11, #0
    beq.w   99f
    sub     r2, r10, r5
    sub     r3, r10, r6
    cmp     r2, r3
    it      hi
    movhi   r2, r3
    lsrs    r2, r2, #3
    cmp     r2, r11
    it      hi
    movhi   r2, r11
    sub     r11, r11, r2
    vcmp.f32 s12, #0.0
    vmrs    APSR_nzcv, fpscr
    beq     30f
    .balign 4
20:
    HRTF_FRAME_48 \fmt, 1
    vmul.f32 s28, s24, s13
    vmul.f32 s29, s25, s13
    vstmia  r7!, {s24, s25}
    subs    r2, r2, #1
    vstmia  r8!, {s28, s29}
    bne.w   20b
    b       40f
    .balign 4
30:
    HRTF_FRAME_48 \fmt, 0
    vldmia  r7, {s26, s27}
    vmul.f32 s28, s24, s13
    vmul.f32 s29, s25, s13
    vldmia  r8, {s30, s31}
    vadd.f32 s26, s26, s24
    vadd.f32 s27, s27, s25
    vadd.f32 s30, s30, s28
    vadd.f32 s31, s31, s29
    vstmia  r7!, {s26, s27}
    subs    r2, r2, #1
    vstmia  r8!, {s30, s31}
    bne.w   30b
40:
    cmp     r5, r10
    it      eq
    subeq   r5, r10, #ITD_BYTES
    cmp     r6, r10
    it      eq
    subeq   r6, r10, #ITD_BYTES
    b       10b
99:
    vstmia  r0, {s14-s23}
    vpop    {s16-s31}
    pop     {r4-r11, pc}
.size \name, .-\name
.endm

    HRTF_ENTRY_48 sp1_hrtf_pair_i16_asm, 1, 1
    HRTF_ENTRY_48 sp1_hrtf_pair_i24_asm, 2, 1
    HRTF_ENTRY_48 sp1_hrtf_pair_f32_asm, 0, 0

// sp1_atmos_clfe_{i16,i24,f32}_asm(bq_lfe, fc_k, lfe_k, in, lr, send, lf_buf, send_fc, lfe_cur, frames, stride)
// interleaves fc stage0, lfe bw, and fc stage1
.macro CLFE_FRAME_48 fmt
    LOAD_PAIR \fmt
    vmul.f32 s26, s24, s0       // fc0: b0*x
    vmul.f32 s29, s25, s10      // lf:  b0*x
    vadd.f32 s26, s26, s19      // fc0: y0
    vadd.f32 s28, s29, s17      // lf:  y
    vmul.f32 s30, s24, s1       // fc0: b1*x
    vmul.f32 s11, s28, s13      // lf:  a1*y
    vmul.f32 s12, s19, s4       // fc0: a2*s1
    vadd.f32 s17, s29, s29      // lf:  2*d0
    vmul.f32 s19, s19, s3       // fc0: a1*s1
    vadd.f32 s17, s17, s11      // lf:  2*d0 + a1*y
    vmul.f32 s11, s28, s14      // lf:  a2*y
    vadd.f32 s19, s19, s30      // fc0: a1*s1 + b1*x
    vadd.f32 s17, s17, s18      // lf:  s1'
    vadd.f32 s19, s19, s20      // fc0: s1'
    vadd.f32 s18, s29, s11      // lf:  s2'
    vmul.f32 s30, s24, s2       // fc0: b2*x
    vadd.f32 s27, s26, s21      // fc1: y
    vmul.f32 s28, s28, s23      // lf *= lfe_cur
    vadd.f32 s20, s12, s30      // fc0: s2'
    vmul.f32 s29, s26, s6       // fc1: b1*y0
    vstmia  r7!, {s28}         // lf_buf[i]
    vmul.f32 s30, s21, s9       // fc1: a2*s1
    vmul.f32 s21, s21, s8       // fc1: a1*s1
    vmul.f32 s11, s26, s7       // fc1: b2*y0
    vadd.f32 s21, s21, s29      // fc1: a1*s1 + b1*y0
    vmul.f32 s28, s27, s31      // fc_send = fc * send_fc (interleaved before s21/s22!)
    vadd.f32 s21, s21, s22      // fc1: s1' (reads old s22)
    vadd.f32 s22, s30, s11      // fc1: s2'
    vldmia  r5, {s29, s30}
    vldmia  r6, {s15, s16}
    vadd.f32 s29, s29, s27
    vadd.f32 s30, s30, s27
    vadd.f32 s15, s15, s28
    vadd.f32 s16, s16, s28
    vstmia  r5!, {s29, s30}
    vstmia  r6!, {s15, s16}
.endm

.macro CLFE_FUNC name, fmt, is_ram
.if \is_ram
.section .ramfunc.\name, "ax", %progbits
.else
.section .text.\name, "ax", %progbits
.endif
.align 2
.thumb_func
.global \name
.type \name, %function
\name:
    ldr     r12, [sp, #12]
    cmp     r12, #0
    beq.w   9f
    push    {r4-r11, lr}
    vpush   {s16-s31}
    ldr     r5, [sp, #100]      // lr
    ldr     r6, [sp, #104]      // send (48 khz stereo)
    ldr     r7, [sp, #108]      // lf_buf
    mov     r8, r12             // frames
    ldr     r12, [sp, #116]     // stride (i24)
.if \fmt == 1
    add     r4, r3, #4
.elseif \fmt == 2
    add     r4, r3, #6
.else
    add     r4, r3, #8
.endif
    vmov.f32 s31, s0            // send_fc
    vmov.f32 s23, s1            // lfe_cur
    vldmia  r1, {s0-s9}
    vldmia  r2, {s10-s14}
    vldmia  r0, {s17-s22}
    .balign 4
1:
    CLFE_FRAME_48 \fmt
    subs    r8, r8, #1
    bne.w   1b
    vstmia  r0, {s17-s22}
    vpop    {s16-s31}
    pop     {r4-r11, pc}
9:
    bx      lr
.size \name, .-\name
.endm

    CLFE_FUNC sp1_atmos_clfe_i16_asm, 1, 1
    CLFE_FUNC sp1_atmos_clfe_i24_asm, 2, 1
    CLFE_FUNC sp1_atmos_clfe_f32_asm, 0, 0

// sp1_atmos_post_asm(pres_st, pres_k, lr, lf_buf, n)
// stereo l/r-interleaved b0 == 1.0f pres cascade
.section .ramfunc.sp1_atmos_post_asm, "ax", %progbits
.align 2
.thumb_func
.global sp1_atmos_post_asm
.type sp1_atmos_post_asm, %function
sp1_atmos_post_asm:
    ldr     r12, [sp]
    cmp     r12, #0
    beq.w   .Lpost_ret
    push    {r4, lr}
    vpush   {s16-s31}
    mov     r4, r12
    vldmia  r1, {s0-s9}
    vldmia  r0, {s10-s17}
    lsrs    r12, r4, #1
    beq     .Lpost_tail
    .balign 4
.Lpost_loop2:
    vldmia  r2, {s18, s19, s20, s21}
    vldmia  r3!, {s22, s23}
    BQ1_B0ONE_STEREO s18, s19, s24, s25, s10, s11, s14, s15, s1, s2, s3, s4, s28, s29, s30, s31
    BQ1_B0ONE_STEREO s24, s25, s18, s19, s12, s13, s16, s17, s6, s7, s8, s9, s28, s29, s30, s31
    vadd.f32 s24, s18, s22
    vadd.f32 s25, s19, s22
    BQ1_B0ONE_STEREO s20, s21, s26, s27, s10, s11, s14, s15, s1, s2, s3, s4, s28, s29, s30, s31
    BQ1_B0ONE_STEREO s26, s27, s20, s21, s12, s13, s16, s17, s6, s7, s8, s9, s28, s29, s30, s31
    vadd.f32 s26, s20, s23
    vadd.f32 s27, s21, s23
    vstmia  r2!, {s24, s25, s26, s27}
    subs    r12, r12, #1
    bne     .Lpost_loop2
.Lpost_tail:
    tst     r4, #1
    beq     .Lpost_done
    vldmia  r2, {s24, s25}
    vldmia  r3!, {s22}
    BQ1_B0ONE_STEREO s24, s25, s26, s27, s10, s11, s14, s15, s1, s2, s3, s4, s28, s29, s30, s31
    BQ1_B0ONE_STEREO s26, s27, s24, s25, s12, s13, s16, s17, s6, s7, s8, s9, s28, s29, s30, s31
    vadd.f32 s24, s24, s22
    vadd.f32 s25, s25, s22
    vstmia  r2!, {s24, s25}
.Lpost_done:
    vstmia  r0, {s10-s17}
    vpop    {s16-s31}
    pop     {r4, pc}
.Lpost_ret:
    bx      lr
.size sp1_atmos_post_asm, .-sp1_atmos_post_asm
