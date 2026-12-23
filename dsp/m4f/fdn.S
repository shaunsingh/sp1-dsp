.syntax unified
.cpu cortex-m4
.fpu fpv4-sp-d16
.thumb

// sp1_fdn_run_asm(st, cfg, send, lr, frames)
// 48 khz 4x4 orthogonal hadamard (0.5 * h4), lr += wet * readout
// inject: il -> (d0, +d3), ir -> (d1, -d2); readout: l = v0 + v3, r = v1 + v2

.equ FDN_D0, 353
.equ FDN_D1, 509
.equ FDN_D2, 733
.equ FDN_D3, 1051
.equ OFF_M0, 16
.equ OFF_D0, 32
.equ OFF_D1, (OFF_D0 + FDN_D0 * 4)
.equ OFF_D2, (OFF_D1 + FDN_D1 * 4)
.equ OFF_D3, (OFF_D2 + FDN_D2 * 4)

// v0..v3 enter as delay outputs and leave as delay inputs
.macro FDN_CORE v0, v1, v2, v3, il, ir
    vmul.f32 s6, s6, s4
    vmul.f32 s7, s7, s4
    vmul.f32 s8, s8, s4
    vmul.f32 s9, s9, s4
    vadd.f32 s6, s6, \v0        // m0
    vadd.f32 s7, s7, \v1        // m1
    vadd.f32 s8, s8, \v2        // m2
    vadd.f32 s9, s9, \v3        // m3
    vadd.f32 s18, s6, s9        // t0 = m0 + m3
    vadd.f32 s19, s7, s8        // t1 = m1 + m2
    vsub.f32 s20, s6, s9        // t3 = m0 - m3
    vsub.f32 s21, s7, s8        // t2 = m1 - m2
    vadd.f32 \v0, s18, s19
    vsub.f32 \v1, s18, s19
    vadd.f32 \v2, s20, s21
    vsub.f32 \v3, s20, s21
    vmul.f32 \v0, \v0, s0
    vmul.f32 \v1, \v1, s1
    vmul.f32 \v2, \v2, s2
    vmul.f32 \v3, \v3, s3
    vadd.f32 \v0, \v0, \il
    vadd.f32 \v1, \v1, \ir
    vsub.f32 \v2, \v2, \ir
    vadd.f32 \v3, \v3, \il
.endm

.section .ramfunc.sp1_fdn_run_asm, "ax", %progbits
.align 2
.thumb_func
.global sp1_fdn_run_asm
.type sp1_fdn_run_asm, %function
sp1_fdn_run_asm:
    ldr     r12, [sp]
    cmp     r12, #0
    beq.w   .Lret
    push    {r4-r11, lr}
    vpush   {s16-s31}
    mov     r4, r12
    vldmia  r1, {s0-s5}         // g0..g3 keep wet
    add     r12, r0, #OFF_M0
    vldmia  r12, {s6-s9}        // m0..m3

.Louter:
    ldmia   r0, {r6-r9}
    mov     r5, r4
    movw    r10, #FDN_D0
    sub     r10, r10, r6
    cmp     r5, r10
    it      hi
    movhi   r5, r10
    movw    r10, #FDN_D1
    sub     r10, r10, r7
    cmp     r5, r10
    it      hi
    movhi   r5, r10
    movw    r10, #FDN_D2
    sub     r10, r10, r8
    cmp     r5, r10
    it      hi
    movhi   r5, r10
    movw    r10, #FDN_D3
    sub     r10, r10, r9
    cmp     r5, r10
    it      hi
    movhi   r5, r10

    add     r10, r6, r5
    movw    r12, #FDN_D0
    cmp     r10, r12
    it      eq
    moveq   r10, #0
    str     r10, [r0, #0]
    add     r10, r7, r5
    movw    r12, #FDN_D1
    cmp     r10, r12
    it      eq
    moveq   r10, #0
    str     r10, [r0, #4]
    add     r10, r8, r5
    movw    r12, #FDN_D2
    cmp     r10, r12
    it      eq
    moveq   r10, #0
    str     r10, [r0, #8]
    add     r10, r9, r5
    movw    r12, #FDN_D3
    cmp     r10, r12
    it      eq
    moveq   r10, #0
    str     r10, [r0, #12]

    movw    r10, #OFF_D0
    add     r10, r0, r10
    add     r6, r10, r6, lsl #2
    movw    r10, #OFF_D1
    add     r10, r0, r10
    add     r7, r10, r7, lsl #2
    movw    r10, #OFF_D2
    add     r10, r0, r10
    add     r8, r10, r8, lsl #2
    movw    r10, #OFF_D3
    add     r10, r0, r10
    add     r9, r10, r9, lsl #2

    sub     r4, r4, r5
    lsrs    r12, r5, #1
    beq     .Lsingle
.Lpair:
    vldmia  r6, {s10, s11}
    vldmia  r7, {s12, s13}
    vldmia  r8, {s14, s15}
    vldmia  r9, {s16, s17}
    vadd.f32 s18, s10, s16
    vadd.f32 s19, s12, s14
    vadd.f32 s20, s11, s17
    vadd.f32 s21, s13, s15
    vldmia  r3, {s22-s25}
    vmul.f32 s18, s18, s5
    vmul.f32 s19, s19, s5
    vmul.f32 s20, s20, s5
    vmul.f32 s21, s21, s5
    vadd.f32 s22, s22, s18
    vadd.f32 s23, s23, s19
    vadd.f32 s24, s24, s20
    vadd.f32 s25, s25, s21
    vldmia  r2!, {s26-s29}
    vstmia  r3!, {s22-s25}
    FDN_CORE s10, s12, s14, s16, s26, s27
    FDN_CORE s11, s13, s15, s17, s28, s29
    subs    r12, r12, #1
    vstmia  r6!, {s10, s11}
    vstmia  r7!, {s12, s13}
    vstmia  r8!, {s14, s15}
    vstmia  r9!, {s16, s17}
    bne     .Lpair
.Lsingle:
    tst     r5, #1
    beq     .Lnext
    vldr    s10, [r6]
    vldr    s12, [r7]
    vldr    s14, [r8]
    vldr    s16, [r9]
    vadd.f32 s18, s10, s16
    vadd.f32 s19, s12, s14
    vldmia  r3, {s22, s23}
    vmul.f32 s18, s18, s5
    vmul.f32 s19, s19, s5
    vldmia  r2!, {s26, s27}
    vadd.f32 s22, s22, s18
    vadd.f32 s23, s23, s19
    vstmia  r3!, {s22, s23}
    FDN_CORE s10, s12, s14, s16, s26, s27
    vstr    s10, [r6]
    vstr    s12, [r7]
    vstr    s14, [r8]
    vstr    s16, [r9]
.Lnext:
    cmp     r4, #0
    bne.w   .Louter

.Ldone:
    add     r12, r0, #OFF_M0
    vstmia  r12, {s6-s9}
    vpop    {s16-s31}
    pop     {r4-r11, pc}
.Lret:
    bx      lr
.size sp1_fdn_run_asm, .-sp1_fdn_run_asm
