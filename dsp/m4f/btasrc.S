.syntax unified
.cpu cortex-m4
.fpu fpv4-sp-d16
.thumb

#ifndef SP1_BTASRC_TAPS
#define SP1_BTASRC_TAPS 20
#endif
#if SP1_BTASRC_TAPS == 16
.equ ROW_BYTES, 32
#elif SP1_BTASRC_TAPS == 20
.equ ROW_BYTES, 40
#else
#error "expected 16 or 20 taps"
#endif

// r0 = q15 bank, r1/r2 = planar s16 windows, r3 = run descriptor
// each window must be contiguous through the last tap; odd cursors need unaligned ldr
.section .ramfunc.sp1_btasrc_run_q15, "ax", %progbits
.balign 4
.global sp1_btasrc_run_q15
.thumb_func
.type sp1_btasrc_run_q15, %function
sp1_btasrc_run_q15:
    push    {r4-r11, lr}
    vmov    s0, s1, r1, r3
    mov     r12, r0
    ldm     r3, {r4-r8}         // fraction, step lo/hi, dst, frames
    vmov    s2, s3, r5, r6
    mov     lr, r7
    mov     r7, r4
    vmov    s4, r8
    cmp     r8, #0
    beq.w   .Ldone
    vmov.f32 s12, #1.25         // undo 0.8 coefficient scaling

    .balign 4
.Lframe:
    lsrs    r0, r7, #25
    movs    r3, #ROW_BYTES
    mla     r0, r0, r3, r12
    lsls    r3, r7, #7
    lsrs    r3, r3, #1
    vmov    s7, r3
    vcvt.f32.s32 s7, s7, #31
    movs    r3, #0
    mov     r8, r3
    mov     r9, r3
    mov     r10, r3
    mov     r11, r3

    // low registers keep all four loads per tap pair in narrow encodings
    .set offset, 0
    .rept ROW_BYTES / 4
    ldr     r3, [r1, #offset]
    ldr     r4, [r2, #offset]
    ldr     r5, [r0, #offset]
    ldr     r6, [r0, #(offset + ROW_BYTES)]
    smlad   r8, r3, r5, r8
    smlad   r9, r4, r5, r9
    smlad   r10, r3, r6, r10
    smlad   r11, r4, r6, r11
    .set offset, offset + 4
    .endr

    vmov    s8, s9, r8, r9
    vmov    s10, s11, r10, r11
    vcvt.f32.s32 s8, s8, #30
    vcvt.f32.s32 s9, s9, #30
    vcvt.f32.s32 s10, s10, #30
    vcvt.f32.s32 s11, s11, #30
    vsub.f32 s10, s10, s8
    vsub.f32 s11, s11, s9
    vmul.f32 s10, s10, s7
    vmul.f32 s11, s11, s7
    vadd.f32 s8, s8, s10
    vadd.f32 s9, s9, s11
    vmul.f32 s8, s8, s12
    vmul.f32 s9, s9, s12
    vstmia  lr!, {s8, s9}
    vmov    r5, r6, s2, s3
    adds    r7, r7, r5
    adc     r6, r6, #0
    add     r1, r1, r6, lsl #1
    add     r2, r2, r6, lsl #1
    vmov    r3, s4
    subs    r3, r3, #1
    vmov    s4, r3
    bne.w   .Lframe
.Ldone:
    vmov    r0, r3, s0, s1
    str     r7, [r3]
    subs    r0, r1, r0
    lsrs    r0, r0, #1
    pop     {r4-r11, pc}
.size sp1_btasrc_run_q15, .-sp1_btasrc_run_q15
