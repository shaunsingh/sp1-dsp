.syntax unified
.thumb

// void sp1_asrc_dot_q31_asm(const int32_t *tp, const int32_t *xp, int32_t f0, int32_t out2[2])
// pipelined 1-frame dot product over 28 taps (ldmia 4-word bursts, 2 taps/iter)
.section .ramfunc.sp1_asrc_dot_q31_asm,"ax",%progbits
.align 3
.global sp1_asrc_dot_q31_asm
.thumb_func
.type sp1_asrc_dot_q31_asm, %function
sp1_asrc_dot_q31_asm:
    push    {r4-r11, lr}
    movs    r4, #0              // l0
    movs    r5, #0              // r0
    movs    lr, #14             // 28 / 2 taps
1:
    ldmia   r0!, {r6, r7, r10, r11}
    ldmia   r1!, {r8, r9}
    smmlar  r12, r7, r2, r6
    smmlar  r4, r8, r12, r4
    smmlar  r5, r9, r12, r5
    ldmia   r1!, {r8, r9}
    smmlar  r12, r11, r2, r10
    smmlar  r4, r8, r12, r4
    smmlar  r5, r9, r12, r5
    subs    lr, lr, #1
    bne     1b
    stmia   r3, {r4, r5}
    pop     {r4-r11, pc}

// uint32_t sp1_asrc_run_pairs_q31_asm(const int32_t *tp, const int32_t *xlr, float *out_lr,
//                                     int32_t f0, int32_t df, uint32_t pairs)
// one phase bin at a time: f0 and df are q31 bin fractions, df is constant per output frame
// sign bit of the running fraction flags the bin edge, returns completed pairs
// tp must be 32-b aligned so bit 4 of the row cursor marks the half-way point
// note: c1 updates incrementally from c0 (may differ by 1 lsb from direct h+dh*f1)
.section .ramfunc.sp1_asrc_run_pairs_q31_asm,"ax",%progbits
.align 3
.global sp1_asrc_run_pairs_q31_asm
.thumb_func
.type sp1_asrc_run_pairs_q31_asm, %function
sp1_asrc_run_pairs_q31_asm:
    push    {r4-r11, lr}
    vmov    s4, r2              // out_lr cursor
    mov     r2, r3              // f0
    ldr     r3, [sp, #36]       // df
    ldr     r12, [sp, #40]      // pairs
    vmov    s5, r12             // pairs left
    vmov    s6, r12
    cmp     r12, #0
    beq     .rp_done
.rp_pair:
    adds    r12, r2, r3
    bmi     .rp_done
    movs    r4, #0              // l0
    movs    r5, #0              // r0
    ldmia   r1!, {r8, r9}
    movs    r6, #0              // l1
    movs    r7, #0              // r1
.rp_taps:
    .rept 7
    ldmia   r0!, {r12, lr}      // h, dh
    ldmia   r1!, {r10, r11}     // xL[k+1], xR[k+1]
    smmlar  r12, lr, r2, r12
    smmlar  r4, r8, r12, r4
    smmlar  r5, r9, r12, r5
    smmlar  r12, lr, r3, r12
    smmlar  r6, r10, r12, r6
    smmlar  r7, r11, r12, r7
    ldmia   r0!, {r12, lr}
    ldmia   r1!, {r8, r9}
    smmlar  r12, lr, r2, r12
    smmlar  r4, r10, r12, r4
    smmlar  r5, r11, r12, r5
    smmlar  r12, lr, r3, r12
    smmlar  r6, r8, r12, r6
    smmlar  r7, r9, r12, r7
    .endr
    tst     r0, #16
    bne     .rp_taps

    vmov    s0, s1, r4, r5
    vmov    s2, s3, r6, r7
    vmov    r12, s4
    vcvt.f32.s32 s0, s0, #29
    vcvt.f32.s32 s1, s1, #29
    vcvt.f32.s32 s2, s2, #29
    vcvt.f32.s32 s3, s3, #29
    sub     r0, r0, #224
    vstmia  r12!, {s0-s3}
    vmov    s4, r12
    vmov    r12, s5
    sub     r1, r1, #216        // 29 frames read, 2 consumed
    subs    r12, r12, #1
    vmov    s5, r12
    beq     .rp_done
    add     r2, r2, r3
    adds    r2, r2, r3
    bpl     .rp_pair
.rp_done:
    vmov    r0, s6
    vmov    r1, s5
    subs    r0, r0, r1
    pop     {r4-r11, pc}
.size sp1_asrc_run_pairs_q31_asm, .-sp1_asrc_run_pairs_q31_asm

// void sp1_copy_block(void *dst, const void *src, size_t bytes)
// dst and src at least 2 byte aligned, even byte count, no overlap
// odd counts or addresses are not handled, sp1_copy asserts them in debug builds
.section .ramfunc.sp1_copy_block,"ax",%progbits
.align 3
.global sp1_copy_block
.thumb_func
.type sp1_copy_block, %function
sp1_copy_block:
    push    {r4-r10, lr}
    tst     r0, #2
    beq     1f
    cmp     r2, #2
    blo     5f
    ldrh    r3, [r1], #2
    strh    r3, [r0], #2
    subs    r2, r2, #2
1:
    tst     r1, #3
    bne     6f
    subs    r2, r2, #32
    blo     3f
2:
    ldmia   r1!, {r3-r10}
    subs    r2, r2, #32
    stmia   r0!, {r3-r10}
    bhs     2b
3:
    adds    r2, r2, #32
4:
    subs    r2, r2, #4
    itt     hs
    ldrhs   r3, [r1], #4
    strhs   r3, [r0], #4
    bhi     4b
    lsls    r2, r2, #30         // bit 1 of the residue survives the word loop
    beq     5f
    ldrh    r3, [r1]
    strh    r3, [r0]
5:
    pop     {r4-r10, pc}
6:
    subs    r2, r2, #16
    blo     8f
7:
    ldr     r3, [r1, #4]
    ldr     r4, [r1, #8]
    ldr     r5, [r1, #12]
    ldr     r12, [r1], #16
    subs    r2, r2, #16
    stmia   r0!, {r12}
    stmia   r0!, {r3-r5}
    bhs     7b
8:
    adds    r2, r2, #16
    b       4b
.size sp1_copy_block, .-sp1_copy_block
