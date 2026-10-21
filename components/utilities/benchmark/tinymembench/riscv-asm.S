/* RVV copy/fill blocks; size is in bytes. */
    .text
    .align 3

    .globl aligned_block_copy_rvv
    .type aligned_block_copy_rvv, @function
aligned_block_copy_rvv:
1:
    vsetvli t0, a2, e64, m1, ta, ma
    vle64.v v0, (a1)
    vse64.v v0, (a0)
    slli    t1, t0, 3
    add     a1, a1, t1
    add     a0, a0, t1
    sub     a2, a2, t1
    bnez    a2, 1b
    ret
    .size aligned_block_copy_rvv, .-aligned_block_copy_rvv

    .globl aligned_block_fill_rvv
    .type aligned_block_fill_rvv, @function
aligned_block_fill_rvv:
    ld      t2, 0(a1)
1:
    vsetvli t0, a2, e64, m1, ta, ma
    vmv.v.x v0, t2
    vse64.v v0, (a0)
    slli    t1, t0, 3
    add     a0, a0, t1
    sub     a2, a2, t1
    bnez    a2, 1b
    ret
    .size aligned_block_fill_rvv, .-aligned_block_fill_rvv
