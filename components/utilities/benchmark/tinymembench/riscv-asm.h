#ifndef __RISCV_ASM_H__
#define __RISCV_ASM_H__

#include "asm-opt.h"

extern bench_info *riscv_benchmarks;

void aligned_block_copy_rvv(int64_t *dst, int64_t *src, int size);
void aligned_block_fill_rvv(int64_t *dst, int64_t *src, int size);

#endif /* __RISCV_ASM_H__ */
