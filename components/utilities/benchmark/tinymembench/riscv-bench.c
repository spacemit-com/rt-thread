#include <stddef.h>
#include "asm-opt.h"
#include "riscv-asm.h"

static bench_info riscv_table[] = {
    { "RVV copy (vle64/vse64)", 0, aligned_block_copy_rvv },
    { "RVV fill (vmv.v.x/vse64)", 0, aligned_block_fill_rvv },
    { NULL, 0, NULL }
};

bench_info *riscv_benchmarks = riscv_table;
