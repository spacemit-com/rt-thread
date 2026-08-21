/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 Cache Management Operations
 *
 * Based on Linux RISC-V CBO implementation:
 *   arch/riscv/mm/cacheflush.c
 *   arch/riscv/include/asm/cacheflush.h
 *
 * K3 supports RISC-V Zicbom extension (Cache Block Operations):
 *   - cbo.clean: write back dirty cache lines to next level
 *   - cbo.flush: write back dirty lines and invalidate
 *   - cbo.inval: invalidate cache lines (no dirty data allowed)
 *   - fence.i: synchronize instruction cache
 *
 * Cache coherence model:
 *   - K3 has hardware cache coherence between CPUs (MOESI protocol)
 *   - CBO operations only affect the current hart
 *   - No need for IPI-based cross-CPU cache operations for coherence
 *   - But need CBO for DMA and instruction cache synchronization
 */

#include <rthw.h>
#include <rtdef.h>
#include <board.h>
#include <riscv.h>
#include <cache.h>

/* Compiler hint macros (from Linux kernel) */
#ifndef likely
#define likely(x)   __builtin_expect(!!(x), 1)
#endif
#ifndef unlikely
#define unlikely(x) __builtin_expect(!!(x), 0)
#endif

/* K3 L1 cache line size: 64 bytes (from hardware spec) */
#define RISCV_CBOM_BLOCK_SIZE   64UL

/*
 * RISC-V CBO (Cache Block Operations) instructions (Zicbom extension)
 *
 * These operate on naturally-aligned cache blocks. The address operand
 * is rounded down to a cache block boundary by the hardware.
 *
 * Workaround: Some toolchains' assemblers don't recognize CBO mnemonics.
 * We use .insn format to encode the instructions directly.
 *
 * CBO instruction encoding (from RISC-V ISA spec):
 *   cbo.clean rs1  -> .insn i SYSTEM, 0, x0, rs1, 0x001
 *   cbo.flush rs1  -> .insn i SYSTEM, 0, x0, rs1, 0x002
 *   cbo.inval rs1  -> .insn i SYSTEM, 0, x0, rs1, 0x000
 *   cbo.zero rs1   -> .insn i SYSTEM, 0, x0, rs1, 0x004
 *
 * SYSTEM opcode = 0x0F (0b0001111)
 */

static inline void cbo_clean(unsigned long addr)
{
    __asm__ volatile(
        ".insn i 0x0F, 0, x0, %0, 0x001\n"
        : : "r"(addr) : "memory");
}

static inline void cbo_flush(unsigned long addr)
{
    __asm__ volatile(
        ".insn i 0x0F, 0, x0, %0, 0x002\n"
        : : "r"(addr) : "memory");
}

static inline void cbo_inval(unsigned long addr)
{
    __asm__ volatile(
        ".insn i 0x0F, 0, x0, %0, 0x000\n"
        : : "r"(addr) : "memory");
}

static inline void cbo_zero(unsigned long addr)
{
    /* cbo.zero is part of Zicboz extension, may not be available */
    __asm__ volatile(
        ".insn i 0x0F, 0, x0, %0, 0x004\n"
        : : "r"(addr) : "memory");
}

/*
 * Linux-style cache operation helpers
 * Reference: arch/riscv/mm/cacheflush.c
 */

static inline unsigned long get_cache_line_size(void)
{
    return RISCV_CBOM_BLOCK_SIZE;
}

static inline unsigned long get_cache_block_mask(void)
{
    return ~(get_cache_line_size() - 1);
}

/*
 * Perform a CBO operation on a range of addresses [start, end)
 * The range is automatically aligned to cache block boundaries
 */
static void __cache_op_range(unsigned long start, unsigned long end,
                             void (*op)(unsigned long))
{
    unsigned long line_size = get_cache_line_size();
    unsigned long addr;

    if (unlikely(start >= end))
        return;

    /*
     * Align start down to cache block boundary.
     * Linux does this to ensure we don't miss any partial blocks.
     */
    addr = start & get_cache_block_mask();

    /*
     * Apply operation to each cache block in the range.
     * The hardware will round each address down to block boundary,
     * but we iterate explicitly for clarity and efficiency.
     */
    for (; addr < end; addr += line_size)
        op(addr);

    /*
     * Ensure all CBO operations complete before returning.
     * Linux uses fence rw,rw for this.
     */
    __asm__ volatile("fence rw, rw" : : : "memory");
}

/* ------------------------------------------------------------------ */
/* Cache line size queries                                            */
/* ------------------------------------------------------------------ */

rt_inline rt_uint32_t rt_cpu_icache_line_size(void)
{
    return get_cache_line_size();
}

rt_inline rt_uint32_t rt_cpu_dcache_line_size(void)
{
    return get_cache_line_size();
}

/* ------------------------------------------------------------------ */
/* D-Cache operations                                                 */
/* Reference: Linux arch/riscv/mm/cacheflush.c                        */
/* ------------------------------------------------------------------ */

/*
 * rt_hw_cpu_dcache_clean_local - Write back dirty cache lines
 *
 * Use before DMA TX: ensures device sees latest data
 */
void rt_hw_cpu_dcache_clean_local(void *addr, int size)
{
    if (size <= 0)
        return;

    __cache_op_range((unsigned long)addr,
                     (unsigned long)addr + size,
                     cbo_clean);
}

/*
 * rt_hw_cpu_dcache_invalidate_local - Invalidate cache lines
 *
 * Use after DMA RX: ensures CPU reads fresh data from memory
 *
 * IMPORTANT: The range must be aligned to cache line boundaries,
 * or there's a risk of data loss if dirty lines are invalidated.
 * Linux handles this by:
 * 1. Cleaning partial lines at start/end
 * 2. Invalidating fully-covered lines in the middle
 */
void rt_hw_cpu_dcache_invalidate_local(void *addr, int size)
{
    unsigned long start = (unsigned long)addr;
    unsigned long end = start + size;
    unsigned long line_size = get_cache_line_size();
    unsigned long aligned_start, aligned_end;

    if (size <= 0)
        return;

    /*
     * Linux-style safe invalidation:
     * If range is not cache-line-aligned, clean the partial blocks
     * at both ends to avoid losing dirty data, then invalidate the
     * fully-covered blocks in the middle.
     */
    aligned_start = (start + line_size - 1) & get_cache_block_mask();
    aligned_end = end & get_cache_block_mask();

    /* Clean partial block at start */
    if (start < aligned_start) {
        cbo_flush(start);
    }

    /* Clean partial block at end */
    if (end > aligned_end && aligned_end > aligned_start) {
        cbo_flush(aligned_end);
    }

    /* Invalidate fully-covered blocks */
    if (aligned_start < aligned_end) {
        __cache_op_range(aligned_start, aligned_end, cbo_inval);
    }

    __asm__ volatile("fence rw, rw" : : : "memory");
}

/*
 * rt_hw_cpu_dcache_clean_and_invalidate_local - Flush cache lines
 *
 * Write back and invalidate. This is always safe.
 */
void rt_hw_cpu_dcache_clean_and_invalidate_local(void *addr, int size)
{
    if (size <= 0)
        return;

    __cache_op_range((unsigned long)addr,
                     (unsigned long)addr + size,
                     cbo_flush);
}

/*
 * Global cache operations
 *
 * K3 has hardware cache coherence, so no IPI needed for coherence.
 * These operations only affect the current hart.
 */
void rt_hw_cpu_dcache_clean_all_local(void)
{
    /*
     * Linux doesn't provide a "clean all" operation via CBO.
     * Just use a fence to ensure ordering.
     */
    __asm__ volatile("fence rw, rw" : : : "memory");
}

void rt_hw_cpu_dcache_invalidate_all_local(void)
{
    /*
     * Cannot safely invalidate all without risking data loss.
     * Just use a fence.
     */
    __asm__ volatile("fence rw, rw" : : : "memory");
}

void rt_hw_cpu_dcache_clean_and_invalidate_all_local(void)
{
    __asm__ volatile("fence rw, rw" : : : "memory");
}

/* ------------------------------------------------------------------ */
/* I-Cache operations                                                 */
/* Reference: Linux arch/riscv/mm/cacheflush.c::flush_icache_range() */
/* ------------------------------------------------------------------ */

/*
 * rt_hw_cpu_icache_invalidate_local - Invalidate instruction cache
 *
 * Used after modifying executable code (JIT, module loading, etc.)
 *
 * Linux approach:
 * 1. Clean D-cache to ensure code changes reach memory
 * 2. fence.i to synchronize I-cache with memory
 */
void rt_hw_cpu_icache_invalidate_local(void *addr, int size)
{
    if (size <= 0)
        return;

    /*
     * Step 1: Ensure modified instructions are written back to memory
     * (in case they're still in D-cache)
     */
    rt_hw_cpu_dcache_clean_local(addr, size);

    /*
     * Step 2: Synchronize instruction cache with memory.
     * fence.i invalidates the entire I-cache on the current hart.
     * Linux always uses fence.i, never per-line I-cache invalidation.
     */
    __asm__ volatile("fence.i" : : : "memory");
}

/*
 * rt_hw_cpu_icache_invalidate_all_local - Invalidate entire I-cache
 */
void rt_hw_cpu_icache_invalidate_all_local(void)
{
    __asm__ volatile("fence.i" : : : "memory");
}

/* ------------------------------------------------------------------ */
/* Cache coherence for code modification                              */
/* Reference: Linux flush_icache_mm() / flush_icache_range()          */
/* ------------------------------------------------------------------ */

/*
 * rt_hw_sync_cache_local - Synchronize cache after code modification
 *
 * This is the function to call after modifying executable code.
 * Linux calls this flush_icache_range().
 */
void rt_hw_sync_cache_local(void *addr, int size)
{
    if (size <= 0)
        return;

    /*
     * Linux flush_icache_range() does:
     * 1. Clean D-cache (write back modified instructions)
     * 2. fence.i (synchronize I-cache)
     */
    rt_hw_cpu_dcache_clean_local(addr, size);
    __asm__ volatile("fence.i" : : : "memory");
}

/* ------------------------------------------------------------------ */
/* Cache operation wrappers                                           */
/* ------------------------------------------------------------------ */

void rt_hw_cpu_dcache_ops(int ops, void *addr, int size)
{
    switch (ops)
    {
    case RT_HW_CACHE_FLUSH:
        rt_hw_cpu_dcache_clean(addr, size);
        break;
    case RT_HW_CACHE_INVALIDATE:
        rt_hw_cpu_dcache_invalidate(addr, size);
        break;
    default:
        break;
    }
}

void rt_hw_cpu_icache_ops(int ops, void *addr, int size)
{
    if (ops == RT_HW_CACHE_INVALIDATE)
    {
        rt_hw_cpu_icache_invalidate(addr, size);
    }
}

/* ------------------------------------------------------------------ */
/* Cache status queries                                               */
/* ------------------------------------------------------------------ */

rt_base_t rt_hw_cpu_icache_status_local(void)
{
    /* K3 caches are always enabled */
    return 1;
}

rt_base_t rt_hw_cpu_dcache_status(void)
{
    /* K3 caches are always enabled */
    return 1;
}
