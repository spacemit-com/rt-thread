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
 *   cbo.inval rs1  -> .insn i 0x0F, 0x2, x0, rs1, 0x000
 *   cbo.clean rs1  -> .insn i 0x0F, 0x2, x0, rs1, 0x001
 *   cbo.flush rs1  -> .insn i 0x0F, 0x2, x0, rs1, 0x002
 *
 * opcode = 0x0F (MISC-MEM), funct3 = 0x2 selects the CBO group.
 * With funct3 = 0 the same encoding decodes as FENCE, and with a
 * non-zero rs1 that is a reserved encoding that performs no cache
 * maintenance at all.
 */

static inline void cbo_clean(unsigned long addr)
{
    __asm__ volatile(
        ".insn i 0x0F, 0x2, x0, %0, 0x001\n"
        : : "r"(addr) : "memory");
}

static inline void cbo_flush(unsigned long addr)
{
    __asm__ volatile(
        ".insn i 0x0F, 0x2, x0, %0, 0x002\n"
        : : "r"(addr) : "memory");
}

static inline void cbo_inval(unsigned long addr)
{
    __asm__ volatile(
        ".insn i 0x0F, 0x2, x0, %0, 0x000\n"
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
 * cbo.inval discards the whole cache block, so it is only safe on
 * blocks that are fully covered by the range. A block that holds
 * bytes outside [start, end) may have dirty data belonging to its
 * neighbours, so it is flushed (clean + invalidate) instead of
 * invalidated. Linux uses the same rule in arch/riscv/mm/cacheflush.c.
 */
void rt_hw_cpu_dcache_invalidate_local(void *addr, int size)
{
    unsigned long start = (unsigned long)addr;
    unsigned long end;
    unsigned long line_size;
    unsigned long aligned_start, aligned_end;

    if (size <= 0)
        return;

    end = start + size;
    line_size = get_cache_line_size();

    /* Block containing start, and block containing end */
    aligned_start = start & get_cache_block_mask();
    aligned_end = end & get_cache_block_mask();

    /* Partial block at the start: flush it, then skip past it */
    if (start != aligned_start)
    {
        cbo_flush(aligned_start);
        aligned_start += line_size;
    }

    /* Partial block at the end: flush it */
    if (end != aligned_end && aligned_end >= aligned_start)
        cbo_flush(aligned_end);

    /* Fully covered blocks in the middle: safe to invalidate */
    __cache_op_range(aligned_start, aligned_end, cbo_inval);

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
     * RISC-V CBO has no whole-cache operation, so this cannot actually
     * write back the cache. It is a no-op beyond the ordering fence.
     */
    __asm__ volatile("fence rw, rw" : : : "memory");
}

void rt_hw_cpu_dcache_invalidate_all_local(void)
{
    /*
     * Invalidate-all is not representable with CBO, and invalidating
     * blindly would discard dirty data. This is a no-op beyond the
     * ordering fence.
     */
    __asm__ volatile("fence rw, rw" : : : "memory");
}

void rt_hw_cpu_dcache_clean_and_invalidate_all_local(void)
{
    /* No whole-cache CBO exists; see the two functions above. */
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
        /*
         * RT-Thread's FLUSH means "clean and invalidate" on other ports
         * (aarch64 uses dc civac), so map it to cbo.flush rather than
         * to a plain clean.
         */
        rt_hw_cpu_dcache_clean_and_invalidate(addr, size);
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
