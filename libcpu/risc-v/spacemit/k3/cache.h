/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 Cache Management Operations Header
 */
#ifndef __CACHE_H__
#define __CACHE_H__

#include <rtdef.h>

/* ------------------------------------------------------------------ */
/* Per-CPU (local) cache operations                                  */
/* ------------------------------------------------------------------ */

void rt_hw_cpu_dcache_clean_local(void *addr, int size);
void rt_hw_cpu_dcache_invalidate_local(void *addr, int size);
void rt_hw_cpu_dcache_clean_and_invalidate_local(void *addr, int size);

void rt_hw_cpu_dcache_clean_all_local(void);
void rt_hw_cpu_dcache_invalidate_all_local(void);
void rt_hw_cpu_dcache_clean_and_invalidate_all_local(void);

void rt_hw_cpu_icache_invalidate_local(void *addr, int size);
void rt_hw_cpu_icache_invalidate_all_local(void);

/* ------------------------------------------------------------------ */
/* Global cache operations (may need cross-CPU broadcast in SMP)     */
/* ------------------------------------------------------------------ */

#define rt_hw_cpu_dcache_clean rt_hw_cpu_dcache_clean_local
#define rt_hw_cpu_dcache_invalidate rt_hw_cpu_dcache_invalidate_local
#define rt_hw_cpu_dcache_clean_and_invalidate rt_hw_cpu_dcache_clean_and_invalidate_local

#define rt_hw_cpu_dcache_clean_all rt_hw_cpu_dcache_clean_all_local
#define rt_hw_cpu_dcache_invalidate_all rt_hw_cpu_dcache_invalidate_all_local
#define rt_hw_cpu_dcache_clean_and_invalidate_all rt_hw_cpu_dcache_clean_and_invalidate_all_local

#define rt_hw_cpu_icache_invalidate rt_hw_cpu_icache_invalidate_local
#define rt_hw_cpu_icache_invalidate_all rt_hw_cpu_icache_invalidate_all_local

#define rt_hw_icache_invalidate_all rt_hw_cpu_icache_invalidate_all

/* ------------------------------------------------------------------ */
/* Memory barriers                                                    */
/* ------------------------------------------------------------------ */

/** Instruction barrier (synchronize I-cache with D-cache/memory) */
static inline void rt_hw_cpu_sync_i(void)
{
    __asm__ volatile("fence.i" : : : "memory");
}

/** Data barrier (ensure cache ops complete before proceeding) */
static inline void rt_hw_cpu_sync(void)
{
    __asm__ volatile("fence rw, rw" : : : "memory");
}

/* ------------------------------------------------------------------ */
/* Cache coherence for code modification                              */
/* ------------------------------------------------------------------ */

/**
 * @brief Synchronize cache after code modification (self-modifying code)
 *
 * This function ensures that:
 * 1. Modified code is written back from D-cache to memory
 * 2. Old instructions are invalidated from I-cache
 * 3. New instructions are visible to instruction fetch
 *
 * @param addr Start address of modified code
 * @param size Size of modified region in bytes
 */
void rt_hw_sync_cache_local(void *addr, int size);

/* ------------------------------------------------------------------ */
/* Cache operation wrappers                                           */
/* ------------------------------------------------------------------ */

void rt_hw_cpu_dcache_ops(int ops, void *addr, int size);
void rt_hw_cpu_icache_ops(int ops, void *addr, int size);

/* ------------------------------------------------------------------ */
/* Cache status queries                                               */
/* ------------------------------------------------------------------ */

rt_base_t rt_hw_cpu_icache_status_local(void);
rt_base_t rt_hw_cpu_dcache_status(void);

#endif /* __CACHE_H__ */
