/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 Spinlock Implementation
 *
 * Based on ticket lock algorithm, same as virt64 implementation.
 * Uses RISC-V AMO (Atomic Memory Operations) instructions.
 */

#include <rthw.h>
#include <rtthread.h>

#ifdef RT_USING_SMP

/*
 * Spinlock data structure (defined in libcpu/risc-v/common64/cpuport.h):
 *
 * typedef union {
 *     unsigned long slock;           // Combined 64-bit view
 *     struct __arch_tickets {
 *         unsigned short owner;      // Low 16 bits: current ticket holder
 *         unsigned short next;       // High 16 bits: next ticket to allocate
 *     } tickets;
 * } rt_hw_spinlock_t;
 */

void rt_hw_spin_lock_init(rt_hw_spinlock_t *lock)
{
    lock->slock = 0;  // owner=0, next=0
}

void rt_hw_spin_lock(rt_hw_spinlock_t *lock)
{
    /*
     * Ticket lock algorithm:
     * 1. Atomically increment "next" field (high 16 bits) to get our ticket
     * 2. Spin-wait until "owner" field (low 16 bits) equals our ticket
     * 3. Enter critical section
     *
     * Memory layout (64-bit):
     *   bits 63-16: next (ticket allocator)
     *   bits 15-0:  owner (current holder)
     */
    rt_atomic_t prev;
    rt_atomic_t ticket;
    rt_atomic_t owner;

    /* Step 1: Atomically allocate a ticket by adding (1 << 16) to slock
     * prev holds the old value before addition
     */
    prev = rt_hw_atomic_add((volatile rt_atomic_t *)&lock->slock, (rt_atomic_t)(1UL << 16));
    ticket = (prev >> 16) & 0xffffUL;  // Extract old "next" value as our ticket

    /* Step 2: Spin-wait until owner == ticket */
    for (;;)
    {
        owner = rt_hw_atomic_load((volatile rt_atomic_t *)&lock->slock) & 0xffffUL;
        if (owner == ticket)
            break;  // Our turn!

        /*
         * TODO: Use WFI (Wait For Interrupt) to reduce power consumption
         * while spinning. This is safe because cache coherence will wake
         * us when owner changes.
         */
    }

    /* Step 3: Memory barrier to ensure critical section operations
     * are ordered after lock acquisition
     */
    __asm__ volatile("fence rw, rw" ::: "memory");
}

void rt_hw_spin_unlock(rt_hw_spinlock_t *lock)
{
    /* Step 1: Memory barrier to ensure critical section operations
     * complete before lock release
     */
    __asm__ volatile("fence rw, rw" ::: "memory");

    /* Step 2: Increment owner (low 16 bits) to hand over lock to next ticket
     *
     * Special case: If owner == 0xffff, it will overflow into bit 16 (next field).
     * We must clear owner atomically instead of incrementing.
     */
    rt_atomic_t current = rt_hw_atomic_load((volatile rt_atomic_t *)&lock->slock);

    if ((current & 0xffffUL) == 0xffffUL)
    {
        /* Owner would overflow - atomically clear low 16 bits, keep high 16 bits */
        rt_hw_atomic_and((volatile rt_atomic_t *)&lock->slock, (rt_atomic_t)0xffff0000UL);
    }
    else
    {
        /* Normal case: atomically increment owner (low 16 bits) */
        rt_hw_atomic_add((volatile rt_atomic_t *)&lock->slock, (rt_atomic_t)1UL);
    }
}

#endif /* RT_USING_SMP */
