/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <metal/sys.h>
#include <rtthread.h>

/*
 * SMP-safe: rt_hw_interrupt_disable only gates the local hart.
 * A spinlock is required so concurrent harts don't race on
 * libmetal's global IRQ handler table.
 */
static struct rt_spinlock _metal_irq_lock = RT_SPINLOCK_INIT;

void sys_irq_restore_enable(unsigned int flags)
{
    rt_spin_unlock_irqrestore(&_metal_irq_lock, (rt_base_t)flags);
}

unsigned int sys_irq_save_disable(void)
{
    return (unsigned int)rt_spin_lock_irqsave(&_metal_irq_lock);
}

void sys_irq_enable(unsigned int vector)
{
    (void)vector;
}

void sys_irq_disable(unsigned int vector)
{
    (void)vector;
}
