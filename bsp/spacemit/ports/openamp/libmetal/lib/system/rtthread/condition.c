/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <metal/condition.h>
#include <metal/irq.h>
#include <rtthread.h>

void metal_generic_default_poll(void)
{
    rt_thread_yield();
}

int metal_condition_wait(struct metal_condition *cv, metal_mutex_t *m)
{
    uintptr_t tmpmptr = 0, mptr = (uintptr_t)m;
    int v;
    unsigned int flags;

    if (!cv || !m || !metal_mutex_is_acquired(m))
        return -EINVAL;

    if (!atomic_compare_exchange_strong(&cv->mptr, &tmpmptr, mptr)) {
        if (tmpmptr != mptr)
            return -EINVAL;
    }

    v = atomic_load(&cv->v);

    metal_mutex_release(m);
    do {
        flags = metal_irq_save_disable();
        if (atomic_load(&cv->v) != v) {
            metal_irq_restore_enable(flags);
            break;
        }
        metal_generic_default_poll();
        metal_irq_restore_enable(flags);
    } while (1);
    metal_mutex_acquire(m);
    return 0;
}
