/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __METAL_SLEEP__H__
#error "Include metal/sleep.h instead of metal/rtthread/sleep.h"
#endif

#ifndef __METAL_RTTHREAD_SLEEP__H__
#define __METAL_RTTHREAD_SLEEP__H__

#include <rtthread.h>

static inline int __metal_sleep_usec(unsigned int usec)
{
    rt_uint32_t ticks = (rt_uint32_t)((rt_uint64_t)usec * RT_TICK_PER_SECOND / 1000000UL);
    if (ticks == 0)
        ticks = 1;
    rt_thread_mdelay(ticks * 1000 / RT_TICK_PER_SECOND);
    return 0;
}

#endif /* __METAL_RTTHREAD_SLEEP__H__ */
