/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <rtthread.h>
#include <metal/sys.h>

static rt_tick_t _start_tick;

void metal_time_init(void)
{
    _start_tick = rt_tick_get();
}

unsigned long long metal_get_timestamp(void)
{
    rt_tick_t now = rt_tick_get();
    return (unsigned long long)(now - _start_tick) * (1000000ULL / RT_TICK_PER_SECOND);
}
