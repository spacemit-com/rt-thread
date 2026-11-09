/* SPDX-License-Identifier: Apache-2.0 */
#include <rtthread.h>
#include "rt_hrtimer_internal.h"

#define CLOCK_TIME_NSEC_PER_SEC (1000000000ULL)

struct rt_hrtimer rt_tick_hrtimer;

static void tick_callback(void *parameter)
{
    RT_UNUSED(parameter);
    rt_tick_increase();
}

rt_err_t rt_tick_hrtimer_init(void)
{
    rt_uint64_t period_ns = CLOCK_TIME_NSEC_PER_SEC / RT_TICK_PER_SECOND;

    if (period_ns == 0)
        period_ns = 1;
    rt_hrtimer_init(&rt_tick_hrtimer, "rt_tick", RT_HRTIMER_FLAG_PINNED |
                    RT_HRTIMER_FLAG_PERIODIC, tick_callback, RT_NULL);
    rt_hrtimer_set_target_cpu(&rt_tick_hrtimer, 0);
    return rt_hrtimer_start(&rt_tick_hrtimer, period_ns);
}
