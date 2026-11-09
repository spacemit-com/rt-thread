/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtdevice.h>
#include <rthw.h>
#include <rtthread.h>
#include <drivers/clock_time.h>

#define CLOCK_TIME_NSEC_PER_SEC (1000000000ULL)

#ifdef ARCH_CPU_64BIT
#define _HRTIMER_MAX_CNT UINT64_MAX
#else
#define _HRTIMER_MAX_CNT UINT32_MAX
#endif

static void _core_timeout(void *parameter)
{
    rt_clock_hrtimer_t timer = parameter;
    timer->timeout_func(timer->parameter);
}

static rt_err_t _cnt_to_ns(unsigned long cnt, rt_uint64_t *ns)
{
    __uint128_t value;
    rt_uint64_t res = rt_clock_time_get_res_scaled();

    if (!ns || res == 0)
        return -RT_EINVAL;
    value = (__uint128_t)cnt * res;
    value /= RT_CLOCK_TIME_RESMUL;
    if (value > UINT64_MAX)
        return -RT_EINVAL;
    *ns = (rt_uint64_t)value;
    return RT_EOK;
}

void rt_clock_hrtimer_init(rt_clock_hrtimer_t timer,
                           const char *name,
                           rt_uint8_t flag,
                           void (*timeout)(void *parameter),
                           void *parameter)
{
    RT_ASSERT(timer != RT_NULL);
    RT_ASSERT(timeout != RT_NULL);

    rt_memset(timer, 0, sizeof(struct rt_clock_hrtimer));
    timer->flag = flag & ~RT_TIMER_FLAG_ACTIVATED;
    timer->timeout_func = timeout;
    timer->parameter = parameter;
    rt_strncpy(timer->name, name, RT_NAME_MAX - 1);
    rt_list_init(&timer->node);
    rt_completion_init(&timer->completion);
    rt_hrtimer_init(&timer->core, name, (flag & RT_TIMER_FLAG_PERIODIC) ?
                    RT_HRTIMER_FLAG_PERIODIC : 0, _core_timeout, timer);
}

rt_err_t rt_clock_hrtimer_start(rt_clock_hrtimer_t timer, unsigned long delay_cnt)
{
    rt_uint64_t delay_ns;

    RT_ASSERT(timer != RT_NULL);
    if (delay_cnt >= (_HRTIMER_MAX_CNT / 2) ||
        _cnt_to_ns(delay_cnt, &delay_ns) != RT_EOK)
        return -RT_EINVAL;
    timer->delay_cnt = delay_cnt;
    return rt_hrtimer_start(&timer->core, delay_ns);
}

rt_err_t rt_clock_hrtimer_stop(rt_clock_hrtimer_t timer)
{
    RT_ASSERT(timer != RT_NULL);
    return rt_hrtimer_stop(&timer->core);
}

rt_err_t rt_clock_hrtimer_control(rt_clock_hrtimer_t timer, int cmd, void *arg)
{
    rt_uint64_t old_delay;
    rt_uint64_t new_delay;
    rt_uint64_t old_delay_ns;
    rt_uint64_t new_delay_ns;
    rt_uint32_t old_flag;
    rt_uint32_t new_flag;
    void (*old_func)(void *);
    void (*new_func)(void *);
    void *old_parameter;
    void *new_parameter;
    rt_uint32_t mask = 0;
    rt_uint32_t old_core_flags;
    rt_uint32_t core_flags;
    rt_err_t rollback_err;
    rt_bool_t active;
    rt_err_t err;

    RT_ASSERT(timer != RT_NULL);
    old_delay = timer->delay_cnt;
    new_delay = old_delay;
    if (_cnt_to_ns(old_delay, &old_delay_ns) != RT_EOK)
        return -RT_EINVAL;
    new_delay_ns = old_delay_ns;
    old_flag = timer->flag;
    new_flag = old_flag;
    old_func = timer->timeout_func;
    new_func = old_func;
    old_parameter = timer->parameter;
    new_parameter = old_parameter;

    switch (cmd)
    {
    case RT_TIMER_CTRL_GET_TIME:
        *(unsigned long *)arg = timer->delay_cnt;
        return RT_EOK;
    case RT_TIMER_CTRL_SET_TIME:
        RT_ASSERT(*(unsigned long *)arg < (_HRTIMER_MAX_CNT / 2));
        new_delay = *(unsigned long *)arg;
        if (_cnt_to_ns(new_delay, &new_delay_ns) != RT_EOK)
            return -RT_EINVAL;
        mask = RT_HRTIMER_UPDATE_DELAY;
        break;
    case RT_TIMER_CTRL_SET_ONESHOT:
        new_flag &= ~RT_TIMER_FLAG_PERIODIC;
        mask = RT_HRTIMER_UPDATE_FLAGS;
        break;
    case RT_TIMER_CTRL_SET_PERIODIC:
        new_flag |= RT_TIMER_FLAG_PERIODIC;
        mask = RT_HRTIMER_UPDATE_FLAGS;
        break;
    case RT_TIMER_CTRL_GET_STATE:
        *(rt_uint32_t *)arg = (rt_hrtimer_get_state(&timer->core) != RT_HRTIMER_STATE_INACTIVE) ?
                               RT_TIMER_FLAG_ACTIVATED : RT_TIMER_FLAG_DEACTIVATED;
        return RT_EOK;
    case RT_TIMER_CTRL_GET_REMAIN_TIME:
        *(unsigned long *)arg = timer->core.expires;
        return RT_EOK;
    case RT_TIMER_CTRL_GET_FUNC:
        if (arg) *(void **)arg = (void *)timer->timeout_func;
        return RT_EOK;
    case RT_TIMER_CTRL_SET_FUNC:
        new_func = (void (*)(void *))arg;
        mask = RT_HRTIMER_UPDATE_CALLBACK;
        break;
    case RT_TIMER_CTRL_GET_PARM:
        *(void **)arg = timer->parameter;
        return RT_EOK;
    case RT_TIMER_CTRL_SET_PARM:
        new_parameter = arg;
        mask = RT_HRTIMER_UPDATE_PARAMETER;
        break;
    default:
        return RT_EOK;
    }

    active = rt_hrtimer_get_state(&timer->core) != RT_HRTIMER_STATE_INACTIVE;
    old_core_flags = timer->core.flags;
    core_flags = (old_core_flags & ~RT_HRTIMER_FLAG_PERIODIC) |
                 (new_flag & RT_TIMER_FLAG_PERIODIC ? RT_HRTIMER_FLAG_PERIODIC : 0);
    if (active)
    {
        err = rt_hrtimer_stop(&timer->core);
        if (err != RT_EOK)
            return err;
    }

    err = rt_hrtimer_update(&timer->core, new_delay_ns, core_flags,
                            _core_timeout, timer,
                            mask & (RT_HRTIMER_UPDATE_DELAY | RT_HRTIMER_UPDATE_FLAGS));
    if (err != RT_EOK)
        goto rollback;

    if (active)
    {
        err = rt_hrtimer_start(&timer->core, new_delay_ns);
        if (err != RT_EOK)
        {
            rollback_err = rt_hrtimer_update(&timer->core, old_delay_ns,
                                             old_core_flags, _core_timeout,
                                             timer, RT_HRTIMER_UPDATE_DELAY |
                                             RT_HRTIMER_UPDATE_FLAGS);
            if (rollback_err == RT_EOK)
                rollback_err = rt_hrtimer_start(&timer->core, old_delay_ns);
            return rollback_err != RT_EOK ? rollback_err : err;
        }
    }

    timer->delay_cnt = new_delay;
    timer->flag = new_flag;
    timer->timeout_func = new_func;
    timer->parameter = new_parameter;
    timer->timeout_cnt = timer->core.expires;
    return RT_EOK;

rollback:
    if (active)
    {
        rollback_err = rt_hrtimer_update(&timer->core, old_delay_ns,
                                         old_core_flags, _core_timeout,
                                         timer, RT_HRTIMER_UPDATE_DELAY |
                                         RT_HRTIMER_UPDATE_FLAGS);
        if (rollback_err == RT_EOK)
            rollback_err = rt_hrtimer_start(&timer->core, old_delay_ns);
        if (rollback_err != RT_EOK)
            return rollback_err;
    }
    return err;
}

rt_err_t rt_clock_hrtimer_detach(rt_clock_hrtimer_t timer)
{
    rt_err_t err;

    RT_ASSERT(timer != RT_NULL);
    err = rt_hrtimer_stop(&timer->core);
    if (err != RT_EOK && err != -RT_ERROR)
        return err;
    timer->flag &= ~RT_TIMER_FLAG_ACTIVATED;
    rt_completion_wakeup_by_errno(&timer->completion, RT_ERROR);
    return RT_EOK;
}

static void _sleep_timeout(void *parameter)
{
    struct rt_clock_hrtimer *timer = parameter;
    rt_completion_done(&timer->completion);
}

void rt_clock_hrtimer_delay_init(struct rt_clock_hrtimer *timer)
{
    rt_clock_hrtimer_init(timer, "hrtimer_sleep", RT_TIMER_FLAG_ONE_SHOT |
                          RT_TIMER_FLAG_HARD_TIMER, _sleep_timeout, timer);
}

void rt_clock_hrtimer_delay_detach(struct rt_clock_hrtimer *timer)
{
    rt_clock_hrtimer_detach(timer);
}

rt_err_t rt_clock_hrtimer_sleep(struct rt_clock_hrtimer *timer, unsigned long cnt)
{
    rt_err_t err;

    if (cnt == 0)
        return -RT_EINVAL;
    err = rt_clock_hrtimer_start(timer, cnt);
    if (err)
        return err;
    err = rt_completion_wait_flags(&(timer->completion), RT_WAITING_FOREVER,
                                   RT_INTERRUPTIBLE);
    rt_clock_hrtimer_keep_errno(timer, err);
    return err;
}

rt_err_t rt_clock_hrtimer_ndelay(struct rt_clock_hrtimer *timer, unsigned long ns)
{
    rt_uint64_t res = rt_clock_time_get_res_scaled();

    if (res == 0)
        return -RT_ERROR;
    return rt_clock_hrtimer_sleep(timer, (ns * RT_CLOCK_TIME_RESMUL) / res);
}

rt_err_t rt_clock_hrtimer_udelay(struct rt_clock_hrtimer *timer, unsigned long us)
{
    return rt_clock_hrtimer_ndelay(timer, us * 1000);
}

rt_err_t rt_clock_hrtimer_mdelay(struct rt_clock_hrtimer *timer, unsigned long ms)
{
    return rt_clock_hrtimer_ndelay(timer, ms * 1000000);
}
