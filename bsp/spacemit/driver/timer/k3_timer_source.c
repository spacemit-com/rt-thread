/* SPDX-License-Identifier: Apache-2.0 */
/*
 * K3 APB timer as clock_time source device (32-bit counter extension).
 *
 * Copyright (c) 2025, SpacemiT
 */

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <drivers/clock_time.h>
#include "k3_timer.h"

#define DBG_TAG "timer.k3.source"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

static struct k3_timer_source {
    struct k3_timer *tm;
    rt_uint32_t last_cnt;
    rt_uint32_t overflow_high;
    struct rt_spinlock lock;
} _k3_source;

static struct rt_clock_time_device _k3_source_dev;

static rt_uint64_t _k3_source_get_counter(struct rt_clock_time_device *dev)
{
    struct k3_timer_source *src = &_k3_source;
    rt_uint32_t cnt_now, high;
    rt_uint64_t ret;
    rt_base_t level;

    RT_UNUSED(dev);

    if (!src->tm || !src->tm->hw_ready)
        return 0;

    level = rt_spin_lock_irqsave(&src->lock);

    cnt_now = k3_tmr_rd(src->tm, K3_TMR_CR(0));

    /*
     * Detect overflow: if current value is less than last value, a 32-bit
     * wrap occurred. Safe within the 71.6 minute wrap period as long as
     * get_counter() is called at least once per period (guaranteed by OS
     * tick, hrtimer, boottime reads, and scheduler operations).
     */
    if (cnt_now < src->last_cnt)
        src->overflow_high++;

    src->last_cnt = cnt_now;
    high = src->overflow_high;

    rt_spin_unlock_irqrestore(&src->lock, level);

    ret = ((rt_uint64_t)high << 32) | cnt_now;
    return ret;
}

static rt_uint64_t _k3_source_get_freq(struct rt_clock_time_device *dev)
{
    struct k3_timer_source *src = &_k3_source;

    RT_UNUSED(dev);

    if (!src->tm)
        return 0;

    return (rt_uint64_t)src->tm->rate;
}

static const struct rt_clock_time_ops _k3_source_ops = {
    .get_freq = _k3_source_get_freq,
    .get_counter = _k3_source_get_counter,
    .set_timeout = RT_NULL,
};

rt_err_t k3_timer_register_as_source(struct k3_timer *tm)
{
    struct k3_timer_source *src = &_k3_source;

    if (!tm || !tm->hw_ready)
        return -RT_ERROR;

    src->tm = tm;
    src->last_cnt = k3_tmr_rd(tm, K3_TMR_CR(0));
    src->overflow_high = 0;
    rt_spin_lock_init(&src->lock);

    _k3_source_dev.ops = &_k3_source_ops;
    _k3_source_dev.res_scale = RT_CLOCK_TIME_RESMUL;

    rt_clock_time_device_register(&_k3_source_dev, "k3_timer_source",
                                  RT_CLOCK_TIME_CAP_SOURCE);
    rt_clock_time_set_default_source(&_k3_source_dev);

    LOG_I("K3 timer registered as clock_time source (32-bit with overflow extension)");

    return RT_EOK;
}
