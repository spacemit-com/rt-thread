/*
 * Copyright (c) 2025, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 on-chip RTC - RT-Thread DM/OFW RTC provider.
 *
 * The block is register compatible with the Marvell MMP RTC handled by
 * Linux's drivers/rtc/rtc-sa1100.c. Only the MMP register layout is used:
 *
 *   RCNR +0x00  seconds since 1970-01-01 UTC (plain unsigned 32-bit)
 *   RTAR +0x04  alarm compare value (absolute seconds, same epoch)
 *   RTSR +0x08  status and interrupt enables; HZ and AL are write-one-to-clear
 *   RTTR +0x0c  divider and trim
 *
 * Unlike the Linux driver this port never writes RTTR and never clears RCNR,
 * so a time already latched by firmware is preserved.
 *
 * Only the alarm interrupt is used. The 1 Hz interrupt shares the same block
 * but is left masked; the seconds counter is polled through RCNR instead.
 *
 * The functional and bus clocks and the block reset are provided by the CRU
 * proxy, whose server side runs on Linux over rpmsg. Probe therefore never
 * touches the register block before those resources are live: on failure it
 * arms a timer and retries, and only registers the RTC device once the
 * hardware is ready.
 */

#include <rthw.h>
#include <rtdevice.h>
#include <rtthread.h>
#include <ioremap.h>

#include <drivers/clk.h>
#include <drivers/reset.h>
#include <drivers/misc.h>
#include <drivers/ofw.h>
#include <drivers/platform.h>
#include <drivers/core/dm.h>

#include "spacemit-rtc.h"

#define DBG_TAG "drv.rtc"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

static struct k3_rtc *k3_rtc_global;

/* ------------------------------------------------------------------ */
/* Register access                                                     */
/* ------------------------------------------------------------------ */

rt_inline rt_uint32_t k3_rtc_rd(struct k3_rtc *rtc, rt_uint32_t reg)
{
    return HWREG32((rt_uint8_t *)rtc->base + reg);
}

rt_inline void k3_rtc_wr(struct k3_rtc *rtc, rt_uint32_t reg, rt_uint32_t val)
{
    HWREG32((rt_uint8_t *)rtc->base + reg) = val;
}

/* ------------------------------------------------------------------ */
/* RTC framework callbacks                                             */
/* ------------------------------------------------------------------ */

static rt_err_t k3_rtc_get_secs(time_t *sec)
{
    struct k3_rtc *rtc = k3_rtc_global;

    if (!sec) {
        return -RT_EINVAL;
    }

    if (!rtc || !rtc->base) {
        return -RT_EIO;
    }

    *sec = (time_t)k3_rtc_rd(rtc, K3_RTC_RCNR);

    return RT_EOK;
}

static rt_err_t k3_rtc_set_secs(time_t *sec)
{
    struct k3_rtc *rtc = k3_rtc_global;
    rt_uint32_t target;
    rt_uint32_t value;
    int round;
    int i;

    if (!sec) {
        return -RT_EINVAL;
    }

    if (!rtc || !rtc->base) {
        return -RT_EIO;
    }

    if (*sec < 0 || *sec > K3_RTC_SEC_MAX) {
        LOG_E("timestamp %ld out of range [0, %lu]",
              (long)*sec, (unsigned long)K3_RTC_SEC_MAX);
        return -RT_EINVAL;
    }

    target = (rt_uint32_t)*sec;
    k3_rtc_wr(rtc, K3_RTC_RCNR, target);

    /*
     * The write crosses into the RTC's 32.768 kHz domain, so the shadow
     * register that RCNR reads from still holds the old value for about
     * three RTC cycles.  Measured lateness on K3 is ~100 us, so spin at
     * 50 us granularity for 1 ms and then retry a few times with a tick
     * between attempts.  The counter is not moving while we wait on the
     * fast path, so the new value must match exactly.
     */
    for (round = 0; round < K3_RTC_SET_POLL_RETRY; round++) {
        for (i = 0; i < K3_RTC_SET_POLL_SPIN_TIMES; i++) {
            value = k3_rtc_rd(rtc, K3_RTC_RCNR);
            if (value >= target && value <= target + K3_RTC_SET_POLL_WINDOW) {
                return RT_EOK;
            }
            rt_hw_us_delay(K3_RTC_SET_POLL_STEP_US);
        }

        rt_thread_mdelay(1);
    }

    LOG_W("RCNR write not confirmed: target=%lu read=%lu",
          (unsigned long)target, (unsigned long)value);

    return -RT_ETIMEOUT;
}

static rt_err_t k3_rtc_get_timeval(struct timeval *tv)
{
    rt_err_t err;

    if (!tv) {
        return -RT_EINVAL;
    }

    err = k3_rtc_get_secs(&tv->tv_sec);
    if (err) {
        return err;
    }

    tv->tv_usec = 0;

    return RT_EOK;
}

static rt_err_t k3_rtc_set_timeval(struct timeval *tv)
{
    if (!tv) {
        return -RT_EINVAL;
    }

    return k3_rtc_set_secs(&tv->tv_sec);
}

static rt_err_t k3_rtc_get_alarm(struct rt_rtc_wkalarm *alarm)
{
    struct k3_rtc *rtc = k3_rtc_global;
    rt_uint32_t rtsr;

    if (!alarm || !rtc || !rtc->base) {
        return -RT_EINVAL;
    }

    /* The wake time is cached; the enable state is always taken from HW. */
    *alarm = rtc->wkalarm;

    rtsr = k3_rtc_rd(rtc, K3_RTC_RTSR);
    alarm->enable = (rtsr & K3_RTC_RTSR_ALE) ? RT_TRUE : RT_FALSE;

    return RT_EOK;
}

static rt_err_t k3_rtc_set_alarm(struct rt_rtc_wkalarm *alarm)
{
    struct k3_rtc *rtc = k3_rtc_global;
    struct tm tm_time = {0};
    time_t timestamp = 0;
    rt_uint32_t rtsr;

    if (!alarm || !rtc || !rtc->base) {
        return -RT_EINVAL;
    }

    /*
     * RTAR compares against RCNR as an absolute second, so the calendar
     * fields are converted to a Unix timestamp rather than kept relative.
     */
    tm_time.tm_year = alarm->tm_year;
    tm_time.tm_mon  = alarm->tm_mon;
    tm_time.tm_mday = alarm->tm_mday;
    tm_time.tm_hour = alarm->tm_hour;
    tm_time.tm_min  = alarm->tm_min;
    tm_time.tm_sec  = alarm->tm_sec;

    if (alarm->enable) {
        timestamp = timegm(&tm_time);
        if (timestamp < 0 || timestamp > K3_RTC_SEC_MAX) {
            LOG_E("alarm timestamp %ld out of range", (long)timestamp);
            return -RT_EINVAL;
        }
    }

    /* Drop ALE while RTAR is updated so a stale compare cannot fire. */
    rtsr = k3_rtc_rd(rtc, K3_RTC_RTSR);
    k3_rtc_wr(rtc, K3_RTC_RTSR, rtsr & ~K3_RTC_RTSR_ALE);

    /* Clear a lingering AL status (write-one-to-clear). */
    k3_rtc_wr(rtc, K3_RTC_RTSR, K3_RTC_RTSR_AL);

    if (alarm->enable) {
        k3_rtc_wr(rtc, K3_RTC_RTAR, (rt_uint32_t)timestamp);
        k3_rtc_wr(rtc, K3_RTC_RTSR, K3_RTC_RTSR_ALE);

        LOG_D("alarm armed at %lu", (unsigned long)timestamp);
    }

    rtc->wkalarm = *alarm;

    return RT_EOK;
}

/**
 * @brief  Framework init callback, invoked on the first device open.
 * @note   The block is already initialised in probe; this exists because
 *         dev_rtc.c returns -RT_ENOSYS when ops->init is missing.
 */
static rt_err_t k3_rtc_init(void)
{
    return RT_EOK;
}

static const struct rt_rtc_ops k3_rtc_ops = {
    .init           = k3_rtc_init,
    .get_secs       = k3_rtc_get_secs,
    .set_secs       = k3_rtc_set_secs,
    .get_alarm      = k3_rtc_get_alarm,
    .set_alarm      = k3_rtc_set_alarm,
    .get_timeval    = k3_rtc_get_timeval,
    .set_timeval    = k3_rtc_set_timeval,
};

/* ------------------------------------------------------------------ */
/* Interrupt handler                                                   */
/* ------------------------------------------------------------------ */

static void k3_rtc_isr(int irqno, void *param)
{
    struct k3_rtc *rtc = param;
    rt_uint32_t rtsr;

    (void)irqno;

    rtsr = k3_rtc_rd(rtc, K3_RTC_RTSR);

    if (!(rtsr & K3_RTC_RTSR_AL)) {
        /* Not an alarm event: leave the enables untouched. */
        return;
    }

    /*
     * Clear AL before notifying the framework: ONESHOT alarms are re-armed
     * from the alarm service thread, and a still-pending AL would retrigger.
     */
    k3_rtc_wr(rtc, K3_RTC_RTSR, K3_RTC_RTSR_AL);

    rt_alarm_update(&rtc->rtc.parent, 1);
}

/* ------------------------------------------------------------------ */
/* Hardware bring-up                                                   */
/* ------------------------------------------------------------------ */

static void k3_rtc_hw_release(struct k3_rtc *rtc)
{
    rtc->hw_ready = RT_FALSE;

    if (rtc->clk_func) {
        rt_clk_disable_unprepare(rtc->clk_func);
        rt_clk_put(rtc->clk_func);
        rtc->clk_func = RT_NULL;
    }

    if (rtc->clk_bus) {
        rt_clk_disable_unprepare(rtc->clk_bus);
        rt_clk_put(rtc->clk_bus);
        rtc->clk_bus = RT_NULL;
    }

    if (rtc->rst) {
        rt_reset_control_put(rtc->rst);
        rtc->rst = RT_NULL;
    }

    if (rtc->base) {
        rt_iounmap(rtc->base);
        rtc->base = RT_NULL;
    }
}

static rt_err_t k3_rtc_hw_prepare(struct k3_rtc *rtc, struct rt_device *dev)
{
    rt_err_t err;

    if (!rtc->base) {
        rtc->base = rt_dm_dev_iomap(dev, 0);
        if (!rtc->base) {
            return -RT_EIO;
        }
    }

    if (!rtc->clk_func) {
        rtc->clk_func = rt_clk_get_by_name(dev, "func");
        if (rt_is_err_or_null(rtc->clk_func)) {
            err = rt_is_err(rtc->clk_func) ? rt_ptr_err(rtc->clk_func) : -RT_EIO;
            rtc->clk_func = RT_NULL;
            return err;
        }
    }

    if (!rtc->clk_bus) {
        rtc->clk_bus = rt_clk_get_by_name(dev, "bus");
        if (rt_is_err_or_null(rtc->clk_bus)) {
            err = rt_is_err(rtc->clk_bus) ? rt_ptr_err(rtc->clk_bus) : -RT_EIO;
            rtc->clk_bus = RT_NULL;
            return err;
        }
    }

    if (!rtc->rst) {
        rtc->rst = rt_reset_control_get_by_index(dev, 0);
        if (rt_is_err_or_null(rtc->rst)) {
            err = rt_is_err(rtc->rst) ? rt_ptr_err(rtc->rst) : -RT_EIO;
            rtc->rst = RT_NULL;
            return err;
        }
    }

    if ((err = rt_clk_prepare_enable(rtc->clk_func))) {
        return err;
    }

    if ((err = rt_clk_prepare_enable(rtc->clk_bus))) {
        rt_clk_disable_unprepare(rtc->clk_func);
        return err;
    }

    if ((err = rt_reset_control_deassert(rtc->rst))) {
        rt_clk_disable_unprepare(rtc->clk_bus);
        rt_clk_disable_unprepare(rtc->clk_func);
        return err;
    }

    rtc->hw_ready = RT_TRUE;

    return RT_EOK;
}

static rt_err_t k3_rtc_irq_attach(struct k3_rtc *rtc)
{
    rtc->irq_alarm = rt_dm_dev_get_irq_by_name(rtc->hwdev, "rtc alarm");
    if (rtc->irq_alarm < 0) {
        LOG_W("'rtc alarm' IRQ not found (%d), alarm interrupts disabled",
              rtc->irq_alarm);
        return rtc->irq_alarm;
    }

    rt_hw_interrupt_install(rtc->irq_alarm, k3_rtc_isr, rtc, "rtc-alarm");
    rt_hw_interrupt_umask(rtc->irq_alarm);

    LOG_I("alarm IRQ %d registered and unmasked", rtc->irq_alarm);

    return RT_EOK;
}

static void k3_rtc_irq_detach(struct k3_rtc *rtc)
{
    if (rtc->irq_alarm >= 0) {
        rt_hw_interrupt_mask(rtc->irq_alarm);
        rt_pic_detach_irq(rtc->irq_alarm, rtc);
        rtc->irq_alarm = -1;
    }
}

static rt_err_t k3_rtc_register(struct k3_rtc *rtc)
{
    rt_err_t err;

    rtc->rtc.ops = &k3_rtc_ops;

    /*
     * The name must stay "rtc": set_date()/set_time()/get_timestamp() and
     * the MSH date command all resolve the device by that name.
     */
    err = rt_hw_rtc_register(&rtc->rtc, "rtc", RT_DEVICE_FLAG_RDWR, RT_NULL);
    if (err) {
        LOG_E("failed to register RTC device: %d", err);
        return err;
    }

    rtc->registered = RT_TRUE;

    return RT_EOK;
}

static void k3_rtc_retry_timeout(void *parameter)
{
    struct k3_rtc *rtc = parameter;
    rt_err_t err = RT_EOK;

    if (rtc->registered) {
        rt_timer_stop(&rtc->retry_timer);
        return;
    }

    if (!rtc->hw_ready) {
        err = k3_rtc_hw_prepare(rtc, rtc->hwdev);
        if (err) {
            goto _retry;
        }

        /* Clear any status left by a previous owner of the block. */
        k3_rtc_wr(rtc, K3_RTC_RTSR, K3_RTC_RTSR_AL | K3_RTC_RTSR_HZ);
    }

    if (rtc->irq_alarm < 0) {
        k3_rtc_irq_attach(rtc);
    }

    if ((err = k3_rtc_register(rtc)) == RT_EOK) {
        LOG_I("RTC ready (RTTR=0x%08x, now=%lu)",
              k3_rtc_rd(rtc, K3_RTC_RTTR),
              (unsigned long)k3_rtc_rd(rtc, K3_RTC_RCNR));
        rt_timer_stop(&rtc->retry_timer);
        return;
    }

_retry:
    if (++rtc->retry_count < K3_RTC_RETRY_MAX) {
        rt_timer_start(&rtc->retry_timer);
        return;
    }

    LOG_E("RTC unavailable after %lu ms (%d)",
          (unsigned long)K3_RTC_RETRY_MAX * K3_RTC_RETRY_MS, err);
    k3_rtc_hw_release(rtc);
}

/* ------------------------------------------------------------------ */
/* DM platform driver probe / remove                                   */
/* ------------------------------------------------------------------ */

static rt_err_t k3_rtc_probe(struct rt_platform_device *pdev)
{
    struct rt_device *dev = &pdev->parent;
    struct k3_rtc *rtc;
    rt_err_t err;

    rtc = rt_calloc(1, sizeof(*rtc));
    if (!rtc) {
        return -RT_ENOMEM;
    }

    dev->user_data = rtc;
    rtc->hwdev = dev;
    rtc->irq_alarm = -1;
    k3_rtc_global = rtc;

    err = k3_rtc_hw_prepare(rtc, dev);
    if (err) {
        /*
         * The CRU proxy is served by Linux and may not be up yet. Keep the
         * boot moving and avoid publishing a dead device: retry instead.
         */
        rt_timer_init(&rtc->retry_timer, "rtc-retry", k3_rtc_retry_timeout,
                      rtc, rt_tick_from_millisecond(K3_RTC_RETRY_MS),
                      RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);
        rtc->timer_inited = RT_TRUE;
        rt_timer_start(&rtc->retry_timer);

        LOG_I("RTC clock/reset not ready (%d), will retry", err);

        return RT_EOK;
    }

    /* Clear any status left by a previous owner of the block. */
    k3_rtc_wr(rtc, K3_RTC_RTSR, K3_RTC_RTSR_AL | K3_RTC_RTSR_HZ);

    k3_rtc_irq_attach(rtc);

    err = k3_rtc_register(rtc);
    if (err) {
        goto _detach;
    }

    return RT_EOK;

_detach:
    k3_rtc_irq_detach(rtc);
    k3_rtc_hw_release(rtc);
    dev->user_data = RT_NULL;
    k3_rtc_global = RT_NULL;
    rt_free(rtc);

    return err;
}

static rt_err_t k3_rtc_remove(struct rt_platform_device *pdev)
{
    struct k3_rtc *rtc = pdev->parent.user_data;

    if (!rtc) {
        return RT_EOK;
    }

    if (rtc->timer_inited) {
        rt_timer_detach(&rtc->retry_timer);
        rtc->timer_inited = RT_FALSE;
    }

    k3_rtc_irq_detach(rtc);

    if (rtc->registered) {
        rt_device_unregister(&rtc->rtc.parent);
        rtc->registered = RT_FALSE;
    }

    k3_rtc_hw_release(rtc);

    if (k3_rtc_global == rtc) {
        k3_rtc_global = RT_NULL;
    }

    pdev->parent.user_data = RT_NULL;
    rt_free(rtc);

    return RT_EOK;
}

/* ------------------------------------------------------------------ */
/* OFW compatible table and driver registration                        */
/* ------------------------------------------------------------------ */

static const struct rt_ofw_node_id k3_rtc_ids[] = {
    { .compatible = "spacemit,k3" },
    { /* sentinel */ }
};

static struct rt_platform_driver k3_rtc_driver = {
    .name   = "rtc-k3",
    .ids    = k3_rtc_ids,
    .probe  = k3_rtc_probe,
    .remove = k3_rtc_remove,
};

RT_PLATFORM_DRIVER_EXPORT(k3_rtc_driver);
