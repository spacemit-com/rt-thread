/* SPDX-License-Identifier: Apache-2.0 */
/*
 * SpacemiT K3 watchdog driver for RT-Thread Smart.
 *
 * The watchdog lives inside every APB TIMERSn block and is clocked from the
 * fast timer clock with a /256 prescaler (256 Hz tick, 24-bit match), the same
 * programming model as drivers/watchdog/spacemit-k1-wdt.c in Linux 6.18.
 *
 * Register writes are protected by the two access keys (0xBABA then 0xEB10),
 * so every write below is a keyed write.
 *
 * Deliberate differences from the Linux driver:
 *   - the module reset belongs to the timer driver in the same block, so this
 *     driver never asserts/deasserts it;
 *   - MPMU_APRR.WDTR is left untouched: that bit is part of the Linux restart
 *     handshake and clearing it from the remote side breaks Linux reboot;
 *   - the watchdog is not armed at probe time, `wdt_test start` (or
 *     RT_DEVICE_CTRL_WDT_START) arms it explicitly.  A TIMERS WDT reset is a
 *     SoC-wide reset, so it would also take Linux down.
 */

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <ioremap.h>

#include <drivers/ofw.h>
#include <drivers/platform.h>
#include <drivers/core/dm.h>
#include <drivers/clk.h>
#include <drivers/pic.h>
#include <drivers/dev_watchdog.h>

#define DBG_TAG "wdt.k3"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

#include "k3_wdt.h"

/*
 * The DTS carries APLIC source numbers, but the PIC framework hands out
 * linear irq numbers starting at RT_MAX_IPI (3) + IMSIC (1) = 4.
 */
#define K3_WDT_IRQ_OFFSET   4

struct k3_wdt *k3_wdt_dev;

/* ------------------------------------------------------------------ */
/* keep-alive                                                          */
/* ------------------------------------------------------------------ */

void k3_wdt_keep_alive(struct k3_wdt *wdt)
{
    if (!wdt->clk_on)
        return;

    k3_wdt_wr(wdt, K3_WDT_WCR, 0x1);
}

/* ------------------------------------------------------------------ */
/* clock handling (deferred: probe runs before the Linux RPMsg service) */
/* ------------------------------------------------------------------ */

rt_err_t k3_wdt_clock_on(struct k3_wdt *wdt)
{
    rt_err_t err;

    if (wdt->clk_on)
        return RT_EOK;

    err = rt_clk_prepare_enable(wdt->clk_bus);
    if (err) {
        LOG_W("bus clock unavailable (%d); retry once Linux RPMsg is up",
              (int)err);
        return err;
    }

    err = rt_clk_prepare_enable(wdt->clk);
    if (err) {
        LOG_W("function clock unavailable (%d)", (int)err);
        rt_clk_disable_unprepare(wdt->clk_bus);
        return err;
    }

    wdt->clk_on = RT_TRUE;

    return RT_EOK;
}

/* ------------------------------------------------------------------ */
/* watchdog ops                                                        */
/* ------------------------------------------------------------------ */

static rt_err_t k3_wdt_set_timeout(struct k3_wdt *wdt, rt_uint32_t seconds)
{
    rt_uint32_t tick;

    if (seconds < K3_WDT_MIN_TIMEOUT) {
        LOG_W("timeout %u s is below %u s, clamped", seconds,
              K3_WDT_MIN_TIMEOUT);
        seconds = K3_WDT_MIN_TIMEOUT;
    }
    if (seconds > K3_WDT_MAX_TIMEOUT) {
        LOG_W("timeout %u s exceeds %u s, clamped", seconds,
              K3_WDT_MAX_TIMEOUT);
        seconds = K3_WDT_MAX_TIMEOUT;
    }

    tick = seconds << K3_WDT_SHIFT;
    wdt->wmr_tick = tick;
    wdt->timeout = seconds;

    k3_wdt_wr(wdt, K3_WDT_WMR, tick);

    return RT_EOK;
}

static rt_uint32_t k3_wdt_get_timeleft(struct k3_wdt *wdt)
{
    rt_uint32_t v1, v2;

    if (!wdt->clk_on)
        return 0;

    /*
     * WVR is sampled asynchronously from the watchdog clock domain, so the
     * data sheet asks for a double read and a comparison.  It is as wide as
     * the match register, i.e. 24 bits: masking with 0xffff (as an earlier
     * version did) wrapped the left time whenever the timeout exceeded
     * 0xffff / 256 = 255 s.
     */
    do {
        v1 = k3_wdt_rd(wdt, K3_WDT_WVR) & K3_WDT_MAX_TICK;
        v2 = k3_wdt_rd(wdt, K3_WDT_WVR) & K3_WDT_MAX_TICK;
    } while (v1 != v2);

    if (v1 >= wdt->wmr_tick)
        return 0;

    return (wdt->wmr_tick - v1) >> K3_WDT_SHIFT;
}

static rt_err_t k3_wdt_init(rt_watchdog_t *wdt)
{
    struct k3_wdt *dev = raw_to_k3_wdt(wdt);

    /*
     * Registers of a clock-gated APB block must not be touched, so the boot
     * status is only read once the clocks are actually on.  On the AMP boot
     * order Linux may still be down here, in which case the flag is simply
     * reported as unknown until the first successful clock-on.
     */
    dev->boot_wsr = 0;
    if (k3_wdt_clock_on(dev) == RT_EOK) {
        dev->boot_wsr = k3_wdt_rd(dev, K3_WDT_WSR) & K3_WDT_WSR_WTS;
        if (dev->boot_wsr)
            LOG_W("last reset was caused by the SoC watchdog");
    } else {
        LOG_I("clocks not available yet; boot status unknown until Linux is up");
    }

    if (!dev->timeout) {
        dev->timeout = K3_WDT_DEF_TIMEOUT;
        dev->wmr_tick = dev->timeout << K3_WDT_SHIFT;
    }

    return RT_EOK;
}

static rt_err_t k3_wdt_control(rt_watchdog_t *wdt, int cmd, void *arg)
{
    struct k3_wdt *dev = raw_to_k3_wdt(wdt);
    rt_uint32_t *p = arg;
    rt_uint32_t wmer;
    rt_err_t err;

    switch (cmd) {
    case RT_DEVICE_CTRL_WDT_GET_TIMEOUT:
        if (!p)
            return -RT_EINVAL;
        *p = dev->timeout;
        return RT_EOK;

    case RT_DEVICE_CTRL_WDT_SET_TIMEOUT:
        if (!p)
            return -RT_EINVAL;
        err = k3_wdt_clock_on(dev);
        if (err)
            return err;
        return k3_wdt_set_timeout(dev, *p);

    case RT_DEVICE_CTRL_WDT_GET_TIMELEFT:
        if (!p)
            return -RT_EINVAL;
        *p = k3_wdt_get_timeleft(dev);
        return RT_EOK;

    case RT_DEVICE_CTRL_WDT_KEEPALIVE:
        if (!dev->clk_on)
            return -RT_ERROR;
        k3_wdt_keep_alive(dev);
        return RT_EOK;

    case RT_DEVICE_CTRL_WDT_START:
        err = k3_wdt_clock_on(dev);
        if (err)
            return err;
        k3_wdt_set_timeout(dev, dev->timeout);

        k3_wdt_wr(dev, K3_WDT_WSR, 0x0);    /* clear stale reset flag */
        dev->window_mode = RT_FALSE;
        dev->window_events = 0;
        k3_wdt_keep_alive(dev);
        /* WE=1 (count) | WRIE_P2=1 (expiry resets the SoC) */
        k3_wdt_wr(dev, K3_WDT_WMER, K3_WDT_WE | K3_WDT_WRIE_P2);

        /*
         * Read the bit back.  The keyed sequence (0xBABA / 0xEB10) silently
         * drops writes when it is wrong, and the only visible symptom would be
         * "armed, but no reset 10 seconds later" - too slow to debug.  A
         * readback turns it into an immediate, explicit failure.
         */
        wmer = k3_wdt_rd(dev, K3_WDT_WMER);
        if ((wmer & (K3_WDT_WE | K3_WDT_WRIE_P2)) !=
            (K3_WDT_WE | K3_WDT_WRIE_P2)) {
            LOG_E("WMER readback 0x%08x - WRIE_P2/WE NOT set, keyed write lost!",
                  wmer);
            return -RT_EIO;
        }
        LOG_I("armed, timeout %u s, WMER readback 0x%08x (reset on expiry)",
              dev->timeout, wmer);
        return RT_EOK;

    case RT_DEVICE_CTRL_WDT_STOP:
        if (!dev->clk_on)
            return RT_EOK;
        k3_wdt_keep_alive(dev);
        k3_wdt_wr(dev, K3_WDT_WMER, 0x0);
        dev->window_mode = RT_FALSE;
        LOG_I("disarmed");
        return RT_EOK;

    default:
        return -RT_ENOSYS;
    }
}

static const struct rt_watchdog_ops k3_wdt_ops = {
    .init    = k3_wdt_init,
    .control = k3_wdt_control,
};

static void k3_wdt_isr(int irq, void *param)
{
    struct k3_wdt *dev = param;
    rt_uint32_t wmer;

    /*
     * Wired to both WDT lines: point1 (pretimeout, aplic_int[178]) and
     * point2 (expiry, aplic_int[179]).  Measured on hardware with the
     * `pretimeout` probe: 178 fires at the earlier match point.  The handler
     * therefore also runs for the point2 case, where nothing needs to be done
     * except acknowledging.  WICR is write-only, so it cannot be polled for a
     * pending event; the only action-worthy source is the point-1 match,
     * which exists solely while WMER.WRIE_P1 is set.  Anything else is not
     * ours to handle.
     */
    wmer = k3_wdt_rd(dev, K3_WDT_WMER);
    if (!(wmer & (K3_WDT_WRIE_P1 | K3_WDT_WRIE_P2)))
        return;

    /*
     * Probe window: both matches are armed as interrupts (WRIE_P2 = 0), so no
     * reset happens.  Report the arrival time of each event; comparing it with
     * the two programmed match points tells which APLIC line belongs to which
     * point.  The counter is deliberately not reloaded here.
     */
    if (dev->window_mode) {
        rt_uint32_t ms = (rt_uint32_t)((rt_tick_get() * 1000ULL) /
                                       RT_TICK_PER_SECOND);

        k3_wdt_wr(dev, K3_WDT_WICR, 0x3);
        dev->window_events++;

        LOG_W("window event %u: irq=%d (APLIC src %d) at t=%u ms",
              dev->window_events, irq, irq - K3_WDT_IRQ_OFFSET, ms);

        if (dev->window_events >= 2) {
            k3_wdt_wr(dev, K3_WDT_WMER, 0x0);
            dev->window_mode = RT_FALSE;
            LOG_I("window probe complete, watchdog disarmed (no reset was armed)");
        }
        return;
    }

    if (!(wmer & K3_WDT_WRIE_P1))
        return;

    /* Pretimeout (match1) fired: acknowledge and reload, do not let it reset. */
    k3_wdt_wr(dev, K3_WDT_WICR, 0x3);
    k3_wdt_keep_alive(dev);

    LOG_W("pretimeout irq %d, %u s left", irq, k3_wdt_get_timeleft(dev));
}

/* ------------------------------------------------------------------ */
/* probe                                                               */
/* ------------------------------------------------------------------ */

static rt_err_t k3_wdt_probe(struct rt_platform_device *pdev)
{
    struct rt_device *dev = &pdev->parent;
    struct rt_ofw_node *np = dev->ofw_node;
    struct k3_wdt *wdt;
    rt_uint64_t size;
    rt_uint32_t i;
    rt_err_t err;
    const char *name;

    if (rt_dm_dev_get_address(dev, 0, RT_NULL, &size) || size < 0xe0)
        return -RT_EINVAL;

    wdt = rt_calloc(1, sizeof(*wdt));
    if (!wdt)
        return -RT_ENOMEM;

    wdt->base = rt_dm_dev_iomap(dev, 0);
    if (!wdt->base) {
        err = -RT_EIO;
        goto fail;
    }

    wdt->clk = rt_clk_get_by_name(dev, "func");
    if (rt_is_err_or_null(wdt->clk))
        wdt->clk = rt_clk_get_by_index(dev, 0);
    wdt->clk_bus = rt_clk_get_by_name(dev, "bus");
    if (rt_is_err_or_null(wdt->clk_bus))
        wdt->clk_bus = rt_clk_get_by_index(dev, 1);
    if (rt_is_err_or_null(wdt->clk) || rt_is_err_or_null(wdt->clk_bus)) {
        LOG_E("clock handle missing");
        err = -RT_EIO;
        goto fail;
    }

    if (rt_ofw_prop_read_u32(np, "spacemit,timeout-seconds", &wdt->timeout) ||
        wdt->timeout == 0)
        wdt->timeout = K3_WDT_DEF_TIMEOUT;
    wdt->wmr_tick = wdt->timeout << K3_WDT_SHIFT;

    dev->user_data = wdt;
    k3_wdt_dev = wdt;
    wdt->parent.ops = &k3_wdt_ops;

    rt_dm_dev_set_name_auto(&wdt->parent.parent, "wdt");
    name = rt_dm_dev_get_name(&wdt->parent.parent);

    /*
     * The WDT has two separate interrupt lines: point1 (178, pretimeout) and
     * point2 (179, expiry) - confirmed by the pretimeout probe on hardware.
     * Attach the same handler to both, it filters on WMER.WRIE_P1 and clears
     * both WICR bits.
     */
    for (i = 0; i < 2; i++) {
        wdt->irq = rt_dm_dev_get_irq(dev, (int)i);
        if (wdt->irq < 0)
            break;
        rt_pic_attach_irq(wdt->irq, k3_wdt_isr, wdt, name, RT_IRQ_F_NONE);
        rt_pic_irq_unmask(wdt->irq);
        LOG_I("%s irq[%d] = %d attached", name, (int)i, wdt->irq);
    }

    err = rt_hw_watchdog_register(&wdt->parent, name, 0, wdt);
    if (err) {
        LOG_E("%s register failed: %d", name, (int)err);
        goto fail;
    }

    LOG_I("%s registered at %s, default timeout %u s", name, wdt->base,
          wdt->timeout);

    return RT_EOK;

fail:
    if (wdt) {
        if (!rt_is_err_or_null(wdt->clk_bus))
            rt_clk_put(wdt->clk_bus);
        if (!rt_is_err_or_null(wdt->clk))
            rt_clk_put(wdt->clk);
        if (wdt->base)
            rt_iounmap(wdt->base);
        rt_free(wdt);
    }

    return err;
}

static const struct rt_ofw_node_id k3_wdt_ids[] = {
    { .compatible = "spacemit,k3-wdt" },
    { }
};

static struct rt_platform_driver k3_wdt_driver = {
    .name = "k3-wdt",
    .ids = k3_wdt_ids,
    .probe = k3_wdt_probe,
};

static int k3_wdt_register(void)
{
    return rt_platform_driver_register(&k3_wdt_driver);
}
INIT_DEVICE_EXPORT(k3_wdt_register);
