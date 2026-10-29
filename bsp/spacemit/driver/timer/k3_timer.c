/* SPDX-License-Identifier: Apache-2.0 */
/*
 * SpacemiT K3 APB timer (TIMERSn blocks) driver for RT-Thread Smart.
 *
 * The register layout, the clock-source switching and the write-verify
 * sequence follow the Linux 6.18 driver drivers/clocksource/timer-k1x.c.
 *
 * AMP notes:
 *  - The CRU is owned by Linux, so the function/bus clocks and the module
 *    reset go through the spacemit cru-proxy RPC client.  Those RPCs block and
 *    are forbidden in interrupt context, so the block is brought up from a
 *    thread that waits for the Linux RPMsg service instead of from probe().
 *  - The kernel tick is NOT touched: it stays on rdtime + sbi_set_timer
 *    (SSTC).  Losing the tick because of a wrong interrupt number would hang
 *    the whole RTOS, so hooking the clock_time event device is opt-in through
 *    CONFIG_BSP_TIMER_CLOCK_EVENT.  With it off the counters still work as
 *    plain timers through the API below, and the self test uses that path.
 *
 * Each block exposes three independent up-counters that share one set of
 * match/status registers.
 */

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <ioremap.h>

#include <drivers/ofw.h>
#include <drivers/platform.h>
#include <drivers/core/dm.h>
#include <drivers/clk.h>
#include <drivers/reset.h>
#include <drivers/pic.h>
#include "k3_timer.h"

#define DBG_TAG "timer.k3"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

/* Driver tuning; the register and block definitions are in k3_timer.h. */
#define K3_TMR_CLK_FAST         0
#define K3_TMR_DEFAULT_FREQ     1000000U
#define K3_TMR_MAX_DELTA        0xfffffffeU
#define K3_TMR_MIN_DELTA        5U
#define K3_TMR_WRITE_LOOP       3
#define K3_TMR_WRITE_RETRY      100
#define K3_TMR_WRITE_DELAY_US   30
#define K3_TMR_BRINGUP_POLL_MS  500

struct k3_timer *k3_tmrs[K3_TMR_MAX_BLOCKS];

/*
 * A write to a TIMERS register crosses into the timer clock domain and needs
 * one to three timer clocks to become visible.  Read the register back and
 * retry, exactly like the Linux driver does; the delay only costs anything
 * when the write did not land.
 */
void k3_tmr_wr_check(struct k3_timer *tm, rt_uint32_t reg,
                     rt_uint32_t val, rt_uint32_t mask)
{
    rt_uint32_t rd;
    int loop, retry = K3_TMR_WRITE_RETRY;

    for (;;) {
        k3_tmr_wr(tm, reg, val);
        rd = k3_tmr_rd(tm, reg);

        for (loop = K3_TMR_WRITE_LOOP; loop > 0; loop--) {
            if ((rd & mask) == (val & mask))
                return;
            rt_hw_us_delay(K3_TMR_WRITE_DELAY_US);
            rd = k3_tmr_rd(tm, reg);
        }

        if (--retry == 0) {
            LOG_W("timer%u write check failed: reg=0x%03x val=0x%x rd=0x%x "
                  "mask=0x%x", tm->id, reg, val, rd, mask);
            return;
        }
    }
}

static void k3_tmr_select_fast_clock(struct k3_timer *tm, rt_uint32_t cid)
{
    rt_uint32_t ccr, mask;

    mask = K3_TMR_CCR_CS_MASK(cid);
    ccr = k3_tmr_rd(tm, K3_TMR_CCR) & ~mask;
    ccr |= K3_TMR_CCR_CS(cid, K3_TMR_CLK_FAST);
    k3_tmr_wr_check(tm, K3_TMR_CCR, ccr, mask);
}

void k3_tmr_counter_enable(struct k3_timer *tm, rt_uint32_t cid)
{
    rt_uint32_t cer = k3_tmr_rd(tm, K3_TMR_CER);

    k3_tmr_wr_check(tm, K3_TMR_CER, cer | (1U << cid), (1U << cid));
    /* The enable is synchronised across domains; give it two timer clocks. */
    rt_hw_us_delay(2);
}

void k3_tmr_counter_disable(struct k3_timer *tm, rt_uint32_t cid)
{
    rt_uint32_t cer = k3_tmr_rd(tm, K3_TMR_CER);

    k3_tmr_wr_check(tm, K3_TMR_CER, cer & ~(1U << cid), (1U << cid));
}

/* ------------------------------------------------------------------ */
/* hardware bring-up (thread context only)                             */
/* ------------------------------------------------------------------ */

rt_err_t k3_timer_hw_setup(struct k3_timer *tm)
{
    rt_uint32_t delay, cer, i;
    rt_err_t err;

    if (tm->hw_ready)
        return RT_EOK;

    err = rt_clk_prepare_enable(tm->clk_bus);
    if (err)
        return err;

    if (tm->fast_freq) {
        err = rt_clk_set_rate(tm->clk, tm->fast_freq);
        if (err)
            LOG_W("timer%u set_rate(%u) failed: %d",
                  tm->id, tm->fast_freq, (int)err);
    }

    err = rt_clk_prepare_enable(tm->clk);
    if (err) {
        LOG_W("timer%u function clock unavailable (%d)", tm->id, (int)err);
        rt_clk_disable_unprepare(tm->clk_bus);
        return err;
    }

    tm->rate = (rt_uint32_t)rt_clk_get_rate(tm->clk);
    if (tm->rate == 0)
        tm->rate = tm->fast_freq ? tm->fast_freq : K3_TMR_DEFAULT_FREQ;

    err = rt_reset_control_deassert(tm->reset);
    if (err) {
        LOG_W("timer%u reset deassert failed: %d", tm->id, (int)err);
        return err;
    }

    for (i = 0; i < tm->nr_counters; i++)
        k3_tmr_select_fast_clock(tm, i);

    cer = k3_tmr_rd(tm, K3_TMR_CER) & ~((1U << K3_TMR_MAX_COUNTERS) - 1U);
    k3_tmr_wr(tm, K3_TMR_CER, cer);

    for (i = 0; i < K3_TMR_MAX_COUNTERS; i++) {
        k3_tmr_wr(tm, K3_TMR_IER(i), 0);
        k3_tmr_wr(tm, K3_TMR_ICR(i), K3_TMR_ICR_ALL);
    }

    /*
     * Register writes need two timer clocks; every APB access costs eight APB
     * clocks, so spin long enough for the writes above to take effect.
     */
    delay = ((tm->apb_freq * 2U) / (tm->rate ? tm->rate : 1U) / 8U) + 1U;
    if (delay > 4096U)
        delay = 4096U;
    while (delay--) {
        for (i = 0; i < K3_TMR_MAX_COUNTERS; i++)
            k3_tmr_wr(tm, K3_TMR_ICR(i), 0x1);
        k3_tmr_wr(tm, K3_TMR_CER, cer);
    }

    tm->hw_ready = RT_TRUE;
    LOG_I("timer%u ready: counter clock %u Hz, apb %u Hz, %u counters",
          tm->id, tm->rate, tm->apb_freq, tm->nr_counters);

    return RT_EOK;
}

/* ------------------------------------------------------------------ */
/* programming                                                        */
/* ------------------------------------------------------------------ */

rt_err_t k3_timer_program(struct k3_timer_counter *c, rt_uint32_t cnt,
                                 rt_bool_t periodic)
{
    struct k3_timer *tm = c->tm;
    rt_base_t level;

    /* No clock/reset RPC here: reachable from the timer interrupt. */
    if (!tm->hw_ready)
        return -RT_EBUSY;

    if (cnt < K3_TMR_MIN_DELTA)
        cnt = K3_TMR_MIN_DELTA;
    if (cnt > K3_TMR_MAX_DELTA)
        cnt = K3_TMR_MAX_DELTA;

    level = rt_spin_lock_irqsave(&tm->lock);

    k3_tmr_counter_disable(tm, c->cid);
    k3_tmr_wr(tm, K3_TMR_TN_MM(c->cid, 0), cnt - 1U);

    /*
     * Enabling a counter restarts it from TPLVR, so always clear it first:
     * a value left behind by an earlier periodic run would otherwise shorten
     * the next one-shot by that many ticks.
     */
    k3_tmr_wr(tm, K3_TMR_PLVR(c->cid), 0);

    /*
     * CMR must be set explicitly, it is not reset with the counter:
     *
     *   periodic  CMR=0 (periodic mode) + PLCR.MCS=1 (reload from PLVR)
     *             -> CR is a sawtooth between 0 and TN, so reading CR never
     *                gives an elapsed time, only "counts since last reload".
     *   one-shot  CMR=1 (free-run)      + PLCR=0 (no reload)
     *             -> CR counts monotonically up to 0xFFFFFFFF and the match
     *                fires exactly once, so CR is a usable time base.
     *
     * Leaving CMR alone made the mode depend on whichever API touched the
     * counter last (count_start sets free-run), which is why a 10 ms periodic
     * arm followed by read() returned 1660 us instead of 10000 us.
     */
    if (periodic) {
        k3_tmr_wr_check(tm, K3_TMR_CMR,
                        k3_tmr_rd(tm, K3_TMR_CMR) & ~(1U << c->cid),
                        1U << c->cid);
        k3_tmr_wr(tm, K3_TMR_PLCR(c->cid), 0x1);
    } else {
        k3_tmr_wr_check(tm, K3_TMR_CMR,
                        k3_tmr_rd(tm, K3_TMR_CMR) | (1U << c->cid),
                        1U << c->cid);
        k3_tmr_wr(tm, K3_TMR_PLCR(c->cid), 0x0);
    }
    c->periodic = periodic;

    k3_tmr_wr(tm, K3_TMR_ICR(c->cid), K3_TMR_ICR_ALL);
    k3_tmr_wr(tm, K3_TMR_IER(c->cid), 0x1);
    k3_tmr_counter_enable(tm, c->cid);

    rt_spin_unlock_irqrestore(&tm->lock, level);

    return RT_EOK;
}

void k3_timer_halt(struct k3_timer_counter *c)
{
    struct k3_timer *tm = c->tm;
    rt_base_t level;

    if (!tm->hw_ready)
        return;

    level = rt_spin_lock_irqsave(&tm->lock);
    k3_tmr_counter_disable(tm, c->cid);
    k3_tmr_wr(tm, K3_TMR_IER(c->cid), 0);
    rt_spin_unlock_irqrestore(&tm->lock, level);
}

/* ------------------------------------------------------------------ */
/* clock timer ops                                                     */
/* ------------------------------------------------------------------ */

static void k3_timer_core_init(struct rt_clock_timer_device *timer,
                               rt_uint32_t state)
{
    struct k3_timer_counter *c =
        rt_container_of(timer, struct k3_timer_counter, parent);

    if (!state)
        k3_timer_halt(c);
}

static rt_err_t k3_timer_core_start(struct rt_clock_timer_device *timer,
                                    rt_uint32_t cnt,
                                    rt_clock_timer_mode_t mode)
{
    struct k3_timer_counter *c =
        rt_container_of(timer, struct k3_timer_counter, parent);

    return k3_timer_program(c, cnt, mode == CLOCK_TIMER_MODE_PERIOD);
}

static void k3_timer_core_stop(struct rt_clock_timer_device *timer)
{
    k3_timer_halt(rt_container_of(timer, struct k3_timer_counter, parent));
}

static rt_uint32_t k3_timer_core_count(struct rt_clock_timer_device *timer)
{
    struct k3_timer_counter *c =
        rt_container_of(timer, struct k3_timer_counter, parent);

    return k3_tmr_rd(c->tm, K3_TMR_CR(c->cid));
}

static rt_err_t k3_timer_core_control(struct rt_clock_timer_device *timer,
                                      rt_uint32_t cmd, void *args)
{
    struct k3_timer_counter *c =
        rt_container_of(timer, struct k3_timer_counter, parent);

    switch (cmd) {
    case CLOCK_TIMER_CTRL_FREQ_SET:
        return -RT_ENOSYS;

    case CLOCK_TIMER_CTRL_STOP:
        k3_timer_halt(c);
        return RT_EOK;

    case CLOCK_TIMER_CTRL_INFO_GET:
        if (!args)
            return -RT_EINVAL;
        rt_memcpy(args, &c->info, sizeof(c->info));
        return RT_EOK;

    case CLOCK_TIMER_CTRL_MODE_SET:
        return RT_EOK;

    default:
        return -RT_EINVAL;
    }
}

/* Used when the block drives the clock_time event device. */
static const struct rt_clock_timer_ops k3_timer_event_ops = {
    .init      = k3_timer_core_init,
    .start     = k3_timer_core_start,
    .stop      = k3_timer_core_stop,
    .count_get = k3_timer_core_count,
    .control   = k3_timer_core_control,
};

/*
 * Used otherwise.  start stays NULL on purpose: rt_clock_timer_register keys
 * the clock_time event device off ops->start, so leaving it out guarantees the
 * hrtimer subsystem keeps using the tick and cannot be broken by a wrong
 * APLIC source number.
 */
static const struct rt_clock_timer_ops k3_timer_plain_ops = {
    .init      = k3_timer_core_init,
    .start     = RT_NULL,
    .stop      = k3_timer_core_stop,
    .count_get = k3_timer_core_count,
    .control   = k3_timer_core_control,
};

static void k3_timer_isr(int irq, void *param)
{
    struct k3_timer_counter *c = param;
    struct k3_timer *tm = c->tm;
    rt_uint32_t sr;

    sr = k3_tmr_rd(tm, K3_TMR_SR(c->cid));
    if (!(sr & 0x1))
        return;

    if (!c->periodic) {
        k3_tmr_counter_disable(tm, c->cid);
        k3_tmr_wr(tm, K3_TMR_IER(c->cid), 0);
    }

    /*
     * Status is write-1-to-clear and the line is level triggered, so a lost
     * clear would turn into an interrupt storm.  Re-check a few times; this
     * cannot delay like k3_tmr_wr_check() does, we are in interrupt context.
     */
    {
        rt_uint32_t retry = 8;

        do {
            k3_tmr_wr(tm, K3_TMR_ICR(c->cid), 0x1);
        } while ((k3_tmr_rd(tm, K3_TMR_SR(c->cid)) & 0x1) && --retry);
    }

    if (tm->as_event)
        rt_clock_timer_isr(&c->parent);

    if (c->cb)
        c->cb(c->cid, c->cb_arg);
}

/* ------------------------------------------------------------------ */
/* probe                                                               */
/* ------------------------------------------------------------------ */

static rt_err_t k3_timer_probe(struct rt_platform_device *pdev)
{
    struct rt_device *dev = &pdev->parent;
    struct rt_ofw_node *np = dev->ofw_node;
    struct k3_timer *tm;
    rt_uint32_t i, nr;
    rt_uint64_t size;
    rt_err_t err;

    if (rt_dm_dev_get_address(dev, 0, RT_NULL, &size) || size < 0x100)
        return -RT_EINVAL;

    tm = rt_calloc(1, sizeof(*tm));
    if (!tm)
        return -RT_ENOMEM;

    tm->base = rt_dm_dev_iomap(dev, 0);
    if (!tm->base) {
        err = -RT_EIO;
        goto fail;
    }

    if (rt_ofw_prop_read_u32(np, "spacemit,timer-id", &tm->id) ||
        tm->id >= K3_TMR_MAX_BLOCKS || k3_tmrs[tm->id]) {
        LOG_E("missing or duplicate spacemit,timer-id");
        err = -RT_EINVAL;
        goto fail;
    }

    nr = K3_TMR_MAX_COUNTERS;
    rt_ofw_prop_read_u32(np, "spacemit,timer-counters", &nr);
    if (nr == 0 || nr > K3_TMR_MAX_COUNTERS)
        nr = K3_TMR_MAX_COUNTERS;
    tm->nr_counters = nr;

    tm->fast_freq = K3_TMR_DEFAULT_FREQ;
    rt_ofw_prop_read_u32(np, "spacemit,timer-fastclk-frequency",
                         &tm->fast_freq);
    rt_ofw_prop_read_u32(np, "spacemit,timer-apb-frequency", &tm->apb_freq);

#ifdef BSP_TIMER_CLOCK_EVENT
    tm->as_event = RT_TRUE;
#else
    tm->as_event = RT_FALSE;
#endif

    tm->clk = rt_clk_get_by_name(dev, "func");
    if (rt_is_err_or_null(tm->clk))
        tm->clk = rt_clk_get_by_index(dev, 0);
    tm->clk_bus = rt_clk_get_by_name(dev, "bus");
    if (rt_is_err_or_null(tm->clk_bus))
        tm->clk_bus = rt_clk_get_by_index(dev, 1);
    tm->reset = rt_reset_control_get_by_index(dev, 0);

    if (rt_is_err_or_null(tm->clk) || rt_is_err_or_null(tm->clk_bus) ||
        rt_is_err_or_null(tm->reset)) {
        LOG_E("timer%u: clock/reset handle missing", tm->id);
        err = -RT_EIO;
        goto fail;
    }

    rt_spin_lock_init(&tm->lock);
    dev->user_data = tm;
    k3_tmrs[tm->id] = tm;

    for (i = 0; i < tm->nr_counters; i++) {
        struct k3_timer_counter *c = &tm->counters[i];
        rt_bool_t as_event;

        c->tm = tm;
        c->cid = i;
        rt_snprintf(c->name, sizeof(c->name), "timer%uc%u", tm->id, i);

        c->info.maxfreq = (rt_int32_t)tm->fast_freq;
        c->info.minfreq = (rt_int32_t)tm->fast_freq;
        c->info.maxcnt = K3_TMR_MAX_DELTA;
        c->info.cntmode = CLOCK_TIMER_CNTMODE_UP;

        /*
         * Only counter0 backs the clock_time event device.  Handing the event
         * ops to all three counters would let rt_clock_timer_register() pick
         * whichever one probed first as the clock_time owner; keeping it to
         * counter0 makes that deterministic and leaves c1/c2 as plain timers
         * that can be used independently.
         */
        as_event = tm->as_event && i == 0;

        c->parent.ops = as_event ? &k3_timer_event_ops
                                 : &k3_timer_plain_ops;
        c->parent.info = &c->info;

        /*
         * Every counter of a TIMERS block has its own interrupt line, per the
         * SpacemiT interrupt allocation table: TIMERS2 -> aplic_int[171/172/173]
         * for counters 0/1/2.  Ask for the per-counter entry first; fall back
         * to entry 0 for a board whose DT only carries the first line (the ISR
         * masks on the per-counter status bit, so a shared line still works).
         */
        c->irq = rt_dm_dev_get_irq(dev, (int)i);
        if (c->irq < 0 && i != 0)
            c->irq = rt_dm_dev_get_irq(dev, 0);

        /*
         * Cache the APLIC source number as well: the PIC hands out a system
         * irq that is offset by its irq_start (RT_MAX_IPI + the IMSIC slot),
         * so printing only the system irq makes a correct mapping look wrong.
         */
        {
            rt_uint32_t irq_cell[2];

            if (rt_ofw_prop_read_u32_array_index(np, "interrupts",
                                                 (int)i * 2, 2,
                                                 irq_cell) == 2) {
                c->src = irq_cell[0];
            } else {
                c->src = 0;
            }
        }
        if (c->irq >= 0) {
            rt_pic_attach_irq(c->irq, k3_timer_isr, c, c->name, RT_IRQ_F_NONE);
            rt_pic_irq_unmask(c->irq);
        }

        rt_clock_timer_register(&c->parent, c->name, c);

        if (c->irq >= 0) {
            LOG_I("%s registered, irq %d", c->name, c->irq);
        } else {
            LOG_I("%s registered, no irq (poll only)", c->name);
        }
    }

    LOG_I("timer%u probed (%u counters, clock_time event %s)",
          tm->id, tm->nr_counters, tm->as_event ? "on" : "off");

    /*
     * Safe here: spacemit_proxy_ready_init() blocks at init level 2.1 until
     * the CRU clk/reset endpoints are connected, and this runs at level 3.
     * A failure leaves the counters registered but unprogrammable.
     */
    if (k3_timer_hw_setup(tm) != RT_EOK) {
        LOG_W("timer%u: hardware bring-up failed, counters stay idle",
              tm->id);
        return RT_EOK;
    }

#ifdef BSP_TIMER_CLOCK_SOURCE
    if (tm->id == 2) {
        /*
         * counter0 must run in free-run mode for clock_source: the 32-bit
         * hardware counter wraps every 71.6 minutes at 1 MHz, and the
         * extension logic in k3_timer_source.c tracks overflows by reading
         * it on each get_counter() call. Disabling counter0 or letting the
         * event device stop it would break the extension.
         */
        k3_tmr_wr_check(tm, K3_TMR_CMR,
                        k3_tmr_rd(tm, K3_TMR_CMR) | (1U << 0),
                        1U << 0);
        k3_tmr_counter_enable(tm, 0);

        if (k3_timer_register_as_source(tm) != RT_EOK)
            LOG_W("timer%u: failed to register as clock_source", tm->id);
    }
#endif

    return RT_EOK;

fail:
    if (tm) {
        if (!rt_is_err_or_null(tm->reset))
            rt_reset_control_put(tm->reset);
        if (!rt_is_err_or_null(tm->clk_bus))
            rt_clk_put(tm->clk_bus);
        if (!rt_is_err_or_null(tm->clk))
            rt_clk_put(tm->clk);
        if (tm->base)
            rt_iounmap(tm->base);
        rt_free(tm);
    }

    return err;
}

static const struct rt_ofw_node_id k3_timer_ids[] = {
    { .compatible = "spacemit,k3-timer" },
    { }
};

static struct rt_platform_driver k3_timer_driver = {
    .name = "k3-timer",
    .ids = k3_timer_ids,
    .probe = k3_timer_probe,
};

static int k3_timer_register(void)
{
    int err;

    err = rt_platform_driver_register(&k3_timer_driver);
    if (err)
        return err;

    return RT_EOK;
}
INIT_DEVICE_EXPORT(k3_timer_register);
