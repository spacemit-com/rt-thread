/* SPDX-License-Identifier: Apache-2.0 */
/*
 * K3 APB timer (TIMERS2) self test, exported as the msh command `k3_timer`.
 * The commands use the public RT-Thread API; the helpers below poke TIMERS2
 * directly so a hardware failure can be told apart from a clock_time core
 * problem.
 *
 *   k3_timer dump                    register snapshot of TIMERS2
 *   k3_timer count                   counter runs and is monotonic
 *   k3_timer oneshot <us> [n]        n one-shot timeouts, latency stats
 *   k3_timer period <us> [n]         periodic timeout, jitter stats
 *   k3_timer api                     open/control/read + one-shot through /dev
 *   k3_timer irqscan [lo] [hi]       check the DTS source of counter2 fires
 */

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <stdlib.h>

#define DBG_TAG "k3test"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#include <drivers/clock_time.h>
#include <drivers/pic.h>

#include "k3_timer.h"

#define TIMER_BLOCK     2
#define TIMER_DEVNAME   "timer2c0"   /* used by nothing but diagnostics */
#define TEST_CID        1       /* counter 1 is not the clock_time event one */
#define TEST_DEVNAME    "timer2c1"   /* /dev node that maps to TEST_CID */
#define COUNT_CID       0       /* free-run counter used by `k3_timer count` */

/* ------------------------------------------------------------------ */
/* driver helpers                                                      */
/*                                                                     */
/* k3_timer.h exposes the block's register access, so the self test    */
/* can drive TIMERS2 without the clock_time core.  The helpers         */
/* below exist only here: nothing in the driver calls them.            */
/* ------------------------------------------------------------------ */

rt_inline rt_uint64_t read_rdtime(void)
{
    rt_uint64_t time;
    __asm__ volatile ("rdtime %0" : "=r"(time));
    return time;
}

static rt_bool_t k3_timer_is_ready(rt_uint32_t id)
{
    if (id >= K3_TMR_MAX_BLOCKS || !k3_tmrs[id])
    {
        return RT_FALSE;
    }

    return k3_tmrs[id]->hw_ready;
}

/* Force a bring-up attempt outside the background thread (thread context). */
static rt_err_t k3_timer_bringup(rt_uint32_t id)
{
    if (id >= K3_TMR_MAX_BLOCKS || !k3_tmrs[id])
    {
        return -RT_ENOENT;
    }

    return k3_timer_hw_setup(k3_tmrs[id]);
}

static rt_uint32_t k3_timer_rate(rt_uint32_t id)
{
    if (id >= K3_TMR_MAX_BLOCKS || !k3_tmrs[id])
    {
        return 0;
    }

    return k3_tmrs[id]->rate;
}

/*
 * Free-run counting without any match/interrupt.  Needed because a disabled
 * counter does not advance: reading CRn of a counter whose CER bit is clear
 * always returns the frozen (usually zero) value.
 */
static rt_err_t k3_timer_count_start(rt_uint32_t id, rt_uint32_t cid)
{
    struct k3_timer *tm;
    rt_base_t level;

    if (id >= K3_TMR_MAX_BLOCKS || cid >= K3_TMR_MAX_COUNTERS)
    {
        return -RT_EINVAL;
    }

    tm = k3_tmrs[id];
    if (!tm || !tm->hw_ready)
    {
        return -RT_EBUSY;
    }

    level = rt_spin_lock_irqsave(&tm->lock);

    k3_tmr_counter_disable(tm, cid);
    k3_tmr_wr(tm, K3_TMR_IER(cid), 0);
    k3_tmr_wr(tm, K3_TMR_ICR(cid), K3_TMR_ICR_ALL);
    k3_tmr_wr_check(tm, K3_TMR_CMR, k3_tmr_rd(tm, K3_TMR_CMR) | (1U << cid),
                    1U << cid);         /* free-run, wraps at 2^32 */
    k3_tmr_wr(tm, K3_TMR_PLVR(cid), 0);
    k3_tmr_wr(tm, K3_TMR_PLCR(cid), 0);
    k3_tmr_counter_enable(tm, cid);
    tm->counters[cid].counting = RT_TRUE;

    rt_spin_unlock_irqrestore(&tm->lock, level);

    return RT_EOK;
}

static void k3_timer_count_stop(rt_uint32_t id, rt_uint32_t cid)
{
    struct k3_timer *tm;

    if (id >= K3_TMR_MAX_BLOCKS || cid >= K3_TMR_MAX_COUNTERS)
    {
        return;
    }

    tm = k3_tmrs[id];
    if (!tm)
    {
        return;
    }

    k3_tmr_counter_disable(tm, cid);
    tm->counters[cid].counting = RT_FALSE;
}

static rt_uint32_t k3_timer_raw_count(rt_uint32_t id, rt_uint32_t cid)
{
    struct k3_timer *tm;

    if (id >= K3_TMR_MAX_BLOCKS || cid >= K3_TMR_MAX_COUNTERS)
    {
        return 0;
    }

    tm = k3_tmrs[id];
    if (!tm || !tm->hw_ready)
    {
        return 0;
    }

    return k3_tmr_rd(tm, K3_TMR_CR(cid));
}

/*
 * Status register readback (RO).  Exposed so the self test can tell "the
 * counter never reached the match value" apart from "the match fired but the
 * interrupt never arrived" - two failures that look identical from CR alone.
 */
static rt_uint32_t k3_timer_raw_status(rt_uint32_t id, rt_uint32_t cid)
{
    struct k3_timer *tm;

    if (id >= K3_TMR_MAX_BLOCKS || cid >= K3_TMR_MAX_COUNTERS)
    {
        return 0;
    }

    tm = k3_tmrs[id];
    if (!tm || !tm->hw_ready)
    {
        return 0;
    }

    return k3_tmr_rd(tm, K3_TMR_SR(cid));
}

/* Interrupt enable + match value, so the test can verify its own arming. */
static rt_uint32_t k3_timer_raw_ier(rt_uint32_t id, rt_uint32_t cid)
{
    struct k3_timer *tm;

    if (id >= K3_TMR_MAX_BLOCKS || cid >= K3_TMR_MAX_COUNTERS)
    {
        return 0;
    }

    tm = k3_tmrs[id];
    if (!tm || !tm->hw_ready)
    {
        return 0;
    }

    return k3_tmr_rd(tm, K3_TMR_IER(cid));
}

/*
 * Arm a counter with an optional completion callback.  Works regardless of
 * whether the clock_time core owns the counter, which is what makes the self
 * test independent of CONFIG_BSP_TIMER_CLOCK_EVENT.
 */
static rt_err_t k3_timer_test_start(rt_uint32_t id, rt_uint32_t cid, rt_uint32_t ticks,
                             rt_bool_t periodic,
                             void (*cb)(rt_uint32_t cid, void *arg), void *arg)
{
    struct k3_timer *tm;
    rt_err_t err;

    if (id >= K3_TMR_MAX_BLOCKS || cid >= K3_TMR_MAX_COUNTERS)
    {
        return -RT_EINVAL;
    }

    tm = k3_tmrs[id];
    if (!tm)
    {
        return -RT_ENOENT;
    }

    err = k3_timer_hw_setup(tm);
    if (err && !tm->hw_ready)
    {
        return err;
    }

    tm->counters[cid].cb = cb;
    tm->counters[cid].cb_arg = arg;

    return k3_timer_program(&tm->counters[cid], ticks, periodic);
}

static void k3_timer_test_stop(rt_uint32_t id, rt_uint32_t cid)
{
    struct k3_timer *tm;

    if (id >= K3_TMR_MAX_BLOCKS || cid >= K3_TMR_MAX_COUNTERS)
    {
        return;
    }

    tm = k3_tmrs[id];
    if (!tm)
    {
        return;
    }

    tm->counters[cid].cb = RT_NULL;
    k3_timer_halt(&tm->counters[cid]);
}

/*
 * ------------------------------------------------------------------
 * APLIC source discovery
 * ------------------------------------------------------------------
 *
 * The APLIC source number of TIMERS2..TIMERS7 is not published, so the DTS
 * carries a best guess.  This routine tests one candidate at a time: it
 * attaches a throw-away handler on that source, fires a one-shot on counter 2
 * (which the self test never uses), and reports how many interrupts arrived.
 *
 * Safety rules:
 *  - sources known to belong to Linux are refused, unmasking one of those
 *    would raise a level interrupt nobody clears and storm the core;
 *  - the handler clears every TIMERS status bit, so a probe on a source that
 *    is actually ours can never leave the line asserted;
 *  - counter 2 is stopped and the handler detached before returning.
 *
 * A source has to be translated before it reaches the PIC: rt_pic_attach_irq()
 * takes the system irq, and the PIC maps it linearly from hwirq, so the two
 * differ by pic->irq_start.  Attaching the source as-is lands irq_start lines
 * lower, which is how "source 177 fired" was reported for TIMERS2 counter2 when
 * 177 was that counter's own system irq the whole time.
 */

#define K3_TMR_SCAN_MS      20
#define K3_TMR_SCAN_CID     2

static volatile rt_uint32_t k3_scan_hits;

static void k3_timer_scan_isr(int irq, void *param)
{
    struct k3_timer *tm = param;
    rt_uint32_t i;

    RT_UNUSED(irq);

    for (i = 0; i < K3_TMR_MAX_COUNTERS; i++)
    {
        k3_tmr_wr(tm, K3_TMR_ICR(i), 0x1);
    }

    k3_scan_hits++;
}

/* Sources the Linux side is known to drive.  Probing one of these would
 * unmask a foreign level interrupt and spin the CPU. */
static const rt_uint16_t k3_tmr_linux_src[] =
{
    7, 8, 9, 10, 11, 12, 13, 14,
    /* 23..35: TIMERS0/TIMERS1 counters, Secure TIMERS, PMU TIMERS + PMU WDT.
     * These blocks all belong to the Linux domain, never unmask them here. */
    23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35,
    37, 38, 39, 42, 58, 60, 64, 72,
};

static rt_int32_t k3_timer_probe_irq(rt_uint32_t id, rt_int32_t src)
{
    struct k3_timer *tm;
    struct k3_timer_counter *c0;
    rt_uint32_t i, w;
    rt_int32_t irq, off, hits;

    if (id >= K3_TMR_MAX_BLOCKS || !(tm = k3_tmrs[id]))
    {
        return -RT_ENOENT;
    }

    if (!tm->hw_ready)
    {
        if (k3_timer_hw_setup(tm) != RT_EOK)
        {
            return -RT_EBUSY;
        }
    }

    if (src <= 0 || src > 1023)
    {
        return -RT_EINVAL;
    }

    for (i = 0; i < RT_ARRAY_SIZE(k3_tmr_linux_src); i++)
    {
        if ((rt_int32_t)k3_tmr_linux_src[i] == src)
        {
            LOG_W("source %d is used by Linux, refusing to probe it", (int)src);
            return -RT_EBUSY;
        }
    }

    /*
     * probe() cached both numbers for counter 0, so the difference is the
     * PIC's irq_start and does not depend on the DTS guessing the source
     * right: rt_dm_dev_get_irq() adds the same offset to whatever it reads.
     */
    c0 = &tm->counters[0];
    if (c0->irq < 0 || c0->src == 0)
    {
        LOG_W("no DT interrupt for counter0, cannot map source %d to an irq",
              (int)src);
        return -RT_ENOENT;
    }
    off = c0->irq - (rt_int32_t)c0->src;
    irq = src + off;

    /* Quiet counter 2 (or whatever K3_TMR_SCAN_CID points at). */
    k3_tmr_counter_disable(tm, K3_TMR_SCAN_CID);
    k3_tmr_wr(tm, K3_TMR_IER(K3_TMR_SCAN_CID), 0);
    k3_tmr_wr(tm, K3_TMR_ICR(K3_TMR_SCAN_CID), K3_TMR_ICR_ALL);

    if (rt_pic_attach_irq(irq, k3_timer_scan_isr, tm, "tmrscan", RT_IRQ_F_NONE) != RT_EOK)
    {
        return -RT_EINVAL;
    }
    rt_pic_irq_unmask(irq);

    k3_scan_hits = 0;

    /* One-shot, 1000 ticks: ~1 ms on the 1 MHz fast clock. */
    k3_tmr_wr(tm, K3_TMR_TN_MM(K3_TMR_SCAN_CID, 0), 999);
    k3_tmr_wr(tm, K3_TMR_PLVR(K3_TMR_SCAN_CID), 0);
    k3_tmr_wr(tm, K3_TMR_PLCR(K3_TMR_SCAN_CID), 0);
    k3_tmr_wr(tm, K3_TMR_ICR(K3_TMR_SCAN_CID), K3_TMR_ICR_ALL);
    k3_tmr_wr(tm, K3_TMR_IER(K3_TMR_SCAN_CID), 0x1);
    k3_tmr_counter_enable(tm, K3_TMR_SCAN_CID);

    for (w = 0; w < K3_TMR_SCAN_MS && k3_scan_hits == 0; w++)
    {
        rt_thread_mdelay(1);
    }

    /* Stop everything first, only then take the handler away. */
    k3_tmr_counter_disable(tm, K3_TMR_SCAN_CID);
    k3_tmr_wr(tm, K3_TMR_IER(K3_TMR_SCAN_CID), 0);
    k3_tmr_wr(tm, K3_TMR_ICR(K3_TMR_SCAN_CID), K3_TMR_ICR_ALL);
    rt_pic_irq_mask(irq);
    rt_pic_detach_irq(irq, tm);

    hits = (rt_int32_t)k3_scan_hits;

    LOG_I("source %d (irq %d): %d interrupts in %u ms", (int)src, (int)irq,
          (int)hits, (unsigned)K3_TMR_SCAN_MS);

    return hits;
}

static void k3_timer_dump(rt_uint32_t id)
{
    struct k3_timer *tm;
    rt_uint32_t i;

    if (id >= K3_TMR_MAX_BLOCKS || !(tm = k3_tmrs[id]))
    {
        rt_kprintf("timer%u not registered\n", id);
        return;
    }

    rt_kprintf("timer%u base=%p hw_ready=%d rate=%u apb=%u counters=%u event=%d\n",
               tm->id, tm->base, tm->hw_ready, tm->rate, tm->apb_freq,
               tm->nr_counters, tm->as_event);

    if (!tm->hw_ready)
    {
        rt_kprintf("  clocks not enabled yet (bring-up thread waits for Linux)\n");
        return;
    }

    rt_kprintf("  CER=0x%08x CMR=0x%08x CCR=0x%08x\n",
               k3_tmr_rd(tm, K3_TMR_CER), k3_tmr_rd(tm, K3_TMR_CMR),
               k3_tmr_rd(tm, K3_TMR_CCR));

    for (i = 0; i < tm->nr_counters; i++)
    {
        rt_kprintf("  c%u: irq=%d (APLIC src %u) CR=0x%08x SR=0x%x IER=0x%x TN=0x%08x\n",
                   i, tm->counters[i].irq, tm->counters[i].src,
                   k3_tmr_rd(tm, K3_TMR_CR(i)),
                   k3_tmr_rd(tm, K3_TMR_SR(i)),
                   k3_tmr_rd(tm, K3_TMR_IER(i)),
                   k3_tmr_rd(tm, K3_TMR_TN_MM(i, 0)));
    }
}

/* ------------------------------------------------------------------ */
/* timer                                                               */
/* ------------------------------------------------------------------ */

struct test_ctx
{
    struct rt_semaphore sem;
    volatile rt_uint32_t fired;
    rt_int64_t first_us;
    rt_int64_t last_us;
    rt_uint32_t min_gap;
    rt_uint32_t max_gap;
    rt_uint64_t sum_gap;
};

static struct test_ctx tctx;

/*
 * rt_tick_get() only has RT_TICK_PER_SECOND (100 -> 10 ms) resolution, which
 * is coarser than everything this test measures: a 10 ms one-shot would always
 * report exactly "10000 us" and the 1 ms period jitter would quantise to 0 or
 * 10000.  Time stamp with rdtime instead (CLOCK_TIMER_FREQ = 24 MHz, 41 ns).
 */
static rt_int64_t now_us(void)
{
    rt_uint64_t t;

    __asm__ __volatile__("rdtime %0" : "=r"(t));

    return (rt_int64_t)(t * 1000000ULL / (rt_uint64_t)CLOCK_TIMER_FREQ);
}

static void test_cb(rt_uint32_t cid, void *arg)
{
    rt_int64_t t = now_us();
    rt_uint32_t gap;

    RT_UNUSED(cid);
    RT_UNUSED(arg);

    if (tctx.fired)
    {
        gap = (rt_uint32_t)(t - tctx.last_us);
        tctx.sum_gap += gap;
        if (gap < tctx.min_gap)
        {
            tctx.min_gap = gap;
        }
        if (gap > tctx.max_gap)
        {
            tctx.max_gap = gap;
        }
    }
    else
    {
        tctx.first_us = t;
    }

    tctx.last_us = t;
    tctx.fired++;

    rt_sem_release(&tctx.sem);
}

static int timer_wait_ready(void)
{
    rt_uint32_t i;

    for (i = 0; i < 40; i++)
    {
        if (k3_timer_is_ready(TIMER_BLOCK))
        {
            return 0;
        }
        if (k3_timer_bringup(TIMER_BLOCK) == RT_EOK)
        {
            return 0;
        }
        rt_thread_mdelay(500);
    }

    rt_kprintf("TIMERS%d never became ready: the Linux clock proxy is not answering.\n",
               TIMER_BLOCK);
    rt_kprintf("check on the Linux side: ls /sys/class/rpmsg/  (expect spacemit-clock)\n");
    rt_kprintf("and on this side: cru_proxy service  (expect clock=1 reset=1)\n");

    return -1;
}

static int cmd_timer_oneshot(int argc, char **argv)
{
    rt_uint32_t us, n, i, rate, ticks, rounds = 0;
    rt_int64_t t0, lo_us = -1, hi_us = 0, sum_us = 0, el;

    if (argc < 3)
    {
        rt_kprintf("usage: k3_timer oneshot <us> [count]\n");
        return -1;
    }

    us = (rt_uint32_t)strtoul(argv[2], RT_NULL, 0);
    n = (argc > 3) ? (rt_uint32_t)strtoul(argv[3], RT_NULL, 0) : 10U;
    if (!us || !n)
    {
        return -1;
    }

    if (timer_wait_ready())
    {
        return -1;
    }

    rate = k3_timer_rate(TIMER_BLOCK);
    ticks = (rt_uint32_t)(((rt_uint64_t)us * rate) / 1000000ULL);
    if (ticks < 5)
    {
        ticks = 5;
    }

    rt_sem_init(&tctx.sem, "tkt", 0, RT_IPC_FLAG_PRIO);
    tctx.fired = 0;
    tctx.last_us = 0;

    rt_kprintf("oneshot: request %u us -> %u ticks @ %u Hz, %u rounds\n",
               us, ticks, rate, n);

    for (i = 0; i < n; i++)
    {
        t0 = now_us();
        if (k3_timer_test_start(TIMER_BLOCK, TEST_CID, ticks, RT_FALSE, test_cb, RT_NULL) != RT_EOK)
        {
            rt_kprintf("  #%u start failed\n", i);
            break;
        }

        /* Wait 2x the requested period plus 20 ms of slack. */
        if (rt_sem_take(&tctx.sem, rt_tick_from_millisecond((rt_int32_t)(us / 1000U * 2U + 20U))) != RT_EOK)
        {
            k3_timer_test_stop(TIMER_BLOCK, TEST_CID);
            rt_kprintf("  #%u no interrupt within %u us -> wrong APLIC source?\n",
                       i, us * 2U + 20000U);
            break;
        }

        /*
         * Measure each round against its own arm, not the gap to the previous
         * fire: between rounds there is a 2 ms delay and a line of output, so
         * a cross-round gap says nothing about the one-shot accuracy.
         */
        el = now_us() - t0;
        if (lo_us < 0 || el < lo_us)
        {
            lo_us = el;
        }
        if (el > hi_us)
        {
            hi_us = el;
        }
        sum_us += el;
        rounds++;

        rt_kprintf("  #%u elapsed %lld us (want %u)\n", i, (long long)el, us);
        rt_thread_mdelay(2);
    }

    if (rounds)
    {
        rt_kprintf("elapsed min %lld us, mean %lld us, max %lld us over %u rounds\n",
                   (long long)lo_us, (long long)(sum_us / rounds),
                   (long long)hi_us, rounds);
    }

    rt_sem_detach(&tctx.sem);

    return 0;
}

static int cmd_timer_period(int argc, char **argv)
{
    rt_uint32_t us, n, i, rate, ticks;
    rt_int64_t t0;

    if (argc < 3)
    {
        rt_kprintf("usage: k3_timer period <us> [count]\n");
        return -1;
    }

    us = (rt_uint32_t)strtoul(argv[2], RT_NULL, 0);
    n = (argc > 3) ? (rt_uint32_t)strtoul(argv[3], RT_NULL, 0) : 100U;
    if (!us)
    {
        return -1;
    }

    if (timer_wait_ready())
    {
        return -1;
    }

    rate = k3_timer_rate(TIMER_BLOCK);
    ticks = (rt_uint32_t)(((rt_uint64_t)us * rate) / 1000000ULL);
    if (ticks < 5)
    {
        ticks = 5;
    }

    rt_sem_init(&tctx.sem, "tkt", 0, RT_IPC_FLAG_PRIO);
    tctx.fired = 0;
    tctx.min_gap = 0xffffffffU;
    tctx.max_gap = 0;
    tctx.sum_gap = 0;
    tctx.last_us = 0;

    rt_kprintf("period: %u us -> %u ticks @ %u Hz, collecting %u irqs\n",
               us, ticks, rate, n);

    t0 = now_us();
    if (k3_timer_test_start(TIMER_BLOCK, TEST_CID, ticks, RT_TRUE, test_cb, RT_NULL) != RT_EOK)
    {
        rt_kprintf("start failed\n");
        rt_sem_detach(&tctx.sem);
        return -1;
    }

    for (i = 0; i < n; i++)
    {
        if (rt_sem_take(&tctx.sem, rt_tick_from_millisecond((rt_int32_t)(us / 1000U * 4U + 50U))) != RT_EOK)
        {
            rt_kprintf("  only %u irqs before timeout\n", i);
            break;
        }
        if ((i % 20U) == 19U)
        {
            rt_kprintf("  ... %u irqs\n", i + 1);
        }
    }

    k3_timer_test_stop(TIMER_BLOCK, TEST_CID);

    /*
     * The total includes arming and the progress lines, so it is only a
     * sanity figure; the period itself is the gap between fires.
     */
    rt_kprintf("fired %u irqs in %lld us total\n",
               tctx.fired, (long long)(now_us() - t0));
    if (tctx.fired >= 2)
    {
        rt_kprintf("gap min %u us, mean %u us, max %u us over %u irqs\n",
                   tctx.min_gap,
                   (rt_uint32_t)(tctx.sum_gap / (tctx.fired - 1U)),
                   tctx.max_gap, tctx.fired);
    }

    rt_sem_detach(&tctx.sem);

    return 0;
}

static int cmd_timer_count(void)
{
    rt_uint32_t a, b;
    int i;

    if (timer_wait_ready())
    {
        return -1;
    }

    rt_kprintf("raw counter%d @ %u Hz (free-run, 1 MHz -> 1 tick = 1 us)\n",
               COUNT_CID, k3_timer_rate(TIMER_BLOCK));

    if (k3_timer_count_start(TIMER_BLOCK, COUNT_CID) != RT_EOK)
    {
        rt_kprintf("could not start counter%d\n", COUNT_CID);
        return -1;
    }

    for (i = 0; i < 5; i++)
    {
        a = k3_timer_raw_count(TIMER_BLOCK, COUNT_CID);
        rt_hw_us_delay(1000);
        b = k3_timer_raw_count(TIMER_BLOCK, COUNT_CID);
        rt_kprintf("  %u -> %u (+%u, want ~1000 us + up to 2 us of call overhead)\n",
                   a, b, (rt_uint32_t)(b - a));
    }

    k3_timer_count_stop(TIMER_BLOCK, COUNT_CID);

    return 0;
}

/*
 * APLIC source numbers are documented in the SpacemiT interrupt allocation
 * table: TIMERS2 counters are aplic_int[171]/[172]/[173] and its WDT is
 * [178]/[179].  The defaults reflect that; the sweep stays available for
 * boards with a different mapping.
 */
static int cmd_timer_irqscan(int argc, char **argv)
{
    struct k3_timer *tm;
    rt_int32_t lo = 171, hi = 179, src, hits;
    rt_bool_t found = RT_FALSE;

    if (argc >= 3)
    {
        lo = (rt_int32_t)strtol(argv[2], RT_NULL, 0);
        hi = (argc >= 4) ? (rt_int32_t)strtol(argv[3], RT_NULL, 0) : lo;
    }

    if (timer_wait_ready())
    {
        return -1;
    }

    tm = k3_tmrs[TIMER_BLOCK];

    rt_kprintf("scanning APLIC sources %d..%d against TIMERS%d counter%d\n",
               (int)lo, (int)hi, TIMER_BLOCK, K3_TMR_SCAN_CID);

    for (src = lo; src <= hi; src++)
    {
        hits = k3_timer_probe_irq(TIMER_BLOCK, src);
        if (hits < 0)
        {
            rt_kprintf("  src %3d : skipped (%d)\n", (int)src, (int)hits);
            continue;
        }

        rt_kprintf("  src %3d : %d irqs %s\n", (int)src, (int)hits,
                   hits ? "<== counter2's own line" : "");
        if (hits > 0)
        {
            found = RT_TRUE;
            break;
        }
    }

    if (found)
    {
        if ((rt_int32_t)tm->counters[K3_TMR_SCAN_CID].src == src)
        {
            rt_kprintf("\nsource %d is where the DTS registers counter%d, and it\n"
                       "really delivers the interrupt: routing agrees.\n",
                       (int)src, K3_TMR_SCAN_CID);
        }
        else
        {
            rt_kprintf("\nsource %d fired, but the DTS puts counter%d on source %u.\n"
                       "Fix the `interrupts = <%d 4>;` entry for timer2 in\n"
                       "board/k3/k3-rtthread.dts, then rebuild.\n",
                       (int)src, K3_TMR_SCAN_CID,
                       tm->counters[K3_TMR_SCAN_CID].src, (int)src);
        }
    }
    else
    {
        rt_kprintf("\nnothing answered.  The line may be routed to the RTOS\n"
                   "domain by OpenSBI elsewhere; check the rdomain node\n"
                   "or ask for the TIMERS APLIC source table.\n");
    }

    return 0;
}

/*
 * Full open -> control -> read loop over /dev/timer2c1.
 *
 * `write()` is deliberately NOT part of the required path.  The driver keeps
 * ops->start == NULL unless BSP_TIMER_CLOCK_EVENT is enabled, because
 * rt_clock_timer_register() promotes whichever timer has ops->start into the
 * clock_time *event* device, which would reroute hrtimer.  In that default
 * configuration rt_clock_timer_write() bails out with `return 0` (see
 * components/drivers/clock_time/clock_timer.c), so calling write() only ever
 * proves that the switch is off - not that the driver is broken.
 *
 * The counter itself is started through the driver API (same register sequence
 * write() would use), then read() is exercised so the clock_time value
 * conversion path is covered too.
 */
static struct rt_semaphore api_sem;
static volatile rt_bool_t api_fired;

static void api_cb(rt_uint32_t cid, void *arg)
{
    RT_UNUSED(cid);
    RT_UNUSED(arg);

    api_fired = RT_TRUE;
    rt_sem_release(&api_sem);
}

/*
 * End-to-end check of the clock_time path, split into three questions that
 * fail for different reasons, so the output points at exactly one layer:
 *
 *   1. rate  - does CR advance at the declared 1 MHz?      (CR vs busy wait)
 *   2. read  - does clock_time convert CR to sec/usec?      (rt_clock_timerval)
 *   3. irq   - does the programmed match reach the ISR?     (sem + latency)
 *
 * Everything is timed with rdtime / rt_hw_us_delay (busy wait).  An earlier
 * version used rt_thread_mdelay() and mixed the 10 ms RTOS tick granularity
 * into a microsecond measurement, which is how "CR advanced 1659 in 5 ms"
 * looked like a driver bug.
 *
 * write() is deliberately NOT part of the required path.  The driver keeps
 * ops->start == NULL unless BSP_TIMER_CLOCK_EVENT is enabled, because
 * rt_clock_timer_register() promotes whichever timer has ops->start into the
 * clock_time *event* device, which would reroute hrtimer.  In that default
 * configuration rt_clock_timer_write() bails out with `return 0` (see
 * components/drivers/clock_time/clock_timer.c), so calling write() only ever
 * proves that the switch is off - not that the driver is broken.
 */
static int cmd_timer_api(void)
{
    static const rt_uint32_t window_us[] = { 1000, 10000 };
    rt_device_t dev;
    struct rt_clock_timerval tv;
    struct rt_clock_timer_info info;
    rt_clock_timer_mode_t mode = CLOCK_TIMER_MODE_ONESHOT;
    rt_uint32_t rate, ticks, hz;
    rt_uint32_t raw0, raw1;
    rt_int32_t rd_us;
    rt_int64_t t_arm;
    rt_err_t err;
    rt_ssize_t n;
    int k;

    dev = rt_device_find(TEST_DEVNAME);
    if (!dev)
    {
        rt_kprintf("%s not found\n", TEST_DEVNAME);
        return -1;
    }

    if (timer_wait_ready())
    {
        return -1;
    }

    rate = k3_timer_rate(TIMER_BLOCK);
    rt_kprintf("device '%s' (counter %d), block rate %u Hz (1 tick = %u us)\n",
               TEST_DEVNAME, TEST_CID, rate, rate ? 1000000U / rate : 0U);

    err = rt_device_open(dev, RT_DEVICE_OFLAG_RDWR);
    if (err != RT_EOK)
    {
        rt_kprintf("open failed: %d\n", (int)err);
        return -1;
    }

    /* ---- control: INFO_GET / MODE_SET through the framework ---------------- */
    rt_memset(&info, 0, sizeof(info));
    err = rt_device_control(dev, CLOCK_TIMER_CTRL_INFO_GET, &info);
    if (err != RT_EOK)
    {
        rt_kprintf("control(INFO_GET) failed: %d\n", (int)err);
        rt_device_close(dev);
        return -1;
    }
    rt_kprintf("info: maxfreq=%d minfreq=%d maxcnt=%u cntmode=%s\n",
               info.maxfreq, info.minfreq, info.maxcnt,
               (info.cntmode == CLOCK_TIMER_CNTMODE_UP) ? "up" : "down");

    err = rt_device_control(dev, CLOCK_TIMER_CTRL_MODE_SET, &mode);
    if (err != RT_EOK)
    {
        rt_kprintf("control(MODE_SET) failed: %d\n", (int)err);
        rt_device_close(dev);
        return -1;
    }

    /*
     * ---- 1+2) free-run this counter, then compare CR, the clock_time
     * conversion and wall time in the same window -------------------------
     */
    err = k3_timer_count_start(TIMER_BLOCK, TEST_CID);
    if (err != RT_EOK)
    {
        rt_kprintf("count_start failed: %d\n", (int)err);
        rt_device_close(dev);
        return -1;
    }
    rt_hw_us_delay(100);                       /* let the first tick land */

    for (k = 0; k < (int)(sizeof(window_us) / sizeof(window_us[0])); k++)
    {
        rt_int64_t w0 = now_us();

        raw0 = k3_timer_raw_count(TIMER_BLOCK, TEST_CID);
        rt_hw_us_delay(window_us[k]);
        raw1 = k3_timer_raw_count(TIMER_BLOCK, TEST_CID);
        hz = (rt_uint32_t)((rt_uint64_t)(raw1 - raw0) * 1000000ULL / window_us[k]);

        rt_kprintf("rate: CR %u -> %u in %u us busy wait = %u Hz (wall %lld us, declared %u)\n",
                   raw0, raw1, window_us[k], hz,
                   (long long)(now_us() - w0), rate);

        /*
         * Keep CR readouts either side of read(): in ONESHOT mode the
         * clock_time core returns CR / freq directly (overflow is forced to 0),
         * i.e. the time elapsed since count_start(), not the current window.
         * Bracketing the call proves the conversion is faithful instead of
         * comparing it against the wrong expected value.
         */
        raw0 = k3_timer_raw_count(TIMER_BLOCK, TEST_CID);
        tv.sec = 0;
        tv.usec = 0;
        n = rt_device_read(dev, 0, &tv, sizeof(tv));
        raw1 = k3_timer_raw_count(TIMER_BLOCK, TEST_CID);
        if (n != sizeof(tv))
        {
            rt_kprintf("  read() failed: %d (expected %d)\n", (int)n, (int)sizeof(tv));
            k3_timer_count_stop(TIMER_BLOCK, TEST_CID);
            rt_device_close(dev);
            return -1;
        }

        rd_us = tv.sec * 1000000 + tv.usec;
        /*
         * Allow 1 us of slack on either side: clock_timer_read() converts
         * through a float (cnt / (float)freq) and truncates the usec, so a
         * faithful conversion can still read 1 us below the CR it came from.
         * A wider gap is a real conversion error.
         */
        rt_kprintf("  read(): %d.%06d s = %d us, bracketed by CR %u..%u us -> %s\n",
                   tv.sec, tv.usec, rd_us, raw0, raw1,
                   (rd_us + 1 >= (rt_int32_t)raw0 &&
                    rd_us <= (rt_int32_t)raw1 + 1) ?
                   "inside window, conversion OK" : "OUTSIDE window, conversion wrong");
    }
    k3_timer_count_stop(TIMER_BLOCK, TEST_CID);

    /* ---- 3) arm a 10 ms one-shot and wait for the ISR -------------------- */
    rt_sem_init(&api_sem, "api", 0, RT_IPC_FLAG_PRIO);
    api_fired = RT_FALSE;

    ticks = rate / 100U;                       /* 10 ms at the declared rate */
    if (ticks < 5U)
    {
        ticks = 5U;
    }

    err = k3_timer_test_start(TIMER_BLOCK, TEST_CID, ticks, RT_FALSE,
                              api_cb, RT_NULL);
    if (err != RT_EOK)
    {
        rt_kprintf("oneshot start failed: %d\n", (int)err);
        rt_sem_detach(&api_sem);
        rt_device_close(dev);
        return -1;
    }
    t_arm = now_us();

    if (rt_sem_take(&api_sem, rt_tick_from_millisecond(1000)) == RT_EOK)
    {
        rt_kprintf("oneshot: %u ticks (%u us at %u Hz) -> irq after %lld us\n",
                   ticks, (rt_uint32_t)((rt_uint64_t)ticks * 1000000ULL / rate), rate,
                   (long long)(now_us() - t_arm));
        rt_kprintf("  after ISR: CR=%u SR=0x%x IER=0x%x (SR bit0 must be 0)\n",
                   k3_timer_raw_count(TIMER_BLOCK, TEST_CID),
                   k3_timer_raw_status(TIMER_BLOCK, TEST_CID),
                   k3_timer_raw_ier(TIMER_BLOCK, TEST_CID));
    }
    else
    {
        rt_kprintf("oneshot: no interrupt within 1000 ms, %u ticks never matched\n", ticks);
        rt_kprintf("  while armed: CR=%u SR=0x%x IER=0x%x\n",
                   k3_timer_raw_count(TIMER_BLOCK, TEST_CID),
                   k3_timer_raw_status(TIMER_BLOCK, TEST_CID),
                   k3_timer_raw_ier(TIMER_BLOCK, TEST_CID));
        rt_kprintf("  SR&1 set, no irq  -> APLIC line/unmask problem: k3_timer irqscan 171 173\n");
        rt_kprintf("  SR&1 clear, CR<TN -> counter never reached the match: clock/reset issue\n");
    }

    k3_timer_test_stop(TIMER_BLOCK, TEST_CID);
    rt_sem_detach(&api_sem);

    /* ---- informational: what write() does in this configuration ---------- */
    tv.sec = 0;
    tv.usec = 10000;
    n = rt_device_write(dev, 0, &tv, sizeof(tv));
    if (n == sizeof(tv))
    {
        rt_kprintf("write: 10 ms one-shot accepted (BSP_TIMER_CLOCK_EVENT is ON,\n"
                   "       this block owns the clock_time event device)\n");
    }
    else
    {
        rt_kprintf("write: rejected (returned %d) - expected, ops->start is NULL\n", (int)n);
        rt_kprintf("       the block is NOT the clock_time event device"
                   " (BSP_TIMER_CLOCK_EVENT off)\n");
        rt_kprintf("       that is the safe default: an event device reroutes"
                   " hrtimer onto this block\n");
        rt_kprintf("       open/control/read above is the supported path\n");
    }

    rt_device_close(dev);

    return 0;
}

#ifdef BSP_TIMER_CLOCK_SOURCE
static int cmd_timer_hrtimer(void)
{
    struct rt_clock_hrtimer timer;
    rt_uint64_t freq, start_cnt, end_cnt, target_cycles;
    rt_uint64_t rdtime_start, rdtime_end, rdtime_freq;
    rt_uint64_t elapsed_cycles, elapsed_us;
    rt_uint64_t rdtime_elapsed, rdtime_us;
    rt_int64_t deviation;
    unsigned long i;

    freq = rt_clock_time_get_freq();
    if (freq == 0) {
        LOG_E("Clock source frequency is 0");
        return -1;
    }

    /* RISC-V rdtime typically runs at a fixed frequency (e.g., 24 MHz on K3) */
    rdtime_freq = 24000000ULL;

    LOG_I("K3 clock source frequency: %llu Hz", freq);
    LOG_I("rdtime reference frequency: %llu Hz", rdtime_freq);

    /* Calculate cycles for 500us: (freq * 500) / 1000000 */
    target_cycles = (freq * 500) / 1000000;
    LOG_I("Target cycles for 500us: %llu", target_cycles);

    rt_clock_hrtimer_delay_init(&timer);

    for (i = 0; i < 5; i++) {
        LOG_I("=== Test round %lu ===", i + 1);

        /* Get start counter values from both sources */
        start_cnt = rt_clock_time_get_counter();
        rdtime_start = read_rdtime();

        /* Sleep for target_cycles using rt_clock_hrtimer_sleep */
        rt_clock_hrtimer_sleep(&timer, target_cycles);

        /* Get end counter values from both sources */
        end_cnt = rt_clock_time_get_counter();
        rdtime_end = read_rdtime();

        /* Calculate elapsed time from K3 clock source */
        elapsed_cycles = end_cnt - start_cnt;
        elapsed_us = (elapsed_cycles * 1000000ULL) / freq;

        /* Calculate elapsed time from rdtime */
        rdtime_elapsed = rdtime_end - rdtime_start;
        rdtime_us = (rdtime_elapsed * 1000000ULL) / rdtime_freq;

        LOG_I("K3 source: %llu cycles -> %llu us (target: 500 us)",
              elapsed_cycles, elapsed_us);
        LOG_I("rdtime ref: %llu cycles -> %llu us",
              rdtime_elapsed, rdtime_us);

        /* Check if elapsed time is within acceptable range (500us ± 20us) */
        if (elapsed_us < 480 || elapsed_us > 520) {
            LOG_E("Test FAILED: K3 source elapsed time %llu us out of range (expected 500 +/- 20 us)",
                  elapsed_us);
            LOG_E("Deviation: %lld us (max allowed: +/-20 us)",
                  (rt_int64_t)elapsed_us - 500);
            rt_clock_hrtimer_detach(&timer);
            return -1;
        }

        /* Compare K3 source against rdtime reference */
        deviation = (rt_int64_t)elapsed_us - (rt_int64_t)rdtime_us;
        LOG_I("K3 vs rdtime deviation: %lld us", deviation);

        /* Check if K3 source matches rdtime within ±20 us */
        if (deviation < -20 || deviation > 20) {
            LOG_E("Test FAILED: K3 source drift from rdtime: %lld us (max allowed: +/-20 us)",
                  deviation);
            rt_clock_hrtimer_detach(&timer);
            return -1;
        }

        LOG_I("Test passed: within +/-20 us tolerance");

        rt_thread_mdelay(100);
    }

    rt_clock_hrtimer_detach(&timer);

    LOG_I("K3 hrtimer test completed successfully");
    return 0;
}
#else
static int cmd_timer_hrtimer(void)
{
    rt_kprintf("BSP_TIMER_CLOCK_SOURCE not enabled\n");
    return -1;
}
#endif /* BSP_TIMER_CLOCK_SOURCE */

static void k3_timer_usage(void)
{
    rt_kprintf("usage:\n");
    rt_kprintf("  k3_timer dump                    registers + irq/APLIC source per counter\n");
    rt_kprintf("  k3_timer count\n");
    rt_kprintf("  k3_timer oneshot <us> [count]\n");
    rt_kprintf("  k3_timer period <us> [count]\n");
    rt_kprintf("  k3_timer api\n");
    rt_kprintf("  k3_timer irqscan [lo] [hi]  probe APLIC sources (default 171..179)\n");
    rt_kprintf("  k3_timer hrtimer                 hrtimer 500us sleep test with rdtime comparison\n");
}

static int cmd_k3_timer(int argc, char **argv)
{
    if (argc < 2)
    {
        k3_timer_usage();
        return -1;
    }

    if (!rt_strcmp(argv[1], "dump"))
    {
        k3_timer_dump(TIMER_BLOCK);
        return 0;
    }
    if (!rt_strcmp(argv[1], "count"))
    {
        return cmd_timer_count();
    }
    if (!rt_strcmp(argv[1], "oneshot"))
    {
        return cmd_timer_oneshot(argc, argv);
    }
    if (!rt_strcmp(argv[1], "period"))
    {
        return cmd_timer_period(argc, argv);
    }
    if (!rt_strcmp(argv[1], "api"))
    {
        return cmd_timer_api();
    }
    if (!rt_strcmp(argv[1], "irqscan"))
    {
        return cmd_timer_irqscan(argc, argv);
    }
    if (!rt_strcmp(argv[1], "hrtimer"))
    {
        return cmd_timer_hrtimer();
    }

    k3_timer_usage();

    return -1;
}
MSH_CMD_EXPORT_ALIAS(cmd_k3_timer, k3_timer, K3 timer self test);
