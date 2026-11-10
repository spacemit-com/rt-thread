/*
 * RT latency performance test
 *
 * Includes:
 * - periodic task wakeup latency per thread (cyclictest-style absolute deadline)
 * - multi-thread priority preemption latency
 * - semaphore/mutex/mailbox/message queue wakeup latency
 * - interrupt-to-thread wakeup latency approximation by hard timer callback
 * - RT-Thread timer accuracy
 * - hrtimer expiry to callback execution latency
 */

#include <rtthread.h>
#include <rthw.h>
#include <stdlib.h>
#include <spacemit_sdk_soc.h>
#include <drivers/clock_time.h>

#define RTLAT_SAMPLE_COUNT          1000U
#define RTLAT_STACK_SIZE            8192
#define RTLAT_CTRL_PRIO             9
#define RTLAT_WORKER_PRIO           8
#define RTLAT_LOW_PRIO              15
#define RTLAT_TIMESLICE             10
#define RTLAT_1MS_PERIOD_MS         1
#define RTLAT_1MS_WARMUP_COUNT      20U
#define RTLAT_TIMER_PERIOD_MS       1
#define RTLAT_PREEMPT_ROUNDS        1000U
#define RTLAT_IPC_ROUNDS            1000U
#define RTLAT_MBOX_SIZE             8U
#define RTLAT_PRINT_EACH_RECORD     0
#define RTLAT_PRINT_RECORDS         0
#define RTLAT_WAKEUP_PERIOD_US      1000U
#define RTLAT_WAKEUP_MAX_THREADS    16U
#define RTLAT_WAKEUP_MAX_US         2000U
#define RTLAT_WAKEUP_BUCKETS        (RTLAT_WAKEUP_MAX_US + 2U)
#ifdef RT_USING_SMP
#define RTLAT_CPU_NR                RT_CPUS_NR
#else
#define RTLAT_CPU_NR                1U
#endif
#ifdef RT_USING_MESSAGEQUEUE
#define RTLAT_MQ_MSG_SIZE           sizeof(rt_uint32_t)
#define RTLAT_MQ_POOL_SIZE          (RTLAT_MQ_MSG_SIZE * 8U + sizeof(void *) * 8U)
#endif

#define RTLAT_ABS_DIFF(a, b)        (((a) > (b)) ? ((a) - (b)) : ((b) - (a)))
/* Hard timers run in the CPU0 tick ISR, keep wakeup on the same CPU. */
#define RTLAT_CPU                   0

static void rtlat_bind_cpu(rt_thread_t thread, rt_uint32_t cpu)
{
#ifdef RT_USING_SMP
    rt_thread_control(thread, RT_THREAD_CTRL_BIND_CPU, (void *)(rt_size_t)cpu);
#else
    (void)thread;
    (void)cpu;
#endif
}

struct rtlat_stat
{
    rt_uint64_t min_ticks;
    rt_uint64_t max_ticks;
    rt_uint64_t total_ticks;
    rt_uint64_t *records;
    rt_uint32_t max_records;
    rt_uint32_t samples;
};

struct rtlat_wakeup_ctx
{
    rt_uint32_t cpu;
    rt_uint32_t samples;
    rt_uint32_t missed;
    rt_uint32_t done;
    rt_uint32_t sleep_err;
    rt_uint32_t skipped;
    rt_uint64_t period_rd;
    rt_uint64_t min_rd;
    rt_uint64_t max_rd;
    rt_uint64_t total_rd;
    rt_uint32_t *hist;
};

static rt_uint32_t rtlat_wakeup_threads = 1U;
static rt_uint32_t rtlat_wakeup_period_us = RTLAT_WAKEUP_PERIOD_US;
static rt_uint32_t rtlat_wakeup_samples = RTLAT_SAMPLE_COUNT;
static rt_uint32_t rtlat_wakeup_prio = RTLAT_WORKER_PRIO;
static rt_uint32_t *rtlat_wakeup_cpu_map = RT_NULL;
static rt_uint32_t rtlat_wakeup_cpu_cnt = 0U;
static struct rt_semaphore rtlat_wakeup_done;

static struct rt_semaphore rtlat_sem;
static struct rt_mutex rtlat_mutex;
static struct rt_mailbox rtlat_mb;
#ifdef RT_USING_MESSAGEQUEUE
static struct rt_messagequeue rtlat_mq;
#endif
static struct rt_timer rtlat_timer;
static struct rt_timer rtlat_irq_timer;
static rt_ubase_t rtlat_mb_pool[RTLAT_MBOX_SIZE];
#ifdef RT_USING_MESSAGEQUEUE
static rt_uint8_t rtlat_mq_pool[RTLAT_MQ_POOL_SIZE];
#endif
static rt_uint64_t rtlat_signal_ticks;
static rt_uint64_t rtlat_irq_signal_ticks;
static rt_uint32_t rtlat_timer_count;
static struct rtlat_stat rtlat_timer_stat;
static volatile rt_bool_t rtlat_running;

static rt_uint64_t rtlat_preempt_records[RTLAT_PREEMPT_ROUNDS];
static rt_uint64_t rtlat_sem_records[RTLAT_IPC_ROUNDS];
static rt_uint64_t rtlat_mutex_records[RTLAT_IPC_ROUNDS];
static rt_uint64_t rtlat_mbox_records[RTLAT_IPC_ROUNDS];
#ifdef RT_USING_MESSAGEQUEUE
static rt_uint64_t rtlat_mq_records[RTLAT_IPC_ROUNDS];
#endif
static rt_uint64_t rtlat_irq_records[RTLAT_SAMPLE_COUNT];
static rt_uint64_t rtlat_timer_records[RTLAT_SAMPLE_COUNT];

static struct rtlat_stat rtlat_preempt_stat = { .records = rtlat_preempt_records, .max_records = RTLAT_PREEMPT_ROUNDS };
static struct rtlat_stat rtlat_ipc_stats[4] = {
    { .records = rtlat_sem_records, .max_records = RTLAT_IPC_ROUNDS },
    { .records = rtlat_mutex_records, .max_records = RTLAT_IPC_ROUNDS },
    { .records = rtlat_mbox_records, .max_records = RTLAT_IPC_ROUNDS },
#ifdef RT_USING_MESSAGEQUEUE
    { .records = rtlat_mq_records, .max_records = RTLAT_IPC_ROUNDS },
#else
    { .records = RT_NULL, .max_records = 0U },
#endif
};
static struct rtlat_stat rtlat_irq_stat = { .records = rtlat_irq_records, .max_records = RTLAT_SAMPLE_COUNT };

/*
 * hrtimer expiry to callback latency.
 * deadline is taken before arming, the callback timestamps on entry.
 * Both use rdtime, the clock_time source, so the delay is in rdtime counts.
 * The event device arming the hardware is a separate 1 MHz APB counter.
 */
struct rtlat_hrtimer_ctx
{
    struct rt_hrtimer *timer;
    rt_uint64_t deadline_rd;
    rt_uint64_t last_expires;
    rt_uint64_t phase_ticks;
    struct rt_completion completion;
    struct rtlat_stat stat;
    volatile rt_uint32_t callback_count;
    volatile rt_uint32_t callback_cpu;
    volatile rt_uint32_t callback_owner;
    volatile rt_uint32_t owner_mask;
    rt_bool_t measure_latency;
    rt_bool_t phase_ok;
};

static rt_uint64_t rtlat_hrtimer_records[RTLAT_SAMPLE_COUNT];
static struct rtlat_stat rtlat_hrtimer_stat;

static rt_uint64_t rtlat_now_ticks(void)
{
    return SysTimer_GetLoadValue();
}

static rt_uint32_t rtlat_ticks_to_us(rt_uint64_t ticks)
{
    return (rt_uint32_t)(ticks * 1000000ULL / SOC_TIMER_FREQ);
}

static void rtlat_stat_reset(struct rtlat_stat *stat)
{
    stat->min_ticks = 0xffffffffffffffffULL;
    stat->max_ticks = 0ULL;
    stat->total_ticks = 0ULL;
    stat->samples = 0U;
}

static void rtlat_stat_add(struct rtlat_stat *stat, rt_uint64_t ticks)
{
    if (stat->samples < stat->max_records && stat->records != RT_NULL) {
        stat->records[stat->samples] = ticks;
    }

#if RTLAT_PRINT_EACH_RECORD
    rt_kprintf("[RTLAT] record=%u us\n", rtlat_ticks_to_us(ticks));
#endif

    if (ticks < stat->min_ticks) {
        stat->min_ticks = ticks;
    }
    if (ticks > stat->max_ticks) {
        stat->max_ticks = ticks;
    }
    stat->total_ticks += ticks;
    stat->samples++;
}

static void rtlat_print_stat(const char *name, const struct rtlat_stat *stat)
{
    rt_uint64_t avg_ticks;

    if (stat->samples == 0U) {
        rt_kprintf("[RTLAT] %-18s no sample\n", name);
        return;
    }

    avg_ticks = stat->total_ticks / stat->samples;
    rt_kprintf("[RTLAT] %-18s samples=%u min=%u us avg=%u us max=%u us\n",
               name,
               stat->samples,
               rtlat_ticks_to_us(stat->min_ticks),
               rtlat_ticks_to_us(avg_ticks),
               rtlat_ticks_to_us(stat->max_ticks));
}

static void rtlat_print_records(const char *name, const struct rtlat_stat *stat)
{
    rt_uint32_t i;
    rt_uint32_t count = stat->samples;

    if (stat->records == RT_NULL || stat->max_records == 0U) {
        return;
    }

    if (count > stat->max_records) {
        count = stat->max_records;
    }

    rt_kprintf("[RTLAT] %-18s records(us):", name);
    for (i = 0; i < count; i++) {
        if ((i % 16U) == 0U) {
            rt_kprintf("\n[RTLAT]   %04u:", i);
        }
        rt_kprintf(" %u", rtlat_ticks_to_us(stat->records[i]));
    }
    rt_kprintf("\n");
}

static void rtlat_print_result(const char *name, const struct rtlat_stat *stat)
{
    rtlat_print_stat(name, stat);
#if RTLAT_PRINT_RECORDS
    rtlat_print_records(name, stat);
#else
    (void)name;
#endif
}

static void rtlat_preempt_worker(void *parameter)
{
    struct rtlat_stat *stat = (struct rtlat_stat *)parameter;

    while (rtlat_running) {
        rt_sem_take(&rtlat_sem, RT_WAITING_FOREVER);
        if (!rtlat_running) {
            break;
        }
        if (rtlat_signal_ticks != 0ULL) {
            rtlat_stat_add(stat, rtlat_now_ticks() - rtlat_signal_ticks);
            rtlat_signal_ticks = 0ULL;
        }
    }
}

static void rtlat_low_busy_worker(void *parameter)
{
    volatile rt_uint32_t spin = 0U;
    (void)parameter;

    while (rtlat_running) {
        spin++;
        if ((spin & 0x3ffU) == 0U) {
            rt_thread_yield();
        }
    }
}

static void rtlat_ipc_worker(void *parameter)
{
    struct rtlat_stat *stat = (struct rtlat_stat *)parameter;
    rt_ubase_t value;
#ifdef RT_USING_MESSAGEQUEUE
    rt_uint32_t msg;
#endif

    while (rtlat_running) {
        if (rt_sem_take(&rtlat_sem, RT_WAITING_FOREVER) == RT_EOK) {
            if (!rtlat_running) {
                break;
            }
            rtlat_stat_add(&stat[0], rtlat_now_ticks() - rtlat_signal_ticks);
            rtlat_signal_ticks = 0ULL;
        }
        if (rt_mutex_take(&rtlat_mutex, RT_WAITING_FOREVER) == RT_EOK) {
            if (!rtlat_running) {
                rt_mutex_release(&rtlat_mutex);
                break;
            }
            rtlat_stat_add(&stat[1], rtlat_now_ticks() - rtlat_signal_ticks);
            rtlat_signal_ticks = 0ULL;
            rt_mutex_release(&rtlat_mutex);
        }
        if (rt_mb_recv(&rtlat_mb, &value, RT_WAITING_FOREVER) == RT_EOK) {
            if (!rtlat_running) {
                break;
            }
            rtlat_stat_add(&stat[2], rtlat_now_ticks() - rtlat_signal_ticks);
            rtlat_signal_ticks = 0ULL;
        }
#ifdef RT_USING_MESSAGEQUEUE
        /* rt_mq_recv returns the message length, not RT_EOK */
        if (rt_mq_recv(&rtlat_mq, &msg, sizeof(msg), RT_WAITING_FOREVER) >= 0) {
            if (!rtlat_running) {
                break;
            }
            rtlat_stat_add(&stat[3], rtlat_now_ticks() - rtlat_signal_ticks);
            rtlat_signal_ticks = 0ULL;
        }
#endif
    }
}

static void rtlat_irq_timer_cb(void *parameter)
{
    (void)parameter;

    rtlat_irq_signal_ticks = rtlat_now_ticks();
    rt_sem_release(&rtlat_sem);
}

static void rtlat_irq_worker(void *parameter)
{
    struct rtlat_stat *stat = (struct rtlat_stat *)parameter;

    while (rtlat_running) {
        rt_sem_take(&rtlat_sem, RT_WAITING_FOREVER);
        if (!rtlat_running) {
            break;
        }
        if (rtlat_irq_signal_ticks != 0ULL) {
            rtlat_stat_add(stat, rtlat_now_ticks() - rtlat_irq_signal_ticks);
            rtlat_irq_signal_ticks = 0ULL;
        }
    }
}

static void rtlat_accuracy_timer_cb(void *parameter)
{
    rt_uint64_t *last_ticks = (rt_uint64_t *)parameter;
    rt_uint64_t now = rtlat_now_ticks();
    rt_uint64_t period_ticks = (rt_uint64_t)SOC_TIMER_FREQ * RTLAT_TIMER_PERIOD_MS / 1000ULL;

    if (*last_ticks != 0ULL) {
        rtlat_stat_add(&rtlat_timer_stat, RTLAT_ABS_DIFF(now - *last_ticks, period_ticks));
    }
    *last_ticks = now;
    rtlat_timer_count++;
}

static void rtlat_hrtimer_cb(void *parameter)
{
    struct rtlat_hrtimer_ctx *ctx = (struct rtlat_hrtimer_ctx *)parameter;
    rt_uint64_t now = rtlat_now_ticks();
    rt_uint32_t count = ctx->callback_count++;

    ctx->callback_cpu = (rt_uint32_t)rt_hw_cpu_id();
    ctx->callback_owner = __atomic_load_n(&ctx->timer->owner_cpu, __ATOMIC_ACQUIRE);
    if (ctx->callback_owner < 32U)
        ctx->owner_mask |= 1U << ctx->callback_owner;
    if (ctx->measure_latency)
    {
        rtlat_stat_add(&ctx->stat, now - ctx->deadline_rd);
    }
    if (count != 0U && ctx->phase_ticks != 0ULL &&
        ctx->timer->expires - ctx->last_expires != ctx->phase_ticks)
    {
        ctx->phase_ok = RT_FALSE;
    }
    ctx->last_expires = ctx->timer->expires;
    rt_completion_done(&ctx->completion);
}

static void rtlat_wakeup_sleep(struct rtlat_wakeup_ctx *ctx, struct rt_clock_hrtimer *timer,
                               rt_uint64_t deadline_rd)
{
    rt_uint64_t now = rtlat_now_ticks();

    if (deadline_rd > now) {
        rt_uint64_t ns = (deadline_rd - now) * 1000000000ULL / SOC_TIMER_FREQ;
        rt_err_t err;

        if (ns == 0ULL) {
            ns = 1ULL;
        }
        err = rt_clock_hrtimer_ndelay(timer, (unsigned long)ns);
        if (err == -RT_EINVAL) {
            /* shortcut: remaining time below clock resolution, wait one tick */
            ns = 1000000000ULL / RT_TICK_PER_SECOND;
            err = rt_clock_hrtimer_ndelay(timer, (unsigned long)ns);
        }
        if (err != RT_EOK) {
            ctx->sleep_err++;
        }
    } else {
        ctx->skipped++;
    }
}

static void rtlat_wakeup_record(struct rtlat_wakeup_ctx *ctx, rt_uint64_t lat_rd)
{
    rt_uint32_t us = rtlat_ticks_to_us(lat_rd);

    if (us > RTLAT_WAKEUP_MAX_US) {
        us = RTLAT_WAKEUP_MAX_US + 1U;
    }
    ctx->hist[us]++;

    if (lat_rd < ctx->min_rd) {
        ctx->min_rd = lat_rd;
    }
    if (lat_rd > ctx->max_rd) {
        ctx->max_rd = lat_rd;
    }
    ctx->total_rd += lat_rd;
    ctx->done++;
}

static rt_uint32_t rtlat_wakeup_percentile(const struct rtlat_wakeup_ctx *ctx, rt_uint32_t pct)
{
    rt_uint32_t target;
    rt_uint32_t acc = 0U;
    rt_uint32_t i;

    if (ctx->done == 0U) {
        return 0U;
    }

    target = (ctx->done * pct + 99U) / 100U;
    if (target == 0U) {
        target = 1U;
    }

    for (i = 0U; i < RTLAT_WAKEUP_BUCKETS; i++) {
        acc += ctx->hist[i];
        if (acc >= target) {
            return i;
        }
    }

    return RTLAT_WAKEUP_MAX_US + 1U;
}

static void rtlat_wakeup_entry(void *parameter)
{
    struct rtlat_wakeup_ctx *ctx = (struct rtlat_wakeup_ctx *)parameter;
    struct rt_clock_hrtimer timer;
    rt_uint64_t next_rd;
    rt_uint32_t i;

    rt_clock_hrtimer_delay_init(&timer);

    next_rd = rtlat_now_ticks();
    for (i = 0; i < RTLAT_1MS_WARMUP_COUNT; i++) {
        next_rd += ctx->period_rd;
        rtlat_wakeup_sleep(ctx, &timer, next_rd);
    }

    for (i = 0; i < ctx->samples; i++) {
        rt_uint64_t wake_rd;
        rt_int64_t lat_rd;

        next_rd += ctx->period_rd;
        rtlat_wakeup_sleep(ctx, &timer, next_rd);

        wake_rd = rtlat_now_ticks();
        lat_rd = (rt_int64_t)(wake_rd - next_rd);
        if (lat_rd < 0) {
            lat_rd = 0;
        }

        if ((rt_uint64_t)lat_rd >= ctx->period_rd) {
            ctx->missed++;
        }
        rtlat_wakeup_record(ctx, (rt_uint64_t)lat_rd);
    }

    rt_clock_hrtimer_delay_detach(&timer);
    rt_sem_release(&rtlat_wakeup_done);
}

static void rtlat_print_wakeup(const struct rtlat_wakeup_ctx *ctx, rt_uint32_t count)
{
    rt_uint32_t i;

    for (i = 0U; i < count; i++) {
        const struct rtlat_wakeup_ctx *c = &ctx[i];

        if (c->done == 0U) {
            continue;
        }

        rt_kprintf("[RTLAT] cpu%u samples=%u missed=%u min=%u avg=%u p50=%u p90=%u p99=%u max=%u us sleep_err=%u skipped=%u\n",
                   c->cpu,
                   c->done,
                   c->missed,
                   rtlat_ticks_to_us(c->min_rd),
                   rtlat_ticks_to_us(c->total_rd / c->done),
                   rtlat_wakeup_percentile(c, 50U),
                   rtlat_wakeup_percentile(c, 90U),
                   rtlat_wakeup_percentile(c, 99U),
                   rtlat_ticks_to_us(c->max_rd),
                   c->sleep_err,
                   c->skipped);
    }
}

static void rtlat_test_wakeup_latency(void)
{
    struct rtlat_wakeup_ctx *ctx;
    rt_thread_t *threads;
    rt_uint32_t hist_size;
    rt_uint32_t created = 0U;
    rt_uint32_t i;

    ctx = (struct rtlat_wakeup_ctx *)rt_malloc(sizeof(struct rtlat_wakeup_ctx) * rtlat_wakeup_threads);
    threads = (rt_thread_t *)rt_malloc(sizeof(rt_thread_t) * rtlat_wakeup_threads);
    if (ctx == RT_NULL || threads == RT_NULL) {
        rt_kprintf("[RTLAT] wakeup latency alloc failed\n");
        if (ctx != RT_NULL) {
            rt_free(ctx);
        }
        if (threads != RT_NULL) {
            rt_free(threads);
        }
        return;
    }

    rt_memset(ctx, 0, sizeof(struct rtlat_wakeup_ctx) * rtlat_wakeup_threads);
    rt_memset(threads, 0, sizeof(rt_thread_t) * rtlat_wakeup_threads);
    hist_size = RTLAT_WAKEUP_BUCKETS * sizeof(rt_uint32_t);

    for (i = 0U; i < rtlat_wakeup_threads; i++) {
        ctx[i].cpu = (rtlat_wakeup_cpu_map != RT_NULL)
                         ? rtlat_wakeup_cpu_map[i % rtlat_wakeup_cpu_cnt]
                         : (i % RTLAT_CPU_NR);
        ctx[i].samples = rtlat_wakeup_samples;
        ctx[i].period_rd = (rt_uint64_t)rtlat_wakeup_period_us * SOC_TIMER_FREQ / 1000000ULL;
        ctx[i].min_rd = 0xffffffffffffffffULL;
        ctx[i].hist = (rt_uint32_t *)rt_malloc(hist_size);
        if (ctx[i].hist == RT_NULL) {
            rt_kprintf("[RTLAT] wakeup latency hist alloc failed\n");
            goto out;
        }
        rt_memset(ctx[i].hist, 0, hist_size);
    }

    rt_kprintf("[RTLAT] wakeup latency threads=%u period=%u us samples=%u priority=%u cpu_map=",
               rtlat_wakeup_threads, rtlat_wakeup_period_us, rtlat_wakeup_samples, rtlat_wakeup_prio);
    for (i = 0U; i < rtlat_wakeup_threads; i++) {
        rt_kprintf("%s%u", (i == 0U) ? "" : ",", ctx[i].cpu);
    }
    rt_kprintf("\n");

    rt_sem_init(&rtlat_wakeup_done, "rtlwkd", 0, RT_IPC_FLAG_PRIO);

    for (i = 0U; i < rtlat_wakeup_threads; i++) {
        char name[RT_NAME_MAX];

        rt_snprintf(name, sizeof(name), "rtlwk%u", i);
        threads[i] = rt_thread_create(name, rtlat_wakeup_entry, &ctx[i],
                                      RTLAT_STACK_SIZE, rtlat_wakeup_prio, RTLAT_TIMESLICE);
        if (threads[i] == RT_NULL) {
            rt_kprintf("[RTLAT] wakeup latency thread create failed\n");
            break;
        }
        rtlat_bind_cpu(threads[i], ctx[i].cpu);
        rt_thread_startup(threads[i]);
        created++;
    }

    {
        rt_uint32_t per_ms = (rtlat_wakeup_period_us / 1000U) + 1U;
        rt_tick_t timeout = rt_tick_from_millisecond(rtlat_wakeup_samples * per_ms * 3U + 5000U);

        for (i = 0U; i < created; i++) {
            if (rt_sem_take(&rtlat_wakeup_done, timeout) != RT_EOK) {
                /* Workers may still reference ctx, do not free here */
                rt_kprintf("[RTLAT] wakeup latency wait timeout, buffers not freed\n");
                return;
            }
        }
    }

    rtlat_print_wakeup(ctx, rtlat_wakeup_threads);

    rt_sem_detach(&rtlat_wakeup_done);

out:
    if (rtlat_wakeup_cpu_map != RT_NULL) {
        rt_free(rtlat_wakeup_cpu_map);
        rtlat_wakeup_cpu_map = RT_NULL;
        rtlat_wakeup_cpu_cnt = 0U;
    }
    for (i = 0U; i < rtlat_wakeup_threads; i++) {
        if (ctx[i].hist != RT_NULL) {
            rt_free(ctx[i].hist);
        }
    }
    rt_free(ctx);
    rt_free(threads);
}

static void rtlat_test_preempt(void)
{
    rt_thread_t high_thread;
    rt_thread_t low_thread;
    rt_uint32_t i;

    rtlat_stat_reset(&rtlat_preempt_stat);
    rt_sem_init(&rtlat_sem, "rtlsem", 0, RT_IPC_FLAG_PRIO);
    rtlat_running = RT_TRUE;

    high_thread = rt_thread_create("rtlp_hi", rtlat_preempt_worker, &rtlat_preempt_stat,
                                   RTLAT_STACK_SIZE, RTLAT_WORKER_PRIO, RTLAT_TIMESLICE);
    low_thread = rt_thread_create("rtlp_lo", rtlat_low_busy_worker, RT_NULL,
                                  RTLAT_STACK_SIZE, RTLAT_LOW_PRIO, RTLAT_TIMESLICE);
    if (high_thread == RT_NULL || low_thread == RT_NULL) {
        rt_kprintf("[RTLAT] preempt test thread create failed\n");
        rtlat_running = RT_FALSE;
        rt_sem_detach(&rtlat_sem);
        return;
    }

    rtlat_bind_cpu(high_thread, RTLAT_CPU);
    rtlat_bind_cpu(low_thread, RTLAT_CPU);
    rt_thread_startup(high_thread);
    rt_thread_startup(low_thread);
    rt_thread_mdelay(10);

    for (i = 0; i < RTLAT_PREEMPT_ROUNDS; i++) {
        rtlat_signal_ticks = rtlat_now_ticks();
        rt_sem_release(&rtlat_sem);
        while (rtlat_signal_ticks != 0ULL) {
            rt_thread_yield();
        }
    }

    rtlat_running = RT_FALSE;
    rt_sem_release(&rtlat_sem);
    rt_thread_mdelay(10);
    rt_sem_detach(&rtlat_sem);
}

static void rtlat_test_ipc(void)
{
    rt_thread_t worker;
    rt_uint32_t i;
#ifdef RT_USING_MESSAGEQUEUE
    rt_uint32_t msg = 0x5a5a5a5aU;
#endif

    for (i = 0; i < 4U; i++) {
        rtlat_stat_reset(&rtlat_ipc_stats[i]);
    }

    rt_sem_init(&rtlat_sem, "rtlsm2", 0, RT_IPC_FLAG_PRIO);
    rt_mutex_init(&rtlat_mutex, "rtlmtx", RT_IPC_FLAG_PRIO);
    rt_mb_init(&rtlat_mb, "rtlmb", rtlat_mb_pool, RTLAT_MBOX_SIZE, RT_IPC_FLAG_PRIO);
#ifdef RT_USING_MESSAGEQUEUE
    rt_mq_init(&rtlat_mq, "rtlmq", rtlat_mq_pool, RTLAT_MQ_MSG_SIZE,
               sizeof(rtlat_mq_pool), RT_IPC_FLAG_PRIO);
#endif
    rtlat_running = RT_TRUE;

    worker = rt_thread_create("rtlipc", rtlat_ipc_worker, rtlat_ipc_stats,
                              RTLAT_STACK_SIZE, RTLAT_WORKER_PRIO, RTLAT_TIMESLICE);
    if (worker == RT_NULL) {
        rt_kprintf("[RTLAT] ipc test thread create failed\n");
        rtlat_running = RT_FALSE;
        goto out;
    }

    rt_mutex_take(&rtlat_mutex, RT_WAITING_FOREVER);
    rtlat_bind_cpu(worker, RTLAT_CPU);
    rt_thread_startup(worker);
    rt_thread_mdelay(10);

    for (i = 0; i < RTLAT_IPC_ROUNDS; i++) {
        rtlat_signal_ticks = rtlat_now_ticks();
        rt_sem_release(&rtlat_sem);
        while (rtlat_signal_ticks != 0ULL) {
            rt_thread_yield();
        }

        rtlat_signal_ticks = rtlat_now_ticks();
        rt_mutex_release(&rtlat_mutex);
        while (rtlat_signal_ticks != 0ULL) {
            rt_thread_yield();
        }
        rt_mutex_take(&rtlat_mutex, RT_WAITING_FOREVER);

        rtlat_signal_ticks = rtlat_now_ticks();
        rt_mb_send(&rtlat_mb, 1U);
        while (rtlat_signal_ticks != 0ULL) {
            rt_thread_yield();
        }

#ifdef RT_USING_MESSAGEQUEUE
        rtlat_signal_ticks = rtlat_now_ticks();
        rt_mq_send(&rtlat_mq, &msg, sizeof(msg));
        while (rtlat_signal_ticks != 0ULL) {
            rt_thread_yield();
        }
#endif
    }

    rtlat_running = RT_FALSE;
    rtlat_signal_ticks = 0ULL;
    rt_sem_release(&rtlat_sem);
    rt_mutex_release(&rtlat_mutex);
    rt_mb_send(&rtlat_mb, 0U);
#ifdef RT_USING_MESSAGEQUEUE
    rt_mq_send(&rtlat_mq, &msg, sizeof(msg));
#endif
    rt_thread_mdelay(10);

out:
#ifdef RT_USING_MESSAGEQUEUE
    rt_mq_detach(&rtlat_mq);
#endif
    rt_mb_detach(&rtlat_mb);
    rt_mutex_detach(&rtlat_mutex);
    rt_sem_detach(&rtlat_sem);
}

static void rtlat_test_irq_wakeup(void)
{
    rt_thread_t worker;
    rt_tick_t timer_tick = rt_tick_from_millisecond(RTLAT_TIMER_PERIOD_MS);

    rtlat_stat_reset(&rtlat_irq_stat);
    rt_sem_init(&rtlat_sem, "rtlirq", 0, RT_IPC_FLAG_PRIO);
    rtlat_running = RT_TRUE;
    rtlat_irq_signal_ticks = 0ULL;

    worker = rt_thread_create("rtlirq", rtlat_irq_worker, &rtlat_irq_stat,
                              RTLAT_STACK_SIZE, RTLAT_WORKER_PRIO, RTLAT_TIMESLICE);
    if (worker == RT_NULL) {
        rt_kprintf("[RTLAT] irq wakeup test thread create failed\n");
        rtlat_running = RT_FALSE;
        rt_sem_detach(&rtlat_sem);
        return;
    }

    rt_timer_init(&rtlat_irq_timer, "rtlirqtm", rtlat_irq_timer_cb, RT_NULL,
                  timer_tick, RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_HARD_TIMER);
    rtlat_bind_cpu(worker, RTLAT_CPU);
    rt_thread_startup(worker);
    rt_timer_start(&rtlat_irq_timer);

    while (rtlat_irq_stat.samples < RTLAT_SAMPLE_COUNT) {
        rt_thread_mdelay(1);
    }

    rt_timer_stop(&rtlat_irq_timer);
    rtlat_running = RT_FALSE;
    rt_sem_release(&rtlat_sem);
    rt_thread_mdelay(10);
    rt_timer_detach(&rtlat_irq_timer);
    rt_sem_detach(&rtlat_sem);
}

static void rtlat_test_timer_accuracy(void)
{
    rt_uint64_t last_ticks = 0ULL;
    rt_tick_t timer_tick = rt_tick_from_millisecond(RTLAT_TIMER_PERIOD_MS);

    rtlat_timer_stat.records = rtlat_timer_records;
    rtlat_timer_stat.max_records = RTLAT_SAMPLE_COUNT;
    rtlat_stat_reset(&rtlat_timer_stat);
    rtlat_timer_count = 0U;
    rt_timer_init(&rtlat_timer, "rtltimer", rtlat_accuracy_timer_cb, &last_ticks,
                  timer_tick, RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_HARD_TIMER);
    rt_timer_start(&rtlat_timer);

    while (rtlat_timer_count < (RTLAT_SAMPLE_COUNT + 1U)) {
        rt_thread_mdelay(1);
    }

    rt_timer_stop(&rtlat_timer);
    rt_timer_detach(&rtlat_timer);
}

static void rtlat_test_hrtimer_latency(void)
{
    struct rt_hrtimer timer;
    struct rtlat_hrtimer_ctx ctx;
    struct rt_hrtimer update_timer;
    struct rtlat_hrtimer_ctx update_ctx;
    struct rt_hrtimer fanout[4];
    struct rtlat_hrtimer_ctx fanout_ctx[4];
    rt_uint64_t period_rd = (rt_uint64_t)SOC_TIMER_FREQ * RTLAT_WAKEUP_PERIOD_US / 1000000ULL;
    rt_uint64_t period_ns = (rt_uint64_t)RTLAT_WAKEUP_PERIOD_US * 1000ULL;
    rt_uint32_t i;
    rt_bool_t nonpinned_ok = RT_FALSE;
    rt_bool_t pinned_ok = RT_FALSE;
    rt_bool_t periodic_ok = RT_FALSE;
    rt_bool_t update_ok = RT_FALSE;
    rt_bool_t stop_ok = RT_FALSE;

    rt_memset(&ctx, 0, sizeof(ctx));
    ctx.timer = &timer;
    ctx.stat.records = rtlat_hrtimer_records;
    ctx.stat.max_records = RTLAT_SAMPLE_COUNT;
    rtlat_stat_reset(&ctx.stat);
    ctx.measure_latency = RT_TRUE;
    ctx.phase_ok = RT_TRUE;
    rt_completion_init(&ctx.completion);
    rt_hrtimer_init(&timer, "rtlhr", 0, rtlat_hrtimer_cb, &ctx);

    for (i = 0; i < RTLAT_SAMPLE_COUNT; i++)
    {
        ctx.deadline_rd = rtlat_now_ticks() + period_rd;
        if (rt_hrtimer_start(&timer, period_ns) != RT_EOK ||
            rt_completion_wait(&ctx.completion, rt_tick_from_millisecond(100)) != RT_EOK)
        {
            rt_kprintf("[RTLAT] hrtimer latency failed at %u\n", i);
            break;
        }
    }
    if (rt_hrtimer_get_state(&timer) != RT_HRTIMER_STATE_INACTIVE &&
        rt_hrtimer_stop(&timer) != RT_EOK)
    {
        rt_kprintf("[RTLAT] hrtimer latency cleanup failed\n");
    }
    rtlat_hrtimer_stat = ctx.stat;

    rt_memset(&ctx, 0, sizeof(ctx));
    ctx.timer = &timer;
    ctx.phase_ok = RT_TRUE;
    rt_completion_init(&ctx.completion);
    rt_hrtimer_init(&timer, "rtlnp", 0, rtlat_hrtimer_cb, &ctx);
    if (rt_hrtimer_start(&timer, period_ns) == RT_EOK &&
        rt_completion_wait(&ctx.completion, rt_tick_from_millisecond(100)) == RT_EOK)
    {
        nonpinned_ok = ctx.callback_count == 1U &&
                       ctx.callback_cpu == ctx.callback_owner &&
                       ctx.callback_cpu < RTLAT_CPU_NR;
    }
    if (rt_hrtimer_get_state(&timer) != RT_HRTIMER_STATE_INACTIVE)
        (void)rt_hrtimer_stop(&timer);

    rt_memset(&ctx, 0, sizeof(ctx));
    ctx.timer = &timer;
    ctx.phase_ok = RT_TRUE;
    rt_completion_init(&ctx.completion);
    rt_hrtimer_init(&timer, "rtlpin", RT_HRTIMER_FLAG_PINNED,
                    rtlat_hrtimer_cb, &ctx);
    rt_hrtimer_set_target_cpu(&timer, RTLAT_CPU);
    pinned_ok = rt_hrtimer_start(&timer, period_ns) == RT_EOK &&
                rt_completion_wait(&ctx.completion,
                                   rt_tick_from_millisecond(100)) == RT_EOK &&
                ctx.callback_count == 1U && ctx.callback_cpu == RTLAT_CPU &&
                ctx.callback_owner == RTLAT_CPU;
    if (!pinned_ok)
        rt_kprintf("[RTLAT] hrtimer pinned check failed\n");
    if (rt_hrtimer_get_state(&timer) != RT_HRTIMER_STATE_INACTIVE)
        (void)rt_hrtimer_stop(&timer);

    rt_memset(&ctx, 0, sizeof(ctx));
    ctx.timer = &timer;
    ctx.phase_ok = RT_TRUE;
    rt_completion_init(&ctx.completion);
    rt_hrtimer_init(&timer, "rtlper", RT_HRTIMER_FLAG_PERIODIC,
                    rtlat_hrtimer_cb, &ctx);
    if (rt_hrtimer_start(&timer, period_ns) == RT_EOK)
    {
        periodic_ok = RT_TRUE;
        for (i = 0; i < 4U; i++)
        {
            if (rt_completion_wait(&ctx.completion,
                                   rt_tick_from_millisecond(100)) != RT_EOK)
            {
                periodic_ok = RT_FALSE;
                break;
            }
        }
        periodic_ok = periodic_ok && ctx.callback_count >= 4U && ctx.phase_ok;
    }
    if (rt_hrtimer_get_state(&timer) != RT_HRTIMER_STATE_INACTIVE &&
        rt_hrtimer_stop(&timer) != RT_EOK)
        periodic_ok = RT_FALSE;

    rt_memset(&update_ctx, 0, sizeof(update_ctx));
    update_ctx.timer = &update_timer;
    update_ctx.phase_ok = RT_TRUE;
    rt_completion_init(&update_ctx.completion);
    rt_hrtimer_init(&update_timer, "rtlupd", RT_HRTIMER_FLAG_PINNED,
                    rtlat_hrtimer_cb, &update_ctx);
    rt_hrtimer_set_target_cpu(&update_timer, RTLAT_CPU);
    if (rt_hrtimer_start(&update_timer, 200000000ULL) == RT_EOK &&
        rt_hrtimer_update(&update_timer, period_ns, 0, RT_NULL, RT_NULL,
                          RT_HRTIMER_UPDATE_DELAY) == RT_EOK &&
        rt_completion_wait(&update_ctx.completion,
                           rt_tick_from_millisecond(100)) == RT_EOK)
        update_ok = update_ctx.callback_count == 1U;
    if (rt_hrtimer_get_state(&update_timer) != RT_HRTIMER_STATE_INACTIVE &&
        rt_hrtimer_stop(&update_timer) != RT_EOK)
        update_ok = RT_FALSE;

    rt_memset(&ctx, 0, sizeof(ctx));
    ctx.timer = &timer;
    ctx.phase_ok = RT_TRUE;
    rt_completion_init(&ctx.completion);
    rt_hrtimer_init(&timer, "rtlstop", 0, rtlat_hrtimer_cb, &ctx);
    stop_ok = rt_hrtimer_start(&timer, 20000000ULL) == RT_EOK &&
              rt_hrtimer_stop(&timer) == RT_EOK &&
              rt_hrtimer_get_state(&timer) == RT_HRTIMER_STATE_INACTIVE;
    rt_thread_mdelay(30);
    stop_ok = stop_ok && ctx.callback_count == 0U;

    for (i = 0; i < 4U; i++)
    {
        rt_memset(&fanout_ctx[i], 0, sizeof(fanout_ctx[i]));
        fanout_ctx[i].timer = &fanout[i];
        fanout_ctx[i].phase_ok = RT_TRUE;
        rt_completion_init(&fanout_ctx[i].completion);
        rt_hrtimer_init(&fanout[i], "rtlfan", 0, rtlat_hrtimer_cb,
                        &fanout_ctx[i]);
        if (rt_hrtimer_start(&fanout[i], (rt_uint64_t)(i + 1U) * 1000000ULL) != RT_EOK)
            rt_kprintf("[RTLAT] hrtimer fanout start failed at %u\n", i);
    }
    for (i = 0; i < 4U; i++)
    {
        if (rt_completion_wait(&fanout_ctx[i].completion,
                               rt_tick_from_millisecond(100)) != RT_EOK)
            rt_kprintf("[RTLAT] hrtimer fanout wait failed at %u\n", i);
        if (rt_hrtimer_get_state(&fanout[i]) != RT_HRTIMER_STATE_INACTIVE)
            (void)rt_hrtimer_stop(&fanout[i]);
    }

    rt_kprintf("[RTLAT] hrtimer checks nonpinned=%s pinned=%s periodic=%s update=%s stop=%s owners=%08x,%08x,%08x,%08x\n",
               nonpinned_ok ? "pass" : "fail",
               pinned_ok ? "pass" : "fail",
               periodic_ok ? "pass" : "fail", update_ok ? "pass" : "fail",
               stop_ok ? "pass" : "fail", fanout_ctx[0].owner_mask,
               fanout_ctx[1].owner_mask, fanout_ctx[2].owner_mask,
               fanout_ctx[3].owner_mask);
}

static void rtlat_print_all_results(void)
{
    rt_kprintf("\n[RTLAT] RT latency performance test results\n");
    rtlat_print_result("prio preempt", &rtlat_preempt_stat);
    rtlat_print_result("semaphore", &rtlat_ipc_stats[0]);
    rtlat_print_result("mutex", &rtlat_ipc_stats[1]);
    rtlat_print_result("mailbox", &rtlat_ipc_stats[2]);
#ifdef RT_USING_MESSAGEQUEUE
    rtlat_print_result("message queue", &rtlat_ipc_stats[3]);
#else
    rt_kprintf("[RTLAT] %-18s skipped: RT_USING_MESSAGEQUEUE is disabled\n", "message queue");
#endif
    rtlat_print_result("irq wakeup", &rtlat_irq_stat);
    rtlat_print_result("timer accuracy", &rtlat_timer_stat);
    rtlat_print_result("hrtimer latency", &rtlat_hrtimer_stat);
}

static void rtlat_thread_entry(void *parameter)
{
    rt_kprintf("\n[RTLAT] RT latency performance test started\n");
    rt_kprintf("[RTLAT] wakeup samples=%u, period=%u us, threads=%u\n\n",
               rtlat_wakeup_samples, rtlat_wakeup_period_us, rtlat_wakeup_threads);

    rtlat_test_wakeup_latency();
    rtlat_test_preempt();
    rtlat_test_ipc();
    rtlat_test_irq_wakeup();
    rtlat_test_timer_accuracy();
    rtlat_test_hrtimer_latency();
    rtlat_print_all_results();

    rt_kprintf("\n[RTLAT] RT latency performance test finished\n");
    (void)parameter;
}

static int rtlat_parse_cpu_list(const char *arg)
{
    rt_uint32_t *map;
    rt_uint32_t cnt = 0U;
    const char *p = arg;

    map = (rt_uint32_t *)rt_malloc(sizeof(rt_uint32_t) * RTLAT_CPU_NR);
    if (map == RT_NULL) {
        return -RT_ENOMEM;
    }

    while (*p != '\0' && cnt < RTLAT_CPU_NR) {
        char *end = RT_NULL;
        unsigned long cpu = strtoul(p, &end, 10);

        if (end == p || cpu >= RTLAT_CPU_NR) {
            rt_free(map);
            return -RT_EINVAL;
        }
        map[cnt++] = (rt_uint32_t)cpu;
        p = end;
        if (*p == ',') {
            p++;
        }
    }

    if (cnt == 0U) {
        rt_free(map);
        return -RT_EINVAL;
    }

    if (rtlat_wakeup_cpu_map != RT_NULL) {
        rt_free(rtlat_wakeup_cpu_map);
    }
    rtlat_wakeup_cpu_map = map;
    rtlat_wakeup_cpu_cnt = cnt;
    return RT_EOK;
}

static void rtlat_perf_test(int argc, char **argv)
{
    rt_thread_t thread;
    int i;

    if (rt_thread_find("rtlat") != RT_NULL) {
        rt_kprintf("[RTLAT] Background test already running\n");
        return;
    }

    rtlat_wakeup_threads = 1U;
    rtlat_wakeup_period_us = RTLAT_WAKEUP_PERIOD_US;
    rtlat_wakeup_samples = RTLAT_SAMPLE_COUNT;
    rtlat_wakeup_prio = RTLAT_WORKER_PRIO;

    for (i = 1; i < argc; i++) {
        if (rt_strcmp(argv[i], "-t") == 0 && (i + 1) < argc) {
            rtlat_wakeup_threads = (rt_uint32_t)strtoul(argv[++i], RT_NULL, 0);
        } else if (rt_strcmp(argv[i], "-i") == 0 && (i + 1) < argc) {
            rtlat_wakeup_period_us = (rt_uint32_t)strtoul(argv[++i], RT_NULL, 0);
        } else if (rt_strcmp(argv[i], "-l") == 0 && (i + 1) < argc) {
            rtlat_wakeup_samples = (rt_uint32_t)strtoul(argv[++i], RT_NULL, 0);
        } else if (rt_strcmp(argv[i], "-p") == 0 && (i + 1) < argc) {
            rtlat_wakeup_prio = (rt_uint32_t)strtoul(argv[++i], RT_NULL, 0);
        } else if (rt_strcmp(argv[i], "-a") == 0 && (i + 1) < argc) {
            if (rtlat_parse_cpu_list(argv[++i]) != RT_EOK) {
                rt_kprintf("[RTLAT] invalid cpu list\n");
                return;
            }
        } else {
            rt_kprintf("Usage: rtlat_perf [-t threads] [-i period_us] [-l samples] [-a cpu_list] [-p priority]\n");
            return;
        }
    }

    if (rtlat_wakeup_threads == 0U || rtlat_wakeup_threads > RTLAT_WAKEUP_MAX_THREADS) {
        rt_kprintf("[RTLAT] threads must be 1..%u\n", RTLAT_WAKEUP_MAX_THREADS);
        return;
    }
    if (rtlat_wakeup_period_us == 0U) {
        rt_kprintf("[RTLAT] period must be >= 1 us\n");
        return;
    }
    if (rtlat_wakeup_samples == 0U || rtlat_wakeup_samples > 100000U) {
        rt_kprintf("[RTLAT] samples must be 1..100000\n");
        return;
    }
    if (rtlat_wakeup_prio >= RT_THREAD_PRIORITY_MAX) {
        rt_kprintf("[RTLAT] priority must be 0..%u\n", RT_THREAD_PRIORITY_MAX - 1U);
        return;
    }

    thread = rt_thread_create("rtlat",
                              rtlat_thread_entry,
                              RT_NULL,
                              RTLAT_STACK_SIZE,
                              RTLAT_CTRL_PRIO,
                              RTLAT_TIMESLICE);
    if (thread == RT_NULL) {
        rt_kprintf("[RTLAT] Failed to create background thread\n");
        return;
    }

    rtlat_bind_cpu(thread, RTLAT_CPU);
    rt_thread_startup(thread);
    rt_kprintf("[RTLAT] Background test thread started\n");
}

MSH_CMD_EXPORT_ALIAS(rtlat_perf_test, rtlat_perf, run_rt_latency_performance_test);
