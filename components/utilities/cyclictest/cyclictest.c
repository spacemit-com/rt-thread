/*
 * High resolution timer latency test -- RT-Thread / RT-Smart msh command
 *
 * Derived from rt-tests 0.92 cyclictest:
 *   (C) 2013      Clark Williams <williams@redhat.com>
 *   (C) 2013      John Kacur <jkacur@redhat.com>
 *   (C) 2008-2012 Clark Williams <williams@redhat.com>
 *   (C) 2005-2007 Thomas Gleixner <tglx@linutronix.de>
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License Version
 * 2 as published by the Free Software Foundation.
 *
 * RT-Smart port, 2026-11-05:
 *   - Runs in kernel context as the "cyclictest" msh command, following the
 *     layout of components/utilities/dhrystone: Kconfig option, DefineGroup
 *     in SConscript, entry exported with MSH_CMD_EXPORT_ALIAS. No rootfs
 *     staging and no separate user ELF are required.
 *   - Timestamps come from the K3 rdtime CSR (24 MHz, ~41.7 ns per count).
 *     The wait uses rt_hrtimer and a completion, so wakeups are serviced by
 *     the per-CPU architectural timer instead of the shell's polling loop.
 *   - Absolute deadlines advance from the previous deadline, never from a
 *     fresh now + interval, so the measured quantity matches the Linux -n
 *     engine: actual wake time minus scheduled deadline, in microseconds.
 *   - Linux-only facilities are absent: no signal timers, no FIFO policy, no
 *     NUMA/tracing/PM QoS/memory locking, no relative (-s) engine.
 *   - Linked into the firmware, so the whole image inherits GPL-2.0; that
 *     licensing decision belongs to the integrator.
 */

#include <rtthread.h>
#include <rthw.h>
#include <ipc/completion.h>

/* rdtime is the only nanosecond-resolution source in kernel context. */
static inline rt_uint64_t cyclictest_rdtime(void)
{
    rt_uint64_t t;

    __asm__ __volatile__("rdtime %0" : "=r"(t) : : "memory");

    return t;
}

#define CYCLICTEST_RDTIME()     cyclictest_rdtime()
#define rt_printf_host_only()   ((void)0)

#define VERSION_STRING       "0.92-rtsmart"
#define DEFAULT_INTERVAL     1000U
#define DEFAULT_DISTANCE     500U
#define USEC_PER_SEC         1000000ULL
#define NSEC_PER_SEC         1000000000ULL
#define HIST_MAX             1000000U
#define MAX_THREADS          64U
#define MAX_INTERVAL         USEC_PER_SEC
#define WORKER_STACK_SIZE    (16U * 1024U)
/*
 * K3 time base: the DTS sets timebase-frequency = <24000000>.  One count is
 * 1e9/24e6 ns, which is NOT an integer, so conversions must not truncate the
 * per-count value: doing so would make this clock drift against the kernel's
 * own rdtime-based clock and eventually flag healthy wakeups as early.
 */
#ifndef CYCLICTEST_TIMER_FREQ
#define CYCLICTEST_TIMER_FREQ 24000000ULL
#endif

/*
 * One count in ns, rounded up.  Used only for tolerances; timestamp math goes
 * through counts_to_ns() below so no per-sample truncation error accumulates.
 */
#define NSEC_PER_COUNT \
    ((NSEC_PER_SEC + CYCLICTEST_TIMER_FREQ - 1) / CYCLICTEST_TIMER_FREQ)

/* Allow a few counter ticks of tolerance in the early-wakeup sanity check. */
#define EARLY_TOLERANCE_NS (4 * NSEC_PER_COUNT)

/*
 * Worker priority.  RT-Thread uses smaller numbers for higher priority and
 * the msh thread runs at FINSH_THREAD_PRIORITY (20), so the default sits
 * above the shell.  Priority 0 is left to critical kernel threads.
 */
#ifndef CYCLICTEST_DEFAULT_PRIORITY
#define CYCLICTEST_DEFAULT_PRIORITY 1
#endif

/* ------------------------------------------------------------------ */
/* Time base                                                          */
/* ------------------------------------------------------------------ */

/*
 * Convert rdtime counts to nanoseconds without overflow and without losing
 * the fractional part of a count.  Splitting the count keeps the intermediate
 * product below 2^64: (count % freq) < 24e6, times 1e9 is 2.4e16.
 */
static rt_uint64_t counts_to_ns(rt_uint64_t count)
{
#if CYCLICTEST_TIMER_FREQ == 24000000ULL
    return (count / 3ULL) * 125ULL + ((count % 3ULL) * 125ULL) / 3ULL;
#else
    return (count / CYCLICTEST_TIMER_FREQ) * NSEC_PER_SEC +
           ((count % CYCLICTEST_TIMER_FREQ) * NSEC_PER_SEC) / CYCLICTEST_TIMER_FREQ;
#endif
}

static rt_uint64_t now_ns(void)
{
    return counts_to_ns((rt_uint64_t)CYCLICTEST_RDTIME());
}

/* ------------------------------------------------------------------ */
/* Options and state                                                  */
/* ------------------------------------------------------------------ */

enum affinity_mode
{
    AFFINITY_UNSPECIFIED,
    AFFINITY_USEALL,
    AFFINITY_SPECIFIED
};

struct options
{
    rt_uint32_t num_threads;
    rt_uint32_t histogram;
    rt_uint64_t interval;
    rt_uint64_t distance;
    rt_uint64_t max_cycles;
    rt_uint64_t duration_ns;
    enum affinity_mode affinity;
    rt_int32_t cpu;
    rt_int32_t priority;
    rt_int32_t all_threads;
    rt_int32_t quiet;
};

struct sample_stat
{
    rt_uint64_t cycles;
    rt_uint64_t min;
    rt_uint64_t max;
    rt_uint64_t act;
    rt_uint64_t skipped;
    rt_uint64_t hist_overflow;
    double avg;
};

struct run_state
{
    volatile rt_int32_t start;
    volatile rt_int32_t abort;
    volatile rt_int32_t stop;
    /* Incremented by every worker, on any CPU, so it must be atomic. */
    rt_atomic_t ready;
    /* One aggregate exit token, plus immediate worker-error notifications. */
    struct rt_semaphore exit_event;
    rt_atomic_t finished;
    rt_atomic_t notifying;
    struct options options_storage;
    const struct options *options;
};

struct thread_param
{
    struct run_state *run;
    rt_thread_t thread;
    rt_uint64_t interval;
    rt_int32_t cpu;
    rt_int32_t error;
    const char *error_at;
    rt_int32_t priority;
    struct sample_stat stat;
    struct sample_stat display;
    rt_uint64_t *hist_array;
    rt_uint64_t *outliers;
    rt_uint32_t num_outliers;
    volatile rt_int32_t done;
    volatile rt_int32_t sampled;
    rt_int32_t started;
    rt_uint64_t stop_ns;
};

/* ------------------------------------------------------------------ */
/* Strict integer parsing                                             */
/* ------------------------------------------------------------------ */

static int parse_number(const char *arg, rt_uint64_t min, rt_uint64_t max,
                        rt_uint64_t *value)
{
    rt_uint64_t n = 0;
    const char *p = arg;

    if (!arg || !*arg)
        return -RT_EINVAL;
    for (; *p; p++)
    {
        if (*p < '0' || *p > '9')
            return -RT_EINVAL;
        if (n > (UINT64_MAX - (rt_uint64_t)(*p - '0')) / 10)
            return -RT_EINVAL;
        n = n * 10 + (rt_uint64_t)(*p - '0');
    }
    if (n < min || n > max)
        return -RT_EINVAL;
    *value = n;
    return 0;
}

/*
 * Parse a -D duration: a plain number is seconds, and a trailing m/h/d scales
 * it to minutes, hours or days, matching rt-tests 0.92 parse_time_string().
 */
static int parse_duration(const char *arg, rt_uint64_t *ns)
{
    rt_uint64_t value;
    rt_uint64_t scale = NSEC_PER_SEC;
    char suffix = 0;
    rt_size_t len;
    char digits[24];
    int ret;

    if (!arg || !*arg)
        return -RT_EINVAL;

    len = rt_strlen(arg);
    if (arg[len - 1] < '0' || arg[len - 1] > '9')
    {
        suffix = arg[len - 1];
        len--;
    }
    if (len == 0 || len >= sizeof(digits))
        return -RT_EINVAL;

    rt_memcpy(digits, arg, len);
    digits[len] = '\0';
    ret = parse_number(digits, 1, UINT64_MAX, &value);
    if (ret)
        return ret;

    switch (suffix)
    {
    case 0:
    case 's':
        scale = NSEC_PER_SEC;
        break;
    case 'm':
        scale = 60ULL * NSEC_PER_SEC;
        break;
    case 'h':
        scale = 3600ULL * NSEC_PER_SEC;
        break;
    case 'd':
        scale = 86400ULL * NSEC_PER_SEC;
        break;
    default:
        return -RT_EINVAL;
    }

    if (value > UINT64_MAX / scale)
        return -RT_EINVAL;
    *ns = value * scale;
    return 0;
}

static void display_help(void)
{
    rt_kprintf(
        "cyclictest " VERSION_STRING " -- RT-Thread / RT-Smart kernel command\n"
        "Usage: cyclictest -n [options]\n"
        "  -n, --nanosleep       Accepted for Linux CLI compatibility (no effect)\n"
        "  -t[N], --threads[=N]  Threads (default 1; bare -t: all CPUs; max %u)\n"
        "  -i I, --interval=I    Base interval in us (default %u; 1..%u)\n"
        "  -d D, --distance=D    Per-thread interval increment in us (default %u)\n"
        "  -l L, --loops=L       Samples per thread (default 0: run until it ends)\n"
        "  -D T, --duration=T    Stop after T seconds; suffix m/h/d scales it\n"
        "  -p P, --priority=P    Kernel priority, default %u\n"
        "                       RT-Thread: 0..%u, smaller is higher\n"
        "  -a[N], --affinity[=N] Bind all threads to CPU N; bare -a: round robin\n"
        "  -h H, --histogram=H   H one-us buckets (1..%u), plus overflow\n"
        "                       With -h, every thread uses I; -d is ignored\n"
        "  -q, --quiet           No periodic display; print final results only\n"
        "      --help            Show this help (-h is histogram, not help)\n"
        "      --version         Show port version\n"
        "\n"
        "Single-CPU affinity only; CPU lists/ranges are not supported.\n"
        "Every effective interval must be <= 1 s.\n"
        "msh cannot deliver Ctrl-C to a running command, so pass -l or -D:\n"
        "an unbounded run keeps the shell busy until the board is reset.\n"
        "Use -q for measurement: the periodic display writes to the console\n"
        "with that CPU's preemption disabled, which adds jitter to a worker\n"
        "sharing the CPU and can inflate Max.\n"
        "Clock source resolution is NOT timer-event or wakeup resolution.\n",
        (unsigned)MAX_THREADS, (unsigned)DEFAULT_INTERVAL, (unsigned)MAX_INTERVAL,
        (unsigned)DEFAULT_DISTANCE, (unsigned)CYCLICTEST_DEFAULT_PRIORITY,
        (unsigned)(RT_THREAD_PRIORITY_MAX - 1), (unsigned)HIST_MAX);
}

/* ------------------------------------------------------------------ */
/* Output                                                             */
/* ------------------------------------------------------------------ */

static void print_stat(const struct thread_param *par, rt_uint32_t index,
                       const struct sample_stat *stat)
{
    rt_uint64_t min = stat->cycles ? stat->min : 0;
    rt_uint64_t avg = stat->cycles ? (rt_uint64_t)(stat->avg / stat->cycles) : 0;

    rt_kprintf("T:%2u CPU:%d P:%2d I:%4lu C:%6lu Min:%4lu Act:%4lu Avg:%4lu"
               " Max:%4lu Skipped:%lu\n",
               (unsigned)index, (int)par->cpu, (int)par->priority,
               (unsigned long)par->interval,
               (unsigned long)stat->cycles,
               (unsigned long)min,
               (unsigned long)stat->act,
               (unsigned long)avg,
               (unsigned long)stat->max,
               (unsigned long)stat->skipped);
}

static void print_hist(struct thread_param *par, const struct options *opts)
{
    rt_uint32_t i, j;

    rt_kprintf("# Histogram (one microsecond per bucket; columns are threads)\n");
    for (i = 0; i < opts->histogram; i++)
    {
        rt_kprintf("%06u", (unsigned)i);
        for (j = 0; j < opts->num_threads; j++)
            rt_kprintf(" %06lu", (unsigned long)par[j].hist_array[i]);
        rt_kprintf("\n");
    }
    rt_kprintf("# Total:");
    for (j = 0; j < opts->num_threads; j++)
        rt_kprintf(" %09lu",
                   (unsigned long)(par[j].stat.cycles - par[j].stat.hist_overflow));
    rt_kprintf("\n# Min Latencies:");
    for (j = 0; j < opts->num_threads; j++)
        rt_kprintf(" %05lu",
                   (unsigned long)(par[j].stat.cycles ? par[j].stat.min : 0));
    rt_kprintf("\n# Avg Latencies:");
    for (j = 0; j < opts->num_threads; j++)
        rt_kprintf(" %05lu", (unsigned long)(par[j].stat.cycles ?
                   (rt_uint64_t)(par[j].stat.avg / par[j].stat.cycles) : 0));
    rt_kprintf("\n# Max Latencies:");
    for (j = 0; j < opts->num_threads; j++)
        rt_kprintf(" %05lu", (unsigned long)par[j].stat.max);
    rt_kprintf("\n# Histogram Overflows:");
    for (j = 0; j < opts->num_threads; j++)
        rt_kprintf(" %05lu", (unsigned long)par[j].stat.hist_overflow);
    rt_kprintf("\n# Histogram Overflow at cycle number (zero based):\n");
    for (j = 0; j < opts->num_threads; j++)
    {
        rt_uint32_t k;

        rt_kprintf("# Thread %u:", (unsigned)j);
        for (k = 0; k < par[j].num_outliers; k++)
            rt_kprintf(" %05lu", (unsigned long)par[j].outliers[k]);
        if (par[j].stat.hist_overflow > par[j].num_outliers)
            rt_kprintf(" # %lu others",
                       (unsigned long)(par[j].stat.hist_overflow -
                                       par[j].num_outliers));
        rt_kprintf("\n");
    }
}

static void record_sample(struct thread_param *par, rt_uint64_t diff)
{
    const struct options *opts = par->run->options;
    struct sample_stat *stat = &par->stat;

    if (diff < stat->min)
        stat->min = diff;
    if (diff > stat->max)
        stat->max = diff;
    stat->act = diff;
    stat->avg += (double)diff;
    if (opts->histogram)
    {
        if (diff >= opts->histogram)
        {
            stat->hist_overflow++;
            if (par->num_outliers < opts->histogram)
                par->outliers[par->num_outliers++] = stat->cycles;
        }
        else
        {
            par->hist_array[diff]++;
        }
    }
    stat->cycles++;
}

static void worker_error(struct thread_param *par, const char *where, int err)
{
    /* One error notification per worker, before potentially blocking in stop. */
    if (par->error)
        return;
    par->error_at = where;
    par->error = err;
    par->run->stop = 1;
    rt_sem_release(&par->run->exit_event);
}

static void worker_exit_notify(struct thread_param *par)
{
    struct run_state *run = par->run;
    rt_bool_t last;

    /*
     * Register before publishing done; the controller must wait for all done
     * flags AND notifying == 0 before freeing shared storage.  Only the last
     * worker sends the aggregate exit token, after all workers have published
     * done.  Errors still notify immediately through worker_error().
     * If startup fails, fewer than num_threads finish: no aggregate token is
     * needed because the controller uses its bounded cleanup polling path.
     */
    rt_atomic_add(&run->notifying, 1);
    __atomic_store_n(&par->done, 1, __ATOMIC_RELEASE);
    /* Publish done through the RMW chain even on relaxed rt_atomic backends. */
    __atomic_thread_fence(__ATOMIC_RELEASE);
    last = rt_atomic_add(&run->finished, 1) ==
           (rt_atomic_t)(run->options->num_threads - 1);
    if (last)
    {
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        rt_sem_release(&run->exit_event);
    }
    /* Publish trailing writes; no access to par/run after this decrement. */
    __atomic_thread_fence(__ATOMIC_RELEASE);
    rt_atomic_sub(&run->notifying, 1);
}

/*
 * Advance an absolute deadline by one period, skipping periods that already
 * passed.  Skipped deadlines are counted, never recorded as samples: a late
 * wakeup must not be reported as several good ones.
 */
static rt_uint64_t advance_deadline(rt_uint64_t *next, rt_uint64_t period_ns,
                                    rt_uint64_t now)
{
    *next += period_ns;
    if (now > *next)
    {
        rt_uint64_t late = now - *next;
        rt_uint64_t skipped = late / period_ns + (late % period_ns != 0);

        *next += skipped * period_ns;
        return skipped;
    }
    return 0;
}

struct cyclictest_timer
{
    struct rt_hrtimer timer;
    struct rt_completion completion;
    /* Keep the same arm/completion across EINTR until the wake is consumed. */
    rt_bool_t waiting;
};

static void timer_timeout(void *parameter)
{
    struct cyclictest_timer *timer = parameter;

    rt_completion_done(&timer->completion);
}

/*
 * Reuse only after the core finishes the previous one-shot callback.  K3 runs
 * callbacks in timer IRQ context: with local interrupts enabled, this short
 * poll cannot preempt the callback it waits for.  Abort on a 1 ms overrun
 * instead of hiding it behind a tick sleep or spinning without a bound.
 */
static rt_err_t timer_prepare(struct cyclictest_timer *timer)
{
    rt_uint64_t begin, end;

    if (rt_hrtimer_get_state(&timer->timer) != RT_HRTIMER_STATE_INACTIVE)
    {
        begin = CYCLICTEST_RDTIME();
        do
        {
            rt_hw_cpu_relax();
            end = CYCLICTEST_RDTIME();
            if (end - begin >= CYCLICTEST_TIMER_FREQ / 1000ULL)
                return -RT_ETIMEOUT;
        } while (rt_hrtimer_get_state(&timer->timer) !=
                 RT_HRTIMER_STATE_INACTIVE);
    }
    rt_completion_init(&timer->completion);
    return RT_EOK;
}

/*
 * Wait until an absolute nanosecond deadline.  The core accepts a relative
 * duration in ns; the read-to-arm gap remains part of the measured latency.
 */
static int sleep_until(rt_uint64_t deadline, struct cyclictest_timer *timer,
                       rt_uint64_t *wake_ns)
{
    rt_uint64_t now, stamp;
    rt_err_t err;

    if (!timer->waiting)
    {
        err = timer_prepare(timer);
        if (err != RT_EOK)
            return err;
        stamp = CYCLICTEST_RDTIME();
        now = counts_to_ns(stamp);
        if (now >= deadline)
        {
            *wake_ns = now;
            return RT_EOK;
        }

        err = rt_hrtimer_start(&timer->timer, deadline - now);
        if (err != RT_EOK)
            return err;
        timer->waiting = RT_TRUE;
    }

    /* EINTR retries retain this arm and completion, at the same deadline. */
    err = rt_completion_wait_flags(&timer->completion, RT_WAITING_FOREVER,
                                   RT_INTERRUPTIBLE);
    stamp = CYCLICTEST_RDTIME();
    *wake_ns = counts_to_ns(stamp);
    if (err == -RT_EINTR || err == RT_EINTR)
        return -RT_EINTR;
    if (err == RT_EOK)
        timer->waiting = RT_FALSE;
    return err;
}

static void timerthread(void *parameter)
{
    struct thread_param *par = parameter;
    struct run_state *run = par->run;
    const struct options *opts = run->options;
    struct cyclictest_timer timer;
    rt_uint64_t next, now, period_ns;
    rt_uint64_t next_report;

    rt_atomic_add(&par->run->ready, 1);
    /*
     * Suspend rather than spin at the gate.  Workers normally run above the
     * msh thread, so a yield loop with every CPU occupied would starve the
     * controller that releases them.
     */
    while (!run->start && !run->abort)
        rt_thread_mdelay(1);
    if (run->abort)
        goto out;

    rt_hrtimer_init(&timer.timer, "cyclictest", RT_HRTIMER_FLAG_PINNED,
                    timer_timeout, &timer);
    /* Follow worker affinity; without affinity, pin to its initial CPU. */
    rt_hrtimer_set_target_cpu(&timer.timer,
                             par->cpu >= 0 ? (rt_uint32_t)par->cpu :
                                             (rt_uint32_t)rt_hw_cpu_id());
    rt_completion_init(&timer.completion);
    timer.waiting = RT_FALSE;
    period_ns = par->interval * 1000;
    next = now_ns() + period_ns;
    if (opts->duration_ns)
        par->stop_ns = next + opts->duration_ns;
    next_report = 0;

    for (;;)
    {
        rt_uint64_t diff;
        int err;

        if (run->stop)
            break;
        err = sleep_until(next, &timer, &now);
        if (err == -RT_EINTR)
        {
            if (run->stop)
                break;
            continue;
        }
        if (err)
        {
            worker_error(par, "hrtimer sleep", err);
            break;
        }
        if (run->stop)
            break;
        /* Reject early returns beyond the counter-resolution tolerance. */
        if (now + EARLY_TOLERANCE_NS < next)
        {
            worker_error(par, "sleep returned before its deadline", -RT_EPERM);
            break;
        }
        diff = (now > next) ? (now - next) / 1000 : 0;
        record_sample(par, diff);
        if (par->stat.cycles == 1)
            par->sampled = 1;

        par->stat.skipped += advance_deadline(&next, period_ns, now);

        if (!opts->quiet && (now / NSEC_PER_SEC) >= next_report)
        {
            par->display = par->stat;
            next_report = (now / NSEC_PER_SEC) + 1;
        }

        if (opts->max_cycles && par->stat.cycles == opts->max_cycles)
            break;
        /*
         * -D bounds the run by elapsed time.  Check after recording so the
         * sample at the boundary is kept, and treat it as a normal stop
         * (done set, no error) rather than a failure.
         */
        if (par->stop_ns && now >= par->stop_ns)
            break;
    }

    /* Cancel an interrupted arm or join the last callback before stack exit. */
    while (rt_hrtimer_get_state(&timer.timer) != RT_HRTIMER_STATE_INACTIVE)
    {
        rt_err_t err = rt_hrtimer_stop(&timer.timer);

        /* An already finished one-shot can return -RT_ERROR from stop. */
        if (err != RT_EOK &&
            rt_hrtimer_get_state(&timer.timer) != RT_HRTIMER_STATE_INACTIVE)
        {
            if (!par->error)
                worker_error(par, "hrtimer stop", err);
            /* Never release callback storage on an unsuccessful join. */
        }
    }
out:
    par->display = par->stat;
    worker_exit_notify(par);
}

/* ------------------------------------------------------------------ */
/* Option parsing                                                     */
/* ------------------------------------------------------------------ */

struct long_option
{
    const char *name;
    char short_name;
};

static const struct long_option long_options[] =
{
    {"nanosleep", 'n'},
    {"threads",   't'},
    {"interval",  'i'},
    {"distance",  'd'},
    {"loops",     'l'},
    {"duration",  'D'},
    {"priority",  'p'},
    {"affinity",  'a'},
    {"histogram", 'h'},
    {"quiet",     'q'},
    {RT_NULL,     0}
};

/* Map "--name" / "--name=value" to the short letter. */
static char match_long_option(const char *arg, const char **value)
{
    rt_uint32_t i;
    const char *eq = RT_NULL;

    for (eq = arg; *eq && *eq != '='; eq++)
        ;

    for (i = 0; long_options[i].name; i++)
    {
        rt_size_t len = rt_strlen(long_options[i].name);
        const char *n = arg + 2;   /* skip "--" */

        if ((rt_size_t)(eq - n) != len)
            continue;
        if (rt_strncmp(n, long_options[i].name, len))
            continue;
        *value = *eq ? eq + 1 : RT_NULL;
        return long_options[i].short_name;
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* Command entry                                                      */
/* ------------------------------------------------------------------ */

static int cyclictest_run(int argc, char **argv)
{
    struct options opts;
    struct run_state *run;
    struct thread_param *par = RT_NULL;
    rt_uint32_t i, created = 0;
    rt_uint32_t cpus;
    int failed = 0;

    rt_memset(&opts, 0, sizeof(opts));
    opts.num_threads = 1;
    opts.interval = DEFAULT_INTERVAL;
    opts.distance = DEFAULT_DISTANCE;
    opts.priority = CYCLICTEST_DEFAULT_PRIORITY;
    opts.cpu = -1;

#ifdef RT_USING_SMP
    cpus = RT_CPUS_NR;
#else
    cpus = 1;
#endif

    for (i = 1; i < (rt_uint32_t)argc; i++)
    {
        const char *arg = argv[i];
        const char *val = RT_NULL;
        char opt;
        rt_uint64_t n;
        int takes_value;

        if (!rt_strcmp(arg, "--help"))
        {
            display_help();
            return 0;
        }
        if (!rt_strcmp(arg, "--version"))
        {
            rt_kprintf("cyclictest " VERSION_STRING
                       " (rt-tests 0.92 absolute-sleep subset)\n");
            return 0;
        }
        if (arg[0] == '-' && arg[1] == '-')
        {
            opt = match_long_option(arg, &val);
            if (!opt)
            {
                rt_kprintf("cyclictest: unknown option: %s (use --help)\n", arg);
                return -RT_EINVAL;
            }
        }
        else if (arg[0] == '-' && arg[1])
        {
            opt = arg[1];
            if (arg[2] == '=')
                val = arg + 3;
            else if (arg[2])
                val = arg + 2;
        }
        else
        {
            rt_kprintf("cyclictest: unexpected argument: %s\n", arg);
            return -RT_EINVAL;
        }

        /* -n and -q take no value; the rest accept a separated value. */
        takes_value = (opt != 'n' && opt != 'q');
        if (takes_value && !val)
        {
            /* Optional values (-t/-a) stay empty when a flag follows. */
            if (i + 1 < (rt_uint32_t)argc && argv[i + 1][0] != '-')
                val = argv[++i];
        }

        switch (opt)
        {
        case 'n':
            break;
        case 'q':
            opts.quiet = 1;
            break;
        case 't':
            if (!val)
            {
                opts.all_threads = 1;
                break;
            }
            if (parse_number(val, 1, MAX_THREADS, &n))
                goto bad_value;
            opts.num_threads = (rt_uint32_t)n;
            break;
        case 'i':
            if (!val || parse_number(val, 1, MAX_INTERVAL, &opts.interval))
                goto bad_value;
            break;
        case 'd':
            if (!val || parse_number(val, 0, MAX_INTERVAL, &opts.distance))
                goto bad_value;
            break;
        case 'l':
            if (!val || parse_number(val, 0, UINT64_MAX, &opts.max_cycles))
                goto bad_value;
            break;
        case 'D':
            if (!val || parse_duration(val, &opts.duration_ns))
                goto bad_value;
            break;
        case 'p':
            if (!val || parse_number(val, 0, RT_THREAD_PRIORITY_MAX - 1, &n))
                goto bad_value;
            opts.priority = (rt_int32_t)n;
            break;
        case 'a':
            if (!val)
            {
                opts.affinity = AFFINITY_USEALL;
                break;
            }
            if (parse_number(val, 0, 0x7fffffff, &n) || n >= cpus)
                goto bad_value;
            opts.affinity = AFFINITY_SPECIFIED;
            opts.cpu = (rt_int32_t)n;
            break;
        case 'h':
            if (!val || parse_number(val, 1, HIST_MAX, &n))
                goto bad_value;
            opts.histogram = (rt_uint32_t)n;
            break;
        default:
            rt_kprintf("cyclictest: unsupported option: %s (use --help)\n", arg);
            return -RT_EINVAL;
        }
        continue;
bad_value:
        rt_kprintf("cyclictest: invalid value for -%c: '%s'\n", opt,
                   val ? val : "");
        return -RT_EINVAL;
    }

    if (opts.all_threads)
        opts.num_threads = cpus;
    if (!opts.num_threads || opts.num_threads > MAX_THREADS)
    {
        rt_kprintf("cyclictest: threads must be 1..%u\n", (unsigned)MAX_THREADS);
        return -RT_EINVAL;
    }
    if (opts.histogram && opts.num_threads > 1)
    {
        /* histograms are per thread; huge counts would exhaust the heap */
        if (opts.histogram > 65536U)
        {
            rt_kprintf("cyclictest: histogram above 65536 buckets is limited to"
                       " one thread\n");
            return -RT_EINVAL;
        }
    }
    if (!opts.histogram &&
        opts.interval + (opts.num_threads - 1) * opts.distance > MAX_INTERVAL)
    {
        rt_kprintf("cyclictest: effective per-thread interval exceeds %u us\n",
                   (unsigned)MAX_INTERVAL);
        return -RT_EINVAL;
    }

    run = rt_malloc(sizeof(*run));
    if (!run)
    {
        rt_kprintf("cyclictest: out of memory for run state\n");
        return -RT_ENOMEM;
    }
    rt_memset(run, 0, sizeof(*run));
    run->options_storage = opts;
    run->options = &run->options_storage;
    if (rt_sem_init(&run->exit_event, "ctexit", 0, RT_IPC_FLAG_FIFO) != RT_EOK)
    {
        rt_kprintf("cyclictest: cannot initialize worker exit event\n");
        rt_free(run);
        return -RT_ERROR;
    }

    rt_kprintf("# cyclictest " VERSION_STRING
               ": RT-Thread / RT-Smart kernel thread, absolute deadline,"
               " latency in us\n");
    rt_kprintf("# Scheduler: RT-Thread native preemption; priority 0..%d,"
               " smaller is higher (not Linux FIFO)\n",
               (int)(RT_THREAD_PRIORITY_MAX - 1));
    rt_kprintf("# Time base: rdtime at %lu Hz, %lu ns per count"
               " (NOT timer-event or wakeup resolution)\n",
               (unsigned long)CYCLICTEST_TIMER_FREQ,
               (unsigned long)NSEC_PER_COUNT);
    if (!opts.quiet)
        rt_kprintf("# Periodic display is on: console output can add jitter on"
                   " the printing CPU; use -q to measure\n");
    rt_printf_host_only();

    par = rt_malloc(opts.num_threads * sizeof(*par));
    if (!par)
    {
        rt_kprintf("cyclictest: out of memory for thread parameters\n");
        rt_sem_detach(&run->exit_event);
        rt_free(run);
        return -RT_ENOMEM;
    }
    rt_memset(par, 0, opts.num_threads * sizeof(*par));

    for (i = 0; i < opts.num_threads; i++)
    {
        rt_uint32_t j;

        par[i].run = run;
        par[i].interval = opts.interval + (opts.histogram ? 0 : i * opts.distance);
        par[i].cpu = opts.affinity == AFFINITY_SPECIFIED ? opts.cpu :
                     (opts.affinity == AFFINITY_USEALL ? (rt_int32_t)(i % cpus) : -1);
        par[i].priority = opts.priority;
        par[i].stat.min = UINT64_MAX;
        if (!opts.histogram)
            continue;
        par[i].hist_array = rt_malloc(opts.histogram * sizeof(rt_uint64_t));
        par[i].outliers = rt_malloc(opts.histogram * sizeof(rt_uint64_t));
        if (!par[i].hist_array || !par[i].outliers)
        {
            rt_kprintf("cyclictest: out of memory for histogram of thread %u\n",
                       (unsigned)i);
            failed = 1;
            goto out;
        }
        for (j = 0; j < opts.histogram; j++)
        {
            par[i].hist_array[j] = 0;
            par[i].outliers[j] = 0;
        }
    }

    for (i = 0; i < opts.num_threads; i++)
    {
        char name[RT_NAME_MAX];

        rt_snprintf(name, sizeof(name), "ctst%u", (unsigned)i);
        par[i].thread = rt_thread_create(name, timerthread, &par[i],
                                         WORKER_STACK_SIZE,
                                         (rt_uint8_t)opts.priority, 10);
        if (!par[i].thread)
        {
            rt_kprintf("cyclictest: cannot create thread %u\n", (unsigned)i);
            run->abort = 1;
            failed = 1;
            break;
        }
        /* Bind before startup so placement is in effect for the first sample. */
        if (par[i].cpu >= 0)
        {
            if (rt_thread_control(par[i].thread, RT_THREAD_CTRL_BIND_CPU,
                                  (void *)(rt_size_t)par[i].cpu))
            {
                rt_kprintf("cyclictest: cannot bind thread %u to CPU %d\n",
                           (unsigned)i, (int)par[i].cpu);
                rt_thread_delete(par[i].thread);
                par[i].thread = RT_NULL;
                run->abort = 1;
                failed = 1;
                break;
            }
        }
        if (rt_thread_startup(par[i].thread) != RT_EOK)
        {
            rt_kprintf("cyclictest: cannot start thread %u\n", (unsigned)i);
            rt_thread_delete(par[i].thread);
            par[i].thread = RT_NULL;
            run->abort = 1;
            failed = 1;
            break;
        }
        par[i].started = 1;
        created++;
    }

    /* Release every worker at once so they contend from the same instant. */
    if (!failed)
    {
        rt_uint32_t guard = 0;

        while (rt_atomic_load(&run->ready) < created && guard++ < 5000)
            rt_thread_mdelay(1);
        if (rt_atomic_load(&run->ready) < created)
        {
            rt_kprintf("cyclictest: workers did not reach the start gate\n");
            run->abort = 1;
            failed = 1;
        }
    }
    run->start = 1;

    if (!failed)
    {
        rt_uint64_t next_report = 0;
        int announced = 0;

        for (;;)
        {
            rt_uint32_t done = 0, sampled = 0;
            rt_uint64_t sec;

            if (run->stop)
                break;
            for (i = 0; i < created; i++)
            {
                done += __atomic_load_n(&par[i].done, __ATOMIC_ACQUIRE) != 0;
                sampled += par[i].sampled != 0;
            }
            if (!announced && !opts.quiet && sampled == created)
            {
                rt_kprintf("# Ready: every worker recorded its first sample\n");
                announced = 1;
            }
            if (done == created)
                break;
            if (!opts.quiet)
            {
                sec = now_ns() / NSEC_PER_SEC;
                if (sec >= next_report)
                {
                    for (i = 0; i < created; i++)
                        print_stat(&par[i], i, &par[i].display);
                    next_report = sec + 1;
                }
                rt_thread_mdelay(10);
            }
            else
            {
                /* Counting tokens also cover exits/errors before this wait. */
                rt_err_t err = rt_sem_take(&run->exit_event, RT_WAITING_FOREVER);

                if (err != RT_EOK)
                {
                    rt_kprintf("cyclictest: worker event wait failed (error %d)\n",
                               (int)err);
                    failed = 1;
                    break;
                }
            }
        }
    }

    run->stop = 1;
    {
        rt_uint32_t guard = 0;
        rt_bool_t all_stopped = RT_FALSE;

        while (guard++ < 5000)
        {
            rt_uint32_t done = 0;

            for (i = 0; i < created; i++)
                done += __atomic_load_n(&par[i].done, __ATOMIC_ACQUIRE) != 0;
            if (done == created && !rt_atomic_load(&run->notifying))
            {
                __atomic_thread_fence(__ATOMIC_ACQUIRE);
                all_stopped = RT_TRUE;
                break;
            }
            rt_thread_mdelay(1);
        }
        if (!all_stopped)
        {
            /*
             * At least one worker or its final notifier has not finished.
             * Its parameter and heap-owned run/options state are still live;
             * freeing any of them would be a use-after-free.  Leak this bounded,
             * one-shot allocation; a wedged worker requires a system reset.
             */
            rt_kprintf("cyclictest: workers did not stop within 5 s;"
                       " abandoning run state instead of freeing it\n");
            return -RT_ETIMEOUT;
        }
    }

    for (i = 0; i < created; i++)
    {
        if (par[i].error)
        {
            rt_kprintf("cyclictest: thread %u %s (error %d)\n", (unsigned)i,
                       par[i].error_at ? par[i].error_at : "failed",
                       (int)par[i].error);
            failed = 1;
        }
        if (!par[i].done)
        {
            /* Deleting a still-running thread would corrupt the run state. */
            rt_kprintf("cyclictest: thread %u did not stop; not deleting it\n",
                       (unsigned)i);
            failed = 1;
        }
    }

    rt_kprintf("# Final results (latency in us; skipped deadlines are not"
               " samples)\n");
    for (i = 0; i < created; i++)
        print_stat(&par[i], i, &par[i].stat);
    if (opts.histogram)
        print_hist(par, &opts);

out:
    /*
     * A started thread returns from timerthread into RT-Thread's internal
     * exit path, which enqueues it for reclamation by the idle thread.  Only
     * threads that never started (creation succeeded but startup did not)
     * still own their object and may be deleted here; deleting a started one
     * would be a double free.
     */
    for (i = 0; i < created; i++)
    {
        if (par[i].thread && !par[i].started)
            rt_thread_delete(par[i].thread);
    }
    for (i = 0; i < opts.num_threads; i++)
    {
        rt_free(par[i].hist_array);
        rt_free(par[i].outliers);
    }
    rt_free(par);
    rt_sem_detach(&run->exit_event);
    rt_free(run);

    return failed ? -RT_ERROR : 0;
}

static int cyclictest_main(int argc, char **argv)
{
    return cyclictest_run(argc, argv);
}

MSH_CMD_EXPORT_ALIAS(cyclictest_main, cyclictest,
                     RT-Thread cyclictest latency test (-n, --help))
