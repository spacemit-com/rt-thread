/*
 * SPDX-License-Identifier: Apache-2.0
 * Background memory stress runner for RT-Thread.
 * Independently implemented; see memstress_workloads.c for provenance.
 * --test=upstream runs stress-ng derived methods from memstress_upstream.c.
 */
#include "memstress.h"
#include <finsh.h>
#include <string.h>

#ifdef RT_USING_SMP
#define MS_CPUS RT_CPUS_NR
#else
#define MS_CPUS 1
#endif

static rt_atomic_t command_busy;
static rt_atomic_t stop_requested;
static rt_atomic_t start_gate;
static struct
{
    rt_bool_t active, valid, failed;
    struct ms_options options;
    struct ms_worker workers[MEMSTRESS_MAX_WORKERS];
    rt_uint64_t elapsed_ticks;
    rt_size_t heap_before;
    unsigned started;
} run;

static rt_bool_t ms_try_lock(void)
{
    rt_atomic_t expected = 0;
    return rt_atomic_compare_exchange_strong(&command_busy, &expected, 1);
}

static void ms_unlock(void)
{
    rt_atomic_store(&command_busy, 0);
}

rt_bool_t ms_stopping(void)
{
    return rt_atomic_load(&stop_requested) != 0;
}

void ms_publish(struct ms_worker *w, const struct ms_stats *s)
{
    rt_base_t level = rt_spin_lock_irqsave(&w->stats_lock);
    w->published = *s;
    rt_spin_unlock_irqrestore(&w->stats_lock, level);
}

static void ms_snapshot(struct ms_worker *w, struct ms_stats *s)
{
    rt_base_t level = rt_spin_lock_irqsave(&w->stats_lock);
    *s = w->published;
    rt_spin_unlock_irqrestore(&w->stats_lock, level);
}

static void ms_rate(const char *label, rt_uint64_t bytes)
{
    /* Integer KiB/s avoids floating point formatter dependencies. Divide by
     * KiB first so practical long runs cannot overflow the multiplication. */
    rt_uint64_t rate = run.elapsed_ticks ?
        (bytes / 1024) * RT_TICK_PER_SECOND / run.elapsed_ticks : 0;
    rt_kprintf(" %s=%llu.%03llu MiB/s", label,
               (unsigned long long)(rate / 1024),
               (unsigned long long)((rate % 1024) * 1000 / 1024));
}

/* Caller owns command_busy; workers publish only under their stats locks. */
static void ms_report(void)
{
    unsigned i;
    rt_uint64_t read = 0, write = 0, errors = 0, failures = 0;
    rt_size_t total, used, peak;
    if (!run.valid)
    {
        rt_kprintf("memstress: no run yet\n");
        return;
    }
    rt_kprintf("memstress: %s test=%s method=%s workers=%u budget=%lu elapsed=%llu ms\n",
        run.active ? (ms_stopping() ? "stopping" : "running") :
                     (run.failed ? "failed" : "finished"),
        ms_test_name(run.options.test), ms_method_name(run.options.method),
        run.options.workers, (unsigned long)run.options.bytes,
        (unsigned long long)(run.elapsed_ticks * 1000 / RT_TICK_PER_SECOND));
    for (i = 0; i < run.started; i++)
    {
        struct ms_stats s;
        ms_snapshot(&run.workers[i], &s);
        read += s.read_bytes;
        write += s.write_bytes;
        errors += s.errors;
        failures += s.failures;
        rt_kprintf("  worker=%u cpu=%d passes=%llu ops=%llu verified=%llu errors=%llu\n",
            i, run.workers[i].cpu, (unsigned long long)s.passes,
            (unsigned long long)s.operations, (unsigned long long)s.verified_bytes,
            (unsigned long long)s.errors);
        ms_rate("read", s.read_bytes);
        ms_rate("write", s.write_bytes);
        rt_kprintf(" checksum=0x%llx\n", (unsigned long long)s.checksum);
        if (run.options.test == MS_HEAP)
            rt_kprintf("    alloc=%llu free=%llu failures=%llu live=%lu peak=%lu\n",
                (unsigned long long)s.allocations, (unsigned long long)s.frees,
                (unsigned long long)s.failures, (unsigned long)s.live,
                (unsigned long)s.peak);
#ifdef MEMSTRESS_UPSTREAM
        if (run.options.test == MS_UPSTREAM)
            rt_kprintf("    vm bogo-ops=%llu (stress-ng V0.18.12 counter >> 12)\n",
                (unsigned long long)ms_up_bogo_ops(&s));
#endif
        if (s.errors)
            rt_kprintf("    first mismatch: block offset=%lu expected=0x%llx actual=0x%llx\n",
                (unsigned long)s.first_offset, (unsigned long long)s.expected,
                (unsigned long long)s.actual);
    }
    rt_kprintf("  aggregate (logical traffic, wall-time average):");
    ms_rate("read", read);
    ms_rate("write", write);
    rt_kprintf(" errors=%llu alloc_failures=%llu\n",
               (unsigned long long)errors, (unsigned long long)failures);
    rt_memory_info(&total, &used, &peak);
    rt_kprintf("  heap used: before=%lu now=%lu total=%lu (thread reclamation may be pending)\n",
               (unsigned long)run.heap_before, (unsigned long)used, (unsigned long)total);
    if (!run.active)
        rt_kprintf("  result=%s%s\n", run.failed || errors ? "FAIL" : "COMPLETE",
                   failures ? " (allocation failures recorded)" : "");
}

static void ms_worker_entry(void *arg)
{
    struct ms_worker *w = arg;
    while (!rt_atomic_load(&start_gate) && !ms_stopping()) rt_thread_delay(1);
    if (!ms_stopping()) ms_workload(w);
    /* Last access to w. The manager may recycle it after this release-store.
     * RT-Thread itself reclaims the dynamic thread/stack via the idle thread. */
    rt_atomic_store(&w->done, 1);
}

static void ms_release_buffers(void)
{
    unsigned i;
    for (i = 0; i < run.options.workers; i++)
    {
        if (run.workers[i].buffer)
        {
            rt_free_align(run.workers[i].buffer);
            run.workers[i].buffer = RT_NULL;
        }
    }
}

static void ms_manager(void *unused)
{
    unsigned i;
    rt_tick_t previous;
    rt_uint64_t elapsed = 0;
    (void)unused;
    while (!ms_try_lock()) rt_thread_delay(1);
    /* Allocate all buffers and create all workers before starting any. This
     * makes low-memory/affinity failure unwind without deleting live workers. */
    for (i = 0; i < run.options.workers; i++)
    {
        struct ms_worker *w = &run.workers[i];
        char name[RT_NAME_MAX];
        if (run.options.test != MS_HEAP)
        {
            w->buffer = rt_malloc_align(w->budget, MS_ALIGN);
            if (!w->buffer) goto setup_failed;
        }
        rt_snprintf(name, sizeof(name), "mst%u", i);
        w->thread = rt_thread_create(name, ms_worker_entry, w, MS_STACK,
                                     run.options.priority, 10);
        if (!w->thread) goto setup_failed;
#ifdef RT_USING_SMP
        if (w->cpu >= 0 && rt_thread_control(w->thread, RT_THREAD_CTRL_BIND_CPU,
                            (void *)(rt_ubase_t)w->cpu) != RT_EOK)
            goto setup_failed;
#endif
    }
    previous = rt_tick_get();
    for (i = 0; i < run.options.workers; i++)
    {
        if (rt_thread_startup(run.workers[i].thread) != RT_EOK)
        {
            unsigned j;
            run.failed = RT_TRUE;
            rt_atomic_store(&stop_requested, 1);
            for (j = i; j < run.options.workers; j++)
                rt_thread_delete(run.workers[j].thread);
            break;
        }
        run.started++;
    }
    rt_atomic_store(&start_gate, 1);
    ms_unlock();
    for (;;)
    {
        rt_bool_t done = RT_TRUE;
        rt_tick_t now;
        rt_thread_mdelay(10);
        now = rt_tick_get();
        /* Accumulate short deltas, including across rt_tick_t wrap. */
        elapsed += (rt_tick_t)(now - previous);
        previous = now;
        if (run.options.seconds && elapsed >=
            (rt_uint64_t)run.options.seconds * RT_TICK_PER_SECOND)
            rt_atomic_store(&stop_requested, 1);
        for (i = 0; i < run.started; i++)
            if (!rt_atomic_load(&run.workers[i].done)) done = RT_FALSE;
        while (!ms_try_lock()) rt_thread_delay(1);
        run.elapsed_ticks = elapsed;
        if (done) break;
        ms_unlock();
    }
    ms_release_buffers();
    run.active = RT_FALSE;
    ms_report();
    ms_unlock();
    return;

setup_failed:
    rt_kprintf("memstress: buffer/thread allocation or CPU binding failed\n");
    for (i = 0; i < run.options.workers; i++)
        if (run.workers[i].thread) rt_thread_delete(run.workers[i].thread);
    ms_release_buffers();
    run.failed = RT_TRUE;
    run.active = RT_FALSE;
    ms_report();
    ms_unlock();
}

static int ms_number(const char *s, rt_uint64_t max, rt_bool_t suffix,
                     rt_uint64_t *result)
{
    rt_uint64_t n = 0, multiplier = 1;
    if (*s < '0' || *s > '9') return -1;
    while (*s >= '0' && *s <= '9')
    {
        unsigned digit = (unsigned)(*s++ - '0');
        if (digit > max || n > (max - digit) / 10) return -1;
        n = n * 10 + digit;
    }
    if (suffix && (*s == 'K' || *s == 'k' || *s == 'M' || *s == 'm'))
    {
        multiplier = (*s == 'K' || *s == 'k') ? 1024 : 1024 * 1024;
        s++;
    }
    if (*s || n > max / multiplier) return -1;
    *result = n * multiplier;
    return 0;
}

static rt_bool_t ms_key(const char *arg, rt_size_t len, const char *key)
{
    return strlen(key) == len && !strncmp(arg, key, len);
}

static int ms_parse(int argc, char **argv, struct ms_options *o)
{
    int i;
    rt_bool_t method_set = RT_FALSE;
    const char *method = RT_NULL;
    enum ms_method m, first, last;
    *o = (struct ms_options){MS_BANDWIDTH, MS_RW, 8U * 1024 * 1024,
                            60, 1, 1, FINSH_THREAD_PRIORITY + 2, -1, RT_FALSE};
    for (i = 2; i < argc; i++)
    {
        const char *key = argv[i], *value = strchr(key, '=');
        rt_size_t len = value ? (rt_size_t)(value - key) : strlen(key);
        rt_uint64_t n;
        if (!strcmp(key, "--bind")) { o->bind = RT_TRUE; continue; }
        if (value) value++;
        else if (++i < argc) value = argv[i];
        else return -1;
        if (ms_key(key, len, "--test"))
        {
            if (!strcmp(value, "bandwidth")) o->test = MS_BANDWIDTH;
#ifdef MEMSTRESS_PATTERN
            else if (!strcmp(value, "pattern")) o->test = MS_PATTERN;
#endif
#ifdef MEMSTRESS_HEAP
            else if (!strcmp(value, "heap")) o->test = MS_HEAP;
#endif
#ifdef MEMSTRESS_UPSTREAM
            else if (!strcmp(value, "upstream")) o->test = MS_UPSTREAM;
#endif
            else return -1;
        }
        else if (ms_key(key, len, "--method"))
        {
            method = value; /* resolved below: names depend on --test */
            method_set = RT_TRUE;
        }
        else if (ms_key(key, len, "--bytes"))
        {
            if (ms_number(value, (rt_size_t)-1, RT_TRUE, &n)) return -1;
            o->bytes = (rt_size_t)n;
        }
        else if (ms_key(key, len, "--workers"))
        {
            if (ms_number(value, MEMSTRESS_MAX_WORKERS, RT_FALSE, &n) || !n) return -1;
            o->workers = (unsigned)n;
        }
        else if (ms_key(key, len, "--seconds"))
        {
            if (ms_number(value, 31536000U, RT_FALSE, &n)) return -1;
            o->seconds = (rt_uint32_t)n;
        }
        else if (ms_key(key, len, "--cpu"))
        {
            if (ms_number(value, MS_CPUS - 1, RT_FALSE, &n)) return -1;
            o->cpu = (int)n;
        }
        else if (ms_key(key, len, "--seed"))
        {
            if (ms_number(value, 0xffffffffU, RT_FALSE, &n) || !n) return -1;
            o->seed = (rt_uint32_t)n;
        }
        else return -1;
    }
    if (o->workers > MS_CPUS || (o->cpu >= 0 && (o->workers != 1 || o->bind))) return -1;
    if (o->priority >= RT_THREAD_PRIORITY_MAX - 1) return -1;
    /* Pattern and upstream share some names (checkerboard, walk-0d, walk-1d,
     * all) but are different algorithms; look up only the test's own range. */
    if (o->test == MS_HEAP)
    {
        if (method_set) return -1;
        o->method = MS_ALL;
    }
    else
    {
        first = o->test == MS_BANDWIDTH ? MS_READ :
                o->test == MS_PATTERN ? MS_ALL : MS_UP_ALL;
        last = o->test == MS_BANDWIDTH ? MS_SET :
               o->test == MS_PATTERN ? MS_MOVE_INV : MS_UP_ZERO_ONE;
        if (!method_set)
            o->method = o->test == MS_BANDWIDTH ? MS_RW : first;
        else
        {
            for (m = first; m <= last; m++)
                if (!strcmp(method, ms_method_name(m))) break;
            if (m > last) return -1;
            o->method = m;
        }
    }
    if (o->bytes / o->workers < MS_MIN_BYTES) return -1;
    return 0;
}

static void ms_help(void)
{
    rt_kprintf("memstress start [--test=bandwidth|pattern|heap|upstream] [--method=NAME]\n"
               "  --bytes=8M --workers=1 --seconds=60 --bind | --cpu=0 --seed=1\n"
               "memstress status | stop | help\n");
    rt_kprintf("Bandwidth: read write rw copy memset (default rw)\n"
               "Pattern: all zero one checkerboard walk-0d walk-1d random move-inv\n");
#ifdef MEMSTRESS_UPSTREAM
    rt_kprintf("Upstream (stress-ng V0.18.12 vm, GPL): all checkerboard gray incdec\n"
               "  read64 walk-0d walk-1d write64 zero-one (default all)\n");
#endif
    rt_kprintf("bytes is TOTAL buffer/live-heap budget, copy includes BOTH buffers.\n"
               "seconds=0 runs until stop; cpu=-1 in status means unbound.\n"
               "Heap uses 32 slots/worker, up to 64 KiB/block; budget is a cap.\n");
    rt_kprintf("Use --key=value to fit msh argument limits; keep lines short.\n"
               "No shared-buffer mode. Workers sleep 1 tick periodically.\n"
               "Rates are logical traffic, not measured DDR bus bandwidth.\n");
}

static int ms_start(int argc, char **argv)
{
    struct ms_options options;
    rt_size_t total, used, peak, reserve, per_worker;
    rt_thread_t manager;
    unsigned i;
    if (run.active)
    {
        rt_kprintf("memstress: already running; stop and wait for finished\n");
        return -RT_EBUSY;
    }
    if (ms_parse(argc, argv, &options))
    {
        rt_kprintf("memstress: invalid options or test disabled in Kconfig\n");
        ms_help();
        return -RT_EINVAL;
    }
    rt_memory_info(&total, &used, &peak);
    reserve = (rt_size_t)MEMSTRESS_RESERVE_KB * 1024 +
              (options.workers + 1) * (MS_STACK + sizeof(struct rt_thread) + 1024);
    if (used > total || reserve > total - used || options.bytes > total - used - reserve)
    {
        rt_kprintf("memstress: insufficient free heap for budget and %lu-byte reserve\n",
                   (unsigned long)reserve);
        return -RT_ENOMEM;
    }
    rt_memset(&run, 0, sizeof(run));
    run.options = options;
    run.heap_before = used;
    run.valid = RT_TRUE;
    per_worker = (options.bytes / options.workers) & ~(rt_size_t)(MS_ALIGN - 1);
    for (i = 0; i < options.workers; i++)
    {
        struct ms_worker *w = &run.workers[i];
        w->id = i;
        w->cpu = options.bind ? (int)i : options.cpu;
        w->budget = per_worker;
        w->size = (options.method == MS_COPY ? per_worker / 2 : per_worker) &
                  ~(rt_size_t)(MS_ALIGN - 1);
        if (options.test == MS_UPSTREAM)
            w->size = per_worker & ~(rt_size_t)(MS_UP_PAGE - 1);
        w->options = &run.options;
        w->rng = options.seed ^ (0x9e3779b9U * (i + 1));
        if (!w->rng) w->rng = 1;
        rt_spin_lock_init(&w->stats_lock);
        rt_atomic_store(&w->done, 0);
    }
    rt_atomic_store(&stop_requested, 0);
    rt_atomic_store(&start_gate, 0);
    manager = rt_thread_create("mstctl", ms_manager, RT_NULL, MS_STACK,
                               FINSH_THREAD_PRIORITY + 1, 10);
    if (!manager)
    {
        run.failed = RT_TRUE;
        rt_kprintf("memstress: cannot create manager\n");
        return -RT_ENOMEM;
    }
    run.active = RT_TRUE;
    if (rt_thread_startup(manager) != RT_EOK)
    {
        rt_thread_delete(manager);
        run.active = RT_FALSE;
        run.failed = RT_TRUE;
        return -RT_ERROR;
    }
    rt_kprintf("memstress: background start requested; workers=%u budget=%lu bytes priority=%u\n",
               options.workers, (unsigned long)(per_worker * options.workers), options.priority);
    return RT_EOK;
}

static int memstress(int argc, char **argv)
{
    int ret = RT_EOK;
    if (!ms_try_lock())
    {
        rt_kprintf("memstress: control busy, retry shortly\n");
        return -RT_EBUSY;
    }
    if (argc >= 2 && !strcmp(argv[1], "start")) ret = ms_start(argc, argv);
    else if (argc == 2 && !strcmp(argv[1], "status")) ms_report();
    else if (argc == 2 && !strcmp(argv[1], "stop"))
    {
        if (run.active)
        {
            rt_atomic_store(&stop_requested, 1);
            rt_kprintf("memstress: stop requested; wait for finished before restarting\n");
        }
        else rt_kprintf("memstress: not running\n");
    }
    else
    {
        ms_help();
        if (argc > 1 && !(argc == 2 && !strcmp(argv[1], "help"))) ret = -RT_EINVAL;
    }
    ms_unlock();
    return ret;
}
MSH_CMD_EXPORT(memstress, Background memory stress and verification);
