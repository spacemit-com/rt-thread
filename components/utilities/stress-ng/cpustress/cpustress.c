/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * cpustress: background CPU stress runner for RT-Thread.
 *
 * Copyright (C) 2013-2021 Canonical, Ltd.
 * Copyright (C) 2022-2025 Colin Ian King.
 * RT-Thread adaptation 2026-11-09.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * Method kernels are adapted from stress-ng V0.18.12 (cpustress_methods.c).
 * The --load duty cycle follows the stress_cpu() "busy slice, then sleep
 * (100 - load) / load of it, carrying over sleep error" scheme, measured in
 * RT-Thread ticks of wall time (upstream prefers per-process CPU time).
 * Workers are RT-Thread threads controlled by a manager thread and atomic
 * flags; there are no processes, signals or fork.
 */
#include "cpustress.h"
#include <finsh.h>
#include <string.h>

static rt_atomic_t command_busy;
static rt_atomic_t stop_requested;
static rt_atomic_t start_gate;
static struct
{
    rt_bool_t active, valid, failed;
    struct cs_options options;
    struct cs_worker workers[CS_CPUS];
#ifdef CPUSTRESS_FLOAT
    long double golden[CS_METHODS]; /* written before start_gate, then read-only */
#endif
    rt_uint64_t elapsed_ticks;
    unsigned started;
} run;

static rt_bool_t cs_try_lock(void)
{
    /* Non-atomic expected value: valid for both C11 and HW rt_atomic_t. */
    rt_base_t expected = 0;
    return rt_atomic_compare_exchange_strong(&command_busy, &expected, 1);
}

static void cs_unlock(void)
{
    rt_atomic_store(&command_busy, 0);
}

static rt_bool_t cs_stopping(void)
{
    return rt_atomic_load(&stop_requested) != 0;
}

static void cs_publish(struct cs_worker *w, const struct cs_stats *s)
{
    rt_base_t level = rt_spin_lock_irqsave(&w->stats_lock);
    w->published = *s;
    rt_spin_unlock_irqrestore(&w->stats_lock, level);
}

static void cs_snapshot(struct cs_worker *w, struct cs_stats *s)
{
    rt_base_t level = rt_spin_lock_irqsave(&w->stats_lock);
    *s = w->published;
    rt_spin_unlock_irqrestore(&w->stats_lock, level);
}

static rt_bool_t cs_reference_due(enum cs_method m, rt_uint64_t method_ops)
{
    return cs_method_is_fp(m) && method_ops % CS_VERIFY_INTERVAL == 0;
}

/* Record one completed method invocation. Reference FP operations must be
 * bit-identical to the manager's result for the same default-seeded input. */
static void cs_account(struct cs_stats *s, enum cs_method m, rt_bool_t reference,
                       struct cs_result *res)
{
#ifdef CPUSTRESS_FLOAT
    if (res->fp && reference && res->ok)
    {
        res->exact = RT_TRUE;
        res->expected = cs_fp_bits(run.golden[m]);
        if (res->value != run.golden[m]) res->ok = RT_FALSE;
    }
#else
    (void)reference;
#endif
    s->ops++;
    s->method_ops[m]++;
    if (res->exact && !res->range_error) s->verified++;
    s->checksum = ((s->checksum << 7) | (s->checksum >> 57)) ^ res->fold;
    if (!res->ok)
    {
        if (!s->errors)
        {
            s->error_method = m;
            s->error_range = res->range_error;
            s->expected = res->expected;
            s->actual = res->actual;
        }
        s->errors++;
    }
}

static rt_tick_t cs_ms_ticks(rt_uint32_t ms)
{
    rt_uint64_t ticks = ((rt_uint64_t)ms * RT_TICK_PER_SECOND + 999) / 1000;
    return ticks ? (rt_tick_t)ticks : 1;
}

/* Sleep at most CS_SLICE_MS so a stop request is seen promptly. */
static rt_uint64_t cs_sleep(rt_tick_t ticks, rt_tick_t *last_sleep)
{
    rt_tick_t before = rt_tick_get(), limit = cs_ms_ticks(CS_SLICE_MS);
    rt_thread_delay(ticks > limit ? limit : ticks ? ticks : 1);
    *last_sleep = rt_tick_get();
    return (rt_tick_t)(*last_sleep - before);
}

static enum cs_method cs_next_method(enum cs_method m)
{
    do
        m = m + 1 >= CS_METHODS ? CS_BITOPS : m + 1;
    while (!cs_method_enabled(m));
    return m;
}

static void cs_workload(struct cs_worker *w)
{
    struct cs_stats s = {0};
    struct cs_kernel *k = &w->kernel;
    const unsigned load = w->options->load;
    const rt_tick_t slice = cs_ms_ticks(CS_SLICE_MS);
    const rt_tick_t yield = cs_ms_ticks(CPUSTRESS_YIELD_MS);
    enum cs_method m = w->options->method == CS_ALL ?
        cs_next_method(CS_ALL) : w->options->method;
    rt_tick_t last_sleep = rt_tick_get();
    rt_int64_t debt = 0; /* tick*percent of sleep still owed for --load */
    rt_bool_t reference = cs_reference_due(m, 0);

    if (load == 0)
    {
        /* Upstream sleeps for the whole run at 0% load. */
        while (!cs_stopping())
        {
            s.sleep_ticks += cs_sleep(slice, &last_sleep);
            cs_publish(w, &s);
        }
        return;
    }
    cs_kernel_begin(k, m, reference);
    while (!cs_stopping())
    {
        rt_tick_t start = rt_tick_get(), now = start;
        rt_tick_t busy;
        /* Busy slice: bounded batches until at least one tick has passed. */
        do
        {
            struct cs_result res;
            if (cs_kernel_step(k, &res))
            {
                cs_account(&s, m, reference, &res);
                if (w->options->method == CS_ALL) m = cs_next_method(m);
                reference = cs_reference_due(m, s.method_ops[m]);
                cs_kernel_begin(k, m, reference);
            }
            now = rt_tick_get();
        } while ((rt_tick_t)(now - start) < slice && !cs_stopping());
        busy = (rt_tick_t)(now - start);
        s.busy_ticks += busy;
        cs_publish(w, &s);
        if (load < 100)
        {
            debt += (rt_int64_t)busy * (100 - load);
            while (debt >= (rt_int64_t)load && !cs_stopping())
            {
                rt_uint64_t slept = cs_sleep((rt_tick_t)(debt / load), &last_sleep);
                s.sleep_ticks += slept;
                debt -= (rt_int64_t)slept * load;
            }
            /* Oversleep is repaid by skipping later sleeps, up to one slice. */
            if (debt < -(rt_int64_t)slice * 100) debt = -(rt_int64_t)slice * 100;
        }
        /* Always give idle and lower-priority threads a tick periodically. */
        if ((rt_tick_t)(rt_tick_get() - last_sleep) >= yield && !cs_stopping())
        {
            rt_uint64_t slept = cs_sleep(1, &last_sleep);
            s.sleep_ticks += slept;
            if (load < 100) debt -= (rt_int64_t)slept * load;
        }
        cs_publish(w, &s);
    }
    cs_publish(w, &s);
}

static void cs_worker_entry(void *arg)
{
    struct cs_worker *w = arg;
    while (!rt_atomic_load(&start_gate) && !cs_stopping()) rt_thread_delay(1);
    if (!cs_stopping()) cs_workload(w);
    /* Last access to w. The manager may recycle it after this release-store.
     * RT-Thread itself reclaims the dynamic thread/stack via the idle thread. */
    rt_atomic_store(&w->done, 1);
}

static void cs_release_buffers(void)
{
#ifdef CPUSTRESS_FLOAT
    unsigned i;
    for (i = 0; i < run.options.workers; i++)
    {
        if (run.workers[i].kernel.matrix)
        {
            rt_free_align(run.workers[i].kernel.matrix);
            run.workers[i].kernel.matrix = RT_NULL;
        }
    }
#endif
}

/* Compute reference FP results once with the default seed, using worker 0's
 * matrix buffer before any worker runs. Returns -1 on a range failure,
 * 1 if stopped, 0 on success. */
static int cs_compute_golden(void)
{
#ifdef CPUSTRESS_FLOAT
    enum cs_method m;
    for (m = CS_BITOPS; m < CS_METHODS; m++)
    {
        struct cs_kernel k;
        struct cs_result res;
        if (!cs_method_is_fp(m) || !cs_method_enabled(m) ||
            (run.options.method != CS_ALL && run.options.method != m)) continue;
        rt_memset(&k, 0, sizeof(k));
        k.matrix = run.workers[0].kernel.matrix;
        cs_kernel_begin(&k, m, RT_TRUE);
        while (!cs_kernel_step(&k, &res))
            if (cs_stopping()) return 1;
        if (!res.ok)
        {
            rt_kprintf("cpustress: %s reference result out of range (0x%llx)\n",
                       cs_method_name(m), (unsigned long long)res.actual);
            return -1;
        }
        run.golden[m] = res.value;
    }
#endif
    return 0;
}

static void cs_report(void);

static void cs_manager(void *unused)
{
    unsigned i;
    int golden;
    rt_tick_t previous;
    rt_uint64_t elapsed = 0;
    (void)unused;
    while (!cs_try_lock()) rt_thread_delay(1);
    /* Allocate all buffers and create all workers before starting any. */
    for (i = 0; i < run.options.workers; i++)
    {
        struct cs_worker *w = &run.workers[i];
        char name[RT_NAME_MAX];
#ifdef CS_HAVE_MATRIXPROD
        if (run.options.method == CS_ALL || run.options.method == CS_MATRIXPROD)
        {
            w->kernel.matrix = rt_malloc_align(CS_MATRIX_BYTES, CS_ALIGN);
            if (!w->kernel.matrix) goto setup_failed;
        }
#endif
        rt_snprintf(name, sizeof(name), "cst%u", i);
        w->thread = rt_thread_create(name, cs_worker_entry, w, CS_STACK,
                                     run.options.priority, 10);
        if (!w->thread) goto setup_failed;
#ifdef RT_USING_SMP
        if (w->cpu >= 0 && rt_thread_control(w->thread, RT_THREAD_CTRL_BIND_CPU,
                                (void *)(rt_ubase_t)w->cpu) != RT_EOK)
            goto setup_failed;
#endif
    }
    /* The reference computation can take a while (soft long double), so run
     * it unlocked; status and stop stay usable. Workers are not yet started. */
    cs_unlock();
    golden = cs_compute_golden();
    while (!cs_try_lock()) rt_thread_delay(1);
    if (golden < 0) goto setup_failed;
    if (golden > 0 || cs_stopping())
    {
        for (i = 0; i < run.options.workers; i++) rt_thread_delete(run.workers[i].thread);
        cs_release_buffers();
        run.active = RT_FALSE;
        cs_report();
        cs_unlock();
        return;
    }
    previous = rt_tick_get();
    for (i = 0; i < run.options.workers; i++)
    {
        if (rt_thread_startup(run.workers[i].thread) != RT_EOK)
        {
            unsigned j;
            rt_kprintf("cpustress: worker %u startup failed; stopping\n", i);
            run.failed = RT_TRUE;
            rt_atomic_store(&stop_requested, 1);
            for (j = i; j < run.options.workers; j++)
                rt_thread_delete(run.workers[j].thread);
            break;
        }
        run.started++;
    }
    rt_atomic_store(&start_gate, 1);
    cs_unlock();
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
        while (!cs_try_lock()) rt_thread_delay(1);
        run.elapsed_ticks = elapsed;
        if (done) break;
        cs_unlock();
    }
    cs_release_buffers();
    run.active = RT_FALSE;
    cs_report();
    cs_unlock();
    return;

setup_failed:
    rt_kprintf("cpustress: buffer/thread allocation, CPU binding or reference failed\n");
    for (i = 0; i < run.options.workers; i++)
        if (run.workers[i].thread) rt_thread_delete(run.workers[i].thread);
    cs_release_buffers();
    run.failed = RT_TRUE;
    run.active = RT_FALSE;
    cs_report();
    cs_unlock();
}

static rt_uint64_t cs_per_second(rt_uint64_t count)
{
    return run.elapsed_ticks ? count * RT_TICK_PER_SECOND / run.elapsed_ticks : 0;
}

/* Caller owns command_busy; workers publish only under their stats locks. */
static void cs_report(void)
{
    unsigned i;
    rt_uint64_t ops = 0, verified = 0, errors = 0;
    if (!run.valid)
    {
        rt_kprintf("cpustress: no run yet\n");
        return;
    }
    rt_kprintf("cpustress: %s method=%s workers=%u load=%u%% elapsed=%llu ms\n",
        run.active ? (cs_stopping() ? "stopping" : "running") :
                     (run.failed ? "failed" : "finished"),
        cs_method_name(run.options.method), run.options.workers, run.options.load,
        (unsigned long long)(run.elapsed_ticks * 1000 / RT_TICK_PER_SECOND));
    for (i = 0; i < run.started; i++)
    {
        struct cs_stats s;
        rt_uint64_t total;
        cs_snapshot(&run.workers[i], &s);
        total = s.busy_ticks + s.sleep_ticks;
        ops += s.ops;
        verified += s.verified;
        errors += s.errors;
        rt_kprintf("  worker=%u cpu=%d ops=%llu ops/s=%llu verified=%llu errors=%llu"
                   " busy=%llu%% checksum=0x%llx\n",
            i, run.workers[i].cpu, (unsigned long long)s.ops,
            (unsigned long long)cs_per_second(s.ops), (unsigned long long)s.verified,
            (unsigned long long)s.errors,
            (unsigned long long)(total ? s.busy_ticks * 100 / total : 0),
            (unsigned long long)s.checksum);
        if (run.options.method == CS_ALL)
        {
            enum cs_method m;
            rt_kprintf("   ");
            for (m = CS_BITOPS; m < CS_METHODS; m++)
                if (cs_method_enabled(m))
                    rt_kprintf(" %s=%llu", cs_method_name(m),
                               (unsigned long long)s.method_ops[m]);
            rt_kprintf("\n");
        }
        if (s.errors)
            rt_kprintf("    first error: method=%s %s expected=0x%llx actual=0x%llx\n",
                cs_method_name(s.error_method),
                s.error_range ? "out-of-range" : "mismatch",
                (unsigned long long)s.expected, (unsigned long long)s.actual);
    }
    rt_kprintf("  aggregate: ops=%llu ops/s=%llu verified=%llu errors=%llu\n",
               (unsigned long long)ops, (unsigned long long)cs_per_second(ops),
               (unsigned long long)verified, (unsigned long long)errors);
    if (!run.active)
        rt_kprintf("  result=%s\n", run.failed || errors ? "FAIL" : "COMPLETE");
}

static int cs_number(const char *s, rt_uint64_t max, rt_uint64_t *result)
{
    rt_uint64_t n = 0;
    if (*s < '0' || *s > '9') return -1;
    while (*s >= '0' && *s <= '9')
    {
        unsigned digit = (unsigned)(*s++ - '0');
        if (digit > max || n > (max - digit) / 10) return -1;
        n = n * 10 + digit;
    }
    if (*s) return -1;
    *result = n;
    return 0;
}

static rt_bool_t cs_key(const char *arg, rt_size_t len, const char *key)
{
    return strlen(key) == len && !strncmp(arg, key, len);
}

static int cs_parse(int argc, char **argv, struct cs_options *o)
{
    int i;
    *o = (struct cs_options){CS_ALL, 1, CS_DEFAULT_LOAD, 60, FINSH_THREAD_PRIORITY + 2,
                             -1, RT_FALSE};
    for (i = 2; i < argc; i++)
    {
        const char *key = argv[i], *value = strchr(key, '=');
        rt_size_t len = value ? (rt_size_t)(value - key) : strlen(key);
        rt_uint64_t n;
        if (!strcmp(key, "--bind")) { o->bind = RT_TRUE; continue; }
        if (value) value++;
        else if (++i < argc) value = argv[i];
        else return -1;
        if (cs_key(key, len, "--workers"))
        {
            if (cs_number(value, CS_CPUS, &n) || !n) return -1;
            o->workers = (unsigned)n;
        }
        else if (cs_key(key, len, "--cpu"))
        {
            /* Same meaning as memstress --cpu: one CPU index. */
            if (cs_number(value, CS_CPUS - 1, &n)) return -1;
            o->cpu = (int)n;
        }
        else if (cs_key(key, len, "--method"))
        {
            enum cs_method m;
            for (m = CS_ALL; m < CS_METHODS; m++)
                if (!strcmp(value, cs_method_name(m))) break;
            if (!cs_method_enabled(m)) return -1;
            o->method = m;
        }
        else if (cs_key(key, len, "--load"))
        {
            if (cs_number(value, 100, &n)) return -1;
            o->load = (unsigned)n;
        }
        else if (cs_key(key, len, "--seconds"))
        {
            if (cs_number(value, 31536000U, &n)) return -1;
            o->seconds = (rt_uint32_t)n;
        }
        else return -1;
    }
    if (o->workers < 1 || o->workers > CS_CPUS) return -1;
    if (o->cpu >= 0 && (o->workers != 1 || o->bind)) return -1;
    if (o->priority >= RT_THREAD_PRIORITY_MAX - 1) return -1;
    return 0;
}

static void cs_help(void)
{
    enum cs_method m;
    /* One line per call keeps every message well inside the console buffer. */
    rt_kprintf("cpustress start [--workers=N] [--bind | --cpu=C] [--method=NAME]\n");
    rt_kprintf("  [--load=P] [--seconds=S]   defaults: 1 worker, all, %u, 60\n",
               CS_DEFAULT_LOAD);
    rt_kprintf("cpustress status | stop | help\n");
    rt_kprintf("Methods:");
    for (m = CS_ALL; m < CS_METHODS; m++)
        if (cs_method_enabled(m)) rt_kprintf(" %s", cs_method_name(m));
    rt_kprintf("\n");
    rt_kprintf("--workers=1..%u; --bind pins worker i to CPU i;\n", CS_CPUS);
    rt_kprintf("--cpu=C pins a single worker to CPU C (not with --bind).\n");
    rt_kprintf("--load=0..100 per worker; 0 sleeps. seconds=0 runs until stop.\n");
    rt_kprintf("Workers sleep 1 tick at least every %u ms, even at load 100.\n",
               (unsigned)CPUSTRESS_YIELD_MS);
    rt_kprintf("Adapted from stress-ng V0.18.12 (GPL-2.0-or-later).\n");
    rt_kprintf("ops are method calls, not normalized stress-ng bogo-ops.\n");
}

static int cs_start(int argc, char **argv)
{
    struct cs_options options;
    rt_size_t total, used, peak, need;
    rt_thread_t manager;
    unsigned i;
    if (run.active)
    {
        rt_kprintf("cpustress: already running; stop and wait for finished\n");
        return -RT_EBUSY;
    }
    if (cs_parse(argc, argv, &options))
    {
        rt_kprintf("cpustress: invalid options or method disabled in Kconfig\n");
        cs_help();
        return -RT_EINVAL;
    }
    rt_memory_info(&total, &used, &peak);
    need = (rt_size_t)CPUSTRESS_RESERVE_KB * 1024 +
           (options.workers + 1) * (CS_STACK + sizeof(struct rt_thread) + 1024);
#ifdef CS_HAVE_MATRIXPROD
    if (options.method == CS_ALL || options.method == CS_MATRIXPROD)
        need += options.workers * (CS_MATRIX_BYTES + CS_ALIGN);
#endif
    if (used > total || need > total - used)
    {
        rt_kprintf("cpustress: insufficient free heap (need %lu bytes incl. reserve)\n",
                   (unsigned long)need);
        return -RT_ENOMEM;
    }
    rt_memset(&run, 0, sizeof(run));
    run.options = options;
    run.valid = RT_TRUE;
    for (i = 0; i < options.workers && i < CS_CPUS; i++)
    {
        struct cs_worker *w = &run.workers[i];
        w->id = i;
        w->cpu = options.bind ? (int)i : options.cpu;
        w->options = &run.options;
        cs_mwc_seed_worker(&w->kernel.rng, i);
        rt_spin_lock_init(&w->stats_lock);
        rt_atomic_store(&w->done, 0);
    }
    rt_atomic_store(&stop_requested, 0);
    rt_atomic_store(&start_gate, 0);
    manager = rt_thread_create("cstctl", cs_manager, RT_NULL, CS_STACK,
                               FINSH_THREAD_PRIORITY + 1, 10);
    if (!manager)
    {
        run.failed = RT_TRUE;
        rt_kprintf("cpustress: cannot create manager\n");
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
    rt_kprintf("cpustress: background start requested; method=%s workers=%u load=%u%%"
               " priority=%u\n", cs_method_name(options.method), options.workers,
               options.load, options.priority);
    return RT_EOK;
}

static int cpustress(int argc, char **argv)
{
    int ret = RT_EOK;
    if (!cs_try_lock())
    {
        rt_kprintf("cpustress: control busy, retry shortly\n");
        return -RT_EBUSY;
    }
    if (argc >= 2 && !strcmp(argv[1], "start")) ret = cs_start(argc, argv);
    else if (argc == 2 && !strcmp(argv[1], "status")) cs_report();
    else if (argc == 2 && !strcmp(argv[1], "stop"))
    {
        if (run.active)
        {
            rt_atomic_store(&stop_requested, 1);
            rt_kprintf("cpustress: stop requested; wait for finished before restarting\n");
        }
        else rt_kprintf("cpustress: not running\n");
    }
    else
    {
        cs_help();
        if (argc > 1 && !(argc == 2 && !strcmp(argv[1], "help"))) ret = -RT_EINVAL;
    }
    cs_unlock();
    return ret;
}
MSH_CMD_EXPORT(cpustress, Background CPU stress from stress-ng methods);
