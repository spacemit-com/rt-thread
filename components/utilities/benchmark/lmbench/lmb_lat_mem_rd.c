/*
 * Memory load latency, lmbench lat_mem_rd methodology: pointer chase over a
 * random cycle, reported as ns per load.
 */
#include <rtthread.h>
#include <stdlib.h>
#include <string.h>
#include "lmb_core.h"
#include "../common/bench_time.h"

#define LMB_LAT_MIN_KB   4
#define LMB_LAT_MAX_KB   8192
#define LMB_LAT_STRIDE   64
#define LMB_LAT_LOADS    100000
#define LMB_LAT_TRIES    5

static void lmb_chase(char *base, rt_uint32_t loads)
{
    volatile char **p = (volatile char **)base;

    while (loads--)
        p = (volatile char **)*p;
}

static int lmb_build_cycle(char *base, rt_uint32_t size, rt_uint32_t stride)
{
    rt_uint32_t n = size / stride, i;
    rt_uint32_t *idx = rt_malloc(n * sizeof(rt_uint32_t));

    if (idx == RT_NULL)
        return -1;
    for (i = 0; i < n; i++)
        idx[i] = i;
    for (i = n - 1; i > 0; i--)
    {
        rt_uint32_t j = (rt_uint32_t)rand() % (i + 1);
        rt_uint32_t t = idx[i];

        idx[i] = idx[j];
        idx[j] = t;
    }
    for (i = 0; i < n; i++)
        *(char **)(base + (size_t)idx[i] * stride) =
            base + (size_t)idx[(i + 1) % n] * stride;
    rt_free(idx);

    return 0;
}

static double lmb_lat_one(rt_uint32_t size, rt_uint32_t stride)
{
    char *base;
    rt_uint32_t i;
    double best = 1e30;

    base = rt_malloc_align(size, 4096);
    if (base == RT_NULL)
        return -1;
    if (lmb_build_cycle(base, size, stride) != 0)
    {
        rt_free_align(base);
        return -1;
    }

    lmb_chase(base, 1000);
    for (i = 0; i < LMB_LAT_TRIES; i++)
    {
        rt_uint64_t t0 = perf_rdtime();
        rt_uint64_t t1;
        double ns;

        lmb_chase(base, LMB_LAT_LOADS);
        t1 = perf_rdtime();
        ns = (double)(t1 - t0) * 1e9 / (double)PERF_TIMER_FREQ / LMB_LAT_LOADS;
        if (ns < best)
            best = ns;
    }
    rt_free_align(base);

    return best;
}

static int lmb_lat_mem_rd(int argc, char **argv)
{
    rt_uint32_t max_kb = LMB_LAT_MAX_KB;
    rt_uint32_t stride = LMB_LAT_STRIDE;
    rt_uint32_t kb;

    if (argc > 1)
        max_kb = (rt_uint32_t)atoi(argv[1]);
    if (argc > 2)
        stride = (rt_uint32_t)atoi(argv[2]);

    rt_kprintf("memory load latency, stride %u bytes\n", stride);
    for (kb = LMB_LAT_MIN_KB; kb <= max_kb; kb *= 2)
    {
        double ns = lmb_lat_one(kb * 1024, stride);

        if (ns < 0)
        {
            rt_kprintf("%8u KB : alloc failed\n", kb);
            break;
        }
        rt_kprintf("%8u KB : %8.2f ns\n", kb, ns);
    }

    return 0;
}

static int lmb_lat_cmd(int argc, char **argv)
{
    return lmb_run_pinned(lmb_lat_mem_rd, argc, argv);
}
MSH_CMD_EXPORT_ALIAS(lmb_lat_cmd, lmb_lat_mem_rd, memory load latency (ns/load));
