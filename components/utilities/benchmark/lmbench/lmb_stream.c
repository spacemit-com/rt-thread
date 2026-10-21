/*
 * STREAM memory bandwidth (McCalpin): copy, scale, add, triad.
 * Bandwidth counts bytes read plus bytes written per kernel.
 */
#include <rtthread.h>
#include <stdlib.h>
#include <string.h>
#include "lmb_core.h"
#include "../common/bench_time.h"

#pragma GCC optimize("O3", "no-tree-loop-distribute-patterns")

#define LMB_STREAM_DEFAULT_KB  4096
#define LMB_STREAM_NTIMES      10

static const char *stream_names[] = { "copy", "scale", "add", "triad" };
static const int stream_moves[] = { 2, 2, 3, 3 };

static void stream_kernel(int kernel, double * restrict pa,
                          double * restrict pb, double * restrict pc,
                          rt_uint32_t n)
{
    rt_uint32_t i;

    switch (kernel)
    {
    case 0:
        for (i = 0; i < n; i++)
            pa[i] = pb[i];
        break;
    case 1:
        for (i = 0; i < n; i++)
            pa[i] = 2.0 * pb[i];
        break;
    case 2:
        for (i = 0; i < n; i++)
            pa[i] = pb[i] + pc[i];
        break;
    default:
        for (i = 0; i < n; i++)
            pa[i] = pb[i] + 2.0 * pc[i];
        break;
    }
}

static double stream_time(int kernel, double *pa, double *pb, double *pc,
                          rt_uint32_t n, rt_uint32_t bytes)
{
    double best = 1e30;
    int t;

    for (t = 0; t < LMB_STREAM_NTIMES; t++)
    {
        rt_uint64_t t0 = perf_rdtime();
        rt_uint64_t t1;
        double ns;

        stream_kernel(kernel, pa, pb, pc, n);
        t1 = perf_rdtime();
        ns = (double)(t1 - t0) * 1e9 / (double)PERF_TIMER_FREQ;
        if (ns < best)
            best = ns;
    }

    return best;
}

static int lmb_stream(int argc, char **argv)
{
    rt_uint32_t kb = LMB_STREAM_DEFAULT_KB;
    rt_uint32_t bytes, n, i;
    double *a, *b, *c, total = 0;
    int k;

    if (argc > 1)
        kb = (rt_uint32_t)atoi(argv[1]);
    bytes = kb * 1024;
    n = bytes / sizeof(double);

    a = rt_malloc_align(bytes, 4096);
    b = rt_malloc_align(bytes, 4096);
    c = rt_malloc_align(bytes, 4096);
    if (a == RT_NULL || b == RT_NULL || c == RT_NULL)
    {
        rt_kprintf("alloc %u KB x3 failed\n", kb);
        if (a) rt_free_align(a);
        if (b) rt_free_align(b);
        if (c) rt_free_align(c);
        return -1;
    }

    for (i = 0; i < n; i++)
    {
        a[i] = 0.0;
        b[i] = 1.0;
        c[i] = 2.0;
    }

    rt_kprintf("STREAM, %u KiB per array, %d passes\n", kb, LMB_STREAM_NTIMES);
    for (k = 0; k < 4; k++)
    {
        double ns = stream_time(k, a, b, c, n, bytes);
        double mb = (double)bytes * stream_moves[k] / ns * 1e9 / 1e6;

        rt_kprintf("%-8s : %8.1f MB/s\n", stream_names[k], mb);
        total += mb;
    }
    rt_kprintf("Average  : %8.1f MB/s\n", total / 4.0);

    rt_free_align(a);
    rt_free_align(b);
    rt_free_align(c);
    return 0;
}

static int lmb_stream_cmd(int argc, char **argv)
{
    return lmb_run_pinned(lmb_stream, argc, argv);
}
MSH_CMD_EXPORT_ALIAS(lmb_stream_cmd, lmb_stream, STREAM memory bandwidth);
