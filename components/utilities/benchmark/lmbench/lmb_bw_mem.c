/*
 * Memory bandwidth, lmbench bw_mem style: memset / memcpy / read / write over
 * a buffer, reported in MB/s (1 MB = 1e6 bytes).
 */
#include <rtthread.h>
#include <stdlib.h>
#include <string.h>
#include "lmb_core.h"
#include "../common/bench_time.h"

#define LMB_BW_DEFAULT_KB  4096
#define LMB_BW_TRIES       5

static volatile rt_uint64_t lmb_sink;

static double lmb_elapsed_ns(rt_uint64_t t0, rt_uint64_t t1)
{
    return (double)(t1 - t0) * 1e9 / (double)PERF_TIMER_FREQ;
}

static void lmb_bw_report(const char *name, rt_uint32_t size, double ns)
{
    if (ns <= 0)
        return;
    rt_kprintf("%-16s : %8.1f MB/s\n", name, (double)size / ns * 1e9 / 1e6);
}

static void lmb_bw_run(const char *name, char *dst, char *src, rt_uint32_t size,
                       int op)
{
    double best = 1e30;
    int i;

    for (i = 0; i < LMB_BW_TRIES; i++)
    {
        rt_uint64_t t0 = perf_rdtime();
        rt_uint64_t t1;
        double ns;

        switch (op)
        {
        case 0: /* bzero */
            memset(dst, 0, size);
            break;
        case 1: /* bcopy */
            memcpy(dst, src, size);
            break;
        case 2: /* rd */
        {
            volatile rt_uint64_t *p = (volatile rt_uint64_t *)src;
            rt_uint64_t s0 = 0, s1 = 0, s2 = 0, s3 = 0;
            rt_uint64_t s4 = 0, s5 = 0, s6 = 0, s7 = 0;
            rt_uint32_t n = size / sizeof(rt_uint64_t), k = 0;

            for (; k + 8 <= n; k += 8)
            {
                s0 += p[k + 0]; s1 += p[k + 1];
                s2 += p[k + 2]; s3 += p[k + 3];
                s4 += p[k + 4]; s5 += p[k + 5];
                s6 += p[k + 6]; s7 += p[k + 7];
            }
            for (; k < n; k++)
                s0 += p[k];
            lmb_sink = s0 + s1 + s2 + s3 + s4 + s5 + s6 + s7;
            break;
        }
        case 3: /* wr */
        {
            volatile rt_uint64_t *p = (volatile rt_uint64_t *)dst;
            rt_uint32_t n = size / sizeof(rt_uint64_t), k = 0;
            rt_uint64_t v = (rt_uint64_t)lmb_sink;

            for (; k + 8 <= n; k += 8)
            {
                p[k + 0] = v; p[k + 1] = v;
                p[k + 2] = v; p[k + 3] = v;
                p[k + 4] = v; p[k + 5] = v;
                p[k + 6] = v; p[k + 7] = v;
            }
            for (; k < n; k++)
                p[k] = v;
            break;
        }
        default: /* rdwr */
        {
            volatile rt_uint64_t *p = (volatile rt_uint64_t *)dst;
            rt_uint32_t n = size / sizeof(rt_uint64_t), k;
            rt_uint64_t sum = 0;

            for (k = 0; k < n; k++)
            {
                rt_uint64_t v = p[k];

                sum += v;
                p[k] = v;
            }
            lmb_sink = sum;
            break;
        }
        }
        t1 = perf_rdtime();
        ns = lmb_elapsed_ns(t0, t1);
        if (ns < best)
            best = ns;
    }
    lmb_bw_report(name, size, best);
}

static int lmb_bw_mem(int argc, char **argv)
{
    rt_uint32_t size = LMB_BW_DEFAULT_KB * 1024;
    char *dst, *src;

    if (argc > 1)
        size = (rt_uint32_t)atoi(argv[1]) * 1024;

    dst = rt_malloc_align(size, 4096);
    src = rt_malloc_align(size, 4096);
    if (dst == RT_NULL || src == RT_NULL)
    {
        rt_kprintf("alloc %u KB failed\n", size / 1024);
        if (dst) rt_free_align(dst);
        if (src) rt_free_align(src);
        return -1;
    }
    memset(src, 0x5a, size);
    memset(dst, 0, size);

    rt_kprintf("memory bandwidth, %u KB\n", size / 1024);
    lmb_bw_run("bzero", dst, src, size, 0);
    lmb_bw_run("bcopy", dst, src, size, 1);
    lmb_bw_run("rd", dst, src, size, 2);
    lmb_bw_run("wr", dst, src, size, 3);
    lmb_bw_run("rdwr", dst, src, size, 4);

    rt_free_align(dst);
    rt_free_align(src);
    return 0;
}

static int lmb_bw_cmd(int argc, char **argv)
{
    return lmb_run_pinned(lmb_bw_mem, argc, argv);
}
MSH_CMD_EXPORT_ALIAS(lmb_bw_cmd, lmb_bw_mem, memory bandwidth (MB/s));
