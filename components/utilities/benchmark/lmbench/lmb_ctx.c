/*
 * Thread context switch latency, lat_ctx adapted to RT-Thread threads.
 * N threads pass a token in a ring through semaphores; all threads are bound
 * to CPU0. Measures thread switch only (no address space switch).
 */
#include <rtthread.h>
#include <stdlib.h>
#include "lmb_core.h"
#include "../common/bench_time.h"

#define LMB_CTX_MAX      32
#define LMB_CTX_WARMUP   100

static struct rt_semaphore *ctx_sem;
static struct rt_semaphore ctx_done;
static rt_thread_t ctx_tid[LMB_CTX_MAX];
static rt_uint32_t ctx_n;

static void ctx_thread(void *parameter)
{
    rt_uint32_t id = (rt_uint32_t)(rt_size_t)parameter;

    for (;;)
    {
        rt_sem_take(&ctx_sem[id], RT_WAITING_FOREVER);
        if (id == ctx_n - 1)
            rt_sem_release(&ctx_done);
        else
            rt_sem_release(&ctx_sem[id + 1]);
    }
}

static int lmb_ctx(int argc, char **argv)
{
    rt_uint32_t n = 2, iters = 10000, i, k;
    rt_uint64_t t0, t1;
    double ns;

    if (argc > 1)
        n = (rt_uint32_t)atoi(argv[1]);
    if (argc > 2)
        iters = (rt_uint32_t)atoi(argv[2]);
    if (n < 2 || n > LMB_CTX_MAX)
    {
        rt_kprintf("n must be 2..%d\n", LMB_CTX_MAX);
        return -1;
    }

    ctx_n = n;
    ctx_sem = rt_malloc(n * sizeof(*ctx_sem));
    if (ctx_sem == RT_NULL)
        return -RT_ENOMEM;

    for (i = 0; i < n; i++)
        rt_sem_init(&ctx_sem[i], "ctx", 0, RT_IPC_FLAG_FIFO);
    rt_sem_init(&ctx_done, "ctxdone", 0, RT_IPC_FLAG_FIFO);

    for (i = 0; i < n; i++)
    {
        ctx_tid[i] = rt_thread_create("ctx", ctx_thread, (void *)(rt_size_t)i,
                                      4096, 10, 10);
        if (ctx_tid[i] == RT_NULL)
        {
            rt_kprintf("thread create failed at %u\n", i);
            goto out;
        }
        rt_thread_control(ctx_tid[i], RT_THREAD_CTRL_BIND_CPU, (void *)0);
        rt_thread_startup(ctx_tid[i]);
    }

    for (k = 0; k < LMB_CTX_WARMUP; k++)
    {
        rt_sem_release(&ctx_sem[0]);
        rt_sem_take(&ctx_done, RT_WAITING_FOREVER);
    }

    t0 = perf_rdtime();
    for (k = 0; k < iters; k++)
    {
        rt_sem_release(&ctx_sem[0]);
        rt_sem_take(&ctx_done, RT_WAITING_FOREVER);
    }
    t1 = perf_rdtime();

    ns = (double)(t1 - t0) * 1e9 / (double)PERF_TIMER_FREQ;
    rt_kprintf("threads %u, %u rounds: %.2f us/round, %.2f ns/switch\n",
               n, iters, ns / iters / 1000.0, ns / ((double)iters * (n + 1)));

out:
    for (i = 0; i < n; i++)
    {
        if (ctx_tid[i] != RT_NULL)
            rt_thread_delete(ctx_tid[i]);
        rt_sem_detach(&ctx_sem[i]);
    }
    rt_sem_detach(&ctx_done);
    rt_free(ctx_sem);

    return 0;
}

static int lmb_ctx_cmd(int argc, char **argv)
{
    return lmb_run_pinned(lmb_ctx, argc, argv);
}
MSH_CMD_EXPORT_ALIAS(lmb_ctx_cmd, lmb_ctx, thread context switch latency);
