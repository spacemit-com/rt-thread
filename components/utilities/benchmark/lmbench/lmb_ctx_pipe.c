/*
 * Thread context switch latency through a ring of pipes, closer to the
 * lmbench lat_ctx handoff mechanism. N threads, each blocked in read() on its
 * own pipe and writing the token to the next pipe.
 *
 * Needs RT_USING_POSIX_PIPE. fd budget: 2 * (N + 1) pipes plus stdio must fit
 * DFS_FD_MAX (16), so N <= 5.
 */
#include <rtthread.h>
#include <stdlib.h>
#include <unistd.h>
#include "lmb_core.h"
#include "../common/bench_time.h"

#define LMB_CTXP_MAX     5
#define LMB_CTXP_WARMUP  100

static int ctxp_fds[LMB_CTXP_MAX + 1][2];
static rt_thread_t ctxp_tid[LMB_CTXP_MAX];
static struct rt_semaphore ctxp_done;
static volatile int ctxp_stop;
static rt_uint32_t ctxp_n;

static void ctxp_thread(void *parameter)
{
    rt_uint32_t id = (rt_uint32_t)(rt_size_t)parameter;
    char c = 0;

    for (;;)
    {
        if (read(ctxp_fds[id][0], &c, 1) != 1)
            break;
        write(ctxp_fds[id + 1][1], &c, 1);
        if (ctxp_stop)
            break;
    }
    rt_sem_release(&ctxp_done);
}

static void ctxp_close(int n)
{
    int i;

    for (i = 0; i <= n; i++)
    {
        close(ctxp_fds[i][0]);
        close(ctxp_fds[i][1]);
    }
}

static int lmb_ctx_pipe(int argc, char **argv)
{
    rt_uint32_t n = 2, iters = 10000, i, k;
    char c = 'x';
    rt_uint64_t t0, t1;
    double ns;

    if (argc > 1)
        n = (rt_uint32_t)atoi(argv[1]);
    if (argc > 2)
        iters = (rt_uint32_t)atoi(argv[2]);
    if (n < 2 || n > LMB_CTXP_MAX)
    {
        rt_kprintf("n must be 2..%d (DFS_FD_MAX limit)\n", LMB_CTXP_MAX);
        return -1;
    }

    for (i = 0; i <= n; i++)
    {
        if (pipe(ctxp_fds[i]) != 0)
        {
            rt_kprintf("pipe() failed at %u\n", i);
            ctxp_close(i - 1);
            return -1;
        }
    }

    ctxp_n = n;
    ctxp_stop = 0;
    rt_sem_init(&ctxp_done, "ctxpdone", 0, RT_IPC_FLAG_FIFO);

    for (i = 0; i < n; i++)
    {
        ctxp_tid[i] = rt_thread_create("ctxp", ctxp_thread,
                                       (void *)(rt_size_t)i, 4096, 10, 10);
        if (ctxp_tid[i] == RT_NULL)
        {
            rt_kprintf("thread create failed at %u\n", i);
            rt_sem_detach(&ctxp_done);
            ctxp_close(n);
            return -ENOMEM;
        }
        rt_thread_control(ctxp_tid[i], RT_THREAD_CTRL_BIND_CPU, (void *)0);
        rt_thread_startup(ctxp_tid[i]);
    }

    for (k = 0; k < LMB_CTXP_WARMUP; k++)
    {
        write(ctxp_fds[0][1], &c, 1);
        if (read(ctxp_fds[n][0], &c, 1) != 1)
            break;
    }

    t0 = perf_rdtime();
    for (k = 0; k < iters; k++)
    {
        write(ctxp_fds[0][1], &c, 1);
        if (read(ctxp_fds[n][0], &c, 1) != 1)
            break;
    }
    t1 = perf_rdtime();

    ns = (double)(t1 - t0) * 1e9 / (double)PERF_TIMER_FREQ;
    rt_kprintf("pipe ctx: threads %u, %u rounds: %.2f us/round, %.2f ns/switch\n",
               n, iters, ns / iters / 1000.0, ns / ((double)iters * (n + 1)));

    /* drain: every thread forwards one token, then exits */
    ctxp_stop = 1;
    write(ctxp_fds[0][1], &c, 1);
    read(ctxp_fds[n][0], &c, 1);
    for (i = 0; i < n; i++)
        rt_sem_take(&ctxp_done, rt_tick_from_millisecond(100));

    rt_sem_detach(&ctxp_done);
    ctxp_close(n);

    return 0;
}

static int lmb_ctx_pipe_cmd(int argc, char **argv)
{
    return lmb_run_pinned(lmb_ctx_pipe, argc, argv);
}
MSH_CMD_EXPORT_ALIAS(lmb_ctx_pipe_cmd, lmb_ctx_pipe, thread switch via pipe ring);
