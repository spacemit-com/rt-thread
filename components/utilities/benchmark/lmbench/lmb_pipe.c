/*
 * Pipe round-trip latency, lmbench lat_pipe style.
 */
#include <rtthread.h>
#include <stdlib.h>
#include <unistd.h>
#include "lmb_core.h"
#include "../common/bench_time.h"

#define LMB_PIPE_N 1000

static int lmb_pipe(int argc, char **argv)
{
    int fds[2];
    char c = 'x';
    int i, n = LMB_PIPE_N;
    rt_uint64_t t0, t1;

    if (argc > 1)
        n = atoi(argv[1]);
    if (pipe(fds) != 0)
    {
        rt_kprintf("pipe() failed\n");
        return -1;
    }

    t0 = perf_rdtime();
    for (i = 0; i < n; i++)
    {
        if (write(fds[1], &c, 1) != 1 || read(fds[0], &c, 1) != 1)
        {
            rt_kprintf("pipe rw failed at %d\n", i);
            break;
        }
    }
    t1 = perf_rdtime();
    rt_kprintf("pipe round trip: %.2f us (n=%d)\n",
               (double)(t1 - t0) * 1e6 / (double)PERF_TIMER_FREQ / n, n);

    close(fds[0]);
    close(fds[1]);
    return 0;
}

static int lmb_pipe_cmd(int argc, char **argv)
{
    return lmb_run_pinned(lmb_pipe, argc, argv);
}
MSH_CMD_EXPORT_ALIAS(lmb_pipe_cmd, lmb_pipe, pipe round-trip latency);
