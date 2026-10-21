/*
 * Pipe bandwidth, lmbench bw_pipe style: one writer and one reader thread
 * move a fixed byte count through a pipe.
 *
 * Pipe capacity is RT_USING_POSIX_PIPE_SIZE, so a large write() is split
 * inside the pipe layer; chunk size only sets the userspace copy granularity.
 */
#include <rtthread.h>
#include <stdlib.h>
#include <unistd.h>
#include "lmb_core.h"
#include "../common/bench_time.h"

#define LMB_BWP_SIZE_KB  16
#define LMB_BWP_TOTAL_KB 4096

static int bwp_fds[2];
static char *bwp_txbuf;
static char *bwp_rxbuf;
static rt_uint32_t bwp_chunk;
static rt_uint32_t bwp_total;
static struct rt_semaphore bwp_start;
static struct rt_semaphore bwp_done;
static int bwp_err;

static void bwp_writer(void *parameter)
{
    rt_uint32_t sent = 0;

    rt_sem_take(&bwp_start, RT_WAITING_FOREVER);
    while (sent < bwp_total)
    {
        rt_uint32_t n = bwp_total - sent < bwp_chunk ? bwp_total - sent : bwp_chunk;

        if (write(bwp_fds[1], bwp_txbuf, n) != (int)n)
        {
            bwp_err = 1;
            break;
        }
        sent += n;
    }
    rt_sem_release(&bwp_done);
}

static void bwp_reader(void *parameter)
{
    rt_uint32_t got = 0;

    while (got < bwp_total)
    {
        int n = read(bwp_fds[0], bwp_rxbuf, bwp_chunk);

        if (n <= 0)
        {
            bwp_err = 1;
            break;
        }
        got += n;
    }
    rt_sem_release(&bwp_done);
}

static int lmb_bw_pipe(int argc, char **argv)
{
    rt_thread_t r = RT_NULL, w = RT_NULL;
    rt_uint32_t size_kb = LMB_BWP_SIZE_KB, total_kb = LMB_BWP_TOTAL_KB;
    rt_uint64_t t0, t1;
    double ns;

    if (argc > 1)
        size_kb = (rt_uint32_t)atoi(argv[1]);
    if (argc > 2)
        total_kb = (rt_uint32_t)atoi(argv[2]);
    if (size_kb == 0 || total_kb < size_kb)
    {
        rt_kprintf("usage: lmb_bw_pipe [size_kb] [total_kb], total >= size > 0\n");
        return -1;
    }

    bwp_chunk = size_kb * 1024;
    bwp_total = total_kb * 1024;
    bwp_err = 0;
    bwp_txbuf = rt_malloc(bwp_chunk);
    bwp_rxbuf = rt_malloc(bwp_chunk);
    if (bwp_txbuf == RT_NULL || bwp_rxbuf == RT_NULL)
    {
        rt_kprintf("malloc failed\n");
        goto out;
    }
    if (pipe(bwp_fds) != 0)
    {
        rt_kprintf("pipe() failed\n");
        goto out;
    }

    rt_sem_init(&bwp_start, "bwpstart", 0, RT_IPC_FLAG_FIFO);
    rt_sem_init(&bwp_done, "bwpdone", 0, RT_IPC_FLAG_FIFO);

    r = rt_thread_create("bwpr", bwp_reader, RT_NULL, 4096, 10, 10);
    w = rt_thread_create("bwpw", bwp_writer, RT_NULL, 4096, 10, 10);
    if (r == RT_NULL || w == RT_NULL)
    {
        rt_kprintf("thread create failed\n");
        if (r != RT_NULL)
            rt_thread_delete(r);
        if (w != RT_NULL)
            rt_thread_delete(w);
        rt_sem_detach(&bwp_start);
        rt_sem_detach(&bwp_done);
        close(bwp_fds[0]);
        close(bwp_fds[1]);
        goto out;
    }
    rt_thread_control(r, RT_THREAD_CTRL_BIND_CPU, (void *)0);
    rt_thread_control(w, RT_THREAD_CTRL_BIND_CPU, (void *)0);
    rt_thread_startup(r);
    rt_thread_startup(w);

    t0 = perf_rdtime();
    rt_sem_release(&bwp_start);
    /* closing the write end after the first completion keeps the reader
     * from blocking forever if the writer failed */
    rt_sem_take(&bwp_done, RT_WAITING_FOREVER);
    close(bwp_fds[1]);
    rt_sem_take(&bwp_done, RT_WAITING_FOREVER);
    t1 = perf_rdtime();

    ns = (double)(t1 - t0) * 1e9 / (double)PERF_TIMER_FREQ;
    if (bwp_err)
        rt_kprintf("pipe bandwidth: transfer failed\n");
    else
        rt_kprintf("pipe bandwidth: %.1f MB/s (%u KiB chunk, %u KiB total)\n",
                   (double)bwp_total / ns * 1e9 / 1e6, size_kb, total_kb);

    close(bwp_fds[0]);
    rt_sem_detach(&bwp_start);
    rt_sem_detach(&bwp_done);

out:
    if (bwp_txbuf != RT_NULL)
        rt_free(bwp_txbuf);
    if (bwp_rxbuf != RT_NULL)
        rt_free(bwp_rxbuf);
    bwp_txbuf = RT_NULL;
    bwp_rxbuf = RT_NULL;
    return bwp_err ? -1 : 0;
}

static int lmb_bw_pipe_cmd(int argc, char **argv)
{
    return lmb_run_pinned(lmb_bw_pipe, argc, argv);
}
MSH_CMD_EXPORT_ALIAS(lmb_bw_pipe_cmd, lmb_bw_pipe, pipe bandwidth (MB/s));
