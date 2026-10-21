#include <rtthread.h>
#include "lmb_core.h"

static struct rt_semaphore lmb_done;
static lmb_fn_t lmb_fn;
static int lmb_argc;
static char **lmb_argv;
static int lmb_ret;

static void lmb_thread(void *parameter)
{
    lmb_ret = lmb_fn(lmb_argc, lmb_argv);
    rt_sem_release(&lmb_done);
}

int lmb_run_pinned(lmb_fn_t fn, int argc, char **argv)
{
    rt_thread_t tid;

    lmb_fn = fn;
    lmb_argc = argc;
    lmb_argv = argv;

    rt_sem_init(&lmb_done, "lmbdone", 0, RT_IPC_FLAG_FIFO);
    tid = rt_thread_create("lmbench", lmb_thread, RT_NULL, 16384, 10, 10);
    if (tid == RT_NULL)
    {
        rt_sem_detach(&lmb_done);
        return -RT_ENOMEM;
    }
    rt_thread_control(tid, RT_THREAD_CTRL_BIND_CPU, (void *)0);
    rt_thread_startup(tid);
    rt_sem_take(&lmb_done, RT_WAITING_FOREVER);
    rt_sem_detach(&lmb_done);

    return lmb_ret;
}
