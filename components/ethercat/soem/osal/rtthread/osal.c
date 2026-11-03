/*
 * SOEM Operating System Abstraction Layer (OSAL) for RT-Thread / RT-Smart.
 *
 * Provides time management, high-resolution sleep, thread management,
 * memory allocation, and synchronization interfaces for SOEM.
 *
 * Uses the RT-Thread Clock Source for monotonic timekeeping and
 * the Clock Event framework for high-resolution timer wakeups.
 *
 * Requires a registered RT-Thread Clock Source and Clock Event device.
 * Hardware-specific timer implementations are provided by the platform BSP.
 */

#include <osal.h>

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <drivers/clock_time.h>

#include <stdint.h>

#ifndef SOEM_THREAD_PRIORITY
#define SOEM_THREAD_PRIORITY     (RT_THREAD_PRIORITY_MAX / 2)
#endif

#ifndef SOEM_THREAD_PRIORITY_RT
#define SOEM_THREAD_PRIORITY_RT  ((RT_THREAD_PRIORITY_MAX > 8) ? 8 : 1)
#endif

#ifndef SOEM_THREAD_TIMESLICE
#define SOEM_THREAD_TIMESLICE    5
#endif

#define OSAL_NSEC_PER_SEC        1000000000ULL

/* Maximum duration of one HRTimer wait: 100 ms. */
#define OSAL_HRTIMER_MAX_NS      100000000ULL

/* Cached after the RT-Thread Clock Time devices are registered. */
static struct rt_clock_time_device *osal_clock_source;
static rt_uint64_t osal_clock_freq;

static int osal_clock_backend_init(void)
{
    struct rt_clock_time_device *source;
    struct rt_clock_time_device *event;
    rt_uint64_t freq;

    source = rt_clock_time_get_default_source();
    event = rt_clock_time_get_default_event();

    if (source == RT_NULL || source->ops == RT_NULL ||
        source->ops->get_counter == RT_NULL ||
        source->ops->get_freq == RT_NULL)
    {
        rt_kprintf("SOEM OSAL: no valid Clock Source\n");
        return -RT_ERROR;
    }

    freq = rt_clock_time_get_freq();
    if (freq == 0U)
    {
        rt_kprintf("SOEM OSAL: invalid Clock Source frequency\n");
        return -RT_ERROR;
    }

    if (event == RT_NULL ||
        (event->caps & RT_CLOCK_TIME_CAP_EVENT) == 0U ||
        event->ops == RT_NULL ||
        event->ops->set_timeout == RT_NULL ||
        rt_clock_time_get_event_freq() == 0U)
    {
        rt_kprintf("SOEM OSAL: no valid hardware Clock Event\n");
        return -RT_ERROR;
    }

    osal_clock_source = source;
    osal_clock_freq = freq;
    return RT_EOK;
}
INIT_APP_EXPORT(osal_clock_backend_init);

/* -------------------------------------------------------------------------- */
/* OSAL monotonic time: RT-Thread Clock Source                                 */
/* -------------------------------------------------------------------------- */

/* Read the counter through the registered Clock Source driver. */
static rt_uint64_t osal_clock_get_counter(void)
{
    return osal_clock_source->ops->get_counter(osal_clock_source);
}

static int osal_clock_gettime(ec_timet *ts)
{
    rt_uint64_t cnt;
    rt_uint64_t freq;
    rt_uint64_t remainder;

    if (ts == RT_NULL)
        return -1;

    freq = osal_clock_freq;
    cnt = osal_clock_get_counter();
    remainder = cnt % freq;

    ts->tv_sec = (time_t)(cnt / freq);

    /* Overflow requires a Clock Source frequency above 18.4 GHz,
     * which is highly unlikely on typical embedded systems. */
    ts->tv_nsec = (long)((remainder * OSAL_NSEC_PER_SEC) / freq);

    return 0;
}

/*
 * Convert an absolute monotonic deadline to Clock Source ticks.
 * Round fractional ticks up so the converted deadline is not early.
 */
static rt_uint64_t osal_timespec_to_source_ticks(const ec_timet *ts)
{
    rt_uint64_t seconds;
    rt_uint64_t nanoseconds;
    rt_uint64_t fraction;
    rt_uint64_t freq;

    seconds = (rt_uint64_t)ts->tv_sec;
    nanoseconds = (rt_uint64_t)ts->tv_nsec;
    freq = osal_clock_freq;

    /* Convert nanoseconds to source ticks, rounding up to avoid early deadlines. */
    fraction = (nanoseconds * freq + OSAL_NSEC_PER_SEC - 1ULL) /
               OSAL_NSEC_PER_SEC;

    /* Check overflow before computing seconds * freq + fraction. */
    if (seconds > (UINT64_MAX - fraction) / freq)
    {
        return UINT64_MAX;
    }

    return seconds * freq + fraction;
}

/*
 * Pass relative Clock Source ticks to the RT-Thread HRTimer.
 * Clock Event programming is handled by RT-Thread and its platform driver.
 * Limit each sleep request to 100 ms.
 */
static unsigned long osal_sleep_chunk_ticks(rt_uint64_t remaining_ticks)
{
    rt_uint64_t max_ticks;

    max_ticks = (osal_clock_freq * OSAL_HRTIMER_MAX_NS +
                 OSAL_NSEC_PER_SEC - 1ULL) / OSAL_NSEC_PER_SEC;

    if (remaining_ticks > max_ticks)
    {
        remaining_ticks = max_ticks;
    }

    if (remaining_ticks == 0U)
    {
        remaining_ticks = 1U;
    }

    return (unsigned long)remaining_ticks;
}

/* -------------------------------------------------------------------------- */
/* Absolute sleep                                                             */
/* -------------------------------------------------------------------------- */

/*
 * Wait until an absolute monotonic deadline.
 *
 * Evaluate the deadline using the default RT-Thread Clock Source.
 * The RT-Thread HRTimer handles blocking and wakeup via the Clock Event.
 * Recheck after each wake to handle intermediate or early wakeups
 * without accumulating periodic phase drift.
 */
static int osal_sleep_until(const ec_timet *deadline)
{
    struct rt_clock_hrtimer timer;
    rt_uint64_t deadline_ticks;
    rt_uint64_t now_ticks;
    rt_uint64_t remaining_ticks;
    rt_err_t result;
    int ret = -1;

    if ((deadline == RT_NULL) ||
        (osal_clock_freq == 0U) ||
        (deadline->tv_sec < 0) ||
        (deadline->tv_nsec < 0) ||
        ((rt_uint64_t)deadline->tv_nsec >= OSAL_NSEC_PER_SEC))
    {
        return -1;
    }

    /*
     * Both the deadline and current count use the Clock Source time base:
     *
     *     remaining = deadline_source_ticks - current_source_ticks
     */
    deadline_ticks = osal_timespec_to_source_ticks(deadline);

    /* Initialize the HRTimer before computing the first relative wait. */
    rt_clock_hrtimer_delay_init(&timer);

    for (;;)
    {
        now_ticks = osal_clock_get_counter();

        if (now_ticks >= deadline_ticks)
        {
            ret = 0;
            break;
        }

        remaining_ticks = deadline_ticks - now_ticks;

        /*
         * HRTimer consumes a relative duration in Clock Source ticks.
         * RT-Thread converts it as needed for the configured Clock Event.
         */
        result = rt_clock_hrtimer_sleep(&timer,
                                        osal_sleep_chunk_ticks(remaining_ticks));

        if (result == RT_EOK)
        {
            /* Recheck the absolute deadline after every successful wake. */
            continue;
        }

        if ((result == -RT_EINTR) || (result == RT_EINTR))
        {
            rt_kprintf("SOEM OSAL: HRTimer sleep interrupted\n");
        }
        else
        {
            rt_kprintf("SOEM OSAL: HRTimer sleep failed: %d\n", (int)result);
        }

        ret = -1;
        break;
    }

    rt_clock_hrtimer_delay_detach(&timer);

    return ret;
}

/* -------------------------------------------------------------------------- */
/* SOEM time API                                                              */
/* -------------------------------------------------------------------------- */

void osal_get_monotonic_time(ec_timet *ts)
{
    if (ts == RT_NULL)
    {
        return;
    }

    if (osal_clock_gettime(ts) != 0)
    {
        ts->tv_sec = 0;
        ts->tv_nsec = 0;
    }
}

ec_timet osal_current_time(void)
{
    ec_timet ts;

    osal_get_monotonic_time(&ts);

    return ts;
}

void osal_time_diff(ec_timet *start, ec_timet *end, ec_timet *diff)
{
    osal_timespecsub(end, start, diff);
}

void osal_timer_start(osal_timert *self, uint32 timeout_usec)
{
    ec_timet start_time;
    ec_timet timeout;

    if (self == RT_NULL)
    {
        return;
    }

    if (osal_clock_gettime(&start_time) != 0)
    {
        self->stop_time.tv_sec = 0;
        self->stop_time.tv_nsec = 0;
        return;
    }

    osal_timespec_from_usec(timeout_usec, &timeout);
    osal_timespecadd(&start_time, &timeout, &self->stop_time);
}

boolean osal_timer_is_expired(osal_timert *self)
{
    ec_timet current_time;

    if (self == RT_NULL)
    {
        return TRUE;
    }

    if (osal_clock_gettime(&current_time) != 0)
    {
        /* Fail closed: a timeout loop must not become unbounded. */
        return TRUE;
    }

    return osal_timespeccmp(&current_time, &self->stop_time, >=) ?
           TRUE : FALSE;
}

int osal_usleep(uint32 usec)
{
    ec_timet now;
    ec_timet delay;
    ec_timet deadline;

    if (usec == 0U)
    {
        return 0;
    }

    if (osal_clock_gettime(&now) != 0)
    {
        return -1;
    }

    osal_timespec_from_usec(usec, &delay);
    osal_timespecadd(&now, &delay, &deadline);

    return osal_sleep_until(&deadline);
}

int osal_monotonic_sleep(ec_timet *ts)
{
    return osal_sleep_until(ts);
}

/* -------------------------------------------------------------------------- */
/* Memory                                                                     */
/* -------------------------------------------------------------------------- */

void *osal_malloc(size_t size)
{
    return rt_malloc(size);
}

void osal_free(void *ptr)
{
    rt_free(ptr);
}

/* -------------------------------------------------------------------------- */
/* Threads                                                                    */
/* -------------------------------------------------------------------------- */

static int osal_thread_create_common(void *thandle,
                                     int stacksize,
                                     void *func,
                                     void *param,
                                     rt_uint8_t priority,
                                     const char *name)
{
    rt_thread_t thread;

    if (thandle == RT_NULL)
    {
        return 0;
    }

    *(rt_thread_t *)thandle = RT_NULL;

    if ((func == RT_NULL) || (stacksize <= 0))
    {
        return 0;
    }

    thread = rt_thread_create(name,
                              (void (*)(void *))func,
                              param,
                              (rt_uint32_t)stacksize,
                              priority,
                              SOEM_THREAD_TIMESLICE);
    if (thread == RT_NULL)
    {
        return 0;
    }

    *(rt_thread_t *)thandle = thread;

    if (rt_thread_startup(thread) != RT_EOK)
    {
        rt_thread_delete(thread);
        *(rt_thread_t *)thandle = RT_NULL;
        return 0;
    }

    return 1;
}

int osal_thread_create(void *thandle, int stacksize, void *func, void *param)
{
    return osal_thread_create_common(thandle,
                                     stacksize,
                                     func,
                                     param,
                                     (rt_uint8_t)SOEM_THREAD_PRIORITY,
                                     "soem");
}

int osal_thread_create_rt(void *thandle, int stacksize, void *func, void *param)
{
    return osal_thread_create_common(thandle,
                                     stacksize,
                                     func,
                                     param,
                                     (rt_uint8_t)SOEM_THREAD_PRIORITY_RT,
                                     "soem_rt");
}

/* -------------------------------------------------------------------------- */
/* Mutex                                                                      */
/* -------------------------------------------------------------------------- */

void *osal_mutex_create(void)
{
    return (void *)rt_mutex_create("soem_mtx", RT_IPC_FLAG_PRIO);
}

void osal_mutex_destroy(void *mutex)
{
    if (mutex != RT_NULL)
    {
        rt_mutex_delete((rt_mutex_t)mutex);
    }
}

void osal_mutex_lock(void *mutex)
{
    if (mutex != RT_NULL)
    {
        (void)rt_mutex_take((rt_mutex_t)mutex, RT_WAITING_FOREVER);
    }
}

void osal_mutex_unlock(void *mutex)
{
    if (mutex != RT_NULL)
    {
        (void)rt_mutex_release((rt_mutex_t)mutex);
    }
}
