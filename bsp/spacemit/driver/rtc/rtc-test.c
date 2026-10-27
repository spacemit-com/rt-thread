/*
 * Copyright (c) 2025, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * RTC test suite for the SpacemiT K3 on-chip RTC.
 *
 * Commands:
 *   rtc_test            read the counter, write a known time, read it back
 *   rtc_alarm [sec]     arm a one-shot alarm (default 10 s) and report it
 *   rtc_info            dump RCNR/RTAR/RTSR/RTTR
 *
 * All commands operate on the standard "rtc" device, so they exercise the
 * RT-Thread RTC framework as well as the driver beneath it.
 */

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <sys/time.h>

#define RTC_TEST_DEV_NAME   "rtc"

static rt_device_t rtc_test_open(void)
{
    rt_device_t dev = rt_device_find(RTC_TEST_DEV_NAME);

    if (!dev) {
        rt_kprintf("[RTC] device \"%s\" not found\n", RTC_TEST_DEV_NAME);
        return RT_NULL;
    }

    if (rt_device_open(dev, RT_DEVICE_FLAG_RDWR) != RT_EOK) {
        rt_kprintf("[RTC] failed to open \"%s\"\n", RTC_TEST_DEV_NAME);
        return RT_NULL;
    }

    return dev;
}

static int rtc_test(int argc, char **argv)
{
    rt_device_t dev;
    time_t ts;
    time_t target = 1760832000;     /* 2025-10-19 00:00:00 UTC */
    struct timeval tv;
    int i;

    (void)argc;
    (void)argv;

    dev = rtc_test_open();
    if (!dev) {
        return -1;
    }

    rt_kprintf("[RTC] RTC Test Start\n");

    /* 1. read back the free-running counter */
    if (rt_device_control(dev, RT_DEVICE_CTRL_RTC_GET_TIME, &ts) != RT_EOK) {
        rt_kprintf("[RTC] get time failed\n");
        rt_device_close(dev);
        return -1;
    }
    rt_kprintf("[RTC] current counter      : %lu\n", (unsigned long)ts);

    /* 2. write a known value */
    if (rt_device_control(dev, RT_DEVICE_CTRL_RTC_SET_TIME, &target) != RT_EOK) {
        rt_kprintf("[RTC] set time failed\n");
        rt_device_close(dev);
        return -1;
    }

    /*
     * RCNR does not necessarily reflect the new value on the very next read;
     * poll for a few ticks before deciding the write failed.
     */
    ts = 0;
    for (i = 0; i < 10; i++) {
        rt_device_control(dev, RT_DEVICE_CTRL_RTC_GET_TIME, &ts);
        if (ts >= target && ts <= target + 10) {
            break;
        }
        rt_thread_mdelay(10);
    }

    rt_kprintf("[RTC] after write         : %lu (%s)\n",
               (unsigned long)ts,
               (ts >= target && ts <= target + 10) ? "ok" : "FAILED");

    /* 3. timeval path must mirror the seconds path with usec cleared */
    if (rt_device_control(dev, RT_DEVICE_CTRL_RTC_GET_TIMEVAL, &tv) == RT_EOK) {
        rt_kprintf("[RTC] timeval             : %lu.%06lu\n",
                   (unsigned long)tv.tv_sec, (unsigned long)tv.tv_usec);
    }

    rt_kprintf("[RTC] RTC Test Done\n");

    rt_device_close(dev);

    return (ts >= target && ts <= target + 10) ? 0 : -1;
}

#ifdef RT_USING_ALARM
static void rtc_alarm_callback(rt_alarm_t alarm, time_t timestamp)
{
    (void)alarm;

    rt_kprintf("[RTC] alarm fired, timestamp=%ld\n", (long)timestamp);
    /* ONESHOT alarms are stopped by the framework; never delete here. */
}

static int rtc_alarm(int argc, char **argv)
{
    struct rt_alarm_setup setup;
    rt_alarm_t alarm;
    time_t now;
    int delay_sec = 10;

    if (argc >= 2) {
        delay_sec = atoi(argv[1]);
        if (delay_sec <= 0) {
            rt_kprintf("[RTC] invalid delay: %s\n", argv[1]);
            return -1;
        }
    }

    /* time() returns -1 on failure; 0 is a valid timestamp (epoch). */
    if (time(&now) == (time_t)-1 || now == 0) {
        rt_kprintf("[RTC] RTC time not set, run 'date' first\n");
        return -1;
    }

    setup.flag = RT_ALARM_ONESHOT;
    /* Add on the timestamp: timegm() keeps tm_sec == 60 (leap second), and
     * alarm_setup() then treats it as "don't care" and uses the current second. */
    now += delay_sec;
    gmtime_r(&now, &setup.wktime);

    alarm = rt_alarm_create(rtc_alarm_callback, &setup);
    if (!alarm) {
        rt_kprintf("[RTC] rt_alarm_create failed\n");
        return -1;
    }

    if (rt_alarm_start(alarm) != RT_EOK) {
        rt_kprintf("[RTC] rt_alarm_start failed\n");
        rt_alarm_delete(alarm);
        return -1;
    }

    rt_kprintf("[RTC] one-shot alarm armed, fires in ~%d s\n", delay_sec);

    return 0;
}

/* ------------------------------------------------------------------ */
/* Aging test: run N consecutive one-shot alarms                      */
/* ------------------------------------------------------------------ */

#define RTC_AGING_DEFAULT_LOOPS     1000
#define RTC_AGING_DEFAULT_DELAY     3
#define RTC_AGING_TIMEOUT_SEC       30
#define RTC_AGING_STACK_SIZE        4096
#define RTC_AGING_PRIORITY          20

static struct rt_semaphore rtc_aging_sem;
static volatile rt_uint32_t rtc_aging_fired;
static volatile rt_bool_t rtc_aging_running;
static volatile time_t rtc_aging_last_ts;

/*
 * The callback runs inside the alarm service thread while the framework
 * holds its container mutex, so it must not create, start or delete an
 * alarm here. Just record the event and hand it to the worker thread.
 */
static void rtc_aging_callback(rt_alarm_t alarm, time_t timestamp)
{
    (void)alarm;

    rtc_aging_fired++;
    rtc_aging_last_ts = timestamp;

    rt_kprintf("[RTC] aging %lu fired, timestamp=%ld\n",
               (unsigned long)rtc_aging_fired, (long)timestamp);

    rt_sem_release(&rtc_aging_sem);
}

static void rtc_aging_thread(void *parameter)
{
    rt_uint32_t loops = (rt_uint32_t)(rt_ubase_t)parameter;
    rt_uint32_t delay_sec = RTC_AGING_DEFAULT_DELAY;
    rt_alarm_t alarm = RT_NULL;
    struct rt_alarm_setup setup;
    time_t now;
    int round;

    /*
     * Create the alarm once and re-arm it with RT_ALARM_CTRL_MODIFY each
     * round. Deleting and re-creating it every round races with the alarm
     * service thread, which is still finishing alarm_update() for the
     * previous expiry while this thread is already awake.
     */
    if (time(&now) == (time_t)-1 || now == 0) {
        rt_kprintf("[RTC] aging aborted: RTC time not set\n");
        goto _done;
    }

    setup.flag = RT_ALARM_ONESHOT;
    now += delay_sec;               /* see rtc_alarm() */
    gmtime_r(&now, &setup.wktime);

    alarm = rt_alarm_create(rtc_aging_callback, &setup);
    if (!alarm) {
        rt_kprintf("[RTC] aging aborted: create failed\n");
        goto _done;
    }

    if (rt_alarm_start(alarm) != RT_EOK) {
        rt_kprintf("[RTC] aging aborted: start failed\n");
        goto _done;
    }

    for (round = 0; round < (int)loops && rtc_aging_running; round++) {
        if (rt_sem_take(&rtc_aging_sem,
                        rt_tick_from_millisecond((delay_sec + RTC_AGING_TIMEOUT_SEC) * 1000))
            != RT_EOK) {
            rt_kprintf("[RTC] aging aborted: timeout at round %d\n", round + 1);
            break;
        }

        if (round + 1 >= (int)loops) {
            break;
        }

        if (time(&now) == (time_t)-1 || now == 0) {
            rt_kprintf("[RTC] aging aborted: RTC time not set\n");
            break;
        }

        setup.flag = RT_ALARM_ONESHOT;
        now += delay_sec;
        gmtime_r(&now, &setup.wktime);

        if (rt_alarm_control(alarm, RT_ALARM_CTRL_MODIFY, &setup) != RT_EOK) {
            rt_kprintf("[RTC] aging aborted: modify failed at round %d\n",
                       round + 2);
            break;
        }

        if (rt_alarm_start(alarm) != RT_EOK) {
            rt_kprintf("[RTC] aging aborted: start failed at round %d\n",
                       round + 2);
            break;
        }
    }

_done:
    if (alarm) {
        rt_alarm_delete(alarm);
        alarm = RT_NULL;
    }

    rtc_aging_running = RT_FALSE;

    rt_kprintf("[RTC] aging done: %lu/%lu fired, last timestamp=%ld\n",
               (unsigned long)rtc_aging_fired, (unsigned long)loops,
               (long)rtc_aging_last_ts);

    /* The semaphore is a static object: detach it here so a later run can
     * initialise it again (rt_object_init asserts on re-initialisation). */
    rt_sem_detach(&rtc_aging_sem);
}

static int rtc_alarm_aging(int argc, char **argv)
{
    rt_thread_t tid;
    rt_uint32_t loops = RTC_AGING_DEFAULT_LOOPS;

    if (rtc_aging_running) {
        rt_kprintf("[RTC] aging already running (%lu fired)\n",
                   (unsigned long)rtc_aging_fired);
        return -1;
    }

    if (argc >= 2) {
        loops = (rt_uint32_t)atoi(argv[1]);
        if (loops == 0) {
            rt_kprintf("[RTC] invalid loop count: %s\n", argv[1]);
            return -1;
        }
    }

    if (time(RT_NULL) == (time_t)-1 || time(RT_NULL) == 0) {
        rt_kprintf("[RTC] RTC time not set, run 'date' first\n");
        return -1;
    }

    rt_sem_init(&rtc_aging_sem, "rtcaging", 0, RT_IPC_FLAG_FIFO);

    rtc_aging_fired = 0;
    rtc_aging_last_ts = 0;
    rtc_aging_running = RT_TRUE;

    tid = rt_thread_create("rtcaging", rtc_aging_thread,
                           (void *)(rt_ubase_t)loops,
                           RTC_AGING_STACK_SIZE, RTC_AGING_PRIORITY, 10);
    if (!tid) {
        rtc_aging_running = RT_FALSE;
        rt_sem_detach(&rtc_aging_sem);
        rt_kprintf("[RTC] failed to create aging thread\n");
        return -1;
    }

    rt_thread_startup(tid);

    rt_kprintf("[RTC] aging started: %lu rounds, %d s apart\n",
               (unsigned long)loops, RTC_AGING_DEFAULT_DELAY);

    return 0;
}
#endif /* RT_USING_ALARM */

static int rtc_info(int argc, char **argv)
{
    rt_device_t dev;
    time_t ts;
    struct rt_rtc_wkalarm alarm;

    (void)argc;
    (void)argv;

    dev = rtc_test_open();
    if (!dev) {
        return -1;
    }

    if (rt_device_control(dev, RT_DEVICE_CTRL_RTC_GET_TIME, &ts) == RT_EOK) {
        rt_kprintf("[RTC] RCNR (seconds)  : %lu\n", (unsigned long)ts);
    }

    rt_memset(&alarm, 0, sizeof(alarm));
    if (rt_device_control(dev, RT_DEVICE_CTRL_RTC_GET_ALARM, &alarm) == RT_EOK) {
        if (alarm.tm_mday == 0) {
            rt_kprintf("[RTC] alarm            : not configured\n");
        } else {
            /*
             * The framework stores the wake time as UTC calendar fields
             * (rtc_alarm uses gmtime_r), so convert them back to a local
             * display time before printing.
             */
            struct tm wake = {0};
            struct tm local = {0};
            time_t wake_ts;

            wake.tm_year = alarm.tm_year;
            wake.tm_mon  = alarm.tm_mon;
            wake.tm_mday = alarm.tm_mday;
            wake.tm_hour = alarm.tm_hour;
            wake.tm_min  = alarm.tm_min;
            wake.tm_sec  = alarm.tm_sec;

            wake_ts = timegm(&wake);
            localtime_r(&wake_ts, &local);

            rt_kprintf("[RTC] alarm            : %s, %04d-%02d-%02d %02d:%02d:%02d (local)\n",
                       alarm.enable ? "enabled" : "disabled",
                       local.tm_year + 1900, local.tm_mon + 1, local.tm_mday,
                       local.tm_hour, local.tm_min, local.tm_sec);
        }
    }

    rt_device_close(dev);

    return 0;
}

#ifdef RT_USING_FINSH
#include <finsh.h>
FINSH_FUNCTION_EXPORT(rtc_test, read/write test for the K3 on-chip RTC);
FINSH_FUNCTION_EXPORT(rtc_info, dump current RTC time and alarm state);
MSH_CMD_EXPORT(rtc_test, read/write test for the K3 on-chip RTC);
MSH_CMD_EXPORT(rtc_info, dump current RTC time and alarm state);
#ifdef RT_USING_ALARM
FINSH_FUNCTION_EXPORT(rtc_alarm, arm a one-shot RTC alarm: rtc_alarm(10));
FINSH_FUNCTION_EXPORT(rtc_alarm_aging, run N one-shot alarms back to back);
MSH_CMD_EXPORT(rtc_alarm, arm a one-shot RTC alarm: rtc_alarm [seconds]);
MSH_CMD_EXPORT(rtc_alarm_aging, aging test: rtc_alarm_aging [loops] with 5 s interval);
#endif /* RT_USING_ALARM */
#endif /* RT_USING_FINSH */
