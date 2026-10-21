/*
 * Benchmark time base for K3: rdtime runs at 24 MHz.
 */
#ifndef __BENCH_TIME_H__
#define __BENCH_TIME_H__

#include <rtthread.h>

#ifndef PERF_TIMER_FREQ
#define PERF_TIMER_FREQ 24000000ULL
#endif

static inline rt_uint64_t perf_rdtime(void)
{
    rt_uint64_t t;

    __asm__ __volatile__("rdtime %0" : "=r"(t));

    return t;
}

static inline double perf_now_seconds(void)
{
    return (double)perf_rdtime() / (double)PERF_TIMER_FREQ;
}

#endif /* __BENCH_TIME_H__ */
