/* SPDX-License-Identifier: Apache-2.0 */
#include <rthw.h>
#include <rtthread.h>
#include <encoding.h>
#include <sbi.h>
#include <drivers/clock_time.h>
#include "../../../src/rt_hrtimer_internal.h"
#include "arch_timer.h"

static struct rt_hrtimer_event _arch_events[RT_CPUS_NR];
static rt_uint64_t _clock_timer_freq;

static rt_uint64_t arch_read_time(void)
{
    unsigned long value;
    __asm__ __volatile__("rdtime %0" : "=r"(value));
    return (rt_uint64_t)value;
}

static rt_uint64_t arch_read_counter(struct rt_hrtimer_event *event)
{
    RT_UNUSED(event);
    return arch_read_time();
}

static rt_err_t arch_set_next_event(struct rt_hrtimer_event *event,
                                    rt_uint64_t delta_ticks)
{
    sbi_set_timer(event->read_counter(event) + delta_ticks);
    set_csr(sie, SIE_STIE);
    return RT_EOK;
}

static void arch_shutdown_event(struct rt_hrtimer_event *event)
{
    RT_UNUSED(event);
    clear_csr(sie, SIE_STIE);
    sbi_set_timer(UINT64_MAX);
}

static void arch_event_handler(struct rt_hrtimer_event *event)
{
    rt_hrtimer_event_handler(event);
}

static int arch_timer_init_cpu(unsigned int cpu)
{
    struct rt_hrtimer_event *event = &_arch_events[cpu];

    event->cpu = cpu;
    event->rate = _clock_timer_freq;
    event->rating = 100;
    event->min_delta = 1;
    event->max_delta = 0;
    event->read_counter = arch_read_counter;
    event->set_next_event = arch_set_next_event;
    event->shutdown = arch_shutdown_event;
    event->event_handler = arch_event_handler;
    rt_list_init(&event->node);
    return rt_hrtimer_register_event(event, "riscv-timer%d", cpu);
}

rt_weak rt_uint64_t rt_hw_get_clock_timer_freq(void)
{
    return CLOCK_TIMER_FREQ;
}

int rt_hw_tick_init(void)
{
    unsigned int cpu = (unsigned int)rt_hw_cpu_id();
    rt_err_t err;

    _clock_timer_freq = rt_hw_get_clock_timer_freq();
    RT_ASSERT(_clock_timer_freq != 0);
    if (cpu == 0)
    {
        rt_clock_time_source_init();
        err = rt_hrtimer_core_init();
        if (err != RT_EOK)
            return err;
    }

    err = arch_timer_init_cpu(cpu);
    if (err != RT_EOK)
        return err;
    clear_csr(sie, SIE_STIE);
    if (cpu == 0)
    {
        err = rt_tick_hrtimer_init();
        if (err != RT_EOK)
            return err;
    }
    return 0;
}

int arch_timer_irq(void)
{
    unsigned int cpu = (unsigned int)rt_hw_cpu_id();
    if (cpu < RT_CPUS_NR && _arch_events[cpu].event_handler)
        _arch_events[cpu].event_handler(&_arch_events[cpu]);
    return 0;
}

void rt_hw_us_delay(rt_uint32_t us)
{
    rt_uint64_t start = arch_read_time();
    rt_uint64_t end;
    RT_ASSERT(_clock_timer_freq != 0);
    end = start + (rt_uint64_t)us * _clock_timer_freq / 1000000ULL;
    while (arch_read_time() < end)
        ;
}
