/* SPDX-License-Identifier: Apache-2.0 */
#include <rthw.h>
#include <rtthread.h>
#include <encoding.h>
#include <drivers/clock_time.h>
#include "../../../src/rt_hrtimer_internal.h"
#include "arch_timer.h"

#define CLOCK_TIME_NSEC_PER_SEC (1000000000ULL)

static struct rt_hrtimer_event _arch_events[RT_CPUS_NR];
static struct rt_hrtimer _arch_tick_hrtimers[RT_CPUS_NR];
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

/* Sstc lets S-mode program the timer directly, without the ecall into M-mode
 * that sbi_set_timer() costs. The CSR is written by number because not every
 * assembler in use knows the "stimecmp" name. Requires menvcfg.STCE to be set
 * by the M-mode firmware. */
rt_inline void arch_write_stimecmp(rt_uint64_t when)
{
    __asm__ __volatile__("csrw %0, %1" : : "i"(CSR_STIMECMP), "r"(when) : "memory");
}

static rt_err_t arch_set_next_event(struct rt_hrtimer_event *event,
                                    rt_uint64_t delta_ticks)
{
    rt_uint64_t when = event->read_counter(event) + delta_ticks;

    arch_write_stimecmp(when);
    set_csr(sie, SIE_STIE);
    return RT_EOK;
}

static void arch_shutdown_event(struct rt_hrtimer_event *event)
{
    RT_UNUSED(event);
    clear_csr(sie, SIE_STIE);
    arch_write_stimecmp(UINT64_MAX);
}

static void arch_event_handler(struct rt_hrtimer_event *event)
{
    rt_hrtimer_event_handler(event);
}

static int arch_timer_init_cpu(unsigned int cpu)
{
    struct rt_hrtimer_event *event = &_arch_events[cpu];

    /* stimecmp has no defined reset value; park it with the interrupt masked
     * so the first arm starts from a known state. */
    clear_csr(sie, SIE_STIE);
    arch_write_stimecmp(UINT64_MAX);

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

static void arch_tick_callback(void *parameter)
{
    RT_UNUSED(parameter);
    rt_tick_increase();
}

static rt_err_t arch_tick_hrtimer_init_cpu(unsigned int cpu)
{
    struct rt_hrtimer *tick_timer = &_arch_tick_hrtimers[cpu];
    rt_uint64_t period_ns = CLOCK_TIME_NSEC_PER_SEC / RT_TICK_PER_SECOND;
    rt_err_t err;

    if (period_ns == 0)
        period_ns = 1;

    /* Use periodic mode - hrtimer core handles re-enqueue automatically */
    rt_hrtimer_init(tick_timer, "arch_tick", RT_HRTIMER_FLAG_PINNED |
                    RT_HRTIMER_FLAG_PERIODIC, arch_tick_callback, RT_NULL);
    rt_hrtimer_set_target_cpu(tick_timer, cpu);

    err = rt_hrtimer_start(tick_timer, period_ns);
    return err;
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

    err = arch_tick_hrtimer_init_cpu(cpu);
    if (err != RT_EOK)
        return err;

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
