/* SPDX-License-Identifier: Apache-2.0 */
#ifndef __RT_HRTIMER_INTERNAL_H__
#define __RT_HRTIMER_INTERNAL_H__

#include <stdarg.h>
#include <rtthread.h>

struct rt_hrtimer_event;

struct rt_hrtimer_conversion
{
    rt_uint32_t mult;
    rt_uint32_t shift;
    rt_uint64_t max;
};

struct rt_hrtimer_event
{
    rt_list_t node;
    unsigned int cpu;
    char name[16];
    rt_uint64_t rate;
    rt_uint32_t rating;
    struct rt_hrtimer_conversion counter;
    struct rt_hrtimer_conversion event;
    rt_uint64_t min_delta;
    rt_uint64_t max_delta;
    rt_uint64_t (*read_counter)(struct rt_hrtimer_event *event);
    rt_err_t (*set_next_event)(struct rt_hrtimer_event *event,
                               rt_uint64_t delta_ticks);
    void (*shutdown)(struct rt_hrtimer_event *event);
    void *priv;
    void (*event_handler)(struct rt_hrtimer_event *event);
};

rt_err_t rt_hrtimer_register_event(struct rt_hrtimer_event *event,
                                    const char *name_fmt, ...);
void rt_hrtimer_event_handler(struct rt_hrtimer_event *event);
void rt_hrtimer_event_handler_current(void);
rt_err_t rt_tick_hrtimer_init(void);

#endif /* __RT_HRTIMER_INTERNAL_H__ */
