/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __METAL_MUTEX__H__
#error "Include metal/mutex.h instead of metal/rtthread/mutex.h"
#endif

#ifndef __METAL_RTTHREAD_MUTEX__H__
#define __METAL_RTTHREAD_MUTEX__H__

#include <rtthread.h>
#include <metal/assert.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    struct rt_mutex m;
} metal_mutex_t;

#define METAL_MUTEX_DEFINE(m) metal_mutex_t m = { .m = { 0 } }

static inline void __metal_mutex_init(metal_mutex_t *mutex)
{
    static unsigned int _cnt = 0;
    char name[RT_NAME_MAX];
    metal_assert(mutex);
    rt_snprintf(name, sizeof(name), "mtl%u", _cnt++);
    rt_mutex_init(&mutex->m, name, RT_IPC_FLAG_PRIO);
}

static inline void __metal_mutex_deinit(metal_mutex_t *mutex)
{
    metal_assert(mutex);
    rt_mutex_detach(&mutex->m);
}

static inline int __metal_mutex_try_acquire(metal_mutex_t *mutex)
{
    metal_assert(mutex);
    return (rt_mutex_take(&mutex->m, 0) == RT_EOK) ? 1 : 0;
}

static inline void __metal_mutex_acquire(metal_mutex_t *mutex)
{
    metal_assert(mutex);
    rt_mutex_take(&mutex->m, RT_WAITING_FOREVER);
}

static inline void __metal_mutex_release(metal_mutex_t *mutex)
{
    metal_assert(mutex);
    rt_mutex_release(&mutex->m);
}

static inline int __metal_mutex_is_acquired(metal_mutex_t *mutex)
{
    metal_assert(mutex);
    return (mutex->m.owner == rt_thread_self()) ? 1 : 0;
}

#ifdef __cplusplus
}
#endif

#endif /* __METAL_RTTHREAD_MUTEX__H__ */
