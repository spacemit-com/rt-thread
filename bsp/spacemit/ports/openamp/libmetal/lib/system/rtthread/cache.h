/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __METAL_CACHE__H__
#error "Include metal/cache.h instead of metal/rtthread/cache.h"
#endif

#ifndef __METAL_RTTHREAD_CACHE__H__
#define __METAL_RTTHREAD_CACHE__H__

#include <rthw.h>

#define __metal_cache_flush(addr, len) \
    rt_hw_cpu_dcache_clean_local((addr), (int)(len))

#define __metal_cache_invalidate(addr, len) \
    rt_hw_cpu_dcache_invalidate_local((addr), (int)(len))

#endif /* __METAL_RTTHREAD_CACHE__H__ */
