/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __METAL_ALLOC__H__
#error "Include metal/alloc.h instead of metal/rtthread/alloc.h"
#endif

#ifndef __METAL_RTTHREAD_ALLOC__H__
#define __METAL_RTTHREAD_ALLOC__H__

#include <rtthread.h>

#define __metal_allocate_memory(s) rt_malloc(s)
#define __metal_free_memory(p)     rt_free(p)

#endif /* __METAL_RTTHREAD_ALLOC__H__ */
