/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __METAL_ASSERT__H__
#error "Include metal/assert.h instead of metal/rtthread/assert.h"
#endif

#ifndef __METAL_RTTHREAD_ASSERT__H__
#define __METAL_RTTHREAD_ASSERT__H__

#include <rtthread.h>

#define metal_sys_assert(cond) RT_ASSERT(cond)

#endif /* __METAL_RTTHREAD_ASSERT__H__ */
