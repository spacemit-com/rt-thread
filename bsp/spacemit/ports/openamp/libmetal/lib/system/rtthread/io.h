/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __METAL_IO__H__
#error "Include metal/io.h instead of metal/rtthread/io.h"
#endif

#ifndef __METAL_RTTHREAD_IO__H__
#define __METAL_RTTHREAD_IO__H__

#include <metal/sys.h>

#ifdef METAL_INTERNAL
int metal_sys_io_mem_map(struct metal_io_region *region);
#endif

#endif /* __METAL_RTTHREAD_IO__H__ */
