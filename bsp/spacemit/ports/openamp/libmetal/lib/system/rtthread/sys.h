/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __METAL_SYS__H__
#error "Include metal/sys.h instead of metal/rtthread/sys.h"
#endif

#ifndef __METAL_RTTHREAD_SYS__H__
#define __METAL_RTTHREAD_SYS__H__

#include <rtthread.h>
#include <limits.h>
#include <metal/cpu.h>
#include <metal/errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef METAL_MAX_DEVICE_REGIONS
#define METAL_MAX_DEVICE_REGIONS 1
#endif

struct metal_state {
    struct metal_common_state common;
};

#define metal_yield() rt_thread_yield()

#ifdef METAL_INTERNAL

void sys_irq_restore_enable(unsigned int flags);
unsigned int sys_irq_save_disable(void);
void sys_irq_enable(unsigned int vector);
void sys_irq_disable(unsigned int vector);

#endif /* METAL_INTERNAL */

#ifdef __cplusplus
}
#endif

#endif /* __METAL_RTTHREAD_SYS__H__ */
