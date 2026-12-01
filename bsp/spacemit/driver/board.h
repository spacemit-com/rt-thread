/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __BOARD_H__
#define __BOARD_H__

#include <rtconfig.h>

extern unsigned int __bss_start;
extern unsigned int __bss_end;

/*
 * K3 memory layout:
 *   Physical base  : 0x100000000
 *   OpenSBI        : 0x100000000  (size 2 MB)
 *   Kernel (phys)  : 0x100200000  (2 MB offset)
 *   Kernel (virt)  : 0xFFFFFFC000200000  (Sv39 high kernel space)
 */

#ifndef KERNEL_VADDR_START
/* The K3 kernel is always linked at the Sv39 high-half address
 * (link_smart.lds), with or without RT-Smart. */
#define KERNEL_VADDR_START  0xFFFFFFC000000000UL
#endif

#define RT_HW_HEAP_BEGIN  ((void *)&__bss_end)
#define RT_HW_HEAP_END    ((void *)((rt_ubase_t)KERNEL_VADDR_START + 56UL * 1024 * 1024))
#define RT_HW_PAGE_START  RT_HW_HEAP_END
#define RT_HW_PAGE_END    ((void *)((rt_ubase_t)RT_HW_PAGE_START + 8UL * 1024 * 1024))

void rt_hw_board_init(void);

#endif /* __BOARD_H__ */
