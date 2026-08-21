/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rthw.h>
#include <rtthread.h>
#include "board.h"

void init_bss(void)
{
    unsigned int *dst;
    unsigned int *end;

#ifdef ARCH_MM_MMU
    /* __bss_start/__bss_end are virtual linked addresses (link_smart.lds).
     * Use lla to get the physical address of _start (PC-relative),
     * and the C reference to get the virtual address (via GOT).
     * pv_offset = virtual - physical, then adjust BSS pointers. */
    extern char _start[];
    rt_ubase_t phys_start;
    asm volatile("lla %0, _start\n" : "=r"(phys_start));
    rt_ubase_t pv_offset = (rt_ubase_t)_start - phys_start;
    dst = (unsigned int *)((rt_ubase_t)&__bss_start - pv_offset);
    end = (unsigned int *)((rt_ubase_t)&__bss_end - pv_offset);
#else
    dst = (unsigned int *)&__bss_start;
    end = (unsigned int *)&__bss_end;
#endif

    while (dst < end)
    {
        *dst++ = 0;
    }
}
