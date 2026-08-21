/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 early boot setup.
 */

#include <rthw.h>
#include <rtthread.h>

#ifdef RT_USING_OFW
#include <drivers/ofw_fdt.h>

/* Embedded DTB blob — defined in driver/dtb.S via .incbin */
extern const char k3_dtb_start[];
#endif

extern int entry(void);

void primary_cpu_entry(void)
{
    rt_hw_interrupt_disable();

#ifdef RT_USING_OFW
    rt_fdt_prefetch((void *)k3_dtb_start);
#endif

    entry();
}
