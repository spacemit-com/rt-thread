/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Simple OFW IRQ parser for K3 (without full PIC framework)
 */

#include <rtthread.h>
#include <drivers/ofw.h>
#include <drivers/ofw_fdt.h>

/**
 * rt_ofw_get_irq - Parse interrupt from device tree node
 * @np: device tree node
 * @index: interrupt index (0 for first interrupt)
 *
 * Returns: hardware IRQ number, or negative error code
 *
 * This is a simplified version that directly parses the "interrupts"
 * property without going through the full PIC framework.
 */
int rt_ofw_get_irq(struct rt_ofw_node *np, int index)
{
    rt_uint32_t *interrupts;
    rt_size_t len;
    int irq = -RT_ENOSYS;

    if (!np)
        return -RT_EINVAL;

    /* Get the interrupts property */
    interrupts = (rt_uint32_t *)rt_ofw_prop_read_raw(np, "interrupts", &len);
    if (!interrupts)
        return -RT_ERROR;

    /* Each interrupt entry is 2 cells: <hwirq flags> */
    if (len < (rt_size_t)((index + 1) * 2 * sizeof(rt_uint32_t)))
        return -RT_EINVAL;

    /* Extract hwirq (first cell of the entry) */
    irq = (int)fdt32_to_cpu(interrupts[index * 2]);

    return irq;
}
