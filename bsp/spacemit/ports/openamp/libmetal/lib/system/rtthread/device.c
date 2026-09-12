/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <metal/sys.h>
#include <metal/device.h>

int metal_generic_dev_sys_open(struct metal_device *dev)
{
    unsigned int i;
    struct metal_io_region *region;

    for (i = 0; i < dev->num_regions; i++) {
        region = &dev->regions[i];
        if (region->physmap != NULL)
            metal_sys_io_mem_map(region);
    }
    return 0;
}
