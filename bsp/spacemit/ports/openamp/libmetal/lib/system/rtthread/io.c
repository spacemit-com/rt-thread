/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <metal/sys.h>
#include <metal/io.h>
#include <metal/shmem.h>

int metal_sys_io_mem_map(struct metal_io_region *region)
{
    /* On RT-Thread the shared memory region is a direct physical mapping —
     * no MMU remapping needed for the remote processor vring area. */
    if (!region->virt)
        region->virt = (void *)(uintptr_t)(*region->physmap);
    return 0;
}

int metal_shmem_open(const char *name, size_t size,
                     struct metal_io_region **io)
{
    return metal_shmem_open_generic(name, size, io);
}
