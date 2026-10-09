/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>

#ifdef RT_USING_SMP
#include <smp_call.h>
#include "interrupt.h"
#endif

#include "board.h"
#include "drv_uart.h"
#include "tick.h"

#ifdef BSP_USING_OPENAMP
extern void *k3_openamp_get_rsc_table_va(void);
extern rt_err_t k3_openamp_early_init_from_dts(const char *node_path);
#define VIRTIO_CONFIG_STATUS_DRIVER_OK   0x04
#endif

/**
 * @brief Wait for Linux to set virtio driver status to DRIVER_OK
 *
 * This allows RT-Thread to defer APLIC initialization until Linux is ready,
 * avoiding interrupt-related race conditions during OpenAMP initialization.
 *
 * k3_resource_table layout (packed):
 *   [0..15]  struct resource_table hdr  (ver + num + reserved[2])
 *   [16..19] uint32_t offset[1]
 *   [20..]   struct fw_rsc_vdev vdev:
 *     +0  type        (uint32_t)
 *     +4  id          (uint32_t)
 *     +8  notifyid    (uint32_t)
 *     +12 dfeatures   (uint32_t)
 *     +16 gfeatures   (uint32_t)
 *     +20 config_len  (uint32_t)
 *     +24 status      (uint8_t)  → absolute offset 44 from rsc_table base
 */
static void wait_for_linux_driver_ready(void)
{
#ifdef BSP_USING_OPENAMP
#define K3_RSC_VDEV_STATUS_OFF  44u
    void *rsc_va = k3_openamp_get_rsc_table_va();

    if (rsc_va)
    {
        volatile rt_uint8_t *status =
            (volatile rt_uint8_t *)((rt_ubase_t)rsc_va + K3_RSC_VDEV_STATUS_OFF);

        rt_kprintf("Waiting for Linux virtio driver ready...\n");

        while (!(*status & VIRTIO_CONFIG_STATUS_DRIVER_OK))
        {
            /* Busy wait - Linux should set this shortly after boot */
        }

        rt_kprintf("Linux virtio driver ready (status=0x%02x)\n", *status);
    }
    else
    {
        rt_kprintf("WARNING: resource table not initialized, skipping Linux wait\n");
    }
#undef K3_RSC_VDEV_STATUS_OFF
#endif
}

#ifdef RT_USING_SMART
#include "riscv_mmu.h"
#include "mmu.h"
#include "page.h"
#include "lwp_arch.h"

#ifdef RT_USING_OFW
#include <drivers/ofw_fdt.h>
#include <drivers/ofw.h>
#endif

#ifdef RT_USING_SMP
extern void rt_scheduler_ipi_handler(int vector, void *param);
extern void rt_smp_call_ipi_handler(int vector, void *param);
#endif

rt_region_t init_page_region = {0};

/* Runtime page table defined in mmu.c */
extern size_t MMUTable[];

struct mem_desc platform_mem_desc[] = {
    {KERNEL_VADDR_START, (rt_size_t)RT_HW_PAGE_END - 1,
     (rt_size_t)ARCH_MAP_FAILED, NORMAL_MEM},
};
#define NUM_MEM_DESC (sizeof(platform_mem_desc) / sizeof(platform_mem_desc[0]))
#endif /* RT_USING_SMART */

#define IOREMAP_SIZE (1ul << 30)

#ifndef ARCH_REMAP_KERNEL
#define IOREMAP_VEND USER_VADDR_START
#else
#define IOREMAP_VEND 0ul
#endif

void rt_hw_board_init(void)
{
#ifdef RT_USING_SMART
    /* init data structure */
    rt_hw_mmu_map_init(&rt_kernel_space,
                       (void *)(IOREMAP_VEND - IOREMAP_SIZE),
                       IOREMAP_SIZE,
                       (rt_size_t *)MMUTable,
                       rt_kmem_pvoff());

    /* Initialize page region with virtual addresses */
    init_page_region.start = (rt_size_t)RT_HW_PAGE_START;
    init_page_region.end = (rt_size_t)RT_HW_PAGE_END;
    rt_page_init(init_page_region);

    /* Setup memory mappings including kernel region.
     * rt_hw_mmu_setup will recreate all mappings from platform_mem_desc
     * in the new page table (MMUTable), then switch to it. */
    rt_hw_mmu_setup(&rt_kernel_space, platform_mem_desc, NUM_MEM_DESC);

#endif

#ifdef RT_USING_HEAP
    rt_system_heap_init(RT_HW_HEAP_BEGIN, RT_HW_HEAP_END);
#endif

#ifdef RT_USING_OFW
    /* Unflatten the device tree into OFW node structures.
     * Must run after heap init and before rt_pic_init(),
     * so that IMSIC/APLIC OFW probes can find their nodes. */
    if (rt_fdt_unflatten() != RT_EOK)
    {
        rt_kprintf("ERROR: rt_fdt_unflatten failed — OFW drivers will not probe\n");
    }
#endif

#ifdef BSP_USING_OPENAMP
    /* ===== OpenAMP Early Initialization =====
     * Parse DTS and initialize resource table BEFORE APLIC initialization.
     * This allows Linux to read the resource table and prepare the virtio driver,
     * and allows RT-Thread to wait for Linux to be ready before enabling interrupts. */
    if (k3_openamp_early_init_from_dts("rtt-amp") == RT_EOK)
    {
        rt_kprintf("OpenAMP early init done\n");

        /* Wait for Linux to set virtio driver status to DRIVER_OK.
         * This ensures Linux is ready to handle interrupts before we initialize APLIC. */
        wait_for_linux_driver_ready();
    }
    else
    {
        rt_kprintf("WARNING: OpenAMP early init failed - communication may not work\n");
    }
#endif

    rt_hw_interrupt_init();

    /* Probe OFW interrupt controllers (IMSIC + APLIC) */
    rt_pic_init();

    /* Run irq_init for all PICs registered during probe above */
    rt_pic_irq_init();

    rt_hw_tick_init();

#ifdef RT_USING_COMPONENTS_INIT
    rt_components_board_init();
#endif

#if defined(RT_USING_CONSOLE) && defined(RT_USING_DEVICE)
    rt_ofw_console_setup();
#endif

#ifdef RT_USING_SMP
    /* Install IPI handlers for SMP scheduler and inter-CPU calls */
    rt_hw_ipi_handler_install(RT_SCHEDULE_IPI, rt_scheduler_ipi_handler);
    rt_hw_ipi_handler_install(RT_STOP_IPI, rt_scheduler_ipi_handler);
    rt_hw_ipi_handler_install(RT_SMP_CALL_IPI, rt_smp_call_ipi_handler);
#endif

#ifdef RT_USING_HEAP
    rt_kprintf("heap: [0x%p - 0x%p]\n", RT_HW_HEAP_BEGIN, RT_HW_HEAP_END);
#endif
}

void rt_hw_cpu_reset(void)
{
    /* Use SBI System Reset extension if available */
    register rt_ubase_t a0 asm("a0") = 0; /* RESET_TYPE_COLD_REBOOT */
    register rt_ubase_t a1 asm("a1") = 0;
    register rt_ubase_t a7 asm("a7") = 0x53525354; /* SBI_EXT_SRST */
    register rt_ubase_t a6 asm("a6") = 0;
    asm volatile ("ecall" : "+r"(a0) : "r"(a1), "r"(a6), "r"(a7) : "memory");
    while (1)
        ;
}
MSH_CMD_EXPORT_ALIAS(rt_hw_cpu_reset, reboot, reset machine);
