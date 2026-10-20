/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>

#ifdef BSP_USING_OPENAMP

#include <string.h>
/* <rtdevice.h> is deliberately not included here: under RT_USING_DM +
 * RT_USING_VIRTIO it pulls in drivers/virtio.h, whose VIRTIO_F_* and
 * VIRTIO_TRANSPORT_F_* macros are feature *bit numbers*, whereas OpenAMP's
 * virtio.h defines the same names as *bit masks*. Both cannot coexist in one
 * translation unit without silent miscomputation. Everything needed below is
 * provided by the explicit platform/OFW/mailbox/ioremap headers. */
#include <drivers/ofw.h>
#include <drivers/ofw_io.h>
#include <drivers/platform.h>
#include <drivers/mailbox.h>
#include <ioremap.h>
#include "drv_openamp.h"

#include <openamp/open_amp.h>
#include <openamp/remoteproc.h>
#include <openamp/remoteproc_virtio.h>
#include <openamp/rpmsg_virtio.h>
#include <metal/alloc.h>
#include <metal/sys.h>
#include <metal/io.h>

#define LOG_TAG "drv.openamp"
#include <rtdbg.h>

#define RPMSG_CHAN_NAME     "rpmsg-k3"
#define MAX_PAYLOAD         496

#define VRING_NUM_DESC      16
#define VRING_ALIGN         0x1000U

#define VDEV_NOTIFYID       0U
#define VRING0_NOTIFYID     0U
#define VRING1_NOTIFYID     1U

/* --------------------------------------------------------------------------
 * Resource table — placed in .resource_table so Linux remoteproc finds it.
 *
 * fw_rsc_vdev has a zero-length vring[] FAM, so we define a concrete variant
 * with exactly 2 vrings to avoid UB when embedding it in a struct.
 * -------------------------------------------------------------------------- */
METAL_PACKED_BEGIN
struct k3_rsc_vdev {
    uint32_t type;
    uint32_t id;
    uint32_t notifyid;
    uint32_t dfeatures;
    uint32_t gfeatures;
    uint32_t config_len;
    uint8_t  status;
    uint8_t  num_of_vrings;
    uint8_t  reserved[2];
    struct fw_rsc_vdev_vring vring[2];
} METAL_PACKED_END;

METAL_PACKED_BEGIN
struct k3_resource_table {
    struct resource_table hdr;
    uint32_t              offset[1];
    struct k3_rsc_vdev    vdev;
} METAL_PACKED_END;

/*
 * Resource table - filled with DTS addresses and copied to shared memory.
 * No .resource_table section needed - we place it dynamically via ioremap.
 */
static struct k3_resource_table _rsc_table = {
    .hdr = { .ver = 1, .num = 1, .reserved = {0, 0} },
    .offset = { offsetof(struct k3_resource_table, vdev) },
    .vdev = {
        .type         = RSC_VDEV,
        .id           = VIRTIO_ID_RPMSG,
        .notifyid     = VDEV_NOTIFYID,
        .dfeatures    = (1 << VIRTIO_RPMSG_F_NS),
        .gfeatures    = 0,
        .config_len   = 0,
        .status       = 0,
        .num_of_vrings = 2,
        .reserved     = {0, 0},
        .vring = {
            /* TX: remote→host - da will be filled from DTS before copying to shared memory */
            { .da = 0, .align = VRING_ALIGN,
              .num = VRING_NUM_DESC, .notifyid = VRING0_NOTIFYID, .reserved = 0 },
            /* RX: host→remote - da will be filled from DTS before copying to shared memory */
            { .da = 0, .align = VRING_ALIGN,
              .num = VRING_NUM_DESC, .notifyid = VRING1_NOTIFYID, .reserved = 0 },
        },
    },
};

struct k3_amp_mem_layout {
    rt_uint64_t rsc_table_pa;
    rt_uint64_t rsc_table_size;
    void       *rsc_table_va;

    rt_uint64_t vring0_pa;
    rt_uint64_t vring0_size;
    void       *vring0_va;

    rt_uint64_t vring1_pa;
    rt_uint64_t vring1_size;
    void       *vring1_va;

    rt_uint64_t shbuf_pa;
    rt_uint64_t shbuf_size;
    void       *shbuf_va;
};

struct k3_openamp_dev {
    struct rt_semaphore          kick_sem;

    struct rt_mbox_client        mbox_client_vq0;
    struct rt_mbox_client        mbox_client_vq1;
    struct rt_mbox_chan         *mbox_vq0;
    struct rt_mbox_chan         *mbox_vq1;

    struct k3_amp_mem_layout     layout;
    struct metal_io_region       rsc_table_io;
    struct metal_io_region       vring0_io;
    struct metal_io_region       vring1_io;
    struct metal_io_region       shbuf_io;
    metal_phys_addr_t            rsc_table_physmap;
    metal_phys_addr_t            vring0_physmap;
    metal_phys_addr_t            vring1_physmap;
    metal_phys_addr_t            shbuf_physmap;

    struct virtio_device        *vdev;
    struct rpmsg_virtio_device   rvdev;
    struct rpmsg_virtio_shm_pool shpool;

    rt_bool_t                    early_init_done;
};

static struct k3_openamp_dev _amp_dev;

/* rpmsg device shared with service users */
struct rpmsg_device *rpdev;

/* ---------------------------------------------------------------------------
 * Early initialization - parse DTS, map and initialize resource table before APLIC
 * --------------------------------------------------------------------------- */
/**
 * @brief Early initialization of resource table from device tree
 *
 * This function should be called before APLIC initialization to:
 * 1. Parse the DTS node to get memory-region addresses
 * 2. Map the resource table, vring0, and vring1 physical addresses
 * 3. Initialize the resource table with vring device addresses
 * 4. Make it accessible for waiting on Linux driver status
 *
 * @param node_path Device tree node path (e.g., "/soc/rtt-amp" or "rtt-amp")
 * @return RT_EOK on success, -RT_ERROR on failure
 */
rt_err_t k3_openamp_early_init_from_dts(const char *node_path)
{
    struct k3_openamp_dev *dev = &_amp_dev;
    struct rt_ofw_node *np;
    struct rt_ofw_node *mem_node;
    rt_uint64_t rsc_table_pa, vring0_pa, vring1_pa;
    rt_uint64_t size;
    int ret;

    if (dev->early_init_done) {
        LOG_W("Early init already done");
        return RT_EOK;
    }

#ifndef RT_USING_OFW
    LOG_E("RT_USING_OFW not enabled, cannot parse DTS");
    return -RT_ERROR;
#endif

    /* Find the OpenAMP device tree node */
    np = rt_ofw_find_node_by_path(node_path);
    if (!np) {
        /* Try with /soc/ prefix if not found */
        char full_path[64];
        rt_snprintf(full_path, sizeof(full_path), "/soc/%s", node_path);
        np = rt_ofw_find_node_by_path(full_path);
    }

    if (!np) {
        LOG_E("Failed to find DTS node: %s", node_path);
        return -RT_ERROR;
    }

    LOG_I("Early init: parsing DTS node %s", node_path);

    /* Parse memory-region = <&rsc_table>, <&vring0>, <&vring1>, <&shbuf> */

    /* [0] rsc_table */
    mem_node = rt_ofw_parse_phandle(np, "memory-region", 0);
    if (!mem_node) {
        LOG_E("Failed to parse memory-region[0] (rsc_table)");
        return -RT_ERROR;
    }
    ret = rt_ofw_get_address(mem_node, 0, &rsc_table_pa, &size);
    if (ret) {
        LOG_E("Failed to get rsc_table address");
        return -RT_ERROR;
    }

    /* [1] vring0 */
    mem_node = rt_ofw_parse_phandle(np, "memory-region", 1);
    if (!mem_node) {
        LOG_E("Failed to parse memory-region[1] (vring0)");
        return -RT_ERROR;
    }
    ret = rt_ofw_get_address(mem_node, 0, &vring0_pa, &size);
    if (ret) {
        LOG_E("Failed to get vring0 address");
        return -RT_ERROR;
    }

    /* [2] vring1 */
    mem_node = rt_ofw_parse_phandle(np, "memory-region", 2);
    if (!mem_node) {
        LOG_E("Failed to parse memory-region[2] (vring1)");
        return -RT_ERROR;
    }
    ret = rt_ofw_get_address(mem_node, 0, &vring1_pa, &size);
    if (ret) {
        LOG_E("Failed to get vring1 address");
        return -RT_ERROR;
    }

    LOG_I("Early init: rsc_table PA 0x%016llx", rsc_table_pa);
    LOG_I("Early init: vring0 PA 0x%016llx", vring0_pa);
    LOG_I("Early init: vring1 PA 0x%016llx", vring1_pa);

    /* Map resource table physical address */
    dev->layout.rsc_table_pa = rsc_table_pa;
    dev->layout.rsc_table_size = sizeof(struct k3_resource_table);
    dev->layout.rsc_table_va = rt_ioremap_nocache((void *)rsc_table_pa,
                                                   dev->layout.rsc_table_size);
    if (!dev->layout.rsc_table_va) {
        LOG_E("Failed to ioremap resource table at PA 0x%016llx", rsc_table_pa);
        return -RT_ERROR;
    }

    LOG_I("Early init: rsc_table mapped to VA %p", dev->layout.rsc_table_va);

    /* Store vring addresses and sizes for later use */
    dev->layout.vring0_pa = vring0_pa;
    dev->layout.vring0_size = size;  /* Size from DTS */
    dev->layout.vring1_pa = vring1_pa;
    dev->layout.vring1_size = size;  /* Size from DTS */

    /* Fill resource table with vring device addresses */
    _rsc_table.vdev.vring[0].da = (uint32_t)vring0_pa;
    _rsc_table.vdev.vring[1].da = (uint32_t)vring1_pa;

    /* Copy initialized resource table to shared memory */
    rt_memcpy(dev->layout.rsc_table_va, &_rsc_table, sizeof(_rsc_table));

    LOG_I("Early init: resource table initialized with vring0 da=0x%08x, vring1 da=0x%08x",
          _rsc_table.vdev.vring[0].da, _rsc_table.vdev.vring[1].da);

    dev->early_init_done = RT_TRUE;
    return RT_EOK;
}

/**
 * @brief Get virtual address of mapped resource table
 *
 * @return Virtual address of resource table, or RT_NULL if not initialized
 */
void *k3_openamp_get_rsc_table_va(void)
{
    return _amp_dev.layout.rsc_table_va;
}

/* Mailbox RX callback - called when Linux kicks us via mailbox */
static void _mbox_rx_callback(struct rt_mbox_client *client, void *msg)
{
    rt_sem_release(&_amp_dev.kick_sem);
}

/*
 * Notify callback invoked by open-amp when RT-Thread needs to kick Linux.
 * Send via mailbox to interrupt Linux.
 */
static int _notify(void *priv, uint32_t id)
{
    struct k3_openamp_dev *dev = &_amp_dev;
    struct rt_mbox_chan *chan;
    uint32_t msg = id;

    /* Select mailbox channel based on vring ID */
    chan = (id == VRING0_NOTIFYID) ? dev->mbox_vq0 : dev->mbox_vq1;

    if (chan) {
        rt_mbox_send(chan, &msg, RT_WAITING_FOREVER);
    } else {
        LOG_W("notify id=%u: mailbox channel not initialized", id);
    }

    return 0;
}

/* ---------------------------------------------------------------------------
 * DTS parsing — read memory-region phandles and map each region
 * --------------------------------------------------------------------------- */
static int _openamp_dt_parse(struct rt_platform_device *pdev,
                              struct k3_amp_mem_layout *layout)
{
    struct rt_ofw_node *np = pdev->parent.ofw_node;
    struct rt_ofw_node *mem_node;
    rt_uint64_t addr, size;
    int ret;

    if (!np) {
        LOG_E("No device tree node");
        return -RT_ERROR;
    }

    /* memory-region = <&rsc_table>, <&vring0>, <&vring1>, <&shbuf> */

    /* Early init must be done - all addresses should be pre-loaded */
    if (!_amp_dev.early_init_done) {
        LOG_E("Early init required - call k3_openamp_early_init_from_dts() before probe");
        return -RT_ERROR;
    }

    /* [0] rsc_table - reuse early init mapping */
    if (!layout->rsc_table_va) {
        LOG_E("rsc_table not mapped in early init");
        return -RT_ERROR;
    }
    LOG_I("rsc_table: using early init mapping PA 0x%016llx -> VA %p",
          layout->rsc_table_pa, layout->rsc_table_va);

    /* [1] vring0 - reuse early init addresses */
    if (!layout->vring0_pa || !layout->vring1_pa) {
        LOG_E("vring addresses not set in early init");
        return -RT_ERROR;
    }

    LOG_I("vring0: using early init PA 0x%016llx size 0x%llx",
          layout->vring0_pa, layout->vring0_size);
    LOG_I("vring1: using early init PA 0x%016llx size 0x%llx",
          layout->vring1_pa, layout->vring1_size);

    /* Map vring0 virtual address */
    layout->vring0_va = rt_ioremap_nocache((void *)layout->vring0_pa, layout->vring0_size);
    if (!layout->vring0_va) {
        LOG_E("Failed to ioremap vring0");
        return -RT_ERROR;
    }
    LOG_I("vring0: mapped to VA %p", layout->vring0_va);

    /* Map vring1 virtual address */
    layout->vring1_va = rt_ioremap_nocache((void *)layout->vring1_pa, layout->vring1_size);
    if (!layout->vring1_va) {
        LOG_E("Failed to ioremap vring1");
        goto err_unmap_vring0;
    }
    LOG_I("vring1: mapped to VA %p", layout->vring1_va);

    /* [3] vdev0buffer (shared buffer) - parse from DTS */
    mem_node = rt_ofw_parse_phandle(np, "memory-region", 3);
    if (!mem_node) {
        LOG_E("Failed to parse memory-region[3] (shbuf)");
        goto err_unmap_vring1;
    }
    ret = rt_ofw_get_address(mem_node, 0, &addr, &size);
    if (ret) {
        LOG_E("Failed to get shbuf address");
        goto err_unmap_vring1;
    }
    layout->shbuf_pa = addr;
    layout->shbuf_size = size;
    layout->shbuf_va = rt_ioremap_nocache((void *)addr, size);
    if (!layout->shbuf_va) {
        LOG_E("Failed to ioremap shbuf");
        goto err_unmap_vring1;
    }
    LOG_I("shbuf: PA 0x%016llx size 0x%llx -> VA %p",
          addr, size, layout->shbuf_va);

    return RT_EOK;

err_unmap_vring1:
    rt_iounmap(layout->vring1_va);
err_unmap_vring0:
    rt_iounmap(layout->vring0_va);
    /* Note: rsc_table_va is NOT unmapped here - it was mapped in early_init
     * and will be cleaned up when the device is removed or on error in probe */
    return -RT_ERROR;
}

/* ---------------------------------------------------------------------------
 * rt_device ops
 * --------------------------------------------------------------------------- */
/* ---------------------------------------------------------------------------
 * Polling/init thread — rpmsg_init_vdev blocks until Linux sets driver-ready,
 * so the full open-amp bring-up runs here rather than in k3_openamp_probe.
 * --------------------------------------------------------------------------- */
static void _amp_thread(void *arg)
{
    struct k3_openamp_dev *dev = (struct k3_openamp_dev *)arg;
    int ret;

    /* Resource table was already initialized in early_init with vring addresses.
     * No need to fill or copy it again - just use the shared memory version. */
    struct k3_resource_table *shared_rsc = (struct k3_resource_table *)dev->layout.rsc_table_va;

    LOG_I("Using resource table from early init: vring0 da=0x%08x, vring1 da=0x%08x",
          shared_rsc->vdev.vring[0].da, shared_rsc->vdev.vring[1].da);

    dev->vdev = rproc_virtio_create_vdev(VIRTIO_DEV_DEVICE, VDEV_NOTIFYID,
                                          &shared_rsc->vdev, &dev->rsc_table_io,
                                          dev, _notify, NULL);
    if (!dev->vdev) {
        LOG_E("rproc_virtio_create_vdev failed");
        return;
    }

    /* Initialize vring0 with its own metal_io_region */
    ret = rproc_virtio_init_vring(dev->vdev, 0, VRING0_NOTIFYID,
                                  dev->layout.vring0_va, &dev->vring0_io,
                                  VRING_NUM_DESC, VRING_ALIGN);
    if (ret) { LOG_E("init_vring 0: %d", ret); goto err_vdev; }

    /* Initialize vring1 with its own metal_io_region */
    ret = rproc_virtio_init_vring(dev->vdev, 1, VRING1_NOTIFYID,
                                  dev->layout.vring1_va, &dev->vring1_io,
                                  VRING_NUM_DESC, VRING_ALIGN);
    if (ret) { LOG_E("init_vring 1: %d", ret); goto err_vdev; }

    rpmsg_virtio_init_shm_pool(&dev->shpool, dev->layout.shbuf_va,
                               dev->layout.shbuf_size);

    ret = rpmsg_init_vdev(&dev->rvdev, dev->vdev, NULL,
                          &dev->shbuf_io, &dev->shpool);
    if (ret) { LOG_E("rpmsg_init_vdev: %d", ret); goto err_vdev; }

    rpdev = &dev->rvdev.rdev;

    ret = spacemit_clock_rpmsg_service_init(&dev->rvdev.rdev);
    if (ret) {
        LOG_E("clock RPMsg service init: %d", ret);
        rpmsg_deinit_vdev(&dev->rvdev);
        goto err_vdev;
    }
    ret = spacemit_reset_rpmsg_service_init(&dev->rvdev.rdev);
    if (ret) {
        LOG_E("reset RPMsg service init: %d", ret);
        spacemit_clock_rpmsg_service_deinit();
        rpmsg_deinit_vdev(&dev->rvdev);
        goto err_vdev;
    }
    LOG_I("OpenAMP initialized successfully");

    /* Service loop — process vring when kicked by Linux */
    for (;;) {
        rt_sem_take(&dev->kick_sem, RT_WAITING_FOREVER);
        rproc_virtio_notified(dev->vdev, RSC_NOTIFY_ID_ANY);
    }

err_vdev:
    rproc_virtio_remove_vdev(dev->vdev);
    dev->vdev = RT_NULL;
}

/* ---------------------------------------------------------------------------
 * Platform driver probe — called when DTS node "spacemit,rtt-amp" is found
 * --------------------------------------------------------------------------- */
static rt_err_t k3_openamp_probe(struct rt_platform_device *pdev)
{
    struct k3_openamp_dev *dev = &_amp_dev;
    struct metal_init_params mp = METAL_INIT_DEFAULTS;
    int ret;

    LOG_I("OpenAMP probe start");

    /* Parse DTS and map all memory regions */
    ret = _openamp_dt_parse(pdev, &dev->layout);
    if (ret) {
        LOG_E("DTS parse failed");
        return ret;
    }

    /* Initialize libmetal */
    if (metal_init(&mp)) {
        LOG_E("metal_init failed");
        goto err_unmap_all;
    }

    /* Initialize metal_io_region for each memory region */
    dev->rsc_table_physmap = (metal_phys_addr_t)dev->layout.rsc_table_pa;
    metal_io_init(&dev->rsc_table_io,
                  dev->layout.rsc_table_va,
                  &dev->rsc_table_physmap,
                  dev->layout.rsc_table_size, -1, 0, NULL);

    dev->vring0_physmap = (metal_phys_addr_t)dev->layout.vring0_pa;
    metal_io_init(&dev->vring0_io,
                  dev->layout.vring0_va,
                  &dev->vring0_physmap,
                  dev->layout.vring0_size, -1, 0, NULL);

    dev->vring1_physmap = (metal_phys_addr_t)dev->layout.vring1_pa;
    metal_io_init(&dev->vring1_io,
                  dev->layout.vring1_va,
                  &dev->vring1_physmap,
                  dev->layout.vring1_size, -1, 0, NULL);

    dev->shbuf_physmap = (metal_phys_addr_t)dev->layout.shbuf_pa;
    metal_io_init(&dev->shbuf_io,
                  dev->layout.shbuf_va,
                  &dev->shbuf_physmap,
                  dev->layout.shbuf_size, -1, 0, NULL);

    rt_sem_init(&dev->kick_sem, "amp_kick", 0, RT_IPC_FLAG_FIFO);

    /* Request mailbox channels from DTS mboxes property */
    dev->mbox_client_vq0.dev = &pdev->parent;
    dev->mbox_client_vq0.rx_callback = _mbox_rx_callback;
    dev->mbox_vq0 = rt_mbox_request_by_index(&dev->mbox_client_vq0, 0);
    if (!dev->mbox_vq0) {
        LOG_W("Failed to request mailbox channel 0");
    }

    dev->mbox_client_vq1.dev = &pdev->parent;
    dev->mbox_client_vq1.rx_callback = _mbox_rx_callback;
    dev->mbox_vq1 = rt_mbox_request_by_index(&dev->mbox_client_vq1, 1);
    if (!dev->mbox_vq1) {
        LOG_W("Failed to request mailbox channel 1");
    }

    rt_thread_t tid = rt_thread_create("amp", _amp_thread, dev,
                                       OPENAMP_THREAD_STACK_SIZE,
                                       OPENAMP_THREAD_PRIO, 10);
    if (!tid) {
        LOG_E("Failed to create amp thread");
        goto err_detach_sem;
    }

    LOG_I("Starting amp thread");
    rt_thread_startup(tid);

    LOG_I("OpenAMP probe complete");
    return RT_EOK;

err_detach_sem:
    if (dev->mbox_vq1) {
        rt_mbox_release(dev->mbox_vq1);
    }
    if (dev->mbox_vq0) {
        rt_mbox_release(dev->mbox_vq0);
    }
    rt_sem_detach(&dev->kick_sem);
    metal_finish();
err_unmap_all:
    rt_iounmap(dev->layout.shbuf_va);
    rt_iounmap(dev->layout.vring1_va);
    rt_iounmap(dev->layout.vring0_va);
    rt_iounmap(dev->layout.rsc_table_va);
    return -RT_ERROR;
}

static const struct rt_ofw_node_id k3_openamp_ofw_ids[] =
{
    { .compatible = "spacemit,rtt-amp" },
    { /* sentinel */ }
};

static struct rt_platform_driver k3_openamp_driver =
{
    .name = "k3-openamp",
    .ids = k3_openamp_ofw_ids,
    .probe = k3_openamp_probe,
};

static int k3_openamp_driver_init(void)
{
    rt_platform_driver_register(&k3_openamp_driver);
    return 0;
}
INIT_PREV_EXPORT(k3_openamp_driver_init);

#endif /* BSP_USING_OPENAMP */
