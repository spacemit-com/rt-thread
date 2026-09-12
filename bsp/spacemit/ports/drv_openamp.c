/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>

#ifdef BSP_USING_OPENAMP

#include <string.h>
#include <rtdevice.h>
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

#ifndef OPENAMP_VRING_BASE
#define OPENAMP_VRING_BASE  0x480000000UL
#endif
#ifndef OPENAMP_VRING_SIZE
#define OPENAMP_VRING_SIZE  0x200000UL
#endif

#define RPMSG_CHAN_NAME     "rpmsg-k3"
#define MAX_PAYLOAD         496

/* Vring layout within the shared window */
#define VRING_NUM_DESC      16
#define VRING_ALIGN         0x1000U
#define VRING0_OFFSET       0x00000000UL   /* TX: remote->host */
#define VRING1_OFFSET       0x00008000UL   /* RX: host->remote */
#define SHBUF_OFFSET        0x00010000UL
#define SHBUF_SIZE          (OPENAMP_VRING_SIZE - SHBUF_OFFSET)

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
 * Placed in .resource_table so Linux remoteproc can parse it.
 * da fields use offsets from OPENAMP_VRING_BASE; Linux fills in gfeatures
 * and status during negotiation.
 */
__attribute__((section(".resource_table"), used))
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
            /* TX: remote→host */
            { .da = VRING0_OFFSET, .align = VRING_ALIGN,
              .num = VRING_NUM_DESC, .notifyid = VRING0_NOTIFYID, .reserved = 0 },
            /* RX: host→remote */
            { .da = VRING1_OFFSET, .align = VRING_ALIGN,
              .num = VRING_NUM_DESC, .notifyid = VRING1_NOTIFYID, .reserved = 0 },
        },
    },
};

struct k3_openamp_dev {
    struct rt_device             parent;
    struct rt_semaphore          rx_sem;
    struct rt_semaphore          kick_sem;

    struct metal_io_region       shm_io;
    metal_phys_addr_t            shm_physmap;

    struct virtio_device        *vdev;
    struct rpmsg_virtio_device   rvdev;
    struct rpmsg_virtio_shm_pool shpool;
    struct rpmsg_endpoint        ept;

    rt_uint8_t                   rx_buf[MAX_PAYLOAD];
    rt_size_t                    rx_len;
};

static struct k3_openamp_dev _amp_dev;

/* Called by the mailbox ISR when Linux sends a virtio kick. */
void k3_openamp_kick_isr(void)
{
    rt_sem_release(&_amp_dev.kick_sem);
}

/*
 * Notify callback invoked by open-amp when RT-Thread needs to kick Linux.
 * Platform mailbox send goes here once the mailbox driver exists.
 */
static int _notify(void *priv, uint32_t id)
{
    (void)priv;
    (void)id;
    /* TODO: write to K3 mailbox register to interrupt Linux */
    LOG_W("notify id=%u: mailbox not yet implemented", id);
    return 0;
}

static int _ept_cb(struct rpmsg_endpoint *ept, void *data, size_t len,
                   uint32_t src, void *priv)
{
    struct k3_openamp_dev *dev = (struct k3_openamp_dev *)priv;
    rt_size_t copy = (len < MAX_PAYLOAD) ? (rt_size_t)len : MAX_PAYLOAD;

    rt_memcpy(dev->rx_buf, data, copy);
    dev->rx_len = copy;
    rt_sem_release(&dev->rx_sem);

    if (dev->parent.rx_indicate)
        dev->parent.rx_indicate(&dev->parent, copy);

    return RPMSG_SUCCESS;
}

/* ---------------------------------------------------------------------------
 * rt_device ops
 * --------------------------------------------------------------------------- */
static rt_err_t _open(struct rt_device *d, rt_uint16_t flags)
{
    (void)d; (void)flags;
    return RT_EOK;
}

static rt_err_t _close(struct rt_device *d)
{
    (void)d;
    return RT_EOK;
}

static rt_ssize_t _read(struct rt_device *d, rt_off_t pos,
                        void *buf, rt_size_t size)
{
    struct k3_openamp_dev *dev = (struct k3_openamp_dev *)d;

    if (rt_sem_take(&dev->rx_sem, RT_WAITING_FOREVER) != RT_EOK)
        return -RT_ERROR;

    rt_size_t copy = (size < dev->rx_len) ? size : dev->rx_len;
    rt_memcpy(buf, dev->rx_buf, copy);
    dev->rx_len = 0;
    return (rt_ssize_t)copy;
}

static rt_ssize_t _write(struct rt_device *d, rt_off_t pos,
                         const void *buf, rt_size_t size)
{
    struct k3_openamp_dev *dev = (struct k3_openamp_dev *)d;
    int ret = rpmsg_send(&dev->ept, buf, (int)size);
    return (ret < 0) ? -RT_ERROR : (rt_ssize_t)size;
}

#ifdef RT_USING_DEVICE_OPS
static const struct rt_device_ops _ops = {
    RT_NULL, _open, _close, _read, _write, RT_NULL,
};
#endif

/* ---------------------------------------------------------------------------
 * Polling/init thread — rpmsg_init_vdev blocks until Linux sets driver-ready,
 * so the full open-amp bring-up runs here rather than in _openamp_init.
 * --------------------------------------------------------------------------- */
static void _amp_thread(void *arg)
{
    struct k3_openamp_dev *dev = (struct k3_openamp_dev *)arg;
    struct rpmsg_device *rpmsg_dev;
    int ret;

    /* rproc_virtio_create_vdev returns a virtio_device that wraps _rsc_table.vdev */
    dev->vdev = rproc_virtio_create_vdev(VIRTIO_DEV_DEVICE, VDEV_NOTIFYID,
                                          &_rsc_table.vdev, &dev->shm_io,
                                          dev, _notify, NULL);
    if (!dev->vdev) {
        LOG_E("rproc_virtio_create_vdev failed");
        return;
    }

    /* Point the two vrings at their fixed offsets within the shared window */
    void *vring0_va = (void *)((uintptr_t)OPENAMP_VRING_BASE + VRING0_OFFSET);
    void *vring1_va = (void *)((uintptr_t)OPENAMP_VRING_BASE + VRING1_OFFSET);

    ret = rproc_virtio_init_vring(dev->vdev, 0, VRING0_NOTIFYID,
                                  vring0_va, &dev->shm_io,
                                  VRING_NUM_DESC, VRING_ALIGN);
    if (ret) { LOG_E("init_vring 0: %d", ret); goto err_vdev; }

    ret = rproc_virtio_init_vring(dev->vdev, 1, VRING1_NOTIFYID,
                                  vring1_va, &dev->shm_io,
                                  VRING_NUM_DESC, VRING_ALIGN);
    if (ret) { LOG_E("init_vring 1: %d", ret); goto err_vdev; }

    /* Shared buffer pool lives after both vrings */
    void *shbuf_va = (void *)((uintptr_t)OPENAMP_VRING_BASE + SHBUF_OFFSET);
    rpmsg_virtio_init_shm_pool(&dev->shpool, shbuf_va, SHBUF_SIZE);

    /* This call blocks until Linux sets VIRTIO_CONFIG_STATUS_DRIVER_OK */
    ret = rpmsg_init_vdev(&dev->rvdev, dev->vdev, NULL,
                          &dev->shm_io, &dev->shpool);
    if (ret) { LOG_E("rpmsg_init_vdev: %d", ret); goto err_vdev; }

    rpmsg_dev = rpmsg_virtio_get_rpmsg_device(&dev->rvdev);

    ret = rpmsg_create_ept(&dev->ept, rpmsg_dev, RPMSG_CHAN_NAME,
                           RPMSG_ADDR_ANY, RPMSG_ADDR_ANY, _ept_cb, NULL);
    dev->ept.priv = dev;
    if (ret) { LOG_E("rpmsg_create_ept: %d", ret); goto err_rvdev; }

    LOG_I("OpenAMP up, endpoint '%s' bound", RPMSG_CHAN_NAME);

    /* Service loop — process vring when kicked by Linux */
    for (;;) {
        rt_sem_take(&dev->kick_sem, RT_WAITING_FOREVER);
        rproc_virtio_notified(dev->vdev, RSC_NOTIFY_ID_ANY);
    }

err_rvdev:
    rpmsg_deinit_vdev(&dev->rvdev);
err_vdev:
    rproc_virtio_remove_vdev(dev->vdev);
    dev->vdev = RT_NULL;
}

/* ---------------------------------------------------------------------------
 * Early init — libmetal + shared-memory region + rt_device registration.
 * The blocking open-amp bring-up runs in _amp_thread started here.
 * --------------------------------------------------------------------------- */
static int _openamp_init(void)
{
    struct k3_openamp_dev *dev = &_amp_dev;
    struct metal_init_params mp = METAL_INIT_DEFAULTS;

    if (metal_init(&mp)) {
        LOG_E("metal_init failed");
        return -RT_ERROR;
    }

    dev->shm_physmap = (metal_phys_addr_t)OPENAMP_VRING_BASE;
    metal_io_init(&dev->shm_io,
                  (void *)(uintptr_t)OPENAMP_VRING_BASE,
                  &dev->shm_physmap,
                  OPENAMP_VRING_SIZE, -1, 0, NULL);

    rt_sem_init(&dev->rx_sem,   "amp_rx",   0, RT_IPC_FLAG_FIFO);
    rt_sem_init(&dev->kick_sem, "amp_kick", 0, RT_IPC_FLAG_FIFO);

    struct rt_device *d = &dev->parent;
#ifdef RT_USING_DEVICE_OPS
    d->ops = &_ops;
#else
    d->open    = _open;
    d->close   = _close;
    d->read    = _read;
    d->write   = _write;
    d->init    = RT_NULL;
    d->control = RT_NULL;
#endif
    d->type = RT_Device_Class_Char;
    rt_device_register(d, "openamp", RT_DEVICE_FLAG_RDWR);

    rt_thread_t tid = rt_thread_create("amp", _amp_thread, dev,
                                       OPENAMP_THREAD_STACK_SIZE,
                                       OPENAMP_THREAD_PRIO, 10);
    if (tid)
        rt_thread_startup(tid);

    return RT_EOK;
}
INIT_PREV_EXPORT(_openamp_init);

#endif /* BSP_USING_OPENAMP */
