/*
 * Copyright (c) 2006-2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2024-12-xx     RT-Thread    SpacemiT mailbox driver for RT-Thread
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <drivers/ofw.h>
#include <drivers/platform.h>
#include <drivers/mailbox.h>
#include <ioremap.h>
#include "drv_mbox.h"

#define DBG_TAG "drv.mbox"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

struct mbox_dev
{
    struct rt_mbox_controller parent;
    /* MMIO: FIFO reads pop messages and status changes independently of the CPU.
     * Keep every access observable, including reads whose value is discarded. */
    volatile mbox_reg_desc_t *regs;
    int irq;
    struct rt_spinlock lock;
    rt_bool_t ap_communicate;  /* from device tree "ap-communicate" property */
    int user0_offset;          /* derived from ap_communicate: 0 or 1 */
    int user1_offset;          /* derived from ap_communicate: 1 or 0 */
};

static void spacemit_mbox_irq_handler(int irqno, void *param)
{
    struct mbox_dev *mbox = (struct mbox_dev *)param;
    volatile mbox_reg_desc_t *regs = mbox->regs;
    rt_uint32_t status, msgs[SPACEMIT_NUM_CHANNELS] = {0};
    rt_uint32_t txdone_mask = 0, rxdata_mask = 0;
    rt_uint32_t j;
    mbox_msg_status_t mstatus;
    rt_base_t level;

    level = rt_spin_lock_irqsave(&mbox->lock);

    status = regs->mbox_irq[mbox->user0_offset].irq_status.val &
             regs->mbox_irq[mbox->user0_offset].irq_en_set.val;

    if (!(status & 0xff))
    {
        rt_spin_unlock_irqrestore(&mbox->lock, level);
        return;
    }

    for (int i = 0; i < SPACEMIT_NUM_CHANNELS; ++i)
    {
        /* Not full IRQ (TX done) */
        if (status & (1 << (i * 2 + 1)))
        {
            /* Disable not full IRQ */
            j = regs->mbox_irq[mbox->user0_offset].irq_en_clr.val;
            j |= (1 << (i * 2 + 1));
            regs->mbox_irq[mbox->user0_offset].irq_en_clr.val = j;

            /* Clear status */
            j = regs->mbox_irq[mbox->user0_offset].irq_status_clr.val;
            j |= (1 << (i * 2 + 1));
            regs->mbox_irq[mbox->user0_offset].irq_status_clr.val = j;

            txdone_mask |= (1 << i);
        }

        /* New message IRQ (RX) */
        if (status & (1 << (i * 2)))
        {
            /* Clear the FIFO */
            while (1)
            {
                msgs[i] = regs->mbox_msg[i].val;
                mstatus.val = regs->msg_status[i].val;
                if (mstatus.bits.num_msg == 0)
                    break;
            }
            rxdata_mask |= (1 << i);

            /* Clear IRQ pending */
            j = regs->mbox_irq[mbox->user0_offset].irq_status_clr.val;
            j |= (1 << (i * 2));
            regs->mbox_irq[mbox->user0_offset].irq_status_clr.val = j;
        }
    }

    rt_spin_unlock_irqrestore(&mbox->lock, level);

    /* Notify framework */
    for (int i = 0; i < SPACEMIT_NUM_CHANNELS; ++i)
    {
        struct rt_mbox_chan *chan = &mbox->parent.chans[i];

        if (txdone_mask & (1 << i))
        {
            rt_mbox_send_done(chan, RT_EOK);
        }

        if (rxdata_mask & (1 << i))
        {
            if (chan->client && chan->client->rx_callback)
            {
                chan->client->rx_callback(chan->client, &msgs[i]);
            }
        }
    }
}

static rt_err_t spacemit_mbox_request(struct rt_mbox_chan *chan)
{
    struct mbox_dev *mbox = (struct mbox_dev *)chan->ctrl;
    volatile mbox_reg_desc_t *regs = mbox->regs;
    rt_uint32_t channel = chan - chan->ctrl->chans;
    rt_uint32_t j;
    mbox_msg_status_t mstatus;
    rt_base_t level;

    if (channel >= SPACEMIT_NUM_CHANNELS)
        return -RT_EINVAL;

    level = rt_spin_lock_irqsave(&mbox->lock);

    /* Clear the FIFO */
    while (1)
    {
        mstatus.val = regs->msg_status[channel].val;
        (void)regs->mbox_msg[channel].val;
        if (mstatus.bits.num_msg == 0)
            break;
    }

    /* Enable USER0 new-msg IRQ to receive from Linux (USER1) */
    j = regs->mbox_irq[mbox->user0_offset].irq_en_set.val;
    j |= (1 << (channel * 2));
    regs->mbox_irq[mbox->user0_offset].irq_en_set.val = j;

    rt_spin_unlock_irqrestore(&mbox->lock, level);

    LOG_D("mailbox channel %d request", channel);
    return RT_EOK;
}

static void spacemit_mbox_release(struct rt_mbox_chan *chan)
{
    struct mbox_dev *mbox = (struct mbox_dev *)chan->ctrl;
    volatile mbox_reg_desc_t *regs = mbox->regs;
    rt_uint32_t channel = chan - chan->ctrl->chans;
    rt_uint32_t j;
    mbox_msg_status_t mstatus;
    rt_base_t level;

    if (channel >= SPACEMIT_NUM_CHANNELS)
        return;

    level = rt_spin_lock_irqsave(&mbox->lock);

    /* Disable new msg IRQ */
    j = regs->mbox_irq[mbox->user0_offset].irq_en_clr.val;
    j |= (1 << (channel * 2));
    regs->mbox_irq[mbox->user0_offset].irq_en_clr.val = j;

    /* Flush the FIFO */
    while (1)
    {
        mstatus.val = regs->msg_status[channel].val;
        (void)regs->mbox_msg[channel].val;
        if (mstatus.bits.num_msg == 0)
            break;
    }

    /* Clear pending */
    j = regs->mbox_irq[mbox->user0_offset].irq_status_clr.val;
    j |= (1 << (channel * 2));
    regs->mbox_irq[mbox->user0_offset].irq_status_clr.val = j;

    rt_spin_unlock_irqrestore(&mbox->lock, level);

    LOG_D("mailbox channel %d release", channel);
}

static rt_err_t spacemit_mbox_send(struct rt_mbox_chan *chan, const void *data)
{
    struct mbox_dev *mbox = (struct mbox_dev *)chan->ctrl;
    volatile mbox_reg_desc_t *regs = mbox->regs;
    rt_uint32_t channel = chan - chan->ctrl->chans;
    rt_uint32_t j;
    rt_base_t level;

    if (channel >= SPACEMIT_NUM_CHANNELS)
        return -RT_EINVAL;

    level = rt_spin_lock_irqsave(&mbox->lock);

    /* Send data */
    regs->mbox_msg[channel].val = data ? *(rt_uint32_t *)data : 0;

    /* Enable the other end (USER1/Linux) new msg IRQ */
    j = regs->mbox_irq[mbox->user1_offset].irq_en_set.val;
    j |= (1 << (channel * 2));
    regs->mbox_irq[mbox->user1_offset].irq_en_set.val = j;

    /* Set not full thresh */
    j = regs->mbox_thresh[mbox->user0_offset].thresh0.val;
    j |= 1 << (channel * 8 + 4);
    regs->mbox_thresh[mbox->user0_offset].thresh0.val = j;

    /* Enable not full IRQ */
    j = regs->mbox_irq[mbox->user0_offset].irq_en_set.val;
    j |= (1 << (channel * 2 + 1));
    regs->mbox_irq[mbox->user0_offset].irq_en_set.val = j;

    rt_spin_unlock_irqrestore(&mbox->lock, level);

    return RT_EOK;
}

static rt_bool_t spacemit_mbox_peek(struct rt_mbox_chan *chan)
{
    struct mbox_dev *mbox = (struct mbox_dev *)chan->ctrl;
    volatile mbox_reg_desc_t *regs = mbox->regs;
    rt_uint32_t channel = chan - chan->ctrl->chans;

    if (channel >= SPACEMIT_NUM_CHANNELS)
        return RT_FALSE;

    return regs->msg_status[channel].val != 0;
}

static const struct rt_mbox_controller_ops spacemit_mbox_ops =
{
    .request = spacemit_mbox_request,
    .release = spacemit_mbox_release,
    .send = spacemit_mbox_send,
    .peek = spacemit_mbox_peek,
};

static rt_err_t spacemit_mbox_probe(struct rt_platform_device *pdev)
{
    struct mbox_dev *mbox;
    struct rt_device *dev = &pdev->parent;
    void *base;
    int ret;

    mbox = rt_calloc(1, sizeof(struct mbox_dev));
    if (!mbox)
        return -RT_ENOMEM;

    base = rt_dm_dev_iomap(dev, 0);
    if (!base)
    {
        LOG_E("Failed to map MMIO");
        ret = -RT_ERROR;
        goto err_free;
    }
    mbox->regs = (volatile mbox_reg_desc_t *)base;

    /* Read ap-communicate property from device tree */
    mbox->ap_communicate = rt_dm_dev_prop_read_bool(dev, "ap-communicate");

    /* Set USER0/USER1 offsets based on ap-communicate property
     * If ap-communicate is present: USER0=1, USER1=0
     * If ap-communicate is absent:  USER0=0, USER1=1 (default) */
    mbox->user0_offset = mbox->ap_communicate ? 1 : 0;
    mbox->user1_offset = mbox->ap_communicate ? 0 : 1;

    mbox->irq = rt_dm_dev_get_irq(dev, 0);
    if (mbox->irq < 0)
    {
        LOG_E("Failed to get IRQ");
        ret = -RT_ERROR;
        goto err_unmap;
    }

    rt_spin_lock_init(&mbox->lock);

    /* Setup controller */
    mbox->parent.dev = dev;
    mbox->parent.ops = &spacemit_mbox_ops;
    mbox->parent.num_chans = SPACEMIT_NUM_CHANNELS;

    /* Register RT-Thread mailbox controller */
    ret = rt_mbox_controller_register(&mbox->parent);
    if (ret != RT_EOK)
    {
        LOG_E("Failed to register mailbox controller");
        goto err_unmap;
    }

    /* Attach IRQ handler */
    rt_pic_attach_irq(mbox->irq, spacemit_mbox_irq_handler, mbox,
                      dev->parent.name, RT_IRQ_F_NONE);
    rt_pic_irq_unmask(mbox->irq);

    dev->user_data = mbox;

    LOG_I("SpacemiT mailbox controller registered (IRQ %d, USER0=%d, USER1=%d%s)",
          mbox->irq, mbox->user0_offset, mbox->user1_offset,
          mbox->ap_communicate ? ", ap-communicate" : "");
    return RT_EOK;

err_unreg:
    rt_mbox_controller_unregister(&mbox->parent);
err_unmap:
    rt_iounmap(base);
err_free:
    rt_free(mbox);
    return ret;
}

static const struct rt_ofw_node_id spacemit_mbox_ofw_ids[] =
{
    { .compatible = "spacemit,k3-mailbox" },
    { /* sentinel */ }
};

static struct rt_platform_driver spacemit_mbox_driver =
{
    .name = "spacemit-mailbox",
    .ids = spacemit_mbox_ofw_ids,
    .probe = spacemit_mbox_probe,
};

static int spacemit_mbox_driver_init(void)
{
    rt_platform_driver_register(&spacemit_mbox_driver);
    return 0;
}
INIT_SUBSYS_EXPORT(spacemit_mbox_driver_init);
