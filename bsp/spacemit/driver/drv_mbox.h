/*
 * Copyright (c) 2006-2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2024-12-xx     RT-Thread    SpacemiT K3 mailbox driver
 */

#ifndef __DRV_MBOX_H__
#define __DRV_MBOX_H__

#include <rtthread.h>

#define SPACEMIT_NUM_CHANNELS   4

/* Mailbox register unions */
typedef union {
    rt_uint32_t val;
    struct {
        rt_uint32_t msg:32;
    } bits;
} mbox_msg_t;

typedef union {
    rt_uint32_t val;
    struct {
        rt_uint32_t is_full:1;
        rt_uint32_t is_empty:1;
        rt_uint32_t reserved0:26;
        rt_uint32_t writefull:1;
        rt_uint32_t readempty:1;
        rt_uint32_t reserved1:2;
    } bits;
} mbox_fifo_status_t;

typedef union {
    rt_uint32_t val;
    struct {
        rt_uint32_t num_msg:4;
        rt_uint32_t reserved0:24;
        rt_uint32_t writefull:1;
        rt_uint32_t readempty:1;
        rt_uint32_t reserved1:2;
    } bits;
} mbox_msg_status_t;

typedef union {
    rt_uint32_t val;
    struct {
        rt_uint32_t new_msg0_status:1;
        rt_uint32_t not_msg0_full:1;
        rt_uint32_t new_msg1_status:1;
        rt_uint32_t not_msg1_full:1;
        rt_uint32_t new_msg2_status:1;
        rt_uint32_t not_msg2_full:1;
        rt_uint32_t new_msg3_status:1;
        rt_uint32_t not_msg3_full:1;
        rt_uint32_t reserved:24;
    } bits;
} mbox_irq_status_t;

typedef union {
    rt_uint32_t val;
    struct {
        rt_uint32_t new_msg0_clr:1;
        rt_uint32_t not_msg0_full_clr:1;
        rt_uint32_t new_msg1_clr:1;
        rt_uint32_t not_msg1_full_clr:1;
        rt_uint32_t new_msg2_clr:1;
        rt_uint32_t not_msg2_full_clr:1;
        rt_uint32_t new_msg3_clr:1;
        rt_uint32_t not_msg3_full_clr:1;
        rt_uint32_t reserved:24;
    } bits;
} mbox_irq_status_clr_t;

typedef union {
    rt_uint32_t val;
    struct {
        rt_uint32_t new_msg0_irq_en:1;
        rt_uint32_t not_msg0_full_irq_en:1;
        rt_uint32_t new_msg1_irq_en:1;
        rt_uint32_t not_msg1_full_irq_en:1;
        rt_uint32_t new_msg2_irq_en:1;
        rt_uint32_t not_msg2_full_irq_en:1;
        rt_uint32_t new_msg3_irq_en:1;
        rt_uint32_t not_msg3_full_irq_en:1;
        rt_uint32_t reserved:24;
    } bits;
} mbox_irq_enable_set_t;

typedef union {
    rt_uint32_t val;
    struct {
        rt_uint32_t new_msg0_irq_clr:1;
        rt_uint32_t not_msg0_full_irq_clr:1;
        rt_uint32_t new_msg1_irq_clr:1;
        rt_uint32_t not_msg1_full_irq_clr:1;
        rt_uint32_t new_msg2_irq_clr:1;
        rt_uint32_t not_msg2_full_irq_clr:1;
        rt_uint32_t new_msg3_irq_clr:1;
        rt_uint32_t not_msg3_full_irq_clr:1;
        rt_uint32_t reserved:24;
    } bits;
} mbox_irq_enable_clr_t;

typedef struct {
    rt_uint32_t val;
    struct {
        rt_uint32_t mbox0_new_msg_thresh:4;
        rt_uint32_t mbox0_not_full_thresh:4;
        rt_uint32_t mbox1_new_msg_thresh:4;
        rt_uint32_t mbox1_not_full_thresh:4;
        rt_uint32_t mbox2_new_msg_thresh:4;
        rt_uint32_t mbox2_not_full_thresh:4;
        rt_uint32_t mbox3_new_msg_thresh:4;
        rt_uint32_t mbox3_not_full_thresh:4;
    } bits;
} mbox_irqthresh_t;

typedef struct {
    mbox_irqthresh_t thresh0;
    rt_uint32_t reserved[3];
} mbox_thresh_t;

typedef struct {
    mbox_irq_status_t irq_status;
    mbox_irq_status_clr_t irq_status_clr;
    mbox_irq_enable_set_t irq_en_set;
    mbox_irq_enable_clr_t irq_en_clr;
} mbox_irq_t;

typedef struct {
    rt_uint32_t mbox_version;
    rt_uint32_t reserved0[3];
    rt_uint32_t mbox_sysconfig;
    rt_uint32_t reserved1[11];
    mbox_msg_t mbox_msg[4];
    rt_uint32_t reserved2[12];
    mbox_fifo_status_t fifo_status[4];
    rt_uint32_t reserved3[12];
    mbox_msg_status_t msg_status[4];
    rt_uint32_t reserved4[12];
    mbox_irq_t mbox_irq[2];
    rt_uint32_t reserved5[24];
    mbox_thresh_t mbox_thresh[2];
} mbox_reg_desc_t;

/* USER0/USER1 offset will be determined at runtime based on ap-communicate property */

#endif /* __DRV_MBOX_H__ */
