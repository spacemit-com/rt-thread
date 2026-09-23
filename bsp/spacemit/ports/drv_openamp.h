/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DRV_OPENAMP_H
#define DRV_OPENAMP_H

#include <rtthread.h>

struct rpmsg_device;

#ifdef BSP_USING_SPACEMIT_CRU_PROXY
rt_err_t spacemit_clock_rpmsg_service_init(struct rpmsg_device *rdev);
rt_err_t spacemit_clock_rpmsg_service_deinit(void);
rt_err_t spacemit_reset_rpmsg_service_init(struct rpmsg_device *rdev);
rt_err_t spacemit_reset_rpmsg_service_deinit(void);
#else
static inline rt_err_t
spacemit_clock_rpmsg_service_init(struct rpmsg_device *rdev)
{
    (void)rdev;
    return RT_EOK;
}
static inline rt_err_t spacemit_clock_rpmsg_service_deinit(void)
{
    return RT_EOK;
}
static inline rt_err_t
spacemit_reset_rpmsg_service_init(struct rpmsg_device *rdev)
{
    (void)rdev;
    return RT_EOK;
}
static inline rt_err_t spacemit_reset_rpmsg_service_deinit(void)
{
    return RT_EOK;
}
#endif

#endif /* DRV_OPENAMP_H */
