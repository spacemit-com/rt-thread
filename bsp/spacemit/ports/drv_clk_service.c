/*
 * Copyright (c) 2026, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>

#if defined(BSP_USING_OPENAMP) && \
    defined(BSP_USING_SPACEMIT_CRU_PROXY)

#include <drivers/byteorder.h>
#include <openamp/rpmsg.h>

#include "drv_openamp.h"
#include "spacemit_cru_proxy_protocol.h"
#include "spacemit_cru_proxy_transport.h"

#define LOG_TAG "drv.clk.rpmsg"
#include <rtdbg.h>

struct spacemit_clock_rpmsg_service
{
    struct rpmsg_endpoint endpoint;
    struct spacemit_proxy_transport transport;
    struct rt_mutex lock;
    struct rt_semaphore response_sem;
    struct spacemit_clk_proxy_rsp response;
    rt_uint32_t pending_seq;
    rt_err_t response_error;
    rt_bool_t pending;
};

static struct spacemit_clock_rpmsg_service clock_service;
static rt_bool_t clock_service_registered;

static rt_bool_t clock_service_ready(struct spacemit_proxy_transport *transport,
                                     const char *service)
{
    struct spacemit_clock_rpmsg_service *clock = transport->priv;
    rt_bool_t ready = RT_FALSE;

    if (!clock || !service || rt_strcmp(service, SPACEMIT_CLK_PROXY_SERVICE))
        return RT_FALSE;

    if (!rt_mutex_take(&clock->lock, RT_WAITING_FOREVER))
    {
        ready = clock->endpoint.rdev &&
                clock->endpoint.dest_addr != RPMSG_ADDR_ANY;
        rt_mutex_release(&clock->lock);
    }

    return ready;
}

static int clock_endpoint_callback(struct rpmsg_endpoint *endpoint, void *data,
                                   size_t len, uint32_t src, void *priv)
{
    struct spacemit_clock_rpmsg_service *clock = priv;
    struct spacemit_clk_proxy_rsp *response = data;

    (void)endpoint;
    (void)src;

    if (!clock || rt_mutex_take(&clock->lock, RT_WAITING_FOREVER))
        return RPMSG_SUCCESS;

    if (!clock->pending)
    {
        rt_mutex_release(&clock->lock);
        return RPMSG_SUCCESS;
    }

    if (len != sizeof(*response))
    {
        clock->response_error = -RT_EIO;
    }
    else if (rt_le32_to_cpu(response->seq) != clock->pending_seq)
    {
        /* Do not let a response from a timed-out RPC complete a newer RPC. */
        rt_mutex_release(&clock->lock);
        return RPMSG_SUCCESS;
    }
    else
    {
        rt_memcpy(&clock->response, response, sizeof(clock->response));
        clock->response_error = RT_EOK;
    }

    rt_mutex_release(&clock->lock);
    rt_sem_release(&clock->response_sem);
    return RPMSG_SUCCESS;
}

static void clock_endpoint_unbind(struct rpmsg_endpoint *endpoint)
{
    struct spacemit_clock_rpmsg_service *clock =
            endpoint ? endpoint->priv : RT_NULL;
    rt_bool_t wake = RT_FALSE;

    if (!clock || rt_mutex_take(&clock->lock, RT_WAITING_FOREVER))
        return;

    if (clock->pending)
    {
        clock->response_error = -RT_EIO;
        wake = RT_TRUE;
    }

    rt_mutex_release(&clock->lock);
    if (wake)
        rt_sem_release(&clock->response_sem);
}

static rt_err_t clock_transact(struct spacemit_proxy_transport *transport,
                               const char *service, const void *request,
                               rt_size_t request_size, void *response,
                               rt_size_t *response_size, rt_int32_t timeout)
{
    struct spacemit_clock_rpmsg_service *clock = transport->priv;
    const struct spacemit_clk_proxy_msg *message = request;
    rt_tick_t ticks;
    rt_err_t err, wait_err;
    int ret;

    if (!clock || !service || rt_strcmp(service, SPACEMIT_CLK_PROXY_SERVICE) ||
        !request || request_size != sizeof(*message) || !response ||
        !response_size || *response_size < sizeof(clock->response))
        return -RT_EINVAL;

    while (rt_sem_take(&clock->response_sem, RT_WAITING_NO) == RT_EOK)
        ;

    err = rt_mutex_take(&clock->lock, RT_WAITING_FOREVER);
    if (err)
        return err;
    if (!clock->endpoint.rdev ||
        clock->endpoint.dest_addr == RPMSG_ADDR_ANY)
    {
        rt_mutex_release(&clock->lock);
        return -RT_EIO;
    }

    clock->pending = RT_TRUE;
    clock->pending_seq = rt_le32_to_cpu(message->seq);
    clock->response_error = -RT_EIO;
    rt_mutex_release(&clock->lock);

    ret = rpmsg_send(&clock->endpoint, request, request_size);
    if (ret < 0)
    {
        if (!rt_mutex_take(&clock->lock, RT_WAITING_FOREVER))
        {
            clock->pending = RT_FALSE;
            rt_mutex_release(&clock->lock);
        }
        return -RT_EIO;
    }

    ticks = timeout < 0 ? RT_WAITING_FOREVER :
            rt_tick_from_millisecond(timeout);
    wait_err = rt_sem_take(&clock->response_sem, ticks);

    err = rt_mutex_take(&clock->lock, RT_WAITING_FOREVER);
    if (err)
        return err;
    if (wait_err)
    {
        clock->pending = RT_FALSE;
        rt_mutex_release(&clock->lock);
        return wait_err;
    }

    err = clock->response_error;
    if (!err)
    {
        rt_memcpy(response, &clock->response, sizeof(clock->response));
        *response_size = sizeof(clock->response);
    }
    clock->pending = RT_FALSE;
    rt_mutex_release(&clock->lock);

    return err;
}

static const struct spacemit_proxy_transport_ops clock_transport_ops =
{
    .service_ready = clock_service_ready,
    .transact = clock_transact,
};

rt_err_t spacemit_clock_rpmsg_service_deinit(void)
{
    struct spacemit_clock_rpmsg_service *clock = &clock_service;
    rt_err_t err;

    if (!clock_service_registered)
        return RT_EOK;

    /* Local endpoint destruction does not invoke ns_unbind_cb. */
    clock_endpoint_unbind(&clock->endpoint);
    err = spacemit_proxy_transport_unregister(&clock->transport);
    if (err)
        return err;
    rpmsg_destroy_ept(&clock->endpoint);
    rt_sem_detach(&clock->response_sem);
    rt_mutex_detach(&clock->lock);
    clock_service_registered = RT_FALSE;
    return RT_EOK;
}

rt_err_t spacemit_clock_rpmsg_service_init(struct rpmsg_device *rdev)
{
    struct spacemit_clock_rpmsg_service *clock = &clock_service;
    rt_err_t err;
    int ret;

    if (!rdev || !clock)
        return -RT_EINVAL;
    if (clock_service_registered)
        return -RT_EBUSY;

    err = rt_mutex_init(&clock->lock, "clk-rpc", RT_IPC_FLAG_PRIO);
    if (err)
        return err;

    err = rt_sem_init(&clock->response_sem, "clk-rsp", 0,
                      RT_IPC_FLAG_FIFO);
    if (err)
    {
        rt_mutex_detach(&clock->lock);
        return err;
    }

    clock->transport.ops = &clock_transport_ops;
    clock->transport.service = SPACEMIT_CLK_PROXY_SERVICE;
    clock->transport.priv = clock;
    clock->endpoint.priv = clock;
    ret = rpmsg_create_ept(&clock->endpoint, rdev,
                           SPACEMIT_CLK_PROXY_SERVICE, RPMSG_ADDR_ANY,
                           RPMSG_ADDR_ANY, clock_endpoint_callback,
                           clock_endpoint_unbind);
    if (ret)
    {
        LOG_E("endpoint create failed: %d", ret);
        rt_sem_detach(&clock->response_sem);
        rt_mutex_detach(&clock->lock);
        return -RT_EIO;
    }

    err = spacemit_proxy_transport_register(&clock->transport);
    if (err)
    {
        LOG_E("transport register failed: %d", err);
        rpmsg_destroy_ept(&clock->endpoint);
        rt_sem_detach(&clock->response_sem);
        rt_mutex_detach(&clock->lock);
        return err;
    }

    clock_service_registered = RT_TRUE;
    LOG_I("clock RPMsg endpoint created");
    return RT_EOK;
}

#endif
