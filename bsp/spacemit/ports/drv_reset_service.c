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

#define LOG_TAG "drv.reset.rpmsg"
#include <rtdbg.h>

struct spacemit_reset_rpmsg_service
{
    struct rpmsg_endpoint endpoint;
    struct spacemit_proxy_transport transport;
    struct rt_mutex lock;
    struct rt_semaphore response_sem;
    struct spacemit_reset_proxy_rsp response;
    rt_uint32_t pending_seq;
    rt_err_t response_error;
    rt_bool_t pending;
};

static struct spacemit_reset_rpmsg_service reset_service;
static rt_bool_t reset_service_registered;

static rt_bool_t reset_service_ready(struct spacemit_proxy_transport *transport,
                                     const char *service)
{
    struct spacemit_reset_rpmsg_service *reset = transport->priv;
    rt_bool_t ready = RT_FALSE;

    if (!reset || !service || rt_strcmp(service, SPACEMIT_RESET_PROXY_SERVICE))
        return RT_FALSE;

    if (!rt_mutex_take(&reset->lock, RT_WAITING_FOREVER))
    {
        ready = reset->endpoint.rdev &&
                reset->endpoint.dest_addr != RPMSG_ADDR_ANY;
        rt_mutex_release(&reset->lock);
    }

    return ready;
}

static int reset_endpoint_callback(struct rpmsg_endpoint *endpoint, void *data,
                                   size_t len, uint32_t src, void *priv)
{
    struct spacemit_reset_rpmsg_service *reset = priv;
    struct spacemit_reset_proxy_rsp *response = data;

    (void)endpoint;
    (void)src;

    if (!reset || rt_mutex_take(&reset->lock, RT_WAITING_FOREVER))
        return RPMSG_SUCCESS;

    if (!reset->pending)
    {
        rt_mutex_release(&reset->lock);
        return RPMSG_SUCCESS;
    }

    if (len != sizeof(*response))
    {
        reset->response_error = -RT_EIO;
    }
    else if (rt_le32_to_cpu(response->seq) != reset->pending_seq)
    {
        /* A timed-out response must not complete a newer request. */
        rt_mutex_release(&reset->lock);
        return RPMSG_SUCCESS;
    }
    else
    {
        rt_memcpy(&reset->response, response, sizeof(reset->response));
        reset->response_error = RT_EOK;
    }

    rt_mutex_release(&reset->lock);
    rt_sem_release(&reset->response_sem);
    return RPMSG_SUCCESS;
}

static void reset_endpoint_unbind(struct rpmsg_endpoint *endpoint)
{
    struct spacemit_reset_rpmsg_service *reset =
            endpoint ? endpoint->priv : RT_NULL;
    rt_bool_t wake = RT_FALSE;

    if (!reset || rt_mutex_take(&reset->lock, RT_WAITING_FOREVER))
        return;

    if (reset->pending)
    {
        reset->response_error = -RT_EIO;
        wake = RT_TRUE;
    }

    rt_mutex_release(&reset->lock);
    if (wake)
        rt_sem_release(&reset->response_sem);
}

static rt_err_t reset_transact(struct spacemit_proxy_transport *transport,
                               const char *service, const void *request,
                               rt_size_t request_size, void *response,
                               rt_size_t *response_size, rt_int32_t timeout)
{
    struct spacemit_reset_rpmsg_service *reset = transport->priv;
    const struct spacemit_reset_proxy_msg *message = request;
    rt_tick_t ticks;
    rt_err_t err, wait_err;
    int ret;

    if (!reset || !service || rt_strcmp(service, SPACEMIT_RESET_PROXY_SERVICE) ||
        !request || request_size != sizeof(*message) || !response ||
        !response_size || *response_size < sizeof(reset->response))
        return -RT_EINVAL;

    while (rt_sem_take(&reset->response_sem, RT_WAITING_NO) == RT_EOK)
        ;

    err = rt_mutex_take(&reset->lock, RT_WAITING_FOREVER);
    if (err)
        return err;
    if (!reset->endpoint.rdev ||
        reset->endpoint.dest_addr == RPMSG_ADDR_ANY)
    {
        rt_mutex_release(&reset->lock);
        return -RT_EIO;
    }

    reset->pending = RT_TRUE;
    reset->pending_seq = rt_le32_to_cpu(message->seq);
    reset->response_error = -RT_EIO;
    rt_mutex_release(&reset->lock);

    ret = rpmsg_send(&reset->endpoint, request, request_size);
    if (ret < 0)
    {
        if (!rt_mutex_take(&reset->lock, RT_WAITING_FOREVER))
        {
            reset->pending = RT_FALSE;
            rt_mutex_release(&reset->lock);
        }
        return -RT_EIO;
    }

    ticks = timeout < 0 ? RT_WAITING_FOREVER :
            rt_tick_from_millisecond(timeout);
    wait_err = rt_sem_take(&reset->response_sem, ticks);

    err = rt_mutex_take(&reset->lock, RT_WAITING_FOREVER);
    if (err)
        return err;
    if (wait_err)
    {
        reset->pending = RT_FALSE;
        rt_mutex_release(&reset->lock);
        return wait_err;
    }

    err = reset->response_error;
    if (!err)
    {
        rt_memcpy(response, &reset->response, sizeof(reset->response));
        *response_size = sizeof(reset->response);
    }
    reset->pending = RT_FALSE;
    rt_mutex_release(&reset->lock);

    return err;
}

static const struct spacemit_proxy_transport_ops reset_transport_ops =
{
    .service_ready = reset_service_ready,
    .transact = reset_transact,
};

rt_err_t spacemit_reset_rpmsg_service_deinit(void)
{
    struct spacemit_reset_rpmsg_service *reset = &reset_service;
    rt_err_t err;

    if (!reset_service_registered)
        return RT_EOK;

    /* Local endpoint destruction does not invoke ns_unbind_cb. */
    reset_endpoint_unbind(&reset->endpoint);
    err = spacemit_proxy_transport_unregister(&reset->transport);
    if (err)
        return err;
    rpmsg_destroy_ept(&reset->endpoint);
    rt_sem_detach(&reset->response_sem);
    rt_mutex_detach(&reset->lock);
    reset_service_registered = RT_FALSE;
    return RT_EOK;
}

rt_err_t spacemit_reset_rpmsg_service_init(struct rpmsg_device *rdev)
{
    struct spacemit_reset_rpmsg_service *reset = &reset_service;
    rt_err_t err;
    int ret;

    if (!rdev || !reset)
        return -RT_EINVAL;
    if (reset_service_registered)
        return -RT_EBUSY;

    err = rt_mutex_init(&reset->lock, "rst-rpc", RT_IPC_FLAG_PRIO);
    if (err)
        return err;

    err = rt_sem_init(&reset->response_sem, "rst-rsp", 0,
                      RT_IPC_FLAG_FIFO);
    if (err)
    {
        rt_mutex_detach(&reset->lock);
        return err;
    }

    reset->transport.ops = &reset_transport_ops;
    reset->transport.service = SPACEMIT_RESET_PROXY_SERVICE;
    reset->transport.priv = reset;
    reset->endpoint.priv = reset;
    ret = rpmsg_create_ept(&reset->endpoint, rdev,
                           SPACEMIT_RESET_PROXY_SERVICE, RPMSG_ADDR_ANY,
                           RPMSG_ADDR_ANY, reset_endpoint_callback,
                           reset_endpoint_unbind);
    if (ret)
    {
        LOG_E("endpoint create failed: %d", ret);
        rt_sem_detach(&reset->response_sem);
        rt_mutex_detach(&reset->lock);
        return -RT_EIO;
    }

    err = spacemit_proxy_transport_register(&reset->transport);
    if (err)
    {
        LOG_E("transport register failed: %d", err);
        rpmsg_destroy_ept(&reset->endpoint);
        rt_sem_detach(&reset->response_sem);
        rt_mutex_detach(&reset->lock);
        return err;
    }

    reset_service_registered = RT_TRUE;
    LOG_I("reset RPMsg endpoint created");
    return RT_EOK;
}

#endif
