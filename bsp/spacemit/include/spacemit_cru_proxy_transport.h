/* SPDX-License-Identifier: Apache-2.0 */
#ifndef __SPACEMIT_CRU_PROXY_TRANSPORT_H__
#define __SPACEMIT_CRU_PROXY_TRANSPORT_H__

#include <rtthread.h>

struct spacemit_proxy_transport;

struct spacemit_proxy_transport_ops
{
    rt_bool_t (*service_ready)(struct spacemit_proxy_transport *transport,
            const char *service);
    rt_err_t (*transact)(struct spacemit_proxy_transport *transport,
            const char *service, const void *request, rt_size_t request_size,
            void *response, rt_size_t *response_size, rt_int32_t timeout);
};

struct spacemit_proxy_transport
{
    const char *service;
    const struct spacemit_proxy_transport_ops *ops;
    void *priv;
};

rt_err_t spacemit_proxy_transport_register(struct spacemit_proxy_transport *transport);
rt_err_t spacemit_proxy_transport_unregister(struct spacemit_proxy_transport *transport);
rt_err_t spacemit_proxy_transport_request(const char *service,
        const void *request, rt_size_t request_size, void *response,
        rt_size_t *response_size, rt_int32_t timeout);
rt_bool_t spacemit_proxy_transport_service_ready(const char *service);
rt_uint32_t spacemit_proxy_transport_next_seq(const char *service);

#endif
