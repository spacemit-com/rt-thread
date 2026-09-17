/* SPDX-License-Identifier: Apache-2.0 */
#include <rtthread.h>

#include "spacemit_cru_proxy_protocol.h"
#include "spacemit_cru_proxy_transport.h"

static struct rt_mutex transport_lock;
#define SPACEMIT_PROXY_TRANSPORT_MAX 4

struct spacemit_proxy_transport_entry
{
    struct spacemit_proxy_transport *transport;
    const char *service;
    struct rt_semaphore idle;
    rt_uint32_t users;
    rt_bool_t removing;
};

static struct spacemit_proxy_transport_entry transport_entries[
    SPACEMIT_PROXY_TRANSPORT_MAX];
static rt_uint32_t clock_seq;
static rt_uint32_t reset_seq;

static struct spacemit_proxy_transport_entry *transport_find_locked(
        const char *service)
{
    int i;

    for (i = 0; i < SPACEMIT_PROXY_TRANSPORT_MAX; ++i)
    {
        if (transport_entries[i].service &&
            !rt_strcmp(transport_entries[i].service, service))
            return &transport_entries[i];
    }
    return RT_NULL;
}

rt_err_t spacemit_proxy_transport_register(struct spacemit_proxy_transport *transport)
{
    rt_err_t err = RT_EOK;

    if (!transport || !transport->service || !transport->ops ||
        !transport->ops->transact)
    {
        return -RT_EINVAL;
    }

    err = rt_mutex_take(&transport_lock, RT_WAITING_FOREVER);
    if (err)
        return err;
    if (transport_find_locked(transport->service))
    {
        err = -RT_EBUSY;
    }
    else
    {
        int i;

        for (i = 0; i < SPACEMIT_PROXY_TRANSPORT_MAX; ++i)
        {
            if (!transport_entries[i].service &&
                !transport_entries[i].transport)
            {
                transport_entries[i].service = transport->service;
                transport_entries[i].transport = transport;
                transport_entries[i].users = 0;
                transport_entries[i].removing = RT_FALSE;
                break;
            }
        }
        if (i == SPACEMIT_PROXY_TRANSPORT_MAX)
            err = -RT_ENOMEM;
    }
    rt_mutex_release(&transport_lock);

    return err;
}

rt_err_t spacemit_proxy_transport_unregister(struct spacemit_proxy_transport *transport)
{
    rt_err_t err = RT_EOK;

    err = rt_mutex_take(&transport_lock, RT_WAITING_FOREVER);
    if (err)
        return err;
    struct spacemit_proxy_transport_entry *entry = RT_NULL;
    int i;

    for (i = 0; i < SPACEMIT_PROXY_TRANSPORT_MAX; ++i)
    {
        if (transport_entries[i].transport == transport)
        {
            entry = &transport_entries[i];
            break;
        }
    }
    if (!entry)
    {
        err = -RT_EINVAL;
    }
    else
    {
        entry->transport = RT_NULL;
        entry->removing = RT_TRUE;
    }
    rt_mutex_release(&transport_lock);

    if (!err)
    {
        for (;;)
        {
            err = rt_mutex_take(&transport_lock, RT_WAITING_FOREVER);
            if (err)
                return err;
            if (!entry->users)
            {
                entry->removing = RT_FALSE;
                entry->service = RT_NULL;
                rt_mutex_release(&transport_lock);
                break;
            }
            rt_mutex_release(&transport_lock);
            err = rt_sem_take(&entry->idle, RT_WAITING_FOREVER);
            if (err)
                return err;
        }
    }

    return err;
}

rt_bool_t spacemit_proxy_transport_service_ready(const char *service)
{
    rt_bool_t ready = RT_FALSE;

    if (!service)
        return RT_FALSE;

    if (rt_mutex_take(&transport_lock, RT_WAITING_FOREVER))
        return RT_FALSE;
    struct spacemit_proxy_transport_entry *entry = transport_find_locked(service);

    if (entry && entry->transport && !entry->removing)
    {
        ready = !entry->transport->ops->service_ready ||
                entry->transport->ops->service_ready(entry->transport, service);
    }
    rt_mutex_release(&transport_lock);

    return ready;
}

rt_err_t spacemit_proxy_transport_request(const char *service,
        const void *request, rt_size_t request_size, void *response,
        rt_size_t *response_size, rt_int32_t timeout)
{
    rt_err_t err;

    if (!service || !request || !request_size || !response || !response_size)
    {
        return -RT_EINVAL;
    }

    struct spacemit_proxy_transport_entry *entry;
    struct spacemit_proxy_transport *transport;

    err = rt_mutex_take(&transport_lock, RT_WAITING_FOREVER);
    if (err)
        return err;
    entry = transport_find_locked(service);
    transport = entry ? entry->transport : RT_NULL;
    if (!entry || !transport || entry->removing ||
        (transport->ops->service_ready &&
         !transport->ops->service_ready(transport, service)))
    {
        err = -RT_EIO;
    }
    else
    {
        rt_err_t transact_err;

        ++entry->users;
        rt_mutex_release(&transport_lock);
        transact_err = transport->ops->transact(transport, service, request,
                request_size, response, response_size, timeout);
        err = rt_mutex_take(&transport_lock, RT_WAITING_FOREVER);
        if (err)
            return err;
        if (entry->users)
            --entry->users;
        if (!entry->users && entry->removing)
            rt_sem_release(&entry->idle);
        rt_mutex_release(&transport_lock);
        return transact_err;
    }
    rt_mutex_release(&transport_lock);

    return err;
}

rt_uint32_t spacemit_proxy_transport_next_seq(const char *service)
{
    rt_uint32_t seq = 0;

    if (rt_mutex_take(&transport_lock, RT_WAITING_FOREVER))
        return 0;
    if (service && !rt_strcmp(service, SPACEMIT_CLK_PROXY_SERVICE))
        seq = ++clock_seq;
    else if (service && !rt_strcmp(service, SPACEMIT_RESET_PROXY_SERVICE))
        seq = ++reset_seq;
    rt_mutex_release(&transport_lock);

    return seq;
}

static int spacemit_proxy_transport_init(void)
{
    rt_err_t err;

    err = rt_mutex_init(&transport_lock, "proxy-tx", RT_IPC_FLAG_PRIO);
    if (err)
        return err;
    int i;

    for (i = 0; i < SPACEMIT_PROXY_TRANSPORT_MAX; ++i)
    {
        char name[RT_NAME_MAX];

        rt_snprintf(name, sizeof(name), "pxid%d", i);
        err = rt_sem_init(&transport_entries[i].idle, name, 0,
                          RT_IPC_FLAG_FIFO);
        if (err)
        {
            while (--i >= 0)
                rt_sem_detach(&transport_entries[i].idle);
            rt_mutex_detach(&transport_lock);
            return err;
        }
    }
    return RT_EOK;
}
INIT_CORE_EXPORT(spacemit_proxy_transport_init);
