/* SPDX-License-Identifier: Apache-2.0 */
#include <rtthread.h>
#include <drivers/ofw.h>
#include <drivers/platform.h>

#include "spacemit_cru_proxy_protocol.h"
#include "spacemit_cru_proxy_transport.h"
#include "spacemit_cru_proxy.h"

#define PROXY_DEFAULT_TIMEOUT_MS 1000

static struct spacemit_proxy *proxy_global;

struct spacemit_proxy *spacemit_proxy_get_global(void)
{
    return proxy_global;
}

rt_err_t spacemit_proxy_map_status(rt_uint32_t status)
{
    rt_int32_t error = (rt_int32_t)status;

    if (!error)
        return RT_EOK;

    switch (-error)
    {
    case SPACEMIT_PROXY_ERRNO_EINVAL:     return -RT_EINVAL;
    case SPACEMIT_PROXY_ERRNO_ENODEV:     return -RT_EIO;
    case SPACEMIT_PROXY_ERRNO_ETIMEDOUT:  return -RT_ETIMEOUT;
    case SPACEMIT_PROXY_ERRNO_EOPNOTSUPP: return -RT_ENOSYS;
    case SPACEMIT_PROXY_ERRNO_EBUSY:      return -RT_EBUSY;
    case SPACEMIT_PROXY_ERRNO_EIO:        return -RT_EIO;
    case SPACEMIT_PROXY_ERRNO_ENOMEM:     return -RT_ENOMEM;
    default:  return -RT_ERROR;
    }
}

static void proxy_read_config(struct spacemit_proxy *proxy,
        struct rt_ofw_node *np)
{
    rt_uint32_t value;

    proxy->client_id = 1;
    proxy->timeout_ms = PROXY_DEFAULT_TIMEOUT_MS;
    rt_ofw_prop_read_u32(np, "spacemit,client-id", &proxy->client_id);
    if (!rt_ofw_prop_read_u32(np, "spacemit,rpc-timeout-ms", &value))
        proxy->timeout_ms = value;
    if (!proxy->timeout_ms)
        proxy->timeout_ms = PROXY_DEFAULT_TIMEOUT_MS;
}

static rt_size_t proxy_count_providers(struct rt_ofw_node *np)
{
    struct rt_ofw_node *child;
    rt_size_t count = 0;

    rt_ofw_foreach_available_child_node(np, child)
    {
        if (rt_ofw_prop_read_bool(child, "#clock-cells") ||
            rt_ofw_prop_read_bool(child, "#reset-cells"))
            ++count;
    }

    return count;
}

static struct rt_clk_cell *proxy_clk_ofw_parse(struct rt_clk_node *clk_np,
        struct rt_ofw_cell_args *args)
{
    if (!clk_np || !args || args->args_count != 1 ||
        args->args[0] >= clk_np->cells_nr)
        return RT_NULL;

    return clk_np->cells[args->args[0]];
}

static void proxy_clock_cells_cleanup(struct spacemit_proxy_provider *provider)
{
    rt_free(provider->clock_cells);
    rt_free(provider->proxy_clks);
    provider->clock_cells = RT_NULL;
    provider->proxy_clks = RT_NULL;
    provider->clk.cells = RT_NULL;
    provider->clk.cells_nr = 0;
    provider->clk.multi_clk = 0;
}

static rt_err_t proxy_clock_cells_init(struct spacemit_proxy_provider *provider,
        rt_uint32_t count)
{
    if (!count)
        return -RT_EINVAL;

    provider->proxy_clks = rt_calloc(count, sizeof(*provider->proxy_clks));
    provider->clock_cells = rt_calloc(count, sizeof(*provider->clock_cells));
    if (!provider->proxy_clks || !provider->clock_cells)
    {
        proxy_clock_cells_cleanup(provider);
        return -RT_ENOMEM;
    }

    for (rt_size_t i = 0; i < count; ++i)
    {
        struct spacemit_proxy_clk *proxy_clk = &provider->proxy_clks[i];

        proxy_clk->proxy = provider->proxy;
        proxy_clk->provider = provider->clock_provider_id;
        proxy_clk->local_id = i;
        rt_snprintf(proxy_clk->name, sizeof(proxy_clk->name),
                "proxy-clk-%u-%u", proxy_clk->provider, proxy_clk->local_id);
        proxy_clk->cell.name = proxy_clk->name;
        proxy_clk->cell.ops = &spacemit_proxy_clk_ops;
        proxy_clk->cell.priv = proxy_clk;
        provider->clock_cells[i] = &proxy_clk->cell;
    }

    provider->clk.cells_nr = count;
    provider->clk.multi_clk = count;
    provider->clk.cells = provider->clock_cells;
    provider->clk.ofw_parse = proxy_clk_ofw_parse;
    provider->clk.priv = provider;

    return RT_EOK;
}

static rt_err_t proxy_provider_parse(struct spacemit_proxy *proxy,
        struct spacemit_proxy_provider *provider, struct rt_ofw_node *child)
{
    rt_bool_t has_clock = rt_ofw_prop_read_bool(child, "#clock-cells");
    rt_bool_t has_reset = rt_ofw_prop_read_bool(child, "#reset-cells");
    rt_uint32_t count;
    rt_err_t err;

    provider->ofw_node = child;
    provider->proxy = proxy;
    provider->clock_provider_id = SPACEMIT_PROXY_ID_INVALID;
    provider->reset_provider_id = SPACEMIT_PROXY_ID_INVALID;

    if (has_clock)
    {
        if (rt_ofw_prop_read_u32(child, "spacemit,clock-provider-id",
                    &provider->clock_provider_id) ||
            rt_ofw_prop_read_u32(child, "spacemit,clock-count", &count) ||
            !count)
            return -RT_EINVAL;

        provider->has_clock = RT_TRUE;
        if ((err = proxy_clock_cells_init(provider, count)))
            return err;
    }

    if (has_reset)
    {
        if (rt_ofw_prop_read_u32(child, "spacemit,reset-provider-id",
                    &provider->reset_provider_id) ||
            rt_ofw_prop_read_u32(child, "spacemit,reset-count",
                    &provider->reset_count) ||
            !provider->reset_count)
            return -RT_EINVAL;

        provider->has_reset = RT_TRUE;
        provider->reset.ops = &spacemit_proxy_reset_ops;
        provider->reset.ofw_node = child;
    }

    return RT_EOK;
}

static rt_err_t proxy_provider_register(struct spacemit_proxy_provider *provider,
        struct rt_ofw_node *child)
{
    rt_err_t err;

    if (provider->has_clock)
    {
        rt_ofw_data(child) = &provider->clk;

        err = rt_clk_register(&provider->clk);
        if (err)
            return err;

        provider->clock_registered = RT_TRUE;
    }

    if (provider->has_reset)
    {
        if (!provider->has_clock)
            rt_ofw_data(child) = &provider->reset;

        provider->reset.name = "spacemit-reset-proxy";

        err = rt_reset_controller_register(&provider->reset);
        if (err)
            return err;

        provider->reset_registered = RT_TRUE;
    }

    return RT_EOK;
}

static rt_err_t proxy_unregister_providers(struct spacemit_proxy *proxy,
        rt_size_t provider_count)
{
    rt_err_t first_err = RT_EOK;

    while (provider_count)
    {
        struct spacemit_proxy_provider *provider =
                &proxy->providers[--provider_count];
        rt_err_t err;

        if (provider->reset_registered)
        {
            err = rt_reset_controller_unregister(&provider->reset);
            if (err)
            {
                rt_kprintf("reset provider unregister failed: %s\n",
                        rt_strerror(err));
                if (!first_err)
                    first_err = err;
            }
            else
            {
                provider->reset_registered = RT_FALSE;
            }
        }
        if (provider->clock_registered)
        {
            err = rt_clk_unregister(&provider->clk);
            if (err)
            {
                rt_kprintf("clock provider unregister failed: %s\n",
                        rt_strerror(err));
                if (!first_err)
                    first_err = err;
            }
            else
            {
                provider->clock_registered = RT_FALSE;
            }
        }

        if (provider->has_clock && !provider->clock_registered)
            proxy_clock_cells_cleanup(provider);

        /* Do not leave OFW pointing into storage that probe is about to free. */
        if (!provider->reset_registered && !provider->clock_registered &&
            provider->ofw_node &&
            (rt_ofw_data(provider->ofw_node) == &provider->clk ||
             rt_ofw_data(provider->ofw_node) == &provider->reset))
        {
            rt_ofw_data(provider->ofw_node) = RT_NULL;
        }
    }

    return first_err;
}

static rt_err_t proxy_probe(struct rt_platform_device *pdev)
{
    struct spacemit_proxy *proxy;
    struct rt_ofw_node *np = pdev->parent.ofw_node;
    struct rt_ofw_node *child;
    rt_size_t provider_count;
    rt_size_t provider_index = 0;
    rt_err_t err;

    proxy = rt_calloc(1, sizeof(*proxy));
    if (!proxy)
        return -RT_ENOMEM;

    proxy_read_config(proxy, np);

    err = rt_mutex_init(&proxy->rpc_lock, "proxy-rpc", RT_IPC_FLAG_PRIO);
    if (err)
        goto fail_global;

    provider_count = proxy_count_providers(np);
    if (!provider_count)
    {
        err = -RT_EINVAL;
        goto fail_mutex;
    }

    proxy->providers = rt_calloc(provider_count, sizeof(*proxy->providers));
    if (!proxy->providers)
    {
        err = -RT_ENOMEM;
        goto fail_mutex;
    }
    proxy->provider_count = provider_count;

    rt_ofw_foreach_available_child_node(np, child)
    {
        struct spacemit_proxy_provider *provider;

        if (!rt_ofw_prop_read_bool(child, "#clock-cells") &&
            !rt_ofw_prop_read_bool(child, "#reset-cells"))
            continue;

        provider = &proxy->providers[provider_index++];
        err = proxy_provider_parse(proxy, provider, child);
        if (!err)
            err = proxy_provider_register(provider, child);
        if (err)
            goto fail_providers;
    }

    proxy_global = proxy;
    return RT_EOK;

fail_providers:
    {
        rt_err_t rollback_err = proxy_unregister_providers(proxy, provider_index);

        if (rollback_err)
        {
            /* Registered objects still point into proxy; keep them alive. */
            rt_kprintf("CRU proxy rollback incomplete: %s\n",
                    rt_strerror(rollback_err));
            return err;
        }
    }
    rt_free(proxy->providers);
fail_mutex:
    rt_mutex_detach(&proxy->rpc_lock);
fail_global:
    proxy_global = RT_NULL;
    rt_free(proxy);
    return err;
}

static const struct rt_ofw_node_id proxy_ids[] =
{
    { .compatible = "spacemit,cru-proxy" },
    { }
};

static struct rt_platform_driver proxy_driver =
{
    .name = "spacemit-cru-proxy",
    .ids = proxy_ids,
    .probe = proxy_probe,
};

static int proxy_driver_init(void)
{
    return rt_platform_driver_register(&proxy_driver);
}
INIT_SUBSYS_EXPORT(proxy_driver_init);

rt_err_t spacemit_proxy_service_ready(const char *service)
{
    return spacemit_proxy_transport_service_ready(service) ? RT_EOK : -RT_EIO;
}
