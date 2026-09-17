/* SPDX-License-Identifier: Apache-2.0 */
#include <rtthread.h>
#include <drivers/byteorder.h>
#include <drivers/reset.h>

#include "spacemit_cru_proxy_protocol.h"
#include "spacemit_cru_proxy_transport.h"
#include "spacemit_cru_proxy.h"

struct spacemit_proxy_reset
{
    struct spacemit_proxy *proxy;
    rt_uint32_t provider;
    rt_uint32_t local_id;
};

static rt_err_t proxy_reset_request_once(struct spacemit_proxy_reset *reset,
        rt_uint16_t opcode, struct spacemit_proxy_reset_state *state)
{
    struct spacemit_reset_proxy_msg msg = { 0 };
    struct spacemit_reset_proxy_rsp rsp = { 0 };
    rt_size_t response_size = sizeof(rsp);
    rt_err_t err;

    if (!reset || !reset->proxy)
        return -RT_EIO;

    msg.version = rt_cpu_to_le16(SPACEMIT_RESET_PROXY_VERSION);
    msg.opcode = rt_cpu_to_le16(opcode);
    msg.seq = rt_cpu_to_le32(spacemit_proxy_transport_next_seq(
                SPACEMIT_RESET_PROXY_SERVICE));
    msg.client_id = rt_cpu_to_le32(reset->proxy->client_id);
    msg.provider = rt_cpu_to_le32(reset->provider);
    msg.local_id = rt_cpu_to_le32(reset->local_id);

    err = spacemit_proxy_transport_request(SPACEMIT_RESET_PROXY_SERVICE, &msg,
            sizeof(msg), &rsp, &response_size, reset->proxy->timeout_ms);
    if (err)
        return err;
    if (response_size != sizeof(rsp) ||
        rt_le16_to_cpu(rsp.version) != SPACEMIT_RESET_PROXY_VERSION ||
        rt_le16_to_cpu(rsp.opcode) != opcode ||
        rt_le32_to_cpu(rsp.seq) != rt_le32_to_cpu(msg.seq))
        return -RT_EIO;

    err = spacemit_proxy_map_status(rt_le32_to_cpu(rsp.status));
    if (!err && state)
    {
        state->state = rt_le32_to_cpu(rsp.state);
        state->flags = rt_le32_to_cpu(rsp.flags);
    }
    return err;
}

static rt_err_t proxy_reset_request(struct spacemit_proxy_reset *reset,
        rt_uint16_t opcode, struct spacemit_proxy_reset_state *state)
{
    rt_err_t err;

    if (!reset || !reset->proxy)
        return -RT_EIO;

    err = rt_mutex_take(&reset->proxy->rpc_lock, RT_WAITING_FOREVER);
    if (err)
        return err;
    if (opcode != SPACEMIT_RESET_OP_HELLO && !reset->proxy->reset_ready)
    {
        err = proxy_reset_request_once(reset, SPACEMIT_RESET_OP_HELLO, RT_NULL);
        if (err)
        {
            rt_mutex_release(&reset->proxy->rpc_lock);
            return err;
        }
        reset->proxy->reset_ready = RT_TRUE;
    }
    err = proxy_reset_request_once(reset, opcode, state);
    if (err && !spacemit_proxy_transport_service_ready(
                SPACEMIT_RESET_PROXY_SERVICE))
        reset->proxy->reset_ready = RT_FALSE;
    rt_mutex_release(&reset->proxy->rpc_lock);
    return err;
}

static rt_err_t proxy_reset_parse(struct rt_reset_control *rstc,
        struct rt_ofw_cell_args *args)
{
    struct spacemit_proxy_provider *provider;

    if (!rstc || !rstc->rstcer || !args || args->args_count != 1)
        return -RT_EINVAL;

    provider = rt_container_of(rstc->rstcer,
            struct spacemit_proxy_provider, reset);
    if (!provider->has_reset || args->args[0] >= provider->reset_count)
        return -RT_EINVAL;

    /* Cache the provider now; reset core stores the sole local ID in rstc->id. */
    rstc->priv = provider;
    return RT_EOK;
}

static struct spacemit_proxy_reset *proxy_reset_from_control(
        struct rt_reset_control *rstc, struct spacemit_proxy_reset *scratch)
{
    if (!rstc || !rstc->rstcer)
        return RT_NULL;

    struct spacemit_proxy_provider *provider = rstc->priv;

    if (!provider || provider->proxy == RT_NULL || !provider->has_reset)
        return RT_NULL;

    scratch->proxy = provider->proxy;
    scratch->provider = provider->reset_provider_id;
    scratch->local_id = (rt_uint32_t)rstc->id;
    return scratch;
}

static rt_err_t proxy_reset_assert(struct rt_reset_control *rstc)
{
    struct spacemit_proxy_reset reset;
    return proxy_reset_request(proxy_reset_from_control(rstc, &reset),
            SPACEMIT_RESET_OP_ASSERT, RT_NULL);
}

static rt_err_t proxy_reset_deassert(struct rt_reset_control *rstc)
{
    struct spacemit_proxy_reset reset;
    return proxy_reset_request(proxy_reset_from_control(rstc, &reset),
            SPACEMIT_RESET_OP_DEASSERT, RT_NULL);
}

static rt_err_t proxy_reset_reset(struct rt_reset_control *rstc)
{
    struct spacemit_proxy_reset reset;
    return proxy_reset_request(proxy_reset_from_control(rstc, &reset),
            SPACEMIT_RESET_OP_RESET, RT_NULL);
}

static int proxy_reset_status(struct rt_reset_control *rstc)
{
    struct spacemit_proxy_reset_state state = { 0 };
    struct spacemit_proxy_reset reset;
    rt_err_t err;

    err = proxy_reset_request(proxy_reset_from_control(rstc, &reset),
            SPACEMIT_RESET_OP_GET_STATE, &state);
    if (err)
        return err;
    if (state.flags & SPACEMIT_RESET_PROXY_FLAG_STATE_UNAVAILABLE)
        return -RT_ENOSYS;

    switch (state.state)
    {
    case SPACEMIT_RESET_STATE_ASSERTED:
        return 1;
    case SPACEMIT_RESET_STATE_DEASSERTED:
        return 0;
    case SPACEMIT_RESET_STATE_UNKNOWN:
        return -RT_ENOSYS;
    default:
        return -RT_EIO;
    }
}

const struct rt_reset_control_ops spacemit_proxy_reset_ops =
{
    .ofw_parse = proxy_reset_parse,
    .reset = proxy_reset_reset,
    .assert = proxy_reset_assert,
    .deassert = proxy_reset_deassert,
    .status = proxy_reset_status,
};

rt_err_t spacemit_proxy_reset_command(rt_uint16_t opcode, rt_uint32_t provider,
        rt_uint32_t local_id, struct spacemit_proxy_reset_state *state)
{
    struct spacemit_proxy_reset reset = { .proxy = spacemit_proxy_get_global(),
        .provider = provider, .local_id = local_id };
    return proxy_reset_request(&reset, opcode, state);
}
