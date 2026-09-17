/* SPDX-License-Identifier: Apache-2.0 */
#include <rtthread.h>
#include <drivers/byteorder.h>
#include <drivers/clk.h>

#include "spacemit_cru_proxy_protocol.h"
#include "spacemit_cru_proxy_transport.h"
#include "spacemit_cru_proxy.h"

static rt_err_t proxy_clk_request_once(struct spacemit_proxy_clk *clk,
        rt_uint16_t opcode, rt_uint64_t rate, rt_uint32_t parent_provider,
        rt_uint32_t parent_local_id, struct spacemit_proxy_clk_state *state)
{
    struct spacemit_clk_proxy_msg msg = { 0 };
    struct spacemit_clk_proxy_rsp rsp = { 0 };
    rt_size_t response_size = sizeof(rsp);
    rt_err_t err;

    if (!clk || !clk->proxy)
        return -RT_EIO;

    msg.version = rt_cpu_to_le16(SPACEMIT_CLK_PROXY_VERSION);
    msg.opcode = rt_cpu_to_le16(opcode);
    msg.seq = rt_cpu_to_le32(spacemit_proxy_transport_next_seq(
                SPACEMIT_CLK_PROXY_SERVICE));
    msg.client_id = rt_cpu_to_le32(clk->proxy->client_id);
    msg.provider = rt_cpu_to_le32(clk->provider);
    msg.local_id = rt_cpu_to_le32(clk->local_id);
    msg.rate = rt_cpu_to_le64(rate);
    msg.parent_provider = rt_cpu_to_le32(parent_provider);
    msg.parent_local_id = rt_cpu_to_le32(parent_local_id);

    err = spacemit_proxy_transport_request(SPACEMIT_CLK_PROXY_SERVICE, &msg,
            sizeof(msg), &rsp, &response_size, clk->proxy->timeout_ms);
    if (err)
        return err;
    if (response_size != sizeof(rsp) ||
        rt_le16_to_cpu(rsp.version) != SPACEMIT_CLK_PROXY_VERSION ||
        rt_le16_to_cpu(rsp.opcode) != opcode ||
        rt_le32_to_cpu(rsp.seq) != rt_le32_to_cpu(msg.seq))
        return -RT_EIO;

    err = spacemit_proxy_map_status(rt_le32_to_cpu(rsp.status));
    if (!err && state)
    {
        state->rate = rt_le64_to_cpu(rsp.rate);
        state->parent_provider = rt_le32_to_cpu(rsp.parent_provider);
        state->parent_local_id = rt_le32_to_cpu(rsp.parent_local_id);
        state->prepare_count = rt_le32_to_cpu(rsp.prepare_count);
        state->enable_count = rt_le32_to_cpu(rsp.enable_count);
        state->flags = rt_le32_to_cpu(rsp.flags);
    }
    return err;
}

static rt_err_t proxy_clk_request(struct spacemit_proxy_clk *clk,
        rt_uint16_t opcode, rt_uint64_t rate, rt_uint32_t parent_provider,
        rt_uint32_t parent_local_id, struct spacemit_proxy_clk_state *state)
{
    rt_err_t err;

    if (!clk || !clk->proxy)
        return -RT_EIO;

    err = rt_mutex_take(&clk->proxy->rpc_lock, RT_WAITING_FOREVER);
    if (err)
        return err;
    if (opcode != SPACEMIT_CLK_OP_HELLO && !clk->proxy->clk_ready)
    {
        err = proxy_clk_request_once(clk, SPACEMIT_CLK_OP_HELLO, 0,
                SPACEMIT_PROXY_ID_INVALID, SPACEMIT_PROXY_ID_INVALID, RT_NULL);
        if (err)
        {
            rt_mutex_release(&clk->proxy->rpc_lock);
            return err;
        }
        clk->proxy->clk_ready = RT_TRUE;
    }
    err = proxy_clk_request_once(clk, opcode, rate, parent_provider,
            parent_local_id, state);
    if (err && !spacemit_proxy_transport_service_ready(
                SPACEMIT_CLK_PROXY_SERVICE))
        clk->proxy->clk_ready = RT_FALSE;
    rt_mutex_release(&clk->proxy->rpc_lock);
    return err;
}

static struct spacemit_proxy_clk *proxy_clk_from_cell(struct rt_clk_cell *cell)
{
    return cell ? cell->priv : RT_NULL;
}

static rt_err_t proxy_clk_prepare(struct rt_clk_cell *cell)
{
    struct spacemit_proxy_clk *priv = proxy_clk_from_cell(cell);
    return proxy_clk_request(priv, SPACEMIT_CLK_OP_PREPARE, 0,
            SPACEMIT_PROXY_ID_INVALID, SPACEMIT_PROXY_ID_INVALID, RT_NULL);
}

static void proxy_clk_unprepare(struct rt_clk_cell *cell)
{
    struct spacemit_proxy_clk *priv = proxy_clk_from_cell(cell);
    rt_err_t err = proxy_clk_request(priv, SPACEMIT_CLK_OP_UNPREPARE, 0,
            SPACEMIT_PROXY_ID_INVALID, SPACEMIT_PROXY_ID_INVALID, RT_NULL);

    if (err && priv)
        rt_kprintf("proxy clk unprepare failed: provider=%u id=%u err=%d\n",
                priv->provider, priv->local_id, err);
}

static rt_err_t proxy_clk_enable(struct rt_clk_cell *cell)
{
    struct spacemit_proxy_clk *priv = proxy_clk_from_cell(cell);
    return proxy_clk_request(priv, SPACEMIT_CLK_OP_ENABLE, 0,
            SPACEMIT_PROXY_ID_INVALID, SPACEMIT_PROXY_ID_INVALID, RT_NULL);
}

static void proxy_clk_disable(struct rt_clk_cell *cell)
{
    struct spacemit_proxy_clk *priv = proxy_clk_from_cell(cell);
    rt_err_t err = proxy_clk_request(priv, SPACEMIT_CLK_OP_DISABLE, 0,
            SPACEMIT_PROXY_ID_INVALID, SPACEMIT_PROXY_ID_INVALID, RT_NULL);

    if (err && priv)
        rt_kprintf("proxy clk disable failed: provider=%u id=%u err=%d\n",
                priv->provider, priv->local_id, err);
}

static rt_ubase_t proxy_clk_recalc_rate(struct rt_clk_cell *cell,
        rt_ubase_t parent_rate)
{
    struct spacemit_proxy_clk *priv = proxy_clk_from_cell(cell);
    struct spacemit_proxy_clk_state state = { 0 };

    (void)parent_rate;

    if (cell && !proxy_clk_request(priv, SPACEMIT_CLK_OP_GET_STATE, 0,
                SPACEMIT_PROXY_ID_INVALID, SPACEMIT_PROXY_ID_INVALID, &state))
        cell->rate = state.rate;

    return cell ? cell->rate : 0;
}

static rt_err_t proxy_clk_set_rate(struct rt_clk_cell *cell, rt_ubase_t rate,
        rt_ubase_t parent_rate)
{
    struct spacemit_proxy_clk *priv = proxy_clk_from_cell(cell);
    struct spacemit_proxy_clk_state state = { 0 };
    rt_err_t err;

    (void)parent_rate;
    err = proxy_clk_request(priv, SPACEMIT_CLK_OP_SET_RATE, rate,
            SPACEMIT_PROXY_ID_INVALID, SPACEMIT_PROXY_ID_INVALID, &state);
    if (!err && cell)
        cell->rate = state.rate;
    return err;
}

const struct rt_clk_ops spacemit_proxy_clk_ops =
{
    .prepare = proxy_clk_prepare,
    .unprepare = proxy_clk_unprepare,
    .enable = proxy_clk_enable,
    .disable = proxy_clk_disable,
    .recalc_rate = proxy_clk_recalc_rate,
    .set_rate = proxy_clk_set_rate,
};

rt_err_t spacemit_proxy_clk_command(rt_uint16_t opcode, rt_uint32_t provider,
        rt_uint32_t local_id, rt_uint64_t rate, rt_uint32_t parent_provider,
        rt_uint32_t parent_local_id, struct spacemit_proxy_clk_state *state)
{
    struct spacemit_proxy_clk clk = { .proxy = spacemit_proxy_get_global(),
        .provider = provider, .local_id = local_id };
    return proxy_clk_request(&clk, opcode, rate, parent_provider,
            parent_local_id, state);
}
