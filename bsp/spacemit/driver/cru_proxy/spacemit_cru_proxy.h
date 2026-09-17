/* SPDX-License-Identifier: Apache-2.0 */
#ifndef __SPACEMIT_CRU_PROXY_H__
#define __SPACEMIT_CRU_PROXY_H__

#include <rtthread.h>
#include <drivers/clk.h>
#include <drivers/ofw.h>
#include <drivers/reset.h>
#include <stddef.h>

struct spacemit_proxy_clk_state
{
    rt_uint64_t rate;
    rt_uint32_t parent_provider;
    rt_uint32_t parent_local_id;
    rt_uint32_t prepare_count;
    rt_uint32_t enable_count;
    rt_uint32_t flags;
};

struct spacemit_proxy_reset_state
{
    rt_uint32_t state;
    rt_uint32_t flags;
};

rt_err_t spacemit_proxy_service_ready(const char *service);

rt_err_t spacemit_proxy_clk_command(rt_uint16_t opcode, rt_uint32_t provider,
        rt_uint32_t local_id, rt_uint64_t rate, rt_uint32_t parent_provider,
        rt_uint32_t parent_local_id, struct spacemit_proxy_clk_state *state);
rt_err_t spacemit_proxy_reset_command(rt_uint16_t opcode, rt_uint32_t provider,
        rt_uint32_t local_id, struct spacemit_proxy_reset_state *state);

struct spacemit_proxy_provider;

#define SPACEMIT_PROXY_CLK_NAME_LEN 32

struct spacemit_proxy
{
    rt_uint32_t client_id;
    rt_int32_t timeout_ms;
    struct rt_mutex rpc_lock;
    rt_bool_t clk_ready;
    rt_bool_t reset_ready;
    struct spacemit_proxy_provider *providers;
    rt_size_t provider_count;
};

struct spacemit_proxy_clk
{
    struct rt_clk_cell cell;
    struct spacemit_proxy *proxy;
    rt_uint32_t provider;
    rt_uint32_t local_id;
    char name[SPACEMIT_PROXY_CLK_NAME_LEN];
};

struct spacemit_proxy_provider
{
    /* RT-Thread OFW composite parsing walks from clk to reset by sizeof(clk). */
    struct rt_clk_node clk;
    struct rt_reset_controller reset;
    struct rt_ofw_node *ofw_node;
    struct spacemit_proxy *proxy;
    rt_uint32_t clock_provider_id;
    rt_uint32_t reset_provider_id;
    rt_uint32_t reset_count;
    rt_bool_t has_clock;
    rt_bool_t has_reset;
    rt_bool_t clock_registered;
    rt_bool_t reset_registered;
    struct spacemit_proxy_clk *proxy_clks;
    struct rt_clk_cell **clock_cells;
};

RT_STATIC_ASSERT(spacemit_proxy_provider_reset_layout,
        offsetof(struct spacemit_proxy_provider, reset) ==
        sizeof(struct rt_clk_node));

extern const struct rt_clk_ops spacemit_proxy_clk_ops;
extern const struct rt_reset_control_ops spacemit_proxy_reset_ops;

struct spacemit_proxy *spacemit_proxy_get_global(void);
rt_err_t spacemit_proxy_map_status(rt_uint32_t status);

#endif
