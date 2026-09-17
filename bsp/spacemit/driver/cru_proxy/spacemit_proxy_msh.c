/* SPDX-License-Identifier: Apache-2.0 */
#include <rtthread.h>
#include <stdlib.h>
#include <finsh.h>
#include <drivers/clk.h>
#include <drivers/misc.h>
#include <drivers/ofw.h>
#include <drivers/reset.h>

#include "spacemit_cru_proxy_protocol.h"
#include "spacemit_cru_proxy.h"

#define PROXY_API_TEST_COMPATIBLE "spacemit,cru-proxy-test"
#define PROXY_API_TEST_NAME "test"

struct spacemit_proxy_api_test
{
    struct rt_ofw_node *ofw_node;
    struct rt_clk *clk;
    struct rt_reset_control *reset;
};

static struct spacemit_proxy_api_test proxy_api_test;

static void cru_proxy_api_usage(void)
{
    rt_kprintf("cru_proxy api status|release\n");
    rt_kprintf("cru_proxy api clk prepare|unprepare|enable|disable|prepare_enable|disable_unprepare|rate <rate>\n");
    rt_kprintf("cru_proxy api reset reset|assert|deassert|status\n");
    rt_kprintf("api test requires an enabled DTS node compatible with \"%s\"\n",
            PROXY_API_TEST_COMPATIBLE);
    rt_kprintf("the node must provide clocks and resets named \"%s\"\n",
            PROXY_API_TEST_NAME);
    rt_kprintf("for example:\n");
    rt_kprintf("proxy_test: proxy-test {\n");
    rt_kprintf("    compatible = \"spacemit,cru-proxy-test\";\n");
    rt_kprintf("    clocks = <&proxy_apbc CLK_APBC_RTC>;\n");
    rt_kprintf("    clock-names = \"test\";\n");
    rt_kprintf("    resets = <&proxy_apbc RESET_APBC_RTC>;\n");
    rt_kprintf("    reset-names = \"test\";\n");
    rt_kprintf("    status = \"okay\";\n");
    rt_kprintf("};\n");
}

static void cru_proxy_usage(void)
{
    rt_kprintf("cru_proxy service\n");
    rt_kprintf("cru_proxy clk <op> <provider> <id> [rate]\n");
    rt_kprintf("cru_proxy reset <op> <provider> <id>\n");
    cru_proxy_api_usage();
}

static rt_uint32_t proxy_u32(const char *arg)
{
    return (rt_uint32_t)strtoul(arg, RT_NULL, 0);
}

static rt_err_t proxy_api_test_node_get(void)
{
    if (!proxy_api_test.ofw_node)
    {
        /*
         * A node does not necessarily have a "name" property in the DTB.
         * In that case OFW leaves np->name as "<NULL>", so lookup by name
         * cannot find the proxy-test node.  Match the binding instead.
         */
        proxy_api_test.ofw_node = rt_ofw_find_node_by_compatible(RT_NULL,
                PROXY_API_TEST_COMPATIBLE);
    }

    return proxy_api_test.ofw_node ? RT_EOK : -RT_ENOENT;
}

static rt_err_t proxy_api_test_clk_get(void)
{
    rt_err_t err;

    err = proxy_api_test_node_get();
    if (err || proxy_api_test.clk)
        return err;

    proxy_api_test.clk = rt_ofw_get_clk_by_name(proxy_api_test.ofw_node,
            PROXY_API_TEST_NAME);
    if (rt_is_err(proxy_api_test.clk))
    {
        err = rt_ptr_err(proxy_api_test.clk);
        proxy_api_test.clk = RT_NULL;
        return err;
    }

    return proxy_api_test.clk ? RT_EOK : -RT_ENOENT;
}

static rt_err_t proxy_api_test_reset_get(void)
{
    rt_err_t err;

    err = proxy_api_test_node_get();
    if (err || proxy_api_test.reset)
        return err;

    proxy_api_test.reset = rt_ofw_get_reset_control_by_name(
            proxy_api_test.ofw_node, PROXY_API_TEST_NAME);
    if (rt_is_err(proxy_api_test.reset))
    {
        err = rt_ptr_err(proxy_api_test.reset);
        proxy_api_test.reset = RT_NULL;
        return err;
    }

    return proxy_api_test.reset ? RT_EOK : -RT_ENOENT;
}

static void proxy_api_test_release(void)
{
    if (proxy_api_test.clk)
    {
        rt_clk_put(proxy_api_test.clk);
        proxy_api_test.clk = RT_NULL;
    }
    if (proxy_api_test.reset)
    {
        rt_reset_control_put(proxy_api_test.reset);
        proxy_api_test.reset = RT_NULL;
    }
    if (proxy_api_test.ofw_node)
    {
        rt_ofw_node_put(proxy_api_test.ofw_node);
        proxy_api_test.ofw_node = RT_NULL;
    }
}

static void proxy_api_test_status(void)
{
    if (proxy_api_test.clk)
    {
        rt_kprintf("api clk prepare=%d enable=%d rate=%llu\n",
                proxy_api_test.clk->cell->prepare_count,
                proxy_api_test.clk->cell->enable_count,
                (unsigned long long)rt_clk_get_rate(proxy_api_test.clk));
    }
    else
    {
        rt_kprintf("api clk handle=none\n");
    }

    if (proxy_api_test.reset)
    {
        rt_kprintf("api reset status=%d id=%d\n",
                rt_reset_control_status(proxy_api_test.reset),
                proxy_api_test.reset->id);
    }
    else
    {
        rt_kprintf("api reset handle=none\n");
    }
}

static void cru_proxy_api(int argc, char **argv)
{
    rt_err_t err;

    if (argc < 3)
    {
        cru_proxy_api_usage();
        return;
    }

    if (!rt_strcmp(argv[2], "status"))
    {
        proxy_api_test_status();
        return;
    }
    if (!rt_strcmp(argv[2], "release"))
    {
        proxy_api_test_release();
        rt_kprintf("api handles released\n");
        return;
    }
    if (argc < 4)
    {
        rt_kprintf("invalid api operation\n");
        return;
    }

    if (!rt_strcmp(argv[2], "clk"))
    {
        err = proxy_api_test_clk_get();
        if (err)
        {
            rt_kprintf("api clk get failed: %d\n", err);
            return;
        }

        if (!rt_strcmp(argv[3], "prepare"))
        {
            err = rt_clk_prepare(proxy_api_test.clk);
        }
        else if (!rt_strcmp(argv[3], "unprepare"))
        {
            rt_clk_unprepare(proxy_api_test.clk);
            err = RT_EOK;
        }
        else if (!rt_strcmp(argv[3], "enable"))
        {
            err = rt_clk_enable(proxy_api_test.clk);
        }
        else if (!rt_strcmp(argv[3], "disable"))
        {
            rt_clk_disable(proxy_api_test.clk);
            err = RT_EOK;
        }
        else if (!rt_strcmp(argv[3], "prepare_enable"))
        {
            err = rt_clk_prepare_enable(proxy_api_test.clk);
        }
        else if (!rt_strcmp(argv[3], "disable_unprepare"))
        {
            rt_clk_disable_unprepare(proxy_api_test.clk);
            err = RT_EOK;
        }
        else if (!rt_strcmp(argv[3], "rate") && argc >= 5)
        {
            err = rt_clk_set_rate(proxy_api_test.clk, strtoull(argv[4],
                        RT_NULL, 0));
        }
        else
        {
            rt_kprintf("invalid api clk operation\n");
            return;
        }

        rt_kprintf("api clk op=%s err=%d prepare=%d enable=%d rate=%llu\n",
                argv[3], err, proxy_api_test.clk->cell->prepare_count,
                proxy_api_test.clk->cell->enable_count,
                (unsigned long long)rt_clk_get_rate(proxy_api_test.clk));
        return;
    }

    if (!rt_strcmp(argv[2], "reset"))
    {
        err = proxy_api_test_reset_get();
        if (err)
        {
            rt_kprintf("api reset get failed: %d\n", err);
            return;
        }

        if (!rt_strcmp(argv[3], "reset"))
        {
            err = rt_reset_control_reset(proxy_api_test.reset);
        }
        else if (!rt_strcmp(argv[3], "assert"))
        {
            err = rt_reset_control_assert(proxy_api_test.reset);
        }
        else if (!rt_strcmp(argv[3], "deassert"))
        {
            err = rt_reset_control_deassert(proxy_api_test.reset);
        }
        else if (!rt_strcmp(argv[3], "status"))
        {
            err = rt_reset_control_status(proxy_api_test.reset);
        }
        else
        {
            rt_kprintf("invalid api reset operation\n");
            return;
        }

        if (!rt_strcmp(argv[3], "status"))
            rt_kprintf("api reset op=status status=%d id=%d\n",
                    err, proxy_api_test.reset->id);
        else
            rt_kprintf("api reset op=%s err=%d id=%d\n",
                    argv[3], err, proxy_api_test.reset->id);
        return;
    }

    rt_kprintf("invalid api resource\n");
}

static void cru_proxy(int argc, char **argv)
{
    struct spacemit_proxy_clk_state clk_state = { 0 };
    struct spacemit_proxy_reset_state reset_state = { 0 };
    rt_err_t err;

    if (argc < 2)
    {
        cru_proxy_usage();
        return;
    }
    if (!rt_strcmp(argv[1], "service"))
    {
        rt_kprintf("clock=%d reset=%d\n",
                spacemit_proxy_service_ready(SPACEMIT_CLK_PROXY_SERVICE) == RT_EOK,
                spacemit_proxy_service_ready(SPACEMIT_RESET_PROXY_SERVICE) == RT_EOK);
        return;
    }
    if (!rt_strcmp(argv[1], "api"))
    {
        cru_proxy_api(argc, argv);
        return;
    }
    if (argc < 5)
    {
        rt_kprintf("cru_proxy clk <op> <provider> <id> [rate]\n");
        rt_kprintf("cru_proxy reset <op> <provider> <id>\n");
        return;
    }
    if (!rt_strcmp(argv[1], "clk"))
    {
        rt_uint16_t op = SPACEMIT_CLK_OP_GET_STATE;
        rt_uint64_t rate = argc > 5 ? strtoull(argv[5], RT_NULL, 0) : 0;

        if (!rt_strcmp(argv[2], "prepare"))
            op = SPACEMIT_CLK_OP_PREPARE;
        else if (!rt_strcmp(argv[2], "unprepare"))
            op = SPACEMIT_CLK_OP_UNPREPARE;
        else if (!rt_strcmp(argv[2], "enable"))
            op = SPACEMIT_CLK_OP_ENABLE;
        else if (!rt_strcmp(argv[2], "disable"))
            op = SPACEMIT_CLK_OP_DISABLE;
        else if (!rt_strcmp(argv[2], "rate"))
            op = SPACEMIT_CLK_OP_SET_RATE;
        else if (rt_strcmp(argv[2], "state"))
        {
            rt_kprintf("invalid clock op\n");
            return;
        }

        err = spacemit_proxy_clk_command(op, proxy_u32(argv[3]), proxy_u32(argv[4]),
                rate, SPACEMIT_PROXY_ID_INVALID, SPACEMIT_PROXY_ID_INVALID, &clk_state);
        rt_kprintf("clock err=%d rate=%llu prepare=%u enable=%u flags=0x%x\n", err,
                (unsigned long long)clk_state.rate, clk_state.prepare_count,
                clk_state.enable_count, clk_state.flags);
        return;
    }
    if (!rt_strcmp(argv[1], "reset"))
    {
        rt_uint16_t op = SPACEMIT_RESET_OP_GET_STATE;

        if (!rt_strcmp(argv[2], "assert"))
            op = SPACEMIT_RESET_OP_ASSERT;
        else if (!rt_strcmp(argv[2], "deassert"))
            op = SPACEMIT_RESET_OP_DEASSERT;
        else if (!rt_strcmp(argv[2], "reset"))
            op = SPACEMIT_RESET_OP_RESET;
        else if (rt_strcmp(argv[2], "state"))
        {
            rt_kprintf("invalid reset op\n");
            return;
        }

        err = spacemit_proxy_reset_command(op, proxy_u32(argv[3]), proxy_u32(argv[4]),
                &reset_state);
        rt_kprintf("reset err=%d state=%u flags=0x%x\n", err,
                reset_state.state, reset_state.flags);
        return;
    }
    rt_kprintf("invalid proxy service\n");
}
MSH_CMD_EXPORT(cru_proxy, SpacemiT clock/reset proxy test);
