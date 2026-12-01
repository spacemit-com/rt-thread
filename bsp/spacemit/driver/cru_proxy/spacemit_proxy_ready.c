/* SPDX-License-Identifier: Apache-2.0 */
#include <rtthread.h>

#define DBG_TAG "cru.proxy"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

#include "spacemit_cru_proxy_protocol.h"
#include "spacemit_cru_proxy_transport.h"

#ifdef BSP_USING_OPENAMP

#define PROXY_READY_POLL_MS     10
#define PROXY_READY_TIMEOUT_MS  30000

static const char *const proxy_ready_services[] = {
    SPACEMIT_CLK_PROXY_SERVICE,
    SPACEMIT_RESET_PROXY_SERVICE,
};

static rt_err_t proxy_ready_wait(const char *service, rt_int32_t timeout_ms)
{
    rt_tick_t start = rt_tick_get();

    for (;;)
    {
        if (spacemit_proxy_transport_service_ready(service))
            return RT_EOK;

        if (rt_tick_get() - start >= rt_tick_from_millisecond(timeout_ms))
            return -RT_ETIMEOUT;

        rt_thread_mdelay(PROXY_READY_POLL_MS);
    }
}

/*
 * Runs strictly after every "2" init (drv_openamp.c registers its platform
 * driver there, which probes synchronously and creates both RPMsg endpoints)
 * and before any "3" driver. Blocks boot here so DEVICE_EXPORT drivers never
 * see an unconnected CRU link.
 */
static int spacemit_proxy_ready_init(void)
{
    rt_size_t i;

    for (i = 0; i < sizeof(proxy_ready_services) / sizeof(proxy_ready_services[0]);
         ++i)
    {
        rt_err_t err = proxy_ready_wait(proxy_ready_services[i],
                PROXY_READY_TIMEOUT_MS);

        if (err)
        {
            LOG_E("CRU proxy: %s not ready after %d ms: %s",
                    proxy_ready_services[i], PROXY_READY_TIMEOUT_MS,
                    rt_strerror(err));
            return (int)err;
        }
    }

    /* LOG_I("CRU proxy: clk/reset endpoints ready"); */
    return 0;
}
INIT_EXPORT(spacemit_proxy_ready_init, "2.1");

#endif /* BSP_USING_OPENAMP */
