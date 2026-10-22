/* SPDX-License-Identifier: Apache-2.0 */
/*
 * K3 watchdog (the WDT inside TIMERS2) self test, exported as the msh command
 * `k3_wdt`.  Goes through the generic watchdog device interface, so it also
 * serves as the usage example.
 *
 *   k3_wdt status                    registers + "did the WDT reset me?"
 *   k3_wdt set <sec>                 program the timeout
 *   k3_wdt keepalive <sec> <ms>      feed every <ms> for <sec> seconds
 *   k3_wdt left                      seconds remaining
 *   k3_wdt stop | start              disarm / arm
 *   k3_wdt pretimeout <lead> [to]    point-mapping probe, never resets
 *   k3_wdt reset                     arm 2 s and stop feeding (resets the SoC)
 */

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <stdlib.h>

#ifdef RT_USING_WDT
#include <drivers/dev_watchdog.h>
#endif

#define DBG_TAG "k3test"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#include "k3_wdt.h"

/* ------------------------------------------------------------------ */
/* driver helpers                                                      */
/*                                                                     */
/* k3_wdt.h exposes the block's register access, so the self test can  */
/* drive the watchdog without the device framework.  The helpers below */
/* exist only here: nothing in the driver calls them.                  */
/* ------------------------------------------------------------------ */

/*
 * Every register of a clock-gated APB block is off-limits until the clocks are
 * on, so the two read-only helpers below open them first instead of touching
 * the bus behind the gate.  If the Linux clock proxy is not answering yet they
 * report "unknown" rather than returning whatever the bus happens to float to.
 */
static rt_err_t k3_wdt_boot_status(rt_uint32_t *wsr)
{
    rt_err_t err;

    if (!k3_wdt_dev)
    {
        return -RT_ENOENT;
    }
    if (!wsr)
    {
        return -RT_EINVAL;
    }

    err = k3_wdt_clock_on(k3_wdt_dev);
    if (err)
    {
        return err;
    }

    *wsr = k3_wdt_rd(k3_wdt_dev, K3_WDT_WSR) & K3_WDT_WSR_WTS;
    k3_wdt_dev->boot_wsr = *wsr;

    return RT_EOK;
}

static rt_err_t k3_wdt_dump(void)
{
    struct k3_wdt *wdt = k3_wdt_dev;

    if (!wdt)
    {
        rt_kprintf("wdt not registered\n");
        return -RT_ENOENT;
    }

    if (k3_wdt_clock_on(wdt))
    {
        rt_kprintf("WDT base=%p clk=unavailable, register read skipped\n", wdt->base);
        rt_kprintf("  the APB block is clock-gated; Linux clock proxy not ready yet\n");
        return -RT_EBUSY;
    }

    rt_kprintf("WDT base=%p clk_on=%d timeout=%u s irq=%d\n",
               wdt->base, wdt->clk_on, wdt->timeout, wdt->irq);
    rt_kprintf("  WMER=0x%08x WMR=0x%08x WSR=0x%08x WCR=0x%08x\n",
               k3_wdt_rd(wdt, K3_WDT_WMER), k3_wdt_rd(wdt, K3_WDT_WMR),
               k3_wdt_rd(wdt, K3_WDT_WSR), k3_wdt_rd(wdt, K3_WDT_WCR));
    rt_kprintf("  WVR=0x%08x WMR_P1=0x%08x\n",
               k3_wdt_rd(wdt, K3_WDT_WVR), k3_wdt_rd(wdt, K3_WDT_WMR_P1));

    return RT_EOK;
}

/*
 * Point-mapping probe.
 *
 * The two WDT interrupt lines are documented only as "wdt_irq0" / "wdt_irq1",
 * nothing says which one is match1 (pretimeout) and which is match2 (expiry).
 * This arms BOTH matches as interrupts and no reset:
 *
 *   WMR    = timeout  << 8          -> match2 point
 *   WMR_P1 = (timeout - lead) << 8  -> match1 point
 *   WMER   = WE | WRIE_P1           -> bit1 = 0 means expiry raises an
 *                                      interrupt instead of a reset
 *
 * Whichever line fires first (at timeout-lead seconds) is point1, the second
 * one (at timeout seconds) is point2.  The driver's ISR logs irq and time.
 */
static rt_err_t k3_wdt_probe_window(rt_uint32_t timeout_s, rt_uint32_t lead_s)
{
    struct k3_wdt *wdt = k3_wdt_dev;
    rt_err_t err;
    rt_uint32_t p1_tick;

    if (!wdt)
    {
        return -RT_ENOENT;
    }

    err = k3_wdt_clock_on(wdt);
    if (err)
    {
        return err;
    }

    if (timeout_s < 2)
    {
        timeout_s = 2;
    }
    if (timeout_s > K3_WDT_MAX_TIMEOUT)
    {
        timeout_s = K3_WDT_MAX_TIMEOUT;
    }
    if (lead_s < 1)
    {
        lead_s = 1;
    }
    if (lead_s >= timeout_s)
    {
        lead_s = timeout_s - 1;
    }

    wdt->timeout  = timeout_s;
    wdt->wmr_tick = timeout_s << K3_WDT_SHIFT;
    p1_tick       = (timeout_s - lead_s) << K3_WDT_SHIFT;

    k3_wdt_wr(wdt, K3_WDT_WMR, wdt->wmr_tick);
    k3_wdt_wr(wdt, K3_WDT_WMR_P1, p1_tick);
    k3_wdt_wr(wdt, K3_WDT_WSR, 0x0);
    k3_wdt_keep_alive(wdt);

    wdt->window_events = 0;
    wdt->window_mode   = RT_TRUE;

    k3_wdt_wr(wdt, K3_WDT_WMER, K3_WDT_WE | K3_WDT_WRIE_P1);

    return RT_EOK;
}

/* ------------------------------------------------------------------ */
/* watchdog                                                            */
/* ------------------------------------------------------------------ */

static int cmd_k3_wdt(int argc, char **argv)
{
#ifdef RT_USING_WDT
    rt_device_t dev;
    rt_uint32_t v;

    if (argc < 2)
    {
        rt_kprintf("usage: k3_wdt status|set <sec>|keepalive <sec> <ms>|left\n");
        rt_kprintf("       k3_wdt start|stop|reset\n");
        rt_kprintf("       k3_wdt pretimeout <lead_sec> [timeout_sec]  point-mapping probe, no reset\n");
        return -1;
    }

    /*
     * rt_dm_dev_set_name_auto() numbers devices from 0, so the first watchdog
     * is registered as "wdt0" - looking up the bare "wdt" always failed even
     * though the driver had probed fine.
     */
    dev = rt_device_find("wdt0");
    if (!dev)
    {
        dev = rt_device_find("wdt1");
    }
    if (!dev)
    {
        dev = rt_device_find("wdt");
    }
    if (!dev)
    {
        rt_kprintf("no watchdog device found (tried wdt0/wdt1/wdt)\n");
        rt_kprintf("check: k3_wdt probe ran?  `list device` should show it\n");
        return -1;
    }
    rt_kprintf("using device '%s'\n", dev->parent.name);

    if (!rt_strcmp(argv[1], "status"))
    {
        rt_uint32_t wsr;

        k3_wdt_dump();

        if (k3_wdt_boot_status(&wsr) != RT_EOK)
        {
            rt_kprintf("last boot caused by the SoC watchdog: unknown");
            rt_kprintf(" (clocks off, Linux clock proxy not ready)\n");
        }
        else
        {
            rt_kprintf("last boot caused by the SoC watchdog: %s\n", wsr ? "YES" : "no");
        }
        return 0;
    }

    if (!rt_strcmp(argv[1], "pretimeout"))
    {
        rt_uint32_t lead = 5, timeout = 30;

        if (argc >= 3)
        {
            lead = (rt_uint32_t)strtoul(argv[2], RT_NULL, 0);
        }
        if (argc >= 4)
        {
            timeout = (rt_uint32_t)strtoul(argv[3], RT_NULL, 0);
        }
        if (lead >= timeout)
        {
            rt_kprintf("lead (%u) must be smaller than timeout (%u)\n", lead, timeout);
            return -1;
        }

        v = (rt_uint32_t)k3_wdt_probe_window(timeout, lead);
        if (v)
        {
            rt_kprintf("arm failed: %d (Linux clock proxy not ready yet?)\n", (int)v);
            return -1;
        }

        rt_kprintf("window probe armed: no reset, both matches raise interrupts\n");
        rt_kprintf("  match1 (point1) at %u s, match2 (point2) at %u s\n",
                   timeout - lead, timeout);
        rt_kprintf("  -> first  event at ~%u s : the line wired to POINT1\n", timeout - lead);
        rt_kprintf("  -> second event at ~%u s : the line wired to POINT2\n", timeout);
        rt_kprintf("  expected (measured on com260 AMP):\n");
        rt_kprintf("    event 1 at ~%u s -> irq 182 (APLIC src 178) = POINT1\n",
                   timeout - lead);
        rt_kprintf("    event 2 at ~%u s -> irq 183 (APLIC src 179) = POINT2\n", timeout);
        rt_kprintf("  the gap between the two must be ~%u s; anything else means the\n", lead);
        rt_kprintf("  lead arithmetic is wrong.  Both lines share one handler and\n");
        rt_kprintf("  WRIE_P1 decides which is which, so a swapped label breaks\n");
        rt_kprintf("  nothing functionally - only the naming.\n");
        return 0;
    }

    if (!rt_strcmp(argv[1], "set"))
    {
        if (argc < 3)
        {
            return -1;
        }
        v = (rt_uint32_t)strtoul(argv[2], RT_NULL, 0);
        if (rt_device_open(dev, RT_DEVICE_OFLAG_RDWR) != RT_EOK)
        {
            return -1;
        }
        if (rt_device_control(dev, RT_DEVICE_CTRL_WDT_SET_TIMEOUT, &v) != RT_EOK)
        {
            rt_kprintf("set failed: the Linux clock proxy is not answering yet?\n");
        }
        else
        {
            rt_kprintf("timeout = %u s\n", v);
        }
        rt_device_close(dev);
        return 0;
    }

    if (!rt_strcmp(argv[1], "left"))
    {
        if (rt_device_open(dev, RT_DEVICE_OFLAG_RDWR) != RT_EOK)
        {
            return -1;
        }
        v = 0;
        rt_device_control(dev, RT_DEVICE_CTRL_WDT_GET_TIMELEFT, &v);
        rt_kprintf("time left = %u s\n", v);
        rt_device_close(dev);
        return 0;
    }

    if (!rt_strcmp(argv[1], "start"))
    {
        if (rt_device_open(dev, RT_DEVICE_OFLAG_RDWR) != RT_EOK)
        {
            return -1;
        }
        v = rt_device_control(dev, RT_DEVICE_CTRL_WDT_START, RT_NULL);
        rt_kprintf("start -> %d\n", (int)v);
        return 0;
    }

    if (!rt_strcmp(argv[1], "stop"))
    {
        if (rt_device_open(dev, RT_DEVICE_OFLAG_RDWR) != RT_EOK)
        {
            return -1;
        }
        v = rt_device_control(dev, RT_DEVICE_CTRL_WDT_STOP, RT_NULL);
        rt_kprintf("stop -> %d\n", (int)v);
        rt_device_close(dev);
        return 0;
    }

    if (!rt_strcmp(argv[1], "keepalive"))
    {
        rt_uint32_t sec, ms, loops, i;

        if (argc < 4)
        {
            return -1;
        }
        sec = (rt_uint32_t)strtoul(argv[2], RT_NULL, 0);
        ms = (rt_uint32_t)strtoul(argv[3], RT_NULL, 0);
        if (!ms)
        {
            ms = 1000;
        }
        loops = sec * 1000U / ms;

        if (rt_device_open(dev, RT_DEVICE_OFLAG_RDWR) != RT_EOK)
        {
            return -1;
        }

        rt_kprintf("feeding every %u ms for %u s (%u times)\n", ms, sec, loops);
        for (i = 0; i < loops; i++)
        {
            rt_device_control(dev, RT_DEVICE_CTRL_WDT_KEEPALIVE, RT_NULL);
            if ((ms * (i + 1) / 1000U) != (ms * i / 1000U))
            {
                v = 0;
                rt_device_control(dev, RT_DEVICE_CTRL_WDT_GET_TIMELEFT, &v);
                rt_kprintf("  t=%us left=%us\n", ms * (i + 1) / 1000U, v);
            }
            rt_thread_mdelay(ms);
        }
        rt_kprintf("survived %u s\n", sec);
        rt_device_close(dev);
        return 0;
    }

    if (!rt_strcmp(argv[1], "reset"))
    {
        rt_kprintf("arming a 2 s watchdog and stopping the feed.\n");
        rt_kprintf("a SoC-wide reset is expected now; if the board stays alive,\n");
        rt_kprintf("the watchdog does not work.\n");
        v = 2;
        if (rt_device_open(dev, RT_DEVICE_OFLAG_RDWR) != RT_EOK)
        {
            return -1;
        }
        rt_device_control(dev, RT_DEVICE_CTRL_WDT_SET_TIMEOUT, &v);
        v = rt_device_control(dev, RT_DEVICE_CTRL_WDT_START, RT_NULL);
        rt_kprintf("start -> %d, waiting 8 s...\n", (int)v);
        rt_thread_mdelay(8000);
        rt_kprintf("NOT reset after 8 s -> watchdog does not work!\n");
        return 0;
    }

    rt_kprintf("unknown subcommand\n");
    return -1;
#else
    RT_UNUSED(argc);
    RT_UNUSED(argv);
    rt_kprintf("RT_USING_WDT is disabled in this build\n");
    return -1;
#endif
}
MSH_CMD_EXPORT_ALIAS(cmd_k3_wdt, k3_wdt, K3 watchdog self test);
