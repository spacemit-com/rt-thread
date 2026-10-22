/*
 * Copyright (c) 2025, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 watchdog private register and state definitions.
 *
 * Shared by the driver and the msh self test, which pokes the block directly
 * to verify it without going through the watchdog device.  Nothing here is a
 * public API; other code should use the watchdog device instead.
 */
#ifndef __K3_WDT_H__
#define __K3_WDT_H__

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <drivers/dev_watchdog.h>

struct rt_clk;

/* Watchdog registers, offsets inside the TIMERSn block. */
#define K3_WDT_WFAR     0x0b0
#define K3_WDT_WSAR     0x0b4
#define K3_WDT_WMER     0x0b8
#define K3_WDT_WMR      0x0bc
#define K3_WDT_WSR      0x0c0
#define K3_WDT_WICR     0x0c4
#define K3_WDT_WCR      0x0c8
#define K3_WDT_WVR      0x0cc
#define K3_WDT_WMR_P1   0x0d0

#define K3_WDT_KEY1     0xbaba
#define K3_WDT_KEY2     0xeb10

#define K3_WDT_WE           (1U << 0)   /* count enable                    */
#define K3_WDT_WRIE_P2      (1U << 1)   /* match2 -> reset (or interrupt)  */
#define K3_WDT_WRIE_P1      (1U << 2)   /* match1 -> interrupt (pretimeout)*/
#define K3_WDT_WSR_WTS      (1U << 0)   /* last reset came from the WDT    */

#define K3_WDT_SHIFT        8           /* 256 Hz tick                     */
#define K3_WDT_MAX_TICK     0x00ffffffU /* match and counter are 24 bits   */
#define K3_WDT_MAX_TIMEOUT  (K3_WDT_MAX_TICK >> K3_WDT_SHIFT)
#define K3_WDT_MIN_TIMEOUT  1U
#define K3_WDT_DEF_TIMEOUT  60U

struct k3_wdt
{
    rt_watchdog_t parent;
    void *base;
    int irq;
    struct rt_clk *clk;
    struct rt_clk *clk_bus;
    rt_bool_t clk_on;
    rt_uint32_t timeout;
    rt_uint32_t wmr_tick;
    rt_uint32_t boot_wsr;
    /* point-mapping probe window (see k3_wdt_probe_window) */
    rt_bool_t window_mode;
    rt_uint32_t window_events;
};

#define raw_to_k3_wdt(raw) rt_container_of(raw, struct k3_wdt, parent)

/* The probed instance; the self test addresses it directly. */
extern struct k3_wdt *k3_wdt_dev;

rt_inline rt_uint32_t k3_wdt_rd(struct k3_wdt *wdt, rt_uint32_t reg)
{
    rt_uint32_t v = HWREG32((rt_uint8_t *)wdt->base + reg);

    __asm__ volatile ("fence iorw, iorw" ::: "memory");

    return v;
}

rt_inline void k3_wdt_wr(struct k3_wdt *wdt, rt_uint32_t reg, rt_uint32_t val)
{
    /* The keyed sequence must precede every write to WMER/WMR/WICR/WCR. */
    HWREG32((rt_uint8_t *)wdt->base + K3_WDT_WFAR) = K3_WDT_KEY1;
    HWREG32((rt_uint8_t *)wdt->base + K3_WDT_WSAR) = K3_WDT_KEY2;
    HWREG32((rt_uint8_t *)wdt->base + reg) = val;
    __asm__ volatile ("fence iorw, iorw" ::: "memory");
}

/* Driver primitives the self test drives the hardware with. */
rt_err_t k3_wdt_clock_on(struct k3_wdt *wdt);
void k3_wdt_keep_alive(struct k3_wdt *wdt);

#endif /* __K3_WDT_H__ */
