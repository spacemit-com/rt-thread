/*
 * Copyright (c) 2025, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 on-chip RTC register definitions and device state.
 *
 * The register layout follows the MMP branch of the Linux driver
 * drivers/rtc/rtc-sa1100.c ("mrvl,mmp-rtc", non-SA1100 offsets).
 */

#ifndef __SPACEMIT_RTC_H__
#define __SPACEMIT_RTC_H__

#include <rtthread.h>
#include <rtdevice.h>
#include <drivers/dev_rtc.h>

/* MMP RTC register offsets (base 0xd4010000 on K3). */
#define K3_RTC_RCNR             0x00    /* 32-bit seconds counter (Unix UTC)   */
#define K3_RTC_RTAR             0x04    /* alarm compare value                */
#define K3_RTC_RTSR             0x08    /* status / interrupt enables         */
#define K3_RTC_RTTR             0x0c    /* divider / trim                     */

/* RTSR bits. HZ and AL are write-one-to-clear. */
#define K3_RTC_RTSR_HZE         RT_BIT(3)   /* 1 Hz interrupt enable          */
#define K3_RTC_RTSR_ALE         RT_BIT(2)   /* alarm interrupt enable         */
#define K3_RTC_RTSR_HZ          RT_BIT(1)   /* 1 Hz event pending (W1C)       */
#define K3_RTC_RTSR_AL          RT_BIT(0)   /* alarm event pending (W1C)      */

/* Highest second representable by the 32-bit counter. */
#define K3_RTC_SEC_MAX          ((time_t)0xffffffffU)

/* Delay between attempts while the CRU proxy is not ready yet. */
#define K3_RTC_RETRY_MS         100
#define K3_RTC_RETRY_MAX        100

/* Read-back confirmation after writing RCNR.
 *
 * The write reaches the counter only after passing through the RTC's
 * 32.768 kHz domain (about three cycles, ~100 us measured), so the very
 * next read still returns the old value.  Spin at 50 us granularity for
 * 1 ms - ten times the measured lateness - and then retry a few times
 * with a tick in between in case the bus was busy.  Worst case ~11 ms.
 */
#define K3_RTC_SET_POLL_STEP_US     50
#define K3_RTC_SET_POLL_SPIN_TIMES  20
#define K3_RTC_SET_POLL_RETRY       10
#define K3_RTC_SET_POLL_WINDOW      1

struct k3_rtc
{
    rt_rtc_dev_t rtc;

    /* The platform device that owns the DT node; rtc.parent is a
     * separate device registered with the RTC framework and has no
     * ofw_node of its own. */
    struct rt_device *hwdev;

    void *base;
    struct rt_clk *clk_func;
    struct rt_clk *clk_bus;
    struct rt_reset_control *rst;

    int irq_alarm;                  /* "rtc alarm" IRQ (22)            */
    struct rt_rtc_wkalarm wkalarm;   /* cached alarm programmed in HW   */

    struct rt_timer retry_timer;
    rt_uint32_t retry_count;
    rt_bool_t timer_inited;
    rt_bool_t hw_ready;
    rt_bool_t registered;
};

#endif /* __SPACEMIT_RTC_H__ */
