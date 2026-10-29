/*
 * Copyright (c) 2025, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 APB timer (TIMERSn) private register and state definitions.
 *
 * Shared by the driver and the msh self test, which pokes the block directly
 * to verify it without going through the clock_time core. Nothing here is a
 * public API; other code should use the clock-timer device instead.
 */
#ifndef __K3_TIMER_H__
#define __K3_TIMER_H__

#include <rthw.h>
#include <rtthread.h>

#include <drivers/clock_time.h>

struct rt_clk;
struct rt_reset_control;

/* Register offsets, identical to the K3 TIMERS block description. */
#define K3_TMR_CER          0x0000
#define K3_TMR_CMR          0x0004
#define K3_TMR_CRSR         0x0008
#define K3_TMR_CCR          0x000c
#define K3_TMR_TN_MM(n, m)  (0x0010 + ((n) << 4) + ((m) << 2))
#define K3_TMR_PLVR(n)      (0x0040 + ((n) << 2))
#define K3_TMR_PLCR(n)      (0x0050 + ((n) << 2))
#define K3_TMR_IER(n)       (0x0060 + ((n) << 2))
#define K3_TMR_ICR(n)       (0x0070 + ((n) << 2))
#define K3_TMR_SR(n)        (0x0080 + ((n) << 2))
#define K3_TMR_CR(n)        (0x0090 + ((n) << 2))

#define K3_TMR_CCR_CS(n, x)     (((x) & 0x3) << ((n) == 0 ? 0 : ((n) == 1 ? 2 : 5)))
#define K3_TMR_CCR_CS_MASK(n)   K3_TMR_CCR_CS(n, 0x3)

#define K3_TMR_MAX_COUNTERS     3
#define K3_TMR_MAX_BLOCKS       8

#define K3_TMR_ICR_ALL          0x7

struct k3_timer;

struct k3_timer_counter
{
    struct rt_clock_timer_device parent;
    struct k3_timer *tm;
    rt_uint32_t cid;
    int irq;                /* system irq (PIC irq_start + hwirq) */
    rt_uint32_t src;        /* APLIC source number from the DT */
    rt_bool_t counting;     /* free-run counter started by the self test */
    rt_bool_t periodic;
    rt_bool_t used;
    void (*cb)(rt_uint32_t cid, void *arg);
    void *cb_arg;
    char name[RT_NAME_MAX];
    struct rt_clock_timer_info info;
};

struct k3_timer
{
    void *base;
    rt_uint32_t id;
    rt_uint32_t nr_counters;
    rt_uint32_t fast_freq;
    rt_uint32_t apb_freq;
    rt_uint32_t rate;
    struct rt_clk *clk;
    struct rt_clk *clk_bus;
    struct rt_reset_control *reset;
    rt_bool_t hw_ready;
    rt_bool_t as_event;
    struct rt_spinlock lock;
    struct k3_timer_counter counters[K3_TMR_MAX_COUNTERS];
};

/* One entry per probed block, indexed by spacemit,timer-id. */
extern struct k3_timer *k3_tmrs[K3_TMR_MAX_BLOCKS];

rt_inline rt_uint32_t k3_tmr_rd(struct k3_timer *tm, rt_uint32_t reg)
{
    rt_uint32_t v = HWREG32((rt_uint8_t *)tm->base + reg);

    __asm__ volatile ("fence iorw, iorw" ::: "memory");

    return v;
}

rt_inline void k3_tmr_wr(struct k3_timer *tm, rt_uint32_t reg, rt_uint32_t val)
{
    HWREG32((rt_uint8_t *)tm->base + reg) = val;
    __asm__ volatile ("fence iorw, iorw" ::: "memory");
}

/* Driver primitives the self test drives the hardware with. */
void k3_tmr_wr_check(struct k3_timer *tm, rt_uint32_t reg, rt_uint32_t val,
                     rt_uint32_t mask);
void k3_tmr_counter_enable(struct k3_timer *tm, rt_uint32_t cid);
void k3_tmr_counter_disable(struct k3_timer *tm, rt_uint32_t cid);

/* Thread context only: the clock and reset RPCs go to the Linux proxy. */
rt_err_t k3_timer_hw_setup(struct k3_timer *tm);

rt_err_t k3_timer_program(struct k3_timer_counter *c, rt_uint32_t cnt,
                          rt_bool_t periodic);
void k3_timer_halt(struct k3_timer_counter *c);

/* Register the K3 timer as clock_time source device (32-bit extension). */
rt_err_t k3_timer_register_as_source(struct k3_timer *tm);

#endif /* __K3_TIMER_H__ */
