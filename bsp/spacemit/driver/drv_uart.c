/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 UART driver — OFW / DM platform driver model.
 *
 * Compatible strings handled:
 *   "spacemit,k1-uart"   (primary)
 *   "intel,xscale-uart"  (fallback)
 *
 * Hardware: PXA/DW 16550-compatible UART, reg-shift=2 (4-byte aligned
 * registers), 32-bit I/O width.  Clock from DTS clock-frequency property
 * (14745600 Hz on K3).
 */

#include <rthw.h>
#include <rtdevice.h>
#include <rtthread.h>
#include <ioremap.h>

#include <drivers/ofw.h>
#include <drivers/pic.h>
#include <drivers/ofw_irq.h>
#include <drivers/platform.h>
#include <drivers/core/dm.h>
#include <drivers/serial_dm.h>

/* ------------------------------------------------------------------ */
/* Register layout (reg-shift = 2 → stride = 4 bytes)                */
/* ------------------------------------------------------------------ */

#define OFF_RBR  0x00u   /* Receive Buffer           (DLAB=0, read)  */
#define OFF_THR  0x00u   /* Transmit Holding         (DLAB=0, write) */
#define OFF_DLL  0x00u   /* Divisor Latch Low        (DLAB=1)        */
#define OFF_IER  0x04u   /* Interrupt Enable                          */
#define OFF_DLH  0x04u   /* Divisor Latch High       (DLAB=1)        */
#define OFF_IIR  0x08u   /* Interrupt Identification (read)           */
#define OFF_FCR  0x08u   /* FIFO Control             (write)          */
#define OFF_LCR  0x0Cu   /* Line Control                              */
#define OFF_MCR  0x10u   /* Modem Control                             */
#define OFF_LSR  0x14u   /* Line Status                               */

/* IER */
#define IER_RDA   (1u << 0)  /* Received Data Available  */
#define IER_THRE  (1u << 1)  /* TX Holding Register Empty */
#define IER_UUE   (1u << 6)  /* UART Unit Enable (PXA)   */

/* FCR */
#define FCR_ENABLE  (1u << 0)
#define FCR_CLR_RX  (1u << 1)
#define FCR_CLR_TX  (1u << 2)

/* LCR */
#define LCR_WLS_5  0x00u
#define LCR_WLS_6  0x01u
#define LCR_WLS_7  0x02u
#define LCR_WLS_8  0x03u
#define LCR_STB    (1u << 2)
#define LCR_PEN    (1u << 3)
#define LCR_EPS    (1u << 4)
#define LCR_DLAB   (1u << 7)

/* MCR */
#define MCR_OUT2   (1u << 3)

/* LSR */
#define LSR_DR    (1u << 0)  /* Data Ready         */
#define LSR_THRE  (1u << 5)  /* TX Holding Empty   */

#define DEFAULT_CLK_RATE  14745600UL
#define K3_PINCTRL_BASE   0xd401e000UL
#define K3_PINCTRL_SIZE   0x400UL

/* RCPU-domain UART (r_uart0 @ 0xc0881000) clock/reset. RT-Thread has no
 * clock framework here, so enable with bare writes — mirrors what ESOS
 * rcpu1 does via ccu clk_prepare_enable chain (registers from linux
 * include/soc/spacemit/k3-syscon.h + esos ccu-spacemit-k3.c):
 *   syscon_mpmu        0xd4050000 + 0x1024  MPMU_ACGR:
 *       BIT(21) = pll1_d5_491p52 gate on (491.52MHz, parent of ruart_14)
 *   syscon_rcpu_sysctrl  0xc0880000 + 0x3C  RCPU_UART_NM_CLK_14M_CTRL:
 *       BIT(31) = ruart_14 src gate on; N/M left at factory default
 *       (num=1697 den=100 -> 491.52MHz*100/2/1697 = 14.48MHz, 1.8% off
 *       14.7456, within UART tolerance — same as ESOS)
 *   syscon_rcpu_uartctrl 0xc0881f00 + 0x00  RCPU1_UART0_CLK_RST:
 *       BIT(0) bus gate, BIT(1) core gate on,
 *       BIT(2) reset deassert (=0),
 *       mux[5:4] = 0 (ruart_14), div[18:8] left at default */
#define K3_RCPU_SYSCTRL_BASE   0xc0880000UL
#define K3_RCPU_UARTCTRL_BASE  0xc0881f00UL
#define K3_MPMU_BASE           0xd4050000UL
#define MPMU_ACGR              0x1024UL
#define RCPU_UART_NM_14M_CTRL  0x3CUL
#define RCPU_UART0_CLK_RST     0x00UL

static void k3_ruart_clk_init(void)
{
    volatile rt_uint32_t *nm, *clk, *mpmu;

    nm   = rt_ioremap((void *)K3_RCPU_SYSCTRL_BASE, 0x1000);
    clk  = rt_ioremap((void *)K3_RCPU_UARTCTRL_BASE, 0x100);
    mpmu = rt_ioremap((void *)K3_MPMU_BASE, 0x2000);
    if (!nm || !clk || !mpmu)
    {
        if (nm)
            rt_iounmap(nm);
        if (clk)
            rt_iounmap(clk);
        if (mpmu)
            rt_iounmap(mpmu);
        return;
    }

    mpmu[MPMU_ACGR / 4]          |= (1u << 21);     /* pll1_d5_491p52 gate */
    nm[RCPU_UART_NM_14M_CTRL / 4] |= (1u << 31);    /* ruart_14 src gate */
    clk[RCPU_UART0_CLK_RST / 4]   |= (1u << 0) | (1u << 1);   /* bus+core gate */
    clk[RCPU_UART0_CLK_RST / 4]   &= ~(1u << 2);    /* deassert reset */
    clk[RCPU_UART0_CLK_RST / 4]   &= ~(0x3u << 4);  /* mux = ruart_14 */

    rt_iounmap(nm);
    rt_iounmap(clk);
    rt_iounmap(mpmu);
}

/* ------------------------------------------------------------------ */
/* Per-instance state                                                  */
/* ------------------------------------------------------------------ */

struct k3_uart {
    struct rt_serial_device serial;
    void           *base;   /* virtual MMIO base */
    int             irq;
    rt_uint32_t     clk;    /* input clock in Hz */
};

#define serial_to_k3(s)  rt_container_of(s, struct k3_uart, serial)

rt_inline rt_uint32_t uart_rd(struct k3_uart *u, rt_uint32_t off)
{
    return HWREG32((rt_uint8_t *)u->base + off);
}

rt_inline void uart_wr(struct k3_uart *u, rt_uint32_t off, rt_uint32_t v)
{
    HWREG32((rt_uint8_t *)u->base + off) = v;
}

static void k3_uart_apply_pinmux(struct rt_ofw_node *np)
{
    void *pinctrl_base;
    rt_ssize_t length = 0;
    rt_uint32_t offset, value;
    const fdt32_t *cell = RT_NULL;
    struct rt_ofw_prop *prop;

    if (!np)
        return;

    prop = rt_ofw_get_prop(np, "spacemit,pinmux", &length);
    if (!prop || length <= 0)
        return;

    pinctrl_base = rt_ioremap((void *)K3_PINCTRL_BASE, K3_PINCTRL_SIZE);
    if (!pinctrl_base)
        return;

    while ((cell = rt_ofw_prop_next_u32(prop, cell, &offset)))
    {
        cell = rt_ofw_prop_next_u32(prop, cell, &value);
        if (!cell)
            break;

        if (offset + sizeof(rt_uint32_t) <= K3_PINCTRL_SIZE)
            HWREG32((rt_uint8_t *)pinctrl_base + offset) = value;
    }

    rt_iounmap(pinctrl_base);
}

/* ------------------------------------------------------------------ */
/* Hardware programming                                                */
/* ------------------------------------------------------------------ */

static void k3_uart_hw_init(struct k3_uart *u, rt_uint32_t baud,
                            rt_uint8_t data_bits, rt_uint8_t stop_bits,
                            rt_uint8_t parity)
{
    rt_uint32_t divisor;
    rt_uint8_t  lcr = 0;

    switch (data_bits) {
    case DATA_BITS_5: lcr |= LCR_WLS_5; break;
    case DATA_BITS_6: lcr |= LCR_WLS_6; break;
    case DATA_BITS_7: lcr |= LCR_WLS_7; break;
    default:          lcr |= LCR_WLS_8; break;
    }
    if (stop_bits == STOP_BITS_2) lcr |= LCR_STB;
    if (parity == PARITY_ODD)  lcr |= LCR_PEN;
    if (parity == PARITY_EVEN) lcr |= LCR_PEN | LCR_EPS;

    uart_wr(u, OFF_LCR, LCR_DLAB);
    divisor = (u->clk + baud * 8) / (baud * 16);
    uart_wr(u, OFF_DLL, divisor & 0xffu);
    uart_wr(u, OFF_DLH, (divisor >> 8) & 0xffu);
    uart_wr(u, OFF_LCR, lcr);
}

/* ------------------------------------------------------------------ */
/* rt_uart_ops                                                         */
/* ------------------------------------------------------------------ */

static rt_err_t k3_configure(struct rt_serial_device *serial,
                              struct serial_configure *cfg)
{
    struct k3_uart *u = serial_to_k3(serial);
    k3_uart_hw_init(u, cfg->baud_rate, cfg->data_bits,
                    cfg->stop_bits, cfg->parity);
    return RT_EOK;
}

static rt_err_t k3_control(struct rt_serial_device *serial, int cmd, void *arg)
{
    struct k3_uart *u = serial_to_k3(serial);

    switch (cmd) {
    case RT_DEVICE_CTRL_CLR_INT:
        uart_wr(u, OFF_IER, uart_rd(u, OFF_IER) & ~IER_RDA);
        rt_pic_irq_disable(u->irq);
        break;
    case RT_DEVICE_CTRL_SET_INT:
        uart_wr(u, OFF_IER, uart_rd(u, OFF_IER) | IER_RDA);
        rt_pic_irq_enable(u->irq);
        break;
    case RT_DEVICE_CTRL_CONFIG:
        uart_wr(u, OFF_IER, uart_rd(u, OFF_IER) | IER_RDA);
        rt_pic_irq_enable(u->irq);
        break;
    }
    return RT_EOK;
}

static int k3_putc(struct rt_serial_device *serial, char c)
{
    struct k3_uart *u = serial_to_k3(serial);
    rt_base_t level = rt_hw_interrupt_disable();   /* serialize output */
    if (c == '\0')
    {
        /* skip NUL bytes (ulog buffer 0x00 padding) */
        rt_hw_interrupt_enable(level);
        return 1;
    }
    while (!(uart_rd(u, OFF_LSR) & LSR_THRE))
        ;
    if (c == '\n')
    {
        /* expand \n to \r\n so terminals don't misalign lines */
        while (!(uart_rd(u, OFF_LSR) & LSR_THRE))
            ;
        uart_wr(u, OFF_THR, '\r');
    }
    uart_wr(u, OFF_THR, (rt_uint8_t)c);
    rt_hw_interrupt_enable(level);
    return 1;
}

static int k3_getc(struct rt_serial_device *serial)
{
    struct k3_uart *u = serial_to_k3(serial);
    if (uart_rd(u, OFF_LSR) & LSR_DR)
        return (int)(uart_rd(u, OFF_RBR) & 0xffu);
    return -1;
}

static const struct rt_uart_ops k3_uart_ops = {
    .configure    = k3_configure,
    .control      = k3_control,
    .putc         = k3_putc,
    .getc         = k3_getc,
    .dma_transmit = RT_NULL,
};

/* ------------------------------------------------------------------ */
/* ISR                                                                 */
/* ------------------------------------------------------------------ */

static void k3_uart_isr(int irqno, void *param)
{
    struct rt_serial_device *serial = (struct rt_serial_device *)param;
    struct k3_uart *u = serial_to_k3(serial);

    /* Standard 8250 ISR: read IIR to find the interrupt source. Only
     * report RX_IND when receive data is actually available — otherwise
     * an empty RBR read yields 0x00 garbage that finsh echoes back. */
    while (!(uart_rd(u, OFF_IIR) & 0x1))   /* IIR bit0=0: interrupt pending */
    {
        rt_uint32_t iir = uart_rd(u, OFF_IIR);
        switch ((iir >> 1) & 0x7)
        {
        case 0x2:   /* receiver data available */
        case 0x6:   /* receiver line status (may carry data too) */
            uart_rd(u, OFF_LSR);   /* clear line status errors */
            rt_hw_serial_isr(serial, RT_SERIAL_EVENT_RX_IND);
            break;
        default:    /* THR empty / char timeout / other: ignore */
            break;
        }
    }
}

/* ------------------------------------------------------------------ */
/* DM platform driver probe / remove                                   */
/* ------------------------------------------------------------------ */

static rt_err_t k3_uart_probe(struct rt_platform_device *pdev)
{
    rt_err_t err;
    const char *name;
    char isr_name[RT_NAME_MAX];
    struct rt_device *dev = &pdev->parent;
    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
    struct rt_ofw_node *np = dev->ofw_node;
    rt_uint32_t clk_freq = DEFAULT_CLK_RATE;

    struct k3_uart *u = rt_calloc(1, sizeof(*u));
    if (!u)
        return -RT_ENOMEM;

    u->base = rt_dm_dev_iomap(dev, 0);
    if (!u->base) {
        err = -RT_EIO;
        goto _free;
    }

    u->irq = rt_ofw_get_irq(np, 0);
    if (u->irq < 0) {
        err = u->irq;
        goto _unmap;
    }

    if (np)
        rt_ofw_prop_read_u32(np, "clock-frequency", &clk_freq);
    u->clk = clk_freq;

    k3_ruart_clk_init();          /* RCPU uart: enable clock, release reset */
    k3_uart_apply_pinmux(np);

    uart_wr(u, OFF_FCR, FCR_ENABLE | FCR_CLR_RX | FCR_CLR_TX);
    uart_wr(u, OFF_IER, IER_UUE);
    uart_wr(u, OFF_MCR, MCR_OUT2);
    k3_uart_hw_init(u, config.baud_rate, config.data_bits,
                    config.stop_bits, config.parity);

    u->serial.ops    = &k3_uart_ops;
    u->serial.config = config;

    rt_dm_dev_bind_fwdata(&u->serial.parent, np, &u->serial);
    dev->user_data = u;

    serial_dev_set_name(&u->serial);
    name = rt_dm_dev_get_name(&u->serial.parent);

    rt_hw_serial_register(&u->serial, name,
                          RT_DEVICE_FLAG_RDWR | RT_DEVICE_FLAG_INT_RX, u);

    rt_snprintf(isr_name, RT_NAME_MAX, "%s-k3uart", name);
    rt_pic_attach_irq(u->irq, k3_uart_isr, &u->serial, isr_name, RT_IRQ_F_NONE);

    return RT_EOK;

_unmap:
    rt_iounmap(u->base);
_free:
    rt_free(u);
    return err;
}

static rt_err_t k3_uart_remove(struct rt_platform_device *pdev)
{
    struct rt_device *dev = &pdev->parent;
    struct k3_uart *u = dev->user_data;

    rt_dm_dev_unbind_fwdata(dev, RT_NULL);
    rt_pic_irq_disable(u->irq);
    rt_pic_detach_irq(u->irq, u);
    rt_device_unregister(&u->serial.parent);
    rt_iounmap(u->base);
    rt_free(u);
    return RT_EOK;
}

/* ------------------------------------------------------------------ */
/* OFW compatible table and driver registration                        */
/* ------------------------------------------------------------------ */

static const struct rt_ofw_node_id k3_uart_ids[] = {
    { .compatible = "spacemit,k1-uart" },
    { .compatible = "intel,xscale-uart" },
    { /* sentinel */ }
};

static struct rt_platform_driver k3_uart_driver = {
    .name = "uart-k3",
    .ids  = k3_uart_ids,
    .probe  = k3_uart_probe,
    .remove = k3_uart_remove,
};

static int k3_uart_driver_register(void)
{
    rt_platform_driver_register(&k3_uart_driver);

    return 0;
}
INIT_SUBSYS_EXPORT(k3_uart_driver_register);
