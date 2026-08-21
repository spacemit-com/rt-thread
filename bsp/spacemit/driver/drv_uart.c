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
    while (!(uart_rd(u, OFF_LSR) & LSR_THRE))
        ;
    uart_wr(u, OFF_THR, (rt_uint8_t)c);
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
    rt_hw_serial_isr((struct rt_serial_device *)param, RT_SERIAL_EVENT_RX_IND);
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
