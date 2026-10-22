// SPDX-License-Identifier: Apache-2.0
/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SpacemiT K3 UART driver — OFW / DM platform driver model.
 *
 * Compatible string: "spacemit,k3-uart".
 *
 * Hardware: PXA/DW 16550-compatible UART, reg-shift=2 (4-byte aligned
 * registers), 32-bit I/O width. Clocks, reset and pin configuration are
 * supplied by the device tree and managed through the driver frameworks.
 */

#include <rthw.h>
#include <rtdevice.h>
#include <rtthread.h>
#include <ioremap.h>
#include <encoding.h>
#include "drv_uart.h"

#include <drivers/clk.h>
#include <drivers/reset.h>
#include <drivers/dev_pin.h>
#include <drivers/ofw.h>
#include <drivers/pic.h>
#include <drivers/ofw_irq.h>
#include <drivers/platform.h>
#include <drivers/core/dm.h>
#include <drivers/serial_dm.h>

#define DBG_TAG "uart.k3"
#define DBG_LVL DBG_ERROR
#include <rtdbg.h>

rt_inline rt_uint32_t uart_rd(struct k3_uart *u, rt_uint32_t off)
{
	return HWREG32((rt_uint8_t *)u->base + off);
}

rt_inline void uart_wr(struct k3_uart *u, rt_uint32_t off, rt_uint32_t v)
{
	HWREG32((rt_uint8_t *)u->base + off) = v;
}

static void k3_uart_release_resources(struct k3_uart *u)
{
	unsigned int i;

	while (u->clocks_enabled)
		rt_clk_disable_unprepare(u->clocks[--u->clocks_enabled]);

	if (u->reset) {
		rt_reset_control_put(u->reset);
		u->reset = RT_NULL;
	}

	for (i = 0; i < RT_ARRAY_SIZE(u->clocks); i++) {
		if (u->clocks[i]) {
			rt_clk_put(u->clocks[i]);
			u->clocks[i] = RT_NULL;
		}
	}
}

static rt_err_t k3_uart_init_resources(struct rt_device *dev, struct k3_uart *u)
{
	static const char *const names[] = { "gate", "bus", "core" };
	rt_err_t err;
	rt_ubase_t rate;
	unsigned int i;

	/*
	 * The platform bus attempts this state but ignores errors. Check it here
	 * so probe does not silently rely on the bootloader's pin configuration.
	 */
	err = rt_pin_ctrl_confs_apply_by_name(dev, "default");
	if (err)
		return err;

	for (i = 0; i < RT_ARRAY_SIZE(names); i++) {
		struct rt_clk *clk = rt_clk_get_by_name(dev, names[i]);

		if (rt_is_err_or_null(clk)) {
			err = clk ? rt_ptr_err(clk) : -RT_EIO;
			goto _release;
		}

		u->clocks[i] = clk;
	}

	u->reset = rt_reset_control_get_by_index(dev, 0);
	if (rt_is_err_or_null(u->reset)) {
		err = u->reset ? rt_ptr_err(u->reset) : -RT_EIO;
		u->reset = RT_NULL;
		goto _release;
	}

	/* A provider/transport that is not ready must fail probe explicitly. */
	for (i = 0; i < RT_ARRAY_SIZE(u->clocks); i++) {
		err = rt_clk_prepare_enable(u->clocks[i]);
		if (err)
			goto _release;

		u->clocks_enabled++;
	}

	err = rt_reset_control_deassert(u->reset);
	if (err)
		goto _release;

	rate = rt_clk_get_rate(u->clocks[2]);
	if (!rate || rate > (rt_uint32_t)~0U) {
		err = -RT_EINVAL;
		goto _release;
	}

	u->clk = (rt_uint32_t)rate;

	return RT_EOK;

_release:
	k3_uart_release_resources(u);
	return err;
}

/* ------------------------------------------------------------------ */
/* Hardware programming                                                */
/* ------------------------------------------------------------------ */

static void k3_uart_hw_init(struct k3_uart *u, rt_uint32_t baud,
			    rt_uint8_t data_bits, rt_uint8_t stop_bits,
			    rt_uint8_t parity)
{
	rt_uint32_t divisor;
	rt_uint8_t lcr = 0;

	switch (data_bits) {
	case DATA_BITS_5:
		lcr |= LCR_WLS_5;
		break;
	case DATA_BITS_6:
		lcr |= LCR_WLS_6;
		break;
	case DATA_BITS_7:
		lcr |= LCR_WLS_7;
		break;
	default:
		lcr |= LCR_WLS_8;
		break;
	}

	if (stop_bits == STOP_BITS_2)
		lcr |= LCR_STB;

	if (parity == PARITY_ODD)
		lcr |= LCR_PEN;
	if (parity == PARITY_EVEN)
		lcr |= LCR_PEN | LCR_EPS;

	uart_wr(u, OFF_LCR, LCR_DLAB);
	divisor = ((rt_uint64_t)u->clk + (rt_uint64_t)baud * 8) /
		  ((rt_uint64_t)baud * 16);
	uart_wr(u, OFF_DLL, divisor & 0xffu);
	uart_wr(u, OFF_DLH, (divisor >> 8) & 0xffu);
	uart_wr(u, OFF_LCR, lcr);

	u->baud_rate = baud;
	u->actual_baud = divisor ? u->clk / (16 * divisor) : 0;
}

/* ------------------------------------------------------------------ */
/* rt_uart_ops                                                         */
/* ------------------------------------------------------------------ */

static rt_err_t k3_configure(struct rt_serial_device *serial,
			     struct serial_configure *cfg)
{
	struct k3_uart *u = serial_to_k3(serial);
	rt_uint64_t divisor;

	if (!cfg->baud_rate)
		return -RT_EINVAL;

	if (cfg->flowcontrol == RT_SERIAL_FLOWCONTROL_CTSRTS &&
	    !u->auto_flow_control) {
		return -RT_EINVAL;
	}

	divisor = ((rt_uint64_t)u->clk + (rt_uint64_t)cfg->baud_rate * 8) /
		  ((rt_uint64_t)cfg->baud_rate * 16);
	if (!divisor || divisor > 0xffff)
		return -RT_EINVAL;

	{
		rt_base_t level = rt_hw_interrupt_disable();
		rt_uint32_t mcr = uart_rd(u, OFF_MCR) & ~(MCR_AFE | MCR_RTS);

		/*
		 * Linux 8250: auto-flow-control capability + CRTSCTS => MCR.AFE.
		 * RTS must also be asserted to allow automatic receive flow control.
		 */
		if (cfg->flowcontrol == RT_SERIAL_FLOWCONTROL_CTSRTS)
			mcr |= MCR_AFE | MCR_RTS;

		k3_uart_hw_init(u, cfg->baud_rate, cfg->data_bits,
				cfg->stop_bits, cfg->parity);
		uart_wr(u, OFF_MCR, mcr);
		rt_hw_interrupt_enable(level);
	}

	return RT_EOK;
}

static rt_err_t k3_control(struct rt_serial_device *serial, int cmd, void *arg)
{
	struct k3_uart *u = serial_to_k3(serial);

	switch (cmd) {
	case K3_UART_CTRL_GET_INFO: {
		struct k3_uart_info *info = arg;

		if (!info)
			return -RT_EINVAL;

		info->address = u->address;
		info->clock_rate = u->clk;
		info->baud_rate = u->baud_rate;
		info->actual_baud = u->actual_baud;
		info->irq = u->irq;
		info->irq_count = u->irq_count;
		info->rx_errors = u->rx_errors;
		info->auto_flow_control = u->auto_flow_control;

		info->mcr = uart_rd(u, OFF_MCR);
		info->msr = uart_rd(u, OFF_MSR);
		info->lsr = uart_rd(u, OFF_LSR);
		break;
	}
	case RT_DEVICE_CTRL_CLR_INT:
		uart_wr(u, OFF_IER, uart_rd(u, OFF_IER) & ~IER_RDA);
		rt_pic_irq_disable(u->irq);
		break;
	case RT_DEVICE_CTRL_SET_INT:
		rt_pic_irq_enable(u->irq);
		uart_wr(u, OFF_IER, uart_rd(u, OFF_IER) | IER_RDA);
		break;
	case RT_DEVICE_CTRL_CONFIG:
		rt_pic_irq_enable(u->irq);
		uart_wr(u, OFF_IER, uart_rd(u, OFF_IER) | IER_RDA);
		break;
	default:
		return -RT_ENOSYS;
	}

	return RT_EOK;
}

static int k3_putc(struct rt_serial_device *serial, char c)
{
	struct k3_uart *u = serial_to_k3(serial);
	rt_uint64_t start = rdtime();

	/*
	 * CTS may hold TX indefinitely. Keep IRQs enabled between attempts so
	 * clock proxy, RX and the scheduler can run while a thread waits.
	 */
	for (;;) {
		rt_base_t level = rt_hw_interrupt_disable();

		if (uart_rd(u, OFF_LSR) & LSR_THRE) {
			/* Stream newline conversion is handled by the serial framework. */
			uart_wr(u, OFF_THR, (rt_uint8_t)c);
			rt_hw_interrupt_enable(level);
			return 1;
		}

		rt_hw_interrupt_enable(level);

		if (rdtime() - start >= CLOCK_TIMER_FREQ / 10)
			return -1;
	}
}

static int k3_getc(struct rt_serial_device *serial)
{
	struct k3_uart *u = serial_to_k3(serial);

	if (uart_rd(u, OFF_LSR) & LSR_DR)
		return (int)(uart_rd(u, OFF_RBR) & 0xffu);

	return -1;
}

static const struct rt_uart_ops k3_uart_ops = {
	.configure = k3_configure,
	.control = k3_control,
	.putc = k3_putc,
	.getc = k3_getc,
	.dma_transmit = RT_NULL,
};

/* ------------------------------------------------------------------ */
/* ISR                                                                 */
/* ------------------------------------------------------------------ */

static void k3_uart_isr(int irqno, void *param)
{
	struct rt_serial_device *serial = (struct rt_serial_device *)param;
	struct k3_uart *u = serial_to_k3(serial);
	unsigned int budget = 64;

	u->irq_count++;

	/*
	 * Standard 8250 ISR: read IIR to find the interrupt source. Only
	 * report RX_IND when receive data is actually available — otherwise
	 * an empty RBR read yields 0x00 garbage that finsh echoes back.
	 */
	/* Bound service time even for an unexpected source. */
	while (budget--) {
		rt_uint32_t iir = uart_rd(u, OFF_IIR);

		if (iir & 1)
			break;

		switch ((iir >> 1) & 0x7) {
		case 0x2: /* receiver data available */
		case 0x3: /* receiver line status */
		case 0x6: /* receiver timeout */
			if (uart_rd(u, OFF_LSR) & 0x1e)
				u->rx_errors++;

			rt_hw_serial_isr(serial, RT_SERIAL_EVENT_RX_IND);
			break;
		case 0x0: /* reading MSR clears a modem-status interrupt */
			uart_rd(u, OFF_MSR);
			break;
		default:
			return;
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

	struct k3_uart *u = rt_calloc(1, sizeof(*u));

	if (!u)
		return -RT_ENOMEM;

	u->auto_flow_control = rt_ofw_prop_read_bool(np, "auto-flow-control");
	err = rt_dm_dev_get_address(dev, 0, &u->address, RT_NULL);
	if (err)
		goto _free;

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

	err = k3_uart_init_resources(dev, u);
	if (err) {
		LOG_E("%s pinctrl/clock/reset setup failed: %d",
		      rt_ofw_node_name(np), err);
		goto _unmap;
	}

	/* External UART; applications enable RTS/CTS through serial_configure. */
	uart_wr(u, OFF_MCR, MCR_OUT2);
	uart_wr(u, OFF_FCR, FCR_ENABLE | FCR_CLR_RX | FCR_CLR_TX);
	uart_wr(u, OFF_IER, IER_UUE);
	k3_uart_hw_init(u, config.baud_rate, config.data_bits, config.stop_bits,
			config.parity);

	u->serial.ops = &k3_uart_ops;
	u->serial.config = config;

	rt_dm_dev_bind_fwdata(&u->serial.parent, np, &u->serial);
	dev->user_data = u;

	serial_dev_set_name(&u->serial);
	name = rt_dm_dev_get_name(&u->serial.parent);

	err = rt_hw_serial_register(&u->serial, name,
				    RT_DEVICE_FLAG_RDWR | RT_DEVICE_FLAG_INT_RX,
				    u);
	if (err)
		goto _unbind;

	rt_snprintf(isr_name, RT_NAME_MAX, "%s-k3uart", name);
	err = rt_pic_attach_irq(u->irq, k3_uart_isr, &u->serial, isr_name,
				RT_IRQ_F_NONE);
	if (err) {
		rt_device_unregister(&u->serial.parent);
		goto _unbind;
	}

	return RT_EOK;

_unbind:
	rt_dm_dev_unbind_fwdata(&u->serial.parent, RT_NULL);
	dev->user_data = RT_NULL;

	k3_uart_release_resources(u);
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

	uart_wr(u, OFF_IER, 0);
	rt_pic_irq_disable(u->irq);
	rt_pic_detach_irq(u->irq, &u->serial);

	rt_device_unregister(&u->serial.parent);
	rt_dm_dev_unbind_fwdata(&u->serial.parent, RT_NULL);
	dev->user_data = RT_NULL;

	k3_uart_release_resources(u);
	rt_iounmap(u->base);
	rt_free(u);

	return RT_EOK;
}

/* ------------------------------------------------------------------ */
/* OFW compatible table and driver registration                        */
/* ------------------------------------------------------------------ */

static const struct rt_ofw_node_id k3_uart_ids[] = {
	{ .compatible = "spacemit,k3-uart" },
	{ /* sentinel */ }
};

static struct rt_platform_driver k3_uart_driver = {
	.name = "uart-k3",
	.ids = k3_uart_ids,
	.probe = k3_uart_probe,
	.remove = k3_uart_remove,
};

static int k3_uart_driver_register(void)
{
	rt_err_t err;

	err = rt_platform_driver_register(&k3_uart_driver);
	if (err)
		return err;

#if defined(RT_USING_CONSOLE) && defined(RT_USING_DEVICE)
	/* Board init ran before this UART existed; bind it before TTY/finsh init. */
	err = rt_ofw_console_setup();
	if (err)
		return err;
#endif

	return RT_EOK;
}
INIT_DEVICE_EXPORT(k3_uart_driver_register);
