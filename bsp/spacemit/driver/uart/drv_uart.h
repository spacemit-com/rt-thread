/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SpacemiT K3 UART driver header (OFW platform driver model).
 *
 * Hardware parameters come from OFW/DM. This header also exposes read-only
 * UART diagnostics through the device control interface.
 */

#ifndef __DRV_UART_H__
#define __DRV_UART_H__

#include <rtdevice.h>

/* ------------------------------------------------------------------ */
/* Register layout (reg-shift = 2 → stride = 4 bytes)                */
/* ------------------------------------------------------------------ */

#define OFF_RBR 0x00u /* Receive Buffer           (DLAB=0, read)  */
#define OFF_THR 0x00u /* Transmit Holding         (DLAB=0, write) */
#define OFF_DLL 0x00u /* Divisor Latch Low        (DLAB=1)        */
#define OFF_IER 0x04u /* Interrupt Enable                          */
#define OFF_DLH 0x04u /* Divisor Latch High       (DLAB=1)        */
#define OFF_IIR 0x08u /* Interrupt Identification (read)           */
#define OFF_FCR 0x08u /* FIFO Control             (write)          */
#define OFF_LCR 0x0Cu /* Line Control                              */
#define OFF_MCR 0x10u /* Modem Control                             */
#define OFF_LSR 0x14u /* Line Status                               */
#define OFF_MSR 0x18u /* Modem Status                              */

/* IER */
#define IER_RDA (1u << 0) /* Received Data Available  */
#define IER_THRE (1u << 1) /* TX Holding Register Empty */
#define IER_UUE (1u << 6) /* UART Unit Enable (PXA)   */

/* FCR */
#define FCR_ENABLE (1u << 0)
#define FCR_CLR_RX (1u << 1)
#define FCR_CLR_TX (1u << 2)

/* LCR */
#define LCR_WLS_5 0x00u
#define LCR_WLS_6 0x01u
#define LCR_WLS_7 0x02u
#define LCR_WLS_8 0x03u
#define LCR_STB (1u << 2)
#define LCR_PEN (1u << 3)
#define LCR_EPS (1u << 4)
#define LCR_DLAB (1u << 7)

/* MCR */
#define MCR_OUT2 (1u << 3)
#define MCR_RTS (1u << 1)
#define MCR_AFE (1u << 5) /* automatic RTS/CTS flow control */

/* LSR */
#define LSR_DR (1u << 0) /* Data Ready         */
#define LSR_THRE (1u << 5) /* TX Holding Empty   */

/* ------------------------------------------------------------------ */
/* Per-instance state                                                  */
/* ------------------------------------------------------------------ */

struct k3_uart {
	struct rt_serial_device serial;
	void *base; /* virtual MMIO base */
	int irq;
	rt_uint32_t clk; /* core clock rate in Hz */
	struct rt_clk *clocks[3]; /* gate, bus, core; enabled in this order */
	unsigned int clocks_enabled;
	struct rt_reset_control *reset;
	rt_uint64_t address;
	rt_bool_t auto_flow_control;
	volatile rt_uint32_t irq_count;
	volatile rt_uint32_t rx_errors;
	rt_uint32_t baud_rate;
	rt_uint32_t actual_baud;
};

#define serial_to_k3(s) rt_container_of(s, struct k3_uart, serial)

/* UART status interface, available independently of diagnostic tools. */
#define K3_UART_CTRL_GET_INFO (RT_DEVICE_CTRL_BASE(Char) + 0x80)
struct k3_uart_info {
	rt_uint64_t address;
	rt_uint32_t clock_rate;
	rt_uint32_t baud_rate;
	rt_uint32_t actual_baud;
	rt_uint32_t irq_count;
	rt_uint32_t rx_errors;
	int irq;
	rt_bool_t auto_flow_control;
	rt_uint32_t mcr;
	rt_uint32_t msr;
	rt_uint32_t lsr;
};

/* Legacy init function stub for non-OFW builds (not used on K3) */
#ifndef RT_USING_OFW
static inline void rt_hw_uart_init(void)
{ /* OFW-only BSP */
}
#endif

#endif /* __DRV_UART_H__ */
