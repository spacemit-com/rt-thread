/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Copyright (c) 2022-2025, SpacemiT
 *
 * SpacemiT K3 I2C controller register definitions and driver state.
 *
 * The register layout and the field names are the ones used by the ESOS
 * driver (esos/bsp/spacemit/drivers/i2c/i2c-k1.h); this file only drops
 * the FIFO/DMA/debugfs and high-speed (Hs) parts.
 */

#ifndef __I2C_K3_H__
#define __I2C_K3_H__

#include <rtthread.h>
#include <rtdevice.h>
#include <drivers/clk.h>
#include <drivers/reset.h>

/* ESOS defines BIT() the same way; keep the definition local to the driver. */
#ifndef BIT
#define BIT(x)			(1u << (x))
#endif

/* spacemit i2c registers */
enum {
	REG_CR		= 0x0,		/* Control Register */
	REG_SR		= 0x4,		/* Status Register */
	REG_SAR		= 0x8,		/* Slave Address Register */
	REG_DBR		= 0xc,		/* Data Buffer Register */
	REG_LCR		= 0x10,		/* Load Count Register */
	REG_WCR		= 0x14,		/* Wait Count Register */
	REG_RST_CYC	= 0x18,		/* Bus reset cycle counter */
	REG_BMR		= 0x1c,		/* Bus monitor register */
	REG_WFIFO	= 0x20,		/* Write FIFO Register */
	REG_WFIFO_WPTR	= 0x24,		/* Write FIFO Write Pointer Register */
	REG_WFIFO_RPTR	= 0x28,		/* Write FIFO Read Pointer Register */
	REG_RFIFO	= 0x2c,		/* Read FIFO Register */
	REG_RFIFO_WPTR	= 0x30,		/* Read FIFO Write Pointer Register */
	REG_RFIFO_RPTR	= 0x34,		/* Read FIFO Read Pointer Register */
};

/* register REG_CR fields */
enum {
	CR_START	= BIT(0),	/* start bit */
	CR_STOP		= BIT(1),	/* stop bit */
	CR_ACKNAK	= BIT(2),	/* send ACK(0) or NAK(1) */
	CR_TB		= BIT(3),	/* transfer byte bit */
	CR_TXBEGIN	= BIT(4),	/* transaction begin */
	CR_FIFOEN	= BIT(5),	/* enable FIFO mode */
	CR_DMAEN	= BIT(7),	/* enable DMA for TX and RX FIFOs */
	CR_MODE_FAST	= BIT(8),	/* bus mode (master operation) */
	CR_UR		= BIT(10),	/* unit reset */
	CR_RSTREQ	= BIT(11),	/* i2c bus reset request */
	CR_MA		= BIT(12),	/* master abort */
	CR_SCLE		= BIT(13),	/* master clock enable */
	CR_IUE		= BIT(14),	/* unit enable */
	CR_ALDIE	= BIT(18),	/* enable arbitration interrupt */
	CR_DTEIE	= BIT(19),	/* enable tx interrupts */
	CR_DRFIE	= BIT(20),	/* enable rx interrupts */
	CR_GCD		= BIT(21),	/* general call disable */
	CR_BEIE		= BIT(22),	/* enable bus error ints */
	CR_SADIE	= BIT(23),	/* slave address detected int enable */
	CR_SSDIE	= BIT(24),	/* slave STOP detected int enable */
	CR_MSDIE	= BIT(25),	/* master STOP detected int enable */
	CR_MSDE		= BIT(26),	/* master STOP detected enable */
	CR_TXDONEIE	= BIT(27),	/* transaction done int enable */
	CR_TXEIE	= BIT(28),	/* transmit FIFO empty int enable */
	CR_RXHFIE	= BIT(29),	/* receive FIFO half-full int enable */
	CR_RXFIE	= BIT(30),	/* receive FIFO full int enable */
	CR_RXOVIE	= BIT(31),	/* receive FIFO overrun int enable */
};

/* register REG_SR fields */
enum {
	SR_RWM		= BIT(13),	/* read/write mode */
	SR_ACKNAK	= BIT(14),	/* ACK/NACK status */
	SR_UB		= BIT(15),	/* unit busy */
	SR_IBB		= BIT(16),	/* i2c bus busy */
	SR_EBB		= BIT(17),	/* early bus busy */
	SR_ALD		= BIT(18),	/* arbitration loss detected */
	SR_ITE		= BIT(19),	/* tx buffer empty */
	SR_IRF		= BIT(20),	/* rx buffer full */
	SR_GCAD		= BIT(21),	/* general call address detected */
	SR_BED		= BIT(22),	/* bus error no ACK/NAK */
	SR_SAD		= BIT(23),	/* slave address detected */
	SR_SSD		= BIT(24),	/* slave stop detected */
	SR_MSD		= BIT(26),	/* master stop detected */
	SR_TXDONE	= BIT(27),	/* transaction done */
	SR_TXE		= BIT(28),	/* tx FIFO empty */
	SR_RXHF		= BIT(29),	/* rx FIFO half-full */
	SR_RXF		= BIT(30),	/* rx FIFO full */
	SR_RXOV		= BIT(31),	/* RX FIFO overrun */
};

/* register REG_LCR fields */
enum {
	LCR_SLV		= 0x000001ff,	/* SLV: bit[8:0] */
	LCR_FLV		= 0x0003fe00,	/* FLV: bit[17:9] */
	LCR_SLV_SHIFT	= 0,
	LCR_FLV_SHIFT	= 9,
	LCR_SLV_MAX	= 0x000001ff,
	LCR_FLV_MAX	= 0x000001ff,
};

/*
 * Bus speed limits, same as the Linux i2c-k1 driver. High-speed (Hs)
 * mode is not supported.
 */
#define SPACEMIT_I2C_MAX_STANDARD_MODE_FREQ	100000	/* Hz */
#define SPACEMIT_I2C_MAX_FAST_MODE_FREQ		400000	/* Hz */

/* register REG_RST_CYC fields */
enum {
	RCR_SDA_GLITCH_NOFIX	= BIT(7),	/* bypass the SDA glitch fix */
};

/* Required by I2C IP for correct SCL timing */
#define SPACEMIT_I2C_WCR_INIT_VALUE	0x0000142a

/* register REG_BMR fields */
enum {
	BMR_SDA		= BIT(0),	/* SDA line level */
	BMR_SCL		= BIT(1),	/* SCL line level */
};

/* status register init value */
enum {
	SPACEMIT_I2C_INT_STATUS_MASK	= 0xfffc0000,	/* SR bits[31:18] */
	SPACEMIT_I2C_INT_CTRL_MASK	= (CR_ALDIE | CR_DTEIE | CR_DRFIE |
					CR_BEIE | CR_TXDONEIE | CR_TXEIE |
					CR_RXHFIE | CR_RXFIE | CR_RXOVIE |
					CR_MSDIE),
};

/* i2c transfer mode */
enum spacemit_i2c_xfer_mode {
	SPACEMIT_I2C_MODE_INTERRUPT,
	SPACEMIT_I2C_MODE_FIFO,
	SPACEMIT_I2C_MODE_INVALID,
};

/* i2c transfer phase during transaction */
enum spacemit_i2c_xfer_phase {
	SPACEMIT_I2C_XFER_SLAVE_ADDR,
	SPACEMIT_I2C_XFER_BODY,
	SPACEMIT_I2C_XFER_IDLE,
};

#ifndef RT_I2C_M_RECV_LEN
#define RT_I2C_M_RECV_LEN		0x0400
#endif

/* i2c bus recover timeout: us */
#define SPACEMIT_I2C_BUS_RECOVER_TIMEOUT	100000
#define SPACEMIT_I2C_BUS_RESET_CLK_CNT_MAX	9

#define SPACEMIT_I2C_SMBUS_BLOCK_MAX		32

/* i2c-spacemit driver's main struct */
struct spacemit_i2c_dev {
	struct rt_i2c_bus_device dev;
	struct rt_ofw_node *np;
	char name[RT_NAME_MAX];

	/* virtual base address mapped for register */
	void *mapbase;
	rt_int32_t irq;

	/*
	 * Function clock, APB bus clock and reset, obtained through the CRU
	 * proxy in probe() and kept enabled for the lifetime of the device.
	 */
	struct rt_clk *clk;
	struct rt_clk *bus_clk;
	struct rt_reset_control *rst;

	struct rt_i2c_msg *msgs;
	rt_int32_t num;

	/* i2c speed mode selection */
	rt_bool_t fast_mode;

	rt_uint32_t clk_rate;		/* scl clk frequency */
	rt_uint32_t i2c_lcr;		/* scl timing, rewritten after reset */

	rt_bool_t intr_enable;

	/* slave address with read/write flag */
	rt_uint32_t slave_addr_rw;

	struct rt_i2c_msg *cur_msg;
	rt_int32_t msg_idx;
	rt_uint8_t *msg_buf;
	rt_bool_t is_rx;
	rt_uint32_t rx_cnt;
	rt_uint32_t tx_cnt;

	struct rt_completion complete;
	rt_uint32_t timeout;
	enum spacemit_i2c_xfer_mode xfer_mode;
	enum spacemit_i2c_xfer_phase phase;
	rt_uint32_t i2c_ctrl_reg_value;
	rt_uint32_t i2c_status;
	rt_uint32_t i2c_err;

	/* Controls whether to bypass the controller's SDA glitch fix logic. */
	rt_bool_t sda_glitch_nofix;
};

#endif /* __I2C_K3_H__ */
