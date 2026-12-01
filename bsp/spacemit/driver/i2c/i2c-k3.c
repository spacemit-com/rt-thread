// SPDX-License-Identifier: Apache-2.0
/*
 * Copyright (c) 2022-2025, SpacemiT
 *
 * SpacemiT K3 I2C controller - RT-Thread DM/OFW driver for the
 * AP-domain TWSI block (i2c0..i2c8, 0xd4010800 and above).
 */

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <ioremap.h>

#include <drivers/ofw.h>
#include <drivers/ofw_irq.h>
#include <drivers/platform.h>
#include <drivers/core/dm.h>
#include <drivers/pic.h>
#include <drivers/dev_pin.h>
#include <drivers/dev_i2c.h>
#include <drivers/clk.h>
#include <drivers/reset.h>
#include <drivers/misc.h>

#include "i2c-k3.h"

#define DBG_TAG "i2c.k3"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

static struct spacemit_i2c_dev *to_spacemit_i2c_dev(struct rt_i2c_bus_device *dev)
{
	return rt_container_of(dev, struct spacemit_i2c_dev, dev);
}

static rt_uint32_t spacemit_i2c_read_reg(struct spacemit_i2c_dev *i2c,
					 rt_uint32_t reg)
{
	return HWREG32((rt_uint8_t *)i2c->mapbase + reg);
}

static void spacemit_i2c_write_reg(struct spacemit_i2c_dev *i2c,
				   rt_uint32_t reg, rt_uint32_t val)
{
	HWREG32((rt_uint8_t *)i2c->mapbase + reg) = val;
}

static void spacemit_i2c_enable(struct spacemit_i2c_dev *i2c)
{
	spacemit_i2c_write_reg(i2c, REG_CR,
			       spacemit_i2c_read_reg(i2c, REG_CR) | CR_IUE);
}

static void spacemit_i2c_disable(struct spacemit_i2c_dev *i2c)
{
	i2c->i2c_ctrl_reg_value =
		spacemit_i2c_read_reg(i2c, REG_CR) & ~CR_IUE;
	spacemit_i2c_write_reg(i2c, REG_CR, i2c->i2c_ctrl_reg_value);
}

static void spacemit_i2c_flush_fifo_buffer(struct spacemit_i2c_dev *i2c)
{
	spacemit_i2c_write_reg(i2c, REG_WFIFO_WPTR, 0);
	spacemit_i2c_write_reg(i2c, REG_WFIFO_RPTR, 0);

	spacemit_i2c_write_reg(i2c, REG_RFIFO_WPTR, 0);
	spacemit_i2c_write_reg(i2c, REG_RFIFO_RPTR, 0);
}

static void spacemit_i2c_controller_reset(struct spacemit_i2c_dev *i2c)
{
	spacemit_i2c_write_reg(i2c, REG_CR, CR_UR);

	rt_hw_us_delay(10);

	spacemit_i2c_write_reg(i2c, REG_CR, 0);

	spacemit_i2c_write_reg(i2c, REG_WCR, SPACEMIT_I2C_WCR_INIT_VALUE);

	if (i2c->i2c_lcr)
		spacemit_i2c_write_reg(i2c, REG_LCR, i2c->i2c_lcr);
}

static void spacemit_i2c_bus_reset(struct spacemit_i2c_dev *i2c)
{
	int clk_cnt = 0;
	rt_uint32_t bus_status;

	bus_status = spacemit_i2c_read_reg(i2c, REG_BMR);
	if (!(bus_status & BMR_SDA) || !(bus_status & BMR_SCL)) {
		spacemit_i2c_controller_reset(i2c);

		rt_hw_us_delay(15);

		bus_status = spacemit_i2c_read_reg(i2c, REG_BMR);
		if (!(bus_status & BMR_SCL))
			LOG_W("%s: unit reset failed", i2c->name);
	}

	while (clk_cnt < SPACEMIT_I2C_BUS_RESET_CLK_CNT_MAX) {
		bus_status = spacemit_i2c_read_reg(i2c, REG_BMR);
		if (bus_status & BMR_SDA)
			break;

		/* send one clock to the slave to request SDA release */
		spacemit_i2c_write_reg(i2c, REG_RST_CYC, 0x1);
		spacemit_i2c_write_reg(i2c, REG_CR, CR_RSTREQ);

		rt_hw_us_delay(25);

		clk_cnt++;
	}

	bus_status = spacemit_i2c_read_reg(i2c, REG_BMR);
	if (clk_cnt >= SPACEMIT_I2C_BUS_RESET_CLK_CNT_MAX &&
	    !(bus_status & BMR_SDA))
		LOG_W("%s: bus reset clk reaches the max %d clocks", i2c->name,
		      SPACEMIT_I2C_BUS_RESET_CLK_CNT_MAX);
	else
		LOG_D("%s: bus reset, send clk: %d", i2c->name, clk_cnt);
}

static void spacemit_i2c_reset(struct spacemit_i2c_dev *i2c)
{
	spacemit_i2c_controller_reset(i2c);
}

static rt_err_t spacemit_i2c_set_scl_rate(struct spacemit_i2c_dev *i2c)
{
	rt_ubase_t parent_rate = rt_clk_get_rate(i2c->clk);
	rt_uint32_t lv, lcr, mask, shift, max_lv, denom;

	if (!parent_rate || !i2c->clk_rate)
		return -RT_EINVAL;

	/*
	 * Controller timing (from vendor formula):
	 * - standard mode: SCL = FCLK / (2 * SLV + 0x8)
	 * - fast mode:     SCL = FCLK / (2 * (FLV + 1) + 8)
	 */
	denom = RT_DIV_ROUND_UP(parent_rate, i2c->clk_rate);

	if (!i2c->fast_mode) {
		mask = LCR_SLV;
		shift = LCR_SLV_SHIFT;
		max_lv = LCR_SLV_MAX;
		/*
		 * SLV >= (denom - 8) / 2
		 * Allow SLV=0 (max SCL = FCLK/8).
		 */
		lv = (denom <= 8) ? 0 : RT_DIV_ROUND_UP(denom - 8, 2);
	} else {
		mask = LCR_FLV;
		shift = LCR_FLV_SHIFT;
		max_lv = LCR_FLV_MAX;
		/*
		 * FLV >= (denom - 10) / 2
		 * Allow FLV=0 (max SCL = FCLK/10).
		 */
		lv = (denom <= 10) ? 0 : RT_DIV_ROUND_UP(denom - 10, 2);
	}

	if (lv > max_lv) {
		LOG_E("%s: set scl clock failed: lv 0x%x", i2c->name, lv);
		return -RT_EINVAL;
	}

	lcr = spacemit_i2c_read_reg(i2c, REG_LCR);
	lcr &= ~mask;
	lcr |= lv << shift;
	i2c->i2c_lcr = lcr;
	spacemit_i2c_write_reg(i2c, REG_LCR, lcr);

	return RT_EOK;
}

static int spacemit_i2c_recover_bus_busy(struct spacemit_i2c_dev *i2c)
{
	int timeout;
	int cnt, ret = 0;

	timeout = 1500;		/* 1500us */

	cnt = SPACEMIT_I2C_BUS_RECOVER_TIMEOUT / timeout;
	if (!(spacemit_i2c_read_reg(i2c, REG_SR) & (SR_UB | SR_IBB)))
		return 0;

	/* wait unit and bus to recover idle */
	while (spacemit_i2c_read_reg(i2c, REG_SR) & (SR_UB | SR_IBB)) {
		if (cnt-- <= 0)
			break;

		rt_hw_us_delay(timeout / 2);
	}

	if (cnt <= 0) {
		spacemit_i2c_reset(i2c);
		ret = -RT_ERROR;
	}

	return ret;
}

static void spacemit_i2c_check_bus_release(struct spacemit_i2c_dev *i2c)
{
	/* in case bus is not released after transfer completes */
	if (spacemit_i2c_read_reg(i2c, REG_SR) & SR_EBB) {
		spacemit_i2c_bus_reset(i2c);
		rt_hw_us_delay(90);
	}
}

static void spacemit_i2c_unit_init(struct spacemit_i2c_dev *i2c)
{
	rt_uint32_t cr_val = 0;

	/*
	 * Unmask bus error and arbitration loss interrupts.  Transaction
	 * completion uses the master stop interrupt, so CR_TXDONEIE stays off.
	 */
	cr_val |= CR_BEIE | CR_ALDIE;

	if (i2c->xfer_mode == SPACEMIT_I2C_MODE_INTERRUPT)
		/*
		 * CR_DTEIE is unmasked only when a byte transfer is triggered,
		 * to start data sending; rx-full is unmasked here.
		 */
		cr_val |= CR_DRFIE;

	if (i2c->fast_mode)
		cr_val |= CR_MODE_FAST;

	cr_val |= CR_GCD;
	cr_val |= CR_SCLE;
	cr_val |= CR_MSDE | CR_MSDIE;

	spacemit_i2c_write_reg(i2c, REG_CR, cr_val);

	if (i2c->sda_glitch_nofix) {
		rt_uint32_t rcr_val = spacemit_i2c_read_reg(i2c, REG_RST_CYC);

		rcr_val |= RCR_SDA_GLITCH_NOFIX;
		spacemit_i2c_write_reg(i2c, REG_RST_CYC, rcr_val);
	}
}

static void spacemit_i2c_trigger_byte_xfer(struct spacemit_i2c_dev *i2c)
{
	rt_uint32_t cr_val = spacemit_i2c_read_reg(i2c, REG_CR);

	cr_val &= ~CR_STOP;
	cr_val |= CR_START | CR_TB | CR_DTEIE;
	spacemit_i2c_write_reg(i2c, REG_CR, cr_val);
}

static void spacemit_i2c_clear_int_status(struct spacemit_i2c_dev *i2c,
					  rt_uint32_t mask)
{
	spacemit_i2c_write_reg(i2c, REG_SR,
			       mask & SPACEMIT_I2C_INT_STATUS_MASK);
}

static rt_bool_t spacemit_i2c_is_last_byte_to_send(struct spacemit_i2c_dev *i2c)
{
	return i2c->tx_cnt == i2c->cur_msg->len &&
	       i2c->msg_idx == i2c->num - 1;
}

static rt_bool_t spacemit_i2c_is_last_byte_to_receive(
						struct spacemit_i2c_dev *i2c)
{

	if ((i2c->cur_msg->flags & RT_I2C_M_RECV_LEN) && i2c->rx_cnt == 0)
		return RT_FALSE;

	return i2c->rx_cnt == i2c->cur_msg->len - 1 &&
	       i2c->msg_idx == i2c->num - 1;
}

static void spacemit_i2c_mark_rw_flag(struct spacemit_i2c_dev *i2c)
{
	if (i2c->cur_msg->flags & RT_I2C_RD) {
		i2c->is_rx = RT_TRUE;
		i2c->slave_addr_rw = ((i2c->cur_msg->addr & 0x7f) << 1) | 1;
	} else {
		i2c->is_rx = RT_FALSE;
		i2c->slave_addr_rw = (i2c->cur_msg->addr & 0x7f) << 1;
	}
}

static void spacemit_i2c_byte_xfer_send_slave_addr(
						struct spacemit_i2c_dev *i2c)
{
	i2c->phase = SPACEMIT_I2C_XFER_SLAVE_ADDR;

	spacemit_i2c_write_reg(i2c, REG_DBR, i2c->slave_addr_rw);

	spacemit_i2c_trigger_byte_xfer(i2c);
}

static int spacemit_i2c_byte_xfer(struct spacemit_i2c_dev *i2c);
static int spacemit_i2c_byte_xfer_next_msg(struct spacemit_i2c_dev *i2c);

static int spacemit_i2c_byte_xfer_body(struct spacemit_i2c_dev *i2c)
{
	int ret = 0;
	rt_uint8_t msglen = 0;
	rt_uint32_t cr_val = spacemit_i2c_read_reg(i2c, REG_CR);

	cr_val &= ~(CR_TB | CR_ACKNAK | CR_STOP | CR_START);
	i2c->phase = SPACEMIT_I2C_XFER_BODY;

	if (i2c->i2c_status & SR_IRF) {
		if (!i2c->is_rx)
			return 0;

		if ((i2c->cur_msg->flags & RT_I2C_M_RECV_LEN) &&
		    i2c->rx_cnt == 0) {
			msglen = (rt_uint8_t)spacemit_i2c_read_reg(i2c,
								   REG_DBR);
			if (msglen == 0 ||
			    msglen > SPACEMIT_I2C_SMBUS_BLOCK_MAX) {
				LOG_W("%s: SMBus len out of range",
				      i2c->name);
				*i2c->msg_buf++ = 0;
				i2c->rx_cnt = i2c->cur_msg->len;
				cr_val |= CR_STOP | CR_ACKNAK;
				cr_val |= CR_ALDIE | CR_TB;
				spacemit_i2c_write_reg(i2c, REG_CR, cr_val);

				return 0;
			}

			*i2c->msg_buf++ = msglen;
			i2c->cur_msg->len = msglen + 1;
			i2c->rx_cnt++;
		} else {
			if (i2c->rx_cnt < i2c->cur_msg->len) {
				*i2c->msg_buf++ =
					spacemit_i2c_read_reg(i2c, REG_DBR);
				i2c->rx_cnt++;
			}
		}

		/* if transfer completes, ISR will handle it */
		if (i2c->i2c_status & (SR_MSD | SR_ACKNAK))
			return 0;

		if (i2c->rx_cnt < i2c->cur_msg->len) {
			/* send stop pulse for last byte of last msg */
			if (spacemit_i2c_is_last_byte_to_receive(i2c))
				cr_val |= CR_STOP | CR_ACKNAK;

			cr_val |= CR_ALDIE | CR_TB;
			spacemit_i2c_write_reg(i2c, REG_CR, cr_val);
		} else if (i2c->msg_idx < i2c->num - 1) {
			ret = spacemit_i2c_byte_xfer_next_msg(i2c);
		}
	} else if (i2c->i2c_status & SR_ITE) {
		if ((i2c->i2c_status & SR_MSD) &&
		    (i2c->msg_idx == i2c->num - 1))

			return ret;

		if (i2c->i2c_status & SR_RWM) {
			if (!i2c->is_rx)
				return 0;

			if (spacemit_i2c_is_last_byte_to_receive(i2c))
				cr_val |= CR_STOP | CR_ACKNAK;

			cr_val |= CR_ALDIE | CR_TB;

			cr_val &= ~CR_DTEIE;
			spacemit_i2c_write_reg(i2c, REG_CR, cr_val);
		} else {
			if (i2c->is_rx)
				return 0;

			if (i2c->tx_cnt < i2c->cur_msg->len) {
				spacemit_i2c_write_reg(i2c, REG_DBR,
						       *i2c->msg_buf++);
				i2c->tx_cnt++;

				if (spacemit_i2c_is_last_byte_to_send(i2c))
					cr_val |= CR_STOP;
				cr_val |= CR_ALDIE | CR_TB;
				spacemit_i2c_write_reg(i2c, REG_CR, cr_val);
			} else if (i2c->msg_idx < i2c->num - 1) {
				ret = spacemit_i2c_byte_xfer_next_msg(i2c);
			}
		}
	}

	return ret;
}

static int spacemit_i2c_byte_xfer_next_msg(struct spacemit_i2c_dev *i2c)
{
	if (i2c->msg_idx == i2c->num - 1)
		return 0;

	i2c->msg_idx++;
	i2c->cur_msg = i2c->msgs + i2c->msg_idx;
	i2c->msg_buf = i2c->cur_msg->buf;
	i2c->rx_cnt = 0;
	i2c->tx_cnt = 0;
	i2c->i2c_err = 0;
	i2c->i2c_status = 0;
	i2c->phase = SPACEMIT_I2C_XFER_IDLE;

	spacemit_i2c_mark_rw_flag(i2c);

	return spacemit_i2c_byte_xfer(i2c);
}

static int spacemit_i2c_byte_xfer(struct spacemit_i2c_dev *i2c)
{
	int ret = 0;

	if (i2c->i2c_err)
		return -RT_ERROR;

	if (i2c->phase == SPACEMIT_I2C_XFER_IDLE) {
		spacemit_i2c_byte_xfer_send_slave_addr(i2c);
	} else {
		ret = spacemit_i2c_byte_xfer_body(i2c);
	}

	return ret;
}

static int spacemit_i2c_handle_err(struct spacemit_i2c_dev *i2c)
{
	if (i2c->i2c_err) {
		LOG_W("%s: i2c error status: 0x%08x", i2c->name,
		      i2c->i2c_status);

		if (i2c->i2c_err & (SR_BED | SR_ALD))
			spacemit_i2c_reset(i2c);

		if (i2c->i2c_err & (SR_RXOV | SR_ALD)) {
			spacemit_i2c_flush_fifo_buffer(i2c);
			return -RT_EINVAL;
		}

		if (i2c->i2c_err & SR_ACKNAK)
			LOG_W("%s: slave 0x%02x did not acknowledge",
			      i2c->name, i2c->cur_msg->addr & 0x7f);

		return -RT_EIO;
	}

	return 0;
}

static void spacemit_i2c_int_handler(int irq, void *devid)
{
	struct spacemit_i2c_dev *i2c = devid;
	rt_uint32_t status, ctrl;
	rt_bool_t nak_err;
	int ret = 0;

	RT_UNUSED(irq);

	status = spacemit_i2c_read_reg(i2c, REG_SR);
	i2c->i2c_status = status;

	if (!status)
		return;

	nak_err = (status & SR_ACKNAK) &&
		  ((i2c->phase == SPACEMIT_I2C_XFER_SLAVE_ADDR) || !i2c->is_rx);

	/* bus error, rx overrun, arbitration lost, slave NAK */
	i2c->i2c_err = (status & (SR_BED | SR_RXOV | SR_ALD)) |
		       (nak_err ? SR_ACKNAK : 0);

	/* clear interrupt status bits[31:18] */
	spacemit_i2c_clear_int_status(i2c, status);

	if (i2c->i2c_err)
		goto err_out;

	if (i2c->xfer_mode == SPACEMIT_I2C_MODE_INTERRUPT)
		ret = spacemit_i2c_byte_xfer(i2c);

err_out:

	if (i2c->i2c_err || ret < 0 || (status & SR_MSD)) {
		ctrl = spacemit_i2c_read_reg(i2c, REG_CR);
		ctrl &= ~SPACEMIT_I2C_INT_CTRL_MASK;
		spacemit_i2c_write_reg(i2c, REG_CR, ctrl);

		spacemit_i2c_clear_int_status(i2c,
					      SPACEMIT_I2C_INT_STATUS_MASK);

		rt_completion_done(&i2c->complete);
	}
}

static void spacemit_i2c_choose_xfer_mode(struct spacemit_i2c_dev *i2c)
{
	unsigned long timeout;
	int idx = 0, cnt = 0, freq;

	while (idx < i2c->num) {
		cnt += (i2c->msgs + idx)->len + 1;

		if ((i2c->msgs + idx)->flags & RT_I2C_M_RECV_LEN)
			cnt += SPACEMIT_I2C_SMBUS_BLOCK_MAX + 2;

		idx++;
	}

	i2c->xfer_mode = SPACEMIT_I2C_MODE_INTERRUPT;

	/* calculate timeout */
	freq = i2c->fast_mode ? SPACEMIT_I2C_MAX_FAST_MODE_FREQ :
				SPACEMIT_I2C_MAX_STANDARD_MODE_FREQ;

	timeout = (unsigned long)cnt * 9 * 1000000UL / freq;

	if (i2c->xfer_mode == SPACEMIT_I2C_MODE_INTERRUPT)
		timeout += (unsigned long)(cnt - 1) * 220;

	if (i2c->xfer_mode == SPACEMIT_I2C_MODE_INTERRUPT)
		i2c->timeout = (rt_uint32_t)((timeout + 500000UL) / 1000);
	else
		i2c->timeout = (rt_uint32_t)((timeout + 100000UL) / 1000);
}

static void spacemit_i2c_init_xfer_params(struct spacemit_i2c_dev *i2c)
{
	i2c->msg_idx = 0;
	i2c->cur_msg = i2c->msgs;
	i2c->msg_buf = i2c->cur_msg->buf;
	i2c->rx_cnt = 0;
	i2c->tx_cnt = 0;
	i2c->i2c_err = 0;
	i2c->i2c_status = 0;
	i2c->phase = SPACEMIT_I2C_XFER_IDLE;
}

static rt_ssize_t spacemit_i2c_xfer(struct rt_i2c_bus_device *dev,
				    struct rt_i2c_msg msgs[], rt_uint32_t num)
{
	int ret = 0;
	struct spacemit_i2c_dev *i2c = to_spacemit_i2c_dev(dev);

	if (!num || !msgs)
		return -RT_EINVAL;

	i2c->msgs = msgs;
	i2c->num = num;

	/* if unit keeps the last control status, don't need to do reset */
	if (spacemit_i2c_read_reg(i2c, REG_CR) != i2c->i2c_ctrl_reg_value)
		spacemit_i2c_reset(i2c);

	spacemit_i2c_choose_xfer_mode(i2c);

	spacemit_i2c_unit_init(i2c);

	spacemit_i2c_clear_int_status(i2c, SPACEMIT_I2C_INT_STATUS_MASK);

	spacemit_i2c_init_xfer_params(i2c);

	spacemit_i2c_mark_rw_flag(i2c);

	rt_completion_done(&i2c->complete);
	rt_completion_init(&i2c->complete);

	spacemit_i2c_enable(i2c);

	ret = spacemit_i2c_recover_bus_busy(i2c);
	if (ret)
		goto err_recover;

	ret = spacemit_i2c_byte_xfer(i2c);

	if (ret < 0) {
		LOG_W("%s: i2c transfer error", i2c->name);

		if (ret != -RT_ETIMEOUT)
			ret = -RT_EINVAL;
		goto err_xfer;
	}

	ret = rt_completion_wait(&i2c->complete,
				 rt_tick_from_millisecond(i2c->timeout));
	if (ret != RT_EOK) {
		LOG_W("%s: msg completion timeout (SR=0x%08x)", i2c->name,
		      i2c->i2c_status);
		spacemit_i2c_bus_reset(i2c);
		spacemit_i2c_reset(i2c);
		ret = -RT_ETIMEOUT;
		goto timeout_xfer;
	}

err_xfer:
	if (!ret)
		spacemit_i2c_check_bus_release(i2c);

err_recover:
timeout_xfer:
	spacemit_i2c_disable(i2c);

	if (i2c->i2c_err)
		ret = spacemit_i2c_handle_err(i2c);

	return ret < 0 ? ret : (rt_ssize_t)num;
}

static struct rt_i2c_bus_device_ops spacemit_i2c_ops = {
	.master_xfer = spacemit_i2c_xfer,
};

static void spacemit_i2c_parse_dt(struct spacemit_i2c_dev *i2c)
{
	struct rt_ofw_node *np = i2c->np;

	if (rt_ofw_prop_read_bool(np, "spacemit,sda-glitch-nofix"))
		i2c->sda_glitch_nofix = RT_TRUE;

	rt_ofw_prop_read_u32(np, "clock-frequency", &i2c->clk_rate);

	if (i2c->clk_rate > SPACEMIT_I2C_MAX_STANDARD_MODE_FREQ &&
	    i2c->clk_rate <= SPACEMIT_I2C_MAX_FAST_MODE_FREQ) {
		i2c->fast_mode = RT_TRUE;
	} else if (i2c->clk_rate &&
		   i2c->clk_rate <= SPACEMIT_I2C_MAX_STANDARD_MODE_FREQ) {
		i2c->fast_mode = RT_FALSE;
	} else {
		LOG_W("%s: invalid clock-frequency, fallback to fast mode",
		      i2c->name);
		i2c->fast_mode = RT_TRUE;
		i2c->clk_rate = SPACEMIT_I2C_MAX_FAST_MODE_FREQ;
	}
}

static rt_err_t spacemit_i2c_probe(struct rt_platform_device *pdev)
{
	struct rt_device *dev = &pdev->parent;
	struct rt_ofw_node *np = dev->ofw_node;
	struct spacemit_i2c_dev *i2c;
	rt_err_t err;
	int id;

	i2c = rt_calloc(1, sizeof(*i2c));
	if (!i2c)
		return -RT_ENOMEM;

	i2c->np = np;

	id = pdev->dev_id;
	if (id >= 0) {
		rt_snprintf(i2c->name, sizeof(i2c->name), "i2c%d", id);
	} else {
		rt_dm_dev_set_name_auto(&i2c->dev.parent, "i2c");
		rt_strncpy(i2c->name, rt_dm_dev_get_name(&i2c->dev.parent),
			   sizeof(i2c->name) - 1);
	}

	spacemit_i2c_parse_dt(i2c);

	i2c->mapbase = rt_dm_dev_iomap(dev, 0);
	if (!i2c->mapbase) {
		err = -RT_EIO;
		goto err_free;
	}

	i2c->clk = rt_ofw_get_clk_by_name(np, "func");
	if (rt_is_err_or_null(i2c->clk)) {
		err = i2c->clk ? rt_ptr_err(i2c->clk) : -RT_ENOENT;
		LOG_E("%s: failed to get func clock: %d", i2c->name, err);
		goto err_unmap;
	}

	i2c->bus_clk = rt_ofw_get_clk_by_name(np, "bus");
	if (rt_is_err_or_null(i2c->bus_clk)) {
		err = i2c->bus_clk ? rt_ptr_err(i2c->bus_clk) : -RT_ENOENT;
		LOG_E("%s: failed to get bus clock: %d", i2c->name, err);
		goto err_put_clk;
	}

	i2c->rst = rt_reset_control_get_by_index(&pdev->parent, 0);
	if (rt_is_err_or_null(i2c->rst)) {
		err = i2c->rst ? rt_ptr_err(i2c->rst) : -RT_ENOENT;
		LOG_E("%s: failed to get reset: %d", i2c->name, err);
		goto err_put_bus_clk;
	}

	err = rt_reset_control_deassert(i2c->rst);
	if (err) {
		LOG_E("%s: failed to deassert reset: %d", i2c->name, err);
		goto err_put_reset;
	}

#ifdef RT_USING_PINCTRL

	err = rt_pin_ctrl_confs_apply_by_name(dev, RT_NULL);
	if (err)
		LOG_W("%s: pinctrl default not applied: %d", i2c->name, err);
	else
		LOG_I("%s: pinctrl default applied", i2c->name);
#endif

	i2c->irq = rt_ofw_get_irq(np, 0);
	if (i2c->irq < 0) {
		err = i2c->irq;
		goto err_put_reset;
	}

	rt_completion_init(&i2c->complete);

	i2c->intr_enable = RT_TRUE;
	i2c->xfer_mode = SPACEMIT_I2C_MODE_INTERRUPT;

	err = rt_pic_attach_irq(i2c->irq, spacemit_i2c_int_handler, i2c,
				i2c->name, RT_IRQ_F_NONE);
	if (err) {
		LOG_E("%s: failed to attach irq %d: %d", i2c->name, i2c->irq,
		      err);
		goto err_put_reset;
	}

	rt_pic_irq_enable(i2c->irq);

	err = rt_clk_prepare_enable(i2c->bus_clk);
	if (err) {
		LOG_E("%s: failed to enable bus clock: %d", i2c->name, err);
		goto err_detach_irq;
	}

	err = rt_clk_prepare_enable(i2c->clk);
	if (err) {
		LOG_E("%s: failed to enable func clock: %d", i2c->name, err);
		goto err_disable_bus_clk;
	}

	spacemit_i2c_controller_reset(i2c);

	err = spacemit_i2c_set_scl_rate(i2c);
	if (err) {
		LOG_E("%s: failed to set scl rate %u: %d", i2c->name,
		      i2c->clk_rate, err);
		goto err_disable_clk;
	}

	LOG_I("%s: cr 0x%08x sr 0x%08x bmr 0x%08x lcr 0x%08x wcr 0x%08x",
	      i2c->name, spacemit_i2c_read_reg(i2c, REG_CR),
	      spacemit_i2c_read_reg(i2c, REG_SR),
	      spacemit_i2c_read_reg(i2c, REG_BMR),
	      spacemit_i2c_read_reg(i2c, REG_LCR),
	      spacemit_i2c_read_reg(i2c, REG_WCR));

	i2c->dev.ops = &spacemit_i2c_ops;
	i2c->dev.parent.ofw_node = np;

	err = rt_i2c_bus_device_register(&i2c->dev, i2c->name);
	if (err)
		goto err_disable_clk;

	dev->user_data = i2c;

	LOG_I("%s registered (irq %d, %s mode, rate %u lcr 0x%08x)",
	      i2c->name, i2c->irq, i2c->fast_mode ? "fast" : "standard",
	      i2c->clk_rate, i2c->i2c_lcr);

	return RT_EOK;

err_disable_clk:
	rt_clk_disable_unprepare(i2c->clk);
err_disable_bus_clk:
	rt_clk_disable_unprepare(i2c->bus_clk);
err_detach_irq:
	rt_pic_detach_irq(i2c->irq, i2c);
err_put_reset:
	rt_reset_control_put(i2c->rst);
err_put_bus_clk:
	rt_clk_put(i2c->bus_clk);
err_put_clk:
	rt_clk_put(i2c->clk);
err_unmap:
	rt_iounmap(i2c->mapbase);
err_free:
	rt_free(i2c);

	return err;
}

static rt_err_t spacemit_i2c_remove(struct rt_platform_device *pdev)
{
	struct rt_device *dev = &pdev->parent;
	struct spacemit_i2c_dev *i2c = dev->user_data;

	if (!i2c)
		return RT_EOK;

	rt_pic_irq_disable(i2c->irq);
	rt_pic_detach_irq(i2c->irq, i2c);

	rt_clk_disable_unprepare(i2c->clk);
	rt_clk_disable_unprepare(i2c->bus_clk);

	rt_reset_control_put(i2c->rst);
	rt_clk_put(i2c->clk);
	rt_clk_put(i2c->bus_clk);

	rt_device_unregister(&i2c->dev.parent);
	rt_iounmap(i2c->mapbase);
	rt_free(i2c);

	dev->user_data = RT_NULL;

	return RT_EOK;
}

static const struct rt_ofw_node_id spacemit_i2c_ids[] = {
	{ .compatible = "spacemit,k3-i2c" },
	{ /* sentinel */ }
};

static struct rt_platform_driver spacemit_i2c_driver = {
	.name = "i2c-k3",
	.ids = spacemit_i2c_ids,
	.probe = spacemit_i2c_probe,
	.remove = spacemit_i2c_remove,
};

static int spacemit_i2c_driver_register(void)
{
	return rt_platform_driver_register(&spacemit_i2c_driver);
}
INIT_DEVICE_EXPORT(spacemit_i2c_driver_register);
