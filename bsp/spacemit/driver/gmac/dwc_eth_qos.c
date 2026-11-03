/*
 * Copyright (c) 2026, Spacemit Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * DesignWare Ethernet QoS driver - RT-Thread port
 * Based on the original Synopsys DWC Ethernet QoS driver
 *
 */

#include <rtthread.h>
#include <rtdef.h>
#include <rtdevice.h>
#include <rthw.h>
#include <drivers/ofw.h>
#include <drivers/ofw_io.h>
#include <drivers/platform.h>
#include <drivers/core/dm.h>
#include <drivers/dev_pin.h>
#include <ioremap.h>
#include "dwc_eth_qos.h"

#if defined(RT_USING_SOEM) && defined(BSP_USING_IGH_ECAT)
#error "Select SOEM or IGH EtherCAT, not both, for one GMAC driver"
#endif

#ifdef RT_USING_SOEM
#include "soem_nic_port.h"

/* Boot-time platform probes populate this list. No rt_device is exposed. */
static struct eqos_device *g_eqos_raw_devices;
static struct eqos_device *g_soem_eqos;
#endif

static inline rt_ubase_t eqos_dma_addr(const void *vaddr)
{
#ifdef ARCH_MM_MMU
	return (rt_ubase_t)rt_kmem_v2p((void *)vaddr);
#else
	return (rt_ubase_t)vaddr;
#endif
}

static rt_err_t eqos_sync_init(struct eqos_device *eqos)
{
	rt_err_t ret;

	ret = rt_mutex_init(&eqos->lifecycle_lock, "eqlife", RT_IPC_FLAG_PRIO);
	if (ret != RT_EOK)
		return ret;

	ret = rt_mutex_init(&eqos->tx_lock, "eqtx", RT_IPC_FLAG_PRIO);
	if (ret != RT_EOK) {
		rt_mutex_detach(&eqos->lifecycle_lock);
		return ret;
	}

	ret = rt_mutex_init(&eqos->rx_lock, "eqrx", RT_IPC_FLAG_PRIO);
	if (ret != RT_EOK) {
		rt_mutex_detach(&eqos->tx_lock);
		rt_mutex_detach(&eqos->lifecycle_lock);
		return ret;
	}
	return RT_EOK;
}

static void eqos_sync_deinit(struct eqos_device *eqos)
{
	rt_mutex_detach(&eqos->rx_lock);
	rt_mutex_detach(&eqos->tx_lock);
	rt_mutex_detach(&eqos->lifecycle_lock);
}

void print_packet(const char *title, const rt_uint8_t *packet, int length)
{
	if (!title || !packet || length <= 0)
		return;

	rt_kprintf("%s (length: %d):\n", title, length);

	for (int i = 0; i < length; i++) {
		rt_kprintf("%02X ", packet[i]);
		if ((i + 1) % 16 == 0)
			rt_kprintf("\n");
	}

	rt_kprintf("\n");
}

static void eqos_powerup(struct eqos_device *eqos)
{
	rt_uint32_t pmt;

	pmt = eqos_readl(eqos, EQOS_PMT);
	pmt &= ~GMAC_CONFIG_POWERDOWN;
	eqos_writel(eqos, EQOS_PMT, pmt);
}

static void eqos_powerdown(struct eqos_device *eqos)
{
	rt_uint32_t pmt;

	pmt = eqos_readl(eqos, EQOS_PMT);
	pmt |= GMAC_CONFIG_POWERDOWN;
	eqos_writel(eqos, EQOS_PMT, pmt);
}

phy_interface_t eqos_get_interface(struct eqos_device *eqos)
{
	const char *phy_mode_str = RT_NULL;
	rt_uint32_t i;
	rt_err_t ret;

	ret = rt_ofw_prop_read_string(eqos->node, "phy-mode", &phy_mode_str);
	if (ret != RT_EOK || !phy_mode_str) {
		rt_kprintf("%s: missing phy-mode\n", eqos->name);
		return PHY_INTERFACE_MODE_NA;
	}

	for (i = 1; i < PHY_INTERFACE_MODE_MAX; i++)
		if (!rt_strcmp(phy_interface_strings[i], phy_mode_str))
			return (phy_interface_t)i;

	rt_kprintf("%s: unsupported phy-mode %s\n", eqos->name, phy_mode_str);
	return PHY_INTERFACE_MODE_NA;
}

static void *eqos_alloc_descs(struct eqos_device *eqos, rt_uint32_t num)
{
	rt_size_t total_size;

	eqos->desc_size = RT_ALIGN(sizeof(struct eqos_desc), ARCH_DMA_MINALIGN);
	total_size = num * eqos->desc_size;

	void *buf = rt_malloc_align(total_size, eqos->desc_size);

	if (!buf) {
		rt_kprintf("%s: failed to allocate descriptors\n", eqos->node_name);
		return RT_NULL;
	}

	rt_memset(buf, 0, total_size);

	return buf;
}

static void eqos_free_descs(void *descs)
{
	rt_free_align(descs);
}

static struct eqos_desc *eqos_get_desc(struct eqos_device *eqos,
					   rt_uint32_t num, rt_bool_t rx)
{
	return eqos->descs +
		((rx ? EQOS_DESCRIPTORS_TX : 0) + num) * eqos->desc_size;
}

void eqos_inval_desc_generic(void *desc)
{
	rt_hw_cpu_dcache_ops(RT_HW_CACHE_INVALIDATE, desc,
				 RT_ALIGN(sizeof(struct eqos_desc), ARCH_DMA_MINALIGN));
}

void eqos_flush_desc_generic(void *desc)
{
	rt_hw_cpu_dcache_ops(RT_HW_CACHE_FLUSH, desc,
				 RT_ALIGN(sizeof(struct eqos_desc), ARCH_DMA_MINALIGN));
}

void eqos_inval_buffer_generic(void *buf, rt_size_t size)
{
	rt_hw_cpu_dcache_ops(RT_HW_CACHE_INVALIDATE, buf, size);
}

void eqos_flush_buffer_generic(void *buf, rt_size_t size)
{
	rt_hw_cpu_dcache_ops(RT_HW_CACHE_FLUSH, buf, size);
}

static rt_int32_t wait_for_bit_le32(void *addr, rt_uint32_t mask, rt_bool_t set,
				    rt_int32_t timeout_ms, rt_bool_t sleep)
{
	rt_tick_t timeout = rt_tick_from_millisecond(timeout_ms);
	rt_tick_t start = rt_tick_get();
	rt_uint32_t val;

	while ((rt_tick_get() - start) < timeout) {
		val = readl(addr);

		if (!set)
			val = ~val;

		if ((val & mask) == mask)
			return RT_EOK;

		if (sleep)
			rt_thread_mdelay(5);
	}

	return -RT_ETIMEOUT;
}

static rt_int32_t eqos_mdio_wait_idle(struct eqos_device *eqos)
{
	return wait_for_bit_le32(&eqos->mac_regs->mdio_address,
				 EQOS_MAC_MDIO_ADDRESS_GB, RT_FALSE,
				 1000, RT_TRUE);
}

static rt_int32_t eqos_mdio_read(struct mii_dev *bus, rt_int32_t mdio_addr,
				 rt_int32_t mdio_devad, rt_int32_t mdio_reg)
{
	struct eqos_device *eqos = (struct eqos_device *)(bus->priv);
	rt_uint32_t val;
	rt_int32_t ret;

	ret = eqos_mdio_wait_idle(eqos);
	if (ret) {
		rt_kprintf("MDIO not idle at entry");
		return ret;
	}

	val = readl(&eqos->mac_regs->mdio_address);
	val &= EQOS_MAC_MDIO_ADDRESS_SKAP |
		EQOS_MAC_MDIO_ADDRESS_C45E;
	val |= (mdio_addr << EQOS_MAC_MDIO_ADDRESS_PA_SHIFT) |
		(mdio_reg << EQOS_MAC_MDIO_ADDRESS_RDA_SHIFT) |
		(eqos->config->config_mac_mdio <<
		 EQOS_MAC_MDIO_ADDRESS_CR_SHIFT) |
		(EQOS_MAC_MDIO_ADDRESS_GOC_READ <<
		 EQOS_MAC_MDIO_ADDRESS_GOC_SHIFT) |
		EQOS_MAC_MDIO_ADDRESS_GB;
	writel(val, &eqos->mac_regs->mdio_address);

	rt_thread_mdelay(eqos->config->mdio_wait);

	ret = eqos_mdio_wait_idle(eqos);
	if (ret) {
		rt_kprintf("MDIO read didn't complete");
		return ret;
	}

	val = readl(&eqos->mac_regs->mdio_data);
	val &= EQOS_MAC_MDIO_DATA_GD_MASK;

	return val;
}

static rt_int32_t eqos_mdio_write(struct mii_dev *bus, rt_int32_t mdio_addr, rt_int32_t mdio_devad,
				  rt_int32_t mdio_reg, rt_uint16_t mdio_val)
{
	struct eqos_device *eqos = (struct eqos_device *)(bus->priv);
	rt_uint32_t val;
	rt_int32_t ret;

	ret = eqos_mdio_wait_idle(eqos);
	if (ret) {
		rt_kprintf("MDIO not idle at entry");
		return ret;
	}

	writel(mdio_val, &eqos->mac_regs->mdio_data);

	val = readl(&eqos->mac_regs->mdio_address);
	val &= EQOS_MAC_MDIO_ADDRESS_SKAP |
		EQOS_MAC_MDIO_ADDRESS_C45E;
	val |= (mdio_addr << EQOS_MAC_MDIO_ADDRESS_PA_SHIFT) |
		(mdio_reg << EQOS_MAC_MDIO_ADDRESS_RDA_SHIFT) |
		(eqos->config->config_mac_mdio <<
		 EQOS_MAC_MDIO_ADDRESS_CR_SHIFT) |
		(EQOS_MAC_MDIO_ADDRESS_GOC_WRITE <<
		 EQOS_MAC_MDIO_ADDRESS_GOC_SHIFT) |
		EQOS_MAC_MDIO_ADDRESS_GB;
	writel(val, &eqos->mac_regs->mdio_address);

	rt_thread_mdelay(eqos->config->mdio_wait);

	ret = eqos_mdio_wait_idle(eqos);
	if (ret) {
		rt_kprintf("MDIO write didn't complete");
		return ret;
	}

	return RT_EOK;
}

static void eqos_set_full_duplex(struct eqos_device *eqos)
{
	setbits_le32(&eqos->mac_regs->configuration, EQOS_MAC_CONFIGURATION_DM);
}

static void eqos_set_half_duplex(struct eqos_device *eqos)
{
	clrbits_le32(&eqos->mac_regs->configuration, EQOS_MAC_CONFIGURATION_DM);

	/* WAR: Flush TX queue when switching to half-duplex */
	setbits_le32(&eqos->mtl_regs->txq0_operation_mode,
			 EQOS_MTL_TXQ0_OPERATION_MODE_FTQ);
}

static void eqos_set_gmii_speed(struct eqos_device *eqos)
{
	clrbits_le32(&eqos->mac_regs->configuration,
			 EQOS_MAC_CONFIGURATION_PS | EQOS_MAC_CONFIGURATION_FES);
}

static void eqos_set_mii_speed_100(struct eqos_device *eqos)
{
	setbits_le32(&eqos->mac_regs->configuration,
			 EQOS_MAC_CONFIGURATION_PS | EQOS_MAC_CONFIGURATION_FES);
}

static void eqos_set_mii_speed_10(struct eqos_device *eqos)
{
	clrsetbits_le32(&eqos->mac_regs->configuration,
			EQOS_MAC_CONFIGURATION_FES, EQOS_MAC_CONFIGURATION_PS);
}

static rt_err_t eqos_adjust_link(void *netdev)
{
	struct eqos_device *eqos = netdev;
	rt_bool_t en_calibration;
	rt_err_t ret;

	if (!eqos->phy->link) {
#ifdef BSP_USING_IGH_ECAT
		ecdev_set_link(eqos->ecdev, 0);
#endif
		return RT_EOK;
	}

	if (eqos->phy->duplex)
		eqos_set_full_duplex(eqos);
	else
		eqos_set_half_duplex(eqos);

	switch (eqos->phy->speed) {
	case SPEED_1000:
		en_calibration = RT_TRUE;
		eqos_set_gmii_speed(eqos);
		break;
	case SPEED_100:
		en_calibration = RT_TRUE;
		eqos_set_mii_speed_100(eqos);
		break;
	case SPEED_10:
		en_calibration = RT_FALSE;
		eqos_set_mii_speed_10(eqos);
		break;
	default:
		rt_kprintf("invalid speed %d\n", eqos->phy->speed);
		return -RT_EINVAL;
	}

	if (en_calibration)
		ret = eqos->config->ops->eqos_calibrate_pads(eqos);
	else
		ret = eqos->config->ops->eqos_disable_calibration(eqos);
	if (ret < 0) {
		rt_kprintf("%s: pad calibration update failed: %d\n",
			eqos->name, ret);
		return ret;
	}

	ret = eqos->config->ops->eqos_set_tx_clk_speed(eqos);
	if (ret < 0) {
		rt_kprintf("eqos_set_tx_clk_speed() failed: %d\n", ret);
		return ret;
	}

	rt_kprintf("%s: link is Up - %dMbps/%s\n", eqos->name,
		eqos->phy->speed,
		(eqos->phy->duplex == DUPLEX_FULL) ? "full" : "half");
#ifdef BSP_USING_IGH_ECAT
	ecdev_set_link(eqos->ecdev, 1);
#endif

	return RT_EOK;
}

static rt_err_t eqos_write_hwaddr(struct eqos_device *eqos)
{
	struct eth_pdata *plat = eqos->plat_data;
	uint32_t val;

	/*
	 * This function may be called before start() or after stop(). At that
	 * time, on at least some configurations of the EQoS HW, all clocks to
	 * the EQoS HW block will be stopped, and a reset signal applied. If
	 * any register access is attempted in this state, bus timeouts or CPU
	 * hangs may occur. This check prevents that.
	 *
	 * A simple solution to this problem would be to not implement
	 * write_hwaddr(), since start() always writes the MAC address into HW
	 * anyway. However, it is desirable to implement write_hwaddr() to
	 * support the case of SW that runs subsequent to U-Boot which expects
	 * the MAC address to already be programmed into the EQoS registers,
	 * which must happen irrespective of whether the U-Boot user (or
	 * scripts) actually made use of the EQoS device, and hence
	 * irrespective of whether start() was ever called.
	 *
	 * Note that this requirement by subsequent SW is not valid for
	 * Tegra186, and is likely not valid for any non-PCI instantiation of
	 * the EQoS HW block. This function is implemented solely as
	 * future-proofing with the expectation the driver will eventually be
	 * ported to some system where the expectation above is RT_TRUE.
	 */
	if (!eqos->config->reg_access_always_ok && !eqos->reg_access_ok)
		return RT_EOK;

	/* Update the MAC address */
	val = (plat->enetaddr[5] << 8) |
		(plat->enetaddr[4]);
	writel(val, &eqos->mac_regs->address0_high);

	val = (plat->enetaddr[3] << 24) |
		(plat->enetaddr[2] << 16) |
		(plat->enetaddr[1] << 8) |
		(plat->enetaddr[0]);
	writel(val, &eqos->mac_regs->address0_low);

	return RT_EOK;
}

static rt_int32_t eqos_get_phy_addr(struct eqos_device *eqos)
{
	struct rt_ofw_node *phy_node;
	rt_uint32_t reg;

	phy_node = rt_ofw_parse_phandle(eqos->node, "phy-handle", 0);
	if (!phy_node)
	{
		rt_kprintf("%s: no phy-handle in device tree\n", eqos->name);
		return -RT_ENOENT;
	}

	if (rt_ofw_prop_read_u32(phy_node, "reg", &reg) != RT_EOK)
	{
		rt_kprintf("%s: PHY node has no reg property\n", eqos->name);
		rt_ofw_node_put(phy_node);
		return -RT_EINVAL;
	}

	if (eqos->phy_of_node)
		rt_ofw_node_put(eqos->phy_of_node);
	eqos->phy_of_node = phy_node;

	return (rt_int32_t)reg;
}

static rt_err_t eqos_start(struct eqos_device *eqos)
{
	rt_err_t ret, cleanup_ret;
	rt_int32_t i;
	rt_uint64_t rate;
	rt_uint32_t val, tx_fifo_sz, rx_fifo_sz, tqs, rqs, pbl;
	rt_uint32_t last_rx_desc;
	rt_uint32_t desc_pad;

	if (eqos->started)
		return RT_EOK;

	eqos->tx_desc_idx = 0;
	eqos->rx_desc_idx = 0;

	ret = eqos->config->ops->eqos_start_resets(eqos);
	if (ret < 0) {
		rt_kprintf("%s: eqos_start_resets() failed\n", eqos->name);
		goto err;
	}
	rt_thread_mdelay(2);

	eqos->reg_access_ok = RT_TRUE;
	eqos_powerup(eqos);

	/*
	 * if PHY was already connected and configured,
	 * don't need to reconnect/reconfigure again
	 */
	if (!eqos->phy) {
		rt_int32_t addr = -1;

		addr = eqos_get_phy_addr(eqos);
		if (addr < 0) {
			ret = addr;
			goto err_stop_resets;
		}
		eqos->phy = phy_connect(eqos->mii, addr, eqos,
					eqos->config->get_interface(eqos));
		if (!eqos->phy) {
			rt_kprintf("%s: phy_connect() failed\n", eqos->name);
			ret = -RT_ERROR;
			goto err_stop_resets;
		}

		if (eqos->max_speed) {
			ret = phy_set_supported(eqos->phy, eqos->max_speed);
			if (ret) {
				rt_kprintf("%s: phy_set_supported() failed\n", eqos->name);
				goto err_shutdown_phy;
			}
		}

		eqos->phy->node = eqos->phy_of_node;
		ret = phy_config(eqos->phy);
		if (ret < 0) {
			rt_kprintf("%s: phy_config() failed", eqos->name);
			goto err_shutdown_phy;
		}
	}

	ret = phy_startup(eqos->phy);
	if (ret < 0 && ret != -RT_ETIMEOUT) {
		rt_kprintf("%s: phy_startup() failed\n", eqos->name);
		goto err_shutdown_phy;
	}

	/*
	 * DMA SWR must be checked after PHY soft reset to ensure
	 * the PHY RX clock is restored, preventing SWR timeout.
	 */
	ret = wait_for_bit_le32(&eqos->dma_regs->mode,
				EQOS_DMA_MODE_SWR, RT_FALSE,
				eqos->config->swr_wait, RT_FALSE);
	if (ret) {
		rt_kprintf("%s: EQOS_DMA_MODE_SWR stuck\n", eqos->name);
		goto err_shutdown_phy;
	}

	ret = eqos->config->ops->eqos_calibrate_pads(eqos);
	if (ret < 0) {
		rt_kprintf("%s: eqos_calibrate_pads() failed\n", eqos->name);
		goto err_shutdown_phy;
	}
	rate = eqos->config->ops->eqos_get_tick_clk_rate(eqos);

	val = (rate / 1000000) - 1;
	writel(val, &eqos->mac_regs->us_tic_counter);

	/* Initial link setup runs synchronously before the monitor is started. */
	ret = eqos_adjust_link(eqos);
	if (ret < 0) {
		rt_kprintf("%s: eqos_adjust_link() failed\n", eqos->name);
		goto err_shutdown_phy;
	}

	/* Configure MTL */

	/* Enable Store and Forward mode for TX */
	/* Program Tx operating mode */
	setbits_le32(&eqos->mtl_regs->txq0_operation_mode,
			 EQOS_MTL_TXQ0_OPERATION_MODE_TSF |
			 (EQOS_MTL_TXQ0_OPERATION_MODE_TXQEN_ENABLED <<
			  EQOS_MTL_TXQ0_OPERATION_MODE_TXQEN_SHIFT));

	/* Transmit Queue weight */
	writel(0x10, &eqos->mtl_regs->txq0_quantum_weight);

	/* Enable Store and Forward mode for RX, since no jumbo frame */
	setbits_le32(&eqos->mtl_regs->rxq0_operation_mode,
			 EQOS_MTL_RXQ0_OPERATION_MODE_RSF);

	/* Transmit/Receive queue fifo size; use all RAM for 1 queue */
	val = readl(&eqos->mac_regs->hw_feature1);
	tx_fifo_sz = (val >> EQOS_MAC_HW_FEATURE1_TXFIFOSIZE_SHIFT) &
		EQOS_MAC_HW_FEATURE1_TXFIFOSIZE_MASK;
	rx_fifo_sz = (val >> EQOS_MAC_HW_FEATURE1_RXFIFOSIZE_SHIFT) &
		EQOS_MAC_HW_FEATURE1_RXFIFOSIZE_MASK;

	/*
	 * r/tx_fifo_sz is encoded as log2(n / 128). Undo that by shifting.
	 * r/tqs is encoded as (n / 256) - 1.
	 */
	tqs = (128 << tx_fifo_sz) / 256 - 1;
	rqs = (128 << rx_fifo_sz) / 256 - 1;

	clrsetbits_le32(&eqos->mtl_regs->txq0_operation_mode,
			EQOS_MTL_TXQ0_OPERATION_MODE_TQS_MASK <<
			EQOS_MTL_TXQ0_OPERATION_MODE_TQS_SHIFT,
			tqs << EQOS_MTL_TXQ0_OPERATION_MODE_TQS_SHIFT);
	clrsetbits_le32(&eqos->mtl_regs->rxq0_operation_mode,
			EQOS_MTL_RXQ0_OPERATION_MODE_RQS_MASK <<
			EQOS_MTL_RXQ0_OPERATION_MODE_RQS_SHIFT,
			rqs << EQOS_MTL_RXQ0_OPERATION_MODE_RQS_SHIFT);

	/* Flow control used only if each channel gets 4KB or more FIFO */
	if (rqs >= ((4096 / 256) - 1)) {
		rt_uint32_t rfd, rfa;

		setbits_le32(&eqos->mtl_regs->rxq0_operation_mode,
				 EQOS_MTL_RXQ0_OPERATION_MODE_EHFC);

		/*
		 * Set Threshold for Activating Flow Contol space for min 2
		 * frames ie, (1500 * 1) = 1500 bytes.
		 *
		 * Set Threshold for Deactivating Flow Contol for space of
		 * min 1 frame (frame size 1500bytes) in receive fifo
		 */
		if (rqs == ((4096 / 256) - 1)) {
			/*
			 * This violates the above formula because of FIFO size
			 * limit therefore overflow may occur inspite of this.
			 */
			rfd = 0x3;	/* Full-3K */
			rfa = 0x1;	/* Full-1.5K */
		} else if (rqs == ((8192 / 256) - 1)) {
			rfd = 0x6;	/* Full-4K */
			rfa = 0xa;	/* Full-6K */
		} else if (rqs == ((16384 / 256) - 1)) {
			rfd = 0x6;	/* Full-4K */
			rfa = 0x12;	/* Full-10K */
		} else {
			rfd = 0x6;	/* Full-4K */
			rfa = 0x1E;	/* Full-16K */
		}

		clrsetbits_le32(&eqos->mtl_regs->rxq0_operation_mode,
				(EQOS_MTL_RXQ0_OPERATION_MODE_RFD_MASK <<
				 EQOS_MTL_RXQ0_OPERATION_MODE_RFD_SHIFT) |
				(EQOS_MTL_RXQ0_OPERATION_MODE_RFA_MASK <<
				 EQOS_MTL_RXQ0_OPERATION_MODE_RFA_SHIFT),
				(rfd <<
				 EQOS_MTL_RXQ0_OPERATION_MODE_RFD_SHIFT) |
				(rfa <<
				 EQOS_MTL_RXQ0_OPERATION_MODE_RFA_SHIFT));
	}

	/* Configure MAC */
	clrsetbits_le32(&eqos->mac_regs->rxq_ctrl0,
			EQOS_MAC_RXQ_CTRL0_RXQ0EN_MASK <<
			EQOS_MAC_RXQ_CTRL0_RXQ0EN_SHIFT,
			eqos->config->config_mac <<
			EQOS_MAC_RXQ_CTRL0_RXQ0EN_SHIFT);

	/* Multicast and Broadcast Queue Enable */
	setbits_le32(&eqos->mac_regs->unused_0a4,
			 0x00100000);
	/* enable promise mode */
	setbits_le32(&eqos->mac_regs->unused_004[1],
			 0x1);

	/* Set TX flow control parameters */
	/* Set Pause Time */
	setbits_le32(&eqos->mac_regs->q0_tx_flow_ctrl,
			 0xffff << EQOS_MAC_Q0_TX_FLOW_CTRL_PT_SHIFT);
	/* Assign priority for TX flow control */
	clrbits_le32(&eqos->mac_regs->txq_prty_map0,
			 EQOS_MAC_TXQ_PRTY_MAP0_PSTQ0_MASK <<
			 EQOS_MAC_TXQ_PRTY_MAP0_PSTQ0_SHIFT);
	/* Assign priority for RX flow control */
	clrbits_le32(&eqos->mac_regs->rxq_ctrl2,
			 EQOS_MAC_RXQ_CTRL2_PSRQ0_MASK <<
			 EQOS_MAC_RXQ_CTRL2_PSRQ0_SHIFT);
	/* Enable flow control */
	setbits_le32(&eqos->mac_regs->q0_tx_flow_ctrl,
			 EQOS_MAC_Q0_TX_FLOW_CTRL_TFE);
	setbits_le32(&eqos->mac_regs->rx_flow_ctrl,
			 EQOS_MAC_RX_FLOW_CTRL_RFE);

	clrsetbits_le32(&eqos->mac_regs->configuration,
			EQOS_MAC_CONFIGURATION_GPSLCE |
			EQOS_MAC_CONFIGURATION_WD |
			EQOS_MAC_CONFIGURATION_JD |
			EQOS_MAC_CONFIGURATION_JE,
			EQOS_MAC_CONFIGURATION_CST |
			EQOS_MAC_CONFIGURATION_ACS);

	/* Configure DMA */

	/* Enable OSP mode */
	setbits_le32(&eqos->dma_regs->ch0_tx_control,
			 EQOS_DMA_CH0_TX_CONTROL_OSP);

	/* RX buffer size. Must be a multiple of bus width */
	clrsetbits_le32(&eqos->dma_regs->ch0_rx_control,
			EQOS_DMA_CH0_RX_CONTROL_RBSZ_MASK <<
			EQOS_DMA_CH0_RX_CONTROL_RBSZ_SHIFT,
			EQOS_MAX_PACKET_SIZE <<
			EQOS_DMA_CH0_RX_CONTROL_RBSZ_SHIFT);

	desc_pad = (eqos->desc_size - sizeof(struct eqos_desc)) /
		   eqos->config->axi_bus_width;

	setbits_le32(&eqos->dma_regs->ch0_control,
			 EQOS_DMA_CH0_CONTROL_PBLX8 |
			 (desc_pad << EQOS_DMA_CH0_CONTROL_DSL_SHIFT));

	/*
	 * Burst length must be < 1/2 FIFO size.
	 * FIFO size in tqs is encoded as (n / 256) - 1.
	 * Each burst is n * 8 (PBLX8) * 16 (AXI width) == 128 bytes.
	 * Half of n * 256 is n * 128, so pbl == tqs, modulo the -1.
	 */
	pbl = tqs + 1;
	if (pbl > 32)
		pbl = 32;
	clrsetbits_le32(&eqos->dma_regs->ch0_tx_control,
			EQOS_DMA_CH0_TX_CONTROL_TXPBL_MASK <<
			EQOS_DMA_CH0_TX_CONTROL_TXPBL_SHIFT,
			pbl << EQOS_DMA_CH0_TX_CONTROL_TXPBL_SHIFT);

	clrsetbits_le32(&eqos->dma_regs->ch0_rx_control,
			EQOS_DMA_CH0_RX_CONTROL_RXPBL_MASK <<
			EQOS_DMA_CH0_RX_CONTROL_RXPBL_SHIFT,
			8 << EQOS_DMA_CH0_RX_CONTROL_RXPBL_SHIFT);

	/* DMA performance configuration */
	val = (2 << EQOS_DMA_SYSBUS_MODE_RD_OSR_LMT_SHIFT) |
		EQOS_DMA_SYSBUS_MODE_EAME | EQOS_DMA_SYSBUS_MODE_BLEN16 |
		EQOS_DMA_SYSBUS_MODE_BLEN8 | EQOS_DMA_SYSBUS_MODE_BLEN4;
	writel(val, &eqos->dma_regs->sysbus_mode);

	/* Set up descriptors */

	rt_memset(eqos->descs, 0, eqos->desc_size * EQOS_DESCRIPTORS_NUM);

	for (i = 0; i < EQOS_DESCRIPTORS_TX; i++) {
		struct eqos_desc *tx_desc = eqos_get_desc(eqos, i, RT_FALSE);

		eqos->config->ops->eqos_flush_desc(tx_desc);
	}

	for (i = 0; i < EQOS_DESCRIPTORS_RX; i++) {
		struct eqos_desc *rx_desc = eqos_get_desc(eqos, i, RT_TRUE);
		rt_ubase_t dma_addr = eqos->rx_dma_base + i * EQOS_MAX_PACKET_SIZE;

		rx_desc->des0 = lower_32_bits(dma_addr);
		rx_desc->des1 = upper_32_bits(dma_addr);
		rx_desc->des3 = EQOS_DESC3_OWN | EQOS_DESC3_BUF1V;
		rt_hw_dmb();
		eqos->config->ops->eqos_flush_desc(rx_desc);
		eqos->config->ops->eqos_inval_buffer(eqos->rx_dma_buf +
						(i * EQOS_MAX_PACKET_SIZE),
						EQOS_MAX_PACKET_SIZE);
	}

	val = upper_32_bits(eqos->desc_dma_base);
	writel(val, &eqos->dma_regs->ch0_txdesc_list_haddress);
	writel(lower_32_bits(eqos->desc_dma_base),
		&eqos->dma_regs->ch0_txdesc_list_address);
	writel(EQOS_DESCRIPTORS_TX - 1,
		   &eqos->dma_regs->ch0_txdesc_ring_length);

	val = upper_32_bits(eqos->desc_dma_base +
		EQOS_DESCRIPTORS_TX * eqos->desc_size);
	writel(val, &eqos->dma_regs->ch0_rxdesc_list_haddress);
	writel(lower_32_bits(eqos->desc_dma_base +
		EQOS_DESCRIPTORS_TX * eqos->desc_size),
		&eqos->dma_regs->ch0_rxdesc_list_address);
	writel(EQOS_DESCRIPTORS_RX - 1,
		   &eqos->dma_regs->ch0_rxdesc_ring_length);

	/* Enable everything */
	setbits_le32(&eqos->dma_regs->ch0_tx_control,
			 EQOS_DMA_CH0_TX_CONTROL_ST);
	setbits_le32(&eqos->dma_regs->ch0_rx_control,
			 EQOS_DMA_CH0_RX_CONTROL_SR);
	setbits_le32(&eqos->mac_regs->configuration,
			 EQOS_MAC_CONFIGURATION_TE | EQOS_MAC_CONFIGURATION_RE);

	eqos_write_hwaddr(eqos);
	/* TX tail pointer not written until we need to TX a packet */
	/*
	 * Point RX tail pointer at last descriptor. Ideally, we'd point at the
	 * first descriptor, implying all descriptors were available. However,
	 * that's not distinguishable from none of the descriptors being
	 * available.
	 */
	last_rx_desc = lower_32_bits(eqos->desc_dma_base +
		(EQOS_DESCRIPTORS_NUM - 1) * eqos->desc_size);
	writel(last_rx_desc, &eqos->dma_regs->ch0_rxdesc_tail_pointer);

	eqos->started = RT_TRUE;

	/*
	 * Start link monitoring only after DMA/MAC setup is complete.
	 * The monitor is stopped before MAC/DMA register teardown.
	 */
	ret = phy_set_link_notify(eqos->phy, eqos_adjust_link);
	if (ret != RT_EOK) {
		rt_kprintf("%s: PHY monitor unavailable: %d\n", eqos->name, ret);
		goto err_stop_hw;
	}

	return RT_EOK;

err_stop_hw:
	eqos->started = RT_FALSE;
	clrbits_le32(&eqos->dma_regs->ch0_tx_control,
		EQOS_DMA_CH0_TX_CONTROL_ST);
	clrbits_le32(&eqos->mac_regs->configuration,
		EQOS_MAC_CONFIGURATION_TE | EQOS_MAC_CONFIGURATION_RE);
	clrbits_le32(&eqos->dma_regs->ch0_rx_control,
		EQOS_DMA_CH0_RX_CONTROL_SR);
#ifdef BSP_USING_IGH_ECAT
	ecdev_set_link(eqos->ecdev, 0);
#endif
err_shutdown_phy:
	/* Do not reset MAC if an active PHY monitor might still use MDIO. */
	cleanup_ret = phy_disconnect(eqos->phy);
	if (cleanup_ret != RT_EOK) {
		rt_kprintf("%s: phy_disconnect() failed: %d\n",
			eqos->name, cleanup_ret);
		return cleanup_ret;
	}
	eqos->phy = RT_NULL;
err_stop_resets:
	eqos->config->ops->eqos_stop_resets(eqos);
	eqos->reg_access_ok = RT_FALSE;
err:
	return ret;
}

static rt_err_t eqos_stop(struct eqos_device *eqos)
{
	rt_int32_t i;
	rt_err_t ret;

	if (!eqos->started)
		return RT_EOK;

	/* Stop the asynchronous control plane before tearing registers down. */
	eqos->started = RT_FALSE;
	if (eqos->phy) {
		ret = phy_disconnect(eqos->phy);
		if (ret != RT_EOK) {
			eqos->started = RT_TRUE;
			return ret;
		}
		eqos->phy = RT_NULL;
	}

	/* Disable TX DMA. */
	clrbits_le32(&eqos->dma_regs->ch0_tx_control,
		EQOS_DMA_CH0_TX_CONTROL_ST);

	/* Wait for TX packets to drain from the MTL queue. */
	for (i = 0; i < 1000000; i++) {
		rt_uint32_t val = readl(&eqos->mtl_regs->txq0_debug);
		rt_uint32_t trcsts =
			(val >> EQOS_MTL_TXQ0_DEBUG_TRCSTS_SHIFT) &
			EQOS_MTL_TXQ0_DEBUG_TRCSTS_MASK;
		rt_uint32_t txqsts = val & EQOS_MTL_TXQ0_DEBUG_TXQSTS;

		if ((trcsts != 1) && !txqsts)
			break;
	}

	/* Turn off MAC TX/RX. */
	clrbits_le32(&eqos->mac_regs->configuration,
		EQOS_MAC_CONFIGURATION_TE | EQOS_MAC_CONFIGURATION_RE);

	/* Wait for RX packets to drain from the MTL queue. */
	for (i = 0; i < 1000000; i++) {
		rt_uint32_t val = readl(&eqos->mtl_regs->rxq0_debug);
		rt_uint32_t prxq =
			(val >> EQOS_MTL_RXQ0_DEBUG_PRXQ_SHIFT) &
			EQOS_MTL_RXQ0_DEBUG_PRXQ_MASK;
		rt_uint32_t rxqsts =
			(val >> EQOS_MTL_RXQ0_DEBUG_RXQSTS_SHIFT) &
			EQOS_MTL_RXQ0_DEBUG_RXQSTS_MASK;

		if (!prxq && !rxqsts)
			break;
	}

	clrbits_le32(&eqos->dma_regs->ch0_rx_control,
		EQOS_DMA_CH0_RX_CONTROL_SR);

	eqos_powerdown(eqos);

#ifdef BSP_USING_IGH_ECAT
	ecdev_set_link(eqos->ecdev, 0);
#endif

	eqos->config->ops->eqos_stop_resets(eqos);
	eqos->reg_access_ok = RT_FALSE;

	return RT_EOK;
}

static rt_err_t eqos_send(struct eqos_device *eqos,
		const void *packet, rt_size_t length)
{
	struct eqos_desc *tx_desc;
	rt_uint8_t *tx_buf;
	rt_uint32_t index;
	rt_ubase_t dma_addr;

	index = eqos->tx_desc_idx;
	tx_desc = eqos_get_desc(eqos, index, RT_FALSE);
	eqos->config->ops->eqos_inval_desc(tx_desc);

	/* The ring is non-blocking: the owner retries on the next cycle. */
	if (tx_desc->des3 & EQOS_DESC3_OWN)
		return -RT_EBUSY;

	tx_buf = (rt_uint8_t *)eqos->tx_dma_buf + (index * EQOS_MAX_PACKET_SIZE);

	rt_memcpy(tx_buf, packet, length);
	eqos->config->ops->eqos_flush_buffer(tx_buf, length);

	dma_addr = eqos->tx_dma_base + index * EQOS_MAX_PACKET_SIZE;
	tx_desc->des0 = lower_32_bits(dma_addr);
	tx_desc->des1 = upper_32_bits(dma_addr);
	tx_desc->des2 = (rt_uint32_t)length;

	/* Descriptor contents must be visible before ownership reaches DMA. */
	rt_hw_dmb();

	tx_desc->des3 = EQOS_DESC3_OWN | EQOS_DESC3_FD |
		EQOS_DESC3_LD | (rt_uint32_t)length;
	eqos->config->ops->eqos_flush_desc(tx_desc);

	eqos->tx_desc_idx = (index + 1U) % EQOS_DESCRIPTORS_TX;
	writel(lower_32_bits(eqos->desc_dma_base +
			eqos->tx_desc_idx * eqos->desc_size),
		&eqos->dma_regs->ch0_txdesc_tail_pointer);

	return RT_EOK;
}

static void eqos_rx_rearm(struct eqos_device *eqos, rt_uint32_t index)
{
	struct eqos_desc *rx_desc;
	rt_uint8_t *rx_buf;
	rt_ubase_t dma_addr;

	rx_desc = eqos_get_desc(eqos, index, RT_TRUE);
	rx_buf = (rt_uint8_t *)eqos->rx_dma_buf +
		(index * EQOS_MAX_PACKET_SIZE);

	/* Drop CPU cache lines before DMA owns the receive buffer again. */
	eqos->config->ops->eqos_inval_buffer(rx_buf, EQOS_MAX_PACKET_SIZE);

	dma_addr = eqos->rx_dma_base + index * EQOS_MAX_PACKET_SIZE;
	rx_desc->des0 = lower_32_bits(dma_addr);
	rx_desc->des1 = upper_32_bits(dma_addr);
	rx_desc->des2 = 0;
	rt_hw_dmb();
	rx_desc->des3 = EQOS_DESC3_OWN | EQOS_DESC3_BUF1V;
	eqos->config->ops->eqos_flush_desc(rx_desc);

	/* Tell DMA that this descriptor is available again. */
	writel(lower_32_bits(eqos->desc_dma_base +
		(EQOS_DESCRIPTORS_TX + index) * eqos->desc_size),
		&eqos->dma_regs->ch0_rxdesc_tail_pointer);
}

static rt_err_t eqos_check_rx_desc(struct eqos_device *eqos,
		const struct eqos_desc *rx_desc, rt_size_t *frame_len)
{
#define EQOS_RX_DEBUG 0

	rt_uint32_t status = rx_desc->des3;

	(void)eqos;

	if (status & EQOS_DESC3_OWN)
		return -RT_EBUSY;

	*frame_len = status & 0x7fffU;

	/* RX write-back bit 24 indicates CRC error, not BUF1V. */
	if (status & EQOS_DESC3_ES) {
#if EQOS_RX_DEBUG
		rt_uint32_t status2 = rx_desc->des2;

		rt_kprintf("%s: RX error des3=0x%08x des2=0x%08x len=%u "
			"[CRC=%u Giant=%u Watchdog=%u Overflow=%u "
			"Receive=%u Dribble=%u DAF=%u SAF=%u]\n",
			eqos->name, status, status2, (unsigned int)*frame_len,
			(unsigned int)!!(status & EQOS_DESC3_CE),
			(unsigned int)!!(status & EQOS_DESC3_GP),
			(unsigned int)!!(status & EQOS_DESC3_RWT),
			(unsigned int)!!(status & EQOS_DESC3_OE),
			(unsigned int)!!(status & EQOS_DESC3_RE),
			(unsigned int)!!(status & EQOS_DESC3_DE),
			(unsigned int)!!(status2 & EQOS_DESC2_DAF),
			(unsigned int)!!(status2 & EQOS_DESC2_SAF));
#endif
		return -RT_ERROR;
	}

	/* Only complete, single-buffer RX frames are supported. */
	if (!(status & EQOS_DESC3_FD) || !(status & EQOS_DESC3_LD) ||
		*frame_len == 0 || *frame_len > EQOS_MAX_PACKET_SIZE) {
#if EQOS_RX_DEBUG
		rt_kprintf("%s: invalid RX descriptor status=0x%08x len=%u\n",
			eqos->name, status, (unsigned int)*frame_len);
#endif
		return -RT_ERROR;
	}

	return RT_EOK;
}

static rt_int32_t eqos_recv(struct eqos_device *eqos,
		void *frame, rt_size_t capacity)
{
	struct eqos_desc *rx_desc;
	rt_uint8_t *rx_buf;
	rt_uint32_t index;
	rt_size_t frame_len;
	rt_err_t ret;

	index = eqos->rx_desc_idx;
	rx_desc = eqos_get_desc(eqos, index, RT_TRUE);
	eqos->config->ops->eqos_inval_desc(rx_desc);

	ret = eqos_check_rx_desc(eqos, rx_desc, &frame_len);
	if (ret != RT_EOK) {
		if (ret != -RT_EBUSY) {
			eqos_rx_rearm(eqos, index);
			eqos->rx_desc_idx = (index + 1U) % EQOS_DESCRIPTORS_RX;
		}
		return ret;
	}

	if (frame_len > capacity) {
		rt_kprintf("%s: RX frame too large (%u > %u)\n",
			   eqos->name, (unsigned)frame_len, (unsigned)capacity);
		eqos_rx_rearm(eqos, index);
		eqos->rx_desc_idx = (index + 1U) % EQOS_DESCRIPTORS_RX;
		return -RT_EINVAL;
	}

	rx_buf = (rt_uint8_t *)eqos->rx_dma_buf +
		(index * EQOS_MAX_PACKET_SIZE);
	eqos->config->ops->eqos_inval_buffer(rx_buf, frame_len);
	rt_memcpy(frame, rx_buf, frame_len);

	/* Copy and descriptor return are a single owner-thread transaction. */
	eqos_rx_rearm(eqos, index);
	eqos->rx_desc_idx = (index + 1U) % EQOS_DESCRIPTORS_RX;

	return (rt_int32_t)frame_len;
}

static rt_err_t eqos_get_hwaddr(struct eqos_device *eqos, rt_uint8_t *mac)
{
	struct eth_pdata *plat = eqos->plat_data;
	rt_err_t ret;

	/* Hardware MAC registers may be inaccessible while the block is reset. */
	if (eqos->config->reg_access_always_ok || eqos->reg_access_ok) {
		ret = eqos->config->ops->eqos_get_enetaddr(eqos);
		if (ret < 0)
			return ret;
	}

	if (!is_valid_ethaddr(plat->enetaddr))
		return -RT_ERROR;

	rt_memcpy(mac, plat->enetaddr, ETH_ALEN);

	return RT_EOK;
}

static rt_err_t eqos_set_hwaddr(struct eqos_device *eqos, const rt_uint8_t *mac)
{
	struct eth_pdata *plat = eqos->plat_data;

	if (eqos->started)
		return RT_EBUSY;

	rt_memcpy(plat->enetaddr, mac, ETH_ALEN);

	return RT_EOK;
}

rt_err_t eqos_set_mac_loopback(struct eqos_device *eqos, rt_bool_t enable)
{
	rt_uint32_t val;

	if (!eqos->started)
		return -RT_EINVAL;

	val = eqos_readl(eqos, EQOS_MAC_REGS_BASE);

	if (enable)
		val |= GMAC_CONFIG_LM;
	else
		val &= ~GMAC_CONFIG_LM;

	eqos_writel(eqos, EQOS_MAC_REGS_BASE, val);

	return RT_EOK;
}

rt_err_t eqos_set_phy_loopback(struct eqos_device *eqos, rt_bool_t enable)
{
	if (!eqos->started || !eqos->phy)
		return -RT_EINVAL;

	return phy_loopback(eqos->phy, enable);
}

static rt_err_t eqos_probe_resources_core(struct eqos_device *eqos)
{
	rt_err_t ret;

	eqos->descs = eqos_alloc_descs(eqos, EQOS_DESCRIPTORS_NUM);
	if (!eqos->descs) {
		rt_kprintf("%s: eqos_alloc_descs() failed\n", eqos->node_name);
		ret = -RT_ENOMEM;
		goto err;
	}

	eqos->tx_dma_buf = rt_malloc_align(EQOS_TX_BUFFER_SIZE, EQOS_BUFFER_ALIGN);
	if (!eqos->tx_dma_buf) {
		rt_kprintf("%s: rt_malloc_align(tx_dma_buf) failed\n", eqos->node_name);
		ret = -RT_ENOMEM;
		goto err_free_descs;
	}

	eqos->rx_dma_buf = rt_malloc_align(EQOS_RX_BUFFER_SIZE, EQOS_BUFFER_ALIGN);
	if (!eqos->rx_dma_buf) {
		rt_kprintf("%s: rt_malloc_align(rx_dma_buf) failed\n", eqos->node_name);
		ret = -RT_ENOMEM;
		goto err_free_tx_dma_buf;
	}

	eqos->rx_pkt = rt_malloc_align(EQOS_MAX_PACKET_SIZE, EQOS_BUFFER_ALIGN);
	if (!eqos->rx_pkt) {
		rt_kprintf("%s: rt_malloc_align(rx_pkt) failed\n", eqos->node_name);
		ret = -RT_ENOMEM;
		goto err_free_rx_dma_buf;
	}

	/* Each DMA allocation must be physically contiguous. */
	eqos->desc_dma_base = eqos_dma_addr(eqos->descs);
	eqos->tx_dma_base = eqos_dma_addr(eqos->tx_dma_buf);
	eqos->rx_dma_base = eqos_dma_addr(eqos->rx_dma_buf);

	if (eqos->config && eqos->config->ops && eqos->config->ops->eqos_inval_buffer) {
		eqos->config->ops->eqos_inval_buffer(eqos->rx_dma_buf,
						EQOS_MAX_PACKET_SIZE * EQOS_DESCRIPTORS_RX);
	}

	return RT_EOK;

err_free_rx_dma_buf:
	rt_free_align(eqos->rx_dma_buf);
	eqos->rx_dma_buf = RT_NULL;

err_free_tx_dma_buf:
	rt_free_align(eqos->tx_dma_buf);
	eqos->tx_dma_buf = RT_NULL;

err_free_descs:
	eqos_free_descs(eqos->descs);
	eqos->descs = RT_NULL;

err:
	return ret;
}

static rt_err_t eqos_remove_resources_core(struct eqos_device *eqos)
{
	if (eqos->rx_pkt) {
		rt_free_align(eqos->rx_pkt);
		eqos->rx_pkt = RT_NULL;
	}

	if (eqos->rx_dma_buf) {
		rt_free_align(eqos->rx_dma_buf);
		eqos->rx_dma_buf = RT_NULL;
	}

	if (eqos->tx_dma_buf) {
		rt_free_align(eqos->tx_dma_buf);
		eqos->tx_dma_buf = RT_NULL;
	}

	if (eqos->descs) {
		eqos_free_descs(eqos->descs);
		eqos->descs = RT_NULL;
	}

	return RT_EOK;
}

#ifdef BSP_USING_IGH_ECAT
static rt_err_t ec_eqos_open(struct mini_netdev *netdev)
{
	struct eqos_device *eqos = netdev->user_data;
	rt_err_t ret;

	ret = rt_mutex_take(&eqos->lifecycle_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		return ret;

	ret = eqos_start(eqos);
	rt_mutex_release(&eqos->lifecycle_lock);
	return ret;
}

static rt_err_t ec_eqos_close(struct mini_netdev *netdev)
{
	struct eqos_device *eqos = netdev->user_data;
	rt_err_t ret;

	ret = rt_mutex_take(&eqos->lifecycle_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		return ret;

	ret = eqos_stop(eqos);
	rt_mutex_release(&eqos->lifecycle_lock);
	return ret;
}

static rt_err_t ec_eqos_send(struct mini_netdev *netdev, void *buffer,
		rt_size_t size)
{
	struct eqos_device *eqos = netdev->user_data;

	if (!buffer || size == 0 || size > EQOS_MAX_PACKET_SIZE)
		return -RT_EINVAL;

	if (!eqos->started)
		return -RT_EBUSY;

	return eqos_send(eqos, buffer, size);
}

static rt_int32_t ec_eqos_recv(struct mini_netdev *netdev, void *buffer,
		rt_size_t size)
{
	struct eqos_device *eqos = netdev->user_data;

	if (!buffer || size == 0)
		return -RT_EINVAL;

	if (!eqos->started)
		return -RT_EBUSY;

	return eqos_recv(eqos, buffer, size);
}

void eqos_ec_poll(struct mini_netdev *netdev)
{
	struct eqos_device *eqos = netdev->user_data;
	rt_int32_t len;
	int i;

	if (!eqos->started)
		return;

	for (i = 0; i < 128; ++i) {
		len = eqos_recv(eqos, eqos->rx_pkt, EQOS_MAX_PACKET_SIZE);
		if (len == -RT_EBUSY)
			break;
		if (len < 0)
			continue;
		if (len < ETH_ZLEN)
			continue;

		ecdev_receive(eqos->ecdev, eqos->rx_pkt, (size_t)len);
	}
}
#elif !defined(RT_USING_SOEM)
static rt_err_t rt_eqos_open(rt_device_t dev, rt_uint16_t oflag)
{
	struct eqos_device *eqos = dev->user_data;
	rt_err_t ret;

	(void)oflag;
	ret = rt_mutex_take(&eqos->lifecycle_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		return ret;

	ret = rt_mutex_take(&eqos->tx_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		goto out_lifecycle;

	ret = rt_mutex_take(&eqos->rx_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		goto out_tx;

	ret = eqos_start(eqos);
	rt_mutex_release(&eqos->rx_lock);
out_tx:
	rt_mutex_release(&eqos->tx_lock);
out_lifecycle:
	rt_mutex_release(&eqos->lifecycle_lock);
	return ret;
}

static rt_err_t rt_eqos_close(rt_device_t dev)
{
	struct eqos_device *eqos = dev->user_data;
	rt_err_t ret;

	ret = rt_mutex_take(&eqos->lifecycle_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		return ret;

	ret = rt_mutex_take(&eqos->tx_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		goto out_lifecycle;

	ret = rt_mutex_take(&eqos->rx_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		goto out_tx;

	ret = eqos_stop(eqos);
	rt_mutex_release(&eqos->rx_lock);
out_tx:
	rt_mutex_release(&eqos->tx_lock);
out_lifecycle:
	rt_mutex_release(&eqos->lifecycle_lock);
	return ret;
}

static rt_ssize_t rt_eqos_read(rt_device_t dev, rt_off_t pos,
		void *buffer, rt_size_t size)
{
	struct eqos_device *eqos = dev->user_data;
	rt_int32_t ret;

	(void)pos;
	if (!buffer || size == 0)
		return -RT_EINVAL;

	ret = rt_mutex_take(&eqos->rx_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		return ret;

	if (!eqos->started) {
		rt_mutex_release(&eqos->rx_lock);
		return -RT_EBUSY;
	}

	ret = eqos_recv(eqos, buffer, size);
	rt_mutex_release(&eqos->rx_lock);
	return (ret == -RT_EBUSY) ? 0 : ret;
}

static rt_ssize_t rt_eqos_write(rt_device_t dev, rt_off_t pos,
		const void *buffer, rt_size_t size)
{
	struct eqos_device *eqos = dev->user_data;
	rt_err_t ret;

	(void)pos;
	if (!buffer || size == 0 || size > EQOS_MAX_PACKET_SIZE)
		return -RT_EINVAL;

	ret = rt_mutex_take(&eqos->tx_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		return ret;

	if (!eqos->started) {
		rt_mutex_release(&eqos->tx_lock);
		return -RT_EBUSY;
	}

	ret = eqos_send(eqos, buffer, size);
	rt_mutex_release(&eqos->tx_lock);
	if (ret != RT_EOK)
		return ret;

	return (rt_ssize_t)size;
}

static rt_err_t rt_eqos_control(rt_device_t dev, int cmd, void *args)
{
	struct eqos_device *eqos = dev->user_data;
	rt_err_t ret;

	ret = rt_mutex_take(&eqos->lifecycle_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		return ret;

	/* GET_MAC also works before the GMAC has been opened. */
	switch (cmd) {
	case CMD_SET_MAC:
		ret = args ? eqos_set_hwaddr(eqos, args) : -RT_EINVAL;
		break;
	case CMD_GET_MAC:
		ret = args ? eqos_get_hwaddr(eqos, args) : -RT_EINVAL;
		break;
	case CMD_ENABLE_MAC_LOOPBACK:
	case CMD_DISABLE_MAC_LOOPBACK:
		/*
		 * MAC loopback is only for debugging. On SMP, changing
		 * MAC_CONFIG here races with the PHY monitor's
		 * eqos_adjust_link(). Keep this command disabled rather
		 * than add locking overhead for a test-only feature.
		 * Re-enable only in a controlled debug configuration.
		 */
		rt_kprintf("%s: MAC loopback not supported\n", eqos->name);
		ret = -RT_ENOSYS;
		break;
	case CMD_ENABLE_PHY_LOOPBACK:
		ret = eqos_set_phy_loopback(eqos, RT_TRUE);
		break;
	case CMD_DISABLE_PHY_LOOPBACK:
		ret = eqos_set_phy_loopback(eqos, RT_FALSE);
		break;
	default:
		ret = -RT_EINVAL;
		break;
	}

	rt_mutex_release(&eqos->lifecycle_lock);
	return ret;
}

rt_bool_t eqos_is_gmac_device(rt_device_t dev)
{
	if (!dev || dev->type != RT_Device_Class_NetIf)
		return RT_FALSE;

#ifdef RT_USING_DEVICE_OPS
	if (!dev->ops || dev->ops->control != rt_eqos_control)
		return RT_FALSE;
#else
	if (dev->control != rt_eqos_control)
		return RT_FALSE;
#endif

	return dev->user_data != RT_NULL;
}
#endif

static rt_err_t eqos_parent_init(struct eqos_device *eqos)
{
#ifndef RT_USING_SOEM
	rt_err_t ret = RT_EOK;
#endif

	if (!eqos)
		return -RT_EINVAL;
#ifdef RT_USING_SOEM
	/* No rt_device is registered when SOEM owns the GMAC build. */
	return RT_EOK;
#elif defined(BSP_USING_IGH_ECAT)
	eqos->parent = rt_calloc(1, sizeof(struct mini_netdev));
	if (!eqos->parent) {
		rt_kprintf("%s: failed to allocate mini_netdev\n", eqos->node_name);
		return -RT_ENOMEM;
	}

	eqos->parent->open    = ec_eqos_open;
	eqos->parent->close   = ec_eqos_close;
	eqos->parent->send    = ec_eqos_send;
	eqos->parent->recv    = ec_eqos_recv;

	eqos->parent->user_data = eqos;

	rt_memcpy(eqos->parent->mac_addr, eqos->plat_data->enetaddr, ETH_ALEN);

	eqos->ecdev = ecdev_offer(eqos->parent, eqos_ec_poll);
	if (!eqos->ecdev) {
		rt_kprintf("%s: Failed to register EtherCAT device\n", eqos->node_name);
		rt_free(eqos->parent);
		return -RT_ERROR;
	}

	ret = ecdev_open(eqos->ecdev);
	if (ret) {
		ecdev_withdraw(eqos->ecdev);
		rt_free(eqos->parent);
		return -RT_ERROR;
	}
	rt_kprintf("%s: EtherCAT device registered\n", eqos->node_name);

#else
	eqos->parent = rt_calloc(1, sizeof(struct rt_device));
	if (!eqos->parent) {
		rt_kprintf("%s: failed to allocate rt_device\n", eqos->node_name);
		return -RT_ENOMEM;
	}

	eqos->parent->type = RT_Device_Class_NetIf;
	eqos->parent->flag = RT_DEVICE_FLAG_RDWR;
#ifdef RT_DEVICE_FLAG_STANDALONE
	eqos->parent->flag |= RT_DEVICE_FLAG_STANDALONE;
#endif
	eqos->parent->open_flag = 0;

#ifdef RT_USING_DEVICE_OPS
	static const struct rt_device_ops rt_eqos_dev_ops = {
		.init = RT_NULL,
		.open = rt_eqos_open,
		.close = rt_eqos_close,
		.read = rt_eqos_read,
		.write = rt_eqos_write,
		.control = rt_eqos_control,
	};
	eqos->parent->ops = &rt_eqos_dev_ops;
#else
	eqos->parent->init = RT_NULL;
	eqos->parent->open = rt_eqos_open;
	eqos->parent->close = rt_eqos_close;
	eqos->parent->read = rt_eqos_read;
	eqos->parent->write = rt_eqos_write;
	eqos->parent->control = rt_eqos_control;
#endif
	eqos->parent->user_data = eqos;

	ret = rt_device_register(eqos->parent, eqos->name, eqos->parent->flag);
	if (ret != RT_EOK) {
		rt_free(eqos->parent);
		eqos->parent = RT_NULL;
		return ret;
	}
#endif
	return RT_EOK;
}

static void eqos_parent_deinit(struct eqos_device *eqos)
{
	if (!eqos)
		return;
#ifdef RT_USING_SOEM
	/* Raw devices are detached from the static registry during remove. */
	return;
#elif defined(BSP_USING_IGH_ECAT)
	if (eqos->parent) {
		ecdev_close(eqos->ecdev);
		ecdev_withdraw(eqos->ecdev);
		rt_free(eqos->parent);
		eqos->parent = RT_NULL;
	}
#else
	if (eqos->parent) {
		rt_device_unregister(eqos->parent);
		rt_free(eqos->parent);
		eqos->parent = RT_NULL;
	}
#endif
}

#ifdef RT_USING_SOEM
#ifndef SOEM_GMAC_DEFAULT_DEVICE
#define SOEM_GMAC_DEFAULT_DEVICE "eqos0"
#endif

/*
 * SOEM TX/RX rings are serialized by tx_lock/rx_lock. Open and close
 * acquire both locks before starting/stopping DMA to exclude in-flight I/O.
 * Lock order: lifecycle_lock -> tx_lock -> rx_lock.
 */
static struct eqos_device *eqos_find_raw_device(const char *name)
{
	struct eqos_device *eqos;

	for (eqos = g_eqos_raw_devices; eqos; eqos = eqos->raw_next) {
		if (rt_strcmp(eqos->name, name) == 0)
			return eqos;
	}

	return RT_NULL;
}

int soem_nic_open(const char *ifname, const uint8_t *source_mac)
{
	const char *name = (ifname && ifname[0]) ? ifname : SOEM_GMAC_DEFAULT_DEVICE;
	struct eqos_device *eqos;
	rt_err_t ret;

	(void)source_mac;

	/* The SOEM control interface is called by one control context. */
	if (g_soem_eqos)
		return rt_strcmp(g_soem_eqos->name, name) == 0 ? 0 : -RT_EBUSY;

	eqos = eqos_find_raw_device(name);
	if (!eqos) {
		rt_kprintf("SOEM GMAC %s not found\n", name);
		return -RT_ENOENT;
	}

	ret = rt_mutex_take(&eqos->lifecycle_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		return ret;

	ret = rt_mutex_take(&eqos->tx_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		goto out_lifecycle;

	ret = rt_mutex_take(&eqos->rx_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		goto out_tx;

	ret = eqos_start(eqos);
	if (ret == RT_EOK)
		g_soem_eqos = eqos;
	rt_mutex_release(&eqos->rx_lock);
out_tx:
	rt_mutex_release(&eqos->tx_lock);
out_lifecycle:
	rt_mutex_release(&eqos->lifecycle_lock);
	if (ret != RT_EOK)
		rt_kprintf("SOEM GMAC %s open failed: %d\n", name, ret);

	return ret == RT_EOK ? 0 : ret;
}

int soem_nic_close(void)
{
	struct eqos_device *eqos = g_soem_eqos;
	rt_err_t ret;

	if (!eqos)
		return 0;

	ret = rt_mutex_take(&eqos->lifecycle_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		return ret;

	ret = rt_mutex_take(&eqos->tx_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		goto out_lifecycle;

	ret = rt_mutex_take(&eqos->rx_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		goto out_tx;

	ret = eqos_stop(eqos);
	if (ret == RT_EOK)
		g_soem_eqos = RT_NULL;
	rt_mutex_release(&eqos->rx_lock);
out_tx:
	rt_mutex_release(&eqos->tx_lock);
out_lifecycle:
	rt_mutex_release(&eqos->lifecycle_lock);

	return ret == RT_EOK ? 0 : ret;
}

int soem_nic_send(const void *frame, size_t length)
{
	struct eqos_device *eqos = g_soem_eqos;
	rt_err_t ret;

	if (!eqos || !frame || length == 0 || length > EQOS_MAX_PACKET_SIZE)
		return -RT_EINVAL;

	ret = rt_mutex_take(&eqos->tx_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		return ret;

	if (!eqos->started) {
		rt_mutex_release(&eqos->tx_lock);
		return -RT_EBUSY;
	}

	ret = eqos_send(eqos, frame, length);
	rt_mutex_release(&eqos->tx_lock);
	return ret == RT_EOK ? (int)length : ret;
}

int soem_nic_recv(void *frame, size_t capacity)
{
	struct eqos_device *eqos = g_soem_eqos;
	rt_int32_t ret;

	if (!eqos || !frame || capacity == 0)
		return -RT_EINVAL;
	ret = rt_mutex_take(&eqos->rx_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		return ret;

	if (!eqos->started) {
		rt_mutex_release(&eqos->rx_lock);
		return -RT_EBUSY;
	}

	ret = eqos_recv(eqos, frame, capacity);
	rt_mutex_release(&eqos->rx_lock);
	return ret == -RT_EBUSY ? 0 : ret;
}
#endif /* RT_USING_SOEM */

static rt_bool_t mac_is_zero(const rt_uint8_t *mac)
{
	rt_uint8_t i;

	for (i = 0; i < ETH_ALEN; i++)
		if (mac[i])
			return RT_FALSE;

	return RT_TRUE;
}

static rt_bool_t mac_is_broadcast(const rt_uint8_t *mac)
{
	rt_uint8_t i;

	for (i = 0; i < ETH_ALEN; i++)
		if (mac[i] != 0xff)
			return RT_FALSE;

	return RT_TRUE;
}

static rt_err_t parse_mac_address(struct eqos_device *eqos)
{
	static rt_uint32_t mac_base;
	static rt_uint32_t mac_next;
	static rt_bool_t mac_initialized = RT_FALSE;

	struct eth_pdata *plat = eqos->plat_data;
	rt_ssize_t mac_len = 0;
	const void *mac;
	rt_uint64_t seed;
	rt_uint32_t suffix;

	mac = rt_ofw_prop_read_raw(eqos->node, "local-mac-address", &mac_len);
	if (!mac)
		mac = rt_ofw_prop_read_raw(eqos->node, "mac-address", &mac_len);

	if (mac && mac_len == ETH_ALEN &&
	    is_valid_ethaddr((const rt_uint8_t *)mac)) {
		rt_memcpy(plat->enetaddr, mac, ETH_ALEN);
		return RT_EOK;
	}

	if (!mac_initialized) {
		/* Mix the 64-bit rdtime counter using MurmurHash3 fmix64. */
		seed = (rt_uint64_t)rdtime();

		seed ^= seed >> 33;
		seed *= 0xff51afd7ed558ccdULL;
		seed ^= seed >> 33;
		seed *= 0xc4ceb9fe1a85ec53ULL;
		seed ^= seed >> 33;

		mac_base = (rt_uint32_t)(seed & 0x00fffffcU);
		mac_initialized = RT_TRUE;
	}

	suffix = (mac_base + mac_next++) & 0x00ffffffU;

	plat->enetaddr[0] = 0xFE;
	plat->enetaddr[1] = 0xFE;
	plat->enetaddr[2] = 0xFE;
	plat->enetaddr[3] = (rt_uint8_t)(suffix >> 16);
	plat->enetaddr[4] = (rt_uint8_t)(suffix >> 8);
	plat->enetaddr[5] = (rt_uint8_t)suffix;

	rt_kprintf("%s: no valid MAC in DT, using %02x:%02x:%02x:%02x:%02x:%02x\n",
		   eqos->name, plat->enetaddr[0], plat->enetaddr[1],
		   plat->enetaddr[2], plat->enetaddr[3], plat->enetaddr[4],
		   plat->enetaddr[5]);

	return RT_EOK;
}

static int g_eqos_index;

static rt_err_t eqos_platform_probe(struct rt_platform_device *pdev)
{
	struct rt_device *dev = &pdev->parent;
	struct rt_ofw_node *np = dev->ofw_node;
	struct eqos_device *eqos;
	const struct eqos_config *config;
	rt_err_t ret;

	/* Platform bus passes the matched compatible entry through pdev->id. */
	if (!np || !pdev->id || !pdev->id->data)
		return -RT_EINVAL;

	config = pdev->id->data;
	if (!config->ops)
		return -RT_EINVAL;

	eqos = rt_calloc(1, sizeof(*eqos));
	if (!eqos)
		return -RT_ENOMEM;

	eqos->plat_data = rt_calloc(1, sizeof(*eqos->plat_data));
	if (!eqos->plat_data)
	{
		ret = -RT_ENOMEM;
		goto err_free_eqos;
	}

	ret = eqos_sync_init(eqos);
	if (ret != RT_EOK)
		goto err_free_plat_data;

	eqos->pdev = pdev;
	eqos->node = np;
	eqos->node_name = rt_ofw_node_name(np);
	eqos->config = config;
	eqos->regs = (uintptr_t)rt_dm_dev_iomap(dev, 0);
	if (!eqos->regs)
	{
		rt_kprintf("%s: failed to map GMAC registers\n", eqos->node_name);
		ret = -RT_EIO;
		goto err_sync_deinit;
	}

	eqos->mac_regs = (void *)(eqos->regs + EQOS_MAC_REGS_BASE);
	eqos->mtl_regs = (void *)(eqos->regs + EQOS_MTL_REGS_BASE);
	eqos->dma_regs = (void *)(eqos->regs + EQOS_DMA_REGS_BASE);
	(void)rt_ofw_prop_read_u32(np, "max-speed", &eqos->max_speed);

	rt_snprintf(eqos->name, sizeof(eqos->name), "eqos%d", g_eqos_index++);

#ifdef RT_USING_PINCTRL
	ret = rt_pin_ctrl_confs_apply_by_name(dev, "default");
	if (ret < 0 && ret != -RT_ENOENT)
		rt_kprintf("%s: default pinctrl apply failed: %d\n", eqos->name, ret);
#endif

	ret = parse_mac_address(eqos);
	if (ret != RT_EOK)
		goto err_unmap;

	ret = eqos_probe_resources_core(eqos);
	if (ret != RT_EOK)
		goto err_unmap;

	ret = eqos->config->ops->eqos_probe_resources(eqos);
	if (ret != RT_EOK)
		goto err_remove_core;

	ret = eqos->config->ops->eqos_start_clks(eqos);
	if (ret != RT_EOK)
		goto err_remove_platform;

	eqos->mii = mdio_alloc();
	if (!eqos->mii)
	{
		ret = -RT_ENOMEM;
		goto err_stop_clks;
	}

	eqos->mii->read = eqos_mdio_read;
	eqos->mii->write = eqos_mdio_write;
	eqos->mii->priv = eqos;
	rt_strncpy(eqos->mii->name, eqos->name, MDIO_NAME_LEN - 1);

	ret = eqos_parent_init(eqos);
	if (ret != RT_EOK)
		goto err_free_mdio;

	dev->user_data = eqos;
#ifdef RT_USING_SOEM
	/* Probes run at boot. The raw-only registry is private to SOEM mode. */
	eqos->raw_next = g_eqos_raw_devices;
	g_eqos_raw_devices = eqos;
	rt_kprintf("%s: EQoS SOEM raw NIC ready\n", eqos->name);
#else
	rt_kprintf("%s: EQoS device ready\n", eqos->name);
#endif
	return RT_EOK;

err_free_mdio:
	mdio_free(eqos->mii);
	eqos->mii = RT_NULL;
err_stop_clks:
	eqos->config->ops->eqos_stop_clks(eqos);
err_remove_platform:
	eqos->config->ops->eqos_remove_resources(eqos);
err_remove_core:
	eqos_remove_resources_core(eqos);
err_unmap:
	rt_iounmap((void *)eqos->regs);
err_sync_deinit:
	eqos_sync_deinit(eqos);
err_free_plat_data:
	rt_free(eqos->plat_data);
err_free_eqos:
	rt_free(eqos);
	return ret;
}

static rt_err_t eqos_platform_remove(struct rt_platform_device *pdev)
{
	struct rt_device *dev = pdev ? &pdev->parent : RT_NULL;
	struct eqos_device *eqos = dev ? dev->user_data : RT_NULL;
	rt_err_t ret = RT_EOK;

	if (!eqos)
		return RT_EOK;

#ifdef RT_USING_SOEM
	if (g_soem_eqos == eqos)
		return -RT_EBUSY;
#endif

	ret = rt_mutex_take(&eqos->lifecycle_lock, RT_WAITING_FOREVER);
	if (ret != RT_EOK)
		return ret;

#ifndef BSP_USING_IGH_ECAT
	/* The caller must close the RT-Device/SOEM NIC before removal. */
	if (eqos->started) {
		rt_mutex_release(&eqos->lifecycle_lock);
		return -RT_EBUSY;
	}
#endif
	if (eqos->started)
		ret = eqos_stop(eqos);
	rt_mutex_release(&eqos->lifecycle_lock);
	if (ret != RT_EOK)
		return ret;

#ifdef RT_USING_SOEM
	/* No packet path may run while a platform device is removed. */
	{
		struct eqos_device **next = &g_eqos_raw_devices;
		while (*next && *next != eqos)
			next = &(*next)->raw_next;
		if (*next == eqos)
			*next = eqos->raw_next;
	}
#endif
	eqos_parent_deinit(eqos);

	if (eqos->mii)
		mdio_free(eqos->mii);

	if (eqos->phy_of_node)
		rt_ofw_node_put(eqos->phy_of_node);

	if (eqos->config && eqos->config->ops) {
		if (eqos->config->ops->eqos_stop_clks)
			eqos->config->ops->eqos_stop_clks(eqos);
		if (eqos->config->ops->eqos_remove_resources)
			eqos->config->ops->eqos_remove_resources(eqos);
	}

	eqos_remove_resources_core(eqos);

	if (eqos->regs)
		rt_iounmap((void *)eqos->regs);

	rt_free(eqos->plat_data);
	eqos_sync_deinit(eqos);
	rt_free(eqos);
	dev->user_data = RT_NULL;

	return RT_EOK;
}

/* Each compatible provides its platform-specific EQoS configuration. */
static const struct rt_ofw_node_id eqos_ofw_ids[] =
{
	{ .compatible = "spacemit,k3-gmac", .data = &k3_eqos_config },
	{ /* sentinel */ }
};

static struct rt_platform_driver eqos_platform_driver =
{
	.name = "dwc-eth-qos",
	.ids = eqos_ofw_ids,
	.probe = eqos_platform_probe,
	.remove = eqos_platform_remove,
};

static int eqos_platform_driver_init(void)
{
	return rt_platform_driver_register(&eqos_platform_driver);
}
INIT_DEVICE_EXPORT(eqos_platform_driver_init);
