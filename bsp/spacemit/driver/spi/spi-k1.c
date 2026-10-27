// SPDX-License-Identifier: GPL-2.0
/*
 * SpacemiT K1/K3 SPI controller driver
 * 
 * Copyright (C) 2026, RISCstar Solutions Corporation
 * Copyright (C) 2023, SpacemiT Corporation
 * 
 */

#include <stdbool.h>
#include <stdint.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <rthw.h>
#include <riscv_io.h>
#include <ioremap.h>
#include <drivers/platform.h>
#include <drivers/core/dm.h>
#include <drivers/misc.h>
#include <drivers/pic.h>
#include <drivers/clk.h>
#include <drivers/reset.h>
#include <drivers/dma.h>
#include <ipc/completion.h>
#ifdef RT_USING_PM
#include <drivers/pm.h>
#endif

#include "spacemit_cru_proxy_protocol.h"
#include "spacemit_cru_proxy_transport.h"

#define DBG_TAG "spi.k1"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

/* This is the range of transfer rates supported by the K1 SoC */
#define K1_SPI_MIN_SPEED_HZ           6250
#define K1_SPI_MAX_SPEED_HZ           51200000
#define K1_SPI_TARGET_TIMEOUT         0x40000

/* DMA constraints */
#define K1_SPI_DMA_ALIGNMENT          64
#define K1_SPI_MAX_DMA_LEN            (512U * 1024U)
#define K1_SPI_DMA_BUFFER_SIZE        2048U

/* SSP Top Control Register */
#define SSP_TOP_CTRL                  0x00
#define TOP_SSE                       RT_BIT(0)       /* Enable port */
#define TOP_FRF_MASK                  RT_GENMASK(2, 1) /* Frame format */
#define TOP_FRF_SHIFT                 1
#define TOP_FRF_MOTOROLA              0               /* Motorola SPI */
#define TOP_SCLKDIR                   RT_BIT(3)       /* Receive clock */
#define TOP_SFRMDIR                   RT_BIT(4)       /* Receive frame */
#define TOP_DSS_MASK                  RT_GENMASK(9, 5) /* Data size (1-32) */
#define TOP_DSS_SHIFT                 5
#define TOP_SPO                       RT_BIT(10)      /* Polarity: 0=low */
#define TOP_SPH                       RT_BIT(11)      /* Half-cycle phase */
#define TOP_LBM                       RT_BIT(12)      /* Loopback mode */
#define TOP_TRAIL                     RT_BIT(13)      /* Trailing bytes */
#define TOP_HOLD_FRAME_LOW            RT_BIT(14)      /* Chip select */

/* SSP FIFO Control Register */
#define SSP_FIFO_CTRL                 0x04
#define FIFO_TFT_MASK                 RT_GENMASK(4, 0) /* TX FIFO threshold */
#define FIFO_TFT_SHIFT                0
#define FIFO_RFT_MASK                 RT_GENMASK(9, 5) /* RX FIFO threshold */
#define FIFO_RFT_SHIFT                5
#define FIFO_TSRE                     RT_BIT(10)      /* TX service request */
#define FIFO_RSRE                     RT_BIT(11)      /* RX service request */

/* SSP Interrupt Enable Register */
#define SSP_INT_EN                    0x08
#define SSP_INT_EN_TINTE               RT_BIT(1)       /* RX timeout */
#define SSP_INT_EN_RIE                 RT_BIT(2)       /* RX FIFO */
#define SSP_INT_EN_TIE                 RT_BIT(3)       /* TX FIFO */
#define SSP_INT_EN_RIM                 RT_BIT(4)       /* RX FIFO overrun */
#define SSP_INT_EN_TIM                 RT_BIT(5)       /* TX FIFO underrun */
#define SSP_INT_EN_EBCEI               RT_BIT(6)       /* Bit count error */
#define SSP_INT_EN_TX                 SSP_INT_EN_TIE
#define SSP_INT_EN_RX                 (SSP_INT_EN_TINTE | SSP_INT_EN_RIE)
#define SSP_INT_EN_ERROR              (SSP_INT_EN_RIM | SSP_INT_EN_TIM | SSP_INT_EN_EBCEI)

/* SSP Time Out Register */
#define SSP_TIMEOUT                   0x0c
#define SSP_TIMEOUT_MASK              RT_GENMASK(23, 0)

/* SSP Data Register */
#define SSP_DATAR                     0x10

/* SSP Status Register */
#define SSP_STATUS                    0x14
#define SSP_STATUS_BSY                RT_BIT(0)       /* SPI/I2S busy */
#define SSP_STATUS_TINT               RT_BIT(3)       /* RX timeout interrupt */
#define SSP_STATUS_TFS                RT_BIT(5)       /* TX FIFO service */
#define SSP_STATUS_TNF                RT_BIT(6)       /* TX FIFO not full */
#define SSP_STATUS_TFL                RT_GENMASK(11, 7) /* TX FIFO level */
#define SSP_STATUS_TFL_SHIFT          7
#define SSP_STATUS_TUR                RT_BIT(12)      /* TX FIFO underrun */
#define SSP_STATUS_RFS                RT_BIT(13)      /* RX FIFO service */
#define SSP_STATUS_RNE                RT_BIT(14)      /* RX FIFO not empty */
#define SSP_STATUS_RFL                RT_GENMASK(19, 15) /* RX FIFO level */
#define SSP_STATUS_RFL_SHIFT          15
#define SSP_STATUS_ROR                RT_BIT(20)      /* RX FIFO overrun */
#define SSP_STATUS_BCE                RT_BIT(21)      /* Bit count error */
#define SSP_STATUS_ERROR              (SSP_STATUS_TUR | SSP_STATUS_ROR | SSP_STATUS_BCE)

/* The FIFO sizes and thresholds are the same for RX and TX */
#define K1_SPI_FIFO_SIZE              32
#define K1_SPI_THRESH                 (K1_SPI_FIFO_SIZE / 2)
#define K1_SPI_TARGET_RX_THRESH       1
#define K1_SPI_TARGET_TX_THRESH       8

struct k1_spi_target_state
{
    struct rt_spinlock lock;
    bool stopping;
    rt_uint32_t bytes;
    unsigned int rx_resid;
    unsigned int tx_resid;
    struct rt_spi_message *transfer;
};

struct k1_spi_driver_data
{
    struct rt_spi_bus host;
    struct rt_device *dev;
    void *base;
    rt_ubase_t base_addr;
    unsigned long bus_rate;
    struct rt_clk *clk;
    struct rt_clk *clk_bus;
    struct rt_reset_control *reset;
    rt_uint32_t top_ctrl;
    unsigned long rate;
    int irq;

    rt_uint32_t bytes;
    unsigned int rx_resid;
    unsigned int tx_resid;
    struct rt_spi_message *transfer;

    bool dma_enabled;
    struct k1_spi_target_state *target;

    /* Linux SPI-core services that RT-Thread's configure/xfer API omits. */
    struct rt_completion completion;
    struct rt_spinlock lock;
    rt_err_t status;
    rt_uint32_t bits_per_word;
    rt_uint32_t speed_hz;
    rt_uint32_t max_speed_hz;
    bool initialized;
    bool reset_deasserted;
    bool suspended;
    bool dma_active;
    bool dma_fallback;
    bool dma_tx_prepared;
    bool dma_rx_prepared;
    struct rt_dma_chan *dma_tx;
    struct rt_dma_chan *dma_rx;
    void *dma_tx_buffer;
    void *dma_rx_buffer;
    rt_ubase_t dma_tx_addr;
    rt_ubase_t dma_rx_addr;
};

static struct k1_spi_driver_data *k1_spi_get_data(struct rt_spi_device *spi)
{
    return rt_container_of(spi->bus, struct k1_spi_driver_data, host);
}

static rt_uint32_t k1_spi_bpw_to_bytes(rt_uint32_t bits_per_word)
{
    return bits_per_word <= 8 ? 1 : bits_per_word <= 16 ? 2 : 4;
}

/* Set our registers to a known initial state */
static void k1_spi_register_reset(struct k1_spi_driver_data *drv_data, bool initial)
{
    rt_uint32_t val = 0;

    writel(0, drv_data->base + SSP_TOP_CTRL);
    if (initial) {
        val = ((K1_SPI_THRESH - 1) << FIFO_RFT_SHIFT) & FIFO_RFT_MASK;
        val |= ((K1_SPI_THRESH - 1) << FIFO_TFT_SHIFT) & FIFO_TFT_MASK;
    }
    writel(val, drv_data->base + SSP_FIFO_CTRL);
    writel(0, drv_data->base + SSP_INT_EN);
    writel(0, drv_data->base + SSP_TIMEOUT);
    writel(~0U, drv_data->base + SSP_STATUS);
}

static int k1_spi_setup(struct rt_spi_device *spi)
{
    struct k1_spi_driver_data *drv_data = k1_spi_get_data(spi);
    rt_uint32_t val;

    /* Only Motorola SPI format is supported in master mode. */
    val = (TOP_FRF_MOTOROLA << TOP_FRF_SHIFT) & TOP_FRF_MASK;
    if (spi->config.mode & RT_SPI_CPHA)
        val |= TOP_SPH;
    if (spi->config.mode & RT_SPI_CPOL)
        val |= TOP_SPO;
    /* RT-Thread has no SPI_LOOP configuration bit. */
    writel(val, drv_data->base + SSP_TOP_CTRL);
    return 0;
}

static int k1_spi_target_setup(struct rt_spi_device *spi)
{
    struct k1_spi_driver_data *drv_data = k1_spi_get_data(spi);
    rt_uint32_t val;

    val = (TOP_FRF_MOTOROLA << TOP_FRF_SHIFT) & TOP_FRF_MASK;
    if (spi->config.mode & RT_SPI_CPHA)
        val |= TOP_SPH;
    if (spi->config.mode & RT_SPI_CPOL)
        val |= TOP_SPO;
    val |= TOP_SCLKDIR | TOP_SFRMDIR;
    writel(val, drv_data->base + SSP_TOP_CTRL);
    return 0;
}

static void k1_spi_cleanup(struct rt_spi_device *spi)
{
    k1_spi_register_reset(k1_spi_get_data(spi), false);
}

static bool k1_spi_can_dma(struct k1_spi_driver_data *drv_data,
                          struct rt_spi_message *transfer)
{
    rt_uint32_t burst_size;

    if (!drv_data->dma_enabled || drv_data->dma_fallback)
        return false;
    if (transfer->length > K1_SPI_DMA_BUFFER_SIZE)
        return false;
    burst_size = K1_SPI_THRESH * k1_spi_bpw_to_bytes(drv_data->bits_per_word);
    return transfer->length >= burst_size;
}

static void k1_spi_dma_callback(struct rt_dma_chan *chan, rt_size_t size)
{
    struct k1_spi_driver_data *drv_data = chan->priv;
    rt_ubase_t flags;
    rt_uint32_t val;

    flags = rt_spin_lock_irqsave(&drv_data->lock);
    if (!drv_data->transfer)
        goto out;

    val = readl(drv_data->base + SSP_FIFO_CTRL);
    val &= ~(FIFO_TSRE | FIFO_RSRE);
    writel(val, drv_data->base + SSP_FIFO_CTRL);

    val = readl(drv_data->base + SSP_TOP_CTRL);
    val &= ~TOP_TRAIL;
    writel(val, drv_data->base + SSP_TOP_CTRL);

    val = readl(drv_data->base + SSP_STATUS);
    if ((val & SSP_STATUS_ERROR) || size != drv_data->transfer->length)
        drv_data->status = -RT_EIO;

    val = readl(drv_data->base + SSP_TOP_CTRL);
    val &= ~TOP_SSE;
    writel(val, drv_data->base + SSP_TOP_CTRL);
    drv_data->transfer = RT_NULL;
    rt_completion_done(&drv_data->completion);
out:
    rt_spin_unlock_irqrestore(&drv_data->lock, flags);
}

/* RT DMA uses one prepared transfer per channel rather than Linux SG descriptors. */
static int k1_spi_dma_prep(struct k1_spi_driver_data *drv_data,
                          struct rt_spi_message *transfer, bool tx)
{
    rt_ubase_t addr = drv_data->base_addr + SSP_DATAR;
    struct rt_dma_slave_config cfg = { 0 };
    struct rt_dma_slave_transfer dma_transfer = { 0 };
    struct rt_dma_chan *chan;
    int ret;

    if (tx) {
        chan = drv_data->dma_tx;
        cfg.direction = RT_DMA_MEM_TO_DEV;
        cfg.src_addr = drv_data->dma_tx_addr;
        cfg.dst_addr = addr;
        cfg.dst_addr_width = drv_data->bytes;
        /* RT DMA expresses maxburst in words, not bytes. */
        cfg.dst_maxburst = K1_SPI_THRESH;
    } else {
        chan = drv_data->dma_rx;
        cfg.direction = RT_DMA_DEV_TO_MEM;
        cfg.src_addr = addr;
        cfg.dst_addr = drv_data->dma_rx_addr;
        cfg.src_addr_width = drv_data->bytes;
        cfg.src_maxburst = K1_SPI_THRESH;
    }
    ret = rt_dma_chan_config(chan, &cfg);
    if (ret)
        return ret;

    dma_transfer.src_addr = cfg.src_addr;
    dma_transfer.dst_addr = cfg.dst_addr;
    dma_transfer.buffer_len = transfer->length;
    ret = rt_dma_prep_single(chan, &dma_transfer);
    if (!ret) {
        if (tx)
            drv_data->dma_tx_prepared = true;
        else
            drv_data->dma_rx_prepared = true;
    }
    return ret;
}

static int k1_spi_dma_stop(struct k1_spi_driver_data *drv_data)
{
    int rx_ret = 0, tx_ret = 0;

    if (drv_data->dma_rx_prepared) {
        rx_ret = rt_dma_chan_stop(drv_data->dma_rx);
        if (!rx_ret)
            drv_data->dma_rx_prepared = false;
    }
    if (drv_data->dma_tx_prepared) {
        tx_ret = rt_dma_chan_stop(drv_data->dma_tx);
        if (!tx_ret)
            drv_data->dma_tx_prepared = false;
    }
    drv_data->dma_active = drv_data->dma_rx_prepared || drv_data->dma_tx_prepared;

    if (rx_ret || tx_ret) {
        LOG_E("DMA stop failed: RX=%d TX=%d", rx_ret, tx_ret);
        return rx_ret ? rx_ret : tx_ret;
    }
    return 0;
}

static int k1_spi_dma_one(struct k1_spi_driver_data *drv_data,
                         struct rt_spi_message *transfer)
{
    rt_uint32_t val;
    int ret;

    /* Supply Linux's MUST_TX/MUST_RX buffers and cache-safe DMA mappings. */
    if (transfer->send_buf)
        rt_memcpy(drv_data->dma_tx_buffer, transfer->send_buf, transfer->length);
    else
        rt_memset(drv_data->dma_tx_buffer, 0, transfer->length);

    ret = k1_spi_dma_prep(drv_data, transfer, true);
    if (ret)
        goto fallback;
    ret = k1_spi_dma_prep(drv_data, transfer, false);
    if (ret)
        goto fallback;

    drv_data->dma_rx->callback = k1_spi_dma_callback;
    drv_data->dma_rx->priv = drv_data;
    drv_data->dma_tx->callback = RT_NULL;

    val = readl(drv_data->base + SSP_TOP_CTRL);
    val |= TOP_TRAIL;
    writel(val, drv_data->base + SSP_TOP_CTRL);
    val = readl(drv_data->base + SSP_FIFO_CTRL);
    val |= FIFO_TSRE | FIFO_RSRE;
    writel(val, drv_data->base + SSP_FIFO_CTRL);

    /* Start RX first so we're ready the instant we start transmitting. */
    drv_data->dma_active = true;
    ret = rt_dma_chan_start(drv_data->dma_rx);
    if (!ret)
        ret = rt_dma_chan_start(drv_data->dma_tx);
    if (!ret)
        return 1;

    /* Once start has been attempted, bytes may be on the wire: never replay. */
    LOG_E("DMA start failed: %d", ret);
    return ret;
fallback:
    if (k1_spi_dma_stop(drv_data))
        return ret;
    LOG_W("DMA preparation failed (%d), falling back to PIO", ret);
    val = readl(drv_data->base + SSP_FIFO_CTRL);
    val &= ~(FIFO_TSRE | FIFO_RSRE);
    writel(val, drv_data->base + SSP_FIFO_CTRL);
    val = readl(drv_data->base + SSP_TOP_CTRL);
    val &= ~TOP_TRAIL;
    writel(val, drv_data->base + SSP_TOP_CTRL);
    drv_data->dma_fallback = true;
    return ret;
}

/* Flush the RX FIFO of any leftover data before processing a message. */
static int k1_spi_prepare_message(struct k1_spi_driver_data *drv_data)
{
    rt_uint32_t val = readl(drv_data->base + SSP_STATUS);
    rt_uint32_t count;

    if (!(val & SSP_STATUS_RNE))
        return 0;
    count = ((val & SSP_STATUS_RFL) >> SSP_STATUS_RFL_SHIFT) + 1;
    do
        (void)readl(drv_data->base + SSP_DATAR);
    while (--count);
    return 0;
}

/* Set logic level of chip select line (high=true means CS deasserted). */
static void k1_spi_set_cs(struct rt_spi_device *spi, bool high)
{
    struct k1_spi_driver_data *drv_data = k1_spi_get_data(spi);
    rt_uint32_t val;

    if (spi->cs_pin != PIN_NONE) {
        bool active_high = !!(spi->config.mode & RT_SPI_CS_HIGH);
        rt_pin_write(spi->cs_pin, high ? !active_high : active_high);
    }
    val = readl(drv_data->base + SSP_TOP_CTRL);
    if (high)
        val &= ~TOP_HOLD_FRAME_LOW;
    else
        val |= TOP_HOLD_FRAME_LOW;
    writel(val, drv_data->base + SSP_TOP_CTRL);
}

static int k1_spi_set_speed(struct k1_spi_driver_data *drv_data)
{
    rt_uint64_t nsec_per_word;
    rt_uint64_t bus_ticks;
    rt_uint32_t timeout;
    rt_uint32_t val;
    int ret;

    ret = rt_clk_set_rate(drv_data->clk, drv_data->speed_hz);
    if (ret)
        return ret;
    drv_data->rate = rt_clk_get_rate(drv_data->clk);
    if (!drv_data->rate)
        return -RT_EIO;

    /*
     * Linux supplies a dummy RX buffer for MUST_RX. RT's SPI core does not,
     * so retain the RX inactivity timeout for TX-only transfers as well.
     */
    nsec_per_word = 1000000000ULL * 8 * drv_data->bytes;
    nsec_per_word = RT_DIV_ROUND_UP_ULL(nsec_per_word, drv_data->rate);
    bus_ticks = 3 * nsec_per_word * drv_data->bus_rate;
    timeout = RT_DIV_ROUND_UP_ULL(bus_ticks, 1000000000ULL);
    val = timeout & SSP_TIMEOUT_MASK;
    writel(val, drv_data->base + SSP_TIMEOUT);
    return 0;
}

static int k1_spi_transfer_one(struct k1_spi_driver_data *drv_data,
                              struct rt_spi_message *transfer)
{
    rt_ubase_t flags;
    rt_uint32_t ctrl;
    rt_uint32_t val;
    int ret;

    drv_data->bytes = k1_spi_bpw_to_bytes(drv_data->bits_per_word);
    ret = k1_spi_set_speed(drv_data);
    if (ret) {
        LOG_E("failed to set transfer speed: %d", ret);
        return ret;
    }

    flags = rt_spin_lock_irqsave(&drv_data->lock);
    drv_data->rx_resid = transfer->length;
    drv_data->tx_resid = transfer->length;
    drv_data->transfer = transfer;
    writel(~0U, drv_data->base + SSP_STATUS);
    ctrl = readl(drv_data->base + SSP_TOP_CTRL);
    ctrl &= ~TOP_DSS_MASK;
    ctrl |= ((drv_data->bits_per_word - 1) << TOP_DSS_SHIFT) & TOP_DSS_MASK;
    ctrl |= TOP_SSE;
    writel(ctrl, drv_data->base + SSP_TOP_CTRL);

    if (k1_spi_can_dma(drv_data, transfer)) {
        rt_spin_unlock_irqrestore(&drv_data->lock, flags);
        return k1_spi_dma_one(drv_data, transfer);
    }
    val = SSP_INT_EN_TX | SSP_INT_EN_RX | SSP_INT_EN_ERROR;
    writel(val, drv_data->base + SSP_INT_EN);
    rt_spin_unlock_irqrestore(&drv_data->lock, flags);
    return 1;
}

static int k1_spi_handle_err(struct k1_spi_driver_data *drv_data)
{
    rt_ubase_t flags;
    rt_uint32_t val;

    flags = rt_spin_lock_irqsave(&drv_data->lock);
    writel(0, drv_data->base + SSP_INT_EN);
    val = readl(drv_data->base + SSP_FIFO_CTRL);
    val &= ~(FIFO_TSRE | FIFO_RSRE);
    writel(val, drv_data->base + SSP_FIFO_CTRL);
    val = readl(drv_data->base + SSP_TOP_CTRL);
    val &= ~(TOP_SSE | TOP_TRAIL);
    writel(val, drv_data->base + SSP_TOP_CTRL);
    drv_data->transfer = RT_NULL;
    rt_spin_unlock_irqrestore(&drv_data->lock, flags);

    /* RT-Thread has no SPI-core synchronize/terminate error path. */
    if (drv_data->dma_active)
        return k1_spi_dma_stop(drv_data);
    return 0;
}

static void k1_spi_write_word(struct k1_spi_driver_data *drv_data)
{
    struct rt_spi_message *transfer = drv_data->transfer;
    rt_uint32_t bytes = drv_data->bytes;
    rt_uint32_t val = 0;

    if (transfer->send_buf) {
        const void *buf = (const rt_uint8_t *)transfer->send_buf +
                          (transfer->length - drv_data->tx_resid);
        /* RT SPI buffers are not required to be word-aligned. */
        rt_memcpy(&val, buf, bytes);
    }
    writel(val, drv_data->base + SSP_DATAR);
    drv_data->tx_resid -= bytes;
}

/* The last-read status value is provided; we know SSP_STATUS_TNF is set. */
static bool k1_spi_write(struct k1_spi_driver_data *drv_data, rt_uint32_t val)
{
    unsigned int count;

    count = K1_SPI_FIFO_SIZE - ((val & SSP_STATUS_TFL) >> SSP_STATUS_TFL_SHIFT);
    /* Limit each fill to half the FIFO, as in the Linux driver. */
    count = rt_min(count, (unsigned int)K1_SPI_THRESH);
    count = rt_min(count, drv_data->tx_resid / drv_data->bytes);
    do
        k1_spi_write_word(drv_data);
    while (--count);
    return !drv_data->tx_resid;
}

static void k1_spi_read_word(struct k1_spi_driver_data *drv_data)
{
    struct rt_spi_message *transfer = drv_data->transfer;
    rt_uint32_t bytes = drv_data->bytes;
    rt_uint32_t val;

    val = readl(drv_data->base + SSP_DATAR);
    if (transfer->recv_buf) {
        void *buf = (rt_uint8_t *)transfer->recv_buf +
                    (transfer->length - drv_data->rx_resid);
        rt_memcpy(buf, &val, bytes);
    }
    drv_data->rx_resid -= bytes;
}

static bool k1_spi_read(struct k1_spi_driver_data *drv_data, rt_uint32_t val)
{
    do {
        unsigned int count = ((val & SSP_STATUS_RFL) >> SSP_STATUS_RFL_SHIFT) + 1;

        count = rt_min(count, drv_data->rx_resid / drv_data->bytes);
        do
            k1_spi_read_word(drv_data);
        while (--count);
        if (!drv_data->rx_resid)
            return true;
        val = readl(drv_data->base + SSP_STATUS);
        if (val & SSP_STATUS_RNE)
            writel(SSP_STATUS_RNE, drv_data->base + SSP_STATUS);
        else
            return false;
    } while (true);
}

static void k1_spi_ssp_isr(int irq, void *dev_id)
{
    struct k1_spi_driver_data *drv_data = dev_id;
    rt_ubase_t flags;
    rt_uint32_t status;
    rt_uint32_t top_ctrl;

    RT_UNUSED(irq);
    flags = rt_spin_lock_irqsave(&drv_data->lock);
    if (!drv_data->transfer)
        goto out;
    status = readl(drv_data->base + SSP_STATUS);
    writel(status, drv_data->base + SSP_STATUS);
    if (!(status & (SSP_STATUS_ERROR | SSP_STATUS_TNF | SSP_STATUS_RNE)))
        goto out;
    if (status & SSP_STATUS_ERROR) {
        drv_data->status = -RT_EIO;
        goto done;
    }

    /* RX follows TX. Preserve the original write-then-read ISR ordering. */
    if (drv_data->tx_resid && (status & SSP_STATUS_TNF)) {
        if (k1_spi_write(drv_data, status))
            writel(SSP_INT_EN_RX | SSP_INT_EN_ERROR, drv_data->base + SSP_INT_EN);
    }
    if (drv_data->rx_resid) {
        if (status & SSP_STATUS_RNE)
            if (k1_spi_read(drv_data, status))
                goto done;
        goto out;
    }
done:
    top_ctrl = readl(drv_data->base + SSP_TOP_CTRL);
    top_ctrl &= ~TOP_SSE;
    writel(top_ctrl, drv_data->base + SSP_TOP_CTRL);
    writel(0, drv_data->base + SSP_INT_EN);
    if (drv_data->transfer) {
        drv_data->transfer = RT_NULL;
        rt_completion_done(&drv_data->completion);
    }
out:
    rt_spin_unlock_irqrestore(&drv_data->lock, flags);
}

static void k1_spi_log_timeout(struct k1_spi_driver_data *drv_data,
                               struct rt_spi_message *message)
{
    rt_ubase_t flags;
    rt_uint32_t tx_left, rx_left;
    rt_uint32_t ctrl, fifo, int_en, timeout, status;

    flags = rt_spin_lock_irqsave(&drv_data->lock);
    tx_left = drv_data->tx_resid;
    rx_left = drv_data->rx_resid;
    ctrl = readl(drv_data->base + SSP_TOP_CTRL);
    fifo = readl(drv_data->base + SSP_FIFO_CTRL);
    int_en = readl(drv_data->base + SSP_INT_EN);
    timeout = readl(drv_data->base + SSP_TIMEOUT);
    status = readl(drv_data->base + SSP_STATUS);
    rt_spin_unlock_irqrestore(&drv_data->lock, flags);

    LOG_E("timeout: len=%lu TX=%u RX=%u tx_left=%u rx_left=%u",
          (unsigned long)message->length,
          message->send_buf != RT_NULL, message->recv_buf != RT_NULL,
          tx_left, rx_left);
    LOG_E("irq=%d DMA=%u core=%lu bus=%lu",
          drv_data->irq, drv_data->dma_active,
          drv_data->rate, drv_data->bus_rate);
    LOG_E("TOP=0x%08x FIFO=0x%08x INT_EN=0x%08x TIMEOUT=0x%08x STATUS=0x%08x",
          ctrl, fifo, int_en, timeout, status);
}

static void k1_spi_target_stop_locked(struct k1_spi_driver_data *drv_data)
{
    rt_uint32_t val;

    writel(0, drv_data->base + SSP_INT_EN);
    val = readl(drv_data->base + SSP_FIFO_CTRL);
    val &= ~(FIFO_TSRE | FIFO_RSRE);
    writel(val, drv_data->base + SSP_FIFO_CTRL);
    val = readl(drv_data->base + SSP_TOP_CTRL);
    val &= ~(TOP_SSE | TOP_TRAIL | TOP_HOLD_FRAME_LOW);
    writel(val, drv_data->base + SSP_TOP_CTRL);
}

static void k1_spi_target_configure_fifo(struct k1_spi_driver_data *drv_data)
{
    rt_uint32_t val;

    val = ((K1_SPI_TARGET_RX_THRESH - 1) << FIFO_RFT_SHIFT) & FIFO_RFT_MASK;
    val |= ((K1_SPI_TARGET_TX_THRESH - 1) << FIFO_TFT_SHIFT) & FIFO_TFT_MASK;
    writel(val, drv_data->base + SSP_FIFO_CTRL);
}

static void k1_spi_target_flush_rx(struct k1_spi_driver_data *drv_data)
{
    while (readl(drv_data->base + SSP_STATUS) & SSP_STATUS_RNE)
        readl(drv_data->base + SSP_DATAR);
}

static struct rt_spi_message *
k1_spi_target_detach_locked(struct k1_spi_driver_data *drv_data, int error)
{
    struct k1_spi_target_state *target = drv_data->target;
    struct rt_spi_message *transfer = target->transfer;

    if (!transfer)
        return RT_NULL;
    target->transfer = RT_NULL;
    if (error)
        drv_data->status = error;
    return transfer;
}

static void k1_spi_target_abort_transfer(struct k1_spi_driver_data *drv_data, int error)
{
    struct k1_spi_target_state *target = drv_data->target;
    struct rt_spi_message *transfer;
    rt_ubase_t flags;

    flags = rt_spin_lock_irqsave(&target->lock);
    k1_spi_target_stop_locked(drv_data);
    writel(0, drv_data->base + SSP_TIMEOUT);
    k1_spi_target_flush_rx(drv_data);
    writel(~0U, drv_data->base + SSP_STATUS);
    transfer = k1_spi_target_detach_locked(drv_data, error);
    /* Complete under the same lock: no late ISR wakeup can cross transfers. */
    if (transfer)
        rt_completion_done(&drv_data->completion);
    rt_spin_unlock_irqrestore(&target->lock, flags);
}

static int k1_spi_target_prepare_message(struct k1_spi_driver_data *drv_data,
                                        struct rt_spi_message *message)
{
    struct k1_spi_target_state *target = drv_data->target;
    rt_ubase_t flags;

    if (message->next || message->cs_take != message->cs_release) {
        LOG_E("target mode supports exactly one transfer per message");
        return -RT_ENOSYS;
    }
    flags = rt_spin_lock_irqsave(&target->lock);
    if (target->stopping) {
        rt_spin_unlock_irqrestore(&target->lock, flags);
        return -RT_EBUSY;
    }
    if (target->transfer) {
        rt_spin_unlock_irqrestore(&target->lock, flags);
        return -RT_EBUSY;
    }
    k1_spi_target_stop_locked(drv_data);
    writel(0, drv_data->base + SSP_TIMEOUT);
    k1_spi_target_configure_fifo(drv_data);
    k1_spi_target_flush_rx(drv_data);
    writel(~0U, drv_data->base + SSP_STATUS);
    rt_spin_unlock_irqrestore(&target->lock, flags);
    return 0;
}

static int k1_spi_target_unprepare_message(struct k1_spi_driver_data *drv_data)
{
    struct k1_spi_target_state *target = drv_data->target;
    rt_ubase_t flags;

    flags = rt_spin_lock_irqsave(&target->lock);
    k1_spi_target_stop_locked(drv_data);
    writel(0, drv_data->base + SSP_TIMEOUT);
    k1_spi_target_configure_fifo(drv_data);
    k1_spi_target_flush_rx(drv_data);
    writel(~0U, drv_data->base + SSP_STATUS);
    rt_spin_unlock_irqrestore(&target->lock, flags);
    return 0;
}

static void k1_spi_target_write_word(struct k1_spi_driver_data *drv_data)
{
    struct k1_spi_target_state *target = drv_data->target;
    struct rt_spi_message *transfer = target->transfer;
    rt_uint32_t bytes = target->bytes;
    const void *buf;
    rt_uint32_t val = 0;

    if (transfer->send_buf) {
        buf = (const rt_uint8_t *)transfer->send_buf +
              (transfer->length - target->tx_resid);
        rt_memcpy(&val, buf, bytes);
    }
    writel(val, drv_data->base + SSP_DATAR);
    target->tx_resid -= bytes;
}

static bool k1_spi_target_write(struct k1_spi_driver_data *drv_data, rt_uint32_t val)
{
    struct k1_spi_target_state *target = drv_data->target;
    unsigned int count;

    count = K1_SPI_FIFO_SIZE - ((val & SSP_STATUS_TFL) >> SSP_STATUS_TFL_SHIFT);
    count = rt_min(count, target->tx_resid / target->bytes);
    while (count--)
        k1_spi_target_write_word(drv_data);
    return !target->tx_resid;
}

static void k1_spi_target_read_word(struct k1_spi_driver_data *drv_data)
{
    struct k1_spi_target_state *target = drv_data->target;
    struct rt_spi_message *transfer = target->transfer;
    rt_uint32_t bytes = target->bytes;
    void *buf;
    rt_uint32_t val;

    val = readl(drv_data->base + SSP_DATAR);
    if (transfer->recv_buf) {
        buf = (rt_uint8_t *)transfer->recv_buf +
              (transfer->length - target->rx_resid);
        rt_memcpy(buf, &val, bytes);
    }
    target->rx_resid -= bytes;
}

static bool k1_spi_target_read(struct k1_spi_driver_data *drv_data, rt_uint32_t val)
{
    struct k1_spi_target_state *target = drv_data->target;
    unsigned int count;

    do {
        count = ((val & SSP_STATUS_RFL) >> SSP_STATUS_RFL_SHIFT) + 1;
        count = rt_min(count, target->rx_resid / target->bytes);
        do
            k1_spi_target_read_word(drv_data);
        while (--count);
        if (!target->rx_resid)
            return true;
        val = readl(drv_data->base + SSP_STATUS);
        if (val & SSP_STATUS_RNE)
            writel(SSP_STATUS_RNE, drv_data->base + SSP_STATUS);
        else
            return false;
    } while (true);
}

static int k1_spi_target_transfer_one(struct k1_spi_driver_data *drv_data,
                                     struct rt_spi_message *transfer)
{
    struct k1_spi_target_state *target = drv_data->target;
    rt_ubase_t flags;
    rt_uint32_t ctrl;
    rt_uint32_t val;

    flags = rt_spin_lock_irqsave(&target->lock);
    if (target->stopping) {
        rt_spin_unlock_irqrestore(&target->lock, flags);
        return -RT_EBUSY;
    }
    if (target->transfer) {
        rt_spin_unlock_irqrestore(&target->lock, flags);
        return -RT_EBUSY;
    }
    target->bytes = k1_spi_bpw_to_bytes(drv_data->bits_per_word);
    target->rx_resid = transfer->length;
    target->tx_resid = transfer->length;
    target->transfer = transfer;
    k1_spi_target_stop_locked(drv_data);
    k1_spi_target_configure_fifo(drv_data);
    k1_spi_target_flush_rx(drv_data);
    writel(~0U, drv_data->base + SSP_STATUS);
    writel(K1_SPI_TARGET_TIMEOUT & SSP_TIMEOUT_MASK,
           drv_data->base + SSP_TIMEOUT);

    ctrl = readl(drv_data->base + SSP_TOP_CTRL);
    ctrl &= ~(TOP_SSE | TOP_DSS_MASK | TOP_HOLD_FRAME_LOW | TOP_TRAIL);
    ctrl |= ((drv_data->bits_per_word - 1) << TOP_DSS_SHIFT) & TOP_DSS_MASK;
    ctrl |= TOP_SCLKDIR | TOP_SFRMDIR;
    writel(ctrl, drv_data->base + SSP_TOP_CTRL);
    /* Hardware discards DATAR writes while SSE is clear. */
    writel(ctrl | TOP_SSE, drv_data->base + SSP_TOP_CTRL);

    val = readl(drv_data->base + SSP_STATUS);
    if (target->tx_resid && (val & SSP_STATUS_TNF))
        k1_spi_target_write(drv_data, val);
    val = SSP_INT_EN_TINTE | SSP_INT_EN_RIE |
          SSP_INT_EN_RIM | SSP_INT_EN_TIM | SSP_INT_EN_EBCEI;
    if (target->tx_resid)
        val |= SSP_INT_EN_TIE;
    writel(val, drv_data->base + SSP_INT_EN);
    rt_spin_unlock_irqrestore(&target->lock, flags);
    return 1;
}

static rt_uint32_t k1_spi_target_irq_pending(rt_uint32_t status, rt_uint32_t int_en)
{
    rt_uint32_t pending = 0;

    if (int_en & SSP_INT_EN_TINTE)
        pending |= status & SSP_STATUS_TINT;
    if (int_en & SSP_INT_EN_RIE)
        pending |= status & SSP_STATUS_RFS;
    if (int_en & SSP_INT_EN_TIE)
        pending |= status & SSP_STATUS_TFS;
    if (int_en & SSP_INT_EN_RIM)
        pending |= status & SSP_STATUS_ROR;
    if (int_en & SSP_INT_EN_TIM)
        pending |= status & SSP_STATUS_TUR;
    if (int_en & SSP_INT_EN_EBCEI)
        pending |= status & SSP_STATUS_BCE;
    return pending;
}

static void k1_spi_target_isr(int irq, void *dev_id)
{
    struct k1_spi_driver_data *drv_data = dev_id;
    struct k1_spi_target_state *target = drv_data->target;
    struct rt_spi_message *transfer;
    rt_ubase_t flags;
    rt_uint32_t int_en;
    rt_uint32_t pending;
    rt_uint32_t status;
    int error = 0;

    RT_UNUSED(irq);
    flags = rt_spin_lock_irqsave(&target->lock);
    if (target->stopping)
        goto out;
    int_en = readl(drv_data->base + SSP_INT_EN);
    status = readl(drv_data->base + SSP_STATUS);
    pending = k1_spi_target_irq_pending(status, int_en);
    if (!pending)
        goto out;
    writel(pending, drv_data->base + SSP_STATUS);
    if (!target->transfer) {
        k1_spi_target_stop_locked(drv_data);
        goto out;
    }
    if (pending & (SSP_STATUS_TUR | SSP_STATUS_ROR | SSP_STATUS_BCE)) {
        error = -RT_EIO;
        goto done;
    }
    if (target->rx_resid && (status & SSP_STATUS_RNE) &&
        k1_spi_target_read(drv_data, status))
        goto done;

    status = readl(drv_data->base + SSP_STATUS);
    if (target->tx_resid && (status & SSP_STATUS_TNF))
        k1_spi_target_write(drv_data, status);
    int_en = SSP_INT_EN_TINTE | SSP_INT_EN_RIE |
             SSP_INT_EN_RIM | SSP_INT_EN_TIM | SSP_INT_EN_EBCEI;
    if (target->tx_resid)
        int_en |= SSP_INT_EN_TIE;
    writel(int_en, drv_data->base + SSP_INT_EN);
    goto out;
done:
    k1_spi_target_stop_locked(drv_data);
    transfer = k1_spi_target_detach_locked(drv_data, error);
    if (transfer)
        rt_completion_done(&drv_data->completion);
out:
    rt_spin_unlock_irqrestore(&target->lock, flags);
}

static void k1_spi_target_handle_err(struct k1_spi_driver_data *drv_data, int status)
{
    k1_spi_target_abort_transfer(drv_data, status ? status : -RT_EIO);
}

static int k1_spi_target_abort(struct k1_spi_driver_data *drv_data)
{
    k1_spi_target_abort_transfer(drv_data, -RT_EINTR);
    return 0;
}

static void k1_spi_dma_cleanup(struct k1_spi_driver_data *drv_data)
{
    int ret;

    drv_data->dma_enabled = false;
    if (drv_data->dma_rx_buffer)
        rt_dma_free_coherent(drv_data->dev, K1_SPI_DMA_BUFFER_SIZE,
                             drv_data->dma_rx_buffer, drv_data->dma_rx_addr);
    if (drv_data->dma_tx_buffer)
        rt_dma_free_coherent(drv_data->dev, K1_SPI_DMA_BUFFER_SIZE,
                             drv_data->dma_tx_buffer, drv_data->dma_tx_addr);
    drv_data->dma_rx_buffer = RT_NULL;
    drv_data->dma_tx_buffer = RT_NULL;
    if (drv_data->dma_rx) {
        ret = rt_dma_chan_release(drv_data->dma_rx);
        if (ret)
            LOG_E("release RX DMA failed: %d", ret);
        drv_data->dma_rx = RT_NULL;
    }
    if (drv_data->dma_tx) {
        ret = rt_dma_chan_release(drv_data->dma_tx);
        if (ret)
            LOG_E("release TX DMA failed: %d", ret);
        drv_data->dma_tx = RT_NULL;
    }
}

static int k1_spi_dma_setup(struct k1_spi_driver_data *drv_data, struct rt_device *dev)
{
    struct rt_dma_chan *chan;
    int ret;

    chan = rt_dma_chan_request(dev, "tx");
    if (rt_is_err_or_null(chan))
        return chan ? rt_ptr_err(chan) : -RT_ENOENT;
    drv_data->dma_tx = chan;
    chan = rt_dma_chan_request(dev, "rx");
    if (rt_is_err_or_null(chan)) {
        ret = chan ? rt_ptr_err(chan) : -RT_ENOENT;
        goto cleanup;
    }
    drv_data->dma_rx = chan;

    /*
     * RT SPI has no SG mapping or MUST_RX/MUST_TX allocation. Coherent
     * bounce buffers provide both without touching the FIFO/DMA algorithm.
     */
    drv_data->dma_tx_buffer = rt_dma_alloc_coherent(dev, K1_SPI_DMA_BUFFER_SIZE,
                                                   &drv_data->dma_tx_addr);
    drv_data->dma_rx_buffer = rt_dma_alloc_coherent(dev, K1_SPI_DMA_BUFFER_SIZE,
                                                   &drv_data->dma_rx_addr);
    if (!drv_data->dma_tx_buffer || !drv_data->dma_rx_buffer) {
        ret = -RT_ENOMEM;
        goto cleanup;
    }
    if ((drv_data->dma_tx_addr | drv_data->dma_rx_addr) & (K1_SPI_DMA_ALIGNMENT - 1)) {
        ret = -RT_EINVAL;
        goto cleanup;
    }
    drv_data->dma_enabled = true;
    return 0;
cleanup:
    k1_spi_dma_cleanup(drv_data);
    return ret;
}

/* AMP clock/reset RPCs cannot run during early platform probing or in an ISR. */
static int k1_spi_prepare_hardware(struct k1_spi_driver_data *drv_data)
{
    int ret;

    if (!rt_scheduler_is_available() || rt_interrupt_get_nest() ||
        rt_hw_interrupt_is_disabled()) {
        LOG_E("SPI clock/reset operations require thread context with IRQs enabled");
        return -RT_EBUSY;
    }
    if (drv_data->suspended || drv_data->dma_active) {
        LOG_E("controller suspended or DMA channels not quiesced");
        return -RT_EBUSY;
    }
    if (drv_data->initialized)
        return 0;
    if (!spacemit_proxy_transport_service_ready(SPACEMIT_CLK_PROXY_SERVICE) ||
        !spacemit_proxy_transport_service_ready(SPACEMIT_RESET_PROXY_SERVICE)) {
        LOG_W("clock/reset services not ready; retry after Linux boots");
        return -RT_EBUSY;
    }
    ret = rt_clk_prepare_enable(drv_data->clk_bus);
    if (ret) {
        LOG_E("bus clock prepare/enable failed: %d", ret);
        return ret;
    }
    ret = rt_clk_prepare_enable(drv_data->clk);
    if (ret) {
        LOG_E("core clock prepare/enable failed: %d", ret);
        goto disable_bus;
    }
    drv_data->bus_rate = rt_clk_get_rate(drv_data->clk_bus);
    if (!drv_data->bus_rate || drv_data->bus_rate > RT_UINT32_MAX) {
        LOG_E("invalid bus clock rate: %lu", drv_data->bus_rate);
        ret = -RT_EIO;
        goto disable_core;
    }
    /* Match Linux probe's deassert-only operation; the proxy reset is shared. */
    if (!drv_data->reset_deasserted) {
        ret = rt_reset_control_deassert(drv_data->reset);
        if (ret) {
            LOG_E("reset deassert failed: %d", ret);
            goto disable_core;
        }
        drv_data->reset_deasserted = true;
    }
    k1_spi_register_reset(drv_data, true);
    drv_data->initialized = true;
    rt_pic_irq_unmask(drv_data->irq);
    return 0;
disable_core:
    rt_clk_disable_unprepare(drv_data->clk);
disable_bus:
    rt_clk_disable_unprepare(drv_data->clk_bus);
    return ret;
}

static int k1_spi_validate(struct rt_spi_device *spi,
                           struct rt_spi_configuration *config)
{
    struct k1_spi_driver_data *drv_data = k1_spi_get_data(spi);

    if (config->data_width < 4 || config->data_width > 32 ||
        !(config->mode & RT_SPI_MSB) ||
        (config->mode & (RT_SPI_3WIRE | RT_SPI_READY)) ||
        ((config->mode & RT_SPI_SLAVE) && !drv_data->target) ||
        (!drv_data->target && (!config->max_hz ||
                              config->max_hz < K1_SPI_MIN_SPEED_HZ)) ||
        (!drv_data->target && spi->chip_select[0] != 0) ||
        ((config->mode & RT_SPI_CS_HIGH) && spi->cs_pin == PIN_NONE)) {
        LOG_E("unsupported SPI configuration: width=%u mode=0x%x CS=%u",
              config->data_width, config->mode, spi->chip_select[0]);
        return -RT_EINVAL;
    }
    return 0;
}

static rt_err_t k1_spi_configure(struct rt_spi_device *spi,
                                struct rt_spi_configuration *config)
{
    struct k1_spi_driver_data *drv_data = k1_spi_get_data(spi);
    int ret;

    ret = k1_spi_validate(spi, config);
    if (ret)
        return ret;
    ret = k1_spi_prepare_hardware(drv_data);
    if (ret)
        return ret;
    drv_data->bits_per_word = config->data_width;
    drv_data->speed_hz = rt_min(config->max_hz, drv_data->max_speed_hz);
    return drv_data->target ? k1_spi_target_setup(spi) : k1_spi_setup(spi);
}

/* This is the completion/timeout/error work normally supplied by Linux SPI core. */
static rt_ssize_t k1_spi_xfer(struct rt_spi_device *spi, struct rt_spi_message *message)
{
    struct k1_spi_driver_data *drv_data = k1_spi_get_data(spi);
    rt_ubase_t flags;
    rt_uint64_t ms, ticks;
    rt_int32_t timeout;
    int ret, stop_ret;

    ret = k1_spi_validate(spi, &spi->config);
    if (ret)
        return ret;
    if (!drv_data->initialized)
        ret = k1_spi_configure(spi, &spi->config);
    else
        ret = k1_spi_prepare_hardware(drv_data);
    if (ret)
        return ret;
    drv_data->bits_per_word = spi->config.data_width;
    drv_data->speed_hz = rt_min(spi->config.max_hz, drv_data->max_speed_hz);
    if (message->length > RT_UINT32_MAX ||
        message->length % k1_spi_bpw_to_bytes(drv_data->bits_per_word)) {
        LOG_E("invalid SPI transfer length: %lu", (unsigned long)message->length);
        ret = -RT_EINVAL;
        goto release_cs;
    }
    if (drv_data->target) {
        ret = k1_spi_target_prepare_message(drv_data, message);
        if (ret)
            return ret;
    } else if (message->cs_take) {
        k1_spi_prepare_message(drv_data);
        if (!(spi->config.mode & RT_SPI_NO_CS))
            k1_spi_set_cs(spi, false);
    }
    if (!message->length) {
        ret = 0;
        goto unprepare;
    }

    rt_completion_init(&drv_data->completion);
    drv_data->status = 0;
    drv_data->dma_fallback = false;
    if (drv_data->target) {
        ret = k1_spi_target_transfer_one(drv_data, message);
        timeout = RT_WAITING_FOREVER;
    } else {
        ret = k1_spi_transfer_one(drv_data, message);
        if (ret < 0 && drv_data->dma_fallback)
            ret = k1_spi_transfer_one(drv_data, message);
        /* Same two wire-times plus 200 ms used by Linux spi_transfer_wait(). */
        ms = 8ULL * 1000 * message->length / drv_data->speed_hz;
        ms += ms + 200;
        ticks = RT_DIV_ROUND_UP_ULL(ms * RT_TICK_PER_SECOND, 1000);
        timeout = (rt_int32_t)rt_min(ticks, (rt_uint64_t)(RT_UINT32_MAX >> 1));
    }
    if (ret > 0) {
        if (drv_data->target)
            ret = rt_completion_wait_flags(&drv_data->completion, timeout, RT_INTERRUPTIBLE);
        else
            ret = rt_completion_wait(&drv_data->completion, timeout);
    }

    if (!drv_data->target && ret == -RT_ETIMEOUT)
        k1_spi_log_timeout(drv_data, message);

    if (drv_data->target) {
        flags = rt_spin_lock_irqsave(&drv_data->target->lock);
        if (!ret)
            ret = drv_data->status;
        rt_spin_unlock_irqrestore(&drv_data->target->lock, flags);
        if (ret == -RT_EINTR)
            k1_spi_target_abort(drv_data);
        else if (ret)
            k1_spi_target_handle_err(drv_data, ret);
    } else {
        flags = rt_spin_lock_irqsave(&drv_data->lock);
        if (!ret)
            ret = drv_data->status;
        rt_spin_unlock_irqrestore(&drv_data->lock, flags);
        if (ret) {
            stop_ret = k1_spi_handle_err(drv_data);
            if (stop_ret)
                ret = stop_ret;
        } else if (drv_data->dma_active) {
            ret = k1_spi_dma_stop(drv_data);
            if (!ret && message->recv_buf)
                rt_memcpy(message->recv_buf, drv_data->dma_rx_buffer, message->length);
        }
    }
    if (ret)
        LOG_E("SPI transfer failed: %d", ret);
unprepare:
    if (drv_data->target)
        k1_spi_target_unprepare_message(drv_data);
release_cs:
    if (!drv_data->target && (ret || message->cs_release) &&
        !(spi->config.mode & RT_SPI_NO_CS))
        k1_spi_set_cs(spi, true);
    return ret ? (rt_ssize_t)ret : (rt_ssize_t)message->length;
}

static const struct rt_spi_ops k1_spi_ops =
{
    .configure = k1_spi_configure,
    .xfer = k1_spi_xfer,
};

static void k1_spi_target_set_stopping(struct k1_spi_driver_data *drv_data, bool stopping)
{
    rt_ubase_t flags = rt_spin_lock_irqsave(&drv_data->target->lock);

    drv_data->target->stopping = stopping;
    rt_spin_unlock_irqrestore(&drv_data->target->lock, flags);
}

#ifdef RT_USING_PM
static rt_err_t k1_spi_suspend(const struct rt_device *dev, rt_uint8_t mode)
{
    struct k1_spi_driver_data *drv_data = dev->user_data;
    int ret;

    RT_UNUSED(mode);
    if (!drv_data->initialized)
        return 0;
    /* RT PM may run in the idle/IRQ-off path, where proxy RPCs cannot sleep. */
    if (!rt_scheduler_is_available() || rt_interrupt_get_nest() ||
        rt_hw_interrupt_is_disabled())
        return -RT_EBUSY;
    if (drv_data->target) {
        k1_spi_target_set_stopping(drv_data, true);
        k1_spi_target_abort_transfer(drv_data, -RT_EINTR);
    }
    ret = rt_mutex_take(&drv_data->host.lock, RT_WAITING_FOREVER);
    if (ret) {
        if (drv_data->target)
            k1_spi_target_set_stopping(drv_data, false);
        return ret;
    }
    if (drv_data->dma_active) {
        rt_mutex_release(&drv_data->host.lock);
        return -RT_EBUSY;
    }
    drv_data->top_ctrl = readl(drv_data->base + SSP_TOP_CTRL);
    rt_pic_irq_mask(drv_data->irq);
    k1_spi_register_reset(drv_data, false);
    rt_clk_disable_unprepare(drv_data->clk);
    rt_clk_disable_unprepare(drv_data->clk_bus);
    drv_data->initialized = false;
    drv_data->suspended = true;
    rt_mutex_release(&drv_data->host.lock);
    return 0;
}

static void k1_spi_resume(const struct rt_device *dev, rt_uint8_t mode)
{
    struct k1_spi_driver_data *drv_data = dev->user_data;
    int ret;

    RT_UNUSED(mode);
    if (!drv_data->suspended)
        return;
    if (!rt_scheduler_is_available() || rt_interrupt_get_nest() ||
        rt_hw_interrupt_is_disabled()) {
        LOG_E("cannot resume SPI proxy clocks outside IRQ-enabled thread context");
        return;
    }
    ret = rt_mutex_take(&drv_data->host.lock, RT_WAITING_FOREVER);
    if (ret) {
        LOG_E("SPI bus busy during resume: %d", ret);
        return;
    }
    drv_data->suspended = false;
    ret = k1_spi_prepare_hardware(drv_data);
    if (!ret) {
        writel(drv_data->top_ctrl, drv_data->base + SSP_TOP_CTRL);
        if (drv_data->target)
            k1_spi_target_set_stopping(drv_data, false);
    } else {
        drv_data->suspended = true;
        LOG_E("failed to resume SPI controller: %d", ret);
    }
    rt_mutex_release(&drv_data->host.lock);
}

static const struct rt_device_pm_ops k1_spi_pm_ops =
{
    .suspend = k1_spi_suspend,
    .resume = k1_spi_resume,
};
#endif

static rt_err_t k1_spi_probe(struct rt_platform_device *pdev)
{
    struct rt_device *dev = &pdev->parent;
    struct k1_spi_driver_data *drv_data;
    rt_uint64_t size, address;
    rt_isr_handler_t irq_handler;
    bool slave_mode;
    rt_uint32_t num_cs = 1;
    int ret, id;
    char name[RT_NAME_MAX];

    slave_mode = rt_dm_dev_prop_read_bool(dev, "spi-slave");
    rt_dm_dev_prop_read_u32(dev, "num-cs", &num_cs);
    if (!slave_mode && num_cs != 1) {
        LOG_E("controller supports one native chip select");
        return -RT_EINVAL;
    }
    id = rt_ofw_get_alias_id(dev->ofw_node, "spi");
    if (id < 0) {
        LOG_E("missing SPI alias");
        return -RT_EINVAL;
    }
    ret = rt_dm_dev_get_address(dev, 0, &address, &size);
    if (ret || size < SSP_STATUS + sizeof(rt_uint32_t)) {
        LOG_E("invalid SPI register resource");
        return ret ? ret : -RT_EINVAL;
    }
    drv_data = rt_calloc(1, sizeof(*drv_data) +
                        (slave_mode ? sizeof(*drv_data->target) : 0));
    if (!drv_data)
        return -RT_ENOMEM;
    drv_data->dev = dev;
    drv_data->base_addr = address;
    drv_data->base = rt_dm_dev_iomap(dev, 0);
    drv_data->clk_bus = rt_clk_get_by_name(dev, "bus");
    if (rt_dm_dev_prop_index_of_string(dev, "clock-names", "core") >= 0)
        drv_data->clk = rt_clk_get_by_name(dev, "core");
    else
        drv_data->clk = rt_clk_get_by_name(dev, "func");
    drv_data->reset = rt_reset_control_get_by_index(dev, 0);
    if (!drv_data->base || rt_is_err_or_null(drv_data->clk_bus) ||
        rt_is_err_or_null(drv_data->clk) || rt_is_err_or_null(drv_data->reset)) {
        ret = -RT_EIO;
        goto free_resources;
    }
    drv_data->irq = rt_dm_dev_get_irq(dev, 0);
    if (drv_data->irq < 0) {
        ret = drv_data->irq;
        goto free_resources;
    }
    ret = rt_pin_ctrl_confs_apply_by_name(dev, "default");
    if (ret)
        goto free_resources;

    rt_spin_lock_init(&drv_data->lock);
    rt_completion_init(&drv_data->completion);
    drv_data->host.parent.ofw_node = dev->ofw_node;
    drv_data->host.slave = slave_mode;
    drv_data->host.num_chipselect = 1;
    for (int i = 0; i < RT_SPI_CS_CNT_MAX; ++i)
        drv_data->host.cs_pins[i] = PIN_NONE;
    drv_data->max_speed_hz = K1_SPI_MAX_SPEED_HZ;
    rt_dm_dev_prop_read_u32(dev, "spi-max-frequency", &drv_data->max_speed_hz);
    if (drv_data->max_speed_hz < K1_SPI_MIN_SPEED_HZ ||
        drv_data->max_speed_hz > K1_SPI_MAX_SPEED_HZ) {
        ret = -RT_EINVAL;
        goto free_resources;
    }
    if (slave_mode) {
        drv_data->target = (void *)(drv_data + 1);
        rt_spin_lock_init(&drv_data->target->lock);
    } else if (rt_dm_dev_prop_read_bool(dev, "dmas")) {
        ret = k1_spi_dma_setup(drv_data, dev);
        if (ret)
            LOG_W("DMA setup failed (%d), falling back to PIO", ret);
    } else
        LOG_I("DMA not available; using PIO");

    rt_snprintf(name, sizeof(name), "spi%d", id);
    rt_pic_irq_mask(drv_data->irq);
    irq_handler = slave_mode ? k1_spi_target_isr : k1_spi_ssp_isr;
    ret = rt_pic_attach_irq(drv_data->irq, irq_handler, drv_data, name, RT_IRQ_F_NONE);
    if (ret)
        goto free_resources;
    dev->user_data = drv_data;
    ret = rt_spi_bus_register(&drv_data->host, name, &k1_spi_ops);
    if (ret) {
        rt_pic_irq_mask(drv_data->irq);
        rt_pic_detach_irq(drv_data->irq, drv_data);
        dev->user_data = RT_NULL;
        goto free_resources;
    }
#ifdef RT_USING_PM
    rt_pm_device_register(dev, &k1_spi_pm_ops);
#endif
    LOG_I("%s registered, %s, %s", name, slave_mode ? "slave" : "master",
          drv_data->dma_enabled ? "DMA/PIO" : "PIO");
    return 0;

free_resources:
    LOG_E("SPI probe failed: %d", ret);
    k1_spi_dma_cleanup(drv_data);
    if (drv_data->initialized) {
        k1_spi_register_reset(drv_data, false);
        rt_clk_disable_unprepare(drv_data->clk);
        rt_clk_disable_unprepare(drv_data->clk_bus);
    }
    if (!rt_is_err_or_null(drv_data->reset))
        rt_reset_control_put(drv_data->reset);
    if (!rt_is_err_or_null(drv_data->clk))
        rt_clk_put(drv_data->clk);
    if (!rt_is_err_or_null(drv_data->clk_bus))
        rt_clk_put(drv_data->clk_bus);
    if (drv_data->base)
        rt_iounmap(drv_data->base);
    rt_free(drv_data);
    return ret;
}

static rt_err_t k1_spi_shutdown(struct rt_platform_device *pdev)
{
    struct k1_spi_driver_data *drv_data = pdev->parent.user_data;
    int ret;

    if (!drv_data->initialized)
        return 0;
    if (!rt_scheduler_is_available() || rt_interrupt_get_nest() ||
        rt_hw_interrupt_is_disabled())
        return -RT_EBUSY;
    if (drv_data->target) {
        k1_spi_target_set_stopping(drv_data, true);
        k1_spi_target_abort_transfer(drv_data, -RT_EINTR);
    }
    ret = rt_mutex_take(&drv_data->host.lock, RT_WAITING_FOREVER);
    if (ret)
        return ret;
    ret = k1_spi_handle_err(drv_data);
    if (!ret) {
        rt_pic_irq_mask(drv_data->irq);
        if (drv_data->host.owner)
            k1_spi_cleanup(drv_data->host.owner);
        else
            k1_spi_register_reset(drv_data, false);
        rt_clk_disable_unprepare(drv_data->clk);
        rt_clk_disable_unprepare(drv_data->clk_bus);
        drv_data->initialized = false;
        drv_data->suspended = true;
    }
    rt_mutex_release(&drv_data->host.lock);
    return ret;
}

static rt_err_t k1_spi_remove(struct rt_platform_device *pdev)
{
    /* RT SPI lacks bus unregister; clients may retain registered bus pointers. */
    RT_UNUSED(pdev);
    return -RT_ENOSYS;
}

static const struct rt_ofw_node_id k1_spi_dt_ids[] =
{
    { .compatible = "spacemit,k1-spi" },
    { .compatible = "spacemit,k3-spi" },
    { }
};

static struct rt_platform_driver k1_spi_driver =
{
    .name = "k1-spi",
    .ids = k1_spi_dt_ids,
    .probe = k1_spi_probe,
    .remove = k1_spi_remove,
    .shutdown = k1_spi_shutdown,
};

static int k1_spi_init(void)
{
    return rt_platform_driver_register(&k1_spi_driver);
}
INIT_DEVICE_EXPORT(k1_spi_init);
