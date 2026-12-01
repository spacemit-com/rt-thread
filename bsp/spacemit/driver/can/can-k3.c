/*
 * Copyright (c) 2026, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 FlexCAN (CAN-FD) controller driver for RT-Thread Smart.
 *
 * The K3 integrates the NXP/Freescale FlexCAN IP.  This driver implements the
 * register layout, the mailbox scheme and the initialization sequence for that
 * IP, adapted to the RT-Thread CAN device framework
 * (components/drivers/can) plus the K3 OFW/DM + cru-proxy clock/reset model.
 *
 * Hardware references (authoritative):
 *   drivers/net/can/flexcan/flexcan-core.c  (register layout & init)
 *   arch/riscv/boot/dts/spacemit/k3.dtsi    (flexcan0..4 nodes)
 *
 * Key K3 specifics carried over from the FlexCAN reference driver:
 *   - mailbox (not FIFO) RX path:   QUIRK_USE_RX_MAILBOX, MAX_RX_MAILBOX == 12
 *   - CAN-FD:                        QUIRK_SUPPORT_FD
 *   - ECC RAM init:                  QUIRK_SUPPORT_ECC  (flexcan_ram_init)
 *   - QUIRK_DISABLE_RXFG | QUIRK_ENABLE_EACEN_RRS | QUIRK_DISABLE_MECR |
 *     QUIRK_BROKEN_PERR_STATE
 */

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <ioremap.h>

#include <drivers/ofw.h>
#include <drivers/ofw_io.h>
#include <drivers/ofw_irq.h>
#include <drivers/clk.h>
#include <drivers/reset.h>
#include <drivers/platform.h>
#include <drivers/core/dm.h>
#include <drivers/pic.h>
#include <drivers/dev_can.h>

#include "spacemit_cru_proxy_protocol.h"
#include "spacemit_cru_proxy.h"

#define DBG_TAG "can.k3"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

#include "can-k3.h"

/* Resolve a mailbox index to its can_ctrl address. */
static volatile struct k3_flexcan_mb *k3_can_get_mb(struct k3_can *can,
                                                    rt_uint32_t mb_idx)
{
    rt_uint32_t bank_size = K3_CAN_MB_BANK_BYTES / can->mb_size;
    rt_uint32_t bank = (mb_idx >= bank_size) ? 1 : 0;

    if (bank)
        mb_idx -= bank_size;

    return (volatile struct k3_flexcan_mb *)
        (void *)&can->regs->mb[bank][can->mb_size * mb_idx];
}

/* FlexCAN stores the MB payload as big-endian 32-bit words. */
rt_inline void k3_can_payload_store(rt_uint8_t *dst, rt_uint32_t be_word)
{
    rt_uint32_t v = rt_cpu_to_be32(be_word);
    rt_memcpy(dst, &v, sizeof(v));
}

rt_inline rt_uint32_t k3_can_payload_load(const rt_uint8_t *src)
{
    rt_uint32_t v;
    rt_memcpy(&v, src, sizeof(v));
    return rt_be32_to_cpu(v);
}

/* ------------------------------------------------------------------ */
/* Chip-level primitives (ported from the FlexCAN reference driver)    */
/* ------------------------------------------------------------------ */

static rt_err_t k3_can_chip_enable(struct k3_can *can)
{
    reg_wr(&can->regs->mcr, reg_rd(&can->regs->mcr) & ~FLEXCAN_MCR_MDIS);

    /* wait for module out of low power (LPM_ACK clears) */
    for (rt_uint32_t i = 0; i < K3_FLEXCAN_TIMEOUT_US / 10; i++)
    {
        if (!(reg_rd(&can->regs->mcr) & FLEXCAN_MCR_LPM_ACK))
            return RT_EOK;
        rt_hw_us_delay(10);
    }
    return -RT_ETIMEOUT;
}

static rt_err_t k3_can_chip_softreset(struct k3_can *can)
{
    reg_wr(&can->regs->mcr, FLEXCAN_MCR_SOFTRST);
    for (rt_uint32_t i = 0; i < K3_FLEXCAN_TIMEOUT_US / 10; i++)
    {
        if (!(reg_rd(&can->regs->mcr) & FLEXCAN_MCR_SOFTRST))
            return RT_EOK;
        rt_hw_us_delay(10);
    }
    return -RT_ETIMEOUT;
}

static rt_err_t k3_can_chip_freeze(struct k3_can *can)
{
    reg_wr(&can->regs->mcr, reg_rd(&can->regs->mcr) |
           FLEXCAN_MCR_FRZ | FLEXCAN_MCR_HALT);

    for (rt_uint32_t i = 0; i < K3_FLEXCAN_TIMEOUT_US / 10; i++)
    {
        if (reg_rd(&can->regs->mcr) & FLEXCAN_MCR_FRZ_ACK)
            return RT_EOK;
        rt_hw_us_delay(10);
    }
    return -RT_ETIMEOUT;
}

static rt_err_t k3_can_chip_unfreeze(struct k3_can *can)
{
    reg_wr(&can->regs->mcr, reg_rd(&can->regs->mcr) & ~FLEXCAN_MCR_HALT);

    for (rt_uint32_t i = 0; i < K3_FLEXCAN_TIMEOUT_US / 10; i++)
    {
        if (!(reg_rd(&can->regs->mcr) & FLEXCAN_MCR_FRZ_ACK))
            return RT_EOK;
        rt_hw_us_delay(10);
    }
    return -RT_ETIMEOUT;
}

/* ECC RAM init — required before first use on ECC-enabled FlexCAN cores.
 * Port of flexcan_ram_init() (CONFIG_SOC_SPACEMIT variant). */
static void k3_can_ram_init(struct k3_can *can)
{
    volatile struct k3_flexcan_regs *regs = can->regs;
    rt_uint32_t reg_ctrl2 = reg_rd(&regs->ctrl2);
    rt_uint32_t count;

    reg_ctrl2 |= FLEXCAN_CTRL2_WRMFRZ;
    reg_wr(&regs->ctrl2, reg_ctrl2);

    /* clear 0x080 .. 0xADF (classic MB + mask region) word by word */
    for (count = 0; count < (0xAE0 - 0x80) / 4; count++)
        reg_wr((volatile rt_uint32_t *)&regs->mb[0][0] + count, 0);

    if (can->fd_enabled)
    {
        /* clear FD message-buffer region 0xF28 .. 0xFFF */
        volatile rt_uint32_t *fd = &regs->tx_smb_fd[0];
        for (count = 0; count < (0x1000 - 0xF28) / 4; count++)
            reg_wr(fd + count, 0);
    }

    reg_ctrl2 &= ~FLEXCAN_CTRL2_WRMFRZ;
    reg_wr(&regs->ctrl2, reg_ctrl2);
}

/* ------------------------------------------------------------------ */
/* Bit timing                                                          */
/* ------------------------------------------------------------------ */

/* Faithful port of can_calc_bittiming() (drivers/net/can/dev/calc_bittiming.c).
 * Key points: iterate over tseg (not brp), minimise bitrate error first, and pick the
 * sample point by bitrate (>800k=750, >500k=800, otherwise 875). This yields the same
 * brp/tq layout as the peer. Under BRS the data phase runs at a different rate;
 * a mismatched brp/tq would break TDC and sample point and cause CRC errors.
 *
 * Constraints are parameterised: the arbitration phase (CBT) uses tseg1 2..96 /
 * tseg2 2..32 / sjw<=16; the data phase (FDCBT) uses tseg1 2..39 / tseg2 2..8 /
 * sjw<=4 (flexcan's bittiming_const). */
static rt_bool_t k3_can_calc_timing(rt_uint32_t clk, rt_uint32_t bitrate,
                                    rt_uint32_t tseg1_min, rt_uint32_t tseg1_max,
                                    rt_uint32_t tseg2_min, rt_uint32_t tseg2_max,
                                    rt_uint32_t sjw_max,
                                    rt_uint32_t *brp, rt_uint32_t *prop_seg,
                                    rt_uint32_t *phase_seg1,
                                    rt_uint32_t *phase_seg2, rt_uint32_t *sjw)
{
    rt_uint32_t sample_point_nominal;
    rt_uint32_t best_bitrate_error = 0xffffffffU;
    rt_uint32_t best_sample_point_error = 0xffffffffU;
    rt_uint32_t best_tseg = 0, best_brp = 0;
    rt_uint32_t best_t1 = 0, best_t2 = 0;
    rt_uint32_t tseg;

    if (bitrate == 0)
        return RT_FALSE;

    if (bitrate > 800000U)
        sample_point_nominal = 750;
    else if (bitrate > 500000U)
        sample_point_nominal = 800;
    else
        sample_point_nominal = 875;

    /* tseg even = round down, odd = round up (tseg is encoded at 2x) */
    for (tseg = (tseg1_max + tseg2_max) * 2 + 1;
         tseg >= (tseg1_min + tseg2_min) * 2; tseg--)
    {
        rt_uint32_t tsegall = 1 + tseg / 2;   /* + sync seg */
        rt_uint32_t b, bitrate_actual, bitrate_error;
        rt_uint32_t sp_err, t1, t2;
        rt_uint32_t best_sp_err = 0xffffffffU;
        int i;

        b = clk / (tsegall * bitrate) + (tseg % 2);
        b = (b / 1) * 1;   /* brp_inc == 1 */
        if (b < 1 || b > 1024)
            continue;

        bitrate_actual = clk / (b * tsegall);
        bitrate_error = (bitrate_actual > bitrate) ?
                        (bitrate_actual - bitrate) : (bitrate - bitrate_actual);

        if (bitrate_error > best_bitrate_error)
            continue;
        if (bitrate_error < best_bitrate_error)
            best_sample_point_error = 0xffffffffU;

        /* can_update_sample_point */
        t1 = 0; t2 = 0;
        for (i = 0; i <= 1; i++)
        {
            rt_uint32_t s2 = tseg / 2 + 1 -
                            (sample_point_nominal * (tseg / 2 + 1)) / 1000 - i;
            rt_uint32_t s1, sp;
            if (s2 < tseg2_min) s2 = tseg2_min;
            if (s2 > tseg2_max) s2 = tseg2_max;
            s1 = tseg / 2 - s2;
            if (s1 > tseg1_max)
            {
                s1 = tseg1_max;
                s2 = tseg / 2 - s1;
            }
            sp = 1000 * (tseg / 2 + 1 - s2) / (tseg / 2 + 1);
            sp_err = (sp > sample_point_nominal) ?
                     (sp - sample_point_nominal) : (sample_point_nominal - sp);
            if (sp <= sample_point_nominal && sp_err < best_sp_err)
            {
                best_sp_err = sp_err;
                t1 = s1; t2 = s2;
            }
        }
        sp_err = best_sp_err;

        if (sp_err >= best_sample_point_error)
            continue;

        best_sample_point_error = sp_err;
        best_bitrate_error = bitrate_error;
        best_tseg = tseg / 2;
        best_brp = b;
        best_t1 = t1;
        best_t2 = t2;

        if (bitrate_error == 0 && sp_err == 0)
            break;
    }

    if (best_bitrate_error == 0xffffffffU)
        return RT_FALSE;

    *brp = best_brp;
    *prop_seg = best_t1 / 2;
    *phase_seg1 = best_t1 - *prop_seg;
    *phase_seg2 = best_t2;
    /* can_sjw_set_default: sjw = max(1, min(phase_seg1, phase_seg2/2)) */
    {
        rt_uint32_t s = *phase_seg2 / 2;
        if (s < 1) s = 1;
        if (s > *phase_seg1) s = *phase_seg1;
        if (s > sjw_max) s = sjw_max;
        *sjw = s;
    }

    return RT_TRUE;
}

static void k3_can_set_bittiming(struct k3_can *can, rt_uint32_t bitrate,
                                 rt_uint32_t fd_bitrate)
{
    volatile struct k3_flexcan_regs *regs = can->regs;
    rt_uint32_t brp, prop_seg, phase_seg1, phase_seg2, sjw;

    if (!k3_can_calc_timing(can->clk_rate, bitrate,
                            2, 96, 2, 32, 16,
                            &brp, &prop_seg, &phase_seg1, &phase_seg2, &sjw))
    {
        LOG_W("%s: no timing for clk=%u bitrate=%u, using CBT defaults",
              can->name, can->clk_rate, bitrate);
        brp = 1; prop_seg = 7; phase_seg1 = 7; phase_seg2 = 3; sjw = 3;
    }

    if (phase_seg1 > 32)
    {
        prop_seg += phase_seg1 - 32;
        phase_seg1 = 32;
    }

    /* K3 FlexCAN supports FD, so program CBT (not CTRL). */
    reg_wr(&regs->cbt,
           FLEXCAN_CBT_BTF |
           FLEXCAN_CBT_EPRESDIV(brp - 1) |
           FLEXCAN_CBT_ERJW(sjw - 1) |
           FLEXCAN_CBT_EPROPSEG(prop_seg - 1) |
           FLEXCAN_CBT_EPSEG1(phase_seg1 - 1) |
           FLEXCAN_CBT_EPSEG2(phase_seg2 - 1));

    LOG_D("%s: bitrate=%u clk=%u brp=%u prop=%u seg1=%u seg2=%u sjw=%u",
          can->name, bitrate, can->clk_rate, brp, prop_seg,
          phase_seg1, phase_seg2, sjw);

    if (can->fd_enabled)
    {
        rt_uint32_t dbrp, dprop, dpseg1, dpseg2, dsjw;
        rt_uint32_t dbitrate = fd_bitrate ? fd_bitrate : bitrate;
        rt_uint32_t reg_fdctrl;

        if (!k3_can_calc_timing(can->clk_rate, dbitrate,
                                2, 39, 2, 8, 4,
                                &dbrp, &dprop, &dpseg1, &dpseg2, &dsjw))
        {
            dbrp = brp; dprop = prop_seg; dpseg1 = phase_seg1;
            dpseg2 = phase_seg2; dsjw = sjw;
        }

        if (dpseg1 > 8)
        {
            dprop += dpseg1 - 8;
            dpseg1 = 8;
        }
        if (dprop > 31)
            dprop = 31;
        if (dpseg2 > 8)
            dpseg2 = 8;
        if (dsjw > 8)
            dsjw = 8;

        reg_wr(&regs->fdcbt,
               FLEXCAN_FDCBT_FPRESDIV(dbrp - 1) |
               FLEXCAN_FDCBT_FRJW(dsjw - 1) |
               FLEXCAN_FDCBT_FPROPSEG(dprop) |
               FLEXCAN_FDCBT_FPSEG1(dpseg1 - 1) |
               FLEXCAN_FDCBT_FPSEG2(dpseg2 - 1));

        reg_fdctrl = reg_rd(&regs->fdctrl);
        if (can->can_dev.config.mode == RT_CAN_MODE_LOOPBACK ||
            can->can_dev.config.mode == RT_CAN_MODE_LOOPBACKANLISTEN)
        {
            reg_fdctrl &= ~(FLEXCAN_FDCTRL_TDCEN | FLEXCAN_FDCTRL_TDCOFF(0x1f));
        }
        else
        {
            rt_uint32_t tdc_off = (dpseg1 + dprop + 1) * dbrp;
            if (tdc_off > 0x1f)
                tdc_off = 0x1f;
            reg_fdctrl |= FLEXCAN_FDCTRL_TDCEN | FLEXCAN_FDCTRL_TDCOFF(tdc_off);
        }
        reg_wr(&regs->fdctrl, reg_fdctrl);

        LOG_D("%s: fd dbitrate=%u dbrp=%u dprop=%u dseg1=%u dseg2=%u dsjw=%u",
              can->name, dbitrate, dbrp, dprop, dpseg1, dpseg2, dsjw);
    }
}

/* ------------------------------------------------------------------ */
/* Chip start/stop (ported from flexcan_chip_start)                    */
/* ------------------------------------------------------------------ */

static rt_err_t k3_can_chip_start(struct k3_can *can, struct can_configure *cfg)
{
    volatile struct k3_flexcan_regs *regs = can->regs;
    rt_uint32_t reg_mcr, reg_ctrl, reg_ctrl2, reg_mecr;
    rt_err_t err;
    rt_uint32_t i;

    can->fd_enabled = 0;
#ifdef RT_CAN_USING_CANFD
    can->fd_enabled = (cfg->enable_canfd != 0) ? 1 : 0;
#endif

    /* Recompute mailbox geometry for the negotiated mode (same formula as
     * flexcan_rx_offload_setup).  FD MBs are 72 bytes, classic 16. */
    can->mb_size = can->fd_enabled ? K3_CAN_MB_SIZE_FD : K3_CAN_MB_SIZE_CLASSIC;
    can->mb_count = (K3_CAN_MB_BANK_BYTES / can->mb_size) * 2;
    can->tx_mb_idx = can->mb_count - 1;
    can->rx_mb_last = can->mb_count - 2;

    err = k3_can_chip_enable(can);
    if (err)
        goto out;

    err = k3_can_chip_softreset(can);
    if (err)
        goto out_disable;

    k3_can_ram_init(can);
#ifdef RT_CAN_USING_CANFD
    k3_can_set_bittiming(can, cfg->baud_rate, cfg->baud_rate_fd);
#else
    k3_can_set_bittiming(can, cfg->baud_rate, 0);
#endif

    err = k3_can_chip_freeze(can);
    if (err)
        goto out_disable;

    /* ---- MCR ---- */
    reg_mcr = reg_rd(&regs->mcr);
    reg_mcr &= ~FLEXCAN_MCR_MAXMB(0xff);
    /* K3 (CONFIG_SOC_SPACEMIT) sets SUPV|WRN_EN|IDAM_C|MAXMB and, unless a
     * fixed-ID filter table is in use, IRMQ.  We do not use fix_id here. */
    reg_mcr |= FLEXCAN_MCR_SUPV | FLEXCAN_MCR_WRN_EN |
               FLEXCAN_MCR_IDAM_C | FLEXCAN_MCR_MAXMB(can->tx_mb_idx) |
               FLEXCAN_MCR_IRMQ;

    /* mailbox RX path -> FIFO disabled */
    reg_mcr &= ~FLEXCAN_MCR_FEN;

    /* self reception: enabled in loopback only */
    if (cfg->mode == RT_CAN_MODE_LOOPBACK ||
        cfg->mode == RT_CAN_MODE_LOOPBACKANLISTEN)
        reg_mcr &= ~FLEXCAN_MCR_SRX_DIS;
    else
        reg_mcr |= FLEXCAN_MCR_SRX_DIS;

    /* CAN-FD enable */
    if (can->fd_enabled)
        reg_mcr |= FLEXCAN_MCR_FDEN;
    else
        reg_mcr &= ~FLEXCAN_MCR_FDEN;

    reg_wr(&regs->mcr, reg_mcr);

    /* ---- CTRL ---- */
    reg_ctrl = reg_rd(&regs->ctrl);
    reg_ctrl &= ~(FLEXCAN_CTRL_TSYN | FLEXCAN_CTRL_LPB |
                  FLEXCAN_CTRL_LOM | FLEXCAN_CTRL_SMP);
    reg_ctrl |= FLEXCAN_CTRL_BOFF_REC | FLEXCAN_CTRL_LBUF |
                FLEXCAN_CTRL_ERR_STATE;
    if (cfg->mode == RT_CAN_MODE_LOOPBACK ||
        cfg->mode == RT_CAN_MODE_LOOPBACKANLISTEN)
        reg_ctrl |= FLEXCAN_CTRL_LPB;
    if (cfg->mode == RT_CAN_MODE_LISTEN ||
        cfg->mode == RT_CAN_MODE_LOOPBACKANLISTEN)
        reg_ctrl |= FLEXCAN_CTRL_LOM;

    /* leave interrupts disabled for now (enabled in ISR attach path) */
    reg_ctrl &= ~FLEXCAN_CTRL_ERR_BUS;
    reg_wr(&regs->ctrl, reg_ctrl);

    /* ---- CTRL2: QUIRK_ENABLE_EACEN_RRS ---- */
    reg_ctrl2 = reg_rd(&regs->ctrl2);
    reg_ctrl2 |= FLEXCAN_CTRL2_EACEN | FLEXCAN_CTRL2_RRS;
    /* ISO CAN FD: flexcan sets ISOCANFDEN by default (unless FD_NON_ISO is
     * configured), i.e. ISO FD frame format (different CRC length/stuffing count).
     * Must match the peer, otherwise it fails the CRC check, stops ACKing and we
     * go bus-off. */
    if (can->fd_enabled)
        reg_ctrl2 |= FLEXCAN_CTRL2_ISOCANFDEN;
    else
        reg_ctrl2 &= ~FLEXCAN_CTRL2_ISOCANFDEN;
    reg_wr(&regs->ctrl2, reg_ctrl2);

    /* ---- FDCTRL: mailbox data size ---- */
    if (can->fd_enabled)
    {
        rt_uint32_t fdctrl = reg_rd(&regs->fdctrl);
        fdctrl &= ~(FLEXCAN_FDCTRL_MBDSR1 | FLEXCAN_FDCTRL_MBDSR0);
        fdctrl |= (FLEXCAN_FDCTRL_MBDSR_64 << 19) |
                  (FLEXCAN_FDCTRL_MBDSR_64 << 16);
        fdctrl |= FLEXCAN_FDCTRL_FDRATE;   /* FD mode enable bit */
        reg_wr(&regs->fdctrl, fdctrl);
    }
    else
    {
        rt_uint32_t fdctrl = reg_rd(&regs->fdctrl);
        fdctrl &= ~FLEXCAN_FDCTRL_FDRATE;
        reg_wr(&regs->fdctrl, fdctrl);
    }

    /* ---- RX mailboxes: arm as RX_EMPTY ---- */
    for (i = K3_CAN_RX_MB_FIRST; i <= can->rx_mb_last; i++)
    {
        volatile struct k3_flexcan_mb *mb = k3_can_get_mb(can, i);
        reg_wr(&mb->can_ctrl, FLEXCAN_MB_CODE_RX_EMPTY);
    }

    /* ---- reserved MB0 + TX MB: INACTIVE ---- */
    reg_wr(&k3_can_get_mb(can, K3_CAN_TX_MB_RESERVED)->can_ctrl,
           FLEXCAN_MB_CODE_TX_INACTIVE);
    reg_wr(&k3_can_get_mb(can, can->tx_mb_idx)->can_ctrl,
           FLEXCAN_MB_CODE_TX_INACTIVE);

    /* ---- acceptance masks: accept everything ---- */
    reg_wr(&regs->rxgmask, 0x0);
    reg_wr(&regs->rx14mask, 0x0);
    reg_wr(&regs->rx15mask, 0x0);
    reg_wr(&regs->rxfgmask, 0x0);   /* QUIRK_DISABLE_RXFG */
    for (i = 0; i < can->mb_count; i++)
        reg_wr(&regs->rximr[i], 0x0);

    /* ---- QUIRK_DISABLE_MECR: disable non-correctable error freeze ---- */
    reg_ctrl2 = reg_rd(&regs->ctrl2);
    reg_ctrl2 |= FLEXCAN_CTRL2_ECRWRE;
    reg_wr(&regs->ctrl2, reg_ctrl2);

    reg_mecr = reg_rd(&regs->mecr);
    reg_mecr &= ~FLEXCAN_MECR_ECRWRDIS;
    reg_wr(&regs->mecr, reg_mecr);

    reg_mecr &= ~(FLEXCAN_MECR_NCEFAFRZ | FLEXCAN_MECR_HANCEI_MSK |
                  FLEXCAN_MECR_FANCEI_MSK);
    reg_wr(&regs->mecr, reg_mecr);

    reg_mecr |= FLEXCAN_MECR_ECRWRDIS;
    reg_wr(&regs->mecr, reg_mecr);

    reg_ctrl2 &= ~FLEXCAN_CTRL2_ECRWRE;
    reg_wr(&regs->ctrl2, reg_ctrl2);

    /* ---- go ---- */
    err = k3_can_chip_unfreeze(can);
    if (err)
        goto out_disable;

    return RT_EOK;

out_disable:
    reg_wr(&regs->mcr, reg_rd(&regs->mcr) | FLEXCAN_MCR_MDIS);
out:
    return err;
}

static rt_err_t k3_can_chip_stop(struct k3_can *can)
{
    k3_can_chip_freeze(can);
    reg_wr(&can->regs->mcr, reg_rd(&can->regs->mcr) | FLEXCAN_MCR_MDIS);
    return RT_EOK;
}

/* ------------------------------------------------------------------ */
/* Interrupts                                                          */
/* ------------------------------------------------------------------ */

static void k3_can_enable_irqs(struct k3_can *can)
{
    volatile struct k3_flexcan_regs *regs = can->regs;
    rt_uint64_t imask;
    rt_uint32_t i;

    /* RX mailbox flags + TX mailbox flag */
    imask = FLEXCAN_IFLAG_MB(can->tx_mb_idx);
    for (i = K3_CAN_RX_MB_FIRST; i <= can->rx_mb_last; i++)
        imask |= FLEXCAN_IFLAG_MB(i);

    reg_wr(&regs->imask1, (rt_uint32_t)(imask & 0xffffffffU));
    reg_wr(&regs->imask2, (rt_uint32_t)(imask >> 32));

    /* error/bus-off interrupts */
    reg_wr(&regs->ctrl, reg_rd(&regs->ctrl) | FLEXCAN_CTRL_ERR_BUS);
}

static void k3_can_clear_iflag(volatile struct k3_flexcan_regs *regs,
                               rt_uint64_t bits)
{
    if (bits & 0xffffffffU)
        reg_wr(&regs->iflag1, (rt_uint32_t)(bits & 0xffffffffU));
    if (bits >> 32)
        reg_wr(&regs->iflag2, (rt_uint32_t)(bits >> 32));
}

static void k3_can_isr(int irq, void *param)
{
    struct k3_can *can = param;
    volatile struct k3_flexcan_regs *regs = can->regs;
    rt_uint64_t iflag;
    rt_uint32_t i;

    rt_interrupt_enter();

    iflag = (rt_uint64_t)reg_rd(&regs->iflag2) << 32 | reg_rd(&regs->iflag1);

    /* TX done */
    if (iflag & FLEXCAN_IFLAG_MB(can->tx_mb_idx))
    {
        k3_can_clear_iflag(regs, FLEXCAN_IFLAG_MB(can->tx_mb_idx));
        rt_hw_can_isr(&can->can_dev,
                      RT_CAN_EVENT_TX_DONE | (can->tx_boxno << 8));
    }

    /* RX mailboxes */
    for (i = K3_CAN_RX_MB_FIRST; i <= can->rx_mb_last; i++)
    {
        if (iflag & FLEXCAN_IFLAG_MB(i))
        {
            k3_can_clear_iflag(regs, FLEXCAN_IFLAG_MB(i));
            /* With INT_TX only (no RX FIFO) drop loopback/incoming frames to avoid
             * the framework asserting can_rx != NULL. */
            if (can->can_dev.can_rx != RT_NULL)
                rt_hw_can_isr(&can->can_dev, RT_CAN_EVENT_RX_IND | (i << 8));
        }
    }

    rt_interrupt_leave();
}

/* ------------------------------------------------------------------ */
/* Frame fill/parse (byte-order aware, FD aware)                       */
/* ------------------------------------------------------------------ */

static rt_uint8_t k3_can_dlc2len(rt_uint8_t dlc)
{
    static const rt_uint8_t tbl[16] =
    { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };
    return tbl[dlc & 0xf];
}

static rt_uint8_t k3_can_len2dlc(rt_uint8_t len)
{
    static const rt_uint8_t tbl[65] =
    {
        0, 1, 2, 3, 4, 5, 6, 7, 8,
        9, 9, 9, 9, 10, 10, 10, 10, 11, 11, 11, 11,
        12, 12, 12, 12, 13, 13, 13, 13, 13, 13, 13, 13,
        14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14,
        15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15,
    };
    return (len <= 64) ? tbl[len] : 15;
}

/* Write an rt_can_msg into the TX mailbox (classic or FD). */
static void k3_can_fill_tx_mb(struct k3_can *can, struct k3_flexcan_mb *mb,
                              const struct rt_can_msg *msg)
{
    rt_uint32_t ctrl = FLEXCAN_MB_CODE_TX_DATA;
    rt_uint32_t can_id;
    rt_uint32_t n_words;
    rt_uint32_t i;

    if (msg->ide == RT_CAN_EXTID)
    {
        can_id = msg->id & 0x1fffffffU;
        ctrl |= FLEXCAN_MB_CNT_IDE | FLEXCAN_MB_CNT_SRR;
    }
    else
    {
        can_id = (msg->id & 0x7ffU) << 18;
    }

    if (msg->rtr == RT_CAN_RTR)
        ctrl |= FLEXCAN_MB_CNT_RTR;

#ifdef RT_CAN_USING_CANFD
    if (msg->fd_frame)
    {
        ctrl |= FLEXCAN_MB_CNT_EDL;
        if (msg->brs)
            ctrl |= FLEXCAN_MB_CNT_BRS;
        ctrl |= FLEXCAN_MB_CNT_LENGTH(k3_can_len2dlc((rt_uint8_t)msg->len));
        n_words = (k3_can_dlc2len(k3_can_len2dlc((rt_uint8_t)msg->len)) + 3) / 4;
    }
    else
#endif
    {
        ctrl |= FLEXCAN_MB_CNT_LENGTH((msg->len > 8) ? 8 : msg->len);
        n_words = 2;
    }

    /* write payload first, then id, then code (code write commits the MB) */
    for (i = 0; i < n_words; i++)
    {
        rt_uint32_t w = 0;
        rt_uint8_t b[4] = { 0, 0, 0, 0 };
        for (rt_uint32_t j = 0; j < 4; j++)
        {
            rt_uint32_t off = i * 4 + j;
            if (off < msg->len)
                b[j] = msg->data[off];
        }
        rt_memcpy(&w, b, 4);
        reg_wr(&mb->data[i], rt_cpu_to_be32(w));
    }

    reg_wr(&mb->can_id, can_id);
    reg_wr(&mb->can_ctrl, ctrl);
}

/* Parse a filled RX mailbox into an rt_can_msg. */
static void k3_can_parse_rx_mb(struct k3_can *can, struct k3_flexcan_mb *mb,
                               struct rt_can_msg *msg)
{
    rt_uint32_t ctrl = reg_rd(&mb->can_ctrl);
    rt_uint32_t can_id = reg_rd(&mb->can_id);
    rt_uint32_t dlc = (ctrl >> 16) & 0xf;
    rt_uint32_t len;
    rt_uint32_t n_words;

    rt_memset(msg, 0, sizeof(*msg));

    if (ctrl & FLEXCAN_MB_CNT_IDE)
    {
        msg->ide = RT_CAN_EXTID;
        msg->id = can_id & 0x1fffffffU;
    }
    else
    {
        msg->ide = RT_CAN_STDID;
        msg->id = (can_id >> 18) & 0x7ffU;
    }

    if (ctrl & FLEXCAN_MB_CNT_EDL)
    {
        len = k3_can_dlc2len((rt_uint8_t)dlc);
#ifdef RT_CAN_USING_CANFD
        msg->fd_frame = 1;
        msg->brs = (ctrl & FLEXCAN_MB_CNT_BRS) ? 1 : 0;
#endif
    }
    else
    {
        len = (dlc > 8) ? 8 : dlc;
        msg->rtr = (ctrl & FLEXCAN_MB_CNT_RTR) ? RT_CAN_RTR : RT_CAN_DTR;
    }

    msg->len = len;
    n_words = (len + 3) / 4;

    for (rt_uint32_t i = 0; i < n_words; i++)
    {
        rt_uint32_t w = rt_be32_to_cpu(reg_rd(&mb->data[i]));
        rt_uint8_t b[4];
        rt_memcpy(b, &w, 4);
        for (rt_uint32_t j = 0; j < 4; j++)
        {
            rt_uint32_t off = i * 4 + j;
            if (off < len)
                msg->data[off] = b[j];
        }
    }
}

/* ------------------------------------------------------------------ */
/* rt_can_ops                                                          */
/* ------------------------------------------------------------------ */

static rt_err_t k3_can_configure(struct rt_can_device *can_dev,
                                 struct can_configure *cfg)
{
    struct k3_can *can = to_k3_can(can_dev);
    rt_err_t err;

    can_dev->config = *cfg;

    err = k3_can_chip_start(can, cfg);
    if (err)
        return err;

    k3_can_enable_irqs(can);

    return RT_EOK;
}

static rt_err_t k3_can_control(struct rt_can_device *can_dev, int cmd, void *arg)
{
    struct k3_can *can = to_k3_can(can_dev);
    rt_err_t res = RT_EOK;

    switch (cmd)
    {
    case RT_DEVICE_CTRL_SET_INT:
        rt_pic_irq_unmask(can->irq);
        break;
    case RT_DEVICE_CTRL_CLR_INT:
        rt_pic_irq_mask(can->irq);
        break;

    case RT_CAN_CMD_SET_BAUD:
    {
        rt_uint32_t baud = (rt_uint32_t)(rt_ubase_t)arg;
        if (baud)
        {
            can_dev->config.baud_rate = baud;
            res = k3_can_configure(can_dev, &can_dev->config);
        }
        else
        {
            res = -RT_ERROR;
        }
        break;
    }

    case RT_CAN_CMD_SET_MODE:
    {
        rt_uint32_t mode = (rt_uint32_t)(rt_ubase_t)arg;
        if (mode > RT_CAN_MODE_LOOPBACKANLISTEN)
        {
            res = -RT_ERROR;
            break;
        }
        can_dev->config.mode = mode;
        res = k3_can_configure(can_dev, &can_dev->config);
        break;
    }

#ifdef RT_CAN_USING_CANFD
    case RT_CAN_CMD_SET_CANFD:
        can_dev->config.enable_canfd = (arg != RT_NULL) ? 1 : 0;
        res = k3_can_configure(can_dev, &can_dev->config);
        break;

    case RT_CAN_CMD_SET_BAUD_FD:
    {
        rt_uint32_t baud = (rt_uint32_t)(rt_ubase_t)arg;
        if (baud)
        {
            can_dev->config.baud_rate_fd = baud;
            res = k3_can_configure(can_dev, &can_dev->config);
        }
        else
        {
            res = -RT_ERROR;
        }
        break;
    }
#endif

    case RT_CAN_CMD_GET_STATUS:
    {
        volatile struct k3_flexcan_regs *regs = can->regs;
        rt_uint32_t ecr = reg_rd(&regs->ecr);
        can_dev->status.rcverrcnt = (ecr >> 8) & 0xff;
        can_dev->status.snderrcnt = (ecr >> 0) & 0xff;
        if (arg)
            rt_memcpy(arg, &can_dev->status, sizeof(can_dev->status));
        break;
    }

    case RT_CAN_CMD_SET_FILTER:
        /* K3 RX path uses per-MB masks (accept-all default).  Hardware filter
         * programming is not yet wired to rt_can_filter_config. */
        res = -RT_ENOSYS;
        break;

    case RT_CAN_CMD_START:
        /* already started in configure(); accepted no-op */
        break;

    default:
        res = -RT_ERROR;
        break;
    }

    return res;
}

static rt_ssize_t k3_can_sendmsg(struct rt_can_device *can_dev,
                                 const void *buf, rt_uint32_t boxno)
{
    struct k3_can *can = to_k3_can(can_dev);
    const struct rt_can_msg *msg = buf;
    volatile struct k3_flexcan_mb *mb = k3_can_get_mb(can, can->tx_mb_idx);

    RT_ASSERT(buf != RT_NULL);

    can->tx_boxno = boxno;
    k3_can_fill_tx_mb(can, (struct k3_flexcan_mb *)mb, msg);

    return RT_EOK;
}

static rt_ssize_t k3_can_recvmsg(struct rt_can_device *can_dev, void *buf,
                                 rt_uint32_t boxno)
{
    struct k3_can *can = to_k3_can(can_dev);
    struct rt_can_msg *msg = buf;
    volatile struct k3_flexcan_mb *mb;

    RT_ASSERT(buf != RT_NULL);

    if (boxno < K3_CAN_RX_MB_FIRST || boxno > can->rx_mb_last)
        return -1;

    mb = k3_can_get_mb(can, boxno);
    k3_can_parse_rx_mb(can, (struct k3_flexcan_mb *)mb, msg);

    /* re-arm the mailbox for the next reception */
    reg_wr(&mb->can_ctrl, FLEXCAN_MB_CODE_RX_EMPTY);

    return 0;
}

static rt_ssize_t k3_can_sendmsg_nonblocking(struct rt_can_device *can_dev,
                                             const void *buf)
{
    struct k3_can *can = to_k3_can(can_dev);
    volatile struct k3_flexcan_mb *mb = k3_can_get_mb(can, can->tx_mb_idx);

    /* single TX mailbox: busy if not INACTIVE yet */
    if ((reg_rd(&mb->can_ctrl) & FLEXCAN_MB_CODE_MASK) !=
        FLEXCAN_MB_CODE_TX_INACTIVE)
        return -RT_EBUSY;

    k3_can_fill_tx_mb(can, (struct k3_flexcan_mb *)mb, buf);

    return RT_EOK;
}

static const struct rt_can_ops k3_can_ops =
{
    .configure = k3_can_configure,
    .control = k3_can_control,
    .sendmsg = k3_can_sendmsg,
    .recvmsg = k3_can_recvmsg,
    .sendmsg_nonblocking = k3_can_sendmsg_nonblocking,
};

/* ------------------------------------------------------------------ */
/* DM/OFW platform driver                                              */
/* ------------------------------------------------------------------ */

static rt_err_t k3_can_probe(struct rt_platform_device *pdev)
{
    struct rt_device *dev = &pdev->parent;
    struct rt_ofw_node *np = dev->ofw_node;
    struct k3_can *can;
    const char *name;
    char isr_name[RT_NAME_MAX];
    rt_err_t err;
    rt_ubase_t rate;

    can = rt_calloc(1, sizeof(*can));
    if (!can)
        return -RT_ENOMEM;

    can->regs = rt_dm_dev_iomap(dev, 0);
    if (!can->regs)
    {
        err = -RT_EIO;
        goto _free;
    }

    /* clocks: "per" (protocol) and "ipg" (bus), via cru-proxy */
    can->clk_per = rt_ofw_get_clk_by_name(np, "per");
    can->clk_ipg = rt_ofw_get_clk_by_name(np, "ipg");
    if (!can->clk_per || !can->clk_ipg)
    {
        LOG_E("missing per/ipg clocks");
        err = -RT_EIO;
        goto _unmap;
    }

    rt_clk_prepare_enable(can->clk_ipg);
    rt_clk_prepare_enable(can->clk_per);

    rate = rt_clk_get_rate(can->clk_per);

    /* Match the clock-frequency declared in the DT: cru-proxy gives the CAN per
     * clock the 20MHz tap (pll6_20) by default, but the com260_ifx board's peer
     * flexcan2 uses 80MHz. A different clock source on the two ends would
     * mismatch the bit timing and they would stop ACKing each other. After reading
     * the DT value, actively set_rate to it so we stay consistent with the peer
     * (especially the peer). */
    {
        rt_uint32_t fixed = 0;
        if (rt_ofw_prop_read_u32(np, "clock-frequency", &fixed) == RT_EOK &&
            fixed && fixed != rate)
        {
            if (rt_clk_set_rate(can->clk_per, fixed) == RT_EOK)
                rate = rt_clk_get_rate(can->clk_per);
        }
    }

    if (!rate)
    {
        LOG_E("per clock rate is 0");
        err = -RT_EIO;
        goto _clk;
    }
    can->clk_rate = (rt_uint32_t)rate;

    /* reset: deassert APBC CAN reset */
    can->rstc = rt_ofw_get_reset_control_by_index(np, 0);
    if (can->rstc)
        rt_reset_control_deassert(can->rstc);

    /* interrupt */
    can->irq = rt_ofw_get_irq(np, 0);
    if (can->irq < 0)
    {
        err = can->irq;
        goto _rst;
    }

    /* mailbox geometry: default to classic; FD re-sizes in configure(). */
    can->mb_size = K3_CAN_MB_SIZE_CLASSIC;
    can->mb_count = (K3_CAN_MB_BANK_BYTES / can->mb_size) * 2;
    can->tx_mb_idx = can->mb_count - 1;
    can->rx_mb_last = can->mb_count - 2;

    /* Default CAN device configuration (baud / software fifo sizes / mode).
     * Without this, open() would allocate zero-sized FIFOs and a 0-tick timer. */
    can->can_dev.config = (struct can_configure)CANDEFAULTCONFIG;
    can->can_dev.config.ticks = 50;

    rt_dm_dev_bind_fwdata(&can->can_dev.parent, np, &can->can_dev);
    dev->user_data = can;

    /* register under the OFW node name ("d4028000.fdcan" etc.) */
    name = rt_dm_dev_get_name(dev);
    rt_strncpy(can->name, name, RT_NAME_MAX - 1);

    err = rt_hw_can_register(&can->can_dev, name, &k3_can_ops, can);
    if (err)
        goto _unbind;

    rt_snprintf(isr_name, RT_NAME_MAX, "%s-can", name);
    err = rt_pic_attach_irq(can->irq, k3_can_isr, can, isr_name, RT_IRQ_F_NONE);
    if (err)
    {
        rt_device_unregister(&can->can_dev.parent);
        goto _unbind;
    }
    /* attach only registers the handler; the APLIC source stays disabled until
     * an explicit enable (same as drv_mbox's rt_pic_irq_unmask).  The CAN
     * framework calls control(SET_INT) on open(), so also wire that below. */
    rt_pic_irq_unmask(can->irq);

    LOG_I("%s probed: base=%p irq=%d clk=%u Hz mb=%u",
          can->name, can->regs, can->irq, can->clk_rate, can->mb_count);

    return RT_EOK;

_unbind:
    rt_dm_dev_unbind_fwdata(&can->can_dev.parent, RT_NULL);
_rst:
    if (can->rstc)
        rt_reset_control_assert(can->rstc);
_clk:
    rt_clk_disable_unprepare(can->clk_per);
    rt_clk_disable_unprepare(can->clk_ipg);
_unmap:
    rt_iounmap(can->regs);
_free:
    rt_free(can);
    return err;
}

static rt_err_t k3_can_remove(struct rt_platform_device *pdev)
{
    struct rt_device *dev = &pdev->parent;
    struct k3_can *can = dev->user_data;

    rt_pic_detach_irq(can->irq, can);
    rt_device_unregister(&can->can_dev.parent);
    rt_dm_dev_unbind_fwdata(&can->can_dev.parent, RT_NULL);

    if (can->rstc)
        rt_reset_control_assert(can->rstc);
    rt_clk_disable_unprepare(can->clk_per);
    rt_clk_disable_unprepare(can->clk_ipg);
    rt_iounmap(can->regs);
    rt_free(can);

    return RT_EOK;
}

static const struct rt_ofw_node_id k3_can_ids[] =
{
    { .compatible = "spacemit,k3-flexcan" },
    { .compatible = "spacemit,k3-flexcan-can2.0" },
    { /* sentinel */ }
};

static struct rt_platform_driver k3_can_driver =
{
    .name = "can-k3",
    .ids = k3_can_ids,
    .probe = k3_can_probe,
    .remove = k3_can_remove,
};

static int k3_can_driver_register(void)
{
    /* The CAN probe deasserts the APBC reset through the cru-proxy, which
     * needs the clock/reset rpmsg services to be up first.  Poll for them
     * before registering the platform driver so probe() does not fail with
     * -RT_EIO on a not-yet-ready reset proxy. */
    rt_tick_t start = rt_tick_get();

    while (spacemit_proxy_service_ready(SPACEMIT_CLK_PROXY_SERVICE) ||
           spacemit_proxy_service_ready(SPACEMIT_RESET_PROXY_SERVICE))
    {
        if (rt_tick_get() - start > rt_tick_from_millisecond(10000))
        {
            LOG_E("k3-can: timed out waiting for CRU services");
            return -RT_ETIMEOUT;
        }
        rt_thread_mdelay(10);
    }

    return rt_platform_driver_register(&k3_can_driver);
}
/* Device level (post-scheduler): the wait loop above uses rt_mutex_take /
 * rt_thread_mdelay, both illegal before the scheduler starts. */
INIT_DEVICE_EXPORT(k3_can_driver_register);
