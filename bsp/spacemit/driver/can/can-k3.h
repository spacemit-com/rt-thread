/*
 * Copyright (c) 2026, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 FlexCAN (CAN-FD) driver internal declarations shared between
 * can-k3.c (the controller driver) and cantest.c (the MSH test command).
 */

#ifndef K3_CAN_H__
#define K3_CAN_H__

#include <rtthread.h>
#include <rtdevice.h>

/* ------------------------------------------------------------------ */
/* Register layout (== flexcan_regs)                                   */
/* ------------------------------------------------------------------ */

#define K3_FLEXCAN_TIMEOUT_US   250

/* FLEXCAN module configuration register (MCR) */
#define FLEXCAN_MCR_MDIS        RT_BIT(31)
#define FLEXCAN_MCR_FRZ         RT_BIT(30)
#define FLEXCAN_MCR_FEN         RT_BIT(29)
#define FLEXCAN_MCR_HALT        RT_BIT(28)
#define FLEXCAN_MCR_NOT_RDY     RT_BIT(27)
#define FLEXCAN_MCR_WAK_MSK     RT_BIT(26)
#define FLEXCAN_MCR_SOFTRST     RT_BIT(25)
#define FLEXCAN_MCR_FRZ_ACK     RT_BIT(24)
#define FLEXCAN_MCR_SUPV        RT_BIT(23)
#define FLEXCAN_MCR_SLF_WAK     RT_BIT(22)
#define FLEXCAN_MCR_WRN_EN      RT_BIT(21)
#define FLEXCAN_MCR_LPM_ACK     RT_BIT(20)
#define FLEXCAN_MCR_WAK_SRC     RT_BIT(19)
#define FLEXCAN_MCR_DOZE        RT_BIT(18)
#define FLEXCAN_MCR_SRX_DIS     RT_BIT(17)
#define FLEXCAN_MCR_IRMQ        RT_BIT(16)
#define FLEXCAN_MCR_LPRIO_EN    RT_BIT(13)
#define FLEXCAN_MCR_AEN         RT_BIT(12)
#define FLEXCAN_MCR_FDEN        RT_BIT(11)
#define FLEXCAN_MCR_MAXMB(x)    ((x) & 0x7f)
#define FLEXCAN_MCR_IDAM_A      (0x0 << 8)
#define FLEXCAN_MCR_IDAM_C      (0x2 << 8)

/* FLEXCAN control register (CTRL) */
#define FLEXCAN_CTRL_PRESDIV(x) (((x) & 0xff) << 24)
#define FLEXCAN_CTRL_RJW(x)     (((x) & 0x03) << 22)
#define FLEXCAN_CTRL_PSEG1(x)   (((x) & 0x07) << 19)
#define FLEXCAN_CTRL_PSEG2(x)   (((x) & 0x07) << 16)
#define FLEXCAN_CTRL_BOFF_MSK   RT_BIT(15)
#define FLEXCAN_CTRL_ERR_MSK    RT_BIT(14)
#define FLEXCAN_CTRL_CLK_SRC    RT_BIT(13)
#define FLEXCAN_CTRL_LPB        RT_BIT(12)
#define FLEXCAN_CTRL_TWRN_MSK   RT_BIT(11)
#define FLEXCAN_CTRL_RWRN_MSK   RT_BIT(10)
#define FLEXCAN_CTRL_SMP        RT_BIT(7)
#define FLEXCAN_CTRL_BOFF_REC   RT_BIT(6)
#define FLEXCAN_CTRL_TSYN       RT_BIT(5)
#define FLEXCAN_CTRL_LBUF       RT_BIT(4)
#define FLEXCAN_CTRL_LOM        RT_BIT(3)
#define FLEXCAN_CTRL_PROPSEG(x) ((x) & 0x07)
#define FLEXCAN_CTRL_ERR_BUS    (FLEXCAN_CTRL_ERR_MSK)
#define FLEXCAN_CTRL_ERR_STATE \
    (FLEXCAN_CTRL_TWRN_MSK | FLEXCAN_CTRL_RWRN_MSK | FLEXCAN_CTRL_BOFF_MSK)

/* FLEXCAN control register 2 (CTRL2) */
#define FLEXCAN_CTRL2_ECRWRE    RT_BIT(29)
#define FLEXCAN_CTRL2_WRMFRZ    RT_BIT(28)
#define FLEXCAN_CTRL2_RFFN(x)   (((x) & 0x0f) << 24)
#define FLEXCAN_CTRL2_TASD(x)   (((x) & 0x1f) << 19)
#define FLEXCAN_CTRL2_MRP       RT_BIT(18)
#define FLEXCAN_CTRL2_RRS       RT_BIT(17)
#define FLEXCAN_CTRL2_EACEN     RT_BIT(16)
#define FLEXCAN_CTRL2_ISOCANFDEN RT_BIT(12)

/* FLEXCAN memory error control register (MECR) */
#define FLEXCAN_MECR_ECRWRDIS   RT_BIT(31)
#define FLEXCAN_MECR_HANCEI_MSK RT_BIT(19)
#define FLEXCAN_MECR_FANCEI_MSK RT_BIT(18)
#define FLEXCAN_MECR_CEI_MSK    RT_BIT(16)
#define FLEXCAN_MECR_NCEFAFRZ   RT_BIT(7)

/* FLEXCAN error and status register (ESR) */
#define FLEXCAN_ESR_TWRN_INT    RT_BIT(17)
#define FLEXCAN_ESR_RWRN_INT    RT_BIT(16)
#define FLEXCAN_ESR_BIT1_ERR    RT_BIT(15)
#define FLEXCAN_ESR_BIT0_ERR    RT_BIT(14)
#define FLEXCAN_ESR_ACK_ERR     RT_BIT(13)
#define FLEXCAN_ESR_CRC_ERR     RT_BIT(12)
#define FLEXCAN_ESR_FRM_ERR     RT_BIT(11)
#define FLEXCAN_ESR_STF_ERR     RT_BIT(10)
#define FLEXCAN_ESR_TX_WRN      RT_BIT(9)
#define FLEXCAN_ESR_RX_WRN      RT_BIT(8)
#define FLEXCAN_ESR_IDLE        RT_BIT(7)
#define FLEXCAN_ESR_TXRX        RT_BIT(6)
#define FLEXCAN_ESR_FLT_CONF_SHIFT (4)
#define FLEXCAN_ESR_FLT_CONF_MASK  (0x3 << FLEXCAN_ESR_FLT_CONF_SHIFT)
#define FLEXCAN_ESR_FLT_CONF_ACTIVE  (0x0 << FLEXCAN_ESR_FLT_CONF_SHIFT)
#define FLEXCAN_ESR_FLT_CONF_PASSIVE (0x1 << FLEXCAN_ESR_FLT_CONF_SHIFT)
#define FLEXCAN_ESR_BOFF_INT    RT_BIT(2)
#define FLEXCAN_ESR_ERR_INT     RT_BIT(1)
#define FLEXCAN_ESR_WAK_INT     RT_BIT(0)

/* FLEXCAN bit timing register (CBT) — used when the IP supports CAN-FD */
#define FLEXCAN_CBT_BTF         RT_BIT(31)
#define FLEXCAN_CBT_EPRESDIV(x) (((x) & 0x3ff) << 21)
#define FLEXCAN_CBT_ERJW(x)     (((x) & 0x1f) << 16)
#define FLEXCAN_CBT_EPROPSEG(x) (((x) & 0x3f) << 10)
#define FLEXCAN_CBT_EPSEG1(x)   (((x) & 0x1f) << 5)
#define FLEXCAN_CBT_EPSEG2(x)   ((x) & 0x1f)

/* FLEXCAN FD data-phase bit timing register (FDCBT) */
#define FLEXCAN_FDCBT_FPRESDIV(x) (((x) & 0x3ff) << 20)
#define FLEXCAN_FDCBT_FRJW(x)     (((x) & 0x7) << 16)
#define FLEXCAN_FDCBT_FPROPSEG(x) (((x) & 0x1f) << 10)
#define FLEXCAN_FDCBT_FPSEG1(x)   (((x) & 0x7) << 5)
#define FLEXCAN_FDCBT_FPSEG2(x)   ((x) & 0x7)

/* FLEXCAN FD control register (FDCTRL) */
#define FLEXCAN_FDCTRL_FDRATE   RT_BIT(31)
#define FLEXCAN_FDCTRL_MBDSR1   (0x3 << 19)
#define FLEXCAN_FDCTRL_MBDSR0   (0x3 << 16)
#define FLEXCAN_FDCTRL_MBDSR_8  0x0
#define FLEXCAN_FDCTRL_MBDSR_64 0x3
#define FLEXCAN_FDCTRL_TDCEN    RT_BIT(15)
#define FLEXCAN_FDCTRL_TDCFAIL  RT_BIT(14)
#define FLEXCAN_FDCTRL_TDCOFF(x) (((x) & 0x1f) << 8)
#define FLEXCAN_FDCTRL_TDCVAL(x) ((x) & 0x3f)

/* FLEXCAN interrupt flag register (IFLAG) */
#define FLEXCAN_IFLAG_MB(x)     RT_BIT_ULL(x)

/* FLEXCAN message buffers */
#define FLEXCAN_MB_CODE_MASK        (0xf << 24)
#define FLEXCAN_MB_CODE_RX_BUSY_BIT (0x1 << 24)
#define FLEXCAN_MB_CODE_RX_INACTIVE (0x0 << 24)
#define FLEXCAN_MB_CODE_RX_EMPTY    (0x4 << 24)
#define FLEXCAN_MB_CODE_RX_FULL     (0x2 << 24)
#define FLEXCAN_MB_CODE_RX_OVERRUN  (0x6 << 24)
#define FLEXCAN_MB_CODE_TX_INACTIVE (0x8 << 24)
#define FLEXCAN_MB_CODE_TX_ABORT    (0x9 << 24)
#define FLEXCAN_MB_CODE_TX_DATA     (0xc << 24)

#define FLEXCAN_MB_CNT_EDL      RT_BIT(31)
#define FLEXCAN_MB_CNT_BRS      RT_BIT(30)
#define FLEXCAN_MB_CNT_ESI      RT_BIT(29)
#define FLEXCAN_MB_CNT_SRR      RT_BIT(22)
#define FLEXCAN_MB_CNT_IDE      RT_BIT(21)
#define FLEXCAN_MB_CNT_RTR      RT_BIT(20)
#define FLEXCAN_MB_CNT_LENGTH(x) (((x) & 0xf) << 16)
#define FLEXCAN_MB_CNT_TIMESTAMP(x) ((x) & 0xffff)

/* Mailbox scheme (mailbox RX path, K3 == QUIRK_USE_RX_MAILBOX) */
#define K3_CAN_TX_MB_RESERVED   0   /* MB0: kept INACTIVE (errata ERR005829) */
#define K3_CAN_RX_MB_FIRST      1
#define K3_CAN_MAX_RX_MAILBOX   12

/* MB sizes: 8-byte header + payload words. CAN-FD payload is 64 bytes. */
#define K3_CAN_MB_SIZE_CLASSIC  16  /* 8 + 8   (2 data words)  */
#define K3_CAN_MB_SIZE_FD       72  /* 8 + 64  (16 data words) */
#define K3_CAN_MB_BANK_BYTES    512 /* regs->mb[0] / regs->mb[1] */

struct k3_flexcan_regs
{
    volatile rt_uint32_t mcr;           /* 0x00 */
    volatile rt_uint32_t ctrl;          /* 0x04 */
    volatile rt_uint32_t timer;         /* 0x08 */
    volatile rt_uint32_t tcr;           /* 0x0c */
    volatile rt_uint32_t rxgmask;       /* 0x10 */
    volatile rt_uint32_t rx14mask;      /* 0x14 */
    volatile rt_uint32_t rx15mask;      /* 0x18 */
    volatile rt_uint32_t ecr;           /* 0x1c */
    volatile rt_uint32_t esr;           /* 0x20 */
    volatile rt_uint32_t imask2;        /* 0x24 */
    volatile rt_uint32_t imask1;        /* 0x28 */
    volatile rt_uint32_t iflag2;        /* 0x2c */
    volatile rt_uint32_t iflag1;        /* 0x30 */
    volatile rt_uint32_t ctrl2;         /* 0x34 */
    volatile rt_uint32_t esr2;          /* 0x38 */
    volatile rt_uint32_t imeur;         /* 0x3c */
    volatile rt_uint32_t lrfr;          /* 0x40 */
    volatile rt_uint32_t crcr;          /* 0x44 */
    volatile rt_uint32_t rxfgmask;      /* 0x48 */
    volatile rt_uint32_t rxfir;         /* 0x4c */
    volatile rt_uint32_t cbt;           /* 0x50 */
    volatile rt_uint32_t _reserved2;    /* 0x54 */
    volatile rt_uint32_t dbg1;          /* 0x58 */
    volatile rt_uint32_t dbg2;          /* 0x5c */
    volatile rt_uint32_t _reserved3[8]; /* 0x60 */
    volatile rt_uint8_t  mb[2][K3_CAN_MB_BANK_BYTES]; /* 0x80 */
    volatile rt_uint32_t _reserved4[256]; /* 0x480 */
    volatile rt_uint32_t rximr[64];     /* 0x880 */
    volatile rt_uint32_t _reserved5[24]; /* 0x980 */
    volatile rt_uint32_t gfwr_mx6;      /* 0x9e0 */
    volatile rt_uint32_t _reserved6[39]; /* 0x9e4 */
    volatile rt_uint32_t _rxfir[6];     /* 0xa80 */
    volatile rt_uint32_t _reserved8[2]; /* 0xa98 */
    volatile rt_uint32_t _rxmgmask;     /* 0xaa0 */
    volatile rt_uint32_t _rxfgmask;     /* 0xaa4 */
    volatile rt_uint32_t _rx14mask;     /* 0xaa8 */
    volatile rt_uint32_t _rx15mask;     /* 0xaac */
    volatile rt_uint32_t tx_smb[4];     /* 0xab0 */
    volatile rt_uint32_t rx_smb0[4];    /* 0xac0 */
    volatile rt_uint32_t rx_smb1[4];    /* 0xad0 */
    volatile rt_uint32_t mecr;          /* 0xae0 */
    volatile rt_uint32_t erriar;        /* 0xae4 */
    volatile rt_uint32_t erridpr;       /* 0xae8 */
    volatile rt_uint32_t errippr;       /* 0xaec */
    volatile rt_uint32_t rerrar;        /* 0xaf0 */
    volatile rt_uint32_t rerrdr;        /* 0xaf4 */
    volatile rt_uint32_t rerrsynr;      /* 0xaf8 */
    volatile rt_uint32_t errsr;         /* 0xafc */
    volatile rt_uint32_t _reserved7[64]; /* 0xb00 */
    volatile rt_uint32_t fdctrl;        /* 0xc00 */
    volatile rt_uint32_t fdcbt;         /* 0xc04 */
    volatile rt_uint32_t fdcrc;         /* 0xc08 */
    volatile rt_uint32_t _reserved9[199]; /* 0xc0c */
    volatile rt_uint32_t tx_smb_fd[18]; /* 0xf28 */
    volatile rt_uint32_t rx_smb0_fd[18]; /* 0xf70 */
    volatile rt_uint32_t rx_smb1_fd[18]; /* 0xfb8 */
};

/* Message buffer: can_ctrl + can_id + data[]. Payload length depends on FD. */
struct k3_flexcan_mb
{
    volatile rt_uint32_t can_ctrl;
    volatile rt_uint32_t can_id;
    volatile rt_uint32_t data[];
};

/* ------------------------------------------------------------------ */
/* Per-instance state                                                  */
/* ------------------------------------------------------------------ */

struct k3_can
{
    struct rt_can_device can_dev;   /* must be first-embedded rt_can_device */
    struct k3_flexcan_regs *regs;   /* ioremapped MMIO base                */
    struct rt_clk *clk_per;         /* protocol engine clock              */
    struct rt_clk *clk_ipg;         /* bus/register clock                 */
    struct rt_reset_control *rstc;  /* APBC reset control                 */
    int irq;                        /* APLIC hwirq                        */

    rt_uint32_t clk_rate;           /* protocol clock Hz (from clk_per)   */
    rt_uint32_t mb_size;            /* bytes per mailbox (FD vs classic)  */
    rt_uint32_t mb_count;           /* total mailboxes                    */
    rt_uint32_t tx_mb_idx;          /* last mailbox, used for TX          */
    rt_uint32_t rx_mb_last;         /* last RX mailbox index              */
    rt_uint32_t tx_boxno;           /* software sendbox id of in-flight TX */
    rt_uint8_t  fd_enabled;         /* CAN-FD negotiated in configure()   */
    char name[RT_NAME_MAX];
};

#define to_k3_can(c) rt_container_of(c, struct k3_can, can_dev)

/* ------------------------------------------------------------------ */
/* MMIO helpers                                                        */
/* ------------------------------------------------------------------ */
rt_inline rt_uint32_t reg_rd(volatile rt_uint32_t *p)
{
    return *p;
}

rt_inline void reg_wr(volatile rt_uint32_t *p, rt_uint32_t v)
{
    *p = v;
}

#endif /* K3_CAN_H__ */
