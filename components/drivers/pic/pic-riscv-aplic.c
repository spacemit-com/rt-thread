/*
 * Copyright (c) 2022-2025, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 APLIC driver — RT-Thread PIC framework
 *
 * Mirrors Linux irq-riscv-aplic-msi.c:
 *   - OFW probe via RT_PIC_OFW_DECLARE("riscv,aplic")
 *   - MSI delivery mode: programs SMSICFGADDR/H to point at IMSIC
 *   - irq_enable/irq_mask/irq_unmask: SOURCECFG + TARGET + SETIENUM/CLRIENUM
 *   - irq_set_triger_mode: maps RT_IRQ_MODE_* to APLIC source modes
 *   - irq_parse / irq_map: OFW "#interrupt-cells = <2>" parsing
 */

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>

#define DBG_TAG "pic.aplic"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

#include <drivers/pic.h>
#include <drivers/ofw.h>
#include <drivers/ofw_io.h>

#ifdef RT_USING_SMART
#include <ioremap.h>
#endif

#include <riscv_io.h>

#include "pic-riscv-imsic.h"

/* ------------------------------------------------------------------ */
/* APLIC register offsets (AIA spec §4)                               */
/* ------------------------------------------------------------------ */

#define APLIC_DOMAINCFG             0x0000u
#define APLIC_DOMAINCFG_IE          (1u << 8)
#define APLIC_DOMAINCFG_DM          (1u << 2)   /* 1 = MSI delivery mode */
#define APLIC_DOMAINCFG_MSI         (APLIC_DOMAINCFG_IE | APLIC_DOMAINCFG_DM)

#define APLIC_SOURCECFG(n)          (0x0004u + ((n) - 1u) * 4u)
#define APLIC_SM_INACTIVE           0u
#define APLIC_SM_DETACH             1u
#define APLIC_SM_EDGE_RISE          4u
#define APLIC_SM_EDGE_FALL          5u
#define APLIC_SM_LEVEL_HIGH         6u
#define APLIC_SM_LEVEL_LOW          7u

#define APLIC_SETIENUM              0x1edcu
#define APLIC_CLRIENUM              0x1fdcu

/* S-mode MSI config address registers */
#define APLIC_SMSICFGADDR           0x1bc8u
#define APLIC_SMSICFGADDRH          0x1bccu

/*
 * TARGET[n]: MSI mode encoding
 *   [31:18] hart_index  (14 bits)
 *   [17:12] guest_index (6 bits, 0 for S-mode)
 *   [10:0]  eiid        (IMSIC identity, 11 bits)
 */
#define APLIC_TARGET(n)             (0x3004u + ((n) - 1u) * 4u)
#define APLIC_TARGET_HART(h)        ((rt_uint32_t)(h) << 18)
#define APLIC_TARGET_GUEST(g)       ((rt_uint32_t)(g) << 12)
#define APLIC_TARGET_EIID(id)       ((rt_uint32_t)(id) & 0x7ffu)

/* SMSICFGADDR field masks */
#define APLIC_CFGADDR_LHXS_MASK     0x7u        /* guest-index bits */
#define APLIC_CFGADDRH_LHXW_SHIFT   0u
#define APLIC_CFGADDRH_LHXW_MASK    0x7u        /* hart-index bits  */

/* ------------------------------------------------------------------ */
/* Private APLIC state                                                */
/* ------------------------------------------------------------------ */

struct aplic_priv
{
    void           *base;       /* virtual MMIO base     */
    rt_uint32_t     nsources;   /* riscv,num-sources     */
    struct rt_spinlock lock;    /* protects APLIC writes */
};

static struct aplic_priv _aplic;
static struct rt_pic _aplic_pic;

/* ------------------------------------------------------------------ */
/* MMIO helpers                                                       */
/* ------------------------------------------------------------------ */

rt_inline rt_uint32_t aplic_rd(rt_uint32_t off)
{
    return __raw_readl((void *)((rt_ubase_t)_aplic.base + off));
}

rt_inline void aplic_wr(rt_uint32_t off, rt_uint32_t val)
{
    __raw_writel(val, (void *)((rt_ubase_t)_aplic.base + off));
}

/* ------------------------------------------------------------------ */
/* MSI address geometry — programs SMSICFGADDR/H                      */
/* Mirrors aplic_msi_write_msg() geometry in Linux                    */
/* ------------------------------------------------------------------ */

static void aplic_config_msi_addr(void)
{
    rt_ubase_t  base  = g_imsic_cfg.base_pa;
    rt_uint32_t lhxs  = g_imsic_cfg.guest_bits;   /* guest-index-bits */
    rt_uint32_t lhxw  = g_imsic_cfg.hart_bits;    /* hart-index-bits  */
    rt_ubase_t  ppn;
    rt_uint32_t cfgaddr, cfgaddrh;

    /*
     * Compute base PPN = base >> 12, then zero out the bits that
     * encode the hart/guest index (they are implied by lhxw/lhxs).
     * hart bits  occupy ppn[lhxs .. lhxs+lhxw-1]  (relative to ppn[0])
     * guest bits occupy ppn[0  .. lhxs-1]
     */
    ppn = base >> 12;

    /* Clear guest-index bits in PPN: bits [lhxs-1:0] */
    if (lhxs)
        ppn &= ~((rt_ubase_t)((1u << lhxs) - 1u));

    /* Clear hart-index bits in PPN: bits [lhxs+lhxw-1:lhxs] */
    if (lhxw)
        ppn &= ~((rt_ubase_t)(((1u << lhxw) - 1u) << lhxs));

    cfgaddr  = (rt_uint32_t)ppn;
    cfgaddrh = (rt_uint32_t)(ppn >> 32);              /* PA[43:32] in [11:0] */
    cfgaddrh |= (lhxw & 0xfu) << 12;                  /* LHXW in [15:12] */
    cfgaddrh |= (lhxs & 0x7u) << 20;                  /* LHXS in [22:20] */

    aplic_wr(APLIC_SMSICFGADDR,  cfgaddr);
    aplic_wr(APLIC_SMSICFGADDRH, cfgaddrh);
}

/* ------------------------------------------------------------------ */
/* PIC ops                                                            */
/* ------------------------------------------------------------------ */

static rt_err_t aplic_irq_init(struct rt_pic *pic)
{
    rt_uint32_t i;
    rt_base_t   level;

    (void)pic;

    if (!_aplic.base)
    {
        return -RT_ERROR;
    }

    /*
     * Wait until AP (Linux) has finished initialising the virtio device.
     * Linux writes VIRTIO_CONFIG_S_DRIVER_OK (0x4) into vdev.status inside
     * the shared resource table once it is ready.  Only then is it safe to
     * program APLIC and start delivering interrupts.
     *
     * k3_resource_table layout (packed):
     *   [0..15]  struct resource_table hdr  (ver + num + reserved[2])
     *   [16..19] uint32_t offset[1]
     *   [20..]   struct k3_rsc_vdev vdev
     *     +0  type, +4 id, +8 notifyid, +12 dfeatures, +16 gfeatures,
     *     +20 config_len, +24 status (uint8_t)  → absolute offset 44
     */
    {
#define K3_RSC_TABLE_PA         0x1c7000000UL
#define K3_RSC_VDEV_STATUS_OFF  44u             /* byte offset of vdev.status */
#define VIRTIO_CONFIG_S_DRIVER_OK 0x4u
        void *rsc_va;
#ifdef RT_USING_SMART
        rsc_va = rt_ioremap_nocache((void *)K3_RSC_TABLE_PA, 0x1000u);
#else
        rsc_va = (void *)K3_RSC_TABLE_PA;
#endif
        if (rsc_va)
        {
            volatile rt_uint8_t *status =
                (volatile rt_uint8_t *)((rt_ubase_t)rsc_va + K3_RSC_VDEV_STATUS_OFF);
            while (!(*status & VIRTIO_CONFIG_S_DRIVER_OK))
                ;
#ifdef RT_USING_SMART
            rt_iounmap(rsc_va);
#endif
        }
    }

    level = rt_spin_lock_irqsave(&_aplic.lock);

#if 0
    /*
     * Clear DOMAINCFG first: if firmware left DM=1, SMSICFGADDR is
     * locked read-only until DM is cleared back to 0.
     */
    aplic_wr(APLIC_DOMAINCFG, 0);

    /* Disable all sources (clean slate) */
    for (i = 1; i <= _aplic.nsources; i++)
        aplic_wr(APLIC_SOURCECFG(i), APLIC_SM_INACTIVE);

    /* Clear all enable bits */
    for (i = 0; i < (_aplic.nsources + 31) / 32; i++)
        aplic_wr(0x1f00u + i * 4u, 0xffffffffu);
#endif

    /* Program MSI address — points APLIC at the IMSIC base */
    aplic_config_msi_addr();

#if 0
    /* Enable domain in MSI mode */
    aplic_wr(APLIC_DOMAINCFG, APLIC_DOMAINCFG_MSI);
#endif

    rt_spin_unlock_irqrestore(&_aplic.lock, level);

    return RT_EOK;
}

static void aplic_irq_enable(struct rt_pic_irq *pirq)
{
    int hwirq   = pirq->hwirq;
    int cpu     = rt_hw_cpu_id();
    int imsic_id;
    rt_base_t level;


    if (hwirq < 1 || hwirq > (int)_aplic.nsources)
        return;

    imsic_id = imsic_hwirq_to_id(cpu, hwirq);
    if (imsic_id == 0)
    {
        imsic_id = imsic_alloc_id(cpu);
        if (imsic_id < 0)
        {
            LOG_E("IMSIC ids exhausted for hwirq %d on cpu %d", hwirq, cpu);
            return;
        }
        imsic_set_hwirq_to_id(cpu, hwirq, imsic_id);
        imsic_set_id_pirq(cpu, imsic_id, pirq);
    }

    level = rt_spin_lock_irqsave(&_aplic.lock);
    aplic_wr(APLIC_SOURCECFG(hwirq), APLIC_SM_LEVEL_HIGH);
    aplic_wr(APLIC_TARGET(hwirq),
             APLIC_TARGET_HART(cpu) | APLIC_TARGET_GUEST(0) |
             APLIC_TARGET_EIID(imsic_id));
    aplic_wr(APLIC_SETIENUM, (rt_uint32_t)hwirq);
    rt_spin_unlock_irqrestore(&_aplic.lock, level);

    imsic_eie_set(imsic_id);
}

static void aplic_irq_disable(struct rt_pic_irq *pirq)
{
    int hwirq    = pirq->hwirq;
    int cpu      = rt_hw_cpu_id();
    int imsic_id;
    rt_base_t level;

    if (hwirq < 1 || hwirq > (int)_aplic.nsources)
        return;

    level = rt_spin_lock_irqsave(&_aplic.lock);
    aplic_wr(APLIC_CLRIENUM, (rt_uint32_t)hwirq);
    rt_spin_unlock_irqrestore(&_aplic.lock, level);

    imsic_id = imsic_hwirq_to_id(cpu, hwirq);
    if (imsic_id > 0)
        imsic_eie_clear(imsic_id);
}

/* mask/unmask delegate to disable/enable (level-triggered MSI mode) */
static void aplic_irq_mask(struct rt_pic_irq *pirq)
{
    aplic_irq_disable(pirq);
}

static void aplic_irq_unmask(struct rt_pic_irq *pirq)
{
    aplic_irq_enable(pirq);
}

static rt_err_t aplic_irq_set_triger_mode(struct rt_pic_irq *pirq,
                                            rt_uint32_t mode)
{
    rt_uint32_t sm;
    rt_base_t   level;

    switch (mode)
    {
    case RT_IRQ_MODE_EDGE_RISING:  sm = APLIC_SM_EDGE_RISE;  break;
    case RT_IRQ_MODE_EDGE_FALLING: sm = APLIC_SM_EDGE_FALL;  break;
    case RT_IRQ_MODE_LEVEL_HIGH:   sm = APLIC_SM_LEVEL_HIGH; break;
    case RT_IRQ_MODE_LEVEL_LOW:    sm = APLIC_SM_LEVEL_LOW;  break;
    default:
        return -RT_EINVAL;
    }

    level = rt_spin_lock_irqsave(&_aplic.lock);
    aplic_wr(APLIC_SOURCECFG(pirq->hwirq), sm);
    rt_spin_unlock_irqrestore(&_aplic.lock, level);

    pirq->mode = mode;
    return RT_EOK;
}

/*
 * irq_parse: translate OFW interrupt specifier to pirq.
 * APLIC DT: #interrupt-cells = <2>  =>  <hwirq  flags>
 */
static rt_err_t aplic_irq_parse(struct rt_pic *pic,
                                 struct rt_ofw_cell_args *args,
                                 struct rt_pic_irq *out_pirq)
{
    int hwirq;
    rt_uint32_t flags;

    if (!args || args->args_count < 1)
        return -RT_EINVAL;

    hwirq = (int)args->args[0];
    flags = (args->args_count >= 2) ? args->args[1] : 0;

    if (hwirq < 1 || hwirq > (int)_aplic.nsources)
        return -RT_EINVAL;

    out_pirq->hwirq = hwirq;
    out_pirq->mode  = RT_IRQ_MODE_NONE;

    /* Map DT flags to RT-Thread IRQ modes */
    if (flags & 1) out_pirq->mode = RT_IRQ_MODE_EDGE_RISING;
    else if (flags & 2) out_pirq->mode = RT_IRQ_MODE_EDGE_FALLING;
    else if (flags & 4) out_pirq->mode = RT_IRQ_MODE_LEVEL_HIGH;
    else if (flags & 8) out_pirq->mode = RT_IRQ_MODE_LEVEL_LOW;

    out_pirq->pic = pic;
    return RT_EOK;
}

/*
 * irq_map: allocate a system irq number for this hwirq.
 * hwirq is the APLIC source number (1-based).
 */
static int aplic_irq_map(struct rt_pic *pic, int hwirq, rt_uint32_t mode)
{
    struct rt_pic_irq *pirq;
    int irq;

    if (hwirq < 1 || hwirq > (int)_aplic.nsources)
        return -RT_EINVAL;

    irq = rt_pic_config_irq(pic, hwirq, hwirq);
    if (irq < 0)
        return irq;

    pirq = rt_pic_find_irq(pic, hwirq);
    pirq->mode = mode ? mode : RT_IRQ_MODE_LEVEL_HIGH;

    return irq;
}

static const struct rt_pic_ops aplic_ops =
{
    .name                = "APLIC",
    .irq_init            = aplic_irq_init,
    .irq_enable          = aplic_irq_enable,
    .irq_disable         = aplic_irq_disable,
    .irq_mask            = aplic_irq_mask,
    .irq_unmask          = aplic_irq_unmask,
    .irq_set_triger_mode = aplic_irq_set_triger_mode,
    .irq_parse           = aplic_irq_parse,
    .irq_map             = aplic_irq_map,
};

/* ------------------------------------------------------------------ */
/* OFW probe                                                          */
/* ------------------------------------------------------------------ */

static rt_err_t aplic_ofw_probe(struct rt_ofw_node *np,
                                 const struct rt_ofw_node_id *id)
{
    rt_uint64_t addr, size;
    rt_uint32_t nsources;
    (void)id;

    /* Guarantee IMSIC is probed first regardless of DT node order */
    if (imsic_ensure_probed() != RT_EOK)
    {
        return -RT_ERROR;
    }

    if (rt_ofw_get_address(np, 0, &addr, &size) != RT_EOK)
    {
        LOG_E("missing reg");
        return -RT_ERROR;
    }
    if (rt_ofw_prop_read_u32(np, "riscv,num-sources", &nsources) != RT_EOK)
    {
        LOG_E("missing riscv,num-sources");
        return -RT_ERROR;
    }

    _aplic.nsources = nsources;
    rt_spin_lock_init(&_aplic.lock);

#ifdef RT_USING_SMART
    _aplic.base = rt_ioremap((void *)(rt_ubase_t)addr, (rt_size_t)size);
    if (!_aplic.base)
    {
        LOG_E("ioremap failed");
        return -RT_ERROR;
    }
#else
    _aplic.base = (void *)(rt_ubase_t)addr;
#endif

    _aplic_pic.ops = &aplic_ops;
    /* slot 0 unused, slots 1..nsources map 1:1 to APLIC hwirqs */
    if (rt_pic_linear_irq(&_aplic_pic, nsources + 1) != RT_EOK)
    {
        LOG_E("rt_pic_linear_irq failed");
        return -RT_ERROR;
    }

    /* Pre-configure all hwirq→irq mappings (irq_map called lazily by OFW) */
    for (rt_uint32_t i = 1; i <= nsources; i++)
        rt_pic_config_irq(&_aplic_pic, (int)i, (int)i);

    rt_ofw_data(np) = &_aplic_pic.parent;

    LOG_I("@ 0x%lx nsources=%u", (unsigned long)addr, nsources);
    return RT_EOK;
}

static const struct rt_ofw_node_id aplic_ofw_ids[] =
{
    { .compatible = "riscv,aplic" },
    { /* sentinel */ }
};

RT_PIC_OFW_DECLARE(riscv_aplic, aplic_ofw_ids, aplic_ofw_probe);
