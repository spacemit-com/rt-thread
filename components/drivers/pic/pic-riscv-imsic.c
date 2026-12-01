/*
 * Copyright (c) 2022-2025, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 IMSIC driver — RT-Thread PIC framework
 *
 * Mirrors Linux irq-riscv-imsic-early.c:
 *   - OFW probe via RT_PIC_OFW_DECLARE("riscv,imsics")
 *   - Per-hart interrupt file init (EIDELIVERY/EITHRESHOLD)
 *   - Chained trap handler: drains STOPEI, dispatches to child pirqs
 *   - IPI send via MMIO write to target hart's IMSIC file
 *
 * Interrupt topology:
 *   Peripheral → APLIC (hwirq 1..N, MSI mode)
 *                  ↓ writes imsic_id to hart's S-mode file
 *              IMSIC (imsic_id per hart)
 *                  ↓ supervisor external interrupt (scause=9)
 *              plic_handle_irq → rt_pic_do_traps → imsic_handle_irq
 *                  ↓ STOPEI → imsic_id → aplic pirq
 *              rt_pic_handle_isr → user ISR
 */

#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>

#define DBG_TAG "pic.imsic"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

#include <drivers/pic.h>
#include <drivers/ofw.h>
#include <drivers/ofw_io.h>

#if defined(RT_USING_SMART) || defined(ARCH_REMAP_KERNEL)
#include <ioremap.h>
#endif

#include <riscv_io.h>
#include <encoding.h>

#include "pic-riscv-imsic.h"

/* ------------------------------------------------------------------ */
/* CSR helpers — use numeric addresses (toolchain compatibility)      */
/* ------------------------------------------------------------------ */

#define IMSIC_CSR_SISELECT  0x150
#define IMSIC_CSR_SIREG     0x151
#define IMSIC_CSR_STOPEI    0x15c

#define imsic_csr_write(csr, val) \
    asm volatile("csrw %0, %1" :: "i"(csr), "r"((unsigned long)(val)))
#define imsic_csr_swap(csr, val) ({     \
    unsigned long _v;                   \
    asm volatile("csrrw %0, %1, %2"     \
        : "=r"(_v) : "i"(csr), "r"((unsigned long)(val))); _v; })
#define imsic_csr_set(csr, mask) \
    asm volatile("csrs %0, %1" :: "i"(csr), "r"((unsigned long)(mask)))
#define imsic_csr_clear(csr, mask) \
    asm volatile("csrc %0, %1" :: "i"(csr), "r"((unsigned long)(mask)))

rt_inline void imsic_reg_write(rt_uint32_t sel, rt_ubase_t val)
{
    imsic_csr_write(IMSIC_CSR_SISELECT, sel);
    imsic_csr_write(IMSIC_CSR_SIREG, val);
}

void imsic_eie_set(int id)
{
    imsic_csr_write(IMSIC_CSR_SISELECT,
                    IMSIC_EIE0 + (rt_uint32_t)id / 64u);
    imsic_csr_set(IMSIC_CSR_SIREG, 1UL << ((unsigned)id & 63u));
}

void imsic_eie_clear(int id)
{
    imsic_csr_write(IMSIC_CSR_SISELECT,
                    IMSIC_EIE0 + (rt_uint32_t)id / 64u);
    imsic_csr_clear(IMSIC_CSR_SIREG, 1UL << ((unsigned)id & 63u));
}

/* ------------------------------------------------------------------ */
/* Per-hart vector allocator                                          */
/* id=0: reserved by spec; id=1: IPI                                  */
/* ------------------------------------------------------------------ */

#define IMSIC_WORD_BITS  (sizeof(rt_ubase_t) * 8)
#define IMSIC_ID_WORDS   (IMSIC_ID_MAX / IMSIC_WORD_BITS)

struct imsic_hart_state
{
    rt_ubase_t          alloc[IMSIC_ID_WORDS];
    struct rt_pic_irq  *id_to_pirq[IMSIC_ID_MAX];  /* direct dispatch pointer */
    rt_uint16_t         hwirq_to_id[IMSIC_HWIRQ_MAX];
};

static struct imsic_hart_state _imsic_hart_state
    __attribute__((section(".percpu"), aligned(128)));

static inline struct imsic_hart_state *imsic_hart(int cpu)
{
    extern unsigned int __percpu_end, __percpu_start;
    rt_size_t stride = (rt_size_t)((rt_ubase_t)&__percpu_end -
                                    (rt_ubase_t)&__percpu_start);
    return (struct imsic_hart_state *)
           ((rt_ubase_t)&_imsic_hart_state + (rt_ubase_t)cpu * stride);
}

/* Global config — filled during OFW probe, read by APLIC driver */
struct riscv_imsic_config g_imsic_cfg;

/* ------------------------------------------------------------------ */
/* Vector alloc / free                                                */
/* ------------------------------------------------------------------ */

int imsic_alloc_id(int cpu)
{
    struct imsic_hart_state *h = imsic_hart(cpu);
    int i, bit;

    for (i = 0; i < (int)IMSIC_ID_WORDS; i++)
    {
        if (h->alloc[i] == ~0UL)
            continue;
        for (bit = 0; bit < (int)IMSIC_WORD_BITS; bit++)
        {
            int id = i * (int)IMSIC_WORD_BITS + bit;
            if (id < 2 || id > (int)g_imsic_cfg.nids)
                continue;
            if (!(h->alloc[i] & (1UL << bit)))
            {
                h->alloc[i] |= (1UL << bit);
                return id;
            }
        }
    }
    return -1;
}

void imsic_free_id(int cpu, int id)
{
    if (id >= 2 && id < IMSIC_ID_MAX)
        imsic_hart(cpu)->alloc[id / IMSIC_WORD_BITS] &=
            ~(1UL << ((unsigned)id % IMSIC_WORD_BITS));
}

/* Store pirq pointer for direct dispatch in imsic_handle_irq */
void imsic_set_id_pirq(int cpu, int id, struct rt_pic_irq *pirq)
{
    if (id > 0 && id < IMSIC_ID_MAX)
        imsic_hart(cpu)->id_to_pirq[id] = pirq;
}

struct rt_pic_irq *imsic_id_to_pirq(int cpu, int id)
{
    if (id > 0 && id < IMSIC_ID_MAX)
        return imsic_hart(cpu)->id_to_pirq[id];
    return RT_NULL;
}

void imsic_set_hwirq_to_id(int cpu, int hwirq, int id)
{
    if (hwirq > 0 && hwirq < IMSIC_HWIRQ_MAX)
        imsic_hart(cpu)->hwirq_to_id[hwirq] = (rt_uint16_t)id;
}

int imsic_hwirq_to_id(int cpu, int hwirq)
{
    if (hwirq > 0 && hwirq < IMSIC_HWIRQ_MAX)
        return (int)imsic_hart(cpu)->hwirq_to_id[hwirq];
    return 0;
}

/* ------------------------------------------------------------------ */
/* Per-hart IMSIC file init — called on every CPU                     */
/* ------------------------------------------------------------------ */

void imsic_init_hart(void)
{
    int cpu = rt_hw_cpu_id();

    if (cpu >= RT_CPUS_NR)
        return;

    rt_memset(imsic_hart(cpu), 0, sizeof(struct imsic_hart_state));

    imsic_reg_write(IMSIC_EIDELIVERY,  0);  /* disable while configuring */
    imsic_reg_write(IMSIC_EITHRESHOLD, 0);  /* pass all priorities        */
    imsic_reg_write(IMSIC_EIDELIVERY,  1);  /* enable delivery            */

#ifdef RT_USING_SMP
    /* Reserve and enable id=1 for IPI */
    imsic_hart(cpu)->alloc[0] |= (1UL << IMSIC_IPI_ID);
    imsic_eie_set(IMSIC_IPI_ID);
#endif

    /* Enable supervisor external interrupts in sie */
    set_csr(sie, SIE_SEIE);
}

/* ------------------------------------------------------------------ */
/* PIC struct (forward decl for trap handler)                         */
/* ------------------------------------------------------------------ */

static struct rt_pic _imsic_pic;

/* ------------------------------------------------------------------ */
/* IPI mux — Linux ipi_mux equivalent                                 */
/*                                                                    */
/* RT-Thread has RT_MAX_IPI (3) virtual IPI vectors but IMSIC only   */
/* has one physical identity (IMSIC_IPI_ID=1) available for IPIs.    */
/* We multiplex all virtual IPIs over that single identity:           */
/*   send: atomically set the target CPU's pending bit for this       */
/*         vector, then write IMSIC_IPI_ID to target IMSIC MMIO.     */
/*   recv: read-and-clear the local pending bitmap, dispatch each     */
/*         set bit to its registered pirq handler.                    */
/* ------------------------------------------------------------------ */

#ifdef RT_USING_SMP

/* Per-CPU pending IPI bitmask (bit N = IPI vector N is pending) */
static volatile rt_atomic_t _ipi_pending[RT_CPUS_NR];

static void imsic_irq_send_ipi(struct rt_pic_irq *pirq, rt_bitmap_t *cpumask)
{
    int cpu;
    /* pirq->irq is the ipi_index (0/1/2), used as the mux bit */
    int vector = pirq->irq;

    for (cpu = 0; cpu < RT_CPUS_NR; cpu++)
    {
        if (!rt_bitmap_test_bit(cpumask, cpu))
            continue;

        /* Set the pending bit for this vector on the target CPU.
         * If the bit was already set, an MSI is already in-flight and the
         * target will dispatch this vector on its next IPI entry; skip the
         * redundant MMIO write to shorten the SIE=0 window on the sender. */
        {
            rt_atomic_t old = rt_atomic_or(&_ipi_pending[cpu],
                                           (rt_atomic_t)(1u << vector));
            if (!(old & (rt_atomic_t)(1u << vector)))
            {
                /* Trigger the IMSIC interrupt on the target hart via MMIO MSI */
                __raw_writel((rt_uint32_t)IMSIC_IPI_ID,
                             (void *)(g_imsic_cfg.base_va +
                                       (rt_ubase_t)cpu * g_imsic_cfg.file_size));
            }
        }
    }
}

/* Called from imsic_handle_irq when STOPEI returns IMSIC_IPI_ID */
static void imsic_dispatch_ipis(void)
{
    int cpu = rt_hw_cpu_id();
    rt_atomic_t pending;
    int vector;

    /* Atomically read and clear all pending IPI bits */
    pending = rt_atomic_exchange(&_ipi_pending[cpu], 0);

    while (pending)
    {
        vector = __rt_ffs((int)pending) - 1;
        pending &= ~((rt_atomic_t)(1u << vector));

        if (vector < RT_MAX_IPI)
        {
            struct rt_pic_irq *pirq = rt_pic_find_ipi(&_imsic_pic, vector);
            if (pirq)
                rt_pic_handle_isr(pirq);
        }
    }
}
#endif

/* ------------------------------------------------------------------ */
/* Trap handler — registered with rt_pic_add_traps()                  */
/* Called from plic_handle_irq() in spacemit/k3/interrupt.c          */
/* ------------------------------------------------------------------ */

static rt_bool_t imsic_handle_irq(void *data)
{
    rt_ubase_t topei;
    int cpu = rt_hw_cpu_id();
    rt_bool_t handled = RT_FALSE;

    (void)data;

    /* Drain all pending external interrupts for this hart */
    while ((topei = imsic_csr_swap(IMSIC_CSR_STOPEI, 0)) != 0)
    {
        int imsic_id = (int)(topei >> 16);
        handled = RT_TRUE;

#ifdef RT_USING_SMP
        if (imsic_id == IMSIC_IPI_ID)
        {
            imsic_dispatch_ipis();
            continue;
        }
#endif
        struct rt_pic_irq *pirq = imsic_id_to_pirq(cpu, imsic_id);
        if (pirq) {
            rt_pic_handle_isr(pirq);
            rt_pic_irq_eoi(pirq->irq);
        }
    }
    return handled;
}

/* ------------------------------------------------------------------ */
/* PIC ops                                                            */
/* ------------------------------------------------------------------ */

static rt_err_t imsic_irq_init(struct rt_pic *pic)
{
    (void)pic;
    return RT_EOK;
}

/* irq_cpu_online: per-CPU IMSIC file bring-up (mirrors imsic_starting_cpu) */
static void imsic_irq_cpu_online(struct rt_pic *pic)
{
    (void)pic;
    imsic_init_hart();
}

static rt_err_t imsic_irq_parse(struct rt_pic *pic,
                                 struct rt_ofw_cell_args *args,
                                 struct rt_pic_irq *out_pirq)
{
    /* IMSIC is a root controller; peripheral devices reference APLIC */
    (void)pic; (void)args; (void)out_pirq;
    return -RT_ENOSYS;
}

static const struct rt_pic_ops imsic_ops =
{
    .name            = "IMSIC",
    .irq_init        = imsic_irq_init,
    .irq_cpu_online  = imsic_irq_cpu_online,
    .irq_parse       = imsic_irq_parse,
#ifdef RT_USING_SMP
    .irq_send_ipi    = imsic_irq_send_ipi,
#endif
};

/* ------------------------------------------------------------------ */
/* OFW probe — mirrors imsic_early_dt_init() in Linux                 */
/* ------------------------------------------------------------------ */

static rt_err_t imsic_ofw_probe(struct rt_ofw_node *np,
                                 const struct rt_ofw_node_id *id);

rt_err_t imsic_ensure_probed(void)
{
    if (g_imsic_cfg.nids != 0)
        return RT_EOK;

    /* IMSIC not yet probed — find its DT node and probe it now */
    struct rt_ofw_node *np =
        rt_ofw_find_node_by_compatible(RT_NULL, "riscv,imsics");
    if (!np)
    {
        LOG_E("riscv,imsics node not found");
        return -RT_ENOSYS;
    }
    rt_err_t ret = imsic_ofw_probe(np, RT_NULL);
    rt_ofw_node_put(np);
    return ret;
}

static rt_err_t imsic_ofw_probe(struct rt_ofw_node *np,
                                 const struct rt_ofw_node_id *id)
{
    rt_uint64_t addr, size;
    rt_uint32_t nids, guest_bits, hart_bits, nsources;
    (void)id;

    /* Idempotent: already probed (e.g. triggered early by APLIC) */
    if (g_imsic_cfg.nids != 0)
        return RT_EOK;

    LOG_I("probe: %s", np->full_name);

    if (rt_ofw_prop_read_u32(np, "riscv,num-ids", &nids) != RT_EOK)
    {
        LOG_E("missing riscv,num-ids");
        return -RT_ERROR;
    }
    if (rt_ofw_prop_read_u32(np, "riscv,guest-index-bits", &guest_bits) != RT_EOK)
        guest_bits = 0;
    if (rt_ofw_prop_read_u32(np, "riscv,hart-index-bits", &hart_bits) != RT_EOK)
    {
        hart_bits = 0;
        while ((1U << hart_bits) < (rt_uint32_t)RT_CPUS_NR)
            hart_bits++;
    }
    if (rt_ofw_get_address(np, 0, &addr, &size) != RT_EOK)
    {
        LOG_E("missing reg");
        return -RT_ERROR;
    }

    /* Pick up nsources from S-mode APLIC for irq range sizing */
    nsources = 512;
    {
        struct rt_ofw_node *aplic_np =
            rt_ofw_find_node_by_compatible(RT_NULL, "riscv,aplic");
        if (aplic_np)
        {
            rt_ofw_prop_read_u32(aplic_np, "riscv,num-sources", &nsources);
            rt_ofw_node_put(aplic_np);
        }
    }

    g_imsic_cfg.nids       = nids;
    g_imsic_cfg.nsources   = nsources;
    g_imsic_cfg.guest_bits = guest_bits;
    g_imsic_cfg.hart_bits  = hart_bits;
    g_imsic_cfg.base_pa    = (rt_ubase_t)addr;
    g_imsic_cfg.file_size  = 1UL << (guest_bits + 12);

    {
        rt_size_t region = (rt_size_t)1 << (hart_bits + guest_bits + 12);
#if defined(RT_USING_SMART) || defined(ARCH_REMAP_KERNEL)
        g_imsic_cfg.base_va = (rt_ubase_t)
            rt_ioremap((void *)g_imsic_cfg.base_pa, region);
        if (!g_imsic_cfg.base_va)
        {
            LOG_E("ioremap failed");
            return -RT_ERROR;
        }
#else
        g_imsic_cfg.base_va = g_imsic_cfg.base_pa;
#endif
    }

    _imsic_pic.ops = &imsic_ops;
    /*
     * IMSIC does not own external interrupt sources — those are owned by
     * APLIC. We register with irq_nr=1 purely to get appended to the PIC
     * list (needed for irq_cpu_online and irq_send_ipi traversal).
     * The single allocated slot is unused for external irqs.
     * IPI slots use the pre-reserved _pirq_hash[0..RT_MAX_IPI-1] via
     * rt_pic_config_ipi().
     */
    if (rt_pic_linear_irq(&_imsic_pic, 1) != RT_EOK)
    {
        LOG_E("rt_pic_linear_irq failed");
        return -RT_ERROR;
    }
#ifdef RT_USING_SMP
    /* Register all virtual IPI vectors → single IMSIC identity (ipi_mux) */
    for (int i = 0; i < RT_MAX_IPI; i++)
        rt_pic_config_ipi(&_imsic_pic, i, IMSIC_IPI_ID);
#endif

    /*
     * Boot CPU bring-up: mirrors imsic_starting_cpu() called by cpuhp for
     * the boot CPU in Linux. Secondary CPUs are handled via rt_hw_vector_init
     * → rt_pic_cpu_online() → imsic_irq_cpu_online().
     */
    imsic_init_hart();

    rt_pic_add_traps(imsic_handle_irq, RT_NULL);

    rt_ofw_data(np) = &_imsic_pic.parent;

    LOG_I("@ 0x%lx nids=%u nsources=%u file_size=0x%lx",
          (unsigned long)g_imsic_cfg.base_pa, nids, nsources,
          (unsigned long)g_imsic_cfg.file_size);

    return RT_EOK;
}

static const struct rt_ofw_node_id imsic_ofw_ids[] =
{
    { .compatible = "riscv,imsics" },
    { /* sentinel */ }
};

RT_PIC_OFW_DECLARE(riscv_imsic, imsic_ofw_ids, imsic_ofw_probe);
