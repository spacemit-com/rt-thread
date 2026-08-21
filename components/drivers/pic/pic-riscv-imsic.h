/*
 * Copyright (c) 2022-2025, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * RISC-V AIA — IMSIC + APLIC shared definitions
 */

#ifndef __PIC_RISCV_IMSIC_H__
#define __PIC_RISCV_IMSIC_H__

#include <rthw.h>

/* ------------------------------------------------------------------ */
/* IMSIC indirect register selectors (AIA spec §3)                    */
/* ------------------------------------------------------------------ */

#define IMSIC_EIDELIVERY    0x70u
#define IMSIC_EITHRESHOLD   0x72u
#define IMSIC_EIE0          0xc0u   /* enable bits, 64 per register on RV64 */

/* ------------------------------------------------------------------ */
/* Sizing constants                                                   */
/* ------------------------------------------------------------------ */

#define IMSIC_ID_MAX        512     /* max interrupt identities per hart     */
#define IMSIC_HWIRQ_MAX     1024    /* max APLIC hwirq number                */

/* IPI uses identity 1 (same convention as Linux) */
#define IMSIC_IPI_ID        1

/* ------------------------------------------------------------------ */
/* Global IMSIC configuration (set by imsic_ofw_probe)               */
/* ------------------------------------------------------------------ */

struct riscv_imsic_config
{
    rt_uint32_t nids;        /* riscv,num-ids                          */
    rt_uint32_t nsources;    /* APLIC riscv,num-sources (for range)    */
    rt_uint32_t guest_bits;  /* riscv,guest-index-bits                 */
    rt_uint32_t hart_bits;   /* riscv,hart-index-bits                  */
    rt_ubase_t  base_pa;     /* physical base of S-mode IMSIC group    */
    rt_ubase_t  base_va;     /* virtual base (after ioremap)           */
    rt_ubase_t  file_size;   /* per-hart file stride = 2^(guest+12)   */
};

extern struct riscv_imsic_config g_imsic_cfg;

/* ------------------------------------------------------------------ */
/* API used by pic-riscv-aplic.c                                      */
/* ------------------------------------------------------------------ */

int  imsic_alloc_id(int cpu);
void imsic_free_id(int cpu, int id);
/* Store the pirq pointer for this imsic_id so the trap handler can dispatch directly */
#include <drivers/pic.h>
void imsic_set_id_pirq(int cpu, int id, struct rt_pic_irq *pirq);
struct rt_pic_irq *imsic_id_to_pirq(int cpu, int id);
/* hwirq → imsic_id reverse map (used by irq_disable to find the id to clear) */
int  imsic_hwirq_to_id(int cpu, int hwirq);
void imsic_set_hwirq_to_id(int cpu, int hwirq, int id);
void imsic_eie_set(int id);
void imsic_eie_clear(int id);

/* Called from secondary CPU entry point */
void imsic_init_hart(void);

/*
 * Ensure IMSIC has been probed (g_imsic_cfg filled).
 * Called by APLIC probe in case APLIC is scanned before IMSIC in the DT.
 */
rt_err_t imsic_ensure_probed(void);

#endif /* __PIC_RISCV_IMSIC_H__ */
