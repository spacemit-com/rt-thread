/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __INTERRUPT_H__
#define __INTERRUPT_H__

#include <rthw.h>
#include "stack.h"

/* Exception cause codes (used by trap.c) */
enum {
    EP_INSTRUCTION_ADDRESS_MISALIGNED = 0,
    EP_INSTRUCTION_ACCESS_FAULT,
    EP_ILLEGAL_INSTRUCTION,
    EP_BREAKPOINT,
    EP_LOAD_ADDRESS_MISALIGNED,
    EP_LOAD_ACCESS_FAULT,
    EP_STORE_ADDRESS_MISALIGNED,
    EP_STORE_ACCESS_FAULT,
    EP_ENVIRONMENT_CALL_U_MODE,
    EP_ENVIRONMENT_CALL_S_MODE,
    EP_RESERVED10,
    EP_ENVIRONMENT_CALL_M_MODE,
    EP_INSTRUCTION_PAGE_FAULT,
    EP_LOAD_PAGE_FAULT,
    EP_RESERVED14,
    EP_STORE_PAGE_FAULT,
};

/* rt_hw_interrupt_* are provided by components/drivers/pic/pic_rthw.c */
void             rt_hw_interrupt_init(void);
rt_isr_handler_t rt_hw_interrupt_install(int vector, rt_isr_handler_t handler,
                                          void *param, const char *name);
void             rt_hw_interrupt_umask(int vector);
void             rt_hw_interrupt_mask(int vector);

void handle_trap(rt_ubase_t xcause, rt_ubase_t xtval,
                 rt_ubase_t xepc, struct rt_hw_stack_frame *sp);

#ifdef RT_USING_SMP
/* IPI API provided by pic_rthw.c */
void rt_hw_ipi_init(void);
void rt_hw_ipi_send(int ipi_vector, unsigned int cpu_mask);
void rt_hw_ipi_handler_install(int ipi_vector, rt_isr_handler_t ipi_isr_handler);
/* Called by trap.c on S-mode software interrupt (stub on K3) */
void rt_hw_ipi_handler(void);
#endif

#endif /* __INTERRUPT_H__ */
