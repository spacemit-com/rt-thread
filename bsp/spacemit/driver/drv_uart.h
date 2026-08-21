/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 UART driver header (OFW platform driver model).
 *
 * With OFW/DM, hardware parameters (base address, IRQ, clock rate) come
 * from the device tree, so this header is now just a placeholder for
 * any legacy board-level hooks that might reference it.
 */

#ifndef __DRV_UART_H__
#define __DRV_UART_H__

/* Legacy init function stub for non-OFW builds (not used on K3) */
#ifndef RT_USING_OFW
static inline void rt_hw_uart_init(void) { /* OFW-only BSP */ }
#endif

#endif /* __DRV_UART_H__ */
