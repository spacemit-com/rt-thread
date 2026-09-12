/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DRV_OPENAMP_H
#define DRV_OPENAMP_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Called by the platform mailbox ISR when the Linux master sends a kick.
 * Implement this in the platform mailbox driver and call it from the ISR:
 *
 *   void k3_mailbox_isr(void) {
 *       rt_interrupt_enter();
 *       k3_openamp_kick_isr();
 *       rt_interrupt_leave();
 *   }
 */
void k3_openamp_kick_isr(void);

#ifdef __cplusplus
}
#endif

#endif /* DRV_OPENAMP_H */
