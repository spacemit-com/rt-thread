/*
 * Shim: redirect plic.h to the K3 AIA driver.
 * trap.c includes <plic.h>; our libcpu/risc-v/spacemit/k3/ directory is in
 * CPPPATH so this file is found.
 *
 * Instead of using a macro (which can be unreliable with header search paths),
 * we provide an actual function declaration that will link to our implementation.
 */
#ifndef __SPACEMIT_K3_PLIC_H__
#define __SPACEMIT_K3_PLIC_H__

/* Forward declaration - implementation in interrupt.c */
void plic_handle_irq(void);

#endif /* __SPACEMIT_K3_PLIC_H__ */
