/*
 * Minimal SpacemiT SDK compatibility header for RT-Thread.
 *
 * Upstream rt-perf-test uses SysTimer_GetLoadValue() and SOC_TIMER_FREQ
 * from the ESOS SDK header.  On K3 both are available from the RISC-V
 * time CSR, so provide the same interface without pulling in the SDK.
 */
#ifndef __SPACEMIT_SDK_SOC_COMPAT_H__
#define __SPACEMIT_SDK_SOC_COMPAT_H__

#include <rtthread.h>

#define SOC_TIMER_FREQ 24000000UL

static inline unsigned long long SysTimer_GetLoadValue(void)
{
    unsigned long value;

    __asm__ __volatile__("rdtime %0" : "=r"(value));
    return (unsigned long long)value;
}

#endif /* __SPACEMIT_SDK_SOC_COMPAT_H__ */
