#include <rthw.h>
#include <rtthread.h>
#include <drivers/pic.h>

#include <encoding.h>

void plic_handle_irq(void)
{
    rt_pic_do_traps();
}

rt_bool_t rt_hw_interrupt_is_disabled(void)
{
    rt_ubase_t sstatus;
    __asm__ volatile("csrr %0, sstatus" : "=r"(sstatus));
    return (sstatus & SSTATUS_SIE) == 0;
}

#ifdef RT_USING_SMP
void rt_hw_ipi_handler(void)
{
}

void rt_hw_ipi_init(void)
{
    rt_pic_cpu_online();
}
#endif
