/*
 * Weak raw-NIC stubs.
 *
 * They deliberately make ecx_init() fail at runtime until the BSP/GMAC driver
 * provides strong definitions, while allowing the complete SOEM stack to
 * compile and link now.
 */
#include <rtthread.h>

#include "soem_nic_port.h"

rt_weak int soem_nic_open(const char *ifname, const uint8_t *source_mac)
{
    (void)ifname;
    (void)source_mac;
    return -RT_ENOSYS;
}

rt_weak int soem_nic_close(void)
{
    return 0;
}

rt_weak int soem_nic_send(const void *frame, size_t length)
{
    (void)frame;
    (void)length;
    return -RT_ENOSYS;
}

rt_weak int soem_nic_recv(void *frame, size_t capacity)
{
    (void)frame;
    (void)capacity;
    return 0;
}
