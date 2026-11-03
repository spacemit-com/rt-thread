/*
 * SOEM hardware abstraction for RT-Thread / RT-Smart.
 * No lwIP or socket dependency is used here.
 */
#include "oshw.h"
#include "soem_nic_port.h"

int oshw_mac_init(const char *ifname, const uint8_t *mac_address)
{
    return soem_nic_open(ifname, mac_address);
}

int oshw_mac_close(void)
{
    return soem_nic_close();
}

int oshw_mac_send(const void *payload, size_t tot_len)
{
    return soem_nic_send(payload, tot_len);
}

int oshw_mac_recv(void *buffer, size_t buffer_length)
{
    return soem_nic_recv(buffer, buffer_length);
}

uint16 oshw_htons(uint16 host)
{
#ifdef EC_BIG_ENDIAN
    return host;
#else
    return (uint16)((host << 8) | (host >> 8));
#endif
}

uint16 oshw_ntohs(uint16 network)
{
    return oshw_htons(network);
}

ec_adaptert *oshw_find_adapters(void)
{
    /* The K3 BSP owns the NIC selection; no dynamic adapter enumeration. */
    return RT_NULL;
}

void oshw_free_adapters(ec_adaptert *adapter)
{
    (void)adapter;
}
