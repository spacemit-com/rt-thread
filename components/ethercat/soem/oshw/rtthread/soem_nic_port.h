/*
 * Board/NIC contract used by the SOEM RT-Thread backend.
 *
 * The weak implementation in soem_nic_port_stub.c makes the complete SOEM
 * stack link before a real GMAC driver is available.  A board driver only has
 * to provide strong definitions of these four functions.
 */
#ifndef SOEM_NIC_PORT_H
#define SOEM_NIC_PORT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Open one raw Ethernet interface for exclusive EtherCAT traffic.
 * source_mac points at SOEM's logical source MAC used in EtherCAT frames.
 * Return 0 on success, negative value on failure.
 */
int soem_nic_open(const char *ifname, const uint8_t *source_mac);

/* Close/stop the raw NIC path.  Must be safe to call more than once. */
int soem_nic_close(void);

/*
 * Send one complete L2 Ethernet frame.
 * Return number of bytes accepted/sent (>0) on success, <=0 on failure.
 */
int soem_nic_send(const void *frame, size_t length);

/*
 * Non-blocking receive of one complete L2 Ethernet frame.
 * Return frame length (>0), 0 if no frame is available, negative on error.
 */
int soem_nic_recv(void *frame, size_t capacity);

#ifdef __cplusplus
}
#endif

#endif /* SOEM_NIC_PORT_H */
